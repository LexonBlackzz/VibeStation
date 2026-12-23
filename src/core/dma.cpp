#include "dma.h"
#include "grim_map.h"
#include "system.h"
#include <algorithm>
#include <chrono>

namespace {
constexpr u32 kStreamingDmaSliceWords = 96u;
// Fitted to ps1-tests' dma/chopping (10 cycles a block), gpu/bandwidth (reads
// take 7 more) and dma/chain-looping (the CPU keeps 63% of the time).
constexpr u32 kGpuRequestBusCycles = 3u;
constexpr u32 kGpuWriteIdleCycles = 7u;
constexpr u32 kGpuReadIdleCycles = 15u;
// Enough to be worth returning to the CPU for. An ordering table has thousands
// of empty entries, so lists get more.
constexpr u32 kIdleCyclesPerSlice = 112u;
constexpr u32 kListIdleCyclesPerSlice = System::kGpuListLeadCycles;
// More entries than RAM can sensibly hold: a corrupted list that never ends.
constexpr u32 kEndlessListEntries = 0x20000u;
constexpr u32 kDicrWriteMask = 0x00FF803Fu;
constexpr u32 kDicrResetMask = 0x7F000000u;

bool is_streaming_dma_channel(int channel) {
  return channel == 0 || channel == 1;
}

// Channel 6 only stores its start, trigger and bit 30 flags. The step is fixed
// to backwards and the sync mode and chopping bits always read zero.
constexpr u32 otc_control(u32 value) { return (value & 0x51000000u) | 0x2u; }

u32 sanitize_corrupt_chcr(int channel, u32 value) {
  constexpr u32 kChcrLegalMask =
      (1u << 0) | (1u << 1) | (1u << 8) | (0x3u << 9) |
      (0x7u << 16) | (0x7u << 20) | (1u << 24) | (1u << 28);
  u32 sanitized = value;

  const bool has_command_byte = (sanitized & 0xFF000000u) != 0;
  if (has_command_byte) {
    sanitized |= (1u << 24) | (1u << 28);
  }

  bool trigger = (sanitized & (1u << 28)) != 0;
  bool enabled = (sanitized & (1u << 24)) != 0;
  if (trigger && !enabled) {
    sanitized |= (1u << 24);
    enabled = true;
  }
  if (enabled && !trigger && (((sanitized >> 9) & 0x3u) == 0u)) {
    sanitized |= (1u << 28);
  }

  const u32 sync = (sanitized >> 9) & 0x3u;
  if (sync == 3u) {
    sanitized &= ~(0x3u << 9);
    sanitized |= ((channel == 2) ? 2u : 1u) << 9;
  }

  if (((sanitized >> 9) & 0x3u) == 2u && channel != 2) {
    sanitized &= ~(0x3u << 9);
    sanitized |= 1u << 9;
  }

  switch (channel) {
  case 0: // MDEC in: RAM -> device
  case 2: // GPU: linked-list and GP0 DMA are RAM -> device
    sanitized |= 1u;
    break;
  case 1: // MDEC out: device -> RAM
  case 3: // CDROM: device -> RAM
  case 6: // OTC: writes ordering table entries to RAM
    sanitized &= ~1u;
    break;
  default:
    break;
  }

  if (channel == 6) {
    sanitized |= 1u << 1;
    sanitized &= ~(0x3u << 9);
  }

  return sanitized & kChcrLegalMask;
}
} // namespace

u32 DmaController::slice_words_for_channel(int channel) const {
  if (!is_streaming_dma_channel(channel)) {
    return 0xFFFFFFFFu;
  }

  if (sys_ == nullptr) {
    return kStreamingDmaSliceWords;
  }

  // MDEC output is generated in macroblock-sized chunks. Let a DMA1 slice move
  // one complete ready macroblock so GPU uploads do not see a half-populated
  // staging area while still allowing the request line to drop between blocks.
  switch (sys_->mdec_dma_out_depth()) {
  case 2: // 24-bit color, 16x16x3 bytes
    return 192u;
  case 3: // 15-bit color, 16x16x2 bytes
    return 128u;
  case 1: // 8-bit mono, 16x16 bytes
    return 64u;
  case 0: // 4-bit mono, 16x16 / 2 bytes
    return 32u;
  default:
    return kStreamingDmaSliceWords;
  }
}

void DmaController::recompute_dicr_master(bool request_irq_on_rise) {
  const bool old_master = (dicr_ & 0x80000000u) != 0;
  const bool force_irq = ((dicr_ >> 15) & 1u) != 0;
  const bool master_enable = ((dicr_ >> 23) & 1u) != 0;
  const u32 channel_flags = (dicr_ >> 24) & 0x7Fu;
  const bool master = force_irq || (master_enable && channel_flags != 0);

  if (master) {
    dicr_ |= 0x80000000u;
  } else {
    dicr_ &= ~0x80000000u;
  }

  if (request_irq_on_rise && !old_master && master) {
    sys_->irq().request(Interrupt::DMA);
  }
}

DmaController::DmaController()
    : transfer_debug_history_(kTransferDebugHistorySize) {}

DmaController::~DmaController() = default;

void DmaController::reset() {
  for (auto &ch : channels_) {
    ch = {};
  }
  for (auto &dbg : last_debug_) {
    dbg = {};
  }
  std::fill(transfer_debug_history_.begin(), transfer_debug_history_.end(),
            TransferDebug{});
  active_transfer_debug_id_.fill(0);
  next_transfer_debug_id_ = 0;
  for (auto &dbg : register_write_debug_) {
    dbg = {};
  }
  completed_transfers_.fill(0);
  moved_words_.fill(0);
  dpcr_ = 0x07654321;
  dicr_ = 0;
  idle_cycles_ = 0;
  list_entries_ = 0;
}

const DmaController::TransferDebug *DmaController::transfer_debug(u32 id) const {
  if (id == 0u) {
    return nullptr;
  }
  const TransferDebug &debug =
      transfer_debug_history_[id % kTransferDebugHistorySize];
  return debug.id == id ? &debug : nullptr;
}

u32 DmaController::read(u32 offset) const {
  // Channels are at 0x80-0xFF in the DMA register space
  // 0x1F801080 + channel * 0x10 + register
  if (offset < 0x70) {
    int channel = (offset >> 4) & 0x7;
    int reg = offset & 0xF;

    if (channel >= 7) {
      LOG_WARN("DMA: Read from invalid channel %d", channel);
      return 0;
    }

    const auto &ch = channels_[channel];
    switch (reg) {
    case 0x0:
      return ch.base_addr;
    case 0x4:
      return ch.block_ctrl;
    case 0x8:
      return ch.channel_ctrl;
    default:
      LOG_WARN("DMA: Unhandled channel %d reg 0x%X read pc=0x%08X cyc=%llu",
               channel, reg, sys_ ? sys_->cpu().pc() : 0,
               sys_ ? static_cast<unsigned long long>(sys_->cpu().cycle_count())
                    : 0ull);
      return 0xFFFFFFFFu;
    }
  }

  switch (offset) {
  case 0x70:
    return dpcr_;
  case 0x74:
    return dicr_;
  default:
    LOG_WARN("DMA: Unhandled read at offset 0x%X pc=0x%08X cyc=%llu", offset,
             sys_ ? sys_->cpu().pc() : 0,
             sys_ ? static_cast<unsigned long long>(sys_->cpu().cycle_count())
                  : 0ull);
    return 0xFFFFFFFFu;
  }
}

void DmaController::write(u32 offset, u32 value) {
  if (offset < 0x70) {
    int channel = (offset >> 4) & 0x7;
    int reg = offset & 0xF;

    if (channel >= 7) {
      LOG_WARN("DMA: Write to invalid channel %d", channel);
      return;
    }

    auto &ch = channels_[channel];
    switch (reg) {
    case 0x0:
      ch.base_addr = value & 0x00FFFFFF; // 24-bit address
      register_write_debug_[channel].madr_pc =
          sys_ ? sys_->cpu().pc() : 0u;
      register_write_debug_[channel].madr_cycle =
          sys_ ? sys_->cpu().cycle_count() : 0ull;
      if (g_log_fmv_diagnostics && channel == 1) {
        LOG_WARN(
            "DMA: ch1 MADR write value=0x%08X bcr=0x%08X chcr=0x%08X cyc=%llu",
            ch.base_addr, ch.block_ctrl, ch.channel_ctrl,
            static_cast<unsigned long long>(sys_ ? sys_->cpu().cycle_count()
                                                 : 0ull));
      }
      break;
    case 0x4:
      ch.block_ctrl = value;
      ch.block_words_remaining = 0;
      register_write_debug_[channel].bcr_pc = sys_ ? sys_->cpu().pc() : 0u;
      register_write_debug_[channel].bcr_cycle =
          sys_ ? sys_->cpu().cycle_count() : 0ull;
      if (g_log_fmv_diagnostics && channel == 1) {
        LOG_WARN(
            "DMA: ch1 BCR write value=0x%08X madr=0x%08X chcr=0x%08X cyc=%llu",
            value, ch.base_addr, ch.channel_ctrl,
            static_cast<unsigned long long>(sys_ ? sys_->cpu().cycle_count()
                                                 : 0ull));
      }
      break;
    case 0x8: {
      ch.block_words_remaining = 0;
      if (g_experimental_dma_command_sanitizer) {
        const u32 sanitized = sanitize_corrupt_chcr(channel, value);
        if (sanitized != value) {
          LOG_WARN("DMA: Sanitized CH%d CHCR 0x%08X -> 0x%08X",
                   channel, value, sanitized);
        }
        value = sanitized;
      }
      if (channel == 6) {
        value = otc_control(value);
      }
      ch.channel_ctrl = value;
      if (channel == 2) {
        idle_cycles_ = 0;
        list_entries_ = 0;
      }
      register_write_debug_[channel].chcr_pc =
          sys_ ? sys_->cpu().pc() : 0u;
      register_write_debug_[channel].chcr_cycle =
          sys_ ? sys_->cpu().cycle_count() : 0ull;
      if (g_log_fmv_diagnostics && channel == 1) {
        LOG_WARN(
            "DMA: ch1 CHCR write value=0x%08X madr=0x%08X bcr=0x%08X req=%u active=%u cyc=%llu",
            value, ch.base_addr, ch.block_ctrl, request_active(channel) ? 1u : 0u,
            ch.is_active() ? 1u : 0u,
            static_cast<unsigned long long>(sys_ ? sys_->cpu().cycle_count()
                                                 : 0ull));
      }
      if (g_trace_dma) {
        static u64 chcr_log_count = 0;
        if (trace_should_log(chcr_log_count, g_trace_burst_dma,
                             g_trace_stride_dma)) {
          LOG_DEBUG("DMA: CH%d CHCR=0x%08X (enabled=%d trigger=%d sync=%d "
                    "dpcr_en=%d)",
                    channel, ch.channel_ctrl, ch.enabled() ? 1 : 0,
                    ch.trigger() ? 1 : 0, static_cast<int>(ch.sync_mode()),
                    channel_enabled(channel) ? 1 : 0);
        }
      }
      if (ch.is_active() && channel_enabled(channel) && request_active(channel)) {
        execute_dma(channel);
      }
      break;
    }
    default:
      LOG_WARN("DMA: Unhandled channel %d reg 0x%X write = 0x%08X", channel,
               reg, value);
      break;
    }
    if (channel == 3 && g_log_fmv_diagnostics) {
      static u32 cdrom_dma_reg_write_logs = 0;
      CdRom &cd = sys_->cdrom();
      const bool fmv_sector = cd.mode() == 0xE0u || cd.dma_data_index() == 44 ||
                              sys_->cdrom_dma_words_available() == 504u;
      if (fmv_sector && cdrom_dma_reg_write_logs < 512u) {
        ++cdrom_dma_reg_write_logs;
        LOG_INFO(
            "DMA: CDROM reg write reg=0x%X val=0x%08X pc=0x%08X cyc=%llu "
            "madr=0x%08X bcr=0x%08X chcr=0x%08X active=%u dpcr_en=%u "
            "req_active=%u cd_idx=%d cd_avail=%u cd_size=%zu cd_ready=%u "
            "cd_req=%u cd_mode=0x%02X cd_lba=%d",
            reg, value, sys_ ? sys_->cpu().pc() : 0u,
            static_cast<unsigned long long>(sys_ ? sys_->cpu().cycle_count() : 0u),
            ch.base_addr, ch.block_ctrl, ch.channel_ctrl, ch.is_active() ? 1u : 0u,
            channel_enabled(channel) ? 1u : 0u, request_active(channel) ? 1u : 0u,
            cd.dma_data_index(), sys_->cdrom_dma_words_available(),
            cd.dma_buffer_size(), cd.sector_data_ready() ? 1u : 0u,
            cd.sector_data_request() ? 1u : 0u, static_cast<unsigned>(cd.mode()),
            cd.current_read_lba());
      }
    }
    return;
  }

  switch (offset) {
  case 0x70:
    dpcr_ = value;
    if (g_trace_dma) {
      static u64 dpcr_log_count = 0;
      if (trace_should_log(dpcr_log_count, g_trace_burst_dma,
                           g_trace_stride_dma)) {
        LOG_DEBUG("DMA: DPCR=0x%08X", dpcr_);
      }
    }
    break;
  case 0x74: {
    // DICR: bits 24-30 are W1C flags, bit31 is derived.
    const u32 old_dicr = dicr_;
    dicr_ = (dicr_ & ~kDicrWriteMask) | (value & kDicrWriteMask);
    dicr_ &= ~(value & kDicrResetMask);
    recompute_dicr_master(true);
    if (g_log_fmv_diagnostics) {
      static u32 dicr_write_log_count = 0;
      const u64 cycle = sys_ ? sys_->cpu().cycle_count() : 0ull;
      if (dicr_write_log_count < 256u || cycle >= 880000000ull) {
        ++dicr_write_log_count;
        LOG_WARN(
            "DMA: DICR write val=0x%08X old=0x%08X new=0x%08X pc=0x%08X cyc=%llu",
            value, old_dicr, dicr_, sys_ ? sys_->cpu().pc() : 0u,
            static_cast<unsigned long long>(cycle));
      }
    }
    break;
  }
  default:
    LOG_WARN("DMA: Unhandled write at offset 0x%X = 0x%08X", offset, value);
    break;
  }
}

void DmaController::execute_dma(int channel) {
  auto &ch = channels_[channel];
  if (g_trace_dma) {
    static u64 exec_log_count = 0;
    if (trace_should_log(exec_log_count, g_trace_burst_dma,
                         g_trace_stride_dma)) {
      LOG_DEBUG("DMA: Execute ch=%d madr=0x%08X bcr=0x%08X chcr=0x%08X sync=%d "
                "from_ram=%d",
                channel, ch.base_addr, ch.block_ctrl, ch.channel_ctrl,
                static_cast<int>(ch.sync_mode()), ch.from_ram() ? 1 : 0);
    }
  }

  switch (ch.sync_mode()) {
  case DmaChannel::SyncMode::Immediate:
    dma_block(channel, ch.chopped() ? ch.chop_words()
                                    : slice_words_for_channel(channel));
    if (ch.block_words_remaining == 0) {
      transfer_complete(channel);
    } else if (ch.chopped()) {
      idle_cycles_ += ch.chop_cpu_cycles();
    }
    break;
  case DmaChannel::SyncMode::Block:
  {
    u32 words_budget = slice_words_for_channel(channel);
    u32 safety = 0;
    bool completed_request_transfer = false;
    while (ch.is_active() && channel_enabled(channel) && request_active(channel) &&
           (ch.block_count() != 0 || ch.block_words_remaining != 0) &&
           safety++ < 0x10000u) {
      const u16 before_count = ch.raw_block_count();
      const u32 before_remaining = ch.block_words_remaining;
      const u32 before_addr = ch.base_addr;
      const u32 max_words = (words_budget == 0xFFFFFFFFu) ? 0xFFFFFFFFu : words_budget;
      dma_block(channel, max_words);
      const u32 moved_words = last_debug_[channel].transfer_words;
      if (moved_words == 0) {
        break;
      }

      if (channel == 2) {
        charge_gpu_request(!ch.from_ram());
      }
      if (ch.raw_block_count() == 0u && ch.block_words_remaining == 0u) {
        completed_request_transfer = true;
        break;
      }
      if (idle_cycles_ >= kIdleCyclesPerSlice) {
        break;
      }

      if (words_budget != 0xFFFFFFFFu) {
        if (moved_words >= words_budget) {
          break;
        }
        words_budget -= moved_words;
      }

      if (before_count == ch.block_count() &&
          before_remaining == ch.block_words_remaining &&
          before_addr == ch.base_addr) {
        break;
      }
    }
    if (completed_request_transfer) {
      transfer_complete(channel);
    }
    break;
  }
  case DmaChannel::SyncMode::LinkedList:
    if (dma_linked_list(channel)) {
      transfer_complete(channel);
    }
    break;
  }
}

void DmaController::charge_gpu_request(bool reading) {
  sys_->add_cpu_cycle_penalty(kGpuRequestBusCycles);
  idle_cycles_ += reading ? kGpuReadIdleCycles : kGpuWriteIdleCycles;
}

u32 DmaController::bus_cycles(int channel, u32 words) const {
  // RAM delivers a word per cycle and needs one more to open each 16-word row.
  const u32 ram_cycles = words + (words + 15u) / 16u;
  switch (channel) {
  case 2:
    if (channels_[channel].sync_mode() != DmaChannel::SyncMode::Immediate) {
      return (words * 147u + 64u) / 128u; // 1.15 a word in dma/chopping
    }
    return words + words / 16u;
  case 3:
    return std::max(ram_cycles, words * sys_->cdrom_dma_word_cycles());
  case 4:
    return words * 4u + words / 8u;
  default:
    return ram_cycles;
  }
}

void DmaController::dma_block(int channel, u32 max_words) {
  auto &ch = channels_[channel];

  u32 addr = ch.base_addr;
  u32 word_count = 0;
  const bool immediate_mode =
      ch.sync_mode() == DmaChannel::SyncMode::Immediate;
  const bool block_mode = ch.sync_mode() == DmaChannel::SyncMode::Block;

  if (immediate_mode) {
    if (ch.block_words_remaining == 0) {
      word_count = ch.block_size();
      if (word_count == 0)
        word_count = 0x10000;
      ch.block_words_remaining = word_count;
    }
    word_count = ch.block_words_remaining;
  } else {
    if (ch.block_words_remaining == 0) {
      word_count = ch.block_size();
      if (word_count == 0) {
        word_count = 0x10000;
      }
      ch.block_words_remaining = word_count;
    }
    word_count = ch.block_words_remaining;
  }

  u32 transfer_words = std::min(word_count, max_words);

  s32 step;
  if ((ch.channel_ctrl >> 1) & 1) {
    step = -4;
  } else {
    step = 4;
  }

  bool from_ram = ch.from_ram();
  int cdrom_dma_active_lba =
      (channel == 3 && sys_ != nullptr) ? sys_->cdrom().active_data_lba() : -1;
  const CdRom *cdrom = (channel == 3 && sys_ != nullptr) ? &sys_->cdrom() : nullptr;
  auto &dbg = last_debug_[channel];
  dbg.base_addr = addr & 0x00FFFFFFu;
  dbg.block_ctrl = ch.block_ctrl;
  dbg.channel_ctrl = ch.channel_ctrl;
  dbg.transfer_words = transfer_words;
  dbg.cpu_cycle = sys_ ? sys_->cpu().cycle_count() : 0;
  dbg.from_ram = from_ram;
  dbg.first_addr = addr & 0x001FFFFCu;
  if (transfer_words != 0) {
    const s32 span = step * static_cast<s32>(transfer_words - 1);
    dbg.last_addr =
        static_cast<u32>(static_cast<s32>(dbg.first_addr) + span) & 0x001FFFFCu;
  } else {
    dbg.last_addr = dbg.first_addr;
  }

  if (!from_ram && (immediate_mode || block_mode)) {
    const u32 requested_words = transfer_words;
    switch (channel) {
    case 1:
      transfer_words =
          std::min(transfer_words, sys_->mdec_dma_out_words_available());
      break;
    case 3:
      transfer_words = std::min(transfer_words, sys_->cdrom_dma_words_available());
      break;
    default:
      break;
    }
    if (transfer_words != requested_words) {
      dbg.transfer_words = transfer_words;
    }
    if (channel == 3 && g_log_fmv_diagnostics) {
      static u32 cdrom_dma_begin_logs = 0;
      static u32 cdrom_dma_whole_begin_logs = 0;
      static u32 cdrom_dma_e0_begin_logs = 0;
      static u32 cdrom_dma_c0_begin_logs = 0;
      const CdRom &cd = sys_->cdrom();
      const bool whole_sector = cd.read_whole_sector();
      const bool e0_sector = cd.mode() == 0xE0u;
      const bool c0_sector = cd.mode() == 0xC0u;
      if (cdrom_dma_begin_logs < 256u ||
          (whole_sector && cdrom_dma_whole_begin_logs < 512u) ||
          (e0_sector && cdrom_dma_e0_begin_logs < 512u) ||
          (c0_sector && cdrom_dma_c0_begin_logs < 512u)) {
        ++cdrom_dma_begin_logs;
        if (whole_sector) {
          ++cdrom_dma_whole_begin_logs;
        }
        if (e0_sector) {
          ++cdrom_dma_e0_begin_logs;
        }
        if (c0_sector) {
          ++cdrom_dma_c0_begin_logs;
        }
        LOG_INFO(
            "DMA: CDROM begin madr=0x%08X requested=%u actual=%u slice=%u avail=%u "
            "idx=%d size=%zu ready=%u req=%u mode=0x%02X whole=%u lba=%d "
            "bcr=0x%08X chcr=0x%08X cyc=%llu",
            ch.base_addr & 0x00FFFFFFu, requested_words, transfer_words,
            max_words, sys_->cdrom_dma_words_available(), cd.dma_data_index(),
            cd.dma_buffer_size(), cd.sector_data_ready() ? 1u : 0u,
            cd.sector_data_request() ? 1u : 0u, static_cast<unsigned>(cd.mode()),
            cd.read_whole_sector() ? 1u : 0u, cdrom_dma_active_lba,
            ch.block_ctrl, ch.channel_ctrl,
            static_cast<unsigned long long>(sys_->cpu().cycle_count()));
      }
    }
    if (transfer_words == 0) {
      return;
    }
  }

  // Preserve the exact transfer which owns each DMA RAM write.  `last_debug_`
  // is only a per-channel snapshot and may have been replaced by the time a
  // later CPU fault asks where a word originated.
  dbg.transfer_words = transfer_words;
  moved_words_[channel] += transfer_words;
  dbg.first_addr = addr & 0x001FFFFCu;
  if (transfer_words != 0u) {
    const s32 span = step * static_cast<s32>(transfer_words - 1u);
    dbg.last_addr =
        static_cast<u32>(static_cast<s32>(dbg.first_addr) + span) & 0x001FFFFCu;
  } else {
    dbg.last_addr = dbg.first_addr;
  }
  if (cdrom != nullptr) {
    const u32 data_index = static_cast<u32>(std::max(0, cdrom->dma_data_index()));
    const u32 buffer_words = static_cast<u32>(
        std::min<size_t>(cdrom->dma_buffer_size() / sizeof(u32), 0xFFFFu));
    dbg.cd_stream_generation = cdrom->debug_stream_generation();
    dbg.cd_stream_start_lba = cdrom->debug_stream_start_lba();
    dbg.cd_next_read_lba = cdrom->current_read_lba();
    dbg.cd_buffer_state = (data_index & 0xFFFFu) | (buffer_words << 16u);
    dbg.cd_command_state =
        static_cast<u32>(cdrom->debug_last_command()) |
        ((static_cast<u32>(cdrom->mode()) & 0xFFu) << 8u) |
        (cdrom->read_whole_sector() ? (1u << 16u) : 0u) |
        (cdrom->sector_data_ready() ? (1u << 17u) : 0u) |
        (cdrom->sector_data_request() ? (1u << 18u) : 0u) |
        ((static_cast<u32>(std::min<size_t>(cdrom->debug_queued_sector_count(), 0x1Fu)) &
          0x1Fu)
         << 19u);
  } else {
    dbg.cd_stream_generation = 0;
    dbg.cd_stream_start_lba = -1;
    dbg.cd_next_read_lba = -1;
    dbg.cd_buffer_state = 0;
    dbg.cd_command_state = 0;
  }
  dbg.source_lba = cdrom_dma_active_lba;
  ++next_transfer_debug_id_;
  if (next_transfer_debug_id_ == 0u) {
    ++next_transfer_debug_id_;
  }
  dbg.id = next_transfer_debug_id_;
  transfer_debug_history_[dbg.id % kTransferDebugHistorySize] = dbg;
  active_transfer_debug_id_[channel] = dbg.id;
  if (boot_mapper_ != nullptr) {
    boot_mapper_->note_dma(channel, from_ram, addr, channel == 6 ? -4 : step,
                           transfer_words, dbg.cpu_cycle);
  }

  if (from_ram && channel == 0 && g_mdec_debug_upload_probe) {
    sys_->debug_note_mdec_dma_in_begin(addr & 0x001FFFFCu, transfer_words);
  }

  if (!from_ram && channel == 1 && g_mdec_debug_upload_probe) {
    sys_->debug_note_mdec_dma_out_begin(addr & 0x001FFFFCu, transfer_words,
                                        sys_->mdec_dma_out_depth(),
                                        sys_->mdec_dma_out_block());
  }

  u32 cdrom_dma_first_word = 0;
  u32 cdrom_dma_last_word = 0;
  u32 cdrom_dma_sample_words[8] = {};
  u32 cdrom_dma_sample_count = 0;
  bool cdrom_dma_saw_word = false;

  if (channel == 6) {
    // OTC (Ordering Table Clear): always writes to RAM, backwards.
    u32 current = addr;
    for (u32 i = 0; i < transfer_words; i++) {
      u32 val;
      if (i == transfer_words - 1) {
        val = 0x00FFFFFF; // End-of-list marker
      } else {
        val = (current - 4) & 0x001FFFFC;
      }
      sys_->write32(current, val);
      current -= 4;
    }
    if (immediate_mode || block_mode) {
      ch.base_addr = current & 0x00FFFFFF;
      if (ch.block_words_remaining > transfer_words) {
        ch.block_words_remaining -= transfer_words;
      } else {
        ch.block_words_remaining = 0;
      }
      if (block_mode && ch.block_words_remaining == 0) {
        const u32 remaining = ch.block_count();
        const u16 next = (remaining > 0) ? static_cast<u16>(remaining - 1) : 0;
        ch.block_ctrl =
            (ch.block_ctrl & 0x0000FFFFu) | (static_cast<u32>(next) << 16);
      }
    }
    if (sys_ != nullptr) {
      sys_->add_cpu_cycle_penalty(bus_cycles(channel, transfer_words));
    }
    return;
  }

  for (u32 i = 0; i < transfer_words; i++) {
    u32 current_addr = addr & 0x001FFFFC;

    if (from_ram) {
      sys_->debug_begin_dma_bus_access(static_cast<u8>(channel));
      u32 data = sys_->read32(current_addr);
      sys_->debug_end_dma_bus_access();
      // Send to device
      switch (channel) {
      case 0: // MDEC in
        if (g_mdec_debug_upload_probe) {
          sys_->debug_note_mdec_dma_in_word(current_addr, data);
        }
        sys_->mdec_dma_write(data);
        break;
      case 2: // GPU
        sys_->gpu_gp0_dma(data, current_addr);
        break;
      case 4: // SPU
        sys_->spu_dma_write(data);
        break;
      default:
        LOG_WARN("DMA: Unhandled from-RAM channel %d", channel);
        break;
      }
    } else {
      u32 data = 0;
      u32 write_addr = current_addr;
      // Read from device
      switch (channel) {
      case 1: { // MDEC out
        const u32 macroblock_seq = sys_->mdec_dma_out_macroblock_seq();
        data = sys_->mdec_dma_read();
        if (g_mdec_debug_upload_probe) {
          sys_->debug_note_mdec_dma_out_word(write_addr, data, macroblock_seq);
        }
        break;
      }
      case 2: // GPU (GPUREAD)
        data = sys_->gpu_read();
        break;
      case 3: // CDROM
        data = sys_->cdrom_dma_read();
        if (g_log_fmv_diagnostics) {
          if (!cdrom_dma_saw_word) {
            cdrom_dma_first_word = data;
            cdrom_dma_saw_word = true;
          }
          cdrom_dma_last_word = data;
          if (cdrom_dma_sample_count < 8u) {
            cdrom_dma_sample_words[cdrom_dma_sample_count++] = data;
          }
        }
        break;
      case 4: // SPU
        data = sys_->spu_dma_read();
        break;
      default:
        LOG_WARN("DMA: Unhandled to-RAM channel %d", channel);
        break;
      }
      sys_->debug_begin_dma_bus_access(static_cast<u8>(channel));
      sys_->write32(write_addr, data);
      sys_->debug_end_dma_bus_access();
    }

    addr = static_cast<u32>(static_cast<s32>(addr) + step);
  }

  ch.base_addr = addr & 0x00FFFFFF;
  if (immediate_mode || block_mode) {
    if (ch.block_words_remaining > transfer_words) {
      ch.block_words_remaining -= transfer_words;
    } else {
      ch.block_words_remaining = 0;
    }
    if (block_mode && ch.block_words_remaining == 0) {
      const u32 remaining = ch.block_count();
      const u16 next = (remaining > 0) ? static_cast<u16>(remaining - 1) : 0;
      ch.block_ctrl =
          (ch.block_ctrl & 0x0000FFFFu) | (static_cast<u32>(next) << 16);
    }
  }

  if (sys_ != nullptr) {
    sys_->add_cpu_cycle_penalty(bus_cycles(channel, transfer_words));
  }

  if (!from_ram && channel == 3 && g_log_fmv_diagnostics) {
    static u32 cdrom_dma_end_logs = 0;
    static u32 cdrom_dma_whole_end_logs = 0;
    static u32 cdrom_dma_e0_end_logs = 0;
    static u32 cdrom_dma_c0_end_logs = 0;
      const CdRom &cd = *cdrom;
    const bool whole_sector = cd.read_whole_sector();
    const bool e0_sector = cd.mode() == 0xE0u;
    const bool c0_sector = cd.mode() == 0xC0u;
    if (cdrom_dma_end_logs < 256u ||
        (whole_sector && cdrom_dma_whole_end_logs < 512u) ||
        (e0_sector && cdrom_dma_e0_end_logs < 512u) ||
        (c0_sector && cdrom_dma_c0_end_logs < 512u)) {
      ++cdrom_dma_end_logs;
      if (whole_sector) {
        ++cdrom_dma_whole_end_logs;
      }
      if (e0_sector) {
        ++cdrom_dma_e0_end_logs;
      }
      if (c0_sector) {
        ++cdrom_dma_c0_end_logs;
      }
      LOG_INFO(
          "DMA: CDROM end base=0x%08X words=%u remaining_block=%u avail=%u "
          "idx=%d size=%zu ready=%u req=%u first=0x%08X last=0x%08X cyc=%llu",
          ch.base_addr & 0x00FFFFFFu, transfer_words, ch.block_words_remaining,
          sys_->cdrom_dma_words_available(), cd.dma_data_index(),
          cd.dma_buffer_size(), cd.sector_data_ready() ? 1u : 0u,
          cd.sector_data_request() ? 1u : 0u, cdrom_dma_first_word,
          cdrom_dma_last_word,
          static_cast<unsigned long long>(sys_->cpu().cycle_count()));
      if (e0_sector && cdrom_dma_sample_count > 0u) {
        LOG_INFO(
            "DMA: CDROM E0 sample words=%u w0=0x%08X w1=0x%08X w2=0x%08X "
            "w3=0x%08X w4=0x%08X w5=0x%08X w6=0x%08X w7=0x%08X",
            cdrom_dma_sample_count, cdrom_dma_sample_words[0],
            cdrom_dma_sample_words[1], cdrom_dma_sample_words[2],
            cdrom_dma_sample_words[3], cdrom_dma_sample_words[4],
            cdrom_dma_sample_words[5], cdrom_dma_sample_words[6],
            cdrom_dma_sample_words[7]);
      }
    }
    if (c0_sector && cdrom_dma_sample_count > 0u) {
      static u32 str_dma_log_count = 0;
      static int str_header_lba = -1;
      static u32 str_header_frame = 0;
      static u32 str_header_chunk = 0;
      static u32 str_header_chunks = 0;
      static bool str_header_pending = false;

      if (cdrom_dma_sample_words[0] == 0x80010160u &&
          cdrom_dma_sample_count >= 3u) {
        str_header_lba = cdrom_dma_active_lba;
        str_header_chunk = cdrom_dma_sample_words[1] & 0xFFFFu;
        str_header_chunks = cdrom_dma_sample_words[1] >> 16;
        str_header_frame = cdrom_dma_sample_words[2];
        str_header_pending = true;
        if (str_dma_log_count < 4096u) {
          ++str_dma_log_count;
          LOG_INFO(
              "DMA: STRDMA head lba=%d words=%u frame=%u chunk=%u/%u "
              "madr=0x%08X w3=0x%08X cyc=%llu",
              str_header_lba, transfer_words, str_header_frame,
              str_header_chunk, str_header_chunks, dbg.base_addr,
              cdrom_dma_sample_words[3],
              static_cast<unsigned long long>(sys_->cpu().cycle_count()));
        }
      } else if (str_header_pending && transfer_words >= 128u) {
        if (str_dma_log_count < 4096u) {
          ++str_dma_log_count;
          LOG_INFO(
              "DMA: STRDMA body lba=%d words=%u frame=%u chunk=%u/%u "
              "madr=0x%08X first=0x%08X last=0x%08X cyc=%llu",
              str_header_lba, transfer_words, str_header_frame,
              str_header_chunk, str_header_chunks, dbg.base_addr,
              cdrom_dma_first_word, cdrom_dma_last_word,
              static_cast<unsigned long long>(sys_->cpu().cycle_count()));
        }
        str_header_pending = false;
      }
    }
  }
}

bool DmaController::dma_linked_list(int channel) {
  // Only GPU (channel 2) uses linked list mode
  if (channel != 2) {
    LOG_WARN("DMA: Linked list mode on non-GPU channel %d", channel);
    return true;
  }

  DmaChannel &ch = channels_[channel];
  u32 transferred_words = 0;
  bool finished = false;
  // The next entry is fetched as soon as nothing is queued behind the command
  // being drawn, so the list is walked at the pace of the drawing.
  while (!finished && idle_cycles_ < kListIdleCyclesPerSlice &&
         sys_->gpu_ready_for_list()) {
    u32 addr = ch.base_addr & 0x001FFFFC;
    sys_->debug_begin_dma_bus_access(static_cast<u8>(channel));
    const u32 header = sys_->read32(addr);
    sys_->debug_end_dma_bus_access();
    const u32 word_count = header >> 24;
    if (boot_mapper_ != nullptr) {
      boot_mapper_->note_dma(channel, true, addr, 4, word_count + 1u,
                             sys_->cpu().cycle_count());
    }
    for (u32 i = 0; i < word_count; i++) {
      addr = (addr + 4) & 0x001FFFFC;
      sys_->debug_begin_dma_bus_access(static_cast<u8>(channel));
      const u32 command = sys_->read32(addr);
      sys_->debug_end_dma_bus_access();
      sys_->gpu_gp0_dma(command, addr);
    }
    transferred_words += word_count + 1u;
    charge_gpu_request(false);

    ch.base_addr = header & 0x00FFFFFFu;
    finished = (header & 0x00800000u) != 0u;
    // A list that points back at itself runs for ever, as on a console. Only
    // the Reapers get out of it, or every other corruption would end there.
    if (++list_entries_ >= kEndlessListEntries && sys_->corruption_active()) {
      LOG_ERROR("DMA: Linked list loop detected!");
      finished = true;
    }
  }

  moved_words_[channel] += transferred_words;
  sys_->add_cpu_cycle_penalty(bus_cycles(channel, transferred_words));
  return finished;
}

void DmaController::transfer_complete(int channel) {
  auto &ch = channels_[channel];
  const u64 cycle = sys_ ? sys_->cpu().cycle_count() : 0ull;
  if (g_log_fmv_diagnostics &&
      (channel == 1 || cycle >= 880000000ull)) {
    LOG_WARN(
        "DMA: ch%d complete pre madr=0x%08X bcr=0x%08X chcr=0x%08X dicr=0x%08X cyc=%llu",
        channel, ch.base_addr, ch.block_ctrl, ch.channel_ctrl, dicr_,
        static_cast<unsigned long long>(cycle));
  }

  ++completed_transfers_[channel];
  // Clear enable + trigger bits
  ch.channel_ctrl &= ~(1u << 24); // Disable
  ch.channel_ctrl &= ~(1u << 28); // Clear trigger
  ch.block_words_remaining = 0;
  // Keep MDEC-out reorder state across DMA1 transfer boundaries.
  // Some clients issue a sequence of DMA1 transfers while consuming one
  // continuous MDEC output stream; resetting here can desynchronize macroblock
  // base tracking when a transfer ends mid-macroblock.

  const bool master_enable = ((dicr_ >> 23) & 1u) != 0;
  const bool channel_irq_enable = ((dicr_ >> (16 + channel)) & 1u) != 0;
  if (master_enable && channel_irq_enable) {
    dicr_ |= (1u << (24 + channel));
    recompute_dicr_master(true);
  }
  if (g_log_fmv_diagnostics &&
      (channel == 1 || cycle >= 880000000ull)) {
    LOG_WARN(
        "DMA: ch%d complete post madr=0x%08X bcr=0x%08X chcr=0x%08X dicr=0x%08X cyc=%llu",
        channel, ch.base_addr, ch.block_ctrl, ch.channel_ctrl, dicr_,
        static_cast<unsigned long long>(cycle));
  }
}

void DmaController::tick() {
  const bool profile_detailed = g_profile_detailed_timing;
  // Check if any channels need to start
  for (int i = 0; i < 7; i++) {
    if (channels_[i].is_active() && channel_enabled(i) && request_active(i)) {
      std::chrono::high_resolution_clock::time_point start{};
      if (profile_detailed) {
        start = std::chrono::high_resolution_clock::now();
      }
      execute_dma(i);
      if (profile_detailed && sys_) {
        const auto end = std::chrono::high_resolution_clock::now();
        sys_->add_dma_time(
            std::chrono::duration<double, std::milli>(end - start).count());
      }
    }
  }
}

bool DmaController::request_active(int channel) const {
  const DmaChannel &ch = channels_[channel];
  if (ch.sync_mode() == DmaChannel::SyncMode::Immediate) {
    if (ch.trigger()) {
      return true;
    }
    // Without the manual trigger a burst starts when the device asks for it.
    // Nothing drives the request lines of the last two channels.
    if (channel >= 5) {
      return false;
    }
  }
  if (ch.sync_mode() == DmaChannel::SyncMode::LinkedList) {
    return channel != 2 || sys_->gpu_ready_for_list();
  }

  switch (channel) {
  case 0:
    return sys_->mdec_dma_in_request();
  case 1:
    return sys_->mdec_dma_out_request();
  case 2:
    return sys_->gpu_dma_request();
  case 3:
    return sys_->cdrom_dma_request();
  case 4:
    return sys_->spu_dma_request();
  default:
    return true;
  }
}

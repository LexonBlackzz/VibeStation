#include "mdec.h"
#include "grim_fmv.h"
#include <algorithm>
#include <array>

namespace {
// Run-length stream index -> row-major 8x8 matrix index.
constexpr std::array<int, 64> kZigZag = {
  0 ,8 ,1 ,2 ,9 ,16,24,17,
  10,3 ,4 ,11,18,25,32,40,
  33,26,19,12,5 ,6 ,13,20,
  27,34,41,48,56,49,42,35,
  28,21,14,7 ,15,22,29,36,
  43,50,57,58,51,44,37,30,
  23,31,38,45,52,59,60,53,
  46,39,47,54,61,62,55,63,
};

constexpr std::array<s16, 64> kDefaultScaleTable = {
    static_cast<s16>(0x5A82), static_cast<s16>(0x5A82),
    static_cast<s16>(0x5A82), static_cast<s16>(0x5A82),
    static_cast<s16>(0x5A82), static_cast<s16>(0x5A82),
    static_cast<s16>(0x5A82), static_cast<s16>(0x5A82),
    static_cast<s16>(0x7D8A), static_cast<s16>(0x6A6D),
    static_cast<s16>(0x471C), static_cast<s16>(0x18F8),
    static_cast<s16>(0xE707), static_cast<s16>(0xB8E3),
    static_cast<s16>(0x9592), static_cast<s16>(0x8275),
    static_cast<s16>(0x7641), static_cast<s16>(0x30FB),
    static_cast<s16>(0xCF04), static_cast<s16>(0x89BE),
    static_cast<s16>(0x89BE), static_cast<s16>(0xCF04),
    static_cast<s16>(0x30FB), static_cast<s16>(0x7641),
    static_cast<s16>(0x6A6D), static_cast<s16>(0xE707),
    static_cast<s16>(0x8275), static_cast<s16>(0xB8E3),
    static_cast<s16>(0x471C), static_cast<s16>(0x7D8A),
    static_cast<s16>(0x18F8), static_cast<s16>(0x9592),
    static_cast<s16>(0x5A82), static_cast<s16>(0xA57D),
    static_cast<s16>(0xA57D), static_cast<s16>(0x5A82),
    static_cast<s16>(0x5A82), static_cast<s16>(0xA57D),
    static_cast<s16>(0xA57D), static_cast<s16>(0x5A82),
    static_cast<s16>(0x471C), static_cast<s16>(0x8275),
    static_cast<s16>(0x18F8), static_cast<s16>(0x6A6D),
    static_cast<s16>(0x9592), static_cast<s16>(0xE707),
    static_cast<s16>(0x7D8A), static_cast<s16>(0xB8E3),
    static_cast<s16>(0x30FB), static_cast<s16>(0x89BE),
    static_cast<s16>(0x7641), static_cast<s16>(0xCF04),
    static_cast<s16>(0xCF04), static_cast<s16>(0x7641),
    static_cast<s16>(0x89BE), static_cast<s16>(0x30FB),
    static_cast<s16>(0x18F8), static_cast<s16>(0xB8E3),
    static_cast<s16>(0x6A6D), static_cast<s16>(0x8275),
    static_cast<s16>(0x7D8A), static_cast<s16>(0x9592),
    static_cast<s16>(0x471C), static_cast<s16>(0xE707),
};

inline int sign_extend_9(int value) {
  int signed9 = value & 0x1FF;
  if ((signed9 & 0x100) != 0) {
    signed9 -= 0x200;
  }
  return signed9;
}

inline int clamp_signed_sample(int value) {
  return std::clamp(sign_extend_9(value), -128, 127);
}

inline bool fmv_diagnostics_enabled() {
  return g_log_fmv_diagnostics;
}

constexpr u32 kTicksPerBlock = 448u;
constexpr size_t kDataInFifoHalfwords = 1024u / sizeof(u16);
constexpr size_t kDmaInRequestHalfwords = 32u * 2u;
constexpr u32 kMacroblockOutputDelayCycles = kTicksPerBlock * 6u;

} // namespace

void Mdec::refresh_debug_quant_stats() {
  u32 luma_sum = 0;
  u32 chroma_sum = 0;
  for (size_t i = 0; i < 64u; ++i) {
    luma_sum += quant_luma_[i];
    chroma_sum += quant_chroma_[i];
  }
  debug_stats_.quant_luma0 = quant_luma_[0];
  debug_stats_.quant_chroma0 = quant_chroma_[0];
  debug_stats_.quant_luma_avg = luma_sum / 64u;
  debug_stats_.quant_chroma_avg = chroma_sum / 64u;
}

void Mdec::reset_debug_stats() {
  debug_stats_.decode_commands = 0;
  debug_stats_.set_quant_commands = 0;
  debug_stats_.set_scale_commands = 0;
  debug_stats_.blocks_decoded = 0;
  debug_stats_.dc_only_blocks = 0;
  debug_stats_.qscale_zero_blocks = 0;
  debug_stats_.qscale_sum = 0;
  debug_stats_.qscale_max = 0;
  debug_stats_.nonzero_coeff_count = 0;
  debug_stats_.eob_markers = 0;
  debug_stats_.overflow_breaks = 0;
  debug_stats_.command_history_count = 0;
  debug_stats_.command_history_words.fill(0);
  debug_stats_.command_history_ids.fill(0);
  debug_stats_.write_history_count = 0;
  debug_stats_.write_history_words.fill(0);
  debug_stats_.write_history_expect_command.fill(0);
  debug_stats_.write_history_active_command.fill(0);
  debug_stats_.control_history_count = 0;
  debug_stats_.control_history_words.fill(0);
  refresh_debug_quant_stats();
}

void Mdec::soft_reset_state() {
  control_ = 0;
  idle_since_reset_ = true;
  command_busy_ = false;
  expect_command_word_ = true;
  command_id_ = 0;
  command_word_ = 0;
  in_words_remaining_ = 0;
  decode_halfwords_remaining_ = 0;
  in_unlimited_ = false;
  in_halfword_fifo_.clear();
  status_command_bits_ = 0;
  output_depth_ = 2;
  output_signed_ = false;
  output_set_bit15_ = false;
  output_pack_word_ = 0;
  output_pack_bytes_ = 0;
  output_word_block_id_ = 4;
  output_macroblock_seq_ = 0;
  current_output_macroblock_seq_ = 0;
  output_ready_delay_cycles_ = 0;
  out_depth_latched_ = 2;
  reset_decode_state();
  out_fifo_.clear();
  out_block_fifo_.clear();
  out_macroblock_fifo_.clear();
  pending_out_fifo_.clear();
  pending_out_block_fifo_.clear();
  pending_out_macroblock_fifo_.clear();
}

void Mdec::reset() {
  soft_reset_state();
  quant_luma_.fill(1);
  quant_chroma_.fill(1);
  // Scale table is consumed transposed by the IDCT path.
  for (size_t y = 0; y < 8u; ++y) {
    for (size_t x = 0; x < 8u; ++x) {
      scale_table_[y * 8u + x] = kDefaultScaleTable[x * 8u + y];
    }
  }
  debug_stats_ = {};
  refresh_debug_quant_stats();
}

void Mdec::begin_command(u32 value) {
  command_word_ = value;
  command_id_ = static_cast<u8>((value >> 29) & 0x7u);
  if (fmv_diagnostics_enabled()) {
    const u32 hist_index =
        debug_stats_.command_history_count % static_cast<u32>(DebugStats::kCommandHistory);
    debug_stats_.command_history_words[hist_index] = value;
    debug_stats_.command_history_ids[hist_index] = command_id_;
    ++debug_stats_.command_history_count;
  }
  status_command_bits_ = static_cast<u8>((value >> 25) & 0x0Fu);
  output_depth_ = static_cast<u8>((value >> 27) & 0x3u);
  output_signed_ = (value & (1u << 26)) != 0;
  output_set_bit15_ = (value & (1u << 25)) != 0;
  decode_halfwords_remaining_ = 0;
  reset_decode_state();
  // A fresh command resets pending output words from the previous command.
  out_fifo_.clear();
  out_block_fifo_.clear();
  out_macroblock_fifo_.clear();
  pending_out_fifo_.clear();
  pending_out_block_fifo_.clear();
  pending_out_macroblock_fifo_.clear();
  output_ready_delay_cycles_ = 0;
  output_pack_word_ = 0;
  output_pack_bytes_ = 0;

  const u32 length_param = value & 0xFFFFu;
  in_words_remaining_ = length_param;
  in_unlimited_ = false;

  switch (command_id_) {
  case 0: // No-op / Reset?
    expect_command_word_ = true;
    command_busy_ = false;
    break;
  case 1: // Decode macroblocks
    if (fmv_diagnostics_enabled()) {
      ++debug_stats_.decode_commands;
    }
    in_words_remaining_ = (value & 0xFFFFu);
    decode_halfwords_remaining_ = in_words_remaining_ * 2u;
    in_unlimited_ = false;
    command_busy_ = true;
    expect_command_word_ = false;
    out_depth_latched_ = output_depth_;
    output_pack_word_ = 0;
    output_pack_bytes_ = 0;
    break;
  case 2: // Set quant table
    if (fmv_diagnostics_enabled()) {
      ++debug_stats_.set_quant_commands;
    }
    in_words_remaining_ = (value & 0x1u) ? 32u : 16u;
    in_unlimited_ = false;
    command_busy_ = true;
    expect_command_word_ = false;
    break;
  case 3: // Set scale table
    if (fmv_diagnostics_enabled()) {
      ++debug_stats_.set_scale_commands;
    }
    in_words_remaining_ = 32u;
    in_unlimited_ = false;
    command_busy_ = true;
    expect_command_word_ = false;
    break;
  default:
    expect_command_word_ = true;
    command_busy_ = false;
    break;
  }

  if (!in_unlimited_ && in_words_remaining_ == 0 && command_id_ != 0) {
    execute_command();
    expect_command_word_ = true;
    command_busy_ = false;
  }
}

bool Mdec::start_queued_command() {
  if (!expect_command_word_ || in_halfword_fifo_.size() < 2u) {
    return false;
  }

  const u16 lo = in_halfword_fifo_.front();
  in_halfword_fifo_.pop_front();
  const u16 hi = in_halfword_fifo_.front();
  in_halfword_fifo_.pop_front();
  begin_command(static_cast<u32>(lo) | (static_cast<u32>(hi) << 16));
  return true;
}

void Mdec::complete_decode_if_ready() {
  if (command_id_ != 1 || in_unlimited_ || decode_halfwords_remaining_ != 0 ||
      !out_fifo_.empty() || !pending_out_fifo_.empty() ||
      output_ready_delay_cycles_ != 0) {
    return;
  }

  expect_command_word_ = true;
  command_busy_ = false;
  if (start_queued_command() && command_id_ == 1) {
    execute_decode();
  }
}

void Mdec::write_command(u32 value) {
  if (fmv_diagnostics_enabled()) {
    const u32 write_hist_index =
        debug_stats_.write_history_count % static_cast<u32>(DebugStats::kWriteHistory);
    debug_stats_.write_history_words[write_hist_index] = value;
    debug_stats_.write_history_expect_command[write_hist_index] =
        expect_command_word_ ? 1u : 0u;
    debug_stats_.write_history_active_command[write_hist_index] = command_id_;
    ++debug_stats_.write_history_count;
  }

  idle_since_reset_ = false;
  if (expect_command_word_ && in_halfword_fifo_.empty()) {
    begin_command(value);
    return;
  }

  const u16 lo = static_cast<u16>(value & 0xFFFFu);
  const u16 hi = static_cast<u16>(value >> 16);
  if (g_mdec_debug_swap_input_halfwords) {
    in_halfword_fifo_.push_back(hi);
    in_halfword_fifo_.push_back(lo);
  } else {
    in_halfword_fifo_.push_back(lo);
    in_halfword_fifo_.push_back(hi);
  }

  if (expect_command_word_) {
    start_queued_command();
    if (command_id_ == 1) {
      execute_decode();
    }
    return;
  }

  if (!in_unlimited_ && in_words_remaining_ > 0) {
    --in_words_remaining_;
  }

  if (command_id_ == 1) {
    execute_decode();
  }

  if (!in_unlimited_ && in_words_remaining_ == 0) {
    if (command_id_ != 1) {
      execute_command();
      expect_command_word_ = true;
      command_busy_ = false;
      start_queued_command();
      if (command_id_ == 1) {
        execute_decode();
      }
    } else {
      complete_decode_if_ready();
    }
  }
}

void Mdec::write_control(u32 value) {
  if (fmv_diagnostics_enabled()) {
    const u32 control_hist_index =
        debug_stats_.control_history_count % static_cast<u32>(DebugStats::kCommandHistory);
    debug_stats_.control_history_words[control_hist_index] = value;
    ++debug_stats_.control_history_count;
  }
  if (value & 0x80000000u) {
    soft_reset_state();
    // Reset is edge-triggered, but the same write still carries the DMA enable bits.
    control_ = value & 0x7FFFFFFFu;
    return;
  }
  control_ = value;
}

void Mdec::tick(u32 cycles) {
  output_ready_delay_cycles_ =
      (cycles >= output_ready_delay_cycles_) ? 0 : (output_ready_delay_cycles_ - cycles);
  if (output_ready_delay_cycles_ == 0) {
    publish_pending_output();
  }
}

u32 Mdec::cycles_until_event() const {
  if (output_ready_delay_cycles_ != 0) {
    return output_ready_delay_cycles_;
  }
  // A finished delay publishes on the next tick (or the next data read).
  if (!pending_out_fifo_.empty() && out_fifo_.empty()) {
    return 1;
  }
  return kNoEvent;
}

u32 Mdec::read_data() {
  publish_pending_output();
  if (out_fifo_.empty()) {
    return 0;
  }
  const u32 value = out_fifo_.front();
  out_fifo_.pop_front();
  if (!out_block_fifo_.empty()) {
    out_block_fifo_.pop_front();
  }
  if (!out_macroblock_fifo_.empty()) {
    out_macroblock_fifo_.pop_front();
  }
  if (out_fifo_.empty() && command_id_ == 1) {
    if (decode_halfwords_remaining_ == 0) {
      complete_decode_if_ready();
    } else {
      execute_decode();
      complete_decode_if_ready();
    }
  }
  return value;
}

u32 Mdec::dma_out_macroblock_seq() const {
  if (!out_macroblock_fifo_.empty()) {
    return out_macroblock_fifo_.front();
  }
  if (delayed_output_ready() && !pending_out_macroblock_fifo_.empty()) {
    return pending_out_macroblock_fifo_.front();
  }
  return current_output_macroblock_seq_;
}

u8 Mdec::dma_out_block() const {
  if (!out_block_fifo_.empty()) {
    return out_block_fifo_.front();
  }
  if (delayed_output_ready() && !pending_out_block_fifo_.empty()) {
    return pending_out_block_fifo_.front();
  }
  return current_block_;
}

u32 Mdec::read_status() const {
  u32 status = 0;
  const bool data_out_ready = !out_fifo_.empty() || delayed_output_ready();
  if (!data_out_ready) {
    status |= 1u << 31;
  }
  if (in_halfword_fifo_.size() >= kDataInFifoHalfwords) {
      status |= 1u << 30;
  }
  if (command_busy_) {
    status |= 1u << 29;
  }
  if (dma_in_request()) {
    status |= 1u << 28;
  }
  if (dma_out_request()) {
    status |= 1u << 27;
  }

  // Bits 26-23: latched depth, signed, bit15
  status |= (static_cast<u32>(status_command_bits_ & 0x0Fu) << 23);
  
  const u8 block =
      !out_block_fifo_.empty()
          ? out_block_fifo_.front()
          : ((delayed_output_ready() && !pending_out_block_fifo_.empty())
                 ? pending_out_block_fifo_.front()
                 : current_block_);
  status |= (static_cast<u32>((block + 4u) % 6u) << 16);

  if (idle_since_reset_) {
    // A console reads 0x80040000 until the first word arrives.
    return (status & ~0x0007FFFFu) | 0x00040000u;
  }
  if (!expect_command_word_) {
    const u32 remaining_words =
        (command_id_ == 1) ? ((decode_halfwords_remaining_ + 1u) / 2u)
                           : in_words_remaining_;
    if (remaining_words == 0) {
      status |= 0xFFFFu;
    } else {
      status |= ((remaining_words - 1u) & 0xFFFFu);
    }
  } else {
    status |= 0xFFFFu;
  }

  return status;
}

bool Mdec::dma_in_request() const {
  const bool dma_in_enabled = (control_ & 0x40000000u) != 0;
  if (!dma_in_enabled) {
    return false;
  }
  return (kDataInFifoHalfwords - std::min(in_halfword_fifo_.size(),
                                          kDataInFifoHalfwords)) >=
         kDmaInRequestHalfwords;
}

bool Mdec::dma_out_request() const {
  const bool dma_out_enabled = (control_ & 0x20000000u) != 0;
  return dma_out_enabled && (!out_fifo_.empty() || delayed_output_ready());
}

bool Mdec::is_active() const {
  return command_busy_ || !expect_command_word_ || !in_halfword_fifo_.empty() ||
         !out_fifo_.empty() || !pending_out_fifo_.empty();
}

void Mdec::execute_command() {
  switch (command_id_) {
  case 1:
    execute_decode();
    break;
  case 2:
    execute_set_quant_table();
    break;
  case 3:
    execute_set_scale_table();
    break;
  default:
    break;
  }
}

void Mdec::execute_set_quant_table() {
  const bool has_chroma_table = (command_word_ & 0x1u) != 0;
  const size_t target_bytes = has_chroma_table ? 128u : 64u;

  std::array<u8, 128> bytes{};
  size_t byte_count = 0;
  while (!in_halfword_fifo_.empty() && byte_count < target_bytes) {
    const u16 hw = in_halfword_fifo_.front();
    in_halfword_fifo_.pop_front();
    bytes[byte_count++] = static_cast<u8>(hw & 0xFFu);
    if (byte_count < target_bytes) {
      bytes[byte_count++] = static_cast<u8>((hw >> 8) & 0xFFu);
    }
  }

  const size_t luma_bytes = std::min<size_t>(64u, byte_count);
  for (size_t i = 0; i < luma_bytes; ++i) {
    quant_luma_[i] = bytes[i];
  }

  if (has_chroma_table && byte_count > 64u) {
    const size_t chroma_bytes = std::min<size_t>(64u, byte_count - 64u);
    for (size_t i = 0; i < chroma_bytes; ++i) {
      quant_chroma_[i] = bytes[64u + i];
    }
  }
  if (grim_fmv_ != nullptr) {
    grim_fmv_->fmv_quant_table(quant_luma_.data(), quant_luma_.size());
    if (has_chroma_table) {
      grim_fmv_->fmv_quant_table(quant_chroma_.data(), quant_chroma_.size());
    }
  }

  refresh_debug_quant_stats();
}

void Mdec::execute_set_scale_table() {
  std::array<s16, 64> values{};
  size_t entry = 0;
  while (!in_halfword_fifo_.empty() && entry < values.size()) {
    values[entry++] = static_cast<s16>(in_halfword_fifo_.front());
    in_halfword_fifo_.pop_front();
  }

  // MDEC scale table is uploaded transposed relative to this IDCT indexing.
  for (size_t y = 0; y < 8u; ++y) {
    for (size_t x = 0; x < 8u; ++x) {
      scale_table_[y * 8u + x] = values[x * 8u + y];
    }
  }
}

void Mdec::execute_decode() {
  if (!out_fifo_.empty() || !pending_out_fifo_.empty() ||
      output_ready_delay_cycles_ != 0) {
    return;
  }

  if (command_id_ != 1) {
    return;
  }
  if (decode_halfwords_remaining_ == 0) {
    complete_decode_if_ready();
    return;
  }

  const size_t needed_blocks =
      (out_depth_latched_ == 2 || out_depth_latched_ == 3) ? 6u : 1u;

  while (decode_block_index_ < needed_blocks) {
    if (!decode_next_block()) {
      if (decode_halfwords_remaining_ == 0 && in_halfword_fifo_.empty()) {
        reset_decode_state();
      }
      return;
    }
  }

  if (grim_fmv_ != nullptr) {
    grim_fmv_->fmv_blocks(decode_blocks_[0].data(), needed_blocks);
  }
  if (out_depth_latched_ == 2 || out_depth_latched_ == 3) {
    if (g_mdec_debug_compare_macroblocks) {
      compare_colored_macroblock(debug_current_macroblock_input_);
    }
    emit_colored_macroblock(decode_blocks_[0], decode_blocks_[1],
                            decode_blocks_[2], decode_blocks_[3],
                            decode_blocks_[4], decode_blocks_[5]);
  } else {
    emit_monochrome_macroblock(decode_blocks_[0]);
  }
  if (grim_fmv_ != nullptr) {
    for (u32 &word : out_fifo_) {
      word = grim_fmv_->fmv_output_word(word);
    }
  }

  pending_out_fifo_.swap(out_fifo_);
  pending_out_block_fifo_.swap(out_block_fifo_);
  pending_out_macroblock_fifo_.swap(out_macroblock_fifo_);
  output_ready_delay_cycles_ = kMacroblockOutputDelayCycles;
  reset_decode_state();
}

void Mdec::reset_decode_state() {
  decode_block_index_ = 0;
  current_coefficient_ = 64;
  current_q_scale_ = 0;
  current_block_ = (out_depth_latched_ == 2 || out_depth_latched_ == 3) ? 4 : 0;
  debug_current_macroblock_input_.clear();
  fmv_macroblock_started_ = false;
  for (Block &block : decode_blocks_) {
    block.fill(0);
  }
}

bool Mdec::decode_next_block() {
  const bool colored = (out_depth_latched_ == 2 || out_depth_latched_ == 3);
  if (colored) {
    static constexpr std::array<u8, 6> kStatusBlockOrder = {4, 5, 0, 1, 2, 3};
    current_block_ = kStatusBlockOrder[decode_block_index_];
  } else {
    current_block_ = 0;
  }

  const bool chroma_block = colored && decode_block_index_ < 2u;
  Block &block = decode_blocks_[decode_block_index_];
  if (!decode_rle_block(block, chroma_block ? quant_chroma_ : quant_luma_)) {
    return false;
  }

  Block spatial{};
  idct(block, spatial);
  block = spatial;

  ++decode_block_index_;
  current_coefficient_ = 64;

  if (fmv_diagnostics_enabled()) {
    ++debug_stats_.blocks_decoded;
  }
  return true;
}

u16 Mdec::pop_decode_halfword() {
  u16 value = in_halfword_fifo_.front();
  in_halfword_fifo_.pop_front();
  if (grim_fmv_ != nullptr) {
    if (!fmv_macroblock_started_) {
      fmv_macroblock_started_ = true;
      grim_fmv_->fmv_begin_macroblock();
    }
    value = grim_fmv_->fmv_coefficient(value);
  }
  if (g_mdec_debug_compare_macroblocks) {
    debug_current_macroblock_input_.push_back(value);
  }
  if (decode_halfwords_remaining_ > 0) {
    --decode_halfwords_remaining_;
  }
  return value;
}

bool Mdec::decode_rle_block(Block &block,
                            const std::array<u8, kBlockSize> &quant_table) {
  if (current_coefficient_ == 64) {
    block.fill(0);

    u16 first = 0;
    for (;;) {
      if (in_halfword_fifo_.empty() || decode_halfwords_remaining_ == 0) {
        return false;
      }
      first = pop_decode_halfword();
      if (first != 0xFE00u) {
        break;
      }
      if (fmv_diagnostics_enabled()) {
        ++debug_stats_.eob_markers;
      }
    }

    current_coefficient_ = 0;
    current_q_scale_ = (first >> 10) & 0x3Fu;
    u32 nonzero_coeffs = 0;
    bool has_nonzero_ac = false;

    const int level = sign_extend_10(first);
    const int bias = level ? ((level < 0) ? 8 : -8) : 0;
    const int coeff = (current_q_scale_ == 0)
                          ? (level << 5)
                          : ((level * static_cast<int>(quant_table[0]) << 4) + bias);
    block[(current_q_scale_ == 0) ? 0 : kZigZag[0]] =
        std::clamp(coeff, -0x4000, 0x3FFF);
    if (block[(current_q_scale_ == 0) ? 0 : kZigZag[0]] != 0) {
      ++nonzero_coeffs;
    }
    if (fmv_diagnostics_enabled()) {
      debug_stats_.qscale_sum += static_cast<u64>(current_q_scale_);
      debug_stats_.qscale_max =
          std::max<u32>(debug_stats_.qscale_max, current_q_scale_);
      if (current_q_scale_ == 0) {
        ++debug_stats_.qscale_zero_blocks;
      }
    }

    while (!in_halfword_fifo_.empty() && decode_halfwords_remaining_ > 0) {
      const u16 word = pop_decode_halfword();
      current_coefficient_ += ((word >> 10) + 1u);
      if (current_coefficient_ < 64u) {
        const int level = sign_extend_10(word);
        const int scale =
            static_cast<int>(current_q_scale_) *
            static_cast<int>(quant_table[current_coefficient_]);
        const int bias = level ? ((level < 0) ? 8 : -8) : 0;
        const int coeff =
            (scale == 0) ? (level << 5) : ((((level * scale) >> 3) << 4) + bias);
        const u32 out_index =
            (current_q_scale_ == 0) ? current_coefficient_
                                    : kZigZag[current_coefficient_];
        block[out_index] = std::clamp(coeff, -0x4000, 0x3FFF);
        if (block[out_index] != 0) {
          has_nonzero_ac = true;
          ++nonzero_coeffs;
        }
      }

      if (current_coefficient_ >= 63u) {
        current_coefficient_ = 64;
        if (fmv_diagnostics_enabled()) {
          if (!has_nonzero_ac) {
            ++debug_stats_.dc_only_blocks;
          }
          debug_stats_.nonzero_coeff_count += static_cast<u64>(nonzero_coeffs);
        }
        return true;
      }
    }

    return false;
  }

  while (!in_halfword_fifo_.empty() && decode_halfwords_remaining_ > 0) {
    const u16 word = pop_decode_halfword();
    current_coefficient_ += ((word >> 10) + 1u);
    if (current_coefficient_ < 64u) {
      const int level = sign_extend_10(word);
      const int scale =
          static_cast<int>(current_q_scale_) *
          static_cast<int>(quant_table[current_coefficient_]);
      const int bias = level ? ((level < 0) ? 8 : -8) : 0;
      const int coeff =
          (scale == 0) ? (level << 5) : ((((level * scale) >> 3) << 4) + bias);
      block[(current_q_scale_ == 0) ? current_coefficient_
                                    : kZigZag[current_coefficient_]] =
          std::clamp(coeff, -0x4000, 0x3FFF);
    }

    if (current_coefficient_ >= 63u) {
      current_coefficient_ = 64;
      return true;
    }
  }

  return false;
}

bool Mdec::scan_block(size_t &cursor, size_t limit) const {
  u16 first = 0;
  for (;;) {
    if (cursor >= limit) {
      return false;
    }
    first = in_halfword_fifo_[cursor++];
    if (first != 0xFE00u) {
      break;
    }
  }

  int k = 0;
  while (true) {
    if (cursor >= limit) {
      return false;
    }
    const u16 word = in_halfword_fifo_[cursor++];
    k += static_cast<int>((word >> 10) & 0x3Fu) + 1;
    if (k >= 63) {
      return true;
    }
  }
}

bool Mdec::scan_macroblock(size_t block_count, size_t limit,
                           size_t &consumed_halfwords) const {
  size_t cursor = 0;
  for (size_t block = 0; block < block_count; ++block) {
    if (!scan_block(cursor, limit)) {
      return false;
    }
  }
  consumed_halfwords = cursor;
  return true;
}

bool Mdec::decode_block(Block &block, const std::array<u8, kBlockSize> &quant_table,
                        size_t &cursor, size_t limit) {
  block.fill(0);

  u16 first = 0;
  for (;;) {
    if (cursor >= limit) {
      return false;
    }
    first = in_halfword_fifo_[cursor++];
    if (first != 0xFE00u) {
      break;
    }
    if (fmv_diagnostics_enabled()) {
      ++debug_stats_.eob_markers;
    }
  }

  const int q_scale = static_cast<int>((first >> 10) & 0x3Fu);
  int k = 0;
  bool has_nonzero_ac = false;
  u32 nonzero_coeffs = 0;

  auto dequantize = [&](u16 word, int index, bool is_first) {
    const int level = sign_extend_10(word);
    const int bias = level ? ((level < 0) ? 8 : -8) : 0;
    if (is_first) {
      const int coeff =
          (q_scale == 0) ? (level << 5)
                         : ((level * static_cast<int>(quant_table[0]) << 4) + bias);
      return std::clamp(coeff, -0x4000, 0x3FFF);
    }

    const int scale = q_scale * static_cast<int>(quant_table[index]);
    const int coeff =
        (scale == 0) ? (level << 5)
                     : ((((level * scale) >> 3) << 4) + bias);
    return std::clamp(coeff, -0x4000, 0x3FFF);
  };

  // q_scale==0 uses linear coefficient placement (no zigzag remap).
  const int dc = dequantize(first, 0, true);
  block[(q_scale == 0) ? 0 : kZigZag[0]] = dc;
  if (dc != 0) {
    ++nonzero_coeffs;
  }

  while (true) {
    if (cursor >= limit) {
      return false; // Need more data for EOB
    }
    const u16 word = in_halfword_fifo_[cursor++];

    k += static_cast<int>((word >> 10) & 0x3Fu) + 1;
    if (k < 64) {
      const int coeff = dequantize(word, k, false);
      block[(q_scale == 0) ? k : kZigZag[k]] = coeff;
      if (coeff != 0) {
        has_nonzero_ac = true;
        ++nonzero_coeffs;
      }
    }

    if (k >= 63) {
      break;
    }
  }

  Block spatial{};
  idct(block, spatial);
  block = spatial;

  if (fmv_diagnostics_enabled()) {
    ++debug_stats_.blocks_decoded;
    if (!has_nonzero_ac) {
      ++debug_stats_.dc_only_blocks;
    }
    if (q_scale == 0) {
      ++debug_stats_.qscale_zero_blocks;
    }
    debug_stats_.qscale_sum += static_cast<u64>(q_scale);
    debug_stats_.qscale_max = std::max<u32>(debug_stats_.qscale_max,
                                            static_cast<u32>(q_scale));
    debug_stats_.nonzero_coeff_count += static_cast<u64>(nonzero_coeffs);
  }
  return true;
}

void Mdec::idct(const Block &coeffs, Block &pixels) const {
  auto idct_row = [&](const int *row, const s16 *matrix_row) {
    s64 sum = 0;
    for (u32 i = 0; i < 8u; ++i) {
      sum += static_cast<s64>(row[i]) * static_cast<s32>(matrix_row[i]);
    }
    return static_cast<int>((sum + 0x20000LL) >> 18);
  };

  std::array<int, 64> temp{};
  for (u32 x = 0; x < 8u; ++x) {
    int row[8]{};
    for (u32 i = 0; i < 8u; ++i) {
      row[i] = coeffs[x * 8u + i];
    }
    for (u32 y = 0; y < 8u; ++y) {
      temp[y * 8u + x] = idct_row(row, &scale_table_[y * 8u]);
    }
  }

  for (u32 x = 0; x < 8u; ++x) {
    for (u32 y = 0; y < 8u; ++y) {
      const int sum = idct_row(&temp[x * 8u], &scale_table_[y * 8u]);
      pixels[x * 8u + y] = clamp_signed_sample(sum);
    }
  }
}

void Mdec::compare_colored_macroblock(const std::vector<u16> &input) {
  const u64 compare_count = debug_compare_.macroblocks_compared + 1u;

  DebugCompare probe{};
  probe.captured = true;
  probe.color_macroblock = true;
  probe.macroblocks_compared = compare_count;
  probe.input_halfword_count = static_cast<u32>(input.size());
  const size_t input_sample_count =
      std::min(input.size(), DebugCompare::kInputSampleHalfwords);
  for (size_t i = 0; i < input_sample_count; ++i) {
    probe.input_halfwords[i] = input[i];
  }

  MacroblockBlocks current_coeffs{};
  MacroblockBlocks current_pixels{};
  MacroblockBlocks reference_coeffs{};
  MacroblockBlocks reference_pixels{};
  std::array<u8, DebugCompare::kBlocksPerMacroblock> current_qscales{};
  std::array<u8, DebugCompare::kBlocksPerMacroblock> reference_qscales{};

  if (!decode_colored_macroblock_variant(input, DecodeVariant::Current,
                                         current_coeffs, current_pixels,
                                         current_qscales) ||
      !decode_colored_macroblock_variant(input, DecodeVariant::Reference,
                                         reference_coeffs, reference_pixels,
                                         reference_qscales)) {
    debug_compare_ = probe;
    return;
  }

  probe.qscales = current_qscales;

  for (size_t block = 0; block < DebugCompare::kBlocksPerMacroblock; ++block) {
    for (size_t i = 0; i < kBlockSize; ++i) {
      if (current_coeffs[block][i] != reference_coeffs[block][i]) {
        probe.stage = DebugCompare::Stage::Coeff;
        probe.mismatch_block = static_cast<u8>(block);
        probe.mismatch_index = static_cast<u8>(i);
        probe.current_value = current_coeffs[block][i];
        probe.reference_value = reference_coeffs[block][i];
        debug_compare_ = probe;
        return;
      }
    }
  }

  for (size_t block = 0; block < DebugCompare::kBlocksPerMacroblock; ++block) {
    for (size_t i = 0; i < kBlockSize; ++i) {
      if (current_pixels[block][i] != reference_pixels[block][i]) {
        probe.stage = DebugCompare::Stage::Idct;
        probe.mismatch_block = static_cast<u8>(block);
        probe.mismatch_index = static_cast<u8>(i);
        probe.current_value = current_pixels[block][i];
        probe.reference_value = reference_pixels[block][i];
        debug_compare_ = probe;
        return;
      }
    }
  }

  MacroblockRgb current_rgb{};
  MacroblockRgb reference_rgb{};
  build_macroblock_rgb(current_pixels, current_rgb);
  build_macroblock_rgb(reference_pixels, reference_rgb);

  std::vector<u32> current_words;
  std::vector<u32> reference_words;
  pack_macroblock_words(current_rgb, DecodeVariant::Current, current_words);
  pack_macroblock_words(reference_rgb, DecodeVariant::Reference,
                        reference_words);

  const size_t word_count = std::min(current_words.size(), reference_words.size());
  for (size_t i = 0; i < word_count; ++i) {
    if (current_words[i] != reference_words[i]) {
      probe.stage = DebugCompare::Stage::Rgb;
      probe.mismatch_block = static_cast<u8>(i / 48u);
      probe.mismatch_index = static_cast<u8>(i & 0xFFu);
      probe.current_value = static_cast<s32>(current_words[i]);
      probe.reference_value = static_cast<s32>(reference_words[i]);
      debug_compare_ = probe;
      return;
    }
  }

  if (current_words.size() != reference_words.size()) {
    probe.stage = DebugCompare::Stage::Rgb;
    probe.mismatch_block = 0xFEu;
    probe.mismatch_index = 0u;
    probe.current_value = static_cast<s32>(current_words.size());
    probe.reference_value = static_cast<s32>(reference_words.size());
    debug_compare_ = probe;
    return;
  }

  probe.stage = DebugCompare::Stage::Match;
  debug_compare_ = probe;
}

bool Mdec::decode_colored_macroblock_variant(
    const std::vector<u16> &input, DecodeVariant variant,
    MacroblockBlocks &coeff_blocks, MacroblockBlocks &pixel_blocks,
    std::array<u8, DebugCompare::kBlocksPerMacroblock> &qscales) const {
  size_t cursor = 0;
  if (!decode_block_variant(input, cursor, quant_chroma_, variant,
                            coeff_blocks[0], pixel_blocks[0], qscales[0])) {
    return false;
  }
  if (!decode_block_variant(input, cursor, quant_chroma_, variant,
                            coeff_blocks[1], pixel_blocks[1], qscales[1])) {
    return false;
  }
  if (!decode_block_variant(input, cursor, quant_luma_, variant,
                            coeff_blocks[2], pixel_blocks[2], qscales[2])) {
    return false;
  }
  if (!decode_block_variant(input, cursor, quant_luma_, variant,
                            coeff_blocks[3], pixel_blocks[3], qscales[3])) {
    return false;
  }
  if (!decode_block_variant(input, cursor, quant_luma_, variant,
                            coeff_blocks[4], pixel_blocks[4], qscales[4])) {
    return false;
  }
  if (!decode_block_variant(input, cursor, quant_luma_, variant,
                            coeff_blocks[5], pixel_blocks[5], qscales[5])) {
    return false;
  }
  return true;
}

bool Mdec::decode_block_variant(const std::vector<u16> &input, size_t &cursor,
                                const std::array<u8, kBlockSize> &quant_table,
                                DecodeVariant variant, Block &coeffs,
                                Block &pixels, u8 &q_scale) const {
  coeffs.fill(0);
  pixels.fill(0);

  u16 first = 0;
  for (;;) {
    if (cursor >= input.size()) {
      return false;
    }
    first = input[cursor++];
    if (first != 0xFE00u) {
      break;
    }
  }

  const int q_scale_value =
      (variant == DecodeVariant::Reference)
          ? static_cast<int>(first >> 10)
          : static_cast<int>((first >> 10) & 0x3Fu);
  q_scale = static_cast<u8>(q_scale_value & 0x3Fu);
  int k = 0;

  auto dequantize = [&](u16 word, int index, bool is_first) {
    const int level = sign_extend_10(word);
    const int bias = level ? ((level < 0) ? 8 : -8) : 0;
    if (is_first) {
      const int coeff =
          (q_scale_value == 0)
              ? (level << 5)
              : ((level * static_cast<int>(quant_table[0]) << 4) + bias);
      return std::clamp(coeff, -0x4000, 0x3FFF);
    }

    const int scale = q_scale_value * static_cast<int>(quant_table[index]);
    const int coeff =
        (scale == 0) ? (level << 5)
                     : ((((level * scale) >> 3) << 4) + bias);
    return std::clamp(coeff, -0x4000, 0x3FFF);
  };

  coeffs[(q_scale_value == 0) ? 0 : kZigZag[0]] = dequantize(first, 0, true);

  while (true) {
    if (cursor >= input.size()) {
      return false;
    }
    const u16 word = input[cursor++];
    k += static_cast<int>((word >> 10) & 0x3Fu) + 1;
    if (k < 64) {
      coeffs[(q_scale_value == 0) ? k : kZigZag[k]] =
          dequantize(word, k, false);
    }
    if (k >= 63) {
      break;
    }
  }

  idct_variant(coeffs, pixels, variant);
  return true;
}

void Mdec::idct_variant(const Block &coeffs, Block &pixels,
                        DecodeVariant variant) const {
  if (variant == DecodeVariant::Current) {
    idct(coeffs, pixels);
    return;
  }

  auto idct_row = [&](const int *row, const s16 *matrix_row) {
    s64 sum = 0;
    for (u32 i = 0; i < 8u; ++i) {
      sum += static_cast<s64>(row[i]) * static_cast<s32>(matrix_row[i]);
    }
    return static_cast<int>((sum + 0x20000LL) >> 18);
  };

  std::array<int, 64> temp{};
  for (u32 x = 0; x < 8u; ++x) {
    int row[8]{};
    for (u32 i = 0; i < 8u; ++i) {
      row[i] = coeffs[x * 8u + i];
    }
    for (u32 y = 0; y < 8u; ++y) {
      temp[y * 8u + x] = idct_row(row, &scale_table_[y * 8u]);
    }
  }

  for (u32 x = 0; x < 8u; ++x) {
    for (u32 y = 0; y < 8u; ++y) {
      const int sum = idct_row(&temp[x * 8u], &scale_table_[y * 8u]);
      pixels[x * 8u + y] = clamp_signed_sample(sum);
    }
  }
}

void Mdec::build_macroblock_rgb(const MacroblockBlocks &pixel_blocks,
                                MacroblockRgb &rgb_out) const {
  const Block &cr = pixel_blocks[0];
  const Block &cb = pixel_blocks[1];
  const std::array<const Block *, 4> y_blocks = {
      &pixel_blocks[2], &pixel_blocks[3], &pixel_blocks[4], &pixel_blocks[5]};

  rgb_out.fill(0);
  for (int block = 0; block < 4; ++block) {
    const int bx = (block & 1) * 8;
    const int by = (block & 2) * 4;
    const Block &y_block = *y_blocks[static_cast<size_t>(block)];
    for (int y = 0; y < 8; ++y) {
      for (int x = 0; x < 8; ++x) {
        const int yy = y_block[y * 8 + x];
        const int cx = (bx + x) >> 1;
        const int cy = (by + y) >> 1;
        const int crv = cr[cy * 8 + cx];
        const int cbv = cb[cy * 8 + cx];
        const auto rgb = ycbcr_to_rgb_components(yy, cbv, crv);

        rgb_out[static_cast<size_t>((by + y) * 16 + (bx + x))] =
            static_cast<u32>(encode_component(rgb[0])) |
            (static_cast<u32>(encode_component(rgb[1])) << 8) |
            (static_cast<u32>(encode_component(rgb[2])) << 16);
      }
    }
  }
}

void Mdec::pack_macroblock_words(const MacroblockRgb &rgb, DecodeVariant variant,
                                 std::vector<u32> &words_out) const {
  words_out.clear();
  (void)variant;

  if (out_depth_latched_ == 3u) {
    const auto to15 = [&](u32 color) {
      const auto to5 = [](u32 component) {
        return std::min<u32>(((component + 4u) >> 3), 0x1Fu);
      };
      return static_cast<u16>(
          to5(color & 0xFFu) | (to5((color >> 8) & 0xFFu) << 5) |
          (to5((color >> 16) & 0xFFu) << 10) |
          (output_set_bit15_ ? 0x8000u : 0u));
    };

    for (size_t i = 0; i + 1u < rgb.size(); i += 2u) {
      const u16 p0 = to15(rgb[i]);
      const u16 p1 = to15(rgb[i + 1u]);
      words_out.push_back(static_cast<u32>(p0) |
                          (static_cast<u32>(p1) << 16));
    }
    return;
  }

  u32 word = 0;
  u32 byte_index = 0;
  for (u32 color : rgb) {
    for (u32 shift = 0; shift < 24u; shift += 8u) {
      word |= ((color >> shift) & 0xFFu) << (byte_index * 8u);
      ++byte_index;
      if (byte_index == 4u) {
        words_out.push_back(word);
        word = 0;
        byte_index = 0;
      }
    }
  }
  if (byte_index != 0u) {
    words_out.push_back(word);
  }
}

u8 Mdec::encode_component(int value) const {
  // MDEC color/mono output is based on signed 8-bit components.
  // Unsigned mode is that signed result biased by +128 (aka xor 0x80).
  const int signed_clamped = std::clamp(value, -128, 127);
  if (output_signed_) {
    return static_cast<u8>(static_cast<s8>(signed_clamped));
  }
  return static_cast<u8>(signed_clamped + 128);
}

u16 Mdec::encode_rgb15(int r, int g, int b) const {
  // Reduced to 5 bits by rounding, not truncation.
  const auto to5 = [this](int value) {
    const int rounded = std::min((std::clamp(value, -128, 127) + 4) >> 3, 15);
    return static_cast<u16>((output_signed_ ? rounded : rounded + 16) & 0x1F);
  };
  const u16 bit15 = output_set_bit15_ ? 0x8000u : 0u;
  return static_cast<u16>(to5(r) | (to5(g) << 5) | (to5(b) << 10) | bit15);
}

void Mdec::emit_colored_macroblock(const Block &cr, const Block &cb,
                                   const Block &y1, const Block &y2,
                                   const Block &y3, const Block &y4) {
  const std::array<const Block *, 4> y_blocks = {&y1, &y2, &y3, &y4};
  const std::array<bool, 4> block_enabled = {
      (g_mdec_debug_color_block_mask & 0x1u) != 0u,
      (g_mdec_debug_color_block_mask & 0x2u) != 0u,
      (g_mdec_debug_color_block_mask & 0x4u) != 0u,
      (g_mdec_debug_color_block_mask & 0x8u) != 0u,
  };
  const bool disable_luma = g_mdec_debug_disable_luma;
  const bool disable_chroma = g_mdec_debug_disable_chroma;
  output_word_block_id_ = 4;
  current_output_macroblock_seq_ = output_macroblock_seq_++;

  if (out_depth_latched_ == 3) {
    bool have_low = false;
    u16 low_pixel = 0;
    for (int py = 0; py < 16; ++py) {
      const int block_row = (py >> 3) << 1;
      const int local_y = py & 7;
      const int chroma_row = (py >> 1) * 8;
      for (int px = 0; px < 16; ++px) {
        const int block = block_row | (px >> 3);
        const Block &y_block = *y_blocks[static_cast<size_t>(block)];
        const bool enabled = block_enabled[static_cast<size_t>(block)];
        const int local_x = px & 7;
        const int yy =
            (!enabled || disable_luma) ? 0 : y_block[local_y * 8 + local_x];
        const int chroma_index = chroma_row + (px >> 1);
        const int crv = (!enabled || disable_chroma) ? 0 : cr[chroma_index];
        const int cbv = (!enabled || disable_chroma) ? 0 : cb[chroma_index];
        const auto rgb = ycbcr_to_rgb_components(yy, cbv, crv);
        const u16 rgb15 = encode_rgb15(rgb[0], rgb[1], rgb[2]);
        if (!have_low) {
          low_pixel = rgb15;
          have_low = true;
        } else {
          push_output_word(static_cast<u32>(low_pixel) |
                           (static_cast<u32>(rgb15) << 16));
          have_low = false;
        }
      }
    }
    return;
  }

  for (int py = 0; py < 16; ++py) {
    const int block_row = (py >> 3) << 1;
    const int local_y = py & 7;
    const int chroma_row = (py >> 1) * 8;
    for (int px = 0; px < 16; ++px) {
      const int block = block_row | (px >> 3);
      const Block &y_block = *y_blocks[static_cast<size_t>(block)];
      const bool enabled = block_enabled[static_cast<size_t>(block)];
      const int local_x = px & 7;
      const int yy =
          (!enabled || disable_luma) ? 0 : y_block[local_y * 8 + local_x];
      const int chroma_index = chroma_row + (px >> 1);
      const int crv = (!enabled || disable_chroma) ? 0 : cr[chroma_index];
      const int cbv = (!enabled || disable_chroma) ? 0 : cb[chroma_index];
      const auto rgb = ycbcr_to_rgb_components(yy, cbv, crv);
      push_output_byte(encode_component(rgb[0]));
      push_output_byte(encode_component(rgb[1]));
      push_output_byte(encode_component(rgb[2]));
    }
  }
}

std::array<int, 3> Mdec::ycbcr_to_rgb_components(int y, int cb, int cr) {
  const int r =
      std::clamp(sign_extend_9(y + (((359 * cr) + 0x80) >> 8)), -128, 127);
  const int g = std::clamp(
      sign_extend_9(y + ((((-88 * cb) & ~0x1F) + ((-183 * cr) & ~0x07) + 0x80) >>
                         8)),
      -128, 127);
  const int b =
      std::clamp(sign_extend_9(y + (((454 * cb) + 0x80) >> 8)), -128, 127);
  return {r, g, b};
}

void Mdec::emit_monochrome_macroblock(const Block &y) {
  output_word_block_id_ = 4;
  current_output_macroblock_seq_ = output_macroblock_seq_++;
  if (out_depth_latched_ == 0) { // 4-bit monochrome
    for (size_t i = 0; i < y.size(); i += 2) {
      const int y0 = g_mdec_debug_disable_luma ? 0 : y[i];
      const int y1 = g_mdec_debug_disable_luma ? 0 : y[i + 1];
      const u8 lo = static_cast<u8>(encode_component(std::min(y0 + 8, 127)) >> 4);
      const u8 hi = static_cast<u8>(encode_component(std::min(y1 + 8, 127)) & 0xF0u);
      push_output_byte(static_cast<u8>(lo | hi));
    }
    return;
  }

  for (int value : y) {
    const int yy = g_mdec_debug_disable_luma ? 0 : value;
    if (out_depth_latched_ == 3) {
      const u16 rgb15 = encode_rgb15(yy, yy, yy);
      push_output_byte(static_cast<u8>(rgb15 & 0xFFu));
      push_output_byte(static_cast<u8>(rgb15 >> 8));
    } else { // 8-bit monochrome (Depth 1)
      push_output_byte(encode_component(yy));
    }
  }
}

void Mdec::push_output_word(u32 value) {
  out_fifo_.push_back(value);
  out_block_fifo_.push_back(output_word_block_id_);
  out_macroblock_fifo_.push_back(current_output_macroblock_seq_);
}

void Mdec::push_output_byte(u8 value) {
  if (g_mdec_debug_force_solid_output) {
    value = 0x80u;
  }
  output_pack_word_ |= static_cast<u32>(value) << (output_pack_bytes_ * 8);
  ++output_pack_bytes_;
  if (output_pack_bytes_ == 4) {
    push_output_word(output_pack_word_);
    output_pack_word_ = 0;
    output_pack_bytes_ = 0;
  }
}

bool Mdec::delayed_output_ready() const {
  return output_ready_delay_cycles_ == 0 && !pending_out_fifo_.empty();
}

void Mdec::publish_pending_output() {
  if (!delayed_output_ready() || !out_fifo_.empty()) {
    return;
  }
  out_fifo_.swap(pending_out_fifo_);
  out_block_fifo_.swap(pending_out_block_fifo_);
  out_macroblock_fifo_.swap(pending_out_macroblock_fifo_);
}

int Mdec::sign_extend_10(u16 value) {
  int result = static_cast<int>(value & 0x03FFu);
  if ((result & 0x0200) != 0) {
    result -= 0x0400;
  }
  return result;
}

int Mdec::clamp_s11(int value) {
  return std::clamp(value, -1024, 1023);
}

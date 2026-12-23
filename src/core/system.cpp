#include "system.h"
#include "grim_genome.h"
#include "input_recorder.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <limits>

namespace {
    constexpr u32 kMainRamMirrorWindow = 0x00800000u;
    constexpr u32 kExpansion1Base = 0x1F000000u;
    constexpr u32 kUnmappedHighPhysicalBase = 0x20000000u;
    constexpr u32 kRamWatchStart = 0x000479D0u;
    constexpr u32 kRamWatchEnd = 0x00047A10u;
    constexpr u32 kRamWatchWord0 = 0x000479D0u;
    constexpr u32 kRamWatchLogLimit = 64u;
    constexpr u32 kRr4SourceWatchStart = 0x001A8E40u;
    constexpr u32 kRr4SourceWatchEnd = 0x001A8EC0u;
    constexpr u32 kRr4StrHeaderWatchStart = 0x00141BF4u;
    constexpr u32 kRr4StrHeaderWatchEnd = 0x00141C14u;
    constexpr u32 kRr4StateWatchStart = 0x00110400u;
    constexpr u32 kRr4StateWatchEnd = 0x00110480u;
    constexpr u32 kRr4WaitObjectWatchStart = 0x001281C0u;
    constexpr u32 kRr4WaitObjectWatchEnd = 0x00128210u;

    struct BusWarnLimiter {
        u32 last_addr = 0xFFFFFFFFu;
        u64 suppressed = 0;
        u64 total = 0;
    };

    u32 mapped_main_ram_size_from_reg(u32 ram_size_reg) {
        const u32 memory_window = (ram_size_reg >> 9) & 0x7u;
        switch (memory_window) {
        case 5: // 8MB memory
        case 7:
            return psx::RAM_MAX_SIZE;
        case 4: // 2MB memory + 6MB unmapped
        default:
            return psx::RAM_SIZE;
        }
    }

    bool is_unmapped_physical(u32 phys, u32 mapped_main_ram_size) {
        if (phys >= kUnmappedHighPhysicalBase) return true;
        if (phys >= mapped_main_ram_size && phys < kMainRamMirrorWindow) return true;
        if (phys >= kMainRamMirrorWindow && phys < kExpansion1Base) return true;
        if (phys >= 0x1F803000u && phys < 0x1FC00000u) return true;
        if (phys >= 0x1FC80000u && phys < kUnmappedHighPhysicalBase) return true;
        return false;
    }

    bool map_main_ram_address(u32 addr, u32 phys, u32 mapped_main_ram_size, u32& ram_addr) {
        if (phys < mapped_main_ram_size) {
            // The RAM_SIZE register controls which parts of the 8MB RAM window
            // respond, but the stock PS1 still has 2MB of physical RAM. Upper
            // mirrors must alias that 2MB so CPU-side stack/data writes match
            // what DMA sees through its 24-bit address register.
            ram_addr = phys & (psx::RAM_SIZE - 1u);
            return true;
        }

        return false;
    }
void log_unhandled_bus_read(BusWarnLimiter& limiter, const char* width,
        u32 phys, bool io_space) {
        ++limiter.total;
        if (phys == limiter.last_addr) {
            ++limiter.suppressed;
            if (limiter.suppressed <= 3 ||
                (limiter.suppressed % 256u) == 0u) {
                if (io_space) {
                    LOG_WARN("BUS: Unhandled %s at I/O 0x%08X (repeat=%llu total=%llu)",
                        width, phys,
                        static_cast<unsigned long long>(limiter.suppressed),
                        static_cast<unsigned long long>(limiter.total));
                }
                else {
                    LOG_WARN("BUS: Unhandled %s at 0x%08X (repeat=%llu total=%llu)",
                        width, phys,
                        static_cast<unsigned long long>(limiter.suppressed),
                        static_cast<unsigned long long>(limiter.total));
                }
            }
            return;
        }

        if (limiter.suppressed > 3) {
            LOG_WARN("BUS: Previous unhandled read at 0x%08X repeated %llu times",
                limiter.last_addr,
                static_cast<unsigned long long>(limiter.suppressed));
        }

        limiter.last_addr = phys;
        limiter.suppressed = 0;
        if (io_space) {
            LOG_WARN("BUS: Unhandled %s at I/O 0x%08X (total=%llu)",
                width, phys, static_cast<unsigned long long>(limiter.total));
        }
        else {
            LOG_WARN("BUS: Unhandled %s at 0x%08X (total=%llu)",
                width, phys, static_cast<unsigned long long>(limiter.total));
        }
    }

    void log_ram_size_access(const char* op, u32 value, u32 pc, u32 sp, u32 ra) {
        static u32 count = 0;
        if (count >= 16u) {
            return;
        }
        ++count;
        LOG_WARN(
            "BUS: RAM_SIZE %s val=0x%08X pc=0x%08X sp=0x%08X ra=0x%08X",
            op, value, pc, sp, ra);
    }

    void maybe_log_rr4_str_header_read(u32 addr, u32 value, u8 size, u32 pc,
        u64 cycle, bool from_dma) {
        if (!g_log_fmv_diagnostics || from_dma) {
            return;
        }
        if (addr < kRr4StrHeaderWatchStart || addr >= kRr4StrHeaderWatchEnd) {
            return;
        }
        static u32 count = 0;
        if (count >= 256u) {
            return;
        }
        ++count;
        LOG_INFO(
            "BUS: RR4 STR header R%u addr=0x%08X val=0x%08X pc=0x%08X cyc=%llu",
            static_cast<unsigned>(size), addr, value, pc,
            static_cast<unsigned long long>(cycle));
    }

    // PSX-SPX vertical refresh rates (native region clock):
    // NTSC interlaced     ~59.940 Hz
    // NTSC non-interlaced ~59.826 Hz
    // PAL  interlaced     ~50.000 Hz
    // PAL  non-interlaced ~49.761 Hz
    constexpr double kNtscInterlacedFps = 60000.0 / 1001.0;
    constexpr double kNtscProgressiveFps = 59.826;
    constexpr double kPalInterlacedFps = 50.0;
    constexpr double kPalProgressiveFps = 49.761;

    bool is_menu_idle_pc(u32 pc) {
        return ((pc >= 0x80059D00 && pc <= 0x80059FFF) ||
            (pc >= 0xA0059D00 && pc <= 0xA0059FFF) ||
            (pc >= 0x8003D700 && pc <= 0x8003D8FF) ||
            (pc >= 0xA003D700 && pc <= 0xA003D8FF));
    }

    bool is_bios_rom_pc(u32 pc) {
        return (pc >= 0xBFC00000 && pc < 0xBFC80000);
    }

    bool is_bios_ram_pc(u32 pc) {
        return ((pc >= 0x80000000 && pc < 0x80080000) ||
            (pc >= 0xA0000000 && pc < 0xA0080000));
    }

    bool is_non_bios_pc(u32 pc) { return !is_bios_rom_pc(pc) && !is_bios_ram_pc(pc); }

    bool probe_contains_addr(u32 base, u32 size_bytes, u32 addr) {
        if (size_bytes == 0) {
            return false;
        }
        const u32 start = base & 0x001FFFFFu;
        const u32 end = start + size_bytes;
        return (addr >= start) && (addr < end);
    }

    System::RamReaperConfig sanitize_ram_reaper_config(
        const System::RamReaperConfig& input) {
        System::RamReaperConfig cfg = input;
        const u32 max_ram_off = psx::RAM_SIZE - 1u;
        cfg.range_start = std::min(cfg.range_start, max_ram_off);
        cfg.range_end = std::min(cfg.range_end, max_ram_off);
        cfg.writes_per_frame = std::min(cfg.writes_per_frame, psx::RAM_SIZE);
        cfg.intensity_percent = std::max(0.0f, std::min(100.0f, cfg.intensity_percent));
        if (cfg.range_start > cfg.range_end) {
            std::swap(cfg.range_start, cfg.range_end);
        }
        if (cfg.engine.op >= GrimByteOp::Count) {
            cfg.engine.op = GrimByteOp::Random;
        }
        // Every Nth: below 8 a pass is millions of writes and the host would stall.
        cfg.every = cfg.every == 0 ? 0u : std::clamp<u32>(cfg.every, 8u, psx::RAM_SIZE);
        cfg.burst_frames = std::min<u32>(cfg.burst_frames, 60u * 600u);
        cfg.freeze_cells = std::min<u32>(cfg.freeze_cells, 4096u);
        return cfg;
    }

    System::GpuReaperConfig sanitize_gpu_reaper_config(
        const System::GpuReaperConfig& input) {
        System::GpuReaperConfig cfg = input;
        cfg.writes_per_frame = std::min(cfg.writes_per_frame, 5000u);
        cfg.intensity_percent = std::max(0.0f, std::min(100.0f, cfg.intensity_percent));
        return cfg;
    }

    System::SoundReaperConfig sanitize_sound_reaper_config(
        const System::SoundReaperConfig& input) {
        System::SoundReaperConfig cfg = input;
        cfg.writes_per_frame = std::min(cfg.writes_per_frame, 5000u);
        cfg.intensity_percent = std::max(0.0f, std::min(100.0f, cfg.intensity_percent));
        return cfg;
    }

    void seed_mt19937(std::mt19937& rng, u64 seed) {
        const u32 lo = static_cast<u32>(seed & 0xFFFFFFFFull);
        const u32 hi = static_cast<u32>((seed >> 32) & 0xFFFFFFFFull);
        std::seed_seq seq{ lo, hi, 0x9E3779B9u, 0x243F6A88u };
        rng.seed(seq);
    }
} // namespace

// Timer IRQ helper
void timer_fire_irq(System* sys, int index) {
    Interrupt irqs[] = { Interrupt::Timer0, Interrupt::Timer1, Interrupt::Timer2 };
    if (index >= 0 && index < 3) {
        sys->irq().request(irqs[index]);
    }
}

void System::note_cdrom_io(u32 phys_addr) {
    ++boot_diag_.cd_io_count;
    if (!boot_diag_.saw_cd_io) {
        boot_diag_.saw_cd_io = true;
        boot_diag_.first_cd_io_cycle = device_cpu_cycle();
        boot_diag_.first_cd_io_addr = phys_addr;
    }
}

void System::note_sio_io(u32 phys_addr) {
    ++boot_diag_.sio_io_count;
    if (!boot_diag_.saw_sio_io) {
        boot_diag_.saw_sio_io = true;
        boot_diag_.first_sio_io_cycle = device_cpu_cycle();
        boot_diag_.first_sio_io_addr = phys_addr;
    }
}

void System::log_unhandled_bus_write(const char* width, u32 phys, u32 value,
                                     bool io_space, u64 repeat_count,
                                     u64 total_count) const {
    const u32 pc = cpu_.pc();
    const u32 sp = cpu_.reg(29);
    const u32 ra = cpu_.reg(31);
    const u32 a0 = cpu_.reg(4);
    const u32 a1 = cpu_.reg(5);
    const u32 a2 = cpu_.reg(6);
    const u32 a3 = cpu_.reg(7);

    if (io_space) {
        LOG_WARN(
            "BUS: Unhandled %s at I/O 0x%08X = 0x%08X (repeat=%llu total=%llu) "
            "pc=0x%08X sp=0x%08X ra=0x%08X a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X",
            width, phys, value, static_cast<unsigned long long>(repeat_count),
            static_cast<unsigned long long>(total_count), pc, sp, ra, a0, a1, a2,
            a3);
        return;
    }

    LOG_WARN(
        "BUS: Unhandled %s at 0x%08X = 0x%08X (repeat=%llu total=%llu) "
        "pc=0x%08X sp=0x%08X ra=0x%08X a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X",
        width, phys, value, static_cast<unsigned long long>(repeat_count),
        static_cast<unsigned long long>(total_count), pc, sp, ra, a0, a1, a2,
        a3);
}

void System::maybe_log_ram_watch_write(u32 phys_addr, u32 value, u32 size_bytes) {
    if (!g_ram_watch_diagnostics) {
        return;
    }
    static u32 watch_log_count = 0;
    static u32 last_code_dump_pc = 0xFFFFFFFFu;
    const u32 ram_off = phys_addr & 0x001FFFFFu;
    if (ram_off < kRamWatchStart || ram_off >= kRamWatchEnd) {
        return;
    }
    const u32 word0_end = kRamWatchWord0 + 4u;
    if ((ram_off + size_bytes) <= kRamWatchWord0 || ram_off >= word0_end) {
        return;
    }
    if (is_bios_rom_pc(cpu_.pc())) {
        return;
    }
    if (watch_log_count >= kRamWatchLogLimit) {
        return;
    }
    u32 old_word = ram_.read32(kRamWatchWord0);
    u32 new_word = old_word;
    for (u32 i = 0; i < size_bytes; ++i) {
        const u32 byte_addr = ram_off + i;
        if (byte_addr < kRamWatchWord0 || byte_addr >= word0_end) {
            continue;
        }
        const u32 shift = (byte_addr - kRamWatchWord0) * 8u;
        const u32 byte_val = (value >> (i * 8u)) & 0xFFu;
        new_word = (new_word & ~(0xFFu << shift)) | (byte_val << shift);
    }
    ++watch_log_count;
    LOG_WARN(
        "BUS: RAM watch write%u off=0x%08X phys=0x%08X val=0x%08X word0=0x%08X->0x%08X pc=0x%08X sp=0x%08X ra=0x%08X",
        size_bytes * 8u, ram_off, phys_addr, value, old_word, new_word, cpu_.pc(),
        cpu_.reg(29), cpu_.reg(31));

    if (ram_off == kRamWatchWord0) {
        LOG_WARN(
            "BUS: stream-word0 write%u val=0x%08X slot=0x%08X sp=0x%08X ra=0x%08X",
            size_bytes * 8u, value, ram_off, cpu_.reg(29), cpu_.reg(31));
    }

    if (ram_off == kRamWatchWord0 || (ram_off + size_bytes) > kRamWatchWord0) {
        const u32 pc = cpu_.pc() & 0x1FFFFFFFu;
        if (pc != last_code_dump_pc) {
            last_code_dump_pc = pc;
            LOG_WARN(
                "BUS: watch code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
                pc - 0x08u, read32(pc - 0x08u), pc - 0x04u, read32(pc - 0x04u),
                pc + 0x00u, read32(pc + 0x00u), pc + 0x04u, read32(pc + 0x04u),
                pc + 0x08u, read32(pc + 0x08u));
        }
    }
}

namespace {
constexpr u64 kSyncChunkCycles = 0x40000000ull;
// Minimum bus time between two slices of a streaming DMA channel.
constexpr u64 kDmaSliceGapCycles = 16;

// Marks the time devices observe while they are advanced to an event so code
// such as the CD-ROM interrupt gap check sees the event's own cycle.
struct CatchupScope {
    bool& active;
    u64& cycle;
    bool saved_active;
    u64 saved_cycle;
    CatchupScope(bool& active_ref, u64& cycle_ref, u64 now)
        : active(active_ref), cycle(cycle_ref), saved_active(active_ref),
          saved_cycle(cycle_ref) {
        active = true;
        cycle = now;
    }
    ~CatchupScope() {
        active = saved_active;
        cycle = saved_cycle;
    }
};
} // namespace

void System::sync_spu_to_cpu() { sync_spu(device_cpu_cycle()); }

void System::sync_sio_to_cpu() { sync_sio(device_cpu_cycle()); }

void System::sync_spu(u64 target_cycle) {
    if (target_cycle <= spu_synced_cpu_cycle_) {
        spu_.mark_synced_to_cpu(spu_synced_cpu_cycle_);
        return;
    }

    const bool requested = spu_.dma_request();
    if (spu_skip_sync_for_turbo_) {
        spu_.tick_transfer(static_cast<u32>(std::min<u64>(
            target_cycle - spu_synced_cpu_cycle_,
            std::numeric_limits<u32>::max())));
        spu_synced_cpu_cycle_ = target_cycle;
        spu_.mark_synced_to_cpu(spu_synced_cpu_cycle_);
        if (!requested && spu_.dma_request()) {
            note_dma_request(target_cycle);
        }
        return;
    }

    // Grim Reaper delayed SPU writes land at their own cycle: tick up to it,
    // write, then carry on. The SPU is additive, so this does not depend on
    // where the sync points happen to be.
    while (grim_ != nullptr && grim_->has_delayed_spu() &&
           grim_->next_delayed_due() <= target_cycle) {
        const u64 due = std::max(grim_->next_delayed_due(), spu_synced_cpu_cycle_);
        u64 part = due - spu_synced_cpu_cycle_;
        while (part > 0) {
            const u32 step =
                (part > static_cast<u64>(std::numeric_limits<u32>::max()))
                ? std::numeric_limits<u32>::max()
                : static_cast<u32>(part);
            spu_.tick(step);
            part -= step;
        }
        spu_synced_cpu_cycle_ = due;
        spu_.mark_synced_to_cpu(spu_synced_cpu_cycle_);
        const GrimSpuWrite w = grim_->pop_delayed_spu();
        spu_.write16(w.offset, w.value);
    }

    u64 delta = target_cycle - spu_synced_cpu_cycle_;
    while (delta > 0) {
        const u32 step =
            (delta > static_cast<u64>(std::numeric_limits<u32>::max()))
            ? std::numeric_limits<u32>::max()
            : static_cast<u32>(delta);
        spu_.tick(step);
        delta -= step;
    }
    spu_synced_cpu_cycle_ = target_cycle;
    spu_.mark_synced_to_cpu(spu_synced_cpu_cycle_);
    if (!requested && spu_.dma_request()) {
        note_dma_request(target_cycle);
    }
}

void System::set_grim_genome(GrimGenomeRuntime *genome) {
    grim_ = genome;
    gpu_.set_grim_genome(genome);
    grim_rom_error_.clear();
    if (genome != nullptr) {
        genome->reset();
        if (genome->has_rom_genes() && bios_.is_loaded()) {
            bios_.restore_original_image();
            grim_apply_rom_genes();
        }
    }
}

// ROM genes go into the image right after it is restored, so the BIOS copies
// the patched code into RAM itself. A mismatch is loud and patches nothing.
void System::grim_apply_rom_genes() {
    grim_rom_error_.clear();
    if (grim_ == nullptr || !grim_->has_rom_genes() || !bios_.is_loaded()) {
        return;
    }
    if (!grim_->apply_rom(bios_, grim_rom_error_)) {
        LOG_ERROR("GRIM: ROM genes NOT applied: %s", grim_rom_error_.c_str());
    }
}

void System::set_grim_boot_mapper(GrimBootMapper *mapper) {
    cpu_.set_boot_mapper(mapper);
    dma_.set_boot_mapper(mapper);
}

void System::grim_write_spu16(u32 offset, u16 value) {
    GrimSpuWrite out[GrimGenomeRuntime::kMaxSpuOut];
    const size_t n = grim_->filter_spu_write(offset, value, device_cpu_cycle(), out);
    for (size_t i = 0; i < n; ++i) {
        spu_.write16(out[i].offset, out[i].value);
    }
}

void System::sync_sio(u64 target_cycle) {
    if (target_cycle <= sio_synced_cpu_cycle_) {
        return;
    }

    u64 delta = target_cycle - sio_synced_cpu_cycle_;
    while (delta > 0) {
        const u32 step =
            (delta > static_cast<u64>(std::numeric_limits<u32>::max()))
            ? std::numeric_limits<u32>::max()
            : static_cast<u32>(delta);
        sio_.tick(step);
        delta -= step;
    }
    sio_synced_cpu_cycle_ = target_cycle;
}

void System::sync_timers(u64 target_cycle) {
    // Never run the timers past an HBlank/VBlank edge that has not been
    // applied yet: those edges change the counting mode.
    target_cycle = std::min(target_cycle, scanline_edge_cycle_);
    while (timers_synced_cycle_ < target_cycle) {
        const u64 step =
            std::min(target_cycle - timers_synced_cycle_, kSyncChunkCycles);
        timers_.advance(static_cast<u32>(step));
        timers_synced_cycle_ += step;
    }
}

// Anything can bring a device up to date: its own event, a register access, the
// end of a scanline. Whichever it is, a transfer waiting for the request line
// that rises on the way has to be told, or it waits for ever.
void System::sync_cdrom(u64 target_cycle) {
    const bool requested = cdrom_.dma_request();
    while (cdrom_synced_cycle_ < target_cycle) {
        // Advance to the next drive event so it is applied at its own cycle
        // (later effects, delays and IRQ gaps are then measured from it).
        const u32 event = cdrom_.cycles_until_event();
        const u64 step = std::min<u64>(target_cycle - cdrom_synced_cycle_,
                                       std::min<u64>(event, kSyncChunkCycles));
        cdrom_synced_cycle_ += step;
        CatchupScope scope(catchup_active_, catchup_cycle_, cdrom_synced_cycle_);
        cdrom_.tick(static_cast<u32>(step));
    }
    if (!requested && cdrom_.dma_request()) {
        note_dma_request(target_cycle);
    }
}

void System::sync_mdec(u64 target_cycle) {
    const bool wanted_input = mdec_.dma_in_request();
    const bool had_output = mdec_.dma_out_request();
    while (mdec_synced_cycle_ < target_cycle) {
        const u32 event = mdec_.cycles_until_event();
        const u64 step = std::min<u64>(target_cycle - mdec_synced_cycle_,
                                       std::min<u64>(event, kSyncChunkCycles));
        mdec_synced_cycle_ += step;
        CatchupScope scope(catchup_active_, catchup_cycle_, mdec_synced_cycle_);
        mdec_.tick(static_cast<u32>(step));
    }
    if ((!wanted_input && mdec_.dma_in_request()) ||
        (!had_output && mdec_.dma_out_request())) {
        note_dma_request(target_cycle);
    }
}

u64 System::next_device_deadline() const {
    u64 deadline = kNoDeadline;
    const u32 timer_event = timers_.cycles_until_irq();
    if (timer_event != Timers::kNoEvent) {
        deadline = std::min(deadline, timers_synced_cycle_ + timer_event);
    }
    const u32 cd_event = cdrom_.cycles_until_event();
    if (cd_event != CdRom::kNoEvent) {
        deadline = std::min(deadline, cdrom_synced_cycle_ + cd_event);
    }
    const u32 mdec_event = mdec_.cycles_until_event();
    if (mdec_event != Mdec::kNoEvent) {
        deadline = std::min(deadline, mdec_synced_cycle_ + mdec_event);
    }
    const u32 sio_event = sio_.cycles_until_event();
    if (sio_event != 0u) {
        deadline = std::min(deadline, sio_synced_cpu_cycle_ + sio_event);
    }
    if (spu_.irq_watch_active()) {
        deadline = std::min(deadline, spu_synced_cpu_cycle_ + Spu::sample_cycles());
    }
    const u32 spu_event = spu_.cycles_until_event();
    if (spu_event != Spu::kNoEvent) {
        deadline = std::min(deadline, spu_synced_cpu_cycle_ + spu_event);
    }
    return std::min(deadline, dma_service_cycle_);
}

void System::service_dma() {
    const u64 now = cpu_.cycle_count();
    // DMA reads the request lines of the CD-ROM/MDEC at this instant.
    sync_cdrom(now);
    sync_mdec(now);
    dma_service_cycle_ = kNoDeadline;
    if (const u32 idle = dma_.take_idle_cycles(); idle != 0) {
        // A register write has just moved the first part.
        dma_service_cycle_ = now + idle;
        return;
    }
    dma_.tick();
    const u64 after = cpu_.cycle_count();
    if (after > now) {
        // The transfer slice stalled the CPU; the channel arbitrates again once
        // that bus time has elapsed (streaming channels move one slice at a
        // time so their request line can drop between blocks).
        frame_cycles_ += after - now;
        if (dma_.has_waiting_channel()) {
            const u32 idle = dma_.take_idle_cycles();
            dma_service_cycle_ = after + (idle != 0 ? idle : kDmaSliceGapCycles);
            if (dma_.only_waiting(2)) {
                // Nothing can happen before the GPU wants more.
                dma_service_cycle_ =
                    std::max(dma_service_cycle_, gpu_.dma_ready_cycle());
            }
        }
    } else if (dma_.waiting(2) && gpu_.dma_ready_cycle() > now) {
        dma_service_cycle_ = gpu_.dma_ready_cycle();
    }
}

void System::service_device_events(u64 target_cycle) {
    const u32 timer_event = timers_.cycles_until_irq();
    if (timer_event != Timers::kNoEvent &&
        timers_synced_cycle_ + timer_event <= target_cycle) {
        sync_timers(target_cycle);
    }
    bool dma_inputs_changed = false;
    const u32 cd_event = cdrom_.cycles_until_event();
    if (cd_event != CdRom::kNoEvent &&
        cdrom_synced_cycle_ + cd_event <= target_cycle) {
        sync_cdrom(target_cycle);
        dma_inputs_changed = true;
    }
    const u32 mdec_event = mdec_.cycles_until_event();
    if (mdec_event != Mdec::kNoEvent &&
        mdec_synced_cycle_ + mdec_event <= target_cycle) {
        sync_mdec(target_cycle);
        dma_inputs_changed = true;
    }
    const u32 sio_event = sio_.cycles_until_event();
    if (sio_event != 0u && sio_synced_cpu_cycle_ + sio_event <= target_cycle) {
        sync_sio(target_cycle);
    }
    if (spu_.irq_watch_active() &&
        spu_synced_cpu_cycle_ + Spu::sample_cycles() <= target_cycle) {
        sync_spu(target_cycle);
    }
    const u32 spu_event = spu_.cycles_until_event();
    if (spu_event != Spu::kNoEvent &&
        spu_synced_cpu_cycle_ + spu_event <= target_cycle) {
        sync_spu(target_cycle);
        dma_inputs_changed = true;
    }
    if (dma_inputs_changed && dma_.has_waiting_channel()) {
        dma_service_cycle_ = std::min(dma_service_cycle_, target_cycle);
    }
    if (dma_service_cycle_ <= target_cycle) {
        service_dma();
    }
}

void System::rebase_scheduler_clock() {
    const u64 cycle = cpu_.cycle_count();
    timers_synced_cycle_ = cycle;
    cdrom_synced_cycle_ = cycle;
    mdec_synced_cycle_ = cycle;
    sio_synced_cpu_cycle_ = cycle;
    spu_synced_cpu_cycle_ = cycle;
    spu_.mark_synced_to_cpu(cycle);
    frame_edge_cycle_ = cycle;
    dma_service_cycle_ = kNoDeadline;
    gpu_.forget_draw_time();
}

void System::note_dma_request(u64 cycle) {
    if (dma_.has_waiting_channel()) {
        dma_service_cycle_ = std::min(dma_service_cycle_, cycle);
    }
}

void System::note_device_state_changed() {
    if (dma_.has_waiting_channel()) {
        dma_service_cycle_ = std::min(dma_service_cycle_, device_cpu_cycle());
    }
    if (run_end_cycle_ != 0 && next_device_deadline() < run_end_cycle_) {
        // A deadline now falls inside the running slice: return at this
        // instruction boundary so the scheduler can honour it.
        cpu_timing_boundary_requested_ = true;
    }
}

u32 System::jit_read16_hot_mmio(u32 phys, u32 resident_cycles) {
    phys = psx::mask_address(phys);
    if (phys >= 0x1F801070u && phys < 0x1F801078u) {
        return static_cast<u16>(irq_.read(phys - 0x1F801070u));
    }
    if (phys >= 0x1F801100u && phys < 0x1F801130u) {
        // Sync-on-access at the start-of-instruction cycle of the load.
        sync_timers(cpu_.cycle_count() + static_cast<u64>(resident_cycles));
        return static_cast<u16>(timers_.read(phys - 0x1F801100u));
    }
    return 0x10000u;
}

void System::jit_begin_bus_access(u32 phys, u32 resident_cycles) {
    // Cpu::cycles_ is intentionally not advanced while the x64 dispatcher is
    // resident. Expose its local elapsed-cycle count to device code instead.
    jit_device_cycle_override_ =
        cpu_.cycle_count() + static_cast<u64>(resident_cycles);
    jit_device_cycle_override_active_ = true;
    jit_sync_time_sensitive_bus_access(phys, resident_cycles);
}

void System::jit_end_bus_access() {
    jit_device_cycle_override_active_ = false;
    jit_device_cycle_override_ = 0;
}

void System::jit_sync_time_sensitive_bus_access(u32 phys,
                                                u32 resident_cycles) {
    phys = psx::mask_address(phys);
    const u64 target_cycle =
        cpu_.cycle_count() + static_cast<u64>(resident_cycles);

    // PAD/SIO accesses are synchronized at the instruction that performs the
    // transaction. A resident JIT chain has not committed resident_cycles to
    // Cpu::cycles_ yet, so the absolute target is passed explicitly.
    if (phys >= 0x1F801040u && phys < 0x1F801050u) {
        sync_sio(target_cycle);
        return;
    }

    // SPU register accesses use the same absolute CPU-cycle synchronization
    // model and need the same resident-cycle view.
    if (phys >= 0x1F801C00u && phys < 0x1F802000u) {
        sync_spu(target_cycle);
    }
}

bool System::save_spu_voice_sample_to_file(int voice, const std::string& path,
                                           std::string* error) {
    sync_spu_to_cpu();
    return spu_.export_voice_sample_to_file(voice, path, error);
}

bool System::save_spu_voice_samples_to_file(const std::vector<int>& voices,
                                            const std::string& path,
                                            std::string* error) {
    sync_spu_to_cpu();
    return spu_.export_voice_samples_to_file(voices, path, error);
}

bool System::load_spu_replacement_sample_from_file(const std::string& path,
                                                   std::string* error) {
    sync_spu_to_cpu();
    return spu_.load_replacement_sample_from_file(path, error);
}

// Keep construction of the large embedded diagnostic histories out of the
// header. Inlining the defaulted constructor makes MSVC instantiate several
// megabytes of aggregate initialization in every System consumer.
System::System() = default;
System::~System() = default;

void System::init_hardware() {
    if (hw_init_)
        return; // Already initialized

    irq_.init(this);
    timers_.init(this);
    spu_.init(this);
    sio_.init(this);
    cdrom_.init(this);
    dma_.init(this);
    gpu_.init(this);
    cpu_.init(this);
    gpu_.set_pgxp(&cpu_.gte.pgxp);

    hw_init_ = true;
}

bool System::load_bios(const std::string& path) {
    // Initialize hardware on first BIOS load
    if (!hw_init_) {
        init_hardware();
    }
    spu_.clear_replacement_sample();
    return bios_.load(path);
}

bool System::load_game(const std::string& bin_path,
    const std::string& cue_path) {
    const bool ok = cdrom_.load_bin_cue(bin_path, cue_path);
    if (ok) {
        last_disc_bin_path_ = bin_path;
        last_disc_cue_path_ = cue_path;
    }
    return ok;
}

void System::unload_disc() {
    cdrom_.unload_disc();
    last_disc_bin_path_.clear();
    last_disc_cue_path_.clear();
}

bool System::boot_disc(bool direct_boot) {
    if (!bios_loaded()) {
        return false;
    }

    const std::string bin = last_disc_bin_path_;
    const std::string cue = last_disc_cue_path_;

    set_running(false);
    reset();

    if (!bin.empty()) {
        if (!load_game(bin, cue)) {
            return false;
        }
    }

    if (!disc_loaded()) {
        return false;
    }

    if (direct_boot) {
        if (!bios_.apply_fast_boot_patch()) {
            LOG_WARN("System: direct disc boot patch failed; falling back to normal BIOS boot.");
        }
        // The fast-boot patch starts from the stock image: put ROM genes back on top.
        grim_apply_rom_genes();
    }

    set_running(true);
    return true;
}

void System::reset() {
    if (!hw_init_) {
        init_hardware();
    }
    bios_.restore_original_image();
    grim_apply_rom_genes();
    ram_reaper_frozen_.clear(); // held cells belong to the machine that was running
    irq_.reset();
    timers_.reset();
    dma_.reset();
    cdrom_.reset();
    mdec_.reset();
    sio_.reset();
    gpu_.reset();
    spu_.reset();
    cpu_.reset();
    sio_synced_cpu_cycle_ = cpu_.cycle_count();
    jit_device_cycle_override_ = 0;
    jit_device_cycle_override_active_ = false;
    cpu_timing_boundary_requested_ = false;
    spu_synced_cpu_cycle_ = cpu_.cycle_count();
    spu_.mark_synced_to_cpu(spu_synced_cpu_cycle_);
    timers_synced_cycle_ = cpu_.cycle_count();
    cdrom_synced_cycle_ = cpu_.cycle_count();
    mdec_synced_cycle_ = cpu_.cycle_count();
    frame_edge_cycle_ = cpu_.cycle_count();
    scanline_edge_cycle_ = kNoDeadline;
    run_end_cycle_ = 0;
    dma_service_cycle_ = kNoDeadline;
    catchup_active_ = false;
    catchup_cycle_ = 0;
    ram_.reset();
    std::fill(ram_word_write_provenance_.begin(),
              ram_word_write_provenance_.end(), RamWordWriteProvenance{});
    cpu_ram_write_context_.fill({});
    frame_cycles_ = 0;
    frame_cycle_remainder_ = 0.0;
    boot_diag_ = {};
    saw_non_bios_exec_ = false;
    bios_menu_streak_after_non_bios_ = 0;
    std::memset(mem_ctrl_, 0, sizeof(mem_ctrl_));
    ram_size_ = 0x00000B88u;
    cache_ctrl_ = 0;
    mdec_command_shadow_ = 0;
    mdec_command_shadow_mask_ = 0;
    mdec_control_shadow_ = 0;
    mdec_control_shadow_mask_ = 0;
    gpu_gp0_shadow_ = 0;
    gpu_gp0_shadow_mask_ = 0;
    gpu_gp1_shadow_ = 0;
    gpu_gp1_shadow_mask_ = 0;
    post_reg_ = 0;
    mdec_upload_probe_ = {};
    stack_top_burst_ = {};
    stack_top_write_log_budget_ = 64;
    stack_top_write_log_suppressed_ = false;
    active_stack_write_log_budget_ = 96;
    active_stack_write_log_suppressed_ = false;
    fmv_write_hatch_remaining_ = 0;
    fmv_write_hatch_total_logged_ = 0;
    fmv_write_hatch_event_count_ = 0;
    gpu_gp0_source_valid_ = false;
    gpu_gp0_source_from_dma_ = false;
    gpu_gp0_source_addr_ = 0;
    if (grim_ != nullptr) {
        grim_->reset();
    }
}

void System::warm_reset() {
    const std::vector<u8> ram(ram_.data(), ram_.data() + psx::RAM_MAX_SIZE);
    const std::vector<u8> scratch(ram_.scratch_data(),
                                  ram_.scratch_data() + psx::SCRATCHPAD_SIZE);
    const std::vector<u16> vram(gpu_.vram(),
                                gpu_.vram() + psx::VRAM_WIDTH * psx::VRAM_HEIGHT);
    const std::vector<u8> spu_ram(spu_.spu_ram_data(), spu_.spu_ram_data() + 512 * 1024);
    reset();
    std::copy(ram.begin(), ram.end(), ram_.data());
    std::copy(scratch.begin(), scratch.end(), ram_.scratch_data());
    std::copy(vram.begin(), vram.end(), gpu_.vram_mut_data());
    std::copy(spu_ram.begin(), spu_ram.end(), spu_.spu_ram_mut_data());
}

void System::shutdown() {
    sio_.shutdown();
    spu_.shutdown();
}

void System::gpu_gp0(u32 val) {
    gpu_gp0_source_valid_ = true;
    gpu_gp0_source_from_dma_ = false;
    gpu_gp0_source_addr_ = 0;
    gpu_.gp0(val);
    gpu_gp0_source_valid_ = false;
}

void System::gpu_gp0_dma(u32 val, u32 src_addr) {
    gpu_gp0_source_valid_ = true;
    gpu_gp0_source_from_dma_ = true;
    gpu_gp0_source_addr_ = src_addr & 0x001FFFFCu;
    gpu_.gp0_from_ram(val, gpu_gp0_source_addr_);
    gpu_gp0_source_valid_ = false;
}

void System::debug_begin_dma_bus_access(u8 channel) {
    bus_access_from_dma_ = true;
    bus_access_dma_channel_ = channel;
    bus_access_dma_transfer_id_ = dma_.active_transfer_debug_id(channel);
}

void System::debug_end_dma_bus_access() {
    bus_access_from_dma_ = false;
    bus_access_dma_channel_ = 0xFFu;
    bus_access_dma_transfer_id_ = 0;
}

void System::debug_note_main_ram_read(u32 addr, u32 value, u8 size) {
    if (!g_mdec_debug_upload_probe) {
        return;
    }
    if (!probe_contains_addr(mdec_upload_probe_.dma1_base_addr,
                             mdec_upload_probe_.dma1_range_bytes, addr)) {
        return;
    }

    const u32 index = mdec_upload_probe_.mdec_read_sample_count;
    if (index >= MdecUploadProbe::kSampleWords) {
        return;
    }
    mdec_upload_probe_.mdec_read_addrs[index] = addr;
    mdec_upload_probe_.mdec_read_values[index] = value;
    mdec_upload_probe_.mdec_read_pcs[index] = bus_access_from_dma_ ? 0u : cpu_.pc();
    mdec_upload_probe_.mdec_read_origin[index] =
        bus_access_from_dma_ ? static_cast<u8>(0x80u | bus_access_dma_channel_) : 0u;
    mdec_upload_probe_.mdec_read_sizes[index] = size;
    ++mdec_upload_probe_.mdec_read_sample_count;
}

void System::debug_note_main_ram_write(u32 addr, u32 value, u8 size) {
    const u32 first_word = (addr & (psx::RAM_SIZE - 1u)) / sizeof(u32);
    const u32 final_byte = std::min<u32>(
        (addr & (psx::RAM_SIZE - 1u)) + std::max<u32>(size, 1u) - 1u,
        psx::RAM_SIZE - 1u);
    const u32 last_word = final_byte / sizeof(u32);
    const RamWordWriteProvenance provenance = {
        bus_access_from_dma_ ? 0u : cpu_.current_pc(), value,
        bus_access_from_dma_ ? bus_access_dma_transfer_id_ : 0u, size,
        bus_access_from_dma_
            ? static_cast<u8>(0x80u | bus_access_dma_channel_)
            : static_cast<u8>(0u)};
    for (u32 word = first_word; word <= last_word; ++word) {
        ram_word_write_provenance_[word] = provenance;
    }

    // Retain the producing register values by writer PC. This is deliberately
    // fixed-size and silent during normal execution; it is only consulted when
    // a later fault asks for the provenance of a RAM word.
    if (!bus_access_from_dma_) {
        const u32 writer_pc = cpu_.current_pc();
        CpuRamWriteContext &context = cpu_ram_write_context_[
            (writer_pc >> 2u) % kCpuRamWriteContextSize];
        context.pc = writer_pc;
        context.addr = addr;
        context.value = value;
        context.v0 = cpu_.reg(2);
        context.v1 = cpu_.reg(3);
        context.at = cpu_.reg(1);
        context.a0 = cpu_.reg(4);
        context.a1 = cpu_.reg(5);
        context.a2 = cpu_.reg(6);
        context.a3 = cpu_.reg(7);
        context.t0 = cpu_.reg(8);
        context.t1 = cpu_.reg(9);
        context.cycle = cpu_.cycle_count();
    }

    if (!g_mdec_debug_upload_probe && !g_cpu_deep_diagnostics &&
        !g_log_fmv_diagnostics) {
        return;
    }
    RamAccessLogEntry &entry =
        ram_write_history_[ram_write_history_pos_ % static_cast<u32>(kRamWriteHistorySize)];
    entry.addr = addr;
    entry.value = value;
    entry.pc = bus_access_from_dma_ ? 0u : cpu_.pc();
    entry.size = size;
    entry.origin =
        bus_access_from_dma_ ? static_cast<u8>(0x80u | bus_access_dma_channel_) : 0u;
    ++ram_write_history_pos_;
    ram_write_history_count_ =
        std::min<u32>(ram_write_history_count_ + 1u, static_cast<u32>(kRamWriteHistorySize));

    if (g_cpu_deep_diagnostics) {
        debug_track_active_stack_write(entry);
        debug_track_stack_top_write(entry);
    }

    if (g_cpu_deep_diagnostics && addr >= 0x001FFF00u && addr < 0x00200000u &&
        !(entry.origin == 0u && entry.size == 2u && entry.value == 0u)) {
        if (stack_top_write_log_budget_ != 0u) {
            --stack_top_write_log_budget_;
            if ((entry.origin & 0x80u) != 0u) {
                LOG_WARN("BUS: stack-top W%u 0x%08X = 0x%08X <- DMA%u",
                         static_cast<unsigned>(size), addr, value,
                         static_cast<unsigned>(entry.origin & 0x7Fu));
            } else {
                LOG_WARN("BUS: stack-top W%u 0x%08X = 0x%08X pc=0x%08X",
                         static_cast<unsigned>(size), addr, value, entry.pc);
            }
        } else if (!stack_top_write_log_suppressed_) {
            stack_top_write_log_suppressed_ = true;
            LOG_WARN("BUS: stack-top per-write logging suppressed after budget exhaustion; retaining burst and history diagnostics");
        }
    }

    // FMV write hatch: opens on trigger events, logs a limited window
    constexpr u32 kFmvHatchWindow = 32u;
    constexpr u32 kFmvHatchMaxEvents = 8u;
    bool is_fmv_ptr = (addr == 0x00117788u || addr == 0x00127788u ||
        addr == 0x00117789u || addr == 0x0011778Au || addr == 0x0011778Bu ||
        addr == 0x00127789u || addr == 0x0012778Au || addr == 0x0012778Bu);
    bool is_mdec_in = (addr >= kRr4SourceWatchStart && addr < kRr4SourceWatchEnd);
    const bool is_rr4_str_header =
        (addr >= kRr4StrHeaderWatchStart && addr < kRr4StrHeaderWatchEnd);
    const bool is_rr4_state =
        (addr >= kRr4StateWatchStart && addr < kRr4StateWatchEnd);
    const bool is_rr4_wait_object =
        (addr >= kRr4WaitObjectWatchStart && addr < kRr4WaitObjectWatchEnd);

    if (g_log_fmv_diagnostics &&
        (is_rr4_str_header || is_rr4_state || is_rr4_wait_object)) {
        static u32 rr4_header_write_count = 0;
        static u32 rr4_state_write_count = 0;
        static u32 rr4_wait_object_write_count = 0;
        u32& log_count = is_rr4_str_header ? rr4_header_write_count :
            (is_rr4_state ? rr4_state_write_count : rr4_wait_object_write_count);
        const u32 log_limit = is_rr4_str_header ? 768u :
            (is_rr4_state ? 1024u : 512u);
        if (log_count < log_limit) {
            ++log_count;
            const char* label = is_rr4_str_header ? "STR" :
                (is_rr4_state ? "STATE" : "WAITOBJ");
            if ((entry.origin & 0x80u) != 0u) {
                LOG_INFO(
                    "BUS: RR4 %s W%u addr=0x%08X val=0x%08X <- DMA%u cyc=%llu",
                    label,
                    static_cast<unsigned>(size), addr, value,
                    static_cast<unsigned>(entry.origin & 0x7Fu),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            } else {
                LOG_INFO(
                    "BUS: RR4 %s W%u addr=0x%08X val=0x%08X pc=0x%08X "
                    "ra=0x%08X sp=0x%08X a0=0x%08X a1=0x%08X s0=0x%08X "
                    "s1=0x%08X s2=0x%08X s3=0x%08X cyc=%llu",
                    label,
                    static_cast<unsigned>(size), addr, value, entry.pc,
                    cpu_.reg(31), cpu_.reg(29), cpu_.reg(4), cpu_.reg(5),
                    cpu_.reg(16), cpu_.reg(17), cpu_.reg(18), cpu_.reg(19),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            }
            if (is_rr4_wait_object && (addr == 0x001281D8u ||
                                       addr == 0x001281ECu ||
                                       addr == 0x001281CCu)) {
                const u32 pc = entry.pc & 0x1FFFFFFFu;
                const u32 ra = cpu_.reg(31) & 0x1FFFFFFFu;
                LOG_INFO(
                    "BUS: RR4 WAITOBJ ctx pc_code %08X=%08X %08X=%08X "
                    "%08X=%08X %08X=%08X ra_code %08X=%08X %08X=%08X "
                    "%08X=%08X %08X=%08X",
                    pc - 0x08u, read32(pc - 0x08u),
                    pc - 0x04u, read32(pc - 0x04u), pc, read32(pc),
                    pc + 0x04u, read32(pc + 0x04u),
                    ra - 0x08u, read32(ra - 0x08u),
                    ra - 0x04u, read32(ra - 0x04u), ra, read32(ra),
                    ra + 0x04u, read32(ra + 0x04u));
            }
        }
    }

    // Trigger: open hatch on non-zero FMV_PTR or non-zero MDEC input writes
    if (g_cpu_deep_diagnostics && fmv_write_hatch_remaining_ == 0 &&
        fmv_write_hatch_event_count_ < kFmvHatchMaxEvents) {
        if ((is_fmv_ptr && value != 0) || (is_mdec_in && value != 0 && (entry.origin & 0x80u) != 0u)) {
            fmv_write_hatch_remaining_ = kFmvHatchWindow;
            ++fmv_write_hatch_event_count_;
            if ((entry.origin & 0x80u) != 0u) {
                LOG_WARN("BUS: FMV_HATCH #%u opened on W%u 0x%08X = 0x%08X <- DMA%u",
                         fmv_write_hatch_event_count_, static_cast<unsigned>(size), addr, value,
                         static_cast<unsigned>(entry.origin & 0x7Fu));
            } else {
                LOG_WARN("BUS: FMV_HATCH #%u opened on W%u 0x%08X = 0x%08X pc=0x%08X",
                         fmv_write_hatch_event_count_, static_cast<unsigned>(size), addr, value,
                         entry.pc);
            }
        }
    }

    // While hatch is open, log FMV_PTR and MDEC input writes
    if (g_cpu_deep_diagnostics && fmv_write_hatch_remaining_ > 0 && (is_fmv_ptr || is_mdec_in)) {
        if ((entry.origin & 0x80u) != 0u) {
            LOG_WARN("BUS: FMV_HATCH W%u 0x%08X = 0x%08X <- DMA%u",
                     static_cast<unsigned>(size), addr, value,
                     static_cast<unsigned>(entry.origin & 0x7Fu));
        } else {
            LOG_WARN("BUS: FMV_HATCH W%u 0x%08X = 0x%08X pc=0x%08X",
                     static_cast<unsigned>(size), addr, value, entry.pc);
        }
        fmv_write_hatch_total_logged_++;
        if (--fmv_write_hatch_remaining_ == 0) {
            LOG_WARN("BUS: FMV_HATCH #%u closed (%u writes logged, total=%u)",
                     fmv_write_hatch_event_count_, kFmvHatchWindow,
                     fmv_write_hatch_total_logged_);
        }
    }

        if (g_cpu_deep_diagnostics && addr >= 0x00047680u && addr < 0x000476C0u) {
        static u32 low_stub_write_log_count = 0;
        static bool low_stub_context_logged = false;
        if (!low_stub_context_logged) {
            low_stub_context_logged = true;
            LOG_WARN(
                "BUS: low-stub context sp=0x%08X ra=0x%08X a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X t0=0x%08X t1=0x%08X t2=0x%08X t3=0x%08X t4=0x%08X t5=0x%08X t6=0x%08X t7=0x%08X",
                cpu_.reg(29), cpu_.reg(31), cpu_.reg(4), cpu_.reg(5),
                cpu_.reg(6), cpu_.reg(7), cpu_.reg(8), cpu_.reg(9),
                cpu_.reg(10), cpu_.reg(11), cpu_.reg(12), cpu_.reg(13),
                cpu_.reg(14), cpu_.reg(15));
            LOG_WARN(
                "BUS: low-stub bios code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
                0x1FC02B58u, read32(0x1FC02B58u), 0x1FC02B5Cu,
                read32(0x1FC02B5Cu), 0x1FC02B60u, read32(0x1FC02B60u),
                0x1FC02B64u, read32(0x1FC02B64u), 0x1FC02B68u,
                read32(0x1FC02B68u));
            LOG_WARN(
                "BUS: low-stub bios code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
                0x1FC02B6Cu, read32(0x1FC02B6Cu), 0x1FC02B70u,
                read32(0x1FC02B70u), 0x1FC02B74u, read32(0x1FC02B74u),
                0x1FC02B78u, read32(0x1FC02B78u), 0x1FC02B7Cu,
                read32(0x1FC02B7Cu));
        }
        if (low_stub_write_log_count < 64u) {
            ++low_stub_write_log_count;
            if ((entry.origin & 0x80u) != 0u) {
                LOG_WARN("BUS: low-stub W%u 0x%08X = 0x%08X <- DMA%u",
                         static_cast<unsigned>(size), addr, value,
                         static_cast<unsigned>(entry.origin & 0x7Fu));
            } else {
                LOG_WARN("BUS: low-stub W%u 0x%08X = 0x%08X pc=0x%08X",
                         static_cast<unsigned>(size), addr, value, entry.pc);
            }
        }
    }

    if (g_cpu_deep_diagnostics && addr >= kRr4SourceWatchStart &&
        addr < kRr4SourceWatchEnd) {
        static u32 rr4_source_write_log_count = 0;
        static bool rr4_source_context_logged = false;
        if (!rr4_source_context_logged) {
            rr4_source_context_logged = true;
            LOG_WARN(
                "BUS: rr4-source context sp=0x%08X ra=0x%08X a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X s0=0x%08X s1=0x%08X s2=0x%08X s3=0x%08X t0=0x%08X t1=0x%08X t2=0x%08X t3=0x%08X",
                cpu_.reg(29), cpu_.reg(31), cpu_.reg(4), cpu_.reg(5),
                cpu_.reg(6), cpu_.reg(7), cpu_.reg(16), cpu_.reg(17),
                cpu_.reg(18), cpu_.reg(19), cpu_.reg(8), cpu_.reg(9),
                cpu_.reg(10), cpu_.reg(11));
            const u32 pc = cpu_.pc() & 0x1FFFFFFFu;
            LOG_WARN(
                "BUS: rr4-source code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
                (pc - 8u) & 0x1FFFFFFFu, read32(pc - 8u),
                (pc - 4u) & 0x1FFFFFFFu, read32(pc - 4u),
                pc & 0x1FFFFFFFu, read32(pc),
                (pc + 4u) & 0x1FFFFFFFu, read32(pc + 4u),
                (pc + 8u) & 0x1FFFFFFFu, read32(pc + 8u));
        }
        if (rr4_source_write_log_count < 64u) {
            ++rr4_source_write_log_count;
            if ((entry.origin & 0x80u) != 0u) {
                LOG_WARN("BUS: rr4-source W%u 0x%08X = 0x%08X <- DMA%u",
                         static_cast<unsigned>(size), addr, value,
                         static_cast<unsigned>(entry.origin & 0x7Fu));
            } else {
                LOG_WARN("BUS: rr4-source W%u 0x%08X = 0x%08X pc=0x%08X",
                         static_cast<unsigned>(size), addr, value, entry.pc);
            }
        }
    }

    if (g_log_fmv_diagnostics &&
        ((addr >= kRr4StateWatchStart && addr < kRr4StateWatchEnd) ||
         is_fmv_ptr)) {
        static u32 rr4_state_write_log_count = 0;
        if (rr4_state_write_log_count < 256u) {
            ++rr4_state_write_log_count;
            if ((entry.origin & 0x80u) != 0u) {
                LOG_WARN("BUS: rr4-state W%u 0x%08X = 0x%08X <- DMA%u",
                         static_cast<unsigned>(size), addr, value,
                         static_cast<unsigned>(entry.origin & 0x7Fu));
            } else {
                LOG_WARN("BUS: rr4-state W%u 0x%08X = 0x%08X pc=0x%08X",
                         static_cast<unsigned>(size), addr, value, entry.pc);
            }
        }
    }

    if (!probe_contains_addr(mdec_upload_probe_.gpu_dma_src_base,
                             mdec_upload_probe_.gpu_dma_src_range_bytes, addr)) {
        return;
    }

    const u32 index = mdec_upload_probe_.gpu_src_write_sample_count;
    if (index >= MdecUploadProbe::kSampleWords) {
        return;
    }
    mdec_upload_probe_.gpu_src_write_addrs[index] = addr;
    mdec_upload_probe_.gpu_src_write_values[index] = value;
    mdec_upload_probe_.gpu_src_write_pcs[index] = entry.pc;
    mdec_upload_probe_.gpu_src_write_origin[index] = entry.origin;
    mdec_upload_probe_.gpu_src_write_sizes[index] = size;
    ++mdec_upload_probe_.gpu_src_write_sample_count;
}

void System::debug_log_last_ram_word_write(u32 addr,
                                           const char *log_prefix) const {
    const char *prefix = (log_prefix && log_prefix[0] != '\0') ? log_prefix : "BUS";
    const u32 phys = psx::mask_address(addr);
    if (phys >= psx::SCRATCHPAD_BASE && phys < psx::IO_BASE) {
        return;
    }
    const u32 word_addr = phys & (psx::RAM_SIZE - 1u) & ~3u;
    const RamWordWriteProvenance &entry =
        ram_word_write_provenance_[word_addr / sizeof(u32)];
    const u32 reported_addr = word_addr;
    if (entry.size == 0u) {
        LOG_WARN("%s: no recorded writer for RAM word 0x%08X", prefix,
                 reported_addr);
        return;
    }

    if ((entry.origin & 0x80u) != 0u) {
        LOG_WARN("%s: last RAM writer word=0x%08X W%u value=0x%08X <- DMA%u",
                 prefix, reported_addr,
                 static_cast<unsigned>(entry.size), entry.value,
                 static_cast<unsigned>(entry.origin & 0x7Fu));
        if ((entry.origin & 0x7Fu) == 3u) {
            const DmaController::TransferDebug *exact_transfer =
                dma_.transfer_debug(entry.instruction);
            const DmaController::TransferDebug &transfer =
                exact_transfer != nullptr ? *exact_transfer : dma_.last_debug(3);
            const DmaController::RegisterWriteDebug &register_writes =
                dma_.last_register_write_debug(3);
            LOG_WARN(
                "%s: DMA3 %s transfer id=%u base=0x%08X first=0x%08X "
                "last=0x%08X words=%u bcr=0x%08X chcr=0x%08X lba=%d cyc=%llu",
                prefix, exact_transfer != nullptr ? "origin" : "latest",
                transfer.id, transfer.base_addr, transfer.first_addr,
                transfer.last_addr, transfer.transfer_words, transfer.block_ctrl,
                transfer.channel_ctrl, transfer.source_lba,
                static_cast<unsigned long long>(transfer.cpu_cycle));
            LOG_WARN(
                "%s: DMA3 CD stream=%llu start_lba=%d next_lba=%d cmd=0x%02X "
                "mode=0x%02X whole=%u ready=%u request=%u queued=%u "
                "buffer_index=%u buffer_words=%u",
                prefix, static_cast<unsigned long long>(transfer.cd_stream_generation),
                transfer.cd_stream_start_lba, transfer.cd_next_read_lba,
                static_cast<unsigned>(transfer.cd_command_state & 0xFFu),
                static_cast<unsigned>((transfer.cd_command_state >> 8u) & 0xFFu),
                (transfer.cd_command_state & (1u << 16u)) != 0u ? 1u : 0u,
                (transfer.cd_command_state & (1u << 17u)) != 0u ? 1u : 0u,
                (transfer.cd_command_state & (1u << 18u)) != 0u ? 1u : 0u,
                static_cast<unsigned>((transfer.cd_command_state >> 19u) & 0x1Fu),
                transfer.cd_buffer_state & 0xFFFFu,
                (transfer.cd_buffer_state >> 16u) & 0xFFFFu);
            LOG_WARN(
                "%s: DMA3 programmed madr_pc=0x%08X bcr_pc=0x%08X "
                "chcr_pc=0x%08X",
                prefix, register_writes.madr_pc, register_writes.bcr_pc,
                register_writes.chcr_pc);
        }
        return;
    }
    LOG_WARN("%s: last RAM writer word=0x%08X W%u value=0x%08X pc=0x%08X",
             prefix, reported_addr,
             static_cast<unsigned>(entry.size), entry.value, entry.pc);
    const CpuRamWriteContext &context = cpu_ram_write_context_[
        (entry.pc >> 2u) % kCpuRamWriteContextSize];
    if (context.pc == entry.pc) {
        LOG_WARN(
            "%s: last RAM writer context addr=0x%08X value=0x%08X "
            "at=0x%08X v0=0x%08X v1=0x%08X a0=0x%08X "
            "a1=0x%08X a2=0x%08X a3=0x%08X t0=0x%08X "
            "t1=0x%08X cyc=%llu",
            prefix, context.addr, context.value, context.at, context.v0,
            context.v1, context.a0, context.a1, context.a2, context.a3,
            context.t0, context.t1,
            static_cast<unsigned long long>(context.cycle));
    }
}

void System::debug_track_active_stack_write(const RamAccessLogEntry& entry) {
    const u32 sp = cpu_.reg(29) & 0x1FFFFFu;
    const u32 window_start = (sp > 0x40u) ? (sp - 0x40u) : 0u;
    const u32 window_end =
        std::min<u32>(sp + 0x80u, psx::RAM_SIZE - 1u);
    const u32 entry_end =
        std::min<u32>(entry.addr + std::max<u32>(entry.size, 1u) - 1u,
                      psx::RAM_SIZE - 1u);
    if (entry_end < window_start || entry.addr > window_end) {
        return;
    }

    if (active_stack_write_log_budget_ == 0u) {
        if (!active_stack_write_log_suppressed_) {
            active_stack_write_log_suppressed_ = true;
            LOG_WARN("BUS: active-stack per-write logging suppressed after budget exhaustion; recent-write history remains available");
        }
        return;
    }
    --active_stack_write_log_budget_;

    const bool hits_spill_band =
        entry_end >= (sp + 0x10u) && entry.addr <= (sp + 0x2Cu);
    const bool hits_saved_ra_14 =
        entry_end >= (sp + 0x14u) && entry.addr <= (sp + 0x17u);
    const bool hits_saved_ra_1c =
        entry_end >= (sp + 0x1Cu) && entry.addr <= (sp + 0x1Fu);
    const char* slot_tag = "stack-near";
    if (hits_saved_ra_14) {
        slot_tag = "saved-ra@sp+14";
    } else if (hits_saved_ra_1c) {
        slot_tag = "saved-ra@sp+1C";
    } else if (hits_spill_band) {
        slot_tag = "saved-reg-band";
    }

    if ((entry.origin & 0x80u) != 0u) {
        LOG_WARN(
            "BUS: active-stack %s W%u 0x%08X = 0x%08X <- DMA%u sp=0x%08X ra=0x%08X",
            slot_tag, static_cast<unsigned>(entry.size), entry.addr, entry.value,
            static_cast<unsigned>(entry.origin & 0x7Fu), cpu_.reg(29),
            cpu_.reg(31));
    } else {
        LOG_WARN(
            "BUS: active-stack %s W%u 0x%08X = 0x%08X pc=0x%08X sp=0x%08X ra=0x%08X",
            slot_tag, static_cast<unsigned>(entry.size), entry.addr, entry.value,
            entry.pc, cpu_.reg(29), cpu_.reg(31));
    }

    if (hits_saved_ra_14 || hits_saved_ra_1c) {
        const u32 frame_base = sp;
        LOG_WARN(
            "BUS: active-stack frame [sp+10]=0x%08X [sp+14]=0x%08X [sp+18]=0x%08X [sp+1C]=0x%08X [sp+20]=0x%08X [sp+24]=0x%08X",
            read32(frame_base + 0x10u), read32(frame_base + 0x14u),
            read32(frame_base + 0x18u), read32(frame_base + 0x1Cu),
            read32(frame_base + 0x20u), read32(frame_base + 0x24u));
    }
}

void System::debug_track_stack_top_write(const RamAccessLogEntry& entry) {
    if (entry.addr < 0x001FFF00u || entry.addr >= 0x00200000u) {
        stack_top_burst_ = {};
        return;
    }

    const bool is_trackable_zero_halfword =
        entry.origin == 0u && entry.size == 2u && entry.value == 0u;
    if (!is_trackable_zero_halfword) {
        stack_top_burst_ = {};
        return;
    }

    const bool continues_burst =
        stack_top_burst_.active &&
        stack_top_burst_.pc == entry.pc &&
        stack_top_burst_.origin == entry.origin &&
        stack_top_burst_.size == entry.size &&
        stack_top_burst_.value == entry.value &&
        stack_top_burst_.next_addr == entry.addr;

    if (!continues_burst) {
        stack_top_burst_ = {};
        stack_top_burst_.active = true;
        stack_top_burst_.pc = entry.pc;
        stack_top_burst_.origin = entry.origin;
        stack_top_burst_.size = entry.size;
        stack_top_burst_.value = entry.value;
        stack_top_burst_.start_addr = entry.addr;
        stack_top_burst_.next_addr = entry.addr + entry.size;
        stack_top_burst_.count = 1;
        return;
    }

    ++stack_top_burst_.count;
    stack_top_burst_.next_addr += entry.size;

    if (!stack_top_burst_.logged_context && stack_top_burst_.count >= 8u) {
        stack_top_burst_.logged_context = true;
        debug_log_stack_top_burst_context(entry);
    }
}

void System::debug_log_stack_top_burst_context(const RamAccessLogEntry& entry) {
    const u32 end_addr =
        stack_top_burst_.next_addr >= entry.size ? (stack_top_burst_.next_addr - entry.size)
                                                 : stack_top_burst_.next_addr;
    LOG_WARN(
        "BUS: stack-top zero sweep pc=0x%08X range=0x%08X..0x%08X count=%u sp=0x%08X ra=0x%08X a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X v0=0x%08X v1=0x%08X",
        entry.pc, stack_top_burst_.start_addr, end_addr, stack_top_burst_.count,
        cpu_.reg(29), cpu_.reg(31), cpu_.reg(4), cpu_.reg(5), cpu_.reg(6),
        cpu_.reg(7), cpu_.reg(2), cpu_.reg(3));

    const u32 pc = entry.pc;
    LOG_WARN(
        "BUS: stack-top zero code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
        (pc - 8u) & 0x1FFFFFFFu, read32_instruction(pc - 8u),
        (pc - 4u) & 0x1FFFFFFFu, read32_instruction(pc - 4u),
        pc & 0x1FFFFFFFu, read32_instruction(pc),
        (pc + 4u) & 0x1FFFFFFFu, read32_instruction(pc + 4u),
        (pc + 8u) & 0x1FFFFFFFu, read32_instruction(pc + 8u),
        (pc + 12u) & 0x1FFFFFFFu, read32_instruction(pc + 12u));
}

void System::debug_log_recent_ram_writes(u32 addr, u32 radius_bytes,
                                         const char *log_prefix) const {
    const char *prefix = (log_prefix && log_prefix[0] != '\0') ? log_prefix : "BUS";
    if (ram_write_history_count_ == 0) {
        LOG_WARN("%s: no RAM write history available", prefix);
        return;
    }

    const u32 center = psx::mask_address(addr) & 0x001FFFFFu;
    const u32 start = (center > radius_bytes) ? (center - radius_bytes) : 0u;
    const u32 end = std::min<u32>(center + radius_bytes, psx::RAM_SIZE - 1u);
    LOG_WARN("%s: recent RAM writes near 0x%08X (window=0x%08X..0x%08X)",
             prefix,
             center, start, end);

    bool found = false;
    u32 printed = 0;
    u32 suppressed = 0;
    constexpr u32 kMaxPrintedEntries = 64u;
    for (u32 i = 0; i < ram_write_history_count_; ++i) {
        const u32 hist_index =
            (ram_write_history_pos_ + static_cast<u32>(kRamWriteHistorySize) -
             ram_write_history_count_ + i) %
            static_cast<u32>(kRamWriteHistorySize);
        const RamAccessLogEntry &entry = ram_write_history_[hist_index];
        if (entry.addr < start || entry.addr > end) {
            continue;
        }
        found = true;
        if (printed >= kMaxPrintedEntries) {
            ++suppressed;
            continue;
        }
        ++printed;
        if ((entry.origin & 0x80u) != 0u) {
            LOG_WARN("%s: W%u 0x%08X = 0x%08X <- DMA%u",
                     prefix,
                     static_cast<unsigned>(entry.size), entry.addr, entry.value,
                     static_cast<unsigned>(entry.origin & 0x7Fu));
        } else {
            LOG_WARN("%s: W%u 0x%08X = 0x%08X pc=0x%08X",
                     prefix,
                     static_cast<unsigned>(entry.size), entry.addr, entry.value,
                     entry.pc);
        }
    }

    if (!found) {
        LOG_WARN("%s: no RAM writes captured in requested window", prefix);
    } else if (suppressed != 0u) {
        LOG_WARN("%s: suppressed %u additional RAM write entries in requested window",
                 prefix,
                 suppressed);
    }
}

void System::populate_gpu_src_write_samples_from_history() {
    if (!g_mdec_debug_upload_probe) {
        return;
    }
    if (mdec_upload_probe_.gpu_dma_src_base == 0 ||
        mdec_upload_probe_.gpu_src_write_sample_count != 0 ||
        ram_write_history_count_ == 0) {
        return;
    }

    constexpr u32 kMaxTrackedWords = 4096u;
    std::array<u8, kMaxTrackedWords> latest_origin{};
    latest_origin.fill(0xFFu);

    const u32 range_words =
        std::min<u32>((mdec_upload_probe_.gpu_dma_src_range_bytes + 3u) / 4u,
                      kMaxTrackedWords);
    mdec_upload_probe_.gpu_src_words_expected = range_words;
    mdec_upload_probe_.gpu_src_words_seen = 0;
    mdec_upload_probe_.gpu_src_words_dma1 = 0;
    mdec_upload_probe_.gpu_src_words_dma_other = 0;
    mdec_upload_probe_.gpu_src_words_cpu = 0;
    mdec_upload_probe_.gpu_src_words_missing = range_words;
    mdec_upload_probe_.gpu_src_write_entries = 0;

    for (u32 i = 0; i < ram_write_history_count_; ++i) {
        const u32 hist_index =
            (ram_write_history_pos_ + static_cast<u32>(kRamWriteHistorySize) - ram_write_history_count_ + i) %
            static_cast<u32>(kRamWriteHistorySize);
        const RamAccessLogEntry &entry = ram_write_history_[hist_index];
        if (!probe_contains_addr(mdec_upload_probe_.gpu_dma_src_base,
                                 mdec_upload_probe_.gpu_dma_src_range_bytes, entry.addr)) {
            continue;
        }

        ++mdec_upload_probe_.gpu_src_write_entries;
        if (range_words != 0) {
            const u32 range_offset = entry.addr - mdec_upload_probe_.gpu_dma_src_base;
            const u32 first_word = range_offset / 4u;
            const u32 last_byte_offset =
                std::min<u32>(range_offset + std::max<u8>(entry.size, 1u) - 1u,
                              mdec_upload_probe_.gpu_dma_src_range_bytes - 1u);
            const u32 last_word = std::min<u32>(last_byte_offset / 4u, range_words - 1u);
            for (u32 word = first_word; word <= last_word; ++word) {
                latest_origin[word] = entry.origin;
            }
        }

        const u32 sample_index = mdec_upload_probe_.gpu_src_write_sample_count;
        if (sample_index >= MdecUploadProbe::kSampleWords) {
            continue;
        }
        mdec_upload_probe_.gpu_src_write_addrs[sample_index] = entry.addr;
        mdec_upload_probe_.gpu_src_write_values[sample_index] = entry.value;
        mdec_upload_probe_.gpu_src_write_pcs[sample_index] = entry.pc;
        mdec_upload_probe_.gpu_src_write_origin[sample_index] = entry.origin;
        mdec_upload_probe_.gpu_src_write_sizes[sample_index] = entry.size;
        ++mdec_upload_probe_.gpu_src_write_sample_count;
    }

    u32 seen = 0;
    u32 dma1 = 0;
    u32 dma_other = 0;
    u32 cpu = 0;
    for (u32 word = 0; word < range_words; ++word) {
        const u8 origin = latest_origin[word];
        if (origin == 0xFFu) {
            continue;
        }
        ++seen;
        if ((origin & 0x80u) == 0u) {
            ++cpu;
        } else if ((origin & 0x7Fu) == 1u) {
            ++dma1;
        } else {
            ++dma_other;
        }
    }
    mdec_upload_probe_.gpu_src_words_seen = seen;
    mdec_upload_probe_.gpu_src_words_dma1 = dma1;
    mdec_upload_probe_.gpu_src_words_dma_other = dma_other;
    mdec_upload_probe_.gpu_src_words_cpu = cpu;
    mdec_upload_probe_.gpu_src_words_missing =
        (range_words > seen) ? (range_words - seen) : 0u;
}

void System::debug_log_frame_state() const {
    const CpuDebugState cpu = cpu_.debug_state();
    const CpuBackendStats stats = cpu_.cpu_backend_stats();
    const Timer &t0 = timers_.debug_timer(0);
    const Timer &t1 = timers_.debug_timer(1);
    const Timer &t2 = timers_.debug_timer(2);
    LOG_INFO(
        "FRAME_STATE frame=%u display_hash=0x%08X display_non_black=%llu "
        "display_wh=%ux%u display_start=%u,%u display_enabled=%u display_24=%u "
        "pc=0x%08X next_pc=0x%08X current_pc=0x%08X cycles=%llu "
        "load=%u:0x%08X next_load=%u:0x%08X in_delay=%u pending_delay=%u "
        "pending_taken=%u pending_pc=0x%08X active_branch_pc=0x%08X exception=%u "
        "irq_stat=0x%08X irq_mask=0x%08X dma_dpcr=0x%08X dma_dicr=0x%08X "
        "cd_sectors=%llu cd_read_lba=%d cd_active_lba=%d cd_data_index=%d "
        "cd_busy=%d cd_pending_irq=%zu cd_last_irq=%u cd_response=%zu "
        "cd_data_ready=%u cd_data_request=%u "
        "timer0=%u:0x%04X:0x%04X timer1=%u:0x%04X:0x%04X "
        "timer2=%u:0x%04X:0x%04X timer_hblank=%u timer_vblank=%u "
        "timer0_rem=%u timer2_rem=%u cpu_ms=%.3f core_ms=%.3f "
        "native_instr=%llu decoded_instr=%llu fallback_instr=%llu "
        "branch_entries=%llu branch_taken=%llu branch_not_taken=%llu "
        "branch_bgtz=%llu branch_blez=%llu memory_helpers=%llu "
        "prepare_helpers=%llu finish_helpers=%llu branch_helpers=%llu "
        "ram_helpers=%llu scratch_helpers=%llu bios_helpers=%llu "
        "mmio_helpers=%llu unknown_helpers=%llu unaligned_helpers=%llu "
        "ram_fast_loads=%llu mmio_fast_loads=%llu "
        "forced_slices=%llu forced_instr=%llu",
        boot_diag_.frame_counter, boot_diag_.display_hash,
        static_cast<unsigned long long>(boot_diag_.display_non_black_pixels),
        static_cast<unsigned>(boot_diag_.display_width),
        static_cast<unsigned>(boot_diag_.display_height),
        static_cast<unsigned>(boot_diag_.display_x_start),
        static_cast<unsigned>(boot_diag_.display_y_start),
        static_cast<unsigned>(boot_diag_.display_enabled),
        static_cast<unsigned>(boot_diag_.display_is_24bit), cpu.pc, cpu.next_pc,
        cpu.current_pc, static_cast<unsigned long long>(cpu.cycles),
        cpu.load_reg, cpu.load_value, cpu.next_load_reg, cpu.next_load_value,
        cpu.in_delay_slot ? 1u : 0u, cpu.pending_delay_slot ? 1u : 0u,
        cpu.pending_branch_taken ? 1u : 0u, cpu.pending_branch_pc,
        cpu.active_branch_pc, cpu.exception_raised ? 1u : 0u, irq_.stat(),
        irq_.mask(), dma_.read(0x70u), dma_.read(0x74u),
        static_cast<unsigned long long>(cdrom_.sector_count()),
        cdrom_.current_read_lba(), cdrom_.active_data_lba(),
        cdrom_.dma_data_index(), cdrom_.busy_cycles_remaining(),
        cdrom_.pending_irq_count(), static_cast<unsigned>(cdrom_.last_irq_code()),
        cdrom_.response_fifo_size(), cdrom_.sector_data_ready() ? 1u : 0u,
        cdrom_.sector_data_request() ? 1u : 0u, t0.counter,
        static_cast<unsigned>(t0.mode), static_cast<unsigned>(t0.target),
        t1.counter, static_cast<unsigned>(t1.mode),
        static_cast<unsigned>(t1.target), t2.counter,
        static_cast<unsigned>(t2.mode), static_cast<unsigned>(t2.target),
        timers_.debug_hblank_active() ? 1u : 0u,
        timers_.debug_vblank_active() ? 1u : 0u,
        timers_.debug_timer0_dot_remainder(),
        timers_.debug_timer2_sysclk8_remainder(), profiling_stats_.cpu_ms,
        profiling_stats_.total_ms,
        static_cast<unsigned long long>(stats.native_instructions),
        static_cast<unsigned long long>(stats.decoded_instructions),
        static_cast<unsigned long long>(stats.fallback_instructions),
        static_cast<unsigned long long>(stats.native_branch_tail_entries),
        static_cast<unsigned long long>(stats.native_branch_taken),
        static_cast<unsigned long long>(stats.native_branch_not_taken),
        static_cast<unsigned long long>(stats.native_branch_tail_bgtz_entries),
        static_cast<unsigned long long>(stats.native_branch_tail_blez_entries),
        static_cast<unsigned long long>(stats.native_memory_helper_calls),
        static_cast<unsigned long long>(stats.native_prepare_helper_calls),
        static_cast<unsigned long long>(stats.native_finish_helper_calls),
        static_cast<unsigned long long>(stats.native_branch_helper_calls),
        static_cast<unsigned long long>(
            stats.native_memory_helper_ram_calls),
        static_cast<unsigned long long>(
            stats.native_memory_helper_scratchpad_calls),
        static_cast<unsigned long long>(
            stats.native_memory_helper_bios_calls),
        static_cast<unsigned long long>(
            stats.native_memory_helper_mmio_calls),
        static_cast<unsigned long long>(
            stats.native_memory_helper_unknown_calls),
        static_cast<unsigned long long>(
            stats.native_memory_helper_unaligned_calls),
        static_cast<unsigned long long>(stats.native_memory_fastpath_loads),
        static_cast<unsigned long long>(
            stats.native_memory_fastpath_mmio_loads),
        static_cast<unsigned long long>(stats.forced_interpreter_slices),
        static_cast<unsigned long long>(stats.forced_interpreter_instructions));
}

void System::debug_note_mdec_dma_out_begin(u32 base_addr, u32 words, u8 depth,
                                           u8 first_block) {
    if (!g_mdec_debug_upload_probe) {
        return;
    }
    mdec_upload_probe_.dma1_seen = true;
    mdec_upload_probe_.dma1_base_addr = base_addr & 0x001FFFFCu;
    mdec_upload_probe_.dma1_words = words;
    mdec_upload_probe_.dma1_range_bytes = words * 4u;
    mdec_upload_probe_.dma1_depth = depth;
    mdec_upload_probe_.dma1_first_block = first_block;
    mdec_upload_probe_.dma1_sample_count = 0;
    mdec_upload_probe_.dma1_addrs.fill(0);
    mdec_upload_probe_.dma1_words_sample.fill(0);
    mdec_upload_probe_.dma1_mb_sample_count = 0;
    mdec_upload_probe_.dma1_mb_seq.fill(0);
    mdec_upload_probe_.dma1_mb_addrs.fill(0);
    mdec_upload_probe_.dma1_mb_words_sample.fill(0);
    mdec_upload_probe_.mdec_read_sample_count = 0;
    mdec_upload_probe_.mdec_read_addrs.fill(0);
    mdec_upload_probe_.mdec_read_values.fill(0);
    mdec_upload_probe_.mdec_read_pcs.fill(0);
    mdec_upload_probe_.mdec_read_origin.fill(0);
    mdec_upload_probe_.mdec_read_sizes.fill(0);
}

void System::debug_note_mdec_dma_in_begin(u32 base_addr, u32 words) {
    if (!g_mdec_debug_upload_probe) {
        return;
    }
    mdec_upload_probe_.dma0_seen = true;
    mdec_upload_probe_.dma0_base_addr = base_addr & 0x001FFFFCu;
    mdec_upload_probe_.dma0_words = words;
    mdec_upload_probe_.dma0_sample_count = 0;
    mdec_upload_probe_.dma0_addrs.fill(0);
    mdec_upload_probe_.dma0_words_sample.fill(0);
}

void System::debug_note_mdec_dma_in_word(u32 read_addr, u32 value) {
    if (!g_mdec_debug_upload_probe || !mdec_upload_probe_.dma0_seen) {
        return;
    }
    const u32 index = mdec_upload_probe_.dma0_sample_count;
    if (index >= MdecUploadProbe::kSampleWords) {
        return;
    }
    mdec_upload_probe_.dma0_addrs[index] = read_addr & 0x001FFFFCu;
    mdec_upload_probe_.dma0_words_sample[index] = value;
    ++mdec_upload_probe_.dma0_sample_count;
}

void System::debug_note_mdec_dma_out_word(u32 write_addr, u32 value,
                                          u32 macroblock_seq) {
    if (!g_mdec_debug_upload_probe) {
        return;
    }
    if (!mdec_upload_probe_.dma1_seen) {
        return;
    }
    const u32 masked_addr = write_addr & 0x001FFFFCu;
    const u32 word_index = mdec_upload_probe_.dma1_sample_count;
    if (word_index < MdecUploadProbe::kSampleWords) {
        mdec_upload_probe_.dma1_addrs[word_index] = masked_addr;
        mdec_upload_probe_.dma1_words_sample[word_index] = value;
        ++mdec_upload_probe_.dma1_sample_count;
    }

    const bool new_transfer_seq =
        (mdec_upload_probe_.dma1_mb_sample_count == 0u) ||
        (mdec_upload_probe_.dma1_mb_seq[mdec_upload_probe_.dma1_mb_sample_count - 1u] !=
         macroblock_seq);
    if (new_transfer_seq &&
        mdec_upload_probe_.dma1_mb_sample_count < MdecUploadProbe::kSampleWords) {
        const u32 mb_index = mdec_upload_probe_.dma1_mb_sample_count++;
        mdec_upload_probe_.dma1_mb_seq[mb_index] = macroblock_seq;
        mdec_upload_probe_.dma1_mb_addrs[mb_index] = masked_addr;
        mdec_upload_probe_.dma1_mb_words_sample[mb_index] = value;
    }

    const bool new_history_seq =
        (mdec_upload_probe_.dma1_mb_hist_count == 0u) ||
        (mdec_upload_probe_
             .dma1_mb_hist_seq[(mdec_upload_probe_.dma1_mb_hist_count - 1u) %
                               static_cast<u32>(MdecUploadProbe::kMacroblockHistory)] !=
         macroblock_seq);
    if (new_history_seq) {
        const u32 hist_index =
            mdec_upload_probe_.dma1_mb_hist_count %
            static_cast<u32>(MdecUploadProbe::kMacroblockHistory);
        mdec_upload_probe_.dma1_mb_hist_seq[hist_index] = macroblock_seq;
        mdec_upload_probe_.dma1_mb_hist_addrs[hist_index] = masked_addr;
        mdec_upload_probe_.dma1_mb_hist_words_sample[hist_index] = value;
        ++mdec_upload_probe_.dma1_mb_hist_count;
    }
}

void System::debug_note_gpu_image_load_begin(u16 x, u16 y, u16 w, u16 h) {
    if (!g_mdec_debug_upload_probe) {
        return;
    }
    mdec_upload_probe_.gpu_upload_seen = true;
    mdec_upload_probe_.gpu_upload_data_seen = false;
    ++mdec_upload_probe_.gpu_upload_count;
    mdec_upload_probe_.gpu_x = x;
    mdec_upload_probe_.gpu_y = y;
    mdec_upload_probe_.gpu_w = w;
    mdec_upload_probe_.gpu_h = h;
    mdec_upload_probe_.gpu_total_words =
        (static_cast<u32>(w) * static_cast<u32>(h) + 1u) / 2u;
    mdec_upload_probe_.gpu_words_seen = 0;
    mdec_upload_probe_.gpu_sample_count = 0;
    mdec_upload_probe_.gpu_words_sample.fill(0);
    mdec_upload_probe_.gpu_dma_src_addrs.fill(0);
    mdec_upload_probe_.gpu_word_from_dma.fill(0);
    mdec_upload_probe_.gpu_dma_src_base = 0;
    mdec_upload_probe_.gpu_dma_src_range_bytes = mdec_upload_probe_.gpu_total_words * 4u;
    mdec_upload_probe_.gpu_src_write_sample_count = 0;
    mdec_upload_probe_.gpu_src_write_addrs.fill(0);
    mdec_upload_probe_.gpu_src_write_values.fill(0);
    mdec_upload_probe_.gpu_src_write_pcs.fill(0);
    mdec_upload_probe_.gpu_src_write_origin.fill(0);
    mdec_upload_probe_.gpu_src_write_sizes.fill(0);
    mdec_upload_probe_.gpu_src_words_expected = 0;
    mdec_upload_probe_.gpu_src_words_seen = 0;
    mdec_upload_probe_.gpu_src_words_dma1 = 0;
    mdec_upload_probe_.gpu_src_words_dma_other = 0;
    mdec_upload_probe_.gpu_src_words_cpu = 0;
    mdec_upload_probe_.gpu_src_words_missing = 0;
    mdec_upload_probe_.gpu_src_write_entries = 0;
    mdec_upload_probe_.gpu_copy_count = 0;
    mdec_upload_probe_.gpu_copy_sample_count = 0;
    mdec_upload_probe_.gpu_copy_src_x.fill(0);
    mdec_upload_probe_.gpu_copy_src_y.fill(0);
    mdec_upload_probe_.gpu_copy_dst_x.fill(0);
    mdec_upload_probe_.gpu_copy_dst_y.fill(0);
    mdec_upload_probe_.gpu_copy_w.fill(0);
    mdec_upload_probe_.gpu_copy_h.fill(0);

    const u32 hist_index =
        mdec_upload_probe_.gpu_hist_count % static_cast<u32>(MdecUploadProbe::kUploadHistory);
    mdec_upload_probe_.gpu_hist_x[hist_index] = x;
    mdec_upload_probe_.gpu_hist_y[hist_index] = y;
    mdec_upload_probe_.gpu_hist_w[hist_index] = w;
    mdec_upload_probe_.gpu_hist_h[hist_index] = h;
    mdec_upload_probe_.gpu_hist_from_dma[hist_index] = 0u;
    ++mdec_upload_probe_.gpu_hist_count;

    const u32 frame_index =
        mdec_upload_probe_.gpu_frame_upload_count %
        static_cast<u32>(MdecUploadProbe::kUploadHistory);
    mdec_upload_probe_.gpu_frame_hist_x[frame_index] = x;
    mdec_upload_probe_.gpu_frame_hist_y[frame_index] = y;
    mdec_upload_probe_.gpu_frame_hist_w[frame_index] = w;
    mdec_upload_probe_.gpu_frame_hist_h[frame_index] = h;
    mdec_upload_probe_.gpu_frame_hist_from_dma[frame_index] = 0u;
    ++mdec_upload_probe_.gpu_frame_upload_count;
}

void System::debug_note_gpu_image_load_word(u32 value) {
    if (!g_mdec_debug_upload_probe) {
        return;
    }
    if (!mdec_upload_probe_.gpu_upload_seen) {
        return;
    }
    mdec_upload_probe_.gpu_upload_data_seen = true;
    const u32 index = mdec_upload_probe_.gpu_sample_count;
    if (index < MdecUploadProbe::kSampleWords) {
        mdec_upload_probe_.gpu_words_sample[index] = value;
        if (gpu_gp0_source_valid_ && gpu_gp0_source_from_dma_) {
            if (mdec_upload_probe_.gpu_dma_src_base == 0) {
                mdec_upload_probe_.gpu_dma_src_base =
                    gpu_gp0_source_addr_ & 0x001FFFFCu;
                populate_gpu_src_write_samples_from_history();
            }
            mdec_upload_probe_.gpu_dma_src_addrs[index] =
                gpu_gp0_source_addr_ & 0x001FFFFCu;
            mdec_upload_probe_.gpu_word_from_dma[index] = 1u;
            if (mdec_upload_probe_.gpu_hist_count != 0) {
                const u32 hist_index =
                    (mdec_upload_probe_.gpu_hist_count - 1u) %
                    static_cast<u32>(MdecUploadProbe::kUploadHistory);
                mdec_upload_probe_.gpu_hist_from_dma[hist_index] = 1u;
            }
            if (mdec_upload_probe_.gpu_frame_upload_count != 0) {
                const u32 frame_index =
                    (mdec_upload_probe_.gpu_frame_upload_count - 1u) %
                    static_cast<u32>(MdecUploadProbe::kUploadHistory);
                mdec_upload_probe_.gpu_frame_hist_from_dma[frame_index] = 1u;
            }
        }
        ++mdec_upload_probe_.gpu_sample_count;
    }
    ++mdec_upload_probe_.gpu_words_seen;
}

void System::debug_note_gpu_vblank() {
    if (!g_mdec_debug_upload_probe) {
        return;
    }
    const u32 frame_count = std::min<u32>(
        mdec_upload_probe_.gpu_frame_upload_count,
        static_cast<u32>(MdecUploadProbe::kUploadHistory));
    mdec_upload_probe_.gpu_last_frame_valid = frame_count != 0u;
    mdec_upload_probe_.gpu_last_frame_upload_count =
        mdec_upload_probe_.gpu_frame_upload_count;
    mdec_upload_probe_.gpu_last_frame_hist_x.fill(0);
    mdec_upload_probe_.gpu_last_frame_hist_y.fill(0);
    mdec_upload_probe_.gpu_last_frame_hist_w.fill(0);
    mdec_upload_probe_.gpu_last_frame_hist_h.fill(0);
    mdec_upload_probe_.gpu_last_frame_hist_from_dma.fill(0);
    for (u32 i = 0; i < frame_count; ++i) {
        const u32 src_index =
            (mdec_upload_probe_.gpu_frame_upload_count - frame_count + i) %
            static_cast<u32>(MdecUploadProbe::kUploadHistory);
        mdec_upload_probe_.gpu_last_frame_hist_x[i] =
            mdec_upload_probe_.gpu_frame_hist_x[src_index];
        mdec_upload_probe_.gpu_last_frame_hist_y[i] =
            mdec_upload_probe_.gpu_frame_hist_y[src_index];
        mdec_upload_probe_.gpu_last_frame_hist_w[i] =
            mdec_upload_probe_.gpu_frame_hist_w[src_index];
        mdec_upload_probe_.gpu_last_frame_hist_h[i] =
            mdec_upload_probe_.gpu_frame_hist_h[src_index];
        mdec_upload_probe_.gpu_last_frame_hist_from_dma[i] =
            mdec_upload_probe_.gpu_frame_hist_from_dma[src_index];
    }
    mdec_upload_probe_.gpu_frame_upload_count = 0;
    mdec_upload_probe_.gpu_frame_hist_x.fill(0);
    mdec_upload_probe_.gpu_frame_hist_y.fill(0);
    mdec_upload_probe_.gpu_frame_hist_w.fill(0);
    mdec_upload_probe_.gpu_frame_hist_h.fill(0);
    mdec_upload_probe_.gpu_frame_hist_from_dma.fill(0);
}

void System::debug_note_gpu_vram_copy(u16 src_x, u16 src_y, u16 dst_x, u16 dst_y,
                                      u16 w, u16 h) {
    if (!g_mdec_debug_upload_probe) {
        return;
    }
    ++mdec_upload_probe_.gpu_copy_count;
    const u32 index = mdec_upload_probe_.gpu_copy_sample_count;
    if (index >= MdecUploadProbe::kSampleWords) {
        return;
    }
    mdec_upload_probe_.gpu_copy_src_x[index] = src_x;
    mdec_upload_probe_.gpu_copy_src_y[index] = src_y;
    mdec_upload_probe_.gpu_copy_dst_x[index] = dst_x;
    mdec_upload_probe_.gpu_copy_dst_y[index] = dst_y;
    mdec_upload_probe_.gpu_copy_w[index] = w;
    mdec_upload_probe_.gpu_copy_h[index] = h;
    ++mdec_upload_probe_.gpu_copy_sample_count;
}

double System::target_fps() const {
    const DisplayMode& mode = gpu_.display_mode();
    const bool effective_interlaced = mode.interlaced && (mode.vres != 0);
    if (mode.is_pal) {
        return effective_interlaced ? kPalInterlacedFps : kPalProgressiveFps;
    }
    return effective_interlaced ? kNtscInterlacedFps : kNtscProgressiveFps;
}

void System::run_frame(bool sample_display_diag, bool skip_spu_for_turbo) {
    auto start_total = std::chrono::high_resolution_clock::now();
    reset_profiling_stats();
    spu_skip_sync_for_turbo_ = skip_spu_for_turbo;
    input_playback_stop_requested_ = false;
    if (input_recorder_ != nullptr) {
        InputRecorder::ControllerState current_input{};
        current_input.buttons = sio_.button_state();
        current_input.lx = sio_.analog_lx();
        current_input.ly = sio_.analog_ly();
        current_input.rx = sio_.analog_rx();
        current_input.ry = sio_.analog_ry();
        const InputRecorder::FrameResult movie_input =
            input_recorder_->process_frame(boot_diag_.frame_counter,
                                           current_input);
        if (movie_input.override_input) {
            // The movie stores the same raw pad values consumed by controller
            // 1. Neutral buttons (0xFFFF) are still an explicit override.
            sio_.set_button_state(movie_input.controller.buttons);
            sio_.set_analog_state(movie_input.controller.lx,
                                  movie_input.controller.ly,
                                  movie_input.controller.rx,
                                  movie_input.controller.ry);
        }
        if (movie_input.stop_requested) {
            input_playback_stop_requested_ = true;
            spu_skip_sync_for_turbo_ = false;
            return;
        }
    }
    const bool profile_detailed = g_profile_detailed_timing;
    cpu_.notify_cpu_backend_frame(boot_diag_.frame_counter);
    if (grim_ != nullptr) {
        grim_->begin_frame(boot_diag_.frame_counter);
    }
    apply_ram_reaper_for_frame();
    apply_gpu_reaper_for_frame();
    apply_fmv_reaper_for_frame();
    apply_sound_reaper_for_frame();
    if (grim_ != nullptr && grim_->has_hardware()) {
        grim_hardware_tick(true);
    }

    const bool pal = gpu_.display_mode().is_pal;
    const u32 scanlines_per_frame = pal ? 314 : 263;
    const u32 vblank_scanline = pal ? 288 : 240;
    const double fps = target_fps();
    const double cycles_exact = static_cast<double>(psx::CPU_CLOCK_HZ) / fps;
    frame_cycle_remainder_ += cycles_exact;
    const u32 cycles_per_frame = std::max<u32>(
        1u, static_cast<u32>(std::floor(frame_cycle_remainder_)));
    frame_cycle_remainder_ -= static_cast<double>(cycles_per_frame);
    const u32 base_cycles_per_scanline = cycles_per_frame / scanlines_per_frame;
    const u32 extra_cycles_per_frame = cycles_per_frame % scanlines_per_frame;
    // Aggressive fast mode intentionally trades timing stability for throughput.
    const bool fast_mode = g_gpu_fast_mode;
    const bool aggressive_fast_mode = fast_mode && g_gpu_extreme_fast_mode;
    const u32 spu_sync_scanline_stride =
        aggressive_fast_mode ? 32u : (fast_mode ? 16u : 4u);
    u32 extra_cycle_error = 0;

    // Event-driven scheduling. Scanline and frame edges are absolute CPU
    // cycles, so an instruction that overshoots an edge shortens the next
    // scanline instead of stretching the frame. Between edges the CPU runs
    // straight to the earliest device deadline (timer IRQ, CD-ROM/MDEC event,
    // SIO/SPU event, DMA slice). Devices are otherwise advanced lazily, on
    // MMIO access (sync-on-access) or when one of those deadlines arrives.
    // Opt-in scheduling traces for diffing the two CPU backends:
    //   VIBESTATION_SLICE_TRACE_FRAME=N       log every scheduler slice of frame N
    //   VIBESTATION_STEP_TRACE_FRAME=N        single-step frame N, logging each
    //   VIBESTATION_STEP_TRACE_FROM=<cycle>   instruction (pc, instr, sp, cycles)
    //                                         from this absolute cycle on
    struct SchedulerTrace {
        s64 slice_frame = -1;
        s64 step_frame = -1;
        u64 step_from_cycle = 0;
    };
    static const SchedulerTrace scheduler_trace = [] {
        SchedulerTrace trace;
        if (const char* v = std::getenv("VIBESTATION_SLICE_TRACE_FRAME")) {
            trace.slice_frame = std::atoll(v);
        }
        if (const char* v = std::getenv("VIBESTATION_STEP_TRACE_FRAME")) {
            trace.step_frame = std::atoll(v);
        }
        if (const char* v = std::getenv("VIBESTATION_STEP_TRACE_FROM")) {
            trace.step_from_cycle = std::strtoull(v, nullptr, 10);
        }
        return trace;
    }();
    const s64 frame_index = static_cast<s64>(boot_diag_.frame_counter);
    struct SchedulerGuard {
        System& sys;
        ~SchedulerGuard() {
            sys.scanline_edge_cycle_ = kNoDeadline;
            sys.run_end_cycle_ = 0;
        }
    } scheduler_guard{*this};
    if (cpu_.cycle_count() > frame_edge_cycle_ + cycles_per_frame) {
        // The CPU was stepped outside the frame scheduler (tools/tests).
        frame_edge_cycle_ = cpu_.cycle_count();
    }
    u64 scanline_start = frame_edge_cycle_;

    for (u32 scanline = 0; scanline < scanlines_per_frame; scanline++) {
        u32 cycles_this_scanline = base_cycles_per_scanline;
        extra_cycle_error += extra_cycles_per_frame;
        if (extra_cycle_error >= scanlines_per_frame) {
            ++cycles_this_scanline;
            extra_cycle_error -= scanlines_per_frame;
        }
        const u64 scanline_end = scanline_start + cycles_this_scanline;

        const bool in_vblank = scanline >= vblank_scanline;
        // The timers must be exactly at the edge before its blanking state is
        // applied.
        scanline_edge_cycle_ = scanline_start;
        sync_timers(scanline_start);
        if ((scanline & 7u) == 0u && grim_ != nullptr && grim_->has_hardware()) {
            grim_hardware_tick(false);
        }
        gpu_.set_odd_scanline(!in_vblank && (scanline & 1u) != 0);
        if (scanline == vblank_scanline) {
            // VBlank is an edge at the beginning of the first blanked scanline.
            // Keep the GPU notification, timer sync edge, and IRQ observable at
            // the same CPU cycle so games do not see conflicting frame phases.
            gpu_.vblank();
            irq_.request(Interrupt::VBlank);
        }
        timers_.set_vblank(in_vblank);
        scanline_edge_cycle_ = scanline_end;

        std::chrono::high_resolution_clock::time_point start_loop{};
        const double gpu_ms_before_loop = profiling_stats_.gpu_ms;
        if (profile_detailed) {
            start_loop = std::chrono::high_resolution_clock::now();
        }
        for (;;) {
            service_device_events(std::min(cpu_.cycle_count(), scanline_end));
            const u64 now = cpu_.cycle_count();
            if (now >= scanline_end) {
                break;
            }
            const u64 deadline = std::min(scanline_end, next_device_deadline());
            const u32 budget = static_cast<u32>(std::min<u64>(
                std::max<u64>(deadline > now ? deadline - now : 1u, 1u),
                0xFFFFFFFFull));
            run_end_cycle_ = now + budget;
            // An instruction that has started before the deadline retires past
            // it; the device is then advanced to its exact event cycle.
            const bool trace_slices = scheduler_trace.slice_frame == frame_index;
            const bool trace_steps =
                scheduler_trace.step_frame == frame_index &&
                now >= scheduler_trace.step_from_cycle;
            const u32 pre_pc = trace_steps ? cpu_.pc() : 0u;
            const u32 pre_instr = trace_steps ? read32_instruction(pre_pc) : 0u;
            // The word the CPU really executes: the I-cache copy when the line is cached
            // (it can differ from memory), 0 when the line is not cached.
            u32 pre_visible = 0u;
            const bool pre_cached =
                trace_steps && cpu_.read_visible_instruction_for_backend(pre_pc, pre_visible);
            CpuRunSliceResult run =
                cpu_.run_slice(budget, trace_steps ? 1u : budget);
            if (trace_steps) {
                LOG_INFO("SCHED_STEP cyc=%llu pc=%08X instr=%08X sp=%08X run=%u/%u",
                         static_cast<unsigned long long>(now), pre_pc, pre_instr,
                         cpu_.reg(29), run.cycles, run.instructions);
                if (pre_cached && pre_visible != pre_instr) {
                    LOG_INFO("SCHED_STEP_STALE pc=%08X memory=%08X icache=%08X", pre_pc,
                             pre_instr, pre_visible);
                }
            }
            if (run.cycles == 0 || run.instructions == 0) {
                if (effective_cpu_execution_mode() ==
                    CpuExecutionMode::Recompiler) {
                    // The experimental recompiler is a native-only
                    // engine. Retry the exact architectural boundary
                    // with its one-instruction native fragment; never
                    // hide a missing fragment by interpreting it.
                    // A zero device deadline historically still let
                    // Cpu::step() begin one instruction and report the
                    // overshoot. Give the native one-op fragment the
                    // smallest non-zero budget to preserve that rule.
                    run = cpu_.run_slice(std::max(budget, 1u), 1u);
                    if (run.cycles == 0 || run.instructions == 0) {
                        LOG_ERROR(
                            "CPU: native recompiler made no progress "
                            "at PC=0x%08X budget=%u",
                            cpu_.debug_state().pc, budget);
                        return;
                    }
                } else {
                    run.cycles = cpu_.step();
                    run.instructions = 1;
                }
            }
            frame_cycles_ += run.cycles;
            if (trace_slices) {
                LOG_INFO("SCHED_SLICE cyc=%llu pc=%08X budget=%u run=%u/%u",
                         static_cast<unsigned long long>(cpu_.cycle_count()),
                         cpu_.pc(), budget, run.cycles, run.instructions);
            }
            consume_cpu_timing_boundary_request();
        }
        if (profile_detailed) {
            const auto end_loop = std::chrono::high_resolution_clock::now();
            const double loop_ms =
                std::chrono::duration<double, std::milli>(end_loop - start_loop)
                    .count();
            const double gpu_ms_inside_loop =
                profiling_stats_.gpu_ms - gpu_ms_before_loop;
            add_cpu_time(std::max(0.0, loop_ms - gpu_ms_inside_loop));
        }

        // Apply the HBlank edge at exactly the scanline boundary.
        std::chrono::high_resolution_clock::time_point start_timers{};
        if (profile_detailed) {
            start_timers = std::chrono::high_resolution_clock::now();
        }
        sync_timers(scanline_end);
        timers_.start_hblank();
        if (profile_detailed) {
            const auto end_timers = std::chrono::high_resolution_clock::now();
            add_timers_time(
                std::chrono::duration<double, std::milli>(end_timers - start_timers)
                .count());
        }
        scanline_start = scanline_end;

        const bool sync_spu_now =
            (((scanline + 1u) % spu_sync_scanline_stride) == 0u) ||
            ((scanline + 1u) == scanlines_per_frame);
        if (sync_spu_now) {
            sync_spu_to_cpu();
        }

    }
    frame_edge_cycle_ = scanline_start;
    if (!boot_diag_.saw_pad_cmd42 && sio_.saw_pad_cmd42()) {
        boot_diag_.saw_pad_cmd42 = true;
    }
    if (!boot_diag_.saw_tx_cmd42 && sio_.saw_tx_cmd42()) {
        boot_diag_.saw_tx_cmd42 = true;
    }
    if (!boot_diag_.saw_pad_id && sio_.saw_pad_id()) {
        boot_diag_.saw_pad_id = true;
    }
    if (!boot_diag_.saw_pad_button && sio_.saw_non_ff_button_byte()) {
        boot_diag_.saw_pad_button = true;
    }
    if (!boot_diag_.saw_full_pad_poll && sio_.saw_full_pad_poll()) {
        boot_diag_.saw_full_pad_poll = true;
    }
    boot_diag_.pad_cmd42_count = sio_.pad_cmd42_count();
    boot_diag_.pad_poll_count = sio_.pad_poll_count();
    boot_diag_.pad_packet_count = sio_.pad_packet_count();
    boot_diag_.ch0_poll_count = sio_.channel0_poll_count();
    boot_diag_.ch1_poll_count = sio_.channel1_poll_count();
    boot_diag_.sio_invalid_seq_count = sio_.invalid_sequence_count();
    boot_diag_.last_pad_buttons = sio_.last_pad_buttons();
    boot_diag_.last_sio_tx = sio_.last_tx_byte();
    boot_diag_.last_sio_rx = sio_.last_rx_byte();
    boot_diag_.last_joy_stat = sio_.joy_stat_snapshot();
    boot_diag_.last_joy_ctrl = sio_.joy_ctrl_snapshot();
    boot_diag_.sio_irq_assert_count = sio_.irq_assert_count();
    boot_diag_.sio_irq_ack_count = sio_.irq_ack_count();

    if (!boot_diag_.saw_cd_read_cmd && cdrom_.saw_read_command()) {
        boot_diag_.saw_cd_read_cmd = true;
    }
    if (!boot_diag_.saw_cd_sector_visible && cdrom_.saw_sector_visible()) {
        boot_diag_.saw_cd_sector_visible = true;
    }
    if (!boot_diag_.saw_cd_getid && cdrom_.saw_getid()) {
        boot_diag_.saw_cd_getid = true;
    }
    if (!boot_diag_.saw_cd_setloc && cdrom_.saw_setloc()) {
        boot_diag_.saw_cd_setloc = true;
    }
    if (!boot_diag_.saw_cd_seekl && cdrom_.saw_seekl()) {
        boot_diag_.saw_cd_seekl = true;
    }
    if (!boot_diag_.saw_cd_readn_or_reads && cdrom_.saw_readn_or_reads()) {
        boot_diag_.saw_cd_readn_or_reads = true;
    }
    boot_diag_.cd_read_command_count = cdrom_.read_command_count();
    boot_diag_.cd_irq_int1_count = cdrom_.irq_int1_count();
    boot_diag_.cd_irq_int2_count = cdrom_.irq_int2_count();
    boot_diag_.cd_irq_int3_count = cdrom_.irq_int3_count();
    boot_diag_.cd_irq_int4_count = cdrom_.irq_int4_count();
    boot_diag_.cd_irq_int5_count = cdrom_.irq_int5_count();

    timers_.set_vblank(false);
    ++boot_diag_.frame_counter;

    const u32 pc = cpu_.pc();
    if (is_non_bios_pc(pc)) {
        saw_non_bios_exec_ = true;
        bios_menu_streak_after_non_bios_ = 0;
    }
    if (saw_non_bios_exec_ && is_menu_idle_pc(pc)) {
        ++bios_menu_streak_after_non_bios_;
        // Treat fallback as a persistent return to BIOS/menu idle, not a brief hop.
        if (bios_menu_streak_after_non_bios_ >= 120) {
            boot_diag_.fell_back_to_bios_after_non_bios = true;
        }
    }
    else if (!is_non_bios_pc(pc)) {
        bios_menu_streak_after_non_bios_ = 0;
    }

    if (sample_display_diag) {
        const DisplaySampleInfo display_sample = gpu_.build_presented_display_rgba(nullptr);
        update_display_diag(display_sample);
    }

    auto end_total = std::chrono::high_resolution_clock::now();
    set_total_time(
        std::chrono::duration<double, std::milli>(end_total - start_total)
        .count());
    spu_skip_sync_for_turbo_ = false;
}

void System::update_display_diag(const DisplaySampleInfo& display_sample) {
    boot_diag_.display_hash = display_sample.hash;
    boot_diag_.display_non_black_pixels = display_sample.non_black_pixels;
    boot_diag_.display_width = static_cast<u16>(std::max(0, display_sample.width));
    boot_diag_.display_height =
        static_cast<u16>(std::max(0, display_sample.height));
    boot_diag_.display_x_start =
        static_cast<u16>(std::max(0, display_sample.x_start));
    boot_diag_.display_y_start =
        static_cast<u16>(std::max(0, display_sample.y_start));
    boot_diag_.display_is_24bit = display_sample.is_24bit ? 1u : 0u;
    boot_diag_.display_enabled = display_sample.display_enabled ? 1u : 0u;
    const u64 pixel_count = static_cast<u64>(std::max(1, display_sample.width)) *
        static_cast<u64>(std::max(1, display_sample.height));
    const bool logo_visible_now =
        display_sample.display_enabled &&
        (display_sample.non_black_pixels > (pixel_count / 16u));
    if (logo_visible_now && saw_non_bios_exec_) {
        boot_diag_.saw_logo_present = true;
        ++boot_diag_.logo_visible_run_frames;
        if (boot_diag_.logo_visible_run_frames >= 120) {
            boot_diag_.logo_visible_persisted = true;
        }
    }
    else {
        if (boot_diag_.saw_logo_present &&
            boot_diag_.first_black_after_logo_frame < 0) {
            boot_diag_.first_black_after_logo_frame =
                static_cast<s32>(boot_diag_.frame_counter);
        }
        boot_diag_.logo_visible_run_frames = 0;
    }
}

void System::set_ram_reaper_config(const RamReaperConfig& config) {
    const RamReaperConfig sanitized = sanitize_ram_reaper_config(config);
    ram_reaper_enabled_.store(sanitized.enabled, std::memory_order_release);
    ram_reaper_range_start_.store(sanitized.range_start, std::memory_order_release);
    ram_reaper_range_end_.store(sanitized.range_end, std::memory_order_release);
    ram_reaper_writes_per_frame_.store(sanitized.writes_per_frame,
        std::memory_order_release);
    const u32 intensity_x10 = static_cast<u32>(std::lround(
        static_cast<double>(sanitized.intensity_percent) * 10.0));
    ram_reaper_intensity_x10_.store(intensity_x10, std::memory_order_release);
    ram_reaper_affect_main_ram_.store(sanitized.affect_main_ram,
        std::memory_order_release);
    ram_reaper_affect_vram_.store(sanitized.affect_vram, std::memory_order_release);
    ram_reaper_affect_spu_ram_.store(sanitized.affect_spu_ram,
        std::memory_order_release);
    ram_reaper_use_custom_seed_.store(sanitized.use_custom_seed,
        std::memory_order_release);
    ram_reaper_seed_.store(sanitized.seed, std::memory_order_release);
    ram_reaper_engine_packed_.store(static_cast<u32>(sanitized.engine.op) |
        (static_cast<u32>(sanitized.engine.value) << 8) |
        (static_cast<u32>(sanitized.engine.match) << 16), std::memory_order_release);
    ram_reaper_engine_offset_.store(sanitized.engine.offset, std::memory_order_release);
    ram_reaper_every_.store(sanitized.every, std::memory_order_release);
    ram_reaper_burst_frames_.store(sanitized.burst_frames, std::memory_order_release);
    ram_reaper_freeze_cells_.store(sanitized.freeze_cells, std::memory_order_release);
}

System::RamReaperConfig System::ram_reaper_config() const {
    RamReaperConfig cfg{};
    cfg.enabled = ram_reaper_enabled_.load(std::memory_order_acquire);
    cfg.range_start = ram_reaper_range_start_.load(std::memory_order_acquire);
    cfg.range_end = ram_reaper_range_end_.load(std::memory_order_acquire);
    cfg.writes_per_frame =
        ram_reaper_writes_per_frame_.load(std::memory_order_acquire);
    cfg.intensity_percent =
        static_cast<float>(ram_reaper_intensity_x10_.load(std::memory_order_acquire)) /
        10.0f;
    cfg.affect_main_ram =
        ram_reaper_affect_main_ram_.load(std::memory_order_acquire);
    cfg.affect_vram = ram_reaper_affect_vram_.load(std::memory_order_acquire);
    cfg.affect_spu_ram =
        ram_reaper_affect_spu_ram_.load(std::memory_order_acquire);
    cfg.use_custom_seed =
        ram_reaper_use_custom_seed_.load(std::memory_order_acquire);
    cfg.seed = ram_reaper_seed_.load(std::memory_order_acquire);
    const u32 engine = ram_reaper_engine_packed_.load(std::memory_order_acquire);
    cfg.engine.op = static_cast<GrimByteOp>(engine & 0xFFu);
    cfg.engine.value = static_cast<u8>(engine >> 8);
    cfg.engine.match = static_cast<u8>(engine >> 16);
    cfg.engine.offset = ram_reaper_engine_offset_.load(std::memory_order_acquire);
    cfg.every = ram_reaper_every_.load(std::memory_order_acquire);
    cfg.burst_frames = ram_reaper_burst_frames_.load(std::memory_order_acquire);
    cfg.freeze_cells = ram_reaper_freeze_cells_.load(std::memory_order_acquire);
    return sanitize_ram_reaper_config(cfg);
}

void System::disable_ram_reaper() {
    RamReaperConfig cfg = ram_reaper_config();
    cfg.enabled = false;
    set_ram_reaper_config(cfg);
}

void System::set_gpu_reaper_config(const GpuReaperConfig& config) {
    const GpuReaperConfig sanitized = sanitize_gpu_reaper_config(config);
    gpu_reaper_enabled_.store(sanitized.enabled, std::memory_order_release);
    gpu_reaper_writes_per_frame_.store(sanitized.writes_per_frame,
        std::memory_order_release);
    const u32 intensity_x10 = static_cast<u32>(std::lround(
        static_cast<double>(sanitized.intensity_percent) * 10.0));
    gpu_reaper_intensity_x10_.store(intensity_x10, std::memory_order_release);
    gpu_reaper_affect_geometry_.store(sanitized.affect_geometry,
        std::memory_order_release);
    gpu_reaper_affect_texture_state_.store(sanitized.affect_texture_state,
        std::memory_order_release);
    gpu_reaper_affect_display_state_.store(sanitized.affect_display_state,
        std::memory_order_release);
    gpu_reaper_use_custom_seed_.store(sanitized.use_custom_seed,
        std::memory_order_release);
    gpu_reaper_seed_.store(sanitized.seed, std::memory_order_release);
}

System::GpuReaperConfig System::gpu_reaper_config() const {
    GpuReaperConfig cfg{};
    cfg.enabled = gpu_reaper_enabled_.load(std::memory_order_acquire);
    cfg.writes_per_frame =
        gpu_reaper_writes_per_frame_.load(std::memory_order_acquire);
    cfg.intensity_percent =
        static_cast<float>(gpu_reaper_intensity_x10_.load(std::memory_order_acquire)) /
        10.0f;
    cfg.affect_geometry =
        gpu_reaper_affect_geometry_.load(std::memory_order_acquire);
    cfg.affect_texture_state =
        gpu_reaper_affect_texture_state_.load(std::memory_order_acquire);
    cfg.affect_display_state =
        gpu_reaper_affect_display_state_.load(std::memory_order_acquire);
    cfg.use_custom_seed =
        gpu_reaper_use_custom_seed_.load(std::memory_order_acquire);
    cfg.seed = gpu_reaper_seed_.load(std::memory_order_acquire);
    return sanitize_gpu_reaper_config(cfg);
}

void System::disable_gpu_reaper() {
    GpuReaperConfig cfg = gpu_reaper_config();
    cfg.enabled = false;
    set_gpu_reaper_config(cfg);
}

void System::set_fmv_reaper_config(const GrimFmvReaperConfig& config) {
    std::lock_guard<std::mutex> lock(fmv_config_mutex_);
    fmv_config_ = config;
}

void System::apply_fmv_reaper_for_frame() {
    GrimFmvReaperConfig cfg;
    {
        std::lock_guard<std::mutex> lock(fmv_config_mutex_);
        cfg = fmv_config_;
    }
    // A fresh seed, or switching it on, restarts the stream: the same seed
    // corrupts the same movie the same way.
    if (cfg.enabled && (!fmv_applied_.enabled || cfg.seed != fmv_applied_.seed)) {
        fmv_.classic_rng.state = cfg.seed;
        fmv_.classic_hits.store(0, std::memory_order_relaxed);
    }
    fmv_applied_ = cfg;
    fmv_.classic_on = cfg.enabled && cfg.targets != 0u;
    fmv_.classic.targets = cfg.targets;
    fmv_.classic.rate = static_cast<u32>(
        std::clamp(cfg.percent, 0.0f, 100.0f) * 10.0f + 0.5f);
    fmv_.classic.strength = std::min<u32>(cfg.strength, 1024u);
    fmv_.genome = grim_ != nullptr && grim_->has_fmv() ? grim_ : nullptr;
    if (fmv_.frames_since_macroblock < kGrimFmvAudioIdleFrames) {
        ++fmv_.frames_since_macroblock;
    }
    mdec_.set_grim_fmv_hook(
        fmv_.classic_on || fmv_.genome != nullptr ? &fmv_ : nullptr);
}

void System::grim_fmv_xa_audio(std::vector<s16>& samples) {
    if (fmv_.frames_since_macroblock >= kGrimFmvAudioIdleFrames || samples.size() < 2u) {
        return; // no movie playing: game music and voices are not ours
    }
    const size_t frames = samples.size() / 2u;
    if (fmv_.classic_on && (fmv_.classic.targets & kGrimFmvAudio) != 0u) {
        grim_fmv_audio(fmv_.classic, fmv_.classic_rng, samples.data(), frames, fmv_.classic_audio);
    }
    if (fmv_.genome != nullptr) {
        fmv_.genome->fmv_audio(samples.data(), frames);
    }
}

void System::FmvDispatch::fmv_begin_macroblock() {
    frames_since_macroblock = 0;
    if (classic_on) {
        grim_fmv_begin(classic, classic_rng, classic_mb);
        if (classic_mb.hit) {
            classic_hits.fetch_add(1, std::memory_order_relaxed);
        }
    }
    if (genome != nullptr) {
        genome->fmv_begin_macroblock();
    }
}

u16 System::FmvDispatch::fmv_coefficient(u16 halfword) {
    if (classic_on) {
        halfword = grim_fmv_coefficient(classic, classic_mb, halfword);
    }
    return genome != nullptr ? genome->fmv_coefficient(halfword) : halfword;
}

void System::FmvDispatch::fmv_quant_table(u8 *table, size_t n) {
    if (classic_on) {
        grim_fmv_quant(classic, classic_rng, table, n);
    }
    if (genome != nullptr) {
        genome->fmv_quant_table(table, n);
    }
}

void System::FmvDispatch::fmv_blocks(int *blocks, size_t count) {
    if (classic_on) {
        grim_fmv_blocks(classic, classic_mb, blocks, count);
    }
    if (genome != nullptr) {
        genome->fmv_blocks(blocks, count);
    }
}

u32 System::FmvDispatch::fmv_output_word(u32 word) {
    if (classic_on) {
        word = grim_fmv_output(classic, classic_mb, word);
    }
    return genome != nullptr ? genome->fmv_output_word(word) : word;
}

void System::set_sound_reaper_config(const SoundReaperConfig& config) {
    const SoundReaperConfig sanitized = sanitize_sound_reaper_config(config);
    sound_reaper_enabled_.store(sanitized.enabled, std::memory_order_release);
    sound_reaper_writes_per_frame_.store(sanitized.writes_per_frame,
        std::memory_order_release);
    const u32 intensity_x10 = static_cast<u32>(std::lround(
        static_cast<double>(sanitized.intensity_percent) * 10.0));
    sound_reaper_intensity_x10_.store(intensity_x10, std::memory_order_release);
    sound_reaper_affect_pitch_.store(sanitized.affect_pitch, std::memory_order_release);
    sound_reaper_affect_envelope_.store(sanitized.affect_envelope,
        std::memory_order_release);
    sound_reaper_affect_reverb_.store(sanitized.affect_reverb, std::memory_order_release);
    sound_reaper_affect_mixer_.store(sanitized.affect_mixer, std::memory_order_release);
    sound_reaper_use_custom_seed_.store(sanitized.use_custom_seed,
        std::memory_order_release);
    sound_reaper_seed_.store(sanitized.seed, std::memory_order_release);
}

System::SoundReaperConfig System::sound_reaper_config() const {
    SoundReaperConfig cfg{};
    cfg.enabled = sound_reaper_enabled_.load(std::memory_order_acquire);
    cfg.writes_per_frame =
        sound_reaper_writes_per_frame_.load(std::memory_order_acquire);
    cfg.intensity_percent =
        static_cast<float>(sound_reaper_intensity_x10_.load(std::memory_order_acquire)) /
        10.0f;
    cfg.affect_pitch = sound_reaper_affect_pitch_.load(std::memory_order_acquire);
    cfg.affect_envelope = sound_reaper_affect_envelope_.load(std::memory_order_acquire);
    cfg.affect_reverb = sound_reaper_affect_reverb_.load(std::memory_order_acquire);
    cfg.affect_mixer = sound_reaper_affect_mixer_.load(std::memory_order_acquire);
    cfg.use_custom_seed =
        sound_reaper_use_custom_seed_.load(std::memory_order_acquire);
    cfg.seed = sound_reaper_seed_.load(std::memory_order_acquire);
    return sanitize_sound_reaper_config(cfg);
}

void System::disable_sound_reaper() {
    SoundReaperConfig cfg = sound_reaper_config();
    cfg.enabled = false;
    set_sound_reaper_config(cfg);
}

void System::apply_ram_reaper_for_frame() {
    const RamReaperConfig cfg = ram_reaper_config();
    if (!cfg.enabled) {
        ram_reaper_prev_enabled_ = false;
        ram_reaper_rng_seeded_ = false;
        ram_reaper_frozen_.clear();
        return;
    }

    bool reseed = !ram_reaper_rng_seeded_ || !ram_reaper_prev_enabled_;
    if (cfg.use_custom_seed != ram_reaper_prev_use_custom_seed_) {
        reseed = true;
    }
    if (cfg.use_custom_seed && (cfg.seed != ram_reaper_prev_seed_)) {
        reseed = true;
    }

    if (reseed) {
        const u64 seed =
            cfg.use_custom_seed
                ? cfg.seed
                : ((static_cast<u64>(std::random_device{}()) << 32) ^
                   static_cast<u64>(std::random_device{}()));
        seed_mt19937(ram_reaper_rng_, seed);
        ram_reaper_last_seed_.store(seed, std::memory_order_release);
        ram_reaper_rng_seeded_ = true;
        ram_reaper_pass_frame_ = 0;
    }

    ram_reaper_prev_enabled_ = true;
    ram_reaper_prev_use_custom_seed_ = cfg.use_custom_seed;
    ram_reaper_prev_seed_ = cfg.seed;

    constexpr u32 kVramWords = static_cast<u32>(psx::VRAM_WIDTH * psx::VRAM_HEIGHT);
    // Freeze ("hellgenie"): every held cell is written again each frame, so the game
    // cannot repair it. Held cells last until the reaper is switched off or the
    // machine resets.
    if (ram_reaper_frozen_.size() > cfg.freeze_cells) {
        ram_reaper_frozen_.resize(cfg.freeze_cells);
    }
    for (const RamReaperFrozen& f : ram_reaper_frozen_) {
        if (f.target == 0) {
            if (ram_.read8(f.at) != static_cast<u8>(f.value)) {
                ram_.write8(f.at, static_cast<u8>(f.value));
                cpu_.notify_code_write(f.at, 1);
            }
        } else if (f.target == 1) {
            gpu_.corrupt_vram_word(f.at, f.value);
        } else {
            spu_.corrupt_ram_byte(f.at, static_cast<u8>(f.value));
        }
    }
    const auto hold = [&](u8 target, u32 at, u16 value) {
        if (cfg.freeze_cells == 0) {
            return;
        }
        if (ram_reaper_frozen_.size() < cfg.freeze_cells) {
            ram_reaper_frozen_.push_back({target, at, value});
        } else {
            ram_reaper_frozen_[ram_reaper_freeze_next_++ % cfg.freeze_cells] = {target, at, value};
        }
    };

    // Bursts: one corruption pass every N frames instead of every frame.
    const u32 frame = ram_reaper_pass_frame_++;
    if (cfg.burst_frames > 1 && (frame % cfg.burst_frames) != 0) {
        return;
    }
    if (cfg.intensity_percent <= 0.0f || (cfg.every == 0 && cfg.writes_per_frame == 0)) {
        return;
    }

    const bool target_main = cfg.affect_main_ram;
    const bool target_vram = cfg.affect_vram;
    const bool target_spu = cfg.affect_spu_ram;
    const u32 target_count = static_cast<u32>(target_main ? 1u : 0u) +
        static_cast<u32>(target_vram ? 1u : 0u) +
        static_cast<u32>(target_spu ? 1u : 0u);
    if (target_count == 0) {
        return;
    }

    u64 mutations = 0;
    const auto hit_main = [&](u32 offset, u32 random) {
        const u8 piped = ram_.read8(static_cast<u32>(
            grim_byte_pipe_source(offset, cfg.engine.offset, psx::RAM_SIZE)));
        const u8 value = grim_byte_apply(cfg.engine, ram_.read8(offset), random, piped);
        ram_.write8(offset, value);
        cpu_.notify_code_write(offset, 1);
        hold(0, offset, value);
        ++mutations;
    };
    const auto hit_vram = [&](u32 index, u32 random) {
        const u16 old = gpu_.vram()[index];
        const u16 src = gpu_.vram()[grim_byte_pipe_source(index, cfg.engine.offset, kVramWords)];
        const u16 value = static_cast<u16>(
            grim_byte_apply(cfg.engine, static_cast<u8>(old), random, static_cast<u8>(src)) |
            (grim_byte_apply(cfg.engine, static_cast<u8>(old >> 8), random >> 8,
                 static_cast<u8>(src >> 8)) << 8));
        gpu_.corrupt_vram_word(index, value);
        hold(1, index, value);
        ++mutations;
    };
    const auto hit_spu = [&](u32 offset, u32 random) {
        const u8* spu = spu_.spu_ram_data();
        const u8 value = grim_byte_apply(cfg.engine, spu[offset], random,
            spu[grim_byte_pipe_source(offset, cfg.engine.offset, Spu::RAM_SIZE_BYTES)]);
        spu_.corrupt_ram_byte(offset, value);
        hold(2, offset, value);
        ++mutations;
    };

    std::uniform_real_distribution<double> unit_dist(0.0, 1.0);
    std::uniform_int_distribution<u32> byte_dist(0u, 0xFFu);
    if (cfg.every > 0) {
        // Every Nth byte (VRAM: every Nth pixel), at fixed positions; intensity is the
        // chance that each of them is hit in this pass.
        const double chance = static_cast<double>(cfg.intensity_percent) / 100.0;
        const auto take = [&]() { return chance >= 1.0 || unit_dist(ram_reaper_rng_) < chance; };
        if (target_main) {
            for (u32 a = cfg.range_start; a <= cfg.range_end; a += cfg.every) {
                if (take()) {
                    hit_main(a, byte_dist(ram_reaper_rng_));
                }
                if (cfg.range_end - a < cfg.every) {
                    break;
                }
            }
        }
        if (target_vram) {
            for (u32 i = 0; i < kVramWords; i += cfg.every) {
                if (take()) {
                    hit_vram(i, ram_reaper_rng_() & 0xFFFFu);
                }
            }
        }
        if (target_spu) {
            for (u32 a = 0; a < Spu::RAM_SIZE_BYTES; a += cfg.every) {
                if (take()) {
                    hit_spu(a, byte_dist(ram_reaper_rng_));
                }
            }
        }
        ram_reaper_total_mutations_.fetch_add(mutations, std::memory_order_acq_rel);
        return;
    }

    const double desired_writes =
        static_cast<double>(cfg.writes_per_frame) *
        (static_cast<double>(cfg.intensity_percent) / 100.0);
    u32 writes_this_frame = static_cast<u32>(std::floor(desired_writes));
    const double frac = desired_writes - static_cast<double>(writes_this_frame);
    if (unit_dist(ram_reaper_rng_) < frac) {
        ++writes_this_frame;
    }

    if (writes_this_frame == 0) {
        return;
    }

    // Add occasional bursty spikes for a cartridge-tilt-like feel.
    std::uniform_int_distribution<u32> pct_dist(0u, 99u);
    const u32 burst_chance = static_cast<u32>(cfg.intensity_percent * 0.35f);
    if (pct_dist(ram_reaper_rng_) < burst_chance) {
        const u32 burst_cap = std::max<u32>(1u, writes_this_frame / 2u + 1u);
        std::uniform_int_distribution<u32> burst_dist(1u, burst_cap);
        writes_this_frame += burst_dist(ram_reaper_rng_);
    }

    std::uniform_int_distribution<u32> addr_dist(cfg.range_start, cfg.range_end);
    std::uniform_int_distribution<u32> vram_dist(0u, kVramWords - 1u);
    std::uniform_int_distribution<u32> spu_dist(0u, Spu::RAM_SIZE_BYTES - 1u);
    std::uniform_int_distribution<u32> target_dist(0u, target_count - 1u);
    for (u32 i = 0; i < writes_this_frame; ++i) {
        const u32 target_index = target_dist(ram_reaper_rng_);
        u32 cursor = 0;
        if (target_main) {
            if (cursor == target_index) {
                const u32 offset = addr_dist(ram_reaper_rng_);
                hit_main(offset, byte_dist(ram_reaper_rng_));
                continue;
            }
            ++cursor;
        }
        if (target_vram) {
            if (cursor == target_index) {
                const u32 index = vram_dist(ram_reaper_rng_);
                hit_vram(index, ram_reaper_rng_() & 0xFFFFu);
                continue;
            }
            ++cursor;
        }
        if (target_spu) {
            if (cursor == target_index) {
                const u32 offset = spu_dist(ram_reaper_rng_);
                hit_spu(offset, byte_dist(ram_reaper_rng_));
                continue;
            }
        }
    }
    ram_reaper_total_mutations_.fetch_add(mutations, std::memory_order_acq_rel);
}

void System::grim_hardware_tick(bool frame_tick) {
    struct Target final : GrimHwTarget {
        System& s;
        explicit Target(System& sys) : s(sys) {}
        const u8* ram_view() const override { return s.ram_.data(); }
        const u16* vram_view() const override { return s.gpu_.vram(); }
        const u8* spu_view() const override { return s.spu_.spu_ram_data(); }
        void ram_put(u32 offset, u8 value) override {
            s.ram_.write8(offset, value);
            s.cpu_.notify_code_write(offset, 1);
        }
        void vram_put(u32 index, u16 value) override { s.gpu_.corrupt_vram_word(index, value); }
        void spu_put(u32 offset, u8 value) override { s.spu_.spu_ram_mut_data()[offset] = value; }
    } target(*this);
    if (frame_tick) {
        // How busy the bus was last frame: DMA words moved, 64K words = fully loaded.
        u64 words = 0;
        for (int ch = 0; ch < 7; ++ch) {
            words += dma_.debug_moved_words(ch);
        }
        const u64 delta = words >= grim_hw_dma_words_prev_ ? words - grim_hw_dma_words_prev_ : 0u;
        grim_hw_dma_words_prev_ = words;
        grim_hw_bus_load_q10_ = static_cast<u32>(std::min<u64>(1024u, delta * 1024u / 65536u));
    }
    grim_->apply_hardware(target, frame_tick, grim_hw_bus_load_q10_);
}

void System::apply_gpu_reaper_for_frame() {
    const GpuReaperConfig cfg = gpu_reaper_config();
    if (!cfg.enabled) {
        gpu_reaper_prev_enabled_ = false;
        gpu_reaper_rng_seeded_ = false;
        gpu_.set_reaper_pulse(0, 0, 0);
        return;
    }

    bool reseed = !gpu_reaper_rng_seeded_ || !gpu_reaper_prev_enabled_;
    if (cfg.use_custom_seed != gpu_reaper_prev_use_custom_seed_) {
        reseed = true;
    }
    if (cfg.use_custom_seed && (cfg.seed != gpu_reaper_prev_seed_)) {
        reseed = true;
    }

    if (reseed) {
        const u64 seed =
            cfg.use_custom_seed
                ? cfg.seed
                : ((static_cast<u64>(std::random_device{}()) << 32) ^
                   static_cast<u64>(std::random_device{}()));
        seed_mt19937(gpu_reaper_rng_, seed);
        gpu_reaper_last_seed_.store(seed, std::memory_order_release);
        gpu_reaper_rng_seeded_ = true;
    }

    gpu_reaper_prev_enabled_ = true;
    gpu_reaper_prev_use_custom_seed_ = cfg.use_custom_seed;
    gpu_reaper_prev_seed_ = cfg.seed;

    if (cfg.writes_per_frame == 0 || cfg.intensity_percent <= 0.0f) {
        return;
    }

    const u32 target_count = static_cast<u32>(cfg.affect_geometry ? 1u : 0u) +
        static_cast<u32>(cfg.affect_texture_state ? 1u : 0u) +
        static_cast<u32>(cfg.affect_display_state ? 1u : 0u);
    if (target_count == 0) {
        return;
    }

    const double desired_writes =
        static_cast<double>(cfg.writes_per_frame) *
        (static_cast<double>(cfg.intensity_percent) / 100.0);
    u32 writes_this_frame = static_cast<u32>(std::floor(desired_writes));
    const double frac = desired_writes - static_cast<double>(writes_this_frame);
    std::uniform_real_distribution<double> unit_dist(0.0, 1.0);
    if (unit_dist(gpu_reaper_rng_) < frac) {
        ++writes_this_frame;
    }
    if (writes_this_frame == 0) {
        return;
    }

    std::uniform_int_distribution<u32> pct_dist(0u, 99u);
    const u32 burst_chance = static_cast<u32>(cfg.intensity_percent * 0.40f);
    if (pct_dist(gpu_reaper_rng_) < burst_chance) {
        const u32 burst_cap = std::max<u32>(1u, writes_this_frame / 2u + 1u);
        std::uniform_int_distribution<u32> burst_dist(1u, burst_cap);
        writes_this_frame += burst_dist(gpu_reaper_rng_);
    }

    std::uniform_int_distribution<u32> target_dist(0u, target_count - 1u);
    u32 geometry_mutations = 0;
    u32 texture_mutations = 0;
    u64 mutations = 0;
    for (u32 i = 0; i < writes_this_frame; ++i) {
        const u32 target_index = target_dist(gpu_reaper_rng_);
        u32 cursor = 0;
        if (cfg.affect_geometry) {
            if (cursor == target_index) {
                ++geometry_mutations;
                ++mutations;
                continue;
            }
            ++cursor;
        }
        if (cfg.affect_texture_state) {
            if (cursor == target_index) {
                ++texture_mutations;
                ++mutations;
                continue;
            }
            ++cursor;
        }
        if (cfg.affect_display_state && cursor == target_index) {
            gpu_.corrupt_render_state(6u + (gpu_reaper_rng_() % 3u),
                gpu_reaper_rng_());
            ++mutations;
        }
    }
    gpu_.set_reaper_pulse(geometry_mutations, texture_mutations, gpu_reaper_rng_());
    gpu_reaper_total_mutations_.fetch_add(mutations, std::memory_order_acq_rel);
}

void System::apply_sound_reaper_for_frame() {
    const SoundReaperConfig cfg = sound_reaper_config();
    if (!cfg.enabled) {
        sound_reaper_prev_enabled_ = false;
        sound_reaper_rng_seeded_ = false;
        return;
    }

    bool reseed = !sound_reaper_rng_seeded_ || !sound_reaper_prev_enabled_;
    if (cfg.use_custom_seed != sound_reaper_prev_use_custom_seed_) {
        reseed = true;
    }
    if (cfg.use_custom_seed && (cfg.seed != sound_reaper_prev_seed_)) {
        reseed = true;
    }

    if (reseed) {
        const u64 seed =
            cfg.use_custom_seed
                ? cfg.seed
                : ((static_cast<u64>(std::random_device{}()) << 32) ^
                   static_cast<u64>(std::random_device{}()));
        seed_mt19937(sound_reaper_rng_, seed);
        sound_reaper_last_seed_.store(seed, std::memory_order_release);
        sound_reaper_rng_seeded_ = true;
    }

    sound_reaper_prev_enabled_ = true;
    sound_reaper_prev_use_custom_seed_ = cfg.use_custom_seed;
    sound_reaper_prev_seed_ = cfg.seed;

    if (cfg.writes_per_frame == 0 || cfg.intensity_percent <= 0.0f) {
        return;
    }

    const u32 target_count = static_cast<u32>(cfg.affect_pitch ? 1u : 0u) +
        static_cast<u32>(cfg.affect_envelope ? 1u : 0u) +
        static_cast<u32>(cfg.affect_reverb ? 1u : 0u) +
        static_cast<u32>(cfg.affect_mixer ? 1u : 0u);
    if (target_count == 0) {
        return;
    }

    const double desired_writes =
        static_cast<double>(cfg.writes_per_frame) *
        (static_cast<double>(cfg.intensity_percent) / 100.0);
    u32 writes_this_frame = static_cast<u32>(std::floor(desired_writes));
    const double frac = desired_writes - static_cast<double>(writes_this_frame);
    std::uniform_real_distribution<double> unit_dist(0.0, 1.0);
    if (unit_dist(sound_reaper_rng_) < frac) {
        ++writes_this_frame;
    }
    if (writes_this_frame == 0) {
        return;
    }

    std::uniform_int_distribution<u32> pct_dist(0u, 99u);
    const u32 burst_chance = static_cast<u32>(cfg.intensity_percent * 0.35f);
    if (pct_dist(sound_reaper_rng_) < burst_chance) {
        const u32 burst_cap = std::max<u32>(1u, writes_this_frame / 2u + 1u);
        std::uniform_int_distribution<u32> burst_dist(1u, burst_cap);
        writes_this_frame += burst_dist(sound_reaper_rng_);
    }

    std::uniform_int_distribution<u32> target_dist(0u, target_count - 1u);
    u64 mutations = 0;
    for (u32 i = 0; i < writes_this_frame; ++i) {
        const u32 target_index = target_dist(sound_reaper_rng_);
        u32 cursor = 0;
        if (cfg.affect_pitch) {
          if (cursor == target_index) {
            spu_.corrupt_runtime_state(sound_reaper_rng_() % 1u, sound_reaper_rng_());
            ++mutations;
            continue;
          }
          ++cursor;
        }
        if (cfg.affect_envelope) {
          if (cursor == target_index) {
            spu_.corrupt_runtime_state(1u + (sound_reaper_rng_() % 2u), sound_reaper_rng_());
            ++mutations;
            continue;
          }
          ++cursor;
        }
        if (cfg.affect_reverb) {
          if (cursor == target_index) {
            spu_.corrupt_runtime_state(3u + (sound_reaper_rng_() % 2u), sound_reaper_rng_());
            ++mutations;
            continue;
          }
          ++cursor;
        }
        if (cfg.affect_mixer && cursor == target_index) {
          spu_.corrupt_runtime_state(5u + (sound_reaper_rng_() % 3u), sound_reaper_rng_());
          ++mutations;
        }
    }
    sound_reaper_total_mutations_.fetch_add(mutations, std::memory_order_acq_rel);
}

void System::step() {
    cpu_.step();
    sync_spu_to_cpu();
}

void System::spu_dma_write(u32 val) {
    sync_spu_to_cpu();
    spu_.dma_write(val);
}

u32 System::cdrom_dma_word_cycles() const {
    // The CD-ROM sits on an 8-bit bus whose timing the program sets: access
    // time in bits 4-7 of its delay register, plus the shared recovery (bit 8)
    // and minimum (bit 11) times of COM_DELAY.
    const u32 delay = mem_ctrl_[0x18 / 4];
    const u32 common = mem_ctrl_[0x20 / 4];
    u32 byte_cycles = ((delay >> 4) & 0xFu) + 2u;
    if ((delay & 0x100u) != 0u && (common & 0xFu) != 0u) {
        byte_cycles += (common & 0xFu) - 1u;
    }
    if ((delay & 0x800u) != 0u) {
        byte_cycles = std::max(byte_cycles, ((common >> 12) & 0xFu) + 2u);
    }
    return byte_cycles * 4u;
}

u32 System::spu_dma_read() {
    sync_spu_to_cpu();
    return spu_.dma_read();
}

// Sync-on-access for the event-scheduled devices. Constructed at the top of an
// I/O access: it advances the addressed device to the exact cycle of the
// access, and afterwards lets the scheduler re-evaluate device deadlines if the
// access may have changed them.
struct System::IoScope {
    System& sys;
    bool notify = false;
    IoScope(System& s, u32 io, bool write) : sys(s) {
        if (io >= 0x100 && io < 0x130) {
            sys.sync_timers(sys.device_cpu_cycle());
            notify = write;
        } else if (io >= 0x800 && io < 0x804) {
            sys.sync_cdrom(sys.device_cpu_cycle());
            // Only the index/status port (0x800) read is free of side effects.
            notify = write || io != 0x800;
        } else if (io >= 0x820 && io < 0x828) {
            sys.sync_mdec(sys.device_cpu_cycle());
            notify = write || io == 0x820;
        } else if (io >= 0x080 && io < 0x100) {
            // A CHCR write can start a transfer that reads/writes the CD-ROM
            // and MDEC immediately.
            if (write) {
                sys.sync_cdrom(sys.device_cpu_cycle());
                sys.sync_mdec(sys.device_cpu_cycle());
            }
            notify = write;
        } else if (io >= 0xC00 && io < 0x1000) {
            notify = write;
        } else if (write && io >= 0x814 && io < 0x818) {
            // GP1 can change the resolution, and with it timer 0's rate, or let
            // a waiting transfer start.
            if (sys.timers_.uses_dot_clock()) {
                sys.sync_timers(sys.device_cpu_cycle());
            }
            notify = true;
        } else if (!write && io >= 0x810 && io < 0x814) {
            // Reading the last word of a VRAM area lets the next command in.
            notify = sys.dma_.waiting(2);
        }
    }
    ~IoScope() {
        if (notify) {
            sys.note_device_state_changed();
        }
    }
};

// ── Memory Bus ─────────────────────────────────────────────────────
// The PS1 memory map translated to hardware component dispatches.

u8 System::read8(u32 addr) {
    static BusWarnLimiter unhandled_r8_io;
    static BusWarnLimiter unhandled_r8;
    u32 phys = psx::mask_address(addr);
    if (g_trace_bus && phys >= 0x1F801000 && phys < 0x1F803000) {
        static u64 bus_r8_count = 0;
        if (trace_should_log(bus_r8_count, g_trace_burst_bus, g_trace_stride_bus)) {
            LOG_DEBUG("BUS: R8  addr=0x%08X phys=0x%08X", addr, phys);
        }
    }

    u32 ram_addr = 0;
    const u32 mapped_ram_size = mapped_main_ram_size_from_reg(ram_size_);
    if (map_main_ram_address(addr, phys, mapped_ram_size, ram_addr)) {
        const u8 value = ram_.read8(ram_addr);
        if (g_log_fmv_diagnostics) {
            maybe_log_rr4_str_header_read(ram_addr, value, 1, cpu_.pc(),
                cpu_.cycle_count(), bus_access_from_dma_);
        }
        debug_note_main_ram_read(ram_addr, value, 1);
        return value;
    }

    // BIOS
    if (phys >= psx::BIOS_BASE &&
        static_cast<u64>(phys) <
        (static_cast<u64>(psx::BIOS_BASE) + bios_.mapped_size()))
        return bios_.read8(phys - psx::BIOS_BASE);

    // Scratchpad (1 KiB mirrored within 0x1F800000-0x1F800FFF).
    if (phys >= 0x1F800000 && phys < 0x1F801000)
        return ram_.scratch_read8(phys - 0x1F800000);

    // I/O Ports
    if (phys >= 0x1F801000 && phys < 0x1F803000) {
        u32 io = phys - 0x1F801000;
        IoScope io_scope(*this, io, false);
        // Unused timer/peripheral gap before CDROM/MDEC/GPU/SPU.
        if (io >= 0x130 && io < 0x800) {
            return 0xFF;
        }
        // SIO (controller/memory card)
        if (io >= 0x040 && io < 0x050) {
            note_sio_io(phys);
            sync_sio_to_cpu();
            // A read can pop the RX FIFO or acknowledge; only a deadline that
            // moves into the running slice needs a scheduler boundary.
            const u8 value = sio_.read8(io - 0x040);
            note_device_state_changed();
            return value;
        }
        // Timers
        if (io >= 0x100 && io < 0x130) {
            const u32 word = timers_.read((io - 0x100) & ~0x3u) & 0xFFFFu;
            return static_cast<u8>(word >> ((io & 0x3u) * 8u));
        }
        // GPUSTAT
        if (io >= 0x814 && io < 0x818)
            return static_cast<u8>(gpu_.read_stat() >> ((io & 0x3u) * 8u));
        // SPU
        if (io >= 0xC00 && io < 0xFD0) {
            sync_spu_to_cpu();
            const u16 half = spu_.read16((io - 0xC00) & ~0x1u);
            return static_cast<u8>(half >> ((io & 0x1u) * 8u));
        }
        // SIO (serial port) - not used by most games, return open bus
        if (io >= 0x050 && io < 0x060) {
            return 0xFF;
        }
        // RAM Size (low byte)
        if (io == 0x060) {
            return ram_size_ & 0xFF;
        }
        // Interrupt controller
        if (io >= 0x070 && io < 0x078) {
            return static_cast<u8>(irq_.read(io - 0x070) & 0xFFu);
        }
        // DMA registers (byte access)
        if (io >= 0x080 && io < 0x100) {
            const u32 dma_off = (io - 0x080) & ~0x3u;
            const u32 word = dma_.read(dma_off);
            const u32 shift = (io & 0x3u) * 8u;
            return static_cast<u8>((word >> shift) & 0xFFu);
        }
        // CDROM
        if (io >= 0x800 && io < 0x804) {
            note_cdrom_io(phys);
            return cdrom_.read8(io - 0x800);
        }
        // MDEC
        if (io >= 0x820 && io < 0x828) {
            const u32 reg = (io & 0x4u) ? mdec_.read_status() : mdec_.read_data();
            const u32 shift = (io & 0x3u) * 8u;
            return static_cast<u8>((reg >> shift) & 0xFFu);
        }
        // Expansion 2 / peripheral gap / open bus
        if (phys >= 0x1F801FD0 && phys < 0x1F802000)
            return 0xFF;
        if (phys == 0x1F802041)
            return post_reg_;
        if (phys >= 0x1F802000)
            return 0xFF;

        log_unhandled_bus_read(unhandled_r8_io, "read8", phys, true);
        return 0xFF;
    }

    // Expansion 1
    if (phys >= 0x1F000000 && phys < 0x1F800000)
        return 0xFF;
    // Unmapped physical space behaves like open bus.
    if (is_unmapped_physical(phys, mapped_ram_size))
        return 0xFF;

    log_unhandled_bus_read(unhandled_r8, "read8", phys, false);
    return 0xFF;
}

u16 System::read16(u32 addr) {
    static BusWarnLimiter unhandled_r16_io;
    static BusWarnLimiter unhandled_r16;
    u32 phys = psx::mask_address(addr);
    if (g_trace_bus && phys >= 0x1F801000 && phys < 0x1F803000) {
        static u64 bus_r16_count = 0;
        if (trace_should_log(bus_r16_count, g_trace_burst_bus,
            g_trace_stride_bus)) {
            LOG_DEBUG("BUS: R16 addr=0x%08X phys=0x%08X", addr, phys);
        }
    }

    u32 ram_addr = 0;
    const u32 mapped_ram_size = mapped_main_ram_size_from_reg(ram_size_);
    if (map_main_ram_address(addr, phys, mapped_ram_size, ram_addr)) {
        const u16 value = ram_.read16(ram_addr);
        if (g_log_fmv_diagnostics) {
            maybe_log_rr4_str_header_read(ram_addr, value, 2, cpu_.pc(),
                cpu_.cycle_count(), bus_access_from_dma_);
        }
        debug_note_main_ram_read(ram_addr, value, 2);
        return value;
    }
    if (phys >= psx::BIOS_BASE &&
        static_cast<u64>(phys) <
        (static_cast<u64>(psx::BIOS_BASE) + bios_.mapped_size()))
        return bios_.read16(phys - psx::BIOS_BASE);
    if (phys >= 0x1F800000 && phys < 0x1F801000)
        return ram_.scratch_read16(phys - 0x1F800000);

    if (phys >= 0x1F801000 && phys < 0x1F803000) {
        u32 io = phys - 0x1F801000;
        IoScope io_scope(*this, io, false);
        // Unused timer/peripheral gap before CDROM/MDEC/GPU/SPU.
        if (io >= 0x130 && io < 0x800) {
            return 0xFFFF;
        }
        // Interrupt controller
        if (io >= 0x070 && io < 0x078)
            return static_cast<u16>(irq_.read(io - 0x070));
        // DMA registers (halfword access)
        if (io >= 0x080 && io < 0x100) {
            const u32 dma_off = (io - 0x080) & ~0x3u;
            const u32 word = dma_.read(dma_off);
            const u32 shift = (io & 0x2u) * 8u;
            return static_cast<u16>((word >> shift) & 0xFFFFu);
        }
        // Timers
        if (io >= 0x100 && io < 0x130)
            return static_cast<u16>(timers_.read(io - 0x100));
        // PAD registers (0x1F801040-0x1F80104F)
        if (io >= 0x040 && io < 0x050) {
            note_sio_io(phys);
            sync_sio_to_cpu();
            // A read can pop the RX FIFO or acknowledge; only a deadline that
            // moves into the running slice needs a scheduler boundary.
            const u16 value = sio_.read16(io - 0x040);
            note_device_state_changed();
            return value;
        }
        // SIO registers (0x1F801050-0x1F80105F) - not used by most games, return open bus
        if (io >= 0x050 && io < 0x060) {
            // Note: serial port not implemented - return open bus value
            return 0xFFFF;
        }
        // CDROM
        if (io >= 0x800 && io < 0x804) {
            note_cdrom_io(phys);
            // The drive sits on an 8-bit bus that does not count the address
            // up: a wide access repeats the same port for every byte.
            const u32 port = io - 0x800;
            const u16 lo = cdrom_.read8(port);
            const u16 hi = cdrom_.read8(port);
            return lo | static_cast<u16>(hi << 8);
        }
        // GPUSTAT
        if (io >= 0x814 && io < 0x818)
            return static_cast<u16>(gpu_.read_stat() >> ((io & 0x2u) * 8u));
        // MDEC
        if (io >= 0x820 && io < 0x828) {
            const u32 reg = (io & 0x4u) ? mdec_.read_status() : mdec_.read_data();
            const u32 shift = (io & 0x2u) ? 16u : 0u;
            return static_cast<u16>((reg >> shift) & 0xFFFFu);
        }
        // Peripheral gap before Expansion 2 / open bus
        if (phys >= 0x1F801FD0 && phys < 0x1F802000)
            return 0xFFFF;
        // SPU
        if (io >= 0xC00 && io < 0x1000) {
            sync_spu_to_cpu();
            return spu_.read16(io - 0xC00);
        }

        log_unhandled_bus_read(unhandled_r16_io, "read16", phys, true);
        return 0xFFFF;
    }
    // Expansion 1
    if (phys >= 0x1F000000 && phys < 0x1F800000)
        return 0xFFFF;
    if (is_unmapped_physical(phys, mapped_ram_size))
        return 0xFFFF;
    log_unhandled_bus_read(unhandled_r16, "read16", phys, false);
    return 0xFFFF;
}

u32 System::read32(u32 addr) {
    static BusWarnLimiter unhandled_r32_io;
    static BusWarnLimiter unhandled_r32;
    u32 phys = psx::mask_address(addr);
    if (g_trace_bus && phys >= 0x1F801000 && phys < 0x1F803000) {
        static u64 bus_r32_count = 0;
        if (trace_should_log(bus_r32_count, g_trace_burst_bus,
            g_trace_stride_bus)) {
            LOG_DEBUG("BUS: R32 addr=0x%08X phys=0x%08X", addr, phys);
        }
    }

    u32 ram_addr = 0;
    const u32 mapped_ram_size = mapped_main_ram_size_from_reg(ram_size_);
    if (map_main_ram_address(addr, phys, mapped_ram_size, ram_addr)) {
        const u32 value = ram_.read32(ram_addr);

        if (g_log_fmv_diagnostics) {

            maybe_log_rr4_str_header_read(ram_addr, value, 4, cpu_.pc(),

                cpu_.cycle_count(), bus_access_from_dma_);

        }
        debug_note_main_ram_read(ram_addr, value, 4);
        return value;
    }
    if (phys >= psx::BIOS_BASE &&
        static_cast<u64>(phys) <
        (static_cast<u64>(psx::BIOS_BASE) + bios_.mapped_size()))
        return bios_.read32(phys - psx::BIOS_BASE);
    if (phys >= 0x1F800000 && phys < 0x1F801000)
        return ram_.scratch_read32(phys - 0x1F800000);

    if (phys >= 0x1F801000 && phys < 0x1F803000) {
        u32 io = phys - 0x1F801000;
        IoScope io_scope(*this, io, false);
        // Unused timer/peripheral gap before CDROM/MDEC/GPU/SPU.
        if (io >= 0x130 && io < 0x800) {
            return 0xFFFFFFFFu;
        }
        // Memory control
        if (io < 0x024)
            return mem_ctrl_[io / 4];
        // RAM size
        if (io == 0x060) {
            log_ram_size_access("read", ram_size_, cpu_.pc(), cpu_.reg(29),
                cpu_.reg(31));
            return ram_size_;
        }
        // Interrupt controller
        if (io >= 0x070 && io < 0x078)
            return irq_.read(io - 0x070);
        // DMA
        if (io >= 0x080 && io < 0x100)
            return dma_.read(io - 0x080);
        // Timers
        if (io >= 0x100 && io < 0x130)
            return timers_.read(io - 0x100);
        // SIO (controller/memory card)
        if (io >= 0x040 && io < 0x050) {
            note_sio_io(phys);
            sync_sio_to_cpu();
            // A read can pop the RX FIFO or acknowledge; only a deadline that
            // moves into the running slice needs a scheduler boundary.
            const u32 value = sio_.read32(io - 0x040);
            note_device_state_changed();
            return value;
        }
        // GPU
        if (io == 0x810)
            return gpu_.read_data();
        if (io == 0x814)
            return gpu_.read_stat();
        // CDROM
        if (io >= 0x800 && io < 0x804) {
            note_cdrom_io(phys);
            u32 word = 0;
            for (u32 i = 0; i < 4u; ++i) { // same port for every byte
                word |= static_cast<u32>(cdrom_.read8(io - 0x800)) << (i * 8u);
            }
            return word;
        }
        // MDEC
        if (io == 0x820) {
            return mdec_.read_data();
        }
        if (io == 0x824) {
            return mdec_.read_status();
        }
        // Peripheral gap before Expansion 2 / open bus
        if (phys >= 0x1F801FD0 && phys < 0x1F802000)
            return 0xFFFFFFFFu;
        // SPU
        if (io >= 0xC00 && io < 0x1000) {
            sync_spu_to_cpu();
            u16 lo = spu_.read16(io - 0xC00);
            u16 hi = spu_.read16(io - 0xC00 + 2);
            return lo | (static_cast<u32>(hi) << 16);
        }
        // Silently ignore other I/O offsets to prevent performance collapse from log floods
        return 0xFFFFFFFFu;
    }

    // Expansion 1
    if (phys >= 0x1F000000 && phys < 0x1F800000)
        return 0xFFFFFFFF;

    // KSEG2 (cache control)
    if (addr == 0xFFFE0130)
        return cache_ctrl_;
    if (is_unmapped_physical(phys, mapped_ram_size))
        return 0xFFFFFFFFu;

    log_unhandled_bus_read(unhandled_r32, "read32", phys, false);
    return 0xFFFFFFFFu;
}

void System::write8(u32 addr, u8 val) {
    static BusWarnLimiter unhandled_w8_io;
    static BusWarnLimiter unhandled_w8;
    u32 phys = psx::mask_address(addr);
    if (g_trace_bus && phys >= 0x1F801000 && phys < 0x1F803000) {
        static u64 bus_w8_count = 0;
        if (trace_should_log(bus_w8_count, g_trace_burst_bus, g_trace_stride_bus)) {
            LOG_DEBUG("BUS: W8  addr=0x%08X phys=0x%08X val=0x%02X", addr, phys, val);
        }
    }

    u32 ram_addr = 0;
    const u32 mapped_ram_size = mapped_main_ram_size_from_reg(ram_size_);
    if (map_main_ram_address(addr, phys, mapped_ram_size, ram_addr)) {
        if (g_ram_watch_diagnostics) {
            maybe_log_ram_watch_write(phys, val, 1);
        }
        if (g_log_fmv_diagnostics && ram_addr >= 0x000A6500u &&
            ram_addr < 0x000A6540u) {
            static u32 rr4_node2_w8_logs = 0;
            if (rr4_node2_w8_logs < 128u) {
                ++rr4_node2_w8_logs;
                const u8 old_val = ram_.read8(ram_addr);
                LOG_WARN(
                    "BUS: rr4-node W8 0x%08X old=0x%02X new=0x%02X pc=0x%08X cyc=%llu",
                    ram_addr, static_cast<unsigned>(old_val),
                    static_cast<unsigned>(val), cpu_.pc(),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            }
        }
        if (g_log_fmv_diagnostics && ram_addr >= 0x00006D00u &&
            ram_addr < 0x00006E00u) {
            static u32 low_node_w8_logs = 0;
            if (low_node_w8_logs < 128u) {
                ++low_node_w8_logs;
                const u8 old_val = ram_.read8(ram_addr);
                LOG_WARN(
                    "BUS: low-node W8 0x%08X old=0x%02X new=0x%02X pc=0x%08X cyc=%llu",
                    ram_addr, static_cast<unsigned>(old_val),
                    static_cast<unsigned>(val), cpu_.pc(),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            }
        }
        if (g_log_fmv_diagnostics && ram_addr >= 0x00000100u &&
            ram_addr < 0x00000120u) {
            static u32 low_100_w8_logs = 0;
            const u8 old_val = ram_.read8(ram_addr);
            if (low_100_w8_logs < 128u) {
                ++low_100_w8_logs;
                LOG_WARN(
                    "BUS: low-100 W8 0x%08X old=0x%02X new=0x%02X pc=0x%08X cyc=%llu",
                    ram_addr, static_cast<unsigned>(old_val),
                    static_cast<unsigned>(val), cpu_.pc(),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            }
            if (cpu_.cycle_count() >= 300000000ull && old_val != val) {
                static u32 low_100_w8_change_logs = 0;
                if (low_100_w8_change_logs < 256u) {
                    ++low_100_w8_change_logs;
                    LOG_WARN(
                        "BUS: low-100 W8-change 0x%08X old=0x%02X new=0x%02X pc=0x%08X cyc=%llu",
                        ram_addr, static_cast<unsigned>(old_val),
                        static_cast<unsigned>(val), cpu_.pc(),
                        static_cast<unsigned long long>(cpu_.cycle_count()));
                }
            }
        }
        if (g_log_fmv_diagnostics && ram_addr >= 0x001F0680u &&
            ram_addr < 0x001F06C0u) {
            static u32 gt2_wait_w8_logs = 0;
            if (gt2_wait_w8_logs < 256u) {
                ++gt2_wait_w8_logs;
                const u8 old_val = ram_.read8(ram_addr);
                LOG_WARN(
                    "BUS: GT2 wait W8 0x%08X old=0x%02X new=0x%02X pc=0x%08X ra=0x%08X cyc=%llu flag=0x%02X",
                    ram_addr, static_cast<unsigned>(old_val),
                    static_cast<unsigned>(val), cpu_.pc(), cpu_.reg(31),
                    static_cast<unsigned long long>(cpu_.cycle_count()),
                    static_cast<unsigned>(ram_.read8(0x001F06A6u)));
            }
        }
        ram_.write8(ram_addr, val);
        cpu_.notify_code_write(ram_addr, 1);
        debug_note_main_ram_write(ram_addr, val, 1);
        return;
    }
    if (phys >= 0x1F800000 && phys < 0x1F801000) {
        ram_.scratch_write8(phys - 0x1F800000, val);
        cpu_.notify_code_write(phys, 1);
        return;
    }
    if (phys >= psx::BIOS_BASE &&
        static_cast<u64>(phys) <
        (static_cast<u64>(psx::BIOS_BASE) + bios_.mapped_size())) {
        bios_.write8(phys - psx::BIOS_BASE, val);
        cpu_.notify_code_write(phys, 1);
        return;
    }

    if (phys >= 0x1F801000 && phys < 0x1F803000) {
        u32 io = phys - 0x1F801000;
        IoScope io_scope(*this, io, true);
        // Unused timer/peripheral gap before CDROM/MDEC/GPU/SPU.
        if (io >= 0x130 && io < 0x800) {
            return;
        }
        // SIO (controller/memory card)
        if (io >= 0x040 && io < 0x050) {
            note_sio_io(phys);
            sync_sio_to_cpu();
            cpu_timing_boundary_requested_ = true;
            sio_.write8(io - 0x040, val);
            return;
        }
        if (io >= 0x070 && io < 0x078) {
            irq_.write(io - 0x070, val);
            return;
        }
        if (io >= 0x080 && io < 0x100) {
            const u32 dma_off = (io - 0x080) & ~0x3u;
            const u32 shift = (io & 0x3u) * 8u;
            const u32 mask = 0xFFu << shift;
            u32 merged =
                (dma_.read(dma_off) & ~mask) | (static_cast<u32>(val) << shift);
            if (dma_off == 0x74u) {
                // DICR bits 24-30 are write-one-to-clear. For sub-word writes,
                // do not let the read/merge path re-write flag bits that the CPU
                // did not actually touch.
                merged &= ~(0x7F000000u & ~mask);
            }
            dma_.write(dma_off, merged);
            return;
        }
        if (io >= 0x800 && io < 0x804) {
            note_cdrom_io(phys);
            cdrom_.write8(io - 0x800, val);
            return;
        }
        if (io >= 0x810 && io < 0x818) {
            const u32 reg = io & ~0x3u;
            const u32 shift = (io & 0x3u) * 8u;
            const u32 mask = 0xFFu << shift;
            if (reg == 0x810) {
                gpu_gp0_shadow_ =
                    (gpu_gp0_shadow_ & ~mask) | (static_cast<u32>(val) << shift);
                gpu_gp0_shadow_mask_ |= mask;
                if (gpu_gp0_shadow_mask_ == 0xFFFFFFFFu) {
                    gpu_gp0(gpu_gp0_shadow_);
                    gpu_gp0_shadow_ = 0;
                    gpu_gp0_shadow_mask_ = 0;
                }
            }
            if (reg == 0x814) {
                gpu_gp1_shadow_ =
                    (gpu_gp1_shadow_ & ~mask) | (static_cast<u32>(val) << shift);
                gpu_gp1_shadow_mask_ |= mask;
                if (gpu_gp1_shadow_mask_ == 0xFFFFFFFFu) {
                    gpu_.gp1(gpu_gp1_shadow_);
                    gpu_gp1_shadow_ = 0;
                    gpu_gp1_shadow_mask_ = 0;
                }
            }
            return;
        }
        if (io >= 0x820 && io < 0x828) {
            const u32 reg = io & ~0x3u;
            const u32 shift = (io & 0x3u) * 8u;
            const u32 mask = 0xFFu << shift;
            if (reg == 0x820) {
                mdec_command_shadow_ =
                    (mdec_command_shadow_ & ~mask) | (static_cast<u32>(val) << shift);
                mdec_command_shadow_mask_ |= mask;
                if (mdec_command_shadow_mask_ == 0xFFFFFFFFu) {
                    mdec_.write_command(mdec_command_shadow_);
                    mdec_command_shadow_ = 0;
                    mdec_command_shadow_mask_ = 0;
                }
            }
            if (reg == 0x824) {
                mdec_control_shadow_ =
                    (mdec_control_shadow_ & ~mask) | (static_cast<u32>(val) << shift);
                mdec_control_shadow_mask_ |= mask;
                if (mdec_control_shadow_mask_ == 0xFFFFFFFFu) {
                    mdec_.write_control(mdec_control_shadow_);
                    mdec_control_shadow_ = 0;
                    mdec_control_shadow_mask_ = 0;
                }
            }
            return;
        }
        // Expansion 2 (POST register, etc.)
        if (phys == 0x1F802041) {
            post_reg_ = val;
            return;
        }
        if (phys >= 0x1F802000)
            return;
        ++unhandled_w8_io.total;
        if (phys == unhandled_w8_io.last_addr) {
            ++unhandled_w8_io.suppressed;
            // Silently ignore other I/O offsets to prevent performance collapse from log floods
            if (unhandled_w8_io.suppressed <= 3u ||
                (unhandled_w8_io.suppressed % 256u) == 0u) {
                log_unhandled_bus_write("write8", phys, val, true,
                                        unhandled_w8_io.suppressed,
                                        unhandled_w8_io.total);
            }
            return;
        }
        if (unhandled_w8_io.suppressed > 3u) {
            LOG_WARN("BUS: Previous unhandled write8 at I/O 0x%08X repeated %llu times",
                     unhandled_w8_io.last_addr,
                     static_cast<unsigned long long>(unhandled_w8_io.suppressed));
        }
        unhandled_w8_io.last_addr = phys;
        unhandled_w8_io.suppressed = 0;
        log_unhandled_bus_write("write8", phys, val, true, 0, unhandled_w8_io.total);
        return;
    }

    // Unmapped region between I/O/Expansion2 and BIOS (silently ignore)
    if (phys >= 0x1F803000 && phys < 0x1FC00000)
        return;


    if (phys >= 0x1F000000 && phys < 0x1F800000)
        return; // Expansion 1
    if (is_unmapped_physical(phys, mapped_ram_size))
        return;

    ++unhandled_w8.total;
    if (phys == unhandled_w8.last_addr) {
        ++unhandled_w8.suppressed;
        if (unhandled_w8.suppressed <= 3u ||
            (unhandled_w8.suppressed % 256u) == 0u) {
            log_unhandled_bus_write("write8", phys, val, false,
                                    unhandled_w8.suppressed,
                                    unhandled_w8.total);
        }
        return;
    }
    if (unhandled_w8.suppressed > 3u) {
        LOG_WARN("BUS: Previous unhandled write8 at 0x%08X repeated %llu times",
                 unhandled_w8.last_addr,
                 static_cast<unsigned long long>(unhandled_w8.suppressed));
    }
    unhandled_w8.last_addr = phys;
    unhandled_w8.suppressed = 0;
    log_unhandled_bus_write("write8", phys, val, false, 0, unhandled_w8.total);
}

bool System::store_whole_register(u32 addr, u32 reg, u32 bytes) {
    // The CPU drives all 32 bits of the register whatever the store's width,
    // and the on-chip devices take as many as they have. A console does so for
    // every register below (ps1-tests cpu/io-access-bitwidth). Stores that do
    // not start at the register keep going through the byte lanes.
    const u32 phys = psx::mask_address(addr);
    if (phys < 0x1F801000u || phys >= 0x1F802000u) {
        return false;
    }
    const u32 io = phys - 0x1F801000u;
    const bool word_aligned = (io & 0x3u) == 0;
    // Interrupt controller and DMA: 32-bit registers.
    if (word_aligned && ((io >= 0x070 && io < 0x078) ||
                         (io >= 0x080 && io < 0x100))) {
        write32(addr, reg);
        return true;
    }
    if (bytes != 1u) {
        return false; // halfword stores already fill a 16-bit register
    }
    // Pad port (except its data byte), timers and SPU: 16-bit registers.
    if ((word_aligned && io >= 0x100 && io < 0x130) ||
        (io >= 0x048 && io < 0x050 && (io & 0x1u) == 0)) {
        write16(addr, static_cast<u16>(reg));
        return true;
    }
    if (io >= 0xC00) {
        if ((io & 0x1u) == 0) { // the SPU ignores bytes at odd addresses
            write16(addr, static_cast<u16>(reg));
        }
        return true;
    }
    return false;
}

void System::cpu_store8(u32 addr, u32 reg) {
    if (!store_whole_register(addr, reg, 1u)) {
        write8(addr, static_cast<u8>(reg));
    }
}

void System::cpu_store16(u32 addr, u32 reg) {
    if (!store_whole_register(addr, reg, 2u)) {
        write16(addr, static_cast<u16>(reg));
    }
}

void System::write16(u32 addr, u16 val) {
    static BusWarnLimiter unhandled_w16_io;
    static BusWarnLimiter unhandled_w16;
    u32 phys = psx::mask_address(addr);
    if (g_trace_bus && phys >= 0x1F801000 && phys < 0x1F803000) {
        static u64 bus_w16_count = 0;
        if (trace_should_log(bus_w16_count, g_trace_burst_bus,
            g_trace_stride_bus)) {
            LOG_DEBUG("BUS: W16 addr=0x%08X phys=0x%08X val=0x%04X", addr, phys, val);
        }
    }

    u32 ram_addr = 0;
    const u32 mapped_ram_size = mapped_main_ram_size_from_reg(ram_size_);
    if (map_main_ram_address(addr, phys, mapped_ram_size, ram_addr)) {
        if (g_ram_watch_diagnostics) {
            maybe_log_ram_watch_write(phys, val, 2);
        }
        if (g_log_fmv_diagnostics && ram_addr >= 0x000A6500u &&
            ram_addr < 0x000A6540u) {
            static u32 rr4_node2_w16_logs = 0;
            if (rr4_node2_w16_logs < 128u) {
                ++rr4_node2_w16_logs;
                const u16 old_val = ram_.read16(ram_addr);
                LOG_WARN(
                    "BUS: rr4-node W16 0x%08X old=0x%04X new=0x%04X pc=0x%08X cyc=%llu",
                    ram_addr, static_cast<unsigned>(old_val),
                    static_cast<unsigned>(val), cpu_.pc(),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            }
        }
        if (g_log_fmv_diagnostics && ram_addr >= 0x00006D00u &&
            ram_addr < 0x00006E00u) {
            static u32 low_node_w16_logs = 0;
            if (low_node_w16_logs < 128u) {
                ++low_node_w16_logs;
                const u16 old_val = ram_.read16(ram_addr);
                LOG_WARN(
                    "BUS: low-node W16 0x%08X old=0x%04X new=0x%04X pc=0x%08X cyc=%llu",
                    ram_addr, static_cast<unsigned>(old_val),
                    static_cast<unsigned>(val), cpu_.pc(),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            }
        }
        if (g_log_fmv_diagnostics && ram_addr >= 0x00000100u &&
            ram_addr < 0x00000120u) {
            static u32 low_100_w16_logs = 0;
            const u16 old_val = ram_.read16(ram_addr);
            if (low_100_w16_logs < 128u) {
                ++low_100_w16_logs;
                LOG_WARN(
                    "BUS: low-100 W16 0x%08X old=0x%04X new=0x%04X pc=0x%08X cyc=%llu",
                    ram_addr, static_cast<unsigned>(old_val),
                    static_cast<unsigned>(val), cpu_.pc(),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            }
            if (cpu_.cycle_count() >= 300000000ull && old_val != val) {
                static u32 low_100_w16_change_logs = 0;
                if (low_100_w16_change_logs < 256u) {
                    ++low_100_w16_change_logs;
                    LOG_WARN(
                        "BUS: low-100 W16-change 0x%08X old=0x%04X new=0x%04X pc=0x%08X cyc=%llu "
                        "a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X t0=0x%08X t1=0x%08X t2=0x%08X t3=0x%08X sp=0x%08X ra=0x%08X",
                        ram_addr, static_cast<unsigned>(old_val),
                        static_cast<unsigned>(val), cpu_.pc(),
                        static_cast<unsigned long long>(cpu_.cycle_count()),
                        cpu_.reg(4), cpu_.reg(5), cpu_.reg(6), cpu_.reg(7),
                        cpu_.reg(8), cpu_.reg(9), cpu_.reg(10), cpu_.reg(11),
                        cpu_.reg(29), cpu_.reg(31));
                }
            }
        }
        if (g_log_fmv_diagnostics && ram_addr < 0x001F06C0u &&
            (ram_addr + 1u) >= 0x001F0680u) {
            static u32 gt2_wait_w16_logs = 0;
            if (gt2_wait_w16_logs < 256u) {
                ++gt2_wait_w16_logs;
                const u16 old_val = ram_.read16(ram_addr);
                LOG_WARN(
                    "BUS: GT2 wait W16 0x%08X old=0x%04X new=0x%04X pc=0x%08X ra=0x%08X cyc=%llu flag=0x%02X",
                    ram_addr, static_cast<unsigned>(old_val),
                    static_cast<unsigned>(val), cpu_.pc(), cpu_.reg(31),
                    static_cast<unsigned long long>(cpu_.cycle_count()),
                    static_cast<unsigned>(ram_.read8(0x001F06A6u)));
            }
        }
        ram_.write16(ram_addr, val);
        cpu_.notify_code_write(ram_addr, 2);
        debug_note_main_ram_write(ram_addr, val, 2);
        return;
    }
    if (phys >= 0x1F800000 && phys < 0x1F801000) {
        ram_.scratch_write16(phys - 0x1F800000, val);
        cpu_.notify_code_write(phys, 2);
        return;
    }
    if (phys >= psx::BIOS_BASE &&
        static_cast<u64>(phys) <
        (static_cast<u64>(psx::BIOS_BASE) + bios_.mapped_size())) {
        bios_.write16(phys - psx::BIOS_BASE, val);
        cpu_.notify_code_write(phys, 2);
        return;
    }

    if (phys >= 0x1F801000 && phys < 0x1F803000) {
        u32 io = phys - 0x1F801000;
        IoScope io_scope(*this, io, true);
        // Unused timer/peripheral gap before CDROM/MDEC/GPU/SPU.
        if (io >= 0x130 && io < 0x800) {
            return;
        }
        if (io >= 0x070 && io < 0x078) {
            irq_.write(io - 0x070, val);
            return;
        }
        if (io >= 0x080 && io < 0x100) {
            const u32 dma_off = (io - 0x080) & ~0x3u;
            const u32 shift = (io & 0x2u) * 8u;
            const u32 mask = 0xFFFFu << shift;
            u32 merged =
                (dma_.read(dma_off) & ~mask) | (static_cast<u32>(val) << shift);
            if (dma_off == 0x74u) {
                // DICR bits 24-30 are write-one-to-clear. For sub-word writes,
                // do not let the read/merge path re-write flag bits that the CPU
                // did not actually touch.
                merged &= ~(0x7F000000u & ~mask);
            }
            dma_.write(dma_off, merged);
            return;
        }
        if (io >= 0x100 && io < 0x130) {
            timers_.write(io - 0x100, val);
            return;
        }
        // PAD registers (0x1F801040-0x1F80104F)
        if (io >= 0x040 && io < 0x050) {
            note_sio_io(phys);
            sync_sio_to_cpu();
            cpu_timing_boundary_requested_ = true;
            sio_.write16(io - 0x040, val);
            return;
        }
        // SIO registers (0x1F801050-0x1F80105F) - not used by most games, ignore writes
        if (io >= 0x050 && io < 0x060) {
            // Serial port not implemented - ignore write
            return;
        }
        if (io >= 0x800 && io < 0x804) {
            note_cdrom_io(phys);
            cdrom_.write8(io - 0x800, static_cast<u8>(val & 0xFF));
            cdrom_.write8(io - 0x800, static_cast<u8>((val >> 8) & 0xFF));
            return;
        }
        if (io >= 0x810 && io < 0x818) {
            const u32 reg = io & ~0x3u;
            const u32 shift = (io & 0x2u) * 8u;
            const u32 mask = 0xFFFFu << shift;
            if (reg == 0x810) {
                gpu_gp0_shadow_ =
                    (gpu_gp0_shadow_ & ~mask) | (static_cast<u32>(val) << shift);
                gpu_gp0_shadow_mask_ |= mask;
                if (gpu_gp0_shadow_mask_ == 0xFFFFFFFFu) {
                    gpu_gp0(gpu_gp0_shadow_);
                    gpu_gp0_shadow_ = 0;
                    gpu_gp0_shadow_mask_ = 0;
                }
            }
            if (reg == 0x814) {
                gpu_gp1_shadow_ =
                    (gpu_gp1_shadow_ & ~mask) | (static_cast<u32>(val) << shift);
                gpu_gp1_shadow_mask_ |= mask;
                if (gpu_gp1_shadow_mask_ == 0xFFFFFFFFu) {
                    gpu_.gp1(gpu_gp1_shadow_);
                    gpu_gp1_shadow_ = 0;
                    gpu_gp1_shadow_mask_ = 0;
                }
            }
            return;
        }
        if (io >= 0x820 && io < 0x828) {
            const u32 reg = io & ~0x3u;
            const u32 shift = (io & 0x2u) * 8u;
            const u32 mask = 0xFFFFu << shift;
            if (reg == 0x820) {
                mdec_command_shadow_ =
                    (mdec_command_shadow_ & ~mask) | (static_cast<u32>(val) << shift);
                mdec_command_shadow_mask_ |= mask;
                if (mdec_command_shadow_mask_ == 0xFFFFFFFFu) {
                    mdec_.write_command(mdec_command_shadow_);
                    mdec_command_shadow_ = 0;
                    mdec_command_shadow_mask_ = 0;
                }
            }
            if (reg == 0x824) {
                mdec_control_shadow_ =
                    (mdec_control_shadow_ & ~mask) | (static_cast<u32>(val) << shift);
                mdec_control_shadow_mask_ |= mask;
                if (mdec_control_shadow_mask_ == 0xFFFFFFFFu) {
                    mdec_.write_control(mdec_control_shadow_);
                    mdec_control_shadow_ = 0;
                    mdec_control_shadow_mask_ = 0;
                }
            }
            return;
        }
        if (io >= 0xC00 && io < 0x1000) {
            sync_spu_to_cpu();
            if (grim_ != nullptr) {
                grim_write_spu16(io - 0xC00, val);
            } else {
                spu_.write16(io - 0xC00, val);
            }
            return;
        }

        ++unhandled_w16_io.total;
        if (phys == unhandled_w16_io.last_addr) {
            ++unhandled_w16_io.suppressed;
            if (unhandled_w16_io.suppressed <= 3u ||
                (unhandled_w16_io.suppressed % 256u) == 0u) {
                log_unhandled_bus_write("write16", phys, val, true,
                                        unhandled_w16_io.suppressed,
                                        unhandled_w16_io.total);
            }
            return;
        }
        if (unhandled_w16_io.suppressed > 3u) {
            LOG_WARN("BUS: Previous unhandled write16 at I/O 0x%08X repeated %llu times",
                     unhandled_w16_io.last_addr,
                     static_cast<unsigned long long>(unhandled_w16_io.suppressed));
        }
        unhandled_w16_io.last_addr = phys;
        unhandled_w16_io.suppressed = 0;
        log_unhandled_bus_write("write16", phys, val, true, 0,
                                unhandled_w16_io.total);
        return;
    }

    // Expansion 1
    if (phys >= 0x1F000000 && phys < 0x1F800000)
        return;

    // Unmapped region between I/O/Expansion2 and BIOS (silently ignore)
    if (phys >= 0x1F803000 && phys < 0x1FC00000)
        return;
    if (is_unmapped_physical(phys, mapped_ram_size))
        return;
    ++unhandled_w16.total;
    if (phys == unhandled_w16.last_addr) {
        ++unhandled_w16.suppressed;
        if (unhandled_w16.suppressed <= 3u ||
            (unhandled_w16.suppressed % 256u) == 0u) {
            log_unhandled_bus_write("write16", phys, val, false,
                                    unhandled_w16.suppressed,
                                    unhandled_w16.total);
        }
        return;
    }
    if (unhandled_w16.suppressed > 3u) {
        LOG_WARN("BUS: Previous unhandled write16 at 0x%08X repeated %llu times",
                 unhandled_w16.last_addr,
                 static_cast<unsigned long long>(unhandled_w16.suppressed));
    }
    unhandled_w16.last_addr = phys;
    unhandled_w16.suppressed = 0;
    log_unhandled_bus_write("write16", phys, val, false, 0, unhandled_w16.total);
}

void System::write32(u32 addr, u32 val) {
    static BusWarnLimiter unhandled_w32_io;
    static BusWarnLimiter unhandled_w32;
    u32 phys = psx::mask_address(addr);
    if (g_trace_bus && phys >= 0x1F801000 && phys < 0x1F803000) {
        static u64 bus_w32_count = 0;
        if (trace_should_log(bus_w32_count, g_trace_burst_bus,
            g_trace_stride_bus)) {
            LOG_DEBUG("BUS: W32 addr=0x%08X phys=0x%08X val=0x%08X", addr, phys, val);
        }
    }

    u32 ram_addr = 0;
    const u32 mapped_ram_size = mapped_main_ram_size_from_reg(ram_size_);
    if (map_main_ram_address(addr, phys, mapped_ram_size, ram_addr)) {
        if (g_ram_watch_diagnostics) {
            maybe_log_ram_watch_write(phys, val, 4);
        }
        if (g_log_fmv_diagnostics && ram_addr >= 0x000A6500u &&
            ram_addr < 0x000A6540u) {
            static u32 rr4_node2_w32_logs = 0;
            if (rr4_node2_w32_logs < 256u) {
                ++rr4_node2_w32_logs;
                const u32 old_val = ram_.read32(ram_addr);
                LOG_WARN(
                    "BUS: rr4-node W32 0x%08X old=0x%08X new=0x%08X pc=0x%08X cyc=%llu",
                    ram_addr, old_val, val, cpu_.pc(),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            }
        }
        if (g_log_fmv_diagnostics && ram_addr >= 0x00006D00u &&
            ram_addr < 0x00006E00u) {
            static u32 low_node_w32_logs = 0;
            if (low_node_w32_logs < 128u) {
                ++low_node_w32_logs;
                const u32 old_val = ram_.read32(ram_addr);
                LOG_WARN(
                    "BUS: low-node W32 0x%08X old=0x%08X new=0x%08X pc=0x%08X cyc=%llu",
                    ram_addr, old_val, val, cpu_.pc(),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            }
        }
        if (g_log_fmv_diagnostics && ram_addr >= 0x00000100u &&
            ram_addr < 0x00000120u) {
            static u32 low_100_w32_logs = 0;
            const u32 old_val = ram_.read32(ram_addr);
            if (low_100_w32_logs < 128u) {
                ++low_100_w32_logs;
                LOG_WARN(
                    "BUS: low-100 W32 0x%08X old=0x%08X new=0x%08X pc=0x%08X cyc=%llu",
                    ram_addr, old_val, val, cpu_.pc(),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            }
            if (cpu_.cycle_count() >= 700000000ull && old_val != val) {
                static u32 low_100_w32_change_logs = 0;
                if (low_100_w32_change_logs < 256u) {
                    ++low_100_w32_change_logs;
                    LOG_WARN(
                        "BUS: low-100 W32-change 0x%08X old=0x%08X new=0x%08X pc=0x%08X cyc=%llu",
                        ram_addr, old_val, val, cpu_.pc(),
                        static_cast<unsigned long long>(cpu_.cycle_count()));
                }
            }
        }
        if (g_log_fmv_diagnostics &&
            (ram_addr == 0x00000010u || ram_addr == 0x00000018u) &&
            val != 0u) {
            static bool logged_low_slot10_nonzero = false;
            static bool logged_low_slot18_nonzero = false;
            bool& already_logged =
                (ram_addr == 0x00000010u) ? logged_low_slot10_nonzero
                                          : logged_low_slot18_nonzero;
            if (!already_logged) {
                already_logged = true;
                const u32 old_val = ram_.read32(ram_addr);
                LOG_WARN(
                    "BUS: first low-slot W32 0x%08X old=0x%08X new=0x%08X pc=0x%08X cyc=%llu",
                    ram_addr, old_val, val, cpu_.pc(),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            }
        }
        if (g_log_fmv_diagnostics &&
            (ram_addr == 0x00000010u || ram_addr == 0x00000018u) &&
            cpu_.cycle_count() >= 750000000ull) {
            static u32 low_slot_w32_change_logs = 0;
            const u32 old_val = ram_.read32(ram_addr);
            if (old_val != val && low_slot_w32_change_logs < 128u) {
                ++low_slot_w32_change_logs;
                LOG_WARN(
                    "BUS: low-slot W32-change 0x%08X old=0x%08X new=0x%08X pc=0x%08X cyc=%llu",
                    ram_addr, old_val, val, cpu_.pc(),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            }
        }
        if (g_log_fmv_diagnostics && ram_addr >= 0x000000B0u &&
            ram_addr <= 0x000000C0u) {
            static u32 low_vec_w32_change_logs = 0;
            const u32 old_val = ram_.read32(ram_addr);
            if (old_val != val && low_vec_w32_change_logs < 128u) {
                ++low_vec_w32_change_logs;
                LOG_WARN(
                    "BUS: low-vec W32-change 0x%08X old=0x%08X new=0x%08X pc=0x%08X cyc=%llu",
                    ram_addr, old_val, val, cpu_.pc(),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            }
        }
        if (g_log_fmv_diagnostics && val == 0x800A6518u) {
            static u32 writes_of_bad_ptr = 0;
            if (writes_of_bad_ptr < 32u) {
                ++writes_of_bad_ptr;
                const u32 old_val = ram_.read32(ram_addr);
                LOG_WARN(
                    "BUS: wrote 0x800A6518 to 0x%08X old=0x%08X pc=0x%08X cyc=%llu",
                    ram_addr, old_val, cpu_.pc(),
                    static_cast<unsigned long long>(cpu_.cycle_count()));
            }
        }
        if (g_log_fmv_diagnostics && ram_addr < 0x001F06C0u &&
            (ram_addr + 3u) >= 0x001F0680u) {
            static u32 gt2_wait_w32_logs = 0;
            if (gt2_wait_w32_logs < 256u) {
                ++gt2_wait_w32_logs;
                const u32 old_val = ram_.read32(ram_addr);
                LOG_WARN(
                    "BUS: GT2 wait W32 0x%08X old=0x%08X new=0x%08X pc=0x%08X ra=0x%08X cyc=%llu flag=0x%02X",
                    ram_addr, old_val, val, cpu_.pc(), cpu_.reg(31),
                    static_cast<unsigned long long>(cpu_.cycle_count()),
                    static_cast<unsigned>(ram_.read8(0x001F06A6u)));
            }
        }
        ram_.write32(ram_addr, val);
        cpu_.notify_code_write(ram_addr, 4);
        debug_note_main_ram_write(ram_addr, val, 4);
        return;
    }
    if (phys >= 0x1F800000 && phys < 0x1F801000) {
        ram_.scratch_write32(phys - 0x1F800000, val);
        cpu_.notify_code_write(phys, 4);
        return;
    }
    if (phys >= psx::BIOS_BASE &&
        static_cast<u64>(phys) <
        (static_cast<u64>(psx::BIOS_BASE) + bios_.mapped_size())) {
        bios_.write32(phys - psx::BIOS_BASE, val);
        cpu_.notify_code_write(phys, 4);
        return;
    }

    if (phys >= 0x1F801000 && phys < 0x1F803000) {
        u32 io = phys - 0x1F801000;
        IoScope io_scope(*this, io, true);
        // Unused timer/peripheral gap before CDROM/MDEC/GPU/SPU.
        if (io >= 0x130 && io < 0x800) {
            return;
        }
        // Memory control
        if (io < 0x024) {
            mem_ctrl_[io / 4] = val;
            return;
        }
        // RAM size
        if (io == 0x060) {
            log_ram_size_access("write", val, cpu_.pc(), cpu_.reg(29),
                cpu_.reg(31));
            ram_size_ = val;
            return;
        }
        // Interrupt controller
        if (io >= 0x070 && io < 0x078) {
            irq_.write(io - 0x070, val);
            return;
        }
        // DMA
        if (io >= 0x080 && io < 0x100) {
            dma_.write(io - 0x080, val);
            return;
        }
        // Timers
        if (io >= 0x100 && io < 0x130) {
            timers_.write(io - 0x100, val);
            return;
        }
        // PAD registers (0x1F801040-0x1F80104F)
        if (io >= 0x040 && io < 0x050) {
            note_sio_io(phys);
            sync_sio_to_cpu();
            cpu_timing_boundary_requested_ = true;
            sio_.write32(io - 0x040, val);
            return;
        }
        // SIO registers (0x1F801050-0x1F80105F)
        if (io >= 0x050 && io < 0x060) {
            note_sio_io(phys);
            sio_.write32(io - 0x050, val);
            return;
        }
        // GPU
        if (io == 0x810) {
            gpu_gp0_shadow_ = 0;
            gpu_gp0_shadow_mask_ = 0;
            gpu_gp0(val);
            return;
        }
        if (io == 0x814) {
            gpu_gp1_shadow_ = 0;
            gpu_gp1_shadow_mask_ = 0;
            gpu_.gp1(val);
            return;
        }
        // CDROM
        if (io >= 0x800 && io < 0x804) {
            note_cdrom_io(phys);
            for (u32 i = 0; i < 4u; ++i) { // same port for every byte
                cdrom_.write8(io - 0x800, static_cast<u8>(val >> (i * 8u)));
            }
            return;
        }
        // MDEC
        if (io == 0x820) {
            mdec_command_shadow_ = 0;
            mdec_command_shadow_mask_ = 0;
            mdec_.write_command(val);
            return;
        }
        if (io == 0x824) {
            mdec_control_shadow_ = 0;
            mdec_control_shadow_mask_ = 0;
            mdec_.write_control(val);
            return;
        }
        // SPU
        if (io >= 0xC00 && io < 0x1000) {
            sync_spu_to_cpu();
            if (grim_ != nullptr) {
                // Split first, then filter each half: KON/KOFF stay consistent.
                grim_write_spu16(io - 0xC00, static_cast<u16>(val));
                grim_write_spu16(io - 0xC00 + 2, static_cast<u16>(val >> 16));
            } else {
                spu_.write16(io - 0xC00, static_cast<u16>(val));
                spu_.write16(io - 0xC00 + 2, static_cast<u16>(val >> 16));
            }
            return;
        }

        ++unhandled_w32_io.total;
        if (phys == unhandled_w32_io.last_addr) {
            ++unhandled_w32_io.suppressed;
            if (unhandled_w32_io.suppressed <= 3u ||
                (unhandled_w32_io.suppressed % 256u) == 0u) {
                log_unhandled_bus_write("write32", phys, val, true,
                                        unhandled_w32_io.suppressed,
                                        unhandled_w32_io.total);
            }
            return;
        }
        if (unhandled_w32_io.suppressed > 3u) {
            LOG_WARN("BUS: Previous unhandled write32 at I/O 0x%08X repeated %llu times",
                     unhandled_w32_io.last_addr,
                     static_cast<unsigned long long>(unhandled_w32_io.suppressed));
        }
        unhandled_w32_io.last_addr = phys;
        unhandled_w32_io.suppressed = 0;
        log_unhandled_bus_write("write32", phys, val, true, 0,
                                unhandled_w32_io.total);
        return;
    }

    // Expansion 1
    if (phys >= 0x1F000000 && phys < 0x1F800000)
        return;

    // Unmapped region between I/O/Expansion2 and BIOS (silently ignore)
    if (phys >= 0x1F803000 && phys < 0x1FC00000)
        return;

    // KSEG2 cache control
    if (addr == 0xFFFE0130) {
        cache_ctrl_ = val;
        return;
    }
    if (is_unmapped_physical(phys, mapped_ram_size))
        return;

    ++unhandled_w32.total;
    if (phys == unhandled_w32.last_addr) {
        ++unhandled_w32.suppressed;
        if (unhandled_w32.suppressed <= 3u ||
            (unhandled_w32.suppressed % 256u) == 0u) {
            log_unhandled_bus_write("write32", phys, val, false,
                                    unhandled_w32.suppressed,
                                    unhandled_w32.total);
        }
        return;
    }
    if (unhandled_w32.suppressed > 3u) {
        LOG_WARN("BUS: Previous unhandled write32 at 0x%08X repeated %llu times",
                 unhandled_w32.last_addr,
                 static_cast<unsigned long long>(unhandled_w32.suppressed));
    }
    unhandled_w32.last_addr = phys;
    unhandled_w32.suppressed = 0;
    log_unhandled_bus_write("write32", phys, val, false, 0, unhandled_w32.total);
}

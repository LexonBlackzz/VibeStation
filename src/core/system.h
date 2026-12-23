#pragma once
#include "bios.h"
#include "grim_classic.h"
#include "grim_fmv.h"
#include "cdrom.h"
#include "cpu.h"
#include "dma.h"
#include "gpu.h"
#include "interrupt.h"
#include "mdec.h"
#include "ram.h"
#include "rewind.h"
#include "sio.h"
#include "spu.h"
#include "timer.h"
#include "types.h"
#include <array>
#include <atomic>
#include <cstring>
#include <mutex>
#include <random>
#include <string>
#include <vector>

// System container for all PS1 core devices and memory bus dispatch.

// Forward declarations
class InputRecorder;
class GrimGenomeRuntime;
class GrimBootMapper;

class System {
public:
  struct RamReaperConfig {
    bool enabled = false;
    u32 range_start = 0;
    u32 range_end = psx::RAM_SIZE - 1u;
    u32 writes_per_frame = 1;
    float intensity_percent = 100.0f;
    bool affect_main_ram = true;
    bool affect_vram = true;
    bool affect_spu_ram = true;
    bool use_custom_seed = false;
    u64 seed = 1;
    GrimByteEngine engine; // what each hit byte becomes (Random = the original reaper)
    u32 every = 0;         // 0: writes_per_frame random hits; N: every Nth byte (min 8)
    u32 burst_frames = 0;  // 0/1: a pass every frame; N: one pass every N frames
    u32 freeze_cells = 0;  // 0: off; N: the last N hit cells are held every frame
  };

  struct GpuReaperConfig {
    bool enabled = false;
    u32 writes_per_frame = 1;
    float intensity_percent = 100.0f;
    bool affect_geometry = true;
    bool affect_texture_state = true;
    bool affect_display_state = false;
    bool use_custom_seed = false;
    u64 seed = 1;
  };

  struct SoundReaperConfig {
    bool enabled = false;
    u32 writes_per_frame = 1;
    float intensity_percent = 100.0f;
    bool affect_pitch = true;
    bool affect_envelope = true;
    bool affect_reverb = true;
    bool affect_mixer = true;
    bool use_custom_seed = false;
    u64 seed = 1;
  };

  struct BootDiagnostics {
    bool saw_cd_io = false;
    bool saw_sio_io = false;
    bool saw_pad_cmd42 = false;
    bool saw_tx_cmd42 = false;
    bool saw_pad_id = false;
    bool saw_pad_button = false;
    bool saw_full_pad_poll = false;
    bool saw_cd_read_cmd = false;
    bool saw_cd_sector_visible = false;
    bool saw_cd_getid = false;
    bool saw_cd_setloc = false;
    bool saw_cd_seekl = false;
    bool saw_cd_readn_or_reads = false;
    bool saw_logo_present = false;
    bool logo_visible_persisted = false;
    bool fell_back_to_bios_after_non_bios = false;
    u64 first_cd_io_cycle = 0;
    u64 first_sio_io_cycle = 0;
    u32 first_cd_io_addr = 0;
    u32 first_sio_io_addr = 0;
    u64 cd_io_count = 0;
    u64 sio_io_count = 0;
    u64 pad_cmd42_count = 0;
    u64 pad_poll_count = 0;
    u64 pad_packet_count = 0;
    u64 ch0_poll_count = 0;
    u64 ch1_poll_count = 0;
    u64 sio_invalid_seq_count = 0;
    u16 last_pad_buttons = 0xFFFF;
    u8 last_sio_tx = 0;
    u8 last_sio_rx = 0xFF;
    u16 last_joy_stat = 0;
    u16 last_joy_ctrl = 0;
    u64 sio_irq_assert_count = 0;
    u64 sio_irq_ack_count = 0;
    u64 cd_read_command_count = 0;
    u64 cd_irq_int1_count = 0;
    u64 cd_irq_int2_count = 0;
    u64 cd_irq_int3_count = 0;
    u64 cd_irq_int4_count = 0;
    u64 cd_irq_int5_count = 0;
    u32 frame_counter = 0;
    u32 logo_visible_run_frames = 0;
    s32 first_black_after_logo_frame = -1;
    u64 display_non_black_pixels = 0;
    u32 display_hash = 0;
    u16 display_width = 0;
    u16 display_height = 0;
    u16 display_x_start = 0;
    u16 display_y_start = 0;
    u8 display_is_24bit = 0;
    u8 display_enabled = 0;
  };

  struct ProfilingStats {
    double cpu_ms = 0.0;
    double gpu_ms = 0.0;
    double spu_ms = 0.0;
    double dma_ms = 0.0;
    double timers_ms = 0.0;
    double cdrom_ms = 0.0;
    double total_ms = 0.0;

    // Detailed GPU command-dispatch timing. These are intentionally collected
    // only while detailed profiling is enabled; the timing calls themselves
    // would otherwise perturb normal emulation performance.
    double gpu_flat_ms = 0.0;
    double gpu_gouraud_ms = 0.0;
    double gpu_textured_ms = 0.0;
    double gpu_gouraud_textured_ms = 0.0;
    double gpu_rect_ms = 0.0;
    double gpu_line_ms = 0.0;
    double gpu_transfer_ms = 0.0;
    double gpu_other_ms = 0.0;

    u32 gpu_gp0_words = 0;
    u32 gpu_gp0_commands = 0;
    u32 gpu_draw_commands = 0;
    u32 gpu_flat_commands = 0;
    u32 gpu_gouraud_commands = 0;
    u32 gpu_textured_commands = 0;
    u32 gpu_gouraud_textured_commands = 0;
    u32 gpu_rect_commands = 0;
    u32 gpu_line_commands = 0;
    u32 gpu_transfer_commands = 0;
    u32 gpu_other_commands = 0;
    u32 gpu_fill_commands = 0; // GP0 0x02, also counted in rect
    u32 gpu_gp1_commands = 0;

    // Raster work counters. candidate_pixels is bounding-box work visited by
    // triangle rasterizers; covered_pixels passed the edge tests.
    u64 gpu_candidate_pixels = 0;
    u64 gpu_covered_pixels = 0;
    u64 gpu_texel_samples_4bit = 0;
    u64 gpu_texel_samples_8bit = 0;
    u64 gpu_texel_samples_15bit = 0;
    u64 gpu_transparent_texels = 0;
    u64 gpu_semitransparent_pixels = 0;

    // Detailed GTE command timing, indexed by the 6-bit GTE command opcode.
    // Collected only while the full profiler is open.
    std::array<double, 64> gte_command_ms{};
    std::array<u32, 64> gte_command_counts{};
    double gte_total_ms = 0.0;
    u32 gte_total_commands = 0;
  };

  struct MdecUploadProbe {
    static constexpr size_t kSampleWords = 8;
    static constexpr size_t kUploadHistory = 64;
    static constexpr size_t kMacroblockHistory = 32;

    bool dma0_seen = false;
    u32 dma0_base_addr = 0;
    u32 dma0_words = 0;
    u32 dma0_sample_count = 0;
    std::array<u32, kSampleWords> dma0_addrs{};
    std::array<u32, kSampleWords> dma0_words_sample{};

    bool dma1_seen = false;
    u32 dma1_base_addr = 0;
    u32 dma1_words = 0;
    u8 dma1_depth = 0;
    u8 dma1_first_block = 0;
    u32 dma1_sample_count = 0;
    std::array<u32, kSampleWords> dma1_addrs{};
    std::array<u32, kSampleWords> dma1_words_sample{};
    u32 dma1_mb_sample_count = 0;
    std::array<u32, kSampleWords> dma1_mb_seq{};
    std::array<u32, kSampleWords> dma1_mb_addrs{};
    std::array<u32, kSampleWords> dma1_mb_words_sample{};
    u32 dma1_mb_hist_count = 0;
    std::array<u32, kMacroblockHistory> dma1_mb_hist_seq{};
    std::array<u32, kMacroblockHistory> dma1_mb_hist_addrs{};
    std::array<u32, kMacroblockHistory> dma1_mb_hist_words_sample{};
    u32 dma1_range_bytes = 0;

    bool gpu_upload_seen = false;
    bool gpu_upload_data_seen = false;
    u32 gpu_upload_count = 0;
    u16 gpu_x = 0;
    u16 gpu_y = 0;
    u16 gpu_w = 0;
    u16 gpu_h = 0;
    u32 gpu_total_words = 0;
    u32 gpu_words_seen = 0;
    u32 gpu_sample_count = 0;
    std::array<u32, kSampleWords> gpu_words_sample{};
    std::array<u32, kSampleWords> gpu_dma_src_addrs{};
    std::array<u8, kSampleWords> gpu_word_from_dma{};
    u32 gpu_dma_src_base = 0;
    u32 gpu_dma_src_range_bytes = 0;
    std::array<u16, kUploadHistory> gpu_hist_x{};
    std::array<u16, kUploadHistory> gpu_hist_y{};
    std::array<u16, kUploadHistory> gpu_hist_w{};
    std::array<u16, kUploadHistory> gpu_hist_h{};
    std::array<u8, kUploadHistory> gpu_hist_from_dma{};
    u32 gpu_hist_count = 0;
    u32 gpu_frame_upload_count = 0;
    std::array<u16, kUploadHistory> gpu_frame_hist_x{};
    std::array<u16, kUploadHistory> gpu_frame_hist_y{};
    std::array<u16, kUploadHistory> gpu_frame_hist_w{};
    std::array<u16, kUploadHistory> gpu_frame_hist_h{};
    std::array<u8, kUploadHistory> gpu_frame_hist_from_dma{};
    bool gpu_last_frame_valid = false;
    u32 gpu_last_frame_upload_count = 0;
    std::array<u16, kUploadHistory> gpu_last_frame_hist_x{};
    std::array<u16, kUploadHistory> gpu_last_frame_hist_y{};
    std::array<u16, kUploadHistory> gpu_last_frame_hist_w{};
    std::array<u16, kUploadHistory> gpu_last_frame_hist_h{};
    std::array<u8, kUploadHistory> gpu_last_frame_hist_from_dma{};

    u32 mdec_read_sample_count = 0;
    std::array<u32, kSampleWords> mdec_read_addrs{};
    std::array<u32, kSampleWords> mdec_read_values{};
    std::array<u32, kSampleWords> mdec_read_pcs{};
    std::array<u8, kSampleWords> mdec_read_origin{};
    std::array<u8, kSampleWords> mdec_read_sizes{};

    u32 gpu_src_write_sample_count = 0;
    std::array<u32, kSampleWords> gpu_src_write_addrs{};
    std::array<u32, kSampleWords> gpu_src_write_values{};
    std::array<u32, kSampleWords> gpu_src_write_pcs{};
    std::array<u8, kSampleWords> gpu_src_write_origin{};
    std::array<u8, kSampleWords> gpu_src_write_sizes{};
    u32 gpu_src_words_expected = 0;
    u32 gpu_src_words_seen = 0;
    u32 gpu_src_words_dma1 = 0;
    u32 gpu_src_words_dma_other = 0;
    u32 gpu_src_words_cpu = 0;
    u32 gpu_src_words_missing = 0;
    u32 gpu_src_write_entries = 0;

    u32 gpu_copy_count = 0;
    u32 gpu_copy_sample_count = 0;
    std::array<u16, kSampleWords> gpu_copy_src_x{};
    std::array<u16, kSampleWords> gpu_copy_src_y{};
    std::array<u16, kSampleWords> gpu_copy_dst_x{};
    std::array<u16, kSampleWords> gpu_copy_dst_y{};
    std::array<u16, kSampleWords> gpu_copy_w{};
    std::array<u16, kSampleWords> gpu_copy_h{};
  };

  // Input recording/playback
  void set_input_recorder(InputRecorder* recorder) { input_recorder_ = recorder; }
  bool consume_input_playback_stop_request() {
    const bool requested = input_playback_stop_requested_;
    input_playback_stop_requested_ = false;
    return requested;
  }

  System();
  ~System();

  // Initialization (called when user loads BIOS)
  void init_hardware();
  bool load_bios(const std::string &path);
  bool load_game(const std::string &bin_path, const std::string &cue_path);
  bool swap_disc_image(const std::string &bin_path, const std::string &cue_path) {
    return cdrom_.swap_disc_image(bin_path, cue_path);
  }
  void unload_disc();
  bool set_memory_card_slot(u32 slot, const std::string &path) {
    return sio_.set_memory_card_slot(slot, path);
  }
  void flush_memory_cards() { sio_.flush_memory_cards(); }
  bool memory_card_inserted(u32 slot) const {
    return sio_.memory_card_inserted(slot);
  }
  bool memory_card_dirty(u32 slot) const { return sio_.memory_card_dirty(slot); }
  std::string memory_card_path(u32 slot) const {
    return sio_.memory_card_path(slot);
  }
  void notify_disc_inserted() { cdrom_.notify_disc_inserted(); }
  bool boot_disc(bool direct_boot = false);
  void reset();
  // Like the console's Reset button: devices restart, but main RAM, scratchpad,
  // VRAM and SPU RAM keep what the last program left there.
  void warm_reset();
  void shutdown();

  // Emulation control
  void run_frame(bool sample_display_diag = true,
                 bool skip_spu_for_turbo = false);
  void step();
  double target_fps() const;
  void set_audio_output_speed(double speed) { spu_.set_output_speed(speed); }
  void set_spu_reverb_mix_multiplier(double multiplier) {
    spu_.set_reverb_mix_multiplier(multiplier);
  }
  void set_spu_force_reverb(bool enabled) { spu_.set_force_reverb(enabled); }
  void set_spu_host_playback_enabled(bool enabled) {
    spu_.set_host_playback_enabled(enabled);
  }

  // State
  bool is_running() const { return running_; }
  void set_running(bool r) { running_ = r; }
  bool bios_loaded() const { return bios_.is_loaded(); }
  bool disc_loaded() const { return cdrom_.is_disc_inserted(); }
  bool hardware_ready() const { return hw_init_; }
  const BootDiagnostics &boot_diag() const { return boot_diag_; }
  const ProfilingStats &profiling_stats() const { return profiling_stats_; }
  void reset_profiling_stats() { profiling_stats_ = {}; }
  void add_cpu_time(double ms) { profiling_stats_.cpu_ms += ms; }
  enum class GpuProfileBucket : u8 {
    Flat,
    Gouraud,
    Textured,
    GouraudTextured,
    Rect,
    Line,
    Transfer,
    Other,
  };

  void add_gpu_time(double ms) { profiling_stats_.gpu_ms += ms; }
  void add_gpu_gp0_word() { ++profiling_stats_.gpu_gp0_words; }
  void add_gpu_gp0_command() { ++profiling_stats_.gpu_gp0_commands; }
  void add_gpu_draw_command() { ++profiling_stats_.gpu_draw_commands; }
  void add_gpu_fill_command() { ++profiling_stats_.gpu_fill_commands; }
  void add_gpu_gp1_command() { ++profiling_stats_.gpu_gp1_commands; }
  void add_gpu_command_bucket(GpuProfileBucket bucket) {
    switch (bucket) {
    case GpuProfileBucket::Flat:
      ++profiling_stats_.gpu_flat_commands;
      break;
    case GpuProfileBucket::Gouraud:
      ++profiling_stats_.gpu_gouraud_commands;
      break;
    case GpuProfileBucket::Textured:
      ++profiling_stats_.gpu_textured_commands;
      break;
    case GpuProfileBucket::GouraudTextured:
      ++profiling_stats_.gpu_gouraud_textured_commands;
      break;
    case GpuProfileBucket::Rect:
      ++profiling_stats_.gpu_rect_commands;
      break;
    case GpuProfileBucket::Line:
      ++profiling_stats_.gpu_line_commands;
      break;
    case GpuProfileBucket::Transfer:
      ++profiling_stats_.gpu_transfer_commands;
      break;
    case GpuProfileBucket::Other:
      ++profiling_stats_.gpu_other_commands;
      break;
    }
  }
  void add_gpu_profile_bucket(GpuProfileBucket bucket, double ms) {
    switch (bucket) {
    case GpuProfileBucket::Flat:
      profiling_stats_.gpu_flat_ms += ms;
      break;
    case GpuProfileBucket::Gouraud:
      profiling_stats_.gpu_gouraud_ms += ms;
      break;
    case GpuProfileBucket::Textured:
      profiling_stats_.gpu_textured_ms += ms;
      break;
    case GpuProfileBucket::GouraudTextured:
      profiling_stats_.gpu_gouraud_textured_ms += ms;
      break;
    case GpuProfileBucket::Rect:
      profiling_stats_.gpu_rect_ms += ms;
      break;
    case GpuProfileBucket::Line:
      profiling_stats_.gpu_line_ms += ms;
      break;
    case GpuProfileBucket::Transfer:
      profiling_stats_.gpu_transfer_ms += ms;
      break;
    case GpuProfileBucket::Other:
      profiling_stats_.gpu_other_ms += ms;
      break;
    }
  }
  void add_gpu_raster_work(u64 candidate_pixels, u64 covered_pixels,
                           u64 texel_samples, u8 texture_depth,
                           u64 transparent_texels,
                           u64 semitransparent_pixels) {
    profiling_stats_.gpu_candidate_pixels += candidate_pixels;
    profiling_stats_.gpu_covered_pixels += covered_pixels;
    if (texel_samples != 0) {
      switch (texture_depth & 0x3u) {
      case 0:
        profiling_stats_.gpu_texel_samples_4bit += texel_samples;
        break;
      case 1:
        profiling_stats_.gpu_texel_samples_8bit += texel_samples;
        break;
      default:
        profiling_stats_.gpu_texel_samples_15bit += texel_samples;
        break;
      }
    }
    profiling_stats_.gpu_transparent_texels += transparent_texels;
    profiling_stats_.gpu_semitransparent_pixels += semitransparent_pixels;
  }
  void add_gte_profile(u32 opcode, double ms) {
    const u32 index = opcode & 0x3Fu;
    profiling_stats_.gte_command_ms[index] += ms;
    ++profiling_stats_.gte_command_counts[index];
    profiling_stats_.gte_total_ms += ms;
    ++profiling_stats_.gte_total_commands;
  }
  void add_cdrom_time(double ms) { profiling_stats_.cdrom_ms += ms; }
  void add_spu_time(double ms) { profiling_stats_.spu_ms += ms; }
  void add_dma_time(double ms) { profiling_stats_.dma_ms += ms; }
  void add_timers_time(double ms) { profiling_stats_.timers_ms += ms; }
  void set_total_time(double ms) { profiling_stats_.total_ms = ms; }
  u64 irq_request_count(Interrupt irq) const { return irq_.request_count(irq); }
  const Spu::AudioDiag &spu_audio_diag() const { return spu_.audio_diag(); }
  void reset_spu_audio_diag() { spu_.reset_audio_diag(); }
  // Grim Reaper 2.0 interface genes. nullptr = off (the default). The caller
  // owns the runtime; System::reset() rewinds it.
  void set_grim_genome(GrimGenomeRuntime *genome);
  // Phase 3 discovery hooks (CPU telemetry loop + DMA); nullptr = off.
  void set_grim_boot_mapper(GrimBootMapper *mapper);
  GrimGenomeRuntime *grim_genome() const { return grim_; }
  // FMV Reaper: corrupts movies inside the MDEC. Safe from any thread; takes effect
  // at the next frame. Hits = macroblocks corrupted since it was last switched on.
  void set_fmv_reaper_config(const GrimFmvReaperConfig &config);
  u64 fmv_reaper_hits() const { return fmv_.classic_hits.load(std::memory_order_relaxed); }
  // The CD-ROM hands every decoded XA sector here (interleaved stereo); while a movie
  // is decoding, FMV corruption with the audio target damages it in place.
  void grim_fmv_xa_audio(std::vector<s16> &samples);
  // Non-empty when the genome's ROM genes could not be applied (wrong BIOS or
  // a modified image); nothing was patched in that case.
  const std::string &grim_rom_error() const { return grim_rom_error_; }
  void set_spu_audio_capture(bool enabled) { spu_.set_audio_capture(enabled); }
  bool spu_audio_capture_enabled() const { return spu_.audio_capture_enabled(); }
  void clear_spu_audio_capture() { spu_.clear_audio_capture(); }
  void set_spu_audio_tap(std::vector<s16> *tap) { spu_.set_audio_tap(tap); }
  const std::vector<s16> &spu_audio_capture_samples() const {
    return spu_.audio_capture_samples();
  }
  bool save_spu_voice_sample_to_file(int voice, const std::string &path,
                                     std::string *error = nullptr);
  bool save_spu_voice_samples_to_file(const std::vector<int> &voices,
                                      const std::string &path,
                                      std::string *error = nullptr);
  bool load_spu_replacement_sample_from_file(const std::string &path,
                                             std::string *error = nullptr);
  void clear_spu_replacement_sample() { spu_.clear_replacement_sample(); }
  void set_spu_replacement_sample_enabled(bool enabled) {
    spu_.set_replacement_sample_enabled(enabled);
  }
  bool spu_replacement_sample_enabled() const {
    return spu_.replacement_sample_enabled();
  }
  bool spu_replacement_sample_loaded() const {
    return spu_.replacement_sample_loaded();
  }
  size_t spu_replacement_sample_bytes() const {
    return spu_.replacement_sample_bytes();
  }
  void push_cd_audio_samples(const std::vector<s16> &samples, u32 sample_rate) {
    if (spu_skip_sync_for_turbo_) {
      return;
    }
    spu_.push_cd_audio_samples(samples, sample_rate);
  }
  void update_display_diag(const DisplaySampleInfo &display_sample);

  // RAM Reaper (experimental real-time RAM corruption)
  void set_ram_reaper_config(const RamReaperConfig &config);
  RamReaperConfig ram_reaper_config() const;
  u64 ram_reaper_last_seed() const {
    return ram_reaper_last_seed_.load(std::memory_order_acquire);
  }
  u64 ram_reaper_total_mutations() const {
    return ram_reaper_total_mutations_.load(std::memory_order_acquire);
  }
  void disable_ram_reaper();
  void set_gpu_reaper_config(const GpuReaperConfig &config);
  GpuReaperConfig gpu_reaper_config() const;
  u64 gpu_reaper_last_seed() const {
    return gpu_reaper_last_seed_.load(std::memory_order_acquire);
  }
  u64 gpu_reaper_total_mutations() const {
    return gpu_reaper_total_mutations_.load(std::memory_order_acquire);
  }
  void disable_gpu_reaper();
  void set_sound_reaper_config(const SoundReaperConfig &config);
  SoundReaperConfig sound_reaper_config() const;
  u64 sound_reaper_last_seed() const {
    return sound_reaper_last_seed_.load(std::memory_order_acquire);
  }
  u64 sound_reaper_total_mutations() const {
    return sound_reaper_total_mutations_.load(std::memory_order_acquire);
  }
  void disable_sound_reaper();

  // Memory bus interface
  // Fast path used by CPU instruction fetch to avoid full I/O dispatch on the
  // hot RAM/BIOS paths.
  u32 read32_instruction(u32 addr) {
    const u32 phys = psx::mask_address(addr);
    if (phys < 0x00800000u) {
      const u32 off = phys & 0x1FFFFFu;
      u32 value = 0;
      if (!g_trace_ram) {
        std::memcpy(&value, ram_.data() + off, sizeof(value));
        return value;
      }
      return ram_.read32(off);
    }

    if (phys >= psx::BIOS_BASE &&
        static_cast<u64>(phys) <
            (static_cast<u64>(psx::BIOS_BASE) + bios_.mapped_size())) {
      return bios_.read32(phys - psx::BIOS_BASE);
    }

    if (phys >= 0x1F800000u && phys < 0x1F801000u) {
      return ram_.scratch_read32(phys - 0x1F800000u);
    }

    return read32(addr);
  }

  u8 read8(u32 addr);
  u16 read16(u32 addr);
  u32 read32(u32 addr);
  void write8(u32 addr, u8 val);
  void write16(u32 addr, u16 val);
  // Stores from the CPU, with the whole source register: narrow stores to
  // on-chip registers write more than the bytes they name.
  void cpu_store8(u32 addr, u32 reg);
  void cpu_store16(u32 addr, u32 reg);
  void write32(u32 addr, u32 val);
  const u8 *jit_main_ram_data() const { return ram_.data(); }
  u8 *jit_main_ram_data_mut() { return ram_.data(); }
  u8 *jit_scratchpad_data_mut() { return ram_.scratch_data(); }
  // Narrow reduced bridge used by the experimental recompiler for hot
  // side-effect-compatible 16-bit timer/IRQ reads.
  u32 jit_read16_hot_mmio(u32 phys, u32 resident_cycles);
  // Native CPU blocks keep elapsed guest cycles resident until dispatch
  // returns. A host device callback must observe the same start-of-instruction
  // CPU timestamp as Cpu::step(), without forcing the native chain to commit.
  void jit_begin_bus_access(u32 phys, u32 resident_cycles);
  void jit_end_bus_access();
  // The CPU timestamp devices must observe: the exact cycle of a catch-up
  // segment while a device is being advanced to an event, the start-of-
  // instruction cycle of an MMIO access made from resident native code, or the
  // committed CPU cycle count.
  u64 device_cpu_cycle() const {
    if (catchup_active_) {
      return catchup_cycle_;
    }
    return jit_device_cycle_override_active_
               ? jit_device_cycle_override_
               : cpu_.cycle_count();
  }
  void jit_sync_time_sensitive_bus_access(u32 phys, u32 resident_cycles);

  // ── Event-driven device scheduling ───────────────────────────────
  // Each device is advanced lazily to an absolute CPU cycle: on every MMIO
  // access (sync-on-access) and when its own next autonomous event (IRQ
  // assertion, sector arrival, ...) is due. run_frame() runs the CPU only up
  // to the earliest of those deadlines, the next scanline edge and frame end.
  static constexpr u64 kNoDeadline = ~0ull;
  void sync_timers(u64 target_cycle);
  void sync_cdrom(u64 target_cycle);
  void sync_mdec(u64 target_cycle);
  void sync_sio(u64 target_cycle);
  void sync_spu(u64 target_cycle);
  // Earliest absolute cycle at which any device needs the scheduler, or
  // kNoDeadline.
  u64 next_device_deadline() const;
  // Advance every device whose deadline is <= target_cycle and service DMA.
  void service_device_events(u64 target_cycle);
  // Called after device MMIO that may have created an earlier deadline.
  void note_device_state_changed();
  // Called by the syncs when a device's DMA request line has risen.
  void note_dma_request(u64 cycle);
  // After the CPU clock was set externally (tools/tests): declare every device
  // synced to the current cycle and start the next frame there.
  void rebase_scheduler_clock();
  u64 debug_timers_synced_cycle() const { return timers_synced_cycle_; }
  u64 debug_cdrom_synced_cycle() const { return cdrom_synced_cycle_; }
  u64 debug_mdec_synced_cycle() const { return mdec_synced_cycle_; }
  u64 debug_frame_edge_cycle() const { return frame_edge_cycle_; }
  u32 debug_timers_cycles_until_irq() const { return timers_.cycles_until_irq(); }
  const Mdec &debug_mdec() const { return mdec_; }
  u32 jit_mapped_main_ram_size() const {
    const u32 memory_window = (ram_size_ >> 9u) & 0x7u;
    return (memory_window == 5u || memory_window == 7u)
               ? psx::RAM_MAX_SIZE
               : psx::RAM_SIZE;
  }

  // Component access (for DMA)
  bool irq_pending() { return irq_.pending(); }
  void gpu_gp0(u32 val);
  void gpu_gp0_dma(u32 val, u32 src_addr);
  u32 gpu_read() { return gpu_.read_data(); }
  bool gpu_dma_request() const { return gpu_.dma_request(); }
  // Command lists may run a little ahead of the drawing: returning to the CPU
  // for every small polygon would cost a fifth of the emulation speed.
  static constexpr u64 kGpuListLeadCycles = 1000;
  bool gpu_ready_for_list() const {
    const u64 ready = gpu_.dma_ready_cycle();
    return ready <= device_cpu_cycle() ||
           ready - device_cpu_cycle() <= kGpuListLeadCycles;
  }
  // One of the Reapers is damaging the running game on purpose.
  bool corruption_active() const {
    return grim_ != nullptr || ram_reaper_enabled_ || gpu_reaper_enabled_;
  }
  u32 cdrom_dma_read() { return cdrom_.dma_read(); }
  u32 cdrom_dma_word_cycles() const;
  bool cdrom_dma_request() const { return cdrom_.dma_request(); }
  bool cdrom_data_ready() const { return cdrom_.sector_data_ready(); }
  bool cdrom_data_request_flag() const { return cdrom_.sector_data_request(); }
  u32 cdrom_dma_words_available() const { return cdrom_.dma_words_available(); }
  void add_cpu_cycle_penalty(u32 cycles) { cpu_.add_cycle_penalty(cycles); }
  void mdec_dma_write(u32 val) { mdec_.dma_write(val); }
  u32 mdec_dma_read() { return mdec_.dma_read(); }
  u8 mdec_dma_out_block() const { return mdec_.dma_out_block(); }
  u8 mdec_dma_out_depth() const { return mdec_.dma_out_depth(); }
  u32 mdec_dma_out_macroblock_seq() const { return mdec_.dma_out_macroblock_seq(); }
  bool mdec_dma_in_request() const { return mdec_.dma_in_request(); }
  bool mdec_dma_out_request() const { return mdec_.dma_out_request(); }
  bool mdec_active() const { return mdec_.is_active(); }
  u32 mdec_dma_out_words_available() const {
    return mdec_.dma_out_words_available();
  }
  const Mdec::DebugStats &mdec_debug_stats() const { return mdec_.debug_stats(); }
  void reset_mdec_debug_stats() { mdec_.reset_debug_stats(); }
  const Mdec::DebugCompare &mdec_debug_compare() const {
    return mdec_.debug_compare();
  }
  void reset_mdec_debug_compare() { mdec_.reset_debug_compare(); }
  DisplayDebugInfo gpu_display_debug_info() const {
    return gpu_.debug_display_info();
  }
  u32 gpu_dot_clock_divider() const {
    static constexpr u32 kDividers[] = {10u, 8u, 5u, 4u, 7u};
    const u8 hres = gpu_.display_mode().hres;
    return hres < 5u ? kDividers[hres] : 8u;
  }
  GpuCommandDebugInfo gpu_command_debug_info() const {
    return gpu_.debug_command_info();
  }
  const MdecUploadProbe &mdec_upload_probe() const { return mdec_upload_probe_; }
  void reset_mdec_upload_probe() { mdec_upload_probe_ = {}; }
  void debug_begin_dma_bus_access(u8 channel);
  void debug_end_dma_bus_access();
  void debug_note_mdec_dma_in_begin(u32 base_addr, u32 words);
  void debug_note_mdec_dma_in_word(u32 read_addr, u32 value);
  void debug_note_mdec_dma_out_begin(u32 base_addr, u32 words, u8 depth,
                                     u8 first_block);
  void debug_note_mdec_dma_out_word(u32 write_addr, u32 value,
                                    u32 macroblock_seq);
  void debug_note_gpu_image_load_begin(u16 x, u16 y, u16 w, u16 h);
  void debug_note_gpu_vblank();
  void debug_note_gpu_image_load_word(u32 value);
  void debug_note_gpu_vram_copy(u16 src_x, u16 src_y, u16 dst_x, u16 dst_y,
                                u16 w, u16 h);
  void spu_dma_write(u32 val);
  u32 spu_dma_read();
  bool spu_dma_request() const { return spu_.dma_request(); }
  const DmaController::TransferDebug &dma_last_debug(int channel) const {
    return dma_.last_debug(channel);
  }
  u32 debug_dma_read(u32 offset) const { return dma_.read(offset); }
  const Timer &debug_timer(int index) const {
    return timers_.debug_timer(index);
  }
  bool store_whole_register(u32 addr, u32 reg, u32 bytes);
  bool debug_timer_hblank_active() const {
    return timers_.debug_hblank_active();
  }
  bool debug_timer_vblank_active() const {
    return timers_.debug_vblank_active();
  }
  u32 debug_timer0_dot_remainder() const {
    return timers_.debug_timer0_dot_remainder();
  }
  u32 debug_timer2_sysclk8_remainder() const {
    return timers_.debug_timer2_sysclk8_remainder();
  }
  void debug_log_frame_state() const;
  void debug_log_recent_ram_writes(u32 addr, u32 radius_bytes,
                                   const char *log_prefix = "BUS") const;
  void debug_log_last_ram_word_write(u32 addr,
                                     const char *log_prefix = "BUS") const;

  struct SnapshotComponentHashes {
    u64 cpu = 0;
    u64 ram = 0;
    u64 gpu = 0;
    u64 irq = 0;
    u64 timers = 0;
    u64 dma = 0;
    u64 sio = 0;
    u64 cdrom = 0;
    u64 spu = 0;
    u64 mdec = 0;
    u64 system = 0;
  };

  // State save/restore for rewind
  bool save_state(SystemSnapshot &out);
  bool restore_state(const SystemSnapshot &snap);
  bool debug_snapshot_component_hashes(SnapshotComponentHashes &out) const;

  // Public component access
  Gpu &gpu() { return gpu_; }
  Cpu &cpu() { return cpu_; }
  Sio &sio() { return sio_; }
  Spu &spu() { return spu_; }
  const Spu &spu() const { return spu_; }
  CdRom &cdrom() { return cdrom_; }
  const CdRom &cdrom() const { return cdrom_; }
  const Bios &bios() const { return bios_; }
  // ROM patches must be applied after reset(), which restores the image.
  Bios &bios_mut() { return bios_; }
  const DmaController &dma() const { return dma_; }
  InterruptController &irq() { return irq_; }
  bool cpu_timing_boundary_requested() const {
    return cpu_timing_boundary_requested_;
  }
  void consume_cpu_timing_boundary_request() {
    cpu_timing_boundary_requested_ = false;
  }

private:
  struct RamAccessLogEntry {
    u32 addr = 0;
    u32 value = 0;
    u32 pc = 0;
    u8 size = 0;
    u8 origin = 0;
  };
  struct RamWordWriteProvenance {
    u32 pc = 0;
    u32 value = 0;
    u32 instruction = 0;
    u8 size = 0;
    u8 origin = 0;
  };
  struct CpuRamWriteContext {
    u32 pc = 0;
    u32 addr = 0;
    u32 value = 0;
    u32 v0 = 0;
    u32 v1 = 0;
    u32 at = 0;
    u32 a0 = 0;
    u32 a1 = 0;
    u32 a2 = 0;
    u32 a3 = 0;
    u32 t0 = 0;
    u32 t1 = 0;
    u64 cycle = 0;
  };
  struct StackTopBurstDebug {
    bool active = false;
    bool logged_context = false;
    u32 pc = 0xFFFFFFFFu;
    u32 start_addr = 0;
    u32 next_addr = 0;
    u32 value = 0;
    u8 size = 0;
    u8 origin = 0;
    u32 count = 0;
  };
  static constexpr size_t kRamWriteHistorySize = 8192u;
  static constexpr size_t kCpuRamWriteContextSize = 1024u;
  void debug_note_main_ram_read(u32 addr, u32 value, u8 size);
  void debug_note_main_ram_write(u32 addr, u32 value, u8 size);
  void debug_track_active_stack_write(const RamAccessLogEntry &entry);
  void debug_track_stack_top_write(const RamAccessLogEntry &entry);
  void debug_log_stack_top_burst_context(const RamAccessLogEntry &entry);
  void populate_gpu_src_write_samples_from_history();
  void log_unhandled_bus_write(const char *width, u32 phys, u32 value,
                               bool io_space, u64 repeat_count,
                               u64 total_count) const;

  // Hardware components
  Bios bios_;
  Ram ram_;
  InterruptController irq_;
  Timers timers_;
  Spu spu_;
  Mdec mdec_;
  Sio sio_;
  CdRom cdrom_;
  DmaController dma_;
  Gpu gpu_;
  Cpu cpu_;

  bool running_ = false;
  bool hw_init_ = false;
  u64 frame_cycles_ = 0;
  double frame_cycle_remainder_ = 0.0;
  std::string last_disc_bin_path_;
  std::string last_disc_cue_path_;

  // Memory control registers (written by BIOS, mostly ignored)
  u32 mem_ctrl_[9] = {};
  u32 ram_size_ = 0;
  u32 cache_ctrl_ = 0;
  u32 mdec_command_shadow_ = 0;
  u32 mdec_command_shadow_mask_ = 0;
  u32 mdec_control_shadow_ = 0;
  u32 mdec_control_shadow_mask_ = 0;
  u32 gpu_gp0_shadow_ = 0;
  u32 gpu_gp0_shadow_mask_ = 0;
  u32 gpu_gp1_shadow_ = 0;
  u32 gpu_gp1_shadow_mask_ = 0;
  u8 post_reg_ = 0;
  MdecUploadProbe mdec_upload_probe_ = {};
  bool gpu_gp0_source_valid_ = false;
  bool gpu_gp0_source_from_dma_ = false;
  u32 gpu_gp0_source_addr_ = 0;
  bool bus_access_from_dma_ = false;
  u8 bus_access_dma_channel_ = 0xFFu;
  u32 bus_access_dma_transfer_id_ = 0;
  std::array<RamAccessLogEntry, kRamWriteHistorySize> ram_write_history_{};
  // One entry per RAM word (512K). Heap-backed on purpose: as a value-
  // initialized std::array member this cost MSVC ~5 s of front-end time in
  // every translation unit that includes system.h.
  std::vector<RamWordWriteProvenance> ram_word_write_provenance_ =
      std::vector<RamWordWriteProvenance>(psx::RAM_SIZE / sizeof(u32));
  std::array<CpuRamWriteContext, kCpuRamWriteContextSize>
      cpu_ram_write_context_{};
  u32 ram_write_history_pos_ = 0;
  u32 ram_write_history_count_ = 0;
  StackTopBurstDebug stack_top_burst_ = {};
  u32 stack_top_write_log_budget_ = 64;
  bool stack_top_write_log_suppressed_ = false;
  u32 active_stack_write_log_budget_ = 96;
  // FMV write hatch: opens on trigger events, logs a limited window
  u32 fmv_write_hatch_remaining_ = 0;
  u32 fmv_write_hatch_total_logged_ = 0;
  u32 fmv_write_hatch_event_count_ = 0;
  bool active_stack_write_log_suppressed_ = false;
  BootDiagnostics boot_diag_ = {};
  ProfilingStats profiling_stats_ = {};
  bool saw_non_bios_exec_ = false;
  u32 bios_menu_streak_after_non_bios_ = 0;
  u64 spu_synced_cpu_cycle_ = 0;
  u64 sio_synced_cpu_cycle_ = 0;
  // Transient timestamp exposed only while a resident native MMIO callback is
  // executing. It is deliberately not architectural/snapshot state.
  u64 jit_device_cycle_override_ = 0;
  bool jit_device_cycle_override_active_ = false;
  bool cpu_timing_boundary_requested_ = false;
  bool spu_skip_sync_for_turbo_ = false;
  // Event scheduler state. *_synced_cycle_ is the absolute CPU cycle each
  // device state is valid at (it may lag the CPU; devices catch up lazily).
  u64 timers_synced_cycle_ = 0;
  u64 cdrom_synced_cycle_ = 0;
  u64 mdec_synced_cycle_ = 0;
  // Nominal start of the next frame. Scanline/frame edges are absolute, so an
  // instruction that overshoots an edge shortens the following scanline.
  u64 frame_edge_cycle_ = 0;
  // Timers hold HBlank/VBlank-dependent state, so they are never advanced past
  // the next scanline edge before that edge has been applied.
  u64 scanline_edge_cycle_ = kNoDeadline;
  // Absolute cycle the CPU was last budgeted to run to (0 outside run_frame).
  u64 run_end_cycle_ = 0;
  u64 dma_service_cycle_ = kNoDeadline;
  u64 catchup_cycle_ = 0;
  bool catchup_active_ = false;
  struct IoScope;
  void service_dma();
  std::atomic<bool> ram_reaper_enabled_{false};
  std::atomic<u32> ram_reaper_range_start_{0};
  std::atomic<u32> ram_reaper_range_end_{psx::RAM_SIZE - 1u};
  std::atomic<u32> ram_reaper_writes_per_frame_{1};
  std::atomic<u32> ram_reaper_intensity_x10_{1000};
  std::atomic<bool> ram_reaper_affect_main_ram_{true};
  std::atomic<bool> ram_reaper_affect_vram_{true};
  std::atomic<bool> ram_reaper_affect_spu_ram_{true};
  std::atomic<bool> ram_reaper_use_custom_seed_{false};
  std::atomic<u64> ram_reaper_seed_{1};
  std::atomic<u64> ram_reaper_last_seed_{0};
  std::atomic<u64> ram_reaper_total_mutations_{0};
  std::mt19937 ram_reaper_rng_{};
  bool ram_reaper_rng_seeded_ = false;
  bool ram_reaper_prev_enabled_ = false;
  bool ram_reaper_prev_use_custom_seed_ = false;
  u64 ram_reaper_prev_seed_ = 0;
  std::atomic<u32> ram_reaper_engine_packed_{0};
  std::atomic<s32> ram_reaper_engine_offset_{0x100};
  std::atomic<u32> ram_reaper_every_{0};
  std::atomic<u32> ram_reaper_burst_frames_{0};
  std::atomic<u32> ram_reaper_freeze_cells_{0};
  struct RamReaperFrozen {
    u8 target; // 0 main RAM, 1 VRAM (word index), 2 sound RAM
    u32 at;
    u16 value;
  };
  std::vector<RamReaperFrozen> ram_reaper_frozen_;
  u32 ram_reaper_freeze_next_ = 0;
  u32 ram_reaper_pass_frame_ = 0;
  std::atomic<bool> gpu_reaper_enabled_{false};
  std::atomic<u32> gpu_reaper_writes_per_frame_{1};
  std::atomic<u32> gpu_reaper_intensity_x10_{1000};
  std::atomic<bool> gpu_reaper_affect_geometry_{true};
  std::atomic<bool> gpu_reaper_affect_texture_state_{true};
  std::atomic<bool> gpu_reaper_affect_display_state_{false};
  std::atomic<bool> gpu_reaper_use_custom_seed_{false};
  std::atomic<u64> gpu_reaper_seed_{1};
  std::atomic<u64> gpu_reaper_last_seed_{0};
  std::atomic<u64> gpu_reaper_total_mutations_{0};
  std::mt19937 gpu_reaper_rng_{};
  bool gpu_reaper_rng_seeded_ = false;
  bool gpu_reaper_prev_enabled_ = false;
  bool gpu_reaper_prev_use_custom_seed_ = false;
  u64 gpu_reaper_prev_seed_ = 0;
  std::atomic<bool> sound_reaper_enabled_{false};
  std::atomic<u32> sound_reaper_writes_per_frame_{1};
  std::atomic<u32> sound_reaper_intensity_x10_{1000};
  std::atomic<bool> sound_reaper_affect_pitch_{true};
  std::atomic<bool> sound_reaper_affect_envelope_{true};
  std::atomic<bool> sound_reaper_affect_reverb_{true};
  std::atomic<bool> sound_reaper_affect_mixer_{true};
  std::atomic<bool> sound_reaper_use_custom_seed_{false};
  std::atomic<u64> sound_reaper_seed_{1};
  std::atomic<u64> sound_reaper_last_seed_{0};
  std::atomic<u64> sound_reaper_total_mutations_{0};
  std::mt19937 sound_reaper_rng_{};
  bool sound_reaper_rng_seeded_ = false;
  bool sound_reaper_prev_enabled_ = false;
  bool sound_reaper_prev_use_custom_seed_ = false;
  u64 sound_reaper_prev_seed_ = 0;
  InputRecorder* input_recorder_ = nullptr;
  GrimGenomeRuntime *grim_ = nullptr;
  // What the MDEC calls while an FMV corruption is on: the FMV Reaper first, then
  // the genome's mdec_fmv genes.
  struct FmvDispatch final : GrimFmvHook {
    GrimGenomeRuntime *genome = nullptr;
    bool classic_on = false;
    GrimFmvKnobs classic;
    GrimRng classic_rng;
    GrimFmvMacroblock classic_mb;
    std::atomic<u64> classic_hits{0};
    GrimFmvAudioMemory classic_audio;
    u32 frames_since_macroblock = kGrimFmvAudioIdleFrames; // movie playing while below the limit
    void fmv_begin_macroblock() override;
    u16 fmv_coefficient(u16 halfword) override;
    void fmv_quant_table(u8 *table, size_t n) override;
    void fmv_blocks(int *blocks, size_t count) override;
    u32 fmv_output_word(u32 word) override;
  } fmv_;
  std::mutex fmv_config_mutex_;
  GrimFmvReaperConfig fmv_config_;      // last set (under the mutex)
  GrimFmvReaperConfig fmv_applied_;     // what the core runs with
  void apply_fmv_reaper_for_frame();
  std::string grim_rom_error_;
  void grim_apply_rom_genes();
  void grim_write_spu16(u32 offset, u16 value);
  bool input_playback_stop_requested_ = false;
  void note_cdrom_io(u32 phys_addr);
  void note_sio_io(u32 phys_addr);
  void maybe_log_ram_watch_write(u32 phys_addr, u32 value, u32 size_bytes);
  void sync_spu_to_cpu();
  void sync_sio_to_cpu();
  void apply_ram_reaper_for_frame();
  void apply_gpu_reaper_for_frame();
  void apply_sound_reaper_for_frame();
  // Faulty Hardware Simulator (Phase 5.1): frame start and every eighth scanline.
  void grim_hardware_tick(bool frame_tick);
  u64 grim_hw_dma_words_prev_ = 0;
  u32 grim_hw_bus_load_q10_ = 0;
};

// Timer IRQ helper (called from timer.cpp)
void timer_fire_irq(System *sys, int index);

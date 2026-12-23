#pragma once

#include "audio_ring_buffer.h"
#include "types.h"
#include <SDL.h>
#include <algorithm>
#include <atomic>
#include <array>
#include <fstream>
#include <string>
#include <vector>

class System;

class Spu {
public:
  static constexpr u32 RAM_SIZE_BYTES = 512u * 1024u;
  struct AudioDiag {
    u64 generated_frames = 0;
    u64 queued_frames = 0;
    u64 dropped_frames = 0;
    u64 overrun_events = 0;
    u64 underrun_events = 0;
    u64 capture_frames = 0;
    u64 reverb_mix_frames = 0;
    u64 reverb_ram_writes = 0;
    u64 key_on_events = 0;
    u64 key_off_events = 0;
    u64 end_flag_events = 0;
    u64 loop_end_events = 0;
    u64 nonloop_end_events = 0;
    u64 off_due_to_end_flag = 0;
    u64 off_due_to_release_env0 = 0;
    u64 release_to_off_events = 0;
    u64 kon_retrigger_events = 0;
    u64 koff_high_env_events = 0;
    u64 kon_to_retrigger_events = 0;
    u64 kon_to_retrigger_total_samples = 0;
    u32 kon_to_retrigger_min_samples = 0;
    u32 kon_to_retrigger_max_samples = 0;
    u64 kon_to_koff_events = 0;
    u64 kon_to_koff_total_samples = 0;
    u32 kon_to_koff_min_samples = 0;
    u32 kon_to_koff_max_samples = 0;
    u32 kon_to_koff_min_voice = 0xFFFFFFFFu;
    u32 kon_to_koff_min_addr = 0;
    u16 kon_to_koff_min_pitch = 0;
    u16 kon_to_koff_min_adsr2 = 0;
    u64 koff_short_window_events = 0;

    // UI-visible KON/KOFF write aggregation diagnostics.
    u64 kon_write_events_low = 0;
    u64 kon_write_events_high = 0;
    u64 koff_write_events_low = 0;
    u64 koff_write_events_high = 0;
    u64 kon_bits_collected = 0;
    u64 koff_bits_collected = 0;
    u64 kon_multiwrite_same_sample_events = 0;
    u64 koff_multiwrite_same_sample_events = 0;

    u64 v16_kon_write_events = 0;
    u64 v16_koff_write_events = 0;
    u64 v16_kon_write_to_koff_events = 0;
    u64 v16_kon_write_to_koff_total_cpu_cycles = 0;
    u64 v16_kon_write_to_koff_min_cpu_cycles = 0;
    u64 v16_kon_write_to_koff_max_cpu_cycles = 0;
    u64 v16_kon_write_to_koff_total_samples = 0;
    u32 v16_kon_write_to_koff_min_samples = 0;
    u32 v16_kon_write_to_koff_max_samples = 0;
    u64 v16_kon_apply_events = 0;
    u64 v16_koff_apply_events = 0;
    u64 v16_kon_to_koff_apply_events = 0;
    u64 v16_kon_to_koff_apply_total_samples = 0;
    u32 v16_kon_to_koff_apply_min_samples = 0;
    u32 v16_kon_to_koff_apply_max_samples = 0;
    u64 v16_kon_reapply_without_koff = 0;
    u64 v16_koff_without_kon = 0;
    u64 v16_strobe_samples_with_kon = 0;
    u64 v16_strobe_samples_with_koff = 0;
    u64 v16_strobe_samples_with_both = 0;
    u64 key_write_unsynced_events = 0;
    u64 key_write_unsynced_max_cpu_lag = 0;
    u64 key_write_while_spu_disabled = 0;
    u64 keyon_ignored_while_disabled = 0;
    u64 keyoff_ignored_while_disabled = 0;
    u64 spucnt_enable_set_events = 0;
    u64 spucnt_enable_clear_events = 0;
    u64 spu_disable_forced_off_voices = 0;
    u64 spu_disable_span_events = 0;
    u64 spu_disable_span_total_samples = 0;
    u32 spu_disable_span_min_samples = 0;
    u32 spu_disable_span_max_samples = 0;
    u64 release_samples_total = 0;
    u32 release_samples_min = 0;
    u32 release_samples_max = 0;
    u64 release_fast_events = 0;
    u64 logical_voice_samples = 0;
    u64 logical_voice_accum = 0;
    u32 logical_voice_peak = 0;
    u64 logical_voice_peak_sample = 0;
    u64 logical_voice_peak_key_on_events = 0;
    u64 logical_voice_peak_key_off_events = 0;
    u32 logical_voice_peak_endx_mask = 0;
    u64 env_voice_samples = 0;
    u64 env_voice_accum = 0;
    u32 env_voice_peak = 0;
    u64 env_voice_peak_sample = 0;
    u64 env_voice_peak_key_on_events = 0;
    u64 env_voice_peak_key_off_events = 0;
    u32 env_voice_peak_endx_mask = 0;
    u64 audible_voice_samples = 0;
    u64 audible_voice_accum = 0;
    u32 audible_voice_peak = 0;
    u64 audible_voice_peak_sample = 0;
    u64 audible_voice_peak_key_on_events = 0;
    u64 audible_voice_peak_key_off_events = 0;
    u32 audible_voice_peak_endx_mask = 0;
    u64 active_voice_samples = 0;
    u64 active_voice_accum = 0;
    u32 active_voice_peak = 0;
    u64 voice_cap_frames = 0;
    u64 no_voice_frames = 0;
    u64 muted_output_frames = 0;
    u64 cd_frames_mixed = 0;
    u64 spucnt_writes = 0;
    u64 spucnt_mute_toggle_events = 0;
    u64 spucnt_mute_set_events = 0;
    u64 spucnt_mute_clear_events = 0;
    u16 spucnt_last = 0;
    u64 clip_events_dry = 0;
    u64 clip_events_wet = 0;
    u64 clip_events_out = 0;
    u64 reverb_guard_events = 0;
    bool gaussian_active = false;
    bool reverb_enabled = false;
    bool saw_reverb_config_write = false;
    float peak_dry_l = 0.0f;
    float peak_dry_r = 0.0f;
    float peak_wet_l = 0.0f;
    float peak_wet_r = 0.0f;
    float peak_mix_l = 0.0f;
    float peak_mix_r = 0.0f;
    u32 queue_peak_bytes = 0;
    u32 queue_last_bytes = 0;
  };

  struct AudioQueueStats {
    // All time-domain audio counts in this structure are stereo frames.
    // A stereo frame contains one left and one right s16 sample value.
    u64 emulated_cpu_cycles = 0;
    u64 expected_spu_stereo_frames = 0;
    u64 produced_stereo_frames = 0;
    u64 pushed_stereo_frames = 0;
    u64 callback_consumed_stereo_frames = 0;
    u64 callback_output_stereo_frames = 0;
    u64 callback_silence_stereo_frames = 0;
    u64 callback_stutter_stereo_frames = 0;
    u64 callback_invocations = 0;
    u64 dropped_stereo_frames = 0;
    u64 underrun_count = 0;
    u64 overrun_count = 0;
    u64 callback_lock_misses = 0;
    u64 smooth_trim_count = 0;
    u64 smooth_trim_stereo_frames = 0;
    u64 hard_trim_count = 0;
    u64 hard_trim_stereo_frames = 0;
    u64 stutter_enter_count = 0;
    u64 stutter_exit_count = 0;
    // These two counters intentionally count individual interleaved s16
    // sample values because they describe amplitude processing, not time.
    u64 output_clipped_samples = 0;
    u64 read_pointer_discontinuity_count = 0;
    u64 queue_reset_count = 0;
    u64 device_reinit_count = 0;
    u64 produced_stereo_frames_window = 0;
    u64 pushed_stereo_frames_window = 0;
    u64 callback_consumed_stereo_frames_window = 0;
    u64 callback_output_stereo_frames_window = 0;
    s64 producer_consumer_drift_stereo_frames_window = 0;
    double producer_consumer_drift_percent = 0.0;
    u32 queue_stereo_frames = 0;
    u32 max_observed_queue_stereo_frames = 0;
    u32 target_stereo_frames = 0;
    u32 soft_latency_stereo_frames = 0;
    u32 max_stereo_frames = 0;
    u32 smooth_trim_last_stereo_frames = 0;
    u32 smooth_trim_queue_before_stereo_frames = 0;
    u32 smooth_trim_queue_after_stereo_frames = 0;
    u32 hard_trim_last_stereo_frames = 0;
    u32 stutter_enter_stereo_frames = 0;
    u32 stutter_exit_stereo_frames = 0;
    u32 output_peak_sample_before_clamp = 0;
    u32 requested_callback_sample_rate = 0;
    u32 obtained_callback_sample_rate = 0;
    u32 preferred_device_sample_rate = 0;
    u32 emulated_sample_rate = 0;
    u32 requested_callback_buffer_frames = 0;
    u32 obtained_callback_buffer_frames = 0;
    u16 requested_sample_format = 0;
    u16 obtained_sample_format = 0;
    u16 preferred_device_sample_format = 0;
    u8 requested_channels = 0;
    u8 obtained_channels = 0;
    u8 preferred_device_channels = 0;
    bool queue_enabled = false;
    bool device_open = false;
    bool playback_enabled = false;
    bool stutter_active = false;
    bool smooth_trim_enabled = false;
    bool raw_drift_mode = false;
    bool preferred_device_format_available = false;
    bool sdl_internal_conversion_expected = false;
  };

  void init(System *sys);
  void shutdown();
  void reset();

  u16 read16(u32 offset) const;
  void write16(u32 offset, u16 value);
  void corrupt_ram_byte(u32 offset, u8 value);
  void corrupt_runtime_state(u32 selector, u32 value);
  void dma_write(u32 value);
  u32 dma_read();
  bool dma_request() const;
  // The transfer unit on its own, for when no sound is generated.
  void tick_transfer(u32 cycles);
  // True while an SPU IRQ can still be raised autonomously (IRQ9 enabled and
  // not yet flagged): the scheduler then syncs the SPU every sample.
  bool irq_watch_active() const;
  static constexpr u32 kNoEvent = 0xFFFFFFFFu;
  // CPU cycles the SPU takes to move one word between its FIFO and its RAM.
  // The console log only bounds it (1638 to 18022 cycles for 256 words).
  static constexpr u32 kTransferCyclesPerWord = 32u;
  // Cycles until the DMA request line changes by itself: the SPUCNT transfer
  // mode is latched, or the FIFO has been dealt with.
  u32 cycles_until_event() const;
  static constexpr u32 sample_cycles() { return psx::CPU_CLOCK_HZ / 44100u; }
  void push_cd_audio_samples(const std::vector<s16> &samples, u32 sample_rate);
  void set_output_speed(double speed) {
    const double clamped = std::max(0.25, std::min(speed, 4.0));
    audio_output_speed_.store(clamped, std::memory_order_release);
  }
  void set_reverb_mix_multiplier(double multiplier) {
    const double clamped = std::max(0.0, std::min(multiplier, 4.0));
    reverb_mix_multiplier_.store(clamped, std::memory_order_release);
  }
  void set_host_playback_enabled(bool enabled);
  void reset_audio_output(const char *reason);
  void reinitialize_audio_device();
  void set_force_reverb(bool enabled);
  void set_lag_stutter_hint(bool enabled) {
    lag_stutter_hint_.store(enabled, std::memory_order_release);
  }

  void tick(u32 cycles);
  void mark_synced_to_cpu(u64 cpu_cycle) { last_synced_cpu_cycle_ = cpu_cycle; }

  const u8* spu_ram_data() const { return spu_ram_.data(); }
  u8* spu_ram_mut_data() { return spu_ram_.data(); }
  static constexpr u32 kSpuRamSize = RAM_SIZE_BYTES;
  void save_state(std::vector<u8>& buf) const;
  void restore_state(const u8*& pos, size_t& remaining);

  u16 status() const { return spustat_; }
  // Bit n is set while voice n's envelope is not Off.
  u32 active_voice_mask() const {
    u32 mask = 0;
    for (int v = 0; v < NUM_VOICES; ++v) {
      if (voices_[v].phase != VoiceState::AdsrPhase::Off) {
        mask |= 1u << v;
      }
    }
    return mask;
  }
  const AudioDiag &audio_diag() const { return audio_diag_; }
  void reset_audio_diag();
  AudioQueueStats audio_queue_stats(bool reset_window = false) const;
  void reset_audio_queue_stats();

  void set_audio_capture(bool enabled) { capture_enabled_ = enabled; }
  bool audio_capture_enabled() const { return capture_enabled_; }
  void clear_audio_capture();
  // Grim Reaper live death watch: a copy of every produced stereo block (before
  // resampling) is appended here. Set and cleared only while the emulator is
  // paused; nullptr (the default) costs one branch per produced block.
  void set_audio_tap(std::vector<s16> *tap) { audio_tap_ = tap; }
  const std::vector<s16> &audio_capture_samples() const {
    return capture_samples_;
  }
  bool export_voice_sample_to_file(int voice, const std::string &path,
                                   std::string *error = nullptr) const;
  bool export_voice_samples_to_file(const std::vector<int> &voices,
                                    const std::string &path,
                                    std::string *error = nullptr) const;
  bool load_replacement_sample_from_file(const std::string &path,
                                         std::string *error = nullptr);
  void clear_replacement_sample();
  void set_replacement_sample_enabled(bool enabled) {
    replacement_sample_enabled_ = enabled && !replacement_sample_.empty();
  }
  bool replacement_sample_enabled() const { return replacement_sample_enabled_; }
  bool replacement_sample_loaded() const { return !replacement_sample_.empty(); }
  size_t replacement_sample_bytes() const { return replacement_sample_.size(); }

  // ── Ring-buffer audio pipeline ─────────────────────────────────────
  // Called once per frame from the app/main thread for audio diagnostics.
  // Playback itself is pulled by SDL's audio callback so tiny buffers do not
  // depend on GUI frame pacing.
  void pump_audio_to_device();

  // Direct access for UI / diagnostics.
  AudioRingBuffer &ring_buffer() { return audio_ring_buffer_; }
  const AudioRingBuffer &ring_buffer() const { return audio_ring_buffer_; }

private:
  static constexpr int SAMPLE_RATE = 44100;
  static constexpr int NUM_VOICES = 24;
  static constexpr int VOICE_REG_STRIDE = 0x10;
  static constexpr int TRACE_VOICE = 16;
  static constexpr u32 KOFF_DEBOUNCE_SAMPLES = 64u;
  static constexpr u32 SPU_RAM_MASK = 0x7FFFFu;
  static constexpr u32 SPU_RAM_WORD_MASK = 0x7FFFEu;
  static constexpr u32 SPUCNT_MODE_APPLY_DELAY_CYCLES = 0x100u;
  static constexpr size_t CAPTURE_MAX_SAMPLES =
      static_cast<size_t>(SAMPLE_RATE) * 2 * 180;
  static constexpr size_t CD_INPUT_MAX_SAMPLES =
      static_cast<size_t>(SAMPLE_RATE) * 2 * 8;
  static constexpr size_t ADPCM_BLOCK_BYTES = 16u;
  static constexpr size_t FORCE_REVERB_DELAY_SAMPLES = 8192u;
  static constexpr size_t FORCE_REVERB_EARLY_TAP_SAMPLES = 2731u;

  struct VoiceState {
    enum class AdsrPhase { Off, Attack, Decay, Sustain, Release };

    bool key_on = false;
    u32 addr = 0;
    u32 repeat_addr = 0;
    u32 last_block_addr = 0;
    u8 last_adpcm_flags = 0;
    int sample_index = 28;
    bool stop_after_block = false;
    u32 pitch_counter = 0; // 12.12 fixed-point

    std::array<s16, 28> decoded{};
    s16 hist1 = 0;
    s16 hist2 = 0;
    std::array<s16, 4> gauss_hist{};
    bool gauss_ready = false;

    s16 current_vol_l = 0;
    s16 current_vol_r = 0;
    s16 sweep_vol_l = 0;
    s16 sweep_vol_r = 0;
    u16 sweep_counter_l = 0;
    u16 sweep_counter_r = 0;
    // The repeat register was written after key-on: it now overrides the
    // sample's own loop-start markers until the next key-on.
    bool repeat_locked = false;

    AdsrPhase phase = AdsrPhase::Off;
    u16 env_level = 0;
    u16 sustain_level = 0;
    u16 adsr_counter = 0;
    u8 attack_shift = 0;
    u8 attack_step = 0;
    u8 decay_shift = 0;
    u8 sustain_shift = 0;
    u8 sustain_step = 0;
    u8 release_shift = 0;
    bool attack_exp = false;
    bool sustain_exp = false;
    bool sustain_decrease = false;
    bool release_exp = false;

    bool release_tracking = false;
    u64 release_start_sample = 0;
    bool use_replacement_sample = false;
  };

  struct ReverbRegs {
    std::array<u16, 32> raw = {};
    u16 d_apf1 = 0;
    u16 d_apf2 = 0;
    s16 v_iir = 0;
    s16 v_comb1 = 0;
    s16 v_comb2 = 0;
    s16 v_comb3 = 0;
    s16 v_comb4 = 0;
    s16 v_wall = 0;
    s16 v_apf1 = 0;
    s16 v_apf2 = 0;
    u16 m_lsame = 0;
    u16 m_rsame = 0;
    u16 m_lcomb1 = 0;
    u16 m_rcomb1 = 0;
    u16 m_lcomb2 = 0;
    u16 m_rcomb2 = 0;
    u16 d_lsame = 0;
    u16 d_rsame = 0;
    u16 m_ldiff = 0;
    u16 m_rdiff = 0;
    u16 m_lcomb3 = 0;
    u16 m_rcomb3 = 0;
    u16 m_lcomb4 = 0;
    u16 m_rcomb4 = 0;
    u16 d_ldiff = 0;
    u16 d_rdiff = 0;
    u16 m_lapf1 = 0;
    u16 m_rapf1 = 0;
    u16 m_lapf2 = 0;
    u16 m_rapf2 = 0;
    s16 v_lin = 0;
    s16 v_rin = 0;
  };

  struct ReverbState {
    bool process_right = false;
    u32 cursor = 0;
    std::array<s16, 39> in_hist_l = {};
    std::array<s16, 39> in_hist_r = {};
    std::array<s16, 39> out_hist_l = {};
    std::array<s16, 39> out_hist_r = {};
    s16 last_in_l = 0;
    s16 last_in_r = 0;
  };

  System *sys_ = nullptr;
  SDL_AudioDeviceID audio_device_ = 0;
  bool audio_enabled_ = false;
  std::atomic<bool> audio_started_{false};
  std::atomic<bool> host_playback_enabled_{false};
  std::atomic<bool> audio_queue_enabled_{true};
  std::atomic<bool> smooth_trim_enabled_{false};
  std::atomic<bool> lag_stutter_enabled_{true};
  std::atomic<bool> slowdown_stutter_enabled_{false};
  std::atomic<bool> starvation_stutter_active_{false};
  std::atomic<bool> raw_drift_mode_{false};
  bool capture_enabled_ = false;
  std::vector<s16> *audio_tap_ = nullptr;
  u32 host_buffer_bytes_ = 0;
  u32 opened_audio_samples_ = 0;
  std::atomic<u32> obtained_callback_sample_rate_{0};
  std::atomic<u32> obtained_callback_buffer_frames_{0};
  std::atomic<u32> target_queue_stereo_frames_{0};
  std::atomic<u32> soft_queue_stereo_frames_{0};
  std::atomic<u32> max_queue_stereo_frames_{0};
  std::atomic<u32> stutter_enter_stereo_frames_{0};
  std::atomic<u32> stutter_exit_stereo_frames_{0};
  u32 requested_callback_sample_rate_ = 0;
  u32 requested_callback_buffer_frames_ = 0;
  u16 requested_sample_format_ = 0;
  u16 obtained_sample_format_ = 0;
  u8 requested_channels_ = 0;
  u8 obtained_channels_ = 0;
  u32 preferred_device_sample_rate_ = 0;
  u16 preferred_device_sample_format_ = 0;
  u8 preferred_device_channels_ = 0;
  bool preferred_device_format_available_ = false;
  bool sdl_internal_conversion_expected_ = false;
  u64 last_audio_stats_log_counter_ = 0;
  u64 last_audio_stats_log_cpu_cycles_ = 0;
  u64 last_audio_stats_log_produced_stereo_frames_ = 0;
  u64 last_audio_stats_log_pushed_stereo_frames_ = 0;
  u64 last_audio_stats_log_consumed_stereo_frames_ = 0;
  u64 last_audio_stats_log_output_stereo_frames_ = 0;
  u64 last_audio_stats_log_callback_invocations_ = 0;
  size_t next_audio_stats_milestone_ = 0;
  bool soft_correction_active_ = false;
  u32 soft_correction_callback_counter_ = 0;

  std::array<u16, 0x200> regs_ = {};
  std::array<u8, 512 * 1024> spu_ram_ = {};
  std::array<VoiceState, NUM_VOICES> voices_ = {};

  u16 spucnt_ = 0;
  u16 spustat_ = 0;
  u16 spucnt_mode_latched_ = 0;
  u16 spucnt_mode_pending_ = 0;
  u32 spucnt_mode_delay_cycles_ = 0;
  u32 irq_addr_ = 0;
  u32 transfer_addr_ = 0;
  u32 transfer_busy_cycles_ = 0;
  // Sample index (0..511) into the four 1 KB capture buffers at 0x00000.
  u16 capture_pos_ = 0;

  u32 pitch_mod_mask_ = 0;
  u32 noise_on_mask_ = 0;
  u32 reverb_on_mask_ = 0;
  u32 endx_mask_ = 0;

  s16 master_vol_l_ = 0x3FFF;
  s16 master_vol_r_ = 0x3FFF;
  u16 master_sweep_counter_l_ = 0;
  u16 master_sweep_counter_r_ = 0;
  s16 reverb_depth_l_ = 0;
  s16 reverb_depth_r_ = 0;
  s16 cd_vol_l_ = 0;
  s16 cd_vol_r_ = 0;
  s16 ext_vol_l_ = 0;
  s16 ext_vol_r_ = 0;

  u32 reverb_base_addr_ = 0;
  ReverbRegs reverb_regs_ = {};
  ReverbState reverb_state_ = {};

  double sample_accum_ = 0.0;
  u64 sample_clock_ = 0;
  u64 last_synced_cpu_cycle_ = 0;
  std::atomic<double> audio_output_speed_{1.0};
  std::atomic<double> reverb_mix_multiplier_{1.0};
  std::atomic<bool> force_reverb_enabled_{false};
  std::atomic<bool> lag_stutter_hint_{false};

  s16 noise_level_ = 1;
  s32 noise_timer_ = 0;

  AudioDiag audio_diag_ = {};
  AudioRingBuffer audio_ring_buffer_;
  mutable std::atomic<u64> emulated_cpu_cycles_total_{0};
  mutable std::atomic<u64> produced_stereo_frames_total_{0};
  mutable std::atomic<u64> pushed_stereo_frames_total_{0};
  mutable std::atomic<u64> callback_consumed_stereo_frames_total_{0};
  mutable std::atomic<u64> callback_output_stereo_frames_total_{0};
  mutable std::atomic<u64> callback_silence_stereo_frames_total_{0};
  mutable std::atomic<u64> callback_stutter_stereo_frames_total_{0};
  mutable std::atomic<u64> callback_invocations_total_{0};
  mutable std::atomic<u64> dropped_stereo_frames_total_{0};
  mutable std::atomic<u64> audio_underrun_count_{0};
  mutable std::atomic<u64> audio_overrun_count_{0};
  mutable std::atomic<u64> callback_lock_misses_{0};
  mutable std::atomic<u64> smooth_trim_count_{0};
  mutable std::atomic<u64> smooth_trim_stereo_frames_{0};
  mutable std::atomic<u64> hard_trim_count_{0};
  mutable std::atomic<u64> hard_trim_stereo_frames_{0};
  mutable std::atomic<u64> stutter_enter_count_{0};
  mutable std::atomic<u64> stutter_exit_count_{0};
  mutable std::atomic<u64> output_clipped_samples_{0};
  mutable std::atomic<u64> read_pointer_discontinuity_count_{0};
  mutable std::atomic<u64> audio_queue_reset_count_{0};
  mutable std::atomic<u64> audio_device_reinit_count_{0};
  mutable std::atomic<u64> produced_stereo_frames_window_{0};
  mutable std::atomic<u64> pushed_stereo_frames_window_{0};
  mutable std::atomic<u64> callback_consumed_stereo_frames_window_{0};
  mutable std::atomic<u64> callback_output_stereo_frames_window_{0};
  mutable std::atomic<u32> max_observed_queue_stereo_frames_{0};
  mutable std::atomic<u32> smooth_trim_last_stereo_frames_{0};
  mutable std::atomic<u32> smooth_trim_queue_before_stereo_frames_{0};
  mutable std::atomic<u32> smooth_trim_queue_after_stereo_frames_{0};
  mutable std::atomic<u32> hard_trim_last_stereo_frames_{0};
  mutable std::atomic<u32> output_peak_sample_before_clamp_{0};
  mutable std::atomic<u64> audio_measurement_start_counter_{0};
  mutable std::atomic<u64> measurement_start_cpu_cycles_{0};
  mutable std::atomic<u64> measurement_start_produced_stereo_frames_{0};
  mutable std::atomic<u64> measurement_start_pushed_stereo_frames_{0};
  mutable std::atomic<u64> measurement_start_consumed_stereo_frames_{0};
  mutable std::atomic<u64> measurement_start_output_stereo_frames_{0};
  mutable std::atomic<u64> measurement_start_callback_invocations_{0};
  std::vector<s16> mix_buffer_;
  std::vector<s16> capture_samples_;
  std::ofstream host_wav_capture_;
  u32 host_wav_capture_bytes_ = 0;
  std::vector<s16> cd_input_samples_;
  std::vector<u8> replacement_sample_;
  bool replacement_sample_enabled_ = false;
  size_t cd_input_read_pos_ = 0;
  s16 cd_last_sample_l_ = 0;
  s16 cd_last_sample_r_ = 0;
  bool cd_stream_started_ = false;
  u32 cd_gap_ramp_samples_ = 0;
  bool cd_gap_active_ = false;
  std::array<float, FORCE_REVERB_DELAY_SAMPLES> force_reverb_delay_l_ = {};
  std::array<float, FORCE_REVERB_DELAY_SAMPLES> force_reverb_delay_r_ = {};
  size_t force_reverb_delay_pos_ = 0;
  u32 cd_rejoin_blend_samples_ = 0;
  s16 cd_rejoin_from_l_ = 0;
  s16 cd_rejoin_from_r_ = 0;
  double cd_resample_src_pos_ = 1.0;
  u32 cd_resample_in_rate_ = SAMPLE_RATE;
  bool cd_resample_prev_valid_ = false;
  s16 cd_resample_prev_l_ = 0;
  s16 cd_resample_prev_r_ = 0;
  double turbo_resample_src_pos_ = 0.0;
  double turbo_resample_speed_ = 1.0;
  bool turbo_resample_prev_valid_ = false;
  s16 turbo_resample_prev_l_ = 0;
  s16 turbo_resample_prev_r_ = 0;

  std::array<u64, NUM_VOICES> last_kon_sample_ = {};
  std::array<bool, NUM_VOICES> has_last_kon_ = {};

  u64 v16_last_kon_write_cpu_cycle_ = 0;
  u64 v16_last_kon_write_sample_ = 0;
  bool v16_has_last_kon_write_ = false;
  u64 v16_last_kon_apply_sample_ = 0;
  bool v16_has_last_kon_apply_ = false;
  bool v16_waiting_for_koff_ = false;

  bool spu_disabled_window_active_ = false;
  u64 spu_disable_start_sample_ = 0;

  u32 pending_kon_mask_ = 0;
  u32 pending_koff_mask_ = 0;

  u64 last_kon_write_sample_ = 0;
  bool has_last_kon_write_sample_ = false;
  u64 last_koff_write_sample_ = 0;
  bool has_last_koff_write_sample_ = false;

  static s16 sat16(s32 value);
  static s32 mul_q15(s32 a, s32 b);
  static float q15_to_float(s16 value);
  static u32 popcount32(u32 value);

  bool collect_voice_sample_bytes(int voice, std::vector<u8> &out,
                                  std::string *error) const;
  bool build_combined_voice_sample(const std::vector<int> &voices,
                                   std::vector<u8> &out,
                                   std::string *error) const;
  bool validate_replacement_sample(const std::vector<u8> &sample,
                                   std::string *error) const;
  bool decode_adpcm_block(int voice);
  bool fetch_voice_sample(int voice, s16 &sample);
  void seed_gaussian_history(int voice);
  void shift_gaussian_history(int voice);
  s16 interpolate_gaussian(const VoiceState &voice) const;
  s16 apply_envelope(s16 sample, const VoiceState &voice) const;

  static void tick_volume_sweep(u16 control, s16 &level, u16 &counter);
  void write_capture_buffers(s16 cd_l, s16 cd_r, s16 voice1, s16 voice3);
  void tick_global_sweeps();
  void tick_adsr(int voice, VoiceState &voice_state);

  void key_on_voice(int voice);
  void key_off_voice(int voice);
  void cut_voices_immediate(u32 mask);
  void apply_pending_key_strobes();

  s16 next_noise_sample();

  void write_reverb_reg(u32 offset, u16 value);
  void decode_reverb_regs();
  u32 reverb_work_size_bytes() const;
  u32 reverb_addr_from_reg(u16 reg, s32 delta_bytes);
  s16 read_spu_s16(u32 addr);
  void write_spu_s16(u32 addr, s16 value, bool reverb_write);
  s16 fir39_q15(const std::array<s16, 39> &history) const;
  s16 step_reverb_channel(bool right_channel, s16 lin, s16 rin,
                          bool writes_enabled, bool same_diff_enabled);
  std::array<float, 2> step_reverb(float send_l, float send_r, u16 spucnt_eff);
  void reset_forced_reverb_state();
  bool start_host_wav_capture(const std::string &path);
  void stop_host_wav_capture();
  void append_host_wav_capture(const s16 *samples, size_t count);
  static void sdl_audio_callback_thunk(void *userdata, Uint8 *stream, int len);
  void sdl_audio_callback(Uint8 *stream, int len);
  void apply_forced_reverb_fallback(float send_l, float send_r, float &wet_l,
                                    float &wet_r);

  // Called internally by tick() — pushes generated samples into the ring
  // buffer and handles audio capture.  Does NOT touch SDL.
  std::vector<s16> resample_output_for_speed(const std::vector<s16> &samples,
                                             double speed);
  void enqueue_ring_buffer(const std::vector<s16> &samples);

  u16 spucnt_effective() const;
  void tick_spucnt_mode_delay(u32 cycles);
  void clear_irq9_flag();
  void maybe_raise_irq9_for_ram_access(u32 start_addr, u32 byte_count);
};

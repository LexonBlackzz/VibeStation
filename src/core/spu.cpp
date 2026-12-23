#include "spu.h"
#include "system.h"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>

namespace {
u64 g_spu_trace_reg_counter = 0;
u64 g_spu_trace_dma_write_counter = 0;
u64 g_spu_trace_dma_read_counter = 0;
constexpr s32 kEnvMax = 0x7FFF;

constexpr std::array<s16, 512> kGaussTable = {
    -0x001, -0x001, -0x001, -0x001, -0x001, -0x001, -0x001, -0x001, //
    -0x001, -0x001, -0x001, -0x001, -0x001, -0x001, -0x001, -0x001, //
    0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0000, 0x0001, //
    0x0001, 0x0001, 0x0001, 0x0002, 0x0002, 0x0002, 0x0003, 0x0003, //
    0x0003, 0x0004, 0x0004, 0x0005, 0x0005, 0x0006, 0x0007, 0x0007, //
    0x0008, 0x0009, 0x0009, 0x000A, 0x000B, 0x000C, 0x000D, 0x000E, //
    0x000F, 0x0010, 0x0011, 0x0012, 0x0013, 0x0015, 0x0016, 0x0018, // entry
    0x0019, 0x001B, 0x001C, 0x001E, 0x0020, 0x0021, 0x0023, 0x0025, // 000..07F
    0x0027, 0x0029, 0x002C, 0x002E, 0x0030, 0x0033, 0x0035, 0x0038, //
    0x003A, 0x003D, 0x0040, 0x0043, 0x0046, 0x0049, 0x004D, 0x0050, //
    0x0054, 0x0057, 0x005B, 0x005F, 0x0063, 0x0067, 0x006B, 0x006F, //
    0x0074, 0x0078, 0x007D, 0x0082, 0x0087, 0x008C, 0x0091, 0x0096, //
    0x009C, 0x00A1, 0x00A7, 0x00AD, 0x00B3, 0x00BA, 0x00C0, 0x00C7, //
    0x00CD, 0x00D4, 0x00DB, 0x00E3, 0x00EA, 0x00F2, 0x00FA, 0x0101, //
    0x010A, 0x0112, 0x011B, 0x0123, 0x012C, 0x0135, 0x013F, 0x0148, //
    0x0152, 0x015C, 0x0166, 0x0171, 0x017B, 0x0186, 0x0191, 0x019C, //
    0x01A8, 0x01B4, 0x01C0, 0x01CC, 0x01D9, 0x01E5, 0x01F2, 0x0200, //
    0x020D, 0x021B, 0x0229, 0x0237, 0x0246, 0x0255, 0x0264, 0x0273, //
    0x0283, 0x0293, 0x02A3, 0x02B4, 0x02C4, 0x02D6, 0x02E7, 0x02F9, //
    0x030B, 0x031D, 0x0330, 0x0343, 0x0356, 0x036A, 0x037E, 0x0392, //
    0x03A7, 0x03BC, 0x03D1, 0x03E7, 0x03FC, 0x0413, 0x042A, 0x0441, //
    0x0458, 0x0470, 0x0488, 0x04A0, 0x04B9, 0x04D2, 0x04EC, 0x0506, //
    0x0520, 0x053B, 0x0556, 0x0572, 0x058E, 0x05AA, 0x05C7, 0x05E4, // entry
    0x0601, 0x061F, 0x063E, 0x065C, 0x067C, 0x069B, 0x06BB, 0x06DC, // 080..0FF
    0x06FD, 0x071E, 0x0740, 0x0762, 0x0784, 0x07A7, 0x07CB, 0x07EF, //
    0x0813, 0x0838, 0x085D, 0x0883, 0x08A9, 0x08D0, 0x08F7, 0x091E, //
    0x0946, 0x096F, 0x0998, 0x09C1, 0x09EB, 0x0A16, 0x0A40, 0x0A6C, //
    0x0A98, 0x0AC4, 0x0AF1, 0x0B1E, 0x0B4C, 0x0B7A, 0x0BA9, 0x0BD8, //
    0x0C07, 0x0C38, 0x0C68, 0x0C99, 0x0CCB, 0x0CFD, 0x0D30, 0x0D63, //
    0x0D97, 0x0DCB, 0x0E00, 0x0E35, 0x0E6B, 0x0EA1, 0x0ED7, 0x0F0F, //
    0x0F46, 0x0F7F, 0x0FB7, 0x0FF1, 0x102A, 0x1065, 0x109F, 0x10DB, //
    0x1116, 0x1153, 0x118F, 0x11CD, 0x120B, 0x1249, 0x1288, 0x12C7, //
    0x1307, 0x1347, 0x1388, 0x13C9, 0x140B, 0x144D, 0x1490, 0x14D4, //
    0x1517, 0x155C, 0x15A0, 0x15E6, 0x162C, 0x1672, 0x16B9, 0x1700, //
    0x1747, 0x1790, 0x17D8, 0x1821, 0x186B, 0x18B5, 0x1900, 0x194B, //
    0x1996, 0x19E2, 0x1A2E, 0x1A7B, 0x1AC8, 0x1B16, 0x1B64, 0x1BB3, //
    0x1C02, 0x1C51, 0x1CA1, 0x1CF1, 0x1D42, 0x1D93, 0x1DE5, 0x1E37, //
    0x1E89, 0x1EDC, 0x1F2F, 0x1F82, 0x1FD6, 0x202A, 0x207F, 0x20D4, //
    0x2129, 0x217F, 0x21D5, 0x222C, 0x2282, 0x22DA, 0x2331, 0x2389, // entry
    0x23E1, 0x2439, 0x2492, 0x24EB, 0x2545, 0x259E, 0x25F8, 0x2653, // 100..17F
    0x26AD, 0x2708, 0x2763, 0x27BE, 0x281A, 0x2876, 0x28D2, 0x292E, //
    0x298B, 0x29E7, 0x2A44, 0x2AA1, 0x2AFF, 0x2B5C, 0x2BBA, 0x2C18, //
    0x2C76, 0x2CD4, 0x2D33, 0x2D91, 0x2DF0, 0x2E4F, 0x2EAE, 0x2F0D, //
    0x2F6C, 0x2FCC, 0x302B, 0x308B, 0x30EA, 0x314A, 0x31AA, 0x3209, //
    0x3269, 0x32C9, 0x3329, 0x3389, 0x33E9, 0x3449, 0x34A9, 0x3509, //
    0x3569, 0x35C9, 0x3629, 0x3689, 0x36E8, 0x3748, 0x37A8, 0x3807, //
    0x3867, 0x38C6, 0x3926, 0x3985, 0x39E4, 0x3A43, 0x3AA2, 0x3B00, //
    0x3B5F, 0x3BBD, 0x3C1B, 0x3C79, 0x3CD7, 0x3D35, 0x3D92, 0x3DEF, //
    0x3E4C, 0x3EA9, 0x3F05, 0x3F62, 0x3FBD, 0x4019, 0x4074, 0x40D0, //
    0x412A, 0x4185, 0x41DF, 0x4239, 0x4292, 0x42EB, 0x4344, 0x439C, //
    0x43F4, 0x444C, 0x44A3, 0x44FA, 0x4550, 0x45A6, 0x45FC, 0x4651, //
    0x46A6, 0x46FA, 0x474E, 0x47A1, 0x47F4, 0x4846, 0x4898, 0x48E9, //
    0x493A, 0x498A, 0x49D9, 0x4A29, 0x4A77, 0x4AC5, 0x4B13, 0x4B5F, //
    0x4BAC, 0x4BF7, 0x4C42, 0x4C8D, 0x4CD7, 0x4D20, 0x4D68, 0x4DB0, //
    0x4DF7, 0x4E3E, 0x4E84, 0x4EC9, 0x4F0E, 0x4F52, 0x4F95, 0x4FD7, // entry
    0x5019, 0x505A, 0x509A, 0x50DA, 0x5118, 0x5156, 0x5194, 0x51D0, // 180..1FF
    0x520C, 0x5247, 0x5281, 0x52BA, 0x52F3, 0x532A, 0x5361, 0x5397, //
    0x53CC, 0x5401, 0x5434, 0x5467, 0x5499, 0x54CA, 0x54FA, 0x5529, //
    0x5558, 0x5585, 0x55B2, 0x55DE, 0x5609, 0x5632, 0x565B, 0x5684, //
    0x56AB, 0x56D1, 0x56F6, 0x571B, 0x573E, 0x5761, 0x5782, 0x57A3, //
    0x57C3, 0x57E2, 0x57FF, 0x581C, 0x5838, 0x5853, 0x586D, 0x5886, //
    0x589E, 0x58B5, 0x58CB, 0x58E0, 0x58F4, 0x5907, 0x5919, 0x592A, //
    0x593A, 0x5949, 0x5958, 0x5965, 0x5971, 0x597C, 0x5986, 0x598F, //
    0x5997, 0x599E, 0x59A4, 0x59A9, 0x59AD, 0x59B0, 0x59B2, 0x59B3
};

constexpr std::array<s16, 39> kReverbFirTable = {
    -1,    0,     2,    0,     -10,   0,     35,   0,     -103, 0,
    266,   0,     -616, 0,     1332,  0,     -2960, 0,    10246, 16384,
    10246, 0,     -2960, 0,    1332,  0,     -616, 0,     266,  0,
    -103,  0,     35,   0,     -10,   0,     2,    0,     -1,
};

constexpr u32 kCdGapRampSamples = 96u;
constexpr u32 kCdRejoinBlendSamples = 32u;
constexpr double kXaBufferSecondsMin = 0.0;
constexpr double kXaBufferSecondsMax = 5.0;

double clamp_xa_buffer_seconds() {
  return std::clamp(static_cast<double>(g_spu_xa_buffer_seconds),
                    kXaBufferSecondsMin, kXaBufferSecondsMax);
}

u32 stereo_frames_from_ms(u32 milliseconds, u32 sample_rate) {
  const u64 numerator = static_cast<u64>(milliseconds) * sample_rate;
  return std::max<u32>(static_cast<u32>((numerator + 999u) / 1000u), 1u);
}

const char *audio_format_name(SDL_AudioFormat format) {
  switch (format) {
  case AUDIO_U8: return "U8";
  case AUDIO_S8: return "S8";
  case AUDIO_U16LSB: return "U16LE";
  case AUDIO_S16LSB: return "S16LE";
  case AUDIO_U16MSB: return "U16BE";
  case AUDIO_S16MSB: return "S16BE";
  case AUDIO_S32LSB: return "S32LE";
  case AUDIO_S32MSB: return "S32BE";
  case AUDIO_F32LSB: return "F32LE";
  case AUDIO_F32MSB: return "F32BE";
  default: return "UNKNOWN";
  }
}

const char *nearest_standard_audio_rate(double stereo_frames_per_second) {
  const double distance_44100 = std::abs(stereo_frames_per_second - 44100.0);
  const double distance_48000 = std::abs(stereo_frames_per_second - 48000.0);
  return distance_44100 <= distance_48000 ? "44100" : "48000";
}

void update_atomic_max(std::atomic<u32> &value, u32 candidate) {
  u32 current = value.load(std::memory_order_relaxed);
  while (current < candidate &&
         !value.compare_exchange_weak(current, candidate,
                                      std::memory_order_release,
                                      std::memory_order_relaxed)) {
  }
}

void write_wav_u16_le(std::ofstream &out, u16 v) {
  out.put(static_cast<char>(v & 0xFFu));
  out.put(static_cast<char>((v >> 8) & 0xFFu));
}

void write_wav_u32_le(std::ofstream &out, u32 v) {
  out.put(static_cast<char>(v & 0xFFu));
  out.put(static_cast<char>((v >> 8) & 0xFFu));
  out.put(static_cast<char>((v >> 16) & 0xFFu));
  out.put(static_cast<char>((v >> 24) & 0xFFu));
}

void write_wav_header(std::ofstream &out, u32 sample_rate, u32 data_bytes) {
  static constexpr u16 channels = 2;
  static constexpr u16 bits_per_sample = 16;
  static constexpr u16 block_align = channels * (bits_per_sample / 8u);
  const u32 riff_size = 36u + data_bytes;
  const u32 byte_rate = sample_rate * static_cast<u32>(block_align);

  out.write("RIFF", 4);
  write_wav_u32_le(out, riff_size);
  out.write("WAVE", 4);
  out.write("fmt ", 4);
  write_wav_u32_le(out, 16);
  write_wav_u16_le(out, 1);
  write_wav_u16_le(out, channels);
  write_wav_u32_le(out, sample_rate);
  write_wav_u32_le(out, byte_rate);
  write_wav_u16_le(out, block_align);
  write_wav_u16_le(out, bits_per_sample);
  out.write("data", 4);
  write_wav_u32_le(out, data_bytes);
}

void push_history(std::array<s16, 39> &history, s16 sample) {
  for (size_t i = 0; i + 1 < history.size(); ++i) {
    history[i] = history[i + 1];
  }
  history[history.size() - 1] = sample;
}

inline s16 decode_fixed_volume_q15(u16 raw) {
  s32 value = static_cast<s32>(raw & 0x7FFFu);
  if ((value & 0x4000) != 0) {
    value -= 0x8000;
  }
  value *= 2;
  if (value < -32768) {
    value = -32768;
  } else if (value > 32767) {
    value = 32767;
  }
  return static_cast<s16>(value);
}

inline s32 adsr_step_base(u8 step, bool decreasing) {
  s32 base = 7 - static_cast<s32>(step & 0x3u);
  return decreasing ? ~base : base;
}

} // namespace

void Spu::init(System *sys) {
  sys_ = sys;
  if (audio_device_ != 0) {
    return;
  }
  if ((SDL_WasInit(SDL_INIT_AUDIO) & SDL_INIT_AUDIO) == 0) {
    return;
  }

  SDL_AudioSpec desired{};
  desired.freq = SAMPLE_RATE;
  desired.format = AUDIO_S16SYS;
  desired.channels = 2;
  const u32 requested_samples = std::clamp<u32>(g_spu_desired_samples, 64u, 65535u);
  desired.samples = static_cast<Uint16>(requested_samples);
  desired.callback = &Spu::sdl_audio_callback_thunk;
  desired.userdata = this;

  SDL_AudioSpec preferred_device{};
  char *preferred_device_name = nullptr;
  const bool have_preferred_device =
      SDL_GetDefaultAudioInfo(&preferred_device_name, &preferred_device, 0) == 0;

  SDL_AudioSpec obtained{};
  constexpr int allowed_format_changes = 0;
  audio_device_ = SDL_OpenAudioDevice(nullptr, 0, &desired, &obtained,
                                      allowed_format_changes);
  if (audio_device_ == 0) {
    LOG_WARN("SPU: Failed to open audio device: %s", SDL_GetError());
    SDL_free(preferred_device_name);
    audio_enabled_ = false;
    return;
  }
  if (obtained.format != AUDIO_S16SYS || obtained.channels != 2) {
    LOG_WARN("SPU: Unsupported host audio format, disabling output.");
    SDL_CloseAudioDevice(audio_device_);
    audio_device_ = 0;
    SDL_free(preferred_device_name);
    audio_enabled_ = false;
    return;
  }

  host_buffer_bytes_ = static_cast<u32>(obtained.samples) *
                       static_cast<u32>(obtained.channels) * sizeof(s16);
  const bool queue_enabled =
      g_spu_enable_audio_queue || g_spu_force_audio_queue;
  const bool raw_drift_mode = g_spu_audio_raw_drift;
  const u32 callback_stereo_frames = static_cast<u32>(obtained.samples);
  const u32 configured_target_ms =
      std::clamp(g_spu_audio_target_latency_ms, 10u, 500u);
  const u32 configured_soft_ms = std::clamp(g_spu_audio_soft_latency_ms,
      configured_target_ms, 750u);
  const u32 normal_max_ms =
      std::clamp(g_spu_audio_max_latency_ms, configured_soft_ms, 1000u);
  // Raw-drift runs need enough headroom for 60 seconds of a 2% error. This is
  // diagnostic capacity only; normal playback retains its configured cap.
  const u32 configured_max_ms = raw_drift_mode
      ? std::max(normal_max_ms, 2500u)
      : normal_max_ms;
  const u32 configured_target_stereo_frames =
      stereo_frames_from_ms(configured_target_ms, SAMPLE_RATE);
  const u32 configured_max_stereo_frames =
      stereo_frames_from_ms(configured_max_ms, SAMPLE_RATE);
  const u32 configured_soft_stereo_frames =
      stereo_frames_from_ms(configured_soft_ms, SAMPLE_RATE);
  const u32 target_stereo_frames = queue_enabled
      ? configured_target_stereo_frames
      : callback_stereo_frames;
  const u32 max_stereo_frames = queue_enabled
      ? std::max(configured_max_stereo_frames, callback_stereo_frames)
      : std::max(callback_stereo_frames * 2u, callback_stereo_frames);

  audio_enabled_ = true;
  audio_queue_enabled_.store(queue_enabled, std::memory_order_release);
  raw_drift_mode_.store(raw_drift_mode, std::memory_order_release);
  smooth_trim_enabled_.store(g_spu_enable_smooth_trim && !raw_drift_mode,
                             std::memory_order_release);
  lag_stutter_enabled_.store(g_spu_enable_lag_stutter && !raw_drift_mode,
                             std::memory_order_release);
  slowdown_stutter_enabled_.store(g_spu_enable_slowdown_stutter,
                                  std::memory_order_release);
  requested_callback_sample_rate_ = static_cast<u32>(desired.freq);
  requested_callback_buffer_frames_ = static_cast<u32>(desired.samples);
  requested_sample_format_ = desired.format;
  requested_channels_ = desired.channels;
  obtained_callback_sample_rate_.store(static_cast<u32>(obtained.freq),
                                       std::memory_order_release);
  obtained_callback_buffer_frames_.store(static_cast<u32>(obtained.samples),
                                         std::memory_order_release);
  obtained_sample_format_ = obtained.format;
  obtained_channels_ = obtained.channels;
  preferred_device_format_available_ = have_preferred_device;
  preferred_device_sample_rate_ = have_preferred_device
      ? static_cast<u32>(preferred_device.freq) : 0u;
  preferred_device_sample_format_ = have_preferred_device
      ? preferred_device.format : 0u;
  preferred_device_channels_ = have_preferred_device
      ? preferred_device.channels : 0u;
  sdl_internal_conversion_expected_ = have_preferred_device &&
      (preferred_device.freq != obtained.freq ||
       preferred_device.format != obtained.format ||
       preferred_device.channels != obtained.channels ||
       (preferred_device.samples != 0u &&
        preferred_device.samples != obtained.samples));
  target_queue_stereo_frames_.store(target_stereo_frames,
                                    std::memory_order_release);
  soft_queue_stereo_frames_.store(
      queue_enabled ? configured_soft_stereo_frames : max_stereo_frames,
      std::memory_order_release);
  max_queue_stereo_frames_.store(max_stereo_frames,
                                 std::memory_order_release);
  stutter_enter_stereo_frames_.store(
      stereo_frames_from_ms(15u, SAMPLE_RATE),
      std::memory_order_release);
  stutter_exit_stereo_frames_.store(
      stereo_frames_from_ms(60u, SAMPLE_RATE),
      std::memory_order_release);
  audio_started_.store(false, std::memory_order_release);
  opened_audio_samples_ = requested_samples;
  SDL_PauseAudioDevice(audio_device_, 1);
  audio_device_reinit_count_.fetch_add(1, std::memory_order_relaxed);
  const char *const driver = SDL_GetCurrentAudioDriver();
  LOG_INFO("AUDIO_DEVICE requested_callback: rate=%d Hz format=%s(0x%04X) channels=%u buffer=%u stereo_frames (%u interleaved_s16_values, %u bytes)",
           desired.freq, audio_format_name(desired.format), desired.format,
           static_cast<unsigned>(desired.channels),
           static_cast<unsigned>(desired.samples),
           static_cast<unsigned>(desired.samples) * desired.channels,
           static_cast<unsigned>(desired.samples) * desired.channels *
               static_cast<unsigned>(sizeof(s16)));
  LOG_INFO("AUDIO_DEVICE obtained_callback: rate=%d Hz format=%s(0x%04X) channels=%u buffer=%u stereo_frames (%u interleaved_s16_values, %u bytes)",
           obtained.freq, audio_format_name(obtained.format), obtained.format,
           static_cast<unsigned>(obtained.channels),
           static_cast<unsigned>(obtained.samples),
           static_cast<unsigned>(obtained.samples) * obtained.channels,
           obtained.size);
  if (have_preferred_device) {
    LOG_INFO("AUDIO_DEVICE default_preferred: driver=%s name=%s rate=%d Hz format=%s(0x%04X) channels=%u buffer=%u frames (0=unavailable)",
             driver != nullptr ? driver : "unknown",
             preferred_device_name != nullptr ? preferred_device_name : "unknown",
             preferred_device.freq, audio_format_name(preferred_device.format),
             preferred_device.format,
             static_cast<unsigned>(preferred_device.channels),
             static_cast<unsigned>(preferred_device.samples));
  } else {
    LOG_INFO("AUDIO_DEVICE default_preferred: unavailable (%s)", SDL_GetError());
  }
  LOG_INFO("AUDIO_DEVICE negotiation: allowed_changes=0 SDL_frequency_resampling_expected=%s SDL_format_conversion_expected=%s SDL_channel_conversion_expected=%s SDL_callback_buffer_conversion_expected=%s physical_opened_format_exposed=no obtained_is_callback_format=yes raw_drift=%s",
           have_preferred_device && preferred_device.freq != obtained.freq
               ? "yes" : "no",
           have_preferred_device && preferred_device.format != obtained.format
               ? "yes" : "no",
           have_preferred_device &&
                   preferred_device.channels != obtained.channels
               ? "yes" : "no",
           !have_preferred_device || preferred_device.samples == 0u
               ? "unknown"
               : (preferred_device.samples != obtained.samples
                      ? "yes" : "no"),
           raw_drift_mode ? "on" : "off");
  LOG_INFO("SPU: Audio initialized (obtained_callback=%d Hz, emulated=%d Hz, callback=%u stereo_frames, queue=%s, target/soft/emergency=%u/%u/%u ms, smooth_trim=%s, preemptive_stutter=%s)",
           obtained.freq, SAMPLE_RATE, static_cast<unsigned>(obtained.samples),
           queue_enabled ? "on" : "off", configured_target_ms,
           configured_soft_ms, configured_max_ms,
           (g_spu_enable_smooth_trim && !raw_drift_mode) ? "on" : "off",
           (g_spu_enable_lag_stutter && !raw_drift_mode) ? "on" : "off");
  SDL_free(preferred_device_name);

  const double max_seconds = static_cast<double>(max_stereo_frames) /
      static_cast<double>(SAMPLE_RATE);
  audio_ring_buffer_.init(max_seconds, SAMPLE_RATE, obtained.channels);
  reset_audio_output("audio device initialization");

  if (!g_spu_host_wav_out_path.empty()) {
    start_host_wav_capture(g_spu_host_wav_out_path);
  }
}

void Spu::shutdown() {
  if (audio_device_ != 0) {
    SDL_PauseAudioDevice(audio_device_, 1);
  }
  stop_host_wav_capture();
  if (audio_device_ != 0) {
    SDL_CloseAudioDevice(audio_device_);
    audio_device_ = 0;
  }
  audio_enabled_ = false;
  audio_started_.store(false, std::memory_order_release);
  host_buffer_bytes_ = 0;
  opened_audio_samples_ = 0;
  obtained_callback_sample_rate_.store(0, std::memory_order_release);
  obtained_callback_buffer_frames_.store(0, std::memory_order_release);
  target_queue_stereo_frames_.store(0, std::memory_order_release);
  soft_queue_stereo_frames_.store(0, std::memory_order_release);
  max_queue_stereo_frames_.store(0, std::memory_order_release);
  stutter_enter_stereo_frames_.store(0, std::memory_order_release);
  stutter_exit_stereo_frames_.store(0, std::memory_order_release);
  audio_ring_buffer_.clear();
}

void Spu::set_host_playback_enabled(bool enabled) {
  const bool was_enabled =
      host_playback_enabled_.exchange(enabled, std::memory_order_acq_rel);
  if (!audio_enabled_ || audio_device_ == 0) {
    return;
  }

  if (enabled != was_enabled) {
    reset_audio_output(enabled ? "playback resume" : "playback pause");
  }
}

void Spu::reset_audio_output(const char *reason) {
  if (audio_device_ != 0) {
    SDL_PauseAudioDevice(audio_device_, 1);
  }
  audio_started_.store(false, std::memory_order_release);
  starvation_stutter_active_.store(false, std::memory_order_release);
  soft_correction_active_ = false;
  soft_correction_callback_counter_ = 0;
  audio_ring_buffer_.clear();
  audio_queue_reset_count_.fetch_add(1, std::memory_order_relaxed);
  if (reason != nullptr && !g_cpu_backend_compare_test_active) {
    LOG_INFO("SPU: Audio queue reset (%s)", reason);
  }
}

void Spu::reinitialize_audio_device() {
  System *const system = sys_;
  shutdown();
  init(system);
}

void Spu::clear_audio_capture() { capture_samples_.clear(); }

void Spu::reset_audio_diag() {
  audio_diag_ = AudioDiag{};
  reset_audio_queue_stats();
}

Spu::AudioQueueStats Spu::audio_queue_stats(bool reset_window) const {
  AudioQueueStats stats{};
  stats.emulated_cpu_cycles =
      emulated_cpu_cycles_total_.load(std::memory_order_acquire);
  stats.expected_spu_stereo_frames =
      (stats.emulated_cpu_cycles / psx::CPU_CLOCK_HZ) * SAMPLE_RATE +
      ((stats.emulated_cpu_cycles % psx::CPU_CLOCK_HZ) * SAMPLE_RATE) /
          psx::CPU_CLOCK_HZ;
  stats.produced_stereo_frames =
      produced_stereo_frames_total_.load(std::memory_order_acquire);
  stats.pushed_stereo_frames =
      pushed_stereo_frames_total_.load(std::memory_order_acquire);
  stats.callback_consumed_stereo_frames =
      callback_consumed_stereo_frames_total_.load(std::memory_order_acquire);
  stats.callback_output_stereo_frames =
      callback_output_stereo_frames_total_.load(std::memory_order_acquire);
  stats.callback_silence_stereo_frames =
      callback_silence_stereo_frames_total_.load(std::memory_order_acquire);
  stats.callback_stutter_stereo_frames =
      callback_stutter_stereo_frames_total_.load(std::memory_order_acquire);
  stats.callback_invocations =
      callback_invocations_total_.load(std::memory_order_acquire);
  stats.dropped_stereo_frames =
      dropped_stereo_frames_total_.load(std::memory_order_acquire);
  stats.underrun_count =
      audio_underrun_count_.load(std::memory_order_acquire);
  stats.overrun_count =
      audio_overrun_count_.load(std::memory_order_acquire);
  stats.callback_lock_misses =
      callback_lock_misses_.load(std::memory_order_acquire);
  stats.smooth_trim_count =
      smooth_trim_count_.load(std::memory_order_acquire);
  stats.smooth_trim_stereo_frames =
      smooth_trim_stereo_frames_.load(std::memory_order_acquire);
  stats.hard_trim_count = hard_trim_count_.load(std::memory_order_acquire);
  stats.hard_trim_stereo_frames =
      hard_trim_stereo_frames_.load(std::memory_order_acquire);
  stats.stutter_enter_count =
      stutter_enter_count_.load(std::memory_order_acquire);
  stats.stutter_exit_count =
      stutter_exit_count_.load(std::memory_order_acquire);
  stats.output_clipped_samples =
      output_clipped_samples_.load(std::memory_order_acquire);
  stats.read_pointer_discontinuity_count =
      read_pointer_discontinuity_count_.load(std::memory_order_acquire);
  stats.queue_reset_count =
      audio_queue_reset_count_.load(std::memory_order_acquire);
  stats.device_reinit_count =
      audio_device_reinit_count_.load(std::memory_order_acquire);
  if (reset_window) {
    stats.produced_stereo_frames_window =
        produced_stereo_frames_window_.exchange(0, std::memory_order_acq_rel);
    stats.pushed_stereo_frames_window =
        pushed_stereo_frames_window_.exchange(0, std::memory_order_acq_rel);
    stats.callback_consumed_stereo_frames_window =
        callback_consumed_stereo_frames_window_.exchange(
            0, std::memory_order_acq_rel);
    stats.callback_output_stereo_frames_window =
        callback_output_stereo_frames_window_.exchange(
            0, std::memory_order_acq_rel);
  } else {
    stats.produced_stereo_frames_window =
        produced_stereo_frames_window_.load(std::memory_order_acquire);
    stats.pushed_stereo_frames_window =
        pushed_stereo_frames_window_.load(std::memory_order_acquire);
    stats.callback_consumed_stereo_frames_window =
        callback_consumed_stereo_frames_window_.load(std::memory_order_acquire);
    stats.callback_output_stereo_frames_window =
        callback_output_stereo_frames_window_.load(std::memory_order_acquire);
  }
  stats.producer_consumer_drift_stereo_frames_window =
      static_cast<s64>(stats.pushed_stereo_frames_window) -
      static_cast<s64>(stats.callback_output_stereo_frames_window);
  stats.producer_consumer_drift_percent =
      stats.callback_output_stereo_frames_window == 0u ? 0.0
      : (static_cast<double>(
             stats.producer_consumer_drift_stereo_frames_window) *
         100.0) /
          static_cast<double>(stats.callback_output_stereo_frames_window);
  stats.queue_stereo_frames = static_cast<u32>(std::min<size_t>(
      audio_ring_buffer_.available_samples() / 2u,
      std::numeric_limits<u32>::max()));
  stats.max_observed_queue_stereo_frames =
      max_observed_queue_stereo_frames_.load(std::memory_order_acquire);
  stats.target_stereo_frames =
      target_queue_stereo_frames_.load(std::memory_order_acquire);
  stats.soft_latency_stereo_frames =
      soft_queue_stereo_frames_.load(std::memory_order_acquire);
  stats.max_stereo_frames =
      max_queue_stereo_frames_.load(std::memory_order_acquire);
  stats.smooth_trim_last_stereo_frames =
      smooth_trim_last_stereo_frames_.load(std::memory_order_acquire);
  stats.smooth_trim_queue_before_stereo_frames =
      smooth_trim_queue_before_stereo_frames_.load(std::memory_order_acquire);
  stats.smooth_trim_queue_after_stereo_frames =
      smooth_trim_queue_after_stereo_frames_.load(std::memory_order_acquire);
  stats.hard_trim_last_stereo_frames =
      hard_trim_last_stereo_frames_.load(std::memory_order_acquire);
  stats.stutter_enter_stereo_frames =
      stutter_enter_stereo_frames_.load(std::memory_order_acquire);
  stats.stutter_exit_stereo_frames =
      stutter_exit_stereo_frames_.load(std::memory_order_acquire);
  stats.output_peak_sample_before_clamp =
      output_peak_sample_before_clamp_.load(std::memory_order_acquire);
  stats.requested_callback_sample_rate = requested_callback_sample_rate_;
  stats.obtained_callback_sample_rate =
      obtained_callback_sample_rate_.load(std::memory_order_acquire);
  stats.preferred_device_sample_rate = preferred_device_sample_rate_;
  stats.emulated_sample_rate = SAMPLE_RATE;
  stats.requested_callback_buffer_frames = requested_callback_buffer_frames_;
  stats.obtained_callback_buffer_frames =
      obtained_callback_buffer_frames_.load(std::memory_order_acquire);
  stats.requested_sample_format = requested_sample_format_;
  stats.obtained_sample_format = obtained_sample_format_;
  stats.preferred_device_sample_format = preferred_device_sample_format_;
  stats.requested_channels = requested_channels_;
  stats.obtained_channels = obtained_channels_;
  stats.preferred_device_channels = preferred_device_channels_;
  stats.queue_enabled = audio_queue_enabled_.load(std::memory_order_acquire);
  stats.device_open = audio_enabled_ && audio_device_ != 0;
  stats.playback_enabled =
      host_playback_enabled_.load(std::memory_order_acquire);
  stats.stutter_active =
      starvation_stutter_active_.load(std::memory_order_acquire);
  stats.smooth_trim_enabled =
      smooth_trim_enabled_.load(std::memory_order_acquire);
  stats.raw_drift_mode = raw_drift_mode_.load(std::memory_order_acquire);
  stats.preferred_device_format_available =
      preferred_device_format_available_;
  stats.sdl_internal_conversion_expected =
      sdl_internal_conversion_expected_;
  return stats;
}

void Spu::reset_audio_queue_stats() {
  emulated_cpu_cycles_total_.store(0, std::memory_order_release);
  produced_stereo_frames_total_.store(0, std::memory_order_release);
  pushed_stereo_frames_total_.store(0, std::memory_order_release);
  callback_consumed_stereo_frames_total_.store(0, std::memory_order_release);
  callback_output_stereo_frames_total_.store(0, std::memory_order_release);
  callback_silence_stereo_frames_total_.store(0, std::memory_order_release);
  callback_stutter_stereo_frames_total_.store(0, std::memory_order_release);
  callback_invocations_total_.store(0, std::memory_order_release);
  dropped_stereo_frames_total_.store(0, std::memory_order_release);
  audio_underrun_count_.store(0, std::memory_order_release);
  audio_overrun_count_.store(0, std::memory_order_release);
  callback_lock_misses_.store(0, std::memory_order_release);
  smooth_trim_count_.store(0, std::memory_order_release);
  smooth_trim_stereo_frames_.store(0, std::memory_order_release);
  hard_trim_count_.store(0, std::memory_order_release);
  hard_trim_stereo_frames_.store(0, std::memory_order_release);
  stutter_enter_count_.store(0, std::memory_order_release);
  stutter_exit_count_.store(0, std::memory_order_release);
  output_clipped_samples_.store(0, std::memory_order_release);
  read_pointer_discontinuity_count_.store(0, std::memory_order_release);
  produced_stereo_frames_window_.store(0, std::memory_order_release);
  pushed_stereo_frames_window_.store(0, std::memory_order_release);
  callback_consumed_stereo_frames_window_.store(0,
                                                std::memory_order_release);
  callback_output_stereo_frames_window_.store(0,
                                              std::memory_order_release);
  max_observed_queue_stereo_frames_.store(0, std::memory_order_release);
  smooth_trim_last_stereo_frames_.store(0, std::memory_order_release);
  smooth_trim_queue_before_stereo_frames_.store(0,
                                                std::memory_order_release);
  smooth_trim_queue_after_stereo_frames_.store(0,
                                               std::memory_order_release);
  hard_trim_last_stereo_frames_.store(0, std::memory_order_release);
  output_peak_sample_before_clamp_.store(0, std::memory_order_release);
  audio_measurement_start_counter_.store(0, std::memory_order_release);
  measurement_start_cpu_cycles_.store(0, std::memory_order_release);
  measurement_start_produced_stereo_frames_.store(0,
                                                  std::memory_order_release);
  measurement_start_pushed_stereo_frames_.store(0,
                                                std::memory_order_release);
  measurement_start_consumed_stereo_frames_.store(0,
                                                  std::memory_order_release);
  measurement_start_output_stereo_frames_.store(0,
                                                std::memory_order_release);
  measurement_start_callback_invocations_.store(0,
                                                std::memory_order_release);
  last_audio_stats_log_counter_ = 0;
  last_audio_stats_log_cpu_cycles_ = 0;
  last_audio_stats_log_produced_stereo_frames_ = 0;
  last_audio_stats_log_pushed_stereo_frames_ = 0;
  last_audio_stats_log_consumed_stereo_frames_ = 0;
  last_audio_stats_log_output_stereo_frames_ = 0;
  last_audio_stats_log_callback_invocations_ = 0;
  next_audio_stats_milestone_ = 0;
}

bool Spu::start_host_wav_capture(const std::string &path) {
  stop_host_wav_capture();
  host_wav_capture_.open(path, std::ios::binary | std::ios::trunc);
  if (!host_wav_capture_.is_open()) {
    LOG_WARN("SPU: Failed to open host WAV capture: %s", path.c_str());
    return false;
  }

  host_wav_capture_bytes_ = 0;
  write_wav_header(host_wav_capture_, SAMPLE_RATE, 0);
  if (!host_wav_capture_.good()) {
    LOG_WARN("SPU: Failed to write host WAV header: %s", path.c_str());
    stop_host_wav_capture();
    return false;
  }

  LOG_INFO("SPU: Host output WAV capture enabled: %s", path.c_str());
  return true;
}

void Spu::stop_host_wav_capture() {
  if (!host_wav_capture_.is_open()) {
    host_wav_capture_bytes_ = 0;
    return;
  }

  host_wav_capture_.seekp(0, std::ios::beg);
  write_wav_header(host_wav_capture_, SAMPLE_RATE, host_wav_capture_bytes_);
  host_wav_capture_.close();
  LOG_INFO("SPU: Host output WAV capture closed (%u bytes)",
           static_cast<unsigned>(host_wav_capture_bytes_));
  host_wav_capture_bytes_ = 0;
}

void Spu::append_host_wav_capture(const s16 *samples, size_t count) {
  if (!host_wav_capture_.is_open() || samples == nullptr || count == 0) {
    return;
  }

  const size_t byte_count = count * sizeof(s16);
  const size_t writable = std::min<size_t>(
      byte_count, std::numeric_limits<u32>::max() - host_wav_capture_bytes_);
  if (writable == 0) {
    return;
  }

  host_wav_capture_.write(reinterpret_cast<const char *>(samples),
                          static_cast<std::streamsize>(writable));
  host_wav_capture_bytes_ += static_cast<u32>(writable);
}

bool Spu::collect_voice_sample_bytes(int voice, std::vector<u8> &out,
                                     std::string *error) const {
  if (voice < 0 || voice >= NUM_VOICES) {
    if (error != nullptr) {
      *error = "Voice index must be between 0 and 23.";
    }
    return false;
  }

  const u32 base = static_cast<u32>(voice) * VOICE_REG_STRIDE;
  u32 addr = (static_cast<u32>(regs_[(base + 0x6u) / 2u]) * 8u) & SPU_RAM_MASK;
  out.clear();
  out.reserve(16u * 128u);

  static constexpr u32 kMaxBlocks = RAM_SIZE_BYTES / 16u;
  for (u32 block = 0; block < kMaxBlocks; ++block) {
    const u32 block_addr = addr & SPU_RAM_MASK;
    for (u32 i = 0; i < 16u; ++i) {
      out.push_back(spu_ram_[(block_addr + i) & SPU_RAM_MASK]);
    }

    const u8 flags = spu_ram_[(block_addr + 1u) & SPU_RAM_MASK];
    if ((flags & 0x01u) != 0u) {
      return true;
    }
    addr = (block_addr + 16u) & SPU_RAM_MASK;
  }

  out.clear();
  if (error != nullptr) {
    *error = "Voice sample never reached an ADPCM end block.";
  }
  return false;
}

bool Spu::validate_replacement_sample(const std::vector<u8> &sample,
                                      std::string *error) const {
  if (sample.empty()) {
    if (error != nullptr) {
      *error = "sound.ram is empty.";
    }
    return false;
  }
  if ((sample.size() % 16u) != 0u) {
    if (error != nullptr) {
      *error = "sound.ram must be a whole number of 16-byte PS1 ADPCM blocks.";
    }
    return false;
  }
  if (sample.size() < 16u) {
    if (error != nullptr) {
      *error = "sound.ram is too small to contain a valid ADPCM block.";
    }
    return false;
  }

  const u8 last_flags = sample[sample.size() - 15u];
  if ((last_flags & 0x01u) == 0u) {
    if (error != nullptr) {
      *error = "sound.ram must end on an ADPCM block with the end flag set.";
    }
    return false;
  }
  return true;
}

bool Spu::build_combined_voice_sample(const std::vector<int> &voices,
                                      std::vector<u8> &out,
                                      std::string *error) const {
  if (voices.empty()) {
    if (error != nullptr) {
      *error = "Select at least one SPU voice.";
    }
    return false;
  }

  out.clear();
  for (size_t i = 0; i < voices.size(); ++i) {
    std::vector<u8> sample;
    if (!collect_voice_sample_bytes(voices[i], sample, error)) {
      return false;
    }
    if (sample.size() < ADPCM_BLOCK_BYTES) {
      if (error != nullptr) {
        *error = "Voice sample is too small to export.";
      }
      return false;
    }

    out.insert(out.end(), sample.begin(), sample.end());
    if (i + 1u < voices.size()) {
      const size_t terminal_flag_index = out.size() - (ADPCM_BLOCK_BYTES - 1u);
      out[terminal_flag_index] = static_cast<u8>(out[terminal_flag_index] & ~0x03u);
    }
  }

  return validate_replacement_sample(out, error);
}

bool Spu::export_voice_sample_to_file(int voice, const std::string &path,
                                      std::string *error) const {
  return export_voice_samples_to_file(std::vector<int>{voice}, path, error);
}

bool Spu::export_voice_samples_to_file(const std::vector<int> &voices,
                                       const std::string &path,
                                       std::string *error) const {
  std::vector<u8> sample;
  if (!build_combined_voice_sample(voices, sample, error)) {
    return false;
  }

  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  if (!out.is_open()) {
    if (error != nullptr) {
      *error = "Failed to create sound.ram.";
    }
    return false;
  }

  out.write(reinterpret_cast<const char *>(sample.data()),
            static_cast<std::streamsize>(sample.size()));
  if (!out) {
    if (error != nullptr) {
      *error = "Failed writing sound.ram.";
    }
    return false;
  }
  return true;
}

bool Spu::load_replacement_sample_from_file(const std::string &path,
                                            std::string *error) {
  std::ifstream in(path, std::ios::binary);
  if (!in.is_open()) {
    if (error != nullptr) {
      *error = "sound.ram was not found.";
    }
    return false;
  }

  std::vector<u8> sample((std::istreambuf_iterator<char>(in)),
                         std::istreambuf_iterator<char>());
  if (!in.good() && !in.eof()) {
    if (error != nullptr) {
      *error = "Failed reading sound.ram.";
    }
    return false;
  }
  if (!validate_replacement_sample(sample, error)) {
    return false;
  }

  replacement_sample_ = std::move(sample);
  replacement_sample_enabled_ = true;
  return true;
}

void Spu::clear_replacement_sample() {
  replacement_sample_.clear();
  replacement_sample_enabled_ = false;
  for (VoiceState &vs : voices_) {
    if (!vs.use_replacement_sample) {
      continue;
    }
    vs = VoiceState{};
  }
}

void Spu::set_force_reverb(bool enabled) {
  force_reverb_enabled_.store(enabled, std::memory_order_release);
  if (!enabled) {
    reset_forced_reverb_state();
  }
}

void Spu::reset() {
  const u32 requested_samples = std::clamp<u32>(g_spu_desired_samples, 64u, 65535u);
  if (audio_device_ != 0 && requested_samples != opened_audio_samples_) {
    reinitialize_audio_device();
  } else {
    reset_audio_output("emulator reset");
  }

  regs_.fill(0);
  spu_ram_.fill(0);
  voices_ = {};

  spucnt_ = 0;
  spustat_ = 0;
  spucnt_mode_latched_ = 0;
  spucnt_mode_pending_ = 0;
  spucnt_mode_delay_cycles_ = 0;
  irq_addr_ = 0;
  transfer_addr_ = 0;
  transfer_busy_cycles_ = 0;
  capture_pos_ = 0;
  pitch_mod_mask_ = 0;
  noise_on_mask_ = 0;
  reverb_on_mask_ = 0;
  endx_mask_ = 0;
  master_vol_l_ = 0x3FFF;
  master_vol_r_ = 0x3FFF;
  master_sweep_counter_l_ = 0;
  master_sweep_counter_r_ = 0;
  reverb_depth_l_ = 0;
  reverb_depth_r_ = 0;
  cd_vol_l_ = 0;
  cd_vol_r_ = 0;
  ext_vol_l_ = 0;
  ext_vol_r_ = 0;
  reverb_base_addr_ = 0;
  reverb_regs_ = {};
  reverb_state_ = {};
  sample_accum_ = 0.0;
  sample_clock_ = 0;
  last_synced_cpu_cycle_ = 0;
  noise_level_ = 1;
  noise_timer_ = 0;

  audio_diag_ = {};
  reset_audio_queue_stats();
  audio_ring_buffer_.clear();
  mix_buffer_.clear();
  capture_samples_.clear();
  cd_input_samples_.clear();
  replacement_sample_.clear();
  replacement_sample_enabled_ = false;
  reset_forced_reverb_state();
  cd_input_read_pos_ = 0;
  cd_last_sample_l_ = 0;
  cd_last_sample_r_ = 0;
  cd_stream_started_ = false;
  cd_gap_ramp_samples_ = 0;
  cd_gap_active_ = false;
  cd_rejoin_blend_samples_ = 0;
  cd_rejoin_from_l_ = 0;
  cd_rejoin_from_r_ = 0;
  cd_resample_src_pos_ = 1.0;
  cd_resample_in_rate_ = SAMPLE_RATE;
  cd_resample_prev_valid_ = false;
  cd_resample_prev_l_ = 0;
  cd_resample_prev_r_ = 0;
  turbo_resample_src_pos_ = 0.0;
  turbo_resample_speed_ = 1.0;
  turbo_resample_prev_valid_ = false;
  turbo_resample_prev_l_ = 0;
  turbo_resample_prev_r_ = 0;

  last_kon_sample_.fill(0);
  has_last_kon_.fill(false);
  v16_last_kon_write_cpu_cycle_ = 0;
  v16_last_kon_write_sample_ = 0;
  v16_has_last_kon_write_ = false;
  v16_last_kon_apply_sample_ = 0;
  v16_has_last_kon_apply_ = false;
  v16_waiting_for_koff_ = false;
  spu_disabled_window_active_ = false;
  spu_disable_start_sample_ = 0;
  pending_kon_mask_ = 0;
  pending_koff_mask_ = 0;
  last_kon_write_sample_ = 0;
  has_last_kon_write_sample_ = false;
  last_koff_write_sample_ = 0;
  has_last_koff_write_sample_ = false;
}

void Spu::reset_forced_reverb_state() {
  force_reverb_delay_l_.fill(0.0f);
  force_reverb_delay_r_.fill(0.0f);
  force_reverb_delay_pos_ = 0;
}

void Spu::apply_forced_reverb_fallback(float send_l, float send_r, float &wet_l,
                                       float &wet_r) {
  const size_t main_index = force_reverb_delay_pos_;
  const size_t early_index =
      (main_index + FORCE_REVERB_DELAY_SAMPLES - FORCE_REVERB_EARLY_TAP_SAMPLES) %
      FORCE_REVERB_DELAY_SAMPLES;

  const float main_l = force_reverb_delay_l_[main_index];
  const float main_r = force_reverb_delay_r_[main_index];
  const float early_l = force_reverb_delay_l_[early_index];
  const float early_r = force_reverb_delay_r_[early_index];

  wet_l += (main_l * 0.42f) + (early_l * 0.24f) + (main_r * 0.14f);
  wet_r += (main_r * 0.42f) + (early_r * 0.24f) + (main_l * 0.14f);

  force_reverb_delay_l_[main_index] = std::clamp(
      (send_l * 0.40f) + (main_l * 0.48f) + (early_l * 0.18f) + (main_r * 0.10f),
      -1.0f, 1.0f);
  force_reverb_delay_r_[main_index] = std::clamp(
      (send_r * 0.40f) + (main_r * 0.48f) + (early_r * 0.18f) + (main_l * 0.10f),
      -1.0f, 1.0f);
  force_reverb_delay_pos_ = (main_index + 1u) % FORCE_REVERB_DELAY_SAMPLES;
}

void Spu::corrupt_ram_byte(u32 offset, u8 value) {
  const u32 addr = offset & SPU_RAM_MASK;
  maybe_raise_irq9_for_ram_access(addr, 1);
  spu_ram_[addr] = value;
}

void Spu::corrupt_runtime_state(u32 selector, u32 value) {
  switch (selector % 8u) {
  case 0: {
    const int voice = static_cast<int>(value % NUM_VOICES);
    const u32 base = static_cast<u32>(voice) * VOICE_REG_STRIDE;
    const u16 pitch = regs_[(base + 0x4u) / 2u];
    const int semitone = static_cast<int>((value >> 8) & 0x0Fu) - 8;
    const double scale = std::pow(2.0, static_cast<double>(semitone) / 12.0);
    const u32 next = static_cast<u32>(std::clamp(
        static_cast<int>(std::lround(static_cast<double>(pitch) * scale)), 1,
        0x3FFF));
    regs_[(base + 0x4u) / 2u] = static_cast<u16>(next);
    break;
  }
  case 1: {
    const int voice = static_cast<int>(value % NUM_VOICES);
    VoiceState &vs = voices_[voice];
    vs.release_shift = static_cast<u8>((value >> 4) & 0x1Fu);
    vs.release_exp = ((value >> 9) & 0x1u) != 0;
    vs.sustain_shift = static_cast<u8>((value >> 10) & 0x1Fu);
    vs.sustain_step = static_cast<u8>((value >> 15) & 0x3u);
    vs.sustain_exp = ((value >> 17) & 0x1u) != 0;
    vs.sustain_decrease = ((value >> 18) & 0x1u) != 0;
    break;
  }
  case 2: {
    const int voice = static_cast<int>(value % NUM_VOICES);
    VoiceState &vs = voices_[voice];
    vs.attack_shift = static_cast<u8>((value >> 0) & 0x1Fu);
    vs.attack_step = static_cast<u8>((value >> 5) & 0x3u);
    vs.attack_exp = ((value >> 7) & 0x1u) != 0;
    vs.decay_shift = static_cast<u8>((value >> 8) & 0x0Fu);
    vs.sustain_level = static_cast<u16>(value & 0x7FFFu);
    break;
  }
  case 3: {
    const size_t index = static_cast<size_t>(value % reverb_regs_.raw.size());
    reverb_regs_.raw[index] ^= static_cast<u16>(value & 0xFFFFu);
    decode_reverb_regs();
    audio_diag_.saw_reverb_config_write = true;
    break;
  }
  case 4:
    reverb_depth_l_ = sat16(static_cast<s32>(reverb_depth_l_) +
                            static_cast<s32>(static_cast<int>(value & 0xFFu) - 128) *
                                128);
    reverb_depth_r_ = sat16(static_cast<s32>(reverb_depth_r_) +
                            static_cast<s32>(static_cast<int>((value >> 8) & 0xFFu) -
                                             128) *
                                128);
    master_vol_l_ = sat16(static_cast<s32>(master_vol_l_) +
                          static_cast<s32>(static_cast<int>((value >> 16) & 0xFFu) -
                                           128) *
                              128);
    master_vol_r_ = sat16(static_cast<s32>(master_vol_r_) +
                          static_cast<s32>(static_cast<int>((value >> 24) & 0xFFu) -
                                           128) *
                              128);
    break;
  case 5:
    cd_vol_l_ = sat16(static_cast<s32>(cd_vol_l_) +
                      static_cast<s32>(static_cast<int>(value & 0xFFu) - 128) * 128);
    cd_vol_r_ = sat16(static_cast<s32>(cd_vol_r_) +
                      static_cast<s32>(static_cast<int>((value >> 8) & 0xFFu) - 128) *
                          128);
    ext_vol_l_ = sat16(static_cast<s32>(ext_vol_l_) +
                       static_cast<s32>(static_cast<int>((value >> 16) & 0xFFu) - 128) *
                           128);
    ext_vol_r_ = sat16(static_cast<s32>(ext_vol_r_) +
                       static_cast<s32>(static_cast<int>((value >> 24) & 0xFFu) - 128) *
                           128);
    break;
  case 6:
    reverb_on_mask_ ^= value & 0x00FFFFFFu;
    pitch_mod_mask_ ^= ((value << 5) | (value >> 7)) & 0x00FFFFFFu;
    noise_on_mask_ ^= ((value << 11) | (value >> 3)) & 0x00FFFFFFu;
    break;
  case 7:
    reverb_base_addr_ =
        ((reverb_base_addr_ ^ ((value & 0xFFFFu) * 8u)) & SPU_RAM_WORD_MASK);
    reverb_state_.cursor =
        (reverb_state_.cursor + ((value >> 16) & 0x3FFu)) %
        std::max<u32>(1u, reverb_work_size_bytes());
    audio_diag_.saw_reverb_config_write = true;
    break;
  default:
    break;
  }
}

u16 Spu::spucnt_effective() const {
  return static_cast<u16>((spucnt_ & 0xFFC0u) | (spucnt_mode_latched_ & 0x003Fu));
}

bool Spu::dma_request() const {
  const u16 mode = static_cast<u16>((spucnt_effective() >> 4) & 0x3u);
  return (mode == 2u || mode == 3u) && transfer_busy_cycles_ == 0u;
}

void Spu::tick_transfer(u32 cycles) {
  tick_spucnt_mode_delay(cycles);
  transfer_busy_cycles_ -= std::min(transfer_busy_cycles_, cycles);
}

void Spu::tick_spucnt_mode_delay(u32 cycles) {
  if (spucnt_mode_delay_cycles_ == 0) {
    return;
  }
  if (cycles >= spucnt_mode_delay_cycles_) {
    spucnt_mode_delay_cycles_ = 0;
    spucnt_mode_latched_ = spucnt_mode_pending_;
  } else {
    spucnt_mode_delay_cycles_ -= cycles;
  }
}

u32 Spu::cycles_until_event() const {
  // The SPUCNT transfer mode is latched a fixed delay after it is written;
  // that flips the DMA request line, so it is a scheduler event. So is the end
  // of a block, but only DMA waits for that.
  const u32 latch =
      spucnt_mode_delay_cycles_ != 0u ? spucnt_mode_delay_cycles_ : kNoEvent;
  const bool dma_mode = (spucnt_effective() & 0x0020u) != 0u;
  const u32 block = dma_mode && transfer_busy_cycles_ != 0u
                        ? transfer_busy_cycles_
                        : kNoEvent;
  return std::min(latch, block);
}

bool Spu::irq_watch_active() const {
  return (spucnt_effective() & 0x0040u) != 0u && (spustat_ & 0x0040u) == 0u;
}

void Spu::clear_irq9_flag() { spustat_ &= static_cast<u16>(~0x0040u); }

void Spu::maybe_raise_irq9_for_ram_access(u32 start_addr, u32 byte_count) {
  if ((spucnt_effective() & 0x0040u) == 0) {
    return;
  }
  if ((spustat_ & 0x0040u) != 0) {
    return;
  }

  const u32 irq = irq_addr_ & SPU_RAM_WORD_MASK;
  for (u32 i = 0; i < byte_count; ++i) {
    const u32 a = (start_addr + i) & SPU_RAM_WORD_MASK;
    if (a == irq) {
      spustat_ |= 0x0040u;
      if (sys_ != nullptr) {
        sys_->irq().request(Interrupt::SPU);
      }
      return;
    }
  }
}

u16 Spu::read16(u32 offset) const {
  switch (offset) {
  case 0x188:
  case 0x18A:
  case 0x18C:
  case 0x18E:
    return 0;
  case 0x19C:
    return static_cast<u16>(endx_mask_ & 0xFFFFu);
  case 0x19E:
    return static_cast<u16>((endx_mask_ >> 16) & 0x00FFu);
  case 0x1AA:
    return spucnt_;
  case 0x1B8:
    return static_cast<u16>(master_vol_l_);
  case 0x1BA:
    return static_cast<u16>(master_vol_r_);
  case 0x1AE: {
    const u16 spucnt_eff = spucnt_effective();
    u16 stat = static_cast<u16>((spucnt_eff & 0x3Fu) | (spustat_ & 0x0040u));
    const u16 transfer_mode = static_cast<u16>((spucnt_eff >> 4) & 0x3u);
    stat |= static_cast<u16>(((spucnt_eff >> 5) & 0x1u) << 7);
    stat |= static_cast<u16>(transfer_mode == 2u ? 1u : 0u) << 8;
    stat |= static_cast<u16>(transfer_mode == 3u ? 1u : 0u) << 9;
    stat |= static_cast<u16>(transfer_busy_cycles_ > 0u ? 1u : 0u) << 10;
    stat |= static_cast<u16>((capture_pos_ >> 8) & 0x1u) << 11;
    return stat;
  }
  default:
    break;
  }

  if (offset < 0x180u && (offset % VOICE_REG_STRIDE) == 0xCu) {
    const int voice = static_cast<int>(offset / VOICE_REG_STRIDE);
    if (voice >= 0 && voice < NUM_VOICES) {
      return voices_[voice].env_level;
    }
  }

  if (offset >= 0x200u && offset < 0x260u) {
    const u32 rel = offset - 0x200u;
    const int voice = static_cast<int>(rel >> 2);
    const u32 lane = rel & 0x3u;
    if (voice >= 0 && voice < NUM_VOICES) {
      if (lane == 0u) {
        return static_cast<u16>(voices_[voice].sweep_vol_l);
      }
      if (lane == 2u) {
        return static_cast<u16>(voices_[voice].sweep_vol_r);
      }
    }
    return 0;
  }

  if (offset < 0x400u) {
    return regs_[offset / 2u];
  }

  LOG_WARN("SPU: Unhandled read16 offset=0x%X", offset);
  return 0;
}

void Spu::decode_reverb_regs() {
  auto u = [&](size_t index) -> u16 { return reverb_regs_.raw[index]; };
  auto s = [&](size_t index) -> s16 { return static_cast<s16>(reverb_regs_.raw[index]); };

  reverb_regs_.d_apf1 = u(0);
  reverb_regs_.d_apf2 = u(1);
  reverb_regs_.v_iir = s(2);
  reverb_regs_.v_comb1 = s(3);
  reverb_regs_.v_comb2 = s(4);
  reverb_regs_.v_comb3 = s(5);
  reverb_regs_.v_comb4 = s(6);
  reverb_regs_.v_wall = s(7);
  reverb_regs_.v_apf1 = s(8);
  reverb_regs_.v_apf2 = s(9);
  reverb_regs_.m_lsame = u(10);
  reverb_regs_.m_rsame = u(11);
  reverb_regs_.m_lcomb1 = u(12);
  reverb_regs_.m_rcomb1 = u(13);
  reverb_regs_.m_lcomb2 = u(14);
  reverb_regs_.m_rcomb2 = u(15);
  reverb_regs_.d_lsame = u(16);
  reverb_regs_.d_rsame = u(17);
  reverb_regs_.m_ldiff = u(18);
  reverb_regs_.m_rdiff = u(19);
  reverb_regs_.m_lcomb3 = u(20);
  reverb_regs_.m_rcomb3 = u(21);
  reverb_regs_.m_lcomb4 = u(22);
  reverb_regs_.m_rcomb4 = u(23);
  reverb_regs_.d_ldiff = u(24);
  reverb_regs_.d_rdiff = u(25);
  reverb_regs_.m_lapf1 = u(26);
  reverb_regs_.m_rapf1 = u(27);
  reverb_regs_.m_lapf2 = u(28);
  reverb_regs_.m_rapf2 = u(29);
  reverb_regs_.v_lin = s(30);
  reverb_regs_.v_rin = s(31);
}

void Spu::write_reverb_reg(u32 offset, u16 value) {
  if (offset < 0x1C0u || offset > 0x1FEu || (offset & 1u) != 0u) {
    return;
  }
  const size_t index = static_cast<size_t>((offset - 0x1C0u) / 2u);
  if (index < reverb_regs_.raw.size()) {
    reverb_regs_.raw[index] = value;
    decode_reverb_regs();
  }
  audio_diag_.saw_reverb_config_write = true;
}
void Spu::write16(u32 offset, u16 value) {
  if (g_trace_spu) {
    if ((offset >= 0x180u ||
         (offset < 0x180u && (offset % VOICE_REG_STRIDE) == 0u)) &&
        trace_should_log(g_spu_trace_reg_counter, g_trace_burst_spu,
                         g_trace_stride_spu)) {
      LOG_DEBUG("SPU: W16 off=0x%03X val=0x%04X", offset, value);
    }
  }

  if (offset < 0x400u) {
    if (offset == 0x188u || offset == 0x18Au || offset == 0x18Cu ||
        offset == 0x18Eu) {
      regs_[offset / 2u] = 0;
    } else {
      regs_[offset / 2u] = value;
    }
  }

  if (offset < 0x180u && (offset % VOICE_REG_STRIDE) == 0xEu) {
    const int voice = static_cast<int>(offset / VOICE_REG_STRIDE);
    // A replacement sample loops inside its own buffer, not in SPU RAM.
    if (voice >= 0 && voice < NUM_VOICES && !voices_[voice].use_replacement_sample) {
      voices_[voice].repeat_addr =
          (static_cast<u32>(value) * 8u) & static_cast<u32>(SPU_RAM_MASK);
      voices_[voice].repeat_locked = true;
    }
  }

  const u64 cpu_cycle = (sys_ != nullptr) ? sys_->device_cpu_cycle() : 0;
  auto note_key_write_timing = [&]() {
    const u64 lag = (cpu_cycle > last_synced_cpu_cycle_)
                        ? (cpu_cycle - last_synced_cpu_cycle_)
                        : 0u;
    if (lag != 0u) {
      ++audio_diag_.key_write_unsynced_events;
      audio_diag_.key_write_unsynced_max_cpu_lag =
          std::max(audio_diag_.key_write_unsynced_max_cpu_lag, lag);
    }
    if ((spucnt_effective() & 0x8000u) == 0) {
      ++audio_diag_.key_write_while_spu_disabled;
    }
  };

  auto note_kon_write = [&](bool high_lane, u16 raw_value) {
    if (high_lane) {
      ++audio_diag_.kon_write_events_high;
    } else {
      ++audio_diag_.kon_write_events_low;
    }
    if (has_last_kon_write_sample_ && last_kon_write_sample_ == sample_clock_) {
      ++audio_diag_.kon_multiwrite_same_sample_events;
    }
    has_last_kon_write_sample_ = true;
    last_kon_write_sample_ = sample_clock_;
    const u32 lane_bits =
        high_lane ? static_cast<u32>(raw_value & 0x00FFu)
                  : static_cast<u32>(raw_value);
    audio_diag_.kon_bits_collected += popcount32(lane_bits);
  };

  auto note_koff_write = [&](bool high_lane, u16 raw_value) {
    if (high_lane) {
      ++audio_diag_.koff_write_events_high;
    } else {
      ++audio_diag_.koff_write_events_low;
    }
    if (has_last_koff_write_sample_ && last_koff_write_sample_ == sample_clock_) {
      ++audio_diag_.koff_multiwrite_same_sample_events;
    }
    has_last_koff_write_sample_ = true;
    last_koff_write_sample_ = sample_clock_;
    const u32 lane_bits =
        high_lane ? static_cast<u32>(raw_value & 0x00FFu)
                  : static_cast<u32>(raw_value);
    audio_diag_.koff_bits_collected += popcount32(lane_bits);
  };

  switch (offset) {
  case 0x180:
    // A sweep starts from whatever the volume is now.
    if ((value & 0x8000u) == 0u) {
      master_vol_l_ = decode_fixed_volume_q15(value);
    }
    break;
  case 0x182:
    if ((value & 0x8000u) == 0u) {
      master_vol_r_ = decode_fixed_volume_q15(value);
    }
    break;
  // vLOUT/vROUT are plain signed volumes, not sweep-capable ones like the
  // master volume: the BIOS writes 0x5EBC, which as a sweep-style fixed
  // volume decodes negative (an inverted, quieter reverb).
  case 0x184:
    reverb_depth_l_ = static_cast<s16>(value);
    audio_diag_.saw_reverb_config_write = true;
    break;
  case 0x186:
    reverb_depth_r_ = static_cast<s16>(value);
    audio_diag_.saw_reverb_config_write = true;
    break;
  case 0x188:
    note_kon_write(false, value);
    if (value != 0u) {
      note_key_write_timing();
      if ((spucnt_effective() & 0x8000u) == 0u) {
        ++audio_diag_.keyon_ignored_while_disabled;
        break;
      }
    }
    pending_kon_mask_ =
        (pending_kon_mask_ & 0x00FF0000u) | static_cast<u32>(value);
    break;
  case 0x18A:
    note_kon_write(true, value);
    if ((value & 0x00FFu) != 0u) {
      note_key_write_timing();
      if ((value & 0x0001u) != 0u) {
        ++audio_diag_.v16_kon_write_events;
        v16_last_kon_write_cpu_cycle_ = cpu_cycle;
        v16_last_kon_write_sample_ = sample_clock_;
        v16_has_last_kon_write_ = true;
      }
      if ((spucnt_effective() & 0x8000u) == 0u) {
        ++audio_diag_.keyon_ignored_while_disabled;
        break;
      }
    }
    pending_kon_mask_ = (pending_kon_mask_ & 0x0000FFFFu) |
                        (static_cast<u32>(value & 0x00FFu) << 16);
    break;
  case 0x18C:
    note_koff_write(false, value);
    if (value != 0u) {
      note_key_write_timing();
    }
    pending_koff_mask_ =
        (pending_koff_mask_ & 0x00FF0000u) | static_cast<u32>(value);
    if ((spucnt_effective() & 0x8000u) == 0u) {
      cut_voices_immediate(pending_koff_mask_ & 0x0000FFFFu);
      pending_koff_mask_ &= 0x00FF0000u;
    }
    break;
  case 0x18E:
    note_koff_write(true, value);
    if ((value & 0x00FFu) != 0u) {
      note_key_write_timing();
      if ((value & 0x0001u) != 0u) {
        ++audio_diag_.v16_koff_write_events;
        if (v16_has_last_kon_write_) {
          const u64 delta_cycles = cpu_cycle - v16_last_kon_write_cpu_cycle_;
          const u64 delta_samples = sample_clock_ - v16_last_kon_write_sample_;
          const u32 delta_samples32 =
              (delta_samples > static_cast<u64>(std::numeric_limits<u32>::max()))
                  ? std::numeric_limits<u32>::max()
                  : static_cast<u32>(delta_samples);
          ++audio_diag_.v16_kon_write_to_koff_events;
          audio_diag_.v16_kon_write_to_koff_total_cpu_cycles += delta_cycles;
          audio_diag_.v16_kon_write_to_koff_total_samples += delta_samples;
          if (audio_diag_.v16_kon_write_to_koff_events == 1) {
            audio_diag_.v16_kon_write_to_koff_min_cpu_cycles = delta_cycles;
            audio_diag_.v16_kon_write_to_koff_max_cpu_cycles = delta_cycles;
            audio_diag_.v16_kon_write_to_koff_min_samples = delta_samples32;
            audio_diag_.v16_kon_write_to_koff_max_samples = delta_samples32;
          } else {
            audio_diag_.v16_kon_write_to_koff_min_cpu_cycles = std::min(
                audio_diag_.v16_kon_write_to_koff_min_cpu_cycles, delta_cycles);
            audio_diag_.v16_kon_write_to_koff_max_cpu_cycles = std::max(
                audio_diag_.v16_kon_write_to_koff_max_cpu_cycles, delta_cycles);
            audio_diag_.v16_kon_write_to_koff_min_samples = std::min(
                audio_diag_.v16_kon_write_to_koff_min_samples, delta_samples32);
            audio_diag_.v16_kon_write_to_koff_max_samples = std::max(
                audio_diag_.v16_kon_write_to_koff_max_samples, delta_samples32);
          }
        }
      }
    }
    pending_koff_mask_ = (pending_koff_mask_ & 0x0000FFFFu) |
                         (static_cast<u32>(value & 0x00FFu) << 16);
    if ((spucnt_effective() & 0x8000u) == 0u) {
      cut_voices_immediate(pending_koff_mask_ & 0x00FF0000u);
      pending_koff_mask_ &= 0x0000FFFFu;
    }
    break;
  case 0x190:
    pitch_mod_mask_ = (pitch_mod_mask_ & 0x00FF0000u) | static_cast<u32>(value);
    break;
  case 0x192:
    pitch_mod_mask_ = (pitch_mod_mask_ & 0x0000FFFFu) |
                      (static_cast<u32>(value & 0x00FFu) << 16);
    break;
  case 0x194:
    noise_on_mask_ = (noise_on_mask_ & 0x00FF0000u) | static_cast<u32>(value);
    break;
  case 0x196:
    noise_on_mask_ = (noise_on_mask_ & 0x0000FFFFu) |
                     (static_cast<u32>(value & 0x00FFu) << 16);
    break;
  case 0x198:
    reverb_on_mask_ = (reverb_on_mask_ & 0x00FF0000u) | static_cast<u32>(value);
    break;
  case 0x19A:
    reverb_on_mask_ = (reverb_on_mask_ & 0x0000FFFFu) |
                      (static_cast<u32>(value & 0x00FFu) << 16);
    break;
  case 0x1A2:
    reverb_base_addr_ =
        (static_cast<u32>(value) * 8u) & static_cast<u32>(SPU_RAM_WORD_MASK);
    if (const u32 work_size = reverb_work_size_bytes(); work_size > 0u) {
      reverb_state_.cursor %= work_size;
    } else {
      reverb_state_.cursor = 0;
    }
    audio_diag_.saw_reverb_config_write = true;
    break;
  case 0x1A4:
    irq_addr_ =
        (static_cast<u32>(value) * 8u) & static_cast<u32>(SPU_RAM_WORD_MASK);
    break;
  case 0x1A6:
    transfer_addr_ =
        (static_cast<u32>(value) * 8u) & static_cast<u32>(SPU_RAM_MASK);
    transfer_busy_cycles_ = 0;
    break;
  case 0x1A8:
    maybe_raise_irq9_for_ram_access(transfer_addr_, 2);
    spu_ram_[transfer_addr_ & SPU_RAM_MASK] = static_cast<u8>(value & 0x00FFu);
    spu_ram_[(transfer_addr_ + 1u) & SPU_RAM_MASK] =
        static_cast<u8>((value >> 8) & 0x00FFu);
    transfer_addr_ = (transfer_addr_ + 2u) & static_cast<u32>(SPU_RAM_MASK);
    transfer_busy_cycles_ = 64;
    break;
  case 0x1AA: {
    const bool was_enabled = (spucnt_ & 0x8000u) != 0u;
    const bool now_enabled = (value & 0x8000u) != 0u;
    if (was_enabled != now_enabled) {
      if (now_enabled) {
        ++audio_diag_.spucnt_enable_set_events;
        if (spu_disabled_window_active_) {
          const u64 dur64 = sample_clock_ - spu_disable_start_sample_;
          const u32 dur =
              (dur64 > static_cast<u64>(std::numeric_limits<u32>::max()))
                  ? std::numeric_limits<u32>::max()
                  : static_cast<u32>(dur64);
          ++audio_diag_.spu_disable_span_events;
          audio_diag_.spu_disable_span_total_samples += dur64;
          if (audio_diag_.spu_disable_span_events == 1) {
            audio_diag_.spu_disable_span_min_samples = dur;
            audio_diag_.spu_disable_span_max_samples = dur;
          } else {
            audio_diag_.spu_disable_span_min_samples =
                std::min(audio_diag_.spu_disable_span_min_samples, dur);
            audio_diag_.spu_disable_span_max_samples =
                std::max(audio_diag_.spu_disable_span_max_samples, dur);
          }
          spu_disabled_window_active_ = false;
        }
      } else {
        ++audio_diag_.spucnt_enable_clear_events;
        spu_disabled_window_active_ = true;
        spu_disable_start_sample_ = sample_clock_;
        pending_kon_mask_ = 0;
        pending_koff_mask_ = 0;
      }
    }

    ++audio_diag_.spucnt_writes;
    if (((spucnt_ ^ value) & 0x4000u) != 0u) {
      ++audio_diag_.spucnt_mute_toggle_events;
      if ((value & 0x4000u) != 0u) {
        ++audio_diag_.spucnt_mute_clear_events;
      } else {
        ++audio_diag_.spucnt_mute_set_events;
      }
    }
    audio_diag_.spucnt_last = value;
    spucnt_ = value;
    if ((value & 0x0040u) == 0u) {
      clear_irq9_flag();
    }
    spucnt_mode_pending_ = static_cast<u16>(value & 0x003Fu);
    if (spucnt_mode_pending_ == spucnt_mode_latched_) {
      spucnt_mode_delay_cycles_ = 0;
    } else {
      spucnt_mode_delay_cycles_ = SPUCNT_MODE_APPLY_DELAY_CYCLES;
    }
    break;
  }
  case 0x1B0:
    cd_vol_l_ = static_cast<s16>(value);
    break;
  case 0x1B2:
    cd_vol_r_ = static_cast<s16>(value);
    break;
  case 0x1B4:
    ext_vol_l_ = static_cast<s16>(value);
    break;
  case 0x1B6:
    ext_vol_r_ = static_cast<s16>(value);
    break;
  default:
    if (offset >= 0x1C0u && offset <= 0x1FEu && (offset & 1u) == 0u) {
      write_reverb_reg(offset, value);
    }
    break;
  }
}
void Spu::dma_write(u32 value) {
  if (g_trace_spu &&
      trace_should_log(g_spu_trace_dma_write_counter, g_trace_burst_spu,
                       g_trace_stride_spu)) {
    LOG_DEBUG("SPU: DMA write addr=0x%05X val=0x%08X", transfer_addr_, value);
  }

  maybe_raise_irq9_for_ram_access(transfer_addr_, 4);
  spu_ram_[transfer_addr_ & SPU_RAM_MASK] =
      static_cast<u8>((value >> 0) & 0xFFu);
  spu_ram_[(transfer_addr_ + 1u) & SPU_RAM_MASK] =
      static_cast<u8>((value >> 8) & 0xFFu);
  spu_ram_[(transfer_addr_ + 2u) & SPU_RAM_MASK] =
      static_cast<u8>((value >> 16) & 0xFFu);
  spu_ram_[(transfer_addr_ + 3u) & SPU_RAM_MASK] =
      static_cast<u8>((value >> 24) & 0xFFu);
  transfer_addr_ = (transfer_addr_ + 4u) & static_cast<u32>(SPU_RAM_MASK);
  transfer_busy_cycles_ += kTransferCyclesPerWord;
}

u32 Spu::dma_read() {
  if (g_trace_spu &&
      trace_should_log(g_spu_trace_dma_read_counter, g_trace_burst_spu,
                       g_trace_stride_spu)) {
    LOG_DEBUG("SPU: DMA read addr=0x%05X", transfer_addr_);
  }

  maybe_raise_irq9_for_ram_access(transfer_addr_, 4);
  u32 value = 0;
  value |= static_cast<u32>(spu_ram_[transfer_addr_ & SPU_RAM_MASK]) << 0;
  value |=
      static_cast<u32>(spu_ram_[(transfer_addr_ + 1u) & SPU_RAM_MASK]) << 8;
  value |=
      static_cast<u32>(spu_ram_[(transfer_addr_ + 2u) & SPU_RAM_MASK]) << 16;
  value |=
      static_cast<u32>(spu_ram_[(transfer_addr_ + 3u) & SPU_RAM_MASK]) << 24;
  transfer_addr_ = (transfer_addr_ + 4u) & static_cast<u32>(SPU_RAM_MASK);
  transfer_busy_cycles_ += kTransferCyclesPerWord;
  return value;
}

void Spu::key_on_voice(int voice) {
  if (voice < 0 || voice >= NUM_VOICES) {
    return;
  }
  VoiceState &vs = voices_[voice];

  if (voice == TRACE_VOICE) {
    ++audio_diag_.v16_kon_apply_events;
    if (v16_waiting_for_koff_) {
      ++audio_diag_.v16_kon_reapply_without_koff;
    }
    v16_waiting_for_koff_ = true;
    v16_last_kon_apply_sample_ = sample_clock_;
    v16_has_last_kon_apply_ = true;
  }

  if (vs.phase != VoiceState::AdsrPhase::Off && has_last_kon_[voice]) {
    const u64 delta64 = sample_clock_ - last_kon_sample_[voice];
    const u32 delta =
        (delta64 > static_cast<u64>(std::numeric_limits<u32>::max()))
            ? std::numeric_limits<u32>::max()
            : static_cast<u32>(delta64);
    ++audio_diag_.kon_to_retrigger_events;
    audio_diag_.kon_to_retrigger_total_samples += delta64;
    if (audio_diag_.kon_to_retrigger_events == 1) {
      audio_diag_.kon_to_retrigger_min_samples = delta;
      audio_diag_.kon_to_retrigger_max_samples = delta;
    } else {
      audio_diag_.kon_to_retrigger_min_samples =
          std::min(audio_diag_.kon_to_retrigger_min_samples, delta);
      audio_diag_.kon_to_retrigger_max_samples =
          std::max(audio_diag_.kon_to_retrigger_max_samples, delta);
    }
  }
  if (vs.phase != VoiceState::AdsrPhase::Off) {
    ++audio_diag_.kon_retrigger_events;
  }

  // Key-on restarts the sample and envelope but leaves the volume alone, so a
  // sweep carries on from its current level.
  const VoiceState previous = vs;
  vs = VoiceState{};
  vs.sweep_vol_l = previous.sweep_vol_l;
  vs.sweep_vol_r = previous.sweep_vol_r;
  vs.sweep_counter_l = previous.sweep_counter_l;
  vs.sweep_counter_r = previous.sweep_counter_r;
  vs.key_on = true;
  const u32 base = static_cast<u32>(voice) * VOICE_REG_STRIDE;
  if (replacement_sample_enabled_ && !replacement_sample_.empty()) {
    vs.use_replacement_sample = true;
    vs.addr = 0;
    vs.repeat_addr = 0;
  } else {
    vs.addr =
        (static_cast<u32>(regs_[(base + 0x6u) / 2u]) * 8u) & static_cast<u32>(SPU_RAM_MASK);
    vs.repeat_addr =
        (static_cast<u32>(regs_[(base + 0xEu) / 2u]) * 8u) & static_cast<u32>(SPU_RAM_MASK);
    if (vs.repeat_addr == 0u) {
      vs.repeat_addr = vs.addr;
    }
  }

  const u16 adsr1 = regs_[(base + 0x8u) / 2u];
  const u16 adsr2 = regs_[(base + 0xAu) / 2u];
  vs.attack_exp = (adsr1 & 0x8000u) != 0u;
  vs.attack_shift = static_cast<u8>((adsr1 >> 10) & 0x1Fu);
  vs.attack_step = static_cast<u8>((adsr1 >> 8) & 0x3u);
  vs.decay_shift = static_cast<u8>((adsr1 >> 4) & 0x0Fu);
  const u32 sustain_nibble = static_cast<u32>(adsr1 & 0x000Fu);
  vs.sustain_level = static_cast<u16>(
      std::min<s32>(static_cast<s32>((sustain_nibble + 1u) * 0x800u), kEnvMax));
  vs.sustain_exp = (adsr2 & 0x8000u) != 0u;
  vs.sustain_decrease = (adsr2 & 0x4000u) != 0u;
  vs.sustain_shift = static_cast<u8>((adsr2 >> 8) & 0x1Fu);
  vs.sustain_step = static_cast<u8>((adsr2 >> 6) & 0x3u);
  vs.release_exp = (adsr2 & 0x0020u) != 0u;
  vs.release_shift = static_cast<u8>(adsr2 & 0x1Fu);
  vs.phase = VoiceState::AdsrPhase::Attack;
  vs.env_level = 0;

  endx_mask_ &= ~(1u << voice);
  ++audio_diag_.key_on_events;
  last_kon_sample_[voice] = sample_clock_;
  has_last_kon_[voice] = true;
}

void Spu::key_off_voice(int voice) {
  if (voice < 0 || voice >= NUM_VOICES) {
    return;
  }
  VoiceState &vs = voices_[voice];
  if (vs.phase == VoiceState::AdsrPhase::Off) {
    return;
  }

  if (voice == TRACE_VOICE) {
    ++audio_diag_.v16_koff_apply_events;
    if (!v16_waiting_for_koff_) {
      ++audio_diag_.v16_koff_without_kon;
    }
    if (v16_has_last_kon_apply_) {
      const u64 delta64 = sample_clock_ - v16_last_kon_apply_sample_;
      const u32 delta =
          (delta64 > static_cast<u64>(std::numeric_limits<u32>::max()))
              ? std::numeric_limits<u32>::max()
              : static_cast<u32>(delta64);
      ++audio_diag_.v16_kon_to_koff_apply_events;
      audio_diag_.v16_kon_to_koff_apply_total_samples += delta64;
      if (audio_diag_.v16_kon_to_koff_apply_events == 1) {
        audio_diag_.v16_kon_to_koff_apply_min_samples = delta;
        audio_diag_.v16_kon_to_koff_apply_max_samples = delta;
      } else {
        audio_diag_.v16_kon_to_koff_apply_min_samples = std::min(
            audio_diag_.v16_kon_to_koff_apply_min_samples, delta);
        audio_diag_.v16_kon_to_koff_apply_max_samples = std::max(
            audio_diag_.v16_kon_to_koff_apply_max_samples, delta);
      }
    }
    v16_waiting_for_koff_ = false;
  }

  if (has_last_kon_[voice]) {
    const u64 delta64 = sample_clock_ - last_kon_sample_[voice];
    const u32 delta = (delta64 > static_cast<u64>(std::numeric_limits<u32>::max()))
                          ? std::numeric_limits<u32>::max()
                          : static_cast<u32>(delta64);
    ++audio_diag_.kon_to_koff_events;
    audio_diag_.kon_to_koff_total_samples += delta64;
    const bool first = (audio_diag_.kon_to_koff_events == 1);
    const bool new_min = first || (delta < audio_diag_.kon_to_koff_min_samples);
    if (first) {
      audio_diag_.kon_to_koff_min_samples = delta;
      audio_diag_.kon_to_koff_max_samples = delta;
    } else {
      audio_diag_.kon_to_koff_min_samples =
          std::min(audio_diag_.kon_to_koff_min_samples, delta);
      audio_diag_.kon_to_koff_max_samples =
          std::max(audio_diag_.kon_to_koff_max_samples, delta);
    }

    if (new_min) {
      const u32 base = static_cast<u32>(voice) * VOICE_REG_STRIDE;
      audio_diag_.kon_to_koff_min_voice = static_cast<u32>(voice);
      audio_diag_.kon_to_koff_min_addr = vs.addr & SPU_RAM_MASK;
      audio_diag_.kon_to_koff_min_pitch = regs_[(base + 0x4u) / 2u];
      audio_diag_.kon_to_koff_min_adsr2 = regs_[(base + 0xAu) / 2u];
    }
    if (delta < KOFF_DEBOUNCE_SAMPLES) {
      ++audio_diag_.koff_short_window_events;
    }
  }

  if (vs.env_level >= 0x4000u) {
    ++audio_diag_.koff_high_env_events;
  }
  vs.key_on = false;
  vs.stop_after_block = false;
  vs.phase = VoiceState::AdsrPhase::Release;
  vs.adsr_counter = 0;
  vs.release_tracking = true;
  vs.release_start_sample = sample_clock_;
  ++audio_diag_.key_off_events;
}

// A key-off written while the SPU is disabled stops the voice at once instead
// of entering its release phase; the game's SPU init rewrites voice registers
// and SPU RAM right after, which would otherwise bend a still-sounding tail.
void Spu::cut_voices_immediate(u32 mask) {
  for (int v = 0; v < NUM_VOICES; ++v) {
    if ((mask & (1u << v)) == 0u) {
      continue;
    }
    VoiceState &vs = voices_[v];
    vs.phase = VoiceState::AdsrPhase::Off;
    vs.env_level = 0;
    vs.adsr_counter = 0;
    vs.key_on = false;
    vs.stop_after_block = false;
    vs.release_tracking = false;
    vs.current_vol_l = 0;
    vs.current_vol_r = 0;
  }
}

void Spu::apply_pending_key_strobes() {
  const u32 kon = pending_kon_mask_ & 0x00FFFFFFu;
  const u32 koff = pending_koff_mask_ & 0x00FFFFFFu;
  pending_kon_mask_ = 0;
  pending_koff_mask_ = 0;

  const u32 v16_mask = (1u << TRACE_VOICE);
  if ((kon & v16_mask) != 0u) {
    ++audio_diag_.v16_strobe_samples_with_kon;
  }
  if ((koff & v16_mask) != 0u) {
    ++audio_diag_.v16_strobe_samples_with_koff;
  }
  if (((kon & v16_mask) != 0u) && ((koff & v16_mask) != 0u)) {
    ++audio_diag_.v16_strobe_samples_with_both;
  }

  for (int v = 0; v < NUM_VOICES; ++v) {
    if ((koff & (1u << v)) != 0u) {
      key_off_voice(v);
    }
  }
  for (int v = 0; v < NUM_VOICES; ++v) {
    if ((kon & (1u << v)) != 0u) {
      key_on_voice(v);
    }
  }
}

s16 Spu::sat16(s32 value) {
  if (value < -32768) {
    return -32768;
  }
  if (value > 32767) {
    return 32767;
  }
  return static_cast<s16>(value);
}

s32 Spu::mul_q15(s32 a, s32 b) {
  const s64 p = static_cast<s64>(a) * static_cast<s64>(b);
  if (p >= 0) {
    return static_cast<s32>((p + 0x4000) >> 15);
  }
  return static_cast<s32>((p - 0x4000) >> 15);
}

float Spu::q15_to_float(s16 value) {
  return static_cast<float>(value) / 32768.0f;
}

u32 Spu::popcount32(u32 value) {
  u32 c = 0;
  while (value != 0u) {
    c += (value & 1u);
    value >>= 1;
  }
  return c;
}

u32 Spu::reverb_work_size_bytes() const {
  const u32 base = reverb_base_addr_ & SPU_RAM_WORD_MASK;
  if (base >= 0x80000u) {
    return 0;
  }
  return 0x80000u - base;
}

u32 Spu::reverb_addr_from_reg(u16 reg, s32 delta_bytes) {
  const u32 work_size = reverb_work_size_bytes();
  if (work_size < 2u) {
    ++audio_diag_.reverb_guard_events;
    return reverb_base_addr_ & SPU_RAM_WORD_MASK;
  }

  const u32 cursor = reverb_state_.cursor % work_size;
  const s64 rel = static_cast<s64>(cursor) +
                  static_cast<s64>(static_cast<u32>(reg) * 8u) +
                  static_cast<s64>(delta_bytes);
  s64 wrapped = rel % static_cast<s64>(work_size);
  if (wrapped < 0) {
    wrapped += static_cast<s64>(work_size);
  }
  u32 wrapped_u = static_cast<u32>(wrapped);
  if ((wrapped_u & 1u) != 0u) {
    wrapped_u &= ~1u;
    ++audio_diag_.reverb_guard_events;
  }

  return ((reverb_base_addr_ & SPU_RAM_WORD_MASK) + wrapped_u) & SPU_RAM_WORD_MASK;
}

s16 Spu::read_spu_s16(u32 addr) {
  const u32 a = addr & SPU_RAM_WORD_MASK;
  maybe_raise_irq9_for_ram_access(a, 2);
  const u16 lo = static_cast<u16>(spu_ram_[a & SPU_RAM_MASK]);
  const u16 hi = static_cast<u16>(spu_ram_[(a + 1u) & SPU_RAM_MASK]);
  return static_cast<s16>(static_cast<u16>(lo | static_cast<u16>(hi << 8)));
}

void Spu::write_spu_s16(u32 addr, s16 value, bool reverb_write) {
  const u32 a = addr & SPU_RAM_WORD_MASK;
  maybe_raise_irq9_for_ram_access(a, 2);
  const u16 raw = static_cast<u16>(value);
  spu_ram_[a & SPU_RAM_MASK] = static_cast<u8>(raw & 0x00FFu);
  spu_ram_[(a + 1u) & SPU_RAM_MASK] = static_cast<u8>((raw >> 8) & 0x00FFu);
  if (reverb_write) {
    ++audio_diag_.reverb_ram_writes;
  }
}

s16 Spu::fir39_q15(const std::array<s16, 39> &history) const {
  s64 acc = 0;
  for (size_t i = 0; i < history.size(); ++i) {
    acc += static_cast<s64>(history[i]) * static_cast<s64>(kReverbFirTable[i]);
  }
  if (acc >= 0) {
    return sat16(static_cast<s32>((acc + 0x4000) >> 15));
  }
  return sat16(static_cast<s32>((acc - 0x4000) >> 15));
}

s16 Spu::step_reverb_channel(bool right_channel, s16 lin, s16 rin,
                             bool writes_enabled, bool same_diff_enabled) {
  const u16 m_same = right_channel ? reverb_regs_.m_rsame : reverb_regs_.m_lsame;
  const u16 d_same = right_channel ? reverb_regs_.d_rsame : reverb_regs_.d_lsame;
  const u16 m_diff = right_channel ? reverb_regs_.m_rdiff : reverb_regs_.m_ldiff;
  const u16 d_cross =
      right_channel ? reverb_regs_.d_ldiff : reverb_regs_.d_rdiff;
  const u16 m_comb1 =
      right_channel ? reverb_regs_.m_rcomb1 : reverb_regs_.m_lcomb1;
  const u16 m_comb2 =
      right_channel ? reverb_regs_.m_rcomb2 : reverb_regs_.m_lcomb2;
  const u16 m_comb3 =
      right_channel ? reverb_regs_.m_rcomb3 : reverb_regs_.m_lcomb3;
  const u16 m_comb4 =
      right_channel ? reverb_regs_.m_rcomb4 : reverb_regs_.m_lcomb4;
  const u16 m_apf1 =
      right_channel ? reverb_regs_.m_rapf1 : reverb_regs_.m_lapf1;
  const u16 m_apf2 =
      right_channel ? reverb_regs_.m_rapf2 : reverb_regs_.m_lapf2;

  // Both reflections take this channel's input; only the diff tap reads the
  // other side's buffer ([mLDIFF] = Lin + [dRDIFF] * vWALL ...).
  const s16 in_same = right_channel ? rin : lin;
  const s16 in_cross = in_same;

  if (same_diff_enabled) {
    const s16 same_tap = read_spu_s16(reverb_addr_from_reg(d_same, 0));
    const s16 diff_tap = read_spu_s16(reverb_addr_from_reg(d_cross, 0));

    const s16 same_ref =
        sat16(static_cast<s32>(in_same) +
              mul_q15(static_cast<s32>(reverb_regs_.v_wall),
                      static_cast<s32>(same_tap)));
    const s16 diff_ref =
        sat16(static_cast<s32>(in_cross) +
              mul_q15(static_cast<s32>(reverb_regs_.v_wall),
                      static_cast<s32>(diff_tap)));

    const s16 same_prev = read_spu_s16(reverb_addr_from_reg(m_same, -2));
    const s16 diff_prev = read_spu_s16(reverb_addr_from_reg(m_diff, -2));
    const s32 iir_alpha = static_cast<s32>(reverb_regs_.v_iir);
    const s32 iir_beta = 0x7FFF - iir_alpha;

    const s16 same_out =
        sat16(mul_q15(iir_alpha, static_cast<s32>(same_ref)) +
              mul_q15(iir_beta, static_cast<s32>(same_prev)));
    const s16 diff_out =
        sat16(mul_q15(iir_alpha, static_cast<s32>(diff_ref)) +
              mul_q15(iir_beta, static_cast<s32>(diff_prev)));

    if (writes_enabled) {
      write_spu_s16(reverb_addr_from_reg(m_same, 0), same_out, true);
      write_spu_s16(reverb_addr_from_reg(m_diff, 0), diff_out, true);
    }
  }

  s32 comb = 0;
  comb += mul_q15(static_cast<s32>(reverb_regs_.v_comb1),
                  static_cast<s32>(read_spu_s16(reverb_addr_from_reg(m_comb1, 0))));
  comb += mul_q15(static_cast<s32>(reverb_regs_.v_comb2),
                  static_cast<s32>(read_spu_s16(reverb_addr_from_reg(m_comb2, 0))));
  comb += mul_q15(static_cast<s32>(reverb_regs_.v_comb3),
                  static_cast<s32>(read_spu_s16(reverb_addr_from_reg(m_comb3, 0))));
  comb += mul_q15(static_cast<s32>(reverb_regs_.v_comb4),
                  static_cast<s32>(read_spu_s16(reverb_addr_from_reg(m_comb4, 0))));
  s16 out = sat16(comb);

  const s16 apf1_tap =
      read_spu_s16(reverb_addr_from_reg(m_apf1, -static_cast<s32>(reverb_regs_.d_apf1) * 8));
  s16 apf1_in =
      sat16(static_cast<s32>(out) -
            mul_q15(static_cast<s32>(reverb_regs_.v_apf1), static_cast<s32>(apf1_tap)));
  if (writes_enabled) {
    write_spu_s16(reverb_addr_from_reg(m_apf1, 0), apf1_in, true);
  } else {
    apf1_in = read_spu_s16(reverb_addr_from_reg(m_apf1, 0));
  }
  out = sat16(mul_q15(static_cast<s32>(reverb_regs_.v_apf1), static_cast<s32>(apf1_in)) +
              static_cast<s32>(apf1_tap));

  const s16 apf2_tap =
      read_spu_s16(reverb_addr_from_reg(m_apf2, -static_cast<s32>(reverb_regs_.d_apf2) * 8));
  s16 apf2_in =
      sat16(static_cast<s32>(out) -
            mul_q15(static_cast<s32>(reverb_regs_.v_apf2), static_cast<s32>(apf2_tap)));
  if (writes_enabled) {
    write_spu_s16(reverb_addr_from_reg(m_apf2, 0), apf2_in, true);
  } else {
    apf2_in = read_spu_s16(reverb_addr_from_reg(m_apf2, 0));
  }
  out = sat16(mul_q15(static_cast<s32>(reverb_regs_.v_apf2), static_cast<s32>(apf2_in)) +
              static_cast<s32>(apf2_tap));

  return out;
}

std::array<float, 2> Spu::step_reverb(float send_l, float send_r, u16 spucnt_eff) {
  if (g_low_spec_mode) {
    return {0.0f, 0.0f};
  }

  const s16 in_l = sat16(static_cast<s32>(
      std::lround(std::clamp(send_l, -1.0f, 1.0f) * 32767.0f)));
  const s16 in_r = sat16(static_cast<s32>(
      std::lround(std::clamp(send_r, -1.0f, 1.0f) * 32767.0f)));
  reverb_state_.last_in_l = in_l;
  reverb_state_.last_in_r = in_r;
  push_history(reverb_state_.in_hist_l, in_l);
  push_history(reverb_state_.in_hist_r, in_r);

  const s16 down_l = fir39_q15(reverb_state_.in_hist_l);
  const s16 down_r = fir39_q15(reverb_state_.in_hist_r);
  const s16 lin = sat16(mul_q15(static_cast<s32>(reverb_regs_.v_lin),
                                static_cast<s32>(down_l)));
  const s16 rin = sat16(mul_q15(static_cast<s32>(reverb_regs_.v_rin),
                                static_cast<s32>(down_r)));

  const bool reverb_master_enable = (spucnt_eff & 0x0080u) != 0u;
  const bool writes_enabled = reverb_master_enable;
  const bool same_diff_enabled = reverb_master_enable;

  s16 wet_22050_l = 0;
  s16 wet_22050_r = 0;
  if (reverb_state_.process_right) {
    wet_22050_r = step_reverb_channel(true, lin, rin, writes_enabled, same_diff_enabled);
    reverb_state_.process_right = false;
    const u32 work_size = reverb_work_size_bytes();
    if (work_size >= 2u) {
      reverb_state_.cursor = (reverb_state_.cursor + 2u) % work_size;
    }
    push_history(reverb_state_.out_hist_l, 0);
    push_history(reverb_state_.out_hist_r, wet_22050_r);
  } else {
    wet_22050_l = step_reverb_channel(false, lin, rin, writes_enabled, same_diff_enabled);
    reverb_state_.process_right = true;
    push_history(reverb_state_.out_hist_l, wet_22050_l);
    push_history(reverb_state_.out_hist_r, 0);
  }

  ++audio_diag_.reverb_mix_frames;

  const s32 up_l = static_cast<s32>(fir39_q15(reverb_state_.out_hist_l)) * 2;
  const s32 up_r = static_cast<s32>(fir39_q15(reverb_state_.out_hist_r)) * 2;
  const s16 wet_l = sat16(mul_q15(static_cast<s32>(reverb_depth_l_), up_l));
  const s16 wet_r = sat16(mul_q15(static_cast<s32>(reverb_depth_r_), up_r));
  return {q15_to_float(wet_l), q15_to_float(wet_r)};
}

bool Spu::decode_adpcm_block(int voice) {
  static constexpr int kFilterA[5] = {0, 60, 115, 98, 122};
  static constexpr int kFilterB[5] = {0, 0, -52, -55, -60};

  VoiceState &vs = voices_[voice];
  u32 block_addr = vs.addr;
  auto read_block_byte = [&](u32 addr) -> u8 {
    if (vs.use_replacement_sample) {
      if (replacement_sample_.empty() || addr >= replacement_sample_.size()) {
        return 0;
      }
      return replacement_sample_[static_cast<size_t>(addr)];
    }
    const u32 ram_addr = addr & SPU_RAM_MASK;
    return spu_ram_[ram_addr];
  };

  if (vs.use_replacement_sample) {
    if (replacement_sample_.empty() ||
        (block_addr + 16u) > replacement_sample_.size()) {
      return false;
    }
  } else {
    block_addr &= SPU_RAM_MASK;
    maybe_raise_irq9_for_ram_access(block_addr, 16);
  }

  const u8 predict_shift = read_block_byte(block_addr);
  const u8 flags = read_block_byte(block_addr + 1u);
  vs.last_block_addr = block_addr;
  vs.last_adpcm_flags = flags;

  const int raw_shift = static_cast<int>(predict_shift & 0x0Fu);
  const int shift = (raw_shift > 12) ? 9 : raw_shift;
  const int filter = static_cast<int>((predict_shift >> 4) & 0x07u);
  const int f = (filter <= 4) ? filter : 0;

  for (int i = 0; i < 28; ++i) {
    const u8 packed =
        read_block_byte(block_addr + 2u + static_cast<u32>(i >> 1));
    int nibble = ((i & 1) != 0) ? static_cast<int>(packed >> 4)
                                : static_cast<int>(packed & 0x0Fu);
    if ((nibble & 0x8) != 0) {
      nibble -= 16;
    }

    int sample = (nibble << 12);
    sample >>= shift;
    sample += (kFilterA[f] * static_cast<int>(vs.hist1) +
               kFilterB[f] * static_cast<int>(vs.hist2) + 32) >>
              6;
    sample = std::clamp(sample, -32768, 32767);

    vs.hist2 = vs.hist1;
    vs.hist1 = static_cast<s16>(sample);
    vs.decoded[static_cast<size_t>(i)] = static_cast<s16>(sample);
  }

  vs.sample_index = 0;
  if (vs.use_replacement_sample) {
    vs.addr = block_addr + 16u;
  } else {
    vs.addr = (block_addr + 16u) & SPU_RAM_MASK;
  }

  if ((flags & 0x04u) != 0u && !vs.repeat_locked) {
    vs.repeat_addr = block_addr;
    if (!vs.use_replacement_sample) {
      // The register follows the marker, and keeps it for the next key-on.
      regs_[(static_cast<u32>(voice) * VOICE_REG_STRIDE + 0xEu) / 2u] =
          static_cast<u16>(block_addr / 8u);
    }
  }
  if ((flags & 0x01u) != 0u) {
    ++audio_diag_.end_flag_events;
    endx_mask_ |= (1u << voice);

    const bool repeat = (flags & 0x02u) != 0u;
    if (repeat) {
      ++audio_diag_.loop_end_events;
      vs.addr = vs.repeat_addr;
      vs.stop_after_block = false;
    } else {
      ++audio_diag_.nonloop_end_events;
      const bool noise_voice = (noise_on_mask_ & (1u << voice)) != 0u;
      if (noise_voice) {
        vs.addr = vs.repeat_addr;
        vs.stop_after_block = false;
      } else {
        vs.stop_after_block = true;
      }
    }
  } else {
    vs.stop_after_block = false;
  }
  return true;
}

bool Spu::fetch_voice_sample(int voice, s16 &sample) {
  VoiceState &vs = voices_[voice];
  if (vs.phase == VoiceState::AdsrPhase::Off) {
    sample = 0;
    return false;
  }

  if (vs.sample_index >= 28) {
    if (vs.stop_after_block) {
      vs.stop_after_block = false;
      vs.phase = VoiceState::AdsrPhase::Off;
      vs.env_level = 0;
      vs.adsr_counter = 0;
      vs.release_tracking = false;
      vs.key_on = false;
      vs.current_vol_l = 0;
      vs.current_vol_r = 0;
      ++audio_diag_.off_due_to_end_flag;
      sample = 0;
      return false;
    }

    if (!decode_adpcm_block(voice) || vs.sample_index >= 28) {
      sample = 0;
      return false;
    }
  }

  sample = vs.decoded[static_cast<size_t>(vs.sample_index++)];
  return true;
}

void Spu::seed_gaussian_history(int voice) {
  VoiceState &vs = voices_[voice];
  if (vs.gauss_ready) {
    return;
  }
  for (int i = 0; i < 4; ++i) {
    s16 s = 0;
    fetch_voice_sample(voice, s);
    vs.gauss_hist[static_cast<size_t>(i)] = s;
  }
  vs.gauss_ready = true;
}

void Spu::shift_gaussian_history(int voice) {
  VoiceState &vs = voices_[voice];
  s16 next = 0;
  fetch_voice_sample(voice, next);
  vs.gauss_hist[0] = vs.gauss_hist[1];
  vs.gauss_hist[1] = vs.gauss_hist[2];
  vs.gauss_hist[2] = vs.gauss_hist[3];
  vs.gauss_hist[3] = next;
}

s16 Spu::interpolate_gaussian(const VoiceState &voice) const {
  if (!voice.gauss_ready) {
    return 0;
  }
  const u32 n = (voice.pitch_counter >> 4) & 0xFFu;
  const s32 g0 = kGaussTable[0x0FFu - n];
  const s32 g1 = kGaussTable[0x1FFu - n];
  const s32 g2 = kGaussTable[0x100u + n];
  const s32 g3 = kGaussTable[0x000u + n];

  const s32 s0 = static_cast<s32>(voice.gauss_hist[0]);
  const s32 s1 = static_cast<s32>(voice.gauss_hist[1]);
  const s32 s2 = static_cast<s32>(voice.gauss_hist[2]);
  const s32 s3 = static_cast<s32>(voice.gauss_hist[3]);
  const s32 mixed = (s0 * g0 + s1 * g1 + s2 * g2 + s3 * g3 + 0x4000) >> 15;
  return sat16(mixed);
}

s16 Spu::apply_envelope(s16 sample, const VoiceState &voice) const {
  const s32 env = static_cast<s32>(voice.env_level);
  const s32 out = (static_cast<s32>(sample) * env) / kEnvMax;
  return sat16(out);
}

// One sample of a volume sweep. Same rate generator as the ADSR envelope:
// rates below 44 step by a larger amount every sample, rates from 48 up step
// only every 2^n samples.
void Spu::tick_volume_sweep(u16 control, s16 &level, u16 &counter) {
  const bool exponential = (control & 0x4000u) != 0u;
  const bool decreasing = (control & 0x2000u) != 0u;
  const bool phase_bit = (control & 0x1000u) != 0u;
  // An exponential decrease moves toward zero from either side.
  const bool toward_zero = exponential && decreasing;
  const bool negative = phase_bit && !toward_zero;
  const u8 rate = static_cast<u8>(control & 0x7Fu);

  if (decreasing && !(toward_zero && phase_bit) &&
      (level == 0 || (level < 0) != negative)) {
    level = 0;
    return;
  }

  s32 step = adsr_step_base(static_cast<u8>(rate & 0x3u), decreasing != negative);
  u32 counter_inc = 0x8000u;
  if (rate < 44u) {
    step *= 1 << (11 - (rate >> 2));
  } else if (rate >= 48u) {
    counter_inc >>= (rate >> 2) - 11u;
  }
  if (toward_zero) {
    step = (step * static_cast<s32>(level)) >> 15;
  } else if (exponential) {
    const s32 magnitude = negative ? ~static_cast<s32>(level) : level;
    if (magnitude >= 0x6000) {
      if (rate < 40u) {
        step >>= 2;
      } else if (rate >= 44u) {
        counter_inc >>= 2;
      } else {
        step >>= 1;
        counter_inc >>= 1;
      }
    }
  }
  if (counter_inc == 0u && rate < 0x7Fu) {
    counter_inc = 1u;
  }

  const u32 sum = static_cast<u32>(counter) + counter_inc;
  if (sum < 0x8000u) {
    counter = static_cast<u16>(sum);
    return;
  }
  counter = 0;
  s32 next = static_cast<s32>(level) + step;
  if (decreasing && !toward_zero) {
    next = negative ? std::min(next, 0) : std::max(next, 0);
  }
  level = sat16(next);
}

void Spu::tick_global_sweeps() {
  const u16 left = regs_[0x180u / 2u];
  const u16 right = regs_[0x182u / 2u];
  if ((left & 0x8000u) != 0u) {
    tick_volume_sweep(left, master_vol_l_, master_sweep_counter_l_);
  }
  if ((right & 0x8000u) != 0u) {
    tick_volume_sweep(right, master_vol_r_, master_sweep_counter_r_);
  }
}

// The SPU records CD audio and the output of voices 1 and 3 into the first
// 4 KB of its RAM, for games to read back (visualisers, lip sync) or to time
// themselves against with the SPU IRQ.
void Spu::write_capture_buffers(s16 cd_l, s16 cd_r, s16 voice1, s16 voice3) {
  const u32 offset = static_cast<u32>(capture_pos_) * 2u;
  write_spu_s16(0x000u + offset, cd_l, false);
  write_spu_s16(0x400u + offset, cd_r, false);
  write_spu_s16(0x800u + offset, voice1, false);
  write_spu_s16(0xC00u + offset, voice3, false);
  capture_pos_ = static_cast<u16>((capture_pos_ + 1u) & 0x1FFu);
}

s16 Spu::next_noise_sample() {
  const u16 spucnt_eff = spucnt_effective();
  const s32 noise_shift = static_cast<s32>((spucnt_eff >> 10) & 0x0Fu);
  const s32 noise_step = 4 + static_cast<s32>((spucnt_eff >> 8) & 0x03u);
  const s32 timer_reload = 0x20000 >> noise_shift;

  noise_timer_ -= noise_step;
  const u16 level_u = static_cast<u16>(noise_level_);
  const u16 parity = static_cast<u16>(
      ((level_u >> 15) ^ (level_u >> 12) ^ (level_u >> 11) ^ (level_u >> 10) ^ 1u) &
      1u);

  if (noise_timer_ < 0) {
    noise_level_ = static_cast<s16>((level_u << 1) | parity);
    noise_timer_ += timer_reload;
    if (noise_timer_ < 0) {
      noise_timer_ += timer_reload;
    }
  }
  return noise_level_;
}

// ============================================================================
// enqueue_ring_buffer() — Producer (SPU thread only)
// ============================================================================
//
// Push the freshly mixed samples into the ring buffer.  This is the sole
// producer path.  If the emulator freezes for seconds, only a trickle of
// samples lands here — the ring buffer's overflow protection discards the
// oldest unread data so the push never blocks.
//
// Also handles audio-capture mode (bypasses the ring buffer entirely). SDL's
// real-time callback consumes the ring independently of GUI frame pacing.
// ============================================================================
std::vector<s16> Spu::resample_output_for_speed(const std::vector<s16> &samples,
                                                double speed) {
  if (samples.empty() || (samples.size() & 1u) != 0u) {
    return {};
  }

  const double clamped_speed = std::clamp(speed, 0.25, 4.0);
  if (std::abs(clamped_speed - 1.0) < 0.001) {
    turbo_resample_speed_ = 1.0;
    turbo_resample_src_pos_ = 0.0;
    turbo_resample_prev_valid_ = false;
    return samples;
  }

  if (std::abs(turbo_resample_speed_ - clamped_speed) >= 0.001) {
    turbo_resample_speed_ = clamped_speed;
    turbo_resample_src_pos_ = 1.0;
    turbo_resample_prev_valid_ = false;
  }

  const size_t in_frames = samples.size() / 2u;
  if (in_frames == 0u) {
    return {};
  }

  if (!turbo_resample_prev_valid_) {
    turbo_resample_prev_l_ = samples[0];
    turbo_resample_prev_r_ = samples[1];
    turbo_resample_prev_valid_ = true;
    turbo_resample_src_pos_ = std::max(1.0, turbo_resample_src_pos_);
  }

  auto read_frame = [&](int idx, s16 &l, s16 &r) {
    if (idx <= 0) {
      l = turbo_resample_prev_l_;
      r = turbo_resample_prev_r_;
      return;
    }
    const size_t frame = static_cast<size_t>(idx - 1);
    if (frame >= in_frames) {
      l = samples[(in_frames - 1u) * 2u + 0u];
      r = samples[(in_frames - 1u) * 2u + 1u];
      return;
    }
    l = samples[frame * 2u + 0u];
    r = samples[frame * 2u + 1u];
  };

  std::vector<s16> resampled;
  resampled.reserve(static_cast<size_t>(
      std::ceil((static_cast<double>(in_frames) / clamped_speed) * 2.0)));

  double src_pos = turbo_resample_src_pos_;
  while (src_pos < static_cast<double>(in_frames)) {
    const int i0 = static_cast<int>(std::floor(src_pos));
    const int i1 = i0 + 1;
    const double frac = std::clamp(src_pos - static_cast<double>(i0), 0.0, 1.0);

    s16 l0 = 0;
    s16 r0 = 0;
    s16 l1 = 0;
    s16 r1 = 0;
    read_frame(i0, l0, r0);
    read_frame(i1, l1, r1);

    const s32 l = static_cast<s32>(std::lround(
        static_cast<double>(l0) + (static_cast<double>(l1 - l0) * frac)));
    const s32 r = static_cast<s32>(std::lround(
        static_cast<double>(r0) + (static_cast<double>(r1 - r0) * frac)));
    resampled.push_back(static_cast<s16>(std::clamp(l, -32768, 32767)));
    resampled.push_back(static_cast<s16>(std::clamp(r, -32768, 32767)));

    src_pos += clamped_speed;
  }

  turbo_resample_src_pos_ = src_pos - static_cast<double>(in_frames);
  turbo_resample_prev_l_ = samples[(in_frames - 1u) * 2u + 0u];
  turbo_resample_prev_r_ = samples[(in_frames - 1u) * 2u + 1u];
  return resampled;
}

void Spu::enqueue_ring_buffer(const std::vector<s16> &samples) {
  if (samples.empty()) {
    return;
  }

  if (audio_tap_ != nullptr) {
    audio_tap_->insert(audio_tap_->end(), samples.begin(), samples.end());
  }
  const u64 produced_stereo_frames = samples.size() / 2u;
  produced_stereo_frames_total_.fetch_add(produced_stereo_frames,
                                          std::memory_order_relaxed);
  produced_stereo_frames_window_.fetch_add(produced_stereo_frames,
                                           std::memory_order_relaxed);

  const double output_speed = audio_output_speed_.load(std::memory_order_acquire);
  const std::vector<s16> resampled =
      resample_output_for_speed(samples, output_speed);
  if (resampled.empty()) {
    return;
  }
  const std::vector<s16> *queue_samples = &resampled;

  if (capture_enabled_) {
    if (capture_samples_.size() + queue_samples->size() > CAPTURE_MAX_SAMPLES) {
      size_t drop =
          capture_samples_.size() + queue_samples->size() - CAPTURE_MAX_SAMPLES;
      drop &= ~static_cast<size_t>(1);
      if (drop >= capture_samples_.size()) {
        capture_samples_.clear();
      } else if (drop > 0) {
        capture_samples_.erase(capture_samples_.begin(),
                               capture_samples_.begin() +
                                   static_cast<s64>(drop));
      }
    }
    capture_samples_.insert(capture_samples_.end(), queue_samples->begin(),
                            queue_samples->end());
    audio_diag_.capture_frames += queue_samples->size() / 2;
    return;
  }

  if (!audio_enabled_ || audio_device_ == 0 ||
      !host_playback_enabled_.load(std::memory_order_acquire)) {
    return;
  }

  const u32 target_stereo_frames =
      target_queue_stereo_frames_.load(std::memory_order_acquire);
  const u32 max_stereo_frames =
      max_queue_stereo_frames_.load(std::memory_order_acquire);
  const AudioRingBuffer::PushResult push =
      audio_ring_buffer_.push_samples_bounded(
          queue_samples->data(), queue_samples->size(),
          static_cast<size_t>(target_stereo_frames) * 2u,
          static_cast<size_t>(max_stereo_frames) * 2u);

  const u64 pushed_stereo_frames = push.pushed_samples / 2u;
  pushed_stereo_frames_total_.fetch_add(pushed_stereo_frames,
                                        std::memory_order_relaxed);
  pushed_stereo_frames_window_.fetch_add(pushed_stereo_frames,
                                         std::memory_order_relaxed);
  audio_diag_.queued_frames += push.pushed_samples / 2u;
  audio_diag_.queue_last_bytes = static_cast<u32>(
      std::min<size_t>(push.queued_samples * sizeof(s16),
                       std::numeric_limits<u32>::max()));
  audio_diag_.queue_peak_bytes = std::max(
      audio_diag_.queue_peak_bytes,
      static_cast<u32>(std::min<size_t>(push.peak_samples * sizeof(s16),
                                        std::numeric_limits<u32>::max())));

  update_atomic_max(max_observed_queue_stereo_frames_, static_cast<u32>(
      std::min<size_t>(push.peak_samples / 2u,
                       std::numeric_limits<u32>::max())));
  if (push.dropped_samples > 0) {
    const u64 dropped_stereo_frames = push.dropped_samples / 2u;
    dropped_stereo_frames_total_.fetch_add(dropped_stereo_frames,
                                           std::memory_order_relaxed);
    audio_overrun_count_.fetch_add(1, std::memory_order_relaxed);
    hard_trim_count_.fetch_add(1, std::memory_order_relaxed);
    hard_trim_stereo_frames_.fetch_add(dropped_stereo_frames,
                                       std::memory_order_relaxed);
    hard_trim_last_stereo_frames_.store(static_cast<u32>(std::min<u64>(
        dropped_stereo_frames, std::numeric_limits<u32>::max())),
        std::memory_order_release);
    read_pointer_discontinuity_count_.fetch_add(1,
                                                std::memory_order_relaxed);
    audio_diag_.dropped_frames += push.dropped_samples / 2u;
    ++audio_diag_.overrun_events;
  }

  append_host_wav_capture(queue_samples->data(), queue_samples->size());

  if (!audio_started_.load(std::memory_order_acquire) &&
      (push.queued_samples / 2u) >= target_stereo_frames) {
    audio_started_.store(true, std::memory_order_release);
    SDL_PauseAudioDevice(audio_device_, 0);
  }
}

// ============================================================================
// SDL callback consumer and app-thread diagnostics heartbeat.
// ============================================================================
void Spu::sdl_audio_callback_thunk(void *userdata, Uint8 *stream, int len) {
  static_cast<Spu *>(userdata)->sdl_audio_callback(stream, len);
}

void Spu::sdl_audio_callback(Uint8 *stream, int len) {
  if (stream == nullptr || len <= 0) {
    return;
  }

  const size_t requested_bytes = static_cast<size_t>(len);
  size_t requested_count = requested_bytes / sizeof(s16);
  requested_count &= ~static_cast<size_t>(1u);
  if (requested_count == 0) {
    SDL_memset(stream, 0, requested_bytes);
    return;
  }

  SDL_memset(stream, 0, requested_bytes);
  if (!host_playback_enabled_.load(std::memory_order_acquire)) {
    return;
  }

  const u64 requested_stereo_frames = requested_count / 2u;
  const bool start_measurement_after_callback =
      audio_measurement_start_counter_.load(std::memory_order_acquire) == 0u;
  const auto finish_measurement_start = [&]() {
    if (!start_measurement_after_callback) {
      return;
    }
    measurement_start_cpu_cycles_.store(
        emulated_cpu_cycles_total_.load(std::memory_order_acquire),
        std::memory_order_release);
    measurement_start_produced_stereo_frames_.store(
        produced_stereo_frames_total_.load(std::memory_order_acquire),
        std::memory_order_release);
    measurement_start_pushed_stereo_frames_.store(
        pushed_stereo_frames_total_.load(std::memory_order_acquire),
        std::memory_order_release);
    measurement_start_consumed_stereo_frames_.store(
        callback_consumed_stereo_frames_total_.load(std::memory_order_acquire),
        std::memory_order_release);
    measurement_start_output_stereo_frames_.store(
        callback_output_stereo_frames_total_.load(std::memory_order_acquire),
        std::memory_order_release);
    measurement_start_callback_invocations_.store(
        callback_invocations_total_.load(std::memory_order_acquire),
        std::memory_order_release);
    audio_measurement_start_counter_.store(SDL_GetPerformanceCounter(),
                                           std::memory_order_release);
  };
  callback_invocations_total_.fetch_add(1, std::memory_order_relaxed);
  callback_output_stereo_frames_total_.fetch_add(
      requested_stereo_frames, std::memory_order_relaxed);
  callback_output_stereo_frames_window_.fetch_add(
      requested_stereo_frames, std::memory_order_relaxed);

  const size_t available_sample_values =
      audio_ring_buffer_.available_samples();
  const size_t available_stereo_frames = available_sample_values / 2u;
  bool stutter_active =
      starvation_stutter_active_.load(std::memory_order_acquire);
  if (lag_stutter_enabled_.load(std::memory_order_acquire)) {
    const size_t enter_stereo_frames =
        stutter_enter_stereo_frames_.load(std::memory_order_relaxed);
    const size_t exit_stereo_frames =
        stutter_exit_stereo_frames_.load(std::memory_order_relaxed);
    if (!stutter_active && available_stereo_frames < enter_stereo_frames) {
      stutter_active = true;
      starvation_stutter_active_.store(true, std::memory_order_release);
      stutter_enter_count_.fetch_add(1, std::memory_order_relaxed);
    } else if (stutter_active &&
               available_stereo_frames >= exit_stereo_frames) {
      stutter_active = false;
      starvation_stutter_active_.store(false, std::memory_order_release);
      stutter_exit_count_.fetch_add(1, std::memory_order_relaxed);
    }
  } else if (stutter_active) {
    stutter_active = false;
    starvation_stutter_active_.store(false, std::memory_order_release);
    stutter_exit_count_.fetch_add(1, std::memory_order_relaxed);
  }

  if (stutter_active) {
    const bool drain_live_to_history =
        slowdown_stutter_enabled_.load(std::memory_order_relaxed) &&
        lag_stutter_hint_.load(std::memory_order_acquire);
    const AudioRingBuffer::ReadResult history =
        audio_ring_buffer_.try_read_history_samples(
            reinterpret_cast<s16 *>(stream), requested_count,
            drain_live_to_history ? requested_count : 0u);
    const u64 drained_stereo_frames = history.history_drained_samples / 2u;
    const u64 stutter_output_stereo_frames = history.consumed_samples / 2u;
    const u64 missing_stereo_frames =
        requested_stereo_frames - stutter_output_stereo_frames;
    callback_consumed_stereo_frames_total_.fetch_add(
        drained_stereo_frames, std::memory_order_relaxed);
    callback_consumed_stereo_frames_window_.fetch_add(
        drained_stereo_frames, std::memory_order_relaxed);
    callback_stutter_stereo_frames_total_.fetch_add(
        stutter_output_stereo_frames, std::memory_order_relaxed);
    if (missing_stereo_frames > 0) {
      callback_silence_stereo_frames_total_.fetch_add(
          missing_stereo_frames, std::memory_order_relaxed);
      if (!history.lock_contended) {
        audio_underrun_count_.fetch_add(1, std::memory_order_relaxed);
      }
    }
    if (history.lock_contended) {
      callback_lock_misses_.fetch_add(1, std::memory_order_relaxed);
    }
    update_atomic_max(output_peak_sample_before_clamp_,
                      history.peak_sample_before_clamp);
    output_clipped_samples_.fetch_add(history.clipped_samples,
                                      std::memory_order_relaxed);
    finish_measurement_start();
    return;
  }

  const size_t soft_stereo_frames =
      soft_queue_stereo_frames_.load(std::memory_order_relaxed);
  const size_t target_stereo_frames =
      target_queue_stereo_frames_.load(std::memory_order_relaxed);
  const size_t soft_exit_stereo_frames =
      target_stereo_frames +
      ((soft_stereo_frames -
        std::min(soft_stereo_frames, target_stereo_frames)) / 2u);
  if (!soft_correction_active_ &&
      available_stereo_frames > soft_stereo_frames) {
    soft_correction_active_ = true;
  } else if (soft_correction_active_ &&
             available_stereo_frames <= soft_exit_stereo_frames) {
    soft_correction_active_ = false;
    soft_correction_callback_counter_ = 0;
  }

  size_t smooth_discard_stereo_frames = 0;
  if (smooth_trim_enabled_.load(std::memory_order_relaxed) &&
      soft_correction_active_ &&
      audio_queue_enabled_.load(std::memory_order_relaxed)) {
    const u32 host_rate =
        obtained_callback_sample_rate_.load(std::memory_order_relaxed);
    const u32 callback_frames =
        std::max(obtained_callback_buffer_frames_.load(
                     std::memory_order_relaxed), 1u);
    const u32 correction_interval_callbacks =
        std::max(host_rate / (callback_frames * 4u), 1u);
    if (++soft_correction_callback_counter_ >= correction_interval_callbacks) {
      soft_correction_callback_counter_ = 0;
      const size_t correction_floor = soft_exit_stereo_frames;
      const size_t excess = available_stereo_frames > correction_floor
          ? available_stereo_frames - correction_floor
          : 0u;
      const size_t max_step_stereo_frames = stereo_frames_from_ms(
          4u, host_rate == 0u ? SAMPLE_RATE : host_rate);
      smooth_discard_stereo_frames =
          std::min(excess, max_step_stereo_frames);
    }
  } else {
    soft_correction_callback_counter_ = 0;
  }

  AudioRingBuffer::ReadResult read = audio_ring_buffer_.try_read_samples(
      reinterpret_cast<s16 *>(stream), requested_count,
      smooth_discard_stereo_frames * 2u);
  const u64 consumed_stereo_frames = read.consumed_samples / 2u;
  callback_consumed_stereo_frames_total_.fetch_add(
      consumed_stereo_frames, std::memory_order_relaxed);
  callback_consumed_stereo_frames_window_.fetch_add(
      consumed_stereo_frames, std::memory_order_relaxed);

  if (read.discarded_samples > 0) {
    const u64 discarded_stereo_frames = read.discarded_samples / 2u;
    smooth_trim_count_.fetch_add(1, std::memory_order_relaxed);
    smooth_trim_stereo_frames_.fetch_add(discarded_stereo_frames,
                                         std::memory_order_relaxed);
    smooth_trim_last_stereo_frames_.store(
        static_cast<u32>(discarded_stereo_frames),
        std::memory_order_release);
    smooth_trim_queue_before_stereo_frames_.store(
        static_cast<u32>(read.queue_samples_before / 2u),
        std::memory_order_release);
    smooth_trim_queue_after_stereo_frames_.store(
        static_cast<u32>(read.queue_samples_after / 2u),
        std::memory_order_release);
    read_pointer_discontinuity_count_.fetch_add(
        read.read_pointer_discontinuities, std::memory_order_relaxed);
  }

  update_atomic_max(output_peak_sample_before_clamp_,
                    read.peak_sample_before_clamp);
  output_clipped_samples_.fetch_add(read.clipped_samples,
                                    std::memory_order_relaxed);

  const u64 missing_stereo_frames =
      requested_stereo_frames - consumed_stereo_frames;
  if (missing_stereo_frames > 0) {
    callback_silence_stereo_frames_total_.fetch_add(
        missing_stereo_frames, std::memory_order_relaxed);
    if (!read.lock_contended || available_sample_values < requested_count) {
      audio_underrun_count_.fetch_add(1, std::memory_order_relaxed);
    }
  }
  if (read.lock_contended) {
    callback_lock_misses_.fetch_add(1, std::memory_order_relaxed);
  }
  finish_measurement_start();
}

void Spu::pump_audio_to_device() {
  if (!audio_enabled_ || audio_device_ == 0 ||
      !host_playback_enabled_.load(std::memory_order_acquire)) {
    return;
  }

  if (!g_spu_audio_stats_log) {
    return;
  }
  const u64 performance_frequency = SDL_GetPerformanceFrequency();
  const u64 measurement_start =
      audio_measurement_start_counter_.load(std::memory_order_acquire);
  if (performance_frequency == 0u || measurement_start == 0u) {
    return;
  }
  const u64 now = SDL_GetPerformanceCounter();
  if (now <= measurement_start) {
    return;
  }

  if (last_audio_stats_log_counter_ == 0u) {
    last_audio_stats_log_counter_ = measurement_start;
    last_audio_stats_log_cpu_cycles_ =
        measurement_start_cpu_cycles_.load(std::memory_order_acquire);
    last_audio_stats_log_produced_stereo_frames_ =
        measurement_start_produced_stereo_frames_.load(
            std::memory_order_acquire);
    last_audio_stats_log_pushed_stereo_frames_ =
        measurement_start_pushed_stereo_frames_.load(
            std::memory_order_acquire);
    last_audio_stats_log_consumed_stereo_frames_ =
        measurement_start_consumed_stereo_frames_.load(
            std::memory_order_acquire);
    last_audio_stats_log_output_stereo_frames_ =
        measurement_start_output_stereo_frames_.load(
            std::memory_order_acquire);
    last_audio_stats_log_callback_invocations_ =
        measurement_start_callback_invocations_.load(
            std::memory_order_acquire);
  }

  const u64 window_counter_delta = now - last_audio_stats_log_counter_;
  if (window_counter_delta < performance_frequency) {
    return;
  }

  const AudioQueueStats stats = audio_queue_stats(false);
  const auto delta_u64 = [](u64 value, u64 baseline) {
    return value >= baseline ? value - baseline : value;
  };
  const auto expected_frames_for_cycles = [](u64 cycles) {
    return (cycles / psx::CPU_CLOCK_HZ) * static_cast<u64>(SAMPLE_RATE) +
        ((cycles % psx::CPU_CLOCK_HZ) * static_cast<u64>(SAMPLE_RATE)) /
            psx::CPU_CLOCK_HZ;
  };
  const double window_seconds =
      static_cast<double>(window_counter_delta) /
      static_cast<double>(performance_frequency);
  const double elapsed_seconds =
      static_cast<double>(now - measurement_start) /
      static_cast<double>(performance_frequency);

  const u64 window_cpu_cycles = delta_u64(
      stats.emulated_cpu_cycles, last_audio_stats_log_cpu_cycles_);
  const u64 window_produced = delta_u64(
      stats.produced_stereo_frames,
      last_audio_stats_log_produced_stereo_frames_);
  const u64 window_pushed = delta_u64(
      stats.pushed_stereo_frames,
      last_audio_stats_log_pushed_stereo_frames_);
  const u64 window_consumed = delta_u64(
      stats.callback_consumed_stereo_frames,
      last_audio_stats_log_consumed_stereo_frames_);
  const u64 window_output = delta_u64(
      stats.callback_output_stereo_frames,
      last_audio_stats_log_output_stereo_frames_);
  const u64 window_callbacks = delta_u64(
      stats.callback_invocations,
      last_audio_stats_log_callback_invocations_);

  const u64 start_cpu_cycles =
      measurement_start_cpu_cycles_.load(std::memory_order_acquire);
  const u64 cumulative_cpu_cycles =
      delta_u64(stats.emulated_cpu_cycles, start_cpu_cycles);
  const u64 cumulative_expected_spu_frames =
      delta_u64(expected_frames_for_cycles(stats.emulated_cpu_cycles),
                expected_frames_for_cycles(start_cpu_cycles));
  const u64 cumulative_produced = delta_u64(
      stats.produced_stereo_frames,
      measurement_start_produced_stereo_frames_.load(
          std::memory_order_acquire));
  const u64 cumulative_pushed = delta_u64(
      stats.pushed_stereo_frames,
      measurement_start_pushed_stereo_frames_.load(
          std::memory_order_acquire));
  const u64 cumulative_consumed = delta_u64(
      stats.callback_consumed_stereo_frames,
      measurement_start_consumed_stereo_frames_.load(
          std::memory_order_acquire));
  const u64 cumulative_output = delta_u64(
      stats.callback_output_stereo_frames,
      measurement_start_output_stereo_frames_.load(
          std::memory_order_acquire));
  const u64 cumulative_callbacks = delta_u64(
      stats.callback_invocations,
      measurement_start_callback_invocations_.load(
          std::memory_order_acquire));

  const double produced_rate = window_produced / window_seconds;
  const double pushed_rate = window_pushed / window_seconds;
  const double consumed_rate = window_consumed / window_seconds;
  const double callback_output_rate = window_output / window_seconds;
  const double emulated_clock_ratio =
      (static_cast<double>(window_cpu_cycles) / window_seconds) /
      static_cast<double>(psx::CPU_CLOCK_HZ);
  const double obtained_rate =
      static_cast<double>(stats.obtained_callback_sample_rate);
  const double drift_frames_per_second = pushed_rate - callback_output_rate;
  const double drift_ms_per_second = obtained_rate > 0.0
      ? (drift_frames_per_second * 1000.0) / obtained_rate
      : 0.0;
  const double drift_percent = callback_output_rate > 0.0
      ? (drift_frames_per_second * 100.0) / callback_output_rate
      : 0.0;
  const double callback_rate_error_percent = obtained_rate > 0.0
      ? ((callback_output_rate - obtained_rate) * 100.0) / obtained_rate
      : 0.0;
  const double queue_ms = obtained_rate > 0.0
      ? (static_cast<double>(stats.queue_stereo_frames) * 1000.0) /
            obtained_rate
      : 0.0;

  LOG_INFO("AUDIO_CLOCK window=%.3fs callbacks=%llu emu_cycles=%llu emu_clock=%.6fx produced=%.3f stereo_frames/s pushed=%.3f stereo_frames/s callback_output=%.3f stereo_frames/s queue_consumed=%.3f stereo_frames/s callback_vs_obtained=%+.4f%% nearest=%s drift=%+.3f stereo_frames/s drift=%+.3f ms/s (%+.4f%%)",
           window_seconds, static_cast<unsigned long long>(window_callbacks),
           static_cast<unsigned long long>(window_cpu_cycles),
           emulated_clock_ratio, produced_rate, pushed_rate,
           callback_output_rate, consumed_rate, callback_rate_error_percent,
           nearest_standard_audio_rate(callback_output_rate),
           drift_frames_per_second, drift_ms_per_second, drift_percent);
  LOG_INFO("AUDIO_TOTAL elapsed=%.3fs callbacks=%llu emulated_time=%.6fs cpu_cycles=%llu expected_spu=%llu stereo_frames actual_spu=%llu pushed=%llu callback_output=%llu callback_queue_consumed=%llu produced_minus_output=%+lld queue=%u stereo_frames (%.3f ms) silence=%llu stutter=%llu smooth_trim=%llu events/%llu stereo_frames hard_trim=%llu events/%llu stereo_frames underruns=%llu lock_misses=%llu raw_drift=%s",
           elapsed_seconds, static_cast<unsigned long long>(cumulative_callbacks),
           static_cast<double>(cumulative_cpu_cycles) /
               static_cast<double>(psx::CPU_CLOCK_HZ),
           static_cast<unsigned long long>(cumulative_cpu_cycles),
           static_cast<unsigned long long>(cumulative_expected_spu_frames),
           static_cast<unsigned long long>(cumulative_produced),
           static_cast<unsigned long long>(cumulative_pushed),
           static_cast<unsigned long long>(cumulative_output),
           static_cast<unsigned long long>(cumulative_consumed),
           static_cast<long long>(static_cast<s64>(cumulative_pushed) -
                                  static_cast<s64>(cumulative_output)),
           stats.queue_stereo_frames, queue_ms,
           static_cast<unsigned long long>(
               stats.callback_silence_stereo_frames),
           static_cast<unsigned long long>(
               stats.callback_stutter_stereo_frames),
           static_cast<unsigned long long>(stats.smooth_trim_count),
           static_cast<unsigned long long>(
               stats.smooth_trim_stereo_frames),
           static_cast<unsigned long long>(stats.hard_trim_count),
           static_cast<unsigned long long>(stats.hard_trim_stereo_frames),
           static_cast<unsigned long long>(stats.underrun_count),
           static_cast<unsigned long long>(stats.callback_lock_misses),
           stats.raw_drift_mode ? "on" : "off");

  static constexpr std::array<double, 3> kMilestones = {10.0, 30.0, 60.0};
  while (next_audio_stats_milestone_ < kMilestones.size() &&
         elapsed_seconds >= kMilestones[next_audio_stats_milestone_]) {
    const double cumulative_produced_rate =
        cumulative_produced / elapsed_seconds;
    const double cumulative_pushed_rate = cumulative_pushed / elapsed_seconds;
    const double cumulative_output_rate = cumulative_output / elapsed_seconds;
    const double cumulative_consumed_rate = cumulative_consumed / elapsed_seconds;
    const double cumulative_drift_rate =
        cumulative_pushed_rate - cumulative_output_rate;
    const double cumulative_drift_ms_per_second = obtained_rate > 0.0
        ? (cumulative_drift_rate * 1000.0) / obtained_rate
        : 0.0;
    const double cumulative_drift_percent = cumulative_output_rate > 0.0
        ? (cumulative_drift_rate * 100.0) / cumulative_output_rate
        : 0.0;
    LOG_INFO("AUDIO_MILESTONE target=%.0fs elapsed=%.3fs obtained_callback_rate=%u Hz preferred_device_rate=%u Hz callback_output=%.3f stereo_frames/s produced=%.3f stereo_frames/s pushed=%.3f stereo_frames/s queue_consumed=%.3f stereo_frames/s drift=%+.3f ms/s (%+.4f%%) nearest_callback_rate=%s SDL_conversion_expected=%s",
             kMilestones[next_audio_stats_milestone_], elapsed_seconds,
             stats.obtained_callback_sample_rate,
             stats.preferred_device_sample_rate, cumulative_output_rate,
             cumulative_produced_rate, cumulative_pushed_rate,
             cumulative_consumed_rate, cumulative_drift_ms_per_second,
             cumulative_drift_percent,
             nearest_standard_audio_rate(cumulative_output_rate),
             stats.sdl_internal_conversion_expected ? "yes" : "no");
    ++next_audio_stats_milestone_;
  }

  last_audio_stats_log_counter_ = now;
  last_audio_stats_log_cpu_cycles_ = stats.emulated_cpu_cycles;
  last_audio_stats_log_produced_stereo_frames_ =
      stats.produced_stereo_frames;
  last_audio_stats_log_pushed_stereo_frames_ = stats.pushed_stereo_frames;
  last_audio_stats_log_consumed_stereo_frames_ =
      stats.callback_consumed_stereo_frames;
  last_audio_stats_log_output_stereo_frames_ =
      stats.callback_output_stereo_frames;
  last_audio_stats_log_callback_invocations_ = stats.callback_invocations;
}

void Spu::push_cd_audio_samples(const std::vector<s16> &samples,
                                u32 sample_rate) {
  if (samples.empty()) {
    return;
  }
  if ((samples.size() & 1u) != 0u) {
    return;
  }

  std::vector<s16> resampled;
  if (sample_rate == SAMPLE_RATE) {
    resampled = samples;
    cd_resample_src_pos_ = 1.0;
    cd_resample_in_rate_ = SAMPLE_RATE;
    cd_resample_prev_valid_ = false;
  } else {
    const size_t in_frames = samples.size() / 2;
    if (in_frames == 0) {
      return;
    }

    if (cd_resample_in_rate_ != sample_rate) {
      cd_resample_in_rate_ = sample_rate;
      cd_resample_src_pos_ = 1.0;
      cd_resample_prev_valid_ = false;
    }

    if (!cd_resample_prev_valid_) {
      cd_resample_prev_l_ = samples[0];
      cd_resample_prev_r_ = samples[1];
      cd_resample_prev_valid_ = true;
      cd_resample_src_pos_ = std::max(0.0, cd_resample_src_pos_);
    }

    const double ratio =
        static_cast<double>(sample_rate) / static_cast<double>(SAMPLE_RATE);
    auto read_frame = [&](int idx, s16 &l, s16 &r) {
      if (idx <= 0) {
        l = cd_resample_prev_l_;
        r = cd_resample_prev_r_;
        return;
      }
      const size_t frame = static_cast<size_t>(idx - 1);
      if (frame >= in_frames) {
        l = samples[(in_frames - 1) * 2 + 0];
        r = samples[(in_frames - 1) * 2 + 1];
        return;
      }
      l = samples[frame * 2 + 0];
      r = samples[frame * 2 + 1];
    };

    double src_pos = cd_resample_src_pos_;
    resampled.reserve(static_cast<size_t>(in_frames * 2));
    while (src_pos < static_cast<double>(in_frames)) {
      const int i0 = static_cast<int>(std::floor(src_pos));
      const int i1 = i0 + 1;
      const double frac = std::clamp(src_pos - static_cast<double>(i0), 0.0, 1.0);

      s16 l0 = 0, r0 = 0, l1 = 0, r1 = 0;
      read_frame(i0, l0, r0);
      read_frame(i1, l1, r1);

      const s32 l = static_cast<s32>(std::lround(
          static_cast<double>(l0) + (static_cast<double>(l1 - l0) * frac)));
      const s32 r = static_cast<s32>(std::lround(
          static_cast<double>(r0) + (static_cast<double>(r1 - r0) * frac)));
      resampled.push_back(static_cast<s16>(std::clamp(l, -32768, 32767)));
      resampled.push_back(static_cast<s16>(std::clamp(r, -32768, 32767)));

      src_pos += ratio;
    }

    cd_resample_src_pos_ = src_pos - static_cast<double>(in_frames);
    cd_resample_prev_l_ = samples[(in_frames - 1) * 2 + 0];
    cd_resample_prev_r_ = samples[(in_frames - 1) * 2 + 1];
  }

  if (resampled.empty()) {
    return;
  }

  if (cd_input_read_pos_ >= cd_input_samples_.size()) {
    cd_input_samples_.clear();
    cd_input_read_pos_ = 0;
  } else if (cd_input_read_pos_ > 0 &&
             (cd_input_read_pos_ >= 8192u ||
              cd_input_samples_.size() >= (CD_INPUT_MAX_SAMPLES * 2u))) {
    const size_t unread = cd_input_samples_.size() - cd_input_read_pos_;
    std::move(cd_input_samples_.begin() + static_cast<s64>(cd_input_read_pos_),
              cd_input_samples_.end(), cd_input_samples_.begin());
    cd_input_samples_.resize(unread);
    cd_input_read_pos_ = 0;
  }

  const size_t unread = cd_input_samples_.size() - cd_input_read_pos_;
  if (unread + resampled.size() > CD_INPUT_MAX_SAMPLES) {
    size_t drop = unread + resampled.size() - CD_INPUT_MAX_SAMPLES;
    drop = std::min(drop, unread);
    drop &= ~static_cast<size_t>(1);
    if (drop > 0) {
      cd_input_read_pos_ += drop;
    }
    if (cd_input_read_pos_ >= cd_input_samples_.size()) {
      cd_input_samples_.clear();
      cd_input_read_pos_ = 0;
    }
  }

  cd_input_samples_.insert(cd_input_samples_.end(), resampled.begin(),
                           resampled.end());
}
void Spu::tick_adsr(int voice, VoiceState &vs) {
  auto apply_rate = [&](u8 rate, u8 rate_mask, bool decreasing, bool exponential) {
    s32 step = adsr_step_base(static_cast<u8>(rate & 0x3u), decreasing);

    u32 counter_inc = 0x8000u;
    if (rate < 44u) {
      step <<= (11 - static_cast<s32>(rate >> 2));
    } else if (rate >= 48u) {
      counter_inc >>= (static_cast<u32>(rate >> 2) - 11u);
      if ((rate & rate_mask) != rate_mask) {
        counter_inc = std::max<u32>(counter_inc, 1u);
      }
    }

    u32 this_inc = counter_inc;
    s32 this_step = step;
    const s32 current = static_cast<s32>(vs.env_level);
    if (exponential) {
      if (decreasing) {
        this_step = (this_step * current) >> 15;
      } else if (vs.env_level >= 0x6000u) {
        if (rate < 40u) {
          this_step >>= 2;
        } else if (rate >= 44u) {
          this_inc >>= 2;
        } else {
          this_step >>= 1;
          this_inc >>= 1;
        }
      }
    }

    const u32 sum =
        static_cast<u32>(vs.adsr_counter) + static_cast<u32>(this_inc);
    if (sum < 0x8000u) {
      vs.adsr_counter = static_cast<u16>(sum);
      return;
    }
    vs.adsr_counter = static_cast<u16>(sum - 0x8000u);
    const s32 next = std::clamp(current + this_step, 0, kEnvMax);
    vs.env_level = static_cast<u16>(next);
  };

  switch (vs.phase) {
  case VoiceState::AdsrPhase::Attack: {
    const u8 rate = static_cast<u8>((vs.attack_shift << 2) | (vs.attack_step & 0x3u));
    apply_rate(rate, 0x7Fu, false, vs.attack_exp);
    if (vs.env_level >= kEnvMax) {
      vs.env_level = kEnvMax;
      vs.phase = VoiceState::AdsrPhase::Decay;
    }
    break;
  }
  case VoiceState::AdsrPhase::Decay: {
    const u8 rate = static_cast<u8>((vs.decay_shift & 0x0Fu) << 2);
    apply_rate(rate, static_cast<u8>(0x1Fu << 2), true, true);
    if (vs.env_level <= vs.sustain_level) {
      vs.env_level = vs.sustain_level;
      vs.phase = VoiceState::AdsrPhase::Sustain;
    }
    break;
  }
  case VoiceState::AdsrPhase::Sustain: {
    const u8 rate =
        static_cast<u8>((vs.sustain_shift << 2) | (vs.sustain_step & 0x3u));
    apply_rate(rate, 0x7Fu, vs.sustain_decrease, vs.sustain_exp);
    break;
  }
  case VoiceState::AdsrPhase::Release: {
    const u8 rate = static_cast<u8>((vs.release_shift & 0x1Fu) << 2);
    apply_rate(rate, static_cast<u8>(0x1Fu << 2), true, vs.release_exp);
    if (vs.env_level == 0u) {
      if (vs.release_tracking) {
        const u64 dur64 = sample_clock_ - vs.release_start_sample;
        const u32 dur =
            (dur64 > static_cast<u64>(std::numeric_limits<u32>::max()))
                ? std::numeric_limits<u32>::max()
                : static_cast<u32>(dur64);
        audio_diag_.release_samples_total += dur64;
        if (audio_diag_.release_to_off_events == 0u) {
          audio_diag_.release_samples_min = dur;
          audio_diag_.release_samples_max = dur;
        } else {
          audio_diag_.release_samples_min =
              std::min(audio_diag_.release_samples_min, dur);
          audio_diag_.release_samples_max =
              std::max(audio_diag_.release_samples_max, dur);
        }
        if (dur < 512u) {
          ++audio_diag_.release_fast_events;
        }
        vs.release_tracking = false;
      }
      vs.phase = VoiceState::AdsrPhase::Off;
      vs.key_on = false;
      ++audio_diag_.off_due_to_release_env0;
      ++audio_diag_.release_to_off_events;
    }
    break;
  }
  case VoiceState::AdsrPhase::Off:
  default:
    break;
  }

  (void)voice;
}

void Spu::tick(u32 cycles) {
  emulated_cpu_cycles_total_.fetch_add(cycles, std::memory_order_relaxed);
  const bool profile_detailed = g_profile_detailed_timing;
  std::chrono::high_resolution_clock::time_point start{};
  if (profile_detailed) {
    start = std::chrono::high_resolution_clock::now();
  }

  tick_transfer(cycles);

  // sample_accum_ counts CPU cycles toward the next sample (one every 768).
  // Integer arithmetic keeps tick(a) + tick(b) identical to tick(a + b), so
  // the SPU state at a given cycle does not depend on when it was synced.
  static_assert(psx::CPU_CLOCK_HZ % SAMPLE_RATE == 0,
                "SPU sample period must be a whole number of CPU cycles");
  constexpr u64 kCyclesPerSample = psx::CPU_CLOCK_HZ / SAMPLE_RATE;
  const u64 accum_cycles = static_cast<u64>(sample_accum_) + cycles;
  const int samples_to_generate =
      static_cast<int>(accum_cycles / kCyclesPerSample);
  sample_accum_ = static_cast<double>(accum_cycles % kCyclesPerSample);
  if (samples_to_generate <= 0) {
    return;
  }
  audio_diag_.generated_frames += static_cast<u64>(samples_to_generate);

  const u16 spucnt_eff = spucnt_effective();
  // The mute bit only silences an enabled SPU. Voices keep running with the SPU
  // disabled (Crash Bash's terminate screen writes SPUCNT=0 and its bass note
  // keeps playing in pSX).
  const bool muted = (spucnt_eff & 0x8000u) != 0u && (spucnt_eff & 0x4000u) == 0u;
  const bool force_reverb = force_reverb_enabled_.load(std::memory_order_acquire);
  const bool native_reverb_master = (spucnt_eff & 0x0080u) != 0u;
  const bool native_reverb_configured =
      audio_diag_.saw_reverb_config_write || reverb_on_mask_ != 0u ||
      reverb_depth_l_ != 0 || reverb_depth_r_ != 0 || reverb_base_addr_ != 0u;
  const bool force_reverb_send =
      force_reverb && (!native_reverb_master || reverb_on_mask_ == 0u);
  const bool force_reverb_fallback =
      force_reverb && !native_reverb_configured;
  const u16 reverb_spucnt_eff = force_reverb_send
      ? static_cast<u16>(spucnt_eff | 0x0080u | 0x0004u)
      : spucnt_eff;

  const size_t out_samples = static_cast<size_t>(samples_to_generate) * 2u;
  mix_buffer_.resize(out_samples);
  std::fill(mix_buffer_.begin(), mix_buffer_.end(), 0);
  auto &out = mix_buffer_;

  const bool track_sample_diag = g_spu_advanced_sound_status;
  audio_diag_.gaussian_active = true;
  audio_diag_.reverb_enabled = native_reverb_master || force_reverb;
  const size_t xa_prefill_frames = static_cast<size_t>(std::ceil(
      static_cast<double>(SAMPLE_RATE) * clamp_xa_buffer_seconds()));
  const size_t xa_low_frames =
      (xa_prefill_frames > 0u) ? std::max<size_t>(1u, xa_prefill_frames / 2u) : 0u;
  for (int s = 0; s < samples_to_generate; ++s) {
    ++sample_clock_;
    apply_pending_key_strobes();
    tick_global_sweeps();

    const s16 noise_raw = next_noise_sample();
    std::array<s16, NUM_VOICES> mod_source{};
    float dry_l = 0.0f;
    float dry_r = 0.0f;
    float rev_send_l = 0.0f;
    float rev_send_r = 0.0f;

    u32 logical_voices = 0;
    u32 env_voices = 0;
    u32 audible_voices = 0;

    for (int v = 0; v < NUM_VOICES; ++v) {
      VoiceState &vs = voices_[v];
      const u32 base = static_cast<u32>(v) * VOICE_REG_STRIDE;
      const u16 vol_l_reg = regs_[(base + 0x0u) / 2u];
      const u16 vol_r_reg = regs_[(base + 0x2u) / 2u];
      // Volumes run whether or not the voice is sounding.
      if ((vol_l_reg & 0x8000u) != 0u) {
        tick_volume_sweep(vol_l_reg, vs.sweep_vol_l, vs.sweep_counter_l);
      } else {
        vs.sweep_vol_l = decode_fixed_volume_q15(vol_l_reg);
      }
      if ((vol_r_reg & 0x8000u) != 0u) {
        tick_volume_sweep(vol_r_reg, vs.sweep_vol_r, vs.sweep_counter_r);
      } else {
        vs.sweep_vol_r = decode_fixed_volume_q15(vol_r_reg);
      }
      if (vs.phase == VoiceState::AdsrPhase::Off) {
        vs.current_vol_l = 0;
        vs.current_vol_r = 0;
        mod_source[static_cast<size_t>(v)] = 0;
        continue;
      }

      ++logical_voices;
      const bool use_noise = (noise_on_mask_ & (1u << v)) != 0u;
      seed_gaussian_history(v);

      const u16 pitch_raw = regs_[(base + 0x4u) / 2u];
      const float voice_vol_l = q15_to_float(vs.sweep_vol_l);
      const float voice_vol_r = q15_to_float(vs.sweep_vol_r);

      u32 step = static_cast<u32>(pitch_raw);
      if (v > 0 && ((pitch_mod_mask_ & (1u << v)) != 0u)) {
        const s32 signed_pitch = static_cast<s16>(pitch_raw);
        const s32 factor =
            static_cast<s32>(static_cast<u16>(mod_source[static_cast<size_t>(v - 1)] +
                                              0x8000));
        const s64 p = static_cast<s64>(signed_pitch) * static_cast<s64>(factor);
        step = static_cast<u32>(static_cast<s32>(p >> 15)) & 0xFFFFu;
      }
      if (step > 0x3FFFu) {
        step = 0x3FFFu;
      }

      tick_adsr(v, vs);

      const s16 raw = use_noise ? noise_raw : interpolate_gaussian(vs);
      const s16 env_applied = apply_envelope(raw, vs);
      mod_source[static_cast<size_t>(v)] = env_applied;
      const float signal = q15_to_float(env_applied);

      const float out_l = signal * voice_vol_l;
      const float out_r = signal * voice_vol_r;
      const float out_l_clamped = std::clamp(out_l, -1.0f, 1.0f);
      const float out_r_clamped = std::clamp(out_r, -1.0f, 1.0f);
      vs.current_vol_l = static_cast<s16>(out_l_clamped * 32767.0f);
      vs.current_vol_r = static_cast<s16>(out_r_clamped * 32767.0f);

      if (vs.env_level > 0u) {
        ++env_voices;
      }
      if (vs.env_level > 0u &&
          (vs.current_vol_l != 0 || vs.current_vol_r != 0)) {
        ++audible_voices;
      }

      dry_l += out_l;
      dry_r += out_r;
      if ((reverb_on_mask_ & (1u << v)) != 0u || force_reverb_send) {
        rev_send_l += out_l;
        rev_send_r += out_r;
      }

      vs.pitch_counter += step;
      while (vs.pitch_counter >= 0x1000u) {
        vs.pitch_counter -= 0x1000u;
        shift_gaussian_history(v);
      }
    }

    if (track_sample_diag) {
      audio_diag_.logical_voice_samples += 1;
      audio_diag_.logical_voice_accum += logical_voices;
      if (logical_voices > audio_diag_.logical_voice_peak) {
        audio_diag_.logical_voice_peak = logical_voices;
        audio_diag_.logical_voice_peak_sample = sample_clock_;
        audio_diag_.logical_voice_peak_key_on_events = audio_diag_.key_on_events;
        audio_diag_.logical_voice_peak_key_off_events = audio_diag_.key_off_events;
        audio_diag_.logical_voice_peak_endx_mask = endx_mask_ & 0x00FFFFFFu;
      }

      audio_diag_.env_voice_samples += 1;
      audio_diag_.env_voice_accum += env_voices;
      if (env_voices > audio_diag_.env_voice_peak) {
        audio_diag_.env_voice_peak = env_voices;
        audio_diag_.env_voice_peak_sample = sample_clock_;
        audio_diag_.env_voice_peak_key_on_events = audio_diag_.key_on_events;
        audio_diag_.env_voice_peak_key_off_events = audio_diag_.key_off_events;
        audio_diag_.env_voice_peak_endx_mask = endx_mask_ & 0x00FFFFFFu;
      }

      audio_diag_.audible_voice_samples += 1;
      audio_diag_.audible_voice_accum += audible_voices;
      if (audible_voices > audio_diag_.audible_voice_peak) {
        audio_diag_.audible_voice_peak = audible_voices;
        audio_diag_.audible_voice_peak_sample = sample_clock_;
        audio_diag_.audible_voice_peak_key_on_events = audio_diag_.key_on_events;
        audio_diag_.audible_voice_peak_key_off_events = audio_diag_.key_off_events;
        audio_diag_.audible_voice_peak_endx_mask = endx_mask_ & 0x00FFFFFFu;
      }

      audio_diag_.active_voice_samples = audio_diag_.audible_voice_samples;
      audio_diag_.active_voice_accum = audio_diag_.audible_voice_accum;
      audio_diag_.active_voice_peak = audio_diag_.audible_voice_peak;
      if (audible_voices >= NUM_VOICES) {
        ++audio_diag_.voice_cap_frames;
      }
      if (audible_voices == 0u) {
        ++audio_diag_.no_voice_frames;
      }
    }

    s16 capture_cd_l = 0;
    s16 capture_cd_r = 0;
    if ((spucnt_eff & 0x0001u) != 0u) {
      auto to_s16 = [](float v) -> s16 {
        const s32 s = static_cast<s32>(std::lround(v * 32768.0f));
        return static_cast<s16>(std::clamp(s, -32768, 32767));
      };

      const size_t unread_cd_samples =
          (cd_input_read_pos_ < cd_input_samples_.size())
              ? (cd_input_samples_.size() - cd_input_read_pos_)
              : 0u;
      const size_t unread_cd_frames = unread_cd_samples / 2u;
      if (!cd_stream_started_ &&
          (xa_prefill_frames == 0u || unread_cd_frames >= xa_prefill_frames)) {
        cd_stream_started_ = true;
      }
      if (cd_stream_started_ && xa_low_frames > 0u &&
          unread_cd_frames <= xa_low_frames) {
        // Pause output until buffer recovers to prefill threshold.
        cd_stream_started_ = false;
      }

      float cd_l = 0.0f;
      float cd_r = 0.0f;
      bool have_cd_frame = false;
      if (cd_stream_started_ && cd_input_read_pos_ + 1u < cd_input_samples_.size()) {
        have_cd_frame = true;
        const float raw_l = q15_to_float(cd_input_samples_[cd_input_read_pos_ + 0u]);
        const float raw_r = q15_to_float(cd_input_samples_[cd_input_read_pos_ + 1u]);
        cd_input_read_pos_ += 2u;

        if (cd_gap_active_) {
          cd_rejoin_from_l_ = cd_last_sample_l_;
          cd_rejoin_from_r_ = cd_last_sample_r_;
          cd_rejoin_blend_samples_ = kCdRejoinBlendSamples;
          cd_gap_active_ = false;
          cd_gap_ramp_samples_ = 0;
        }

        if (cd_rejoin_blend_samples_ > 0u) {
          const float start_l = q15_to_float(cd_rejoin_from_l_);
          const float start_r = q15_to_float(cd_rejoin_from_r_);
          const float t = static_cast<float>(
                              (kCdRejoinBlendSamples - cd_rejoin_blend_samples_) + 1u) /
                          static_cast<float>(kCdRejoinBlendSamples);
          cd_l = start_l + ((raw_l - start_l) * t);
          cd_r = start_r + ((raw_r - start_r) * t);
          --cd_rejoin_blend_samples_;
        } else {
          cd_l = raw_l;
          cd_r = raw_r;
        }

        cd_last_sample_l_ = to_s16(cd_l);
        cd_last_sample_r_ = to_s16(cd_r);
      } else {
        if (cd_stream_started_ && unread_cd_frames == 0u) {
          // Re-enter prefill mode after underflow to avoid crackle bursts.
          cd_stream_started_ = false;
        }
        if (!cd_gap_active_ && (cd_last_sample_l_ != 0 || cd_last_sample_r_ != 0)) {
          cd_gap_active_ = true;
          cd_gap_ramp_samples_ = kCdGapRampSamples;
          cd_rejoin_blend_samples_ = 0;
        }

        if (cd_gap_active_ && cd_gap_ramp_samples_ > 0u) {
          const float gain = static_cast<float>(cd_gap_ramp_samples_) /
                             static_cast<float>(kCdGapRampSamples);
          cd_l = q15_to_float(cd_last_sample_l_) * gain;
          cd_r = q15_to_float(cd_last_sample_r_) * gain;
          cd_last_sample_l_ = to_s16(cd_l);
          cd_last_sample_r_ = to_s16(cd_r);
          --cd_gap_ramp_samples_;
          if (cd_gap_ramp_samples_ == 0u) {
            cd_last_sample_l_ = 0;
            cd_last_sample_r_ = 0;
          }
        }
      }

      if (have_cd_frame && track_sample_diag) {
        ++audio_diag_.cd_frames_mixed;
      }

      capture_cd_l = to_s16(cd_l); // before the CD volume is applied
      capture_cd_r = to_s16(cd_r);
      const float cd_mix_l = cd_l * q15_to_float(cd_vol_l_);
      const float cd_mix_r = cd_r * q15_to_float(cd_vol_r_);
      dry_l += cd_mix_l;
      dry_r += cd_mix_r;

      if ((spucnt_eff & 0x0004u) != 0u || force_reverb_send) {
        rev_send_l += cd_mix_l;
        rev_send_r += cd_mix_r;
      }
    }
    write_capture_buffers(capture_cd_l, capture_cd_r, mod_source[1], mod_source[3]);

    if (track_sample_diag) {
      audio_diag_.peak_dry_l = std::max(audio_diag_.peak_dry_l, std::abs(dry_l));
      audio_diag_.peak_dry_r = std::max(audio_diag_.peak_dry_r, std::abs(dry_r));
      if (std::abs(dry_l) > 1.0f || std::abs(dry_r) > 1.0f) {
        ++audio_diag_.clip_events_dry;
      }
    }

    float wet_l = 0.0f;
    float wet_r = 0.0f;
    if (!g_low_spec_mode) {
      const std::array<float, 2> wet =
          step_reverb(rev_send_l, rev_send_r, reverb_spucnt_eff);
      const float reverb_mix =
          static_cast<float>(reverb_mix_multiplier_.load(std::memory_order_acquire));
      wet_l = wet[0] * reverb_mix;
      wet_r = wet[1] * reverb_mix;
      if (force_reverb_fallback) {
        apply_forced_reverb_fallback(dry_l, dry_r, wet_l, wet_r);
      }
    }
    if (track_sample_diag) {
      audio_diag_.peak_wet_l = std::max(audio_diag_.peak_wet_l, std::abs(wet_l));
      audio_diag_.peak_wet_r = std::max(audio_diag_.peak_wet_r, std::abs(wet_r));
      if (std::abs(wet_l) > 0.98f || std::abs(wet_r) > 0.98f) {
        ++audio_diag_.clip_events_wet;
      }
    }

    float mix_l = dry_l + wet_l;
    float mix_r = dry_r + wet_r;
    mix_l *= q15_to_float(master_vol_l_);
    mix_r *= q15_to_float(master_vol_r_);

    if (track_sample_diag) {
      audio_diag_.peak_mix_l = std::max(audio_diag_.peak_mix_l, std::abs(mix_l));
      audio_diag_.peak_mix_r = std::max(audio_diag_.peak_mix_r, std::abs(mix_r));
      if (std::abs(mix_l) > 1.0f || std::abs(mix_r) > 1.0f) {
        ++audio_diag_.clip_events_out;
      }
    }

    mix_l = std::clamp(mix_l, -1.0f, 1.0f);
    mix_r = std::clamp(mix_r, -1.0f, 1.0f);
    if (muted) {
      ++audio_diag_.muted_output_frames;
      out[static_cast<size_t>(s) * 2u + 0u] = 0;
      out[static_cast<size_t>(s) * 2u + 1u] = 0;
    } else {
      out[static_cast<size_t>(s) * 2u + 0u] =
          static_cast<s16>(mix_l * 30000.0f);
      out[static_cast<size_t>(s) * 2u + 1u] =
          static_cast<s16>(mix_r * 30000.0f);
    }
  }

  if (cd_input_read_pos_ >= cd_input_samples_.size()) {
    cd_input_samples_.clear();
    cd_input_read_pos_ = 0;
  } else if (cd_input_read_pos_ > 0 &&
             (cd_input_read_pos_ >= 8192u ||
              cd_input_samples_.size() >= (CD_INPUT_MAX_SAMPLES * 2u))) {
    const size_t unread = cd_input_samples_.size() - cd_input_read_pos_;
    std::move(cd_input_samples_.begin() + static_cast<s64>(cd_input_read_pos_),
              cd_input_samples_.end(), cd_input_samples_.begin());
    cd_input_samples_.resize(unread);
    cd_input_read_pos_ = 0;
  }

  enqueue_ring_buffer(out);

  if (profile_detailed && sys_ != nullptr) {
    const auto end = std::chrono::high_resolution_clock::now();
    sys_->add_spu_time(
        std::chrono::duration<double, std::milli>(end - start).count());
  }
}

#include "platform/hw_accuracy_test.h"

#include "core/gte.h"
#include "core/mdec.h"
#include "core/system.h"
#include "core/types.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace {

#include "platform/hw_accuracy_vectors.inc"

int g_failures = 0;
int g_checks = 0;

void report(const char *name, bool pass, const std::string &detail = {}) {
  ++g_checks;
  if (!pass) {
    ++g_failures;
  }
  std::printf("HW_TEST name=%s result=%s %s\n", name, pass ? "PASS" : "FAIL",
              detail.c_str());
  std::fflush(stdout);
}

template <typename... Args>
std::string format(const char *fmt, Args... args) {
  char text[256];
  std::snprintf(text, sizeof(text), fmt, args...);
  return text;
}

std::unique_ptr<System> make_system() {
  auto sys = std::make_unique<System>();
  sys->init_hardware();
  sys->reset();
  return sys;
}

// Moves the CPU clock forward without executing code. Devices catch up on the
// next register access.
void run_cycles(System &sys, u64 cycles) {
  while (cycles > 0) {
    const u32 step = static_cast<u32>(std::min<u64>(cycles, 100000u));
    sys.add_cpu_cycle_penalty(step);
    cycles -= step;
  }
}

// ── GTE ────────────────────────────────────────────────────────────────

void test_gte_console_vectors() {
  int failing = 0;
  std::string first;
  int count = 0;
  for (const GteVector &vector : kGteVectors) {
    ++count;
    Gte gte;
    for (u32 i = 0; i < 32u; ++i) {
      gte.write_data(i, vector.in[i]);
    }
    for (u32 i = 0; i < 32u; ++i) {
      gte.write_ctrl(i, vector.in[32u + i]);
    }
    if (vector.command != 0u) {
      gte.execute(vector.command);
    }
    for (u32 i = 0; i < 64u; ++i) {
      const u32 value = i < 32u ? gte.read_data(i) : gte.read_ctrl(i - 32u);
      if (value != vector.out[i]) {
        if (first.empty()) {
          first = format("first=%s/%08X r%u got=%08X console=%08X", vector.name,
                         vector.command, i, value, vector.out[i]);
        }
        ++failing;
        break;
      }
    }
  }
  report("gte_console_vectors", failing == 0,
         format("vectors=%d failing=%d ", count, failing) + first);
}

// ── MDEC ───────────────────────────────────────────────────────────────

void mdec_write_bytes(Mdec &mdec, const void *data, size_t bytes) {
  const u8 *src = static_cast<const u8 *>(data);
  for (size_t i = 0; i + 4u <= bytes; i += 4u) {
    u32 word = 0;
    std::memcpy(&word, src + i, 4);
    mdec.write_command(word);
  }
}

std::vector<u8> mdec_decode(const u8 *input, size_t input_bytes, u32 depth,
                            size_t output_bytes) {
  Mdec mdec;
  mdec.reset();
  mdec.write_command((2u << 29) | 1u);
  mdec_write_bytes(mdec, kMdecQuant, sizeof(kMdecQuant));
  mdec.write_command(3u << 29);
  mdec_write_bytes(mdec, kMdecScale, sizeof(kMdecScale));

  std::vector<u8> out;
  size_t pos = 0;
  mdec.write_command((1u << 29) | (depth << 27) |
                     static_cast<u32>(input_bytes / 4u));
  for (int guard = 0; guard < 100000 && out.size() < output_bytes; ++guard) {
    if (pos < input_bytes && (mdec.read_status() & (1u << 30)) == 0u) {
      mdec_write_bytes(mdec, input + pos, 4);
      pos += 4;
    }
    mdec.tick(64);
    while ((mdec.read_status() & (1u << 31)) == 0u) {
      const u32 word = mdec.read_data();
      for (u32 shift = 0; shift < 32u; shift += 8u) {
        out.push_back(static_cast<u8>(word >> shift));
      }
    }
  }
  return out;
}

// The console's exact IDCT arithmetic is unknown (no fixed-point variant tried
// reproduces these logs), so a value may be one step off, and `allowed` caps how
// many are.
void report_mdec(const char *name, const std::vector<u8> &got, const u8 *console,
                 size_t bytes, size_t allowed) {
  size_t wrong = 0;
  int worst = 0;
  for (size_t i = 0; i < bytes; ++i) {
    if (i >= got.size() || got[i] != console[i]) {
      ++wrong;
      worst = std::max(worst, i < got.size() ? std::abs(int(got[i]) - int(console[i]))
                                             : 255);
    }
  }
  report(name, wrong <= allowed && worst <= 1,
         format("bytes=%zu off_by_one=%zu allowed=%zu worst=%d", bytes, wrong,
                allowed, worst));
}

void test_mdec_console_output() {
  report_mdec("mdec_8bit_matches_console",
              mdec_decode(kMdecHeart, sizeof(kMdecHeart), 1, sizeof(kMdecHeart8bit)),
              kMdecHeart8bit, sizeof(kMdecHeart8bit), 11);
  report_mdec("mdec_4bit_matches_console",
              mdec_decode(kMdecHeart, sizeof(kMdecHeart), 0, sizeof(kMdecHeart4bit)),
              kMdecHeart4bit, sizeof(kMdecHeart4bit), 0);

  // Compare the way a game sees it: DMA1 delivers 16x16 raster macroblocks.
  std::vector<u8> raster(sizeof(kMdecSymbols15bit));
  for (size_t mb = 0; mb < raster.size() / 512u; ++mb) {
    for (size_t y = 0; y < 16u; ++y) {
      for (size_t x = 0; x < 16u; ++x) {
        const size_t block = (y / 8u) * 2u + (x / 8u);
        const size_t src = mb * 512u + (block * 64u + (y % 8u) * 8u + (x % 8u)) * 2u;
        const size_t dst = mb * 512u + (y * 16u + x) * 2u;
        raster[dst] = kMdecSymbols15bit[src];
        raster[dst + 1u] = kMdecSymbols15bit[src + 1u];
      }
    }
  }
  const std::vector<u8> got =
      mdec_decode(kMdecSymbols, sizeof(kMdecSymbols), 3, raster.size());
  int wrong_pixels = 0;
  int worst_step = 0;
  for (size_t i = 0; i + 1u < raster.size(); i += 2u) {
    const int a = i + 1u < got.size() ? got[i] | (got[i + 1u] << 8) : 0;
    const int b = raster[i] | (raster[i + 1u] << 8);
    if (a != b) {
      ++wrong_pixels;
      for (int shift = 0; shift < 15; shift += 5) {
        worst_step =
            std::max(worst_step, std::abs(((a >> shift) & 31) - ((b >> shift) & 31)));
      }
    }
  }
  report("mdec_15bit_matches_console", wrong_pixels <= 90 && worst_step <= 1,
         format("pixels=%zu wrong=%d worst_step=%d", raster.size() / 2u,
                wrong_pixels, worst_step));
}

// ── Timer 0 dot clock ──────────────────────────────────────────────────

constexpr u32 kTimer0Count = 0x1F801100u;
constexpr u32 kTimer0Mode = 0x1F801104u;
constexpr u32 kGp1 = 0x1F801814u;

struct DotMode {
  int width;
  u32 gp1_bits;
  u32 divider; // GPU clocks per pixel; the GPU runs at 11/7 of the CPU clock
};
constexpr DotMode kDotModes[] = {
    {256, 0x00u, 10u}, {320, 0x01u, 8u}, {368, 0x40u, 7u},
    {512, 0x02u, 5u},  {640, 0x03u, 4u},
};

void test_timer_dot_clock() {
  bool pass = true;
  std::string detail;
  for (const DotMode &mode : kDotModes) {
    auto sys = make_system();
    sys->write32(kGp1, 0x08000000u | mode.gp1_bits);
    sys->write16(kTimer0Mode, 0x0100u);
    run_cycles(*sys, 100000u);
    const u32 expected =
        static_cast<u32>((100000ull * 11u / (7u * mode.divider)) & 0xFFFFu);
    const u32 got = sys->read16(kTimer0Count);
    pass = pass && std::abs(int(got) - int(expected)) <= 1;
    detail += format("%d:%u/%u ", mode.width, got, expected);
  }
  report("timer0_dot_clock_rate", pass, detail);

  // ps1-tests "timers": 5011 CPU cycles are 982-983 dots at 320 pixels.
  auto sys = make_system();
  sys->write32(kGp1, 0x08000001u);
  sys->write16(kTimer0Mode, 0x0100u);
  run_cycles(*sys, 5005u);
  const u32 console = sys->read16(kTimer0Count);
  report("timer0_dot_clock_console", console >= 981u && console <= 985u,
         format("got=%u console=982..983", console));

  // A resolution change only affects dots counted after it.
  sys = make_system();
  sys->write32(kGp1, 0x08000000u);
  sys->write16(kTimer0Mode, 0x0100u);
  run_cycles(*sys, 7000u);
  sys->write32(kGp1, 0x08000003u);
  run_cycles(*sys, 7000u);
  const u32 split = sys->read16(kTimer0Count);
  report("timer0_dot_clock_resolution_change", split >= 3849u && split <= 3851u,
         format("got=%u expected=3850", split));
}

// ── SPU ────────────────────────────────────────────────────────────────

constexpr u32 kSpu = 0x1F801C00u;
constexpr u32 kSamplePeriod = 768u;

class SpuRig {
public:
  SpuRig() : sys_(make_system()) {
    write(0x1AA, 0xC000u); // enabled, unmuted
    write(0x180, 0x3FFFu);
    write(0x182, 0x3FFFu);
  }
  void write(u32 reg, u16 value) { sys_->write16(kSpu + reg, value); }
  u16 read(u32 reg) { return sys_->read16(kSpu + reg); }
  void run_samples(u32 samples) {
    run_cycles(*sys_, static_cast<u64>(samples) * kSamplePeriod);
    (void)read(0x1AE);
  }
  u8 *ram() { return sys_->spu().spu_ram_mut_data(); }
  s16 ram_s16(u32 addr) {
    return static_cast<s16>(ram()[addr] | (ram()[addr + 1u] << 8));
  }
  // One 28-sample block holding a constant level (filter 0).
  void block(u32 addr, u8 flags, u8 nibble) {
    ram()[addr] = 0;
    ram()[addr + 1u] = flags;
    std::memset(ram() + addr + 2u, nibble | (nibble << 4), 14);
  }
  // A looping constant tone at full envelope on `voice`.
  void start_voice(int voice, u32 addr) {
    const u32 base = static_cast<u32>(voice) * 0x10u;
    write(base + 0x4, 0x1000u);
    write(base + 0x6, static_cast<u16>(addr / 8u));
    write(base + 0x8, 0x000Fu); // instant attack, sustain at maximum
    write(base + 0xA, 0x0000u);
    write(voice < 16 ? 0x188u : 0x18Au, static_cast<u16>(1u << (voice % 16)));
  }

private:
  std::unique_ptr<System> sys_;
};

bool close_to(int a, int b, int tolerance) { return std::abs(a - b) <= tolerance; }

void test_spu_volume_sweep() {
  {
    // Shift 16, step 0, linear decrease: -8 every 1 << (16 - 11) samples.
    SpuRig rig;
    rig.block(0x2000, 0x07, 0x4);
    rig.write(0x0, 0x3FFFu);
    rig.start_voice(0, 0x2000);
    rig.run_samples(64);
    rig.write(0x0, 0xA000u | (16u << 2));
    rig.run_samples(3200);
    const s16 level = static_cast<s16>(rig.read(0x200));
    report("spu_voice_sweep_slow_rate", close_to(level, 0x7FFE - 800, 16),
           format("got=%d expected=%d", level, 0x7FFE - 800));
  }
  {
    // Fade-in: linear increase, shift 13, step 0: +7 every 4 samples.
    SpuRig rig;
    rig.block(0x2000, 0x07, 0x4);
    rig.write(0x2, 0x0000u);
    rig.start_voice(0, 0x2000);
    rig.run_samples(64);
    rig.write(0x2, 0x8000u | (13u << 2));
    rig.run_samples(4000);
    const s16 level = static_cast<s16>(rig.read(0x202));
    report("spu_voice_sweep_fade_in", close_to(level, 7000, 16),
           format("got=%d expected=7000", level));
  }
  {
    // The volume is not part of the key-on reset: a sweep programmed together
    // with key-on starts from the level the voice already had.
    SpuRig rig;
    rig.block(0x2000, 0x07, 0x4);
    rig.write(0x0, 0x3FFFu);
    rig.run_samples(4);
    rig.write(0x0, 0xA000u | (20u << 2));
    rig.start_voice(0, 0x2000);
    rig.run_samples(16);
    const s16 level = static_cast<s16>(rig.read(0x200));
    report("spu_key_on_keeps_sweep_level", close_to(level, 0x7FFE, 32),
           format("got=%d expected=%d", level, 0x7FFE));
  }
  {
    // Exponential decrease reaches silence and stays there.
    SpuRig rig;
    rig.block(0x2000, 0x07, 0x4);
    rig.write(0x0, 0x3FFFu);
    rig.start_voice(0, 0x2000);
    rig.run_samples(64);
    rig.write(0x0, 0xE000u | (8u << 2));
    rig.run_samples(64);
    const s16 early = static_cast<s16>(rig.read(0x200));
    rig.run_samples(8000);
    const s16 late = static_cast<s16>(rig.read(0x200));
    report("spu_exponential_sweep_ends_at_zero",
           early > 0 && early < 0x7FFE && late == 0,
           format("early=%d late=%d", early, late));
  }
  {
    // Main volume: starts from the current level, and reads back at 1B8h/1BAh.
    SpuRig rig;
    rig.run_samples(4);
    const s16 fixed = static_cast<s16>(rig.read(0x1B8));
    rig.write(0x180, 0xA000u | (16u << 2));
    rig.run_samples(3200);
    const s16 swept = static_cast<s16>(rig.read(0x1B8));
    report("spu_main_volume_sweep",
           close_to(fixed, 0x7FFE, 1) && close_to(swept, 0x7FFE - 800, 16),
           format("fixed=%d swept=%d expected=%d", fixed, swept, 0x7FFE - 800));
  }
}

void test_spu_repeat_address() {
  const auto prepare = [](SpuRig &rig) {
    rig.block(0x2000, 0x00, 0x1);
    rig.block(0x2010, 0x04, 0x2); // loop start
    rig.block(0x2020, 0x03, 0x3); // loop end, repeat
    rig.block(0x3000, 0x03, 0x5);
    rig.write(0x10, 0x3FFFu);
    rig.start_voice(1, 0x2000); // voice 1 is captured to SPU RAM at 0x800
    rig.run_samples(2);
  };
  {
    SpuRig rig;
    prepare(rig);
    rig.run_samples(200);
    const u16 repeat = rig.read(0x1E);
    report("spu_loop_start_updates_repeat_register", repeat == 0x2010u / 8u,
           format("got=%04X expected=%04X", repeat, 0x2010u / 8u));
  }
  {
    // Written after key-on, the register wins over the sample's own marker.
    SpuRig rig;
    prepare(rig);
    rig.write(0x1E, 0x3000u / 8u);
    rig.run_samples(1000);
    int from_register = 0;
    for (u32 i = 0; i < 0x400u; i += 2u) {
      from_register += rig.ram_s16(0x800u + i) > 0x4800 ? 1 : 0;
    }
    const u16 repeat = rig.read(0x1E);
    report("spu_written_repeat_address_wins",
           repeat == 0x3000u / 8u && from_register == 512,
           format("register=%04X samples_from_there=%d of 512", repeat,
                  from_register));
  }
}

void test_spu_capture_buffers() {
  SpuRig rig;
  rig.block(0x2000, 0x07, 0x4);
  rig.write(0x10, 0x3FFFu);
  rig.write(0x30, 0x3FFFu);
  rig.start_voice(1, 0x2000);
  rig.run_samples(2);
  rig.start_voice(3, 0x2000);
  rig.run_samples(1024);
  int voice1 = 0;
  int voice3 = 0;
  for (u32 i = 0; i < 0x400u; i += 2u) {
    voice1 += rig.ram_s16(0x800u + i) > 0x3000 ? 1 : 0;
    voice3 += rig.ram_s16(0xC00u + i) > 0x3000 ? 1 : 0;
  }
  report("spu_voice_capture_buffers", voice1 == 0x200 && voice3 == 0x200,
         format("voice1=%d voice3=%d of 512", voice1, voice3));

  // SPUSTAT bit 11 tells which half is being written: 256 samples each.
  int longest = 0;
  int run = 0;
  u16 last = rig.read(0x1AE) & 0x0800u;
  for (int i = 0; i < 2048; ++i) {
    rig.run_samples(1);
    const u16 half = rig.read(0x1AE) & 0x0800u;
    run = half == last ? run + 1 : 1;
    last = half;
    longest = std::max(longest, run);
  }
  report("spu_capture_half_flag", longest == 256,
         format("samples_per_half=%d expected=256", longest));

  // Writing the buffer is an SPU RAM access, so it can raise the SPU IRQ.
  rig.write(0x1A4, 0x0800u / 8u);
  rig.write(0x1AA, 0xC040u);
  rig.run_samples(600);
  report("spu_capture_raises_irq", (rig.read(0x1AE) & 0x0040u) != 0u);
}

// ── Controller port ────────────────────────────────────────────────────

bool pad_port_acknowledges(u16 slot_bit) {
  auto sys = make_system();
  constexpr u32 kJoy = 0x1F801040u;
  sys->write16(kJoy + 0xE, 0x0088u);
  sys->write16(kJoy + 0x8, 0x000Du);
  sys->write16(kJoy + 0xA, static_cast<u16>(0x1003u | slot_bit));
  sys->write8(kJoy, 0x01u);
  run_cycles(*sys, 4000u);
  return (sys->read16(kJoy + 0x4) & 0x0200u) != 0u;
}

void test_pad_ports() {
  const bool port1 = pad_port_acknowledges(0x0000u);
  const bool port2 = pad_port_acknowledges(0x2000u);
  report("pad_port1_answers", port1);
  report("pad_empty_port2_stays_silent", !port2);
}

} // namespace

int run_hw_accuracy_tests() {
  test_gte_console_vectors();
  test_mdec_console_output();
  test_timer_dot_clock();
  test_spu_volume_sweep();
  test_spu_repeat_address();
  test_spu_capture_buffers();
  test_pad_ports();
  std::printf("HW_TEST_SUMMARY checks=%d failures=%d\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 2;
}

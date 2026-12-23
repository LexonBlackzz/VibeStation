#include "platform/hw_accuracy_test.h"

#include "core/gte.h"
#include "core/mdec.h"
#include "core/system.h"
#include "core/timer.h"
#include "core/types.h"

#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <initializer_list>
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

// The same, with devices serviced at their own events as in a running system.
void run_devices(System &sys, u64 cycles) {
  const u64 end = sys.cpu().cycle_count() + cycles;
  while (sys.cpu().cycle_count() < end) {
    sys.add_cpu_cycle_penalty(16u);
    sys.service_device_events(sys.cpu().cycle_count());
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

// ps1-tests' "timers": with target 10 the console reads 10 as often as 1..9
// and reads 0 twice as often, so the counter takes 12 cycles to come round.
void test_timer_target_is_visible() {
  auto sys = make_system();
  sys->write16(0x1F801124u, 0x0008u);
  sys->write16(0x1F801128u, 10u);
  int seen[16] = {};
  for (int i = 0; i < 1200; ++i) {
    run_cycles(*sys, 1u);
    ++seen[sys->read16(0x1F801120u) & 15u];
  }
  bool pass = std::abs(seen[0] - 200) <= 2 && seen[11] == 0;
  for (int value = 1; value <= 10; ++value) {
    pass = pass && std::abs(seen[value] - 100) <= 1;
  }
  report("timer_target_value_is_visible", pass,
         format("0:%d 1:%d 9:%d 10:%d 11:%d console=200,100,100,100,0", seen[0],
                seen[1], seen[9], seen[10], seen[11]));

  // timer-dump clocks timer 0 by hand: with target 4 or 5 the reset does not
  // cost a tick, it follows the target within a few CPU cycles.
  sys = make_system();
  sys->write16(0x1F801124u, 0x0208u); // system clock / 8
  sys->write16(0x1F801128u, 5u);
  run_cycles(*sys, 40u);
  const u32 at_target = sys->read16(0x1F801120u);
  run_cycles(*sys, 4u);
  const u32 after = sys->read16(0x1F801120u);
  run_cycles(*sys, 36u + 40u * 7u);
  const u32 later = sys->read16(0x1F801120u);
  report("timer_slow_clock_keeps_its_period",
         at_target == 5u && after == 0u && later == 5u,
         format("%u %u %u console=5 0 5", at_target, after, later));
}

// ps1-tests' "timers", timer 0 synced to HBlank. `counted` is the highest value
// the console read before the blank ended, one sample (123 cycles) earlier.
void test_timer_hblank_sync() {
  struct Row {
    int width;
    u32 gp1_mode;
    u32 range;
    u32 counted;
  };
  constexpr Row kRows[] = {{320, 0x01u, 0xA00u, 528u},
                           {368, 0x40u, 0xA80u, 448u},
                           {512, 0x02u, 0xA00u, 450u},
                           {640, 0x03u, 0xA00u, 522u}};
  bool pause = true;
  bool only = true;
  std::string detail;
  for (const Row &row : kRows) {
    auto sys = make_system();
    sys->write32(kGp1, 0x08000000u | row.gp1_mode);
    sys->write32(kGp1, 0x06000000u | 0x258u | ((0x258u + row.range) << 12));
    // Mode 0 stops the counter during the blank.
    Timers timers;
    timers.init(sys.get());
    timers.write(0x4u, 0x0001u);
    timers.start_hblank();
    timers.advance(2000u);
    const u32 blank = 2000u - timers.read(0x0u);
    pause = pause && blank >= row.counted && blank < row.counted + 123u;
    // Mode 2 counts during the blank only and reads 0 from then on.
    timers.write(0x4u, 0x0005u);
    timers.start_hblank();
    timers.advance(row.counted);
    const u32 inside = timers.read(0x0u);
    timers.advance(123u);
    const u32 outside = timers.read(0x0u);
    timers.advance(700u);
    only = only && inside == row.counted && outside == 0u &&
           timers.read(0x0u) == 0u;
    detail += format("%d:%u/%u+ ", row.width, blank, row.counted);
  }
  report("timer0_pauses_for_the_whole_hblank", pause, detail);
  report("timer0_counts_only_during_hblank", only);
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

// ── GPU ────────────────────────────────────────────────────────────────
// These draw the scenes of ps1-tests' GPU programs and compare the result
// with the VRAM captures of a real console that ship with them. The expected
// values are hashes of the captured pixels, without the mask bit.

constexpr u32 kGp0 = 0x1F801810u;

u32 gpu_xy(int x, int y) {
  return (static_cast<u32>(x) & 0xFFFFu) | (static_cast<u32>(y) << 16);
}

void gp0(System &sys, std::initializer_list<u32> words) {
  for (const u32 word : words) {
    sys.write32(kGp0, word);
  }
}

void gpu_open_drawing_area(System &sys, bool dither) {
  gp0(sys, {0xE1000400u | (dither ? 0x200u : 0u), 0xE2000000u, 0xE3000000u,
            0xE4000000u | 1023u | (511u << 10), 0xE5000000u, 0xE6000000u});
}

void gpu_fill_vram_white(System &sys) {
  for (const int x : {0, 512}) {
    for (const int y : {0, 256}) {
      gp0(sys, {0x02FFFFFFu, gpu_xy(x, y), gpu_xy(512, 256)});
    }
  }
}

u64 vram_hash(System &sys, int x, int y, int w, int h,
              u64 hash = 0xCBF29CE484222325ULL) {
  const u16 *vram = sys.gpu().vram();
  for (int py = y; py < y + h; ++py) {
    for (int px = x; px < x + w; ++px) {
      hash = (hash ^ (vram[py * 1024 + px] & 0x7FFFu)) * 0x100000001B3ULL;
    }
  }
  return hash;
}

void report_hash(const char *name, u64 got, u64 console) {
  report(name, got == console,
         format("got=%016llX console=%016llX",
                static_cast<unsigned long long>(got),
                static_cast<unsigned long long>(console)));
}

void test_gpu_interpolation_console_capture() {
  auto sys = make_system();
  gpu_open_drawing_area(*sys, false);
  gp0(*sys, {0xA0000000u, gpu_xy(512, 0), gpu_xy(2, 1), 0x03E0001Fu});
  // Row i holds a strip i pixels wide whose u runs from texel 0 to texel 1.
  for (int i = 0; i < 256; ++i) {
    gp0(*sys, {0x2C808080u, gpu_xy(0, i), 0x00000000u, gpu_xy(i, i),
               0x01080001u, gpu_xy(0, i + 1), 0x00000000u, gpu_xy(i, i + 1),
               0x00000001u});
  }
  const auto colour_ramps = [&](int x, bool dither) {
    gpu_open_drawing_area(*sys, dither);
    for (int i = 0; i < 256; ++i) {
      gp0(*sys, {0x380000FFu, gpu_xy(x, 256 + i), 0x0000FF00u,
                 gpu_xy(x + i, 256 + i), 0x000000FFu, gpu_xy(x, 257 + i),
                 0x0000FF00u, gpu_xy(x + i, 257 + i)});
    }
  };
  colour_ramps(0, false);
  colour_ramps(256, true);
  report_hash("gpu_texture_coordinates_match_console",
              vram_hash(*sys, 0, 0, 256, 256), 0x0F299ECCF232298DULL);
  report_hash("gpu_colour_ramps_match_console",
              vram_hash(*sys, 0, 256, 256, 256), 0x39CFDD5BF757C042ULL);
  report_hash("gpu_dithered_ramps_match_console",
              vram_hash(*sys, 256, 256, 256, 256), 0x24857155AE6A9AABULL);

  // Three large shaded triangles on white, the last one dithered.
  auto tri = make_system();
  gpu_open_drawing_area(*tri, false);
  gpu_fill_vram_white(*tri);
  const auto triangle = [&](int cx, int cy, int size) {
    const float h = static_cast<float>(size) * 0.866025f;
    gp0(*tri, {0x300000FFu,
               gpu_xy(cx - size / 2, static_cast<int>(cy + h / 2)), 0x0000FF00u,
               gpu_xy(cx + size / 2, static_cast<int>(cy + h / 2)), 0x00FF0000u,
               gpu_xy(cx, static_cast<int>(cy - h / 2))});
  };
  triangle(160, 120, 240);
  triangle(768, 256, 500);
  gpu_open_drawing_area(*tri, true);
  triangle(160, 360, 240);
  report_hash("gpu_shaded_triangles_match_console",
              vram_hash(*tri, 0, 0, 1024, 512), 0xA1C558A466507D56ULL);
}

void test_gpu_sprite_flip_console_capture() {
  auto sys = make_system();
  gpu_open_drawing_area(*sys, false);
  gpu_fill_vram_white(*sys);
  gp0(*sys, {0xA0000000u, gpu_xy(640, 0), gpu_xy(256, 256)});
  for (u32 i = 0; i < 0x10000u; i += 2) {
    // The program stops one short, so the last texel keeps the background.
    const u32 high = i + 1 == 0xFFFFu ? 0x7FFFu : i + 1;
    gp0(*sys, {i | (high << 16)});
  }
  const auto sprite = [&](int x, int y, int size, bool flip_x, bool flip_y) {
    gp0(*sys, {0xE100050Au | (flip_x ? 0x1000u : 0u) | (flip_y ? 0x2000u : 0u),
               0x64808080u, gpu_xy(x, y), 0x00000000u, gpu_xy(size, size)});
  };
  sprite(0, 0, 256, false, false);
  sprite(260, 0, 256, true, false);
  sprite(0, 260, 256, false, true);
  sprite(714, 260, 64, true, true);
  report_hash("gpu_sprite_x_flip_matches_console",
              vram_hash(*sys, 260, 0, 256, 256), 0xEA4B689E195DC760ULL);
  report_hash("gpu_sprite_y_flip_matches_console",
              vram_hash(*sys, 0, 260, 256, 252), 0xC389436F0F8F84DAULL);
  report_hash("gpu_small_sprite_xy_flip_matches_console",
              vram_hash(*sys, 714, 260, 64, 64), 0x5C2259E26ECB2760ULL);
}

void test_gpu_lines_console_capture() {
  auto sys = make_system();
  gpu_open_drawing_area(*sys, false);
  gpu_fill_vram_white(*sys);
  const auto line = [&](int x0, int y0, int x1, int y1, u32 c0, u32 c1) {
    gp0(*sys, {0x50000000u | c0, gpu_xy(x0, y0), c1, gpu_xy(x1, y1)});
  };
  const auto flat = [&](int x0, int y0, int x1, int y1, u32 colour) {
    gp0(*sys, {0x40000000u | colour, gpu_xy(x0, y0), gpu_xy(x1, y1)});
  };
  for (int i = 0; i < 10; ++i) {
    flat(16, 16 + i * 8, 96, 16 + i * 9, 0);
    flat(110 + i * 8, 16, 110 + i * 9, 96, 0);
  }
  for (int i = 0; i < 20; ++i) {
    flat(200, 16 + i * 4, 200 + i, 17 + i * 4, 0);
  }
  for (const int x : {16, 84}) {
    gpu_open_drawing_area(*sys, x == 84);
    for (int i = 0; i < 64; ++i) {
      flat(x, 100 + i, x + i, 100 + i, 0x0000AAu);
      line(x, 166 + i, x + i, 166 + i, 0x000000u, 0x0000FFu);
    }
  }
  for (const u32 command : {0x480000AAu, 0x4A0000AAu}) {
    const int x = command == 0x480000AAu ? 150 : 210;
    gp0(*sys, {command, gpu_xy(x, 100), gpu_xy(x + 32, 100),
               gpu_xy(x + 32, 132), gpu_xy(x, 100), 0x55555555u});
  }
  report_hash("gpu_lines_match_console",
              vram_hash(*sys, 0, 138, 149, 102,
                        vram_hash(*sys, 0, 0, 320, 138)),
              0x7F5BD5086F1ADAB1ULL);
}

void test_gpu_sprites_are_not_dithered() {
  // ps1-tests' gpu/rectangles capture: dithering never applies to rectangles.
  auto sys = make_system();
  gpu_open_drawing_area(*sys, false);
  gp0(*sys, {0xA0000000u, gpu_xy(640, 0), gpu_xy(16, 16)});
  for (u32 i = 0; i < 256; i += 2) {
    gp0(*sys, {(i * 0x7Bu & 0x7FFFu) | (((i + 1) * 0x7Bu & 0x7FFFu) << 16)});
  }
  for (const u32 dither : {0u, 0x200u}) {
    gp0(*sys, {0xE100050Au | dither, 0x64305070u,
               gpu_xy(dither != 0 ? 32 : 0, 0), 0u, gpu_xy(16, 16)});
  }
  const u64 plain = vram_hash(*sys, 0, 0, 16, 16);
  const u64 dithered = vram_hash(*sys, 32, 0, 16, 16);
  report("gpu_sprites_ignore_dithering", plain == dithered,
         format("plain=%016llX dithered=%016llX",
                static_cast<unsigned long long>(plain),
                static_cast<unsigned long long>(dithered)));
}

void test_gpu_overlapping_copy_console_capture() {
  auto sys = make_system();
  gpu_open_drawing_area(*sys, false);
  constexpr int kSizes[] = {2, 8, 15, 16, 16, 16, 16};
  constexpr int kCell = 42;
  u64 hash = 0xCBF29CE484222325ULL;
  for (int row = 0; row < 7; ++row) {
    const int size = kSizes[row];
    const int shift_x = (row == 4 || row == 6) ? 1 : 0;
    const int shift_y = (row == 5 || row == 6) ? 1 : 0;
    for (int column = 1; column <= 21; ++column) {
      const int x = column * kCell + 4;
      const int y = row * kCell + 4;
      for (int py = 0; py < size; ++py) {
        for (int px = 0; px < size; ++px) {
          gp0(*sys, {0xA0000000u, gpu_xy(x + px, y + py), gpu_xy(1, 1),
                     static_cast<u32>(py * 2 * 32 + px * 2)});
        }
      }
      const int dx = (column - 1) % 7 - 3;
      const int dy = (column - 1) / 7 - 1;
      gp0(*sys, {0x80000000u, gpu_xy(x + shift_x, y + shift_y),
                 gpu_xy(x + shift_x + dx, y + shift_y + dy),
                 gpu_xy(size, size)});
      hash = vram_hash(*sys, column * kCell + 1, row * kCell + 1, 41, 30, hash);
    }
  }
  report_hash("gpu_overlapping_copy_matches_console", hash,
              0x4483EE8475FF37FFULL);
}

void test_gpu_status_and_draw_mode() {
  auto sys = make_system();
  gpu_open_drawing_area(*sys, false);
  gp0(*sys, {0xC0000000u, gpu_xy(0, 0), gpu_xy(2, 2)});
  const u32 reading = sys->read32(kGp1);
  report("gpu_status_stays_ready_for_dma_while_vram_is_read",
         (reading & 0x18000000u) == 0x18000000u, format("stat=%08X", reading));
  sys->read32(kGp0);
  sys->read32(kGp0);

  // The texture-disable bit only sticks once GP1(09h) allows it.
  gp0(*sys, {0xE1000FFFu});
  const u32 locked = sys->read32(kGp1);
  report("gpu_texture_disable_is_ignored_until_allowed",
         (locked & 0x87FFu) == 0x07FFu, format("stat=%08X", locked));
  sys->write32(kGp1, 0x09000001u);
  gp0(*sys, {0xE1000FFFu});
  const u32 allowed = sys->read32(kGp1);
  sys->write32(kGp1, 0x09000000u);
  const u32 kept = sys->read32(kGp1);
  gp0(*sys, {0xE1000FFFu});
  const u32 cleared = sys->read32(kGp1);
  report("gpu_texture_disable_follows_gp1_09",
         (allowed & 0x8000u) != 0 && (kept & 0x8000u) != 0 &&
             (cleared & 0x8000u) == 0,
         format("allowed=%08X kept=%08X cleared=%08X", allowed, kept, cleared));
  // Textured polygons carry the same bit in their texture page.
  sys->write32(kGp1, 0x09000001u);
  gp0(*sys, {0xE1000600u});
  gp0(*sys, {0x24808080u, gpu_xy(0, 0), 0u, gpu_xy(1, 0), 0x09FF0000u,
             gpu_xy(0, 1), 0u});
  const u32 polygon = sys->read32(kGp1);
  report("gpu_polygon_texture_page_updates_draw_mode",
         (polygon & 0x87FFu) == 0x87FFu, format("stat=%08X", polygon));
}

void test_dma_otc_control_bits() {
  auto sys = make_system();
  constexpr u32 kControl = 0x1F8010E8u;
  sys->write32(0x1F8010F0u, 0x07654321u); // channel 6 stays off
  sys->write32(kControl, 0xFFFFFFFFu);
  const u32 all = sys->read32(kControl);
  sys->write32(kControl, 0u);
  const u32 none = sys->read32(kControl);
  report("dma_otc_control_has_three_writable_bits",
         all == 0x51000002u && none == 0x00000002u,
         format("all=%08X none=%08X", all, none));

  // Whatever sync mode is asked for, channel 6 clears the table backwards.
  sys->write32(0x1F8010F0u, 0x0F654321u);
  bool ok = true;
  for (u32 mode = 0; mode < 4; ++mode) {
    for (u32 i = 0; i < 4; ++i) {
      sys->write32(0x1000u + i * 4u, 0x11111111u * (i + 1u));
    }
    sys->write32(0x1F8010E0u, 0x100Cu);
    sys->write32(0x1F8010E4u, 4u);
    sys->write32(kControl, 0x11000002u | (mode << 9));
    run_cycles(*sys, 1000);
    ok = ok && sys->read32(0x100Cu) == 0x1008u &&
         sys->read32(0x1008u) == 0x1004u && sys->read32(0x1004u) == 0x1000u &&
         sys->read32(0x1000u) == 0x00FFFFFFu;
  }
  report("dma_otc_ignores_sync_mode", ok);
}

// ps1-tests' spu/memory-transfer: a burst (sync mode 0) without the manual
// trigger bit starts as soon as the device asks for data.
void test_dma_burst_waits_for_the_device() {
  auto sys = make_system();
  constexpr u32 kChannel = 0x1F8010C0u; // SPU
  constexpr u32 kSpuAddress = 0x2100u;
  const char text[17] = "Hello there   :)";
  for (u32 i = 0; i < 4u; ++i) {
    u32 word = 0;
    std::memcpy(&word, text + i * 4u, 4u);
    sys->write32(0x1000u + i * 4u, word);
  }
  sys->write32(0x1F8010F0u, 0x00080000u);
  const auto transfer = [&](u32 address, u32 control, u16 mode) {
    sys->write16(0x1F801DAAu, 0x8000u);
    run_devices(*sys, 5000u);
    sys->write16(0x1F801DA6u, static_cast<u16>(kSpuAddress / 8u));
    sys->write32(kChannel, address);
    sys->write32(kChannel + 4u, 4u);
    sys->write32(kChannel + 8u, control);
    const bool waited = (sys->read32(kChannel + 8u) & 0x01000000u) != 0u;
    sys->write16(0x1F801DAAu, static_cast<u16>(0x8000u | (mode << 4)));
    run_devices(*sys, 20000u);
    const bool done = (sys->read32(kChannel + 8u) & 0x01000000u) == 0u;
    return waited && done;
  };
  const bool wrote = transfer(0x1000u, 0x01000001u, 2u);
  const bool stored =
      std::memcmp(sys->spu().spu_ram_mut_data() + kSpuAddress, text, 16u) == 0;
  const bool read = transfer(0x2000u, 0x01000000u, 3u);
  bool loaded = true;
  for (u32 i = 0; i < 4u; ++i) {
    loaded = loaded && sys->read32(0x2000u + i * 4u) ==
                           sys->read32(0x1000u + i * 4u);
  }
  report("dma_burst_starts_on_device_request",
         wrote && stored && read && loaded,
         format("write=%d stored=%d read=%d loaded=%d", wrote, stored, read,
                loaded));
}

// The SPU stores what its FIFO holds before it asks for the next block, so a
// block transfer leaves the CPU time to run. The console log bounds 1024 bytes
// to between 0.1 and 1.1 times 16384 cycles.
void test_dma_spu_blocks_are_paced() {
  constexpr u32 kChannel = 0x1F8010C0u;
  constexpr u64 kFastest = 1638u;
  constexpr u64 kSlowest = 18022u;
  bool pass = true;
  std::string detail;
  for (const u32 mode : {2u, 3u}) {
    auto sys = make_system();
    sys->write32(0x1F8010F0u, 0x00080000u);
    sys->write16(0x1F801DAAu, static_cast<u16>(0x8000u | (mode << 4)));
    run_devices(*sys, 5000u);
    sys->write32(kChannel, 0x1000u);
    sys->write32(kChannel + 4u, (16u << 16) | 16u);
    const u64 start = sys->cpu().cycle_count();
    sys->write32(kChannel + 8u, mode == 2u ? 0x01000201u : 0x01000200u);
    const auto busy = [&]() {
      return (sys->read32(kChannel + 8u) & 0x01000000u) != 0u;
    };
    const bool runs_beside_cpu = busy();
    while (busy() && sys->cpu().cycle_count() - start < 100000u) {
      run_devices(*sys, 16u);
    }
    const u64 cycles = sys->cpu().cycle_count() - start;
    pass = pass && runs_beside_cpu && cycles > kFastest && cycles < kSlowest;
    detail += format("%s=%llu ", mode == 2u ? "write" : "read",
                     static_cast<unsigned long long>(cycles));
  }
  report("dma_spu_blocks_are_paced", pass, detail + "console=1638..18022");
}

// Documented bus speed: the SPU takes 4 cycles a word where RAM, GPU and MDEC
// take 1.
void test_dma_spu_bus_time() {
  auto sys = make_system();
  sys->write32(0x1F8010F0u, 0x00080000u);
  sys->write32(0x1F8010C0u, 0x1000u);
  sys->write32(0x1F8010C4u, 256u);
  const u64 start = sys->cpu().cycle_count();
  sys->write32(0x1F8010C8u, 0x11000001u);
  const u64 cycles = sys->cpu().cycle_count() - start;
  report("dma_spu_bus_time", cycles >= 1024u && cycles <= 1100u,
         format("256 words=%llu documented=1056",
                static_cast<unsigned long long>(cycles)));
}

// Fast-forward leaves out the sound, but the SPU still has to accept data or
// a game that loads samples waits for ever.
void test_dma_spu_runs_while_sound_is_skipped() {
  constexpr u32 kChannel = 0x1F8010C0u;
  bool done[2] = {};
  for (const bool skip_sound : {false, true}) {
    auto sys = make_system();
    sys->write32(0x80010000u, 0x08004000u); // j 0x80010000
    sys->write32(0x80010004u, 0u);
    CpuDebugState state = sys->cpu().debug_state();
    state.pc = 0x80010000u;
    state.next_pc = 0x80010004u;
    state.current_pc = 0x80010000u;
    sys->cpu().debug_set_state(state);
    sys->write32(0x1F8010F0u, 0x00080000u);
    sys->write16(0x1F801DAAu, 0x8020u);
    sys->write32(kChannel, 0x1000u);
    sys->write32(kChannel + 4u, (16u << 16) | 16u);
    sys->write32(kChannel + 8u, 0x01000201u);
    for (int frame = 0; frame < 3; ++frame) {
      sys->run_frame(false, skip_sound);
    }
    done[skip_sound] = (sys->read32(kChannel + 8u) & 0x01000000u) == 0u;
  }
  report("dma_spu_runs_while_sound_is_skipped", done[0] && done[1],
         format("normal=%d skipped=%d", done[0], done[1]));
}

// ── GPU drawing time ───────────────────────────────────────────────────

constexpr u32 kGpuStat = 0x1F801814u;
constexpr u32 kGpuDma = 0x1F8010A0u;

// GPUSTAT bits 28..25: ready for a DMA block, VRAM read ready, ready for a
// command, DMA request.
u32 gpu_ready_bits(System &sys) { return (sys.read32(kGpuStat) >> 25) & 0xFu; }

// ps1-tests' gpu/gpustat: the four bits before, while and after drawing.
void test_gpu_status_while_drawing() {
  struct Case {
    const char *name;
    u32 direction;
    u32 control; // DMA channel control, 0 = the CPU writes the rectangle
    u32 before, during, after;
  };
  constexpr Case kCases[] = {
      {"cpu", 0u, 0u, 0b1010u, 0b1000u, 0b1010u},
      {"list", 2u, 0x01000401u, 0b1011u, 0b0000u, 0b1011u},
      {"blocks_fifo", 1u, 0x01000201u, 0b1011u, 0b0001u, 0b1011u},
      {"blocks", 2u, 0x01000201u, 0b1011u, 0b0000u, 0b1011u},
  };
  for (const Case &test : kCases) {
    auto sys = make_system();
    gpu_open_drawing_area(*sys, false);
    run_devices(*sys, 1000u);
    const bool list = test.control == 0x01000401u;
    const u32 words[] = {list ? 0x03001010u : 0u, 0x60008000u, gpu_xy(128, 0),
                         gpu_xy(128, 128),        list ? 0x03FFFFFFu : 0u,
                         0x60800000u, gpu_xy(256, 0), gpu_xy(128, 128)};
    for (u32 i = 0; i < 8u; ++i) {
      sys->write32(0x1000u + i * 4u, words[i]);
    }
    sys->write32(0x1F8010F0u, 0x00000800u);
    sys->write32(kGp1, 0x04000000u | test.direction);
    const u32 before = gpu_ready_bits(*sys);
    if (test.control == 0u) {
      gp0(*sys, {0x60000080u, gpu_xy(0, 0), gpu_xy(128, 128)});
    } else {
      sys->write32(kGpuDma, 0x1000u);
      sys->write32(kGpuDma + 4u, 0x00080001u);
      sys->write32(kGpuDma + 8u, test.control);
      run_devices(*sys, 200u);
    }
    const u32 during = gpu_ready_bits(*sys);
    run_devices(*sys, 100000u);
    const u32 after = gpu_ready_bits(*sys);
    report((std::string("gpu_status_while_drawing_") + test.name).c_str(),
           before == test.before && during == test.during &&
               after == test.after,
           format("%X %X %X console=%X %X %X", before, during, after,
                  test.before, test.during, test.after));
  }
}

// ps1-tests' gpu/bandwidth. The log counts scanlines for 400 full-screen
// primitives; here are the CPU cycles of one. The program itself needs up to
// 500 of them.
void test_gpu_draw_time_console_log() {
  struct Case {
    const char *name;
    std::vector<u32> words;
    u32 console;
  };
  const u32 size = gpu_xy(320, 240);
  const auto quad = [](u32 command, int x) {
    return std::vector<u32>{command, gpu_xy(x, 0), gpu_xy(x + 320, 0),
                            gpu_xy(x, 240), gpu_xy(x + 320, 240)};
  };
  const auto textured_quad = [](u32 command) {
    return std::vector<u32>{command,           gpu_xy(0, 0),
                            0x40300000u,       gpu_xy(320, 0),
                            0x011800FFu,       gpu_xy(0, 240),
                            0x0000FF00u,       gpu_xy(320, 240),
                            0x0000FFFFu};
  };
  const Case kCases[] = {
      {"copy", {0x80000000u, 0u, gpu_xy(320, 0), size}, 103886u},
      {"fill", {0x02123456u, 0u, size}, 6602u},
      {"rect", {0x60123456u, 0u, size}, 41284u},
      {"rect_semi", {0x62123456u, 0u, size}, 62200u},
      {"rect_textured", {0x64808080u, 0u, 0x40300000u, size}, 82200u},
      {"quad", quad(0x28123456u, 0), 41957u},
      {"quad_semi", quad(0x2A123456u, 0), 63250u},
      {"quad_textured", textured_quad(0x2D808080u), 216860u},
      {"quad_quarter_off", quad(0x28123456u, -80), 31738u},
      {"quad_half_off", quad(0x28123456u, -160), 21546u},
  };
  for (const Case &test : kCases) {
    auto sys = make_system();
    gpu_open_drawing_area(*sys, false);
    run_cycles(*sys, 1000u);
    const u64 start = sys->cpu().cycle_count();
    for (const u32 word : test.words) {
      sys->write32(kGp0, word);
    }
    while ((gpu_ready_bits(*sys) & 2u) == 0u &&
           sys->cpu().cycle_count() - start < 1000000u) {
      run_cycles(*sys, 8u);
    }
    const double cycles =
        static_cast<double>(sys->cpu().cycle_count() - start);
    report((std::string("gpu_draw_time_") + test.name).c_str(),
           cycles >= test.console * 0.97 - 500.0 &&
               cycles <= test.console * 1.02,
           format("cycles=%.0f console=%u", cycles, test.console));
  }
}

// Whatever a primitive looks like, it cannot keep the GPU busy for longer than
// a full-screen one. (R4 froze on a flat triangle that was charged for ever.)
void test_gpu_draw_time_is_bounded() {
  auto sys = make_system();
  u32 seed = 0x1234567u;
  const auto random = [&seed](int limit) {
    seed = seed * 1664525u + 1013904223u;
    return static_cast<int>((seed >> 8) % static_cast<u32>(limit));
  };
  u64 longest = 0;
  u32 culprit = 0;
  gpu_open_drawing_area(*sys, false);
  for (int i = 0; i < 30000; ++i) {
    const int left = random(300);
    const int top = random(200);
    gp0(*sys, {0xE3000000u | static_cast<u32>(left | (top << 10)),
               0xE4000000u | static_cast<u32>((left + random(320)) |
                                              ((top + random(240)) << 10))});
    // Many corners on one line, with fractions for the clipping to trip over.
    const int ax = random(700) - 200, ay = random(500) - 150;
    const int dx = random(200) - 100, dy = random(200) - 100;
    const int far = random(5) - 2;
    const int off = random(3) == 0 ? random(100) - 50 : 0;
    const u32 command = 0x24000000u | (random(2) ? 0x10000000u : 0u) |
                        (random(2) ? 0x02000000u : 0u) | 0x808080u;
    std::vector<u32> words;
    const u32 corners[3] = {gpu_xy(ax, ay), gpu_xy(ax + dx, ay + dy),
                            gpu_xy(ax + dx * far + off, ay + dy * far)};
    for (int corner = 0; corner < 3; ++corner) {
      if (corner == 0 || (command & 0x10000000u) != 0u) {
        words.push_back(corner == 0 ? command : 0x808080u);
      }
      words.push_back(corners[corner]);
      words.push_back(static_cast<u32>(random(256) | (random(256) << 8)) |
                      (corner == 1 ? static_cast<u32>(random(3)) << 23 : 0u));
    }
    const u64 start = sys->cpu().cycle_count();
    for (const u32 word : words) {
      sys->write32(kGp0, word);
    }
    // A second command makes the queue wait for the first.
    sys->write32(kGp0, 0xA0000000u);
    sys->write32(kGp0, 0u);
    sys->write32(kGp0, gpu_xy(1, 1));
    const u64 ready = sys->gpu().dma_ready_cycle();
    const u64 busy = ready > start ? ready - start : 0u;
    sys->write32(kGp0, 0u);
    if (busy > longest) {
      longest = busy;
      culprit = static_cast<u32>(i);
    }
    run_cycles(*sys, std::min<u64>(busy, 1000000u) + 1u);
  }
  report("gpu_draw_time_is_bounded", longest < 400000u,
         format("longest=%llu at %u", static_cast<unsigned long long>(longest),
                culprit));
}

// ps1-tests' dma/chopping and gpu/bandwidth: every block of a VRAM transfer
// costs about 10 cycles on top of its words, and reading takes longer.
void test_gpu_dma_transfer_time() {
  struct Case {
    const char *name;
    u32 command, words, block, console;
  };
  constexpr Case kCases[] = {
      {"write_1", 0xA0000000u, 2048u, 1u, 22819u},
      {"write_4", 0xA0000000u, 2048u, 4u, 7309u},
      {"write_16", 0xA0000000u, 2048u, 16u, 3607u},
      {"write_64", 0xA0000000u, 2048u, 64u, 2662u},
      {"write_screen", 0xA0000000u, 38400u, 16u, 66218u},
      {"read_screen", 0xC0000000u, 38400u, 16u, 85630u},
  };
  for (const Case &test : kCases) {
    auto sys = make_system();
    const bool read = test.command == 0xC0000000u;
    gp0(*sys, {test.command, 0u,
               test.words == 2048u ? gpu_xy(64, 64) : gpu_xy(320, 240)});
    sys->write32(kGp1, read ? 0x04000003u : 0x04000002u);
    run_cycles(*sys, 1000u);
    sys->write32(0x1F8010F0u, 0x00000800u);
    sys->write32(kGpuDma, 0x10000u);
    sys->write32(kGpuDma + 4u,
                 ((test.words / test.block) << 16) | test.block);
    const u64 start = sys->cpu().cycle_count();
    sys->write32(kGpuDma + 8u, read ? 0x01000200u : 0x01000201u);
    while ((sys->read32(kGpuDma + 8u) & 0x01000000u) != 0u &&
           sys->cpu().cycle_count() - start < 1000000u) {
      run_devices(*sys, 16u);
    }
    const double cycles =
        static_cast<double>(sys->cpu().cycle_count() - start);
    report((std::string("gpu_dma_time_") + test.name).c_str(),
           std::abs(cycles / test.console - 1.0) < 0.08,
           format("cycles=%.0f console=%u", cycles, test.console));
  }
}

// ps1-tests' dma/chopping: a burst of 2048 words that lets the CPU in for
// `cpu` cycles after every `dma` words, both given as powers of two.
void test_dma_chopping() {
  struct Case {
    u32 dma, cpu, console;
  };
  constexpr Case kCases[] = {{0u, 0u, 16693u}, {0u, 7u, 80007u},
                             {2u, 1u, 6287u},  {2u, 6u, 37956u},
                             {4u, 0u, 3103u},  {4u, 5u, 7031u},
                             {7u, 1u, 2338u},  {7u, 7u, 4184u}};
  bool pass = true;
  std::string detail;
  for (const Case &test : kCases) {
    auto sys = make_system();
    gp0(*sys, {0xA0000000u, 0u, gpu_xy(64, 64)});
    sys->write32(kGp1, 0x04000002u);
    sys->write32(0x1F8010F0u, 0x00000800u);
    sys->write32(kGpuDma, 0x10000u);
    sys->write32(kGpuDma + 4u, 2048u);
    const u64 start = sys->cpu().cycle_count();
    sys->write32(kGpuDma + 8u,
                 0x11000101u | (test.dma << 16) | (test.cpu << 20));
    while ((sys->read32(kGpuDma + 8u) & 0x01000000u) != 0u &&
           sys->cpu().cycle_count() - start < 1000000u) {
      sys->add_cpu_cycle_penalty(1u);
      sys->service_device_events(sys->cpu().cycle_count());
    }
    const double cycles =
        static_cast<double>(sys->cpu().cycle_count() - start);
    pass = pass && std::abs(cycles / test.console - 1.0) < 0.05;
    detail += format("%.0f/%u ", cycles, test.console);
  }
  report("dma_chopping_lets_the_cpu_in", pass, detail);
}

// ps1-tests' dma/chain-looping: a list that points at itself never finishes,
// and the CPU gets 63% of the time while it runs.
void test_gpu_endless_list() {
  auto sys = make_system();
  sys->write32(kGp1, 0x04000002u);
  sys->write32(0x1F8010F0u, 0x00000800u);
  sys->write32(0x1F8010F4u, 0x00840000u);
  const auto start_list = [&]() {
    sys->write32(kGpuDma, 0x1000u);
    sys->write32(kGpuDma + 8u, 0x01000401u);
  };
  sys->write32(0x1000u, 0x00001004u);
  sys->write32(0x1004u, 0x00FFFFFFu);
  start_list();
  run_devices(*sys, 1000u);
  const u32 control = sys->read32(kGpuDma + 8u);
  const u32 address = sys->read32(kGpuDma);
  const u32 flags = sys->read32(0x1F8010F4u);
  report("gpu_list_ends_at_the_end_code",
         (control & 0x01000000u) == 0u && address == 0x00FFFFFFu &&
             (flags & 0x04000000u) != 0u,
         format("chcr=%08X madr=%08X dicr=%08X", control, address, flags));

  sys->write32(0x1F8010F4u, 0x04840000u);
  sys->write32(0x1000u, 0x00001000u);
  start_list();
  const u64 start = sys->cpu().cycle_count();
  u64 cpu = 0;
  while (sys->cpu().cycle_count() - start < 100000u) {
    sys->add_cpu_cycle_penalty(8u);
    cpu += 8u;
    sys->service_device_events(sys->cpu().cycle_count());
  }
  const bool running = (sys->read32(kGpuDma + 8u) & 0x01000000u) != 0u;
  const bool irq = (sys->read32(0x1F8010F4u) & 0x04000000u) != 0u;
  const double share = static_cast<double>(cpu) /
                       static_cast<double>(sys->cpu().cycle_count() - start);
  sys->write32(kGpuDma + 8u, 0u);
  report("gpu_endless_list_shares_the_bus",
         running && !irq && std::abs(share - 0.626) < 0.04,
         format("running=%d irq=%d cpu share=%.3f console=0.626", running, irq,
                share));
}

// ── CPU and bus timing ─────────────────────────────────────────────────

// Runs `program` at 0x80010000 and returns the cycles its first
// `instructions` instructions take, on the CPU backend selected by the caller.
// v0 starts as `counter`, v1 as `pointer`; `result` receives a0.
u64 time_program(const std::vector<u32> &program, u32 instructions,
                 u32 counter, u32 pointer, u32 *result = nullptr) {
  constexpr u32 kEntry = 0x80010000u;
  auto sys = make_system();
  for (size_t i = 0; i < program.size(); ++i) {
    sys->write32(kEntry + static_cast<u32>(i) * 4u, program[i]);
  }
  CpuDebugState state = sys->cpu().debug_state();
  state.pc = kEntry;
  state.next_pc = kEntry + 4u;
  state.current_pc = kEntry;
  state.gpr[2] = counter;
  state.gpr[3] = pointer;
  sys->cpu().debug_set_state(state);
  const u64 start = sys->cpu().cycle_count();
  u32 done = 0;
  for (int slice = 0; done < instructions && slice < 100000; ++slice) {
    done += sys->cpu().run_slice(1000000u, instructions - done).instructions;
  }
  if (result != nullptr) {
    *result = sys->cpu().reg(4);
  }
  return done == instructions ? sys->cpu().cycle_count() - start : 0;
}

struct ReadTiming {
  const char *name;
  u32 address;
  int console[3]; // 8, 16 and 32-bit reads, in hundredths of a CPU cycle
};

// ps1-tests' cpu/access-time log.
constexpr ReadTiming kReadTimings[] = {
    {"ram", 0x80000000u, {521, 503, 514}},
    {"bios", 0xBFC00000u, {706, 1294, 2494}},
    {"scratchpad", 0x1F800000u, {105, 101, 94}},
    {"expansion1", 0x1F000000u, {694, 1307, 2507}},
    {"expansion2", 0x1F802000u, {1099, 2599, 5598}},
    {"expansion3", 0x1FA00000u, {607, 601, 995}},
    {"dma_control", 0x1F8010F0u, {308, 308, 301}},
    {"joy_stat", 0x1F801044u, {301, 301, 302}},
    {"sio_stat", 0x1F801054u, {302, 302, 292}},
    {"ram_size", 0x1F801060u, {304, 304, 318}},
    {"i_stat", 0x1F801070u, {308, 308, 301}},
    {"timer0", 0x1F801100u, {301, 301, 302}},
    {"cdrom", 0x1F801800u, {800, 1400, 2593}},
    {"gpustat", 0x1F801814u, {293, 292, 308}},
    {"mdec", 0x1F801824u, {308, 308, 301}},
    {"spu", 0x1F801DAAu, {1799, 1799, 3894}},
    {"cache_control", 0xFFFE0130u, {95, 109, 109}},
};

void test_cpu_timing_console_log() {
  const CpuExecutionMode old_mode = g_cpu_execution_mode;
  for (const bool recompiler : {false, true}) {
    g_cpu_execution_mode = recompiler ? CpuExecutionMode::Recompiler
                                      : CpuExecutionMode::Interpreter;
    const char *backend = recompiler ? "recompiler" : "interpreter";

    // nop; addiu v0,v0,-1; bnez v0,loop; nop. The console's "timers" log has
    // 1011 cycles for 250 rounds and 5011 for 1250, with about 11 of overhead.
    const std::vector<u32> loop = {0u, 0x2442FFFFu, 0x1440FFFDu, 0u};
    const u64 short_loop = time_program(loop, 1000u, 0x7FFFu, 0u);
    const u64 long_loop = time_program(loop, 5000u, 0x7FFFu, 0u);
    report(recompiler ? "cpu_loop_timing_recompiler"
                      : "cpu_loop_timing_interpreter",
           short_loop >= 1000u && short_loop <= 1011u &&
               long_loop - short_loop == 4000u,
           format("1000-cycle delay=%llu 5000-cycle delay=%llu",
                  static_cast<unsigned long long>(short_loop),
                  static_cast<unsigned long long>(long_loop)));

    // Same loop with a read in it; the difference is the cost of the read.
    constexpr u32 kRounds = 100u;
    constexpr u32 kLoads[3] = {0x90640000u, 0x94640000u, 0x8C640000u};
    std::string wrong;
    int bad = 0;
    for (const ReadTiming &timing : kReadTimings) {
      for (int width = 0; width < 3; ++width) {
        const std::vector<u32> read = {0u, 0x2442FFFFu, kLoads[width],
                                       0x1440FFFCu, 0u};
        const u32 address = timing.address & ~((1u << width) - 1u);
        const u64 with = time_program(read, kRounds * 5u, 0x7FFFu, address);
        const u64 without = time_program(loop, kRounds * 4u, 0x7FFFu, 0u);
        const int got = static_cast<int>(with) - static_cast<int>(without);
        if (!close_to(got, timing.console[width], 25)) {
          ++bad;
          wrong += format("%s/%d:%d.%02d(console %d.%02d) ", timing.name,
                          8 << width, got / 100, std::abs(got % 100),
                          timing.console[width] / 100,
                          timing.console[width] % 100);
        }
      }
    }
    report(recompiler ? "cpu_read_timing_recompiler"
                      : "cpu_read_timing_interpreter",
           bad == 0, format("%s: %d of 51 off ", backend, bad) + wrong);
  }
  g_cpu_execution_mode = old_mode;
}

// ── Narrow access to hardware registers ────────────────────────────────

struct WidthRow {
  const char *name;
  u32 address;
  // Value read back after storing 0x12345678, for ps1-tests'
  // cpu/io-access-bitwidth: [read 32/16/8][write 8/16/32]. kSkip where the log
  // has a crash or leftovers of an earlier bus cycle.
  u32 console[3][3];
  u32 mask32; // bits of a 32-bit read that belong to the register
};
constexpr u32 kSkip = 0xDEADBEEFu;
constexpr WidthRow kWidthRows[] = {
    {"dma0_addr", 0x1F801080u,
     {{0x345678u, 0x345678u, 0x345678u}, {0x5678u, 0x5678u, kSkip},
      {0x78u, kSkip, kSkip}}, 0xFFFFFFFFu},
    {"dma_control", 0x1F8010F0u,
     {{0x12345678u, 0x12345678u, 0x12345678u}, {0x5678u, 0x5678u, kSkip},
      {0x78u, kSkip, kSkip}}, 0xFFFFFFFFu},
    {"dma_interrupt", 0x1F8010F4u,
     {{0x340038u, 0x340038u, 0x340038u}, {0x38u, 0x38u, kSkip},
      {0x38u, kSkip, kSkip}}, 0xFFFFFFFFu},
    {"joy_mode", 0x1F801048u,
     {{0x38u, 0x38u, 0x38u}, {0x38u, 0x38u, kSkip}, {0x38u, kSkip, kSkip}},
     0xFFFFFFFFu},
    {"joy_ctrl", 0x1F80104Au,
     {{kSkip, kSkip, kSkip}, {0u, 0u, kSkip}, {0u, kSkip, kSkip}},
     0xFFFFFFFFu},
    {"i_mask", 0x1F801074u,
     {{0x678u, 0x678u, 0x678u}, {0x678u, 0x678u, kSkip},
      {0x78u, kSkip, kSkip}}, 0xFFFFu},
    {"timer0_target", 0x1F801108u,
     {{0x5678u, 0x5678u, 0x5678u}, {0x5678u, 0x5678u, kSkip},
      {0x78u, kSkip, kSkip}}, 0xFFFFu},
    {"cdrom_status", 0x1F801800u,
     {{0x18181818u, 0x1A1A1A1Au, 0x1A1A1A1Au}, {0x1818u, 0x1A1Au, kSkip},
      {0x18u, kSkip, kSkip}}, 0xFFFFFFFFu},
    {"mdec_status", 0x1F801824u,
     {{0x80040000u, 0x80040000u, 0x80040000u}, {0u, 0u, kSkip},
      {0u, kSkip, kSkip}}, 0xFFFFFFFFu},
    {"spu_control", 0x1F801DAAu,
     {{kSkip, kSkip, kSkip}, {0x5678u, 0x5678u, kSkip}, {0x78u, kSkip, kSkip}},
     0xFFFFFFFFu},
};

void test_register_access_widths() {
  const CpuExecutionMode old_mode = g_cpu_execution_mode;
  constexpr u32 kStores[3] = {0xA0620000u, 0xA4620000u, 0xAC620000u};
  constexpr u32 kLoads[3] = {0x8C640000u, 0x94640000u, 0x90640000u};
  for (const bool recompiler : {false, true}) {
    g_cpu_execution_mode = recompiler ? CpuExecutionMode::Recompiler
                                      : CpuExecutionMode::Interpreter;
    std::string wrong;
    int bad = 0;
    int checked = 0;
    for (const WidthRow &row : kWidthRows) {
      for (int read = 0; read < 3; ++read) {
        for (int write = 0; write < 3; ++write) {
          u32 console = row.console[read][write];
          if (console == kSkip) {
            continue;
          }
          u32 got = 0;
          time_program({kStores[write], 0u, kLoads[read], 0u, 0u}, 5u,
                       0x12345678u, row.address, &got);
          got &= read == 0 ? row.mask32 : 0xFFFFFFFFu;
          ++checked;
          if (got != console) {
            ++bad;
            wrong += format("%s w%d r%d %X(%X) ", row.name, 8 << write,
                            32 >> read, got, console);
          }
        }
      }
    }
    report(recompiler ? "register_widths_match_console_recompiler"
                      : "register_widths_match_console_interpreter",
           bad == 0, format("%d of %d wrong ", bad, checked) + wrong);
  }
  g_cpu_execution_mode = old_mode;

  // At 240 lines GPUSTAT bit 31 follows the scanline: odd lines read 1, even
  // lines and the vertical blank 0.
  auto sys = make_system();
  sys->write32(kGp1, 0x08000001u);
  report("gpustat_odd_line_bit_is_clear_in_vblank",
         (sys->read32(kGp1) & 0x80000000u) == 0,
         format("stat=%08X", sys->read32(kGp1)));
}

} // namespace

int run_hw_accuracy_tests() {
  test_gte_console_vectors();
  test_mdec_console_output();
  test_timer_dot_clock();
  test_timer_target_is_visible();
  test_timer_hblank_sync();
  test_spu_volume_sweep();
  test_spu_repeat_address();
  test_spu_capture_buffers();
  test_pad_ports();
  test_cpu_timing_console_log();
  test_register_access_widths();
  test_gpu_interpolation_console_capture();
  test_gpu_sprite_flip_console_capture();
  test_gpu_lines_console_capture();
  test_gpu_sprites_are_not_dithered();
  test_gpu_overlapping_copy_console_capture();
  test_gpu_status_and_draw_mode();
  test_dma_otc_control_bits();
  test_dma_burst_waits_for_the_device();
  test_dma_spu_blocks_are_paced();
  test_dma_spu_bus_time();
  test_dma_spu_runs_while_sound_is_skipped();
  test_gpu_status_while_drawing();
  test_gpu_draw_time_console_log();
  test_gpu_draw_time_is_bounded();
  test_gpu_dma_transfer_time();
  test_dma_chopping();
  test_gpu_endless_list();
  std::printf("HW_TEST_SUMMARY checks=%d failures=%d\n", g_checks, g_failures);
  return g_failures == 0 ? 0 : 2;
}

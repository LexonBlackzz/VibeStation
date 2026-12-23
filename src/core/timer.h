#pragma once
#include "types.h"
#include <vector>

// ── Hardware Timers (Root Counters) ────────────────────────────────
// Timer 0: System clock or dot clock
// Timer 1: Horizontal retrace
// Timer 2: System clock / 8

class System;

struct Timer {
  u32 counter = 0; // Current counter value
  u16 target = 0;  // Target value
  u16 mode = 0;    // Mode register
  bool one_shot_done = false;
  bool sync_released = false;
  // Remaining CPU cycles until the bit-10 "IRQ request" line returns high
  // after a pulse-mode IRQ; 0 = no pulse pending.
  u32 irq_pulse_cycles_left = 0;
  // Nonzero from the moment a reset-on-target counter reaches its target until
  // it counts again: it shows the target for one CPU cycle, then 0.
  u32 restart_cycles_left = 0;

  // Mode register bits:
  // 0     : Sync enable
  // 1-2   : Sync mode
  // 3     : Reset to 0 on target
  // 4     : IRQ on target
  // 5     : IRQ on 0xFFFF overflow
  // 6     : IRQ repeat
  // 7     : IRQ toggle/pulse
  // 8-9   : Clock source
  // 10    : IRQ request (0 = yes) — read only
  // 11    : Reached target — set by hw, cleared on read
  // 12    : Reached 0xFFFF — set by hw, cleared on read

  bool irq_on_target() const { return (mode >> 4) & 1; }
  bool irq_on_overflow() const { return (mode >> 5) & 1; }
  bool irq_repeat() const { return (mode >> 6) & 1; }
  bool irq_toggle() const { return (mode >> 7) & 1; }
  bool sync_enable() const { return mode & 1; }
  u8 sync_mode() const { return static_cast<u8>((mode >> 1) & 0x3); }
  u8 clock_source() const { return static_cast<u8>((mode >> 8) & 0x3); }
  bool reset_on_target() const { return (mode >> 3) & 1; }
  bool reached_target() const { return (mode >> 11) & 1; }
  bool reached_overflow() const { return (mode >> 12) & 1; }
};

class Timers {
public:
  void init(System *sys) {
    sys_ = sys;
    reset();
  }
  void reset();

  u32 read(u32 offset) const;
  void write(u32 offset, u32 value);

  // Advance the timers by `cycles` CPU cycles. Exactly additive:
  // advance(a) followed by advance(b) is identical to advance(a + b), because
  // the span is split at every target/overflow/IRQ-pulse event so each event
  // is applied at its true cycle.
  void advance(u32 cycles);
  // CPU cycles from now until the next timer event that raises an IRQ, or
  // kNoEvent if none can occur without an external edge (HBlank/VBlank) or
  // register write.
  static constexpr u32 kNoEvent = 0xFFFFFFFFu;
  u32 cycles_until_irq() const;
  // Width of the bit-10 IRQ-request pulse in pulse mode (mode bit 7 = 0).
  static constexpr u32 kIrqPulseCycles = 4u;
  // The beam leaves the display range. HBlank ends by itself, after the part of
  // the line that GP1(06h) leaves outside the picture.
  void start_hblank();
  // Timer 0 counts pixels: its rate follows the GPU's horizontal resolution,
  // so the timers must be synced before that changes.
  bool uses_dot_clock() const { return counts_dots(0); }
  void set_vblank(bool active);

  void save_state(std::vector<u8>& buf) const;
  void restore_state(const u8*& pos, size_t& remaining);

  // Side-effect-free diagnostic access. Unlike read(), this does not clear
  // the timer reached-target/reached-overflow flags in the mode register.
  const Timer &debug_timer(int index) const { return timers_[index]; }
  bool debug_hblank_active() const { return hblank_active_; }
  bool debug_vblank_active() const { return vblank_active_; }
  u32 debug_timer0_dot_remainder() const {
    return timer0_dot_cycle_remainder_;
  }
  u32 debug_timer2_sysclk8_remainder() const {
    return timer2_sysclk8_cycle_remainder_;
  }

private:
  System *sys_ = nullptr;
  Timer timers_[3];
  bool hblank_active_ = false;
  u32 hblank_cycles_left_ = 0;
  bool vblank_active_ = false;
  // Fraction of a pixel already counted, in 1/7 GPU clocks (the GPU runs at
  // 11/7 of the CPU clock).
  u32 timer0_dot_cycle_remainder_ = 0;
  u32 timer2_sysclk8_cycle_remainder_ = 0;

  // Ticks until the timer's next target / overflow event (both >= 1).
  static u32 ticks_to_target(const Timer &t);
  static u32 ticks_to_overflow(const Timer &t);
  // CPU cycles until the timer has produced `ticks` more ticks.
  u32 cycles_for_ticks(int index, u32 ticks) const;
  // True when the timer counts CPU cycles directly.
  bool counts_cycles(int index) const;
  u32 hblank_cycles() const;
  void end_hblank();
  // True when the timer advances with CPU time (not with HBlank edges).
  bool counts_time(int index) const;
  bool counts_dots(int index) const;
  // Length of one pixel in 1/7 GPU clocks at the current resolution.
  u32 dot_period() const;
  bool counts_eighths(int index) const;
  void advance_timer(int index, u32 cycles);
  // Apply the events reached after exactly `ticks` ticks (counter moves there).
  void apply_ticks_to_event(int index, u32 ticks);
  void add_ticks(int index, u32 ticks);
  bool is_paused_by_sync(int index) const;
  void process_sync_event(int index, bool active);
  void handle_timer_event(Timer &t, int index, bool target_hit, bool overflow_hit);
  void fire_irq(int index);
};

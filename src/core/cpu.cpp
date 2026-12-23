#include "cpu.h"
#include "cpu_recompiler.h"
#include "grim_eval.h"
#include "grim_map.h"
#include "system.h"
#include <array>
#include <chrono>
#include <cstdio>

namespace {
inline bool cpu_diag_enabled() { return g_cpu_deep_diagnostics; }

bool is_plausible_exec_addr(u32 addr);
void log_stack_window(System *sys, const char *label, u32 sp);

// ── Perimeter diagnostic ring buffer ──────────────────────────────
// Tracks register writes whose value falls within ±1000 bytes of the
// known-bad target addresses.  Written to disk only on AdEL/AdES.
struct PerimeterTraceEntry {
  u32 pc;
  u32 reg_index;
  u32 old_val;
  u32 new_val;
  u32 source_addr;
  u32 rs_value;
  u32 rt_value;
  u64 cycle;
  const char *source; // "set_reg", "advance", "flush"
};
static std::array<PerimeterTraceEntry, 2048> g_perimeter_trace{};
static std::array<PerimeterTraceEntry, 32> g_latest_perimeter_write{};
static std::array<bool, 32> g_has_latest_perimeter_write{};
static size_t g_perimeter_idx = 0;
static bool g_perimeter_has_written = false;

struct GteSqrTrace {
  bool valid = false;
  u32 pc = 0;
  u32 command = 0;
  u32 ir1 = 0;
  u32 ir2 = 0;
  u32 ir3 = 0;
  u32 mac1 = 0;
  u32 mac2 = 0;
  u32 mac3 = 0;
  u32 flags = 0;
  u64 cycle = 0;
};

static GteSqrTrace g_gte_sqr_trace{};

// Spyro's scene query uses SQR followed by BGEZ to walk a linked list of
// candidate records.  Keep only the most recently accepted record so an AdEL
// can be tied back to the selection that led to it without per-frame logging.
struct CollisionSelectionTrace {
  bool valid = false;
  u32 sqr_pc = 0;
  u32 branch_pc = 0;
  u32 record = 0;
  u32 list_cursor = 0;
  s32 delta_x = 0;
  s32 delta_y = 0;
  s32 delta_z = 0;
  s32 distance_minus_radius_squared = 0;
  u32 distance_squared = 0;
  u32 radius_squared = 0;
  u64 cycle = 0;
};

static CollisionSelectionTrace g_collision_selection_trace{};

// Spyro derives a cell-table index from two coordinates shifted by 13, with a
// 32-entry row stride.  Faults observed so far follow lookups with indices at
// or above 0x400.  The row count is game-data dependent, so this is a trace
// threshold rather than an assumed table bound.  Retain a tiny ring only for
// those lookups so an eventual AdEL can be traced without general diagnostics.
struct SpatialGridHighIndexTrace {
  u32 pc = 0;
  u32 address = 0;
  u32 index = 0;
  u32 value = 0;
  u32 s4 = 0;
  u32 s5 = 0;
  u32 s6 = 0;
  u32 s7 = 0;
  u32 t8 = 0;
  u32 t9 = 0;
  u32 sp = 0;
  u32 ra = 0;
  u64 cycle = 0;
};

constexpr u32 kSpyroSpatialGridStart = 0x00176014u;
constexpr u32 kSpyroSpatialGridTraceFirstIndex = 0x400u;
constexpr u32 kSpyroSpatialGridTraceWordCount = 0x1000u;
static std::array<SpatialGridHighIndexTrace, 16> g_spatial_grid_high_index_trace{};
static size_t g_spatial_grid_high_index_trace_next = 0;
static size_t g_spatial_grid_high_index_trace_count = 0;

void log_spatial_grid_high_index_trace() {
  if (g_spatial_grid_high_index_trace_count == 0) {
    return;
  }

  constexpr size_t kEntriesToLog = 4;
  const size_t count =
      std::min(g_spatial_grid_high_index_trace_count, kEntriesToLog);
  LOG_WARN("CPU: recent high-index spatial-grid lookups (index >= 0x%03X) count=%zu",
           kSpyroSpatialGridTraceFirstIndex, count);
  for (size_t i = count; i > 0; --i) {
    const size_t index =
        (g_spatial_grid_high_index_trace_next +
         g_spatial_grid_high_index_trace.size() - i) %
        g_spatial_grid_high_index_trace.size();
    const SpatialGridHighIndexTrace &entry =
        g_spatial_grid_high_index_trace[index];
    LOG_WARN(
        "CPU: grid high-index pc=0x%08X addr=0x%08X index=0x%03X value=0x%08X "
        "s4=0x%08X s5=0x%08X s6=0x%08X s7=0x%08X t8=0x%08X t9=0x%08X "
        "sp=0x%08X ra=0x%08X cyc=%llu",
        entry.pc, entry.address, entry.index, entry.value, entry.s4, entry.s5,
        entry.s6, entry.s7, entry.t8, entry.t9, entry.sp, entry.ra,
        static_cast<unsigned long long>(entry.cycle));
  }
}

void note_spatial_grid_high_index_lookup(u32 pc, u32 address, u32 value,
                                         const u32 *gpr, u64 cycle) {
  if (address <
          kSpyroSpatialGridStart + kSpyroSpatialGridTraceFirstIndex * 4u ||
      address >= kSpyroSpatialGridStart + kSpyroSpatialGridTraceWordCount * 4u) {
    return;
  }

  SpatialGridHighIndexTrace &entry =
      g_spatial_grid_high_index_trace[g_spatial_grid_high_index_trace_next];
  entry.pc = pc;
  entry.address = address;
  entry.index = (address - kSpyroSpatialGridStart) / 4u;
  entry.value = value;
  entry.s4 = gpr[20];
  entry.s5 = gpr[21];
  entry.s6 = gpr[22];
  entry.s7 = gpr[23];
  entry.t8 = gpr[24];
  entry.t9 = gpr[25];
  entry.sp = gpr[29];
  entry.ra = gpr[31];
  entry.cycle = cycle;
  g_spatial_grid_high_index_trace_next =
      (g_spatial_grid_high_index_trace_next + 1u) %
      g_spatial_grid_high_index_trace.size();
  g_spatial_grid_high_index_trace_count =
      std::min(g_spatial_grid_high_index_trace_count + 1u,
               g_spatial_grid_high_index_trace.size());
}

void log_gte_sqr_trace() {
  if (!g_gte_sqr_trace.valid) {
    return;
  }

  const GteSqrTrace &entry = g_gte_sqr_trace;
  LOG_WARN(
      "CPU: last SQR pc=0x%08X instr=0x%08X "
      "ir1=0x%08X ir2=0x%08X ir3=0x%08X "
      "mac1=0x%08X mac2=0x%08X mac3=0x%08X flags=0x%08X cyc=%llu",
      entry.pc, entry.command, entry.ir1, entry.ir2, entry.ir3, entry.mac1,
      entry.mac2, entry.mac3, entry.flags,
      static_cast<unsigned long long>(entry.cycle));
}

void log_collision_selection_trace(System *sys) {
  if (!g_collision_selection_trace.valid) {
    return;
  }

  const CollisionSelectionTrace &entry = g_collision_selection_trace;
  LOG_WARN(
      "CPU: selected SQR collision record=0x%08X list=0x%08X "
      "sqr_pc=0x%08X branch_pc=0x%08X delta=(%d,%d,%d) "
      "distance2=0x%08X radius2=0x%08X residual=%d cyc=%llu",
      entry.record, entry.list_cursor, entry.sqr_pc, entry.branch_pc,
      entry.delta_x, entry.delta_y, entry.delta_z, entry.distance_squared,
      entry.radius_squared, entry.distance_minus_radius_squared,
      static_cast<unsigned long long>(entry.cycle));

  if (sys == nullptr) {
    return;
  }

  const u32 resource = sys->read32(entry.record + 0x20u);
  const u32 next = sys->read32(entry.record + 0x04u);
  const u32 word_38 = sys->read32(entry.record + 0x38u);
  const u32 word_3c = sys->read32(entry.record + 0x3Cu);
  LOG_WARN(
      "CPU: selected collision fields next=0x%08X resource=0x%08X "
      "word38=0x%08X word3C=0x%08X index36=0x%04X type3C=0x%02X type3E=0x%02X",
      next, resource, word_38, word_3c,
      static_cast<unsigned>(sys->read16(entry.record + 0x36u)),
      static_cast<unsigned>(sys->read8(entry.record + 0x3Cu)),
      static_cast<unsigned>(sys->read8(entry.record + 0x3Eu)));

  // The caller derives its cell table from *(0x80075778) + 0x1000.  If this
  // global was written with the wrong level table, every later candidate can
  // be perfectly read from disc yet still be the wrong record type.
  constexpr u32 kSpyroSpatialGridGlobal = 0x80075778u;
  const u32 grid_allocation = sys->read32(kSpyroSpatialGridGlobal);
  LOG_WARN("CPU: selected collision grid global[0x%08X]=0x%08X table=0x%08X",
           kSpyroSpatialGridGlobal, grid_allocation,
           grid_allocation + 0x1000u);
  sys->debug_log_last_ram_word_write(kSpyroSpatialGridGlobal, "CPU");
}

void trace_perimeter(u32 pc, u32 reg, u32 old_val, u32 new_val,
                     u64 cycle, const char *src, u32 source_addr = 0,
                     u32 rs_value = 0, u32 rt_value = 0) {
  // Track ALL writes to $a1 (reg 5), $a3 (reg 7), and $s8 (reg 30).
  // The old in_perimeter_window filter dropped values 0, KSEG0/KSEG1, and
  // low-RAM addresses — exactly the values needed to diagnose the BIOS
  // handler crash (e.g. $s8=0 safe-path, $s8=0x8003EB1C intermediate).
  switch (reg) {
  case 1:  // at: retain vector-helper operands only.
  case 2:  // v0
  case 3:  // v1
    if (pc < 0x80017758u || pc > 0x80017788u) {
      return;
    }
    break;
  case 4:  // a0
  case 5:  // a1
  case 6:  // a2
  case 7:  // a3
  case 8:  // t0
  case 9:  // t1
  case 20: // s4
  case 23: // s7
  case 24: // t8
  case 29: // sp
  case 30: // s8
  case 31: // ra
    break;
  default:
    return;
  }
  g_perimeter_trace[g_perimeter_idx] =
      {pc, reg, old_val, new_val, source_addr, rs_value, rt_value, cycle, src};
  g_latest_perimeter_write[reg] =
      {pc, reg, old_val, new_val, source_addr, rs_value, rt_value, cycle, src};
  g_has_latest_perimeter_write[reg] = true;
  g_perimeter_idx = (g_perimeter_idx + 1) % g_perimeter_trace.size();
  g_perimeter_has_written = true;
}

bool latest_perimeter_write(u32 reg, PerimeterTraceEntry *out_entry) {
  if (reg >= g_latest_perimeter_write.size() || out_entry == nullptr ||
      !g_has_latest_perimeter_write[reg]) {
    return false;
  }
  *out_entry = g_latest_perimeter_write[reg];
  return true;
}

template <size_t N>
void log_register_provenance(System *sys,
                             const std::array<u32, N> &registers) {
  if (sys == nullptr || !g_perimeter_has_written) {
    return;
  }

  for (size_t register_index = 0; register_index < registers.size();
       ++register_index) {
    const u32 reg = registers[register_index];
    bool already_logged = false;
    for (size_t prior_index = 0; prior_index < register_index; ++prior_index) {
      if (registers[prior_index] == reg) {
        already_logged = true;
        break;
      }
    }
    if (already_logged) {
      continue;
    }

    // The most recent assignment often just adds an index or offset.  Keep
    // the two preceding assignments as well so an address fault exposes the
    // value producer without enabling the prohibitively expensive full trace.
    u32 matches_logged = 0;
    for (size_t offset = 0; offset < g_perimeter_trace.size(); ++offset) {
      const size_t index =
          (g_perimeter_idx + g_perimeter_trace.size() - 1u - offset) %
          g_perimeter_trace.size();
      const PerimeterTraceEntry &entry = g_perimeter_trace[index];
      if (entry.reg_index != reg) {
        continue;
      }

      const u32 code_addr = entry.pc & 0x1FFFFFFFu;
      LOG_WARN(
          "CPU: register provenance r%u source=%s pc=0x%08X old=0x%08X "
          "new=0x%08X load_addr=0x%08X rs=0x%08X rt=0x%08X cyc=%llu instr=0x%08X",
          reg, entry.source, entry.pc, entry.old_val, entry.new_val,
          entry.source_addr, entry.rs_value, entry.rt_value,
          static_cast<unsigned long long>(entry.cycle),
          sys->read32(code_addr));
      if (entry.source_addr != 0u) {
        sys->debug_log_last_ram_word_write(entry.source_addr, "CPU");
        if (g_cpu_deep_diagnostics) {
          sys->debug_log_recent_ram_writes(entry.source_addr, 0x20u, "CPU");
        }
      }
      if (++matches_logged == 3u) {
        break;
      }
    }
  }
}

void dump_perimeter_trace(const char *path) {
  if (!g_perimeter_has_written) return;
  FILE *f = std::fopen(path, "w");
  if (!f) return;
  std::fprintf(f, "Perimeter crash dump — %zu entries\n\n", g_perimeter_trace.size());
  // Start from the oldest entry
  size_t start = g_perimeter_has_written &&
                         g_perimeter_idx < g_perimeter_trace.size()
                     ? g_perimeter_idx
                     : 0;
  size_t count = g_perimeter_has_written ? g_perimeter_trace.size() : 0;
  for (size_t t = 0; t < count; ++t) {
    size_t idx = (start + t) % g_perimeter_trace.size();
    const auto &e = g_perimeter_trace[idx];
    if (e.cycle == 0 && e.pc == 0) continue;
    std::fprintf(f,
        "[%zu/%zu] pc=0x%08X reg[%u] old=0x%08X new=0x%08X src_addr=0x%08X rs=0x%08X rt=0x%08X cyc=%llu src=%s\n",
        t, count, e.pc, e.reg_index, e.old_val, e.new_val,
        e.source_addr, e.rs_value, e.rt_value,
        (unsigned long long)e.cycle, e.source);
  }
  std::fclose(f);
}

void log_dma_context(System *sys, u32 pc, u32 instr, const u32 *gpr) {
  static u32 last_pc = 0xFFFFFFFFu;
  static u32 last_instr = 0xFFFFFFFFu;
  static bool dumped_corruption_context = false;
  if (sys == nullptr || !g_log_fmv_diagnostics) {
    return;
  }
  if (pc == last_pc && instr == last_instr) {
    return;
  }
  last_pc = pc;
  last_instr = instr;

  const auto &mdec_in = sys->dma_last_debug(0);
  const auto &mdec = sys->dma_last_debug(1);
  const auto &cd = sys->dma_last_debug(3);
  LOG_WARN(
      "CPU: ctx sp=0x%08X ra=0x%08X a0=0x%08X a1=0x%08X v0=0x%08X v1=0x%08X",
      gpr[29], gpr[31], gpr[4], gpr[5], gpr[2], gpr[3]);
  LOG_WARN(
      "CPU: last DMA0 madr=0x%08X words=%u first=0x%08X last=0x%08X "
      "bcr=0x%08X chcr=0x%08X cyc=%llu from_ram=%u",
      mdec_in.base_addr, mdec_in.transfer_words, mdec_in.first_addr,
      mdec_in.last_addr, mdec_in.block_ctrl, mdec_in.channel_ctrl,
      static_cast<unsigned long long>(mdec_in.cpu_cycle),
      mdec_in.from_ram ? 1u : 0u);
  LOG_WARN(
      "CPU: last DMA1 madr=0x%08X words=%u first=0x%08X last=0x%08X "
      "bcr=0x%08X chcr=0x%08X cyc=%llu from_ram=%u",
      mdec.base_addr, mdec.transfer_words, mdec.first_addr, mdec.last_addr,
      mdec.block_ctrl, mdec.channel_ctrl,
      static_cast<unsigned long long>(mdec.cpu_cycle), mdec.from_ram ? 1u : 0u);
  LOG_WARN(
      "CPU: last DMA3 madr=0x%08X words=%u first=0x%08X last=0x%08X "
      "bcr=0x%08X chcr=0x%08X cyc=%llu from_ram=%u",
      cd.base_addr, cd.transfer_words, cd.first_addr, cd.last_addr,
      cd.block_ctrl, cd.channel_ctrl,
      static_cast<unsigned long long>(cd.cpu_cycle), cd.from_ram ? 1u : 0u);

  if (!dumped_corruption_context &&
      (instr == 0xFFFFFFFFu || (pc != 0u && !is_plausible_exec_addr(pc)) ||
       !is_plausible_exec_addr(gpr[31]))) {
    dumped_corruption_context = true;
    LOG_WARN(
        "CPU: first corruption context pc=0x%08X instr=0x%08X sp=0x%08X ra=0x%08X",
        pc, instr, gpr[29], gpr[31]);
    log_stack_window(sys, "CPU: corruption stack frame", gpr[29]);
    sys->debug_log_recent_ram_writes(gpr[29], 0x80u, "CPU");
    sys->debug_log_recent_ram_writes(gpr[29] + 0x10u, 0x40u, "CPU");
    sys->debug_log_recent_ram_writes(gpr[29] + 0x1Cu, 0x40u, "CPU");
    if (mdec_in.transfer_words != 0u) {
      sys->debug_log_recent_ram_writes(mdec_in.first_addr, 0x80u, "CPU");
    }
    if (cd.transfer_words != 0u) {
      sys->debug_log_recent_ram_writes(cd.first_addr, 0x80u, "CPU");
    }
  }
}

bool is_plausible_exec_addr(u32 addr) {
  if (addr >= 0x00000000u && addr < 0x00800000u) {
    return true;
  }
  if (addr >= 0x80000000u && addr < 0x80800000u) {
    return true;
  }
  if (addr >= 0xA0000000u && addr < 0xA0800000u) {
    return true;
  }
  if (addr >= 0xBFC00000u && addr < 0xBFC80000u) {
    return true;
  }
  return false;
}

bool is_low_helper_addr(u32 addr) {
  const u32 phys = addr & 0x1FFFFFFFu;
  return phys >= 0x00002400u && phys <= 0x00002450u;
}

bool is_known_low_exec_addr(u32 addr) {
  const u32 phys = addr & 0x1FFFFFFFu;
  return phys >= 0x000023D0u && phys <= 0x00002450u;
}

bool is_main_ram_addr(u32 addr) {
  return (addr & 0x1FFFFFFFu) < 0x00200000u;
}

void log_stack_window(System *sys, const char *label, u32 sp) {
  if (sys == nullptr || (sp & 3u) != 0u || !is_plausible_exec_addr(sp)) {
    return;
  }

  LOG_WARN(
      "%s sp=0x%08X [sp+10]=0x%08X [sp+14]=0x%08X [sp+18]=0x%08X [sp+1C]=0x%08X",
      label, sp, sys->read32(sp + 0x10u), sys->read32(sp + 0x14u),
      sys->read32(sp + 0x18u), sys->read32(sp + 0x1Cu));
}

void log_low_helper_call(System *sys, u32 pc, u32 ret_pc, const u32 *gpr,
                         u32 target, const char *kind) {
  static u32 last_pc = 0xFFFFFFFFu;
  static u32 last_target = 0xFFFFFFFFu;
  if (sys == nullptr) {
    return;
  }
  if (pc == last_pc && target == last_target) {
    return;
  }
  last_pc = pc;
  last_target = target;

  const u32 base = pc & 0x1FFFFFFFu;
  LOG_WARN(
      "CPU: low-helper call kind=%s pc=0x%08X target=0x%08X ret=0x%08X sp=0x%08X ra=0x%08X",
      kind, pc, target, ret_pc, gpr[29], gpr[31]);
  LOG_WARN(
      "CPU: caller code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
      base - 0x08u, sys->read32(base - 0x08u), base - 0x04u,
      sys->read32(base - 0x04u), base + 0x00u, sys->read32(base + 0x00u),
      base + 0x04u, sys->read32(base + 0x04u), base + 0x08u,
      sys->read32(base + 0x08u));
  log_stack_window(sys, "CPU: low-helper caller frame", gpr[29]);
}

void log_suspicious_jump(System *sys, u32 pc, const u32 *gpr, u32 target,
                         u32 rs_index) {
  static u32 last_pc = 0xFFFFFFFFu;
  static u32 last_target = 0xFFFFFFFFu;
  if (sys == nullptr) {
    return;
  }
  if (pc == last_pc && target == last_target) {
    return;
  }
  last_pc = pc;
  last_target = target;

  const u32 sp = gpr[29];
  u32 sp0 = 0;
  u32 sp4 = 0;
  u32 sp8 = 0;
  if ((sp & 3u) == 0u && is_plausible_exec_addr(sp)) {
    sp0 = sys->read32(sp + 0);
    sp4 = sys->read32(sp + 4);
    sp8 = sys->read32(sp + 8);
  }

  LOG_WARN(
      "CPU: suspicious jump pc=0x%08X rs=r%u target=0x%08X sp=0x%08X ra=0x%08X stack=[%08X,%08X,%08X]",
      pc, rs_index, target, sp, gpr[31], sp0, sp4, sp8);
}

void log_zero_target_jump(System *sys, u32 pc, const u32 *gpr, u32 rs_index) {
  static u32 last_pc = 0xFFFFFFFFu;
  if (sys == nullptr || pc == last_pc) {
    return;
  }
  last_pc = pc;

  const u32 base = pc & 0x1FFFFFFFu;
  LOG_WARN("CPU: zero-target jump pc=0x%08X rs=r%u sp=0x%08X ra=0x%08X", pc,
           rs_index, gpr[29], gpr[31]);
  LOG_WARN(
      "CPU: zero-target code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
      base - 0x08u, sys->read32(base - 0x08u), base - 0x04u,
      sys->read32(base - 0x04u), base + 0x00u, sys->read32(base + 0x00u),
      base + 0x04u, sys->read32(base + 0x04u), base + 0x08u,
      sys->read32(base + 0x08u));
  log_stack_window(sys, "CPU: zero-target frame", gpr[29]);
  sys->debug_log_recent_ram_writes(gpr[29], 0x40u);
  log_dma_context(sys, pc, sys->read32(base), gpr);
}

void log_zero_pc_execution(System *sys, u32 instr, const u32 *gpr, u32 sr,
                           u32 cause, u32 epc) {
  static bool logged = false;
  if (sys == nullptr || logged) {
    return;
  }
  logged = true;

  LOG_WARN(
      "CPU: executing at PC=0x00000000 instr=0x%08X sr=0x%08X cause=0x%08X epc=0x%08X sp=0x%08X ra=0x%08X",
      instr, sr, cause, epc, gpr[29], gpr[31]);
  LOG_WARN(
      "CPU: low RAM %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
      0x00000000u, sys->read32(0x00000000u), 0x00000004u,
      sys->read32(0x00000004u), 0x00000008u, sys->read32(0x00000008u),
      0x0000000Cu, sys->read32(0x0000000Cu));
  log_stack_window(sys, "CPU: pc0 frame", gpr[29]);
  log_dma_context(sys, 0x00000000u, instr, gpr);
}

void log_suspicious_ra_load(System *sys, u32 pc, const u32 *gpr, u32 addr,
                            u32 value) {
  static u32 last_pc = 0xFFFFFFFFu;
  static u32 last_value = 0xFFFFFFFFu;
  if (sys == nullptr) {
    return;
  }
  if (pc == last_pc && value == last_value) {
    return;
  }
  last_pc = pc;
  last_value = value;

  LOG_WARN(
      "CPU: suspicious ra load pc=0x%08X addr=0x%08X val=0x%08X sp=0x%08X ra=0x%08X",
      pc, addr, value, gpr[29], gpr[31]);
  sys->debug_log_recent_ram_writes(addr, 0x20u);
  sys->debug_log_recent_ram_writes(gpr[29] + 0x18u, 0x20u);
  log_stack_window(sys, "CPU: suspicious ra-load frame", gpr[29]);
}

void log_suspicious_sp_write(System *sys, u32 pc, u32 old_sp, u32 new_sp,
                             u32 ra) {
  static u32 last_pc = 0xFFFFFFFFu;
  static u32 last_new_sp = 0xFFFFFFFFu;
  if (sys == nullptr) {
    return;
  }
  if (pc == last_pc && new_sp == last_new_sp) {
    return;
  }
  last_pc = pc;
  last_new_sp = new_sp;

  LOG_WARN(
      "CPU: suspicious sp write pc=0x%08X old_sp=0x%08X new_sp=0x%08X ra=0x%08X",
      pc, old_sp, new_sp, ra);

  if ((pc >= 0x00002440u && pc <= 0x00002458u) ||
      (pc >= 0x80002440u && pc <= 0x80002458u)) {
    static bool dumped = false;
    if (!dumped) {
      dumped = true;
      const u32 base = pc & 0x1FFFFFFFu;
      const u32 line0 = base - 0x08u;
      const u32 line1 = base - 0x04u;
      const u32 line2 = base + 0x00u;
      const u32 line3 = base + 0x04u;
      const u32 line4 = base + 0x08u;
      LOG_WARN(
          "CPU: nearby code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          line0, sys->read32(line0), line1, sys->read32(line1), line2,
          sys->read32(line2), line3, sys->read32(line3), line4,
          sys->read32(line4));
    }
  }
}

void log_high_mirror_sp_write(System *sys, u32 pc, u32 old_sp, u32 new_sp,
                              u32 ra) {
  static bool logged = false;
  if (sys == nullptr || logged) {
    return;
  }
  logged = true;
  LOG_WARN(
      "CPU: high-mirror sp write pc=0x%08X old_sp=0x%08X new_sp=0x%08X ra=0x%08X",
      pc, old_sp, new_sp, ra);
  const u32 base = pc & 0x1FFFFFFFu;
  LOG_WARN(
      "CPU: high-mirror code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
      base - 0x08u, sys->read32(base - 0x08u), base - 0x04u,
      sys->read32(base - 0x04u), base + 0x00u, sys->read32(base + 0x00u),
      base + 0x04u, sys->read32(base + 0x04u), base + 0x08u,
      sys->read32(base + 0x08u));
}

void log_suspicious_ra_write(System *sys, u32 pc, u32 old_ra, u32 new_ra,
                             u32 sp) {
  static u32 last_pc = 0xFFFFFFFFu;
  static u32 last_new_ra = 0xFFFFFFFFu;
  if (sys == nullptr) {
    return;
  }
  if (pc == last_pc && new_ra == last_new_ra) {
    return;
  }
  last_pc = pc;
  last_new_ra = new_ra;

  LOG_WARN(
      "CPU: suspicious ra write pc=0x%08X old_ra=0x%08X new_ra=0x%08X sp=0x%08X",
      pc, old_ra, new_ra, sp);
  sys->debug_log_recent_ram_writes(sp, 0x40u);
  sys->debug_log_recent_ram_writes(sp + 0x18u, 0x20u);
  log_stack_window(sys, "CPU: suspicious ra-write frame", sp);

  const u32 prev_pc = (pc - 4u) & 0x1FFFFFFFu;
  const u32 prev_instr = sys->read32(prev_pc);
  const u32 prev_op = (prev_instr >> 26) & 0x3Fu;
  const u32 prev_rs = (prev_instr >> 21) & 0x1Fu;
  const u32 prev_rt = (prev_instr >> 16) & 0x1Fu;
  const s32 prev_imm = sign_extend_16(static_cast<u16>(prev_instr & 0xFFFFu));
  if (prev_op == 0x23u && prev_rs == 29u && prev_rt == 31u) {
    const u32 load_addr = sp + static_cast<u32>(prev_imm);
    LOG_WARN(
        "CPU: suspicious ra source prev_pc=0x%08X instr=0x%08X addr=0x%08X [0]=0x%08X [-4]=0x%08X [+4]=0x%08X",
        prev_pc, prev_instr, load_addr, sys->read32(load_addr),
        sys->read32(load_addr - 4u), sys->read32(load_addr + 4u));
    sys->debug_log_recent_ram_writes(load_addr, 0x20u);
  }

  if (((old_ra & 0x1FFFFFFFu) == 0x000152ACu) ||
      ((new_ra & 0x1FFFFFFFu) == 0x000152ACu)) {
    static bool dumped_low_helper_caller = false;
    if (!dumped_low_helper_caller) {
      dumped_low_helper_caller = true;
      LOG_WARN(
          "CPU: low-helper caller code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001529Cu, sys->read32(0x0001529Cu), 0x000152A0u,
          sys->read32(0x000152A0u), 0x000152A4u, sys->read32(0x000152A4u),
          0x000152A8u, sys->read32(0x000152A8u), 0x000152ACu,
          sys->read32(0x000152ACu));
      LOG_WARN(
          "CPU: low-helper caller code %08X=%08X %08X=%08X %08X=%08X",
          0x000152B0u, sys->read32(0x000152B0u), 0x000152B4u,
          sys->read32(0x000152B4u), 0x000152B8u, sys->read32(0x000152B8u));
      log_stack_window(sys, "CPU: low-helper saved-ra frame", sp);
    }
  }

  if ((pc >= 0x80043920u && pc <= 0x80043940u) ||
      (pc >= 0x00043920u && pc <= 0x00043940u)) {
    static bool dumped = false;
    if (!dumped) {
      dumped = true;
      const u32 base = pc & 0x1FFFFFFFu;
      LOG_WARN(
          "CPU: ra-write code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          base - 0x08u, sys->read32(base - 0x08u), base - 0x04u,
          sys->read32(base - 0x04u), base + 0x00u, sys->read32(base + 0x00u),
          base + 0x04u, sys->read32(base + 0x04u), base + 0x08u,
          sys->read32(base + 0x08u));
    }
  }
}

void log_suspicious_s8_write(System *sys, u32 pc, u32 old_s8, u32 new_s8,
                             u32 sp, u32 ra, const char *source) {
  static u32 logged_count = 0;
  if (sys == nullptr || logged_count >= 128u) {
    return;
  }

  ++logged_count;
  const u32 code_addr = pc & 0x1FFFFFFFu;
  LOG_WARN(
      "CPU: suspicious s8 %s pc=0x%08X old_s8=0x%08X new_s8=0x%08X "
      "sp=0x%08X ra=0x%08X",
      source, pc, old_s8, new_s8, sp, ra);
  LOG_WARN(
      "CPU: suspicious s8 code %08X=%08X %08X=%08X %08X=%08X",
      code_addr - 4u, sys->read32(code_addr - 4u), code_addr,
      sys->read32(code_addr), code_addr + 4u, sys->read32(code_addr + 4u));
  log_stack_window(sys, "CPU: suspicious s8 frame", sp);
  sys->debug_log_recent_ram_writes(sp, 0x80u, "CPU");
}

const char *exception_name(Exception cause) {
  switch (cause) {
  case Exception::Interrupt:
    return "Interrupt";
  case Exception::AddrLoadErr:
    return "AddrLoadErr";
  case Exception::AddrStoreErr:
    return "AddrStoreErr";
  case Exception::BusErrInstr:
    return "BusErrInstr";
  case Exception::BusErrData:
    return "BusErrData";
  case Exception::Syscall:
    return "Syscall";
  case Exception::Break:
    return "Break";
  case Exception::ReservedInst:
    return "ReservedInst";
  case Exception::CopUnusable:
    return "CopUnusable";
  case Exception::Overflow:
    return "Overflow";
  case Exception::Trap:
    return "Trap";
  default:
    return "Unknown";
  }
}

void log_repeated_decode_warning(const char *kind, u32 code, u32 instr, u32 pc,
                                 const char *fmt) {
  static const char *last_kind = nullptr;
  static u32 last_code = 0xFFFFFFFFu;
  static u32 last_instr = 0xFFFFFFFFu;
  static u32 last_pc = 0xFFFFFFFFu;
  static u32 repeat_count = 0;

  const bool same = last_kind != nullptr && std::strcmp(last_kind, kind) == 0 &&
                    last_code == code && last_instr == instr && last_pc == pc;
  if (same) {
    ++repeat_count;
    if ((repeat_count & (repeat_count - 1u)) == 0u) {
      LOG_WARN("%s repeated count=%u instr=0x%08X pc=0x%08X", fmt,
               repeat_count, instr, pc);
    }
    return;
  }

  if (repeat_count > 0 && last_kind != nullptr) {
    LOG_WARN("CPU: previous %s repeated %u times instr=0x%08X pc=0x%08X",
             last_kind, repeat_count, last_instr, last_pc);
  }

  last_kind = kind;
  last_code = code;
  last_instr = instr;
  last_pc = pc;
  repeat_count = 0;
  LOG_WARN(fmt, code, instr, pc);
}
} // namespace

// ── Init / Reset ───────────────────────────────────────────────────

Cpu::Cpu() = default;
Cpu::~Cpu() = default;

void Cpu::init(System *sys) {
  sys_ = sys;
  if (!recompiler_backend_) {
    recompiler_backend_ = std::make_unique<CpuRecompilerBackend>(*this);
  }
  reset();
}

void Cpu::reset() {
  std::memset(gpr_, 0, sizeof(gpr_));
  g_perimeter_trace.fill({});
  g_latest_perimeter_write.fill({});
  g_has_latest_perimeter_write.fill(false);
  g_perimeter_idx = 0;
  g_perimeter_has_written = false;
  g_gte_sqr_trace = {};
  g_spatial_grid_high_index_trace.fill({});
  g_spatial_grid_high_index_trace_next = 0;
  g_spatial_grid_high_index_trace_count = 0;
  pc_ = 0xBFC00000; // BIOS entry point
  next_pc_ = pc_ + 4;
  current_pc_ = 0;
  hi_ = 0;
  lo_ = 0;
  load_ = {};
  next_load_ = {};
  in_delay_slot_ = false;
  pending_delay_slot_ = false;
  pending_branch_taken_ = false;
  pending_branch_pc_ = 0;
  active_branch_pc_ = 0;
  exception_raised_ = false;
  // On reset, BEV must be set so exceptions vector to BIOS (0xBFC00180).
  cop0_sr_ = (1u << 22);
  cop0_cause_ = 0;
  cop0_epc_ = 0;
  cop0_badvaddr_ = 0;
  cop0_jumpdest_ = 0;
  cycles_ = 0;
  gte_input_ready_cycle_ = 0;
  gte_result_ready_cycle_ = 0;
  last_gte_command_cycle_ = 0;
  last_gte_command_pc_ = 0;
  last_gte_command_ = 0;
  g_collision_selection_trace = {};
  muldiv_result_ready_cycle_ = 0;
  cycle_penalty_ = 0;
  executing_step_ = false;
  std::memset(cop0_regs_, 0, sizeof(cop0_regs_));
  std::memset(exception_return_regs_, 0, sizeof(exception_return_regs_));
  exception_return_hi_ = 0;
  exception_return_lo_ = 0;
  exception_return_epc_ = 0;
  exception_return_sr_ = 0;
  exception_return_bd_ = false;
  exception_return_valid_ = false;
  for (auto &line : icache_) {
    line = {};
  }
  icache_generation_.fill(1u);
  if (recompiler_backend_) {
    recompiler_backend_->flush();
  }
}

// ── Register Helpers ───────────────────────────────────────────────

CpuDebugState Cpu::debug_state() const {
  CpuDebugState state{};
  for (u32 i = 0; i < 32u; ++i) {
    state.gpr[i] = gpr_[i];
  }
  state.pc = pc_;
  state.next_pc = next_pc_;
  state.current_pc = current_pc_;
  state.hi = hi_;
  state.lo = lo_;
  state.load_reg = load_.reg;
  state.load_value = load_.value;
  state.next_load_reg = next_load_.reg;
  state.next_load_value = next_load_.value;
  state.in_delay_slot = in_delay_slot_;
  state.pending_delay_slot = pending_delay_slot_;
  state.pending_branch_taken = pending_branch_taken_;
  state.pending_branch_pc = pending_branch_pc_;
  state.active_branch_pc = active_branch_pc_;
  state.exception_raised = exception_raised_;
  state.cop0_sr = cop0_sr_;
  state.cop0_cause = cop0_cause_;
  state.cop0_epc = cop0_epc_;
  state.cop0_badvaddr = cop0_badvaddr_;
  state.cycles = cycles_;
  return state;
}

void Cpu::debug_set_state(const CpuDebugState &state) {
  for (u32 i = 0; i < 32u; ++i) {
    gpr_[i] = state.gpr[i];
  }
  gpr_[0] = 0;
  pc_ = state.pc;
  next_pc_ = state.next_pc;
  current_pc_ = state.current_pc;
  hi_ = state.hi;
  lo_ = state.lo;
  load_ = {state.load_reg, state.load_value};
  next_load_ = {state.next_load_reg, state.next_load_value};
  in_delay_slot_ = state.in_delay_slot;
  pending_delay_slot_ = state.pending_delay_slot;
  pending_branch_taken_ = state.pending_branch_taken;
  pending_branch_pc_ = state.pending_branch_pc;
  active_branch_pc_ = state.active_branch_pc;
  exception_raised_ = state.exception_raised;
  cop0_sr_ = state.cop0_sr;
  cop0_cause_ = state.cop0_cause;
  cop0_epc_ = state.cop0_epc;
  cop0_badvaddr_ = state.cop0_badvaddr;
  cycles_ = state.cycles;
  cycle_penalty_ = 0;
  executing_step_ = false;
}

void Cpu::debug_invalidate_icache_line(u32 addr) {
  invalidate_icache_line(addr);
}

void Cpu::set_reg(u32 index, u32 value) {
  if (index == 0) {
    gpr_[0] = 0;
    return;
  }

  if (cpu_diag_enabled()) {
    if (index == 29) {
      const bool entered_high_mirror =
          (value >= 0x807F0000u && value < 0x80800000u) &&
          (gpr_[29] < 0x807F0000u || gpr_[29] >= 0x80800000u);
      if (entered_high_mirror) {
        log_high_mirror_sp_write(sys_, current_pc_, gpr_[29], value, gpr_[31]);
      }

      const bool suspicious_sp =
          (value >= 0x80800000u && value < 0x81000000u) ||
          (value < 0x80000000u && value >= 0x00800000u);
      if (suspicious_sp) {
        log_suspicious_sp_write(sys_, current_pc_, gpr_[29], value, gpr_[31]);
      }
    }

    if (index == 31) {
      const bool suspicious_ra =
          (value == 0u) ||
          (!is_plausible_exec_addr(value) && value != next_pc_);
      if (suspicious_ra) {
        log_suspicious_ra_write(sys_, current_pc_, gpr_[31], value, gpr_[29]);
      }
    }

    if (index == 30 && (value & 3u) != 0u) {
      log_suspicious_s8_write(sys_, current_pc_, gpr_[30], value, gpr_[29],
                              gpr_[31], "register write");
    }

    if (index == 5 && (value & 3u) != 0u) {
      static u32 unaligned_reg_count = 0;
      if (unaligned_reg_count < 64u) {
        ++unaligned_reg_count;
        LOG_WARN(
            "CPU: UNALIGNED reg[%u] write pc=0x%08X old=0x%08X new=0x%08X "
            "a1=0x%08X a2=0x%08X s8=0x%08X ra=0x%08X sp=0x%08X cyc=%llu",
            index, current_pc_, gpr_[index], value, gpr_[5], gpr_[6],
            gpr_[30], gpr_[31], gpr_[29],
            static_cast<unsigned long long>(cycles_));
      }
    }
  }

  // Cancel any pending load to the same register
  if (load_.reg == index) {
    load_.reg = 0;
  }
  if (next_load_.reg == index) {
    next_load_.reg = 0;
  }
  // Retain operands for the resource-selector dataflow in the existing
  // fault-only ring. This avoids an instruction trace while preserving the
  // packed selector, record index, and final table index on an address fault.
  u32 source_rs_value = 0;
  u32 source_rt_value = 0;
  if ((index == 1 || index == 2 || index == 3 || index == 4 ||
       index == 5 || index == 8 || index == 20 || index == 23 ||
       index == 24) &&
      sys_ != nullptr) {
    const u32 instruction = sys_->read32_instruction(current_pc_);
    source_rs_value = gpr_[(instruction >> 21) & 0x1Fu];
    source_rt_value = gpr_[(instruction >> 16) & 0x1Fu];
  }
  trace_perimeter(current_pc_, index, gpr_[index], value, cycles_, "set_reg",
                  0, source_rs_value, source_rt_value);
  gpr_[index] = value;
}

u32 Cpu::read_cop0_reg(u32 index) const {
  switch (index) {
  case 6:
    return cop0_jumpdest_;
  case 8:
    return cop0_badvaddr_;
  case 12:
    return cop0_sr_;
  case 13:
    return cop0_cause_;
  case 14:
    return cop0_epc_;
  case 15:
    return 0x00000002; // PRId: R3000A
  default:
    return cop0_regs_[index & 31];
  }
}

void Cpu::write_cop0_reg(u32 index, u32 value) {
  switch (index) {
  case 3:
  case 5:
  case 7:
  case 9:
    // PS1: R3=BPC, R5=BDA, R7=DCIC, R9=BDAM (Breakpoint Data Address Mask).
    // Simply store the value.
    cop0_regs_[index] = value;
    break;
  case 11:
    // PS1: R11 = BPCM (Breakpoint Program Counter Mask). Not used in
    // normal game execution.  Simply store the value.
    cop0_regs_[index] = value;
    break;
  case 6:
    //this debug-oriented register is not software-writable in normal guest execution.
    break;
  case 8:
    // BadVaddr is exception-written, not guest-written.
    break;
  case 12: {
    // PS1 SR write mask: bits 0-5, 8-15, 16, 22, 25, 28-31 are writable.
    // Bits 6-7, 20-21, 23-24, 26-27 are hardwired to 0.
    static constexpr u32 kSRWriteMask =
        0b1111'0010'0111'1111'1111'1111'0011'1111u;
    cop0_sr_ = (cop0_sr_ & ~kSRWriteMask) | (value & kSRWriteMask);
    break;
  }
  case 13:
    // Only SW interrupt pending bits are writable.
    cop0_cause_ = (cop0_cause_ & ~0x300u) | (value & 0x300u);
    break;
  case 14:
    // EPC is exception-written, not guest-written.
    break;
  default:
    cop0_regs_[index & 31] = value;
    break;
  }
}

void Cpu::raise_cop_unusable(u32 cop_index) {
  cop0_cause_ = (cop0_cause_ & ~(0x3u << 28)) | ((cop_index & 0x3u) << 28);
  exception(Exception::CopUnusable);
}

void Cpu::advance_load_delay() {
  if (cpu_diag_enabled() && load_.reg == 31) {
    const bool suspicious_ra =
        (load_.value == 0u) || !is_plausible_exec_addr(load_.value);
    if (suspicious_ra) {
      log_suspicious_ra_write(sys_, current_pc_, gpr_[31], load_.value,
                              gpr_[29]);
    }
  }
  if (cpu_diag_enabled() && load_.reg == 30 && (load_.value & 3u) != 0u) {
    log_suspicious_s8_write(sys_, current_pc_ - 4u, gpr_[30], load_.value,
                            gpr_[29], gpr_[31], "load commit");
  }
  if (cpu_diag_enabled() && load_.reg == 5 && (load_.value & 3u) != 0u) {
    static u32 unaligned_load_count = 0;
    if (unaligned_load_count < 64u) {
      ++unaligned_load_count;
      LOG_WARN(
          "CPU: UNALIGNED reg[%u] LOAD pc=0x%08X old=0x%08X loaded=0x%08X "
          "a1=0x%08X a2=0x%08X s8=0x%08X ra=0x%08X sp=0x%08X cyc=%llu",
          load_.reg, current_pc_, gpr_[load_.reg], load_.value, gpr_[5],
          gpr_[6], gpr_[30], gpr_[31], gpr_[29],
          static_cast<unsigned long long>(cycles_));
    }
  }
  if (load_.reg != 0) {
    trace_perimeter(load_.source_pc, load_.reg, gpr_[load_.reg], load_.value,
                    cycles_, "advance", load_.source_addr);
    gpr_[load_.reg] = load_.value;
  }
  load_ = next_load_;
  next_load_ = {0, 0};
}

void Cpu::flush_load_delay() {
  next_load_ = {0, 0};
  if (cpu_diag_enabled() && load_.reg == 31) {
    const bool suspicious_ra =
        (load_.value == 0u) || !is_plausible_exec_addr(load_.value);
    if (suspicious_ra) {
      log_suspicious_ra_write(sys_, current_pc_, gpr_[31], load_.value,
                              gpr_[29]);
    }
  }
  if (cpu_diag_enabled() && load_.reg == 30 && (load_.value & 3u) != 0u) {
    log_suspicious_s8_write(sys_, current_pc_ - 4u, gpr_[30], load_.value,
                            gpr_[29], gpr_[31], "exception load flush");
  }
  if (cpu_diag_enabled() && load_.reg == 5 && (load_.value & 3u) != 0u) {
    static u32 unaligned_flush_count = 0;
    if (unaligned_flush_count < 64u) {
      ++unaligned_flush_count;
      LOG_WARN(
          "CPU: UNALIGNED reg[%u] FLUSH pc=0x%08X old=0x%08X flushed=0x%08X "
          "a1=0x%08X a2=0x%08X s8=0x%08X ra=0x%08X sp=0x%08X cyc=%llu",
          load_.reg, current_pc_, gpr_[load_.reg], load_.value, gpr_[5],
          gpr_[6], gpr_[30], gpr_[31], gpr_[29],
          static_cast<unsigned long long>(cycles_));
    }
  }
  if (load_.reg != 0) {
    trace_perimeter(load_.source_pc, load_.reg, gpr_[load_.reg], load_.value,
                    cycles_, "flush", load_.source_addr);
    gpr_[load_.reg] = load_.value;
  }
  load_ = {0, 0};
}

void Cpu::schedule_load(u32 index, u32 value, u32 source_addr) {
  if (index == 0) {
    next_load_ = {0, 0};
    return;
  }
  if (load_.reg == index) {
    load_.reg = 0;
  }
  next_load_ = {index, value, current_pc_, source_addr};
}

void Cpu::add_cycle_penalty(u32 cycles) {
  if (executing_step_) {
    cycle_penalty_ += cycles;
  } else {
    cycles_ += cycles;
  }
}

bool Cpu::is_mapped_main_ram_addr(u32 addr) const {
  // The RAM window follows the RAM_SIZE register: the 2 MB of RAM is mirrored
  // through an 8 MB window (games such as THPS2 put their stack at 0x807FFFF0),
  // and every mirror is real RAM with the same bus timing.
  const u32 mapped_size =
      sys_ != nullptr ? sys_->jit_mapped_main_ram_size() : 0x00200000u;
  return (addr & 0x1FFFFFFFu) < mapped_size;
}

u32 Cpu::device_read_wait(u32 phys, u32 bytes) {
  // Totals from the console log minus the load's own cycle, for the bus
  // settings the BIOS leaves behind. 8-bit devices repeat the access for every
  // byte, the 16-bit SPU for every halfword.
  const auto by_size = [bytes](u32 byte, u32 half, u32 word) {
    return bytes == 1u ? byte : bytes == 2u ? half : word;
  };
  phys = psx::mask_address(phys);
  if (phys < 0x1F000000u) {
    return 0u;
  }
  if (phys < 0x1F800000u) { // expansion 1
    return by_size(6u, 12u, 24u);
  }
  if (phys < 0x1F801000u) { // scratchpad
    return 0u;
  }
  if (phys < 0x1F802000u) {
    if (phys >= 0x1F801C00u) {
      // SPU. The log's 32-bit figure comes from an unaligned address, so it
      // may be an LWL/LWR pair; the bus settings work out to the same total.
      return by_size(17u, 17u, 38u);
    }
    if (phys >= 0x1F801800u && phys < 0x1F801804u) { // CD-ROM
      return by_size(7u, 13u, 25u);
    }
    return kIoReadWait;
  }
  if (phys < 0x1F804000u) { // expansion 2
    return by_size(10u, 25u, 55u);
  }
  if (phys >= 0x1FA00000u && phys < 0x1FC00000u) { // expansion 3
    return by_size(5u, 5u, 9u);
  }
  if (phys >= 0x1FC00000u && phys < 0x1FC80000u) { // BIOS ROM
    return by_size(6u, 12u, 24u);
  }
  return 0u; // cache control and unmapped space
}

u32 Cpu::cpu_data_read_penalty(u32 addr, u32 bytes) const {
  return is_mapped_main_ram_addr(addr) ? kRamReadWait
                                       : device_read_wait(addr, bytes);
}

u32 Cpu::cpu_data_write_penalty(u32 addr) const {
  // PS1 stores to main RAM take ~3 cycles total. Our store ops have a
  // 2-cycle baseline from instruction_cycles(), so add 1 extra cycle
  // for the bus access cost.
  return is_mapped_main_ram_addr(addr) ? 1u : 0u;
}

bool Cpu::gte_data_reg_reads_result(u32 reg) {
  switch (reg) {
  case 7:  // OTZ
  case 8:  // IR0
  case 9:  // IR1
  case 10: // IR2
  case 11: // IR3
  case 12: // SXY0
  case 13: // SXY1
  case 14: // SXY2
  case 15: // SXYP
  case 16: // SZ0
  case 17: // SZ1
  case 18: // SZ2
  case 19: // SZ3
  case 20: // RGB0
  case 21: // RGB1
  case 22: // RGB2
  case 24: // MAC0
  case 25: // MAC1
  case 26: // MAC2
  case 27: // MAC3
  case 28: // IRGB
  case 29: // ORGB
    return true;
  default:
    return false;
  }
}

bool Cpu::gte_ctrl_reg_reads_result(u32 reg) {
  return reg == 31; // FLAG
}

u32 Cpu::gte_input_stall_cycles() const {
  constexpr u64 kCop2IssueCycles = 2;
  const u64 ready_cycle =
      cycles_ + static_cast<u64>(cycle_penalty_) + kCop2IssueCycles;
  if (gte_input_ready_cycle_ <= ready_cycle) {
    return 0;
  }
  return static_cast<u32>(gte_input_ready_cycle_ - ready_cycle);
}

u32 Cpu::gte_result_stall_cycles() const {
  constexpr u64 kCop2IssueCycles = 2;
  const u64 ready_cycle =
      cycles_ + static_cast<u64>(cycle_penalty_) + kCop2IssueCycles;
  if (gte_result_ready_cycle_ <= ready_cycle) {
    return 0;
  }
  return static_cast<u32>(gte_result_ready_cycle_ - ready_cycle);
}

u32 Cpu::muldiv_stall_cycles() const {
  const u64 issue_cycle = cycles_ + static_cast<u64>(cycle_penalty_) + 1u;
  if (muldiv_result_ready_cycle_ <= issue_cycle) {
    return 0;
  }
  return static_cast<u32>(muldiv_result_ready_cycle_ - issue_cycle);
}

void Cpu::stall_until_muldiv_complete() {
  add_cycle_penalty(muldiv_stall_cycles());
}

void Cpu::mark_muldiv_result_pending(u32 ticks) {
  muldiv_result_ready_cycle_ =
      cycles_ + static_cast<u64>(cycle_penalty_) + static_cast<u64>(ticks);
}

u32 Cpu::mult_result_ticks(s32 value) {
  if (value < 0) {
    return (value >= -2048) ? 6u : ((value >= -1048576) ? 9u : 13u);
  }
  return (value < 0x800) ? 6u : ((value < 0x100000) ? 9u : 13u);
}

u32 Cpu::multu_result_ticks(u32 value) {
  return (value < 0x800) ? 6u : ((value < 0x100000) ? 9u : 13u);
}

u32 Cpu::div_result_ticks() { return 36u; }

bool Cpu::instruction_cacheable(u32 addr) const {
  if (addr >= 0xA0000000u && addr < 0xC0000000u) {
    return false;
  }
  const u32 phys = psx::mask_address(addr);
  return phys < 0x00800000u || (phys >= 0x1F800000u && phys < 0x1F801000u);
}

void Cpu::invalidate_icache_line(u32 addr) {
  const u32 index = (addr >> 4) & 0xFFu;
  icache_[index].valid = false;
  if (++icache_generation_[index] == 0u) {
    icache_generation_[index] = 1u;
  }
  if (recompiler_backend_) {
    recompiler_backend_->invalidate_range(addr & ~0x0Fu, 16u);
  }
}

u32 Cpu::gte_command_cycles(u32 instruction) {
  switch (instruction & 0x3Fu) {
  case 0x01: return 15; // RTPS
  case 0x06: return 8;  // NCLIP
  case 0x0C: return 6;  // OP
  case 0x10: return 8;  // DPCS
  case 0x11: return 8;  // INTPL
  case 0x12: return 8;  // MVMVA
  case 0x13: return 19; // NCDS
  case 0x14: return 13; // CDP
  case 0x16: return 44; // NCDT
  case 0x1B: return 17; // NCCS
  case 0x1C: return 11; // CC
  case 0x1E: return 14; // NCS
  case 0x20: return 30; // NCT
  case 0x28: return 5;  // SQR
  case 0x29: return 8;  // DCPL
  case 0x2A: return 17; // DPCT
  case 0x2D: return 5;  // AVSZ3
  case 0x2E: return 6;  // AVSZ4
  case 0x30: return 23; // RTPT
  case 0x3D: return 5;  // GPF
  case 0x3E: return 5;  // GPL
  case 0x3F: return 39; // NCCT
  default:
    return 2;
  }
}

void Cpu::begin_branch(bool taken, u32 target) {
  pending_delay_slot_ = true;
  pending_branch_taken_ = taken;
  pending_branch_pc_ = current_pc_;
  if (taken) {
    next_pc_ = target;
  }
  if (g_cpu_backend_compare_irq_on_branch && sys_ != nullptr) {
    sys_->irq().request(Interrupt::VBlank);
  }
}

// ── Memory Access ──────────────────────────────────────────────────

u32 Cpu::fetch32(u32 addr) {
  if (addr & 3) {
    cop0_badvaddr_ = addr;
    exception(Exception::AddrLoadErr);
    return 0;
  }
  if (!instruction_cacheable(addr)) {
    return sys_->read32_instruction(addr);
  }

  const u32 index = (addr >> 4) & 0xFFu;
  const u32 word_index = (addr >> 2) & 0x03u;
  const u32 tag = psx::mask_address(addr) & ~0x0Fu;
  auto &line = icache_[index];
  if (!line.valid || line.tag != tag) {
    const u32 base = addr & ~0x0Fu;
    line.tag = tag;
    for (u32 word = 0; word < 4u; ++word) {
      line.words[word] = sys_->read32_instruction(base + word * 4u);
    }
    line.valid = true;
    if (++icache_generation_[index] == 0u) {
      icache_generation_[index] = 1u;
    }
    add_cycle_penalty(4u);
  }
  return line.words[word_index];
}

u32 Cpu::load32(u32 addr) {
  if (addr & 3) {
    cop0_badvaddr_ = addr;
    exception(Exception::AddrLoadErr);
    return 0;
  }
  add_cycle_penalty(cpu_data_read_penalty(addr, 4u));
  u32 value = sys_->read32(addr);
  if (g_log_fmv_diagnostics && current_pc_ == 0x00000DE8u &&
      (addr & 0x1FFFFFFFu) == 0x00000018u && value == 0x00000001u) {
    static u32 rr4_slot18_sentinel_logs = 0;
    if (rr4_slot18_sentinel_logs < 32u) {
      ++rr4_slot18_sentinel_logs;
      LOG_WARN(
          "CPU: rr4 slot18 sentinel addr=0x%08X val=0x%08X pass-through pc=0x%08X "
          "ra=0x%08X s3=0x%08X cyc=%llu",
          addr, value, current_pc_, gpr_[31], gpr_[19],
          static_cast<unsigned long long>(cycles_));
    }
  }
  if (g_log_fmv_diagnostics && current_pc_ == 0x00000E28u &&
      (addr & 0x1FFFFFFFu) == 0x000A6518u && value == 0x00000001u) {
    static u32 rr4_next_sentinel_logs = 0;
    if (rr4_next_sentinel_logs < 32u) {
      ++rr4_next_sentinel_logs;
      LOG_WARN(
          "CPU: rr4 next sentinel addr=0x%08X val=0x%08X pass-through pc=0x%08X "
          "ra=0x%08X s1=0x%08X s3=0x%08X cyc=%llu",
          addr, value, current_pc_, gpr_[31], gpr_[17], gpr_[19],
          static_cast<unsigned long long>(cycles_));
    }
  }
  if (g_log_fmv_diagnostics && current_pc_ == 0x8008B8FCu &&
      (addr & 0x1FFFFFFFu) == 0x000A6518u && value == 0x00000001u) {
    static u32 rr4_node_head_reader_logs = 0;
    if (rr4_node_head_reader_logs < 32u) {
      ++rr4_node_head_reader_logs;
      LOG_WARN(
          "CPU: rr4 head sentinel addr=0x%08X val=0x%08X pass-through pc=0x%08X "
          "ra=0x%08X s1=0x%08X s2=0x%08X s3=0x%08X cyc=%llu",
          addr, value, current_pc_, gpr_[31], gpr_[17], gpr_[18], gpr_[19],
          static_cast<unsigned long long>(cycles_));
    }
  }
  return value;
}

u16 Cpu::load16(u32 addr) {
  if (addr & 1) {
    cop0_badvaddr_ = addr;
    exception(Exception::AddrLoadErr);
    return 0;
  }
  add_cycle_penalty(cpu_data_read_penalty(addr, 2u));
  return sys_->read16(addr);
}

u8 Cpu::load8(u32 addr) {
  add_cycle_penalty(cpu_data_read_penalty(addr, 1u));
  return sys_->read8(addr);
}

void Cpu::store32(u32 addr, u32 value) {
  if (addr & 3) {
    cop0_badvaddr_ = addr;
    exception(Exception::AddrStoreErr);
    return;
  }
  // Check if cache is isolated (COP0 SR bit 16)
  // When Isc=1, stores target the ICache and invalidate the line.
  // The BIOS FlushCache routine relies on this to invalidate all lines.
  if (cop0_sr_ & (1u << 16)) {
    invalidate_icache_line(addr);
    return;
  }
  sys_->write32(addr, value);
  add_cycle_penalty(cpu_data_write_penalty(addr));
}

void Cpu::store16(u32 addr, u16 value) {
  if (g_log_fmv_diagnostics) {
    rr4_diag::on_store16(rr4_diag_state_, current_pc_, addr, value, gpr_,
                         cycles_, *sys_);
  }

  if (addr & 1) {
    cop0_badvaddr_ = addr;
    exception(Exception::AddrStoreErr);
    return;
  }
  if (cop0_sr_ & (1u << 16)) {
    // Isc=1: stores hit the ICache and invalidate the line.
    invalidate_icache_line(addr);
    return;
  }
  sys_->write16(addr, value);
  add_cycle_penalty(cpu_data_write_penalty(addr));
}

void Cpu::store8(u32 addr, u8 value) {
  if (cop0_sr_ & (1u << 16)) {
    // Isc=1: stores hit the ICache and invalidate the line.
    invalidate_icache_line(addr);
    return;
  }
  sys_->write8(addr, value);
  add_cycle_penalty(cpu_data_write_penalty(addr));
}

// ── Exception Handling ─────────────────────────────────────────────

void Cpu::exception(Exception cause) {
  static u32 logged_exception_count = 0;
  exception_raised_ = true;

  // An exception flushes a pending load on the R3000A.  Preserve the state
  // observed by the faulting instruction first: otherwise the diagnostic
  // register dump can show the value committed by that flush rather than the
  // register value used to form BadVAddr.
  u32 fault_gpr[32];
  std::memcpy(fault_gpr, gpr_, sizeof(fault_gpr));
  const PendingLoad fault_load = load_;
  const PendingLoad fault_next_load = next_load_;
  flush_load_delay();
  // Clear synthetic GTE timing anchors so the exception handler never inherits
  // phantom result/input stall constraints from the interrupted code path.
  gte_result_ready_cycle_ = cycles_;
  gte_input_ready_cycle_ = cycles_;
  std::memcpy(exception_return_regs_, gpr_, sizeof(gpr_));
  exception_return_hi_ = hi_;
  exception_return_lo_ = lo_;
  exception_return_sr_ = cop0_sr_;
  exception_return_bd_ = in_delay_slot_;
  exception_return_valid_ = true;

  u32 handler;
  if (cop0_sr_ & (1u << 22)) { // BEV bit
    handler = 0xBFC00180;
  } else {
    // PS1/R3000A general exception vector when BEV=0.
    handler = 0x80000080;
  }

  // Shift the Interrupt Enable/Kernel-User mode stack in SR.
  // R3000A: IEc/KUc → IEp/KUp, new IEc=0, KUc=0 (kernel mode, interrupts off).
  u32 mode = cop0_sr_ & 0x3F;
  cop0_sr_ &= ~0x3Fu;
  cop0_sr_ |= (mode << 2) & 0x3F;

  // Set cause register
  if (cause != Exception::CopUnusable) {
    cop0_cause_ &= ~(0x3u << 28); // CE field is only meaningful for CopUnusable.
  }
  cop0_cause_ = (cop0_cause_ & ~0x7Cu) | (static_cast<u32>(cause) << 2);

  // Set EPC
  if (in_delay_slot_) {
    cop0_epc_ = active_branch_pc_ != 0 ? active_branch_pc_ : (current_pc_ - 4);
    cop0_cause_ |= (1u << 31); // BD (Branch Delay) bit
    // TAR is set to the address of the instruction in the delay slot (PC of current instruction + 4).
    // This is the "next instruction to execute if the exception hadn't occurred".
    cop0_jumpdest_ = current_pc_ + 4;
  } else {
    cop0_epc_ = current_pc_;
    cop0_cause_ &= ~(1u << 31);
  }
  exception_return_epc_ = cop0_epc_;
  if (telemetry_ != nullptr) {
    telemetry_->note_exception(static_cast<u32>(cause), cop0_epc_);
  }

  // Jump to exception handler
  if (cause != Exception::Interrupt && logged_exception_count < 32) {
    ++logged_exception_count;
    LOG_WARN(
        "CPU: exception cause=%s pc=0x%08X handler=0x%08X sr=0x%08X sp=0x%08X ra=0x%08X",
        exception_name(cause), current_pc_, handler, cop0_sr_, gpr_[29],
        gpr_[31]);
  }
  if (g_log_fmv_diagnostics && cause == Exception::Syscall &&
      cycles_ >= 390000000ull &&
      (current_pc_ >= 0x800970B0u && current_pc_ <= 0x80097110u)) {
    static u32 rr4_syscall_logs = 0;
    if (rr4_syscall_logs < 128u) {
      ++rr4_syscall_logs;
      LOG_WARN(
          "CPU: rr4-syscall pc=0x%08X epc=0x%08X cyc=%llu "
          "v0=0x%08X v1=0x%08X a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X "
          "t0=0x%08X t1=0x%08X t2=0x%08X ra=0x%08X sp=0x%08X "
          "lowB0=0x%08X lowB4=0x%08X lowB8=0x%08X lowBC=0x%08X lowC0=0x%08X",
          current_pc_, cop0_epc_, static_cast<unsigned long long>(cycles_),
          gpr_[2], gpr_[3], gpr_[4], gpr_[5], gpr_[6], gpr_[7], gpr_[8],
          gpr_[9], gpr_[10], gpr_[31], gpr_[29], sys_->read32(0x000000B0u),
          sys_->read32(0x000000B4u), sys_->read32(0x000000B8u),
          sys_->read32(0x000000BCu), sys_->read32(0x000000C0u));
    }
  }
  if (cause == Exception::AddrLoadErr) {
    static u32 last_adel_pc = 0xFFFFFFFFu;
    static u32 last_adel_bad_vaddr = 0xFFFFFFFFu;
    static u32 last_adel_sr = 0xFFFFFFFFu;
    static u32 repeated_adel_count = 0;
    const bool same_adel = current_pc_ == last_adel_pc &&
                           cop0_badvaddr_ == last_adel_bad_vaddr &&
                           cop0_sr_ == last_adel_sr;
    if (!same_adel) {
      if (repeated_adel_count > 0) {
        LOG_WARN("CPU: repeated previous AdEL exception count=%u",
                 repeated_adel_count);
      }
      last_adel_pc = current_pc_;
      last_adel_bad_vaddr = cop0_badvaddr_;
      last_adel_sr = cop0_sr_;
      repeated_adel_count = 0;
      LOG_WARN("CPU: AdEL exception pc=0x%08X bad_vaddr=0x%08X sr=0x%08X cyc=%llu",
               current_pc_, cop0_badvaddr_, cop0_sr_,
               static_cast<unsigned long long>(cycles_));
      if (sys_ != nullptr) {
        const u32 phys_pc = current_pc_ & 0x1FFFFFFFu;
        const u32 fault_instruction = sys_->read32(phys_pc);
        const u32 fault_rs = (fault_instruction >> 21) & 0x1Fu;
        const u32 fault_rt = (fault_instruction >> 16) & 0x1Fu;
        const u32 fault_addr =
            fault_gpr[fault_rs] + static_cast<u32>(
                                      static_cast<s32>(static_cast<s16>(
                                          fault_instruction & 0xFFFFu)));
        LOG_WARN(
            "CPU: AdEL pre-fault epc=0x%08X cause=0x%08X ra=0x%08X sp=0x%08X "
            "v0=0x%08X v1=0x%08X a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X",
            cop0_epc_, cop0_cause_, fault_gpr[31], fault_gpr[29],
            fault_gpr[2], fault_gpr[3], fault_gpr[4], fault_gpr[5],
            fault_gpr[6], fault_gpr[7]);
        LOG_WARN(
            "CPU: AdEL pre-fault saved s0=0x%08X s1=0x%08X s2=0x%08X s3=0x%08X "
            "s4=0x%08X s5=0x%08X s6=0x%08X s7=0x%08X s8=0x%08X",
            fault_gpr[16], fault_gpr[17], fault_gpr[18], fault_gpr[19],
            fault_gpr[20], fault_gpr[21], fault_gpr[22], fault_gpr[23],
            fault_gpr[30]);
        LOG_WARN(
            "CPU: AdEL operand instr=0x%08X rs=%u base=0x%08X rt=%u "
            "effective=0x%08X pending_load=r%u:0x%08X next_load=r%u:0x%08X",
            fault_instruction, fault_rs, fault_gpr[fault_rs], fault_rt,
            fault_addr, fault_load.reg, fault_load.value, fault_next_load.reg,
            fault_next_load.value);
        LOG_WARN(
            "CPU: last GTE command pc=0x%08X instr=0x%08X opcode=0x%02X "
            "cyc=%llu",
            last_gte_command_pc_, last_gte_command_,
            last_gte_command_ & 0x3Fu,
            static_cast<unsigned long long>(last_gte_command_cycle_));
        if (last_gte_command_pc_ == g_gte_sqr_trace.pc) {
          log_gte_sqr_trace();
          log_collision_selection_trace(sys_);
        }
        log_spatial_grid_high_index_trace();
        log_register_provenance(
            sys_, std::array<u32, 16>{fault_rs, 1u, 2u, 3u, 9u, 4u, 5u,
                                       6u,       7u, 8u, 20u, 23u, 24u,
                                       29u,      30u, 31u});
        LOG_WARN(
            "CPU: AdEL code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
            phys_pc - 0x08u, sys_->read32(phys_pc - 0x08u), phys_pc - 0x04u,
            sys_->read32(phys_pc - 0x04u), phys_pc + 0x00u,
            sys_->read32(phys_pc + 0x00u), phys_pc + 0x04u,
            sys_->read32(phys_pc + 0x04u), phys_pc + 0x08u,
            sys_->read32(phys_pc + 0x08u));
        log_stack_window(sys_, "CPU: AdEL pre-fault frame", fault_gpr[29]);
        dump_perimeter_trace("perimeter_crash_dump.txt");
      }
    } else {
      ++repeated_adel_count;
      if ((repeated_adel_count & (repeated_adel_count - 1u)) == 0u) {
        LOG_WARN(
            "CPU: AdEL exception repeated count=%u pc=0x%08X bad_vaddr=0x%08X "
            "sr=0x%08X cyc=%llu",
            repeated_adel_count, current_pc_, cop0_badvaddr_, cop0_sr_,
            static_cast<unsigned long long>(cycles_));
      }
    }
  } else if (cause == Exception::AddrStoreErr) {
    LOG_WARN("CPU: AdES exception pc=0x%08X bad_vaddr=0x%08X sr=0x%08X cyc=%llu",
             current_pc_, cop0_badvaddr_, cop0_sr_,
             static_cast<unsigned long long>(cycles_));
    dump_perimeter_trace("perimeter_crash_dump.txt");
  } else if (cause == Exception::ReservedInst) {
    static u32 last_ri_pc = 0xFFFFFFFFu;
    static u32 last_ri_instr = 0xFFFFFFFFu;
    static u32 repeated_ri_count = 0;
    const u32 instr = sys_ != nullptr ? sys_->read32(current_pc_) : 0u;
    const bool same_ri = current_pc_ == last_ri_pc && instr == last_ri_instr;
    if (!same_ri) {
      if (repeated_ri_count > 0) {
        LOG_WARN("CPU: repeated previous ReservedInst count=%u",
                 repeated_ri_count);
      }
      last_ri_pc = current_pc_;
      last_ri_instr = instr;
      repeated_ri_count = 0;
      LOG_WARN(
          "CPU: ReservedInst pc=0x%08X instr=0x%08X sr=0x%08X cyc=%llu "
          "ra=0x%08X sp=0x%08X",
          current_pc_, instr, cop0_sr_, static_cast<unsigned long long>(cycles_),
          gpr_[31], gpr_[29]);
      if (sys_ != nullptr) {
        const u32 phys_pc = current_pc_ & 0x1FFFFFFFu;
        LOG_WARN(
            "CPU: ReservedInst ctx epc=0x%08X cause=0x%08X v0=0x%08X v1=0x%08X "
            "a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X",
            cop0_epc_, cop0_cause_, gpr_[2], gpr_[3], gpr_[4], gpr_[5],
            gpr_[6], gpr_[7]);
        LOG_WARN(
            "CPU: ReservedInst saved s0=0x%08X s1=0x%08X s2=0x%08X s3=0x%08X "
            "s4=0x%08X s5=0x%08X s6=0x%08X s7=0x%08X",
            gpr_[16], gpr_[17], gpr_[18], gpr_[19], gpr_[20], gpr_[21],
            gpr_[22], gpr_[23]);
        LOG_WARN(
            "CPU: ReservedInst code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
            phys_pc - 0x08u, sys_->read32(phys_pc - 0x08u), phys_pc - 0x04u,
            sys_->read32(phys_pc - 0x04u), phys_pc + 0x00u,
            sys_->read32(phys_pc + 0x00u), phys_pc + 0x04u,
            sys_->read32(phys_pc + 0x04u), phys_pc + 0x08u,
            sys_->read32(phys_pc + 0x08u));
        log_stack_window(sys_, "CPU: ReservedInst frame", gpr_[29]);
        sys_->debug_log_recent_ram_writes(gpr_[29], 0x40u, "CPU");
        if (is_main_ram_addr(current_pc_)) {
          sys_->debug_log_recent_ram_writes(current_pc_, 0x40u, "CPU");
        }
        log_dma_context(sys_, current_pc_, instr, gpr_);
      }
    } else {
      ++repeated_ri_count;
      if ((repeated_ri_count & (repeated_ri_count - 1u)) == 0u) {
        LOG_WARN(
            "CPU: ReservedInst repeated count=%u pc=0x%08X instr=0x%08X",
            repeated_ri_count, current_pc_, instr);
      }
    }
  }

  pc_ = handler;
  next_pc_ = handler + 4;
  in_delay_slot_ = false;
  pending_delay_slot_ = false;
  pending_branch_taken_ = false;
  pending_branch_pc_ = 0;
  active_branch_pc_ = 0;
}

bool Cpu::check_irq() {
  // On R3000A, interrupts require IEc=1 (bit 0 of SR).
  // KUc (bit 1) does not gate interrupts.
  bool iec = cop0_sr_ & 1;
  if (!iec)
    return false;

  // Check if any interrupt is pending and unmasked
  // COP0 Cause bits 8-15 (IP) & SR bits 8-15 (IM)
  u32 pending = cop0_cause_ & cop0_sr_ & 0xFF00;
  return pending != 0;
}

// The R3000A has already issued a GTE command by the time an interrupt is
// taken at it: the command completes, EPC still points at it, and the kernel
// (and games' own handlers) step EPC over it. Vectoring without running it
// silently drops the command (e.g. a vertex-morph INTPL, leaving stale MACs).
void Cpu::execute_gte_before_interrupt() {
  if ((pc_ & 3u) != 0u || (cop0_sr_ & (1u << 30)) == 0u) {
    return;
  }
  u32 instruction = 0u;
  if (!read_visible_instruction_for_backend(pc_, instruction)) {
    instruction = sys_->read32_instruction(pc_);
  }
  if ((instruction >> 26) == 0x12u && (instruction & (1u << 25)) != 0u) {
    gte.execute(instruction);
  }
}

// ── Main Step ──────────────────────────────────────────────────────

u32 Cpu::step() {
  static u64 trace_step_counter = 0;
  static u32 trace_last_pc = 0;
  static u32 trace_last_instr = 0;
  static u64 trace_repeat = 0;
  static u32 prev_pc_for_diag = 0;
  const bool cpu_diag = cpu_diag_enabled();
  executing_step_ = true;
  current_pc_ = pc_;
  g_diag_current_pc = current_pc_;
  exception_raised_ = false;
  cycle_penalty_ = 0;
  in_delay_slot_ = pending_delay_slot_;
  active_branch_pc_ = pending_branch_pc_;
  pending_delay_slot_ = false;
  pending_branch_taken_ = false;
  pending_branch_pc_ = 0;
  if (g_log_fmv_diagnostics && cycles_ >= 390000000ull) {
    static bool low_vec_seen_nonzero = false;
    static bool low_vec_zero_transition_logged = false;
    const u32 low_b0 = sys_->read32(0x000000B0u);
    const u32 low_b4 = sys_->read32(0x000000B4u);
    const u32 low_b8 = sys_->read32(0x000000B8u);
    const u32 low_bc = sys_->read32(0x000000BCu);
    const u32 low_c0 = sys_->read32(0x000000C0u);
    const bool low_vec_all_zero =
        low_b0 == 0u && low_b4 == 0u && low_b8 == 0u && low_bc == 0u &&
        low_c0 == 0u;
    if (!low_vec_all_zero) {
      low_vec_seen_nonzero = true;
    } else if (low_vec_seen_nonzero && !low_vec_zero_transition_logged) {
      low_vec_zero_transition_logged = true;
      LOG_WARN(
          "CPU: low-vec zero transition pc=0x%08X prev=0x%08X cyc=%llu "
          "lowB0=0x%08X lowB4=0x%08X lowB8=0x%08X lowBC=0x%08X lowC0=0x%08X "
          "sr=0x%08X cause=0x%08X ra=0x%08X sp=0x%08X",
          current_pc_, prev_pc_for_diag, static_cast<unsigned long long>(cycles_),
          low_b0, low_b4, low_b8, low_bc, low_c0, cop0_sr_, cop0_cause_,
          gpr_[31], gpr_[29]);
      sys_->debug_log_recent_ram_writes(0x000000B0u, 0x20u, "CPU");
    }
  }

  // Check for hardware interrupts
  if (sys_->irq_pending()) {
    cop0_cause_ |= (1u << 10); // Set IP2 (hardware interrupt line)
    if (g_log_fmv_diagnostics) {
      static u32 cpu_irq_log = 0;
      if (cpu_irq_log < 32) {
        LOG_WARN("CPU: irq_pending -> IP2 set cause=0x%08X sr=0x%08X cyc=%llu",
            cop0_cause_, cop0_sr_, static_cast<unsigned long long>(cycles_));
        ++cpu_irq_log;
      }
    }
  } else {
    cop0_cause_ &= ~(1u << 10);
  }

  // Hardware interrupts are sampled between instructions. If a branch delay slot
  // is about to execute, let it retire first so EPC/BD describe the branch path
  // correctly instead of vectoring out from the delay slot pre-fetch.
  if (!in_delay_slot_ && check_irq()) {
    if (g_log_fmv_diagnostics) {
      static u32 cpu_irq_entry_log = 0;
      if (cpu_irq_entry_log < 32) {
        LOG_WARN("CPU: IRQ entry cause=0x%08X sr=0x%08X pc=0x%08X cyc=%llu",
            cop0_cause_, cop0_sr_, current_pc_, static_cast<unsigned long long>(cycles_));
        ++cpu_irq_entry_log;
      }
      static u32 cpu_irq_entry_late_log = 0;
      if (cycles_ >= 390000000ull && cpu_irq_entry_late_log < 256u) {
        LOG_WARN(
            "CPU: late IRQ entry cause=0x%08X sr=0x%08X pc=0x%08X cyc=%llu "
            "ra=0x%08X sp=0x%08X v0=0x%08X a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X",
            cop0_cause_, cop0_sr_, current_pc_,
            static_cast<unsigned long long>(cycles_), gpr_[31], gpr_[29],
            gpr_[2], gpr_[4], gpr_[5], gpr_[6], gpr_[7]);
        ++cpu_irq_entry_late_log;
      }
    }
    execute_gte_before_interrupt();
    exception(Exception::Interrupt);
    constexpr u32 irq_cycles = 2;
    cycles_ += irq_cycles;
    executing_step_ = false;
    return irq_cycles;
  }

  const u32 phys_pc = current_pc_ & 0x1FFFFFFFu;
  const u32 bios_vector = gpr_[10] & 0x1FFFFFFFu;
  const u32 bios_call = gpr_[9] & 0xFFu;
  if (g_log_fmv_diagnostics && phys_pc == 0x000000B0u &&
      bios_vector == 0x000000B0u && bios_call == 0x17u &&
      exception_return_valid_ && cycles_ >= 390000000ull) {
    static u32 bios_rfe_visit_logs = 0;
    if (bios_rfe_visit_logs < 192u) {
      ++bios_rfe_visit_logs;
      LOG_WARN(
          "CPU: BIOS B0:17 visit pc=0x%08X cyc=%llu epc=0x%08X bd=%u sr=0x%08X "
          "ra=0x%08X sp=0x%08X irq=%u",
          current_pc_, static_cast<unsigned long long>(cycles_),
          exception_return_epc_, exception_return_bd_ ? 1u : 0u,
          exception_return_sr_, gpr_[31], gpr_[29], sys_->irq_pending() ? 1u : 0u);
    }
  }

  // Fetch instruction
  u32 instruction = fetch32(pc_);
  if (exception_raised_) {
    constexpr u32 fault_cycles = 2;
    cycles_ += fault_cycles;
    executing_step_ = false;
    return fault_cycles;
  }

  if (g_log_fmv_diagnostics || cpu_diag) {
    rr4_diag::on_step(rr4_diag_state_, current_pc_, instruction, gpr_, cycles_,
                      cpu_diag, cop0_sr_, cop0_cause_, sys_->irq_pending(),
                      *sys_);
  }

  if (cpu_diag) {
    if (current_pc_ >= 0xBFC02B58u && current_pc_ <= 0xBFC02B7Cu) {
      static bool logged_bios_low_stub_loop = false;
      if (!logged_bios_low_stub_loop) {
        logged_bios_low_stub_loop = true;
        LOG_WARN(
            "CPU: bios low-stub loop prev_pc=0x%08X pc=0x%08X instr=0x%08X sp=0x%08X ra=0x%08X",
            prev_pc_for_diag, current_pc_, instruction, gpr_[29], gpr_[31]);
        LOG_WARN(
            "CPU: bios low-stub regs a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X t0=0x%08X t1=0x%08X t2=0x%08X t3=0x%08X t4=0x%08X t5=0x%08X t6=0x%08X t7=0x%08X",
            gpr_[4], gpr_[5], gpr_[6], gpr_[7], gpr_[8], gpr_[9], gpr_[10],
            gpr_[11], gpr_[12], gpr_[13], gpr_[14], gpr_[15]);
        LOG_WARN(
            "CPU: bios low-stub code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
            0x1FC02B58u, sys_->read32(0x1FC02B58u), 0x1FC02B5Cu,
            sys_->read32(0x1FC02B5Cu), 0x1FC02B60u, sys_->read32(0x1FC02B60u),
            0x1FC02B64u, sys_->read32(0x1FC02B64u), 0x1FC02B68u,
            sys_->read32(0x1FC02B68u));
        LOG_WARN(
            "CPU: bios low-stub code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
            0x1FC02B6Cu, sys_->read32(0x1FC02B6Cu), 0x1FC02B70u,
            sys_->read32(0x1FC02B70u), 0x1FC02B74u, sys_->read32(0x1FC02B74u),
            0x1FC02B78u, sys_->read32(0x1FC02B78u), 0x1FC02B7Cu,
            sys_->read32(0x1FC02B7Cu));
      }
    }
    if (current_pc_ != 0u && !is_plausible_exec_addr(current_pc_)) {
      static bool logged_implausible_pc_entry = false;
      if (!logged_implausible_pc_entry) {
        logged_implausible_pc_entry = true;
        LOG_WARN(
            "CPU: implausible pc entry prev_pc=0x%08X pc=0x%08X instr=0x%08X branch_pc=0x%08X sp=0x%08X ra=0x%08X",
            prev_pc_for_diag, current_pc_, instruction, active_branch_pc_,
            gpr_[29], gpr_[31]);
        if (prev_pc_for_diag != 0u) {
          const u32 prev_base = prev_pc_for_diag & 0x1FFFFFFFu;
          LOG_WARN(
              "CPU: prev code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
              prev_base - 0x08u, sys_->read32(prev_base - 0x08u),
              prev_base - 0x04u, sys_->read32(prev_base - 0x04u), prev_base,
              sys_->read32(prev_base), prev_base + 0x04u,
              sys_->read32(prev_base + 0x04u), prev_base + 0x08u,
              sys_->read32(prev_base + 0x08u));
          sys_->debug_log_recent_ram_writes(prev_base, 0x20u);
        }
        if (active_branch_pc_ != 0u) {
          const u32 branch_base = active_branch_pc_ & 0x1FFFFFFFu;
          LOG_WARN(
              "CPU: branch code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
              branch_base - 0x08u, sys_->read32(branch_base - 0x08u),
              branch_base - 0x04u, sys_->read32(branch_base - 0x04u),
              branch_base, sys_->read32(branch_base), branch_base + 0x04u,
              sys_->read32(branch_base + 0x04u), branch_base + 0x08u,
              sys_->read32(branch_base + 0x08u));
          sys_->debug_log_recent_ram_writes(branch_base, 0x20u);
        }
        log_stack_window(sys_, "CPU: implausible pc frame", gpr_[29]);
      }
    }
    if (current_pc_ < 0x00002000u && !is_known_low_exec_addr(current_pc_)) {
      static u32 low_exec_log_count = 0;
      static u32 last_low_exec_pc = 0xFFFFFFFFu;
      if (current_pc_ != last_low_exec_pc && low_exec_log_count < 32u) {
        last_low_exec_pc = current_pc_;
        ++low_exec_log_count;
        const u32 phys_pc = current_pc_ & 0x1FFFFFFFu;
        LOG_WARN(
            "CPU: entered unexpected low exec prev_pc=0x%08X pc=0x%08X "
            "instr=0x%08X sp=0x%08X ra=0x%08X epc=0x%08X cause=0x%08X",
            prev_pc_for_diag, current_pc_, instruction, gpr_[29], gpr_[31],
            cop0_epc_, cop0_cause_);
        LOG_WARN(
            "CPU: low exec code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
            phys_pc - 0x08u, sys_->read32(phys_pc - 0x08u), phys_pc - 0x04u,
            sys_->read32(phys_pc - 0x04u), phys_pc + 0x00u,
            sys_->read32(phys_pc + 0x00u), phys_pc + 0x04u,
            sys_->read32(phys_pc + 0x04u), phys_pc + 0x08u,
            sys_->read32(phys_pc + 0x08u));
        log_stack_window(sys_, "CPU: low exec frame", gpr_[29]);
      }
    }
    if (current_pc_ == 0x00000000u) {
      log_zero_pc_execution(sys_, instruction, gpr_, cop0_sr_, cop0_cause_,
                            cop0_epc_);
    }
    if (current_pc_ >= 0x80015298u && current_pc_ <= 0x800152B8u) {
    static bool logged_low_helper_caller_entry = false;
    if (!logged_low_helper_caller_entry) {
      logged_low_helper_caller_entry = true;
      LOG_WARN(
          "CPU: near low-helper caller prev_pc=0x%08X pc=0x%08X instr=0x%08X sp=0x%08X ra=0x%08X",
          prev_pc_for_diag, current_pc_, instruction, gpr_[29], gpr_[31]);
      LOG_WARN(
          "CPU: caller code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001529Cu, sys_->read32(0x0001529Cu), 0x000152A0u,
          sys_->read32(0x000152A0u), 0x000152A4u, sys_->read32(0x000152A4u),
          0x000152A8u, sys_->read32(0x000152A8u), 0x000152ACu,
          sys_->read32(0x000152ACu));
      LOG_WARN(
          "CPU: caller code %08X=%08X %08X=%08X %08X=%08X",
          0x000152B0u, sys_->read32(0x000152B0u), 0x000152B4u,
          sys_->read32(0x000152B4u), 0x000152B8u, sys_->read32(0x000152B8u));
      log_stack_window(sys_, "CPU: caller frame", gpr_[29]);
    }
    }
    if (g_log_fmv_diagnostics && current_pc_ >= 0x80115240u &&
        current_pc_ <= 0x80115270u) {
      static bool logged_rr4_lowclr_caller = false;
      if (!logged_rr4_lowclr_caller) {
        logged_rr4_lowclr_caller = true;
        LOG_WARN(
            "CPU: rr4-lowclr caller prev_pc=0x%08X pc=0x%08X instr=0x%08X cyc=%llu "
            "sp=0x%08X ra=0x%08X v0=0x%08X v1=0x%08X a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X "
            "s0=0x%08X s1=0x%08X s2=0x%08X s3=0x%08X",
            prev_pc_for_diag, current_pc_, instruction,
            static_cast<unsigned long long>(cycles_), gpr_[29], gpr_[31],
            gpr_[2], gpr_[3], gpr_[4], gpr_[5], gpr_[6], gpr_[7], gpr_[16],
            gpr_[17], gpr_[18], gpr_[19]);
        LOG_WARN(
            "CPU: rr4-lowclr caller code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
            0x00115240u, sys_->read32(0x00115240u), 0x00115244u,
            sys_->read32(0x00115244u), 0x00115248u, sys_->read32(0x00115248u),
            0x0011524Cu, sys_->read32(0x0011524Cu), 0x00115250u,
            sys_->read32(0x00115250u));
        LOG_WARN(
            "CPU: rr4-lowclr caller code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
            0x00115254u, sys_->read32(0x00115254u), 0x00115258u,
            sys_->read32(0x00115258u), 0x0011525Cu, sys_->read32(0x0011525Cu),
            0x00115260u, sys_->read32(0x00115260u), 0x00115264u,
            sys_->read32(0x00115264u));
        LOG_WARN(
            "CPU: rr4-lowclr caller code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
            0x00115268u, sys_->read32(0x00115268u), 0x0011526Cu,
            sys_->read32(0x0011526Cu), 0x00115270u, sys_->read32(0x00115270u),
            0x00115274u, sys_->read32(0x00115274u), 0x00115278u,
            sys_->read32(0x00115278u));
      }
    }
    if (current_pc_ >= 0x8001EC98u && current_pc_ <= 0x8001ECC0u) {
    static bool logged_low_helper_chain_entry = false;
    if (!logged_low_helper_chain_entry) {
      logged_low_helper_chain_entry = true;
      LOG_WARN(
          "CPU: near 0x8001ECA4 chain prev_pc=0x%08X pc=0x%08X instr=0x%08X sp=0x%08X ra=0x%08X",
          prev_pc_for_diag, current_pc_, instruction, gpr_[29], gpr_[31]);
      LOG_WARN(
          "CPU: chain code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001EC9Cu, sys_->read32(0x0001EC9Cu), 0x0001ECA0u,
          sys_->read32(0x0001ECA0u), 0x0001ECA4u, sys_->read32(0x0001ECA4u),
          0x0001ECA8u, sys_->read32(0x0001ECA8u), 0x0001ECACu,
          sys_->read32(0x0001ECACu));
      LOG_WARN(
          "CPU: chain code %08X=%08X %08X=%08X %08X=%08X",
          0x0001ECB0u, sys_->read32(0x0001ECB0u), 0x0001ECB4u,
          sys_->read32(0x0001ECB4u), 0x0001ECB8u, sys_->read32(0x0001ECB8u));
      log_stack_window(sys_, "CPU: chain frame", gpr_[29]);
    }
    }
    if (current_pc_ >= 0x8001ECBCu && current_pc_ <= 0x8001ED10u) {
    static bool logged_low_helper_chain_tail = false;
    if (!logged_low_helper_chain_tail) {
      logged_low_helper_chain_tail = true;
      LOG_WARN(
          "CPU: near low-helper chain tail prev_pc=0x%08X pc=0x%08X instr=0x%08X sp=0x%08X ra=0x%08X",
          prev_pc_for_diag, current_pc_, instruction, gpr_[29], gpr_[31]);
      LOG_WARN(
          "CPU: chain tail %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001ECBCu, sys_->read32(0x0001ECBCu), 0x0001ECC0u,
          sys_->read32(0x0001ECC0u), 0x0001ECC4u, sys_->read32(0x0001ECC4u),
          0x0001ECC8u, sys_->read32(0x0001ECC8u), 0x0001ECCCu,
          sys_->read32(0x0001ECCCu));
      LOG_WARN(
          "CPU: chain tail %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001ECD0u, sys_->read32(0x0001ECD0u), 0x0001ECD4u,
          sys_->read32(0x0001ECD4u), 0x0001ECD8u, sys_->read32(0x0001ECD8u),
          0x0001ECDCu, sys_->read32(0x0001ECDCu), 0x0001ECE0u,
          sys_->read32(0x0001ECE0u));
      LOG_WARN(
          "CPU: chain tail %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001ECE4u, sys_->read32(0x0001ECE4u), 0x0001ECE8u,
          sys_->read32(0x0001ECE8u), 0x0001ECECu, sys_->read32(0x0001ECECu),
          0x0001ECF0u, sys_->read32(0x0001ECF0u));
      LOG_WARN(
          "CPU: chain tail %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001ECF4u, sys_->read32(0x0001ECF4u), 0x0001ECF8u,
          sys_->read32(0x0001ECF8u), 0x0001ECFCu, sys_->read32(0x0001ECFCu),
          0x0001ED00u, sys_->read32(0x0001ED00u), 0x0001ED04u,
          sys_->read32(0x0001ED04u));
      LOG_WARN(
          "CPU: chain tail %08X=%08X %08X=%08X %08X=%08X",
          0x0001ED08u, sys_->read32(0x0001ED08u), 0x0001ED0Cu,
          sys_->read32(0x0001ED0Cu), 0x0001ED10u, sys_->read32(0x0001ED10u));
      LOG_WARN(
          "CPU: chain tail regs a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X t0=0x%08X t1=0x%08X",
          gpr_[4], gpr_[5], gpr_[6], gpr_[7], gpr_[8], gpr_[9]);
      log_stack_window(sys_, "CPU: chain tail frame", gpr_[29]);
    }
    }
    if (current_pc_ >= 0x8001EE88u && current_pc_ <= 0x8001EF30u) {
    static bool logged_stack_zero_path = false;
    if (!logged_stack_zero_path) {
      logged_stack_zero_path = true;
      LOG_WARN(
          "CPU: near stack-zero helper prev_pc=0x%08X pc=0x%08X instr=0x%08X sp=0x%08X ra=0x%08X",
          prev_pc_for_diag, current_pc_, instruction, gpr_[29], gpr_[31]);
      LOG_WARN(
          "CPU: stack-zero regs a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X t0=0x%08X t1=0x%08X t2=0x%08X t3=0x%08X v0=0x%08X v1=0x%08X",
          gpr_[4], gpr_[5], gpr_[6], gpr_[7], gpr_[8], gpr_[9], gpr_[10],
          gpr_[11], gpr_[2], gpr_[3]);
      LOG_WARN(
          "CPU: stack-zero code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001EE88u, sys_->read32(0x0001EE88u), 0x0001EE8Cu,
          sys_->read32(0x0001EE8Cu), 0x0001EE90u, sys_->read32(0x0001EE90u),
          0x0001EE94u, sys_->read32(0x0001EE94u), 0x0001EE98u,
          sys_->read32(0x0001EE98u));
      LOG_WARN(
          "CPU: stack-zero code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001EE9Cu, sys_->read32(0x0001EE9Cu), 0x0001EEA0u,
          sys_->read32(0x0001EEA0u), 0x0001EEA4u, sys_->read32(0x0001EEA4u),
          0x0001EEA8u, sys_->read32(0x0001EEA8u), 0x0001EEACu,
          sys_->read32(0x0001EEACu));
      LOG_WARN(
          "CPU: stack-zero code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001EEB0u, sys_->read32(0x0001EEB0u), 0x0001EEB4u,
          sys_->read32(0x0001EEB4u), 0x0001EEB8u, sys_->read32(0x0001EEB8u),
          0x0001EEBCu, sys_->read32(0x0001EEBCu), 0x0001EEC0u,
          sys_->read32(0x0001EEC0u));
      LOG_WARN(
          "CPU: stack-zero code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001EEC4u, sys_->read32(0x0001EEC4u), 0x0001EEC8u,
          sys_->read32(0x0001EEC8u), 0x0001EECCu, sys_->read32(0x0001EECCu),
          0x0001EED0u, sys_->read32(0x0001EED0u), 0x0001EED4u,
          sys_->read32(0x0001EED4u));
      LOG_WARN(
          "CPU: stack-zero code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001EED8u, sys_->read32(0x0001EED8u), 0x0001EEDCu,
          sys_->read32(0x0001EEDCu), 0x0001EEE0u, sys_->read32(0x0001EEE0u),
          0x0001EEE4u, sys_->read32(0x0001EEE4u), 0x0001EEE8u,
          sys_->read32(0x0001EEE8u));
      LOG_WARN(
          "CPU: stack-zero code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001EEECu, sys_->read32(0x0001EEECu), 0x0001EEF0u,
          sys_->read32(0x0001EEF0u), 0x0001EEF4u, sys_->read32(0x0001EEF4u),
          0x0001EEF8u, sys_->read32(0x0001EEF8u), 0x0001EEFCu,
          sys_->read32(0x0001EEFCu));
      LOG_WARN(
          "CPU: stack-zero code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001EF00u, sys_->read32(0x0001EF00u), 0x0001EF04u,
          sys_->read32(0x0001EF04u), 0x0001EF08u, sys_->read32(0x0001EF08u),
          0x0001EF0Cu, sys_->read32(0x0001EF0Cu), 0x0001EF10u,
          sys_->read32(0x0001EF10u));
      LOG_WARN(
          "CPU: stack-zero code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001EF14u, sys_->read32(0x0001EF14u), 0x0001EF18u,
          sys_->read32(0x0001EF18u), 0x0001EF1Cu, sys_->read32(0x0001EF1Cu),
          0x0001EF20u, sys_->read32(0x0001EF20u), 0x0001EF24u,
          sys_->read32(0x0001EF24u));
      LOG_WARN(
          "CPU: stack-zero code %08X=%08X %08X=%08X %08X=%08X",
          0x0001EF28u, sys_->read32(0x0001EF28u), 0x0001EF2Cu,
          sys_->read32(0x0001EF2Cu), 0x0001EF30u, sys_->read32(0x0001EF30u));
      log_stack_window(sys_, "CPU: stack-zero frame", gpr_[29]);
      sys_->debug_log_recent_ram_writes(gpr_[4], 0x40u);
      sys_->debug_log_recent_ram_writes(gpr_[5], 0x40u);
    }
    }
    if (current_pc_ >= 0x8001D9F0u && current_pc_ <= 0x8001DA24u) {
    static bool logged_source_prep_head = false;
    if (!logged_source_prep_head) {
      logged_source_prep_head = true;
      LOG_WARN(
          "CPU: near source-prep head prev_pc=0x%08X pc=0x%08X instr=0x%08X sp=0x%08X ra=0x%08X",
          prev_pc_for_diag, current_pc_, instruction, gpr_[29], gpr_[31]);
      LOG_WARN(
          "CPU: source-prep regs a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X t0=0x%08X t1=0x%08X t2=0x%08X t3=0x%08X s0=0x%08X s1=0x%08X",
          gpr_[4], gpr_[5], gpr_[6], gpr_[7], gpr_[8], gpr_[9], gpr_[10],
          gpr_[11], gpr_[16], gpr_[17]);
      LOG_WARN(
          "CPU: source-prep code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001D9F0u, sys_->read32(0x0001D9F0u), 0x0001D9F4u,
          sys_->read32(0x0001D9F4u), 0x0001D9F8u, sys_->read32(0x0001D9F8u),
          0x0001D9FCu, sys_->read32(0x0001D9FCu), 0x0001DA00u,
          sys_->read32(0x0001DA00u));
      LOG_WARN(
          "CPU: source-prep code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001DA04u, sys_->read32(0x0001DA04u), 0x0001DA08u,
          sys_->read32(0x0001DA08u), 0x0001DA0Cu, sys_->read32(0x0001DA0Cu),
          0x0001DA10u, sys_->read32(0x0001DA10u), 0x0001DA14u,
          sys_->read32(0x0001DA14u));
      LOG_WARN(
          "CPU: source-prep ram %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x000F11E0u, sys_->read32(0x000F11E0u), 0x000F11E4u,
          sys_->read32(0x000F11E4u), 0x000F11E8u, sys_->read32(0x000F11E8u),
          0x000F11ECu, sys_->read32(0x000F11ECu));
      LOG_WARN(
          "CPU: source-prep ram %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x000F11F0u, sys_->read32(0x000F11F0u), 0x000F11F4u,
          sys_->read32(0x000F11F4u), 0x000F11F8u, sys_->read32(0x000F11F8u),
          0x000F11FCu, sys_->read32(0x000F11FCu));
      sys_->debug_log_recent_ram_writes(0x000F11E0u, 0x60u);
    }
    }
    if (current_pc_ >= 0x8001DAB8u && current_pc_ <= 0x8001DAE0u) {
    static bool logged_source_prep_tail = false;
    if (!logged_source_prep_tail) {
      logged_source_prep_tail = true;
      LOG_WARN(
          "CPU: near source-prep tail prev_pc=0x%08X pc=0x%08X instr=0x%08X sp=0x%08X ra=0x%08X",
          prev_pc_for_diag, current_pc_, instruction, gpr_[29], gpr_[31]);
      LOG_WARN(
          "CPU: source-tail regs a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X s0=0x%08X s1=0x%08X s2=0x%08X s3=0x%08X",
          gpr_[4], gpr_[5], gpr_[6], gpr_[7], gpr_[16], gpr_[17], gpr_[18],
          gpr_[19]);
      LOG_WARN(
          "CPU: source-tail code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001DAB8u, sys_->read32(0x0001DAB8u), 0x0001DABCu,
          sys_->read32(0x0001DABCu), 0x0001DAC0u, sys_->read32(0x0001DAC0u),
          0x0001DAC4u, sys_->read32(0x0001DAC4u), 0x0001DAC8u,
          sys_->read32(0x0001DAC8u));
      LOG_WARN(
          "CPU: source-tail code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x0001DACCu, sys_->read32(0x0001DACCu), 0x0001DAD0u,
          sys_->read32(0x0001DAD0u), 0x0001DAD4u, sys_->read32(0x0001DAD4u),
          0x0001DAD8u, sys_->read32(0x0001DAD8u), 0x0001DADCu,
          sys_->read32(0x0001DADCu));
      LOG_WARN(
          "CPU: source-tail ram %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x000F1200u, sys_->read32(0x000F1200u), 0x000F1204u,
          sys_->read32(0x000F1204u), 0x000F1240u, sys_->read32(0x000F1240u),
          0x000F1244u, sys_->read32(0x000F1244u));
      LOG_WARN(
          "CPU: source-tail ram %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x000F1248u, sys_->read32(0x000F1248u), 0x000F124Cu,
          sys_->read32(0x000F124Cu), 0x000F0A40u, sys_->read32(0x000F0A40u),
          0x000F0A44u, sys_->read32(0x000F0A44u));
      sys_->debug_log_recent_ram_writes(0x000F1240u, 0x80u);
      sys_->debug_log_recent_ram_writes(0x000F0A40u, 0x40u);
    }
    }
    if (current_pc_ >= 0x8001EF20u && current_pc_ <= 0x8001EF28u &&
        gpr_[5] >= 0x801FFF00u && gpr_[5] < 0x80200000u) {
    static bool logged_stack_zero_overrun = false;
    if (!logged_stack_zero_overrun) {
      logged_stack_zero_overrun = true;
      LOG_WARN(
          "CPU: stack-zero overrun pc=0x%08X instr=0x%08X sp=0x%08X ra=0x%08X a0=0x%08X a1=0x%08X v0=0x%08X v1=0x%08X t0=0x%08X t1=0x%08X t2=0x%08X t3=0x%08X",
          current_pc_, instruction, gpr_[29], gpr_[31], gpr_[4], gpr_[5],
          gpr_[2], gpr_[3], gpr_[8], gpr_[9], gpr_[10], gpr_[11]);
      LOG_WARN(
          "CPU: stack-zero src %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          (gpr_[4] + 0x00u) & 0x1FFFFFFFu, sys_->read32(gpr_[4] + 0x00u),
          (gpr_[4] + 0x04u) & 0x1FFFFFFFu, sys_->read32(gpr_[4] + 0x04u),
          (gpr_[4] + 0x08u) & 0x1FFFFFFFu, sys_->read32(gpr_[4] + 0x08u),
          (gpr_[4] + 0x0Cu) & 0x1FFFFFFFu, sys_->read32(gpr_[4] + 0x0Cu));
      LOG_WARN(
          "CPU: stack-zero dst %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          (gpr_[5] - 0x08u) & 0x1FFFFFFFu, sys_->read32(gpr_[5] - 0x08u),
          (gpr_[5] - 0x04u) & 0x1FFFFFFFu, sys_->read32(gpr_[5] - 0x04u),
          (gpr_[5] + 0x00u) & 0x1FFFFFFFu, sys_->read32(gpr_[5] + 0x00u),
          (gpr_[5] + 0x04u) & 0x1FFFFFFFu, sys_->read32(gpr_[5] + 0x04u));
    }
    }
    if (current_pc_ >= 0x80116CFCu && current_pc_ <= 0x80116D18u) {
    const bool came_from_outside =
        !(prev_pc_for_diag >= 0x80116CFCu && prev_pc_for_diag <= 0x80116D18u);
    const u32 dst_phys = gpr_[5] & 0x1FFFFFFFu;
    const bool dst_is_low_helper =
        (dst_phys >= 0x000023D0u && dst_phys <= 0x00002980u);
    const bool dst_is_stack_top =
        (gpr_[5] >= 0x801FFF00u && gpr_[5] < 0x80200000u);
    const bool dst_is_low_table =
        (dst_phys >= 0x00000100u && dst_phys < 0x00000120u);
    static bool logged_zero_helper_low = false;
    static bool logged_zero_helper_stack = false;
    static bool logged_zero_helper_low_table = false;
    const bool should_log_low = came_from_outside && dst_is_low_helper &&
                                !logged_zero_helper_low;
    const bool should_log_stack = came_from_outside && dst_is_stack_top &&
                                  !logged_zero_helper_stack;
    const bool should_log_low_table =
        came_from_outside && dst_is_low_table && !logged_zero_helper_low_table;
    if (should_log_low || should_log_stack || should_log_low_table) {
      if (should_log_low) {
        logged_zero_helper_low = true;
      }
      if (should_log_stack) {
        logged_zero_helper_stack = true;
      }
      if (should_log_low_table) {
        logged_zero_helper_low_table = true;
      }
      LOG_WARN(
          "CPU: zero-helper entry prev_pc=0x%08X pc=0x%08X instr=0x%08X sp=0x%08X ra=0x%08X a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X v0=0x%08X v1=0x%08X t0=0x%08X t1=0x%08X t2=0x%08X t3=0x%08X",
          prev_pc_for_diag, current_pc_, instruction, gpr_[29], gpr_[31],
          gpr_[4], gpr_[5], gpr_[6], gpr_[7], gpr_[2], gpr_[3], gpr_[8],
          gpr_[9], gpr_[10], gpr_[11]);
      LOG_WARN(
          "CPU: zero-helper code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x00116CFCu, sys_->read32(0x00116CFCu), 0x00116D00u,
          sys_->read32(0x00116D00u), 0x00116D04u, sys_->read32(0x00116D04u),
          0x00116D08u, sys_->read32(0x00116D08u), 0x00116D0Cu,
          sys_->read32(0x00116D0Cu), 0x00116D10u, sys_->read32(0x00116D10u));
      LOG_WARN(
          "CPU: zero-helper code %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x00116D14u, sys_->read32(0x00116D14u), 0x00116D18u,
          sys_->read32(0x00116D18u), 0x00116D1Cu, sys_->read32(0x00116D1Cu),
          0x00116D20u, sys_->read32(0x00116D20u));
      LOG_WARN(
          "CPU: zero-helper src %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          (gpr_[4] + 0x00u) & 0x1FFFFFFFu, sys_->read32(gpr_[4] + 0x00u),
          (gpr_[4] + 0x04u) & 0x1FFFFFFFu, sys_->read32(gpr_[4] + 0x04u),
          (gpr_[4] + 0x08u) & 0x1FFFFFFFu, sys_->read32(gpr_[4] + 0x08u),
          (gpr_[4] + 0x0Cu) & 0x1FFFFFFFu, sys_->read32(gpr_[4] + 0x0Cu));
      LOG_WARN(
          "CPU: zero-helper dst %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          (gpr_[5] - 0x08u) & 0x1FFFFFFFu, sys_->read32(gpr_[5] - 0x08u),
          (gpr_[5] - 0x04u) & 0x1FFFFFFFu, sys_->read32(gpr_[5] - 0x04u),
          (gpr_[5] + 0x00u) & 0x1FFFFFFFu, sys_->read32(gpr_[5] + 0x00u),
          (gpr_[5] + 0x04u) & 0x1FFFFFFFu, sys_->read32(gpr_[5] + 0x04u));
      if (should_log_low_table) {
        const u32 caller = gpr_[31] - 8u;
        LOG_WARN(
            "CPU: zero-helper low-table dst=0x%08X len=0x%08X caller=0x%08X src=0x%08X",
            dst_phys, gpr_[6], caller, gpr_[4]);
        LOG_WARN(
            "CPU: zero-helper caller code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
            caller - 0x08u, sys_->read32(caller - 0x08u), caller - 0x04u,
            sys_->read32(caller - 0x04u), caller + 0x00u,
            sys_->read32(caller + 0x00u), caller + 0x04u,
            sys_->read32(caller + 0x04u), caller + 0x08u,
            sys_->read32(caller + 0x08u));
      }
      sys_->debug_log_recent_ram_writes(gpr_[4], 0x40u);
      sys_->debug_log_recent_ram_writes(gpr_[5], 0x40u);
      if (dst_is_low_helper) {
        sys_->debug_log_recent_ram_writes(0x000023D0u, 0x80u);
        sys_->debug_log_recent_ram_writes(0x00002930u, 0x80u);
      }
    }
    }
    if (current_pc_ >= 0x000023D0u && current_pc_ <= 0x00002408u) {
    static bool logged_low_helper_leadin = false;
    if (!logged_low_helper_leadin) {
      logged_low_helper_leadin = true;
      LOG_WARN(
          "CPU: entered low-helper lead-in prev_pc=0x%08X pc=0x%08X instr=0x%08X sp=0x%08X ra=0x%08X",
          prev_pc_for_diag, current_pc_, instruction, gpr_[29], gpr_[31]);
      LOG_WARN(
          "CPU: low lead-in %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x000023D0u, sys_->read32(0x000023D0u), 0x000023D4u,
          sys_->read32(0x000023D4u), 0x000023D8u, sys_->read32(0x000023D8u),
          0x000023DCu, sys_->read32(0x000023DCu), 0x000023E0u,
          sys_->read32(0x000023E0u));
      LOG_WARN(
          "CPU: low lead-in %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x000023E4u, sys_->read32(0x000023E4u), 0x000023E8u,
          sys_->read32(0x000023E8u), 0x000023ECu, sys_->read32(0x000023ECu),
          0x000023F0u, sys_->read32(0x000023F0u), 0x000023F4u,
          sys_->read32(0x000023F4u));
      LOG_WARN(
          "CPU: low lead-in %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x000023F8u, sys_->read32(0x000023F8u), 0x000023FCu,
          sys_->read32(0x000023FCu), 0x00002400u, sys_->read32(0x00002400u),
          0x00002404u, sys_->read32(0x00002404u), 0x00002408u,
          sys_->read32(0x00002408u));
      LOG_WARN(
          "CPU: low lead-in regs a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X t6=0x%08X t7=0x%08X t8=0x%08X t9=0x%08X",
          gpr_[4], gpr_[5], gpr_[6], gpr_[7], gpr_[14], gpr_[15], gpr_[24],
          gpr_[25]);
      if (is_plausible_exec_addr(gpr_[6])) {
        LOG_WARN(
            "CPU: low lead-in a2 mem [0]=0x%08X [4]=0x%08X [8]=0x%08X [C]=0x%08X",
            sys_->read32(gpr_[6] + 0x00u), sys_->read32(gpr_[6] + 0x04u),
            sys_->read32(gpr_[6] + 0x08u), sys_->read32(gpr_[6] + 0x0Cu));
      }
      sys_->debug_log_recent_ram_writes(0x000023D0u, 0x80u);
      sys_->debug_log_recent_ram_writes(0x00002930u, 0x80u);
      log_stack_window(sys_, "CPU: low lead-in frame", gpr_[29]);
    }
    }
    if (current_pc_ >= 0x00002400u && current_pc_ <= 0x00002424u) {
    static bool logged_low_prologue_entry = false;
    if (!logged_low_prologue_entry) {
      logged_low_prologue_entry = true;
      LOG_WARN(
          "CPU: entered low-helper prologue prev_pc=0x%08X pc=0x%08X instr=0x%08X sp=0x%08X ra=0x%08X",
          prev_pc_for_diag, current_pc_, instruction, gpr_[29], gpr_[31]);
      LOG_WARN(
          "CPU: low-helper code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x00002400u, sys_->read32(0x00002400u), 0x00002404u,
          sys_->read32(0x00002404u), 0x00002408u, sys_->read32(0x00002408u),
          0x0000240Cu, sys_->read32(0x0000240Cu), 0x00002410u,
          sys_->read32(0x00002410u));
      LOG_WARN(
          "CPU: low-helper code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x00002414u, sys_->read32(0x00002414u), 0x00002418u,
          sys_->read32(0x00002418u), 0x0000241Cu, sys_->read32(0x0000241Cu),
          0x00002420u, sys_->read32(0x00002420u), 0x00002424u,
          sys_->read32(0x00002424u));
      log_stack_window(sys_, "CPU: low-helper prologue frame", gpr_[29]);
    }
    }
    if (current_pc_ >= 0x00002440u && current_pc_ <= 0x00002454u) {
    static bool logged_low_epilogue_entry = false;
    if (!logged_low_epilogue_entry) {
      logged_low_epilogue_entry = true;
      LOG_WARN(
          "CPU: entered 0x000024xx prev_pc=0x%08X pc=0x%08X instr=0x%08X sp=0x%08X ra=0x%08X",
          prev_pc_for_diag, current_pc_, instruction, gpr_[29], gpr_[31]);
      LOG_WARN(
          "CPU: low-epilogue code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x00002420u, sys_->read32(0x00002420u), 0x00002424u,
          sys_->read32(0x00002424u), 0x00002428u, sys_->read32(0x00002428u),
          0x0000242Cu, sys_->read32(0x0000242Cu), 0x00002430u,
          sys_->read32(0x00002430u), 0x00002434u, sys_->read32(0x00002434u),
          0x00002438u, sys_->read32(0x00002438u), 0x0000243Cu,
          sys_->read32(0x0000243Cu));
      LOG_WARN(
          "CPU: low-epilogue code %08X=%08X %08X=%08X %08X=%08X %08X=%08X %08X=%08X",
          0x00002440u, sys_->read32(0x00002440u), 0x00002444u,
          sys_->read32(0x00002444u), 0x00002448u, sys_->read32(0x00002448u),
          0x0000244Cu, sys_->read32(0x0000244Cu), 0x00002450u,
          sys_->read32(0x00002450u));
    }
    }
    if (current_pc_ >= 0x00002420u && current_pc_ <= 0x00002450u) {
    static bool logged_low_func_call = false;
    const bool came_from_outside =
        !(prev_pc_for_diag >= 0x00002420u && prev_pc_for_diag <= 0x00002450u);
    if (!logged_low_func_call && came_from_outside) {
      logged_low_func_call = true;
      LOG_WARN(
          "CPU: entered low helper prev_pc=0x%08X pc=0x%08X sp=0x%08X ra=0x%08X v0=0x%08X a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X",
          prev_pc_for_diag, current_pc_, gpr_[29], gpr_[31], gpr_[2], gpr_[4],
          gpr_[5], gpr_[6], gpr_[7]);
    }
    }
  }

  if (g_trace_cpu) {
    ++trace_step_counter;
    const bool same_as_last =
        (trace_step_counter > 1 && current_pc_ == trace_last_pc &&
         instruction == trace_last_instr);
    if (same_as_last) {
      ++trace_repeat;
      const u32 repeat_stride = std::max<u32>(4096u, g_trace_stride_cpu);
      if ((trace_repeat % static_cast<u64>(repeat_stride)) == 0) {
        LOG_CAT_DEBUG(LogCategory::Cpu, "CPU: repeat pc=0x%08X instr=0x%08X repeats=%llu",
                  current_pc_, instruction,
                  static_cast<unsigned long long>(trace_repeat));
      }
    } else {
      if (trace_repeat > 0) {
        LOG_CAT_DEBUG(LogCategory::Cpu, "CPU: previous pc=0x%08X instr=0x%08X repeated %llu times",
                  trace_last_pc, trace_last_instr,
                  static_cast<unsigned long long>(trace_repeat));
        trace_repeat = 0;
      }
      if (trace_step_counter <= static_cast<u64>(g_trace_burst_cpu) ||
          (g_trace_stride_cpu > 0 &&
           (trace_step_counter % static_cast<u64>(g_trace_stride_cpu)) == 0)) {
        // ------------------------------------------------------------
        // Extra diagnostic for a “stuck in NOP loop” situation.
        // The BIOS often polls a flag by executing a series of NOPs
        // (instr == 0x00000000) while the PC marches forward.
        // When we see that pattern we dump the key registers so we
        // can see what the BIOS is waiting on.
        // ------------------------------------------------------------
        if (instruction == 0u && (current_pc_ & 0x80000000u)) {
            LOG_CAT_DEBUG(LogCategory::Cpu,
                "NOP LOOP DETECTED: pc=0x%08X instr=0x%08X "
                "v0=%08X v1=%08X a0=%08X a1=%08X "
                "sr=%08X cause=%08X",
                current_pc_, instruction,
                gpr_[2], gpr_[3], gpr_[4], gpr_[5],
                cop0_sr_, cop0_cause_);
        }
        LOG_CAT_DEBUG(LogCategory::Cpu,
            "CPU: step=%llu pc=0x%08X instr=0x%08X sr=0x%08X cause=0x%08X",
            static_cast<unsigned long long>(trace_step_counter), current_pc_,
            instruction, cop0_sr_, cop0_cause_);
      }
      trace_last_pc = current_pc_;
      trace_last_instr = instruction;
    }
  }

  pc_ = next_pc_;
  next_pc_ += 4;

  // Decode and execute
  execute(instruction);

  if (!exception_raised_) {
    advance_load_delay();
  }

  const u32 consumed_cycles = instruction_cycles(instruction) + cycle_penalty_;

  cycles_ += consumed_cycles;

  // PS1 (R3000A) does NOT have COP0 Count/Compare registers.
  // R9 = BDAM (Breakpoint Data Address Mask), R11 = BPCM (Breakpoint
  // Program Counter Mask).  Neither is used in normal game execution.

  executing_step_ = false;

  prev_pc_for_diag = current_pc_;
  rr4_diag_state_.prev_pc_for_diag = current_pc_;
  return consumed_cycles;
}

// ── Instruction Dispatch ───────────────────────────────────────────

template <void (Cpu::*Handler)(u32)>
u32 Cpu::run_compiled_opcode(Cpu *cpu, u32 instruction) {
  cpu->executing_step_ = true;
  cpu->current_pc_ = cpu->pc_;
  g_diag_current_pc = cpu->current_pc_;
  cpu->exception_raised_ = false;
  cpu->cycle_penalty_ = 0;
  cpu->in_delay_slot_ = cpu->pending_delay_slot_;
  cpu->active_branch_pc_ = cpu->pending_branch_pc_;
  cpu->pending_delay_slot_ = false;
  cpu->pending_branch_taken_ = false;
  cpu->pending_branch_pc_ = 0;

  if (cpu->sys_->irq_pending()) {
    cpu->cop0_cause_ |= (1u << 10);
  } else {
    cpu->cop0_cause_ &= ~(1u << 10);
  }
  if (!cpu->in_delay_slot_ && cpu->check_irq()) {
    cpu->execute_gte_before_interrupt();
    cpu->exception(Exception::Interrupt);
    cpu->cycles_ += 2u;
    cpu->executing_step_ = false;
    return 2u;
  }
  if ((cpu->current_pc_ & 3u) != 0u) {
    (void)cpu->fetch32(cpu->current_pc_);
    cpu->cycles_ += 2u;
    cpu->executing_step_ = false;
    return 2u;
  }

  cpu->pc_ = cpu->next_pc_;
  cpu->next_pc_ += 4u;
  (cpu->*Handler)(instruction);
  if (!cpu->exception_raised_) {
    cpu->advance_load_delay();
  }
  const u32 consumed = cpu->instruction_cycles(instruction) +
                       cpu->cycle_penalty_;
  cpu->cycles_ += consumed;
  cpu->executing_step_ = false;
  cpu->rr4_diag_state_.prev_pc_for_diag = cpu->current_pc_;
  return consumed;
}

void Cpu::op_reserved_compiled(u32 instruction) {
  log_repeated_decode_warning("opcode", op(instruction), instruction,
                              current_pc_,
                              "CPU: Unhandled opcode 0x%02X instr=0x%08X at PC=0x%08X");
  log_dma_context(sys_, current_pc_, instruction, gpr_);
  if (!g_experimental_unhandled_special_returns_zero) {
    exception(Exception::ReservedInst);
  }
}

Cpu::CompiledOpcodeFn Cpu::compiled_opcode_fn(u32 instruction) {
#define V4_HANDLER(opcode, handler) \
  case opcode: return &Cpu::run_compiled_opcode<&Cpu::handler>
  switch (op(instruction)) {
    case 0x00:
      switch (funct(instruction)) {
        V4_HANDLER(0x00, op_sll);
        V4_HANDLER(0x02, op_srl);
        V4_HANDLER(0x03, op_sra);
        V4_HANDLER(0x04, op_sllv);
        V4_HANDLER(0x06, op_srlv);
        V4_HANDLER(0x07, op_srav);
        V4_HANDLER(0x08, op_jr);
        V4_HANDLER(0x09, op_jalr);
        V4_HANDLER(0x0A, op_movz);
        V4_HANDLER(0x0B, op_movn);
        V4_HANDLER(0x0C, op_syscall);
        V4_HANDLER(0x0D, op_break);
        V4_HANDLER(0x0F, op_sync);
        V4_HANDLER(0x10, op_mfhi);
        V4_HANDLER(0x11, op_mthi);
        V4_HANDLER(0x12, op_mflo);
        V4_HANDLER(0x13, op_mtlo);
        V4_HANDLER(0x18, op_mult);
        V4_HANDLER(0x19, op_multu);
        V4_HANDLER(0x1A, op_div);
        V4_HANDLER(0x1B, op_divu);
        V4_HANDLER(0x20, op_add);
        V4_HANDLER(0x21, op_addu);
        V4_HANDLER(0x22, op_sub);
        V4_HANDLER(0x23, op_subu);
        V4_HANDLER(0x24, op_and);
        V4_HANDLER(0x25, op_or);
        V4_HANDLER(0x26, op_xor);
        V4_HANDLER(0x27, op_nor);
        V4_HANDLER(0x2A, op_slt);
        V4_HANDLER(0x2B, op_sltu);
        V4_HANDLER(0x2C, op_add);
        V4_HANDLER(0x2D, op_addu);
        V4_HANDLER(0x2E, op_sub);
        V4_HANDLER(0x2F, op_subu);
        case 0x30: case 0x31: case 0x32:
        case 0x33: case 0x34: case 0x36:
          return &Cpu::run_compiled_opcode<&Cpu::op_trap_special>;
        default: return &Cpu::run_compiled_opcode<&Cpu::op_special>;
      }
    V4_HANDLER(0x01, op_bcondz);
    V4_HANDLER(0x02, op_j);
    V4_HANDLER(0x03, op_jal);
    V4_HANDLER(0x04, op_beq);
    V4_HANDLER(0x05, op_bne);
    V4_HANDLER(0x06, op_blez);
    V4_HANDLER(0x07, op_bgtz);
    V4_HANDLER(0x08, op_addi);
    V4_HANDLER(0x09, op_addiu);
    V4_HANDLER(0x0A, op_slti);
    V4_HANDLER(0x0B, op_sltiu);
    V4_HANDLER(0x0C, op_andi);
    V4_HANDLER(0x0D, op_ori);
    V4_HANDLER(0x0E, op_xori);
    V4_HANDLER(0x0F, op_lui);
    V4_HANDLER(0x10, op_cop0);
    V4_HANDLER(0x11, op_cop1);
    V4_HANDLER(0x12, op_cop2);
    V4_HANDLER(0x13, op_cop3);
    V4_HANDLER(0x14, op_beql);
    V4_HANDLER(0x15, op_bnel);
    V4_HANDLER(0x16, op_blezl);
    V4_HANDLER(0x17, op_bgtzl);
    V4_HANDLER(0x20, op_lb);
    V4_HANDLER(0x21, op_lh);
    V4_HANDLER(0x22, op_lwl);
    V4_HANDLER(0x23, op_lw);
    V4_HANDLER(0x24, op_lbu);
    V4_HANDLER(0x25, op_lhu);
    V4_HANDLER(0x26, op_lwr);
    V4_HANDLER(0x28, op_sb);
    V4_HANDLER(0x29, op_sh);
    V4_HANDLER(0x2A, op_swl);
    V4_HANDLER(0x2B, op_sw);
    V4_HANDLER(0x2E, op_swr);
    V4_HANDLER(0x30, op_lwc0);
    V4_HANDLER(0x31, op_lwc1);
    V4_HANDLER(0x32, op_lwc2);
    V4_HANDLER(0x33, op_lwc3);
    V4_HANDLER(0x38, op_swc0);
    V4_HANDLER(0x39, op_swc1);
    V4_HANDLER(0x3A, op_swc2);
    V4_HANDLER(0x3B, op_swc3);
    default: return &Cpu::run_compiled_opcode<&Cpu::op_reserved_compiled>;
  }
#undef V4_HANDLER
}

CpuRunSliceResult Cpu::run_slice(u32 max_cycles, u32 max_instructions) {
  CpuRunSliceResult result{};
  if (max_cycles == 0 || max_instructions == 0) {
    return result;
  }

  const CpuExecutionMode mode = effective_cpu_execution_mode();
  if (mode != CpuExecutionMode::Interpreter && recompiler_backend_) {
    return recompiler_backend_->run_slice(max_cycles, max_instructions);
  }

  if (telemetry_ != nullptr && telemetry_->tracks_execution()) {
    // Grim Reaper evaluation loop, kept out of step() so the normal
    // interpreter pays one branch per slice rather than one per instruction.
    while (result.cycles < max_cycles &&
           result.instructions < max_instructions) {
      const u32 pc = pc_;
      const u32 interrupts = telemetry_->interrupts_this_frame();
      const bool map_this = boot_mapper_ != nullptr && (pc & 3u) == 0u;
      if (map_this) {
        // What step() is about to fetch: the I-cache line if it holds the
        // address, otherwise memory (a refill reads it from there).
        u32 instr = 0;
        if (!read_visible_instruction_for_backend(pc, instr)) {
          instr = sys_->read32_instruction(pc);
        }
        boot_mapper_->begin_instruction(cycles_, pc, instr, gpr_, cop0_sr_);
      }
      const u32 consumed = step();
      // Nothing at `pc` ran if the step entered an interrupt or `pc` itself
      // could not be fetched (misaligned).
      if ((pc & 3u) == 0u && telemetry_->interrupts_this_frame() == interrupts) {
        telemetry_->note_exec(pc);
        if (map_this) {
          boot_mapper_->commit_instruction();
        }
      }
      result.cycles += consumed;
      ++result.instructions;
      if (sys_ != nullptr && sys_->cpu_timing_boundary_requested()) {
        break;
      }
    }
    return result;
  }

  while (result.cycles < max_cycles &&
         result.instructions < max_instructions) {
    const u32 consumed = step();
    result.cycles += consumed;
    ++result.instructions;
    // A device access can establish a new scheduler-visible deadline (SIO is
    // the important case). Return at that exact architectural boundary so the
    // System scheduler can resample the device before another instruction.
    if (sys_ != nullptr && sys_->cpu_timing_boundary_requested()) {
      break;
    }
  }
  return result;
}

u32 Cpu::read_instruction_for_backend(u32 addr) const {
  return sys_->read32_instruction(addr);
}

bool Cpu::prepare_instruction_cache_line_for_backend(u32 addr) {
  if (!instruction_cacheable(addr)) {
    return false;
  }
  const u32 index = (addr >> 4) & 0xFFu;
  const u32 tag = psx::mask_address(addr) & ~0x0Fu;
  auto &line = icache_[index];
  if (line.valid && line.tag == tag) {
    return false;
  }

  const u32 base = addr & ~0x0Fu;
  line.tag = tag;
  for (u32 word = 0; word < 4u; ++word) {
    line.words[word] = sys_->read32_instruction(base + word * 4u);
  }
  line.valid = true;
  if (++icache_generation_[index] == 0u) {
    icache_generation_[index] = 1u;
  }
  return true;
}

bool Cpu::read_visible_instruction_for_backend(u32 addr, u32 &value) const {
  if (!instruction_cacheable(addr)) {
    value = sys_->read32_instruction(addr);
    return true;
  }

  const u32 index = (addr >> 4) & 0xFFu;
  const u32 tag = psx::mask_address(addr) & ~0x0Fu;
  const auto &line = icache_[index];
  if (!line.valid || line.tag != tag) {
    return false;
  }
  value = line.words[(addr >> 2) & 0x03u];
  return true;
}

u32 Cpu::instruction_cache_generation_for_backend(u32 addr) const {
  return icache_generation_[(addr >> 4) & 0xFFu];
}

void Cpu::notify_code_write(u32 phys_or_normalized_addr, u32 size_bytes) {
  // Ordinary CPU stores and DMA writes update memory only. On the R3000A they
  // do not touch the I-cache: a cached line keeps its (possibly stale) words
  // until it is refilled, and software that loads new code flushes the cache
  // explicitly (BIOS FlushCache, via isolated-cache stores, which do
  // invalidate lines; see store8/16/32). Invalidating by line index here used
  // to evict unrelated code sharing that index on every data store.
  //
  // Translations of written pages are still invalidated: uncached (KSEG1)
  // code observes memory directly, and cached lines revalidate their words on
  // refill, so both backends keep executing exactly what the guest would.
  notify_jit_code_write_only(phys_or_normalized_addr, size_bytes);
}

void Cpu::notify_jit_code_write_only(u32 phys_or_normalized_addr,
                                     u32 size_bytes) {
  if (recompiler_backend_) {
    recompiler_backend_->invalidate_range(phys_or_normalized_addr, size_bytes);
  }
}

void Cpu::notify_cpu_backend_frame(u32 frame_index) {
  if (recompiler_backend_) {
    recompiler_backend_->begin_frame(frame_index);
  }
}

void Cpu::flush_cpu_backend() {
  if (recompiler_backend_) {
    recompiler_backend_->flush();
  }
}

bool Cpu::debug_jit_code_ranges(uintptr_t &dispatcher_begin,
                                uintptr_t &translations_begin,
                                uintptr_t &end,
                                uintptr_t *stubs_begin) const {
  return recompiler_backend_ &&
         recompiler_backend_->debug_code_ranges(dispatcher_begin,
                                                translations_begin, end,
                                                stubs_begin);
}

CpuBackendStats Cpu::cpu_backend_stats() const {
  if (effective_cpu_execution_mode() != CpuExecutionMode::Interpreter &&
      recompiler_backend_) {
    return recompiler_backend_->stats();
  }
  return CpuBackendStats{};
}

void Cpu::execute(u32 i) {
  switch (op(i)) {
  case 0x00:
    op_special(i);
    break;
  case 0x01:
    op_bcondz(i);
    break;
  case 0x02:
    op_j(i);
    break;
  case 0x03:
    op_jal(i);
    break;
  case 0x04:
    op_beq(i);
    break;
  case 0x05:
    op_bne(i);
    break;
  case 0x06:
    op_blez(i);
    break;
  case 0x07:
    op_bgtz(i);
    break;
  case 0x14:
    op_beql(i);
    break;
  case 0x15:
    op_bnel(i);
    break;
  case 0x16:
    op_blezl(i);
    break;
  case 0x17:
    op_bgtzl(i);
    break;
  case 0x08:
    op_addi(i);
    break;
  case 0x09:
    op_addiu(i);
    break;
  case 0x0A:
    op_slti(i);
    break;
  case 0x0B:
    op_sltiu(i);
    break;
  case 0x0C:
    op_andi(i);
    break;
  case 0x0D:
    op_ori(i);
    break;
  case 0x0E:
    op_xori(i);
    break;
  case 0x0F:
    op_lui(i);
    break;
  case 0x10:
    op_cop0(i);
    break;
  case 0x11:
    op_cop1(i);
    break;
  case 0x12:
    op_cop2(i);
    break;
  case 0x13:
    op_cop3(i);
    break;
  case 0x20:
    op_lb(i);
    break;
  case 0x21:
    op_lh(i);
    break;
  case 0x22:
    op_lwl(i);
    break;
  case 0x23:
    op_lw(i);
    break;
  case 0x24:
    op_lbu(i);
    break;
  case 0x25:
    op_lhu(i);
    break;
  case 0x26:
    op_lwr(i);
    break;
  case 0x28:
    op_sb(i);
    break;
  case 0x29:
    op_sh(i);
    break;
  case 0x2A:
    op_swl(i);
    break;
  case 0x2B:
    op_sw(i);
    break;
  case 0x2E:
    op_swr(i);
    break;
  case 0x30:
    op_lwc0(i);
    break;
  case 0x31:
    op_lwc1(i);
    break;
  case 0x32:
    op_lwc2(i);
    break;
  case 0x33:
    op_lwc3(i);
    break;
  case 0x38:
    op_swc0(i);
    break;
  case 0x39:
    op_swc1(i);
    break;
  case 0x3A:
    op_swc2(i);
    break;
  case 0x3B:
    op_swc3(i);
    break;
  default:
    log_repeated_decode_warning("opcode", op(i), i, current_pc_,
                                "CPU: Unhandled opcode 0x%02X instr=0x%08X at PC=0x%08X");
    log_dma_context(sys_, current_pc_, i, gpr_);
    if (g_experimental_unhandled_special_returns_zero) {
      break;
    }
    exception(Exception::ReservedInst);
    break;
  }
}

// ── SPECIAL opcodes ────────────────────────────────────────────────

void Cpu::op_special(u32 i) {
  switch (funct(i)) {
  case 0x00:
    op_sll(i);
    break;
  case 0x02:
    op_srl(i);
    break;
  case 0x03:
    op_sra(i);
    break;
  case 0x04:
    op_sllv(i);
    break;
  case 0x06:
    op_srlv(i);
    break;
  case 0x07:
    op_srav(i);
    break;
  case 0x08:
    op_jr(i);
    break;
  case 0x09:
    op_jalr(i);
    break;
  case 0x0A:
    op_movz(i);
    break;
  case 0x0B:
    op_movn(i);
    break;
  case 0x0C:
    op_syscall(i);
    break;
  case 0x0D:
    op_break(i);
    break;
  case 0x0F:
    op_sync(i);
    break;
  case 0x10:
    op_mfhi(i);
    break;
  case 0x11:
    op_mthi(i);
    break;
  case 0x12:
    op_mflo(i);
    break;
  case 0x13:
    op_mtlo(i);
    break;
  case 0x14:
  case 0x1C:
    // Seen in some title startup loops; treat as benign no-op for compatibility.
    break;
  case 0x18:
    op_mult(i);
    break;
  case 0x19:
    op_multu(i);
    break;
  case 0x1A:
    op_div(i);
    break;
  case 0x1B:
    op_divu(i);
    break;
  case 0x20:
    op_add(i);
    break;
  case 0x21:
    op_addu(i);
    break;
  case 0x22:
    op_sub(i);
    break;
  case 0x23:
    op_subu(i);
    break;
  case 0x24:
    op_and(i);
    break;
  case 0x25:
    op_or(i);
    break;
  case 0x26:
    op_xor(i);
    break;
  case 0x27:
    op_nor(i);
    break;
  case 0x28:
  case 0x29:
    // Seen in some post-exception compatibility paths with zeroed operands.
    // Treat as benign no-ops instead of cascading into a reserved-instruction
    // loop that prevents the title from recovering.
    break;
  case 0x2A:
    op_slt(i);
    break;
  case 0x2B:
    op_sltu(i);
    break;
  case 0x2C:
    // Some titles/handlers reach later-MIPS DADD opcodes. We only model
    // 32-bit GPRs, so treat these as their 32-bit arithmetic equivalents.
    op_add(i);
    break;
  case 0x2D:
    op_addu(i);
    break;
  case 0x2E:
    op_sub(i);
    break;
  case 0x2F:
    op_subu(i);
    break;
  case 0x30:
  case 0x31:
  case 0x32:
  case 0x33:
  case 0x34:
  case 0x36:
    op_trap_special(i);
    break;
  case 0x38:
    // Later-MIPS DSLL32 on a 32-bit core model. For the low 32 bits we keep,
    // shifting by 32+ always clears the result. This matches the observed
    // startup/exception probe pattern without raising ReservedInst forever.
    set_reg(rd(i), 0);
    break;
  default:
    if (g_experimental_unhandled_special_returns_zero) {
      // Experimental behavior: treat unknown SPECIAL as writing 0 to rd.
      set_reg(rd(i), 0);
      LOG_WARN("CPU: Experimental fallback for SPECIAL funct 0x%02X at PC=0x%08X (rd <- 0)",
               funct(i), current_pc_);
      log_dma_context(sys_, current_pc_, i, gpr_);
      break;
    }
    log_repeated_decode_warning(
        "special", funct(i), i, current_pc_,
        "CPU: Unhandled SPECIAL funct 0x%02X instr=0x%08X at PC=0x%08X");
    log_dma_context(sys_, current_pc_, i, gpr_);
    exception(Exception::ReservedInst);
    break;
  }
}

// ── Shift Instructions ─────────────────────────────────────────────

void Cpu::op_sll(u32 i) { set_reg(rd(i), gpr_[rt(i)] << shamt(i)); }
void Cpu::op_srl(u32 i) { set_reg(rd(i), gpr_[rt(i)] >> shamt(i)); }
void Cpu::op_sra(u32 i) {
  set_reg(rd(i), static_cast<u32>(static_cast<s32>(gpr_[rt(i)]) >> shamt(i)));
}
void Cpu::op_sllv(u32 i) {
  set_reg(rd(i), gpr_[rt(i)] << (gpr_[rs(i)] & 0x1F));
}
void Cpu::op_srlv(u32 i) {
  set_reg(rd(i), gpr_[rt(i)] >> (gpr_[rs(i)] & 0x1F));
}
void Cpu::op_srav(u32 i) {
  set_reg(rd(i), static_cast<u32>(static_cast<s32>(gpr_[rt(i)]) >>
                                  (gpr_[rs(i)] & 0x1F)));
}

// ── Jump / Branch Instructions ─────────────────────────────────────

void Cpu::op_jr(u32 i) {
  const u32 target = gpr_[rs(i)];
  if (cpu_diag_enabled()) {
    if (target == 0u) {
      log_zero_target_jump(sys_, current_pc_, gpr_, rs(i));
    }
    if (!is_plausible_exec_addr(target)) {
      log_suspicious_jump(sys_, current_pc_, gpr_, target, rs(i));
    }
    if (is_low_helper_addr(target)) {
      log_low_helper_call(sys_, current_pc_, next_pc_, gpr_, target, "jr");
    }
  }
  begin_branch(true, target);
}

void Cpu::op_jalr(u32 i) {
  const u32 target = gpr_[rs(i)];
  if (cpu_diag_enabled()) {
    if (target == 0u) {
      log_zero_target_jump(sys_, current_pc_, gpr_, rs(i));
    }
    if (!is_plausible_exec_addr(target)) {
      log_suspicious_jump(sys_, current_pc_, gpr_, target, rs(i));
    }
    if (is_low_helper_addr(target)) {
      log_low_helper_call(sys_, current_pc_, next_pc_, gpr_, target, "jalr");
    }
  }
  set_reg(rd(i), next_pc_); // Save return address
  begin_branch(true, target);
}

void Cpu::op_movz(u32 i) {
  if (gpr_[rt(i)] == 0) {
    set_reg(rd(i), gpr_[rs(i)]);
  }
}

u32 Cpu::instruction_cycles(u32 instruction) const {
  if (exception_raised_) {
    return 2;
  }

  switch (op(instruction)) {
  case 0x00:
    switch (funct(instruction)) {
    case 0x18: // MULT
    case 0x19: // MULTU
    case 0x1A: // DIV
    case 0x1B: // DIVU
      return 1;
    default:
      return 1;
    }
  // Branches take one cycle whether taken or not: the delay slot hides the
  // fetch of the target. A console runs a 250-round, 4-instruction delay loop
  // in 1000 cycles (ps1-tests "timers").
  case 0x10: // COP0
  case 0x11: // COP1
  case 0x13: // COP3
    return 2;
  case 0x12: // COP2 / GTE
    return 2;
  case 0x20: // LB
  case 0x21: // LH
  case 0x22: // LWL
  case 0x23: // LW
  case 0x24: // LBU
  case 0x25: // LHU
  case 0x26: // LWR
  case 0x30: // LWC0
    return kLoadCycles; // plus cpu_data_read_penalty()
  case 0x28: // SB
  case 0x29: // SH
  case 0x2A: // SWL
  case 0x2B: // SW
  case 0x2E: // SWR
  case 0x31: // LWC1
  case 0x32: // LWC2
  case 0x33: // LWC3
  case 0x38: // SWC0
  case 0x39: // SWC1
  case 0x3A: // SWC2
  case 0x3B: // SWC3
    return 2;
  default:
    return 1;
  }
}

void Cpu::op_movn(u32 i) {
  if (gpr_[rt(i)] != 0) {
    set_reg(rd(i), gpr_[rs(i)]);
  }
}

void Cpu::op_sync(u32 /*i*/) {
  // In-order single-core emulation: nothing to serialize.
}

void Cpu::op_trap_special(u32 i) {
  const u32 lhs = gpr_[rs(i)];
  const u32 rhs = gpr_[rt(i)];
  bool trap = false;
  switch (funct(i)) {
  case 0x30:
    trap = static_cast<s32>(lhs) >= static_cast<s32>(rhs);
    break;
  case 0x31:
    trap = lhs >= rhs;
    break;
  case 0x32:
    trap = static_cast<s32>(lhs) < static_cast<s32>(rhs);
    break;
  case 0x33:
    trap = lhs < rhs;
    break;
  case 0x34:
    trap = lhs == rhs;
    break;
  case 0x36:
    trap = lhs != rhs;
    break;
  default:
    exception(Exception::ReservedInst);
    return;
  }
  if (trap) {
    exception(Exception::Trap);
  }
}

void Cpu::op_j(u32 i) {
  const u32 target = (pc_ & 0xF0000000) | (imm26(i) << 2);
  if (cpu_diag_enabled() && is_low_helper_addr(target)) {
    log_low_helper_call(sys_, current_pc_, next_pc_, gpr_, target, "j");
  }
  begin_branch(true, target);
}

void Cpu::op_jal(u32 i) {
  const u32 target = (pc_ & 0xF0000000) | (imm26(i) << 2);
  if (cpu_diag_enabled() && is_low_helper_addr(target)) {
    log_low_helper_call(sys_, current_pc_, next_pc_, gpr_, target, "jal");
  }
  set_reg(31, next_pc_); // $ra
  begin_branch(true, target);
}

void Cpu::op_beq(u32 i) {
  const bool taken = gpr_[rs(i)] == gpr_[rt(i)];
  begin_branch(taken, pc_ + (simm(i) << 2));
}

void Cpu::op_bne(u32 i) {
  const bool taken = gpr_[rs(i)] != gpr_[rt(i)];
  begin_branch(taken, pc_ + (simm(i) << 2));
}

void Cpu::op_blez(u32 i) {
  const bool taken = static_cast<s32>(gpr_[rs(i)]) <= 0;
  begin_branch(taken, pc_ + (simm(i) << 2));
}

void Cpu::op_bgtz(u32 i) {
  const bool taken = static_cast<s32>(gpr_[rs(i)]) > 0;
  begin_branch(taken, pc_ + (simm(i) << 2));
}

void Cpu::op_beql(u32 i) {
  const bool taken = gpr_[rs(i)] == gpr_[rt(i)];
  if (taken) {
    begin_branch(true, pc_ + (simm(i) << 2));
  } else {
    // Branch-likely: not taken annuls the delay slot.
    pc_ = next_pc_;
    next_pc_ += 4;
  }
}

void Cpu::op_bnel(u32 i) {
  const bool taken = gpr_[rs(i)] != gpr_[rt(i)];
  if (taken) {
    begin_branch(true, pc_ + (simm(i) << 2));
  } else {
    pc_ = next_pc_;
    next_pc_ += 4;
  }
}

void Cpu::op_blezl(u32 i) {
  const bool taken = static_cast<s32>(gpr_[rs(i)]) <= 0;
  if (taken) {
    begin_branch(true, pc_ + (simm(i) << 2));
  } else {
    pc_ = next_pc_;
    next_pc_ += 4;
  }
}

void Cpu::op_bgtzl(u32 i) {
  const bool taken = static_cast<s32>(gpr_[rs(i)]) > 0;
  if (taken) {
    begin_branch(true, pc_ + (simm(i) << 2));
  } else {
    pc_ = next_pc_;
    next_pc_ += 4;
  }
}

void Cpu::op_bcondz(u32 i) {
  const u32 rt_field = rt(i);

  const bool bgez = (rt_field & 0x01u) != 0u;
  const bool likely = (rt_field & 0x02u) != 0u;
  const bool link = (rt_field & 0x10u) != 0u;

  const s32 val = static_cast<s32>(gpr_[rs(i)]);
  const bool taken = bgez ? (val >= 0) : (val < 0);

  // The SQR scene-query loop continues while the residual is non-negative.
  // A negative result accepts the current record and falls through to its
  // parser.  This is deliberately keyed to the live SQR PC rather than an
  // absolute overlay address: Spyro relocates this routine at runtime.
  if (bgez && !likely && !link && rs(i) == 4u && !taken &&
      g_gte_sqr_trace.valid &&
      current_pc_ == g_gte_sqr_trace.pc + 0x3Cu) {
    g_collision_selection_trace = {
        true,
        g_gte_sqr_trace.pc,
        current_pc_,
        gpr_[30],
        gpr_[29],
        static_cast<s32>(gpr_[1]),
        static_cast<s32>(gpr_[2]),
        static_cast<s32>(gpr_[3]),
        val,
        gpr_[9],
        lo_,
        cycles_ + static_cast<u64>(cycle_penalty_),
    };
  }

  if (likely && !taken) {
    // Branch-likely: not taken annuls the delay slot.
    pc_ = next_pc_;
    next_pc_ += 4;
    return;
  }

  // Keep broad REGIMM compatibility: legacy code may probe multiple rt forms.
  // Match existing emulator behavior by always writing RA for link variants.
  if (link) {
    set_reg(31, next_pc_);
  }
  begin_branch(taken, pc_ + (simm(i) << 2));
}

// ── Arithmetic Instructions ────────────────────────────────────────

void Cpu::op_addi(u32 i) {
  const s64 lhs = static_cast<s64>(static_cast<s32>(gpr_[rs(i)]));
  const s64 rhs = static_cast<s64>(simm(i));
  const s64 result = lhs + rhs;
  if (result > static_cast<s64>(INT32_MAX) ||
      result < static_cast<s64>(INT32_MIN)) {
    exception(Exception::Overflow);
    return;
  }
  set_reg(rt(i), static_cast<u32>(static_cast<s32>(result)));
}

void Cpu::op_addiu(u32 i) {
  set_reg(rt(i), gpr_[rs(i)] + static_cast<u32>(simm(i)));
}
void Cpu::op_slti(u32 i) {
  set_reg(rt(i), static_cast<s32>(gpr_[rs(i)]) < simm(i) ? 1 : 0);
}
void Cpu::op_sltiu(u32 i) {
  set_reg(rt(i), gpr_[rs(i)] < static_cast<u32>(simm(i)) ? 1 : 0);
}
void Cpu::op_andi(u32 i) { set_reg(rt(i), gpr_[rs(i)] & imm16(i)); }
void Cpu::op_ori(u32 i) { set_reg(rt(i), gpr_[rs(i)] | imm16(i)); }
void Cpu::op_xori(u32 i) { set_reg(rt(i), gpr_[rs(i)] ^ imm16(i)); }
void Cpu::op_lui(u32 i) { set_reg(rt(i), static_cast<u32>(imm16(i)) << 16); }

void Cpu::op_add(u32 i) {
  const s64 lhs = static_cast<s64>(static_cast<s32>(gpr_[rs(i)]));
  const s64 rhs = static_cast<s64>(static_cast<s32>(gpr_[rt(i)]));
  const s64 result = lhs + rhs;
  if (result > static_cast<s64>(INT32_MAX) ||
      result < static_cast<s64>(INT32_MIN)) {
    exception(Exception::Overflow);
    return;
  }
  set_reg(rd(i), static_cast<u32>(static_cast<s32>(result)));
}

void Cpu::op_addu(u32 i) { set_reg(rd(i), gpr_[rs(i)] + gpr_[rt(i)]); }

void Cpu::op_sub(u32 i) {
  const s64 lhs = static_cast<s64>(static_cast<s32>(gpr_[rs(i)]));
  const s64 rhs = static_cast<s64>(static_cast<s32>(gpr_[rt(i)]));
  const s64 result = lhs - rhs;
  if (result > static_cast<s64>(INT32_MAX) ||
      result < static_cast<s64>(INT32_MIN)) {
    exception(Exception::Overflow);
    return;
  }
  set_reg(rd(i), static_cast<u32>(static_cast<s32>(result)));
}

void Cpu::op_subu(u32 i) { set_reg(rd(i), gpr_[rs(i)] - gpr_[rt(i)]); }

// ── Logic Instructions ─────────────────────────────────────────────

void Cpu::op_and(u32 i) { set_reg(rd(i), gpr_[rs(i)] & gpr_[rt(i)]); }
void Cpu::op_or(u32 i) { set_reg(rd(i), gpr_[rs(i)] | gpr_[rt(i)]); }
void Cpu::op_xor(u32 i) { set_reg(rd(i), gpr_[rs(i)] ^ gpr_[rt(i)]); }
void Cpu::op_nor(u32 i) { set_reg(rd(i), ~(gpr_[rs(i)] | gpr_[rt(i)])); }

// ── Comparison Instructions ────────────────────────────────────────

void Cpu::op_slt(u32 i) {
  set_reg(rd(i), static_cast<s32>(gpr_[rs(i)]) < static_cast<s32>(gpr_[rt(i)])
                     ? 1
                     : 0);
}
void Cpu::op_sltu(u32 i) { set_reg(rd(i), gpr_[rs(i)] < gpr_[rt(i)] ? 1 : 0); }

// ── Multiply / Divide ──────────────────────────────────────────────

void Cpu::op_mult(u32 i) {
  const u32 lhs = gpr_[rs(i)];
  const u32 rhs = gpr_[rt(i)];
  s64 result = static_cast<s64>(static_cast<s32>(lhs)) *
               static_cast<s64>(static_cast<s32>(rhs));
  lo_ = static_cast<u32>(result);
  hi_ = static_cast<u32>(result >> 32);
  stall_until_muldiv_complete();
  mark_muldiv_result_pending(mult_result_ticks(static_cast<s32>(lhs)));
}

void Cpu::op_multu(u32 i) {
  const u32 lhs = gpr_[rs(i)];
  const u32 rhs = gpr_[rt(i)];
  u64 result = static_cast<u64>(lhs) * static_cast<u64>(rhs);
  lo_ = static_cast<u32>(result);
  hi_ = static_cast<u32>(result >> 32);
  stall_until_muldiv_complete();
  mark_muldiv_result_pending(multu_result_ticks(lhs));
}

void Cpu::op_div(u32 i) {
  s32 n = static_cast<s32>(gpr_[rs(i)]);
  s32 d = static_cast<s32>(gpr_[rt(i)]);
  if (d == 0) {
    // Division by zero
    lo_ = (n >= 0) ? 0xFFFFFFFFu : 1u;
    hi_ = static_cast<u32>(n);
  } else if (n == static_cast<s32>(0x80000000) && d == -1) {
    // Overflow
    lo_ = 0x80000000u;
    hi_ = 0;
  } else {
    lo_ = static_cast<u32>(n / d);
    hi_ = static_cast<u32>(n % d);
  }
  stall_until_muldiv_complete();
  mark_muldiv_result_pending(div_result_ticks());
}

void Cpu::op_divu(u32 i) {
  u32 n = gpr_[rs(i)];
  u32 d = gpr_[rt(i)];
  if (d == 0) {
    lo_ = 0xFFFFFFFFu;
    hi_ = n;
  } else {
    lo_ = n / d;
    hi_ = n % d;
  }
  stall_until_muldiv_complete();
  mark_muldiv_result_pending(div_result_ticks());
}

void Cpu::op_mfhi(u32 i) {
  set_reg(rd(i), hi_);
  stall_until_muldiv_complete();
}

void Cpu::op_mthi(u32 i) {
  hi_ = gpr_[rs(i)];
  stall_until_muldiv_complete();
  muldiv_result_ready_cycle_ = cycles_ + static_cast<u64>(cycle_penalty_) + 1u;
}

void Cpu::op_mflo(u32 i) {
  set_reg(rd(i), lo_);
  stall_until_muldiv_complete();
}

void Cpu::op_mtlo(u32 i) {
  lo_ = gpr_[rs(i)];
  stall_until_muldiv_complete();
  muldiv_result_ready_cycle_ = cycles_ + static_cast<u64>(cycle_penalty_) + 1u;
}

// ── Load Instructions ──────────────────────────────────────────────

void Cpu::op_lb(u32 i) {
  u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  u8 val = load8(addr);
  // Load delay: value takes effect after the next instruction
  schedule_load(rt(i), static_cast<u32>(sign_extend_8(val)), addr);
}

void Cpu::op_lbu(u32 i) {
  u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  schedule_load(rt(i), load8(addr), addr);
}

void Cpu::op_lh(u32 i) {
  u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  u16 val = load16(addr);
  if (exception_raised_)
    return;
  schedule_load(rt(i), static_cast<u32>(sign_extend_16(val)), addr);
}

void Cpu::op_lhu(u32 i) {
  u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  u16 val = load16(addr);
  if (exception_raised_)
    return;
  schedule_load(rt(i), val, addr);
}

void Cpu::op_lw(u32 i) {
  u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  const u32 phys = addr & 0x1FFFFFFFu;
  if (addr & 3u) {
    static u32 preflush_unaligned_lw_count = 0;
    if (preflush_unaligned_lw_count < 64u) {
      ++preflush_unaligned_lw_count;
      LOG_WARN(
          "CPU: PRE-FLUSH UNALIGNED LW pc=0x%08X rs=%u rs_val=0x%08X "
          "simm=0x%08X addr=0x%08X rt=%u "
          "a1=0x%08X a2=0x%08X s8=0x%08X ra=0x%08X sp=0x%08X "
          "load_reg=%u load_val=0x%08X next_reg=%u next_val=0x%08X cyc=%llu",
          current_pc_, rs(i), gpr_[rs(i)],
          static_cast<u32>(simm(i)), addr, rt(i),
          gpr_[5], gpr_[6], gpr_[30], gpr_[31], gpr_[29],
          load_.reg, load_.value, next_load_.reg, next_load_.value,
          static_cast<unsigned long long>(cycles_));
    }
  }
  if (g_log_fmv_diagnostics) {
    rr4_diag::on_op_lw(rr4_diag_state_, current_pc_, i, addr, gpr_, cycles_,
                       cop0_sr_, cop0_cause_, sys_->irq_pending());
  }
  u32 val = load32(addr);
  if (exception_raised_)
    return;
  note_spatial_grid_high_index_lookup(current_pc_, phys, val, gpr_, cycles_);
  if (cpu_diag_enabled() && rt(i) == 31 && !is_plausible_exec_addr(val)) {
    log_suspicious_ra_load(sys_, current_pc_, gpr_, addr, val);
  }
  if (g_pgxp_enabled) {
    gte.pgxp.on_lw(rt(i), phys, val);
  }
  schedule_load(rt(i), val, addr);
}

void Cpu::op_lwl(u32 i) {
  u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  u32 aligned = addr & ~3u;
  u32 val = load32(aligned);
  u32 cur = gpr_[rt(i)];
  // If there's a pending load for this register, use that value
  if (load_.reg == rt(i))
    cur = load_.value;

  u32 result;
  switch (addr & 3) {
  case 0:
    result = (cur & 0x00FFFFFF) | (val << 24);
    break;
  case 1:
    result = (cur & 0x0000FFFF) | (val << 16);
    break;
  case 2:
    result = (cur & 0x000000FF) | (val << 8);
    break;
  case 3:
    result = val;
    break;
  default:
    result = 0;
    break;
  }
  schedule_load(rt(i), result, addr);
}

void Cpu::op_lwr(u32 i) {
  u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  u32 aligned = addr & ~3u;
  u32 val = load32(aligned);
  u32 cur = gpr_[rt(i)];
  if (load_.reg == rt(i))
    cur = load_.value;

  u32 result;
  switch (addr & 3) {
  case 0:
    result = val;
    break;
  case 1:
    result = (cur & 0xFF000000) | (val >> 8);
    break;
  case 2:
    result = (cur & 0xFFFF0000) | (val >> 16);
    break;
  case 3:
    result = (cur & 0xFFFFFF00) | (val >> 24);
    break;
  default:
    result = 0;
    break;
  }
  schedule_load(rt(i), result, addr);
}

// ── Store Instructions ─────────────────────────────────────────────

void Cpu::op_sb(u32 i) {
  u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  if (g_log_fmv_diagnostics) {
    rr4_diag::on_op_sb(rr4_diag_state_, current_pc_, i, addr, gpr_,
                       cop0_sr_, cop0_cause_, sys_->irq_pending());
  }
  const u32 phys = addr & 0x1FFFFFFFu;
  if (cpu_diag_enabled() && current_pc_ == 0xBFC02B7Cu &&
      phys >= 0x00047680u && phys < 0x000476C0u) {
    static u32 bios_low_stub_sb_log_count = 0;
    if (bios_low_stub_sb_log_count < 16u) {
      ++bios_low_stub_sb_log_count;
      LOG_WARN(
          "CPU: bios low-stub sb pc=0x%08X virt=0x%08X phys=0x%08X byte=0x%02X rs=r%u base=0x%08X rt=r%u raw=0x%08X a0=0x%08X a1=0x%08X a2=0x%08X a3=0x%08X t0=0x%08X t1=0x%08X t2=0x%08X t3=0x%08X t4=0x%08X t5=0x%08X t6=0x%08X t7=0x%08X",
          current_pc_,
          addr, phys, static_cast<unsigned>(gpr_[rt(i)] & 0xFFu),
          static_cast<unsigned>(rs(i)), gpr_[rs(i)],
          static_cast<unsigned>(rt(i)), gpr_[rt(i)], gpr_[4], gpr_[5],
          gpr_[6], gpr_[7], gpr_[8], gpr_[9], gpr_[10], gpr_[11], gpr_[12],
          gpr_[13], gpr_[14], gpr_[15]);
    }
  }
  store8(addr, static_cast<u8>(gpr_[rt(i)]));
}

void Cpu::op_sh(u32 i) {
  u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  if (g_log_fmv_diagnostics) {
    rr4_diag::on_op_sh(rr4_diag_state_, current_pc_, i, addr, gpr_);
  }
  store16(addr, static_cast<u16>(gpr_[rt(i)]));
}

void Cpu::op_sw(u32 i) {
  u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  u32 store_val = gpr_[rt(i)];
  if (addr & 3u) {
    static u32 preflush_unaligned_sw_count = 0;
    if (preflush_unaligned_sw_count < 64u) {
      ++preflush_unaligned_sw_count;
      LOG_WARN(
          "CPU: PRE-FLUSH UNALIGNED SW pc=0x%08X rs=%u rs_val=0x%08X "
          "simm=0x%08X addr=0x%08X rt=%u rt_val=0x%08X "
          "a1=0x%08X a2=0x%08X s8=0x%08X ra=0x%08X sp=0x%08X "
          "load_reg=%u load_val=0x%08X next_reg=%u next_val=0x%08X cyc=%llu",
          current_pc_, rs(i), gpr_[rs(i)],
          static_cast<u32>(simm(i)), addr, rt(i), store_val,
          gpr_[5], gpr_[6], gpr_[30], gpr_[31], gpr_[29],
          load_.reg, load_.value, next_load_.reg, next_load_.value,
          static_cast<unsigned long long>(cycles_));
    }
  }
  if (g_log_fmv_diagnostics) {
    rr4_diag::on_op_sw(rr4_diag_state_, current_pc_, i, addr, store_val, gpr_,
                       cycles_, cop0_sr_, cop0_cause_, sys_->irq_pending());
  }
  store32(addr, store_val);
  if (g_pgxp_enabled && !exception_raised_) {
    gte.pgxp.on_sw(rt(i), addr & 0x1FFFFFFFu, store_val);
  }
}

void Cpu::op_swl(u32 i) {
  u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  u32 aligned = addr & ~3u;
  u32 val = load32(aligned);
  u32 reg_val = gpr_[rt(i)];

  u32 result;
  switch (addr & 3) {
  case 0:
    result = (val & 0xFFFFFF00) | (reg_val >> 24);
    break;
  case 1:
    result = (val & 0xFFFF0000) | (reg_val >> 16);
    break;
  case 2:
    result = (val & 0xFF000000) | (reg_val >> 8);
    break;
  case 3:
    result = reg_val;
    break;
  default:
    result = 0;
    break;
  }
  store32(aligned, result);
}

void Cpu::op_swr(u32 i) {
  u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  u32 aligned = addr & ~3u;
  u32 val = load32(aligned);
  u32 reg_val = gpr_[rt(i)];

  u32 result;
  switch (addr & 3) {
  case 0:
    result = reg_val;
    break;
  case 1:
    result = (val & 0x000000FF) | (reg_val << 8);
    break;
  case 2:
    result = (val & 0x0000FFFF) | (reg_val << 16);
    break;
  case 3:
    result = (val & 0x00FFFFFF) | (reg_val << 24);
    break;
  default:
    result = 0;
    break;
  }
  store32(aligned, result);
}

// ── System Instructions ────────────────────────────────────────────

void Cpu::op_syscall(u32 /*i*/) { exception(Exception::Syscall); }
void Cpu::op_break(u32 /*i*/) { exception(Exception::Break); }

// ── COP0 (System Control) ──────────────────────────────────────────

void Cpu::op_cop0(u32 i) {
  u32 sub = rs(i);
  switch (sub) {
  case 0x00: // MFC0: Move from COP0
    schedule_load(rt(i), read_cop0_reg(rd(i)));
    break;

  case 0x04: // MTC0: Move to COP0
    write_cop0_reg(rd(i), gpr_[rt(i)]);
    break;

  case 0x10: // RFE: Return from Exception
    if ((i & 0x3F) == 0x10) {
      // Pop the Interrupt Enable/Kernel-User mode stack
      u32 mode = cop0_sr_ & 0x3F;
      cop0_sr_ &= ~0x3Fu;
      cop0_sr_ |= (mode >> 2);
    }
    else {
        if (g_experimental_unhandled_special_returns_zero) {
            log_repeated_decode_warning(
                "cop0-co", i & 0x3Fu, i, current_pc_,
                "CPU: Unhandled COP0 CO funct 0x%02X instr=0x%08X at PC=0x%08X");
            break;
        }
        LOG_WARN("CPU: Unhandled COP0 CO funct 0x%02X at PC=0x%08X", i & 0x3F,
            current_pc_);
        exception(Exception::ReservedInst);
    }
    break;

  case 0x0A:
    // Compatibility nop: observed in Silent Hill startup polling loop.
    break;

  default:
    if (g_experimental_unhandled_special_returns_zero) {
      log_repeated_decode_warning(
          "cop0", sub, i, current_pc_,
          "CPU: Unhandled COP0 sub-op 0x%02X instr=0x%08X at PC=0x%08X");
      break;
    }
    LOG_WARN("CPU: Unhandled COP0 sub-op 0x%02X at PC=0x%08X", sub,
             current_pc_);
    exception(Exception::ReservedInst);
    break;
  }
}

void Cpu::op_cop1(u32 /*i*/) { raise_cop_unusable(1); }

void Cpu::op_lwc0(u32 i) {
  const u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  const u32 val = load32(addr);
  if (exception_raised_) {
    return;
  }
  write_cop0_reg(rt(i), val);
}

void Cpu::op_swc0(u32 i) {
  const u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  const u32 val = read_cop0_reg(rt(i));
  store32(addr, val);
}

void Cpu::op_lwc1(u32 /*i*/) { raise_cop_unusable(1); }
void Cpu::op_swc1(u32 /*i*/) { raise_cop_unusable(1); }

// ── COP2 (GTE) ────────────────────────────────────────────────────

void Cpu::op_cop2(u32 i) {
  u32 sub = rs(i);
  switch (sub) {
  case 0x00: // MFC2: Move from COP2 data register
    if (gte_data_reg_reads_result(rd(i))) {
      add_cycle_penalty(gte_result_stall_cycles());
    }
    if (g_pgxp_enabled) {
      gte.pgxp.on_mfc2(rd(i), rt(i), gte.read_data(rd(i)));
    }
    schedule_load(rt(i), gte.read_data(rd(i)));
    break;
  case 0x02: // CFC2: Move from COP2 control register
    if (gte_ctrl_reg_reads_result(rd(i))) {
      add_cycle_penalty(gte_result_stall_cycles());
    }
    schedule_load(rt(i), gte.read_ctrl(rd(i)));
    break;
  case 0x04: // MTC2: Move to COP2 data register
    gte.write_data(rd(i), gpr_[rt(i)]);
    if (g_pgxp_enabled) {
      gte.pgxp.on_mtc2(rd(i), rt(i), gpr_[rt(i)]);
    }
    gte_input_ready_cycle_ =
        cycles_ + static_cast<u64>(cycle_penalty_) + 6;
    break;
  case 0x06: // CTC2: Move to COP2 control register
    gte.write_ctrl(rd(i), gpr_[rt(i)]);
    gte_input_ready_cycle_ =
        cycles_ + static_cast<u64>(cycle_penalty_) + 6;
    break;
  default:
    if (sub & 0x10) {
      add_cycle_penalty(
          std::max(gte_result_stall_cycles(), gte_input_stall_cycles()));
      last_gte_command_pc_ = current_pc_;
      last_gte_command_ = i;
      last_gte_command_cycle_ =
          cycles_ + static_cast<u64>(cycle_penalty_);
      const bool is_sqr = (i & 0x3Fu) == 0x28u;
      const u32 ir1 = is_sqr ? gte.read_data(9) : 0u;
      const u32 ir2 = is_sqr ? gte.read_data(10) : 0u;
      const u32 ir3 = is_sqr ? gte.read_data(11) : 0u;
      if (is_sqr) {
        // A selection belongs to one SQR command only.  Do not let an older
        // scene-query result be printed beside an unrelated later SQR fault.
        g_collision_selection_trace = {};
      }
      if (g_profile_detailed_timing && sys_ != nullptr) {
        const auto gte_start = std::chrono::high_resolution_clock::now();
        gte.execute(i);
        const auto gte_end = std::chrono::high_resolution_clock::now();
        sys_->add_gte_profile(
            i & 0x3Fu,
            std::chrono::duration<double, std::milli>(
                gte_end - gte_start).count());
      } else {
        gte.execute(i);
      }
      if (is_sqr) {
        g_gte_sqr_trace = {true,
                           current_pc_,
                           i,
                           ir1,
                           ir2,
                           ir3,
                           gte.read_data(25),
                           gte.read_data(26),
                           gte.read_data(27),
                           gte.read_ctrl(31),
                           cycles_ + static_cast<u64>(cycle_penalty_)};
      }
      gte_result_ready_cycle_ = cycles_ + static_cast<u64>(cycle_penalty_) +
          static_cast<u64>(gte_command_cycles(i));
    } else {
      if (g_experimental_unhandled_special_returns_zero) {
        log_repeated_decode_warning(
            "cop2", sub, i, current_pc_,
            "CPU: Unhandled COP2 sub-op 0x%02X instr=0x%08X at PC=0x%08X");
        break;
      }
      LOG_WARN("CPU: Unhandled COP2 sub-op 0x%02X at PC=0x%08X", sub,
               current_pc_);
      exception(Exception::ReservedInst);
    }
    break;
  }
}

void Cpu::op_lwc2(u32 i) {
  u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  u32 val = load32(addr);
  if (exception_raised_)
    return;
  gte.write_data(rt(i), val);
  if (g_pgxp_enabled) {
    gte.pgxp.on_lwc2(rt(i), addr & 0x1FFFFFFFu, val);
  }
  gte_input_ready_cycle_ =
      cycles_ + static_cast<u64>(cycle_penalty_) + 6;
}

void Cpu::op_swc2(u32 i) {
  u32 addr = gpr_[rs(i)] + static_cast<u32>(simm(i));
  if (gte_data_reg_reads_result(rt(i))) {
    add_cycle_penalty(gte_result_stall_cycles());
  }
  u32 val = gte.read_data(rt(i));
  store32(addr, val);
  if (g_pgxp_enabled && !exception_raised_) {
    gte.pgxp.record_store(addr & 0x1FFFFFFFu, rt(i), val);
  }
}

void Cpu::op_cop3(u32 /*i*/) { raise_cop_unusable(3); }
void Cpu::op_lwc3(u32 /*i*/) { raise_cop_unusable(3); }
void Cpu::op_swc3(u32 /*i*/) { raise_cop_unusable(3); }


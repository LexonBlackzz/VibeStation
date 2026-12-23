#pragma once
#include "gte.h"
#include "rr4_diagnostics.h"
#include "types.h"
#include <array>
#include <cstddef>


// ── MIPS R3000A CPU ────────────────────────────────────────────────
// 32-bit RISC processor with COP0 (System Control) and COP2 (GTE).
// Features: 32 GPRs, HI/LO for multiply/divide, load and branch delay slots.

class System;
class CpuRecompilerBackend;
class GrimTelemetry;
class GrimBootMapper;

struct CpuRunSliceResult {
  u32 cycles = 0;
  u32 instructions = 0;
};

struct CpuHotBlockStats {
  u32 start_pc = 0;
  u32 instruction_count = 0;
  u64 entries = 0;
  u64 native_entries = 0;
  u64 runtime_rejects = 0;
  u32 runtime_reject_dominant_count = 0;
  u32 runtime_reject_secondary_count = 0;
  u32 runtime_memory_region_count = 0;
  u64 estimated_guest_instructions = 0;
  u32 native_prefix_instruction_count = 0;
  bool native_compiled = false;
  bool native_decoded_only = false;
  bool has_control_flow = false;
  bool has_memory = false;
  bool has_load = false;
  bool has_store = false;
  bool has_fallback = false;
  std::array<char, 32> shape{};
  std::array<char, 48> reject_detail{};
  std::array<char, 48> runtime_reject_detail{};
  std::array<char, 48> runtime_reject_secondary_detail{};
  std::array<char, 32> runtime_memory_region{};
  std::array<char, 160> ops{};
};

struct CpuBackendStats {
  static constexpr size_t kDecodedOpStatsCount = 96;
  static constexpr size_t kHotBlockStatsCount = 16;

  bool available = false;
  bool active = false;
  bool native_available = false;
  u32 block_count = 0;
  u32 interpreter_only_blocks = 0;
  u32 hot_block_count = 0;
  std::array<CpuHotBlockStats, kHotBlockStatsCount> hot_blocks{};
  u32 hot_block_total_count = 0;
  u64 hot_block_total_weight = 0;
  u64 decoded_blocks = 0;
  u64 native_blocks = 0;
  u64 native_compile_attempts = 0;
  u64 native_compile_successes = 0;
  u64 native_blocks_compiled = 0;
  u64 native_branch_tail_blocks_compiled = 0;
  u64 native_memory_blocks_compiled = 0;
  u64 native_constant_address_load_blocks_compiled = 0;
  u64 native_constant_address_store_blocks_compiled = 0;
  u64 native_alu_blocks_compiled = 0;
  u64 native_reduced_helper_compile_attempts = 0;
  u64 native_reduced_helper_compile_successes = 0;
  u64 native_reduced_helper_blocks_compiled = 0;
  u64 native_reduced_helper_ram_load_blocks_compiled = 0;
  u64 native_reduced_helper_rejected_blocks = 0;
  u64 native_reduced_helper_rejected_instructions = 0;
  u64 native_reduced_helper_reject_stores = 0;
  u64 native_reduced_helper_reject_load_base_written = 0;
  u64 native_reduced_helper_reject_unsupported_memory = 0;
  u64 native_branch_tail_reduced_helper_candidate_blocks = 0;
  u64 native_branch_tail_reduced_helper_rejected_blocks = 0;
  u64 native_branch_tail_reduced_helper_reject_disabled = 0;
  u64 native_branch_tail_reduced_helper_reject_memory = 0;
  u64 native_branch_tail_reduced_helper_load_candidate_blocks = 0;
  u64 native_branch_tail_reduced_helper_store_candidate_blocks = 0;
  u64 native_branch_tail_reduced_helper_mixed_load_store_candidate_blocks = 0;
  u64 native_branch_tail_reduced_helper_reject_load = 0;
  u64 native_branch_tail_reduced_helper_reject_store = 0;
  u64 native_branch_tail_reduced_helper_reject_mixed_load_store = 0;
  u64 native_branch_tail_reduced_helper_reject_load_base_written = 0;
  u64 native_branch_tail_reduced_helper_reject_unsupported_load = 0;
  u64 native_branch_tail_reduced_helper_reject_body = 0;
  u64 native_branch_tail_reduced_helper_reject_delay_slot = 0;
  u64 native_branch_tail_reduced_helper_reject_delay_slot_load = 0;
  u64 native_branch_tail_reduced_helper_load_lw = 0;
  u64 native_branch_tail_reduced_helper_load_lb = 0;
  u64 native_branch_tail_reduced_helper_load_lbu = 0;
  u64 native_branch_tail_reduced_helper_load_lh = 0;
  u64 native_branch_tail_reduced_helper_load_lhu = 0;
  u64 native_branch_tail_aggressive_reduced_helper_candidate_blocks = 0;
  u64 native_branch_tail_aggressive_reduced_helper_rejected_blocks = 0;
  u64 native_branch_tail_aggressive_reduced_helper_reject_disabled = 0;
  u64 native_branch_tail_aggressive_reduced_helper_reject_memory = 0;
  u64 native_branch_tail_aggressive_reduced_helper_reject_store = 0;
  u64 native_branch_tail_aggressive_reduced_helper_reject_store_sb = 0;
  u64 native_branch_tail_aggressive_reduced_helper_reject_store_sh = 0;
  u64 native_branch_tail_aggressive_reduced_helper_reject_store_other = 0;
  u64 native_branch_tail_aggressive_reduced_helper_reject_delay_slot_memory = 0;
  u64 native_branch_tail_aggressive_reduced_helper_reject_delay_slot_load = 0;
  u64 native_branch_tail_aggressive_reduced_helper_reject_delay_slot_store = 0;
  u64 native_branch_tail_aggressive_reduced_helper_reject_body = 0;
  u64 native_branch_tail_aggressive_reduced_helper_reject_delay_slot = 0;
  u64 native_branch_tail_aggressive_reduced_helper_load_candidate_blocks = 0;
  u64 native_branch_tail_aggressive_reduced_helper_store_candidate_blocks = 0;
  u64 native_branch_tail_aggressive_reduced_helper_mixed_load_store_candidate_blocks = 0;
  u64 native_branch_tail_aggressive_reduced_helper_store_sb = 0;
  u64 native_branch_tail_aggressive_reduced_helper_store_sh = 0;
  u64 native_branch_tail_aggressive_reduced_helper_store_sw = 0;
  u64 native_compile_failures = 0;
  u64 native_rejected_unsafe_blocks = 0;
  u64 native_to_decoded_fallbacks = 0;
  u64 native_hot_threshold_skips = 0;
  u64 native_short_block_skips = 0;
  u64 native_reject_branch = 0;
  u64 native_reject_memory = 0;
  u64 native_reject_cop0 = 0;
  u64 native_reject_cop2 = 0;
  u64 native_reject_exception_unknown = 0;
  u64 native_reject_exception_risk = 0;
  u64 native_reject_fallback_instruction = 0;
  u64 native_reject_unsupported_instruction = 0;
  u64 native_reject_unsafe_state = 0;
  u64 native_reject_pc_state = 0;
  u64 native_reject_branch_delay_state = 0;
  u64 native_reject_load_delay_state = 0;
  u64 native_reject_irq_state = 0;
  u64 native_reject_invalidated_state = 0;
  u64 native_reject_other_state = 0;
  u64 native_reject_pc_mismatch = 0;
  u64 native_reject_next_pc_mismatch = 0;
  u64 native_reject_block_start_after_branch_delay = 0;
  u64 native_reject_stale_invalid_block_state = 0;
  u64 native_reject_branch_delay_in_delay_slot = 0;
  u64 native_reject_branch_delay_pending_delay_slot = 0;
  u64 native_reject_branch_delay_pending_branch_taken = 0;
  u64 native_reject_branch_delay_pending_branch_pc = 0;
  u64 native_reject_budget = 0;
  u64 native_reject_icache = 0;
  u64 native_reject_mmio = 0;
  u64 native_reject_unaligned = 0;
  u64 native_branch_tail_rejects = 0;
  u64 native_branch_tail_disabled_fallbacks = 0;
  u64 native_branch_tail_blacklisted_fallbacks = 0;
  u64 native_all_disabled_fallbacks = 0;
  u64 native_memory_disabled_fallbacks = 0;
  u64 native_load_disabled_fallbacks = 0;
  u64 native_store_disabled_fallbacks = 0;
  u64 native_mmio_disabled_fallbacks = 0;
  u64 native_ram_disabled_fallbacks = 0;
  u64 native_load_delay_disabled_fallbacks = 0;
  u64 native_mixed_memory_disabled_fallbacks = 0;
  u64 native_alu_disabled_fallbacks = 0;
  u64 native_rejected_block_count = 0;
  u64 native_rejected_block_instructions = 0;
  u64 native_rejection_profiled_blocks = 0;
  u64 native_rejection_profiled_instructions = 0;
  u64 native_rejected_memory_only_blocks = 0;
  u64 native_rejected_prefix_blocks = 0;
  u64 native_rejected_prefix_instructions = 0;
  u64 native_rejected_prefix_total_instructions = 0;
  u64 native_rejected_single_blocker_blocks = 0;
  u64 native_rejected_single_unsupported_blocker_blocks = 0;
  u64 native_rejected_shape_straight_alu = 0;
  u64 native_rejected_shape_straight_alu_ram_load = 0;
  u64 native_rejected_shape_straight_alu_ram_store = 0;
  u64 native_rejected_shape_helper_safe_memory = 0;
  u64 native_rejected_shape_branch_tail = 0;
  u64 native_rejected_shape_fallback_control = 0;
  u64 native_rejected_shape_cop0 = 0;
  u64 native_rejected_shape_cop2 = 0;
  u64 native_rejected_shape_exception_unsafe = 0;
  std::array<u64, kDecodedOpStatsCount> native_rejected_opcode_counts{};
  std::array<u64, kDecodedOpStatsCount>
      native_rejected_first_blocker_opcode_counts{};
  u64 native_prefix_candidate_blocks = 0;
  u64 native_prefix_compiled_blocks = 0;
  u64 native_prefix_entries = 0;
  u64 native_prefix_instructions = 0;
  u64 native_prefix_exits_to_blocker = 0;
  u64 native_prefix_blocker_bne = 0;
  u64 native_prefix_blocker_beq = 0;
  u64 native_prefix_blocker_jr = 0;
  u64 native_prefix_blocker_cop2 = 0;
  u64 native_prefix_blocker_other = 0;
  u64 native_prefix_reject_too_short = 0;
  u64 native_prefix_reject_unsafe_state = 0;
  u64 native_prefix_reject_load_delay_risk = 0;
  u64 native_prefix_reject_memory_risk = 0;
  u64 native_prefix_reject_unsupported_prefix_instruction = 0;
  u64 native_prefix_ram_load_candidate_blocks = 0;
  u64 native_prefix_ram_load_entries = 0;
  u64 native_prefix_ram_load_instructions = 0;
  u64 native_prefix_ram_load_preflight_passes = 0;
  u64 native_prefix_ram_load_preflight_fallbacks = 0;
  u64 native_prefix_ram_load_preflight_mmio = 0;
  u64 native_prefix_ram_load_preflight_unaligned = 0;
  u64 native_prefix_ram_load_preflight_non_ram = 0;
  u64 native_prefix_ram_load_preflight_disabled = 0;
  u64 native_prefix_ram_load_preflight_direct_attempts = 0;
  u64 native_prefix_ram_load_preflight_full_attempts = 0;
  u64 native_prefix_ram_load_preflight_full_instructions = 0;
  u64 native_prefix_ram_load_aggressive_candidate_blocks = 0;
  u64 native_prefix_ram_load_aggressive_entries = 0;
  u64 native_prefix_ram_load_aggressive_instructions = 0;
  u64 native_prefix_ram_load_aggressive_base_written_blocks = 0;
  u64 native_prefix_ram_load_adaptive_repeated_failures = 0;
  u64 native_prefix_ram_load_adaptive_disabled_blocks = 0;
  u64 native_prefix_ram_load_adaptive_direct_entries = 0;
  u64 native_prefix_ram_load_adaptive_preflight_attempts_avoided = 0;
  u64 native_prefix_ram_load_adaptive_disable_mmio = 0;
  u64 native_prefix_ram_load_adaptive_disable_non_ram = 0;
  u64 native_prefix_ram_load_adaptive_disable_scratchpad = 0;
  u64 native_prefix_ram_load_adaptive_disable_unaligned = 0;
  u64 native_prefix_reject_load_fastpath_disabled = 0;
  u64 native_prefix_reject_load_base_written = 0;
  u64 native_prefix_reject_store = 0;
  u64 native_prefix_memory_reject_lw = 0;
  u64 native_prefix_memory_reject_lb = 0;
  u64 native_prefix_memory_reject_lbu = 0;
  u64 native_prefix_memory_reject_lh = 0;
  u64 native_prefix_memory_reject_lhu = 0;
  u64 native_prefix_memory_reject_sb = 0;
  u64 native_prefix_memory_reject_sh = 0;
  u64 native_prefix_memory_reject_sw = 0;
  u64 native_prefix_ram_load_blocker_bne = 0;
  u64 native_prefix_ram_load_blocker_beq = 0;
  u64 native_prefix_ram_load_blocker_jr = 0;
  u64 native_prefix_ram_load_blocker_cop2 = 0;
  u64 native_prefix_ram_load_blocker_other = 0;
  u64 cache_hits = 0;
  u64 cache_misses = 0;
  u64 invalidations = 0;
  u64 invalidation_queries = 0;
  u64 invalidation_fast_no_code_page_exits = 0;
  u64 invalidation_blocks_examined = 0;
  u64 invalidation_blocks_invalidated = 0;
  u64 flushes = 0;
  u64 decoded_block_entries = 0;
  u64 native_block_entries = 0;
  u64 native_chain_entries = 0;
  u64 native_linked_transitions = 0;
  u64 native_direct_link_transitions = 0;
  u64 native_chain_invocations = 0;
  u64 native_dispatch_missing_exits = 0;
  u64 native_dispatch_epoch_exits = 0;
  u64 native_dispatch_memory_exits = 0;
  u64 native_dispatch_generation_exits = 0;
  u64 native_dispatch_budget_exits = 0;
  u64 native_dispatch_bail_exits = 0;
  std::array<u64, 33> native_compiled_block_size_histogram{};
  u64 native_chain_max_blocks = 0;
  u64 native_branch_tail_entries = 0;
  u64 native_dynamic_jump_entries = 0;
  u64 native_branch_taken = 0;
  u64 native_branch_not_taken = 0;
  u64 native_branch_tail_to_decoded_fallbacks = 0;
  u64 native_branch_tail_completed_exits = 0;
  u64 native_branch_tail_budget_exits = 0;
  u64 native_branch_tail_fallback_exits = 0;
  u64 native_branch_tail_exception_exits = 0;
  u64 native_branch_tail_bgtz_entries = 0;
  u64 native_branch_tail_blez_entries = 0;
  u64 native_branch_tail_bgtz_taken = 0;
  u64 native_branch_tail_bgtz_not_taken = 0;
  u64 native_branch_tail_blez_taken = 0;
  u64 native_branch_tail_blez_not_taken = 0;
  u64 native_branch_tail_reject_bne = 0;
  u64 native_branch_tail_reject_beq = 0;
  u64 native_branch_tail_reject_bgtz = 0;
  u64 native_branch_tail_reject_blez = 0;
  u64 native_branch_tail_reject_other_opcode = 0;
  u64 native_memory_block_entries = 0;
  u64 native_alu_block_entries = 0;
  u64 native_reduced_helper_entries = 0;
  u64 native_reduced_helper_ram_load_entries = 0;
  u64 native_branch_tail_reduced_helper_entries = 0;
  u64 native_branch_tail_reduced_helper_ram_load_entries = 0;
  u64 native_branch_tail_aggressive_reduced_helper_entries = 0;
  u64 native_branch_tail_aggressive_reduced_helper_ram_load_entries = 0;
  u64 native_branch_tail_aggressive_reduced_helper_store_entries = 0;
  u64 native_branch_tail_aggressive_reduced_helper_mixed_memory_entries = 0;
  u64 native_reduced_helper_instructions = 0;
  u64 native_branch_tail_reduced_helper_instructions = 0;
  u64 native_branch_tail_reduced_helper_ram_load_instructions = 0;
  u64 native_branch_tail_aggressive_reduced_helper_instructions = 0;
  u64 native_branch_tail_aggressive_reduced_helper_ram_load_instructions = 0;
  u64 native_branch_tail_aggressive_reduced_helper_store_instructions = 0;
  u64 native_branch_tail_reduced_helper_prepare_helpers_avoided = 0;
  u64 native_branch_tail_reduced_helper_finish_helpers_avoided = 0;
  u64 native_branch_tail_reduced_helper_branch_helpers_avoided = 0;
  u64 native_branch_tail_reduced_helper_memory_helpers_avoided = 0;
  u64 native_branch_tail_aggressive_reduced_helper_prepare_helpers_avoided = 0;
  u64 native_branch_tail_aggressive_reduced_helper_finish_helpers_avoided = 0;
  u64 native_branch_tail_aggressive_reduced_helper_branch_helpers_avoided = 0;
  u64 native_branch_tail_aggressive_reduced_helper_memory_helpers_avoided = 0;
  u64 native_branch_tail_aggressive_reduced_helper_runtime_fallbacks = 0;
  u64 native_branch_tail_aggressive_reduced_helper_load_delay_fallbacks = 0;
  u64 native_branch_tail_aggressive_reduced_helper_irq_hook_fallbacks = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_fallbacks = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_mmio = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_unaligned = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_non_ram = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_scratchpad = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_disabled = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_code_page = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_passes = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_instructions = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_direct_candidate_blocks = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_direct_attempts = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_direct_checks = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_direct_fallbacks = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_full_attempts = 0;
  u64 native_branch_tail_aggressive_reduced_helper_preflight_full_fallbacks = 0;
  u64 native_branch_tail_aggressive_reduced_helper_adaptive_repeated_failures = 0;
  u64 native_branch_tail_aggressive_reduced_helper_adaptive_disabled_blocks = 0;
  u64 native_branch_tail_aggressive_reduced_helper_adaptive_direct_entries = 0;
  u64 native_branch_tail_aggressive_reduced_helper_adaptive_preflight_attempts_avoided = 0;
  u64 native_branch_tail_aggressive_reduced_helper_adaptive_disable_mmio = 0;
  u64 native_branch_tail_aggressive_reduced_helper_adaptive_disable_non_ram = 0;
  u64 native_branch_tail_aggressive_reduced_helper_adaptive_disable_scratchpad = 0;
  u64 native_branch_tail_aggressive_reduced_helper_adaptive_disable_unaligned = 0;
  u64 native_branch_tail_aggressive_reduced_helper_adaptive_disable_code_page = 0;
  u64 native_branch_tail_aggressive_reduced_helper_helper_fallback_entries = 0;
  u64 native_branch_tail_aggressive_reduced_helper_fast_store8 = 0;
  u64 native_branch_tail_aggressive_reduced_helper_fast_store16 = 0;
  u64 native_branch_tail_aggressive_reduced_helper_fast_store32 = 0;
  u64 native_branch_tail_reduced_helper_normal_fallbacks = 0;
  u64 native_branch_tail_reduced_helper_runtime_fallbacks = 0;
  u64 native_branch_tail_reduced_helper_load_delay_fallbacks = 0;
  u64 native_branch_tail_reduced_helper_irq_hook_fallbacks = 0;
  u64 native_branch_tail_reduced_helper_ram_load_preflight_fallbacks = 0;
  u64 native_branch_tail_reduced_helper_ram_load_preflight_mmio = 0;
  u64 native_branch_tail_reduced_helper_ram_load_preflight_unaligned = 0;
  u64 native_branch_tail_reduced_helper_ram_load_preflight_non_ram = 0;
  u64 native_branch_tail_reduced_helper_ram_load_preflight_disabled = 0;
  u64 native_reduced_helper_fallbacks = 0;
  u64 native_reduced_helper_load_delay_entries = 0;
  u64 native_reduced_helper_ram_load_preflight_fallbacks = 0;
  u64 native_reduced_helper_ram_load_preflight_mmio = 0;
  u64 native_reduced_helper_ram_load_preflight_unaligned = 0;
  u64 native_reduced_helper_ram_load_preflight_non_ram = 0;
  u64 native_reduced_helper_ram_load_preflight_disabled = 0;
  u64 native_direct_helper_candidate_blocks = 0;
  u64 native_reduced_helper_candidate_blocks = 0;
  u64 native_shape_straight_alu = 0;
  u64 native_shape_straight_alu_ram_load = 0;
  u64 native_shape_straight_alu_ram_store = 0;
  u64 native_shape_helper_safe_memory = 0;
  u64 native_shape_branch_tail = 0;
  u64 native_shape_fallback_control = 0;
  u64 native_shape_cop0 = 0;
  u64 native_shape_cop2 = 0;
  u64 native_shape_exception_unsafe = 0;
  u64 compare_flag_leak_warnings = 0;
  u64 optimized_instructions = 0;
  u64 decoded_instructions = 0;
  u64 native_instructions = 0;
  u64 native_cycles = 0;
  u64 jit_v4_helper_instructions = 0;

  // Per-frame recompiler spike probe. These counters are reset at the start of
  // every emulated frame. Timing is collected only on cold paths so the normal
  // resident-dispatch hot path stays free of clock reads.
  u64 recompiler_frame_compile_ns = 0;
  u64 recompiler_frame_compile_max_ns = 0;
  u64 recompiler_frame_compile_blocks = 0;
  u64 recompiler_frame_compile_failures = 0;
  u64 recompiler_frame_revalidate_ns = 0;
  u64 recompiler_frame_revalidate_attempts = 0;
  u64 recompiler_frame_revalidate_successes = 0;
  u64 recompiler_frame_cache_misses = 0;
  u64 recompiler_frame_icache_refills = 0;
  u64 recompiler_frame_helper_instructions = 0;
  std::array<u64, 6> recompiler_frame_helper_reasons{};
  u64 recompiler_frame_run_slice_calls = 0;
  u64 recompiler_frame_native_dispatches = 0;
  u64 recompiler_frame_direct_links = 0;
  u64 recompiler_frame_invalidations = 0;
  u64 recompiler_frame_flushes = 0;
  u64 recompiler_frame_dispatch_missing_exits = 0;
  u64 recompiler_frame_dispatch_epoch_exits = 0;
  u64 recompiler_frame_dispatch_memory_exits = 0;
  u64 recompiler_frame_dispatch_generation_exits = 0;
  u64 recompiler_frame_dispatch_budget_exits = 0;
  u64 recompiler_frame_dispatch_bail_exits = 0;

  // Compiled helper profiling. Timings sample the opcode handler and its
  // instruction lifecycle, excluding translation and dispatch overhead.
  std::array<u64, 6> jit_v4_helper_reasons{};
  std::array<u64, 64> jit_v4_helper_primary_counts{};
  std::array<u64, 64> jit_v4_helper_primary_samples{};
  std::array<u64, 64> jit_v4_helper_primary_sample_ns{};
  std::array<u64, 64> jit_v4_helper_special_counts{};
  std::array<std::array<u64, 64>, 6> jit_v4_helper_primary_by_reason{};
  std::array<std::array<u64, 64>, 6> jit_v4_helper_special_by_reason{};
  // JIT V2 split: inline host instructions vs generated helper-backed guest
  // instructions. Both are JIT-owned execution, but only the former are
  // directly lowered to host code.
  u64 jit_v2_inline_instructions = 0;
  u64 jit_v2_helper_instructions = 0;
  u64 jit_v2_helper_entries = 0;
  u64 jit_v2_helper_blocks_compiled = 0;
  u64 jit_v2_helper_state = 0;
  u64 jit_v2_helper_icache = 0;
  u64 jit_v2_helper_irq = 0;
  u64 jit_v2_helper_unsupported = 0;
  u64 jit_v2_helper_memory = 0;
  u64 jit_v2_helper_budget = 0;
  u64 jit_v2_helper_internal = 0;
  u64 jit_v2_state_branch_delay = 0;
  u64 jit_v2_state_load_delay = 0;
  u64 jit_v2_state_pc = 0;
  u64 jit_v2_state_diagnostics = 0;
  // V3 profiling: shapes which force an architectural branch delay slot back
  // through Cpu::step() instead of the native single-slot trampoline.
  u64 jit_v3_delay_slot_load = 0;
  u64 jit_v3_delay_slot_store = 0;
  u64 jit_v3_delay_slot_control = 0;
  u64 jit_v3_delay_slot_other = 0;
  u64 jit_v3_icache_refill_load = 0;
  u64 jit_v3_icache_refill_store = 0;
  u64 jit_v3_icache_refill_control = 0;
  u64 jit_v3_icache_refill_other = 0;
  u64 jit_v3_icache_refill_budget = 0;
  u64 jit_v2_unsupported_lw = 0;
  u64 jit_v2_unsupported_other_load = 0;
  u64 jit_v2_unsupported_cop2 = 0;
  u64 jit_v2_unsupported_cop0 = 0;
  u64 jit_v2_unsupported_jump = 0;
  u64 jit_v2_unsupported_other_branch = 0;
  u64 jit_v2_unsupported_special_control = 0;
  u64 jit_v2_unsupported_muldiv = 0;
  u64 jit_v2_unsupported_store = 0;
  u64 jit_v2_unsupported_other = 0;
  u64 fallback_instructions = 0;
  u64 interpreter_fallback_steps = 0;
  u64 forced_interpreter_slices = 0;
  u64 forced_interpreter_instructions = 0;
  u64 forced_interpreter_trace = 0;
  u64 forced_interpreter_deep_diagnostics = 0;
  u64 forced_interpreter_fmv = 0;
  u64 forced_interpreter_backend_compare = 0;
  u64 forced_interpreter_other = 0;
  CpuForcedInterpreterReason forced_interpreter_last_reason =
      CpuForcedInterpreterReason::None;
  u64 memory_helper_calls = 0;
  u64 native_prepare_helper_calls = 0;
  u64 native_finish_helper_calls = 0;
  u64 native_branch_helper_calls = 0;
  u64 native_memory_helper_calls = 0;
  u64 native_memory_helper_load_calls = 0;
  u64 native_memory_helper_store_calls = 0;
  u64 native_memory_helper_ram_calls = 0;
  u64 native_memory_helper_scratchpad_calls = 0;
  u64 native_memory_helper_bios_calls = 0;
  u64 native_memory_helper_mmio_calls = 0;
  u64 native_memory_helper_unknown_calls = 0;
  u64 native_memory_helper_unaligned_calls = 0;
  u64 native_branch_tail_prepare_helper_calls = 0;
  u64 native_branch_tail_finish_helper_calls = 0;
  u64 native_branch_tail_delay_slot_finish_helper_calls = 0;
  u64 native_branch_tail_branch_helper_calls = 0;
  u64 native_branch_tail_memory_helper_calls = 0;
  u64 native_branch_tail_memory_helper_load_calls = 0;
  u64 native_branch_tail_memory_helper_store_calls = 0;
  u64 native_memory_fastpath_loads = 0;
  u64 native_memory_fastpath_stores = 0;
  u64 native_memory_fastpath_mmio_loads = 0;
  u64 native_memory_fastpath_load_misses = 0;
  u64 native_memory_fastpath_load_miss_disabled = 0;
  u64 native_memory_fastpath_load_miss_trace = 0;
  u64 native_memory_fastpath_load_miss_unaligned = 0;
  u64 native_memory_fastpath_load_miss_non_ram = 0;
  u64 native_branch_tail_ram_load_fastpath_loads = 0;
  u64 native_branch_tail_ram_load_fastpath_load_misses = 0;
  u64 native_branch_tail_ram_load_fastpath_load_miss_disabled = 0;
  u64 native_branch_tail_ram_load_fastpath_load_miss_trace = 0;
  u64 native_branch_tail_ram_load_fastpath_load_miss_unaligned = 0;
  u64 native_branch_tail_ram_load_fastpath_load_miss_non_ram = 0;
  u64 native_memory_exception_exits = 0;
  u64 native_memory_operand_mismatches = 0;
  u64 native_memory_shared_decoded_calls = 0;
  u64 native_branch_delay_slot_memory_helpers = 0;
  u64 native_helper_load_delay_entries = 0;
  u64 native_helper_load_delay_passes = 0;
  u64 native_helper_load_delay_fallbacks = 0;
  u64 mmio_accesses = 0;
  u64 exceptions = 0;
  u64 interrupt_exits = 0;
  u64 budget_exits = 0;
  u64 fallback_exits = 0;
  u64 pc_mismatch_exits = 0;
  u64 invalidated_exits = 0;
  u64 executed_cycles = 0;
  size_t code_bytes = 0;
  size_t native_code_bytes = 0;
};

struct CpuDebugState {
  std::array<u32, 32> gpr{};
  u32 pc = 0;
  u32 next_pc = 0;
  u32 current_pc = 0;
  u32 hi = 0;
  u32 lo = 0;
  u32 load_reg = 0;
  u32 load_value = 0;
  u32 next_load_reg = 0;
  u32 next_load_value = 0;
  bool in_delay_slot = false;
  bool pending_delay_slot = false;
  bool pending_branch_taken = false;
  u32 pending_branch_pc = 0;
  u32 active_branch_pc = 0;
  bool exception_raised = false;
  u32 cop0_sr = 0;
  u32 cop0_cause = 0;
  u32 cop0_epc = 0;
  u32 cop0_badvaddr = 0;
  u64 cycles = 0;
};

// COP0 exception causes
enum class Exception : u32 {
  Interrupt = 0x0,
  AddrLoadErr = 0x4,
  AddrStoreErr = 0x5,
  BusErrInstr = 0x6,
  BusErrData = 0x7,
  Syscall = 0x8,
  Break = 0x9,
  ReservedInst = 0xA,
  CopUnusable = 0xB,
  Overflow = 0xC,
  Trap = 0xD,
};

class Cpu {
public:
  Cpu();
  ~Cpu();

  void init(System *sys);
  void reset();

  // Execute one instruction and return the number of CPU cycles it consumed.
  u32 step();
  // V4's compiled slow path binds each instruction to its opcode handler when
  // the translation is built. It retains the normal instruction lifecycle.
  using CompiledOpcodeFn = u32 (*)(Cpu *, u32);
  static CompiledOpcodeFn compiled_opcode_fn(u32 instruction);
  CpuRunSliceResult run_slice(u32 max_cycles, u32 max_instructions);
  u32 read_instruction_for_backend(u32 addr) const;
  // V4 JIT helpers: expose the guest-visible I-cache snapshot without letting
  // the compiler silently read newer RAM bytes behind the emulated cache.
  bool prepare_instruction_cache_line_for_backend(u32 addr);
  bool read_visible_instruction_for_backend(u32 addr, u32 &value) const;
  u32 instruction_cache_generation_for_backend(u32 addr) const;
  void notify_code_write(u32 phys_or_normalized_addr, u32 size_bytes);
  void notify_jit_code_write_only(u32 phys_or_normalized_addr,
                                  u32 size_bytes);
  void notify_cpu_backend_frame(u32 frame_index);
  void flush_cpu_backend();
  // Generated-code host ranges for profilers (see CpuRecompilerBackend).
  bool debug_jit_code_ranges(uintptr_t &dispatcher_begin,
                             uintptr_t &translations_begin,
                             uintptr_t &end,
                             uintptr_t *stubs_begin = nullptr) const;
  CpuBackendStats cpu_backend_stats() const;

  // COP2 (GTE) — publicly accessible for DMA
  Gte gte;

  // Debug access
  u32 pc() const { return pc_; }
  u32 current_pc() const { return current_pc_; }
  u32 reg(int i) const { return gpr_[i]; }
  u64 cycle_count() const { return cycles_; }
  void add_cycle_penalty(u32 cycles);

  // Read timing measured on a console (ps1-tests cpu/access-time): a load
  // takes one cycle plus what the bus makes it wait.
  static constexpr u32 kLoadCycles = 1u;
  static constexpr u32 kRamReadWait = 4u;
  static constexpr u32 kIoReadWait = 2u;
  // Wait cycles of a read outside RAM. `phys` is a physical address.
  static u32 device_read_wait(u32 phys, u32 bytes);
  CpuDebugState debug_state() const;
  void debug_set_state(const CpuDebugState &state);
  void debug_invalidate_icache_line(u32 addr);
  // Grim Reaper evaluation hooks (interpreter only); nullptr = off.
  void set_telemetry(GrimTelemetry *telemetry) { telemetry_ = telemetry; }
  // Phase 3 discovery (clean-boot map): also needs telemetry attached, and is
  // only consulted by the telemetry loop in run_slice.
  void set_boot_mapper(GrimBootMapper *mapper) { boot_mapper_ = mapper; }

  void save_state(std::vector<u8>& buf) const;
  void restore_state(const u8*& pos, size_t& remaining);

private:
  System *sys_ = nullptr;
  GrimTelemetry *telemetry_ = nullptr;
  GrimBootMapper *boot_mapper_ = nullptr;
  std::unique_ptr<CpuRecompilerBackend> recompiler_backend_;
  friend class CpuRecompilerBackend;

  // ── Registers ──────────────────────────────────────────────────
  u32 gpr_[32] = {};    // General purpose registers (r0 ≡ 0)
  u32 pc_ = 0;          // Program counter
  u32 next_pc_ = 0;     // Next PC (branch delay slot)
  u32 current_pc_ = 0;  // PC of currently executing instruction
  u32 hi_ = 0, lo_ = 0; // Multiply/divide outputs

  // Load delay slot
  struct PendingLoad {
    u32 reg = 0;
    u32 value = 0;
    u32 source_pc = 0;
    u32 source_addr = 0;
  };
  PendingLoad load_ = {};
  PendingLoad next_load_ = {};
  bool in_delay_slot_ = false;
  bool pending_delay_slot_ = false;
  bool pending_branch_taken_ = false;
  u32 pending_branch_pc_ = 0;
  u32 active_branch_pc_ = 0;
  bool exception_raised_ = false;

  // ── COP0 Registers ────────────────────────────────────────────
  u32 cop0_sr_ = 0;        // Status Register (R12)
  u32 cop0_cause_ = 0;     // Cause Register (R13)
  u32 cop0_epc_ = 0;       // Exception PC (R14)
  u32 cop0_badvaddr_ = 0;  // Bad Virtual Address (R8)
  u32 cop0_jumpdest_ = 0;  // Jump destination for debug (R6)
  u32 cop0_regs_[32] = {}; // All 32 COP0 regs (some unused)
  u32 exception_return_regs_[32] = {};
  u32 exception_return_hi_ = 0;
  u32 exception_return_lo_ = 0;
  u32 exception_return_epc_ = 0;
  u32 exception_return_sr_ = 0;
  bool exception_return_bd_ = false;
  bool exception_return_valid_ = false;

  struct ICacheLine {
    u32 tag = 0;
    std::array<u32, 4> words = {};
    bool valid = false;
  };
  std::array<ICacheLine, 256> icache_ = {};
  // Host-side translation validity only. Incremented whenever the guest-visible
  // cache line is refilled or invalidated; not architectural guest state.
  std::array<u32, 256> icache_generation_ = {};

  u64 cycles_ = 0;
  u64 gte_input_ready_cycle_ = 0;
  u64 gte_result_ready_cycle_ = 0;
  u64 last_gte_command_cycle_ = 0;
  u32 last_gte_command_pc_ = 0;
  u32 last_gte_command_ = 0;
  u64 muldiv_result_ready_cycle_ = 0;
  u32 cycle_penalty_ = 0;
  bool executing_step_ = false;
  Rr4DiagState rr4_diag_state_;

  // ── Helpers ────────────────────────────────────────────────────
  void set_reg(u32 index, u32 value);
  void advance_load_delay();
  void flush_load_delay();
  void schedule_load(u32 index, u32 value, u32 source_addr = 0);
  void begin_branch(bool taken, u32 target);
  u32 read_cop0_reg(u32 index) const;
  void write_cop0_reg(u32 index, u32 value);
  void raise_cop_unusable(u32 cop_index);
  u32 cpu_data_read_penalty(u32 addr, u32 bytes) const;
  bool is_mapped_main_ram_addr(u32 addr) const;
  u32 cpu_data_write_penalty(u32 addr) const;
  static bool gte_data_reg_reads_result(u32 reg);
  static bool gte_ctrl_reg_reads_result(u32 reg);
  u32 gte_input_stall_cycles() const;
  u32 gte_result_stall_cycles() const;
  u32 muldiv_stall_cycles() const;
  void stall_until_muldiv_complete();
  void mark_muldiv_result_pending(u32 ticks);
  static u32 mult_result_ticks(s32 value);
  static u32 multu_result_ticks(u32 value);
  static u32 div_result_ticks();
  u32 instruction_cycles(u32 instruction) const;
  static u32 gte_command_cycles(u32 instruction);
  bool instruction_cacheable(u32 addr) const;
  void invalidate_icache_line(u32 addr);

  // Memory access (through system bus)
  u32 fetch32(u32 addr);
  u32 load32(u32 addr);
  u16 load16(u32 addr);
  u8 load8(u32 addr);
  void store32(u32 addr, u32 value);
  void store16(u32 addr, u32 value); // whole register, see System::cpu_store16
  void store8(u32 addr, u32 value);

  // ── Instruction Decode ─────────────────────────────────────────
  void execute(u32 instruction);
  void op_reserved_compiled(u32 instruction);
  template <void (Cpu::*Handler)(u32)>
  static u32 run_compiled_opcode(Cpu *cpu, u32 instruction);

  // Decode helpers (extract fields from instruction)
  static u32 op(u32 i) { return (i >> 26) & 0x3F; }
  static u32 rs(u32 i) { return (i >> 21) & 0x1F; }
  static u32 rt(u32 i) { return (i >> 16) & 0x1F; }
  static u32 rd(u32 i) { return (i >> 11) & 0x1F; }
  static u32 shamt(u32 i) { return (i >> 6) & 0x1F; }
  static u32 funct(u32 i) { return i & 0x3F; }
  static u16 imm16(u32 i) { return static_cast<u16>(i & 0xFFFF); }
  static u32 imm26(u32 i) { return i & 0x03FFFFFF; }
  static s32 simm(u32 i) { return sign_extend_16(static_cast<u16>(i)); }

  // ── Exception Handling ─────────────────────────────────────────
  void exception(Exception cause);
  bool check_irq();
  void execute_gte_before_interrupt();

  // ── Opcode Handlers — Primary ──────────────────────────────────
  void op_special(u32 i);
  void op_bcondz(u32 i);
  void op_j(u32 i);
  void op_jal(u32 i);
  void op_beq(u32 i);
  void op_bne(u32 i);
  void op_blez(u32 i);
  void op_bgtz(u32 i);
  void op_beql(u32 i);
  void op_bnel(u32 i);
  void op_blezl(u32 i);
  void op_bgtzl(u32 i);
  void op_addi(u32 i);
  void op_addiu(u32 i);
  void op_slti(u32 i);
  void op_sltiu(u32 i);
  void op_andi(u32 i);
  void op_ori(u32 i);
  void op_xori(u32 i);
  void op_lui(u32 i);
  void op_cop0(u32 i);
  void op_cop1(u32 i);
  void op_cop2(u32 i);
  void op_cop3(u32 i);
  void op_lb(u32 i);
  void op_lh(u32 i);
  void op_lwl(u32 i);
  void op_lw(u32 i);
  void op_lbu(u32 i);
  void op_lhu(u32 i);
  void op_lwr(u32 i);
  void op_sb(u32 i);
  void op_sh(u32 i);
  void op_swl(u32 i);
  void op_sw(u32 i);
  void op_swr(u32 i);
  void op_lwc0(u32 i);
  void op_lwc1(u32 i);
  void op_swc0(u32 i);
  void op_swc1(u32 i);
  void op_lwc2(u32 i);
  void op_lwc3(u32 i);
  void op_swc2(u32 i);
  void op_swc3(u32 i);

  // ── Opcode Handlers — SPECIAL (funct) ──────────────────────────
  void op_sll(u32 i);
  void op_srl(u32 i);
  void op_sra(u32 i);
  void op_sllv(u32 i);
  void op_srlv(u32 i);
  void op_srav(u32 i);
  void op_jr(u32 i);
  void op_jalr(u32 i);
  void op_movz(u32 i);
  void op_movn(u32 i);
  void op_sync(u32 i);
  void op_trap_special(u32 i);
  void op_syscall(u32 i);
  void op_break(u32 i);
  void op_mfhi(u32 i);
  void op_mthi(u32 i);
  void op_mflo(u32 i);
  void op_mtlo(u32 i);
  void op_mult(u32 i);
  void op_multu(u32 i);
  void op_div(u32 i);
  void op_divu(u32 i);
  void op_add(u32 i);
  void op_addu(u32 i);
  void op_sub(u32 i);
  void op_subu(u32 i);
  void op_and(u32 i);
  void op_or(u32 i);
  void op_xor(u32 i);
  void op_nor(u32 i);
  void op_slt(u32 i);
  void op_sltu(u32 i);
};

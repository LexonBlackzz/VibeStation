#pragma once
#include "gpu_hw_stream.h"
#include "pgxp.h"
#include "types.h"
#include <array>
#include <deque>
#include <vector>

// ── Graphics Processing Unit ───────────────────────────────────────
// The PS1 GPU handles 2D rendering with 3D-accelerated primitives.
// VRAM is 1024x512 pixels at 16bpp (1MB).

class System;

// Color type
struct Color {
  u8 r, g, b;
  Color() : r(0), g(0), b(0) {}
  Color(u8 r, u8 g, u8 b) : r(r), g(g), b(b) {}
  Color(u32 val) : r(val & 0xFF), g((val >> 8) & 0xFF), b((val >> 16) & 0xFF) {}
  u16 to_15bit() const {
    return (((u16)r >> 3) | (((u16)g >> 3) << 5) | (((u16)b >> 3) << 10));
  }
};

// Vertex type
struct Vertex {
  s16 x, y;
  float fx, fy; // sub-pixel position (== x, y unless PGXP matched)
  float w;      // view-space depth from PGXP, valid only when has_w
  bool has_w;
  Color color;
  u8 u, v; // Texture coordinates
  Vertex()
      : x(0), y(0), fx(0.0f), fy(0.0f), w(1.0f), has_w(false), u(0), v(0) {}
};

// Display mode
struct DisplayMode {
  u16 x_start = 0, y_start = 0; // Display area start in VRAM
  u16 x1 = 0, x2 = 0;           // Horizontal display range
  u16 y1 = 0, y2 = 0;           // Vertical display range
  u8 hres = 0;                  // Horizontal resolution
  u8 vres = 0;                  // Vertical resolution (0=240, 1=480)
  bool is_pal = false;
  bool is_24bit = false;
  bool interlaced = false;
  bool display_enabled = true;

  int width() const {
    static const int widths[] = {256, 320, 512, 640, 368};
    return (hres < 5) ? widths[hres] : 256;
  }
  int height() const { return vres ? 480 : 240; }
};

struct DisplaySampleInfo {
  int width = 0;
  int height = 0;
  int x_start = 0;
  int y_start = 0;
  bool display_enabled = false;
  bool is_24bit = false;
  u64 non_black_pixels = 0;
  u32 hash = 2166136261u;
};

struct DisplayDebugInfo {
  int mode_width = 0;
  int mode_height = 0;
  int width = 0;
  int height = 0;
  int x_start = 0;
  int y_start = 0;
  int x1 = 0;
  int x2 = 0;
  int y1 = 0;
  int y2 = 0;
  int divisor = 1;
  int display_vram_width = 0;
  int display_vram_height = 0;
  int display_vram_left = 0;
  int display_vram_top = 0;
  int display_skip_x = 0;
  int src_width = 0;
  int src_height = 0;
  int tex_window_mask_x = 0;
  int tex_window_mask_y = 0;
  int tex_window_off_x = 0;
  int tex_window_off_y = 0;
  bool is_24bit = false;
  bool interlaced = false;
};

struct GpuCommandDebugInfo {
  static constexpr size_t kRecentRects = 128;
  static constexpr size_t kRecentPolys = 64;
  u32 gp1_display_area_count = 0;
  u32 gp1_horizontal_range_count = 0;
  u32 gp1_vertical_range_count = 0;
  u32 gp1_display_mode_count = 0;
  u32 gp1_display_area_raw = 0;
  u32 gp1_horizontal_range_raw = 0;
  u32 gp1_vertical_range_raw = 0;
  u32 gp1_display_mode_raw = 0;
  int gp1_display_area_x = 0;
  int gp1_display_area_y = 0;
  int gp1_horizontal_range_x1 = 0;
  int gp1_horizontal_range_x2 = 0;
  int gp1_vertical_range_y1 = 0;
  int gp1_vertical_range_y2 = 0;
  u32 gp0_textured_tri_count = 0;
  u32 gp0_textured_quad_count = 0;
  u32 gp0_textured_rect_count = 0;
  std::array<s16, kRecentRects> rect_x{};
  std::array<s16, kRecentRects> rect_y{};
  std::array<u16, kRecentRects> rect_w{};
  std::array<u16, kRecentRects> rect_h{};
  std::array<u8, kRecentRects> rect_u{};
  std::array<u8, kRecentRects> rect_v{};
  std::array<u16, kRecentRects> rect_clut{};
  std::array<u16, kRecentRects> rect_texpage{};
  std::array<u8, kRecentRects> rect_opcode{};
  std::array<u8, kRecentRects> rect_semi{};
  std::array<u8, kRecentRects> rect_blend{};
  std::array<u8, kRecentRects> rect_raw{};
  std::array<u8, kRecentRects> rect_r{};
  std::array<u8, kRecentRects> rect_g{};
  std::array<u8, kRecentRects> rect_b{};
  std::array<u8, kRecentRects> rect_depth{};
  u32 gp0_poly_count = 0;
  std::array<u8, kRecentPolys> poly_opcode{};
  std::array<u8, kRecentPolys> poly_vertex_count{};
  std::array<u8, kRecentPolys> poly_textured{};
  std::array<u8, kRecentPolys> poly_shaded{};
  std::array<u8, kRecentPolys> poly_raw{};
  std::array<u8, kRecentPolys> poly_semi{};
  std::array<u8, kRecentPolys> poly_blend{};
  std::array<u8, kRecentPolys> poly_depth{};
  std::array<u16, kRecentPolys> poly_clut{};
  std::array<u16, kRecentPolys> poly_texpage{};
  std::array<std::array<s16, 4>, kRecentPolys> poly_x{};
  std::array<std::array<s16, 4>, kRecentPolys> poly_y{};
  std::array<std::array<u8, 4>, kRecentPolys> poly_u{};
  std::array<std::array<u8, 4>, kRecentPolys> poly_v{};
  std::array<std::array<u8, 4>, kRecentPolys> poly_r{};
  std::array<std::array<u8, 4>, kRecentPolys> poly_g{};
  std::array<std::array<u8, 4>, kRecentPolys> poly_b{};
};

class GrimGenomeRuntime;

class Gpu {
public:
  void init(System *sys) { sys_ = sys; }
  void set_pgxp(const Pgxp *pgxp) { pgxp_ = pgxp; }
  // Grim Reaper 2.0 GP0 genes; nullptr = off. Owned by the caller.
  void set_grim_genome(GrimGenomeRuntime *genome) { grim_ = genome; }
  // Records draws for the OpenGL upscaler into `stream` (nullptr stops).
  // Recording always starts with a full VRAM sync.
  void set_hw_stream(GpuHwStream *stream);
  // VRAM changed behind the recorder's back (reset, save state, debug
  // writes): the next recorded command is preceded by a full sync.
  void request_hw_full_sync() { hw_full_sync_pending_ = true; }
  void reset();

  // GP0 (Rendering commands) and GP1 (Display control)
  void gp0(u32 command);
  // GP0 word fetched by DMA from physical RAM address phys (lets PGXP find
  // the precise vertex the game stored there).
  void gp0_from_ram(u32 command, u32 phys);
  void gp1(u32 command);

  // Read from GPU (GPUREAD port + GPUSTAT)
  u32 read_data();
  u32 read_stat() const;
  bool dma_request() const;
  // Drawing happens at once, but the GPU stays busy for as long as it would
  // take. Nothing is queued behind the command being drawn: the next DMA block
  // or list entry may come.
  bool ready_for_dma() const { return dma_ready_cycle() <= now(); }
  // When that will be the case, if nothing else is sent until then, or when the
  // VRAM data it is to fetch is there. Never while the CPU has to read that data
  // first.
  u64 dma_ready_cycle() const;
  // The CPU clock was set to an unrelated value.
  void forget_draw_time() { busy_until_ = queued_until_ = 0; }

  // VRAM access
  const u16 *vram() const { return vram_.data(); }
  void corrupt_vram_word(u32 index, u16 value);
  void corrupt_render_state(u32 selector, u32 value);
  void set_reaper_pulse(u32 geometry_mutations, u32 texture_mutations, u32 seed);
  const DisplayMode &display_mode() const { return display_; }
  DisplaySampleInfo build_display_rgba(std::vector<u32> *rgba,
                                       bool include_stats = true) const;
  DisplaySampleInfo build_display_rgba(std::vector<u32> &rgba,
                                       bool include_stats = true) const {
    return build_display_rgba(&rgba, include_stats);
  }
  DisplaySampleInfo build_presented_display_rgba(std::vector<u32> *rgba,
                                                 bool include_stats = true) const;
  DisplaySampleInfo build_presented_display_rgba(std::vector<u32> &rgba,
                                                 bool include_stats = true) const {
    return build_presented_display_rgba(&rgba, include_stats);
  }
  DisplayDebugInfo debug_display_info() const;
  GpuCommandDebugInfo debug_command_info() const { return command_debug_; }

  // Frame tracking
  bool frame_complete() const { return frame_complete_; }
  void clear_frame_flag() { frame_complete_ = false; }

  u16* vram_mut_data() { return vram_.data(); }
  static constexpr u32 kVramSize = psx::VRAM_WIDTH * psx::VRAM_HEIGHT * sizeof(u16);
  void save_state(std::vector<u8>& buf) const;
  void restore_state(const u8*& pos, size_t& remaining);

  // VBlank
  void vblank();
  // The scanline being drawn, for GPUSTAT bit 31; false in VBlank.
  void set_odd_scanline(bool odd) { odd_scanline_ = odd; }

  System *sys() const { return sys_; }

private:
  System *sys_ = nullptr;
  const Pgxp *pgxp_ = nullptr;
  GpuHwStream *hw_stream_ = nullptr;
  bool hw_full_sync_pending_ = true;
  std::array<bool, gpu_hw::kPageCount> hw_page_dirty_{};

  // 1MB VRAM: 1024 x 512 x 16bpp
  std::array<u16, psx::VRAM_WIDTH * psx::VRAM_HEIGHT> vram_{};

  // GP0 command buffer (commands can span multiple words)
  u64 busy_until_ = 0;   // CPU cycle at which everything sent so far is drawn
  u64 queued_until_ = 0; // CPU cycle at which the last command starts drawing
  u64 now() const;
  bool busy() const { return now() < busy_until_; }
  // Keeps the GPU busy for `time` (1/1024 CPU cycles) once it gets to this
  // command.
  void take_time(u64 time);
  void take_polygon_time(const Vertex *v, int count, bool textured, bool shaded);
  void take_rect_time(int x, int y, int w, int h, bool textured);
  void take_line_time(const Vertex &a, const Vertex &b);
  // How many of the `drawn` pixels of the current primitive were read first,
  // to blend with them or to check their mask bit.
  u64 take_pixel_reads(u64 drawn);
  u32 blended_pixels_ = 0;

  std::deque<u32> gp0_fifo_;
  std::vector<u32> gp0_buffer_;
  // Source RAM address of each gp0_buffer_ word (Pgxp::kNoSource if unknown).
  std::vector<u32> gp0_buffer_src_;
  u32 gp0_word_source_ = Pgxp::kNoSource;
  u32 gp0_words_remaining_ = 0;
  u32 gp0_command_ = 0;
  enum class Gp0Mode { Command, VramWrite, VramRead };
  Gp0Mode gp0_mode_ = Gp0Mode::Command;

  // VRAM transfer state
  u16 vram_tx_x_ = 0, vram_tx_y_ = 0;
  u16 vram_tx_w_ = 0, vram_tx_h_ = 0;
  u32 vram_tx_pos_ = 0;
  u32 vram_tx_total_ = 0;

  // Drawing area
  s16 draw_x_min_ = 0, draw_y_min_ = 0;
  s16 draw_x_max_ = 0, draw_y_max_ = 0;
  s16 draw_x_offset_ = 0, draw_y_offset_ = 0;

  // Texture settings
  u16 texpage_ = 0;
  u16 clut_ = 0;
  u16 tex_window_mask_x_ = 0, tex_window_mask_y_ = 0;
  u16 tex_window_off_x_ = 0, tex_window_off_y_ = 0;

  // Status register fields
  DisplayMode display_;
  u8 dma_direction_ = 0;
  bool dither_enabled_ = false;
  bool draw_to_display_ = false;
  bool texture_disable_ = false;
  bool texture_disable_allowed_ = false; // GP1(09h)
  bool semi_transparency_mode_ = false;
  u8 semi_transparency_ = 0;
  bool tex_rect_x_flip_ = false;
  bool tex_rect_y_flip_ = false;
  bool irq1_pending_ = false;
  bool force_set_mask_bit_ = false;
  bool check_mask_before_draw_ = false;
  bool interlace_field_ = false;
  bool odd_scanline_ = false; // set at every scanline start
  u32 gpuread_latch_ = 0;

  bool frame_complete_ = false;
  bool presented_display_valid_ = false;
  DisplaySampleInfo presented_display_info_{};
  std::vector<u32> presented_display_rgba_{};
  GpuCommandDebugInfo command_debug_{};

  // ── GP0 Command Handlers ───────────────────────────────────────
  void gp0_nop();
  void gp0_clear_cache();
  void gp0_fill_rect();
  void gp0_mono_quad();
  void gp0_textured_quad();
  void gp0_shaded_tri();
  void gp0_shaded_quad();
  void gp0_mono_tri();
  void gp0_mono_rect();
  void gp0_textured_rect();
  void gp0_mono_rect_1();
  void gp0_mono_rect_8();
  void gp0_mono_rect_16();
  void gp0_mono_line();
  void gp0_mono_polyline_start();
  void gp0_shaded_line();
  void gp0_shaded_polyline_start();
  void gp0_draw_mode();
  void gp0_tex_window();
  void gp0_draw_area_top_left();
  void gp0_draw_area_bottom_right();
  void gp0_draw_offset();
  void gp0_mask_bit();
  void gp0_irq_request();
  void gp0_image_load();
  void gp0_image_store();
  void gp0_vram_copy();
  void set_polygon_texpage(u16 value);
  void gp0_textured_tri();
  void gp0_shaded_textured_tri();
  void gp0_shaded_textured_quad();

  // ── GP1 Command Handlers ───────────────────────────────────────
  void gp1_reset();
  void gp1_reset_command_buffer();
  void gp1_ack_irq();
  void gp1_display_enable(u32 val);
  void gp1_dma_direction(u32 val);
  void gp1_display_area(u32 val);
  void gp1_horizontal_range(u32 val);
  void gp1_vertical_range(u32 val);
  void gp1_display_mode(u32 val);
  void gp1_get_info(u32 val);
  u32 gp1_info_value(u32 index) const;

  // ── Rasterization ──────────────────────────────────────────────
  void draw_flat_triangle(Vertex v0, Vertex v1, Vertex v2, Color c);
  void draw_shaded_triangle(Vertex v0, Vertex v1, Vertex v2);
  void draw_textured_triangle(Vertex v0, Vertex v1, Vertex v2, Color c);
  void draw_shaded_textured_triangle(Vertex v0, Vertex v1, Vertex v2);
  // Perspective-correct textured triangle for PGXP vertices; returns false
  // (drawing nothing) when the triangle should take the normal path.
  bool draw_textured_triangle_pgxp(const Vertex &v0, const Vertex &v1,
                                   const Vertex &v2, bool gouraud);
  void draw_rect(s16 x, s16 y, u16 w, u16 h, Color c);
  void draw_line_segment(Vertex a, Vertex b, Color c, bool semi_transparent);
  void draw_gouraud_line_segment(Vertex a, Color ca, Vertex b, Color cb,
      bool semi_transparent);

  void set_pixel(s16 x, s16 y, u16 color, bool semi_transparent = false);
  void set_pixel_clipped(s16 x, s16 y, u16 color,
                         bool semi_transparent = false);
  void write_pixel_opaque_clipped(s16 x, s16 y, u16 color);
  struct TextureSampleState {
    u8 keep_x = 0xFF;
    u8 keep_y = 0xFF;
    u8 replace_x = 0;
    u8 replace_y = 0;
    u8 depth = 0;
    u16 tex_base_x = 0;
    u16 tex_base_y = 0;
    u16 clut_x = 0;
    size_t clut_row = 0;
  };
  TextureSampleState prepare_texture_sample_state() const;
  u16 read_texel(const TextureSampleState &state, u8 u, u8 v) const;
  static bool is_polyline_terminator(u32 word) {
    return (word & 0xF000F000u) == 0x50005000u;
  }
  void debug_note_polygon(u8 opcode, const Vertex* vertices, int vertex_count,
                          bool textured, bool shaded, bool raw_texture = false);
  Vertex decode_vertex_word(u32 word) const;
  // Polygon vertex from gp0_buffer_[index], with PGXP precision if tracked.
  Vertex decode_buffer_vertex(size_t index) const;
  void handle_polyline_word(u32 word);
  void consume_vram_write_word(u32 word);

  // Edge function for triangle rasterization
  static s32 edge(const Vertex &a, const Vertex &b, s16 px, s16 py) {
    return static_cast<s32>(b.x - a.x) * (py - a.y) -
           static_cast<s32>(b.y - a.y) * (px - a.x);
  }

  // Lookup table for GP0 command lengths
  static u32 gp0_command_length(u8 opcode);

  // ── OpenGL upscaler recording (no-ops unless hw_stream_ is set) ───
  bool hw_recording() const { return hw_stream_ != nullptr; }
  void hw_emit_pending_full_sync();
  void hw_mark_dirty(int x0, int y0, int x1, int y1);
  void hw_sync_texture_pages();
  GpuHwCommand hw_draw_state(bool textured, bool raw, bool sprite) const;
  void hw_push_triangle(const GpuHwCommand &state, const GpuHwVertex &a,
                        const GpuHwVertex &b, const GpuHwVertex &c);
  void hw_record_polygon(const Vertex *v, int count, bool textured, bool raw);
  void hw_record_rect(s16 x, s16 y, u16 w, u16 h, Color c, bool textured,
                      u8 u, u8 v, bool raw);
  void hw_record_line(const Vertex &a, Color ca, const Vertex &b, Color cb);
  void hw_record_fill(u16 x, u16 y, u16 w, u16 h, u32 color);
  void hw_record_vram_write(u16 x, u16 y, u16 w, u16 h);
  void hw_record_vram_copy(u16 src_x, u16 src_y, u16 dst_x, u16 dst_y, u16 w,
                           u16 h);
  void hw_record_present();

  // Variable-length polyline stream state.
  bool polyline_active_ = false;
  bool polyline_gouraud_ = false;
  bool polyline_waiting_vertex_ = false;
  Vertex polyline_prev_vertex_{};
  Color polyline_flat_color_{};
  Color polyline_prev_color_{};
  u32 polyline_pending_color_word_ = 0;
  u32 reaper_pending_geometry_ = 0;
  u32 reaper_pending_texture_ = 0;
  u32 reaper_state_ = 0;
  // Draw commands this VBlank period and the two before, to spread mutations.
  u32 reaper_draws_this_frame_ = 0;
  u32 reaper_draws_last_frame_ = 0;
  u32 reaper_draws_prev_frame_ = 0;
  GrimGenomeRuntime *grim_ = nullptr;

  u32 next_reaper_noise();
  void apply_reaper_to_gp0_command();
  static bool is_textured_primitive_opcode(u8 opcode);
  static bool is_draw_primitive_opcode(u8 opcode);
  static u32 mutate_vertex_word(u32 word, u32 noise);
};

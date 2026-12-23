#include "platform/gpu_correctness_runner.h"

#include "core/gpu.h"
#include "core/types.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace {

struct RefVertex {
  s16 x = 0;
  s16 y = 0;
  u8 r = 0;
  u8 g = 0;
  u8 b = 0;
  u8 u = 0;
  u8 v = 0;
};

constexpr size_t kVramPixels =
    static_cast<size_t>(psx::VRAM_WIDTH) * psx::VRAM_HEIGHT;

s32 edge(const RefVertex &a, const RefVertex &b, s16 x, s16 y) {
  return static_cast<s32>(b.x - a.x) * (y - a.y) -
         static_cast<s32>(b.y - a.y) * (x - a.x);
}

bool is_top_left(const RefVertex &a, const RefVertex &b) {
  const int dy = static_cast<int>(b.y) - static_cast<int>(a.y);
  const int dx = static_cast<int>(b.x) - static_cast<int>(a.x);
  return (dy < 0) || (dy == 0 && dx > 0);
}

bool inside_edge(s32 value, bool top_left) {
  return value > 0 || (value == 0 && top_left);
}

int clamp_u8(int value) {
  return std::max(0, std::min(value, 255));
}

u16 pack_rgb15(int r, int g, int b) {
  const u16 rr = static_cast<u16>(clamp_u8(r) >> 3);
  const u16 gg = static_cast<u16>(clamp_u8(g) >> 3);
  const u16 bb = static_cast<u16>(clamp_u8(b) >> 3);
  return static_cast<u16>(rr | (gg << 5) | (bb << 10));
}

u16 modulate_texel(u16 texel, int mr, int mg, int mb) {
  const int tr = texel & 0x1F;
  const int tg = (texel >> 5) & 0x1F;
  const int tb = (texel >> 10) & 0x1F;
  const int rr = std::min(31, (tr * mr) >> 7);
  const int rg = std::min(31, (tg * mg) >> 7);
  const int rb = std::min(31, (tb * mb) >> 7);
  return static_cast<u16>((rr & 0x1F) | ((rg & 0x1F) << 5) |
                          ((rb & 0x1F) << 10) | (texel & 0x8000u));
}

u16 reference_read_texel(const std::vector<u16> &vram, u16 texpage, u16 clut,
                         u8 mask_x, u8 mask_y, u8 off_x, u8 off_y,
                         u8 u, u8 v) {
  const u8 uw =
      static_cast<u8>((u & static_cast<u8>(~mask_x)) | (off_x & mask_x));
  const u8 vw =
      static_cast<u8>((v & static_cast<u8>(~mask_y)) | (off_y & mask_y));

  const u16 tex_base_x = static_cast<u16>((texpage & 0xFu) * 64u);
  const u16 tex_base_y = static_cast<u16>(((texpage >> 4) & 1u) * 256u);
  const u16 clut_x = static_cast<u16>((clut & 0x3Fu) * 16u);
  const u16 clut_y = static_cast<u16>((clut >> 6) & 0x1FFu);
  const u8 depth = static_cast<u8>((texpage >> 7) & 0x3u);
  const u16 ty =
      static_cast<u16>((tex_base_y + vw) & (psx::VRAM_HEIGHT - 1));

  switch (depth) {
  case 0: {
    const u16 word_x = static_cast<u16>(
        (tex_base_x + (uw >> 2)) & (psx::VRAM_WIDTH - 1));
    const u16 packed =
        vram[static_cast<size_t>(ty) * psx::VRAM_WIDTH + word_x];
    const u16 index =
        static_cast<u16>((packed >> ((uw & 3u) * 4u)) & 0xFu);
    const u16 cx =
        static_cast<u16>((clut_x + index) & (psx::VRAM_WIDTH - 1));
    return vram[static_cast<size_t>(clut_y) * psx::VRAM_WIDTH + cx];
  }
  case 1: {
    const u16 word_x = static_cast<u16>(
        (tex_base_x + (uw >> 1)) & (psx::VRAM_WIDTH - 1));
    const u16 packed =
        vram[static_cast<size_t>(ty) * psx::VRAM_WIDTH + word_x];
    const u16 index =
        static_cast<u16>((packed >> ((uw & 1u) * 8u)) & 0xFFu);
    const u16 cx =
        static_cast<u16>((clut_x + index) & (psx::VRAM_WIDTH - 1));
    return vram[static_cast<size_t>(clut_y) * psx::VRAM_WIDTH + cx];
  }
  case 2:
  case 3: {
    const u16 tx =
        static_cast<u16>((tex_base_x + uw) & (psx::VRAM_WIDTH - 1));
    return vram[static_cast<size_t>(ty) * psx::VRAM_WIDTH + tx];
  }
  default:
    return 0;
  }
}

u32 rgb_command(u8 opcode, u8 r, u8 g, u8 b) {
  return (static_cast<u32>(opcode) << 24) |
         (static_cast<u32>(b) << 16) |
         (static_cast<u32>(g) << 8) | static_cast<u32>(r);
}

u32 rgb_word(u8 r, u8 g, u8 b) {
  return (static_cast<u32>(b) << 16) |
         (static_cast<u32>(g) << 8) | static_cast<u32>(r);
}

u32 vertex_word(s16 x, s16 y) {
  return static_cast<u32>(static_cast<u16>(x)) |
         (static_cast<u32>(static_cast<u16>(y)) << 16);
}

u32 uv_word(u8 u, u8 v, u16 high) {
  return static_cast<u32>(u) | (static_cast<u32>(v) << 8) |
         (static_cast<u32>(high) << 16);
}

// The console's interpolation: from the leftmost vertex, half a unit up, with
// 12 fraction bits and gradients truncated toward zero. --hw-accuracy-test
// checks the same rule against captures from a real console.
int interpolate(const RefVertex &a, const RefVertex &b, const RefVertex &c,
                u8 RefVertex::*value, int x, int y) {
  const RefVertex *start = &a;
  if (b.x <= a.x) {
    start = c.x <= b.x ? &c : &b;
  } else if (c.x < a.x) {
    start = &c;
  }
  // Cramer's rule for value(x, y) = value(a) + gx * (x - a.x) + gy * (y - a.y).
  const long long abx = b.x - a.x, aby = b.y - a.y, abv = b.*value - a.*value;
  const long long acx = c.x - a.x, acy = c.y - a.y, acv = c.*value - a.*value;
  const long long area = abx * acy - acx * aby;
  const long long gx = (abv * acy - acv * aby) * 4096 / area;
  const long long gy = (abx * acv - acx * abv) * 4096 / area;
  return static_cast<int>(((start->*value) * 4096LL + 2048 +
                           gx * (x - start->x) + gy * (y - start->y)) >> 12);
}

template <typename PixelFn>
void reference_triangle(std::vector<u16> &vram, RefVertex v0, RefVertex v1,
                        RefVertex v2, PixelFn &&pixel_fn) {
  const RefVertex a = v0, b = v1, c = v2; // command order, before any swap
  s32 area = edge(v0, v1, v2.x, v2.y);
  if (area == 0) {
    return;
  }
  if (area < 0) {
    std::swap(v1, v2);
    area = -area;
  }

  const bool edge0_top_left = is_top_left(v1, v2);
  const bool edge1_top_left = is_top_left(v2, v0);
  const bool edge2_top_left = is_top_left(v0, v1);

  const int min_x = std::max(
      0, std::min({static_cast<int>(v0.x), static_cast<int>(v1.x),
                   static_cast<int>(v2.x)}));
  const int max_x = std::min(
      static_cast<int>(psx::VRAM_WIDTH) - 1,
      std::max({static_cast<int>(v0.x), static_cast<int>(v1.x),
                static_cast<int>(v2.x)}));
  const int min_y = std::max(
      0, std::min({static_cast<int>(v0.y), static_cast<int>(v1.y),
                   static_cast<int>(v2.y)}));
  const int max_y = std::min(
      static_cast<int>(psx::VRAM_HEIGHT) - 1,
      std::max({static_cast<int>(v0.y), static_cast<int>(v1.y),
                static_cast<int>(v2.y)}));

  for (int y = min_y; y <= max_y; ++y) {
    for (int x = min_x; x <= max_x; ++x) {
      const s32 w0 = edge(v1, v2, static_cast<s16>(x), static_cast<s16>(y));
      const s32 w1 = edge(v2, v0, static_cast<s16>(x), static_cast<s16>(y));
      const s32 w2 = edge(v0, v1, static_cast<s16>(x), static_cast<s16>(y));
      if (!inside_edge(w0, edge0_top_left) ||
          !inside_edge(w1, edge1_top_left) ||
          !inside_edge(w2, edge2_top_left)) {
        continue;
      }

      const size_t index =
          static_cast<size_t>(y) * psx::VRAM_WIDTH + static_cast<size_t>(x);
      vram[index] = pixel_fn(vram, a, b, c, w0, w1, w2, area, x, y);
    }
  }
}

struct VramMetrics {
  u64 hash = 1469598103934665603ull;
  u64 nonzero_words = 0;
  u64 changed_words = 0;
  u16 min_x = 0;
  u16 min_y = 0;
  u16 max_x = 0;
  u16 max_y = 0;
  bool has_changed_bounds = false;
};

VramMetrics measure_vram(const u16 *data, const std::vector<u16> *baseline = nullptr) {
  constexpr u64 kPrime = 1099511628211ull;
  VramMetrics metrics{};
  for (size_t i = 0; i < kVramPixels; ++i) {
    const u16 value = data[i];
    metrics.hash ^= static_cast<u8>(value & 0xFFu);
    metrics.hash *= kPrime;
    metrics.hash ^= static_cast<u8>(value >> 8);
    metrics.hash *= kPrime;

    if (value != 0) {
      ++metrics.nonzero_words;
    }

    if (baseline != nullptr && value != (*baseline)[i]) {
      ++metrics.changed_words;
      const u16 x = static_cast<u16>(i % psx::VRAM_WIDTH);
      const u16 y = static_cast<u16>(i / psx::VRAM_WIDTH);
      if (!metrics.has_changed_bounds) {
        metrics.min_x = metrics.max_x = x;
        metrics.min_y = metrics.max_y = y;
        metrics.has_changed_bounds = true;
      } else {
        metrics.min_x = std::min(metrics.min_x, x);
        metrics.min_y = std::min(metrics.min_y, y);
        metrics.max_x = std::max(metrics.max_x, x);
        metrics.max_y = std::max(metrics.max_y, y);
      }
    }
  }
  return metrics;
}

u64 combine_suite_signature(u64 signature, u64 value) {
  constexpr u64 kPrime = 1099511628211ull;
  for (int byte = 0; byte < 8; ++byte) {
    signature ^= static_cast<u8>((value >> (byte * 8)) & 0xFFu);
    signature *= kPrime;
  }
  return signature;
}

u64 g_gpu_test_suite_signature = 1469598103934665603ull;

bool compare_vram(const char *name, const Gpu &gpu,
                  const std::vector<u16> &expected) {
  const u16 *actual = gpu.vram();
  const VramMetrics actual_metrics = measure_vram(actual);
  const VramMetrics expected_metrics = measure_vram(expected.data());

  size_t mismatch_count = 0;
  for (size_t i = 0; i < expected.size(); ++i) {
    if (actual[i] == expected[i]) {
      continue;
    }

    if (mismatch_count < 8) {
      const size_t x = i % psx::VRAM_WIDTH;
      const size_t y = i / psx::VRAM_WIDTH;
      std::fprintf(stderr,
                   "[GPU TEST] %s mismatch at (%zu,%zu): expected=%04X actual=%04X\n",
                   name, x, y, static_cast<unsigned>(expected[i]),
                   static_cast<unsigned>(actual[i]));
    }
    ++mismatch_count;
  }

  std::fprintf(stdout,
               "[GPU TEST] RAW  %-24s actual_hash=%016llX expected_hash=%016llX "
               "nonzero=%llu mismatches=%zu\n",
               name,
               static_cast<unsigned long long>(actual_metrics.hash),
               static_cast<unsigned long long>(expected_metrics.hash),
               static_cast<unsigned long long>(actual_metrics.nonzero_words),
               mismatch_count);

  g_gpu_test_suite_signature =
      combine_suite_signature(g_gpu_test_suite_signature, actual_metrics.hash);
  g_gpu_test_suite_signature =
      combine_suite_signature(g_gpu_test_suite_signature,
                              static_cast<u64>(mismatch_count));

  if (mismatch_count != 0) {
    std::fprintf(stderr, "[GPU TEST] FAIL %-24s (%zu mismatched pixels)\n",
                 name, mismatch_count);
    return false;
  }

  std::fprintf(stdout, "[GPU TEST] PASS %-24s\n", name);
  return true;
}

bool test_flat_triangle() {
  auto gpu = std::make_unique<Gpu>();
  gpu->init(nullptr);
  gpu->reset();

  std::vector<u16> expected(kVramPixels, 0);

  const RefVertex v0{10, 10, 248, 120, 40, 0, 0};
  const RefVertex v1{43, 15, 248, 120, 40, 0, 0};
  const RefVertex v2{17, 39, 248, 120, 40, 0, 0};
  const u16 color = pack_rgb15(v0.r, v0.g, v0.b);

  reference_triangle(
      expected, v0, v1, v2,
      [color](const std::vector<u16> &, const RefVertex &, const RefVertex &,
              const RefVertex &, s32, s32, s32, s32, int, int) {
        return color;
      });

  gpu->gp0(rgb_command(0x20, v0.r, v0.g, v0.b));
  gpu->gp0(vertex_word(v0.x, v0.y));
  gpu->gp0(vertex_word(v1.x, v1.y));
  gpu->gp0(vertex_word(v2.x, v2.y));

  return compare_vram("flat triangle", *gpu, expected);
}

bool test_flat_span_edge_cases() {
  auto gpu = std::make_unique<Gpu>();
  gpu->init(nullptr);
  gpu->reset();

  std::vector<u16> expected(kVramPixels, 0);
  constexpr u8 r = 196;
  constexpr u8 g = 92;
  constexpr u8 b = 228;
  const u16 color = pack_rgb15(r, g, b);

  const std::array<std::array<RefVertex, 3>, 4> triangles = {{
      {{{300, 190, r, g, b, 0, 0},
        {360, 190, r, g, b, 0, 0},
        {330, 235, r, g, b, 0, 0}}},
      {{{390, 190, r, g, b, 0, 0},
        {365, 235, r, g, b, 0, 0},
        {420, 235, r, g, b, 0, 0}}},
      {{{455, 185, r, g, b, 0, 0},
        {458, 250, r, g, b, 0, 0},
        {463, 188, r, g, b, 0, 0}}},
      {{{-16, 350, r, g, b, 0, 0},
        {42, 340, r, g, b, 0, 0},
        {18, 405, r, g, b, 0, 0}}},
  }};

  for (const auto &tri : triangles) {
    const RefVertex v0 = tri[0];
    const RefVertex v1 = tri[1];
    const RefVertex v2 = tri[2];

    reference_triangle(
        expected, v0, v1, v2,
        [color](const std::vector<u16> &, const RefVertex &,
                const RefVertex &, const RefVertex &, s32, s32, s32, s32,
                int, int) { return color; });

    gpu->gp0(rgb_command(0x20, r, g, b));
    gpu->gp0(vertex_word(v0.x, v0.y));
    gpu->gp0(vertex_word(v1.x, v1.y));
    gpu->gp0(vertex_word(v2.x, v2.y));
  }

  return compare_vram("flat span edge cases", *gpu, expected);
}

bool test_gouraud_triangle() {
  auto gpu = std::make_unique<Gpu>();
  gpu->init(nullptr);
  gpu->reset();

  std::vector<u16> expected(kVramPixels, 0);

  const RefVertex v0{50, 12, 240, 24, 32, 0, 0};
  const RefVertex v1{91, 23, 20, 232, 48, 0, 0};
  const RefVertex v2{59, 55, 36, 64, 248, 0, 0};

  reference_triangle(
      expected, v0, v1, v2,
      [](const std::vector<u16> &, const RefVertex &a, const RefVertex &b,
         const RefVertex &c, s32, s32, s32, s32,
            int x, int y) {
        const int r = interpolate(a, b, c, &RefVertex::r, x, y);
        const int g = interpolate(a, b, c, &RefVertex::g, x, y);
        const int bl = interpolate(a, b, c, &RefVertex::b, x, y);
        return pack_rgb15(r, g, bl);
      });

  gpu->gp0(rgb_command(0x30, v0.r, v0.g, v0.b));
  gpu->gp0(vertex_word(v0.x, v0.y));
  gpu->gp0(rgb_word(v1.r, v1.g, v1.b));
  gpu->gp0(vertex_word(v1.x, v1.y));
  gpu->gp0(rgb_word(v2.r, v2.g, v2.b));
  gpu->gp0(vertex_word(v2.x, v2.y));

  return compare_vram("gouraud triangle", *gpu, expected);
}

bool test_gouraud_span_edge_cases() {
  auto gpu = std::make_unique<Gpu>();
  gpu->init(nullptr);
  gpu->reset();

  std::vector<u16> expected(kVramPixels, 0);

  const std::array<std::array<RefVertex, 3>, 5> triangles = {{
      // Flat top.
      {{{20, 200, 240, 24, 32, 0, 0},
        {70, 200, 20, 232, 48, 0, 0},
        {45, 240, 36, 64, 248, 0, 0}}},
      // Flat bottom.
      {{{90, 200, 220, 48, 40, 0, 0},
        {65, 240, 32, 220, 72, 0, 0},
        {115, 240, 64, 52, 240, 0, 0}}},
      // Very thin / steep edges.
      {{{140, 200, 250, 40, 60, 0, 0},
        {142, 260, 30, 240, 70, 0, 0},
        {146, 202, 70, 80, 250, 0, 0}}},
      // Partially clipped by the left side of VRAM/draw area.
      {{{-12, 270, 240, 40, 80, 0, 0},
        {40, 260, 40, 230, 90, 0, 0},
        {12, 320, 80, 60, 245, 0, 0}}},
      // Clockwise input winding; production swaps v1/v2 internally.
      {{{210, 205, 220, 60, 40, 0, 0},
        {225, 255, 40, 80, 240, 0, 0},
        {270, 215, 60, 235, 80, 0, 0}}},
  }};

  for (const auto &tri : triangles) {
    const RefVertex v0 = tri[0];
    const RefVertex v1 = tri[1];
    const RefVertex v2 = tri[2];

    reference_triangle(
        expected, v0, v1, v2,
        [](const std::vector<u16> &, const RefVertex &a, const RefVertex &b,
           const RefVertex &cv, s32, s32, s32, s32,
            int x, int y) {
          const int r = interpolate(a, b, cv, &RefVertex::r, x, y);
          const int g = interpolate(a, b, cv, &RefVertex::g, x, y);
          const int bl = interpolate(a, b, cv, &RefVertex::b, x, y);
          return pack_rgb15(r, g, bl);
        });

    gpu->gp0(rgb_command(0x30, v0.r, v0.g, v0.b));
    gpu->gp0(vertex_word(v0.x, v0.y));
    gpu->gp0(rgb_word(v1.r, v1.g, v1.b));
    gpu->gp0(vertex_word(v1.x, v1.y));
    gpu->gp0(rgb_word(v2.r, v2.g, v2.b));
    gpu->gp0(vertex_word(v2.x, v2.y));
  }

  return compare_vram("gouraud span edge cases", *gpu, expected);
}

void seed_direct_texture(Gpu &gpu, std::vector<u16> &expected, int base_x,
                         int base_y, int width, int height, bool white) {
  u16 *actual = gpu.vram_mut_data();
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      const u16 pixel = white
                            ? static_cast<u16>(0x7FFFu)
                            : static_cast<u16>(
                                  1u | ((x & 0x1F) << 0) |
                                  ((y & 0x1F) << 5) |
                                  (((x + y) & 0x1F) << 10));
      const size_t index =
          static_cast<size_t>(base_y + y) * psx::VRAM_WIDTH +
          static_cast<size_t>(base_x + x);
      actual[index] = pixel;
      expected[index] = pixel;
    }
  }
}

bool test_raw_textured_triangle() {
  auto gpu = std::make_unique<Gpu>();
  gpu->init(nullptr);
  gpu->reset();

  std::vector<u16> expected(kVramPixels, 0);
  constexpr u16 texpage = 0x0104u; // X page 4 (256px), 15-bit direct.
  constexpr int tex_base_x = 256;
  constexpr int tex_base_y = 0;
  seed_direct_texture(*gpu, expected, tex_base_x, tex_base_y, 64, 64, false);

  const RefVertex v0{20, 70, 128, 128, 128, 2, 3};
  const RefVertex v1{70, 75, 128, 128, 128, 42, 5};
  const RefVertex v2{26, 120, 128, 128, 128, 6, 45};

  reference_triangle(
      expected, v0, v1, v2,
      [=](const std::vector<u16> &vram, const RefVertex &a, const RefVertex &b,
         const RefVertex &c, s32, s32, s32, s32,
            int x, int y) {
        const u8 u = static_cast<u8>(interpolate(a, b, c, &RefVertex::u, x, y));
        const u8 v = static_cast<u8>(interpolate(a, b, c, &RefVertex::v, x, y));
        const size_t source =
            static_cast<size_t>(tex_base_y + v) * psx::VRAM_WIDTH +
            static_cast<size_t>(tex_base_x + u);
        return vram[source];
      });

  gpu->gp0(rgb_command(0x25, 128, 128, 128)); // Raw textured triangle.
  gpu->gp0(vertex_word(v0.x, v0.y));
  gpu->gp0(uv_word(v0.u, v0.v, 0));
  gpu->gp0(vertex_word(v1.x, v1.y));
  gpu->gp0(uv_word(v1.u, v1.v, texpage));
  gpu->gp0(vertex_word(v2.x, v2.y));
  gpu->gp0(uv_word(v2.u, v2.v, 0));

  return compare_vram("raw textured triangle", *gpu, expected);
}

bool test_textured_span_edge_cases() {
  auto gpu = std::make_unique<Gpu>();
  gpu->init(nullptr);
  gpu->reset();

  std::vector<u16> expected(kVramPixels, 0);
  constexpr u16 texpage = 0x0104u;
  constexpr int tex_base_x = 256;
  constexpr int tex_base_y = 0;
  seed_direct_texture(*gpu, expected, tex_base_x, tex_base_y, 128, 128, false);

  const std::array<std::array<RefVertex, 3>, 3> triangles = {{
      {{{500, 180, 128, 128, 128, 4, 6},
        {570, 180, 128, 128, 128, 100, 8},
        {535, 235, 128, 128, 128, 48, 104}}},
      {{{610, 185, 128, 128, 128, 5, 5},
        {614, 250, 128, 128, 128, 12, 110},
        {620, 188, 128, 128, 128, 105, 9}}},
      {{{-10, 410, 128, 128, 128, 8, 8},
        {55, 400, 128, 128, 128, 104, 10},
        {20, 470, 128, 128, 128, 30, 110}}},
  }};

  for (const auto &tri : triangles) {
    const RefVertex v0 = tri[0];
    const RefVertex v1 = tri[1];
    const RefVertex v2 = tri[2];

    reference_triangle(
        expected, v0, v1, v2,
        [=](const std::vector<u16> &vram, const RefVertex &a,
            const RefVertex &bb, const RefVertex &cv,
            s32, s32, s32, s32,
            int x, int y) {
          const u8 u =
              static_cast<u8>(interpolate(a, bb, cv, &RefVertex::u, x, y));
          const u8 v =
              static_cast<u8>(interpolate(a, bb, cv, &RefVertex::v, x, y));
          const size_t source =
              static_cast<size_t>(tex_base_y + v) * psx::VRAM_WIDTH +
              static_cast<size_t>(tex_base_x + u);
          return vram[source];
        });

    gpu->gp0(rgb_command(0x25, 128, 128, 128));
    gpu->gp0(vertex_word(v0.x, v0.y));
    gpu->gp0(uv_word(v0.u, v0.v, 0));
    gpu->gp0(vertex_word(v1.x, v1.y));
    gpu->gp0(uv_word(v1.u, v1.v, texpage));
    gpu->gp0(vertex_word(v2.x, v2.y));
    gpu->gp0(uv_word(v2.u, v2.v, 0));
  }

  return compare_vram("textured span edge cases", *gpu, expected);
}

bool test_gouraud_textured_triangle() {
  auto gpu = std::make_unique<Gpu>();
  gpu->init(nullptr);
  gpu->reset();

  std::vector<u16> expected(kVramPixels, 0);
  constexpr u16 texpage = 0x0105u; // X page 5 (320px), 15-bit direct.
  constexpr int tex_base_x = 320;
  constexpr int tex_base_y = 0;
  seed_direct_texture(*gpu, expected, tex_base_x, tex_base_y, 64, 64, true);

  const RefVertex v0{100, 70, 128, 72, 220, 3, 4};
  const RefVertex v1{152, 80, 240, 128, 52, 47, 8};
  const RefVertex v2{109, 130, 64, 244, 160, 9, 51};

  reference_triangle(
      expected, v0, v1, v2,
      [=](const std::vector<u16> &vram, const RefVertex &a, const RefVertex &b,
         const RefVertex &c, s32, s32, s32, s32,
            int x, int y) {
        const u8 u = static_cast<u8>(interpolate(a, b, c, &RefVertex::u, x, y));
        const u8 v = static_cast<u8>(interpolate(a, b, c, &RefVertex::v, x, y));
        const int mr = interpolate(a, b, c, &RefVertex::r, x, y);
        const int mg = interpolate(a, b, c, &RefVertex::g, x, y);
        const int mb = interpolate(a, b, c, &RefVertex::b, x, y);
        const size_t source =
            static_cast<size_t>(tex_base_y + v) * psx::VRAM_WIDTH +
            static_cast<size_t>(tex_base_x + u);
        return modulate_texel(vram[source], clamp_u8(mr), clamp_u8(mg),
                              clamp_u8(mb));
      });

  gpu->gp0(rgb_command(0x34, v0.r, v0.g, v0.b));
  gpu->gp0(vertex_word(v0.x, v0.y));
  gpu->gp0(uv_word(v0.u, v0.v, 0));
  gpu->gp0(rgb_word(v1.r, v1.g, v1.b));
  gpu->gp0(vertex_word(v1.x, v1.y));
  gpu->gp0(uv_word(v1.u, v1.v, texpage));
  gpu->gp0(rgb_word(v2.r, v2.g, v2.b));
  gpu->gp0(vertex_word(v2.x, v2.y));
  gpu->gp0(uv_word(v2.u, v2.v, 0));

  return compare_vram("gouraud textured triangle", *gpu, expected);
}

void seed_palette(Gpu &gpu, std::vector<u16> &expected, u16 clut,
                  int entries) {
  const int clut_x = (clut & 0x3F) * 16;
  const int clut_y = (clut >> 6) & 0x1FF;
  u16 *actual = gpu.vram_mut_data();
  for (int i = 0; i < entries; ++i) {
    const u16 color = (i == 0)
                          ? 0u
                          : static_cast<u16>(
                                1u | ((i * 3) & 0x1F) |
                                (((i * 5) & 0x1F) << 5) |
                                (((i * 7) & 0x1F) << 10));
    const size_t index =
        static_cast<size_t>(clut_y) * psx::VRAM_WIDTH +
        static_cast<size_t>((clut_x + i) & (psx::VRAM_WIDTH - 1));
    actual[index] = color;
    expected[index] = color;
  }
}

bool test_4bit_clut_triangle() {
  auto gpu = std::make_unique<Gpu>();
  gpu->init(nullptr);
  gpu->reset();

  std::vector<u16> expected(kVramPixels, 0);
  constexpr u16 texpage = 0x0006u; // X page 6, 4-bit indexed.
  constexpr u16 clut = static_cast<u16>((180u << 6) | 2u);
  constexpr int tex_base_x = 384;
  constexpr int tex_base_y = 0;

  seed_palette(*gpu, expected, clut, 16);
  u16 *actual = gpu->vram_mut_data();
  for (int v = 0; v < 64; ++v) {
    for (int word = 0; word < 16; ++word) {
      u16 packed = 0;
      for (int nibble = 0; nibble < 4; ++nibble) {
        const int u = word * 4 + nibble;
        const u16 index = static_cast<u16>(((u + v * 3) % 15) + 1);
        packed |= static_cast<u16>(index << (nibble * 4));
      }
      const size_t index =
          static_cast<size_t>(tex_base_y + v) * psx::VRAM_WIDTH +
          static_cast<size_t>(tex_base_x + word);
      actual[index] = packed;
      expected[index] = packed;
    }
  }

  const RefVertex v0{180, 40, 128, 128, 128, 1, 2};
  const RefVertex v1{228, 46, 128, 128, 128, 53, 4};
  const RefVertex v2{187, 93, 128, 128, 128, 7, 57};

  reference_triangle(
      expected, v0, v1, v2,
      [=](const std::vector<u16> &vram, const RefVertex &a, const RefVertex &b,
          const RefVertex &cv, s32, s32, s32, s32,
            int x, int y) {
        const u8 u =
            static_cast<u8>(interpolate(a, b, cv, &RefVertex::u, x, y));
        const u8 v =
            static_cast<u8>(interpolate(a, b, cv, &RefVertex::v, x, y));
        return reference_read_texel(vram, texpage, clut, 0, 0, 0, 0, u, v);
      });

  gpu->gp0(rgb_command(0x25, 128, 128, 128));
  gpu->gp0(vertex_word(v0.x, v0.y));
  gpu->gp0(uv_word(v0.u, v0.v, clut));
  gpu->gp0(vertex_word(v1.x, v1.y));
  gpu->gp0(uv_word(v1.u, v1.v, texpage));
  gpu->gp0(vertex_word(v2.x, v2.y));
  gpu->gp0(uv_word(v2.u, v2.v, 0));

  return compare_vram("4-bit CLUT triangle", *gpu, expected);
}

bool test_8bit_clut_triangle() {
  auto gpu = std::make_unique<Gpu>();
  gpu->init(nullptr);
  gpu->reset();

  std::vector<u16> expected(kVramPixels, 0);
  constexpr u16 texpage = 0x0087u; // X page 7, 8-bit indexed.
  constexpr u16 clut = static_cast<u16>((210u << 6) | 4u);
  constexpr int tex_base_x = 448;
  constexpr int tex_base_y = 0;

  seed_palette(*gpu, expected, clut, 256);
  u16 *actual = gpu->vram_mut_data();
  for (int v = 0; v < 64; ++v) {
    for (int word = 0; word < 32; ++word) {
      const int u0 = word * 2;
      const u16 i0 = static_cast<u16>(((u0 * 5 + v * 7) % 255) + 1);
      const u16 i1 = static_cast<u16>((((u0 + 1) * 5 + v * 7) % 255) + 1);
      const u16 packed = static_cast<u16>(i0 | (i1 << 8));
      const size_t index =
          static_cast<size_t>(tex_base_y + v) * psx::VRAM_WIDTH +
          static_cast<size_t>(tex_base_x + word);
      actual[index] = packed;
      expected[index] = packed;
    }
  }

  const RefVertex v0{250, 44, 128, 128, 128, 2, 3};
  const RefVertex v1{305, 51, 128, 128, 128, 58, 6};
  const RefVertex v2{258, 104, 128, 128, 128, 9, 60};

  reference_triangle(
      expected, v0, v1, v2,
      [=](const std::vector<u16> &vram, const RefVertex &a, const RefVertex &b,
          const RefVertex &cv, s32, s32, s32, s32,
            int x, int y) {
        const u8 u =
            static_cast<u8>(interpolate(a, b, cv, &RefVertex::u, x, y));
        const u8 v =
            static_cast<u8>(interpolate(a, b, cv, &RefVertex::v, x, y));
        return reference_read_texel(vram, texpage, clut, 0, 0, 0, 0, u, v);
      });

  gpu->gp0(rgb_command(0x25, 128, 128, 128));
  gpu->gp0(vertex_word(v0.x, v0.y));
  gpu->gp0(uv_word(v0.u, v0.v, clut));
  gpu->gp0(vertex_word(v1.x, v1.y));
  gpu->gp0(uv_word(v1.u, v1.v, texpage));
  gpu->gp0(vertex_word(v2.x, v2.y));
  gpu->gp0(uv_word(v2.u, v2.v, 0));

  return compare_vram("8-bit CLUT triangle", *gpu, expected);
}

bool test_texture_window_triangle() {
  auto gpu = std::make_unique<Gpu>();
  gpu->init(nullptr);
  gpu->reset();

  std::vector<u16> expected(kVramPixels, 0);
  constexpr u16 texpage = 0x0108u; // X page 8, 15-bit direct.
  constexpr u16 clut = 0;
  constexpr int tex_base_x = 512;
  constexpr int tex_base_y = 0;
  constexpr u8 mask_x = 24;
  constexpr u8 mask_y = 8;
  constexpr u8 off_x = 16;
  constexpr u8 off_y = 8;

  seed_direct_texture(*gpu, expected, tex_base_x, tex_base_y, 64, 64, false);

  const RefVertex v0{340, 40, 128, 128, 128, 0, 0};
  const RefVertex v1{390, 46, 128, 128, 128, 47, 2};
  const RefVertex v2{347, 92, 128, 128, 128, 5, 43};

  reference_triangle(
      expected, v0, v1, v2,
      [=](const std::vector<u16> &vram, const RefVertex &a, const RefVertex &b,
          const RefVertex &cv, s32, s32, s32, s32,
            int x, int y) {
        const u8 u =
            static_cast<u8>(interpolate(a, b, cv, &RefVertex::u, x, y));
        const u8 v =
            static_cast<u8>(interpolate(a, b, cv, &RefVertex::v, x, y));
        return reference_read_texel(vram, texpage, clut, mask_x, mask_y,
                                    off_x, off_y, u, v);
      });

  const u32 tex_window =
      0xE2000000u |
      3u |             // mask X => 24
      (1u << 5) |      // mask Y => 8
      (2u << 10) |     // offset X => 16
      (1u << 15);      // offset Y => 8
  gpu->gp0(tex_window);

  gpu->gp0(rgb_command(0x25, 128, 128, 128));
  gpu->gp0(vertex_word(v0.x, v0.y));
  gpu->gp0(uv_word(v0.u, v0.v, clut));
  gpu->gp0(vertex_word(v1.x, v1.y));
  gpu->gp0(uv_word(v1.u, v1.v, texpage));
  gpu->gp0(vertex_word(v2.x, v2.y));
  gpu->gp0(uv_word(v2.u, v2.v, 0));

  return compare_vram("texture window triangle", *gpu, expected);
}

// â”€â”€ PGXP â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€â”€
// Texel value encodes its U coordinate so a drawn pixel reveals which
// texel the rasterizer sampled.
constexpr u16 kPgxpTexpage = 0x0104u; // X page 4 (256px), 15-bit direct.
constexpr int kPgxpTexBaseX = 256;

void seed_u_ramp_texture(Gpu &gpu) {
  u16 *vram = gpu.vram_mut_data();
  for (int y = 0; y < 64; ++y) {
    for (int u = 0; u < 256; ++u) {
      vram[static_cast<size_t>(y) * psx::VRAM_WIDTH + kPgxpTexBaseX + u] =
          static_cast<u16>(0x4000u | u);
    }
  }
}

// RAM addresses the test "game" stored each vertex word at; kNoSource sends
// the word through the CPU port instead of DMA.
struct VertexSources {
  u32 addr[3] = {Pgxp::kNoSource, Pgxp::kNoSource, Pgxp::kNoSource};
};

void send_vertex(Gpu &gpu, const RefVertex &v, u32 addr) {
  const u32 word = vertex_word(v.x, v.y);
  if (addr == Pgxp::kNoSource) {
    gpu.gp0(word);
  } else {
    gpu.gp0_from_ram(word, addr);
  }
}

void draw_raw_textured_tri(Gpu &gpu, const RefVertex &a, const RefVertex &b,
                           const RefVertex &c, const VertexSources &src = {}) {
  gpu.gp0(rgb_command(0x25, 128, 128, 128));
  send_vertex(gpu, a, src.addr[0]);
  gpu.gp0(uv_word(a.u, a.v, 0));
  send_vertex(gpu, b, src.addr[1]);
  gpu.gp0(uv_word(b.u, b.v, kPgxpTexpage));
  send_vertex(gpu, c, src.addr[2]);
  gpu.gp0(uv_word(c.u, c.v, 0));
}

std::unique_ptr<Gpu> make_pgxp_gpu(const Pgxp *pgxp) {
  auto gpu = std::make_unique<Gpu>();
  gpu->init(nullptr);
  gpu->reset();
  gpu->set_pgxp(pgxp);
  seed_u_ramp_texture(*gpu);
  return gpu;
}

// What RTPS + SWC2 SXY2 do: project a vertex, then store it at `addr`.
void project_and_store(Pgxp &pgxp, const RefVertex &v, float w, u32 addr) {
  pgxp.push_screen_xy(v.x, v.y, true,
                      Pgxp::PreciseVertex{static_cast<float>(v.x),
                                          static_cast<float>(v.y), w});
  pgxp.record_store(addr, 14u, vertex_word(v.x, v.y));
}

constexpr u32 kVertexAddr[3] = {0x00010000u, 0x00010004u, 0x00010008u};

bool compare_with_plain_render(const char *name, const Gpu &actual,
                               const RefVertex &v0, const RefVertex &v1,
                               const RefVertex &v2) {
  g_pgxp_enabled = false;
  auto reference = make_pgxp_gpu(nullptr);
  draw_raw_textured_tri(*reference, v0, v1, v2);
  const std::vector<u16> expected(reference->vram(),
                                  reference->vram() + kVramPixels);
  return compare_vram(name, actual, expected);
}

// Equal depths make perspective correction a no-op, so the PGXP path must
// reproduce the normal rasterizer bit for bit.
bool test_pgxp_equal_depth_matches_affine() {
  const RefVertex v0{20, 70, 128, 128, 128, 2, 3};
  const RefVertex v1{170, 75, 128, 128, 128, 200, 5};
  const RefVertex v2{26, 190, 128, 128, 128, 6, 60};

  Pgxp pgxp;
  project_and_store(pgxp, v0, 3.0f, kVertexAddr[0]);
  project_and_store(pgxp, v1, 3.0f, kVertexAddr[1]);
  project_and_store(pgxp, v2, 3.0f, kVertexAddr[2]);
  g_pgxp_enabled = true;
  auto gpu = make_pgxp_gpu(&pgxp);
  draw_raw_textured_tri(*gpu, v0, v1, v2,
                        {{kVertexAddr[0], kVertexAddr[1], kVertexAddr[2]}});
  g_pgxp_enabled = false;
  return compare_with_plain_render("pgxp equal depth == affine", *gpu, v0, v1,
                                   v2);
}

// A far right-hand vertex must compress texels toward it.
bool test_pgxp_perspective_sampling() {
  const RefVertex v0{100, 300, 128, 128, 128, 0, 0};
  const RefVertex v1{228, 300, 128, 128, 128, 128, 0};
  const RefVertex v2{100, 428, 128, 128, 128, 0, 0};
  constexpr float kNearW = 1.0f;
  constexpr float kFarW = 4.0f;

  Pgxp pgxp;
  project_and_store(pgxp, v0, kNearW, kVertexAddr[0]);
  project_and_store(pgxp, v1, kFarW, kVertexAddr[1]);
  project_and_store(pgxp, v2, kNearW, kVertexAddr[2]);
  g_pgxp_enabled = true;
  auto gpu = make_pgxp_gpu(&pgxp);
  draw_raw_textured_tri(*gpu, v0, v1, v2,
                        {{kVertexAddr[0], kVertexAddr[1], kVertexAddr[2]}});
  g_pgxp_enabled = false;

  bool ok = true;
  for (int x = 101; x < 200; x += 7) {
    const int y = 310;
    const double l1 = (x - 100) / 128.0;
    const double l2 = (y - 300) / 128.0;
    const double l0 = 1.0 - l1 - l2;
    const double q = l0 / kNearW + l1 / kFarW + l2 / kNearW;
    const int expected_u =
        static_cast<int>(std::floor((l1 * 128.0 / kFarW) / q + 0.5));
    const int affine_u = static_cast<int>(l1 * 128.0);
    const u16 pixel =
        gpu->vram()[static_cast<size_t>(y) * psx::VRAM_WIDTH + x];
    const int actual_u = pixel & 0xFF;
    if (actual_u != expected_u || (x > 110 && actual_u >= affine_u)) {
      std::fprintf(stderr,
                   "[GPU TEST] FAIL pgxp perspective x=%d y=%d u=%d "
                   "expected=%d affine=%d pixel=0x%04X\n",
                   x, y, actual_u, expected_u, affine_u, pixel);
      ok = false;
    }
  }
  if (ok) {
    std::fprintf(stdout, "[GPU TEST] PASS pgxp perspective sampling\n");
  }
  return ok;
}

// A vertex that did not come from a tracked store (here: the CPU port) must
// leave the triangle on the normal path.
bool test_pgxp_partial_match_falls_back() {
  const RefVertex v0{100, 300, 128, 128, 128, 0, 0};
  const RefVertex v1{228, 300, 128, 128, 128, 128, 0};
  const RefVertex v2{100, 428, 128, 128, 128, 0, 0};

  Pgxp pgxp;
  project_and_store(pgxp, v0, 1.0f, kVertexAddr[0]);
  project_and_store(pgxp, v1, 4.0f, kVertexAddr[1]);
  project_and_store(pgxp, v2, 1.0f, kVertexAddr[2]);
  g_pgxp_enabled = true;
  auto gpu = make_pgxp_gpu(&pgxp);
  draw_raw_textured_tri(*gpu, v0, v1, v2,
                        {{kVertexAddr[0], kVertexAddr[1], Pgxp::kNoSource}});
  g_pgxp_enabled = false;
  return compare_with_plain_render("pgxp partial match falls back", *gpu, v0,
                                   v1, v2);
}

// A triangle whose unclipped vertices are 1024+ pixels apart is not drawn at
// all; without the check this one would leave a sliver at x = 0..509.
bool test_oversized_triangle_rejected() {
  auto gpu = std::make_unique<Gpu>();
  gpu->init(nullptr);
  gpu->reset();
  gpu->gp0(rgb_command(0x20, 255, 255, 255)); // flat triangle
  gpu->gp0(vertex_word(-520, 10));
  gpu->gp0(vertex_word(510, 10));
  gpu->gp0(vertex_word(500, 40));
  const std::vector<u16> expected(kVramPixels, 0);
  return compare_vram("oversized triangle rejected", *gpu, expected);
}

// Grim Reaper's geometry pulse moves a vertex of the next draw, with PGXP off
// and on (the moved vertex must not keep its precise position).
bool test_reaper_geometry_moves_vertex() {
  const RefVertex v0{20, 70, 128, 128, 128, 2, 3};
  const RefVertex v1{170, 75, 128, 128, 128, 200, 5};
  const RefVertex v2{26, 190, 128, 128, 128, 6, 60};
  bool ok = true;
  for (int pgxp_on = 0; pgxp_on < 2; ++pgxp_on) {
    Pgxp pgxp;
    project_and_store(pgxp, v0, 2.0f, kVertexAddr[0]);
    project_and_store(pgxp, v1, 3.0f, kVertexAddr[1]);
    project_and_store(pgxp, v2, 4.0f, kVertexAddr[2]);
    g_pgxp_enabled = pgxp_on != 0;
    auto plain = make_pgxp_gpu(&pgxp);
    draw_raw_textured_tri(*plain, v0, v1, v2,
                          {{kVertexAddr[0], kVertexAddr[1], kVertexAddr[2]}});
    auto mutated = make_pgxp_gpu(&pgxp);
    mutated->set_reaper_pulse(1, 0, 0x1234567u);
    draw_raw_textured_tri(*mutated, v0, v1, v2,
                          {{kVertexAddr[0], kVertexAddr[1], kVertexAddr[2]}});
    g_pgxp_enabled = false;
    if (std::equal(plain->vram(), plain->vram() + kVramPixels,
                   mutated->vram())) {
      std::fprintf(stderr,
                   "[GPU TEST] FAIL reaper geometry (pgxp=%d): no change\n",
                   pgxp_on);
      ok = false;
    }
  }
  return ok;
}

// Memory mode: precision follows a projected vertex through CPU registers,
// RAM and the scratchpad, and stale values never inherit it.
bool test_pgxp_memory_mode_propagation() {
  const Pgxp::PreciseVertex near_v{10.25f, 20.75f, 2.0f};
  const u32 value = vertex_word(10, 20);
  constexpr u32 kPrim = 0x00012000u;      // GPU primitive word in RAM
  constexpr u32 kScratch = 0x1F800010u;   // staging in the scratchpad
  constexpr u32 kCopy = 0x00012100u;
  bool ok = true;
  auto expect = [&](const char *what, bool cond) {
    if (!cond) {
      std::fprintf(stderr, "[GPU TEST] FAIL pgxp memory mode: %s\n", what);
      ok = false;
    }
  };
  auto precise_at = [&](const Pgxp &p, u32 phys, u32 word) {
    Pgxp::PreciseVertex v;
    return p.lookup(phys, word, v) && v.x == near_v.x && v.y == near_v.y &&
           v.w == near_v.w;
  };

  Pgxp p;
  p.push_screen_xy(10, 20, true, near_v); // RTPS -> SXY2
  p.on_mfc2(14u, 8u, value);              // MFC2 t0, SXY2
  p.on_sw(8u, kScratch, value);           // SW t0 -> scratchpad
  p.on_lw(9u, kScratch, value);           // LW t1 <- scratchpad
  p.on_sw(9u, kPrim, value);              // SW t1 -> primitive
  expect("MFC2 -> SW -> LW -> SW chain", precise_at(p, kPrim, value));

  // MTC2 back into the GTE, then SWC2: precision survives the round trip.
  p.push_screen_xy(0, 0, false, {});
  p.on_mtc2(12u, 9u, value);              // MTC2 t1 -> SXY0
  p.record_store(kCopy, 12u, value);      // SWC2 SXY0
  expect("MTC2 -> SWC2", precise_at(p, kCopy, value));

  // LWC2 from tracked RAM, then SWC2.
  p.on_lwc2(13u, kPrim, value);
  p.record_store(kCopy + 4u, 13u, value);
  expect("LWC2 -> SWC2", precise_at(p, kCopy + 4u, value));

  // A register that now holds a different value must not pass precision on.
  const u32 other = vertex_word(11, 20);
  p.on_sw(9u, kPrim + 8u, other);
  expect("stale register ignored", !precise_at(p, kPrim + 8u, other));

  // An untracked store over a tracked word must clear it.
  p.on_sw(0u, kPrim, value);
  expect("untracked SW clears word", !precise_at(p, kPrim, value));

  if (ok) {
    std::fprintf(stdout, "[GPU TEST] PASS pgxp memory mode propagation\n");
  }
  return ok;
}

// Regression for screen-position matching: a different vertex that rounds
// to the same pixel (stored elsewhere, very different depth) must not be
// borrowed, and neither may a slot whose word was overwritten since.
bool test_pgxp_same_pixel_other_vertex_ignored() {
  const RefVertex v0{100, 300, 128, 128, 128, 0, 0};
  const RefVertex v1{228, 300, 128, 128, 128, 128, 0};
  const RefVertex v2{100, 428, 128, 128, 128, 0, 0};
  const RefVertex v1_moved{229, 300, 128, 128, 128, 128, 0};
  constexpr u32 kOtherObjectAddr = 0x00020000u;

  Pgxp pgxp;
  project_and_store(pgxp, v0, 1.0f, kVertexAddr[0]);
  // v1's own word was stored for an older position, then rewritten by the
  // CPU (untracked); the far vertex at the same pixel belongs elsewhere.
  project_and_store(pgxp, v1_moved, 1.0f, kVertexAddr[1]);
  project_and_store(pgxp, v1, 8.0f, kOtherObjectAddr);
  project_and_store(pgxp, v2, 1.0f, kVertexAddr[2]);
  g_pgxp_enabled = true;
  auto gpu = make_pgxp_gpu(&pgxp);
  draw_raw_textured_tri(*gpu, v0, v1, v2,
                        {{kVertexAddr[0], kVertexAddr[1], kVertexAddr[2]}});
  g_pgxp_enabled = false;
  return compare_with_plain_render("pgxp same-pixel vertex ignored", *gpu, v0,
                                   v1, v2);
}

} // namespace

int run_gpu_correctness_tests() {
  g_gpu_test_suite_signature = 1469598103934665603ull;

  const bool old_fast = g_gpu_fast_mode;
  const bool old_extreme = g_gpu_extreme_fast_mode;
  const bool old_pgxp = g_pgxp_enabled;
  g_gpu_fast_mode = false;
  g_gpu_extreme_fast_mode = false;
  g_pgxp_enabled = false;

  const std::array<std::pair<const char *, bool (*)()>, 17> tests = {{
      {"flat triangle", &test_flat_triangle},
      {"flat span edge cases", &test_flat_span_edge_cases},
      {"gouraud triangle", &test_gouraud_triangle},
      {"gouraud span edge cases", &test_gouraud_span_edge_cases},
      {"raw textured triangle", &test_raw_textured_triangle},
      {"textured span edge cases", &test_textured_span_edge_cases},
      {"gouraud textured triangle", &test_gouraud_textured_triangle},
      {"4-bit CLUT triangle", &test_4bit_clut_triangle},
      {"8-bit CLUT triangle", &test_8bit_clut_triangle},
      {"texture window triangle", &test_texture_window_triangle},
      {"oversized triangle rejection", &test_oversized_triangle_rejected},
      {"reaper geometry pulse", &test_reaper_geometry_moves_vertex},
      {"pgxp equal depth", &test_pgxp_equal_depth_matches_affine},
      {"pgxp perspective", &test_pgxp_perspective_sampling},
      {"pgxp partial match", &test_pgxp_partial_match_falls_back},
      {"pgxp same-pixel vertex", &test_pgxp_same_pixel_other_vertex_ignored},
      {"pgxp memory mode", &test_pgxp_memory_mode_propagation},
  }};

  int failed = 0;
  std::fprintf(stdout, "[GPU TEST] Running %zu deterministic GPU tests...\n",
               tests.size());
  for (const auto &test : tests) {
    if (!test.second()) {
      ++failed;
    }
  }

  g_gpu_fast_mode = old_fast;
  g_gpu_extreme_fast_mode = old_extreme;
  g_pgxp_enabled = old_pgxp;

  std::fprintf(stdout, "[GPU TEST] SUITE signature=%016llX failed=%d total=%zu\n",
               static_cast<unsigned long long>(g_gpu_test_suite_signature),
               failed, tests.size());

  if (failed != 0) {
    std::fprintf(stderr, "[GPU TEST] %d/%zu tests failed.\n", failed,
                 tests.size());
    return 1;
  }

  std::fprintf(stdout, "[GPU TEST] All %zu tests passed.\n", tests.size());
  return 0;
}


namespace {

template <typename SetupFn, typename DrawFn>
void run_gpu_benchmark_case(const char *name, int iterations,
                            SetupFn &&setup, DrawFn &&draw) {
  constexpr int kRuns = 5;
  constexpr int kWarmupIterations = 8;
  std::array<double, kRuns> ns_per_triangle{};
  u64 checksum = 1469598103934665603ull;

  for (int run = 0; run < kRuns; ++run) {
    auto gpu = std::make_unique<Gpu>();
    gpu->init(nullptr);
    gpu->reset();

    std::vector<u16> scratch(kVramPixels, 0);
    setup(*gpu, scratch);

    for (int i = 0; i < kWarmupIterations; ++i) {
      draw(*gpu);
    }

    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < iterations; ++i) {
      draw(*gpu);
    }
    const auto end = std::chrono::steady_clock::now();

    const double elapsed_ns =
        std::chrono::duration<double, std::nano>(end - start).count();
    ns_per_triangle[run] = elapsed_ns / static_cast<double>(iterations);

    const VramMetrics metrics = measure_vram(gpu->vram());
    checksum = combine_suite_signature(checksum, metrics.hash);
  }

  std::sort(ns_per_triangle.begin(), ns_per_triangle.end());
  const double best_ns = ns_per_triangle.front();
  const double median_ns = ns_per_triangle[kRuns / 2];
  const double worst_ns = ns_per_triangle.back();
  const double triangles_per_second = 1.0e9 / median_ns;

  std::fprintf(
      stdout,
      "[GPU BENCH] %-26s median_ns=%.1f best_ns=%.1f worst_ns=%.1f "
      "triangles_per_sec=%.1f checksum=%016llX\n",
      name, median_ns, best_ns, worst_ns, triangles_per_second,
      static_cast<unsigned long long>(checksum));
}

void benchmark_seed_4bit(Gpu &gpu, std::vector<u16> &scratch,
                         u16 texpage, u16 clut) {
  seed_palette(gpu, scratch, clut, 16);
  u16 *vram = gpu.vram_mut_data();
  const int tex_base_x = (texpage & 0xFu) * 64;
  const int tex_base_y = ((texpage >> 4) & 1u) * 256;
  for (int v = 0; v < 128; ++v) {
    for (int word = 0; word < 32; ++word) {
      u16 packed = 0;
      for (int nibble = 0; nibble < 4; ++nibble) {
        const int u = word * 4 + nibble;
        const u16 index = static_cast<u16>(((u + v * 3) % 15) + 1);
        packed |= static_cast<u16>(index << (nibble * 4));
      }
      const size_t index =
          static_cast<size_t>(tex_base_y + v) * psx::VRAM_WIDTH +
          static_cast<size_t>(tex_base_x + word);
      vram[index] = packed;
      scratch[index] = packed;
    }
  }
}

void benchmark_seed_8bit(Gpu &gpu, std::vector<u16> &scratch,
                         u16 texpage, u16 clut) {
  seed_palette(gpu, scratch, clut, 256);
  u16 *vram = gpu.vram_mut_data();
  const int tex_base_x = (texpage & 0xFu) * 64;
  const int tex_base_y = ((texpage >> 4) & 1u) * 256;
  for (int v = 0; v < 128; ++v) {
    for (int word = 0; word < 64; ++word) {
      const int u0 = word * 2;
      const u16 i0 = static_cast<u16>(((u0 * 5 + v * 7) % 255) + 1);
      const u16 i1 =
          static_cast<u16>((((u0 + 1) * 5 + v * 7) % 255) + 1);
      const u16 packed = static_cast<u16>(i0 | (i1 << 8));
      const size_t index =
          static_cast<size_t>(tex_base_y + v) * psx::VRAM_WIDTH +
          static_cast<size_t>(tex_base_x + word);
      vram[index] = packed;
      scratch[index] = packed;
    }
  }
}

} // namespace

int run_gpu_microbenchmark() {
  const bool old_fast = g_gpu_fast_mode;
  const bool old_extreme = g_gpu_extreme_fast_mode;

  constexpr int kIterations = 100;
  // Fast modes must never rasterize slower than the accurate path, so every
  // case runs in all three modes.
  struct BenchMode {
    const char *name;
    bool fast;
    bool extreme;
  };
  constexpr std::array<BenchMode, 3> kModes = {{
      {"off", false, false},
      {"fast", true, false},
      {"extreme", true, true},
  }};
  for (const BenchMode &mode : kModes) {
    g_gpu_fast_mode = mode.fast;
    g_gpu_extreme_fast_mode = mode.extreme;
    std::fprintf(stdout,
                 "[GPU BENCH] deterministic raster benchmark: runs=5 "
                 "iterations=%d warmup=8 mode=%s\n",
                 kIterations, mode.name);

    {
      constexpr u16 texpage = 0x0104u;
      const RefVertex v0{40, 40, 128, 128, 128, 2, 3};
      const RefVertex v1{220, 52, 128, 128, 128, 120, 8};
      const RefVertex v2{58, 205, 128, 128, 128, 12, 120};
      run_gpu_benchmark_case(
          "15-bit raw textured", kIterations,
          [=](Gpu &gpu, std::vector<u16> &scratch) {
            seed_direct_texture(gpu, scratch, 256, 0, 128, 128, false);
          },
          [=](Gpu &gpu) {
            gpu.gp0(rgb_command(0x25, 128, 128, 128));
            gpu.gp0(vertex_word(v0.x, v0.y));
            gpu.gp0(uv_word(v0.u, v0.v, 0));
            gpu.gp0(vertex_word(v1.x, v1.y));
            gpu.gp0(uv_word(v1.u, v1.v, texpage));
            gpu.gp0(vertex_word(v2.x, v2.y));
            gpu.gp0(uv_word(v2.u, v2.v, 0));
          });
    }

    {
      constexpr u16 texpage = 0x0006u;
      constexpr u16 clut = static_cast<u16>((180u << 6) | 2u);
      const RefVertex v0{260, 40, 128, 128, 128, 2, 3};
      const RefVertex v1{438, 54, 128, 128, 128, 120, 8};
      const RefVertex v2{278, 205, 128, 128, 128, 12, 120};
      run_gpu_benchmark_case(
          "4-bit CLUT textured", kIterations,
          [=](Gpu &gpu, std::vector<u16> &scratch) {
            benchmark_seed_4bit(gpu, scratch, texpage, clut);
          },
          [=](Gpu &gpu) {
            gpu.gp0(rgb_command(0x25, 128, 128, 128));
            gpu.gp0(vertex_word(v0.x, v0.y));
            gpu.gp0(uv_word(v0.u, v0.v, clut));
            gpu.gp0(vertex_word(v1.x, v1.y));
            gpu.gp0(uv_word(v1.u, v1.v, texpage));
            gpu.gp0(vertex_word(v2.x, v2.y));
            gpu.gp0(uv_word(v2.u, v2.v, 0));
          });
    }

    {
      constexpr u16 texpage = 0x0087u;
      constexpr u16 clut = static_cast<u16>((210u << 6) | 4u);
      const RefVertex v0{470, 40, 128, 128, 128, 2, 3};
      const RefVertex v1{648, 54, 128, 128, 128, 120, 8};
      const RefVertex v2{488, 205, 128, 128, 128, 12, 120};
      run_gpu_benchmark_case(
          "8-bit CLUT textured", kIterations,
          [=](Gpu &gpu, std::vector<u16> &scratch) {
            benchmark_seed_8bit(gpu, scratch, texpage, clut);
          },
          [=](Gpu &gpu) {
            gpu.gp0(rgb_command(0x25, 128, 128, 128));
            gpu.gp0(vertex_word(v0.x, v0.y));
            gpu.gp0(uv_word(v0.u, v0.v, clut));
            gpu.gp0(vertex_word(v1.x, v1.y));
            gpu.gp0(uv_word(v1.u, v1.v, texpage));
            gpu.gp0(vertex_word(v2.x, v2.y));
            gpu.gp0(uv_word(v2.u, v2.v, 0));
          });
    }

    {
      const RefVertex v0{680, 40, 96, 64, 220, 0, 0};
      const RefVertex v1{858, 54, 240, 128, 48, 0, 0};
      const RefVertex v2{698, 205, 64, 240, 160, 0, 0};
      run_gpu_benchmark_case(
          "gouraud shaded", kIterations,
          [](Gpu &, std::vector<u16> &) {},
          [=](Gpu &gpu) {
            gpu.gp0(rgb_command(0x30, v0.r, v0.g, v0.b));
            gpu.gp0(vertex_word(v0.x, v0.y));
            gpu.gp0(rgb_word(v1.r, v1.g, v1.b));
            gpu.gp0(vertex_word(v1.x, v1.y));
            gpu.gp0(rgb_word(v2.r, v2.g, v2.b));
            gpu.gp0(vertex_word(v2.x, v2.y));
          });
    }

    {
      constexpr u16 texpage = 0x0108u;
      const RefVertex v0{680, 40, 96, 64, 220, 2, 3};
      const RefVertex v1{858, 54, 240, 128, 48, 120, 8};
      const RefVertex v2{698, 205, 64, 240, 160, 12, 120};
      run_gpu_benchmark_case(
          "15-bit gouraud textured", kIterations,
          [=](Gpu &gpu, std::vector<u16> &scratch) {
            seed_direct_texture(gpu, scratch, 512, 0, 128, 128, true);
          },
          [=](Gpu &gpu) {
            gpu.gp0(rgb_command(0x34, v0.r, v0.g, v0.b));
            gpu.gp0(vertex_word(v0.x, v0.y));
            gpu.gp0(uv_word(v0.u, v0.v, 0));
            gpu.gp0(rgb_word(v1.r, v1.g, v1.b));
            gpu.gp0(vertex_word(v1.x, v1.y));
            gpu.gp0(uv_word(v1.u, v1.v, texpage));
            gpu.gp0(rgb_word(v2.r, v2.g, v2.b));
            gpu.gp0(vertex_word(v2.x, v2.y));
            gpu.gp0(uv_word(v2.u, v2.v, 0));
          });
    }
  }

  g_gpu_fast_mode = old_fast;
  g_gpu_extreme_fast_mode = old_extreme;
  return 0;
}

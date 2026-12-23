#pragma once
#include "types.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>

// How long the GPU takes to draw, in 1/1024 CPU cycles.
//
// Fitted to ps1-tests' gpu/bandwidth log, which times full-screen primitives on
// a console. VRAM is one limit: it takes two pixels a cycle, blending has to
// read them first, and a texture word that is not in the cache costs as much as
// some twenty pixels. The other is the texture unit, which looks up one texel a
// cycle. The log says nothing about small polygons, so their setup costs are
// estimates.
namespace gpu_timing {

constexpr u64 kCycle = 1024;
constexpr u64 kPixel = 544;          // 0.53
constexpr u64 kBlend = 279;          // 0.27, only for texels that do blend
constexpr u64 kTexel = 1090;         // 1.06
constexpr u64 kRectFetch = 8700;     // 8.5 per 8-byte texture word
constexpr u64 kPolygonFetch = 11370; // 11.1
constexpr u64 kCopyPixel = 1380;     // 1.35
constexpr u64 kRectRow = 1100;
constexpr u64 kPolygonRow = 1840;
constexpr u64 kRectSetup = 8 * kCycle;
constexpr u64 kTriangleSetup = 23 * kCycle;
constexpr u64 kTexturedSetup = 90 * kCycle;
constexpr u64 kShadedSetup = 144 * kCycle;
// The texture cache holds 256 words of 8 bytes.
constexpr u32 kCacheWords = 256;

// Texels in one 8-byte texture word, as a shift: 16, 8 or 4.
constexpr u32 texture_word_shift(u32 depth) {
  return depth == 0u ? 4u : depth == 1u ? 3u : 2u;
}

// `reads` is how many of the `count` pixels the GPU has to read back first.
constexpr u64 pixels(u64 count, u64 reads, bool textured, u64 fetch_time) {
  const u64 memory = count * kPixel + reads * kBlend + fetch_time;
  return textured ? std::max(memory, count * kTexel) : memory;
}

constexpr u64 fill(u32 w, u32 h) {
  return h * (6u * kCycle + kCycle / 2u + w * (kCycle / 16u));
}

constexpr u64 copy(u32 w, u32 h) { return u64{w} * h * kCopyPixel; }

struct Box {
  int x0 = 0, y0 = 0, x1 = 0, y1 = 0; // x1 and y1 are exclusive
};

struct Point {
  float x = 0.0f, y = 0.0f;
};

// What is left of a triangle inside `clip`: its area and its height.
struct Coverage {
  float area = 0.0f;
  float rows = 0.0f;
};

inline Coverage visible_part(const Point (&triangle)[3], const Box &clip) {
  // Clipping a triangle to four edges leaves at most seven corners.
  Point shape[8] = {triangle[0], triangle[1], triangle[2]};
  int count = 3;
  const float limits[4] = {
      static_cast<float>(clip.x0), static_cast<float>(-clip.x1),
      static_cast<float>(clip.y0), static_cast<float>(-clip.y1)};
  for (int side = 0; side < 4 && count > 0; ++side) {
    const auto inside_by = [&](const Point &p) {
      const float along = side < 2 ? p.x : p.y;
      return ((side & 1) != 0 ? -along : along) - limits[side];
    };
    Point next[8];
    int kept = 0;
    for (int i = 0; i < count; ++i) {
      const Point &a = shape[i];
      const Point &b = shape[(i + 1) % count];
      const float da = inside_by(a);
      const float db = inside_by(b);
      if (da >= 0.0f) {
        next[kept++] = a;
      }
      if ((da >= 0.0f) != (db >= 0.0f)) {
        const float t = da / (da - db);
        next[kept++] = {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t};
      }
    }
    std::copy(next, next + kept, shape);
    count = kept;
  }
  Coverage out;
  if (count < 3) {
    return out;
  }
  float top = shape[0].y;
  float bottom = shape[0].y;
  for (int i = 0; i < count; ++i) {
    const Point &a = shape[i];
    const Point &b = shape[(i + 1) % count];
    out.area += a.x * b.y - b.x * a.y;
    top = std::min(top, a.y);
    bottom = std::max(bottom, a.y);
  }
  out.area = std::fabs(out.area) * 0.5f;
  out.rows = bottom - top;
  return out;
}

} // namespace gpu_timing

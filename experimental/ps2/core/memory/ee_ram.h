#pragma once

#include "common/types.h"

#include <algorithm>
#include <array>
#include <cstddef>
#include <span>
#include <vector>

namespace ps2 {

class EeRam {
public:
    static constexpr std::size_t kSize = 32u * 1024u * 1024u;
    static constexpr u32 kPageSize = 4096u;
    static constexpr u32 kPageCount =
        static_cast<u32>(kSize / kPageSize);

    EeRam();

    void reset();

    [[nodiscard]] bool read8(u32 offset, u8& value) const;
    [[nodiscard]] bool read16(u32 offset, u16& value) const;
    [[nodiscard]] bool read32(u32 offset, u32& value) const;
    [[nodiscard]] bool read64(u32 offset, u64& value) const;

    [[nodiscard]] bool write8(u32 offset, u8 value);
    [[nodiscard]] bool write16(u32 offset, u16 value);
    [[nodiscard]] bool write32(u32 offset, u32 value);
    [[nodiscard]] bool write64(u32 offset, u64 value);
    [[nodiscard]] bool fill_zero(u32 offset, std::size_t length);
    [[nodiscard]] bool nibble_swap(u32 offset, std::size_t length,
                                   u8& last_original);
    [[nodiscard]] bool copy_forward(u32 destination, u32 source,
                                    std::size_t length, u8& last_value);
    [[nodiscard]] bool matches_words(u32 offset,
                                     std::span<const u32> words) const;

    [[nodiscard]] constexpr std::size_t size() const { return kSize; }
    [[nodiscard]] u8* data() { return data_.data(); }
    [[nodiscard]] const u8* data() const { return data_.data(); }
    [[nodiscard]] u32* page_generation_data() {
        return page_generation_.data();
    }
    [[nodiscard]] const u32* page_generation_data() const {
        return page_generation_.data();
    }
    [[nodiscard]] u8* code_page_tracked_data() {
        return code_page_tracked_.data();
    }
    [[nodiscard]] const u8* code_page_tracked_data() const {
        return code_page_tracked_.data();
    }
    [[nodiscard]] u32 page_generation(u32 offset) const {
        return page_generation_[offset / kPageSize];
    }

    // code_page_tracked_ holds one bit per 512-byte region of each page;
    // a write bumps the page generation only if it touches a region that
    // holds translated code, so data next to code does not invalidate it.
    static constexpr u32 kCodeRegionShift = 9u;
    [[nodiscard]] static u8 code_region_bit(u32 offset) {
        return static_cast<u8>(
            1u << ((offset >> kCodeRegionShift) & 7u));
    }
    // Region bits of [page_offset, page_offset + width) within one page.
    [[nodiscard]] static u8 code_region_bits(
        u32 page_offset, std::size_t width) {
        const u32 last = static_cast<u32>(std::min<std::size_t>(
            kPageSize - 1u, page_offset + width - 1u));
        const u32 first_region = page_offset >> kCodeRegionShift;
        const u32 last_region = last >> kCodeRegionShift;
        return static_cast<u8>(
            ((2u << last_region) - 1u) & ~((1u << first_region) - 1u));
    }
    // Shared by EeRam writes and the interpreter's direct RAM stores.
    static void note_store(u32* page_generations, const u8* tracked,
                           u32 offset, std::size_t width) {
        if (width == 0u) return;
        const std::size_t end = static_cast<std::size_t>(offset) + width;
        for (std::size_t at = offset; at < end;) {
            const u32 page = static_cast<u32>(at / kPageSize);
            const u32 page_offset = static_cast<u32>(at % kPageSize);
            const std::size_t chunk =
                std::min<std::size_t>(end - at, kPageSize - page_offset);
            if ((tracked[page] & code_region_bits(page_offset, chunk)) != 0u) {
                ++page_generations[page];
            }
            at += chunk;
        }
    }
    void track_code_range(u32 offset, std::size_t width) {
        const std::size_t end = static_cast<std::size_t>(offset) + width;
        for (std::size_t at = offset; at < end;) {
            const u32 page_offset = static_cast<u32>(at % kPageSize);
            const std::size_t chunk =
                std::min<std::size_t>(end - at, kPageSize - page_offset);
            code_page_tracked_[at / kPageSize] |=
                code_region_bits(page_offset, chunk);
            at += chunk;
        }
    }
    // Whole page: every region holds code.
    void track_code_page(u32 offset) {
        code_page_tracked_[offset / kPageSize] = 0xFFu;
    }

private:
    [[nodiscard]] bool contains(u32 offset, std::size_t width) const;
    void mark_written(u32 offset, std::size_t width);

    std::vector<u8> data_;
    std::array<u32, kPageCount> page_generation_{};
    std::array<u8, kPageCount> code_page_tracked_{};
};

} // namespace ps2

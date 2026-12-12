#pragma once

#include "io/p2_layout_tables.generated.hpp"
#include <cstdint>

namespace dtsx::io {

// Physical and preset portion of Windows 35A70..38CF0. Custom channel
// descriptors (type 0) and coordinate conversion are separate native paths.
struct P2ChannelLayout final {
    std::uint32_t type = 0x10000U;
    std::uint32_t mask = 0;
    static constexpr std::uint32_t lfe_mask = 0x10020U;

    [[nodiscard]] std::uint32_t physical_mask() const noexcept {
        if (type == 0x10000U) return mask;
        for (const auto& preset : p2_layout_tables::presets)
            if (preset[0] == type) return preset[1];
        return 0;
    }
    [[nodiscard]] bool valid() const noexcept { return physical_mask() != 0; }
    [[nodiscard]] static unsigned popcount(std::uint32_t bits) noexcept {
        unsigned count = 0;
        for (; bits; bits &= bits - 1U) ++count;
        return count;
    }
    [[nodiscard]] unsigned channel_count() const noexcept { return popcount(physical_mask()); }
    [[nodiscard]] unsigned fullrange_count() const noexcept {
        return popcount(physical_mask() & ~lfe_mask);
    }
    [[nodiscard]] unsigned lfe_count() const noexcept { return popcount(physical_mask() & lfe_mask); }

    // 35170 compares the fullrange sets, deliberately ignoring LFE membership.
    [[nodiscard]] int same_fullrange(const P2ChannelLayout& other, unsigned& result) const noexcept {
        if (!valid() || !other.valid()) return -10012;
        result = (physical_mask() & ~lfe_mask) == (other.physical_mask() & ~lfe_mask);
        return 0;
    }
    [[nodiscard]] int bit_at(unsigned index, unsigned& bit) const noexcept {
        if (!valid()) return -10012;
        if (index >= 32U) return -10006;
        const auto bits = physical_mask();
        for (unsigned b = 0; b < 32; ++b) {
            if (!(bits & (1U << b))) continue;
            if (!index--) { bit = b; return 0; }
        }
        return -10012;
    }
    [[nodiscard]] int label_at(unsigned index, unsigned& label) const noexcept {
        unsigned bit = 0;
        const auto status = bit_at(index, bit);
        if (status < 0) return status;
        label = p2_layout_tables::labels[bit];
        return 0;
    }
    // 36880 preserves index when a nonzero label is absent.
    [[nodiscard]] int find_label(unsigned label, unsigned& found, unsigned& index) const noexcept {
        if (!valid()) return -10012;
        if (!label) return -10006;
        unsigned current = 0;
        const auto bits = physical_mask();
        for (unsigned bit = 0; bit < 32; ++bit) {
            if (!(bits & (1U << bit))) continue;
            if (p2_layout_tables::labels[bit] == label) {
                found = 1; index = current; return 0;
            }
            ++current;
        }
        found = 0;
        return 0;
    }
    // Only the polar type 10 representation used by the general downmixer.
    [[nodiscard]] int polar_position(unsigned index, std::array<std::int32_t, 3>& position) const noexcept {
        unsigned bit = 0;
        const auto status = bit_at(index, bit);
        if (status < 0) return status;
        position = p2_layout_tables::positions[bit];
        return 0;
    }
};

} // namespace dtsx::io

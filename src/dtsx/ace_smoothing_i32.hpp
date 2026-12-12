#pragma once

#include "dtsx/ace_spectral_i32.hpp"
#include "dtsx/ace_smoothing_tables.generated.hpp"

#include <algorithm>
#include <array>
#include <vector>

namespace dtsx {

// Windows D66A0 paired-table log2, including negative/zero branches.
inline std::int32_t ace_log2_windows_i32(std::int32_t value,
                                        const unsigned input_fraction,
                                        const unsigned output_fraction) noexcept {
    if (input_fraction > 31U || output_fraction > 31U || value < 0) return 0;
    if (value == 0) return (std::numeric_limits<std::int32_t>::min)();
    int exponent = 31;
    while (value < 0x40000000) { value *= 2; --exponent; }
    const auto index = (static_cast<std::uint32_t>(value - 0x40000000) >> 23U) * 2U;
    const auto interpolated = static_cast<std::int32_t>((static_cast<std::int64_t>(value & 0x7FFFFF)
        * detail::kAceLog2Windows[index + 1U] + 0x10000000LL) >> 29U);
    const auto fraction = ace_spectral_wrap_add(interpolated, detail::kAceLog2Windows[index])
        >> (31U - output_fraction);
    return static_cast<std::int32_t>(static_cast<std::uint32_t>(fraction)
        + ((static_cast<std::uint32_t>(exponent) - input_fraction) << output_fraction));
}

// D1D10/D1E00 interpolation after D1DB0/D1EB0 quadrant folding. Source
// complements signed table values and uses truncating high products.
inline std::int32_t ace_trig_windows_i32(const std::int32_t angle, const bool cosine) noexcept {
    const auto doubled = static_cast<std::uint32_t>(angle) * 2U;
    const auto sign = cosine ? (doubled ^ static_cast<std::uint32_t>(angle)) & 0x80000000U
                             : static_cast<std::uint32_t>(angle) & 0x80000000U;
    const auto magnitude = static_cast<std::int32_t>(doubled) < 0 ? ~doubled : doubled;
    const bool upper = magnitude >= 0x40000000U;
    const auto folded = upper ? magnitude == 0x40000000U ? 0x3FFFFFFFU : 0x80000000U - magnitude : magnitude;
    const bool use_cosine = cosine != upper;
    const auto index = (folded >> 24U) & ~1U;
    auto base = detail::kAceTrigWindows[index + (use_cosine ? 0U : 1U)];
    auto other = detail::kAceTrigWindows[index + (use_cosine ? 1U : 0U)];
    if (sign != 0U) { base = ~base; other = ~other; }
    const auto raw_delta = static_cast<std::int32_t>((folded - ((index + 1U) << 24U)) << 3U);
    const auto delta = static_cast<std::int32_t>((static_cast<std::int64_t>(raw_delta) * 0x6487ED51LL) >> 32U);
    const auto first = static_cast<std::int32_t>((static_cast<std::int64_t>(other) * delta) >> 32U);
    const auto square = static_cast<std::int32_t>((static_cast<std::int64_t>(delta) * delta) >> 32U);
    const auto second = static_cast<std::int32_t>((static_cast<std::int64_t>(base) * square) >> 32U) >> 1U;
    const auto cubic_scale = static_cast<std::int32_t>((static_cast<std::int64_t>(square)
        * (use_cosine ? 0x2AAAAAABLL : -0x2AAAAAAALL)) >> 32U);
    const auto third = static_cast<std::int32_t>((static_cast<std::int64_t>(first) * cubic_scale) >> 32U);
    auto result = static_cast<std::uint32_t>(third) - static_cast<std::uint32_t>(second)
        + static_cast<std::uint32_t>(base);
    result = use_cosine ? result - static_cast<std::uint32_t>(first) : result + static_cast<std::uint32_t>(first);
    return static_cast<std::int32_t>(result);
}

// D11E0's four-dimensional Williamson matrix, normalized into Q30.
inline std::array<std::int32_t, 16> ace_smoothing_matrix_i32(const std::int32_t theta) noexcept {
    const auto angle = static_cast<std::int32_t>((static_cast<std::int64_t>(theta) + 1LL) >> 1U);
    const auto cosine = ace_trig_windows_i32(angle, true);
    const auto sine = ace_trig_windows_i32(angle, false);
    const auto sine2 = ace_trig_windows_i32(static_cast<std::int32_t>(static_cast<std::uint32_t>(angle) * 2U), false);
    const auto minus_sine = static_cast<std::int32_t>(0U - static_cast<std::uint32_t>(sine));
    const auto minus_sine2 = static_cast<std::int32_t>(0U - static_cast<std::uint32_t>(sine2));
    std::array<std::int32_t, 16> matrix{{cosine,sine,minus_sine,sine2,
        minus_sine,cosine,minus_sine2,minus_sine,
        sine,sine2,cosine,minus_sine,
        minus_sine2,sine,sine,cosine}};
    std::uint32_t energy = 0U;
    for (const auto value : {cosine, sine, minus_sine, sine2}) {
        energy += static_cast<std::uint32_t>((static_cast<std::int64_t>(value) * value + 0x100000000LL) >> 33U);
    }
    const auto root = static_cast<std::int32_t>(ace_sqrt_windows_i32(static_cast<std::int32_t>(energy), 29U));
    const auto gain = ace_divide_windows_i32(1, 1, 32, root, 3);
    for (auto& value : matrix) value = static_cast<std::int32_t>((static_cast<std::int64_t>(value) * gain + 0x80000000LL) >> 32U);
    return matrix;
}

// D0DC0 -> D0CE0. Full source smoothing, with transpose matrix, per-product
// Q30 rounding, reverse-and-repeat for incomplete quartets, and final4-way
// deinterleave. Unprocessed row/band tails retain their native contents.
inline bool ace_in_band_smoothing_i32(std::vector<std::int32_t>& data,
                                     const unsigned groups,
                                     const unsigned pulses,
                                     const unsigned conditioning) noexcept {
    if (data.size() > 1024U || conditioning > 3U) return false;
    if (data.empty() || conditioning == 0U || pulses == 0U
        || static_cast<std::uint64_t>(pulses) * 2U >= data.size()) return true;
    if (groups == 0U) return false;
    const auto width = data.size() / groups;
    const auto quartets = width / 4U;
    if (quartets == 0U) return true;
    const auto ratio = ace_divide_windows_i32(2, static_cast<std::int32_t>(pulses), 32,
        static_cast<std::int32_t>(data.size()), 32);
    const auto log = ace_log2_windows_i32(ratio, 30U, 28U);
    const auto shaped_log = static_cast<std::int32_t>((static_cast<std::int64_t>(log) * 0x2EB85200LL + 0x20000000LL) >> 30U);
    const auto shaped = ace_pow2_windows_i32(shaped_log, 28U, 29U);
    const auto weighted = static_cast<std::int32_t>((static_cast<std::int64_t>(shaped)
        * detail::kAceConditioningWindows[conditioning - 1U] + 0x4000000LL) >> 27U);
    const auto exponent = static_cast<std::int32_t>((0x20000000LL - static_cast<std::int64_t>(weighted) * 0x453FD62FLL) >> 30U);
    const auto theta = ace_pow2_windows_i32(exponent, 28U, 30U);
    std::array<std::int32_t, 16> matrix{};
    for (unsigned i = 0; i < 4; ++i) matrix[i * 4U + i] = 0x40000000;
    if (theta > 0) matrix = ace_smoothing_matrix_i32(theta);
    const auto mix = [&](std::int32_t* block) {
        std::array<std::int32_t,4> mixed{};
        for (unsigned row=0;row<4;++row) for (unsigned col=0;col<4;++col) {
            const auto term=static_cast<std::int32_t>((static_cast<std::int64_t>(block[col]) * matrix[col*4U+row] + 0x20000000LL)>>30U);
            mixed[row]=ace_spectral_wrap_add(mixed[row],term);
        }
        std::copy(mixed.begin(),mixed.end(),block);
    };
    std::vector<std::int32_t> scratch(quartets * 4U);
    for (unsigned group = 0U; group < groups; ++group) {
        auto* const row = data.data() + group * width;
        if ((width & 3U) != 0U) {
            for (std::size_t i = 0U; i < quartets; ++i) mix(row + i * 4U);
            std::reverse(row, row + width);
        }
        for (std::size_t i = 0U; i < quartets; ++i) mix(row + i * 4U);
        for (std::size_t i = 0U; i < quartets; ++i) for (unsigned col = 0U; col < 4U; ++col) scratch[col * quartets + i] = row[i * 4U + col];
        std::copy(scratch.begin(),scratch.end(),row);
    }
    return true;
}

} // namespace dtsx

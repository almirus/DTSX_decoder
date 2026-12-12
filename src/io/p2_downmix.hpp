#pragma once

#include "io/p2_downmix_tables.generated.hpp"
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>
#include <utility>

namespace dtsx::io {

struct P2DownmixConfig final {
    std::uint32_t source_mask = 0;
    std::uint32_t destination_mask = 0;
    unsigned signal_bits = 23;
    unsigned coefficient_bits = 15;
    // Native configuration offsets30h/34h/38h/3Ch respectively.
    bool alternate_surround = false;
    bool alternate_stereo = false;
    bool fold_lfe = false;
    unsigned normalization_mode = 1;
};

namespace p2_downmix_detail {
inline unsigned count(std::uint32_t mask) noexcept {
    unsigned n = 0; for (; mask; mask &= mask - 1) ++n; return n;
}
inline unsigned index(std::uint32_t mask, unsigned bit) noexcept {
    return count(mask & ((std::uint32_t{1} << bit) - 1U));
}
// 33F40 uses the signed difference directly as an x86 shift count.
inline std::int32_t precision(std::int32_t value, int from, int to) noexcept {
    const int difference = to - from;
    const unsigned shift = static_cast<unsigned>(difference) & 31U;
    return difference > 0 ? static_cast<std::int32_t>(static_cast<std::uint32_t>(value) << shift)
        : value >> shift;
}
inline std::uint64_t absolute(std::uint64_t value) noexcept {
    // 33E60 extracts the sign after doubling, including 64-bit wrap.
    const auto doubled = value << 1U;
    return static_cast<std::int64_t>(doubled) < 0 ? std::uint64_t{0} - value : value;
}
inline std::uint32_t root(std::uint64_t value) noexcept {
    std::uint32_t result = 0;
    for (std::uint32_t bit = 0x80000000U; bit; bit >>= 1U) {
        const std::uint64_t trial = result | bit;
        if (trial * trial <= value) result |= bit;
    }
    return result;
}
inline std::int32_t divide(std::int32_t value, std::int32_t denominator, unsigned q) noexcept {
    const auto numerator = static_cast<std::int64_t>(
        (static_cast<std::uint64_t>(static_cast<std::int64_t>(value)) << q)
        + static_cast<std::uint64_t>(denominator / 2));
    return static_cast<std::int32_t>(numerator / denominator);
}
}

// Windows P2 2D1C0 (x86sub_1002D930), integer 3D downmixer render.
// Coefficients are input-major; matrix initialization/layout selection is a
// separate native stage. Keep per-contribution rounding and wrapping ADD.
struct P2DownmixMatrix final {
    std::vector<std::vector<std::int32_t>> coefficients;
    std::uint32_t fractional_bits = 15;
    std::int32_t zero_coefficient = 0;
    std::int32_t unity_coefficient = 32768;
    std::int32_t clip_minimum = -8388608;
    std::int32_t clip_maximum = 8388607;

    std::int32_t saturation_prevention_scalar = 32768;

    // Windows2CF80 ->2D430 ->2D990: physical-bitmask configuration path.
    // Preset codes are resolved to literal physical masks in the table header.
    [[nodiscard]] int initialize(const P2DownmixConfig& config) {
        using namespace p2_downmix_detail;
        using namespace p2_downmix_tables;
        if (!config.source_mask || !config.destination_mask) return -10012;
        if (config.signal_bits < 1 || config.signal_bits > 31
            || config.coefficient_bits < 1 || config.coefficient_bits > 31
            || config.normalization_mode > 1) return -10006;
        const Profile* destination = nullptr;
        for (const auto& profile : destinations)
            if ((profile.mask & ~32U) == (config.destination_mask & ~32U)) {
                destination = &profile; break;
            }
        if (!destination) return -10006;
        unsigned source_profile = static_cast<unsigned>(source_masks.size());
        for (unsigned i = 0; i < source_masks.size(); ++i)
            if ((source_masks[i] & ~32U) == (config.source_mask & ~32U)) {
                source_profile = i; break;
            }
        if (source_profile == source_masks.size()) return -10006;
        const auto* table = destination->coefficients;
        const auto source_code = config.source_mask & ~32U;
        if (config.alternate_surround
            && (destination->code == 0x1F50006U || destination->code == 0x2C00008U)
            && (source_code == (source_masks[3] & ~32U)
                || source_code == (source_masks[4] & ~32U)
                || source_code == (source_masks[12] & ~32U)
                || source_code == (source_masks[13] & ~32U))) {
            table = destination->code == 0x1F50006U
                ? alternate_surround6.data() : alternate_surround8.data();
        } else if (config.alternate_stereo && destination->code == 0xC90002U)
            table = alternate_stereo.data();
        P2DownmixMatrix next;
        next.fractional_bits = config.coefficient_bits;
        next.unity_coefficient = static_cast<std::int32_t>(1U << config.coefficient_bits);
        next.clip_minimum = static_cast<std::int32_t>(0U - (1U << config.signal_bits));
        next.clip_maximum = static_cast<std::int32_t>((1U << config.signal_bits) - 1U);
        const auto inputs = count(config.source_mask), outputs = count(config.destination_mask);
        next.coefficients.assign(inputs, std::vector<std::int32_t>(outputs));
        for (unsigned in_bit = 0; in_bit < 32; ++in_bit) {
            if (!(config.source_mask & (1U << in_bit))) continue;
            if (!(source_table_mask & (1U << in_bit))) return -10012;
            for (unsigned out_bit = 0; out_bit < 32; ++out_bit) {
                if (!(config.destination_mask & (1U << out_bit))) continue;
                if (!(destination->table_mask & (1U << out_bit))) return -10012;
                const auto value = table[index(source_table_mask, in_bit)
                    * count(destination->table_mask) + index(destination->table_mask, out_bit)];
                next.coefficients[index(config.source_mask, in_bit)][index(config.destination_mask, out_bit)]
                    = precision(value, 15, config.coefficient_bits);
            }
        }
        const auto unity = precision(32768, 15, config.coefficient_bits);
        std::int32_t scalar = unity;
        if (config.normalization_mode == 1) {
            auto maximum = static_cast<std::uint64_t>(static_cast<std::int64_t>(unity) * unity);
            for (unsigned out = 0; out < outputs; ++out) {
                std::uint64_t sum = 0;
                for (unsigned in = 0; in < inputs; ++in) {
                    const auto gain = static_cast<std::int64_t>(next.coefficients[in][out]);
                    sum += static_cast<std::uint64_t>(gain * gain);
                }
                const auto magnitude = absolute(sum);
                if (static_cast<std::int64_t>(magnitude) > static_cast<std::int64_t>(maximum)) maximum = magnitude;
            }
            scalar = static_cast<std::int32_t>(root(maximum));
        } else {
            std::int64_t maximum = unity;
            for (unsigned out = 0; out < outputs; ++out) {
                std::int64_t sum = 0;
                for (unsigned in = 0; in < inputs; ++in)
                    sum += static_cast<std::int64_t>(absolute(static_cast<std::uint64_t>(
                        static_cast<std::int64_t>(next.coefficients[in][out]))));
                maximum = (std::max)(maximum, sum);
            }
            scalar = static_cast<std::int32_t>(maximum);
        }
        if (config.fold_lfe && (config.source_mask & 32U) && !(config.destination_mask & 32U)) {
            if ((config.destination_mask & 6U) != 6U) return -10012;
            const auto gain = precision(73357, 15, config.coefficient_bits);
            auto& lfe = next.coefficients[index(config.source_mask, 5)];
            lfe[index(config.destination_mask, 1)] = gain;
            lfe[index(config.destination_mask, 2)] = gain;
            if (scalar) {
                const auto divisor = precision(config.normalization_mode == 1 ? 23170
                    : scalar <= unity ? 10362 : 16384, 15, config.coefficient_bits);
                if (!divisor) return -10006;
                scalar = divide(scalar, divisor, config.coefficient_bits);
            }
        }
        if (scalar)
            for (auto& row : next.coefficients)
                for (auto& gain : row) gain = divide(gain, scalar, config.coefficient_bits);
        next.saturation_prevention_scalar = scalar;
        *this = std::move(next);
        return 0;
    }

    [[nodiscard]] int render(const std::int32_t* const* input,
        std::int32_t* const* output, std::size_t input_count,
        std::size_t output_count, std::int32_t sample_count,
        unsigned flags = 0) const noexcept {
        if (!input || !output || input == output || sample_count <= 0
            || fractional_bits < 1 || fractional_bits > 31
            || coefficients.size() != input_count) return -10006;
        for (std::size_t in = 0; in < input_count; ++in)
            if (!input[in] || coefficients[in].size() != output_count) return -10006;
        for (std::size_t out = 0; out < output_count; ++out)
            if (!output[out]) return -10006;
        for (std::size_t out = 0; out < output_count; ++out)
            std::fill_n(output[out], sample_count, 0);
        const std::int64_t rounding = std::int64_t{1} << (fractional_bits - 1);
        for (std::size_t in = 0; in < input_count; ++in) {
            for (std::size_t out = 0; out < output_count; ++out) {
                const auto gain = coefficients[in][out];
                if (gain == 0 || gain == zero_coefficient) continue;
                for (std::int32_t i = 0; i < sample_count; ++i) {
                    const auto value = gain == unity_coefficient
                        ? static_cast<std::int64_t>(input[in][i])
                        : (static_cast<std::int64_t>(input[in][i]) * gain + rounding)
                            >> fractional_bits;
                    output[out][i] = static_cast<std::int32_t>(
                        static_cast<std::uint32_t>(output[out][i])
                        + static_cast<std::uint32_t>(value));
                }
            }
        }
        if (flags & 1U)
            for (std::size_t out = 0; out < output_count; ++out)
                for (std::int32_t i = 0; i < sample_count; ++i)
                    output[out][i] = output[out][i] > clip_maximum ? clip_maximum
                        : (std::max)(output[out][i], clip_minimum);
        return 0;
    }
};

} // namespace dtsx::io

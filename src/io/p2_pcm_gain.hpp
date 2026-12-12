#pragma once

#include "dtsx/ace_lfe.hpp"
#include <cstddef>
#include <cstdint>

namespace dtsx::io {

// Windows 2B7E0 at 27E32 gains the previous PCM bank; 27E49 publishes it.
// Endpoints are Q27 in the native renderer's PCM domain (its caller supplies
// 24-bit decoder samples shifted left by six). Bit5/bit16 select LFE gain;
// all other active physical speaker bits select bed gain. Compact channel
// pointers follow ascending active physical bits, rather than layout order.
// The caller must derive endpoints from output level, codec/mixer level,
// volume and DRC controls; this kernel does not infer them from PCM.
inline bool apply_p2_pcm_gain(
    std::int32_t current_bed, std::int32_t previous_bed,
    std::int32_t current_lfe, std::int32_t previous_lfe,
    const std::int32_t* const* input, std::int32_t* const* output,
    std::uint32_t physical_mask, std::size_t channel_count,
    std::size_t sample_count) noexcept {
    if (sample_count == 0U || channel_count == 0U) { return true; }
    if (input == nullptr || output == nullptr || channel_count > 12U
        || sample_count > 1024U) { return false; }
    std::size_t active = 0U;
    for (unsigned bit = 0U; bit < 32U; ++bit) {
        if ((physical_mask & (std::uint32_t{1} << bit)) != 0U) { ++active; }
    }
    if (active != channel_count) { return false; }
    for (std::size_t channel = 0U; channel < channel_count; ++channel) {
        if (input[channel] == nullptr || output[channel] == nullptr) { return false; }
    }
    // D1BB0(0x100000, samples<<20, 31) -> D1A40(1,num,32,den,32).
    const auto inverse = dtsx::ace_fixed_divide_native(1, 0x100000,
        32, static_cast<std::int32_t>(sample_count << 20U), 32);
    const auto step = [inverse](std::int32_t current, std::int32_t previous) {
        return ((static_cast<std::int64_t>(current) - previous) * inverse
            + 0x40000000LL) >> 31;
    };
    const auto bed_step = step(current_bed, previous_bed);
    const auto lfe_step = step(current_lfe, previous_lfe);
    std::size_t channel = 0U;
    for (unsigned bit = 0U; bit < 32U; ++bit) {
        const auto mask = std::uint32_t{1} << bit;
        if ((physical_mask & mask) == 0U) { continue; }
        const bool lfe = bit == 5U || bit == 16U;
        std::int64_t gain = lfe ? previous_lfe : previous_bed;
        const auto increment = lfe ? lfe_step : bed_step;
        for (std::size_t sample = 0U; sample < sample_count; ++sample) {
            // B8C7 advances gain before the first sample; B8D9 rounds once.
            gain += increment;
            const auto value = (static_cast<std::int64_t>(input[channel][sample])
                * gain + 0x4000000LL) >> 27;
            output[channel][sample] = static_cast<std::int32_t>(value);
        }
        ++channel;
    }
    return true;
}

} // namespace dtsx::io

#pragma once

#include "io/p2_upmix_pcm.hpp"
#include <algorithm>

namespace dtsx::io {

// Windows644C0 / x86sub_100737A0, seven words at core state+FDB8.
// Keep unnamed native words until their semantics are established.
struct P2UpmixCoreConfig final {
    std::uint32_t input_mask = 0;
    std::uint32_t input_count = 0;
    std::uint32_t word2 = 0;
    std::uint32_t output_mask = 0;
    std::uint32_t output_count = 0;
    std::uint32_t word5 = 0;
    std::uint32_t word6 = 0;
};

[[nodiscard]] inline unsigned p2_upmix_main_count(std::uint32_t mask) noexcept {
    // Windows64580/sub_10073880 excludes LFEs and the three auxiliary slots.
    unsigned count = 0;
    for (auto bits = mask & ~0x30E00000U; bits; bits &= bits - 1U) ++count;
    return count;
}

[[nodiscard]] inline int p2_validate_upmix_core(const P2UpmixCoreConfig* config) noexcept {
    if (!config) return -10006;
    if (config->word5 > 1 || config->word6 > 0x40000000U || config->input_count > 13
        || config->output_count > 25 || config->output_count != p2_upmix_main_count(config->output_mask))
        return -10012;
    // Windows staticF05D0 / x86DC43C. This validator is not a promise that
    // every surrounding player profile accepts these input layouts.
    constexpr std::array<std::uint32_t, 15> supported{
        1,6,7,0x26,0x27,0x1E,0x1F,0x3F,0xDF,0x601E,0x3601E,
        0x601F,0x3601F,0x60DF,0x360DF};
    const auto mask = config->input_mask & 0xCFFFFFFFU;
    return std::find(supported.begin(), supported.end(), mask) != supported.end() ? 0 : -10012;
}

// First operation of Windows3E0D0:645D0 / x86sub_100738D0. Zero auxiliary
// output slots, then compact all other pointers for the synthesis stage.
// LFEs remain in this pointer list even though main_count excludes them.
[[nodiscard]] inline int p2_prepare_upmix_core_output(std::uint32_t mask,
    std::int32_t* const* output, std::int32_t** synthesis, unsigned samples) noexcept {
    for (unsigned bit = 21; bit <= 23; ++bit) {
        const auto flag = 1U << bit;
        if (mask & flag) {
            auto* target = output[p2_upmix_pcm_detail::ordinal(mask, flag)];
            if (samples && !target) return -10006;
            if (samples) std::fill_n(target, samples, 0);
        }
    }
    unsigned compact = 0;
    for (unsigned bit = 0; bit < 32; ++bit) {
        if (!(mask & (1U << bit))) continue;
        if (bit == 31) return -10006;
        if (bit < 21 || bit > 23) *synthesis++ = output[compact];
        ++compact;
    }
    return 0;
}

} // namespace dtsx::io

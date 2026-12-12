#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace dtsx::io {

// Fixed-point object/channel upmixer PCM boundary. Windows2DC50/2DE70,
// x86sub_1002E360/sub_1002E520. This is distinct from the APE compact input.
struct P2UpmixPcmFrame final {
    std::uint16_t bit_depth = 24;
    std::uint16_t reserved = 0;
    std::uint32_t sample_rate = 48000;
    std::uint32_t speaker_mask = 0;
    std::uint32_t flags = 0;
    std::uint32_t sample_count = 256;
    std::array<std::int32_t*, 32> channels{}; // ascending physical speaker bits
    std::array<std::uint32_t, 4> extension{};
};

namespace p2_upmix_pcm_detail {
// Windows staticE9200, x86C3278. Activity11 aliases activity2 in PARMA,
// while they have different physical speaker bits.
inline constexpr std::array<std::uint32_t, 20> activity_to_parma{
    1,6,24,0x10000000,32,0x6000,0xC0,0x1000,0x40000,0xC00,
    0x300,24,0x20000000,0x180000,0x8000,0x30000,0x200000,
    0xC00000,0x3000000,0xC000000};
// Windows staticE95E0, x86C3900. Unlike APE23F80 there is no activity20.
inline constexpr std::array<std::uint32_t, 20> activity_to_physical{
    1,6,24,32,64,0xA000,0x180,0x4000,0x80000,0x1800,0x60000,
    0x600,0x10000,0x300000,0x400000,0x1800000,0x2000000,
    0xC000000,0x30000000,0xC0000000};
// Windows staticE9250, x86C32C8. Index is a physical bit, value a PARMA bit.
inline constexpr std::array<std::uint32_t, 32> physical_to_parma{
    1,2,4,8,16,0x10000000,32,64,128,8,16,0x400,0x800,0x2000,
    0x1000,0x4000,0x20000000,0x100,0x200,0x40000,0x80000,
    0x100000,0x8000,0x10000,0x20000,0x200000,0x400000,0x800000,
    0x1000000,0x2000000,0x4000000,0x8000000};

[[nodiscard]] inline unsigned ordinal(std::uint32_t mask, std::uint32_t bit) noexcept {
    unsigned result = 0;
    for (auto lower = mask & (bit - 1U); lower; lower &= lower - 1U) ++result;
    return result;
}
} // namespace p2_upmix_pcm_detail

[[nodiscard]] inline std::uint32_t p2_upmix_parma_mask(std::uint32_t activity) noexcept {
    std::uint32_t result = 0;
    for (unsigned i = 0; i < 20; ++i)
        if (activity & (1U << i)) result |= p2_upmix_pcm_detail::activity_to_parma[i];
    return result;
}

// Windows3CFA0/sub_10038F90 expands any occupied activity, including a
// partially populated pair. Windows3D0A0/sub_10039070 is the inverse grouping.
[[nodiscard]] inline std::uint32_t p2_upmix_physical_mask(std::uint32_t activity) noexcept {
    std::uint32_t result = 0;
    for (unsigned i = 0; i < 20; ++i)
        if (activity & (1U << i)) result |= p2_upmix_pcm_detail::activity_to_physical[i];
    return result;
}

[[nodiscard]] inline std::uint32_t p2_upmix_activity_mask(std::uint32_t physical) noexcept {
    std::uint32_t result = 0;
    for (unsigned i = 0; i < 20; ++i)
        if (physical & p2_upmix_pcm_detail::activity_to_physical[i]) result |= 1U << i;
    return result;
}

// Destination planes are compact in ascending PARMA bits. Block offsets use
// the supplied block length, not frame.sample_count. Unsigned shift preserves
// native wrapping for PCM16; there is no clipping at this boundary.
[[nodiscard]] inline int p2_upmix_gather_pcm(const P2UpmixPcmFrame& frame,
    std::int32_t* const* planes, std::uint32_t activity,
    unsigned block, unsigned samples) noexcept {
    if (!frame.speaker_mask) return 0;
    const auto parma = p2_upmix_parma_mask(activity);
    const auto physical = p2_upmix_physical_mask(activity);
    for (unsigned bit = 0; bit < 32; ++bit) {
        if (!(physical & (1U << bit))) continue;
        const auto lane = p2_upmix_pcm_detail::physical_to_parma[bit];
        if (!(parma & lane) || frame.bit_depth > 24) return 0;
        const auto* source = frame.channels[bit];
        auto* target = planes[p2_upmix_pcm_detail::ordinal(parma, lane)];
        if (samples && (!source || !target)) return 0;
        const auto offset = static_cast<std::size_t>(block) * samples;
        const unsigned shift = frame.bit_depth == 16 ? 8U : 0U;
        for (unsigned i = 0; i < samples; ++i)
            target[i] = static_cast<std::int32_t>(static_cast<std::uint32_t>(source[offset + i]) << shift);
    }
    // Native2DE4D..2DE5C shifts a 32-bit mask by the incremented index.
    // After physical bit31 it wraps to index32 and fails the range check
    // at2DD2C, after copying the final channel. Scatter uses a 64-bit shift.
    return (physical & 0x80000000U) ? 0 : 1;
}

// Output backing planes are compact in ascending physical bits; the frame
// exposes sparse physical slots. On later blocks its pointers/mask persist.
[[nodiscard]] inline int p2_upmix_scatter_pcm(std::int32_t* const* planes,
    std::int32_t* const* backing, P2UpmixPcmFrame& frame,
    std::uint32_t activity, unsigned block, unsigned samples) noexcept {
    if (!frame.speaker_mask) return 0;
    const auto parma = p2_upmix_parma_mask(activity);
    const auto physical = p2_upmix_physical_mask(activity);
    if (!block) {
        frame.channels.fill(nullptr);
        frame.speaker_mask = physical;
    }
    unsigned compact = 0;
    for (unsigned bit = 0; bit < 32; ++bit) {
        if (!(physical & (1U << bit))) continue;
        const auto lane = p2_upmix_pcm_detail::physical_to_parma[bit];
        if (!(parma & lane) || frame.bit_depth > 24) return 0;
        const auto* source = planes[p2_upmix_pcm_detail::ordinal(parma, lane)];
        auto* target = backing[compact++];
        if (samples && (!source || !target)) return 0;
        const auto offset = static_cast<std::size_t>(block) * samples;
        const unsigned shift = frame.bit_depth == 16 ? 8U : 0U;
        for (unsigned i = 0; i < samples; ++i) target[offset + i] = source[i] >> shift;
        if (!block) frame.channels[bit] = target;
    }
    return 1;
}

} // namespace dtsx::io

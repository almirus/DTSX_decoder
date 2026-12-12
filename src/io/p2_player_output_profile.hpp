#pragma once
#include <array>
#include <cstdint>

namespace dtsx::io {

// DSP2 SetParam102 at27159..27195 always removes physical LFE2 from
// the working layout. Dual-LFE is an output split after LnD/limiting.
[[nodiscard]] inline std::uint32_t p2_player_processing_mask(std::uint32_t requested) noexcept {
    return requested&~0x10000U;
}

// 26ABB -> D15B0, signed multiply, one rounding before the Q31 shift.
[[nodiscard]] inline std::int32_t p2_player_split_lfe(std::int32_t sample) noexcept {
    return static_cast<std::int32_t>((static_cast<std::int64_t>(sample)*0x5A824080LL+0x40000000LL)>>31);
}

// 83EE0, creation profile5, called by output SetParam102 through31000.
// Count uses3D1A0's first20 E9660 bytes; bits above19 are not counted.
// This is the profile precheck, not the subsequent renderer configuration.
[[nodiscard]] inline bool p2_player_profile5_activity_supported(std::uint32_t activity) noexcept {
    constexpr std::array<unsigned,20> counts{1,2,2,1,1,2,2,1,1,2,2,2,1,2,1,2,1,2,2,2};
    const auto special=activity&0x100000U;
    if(special&&(activity&~0x1008U)!=special)return false;
    const auto mask=activity&~special;
    unsigned channels=special?2U:0U;
    for(unsigned bit=0;bit<20;++bit)
        if((mask&~0x1008U)&(1U<<bit))channels+=counts[bit];
    if(mask&&static_cast<std::uint8_t>(channels-1U)>10U)return false;
    return (mask&0x1008U)!=0x1000U;
}

} // namespace dtsx::io

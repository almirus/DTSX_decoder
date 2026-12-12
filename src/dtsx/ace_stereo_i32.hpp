#pragma once

#include "dtsx/ace_spectral_i32.hpp"

namespace dtsx {

// CD540's inlined StereoDecMidSideRevert at CD7D1..CD906. Gains are the
// Q29 norms from D0250, before scalar UnNormalize. Energy wraps at 32 bits.
inline bool ace_stereo_mid_side_revert_windows_i32(
    std::vector<std::int32_t>& mid, std::vector<std::int32_t>& side,
    const std::int32_t mid_norm_q29, const std::int32_t side_norm_q29) noexcept {
    if(mid.size()!=side.size()||mid.size()>1024U||&mid==&side)return false;
    auto left=mid,right=side;
    std::uint32_t left_energy=0U,right_energy=0U;
    for(std::size_t i=0;i<mid.size();++i){
        const auto a=static_cast<std::int32_t>((static_cast<std::int64_t>(mid[i])*mid_norm_q29+0x10000000LL)>>29U);
        const auto b=static_cast<std::int32_t>((static_cast<std::int64_t>(side[i])*side_norm_q29+0x10000000LL)>>29U);
        left[i]=ace_spectral_wrap_add(a,b);right[i]=ace_spectral_wrap_sub(a,b);
        left_energy+=static_cast<std::uint32_t>((static_cast<std::int64_t>(left[i])*left[i]+0x10000000LL)>>29U);
        right_energy+=static_cast<std::uint32_t>((static_cast<std::int64_t>(right[i])*right[i]+0x10000000LL)>>29U);
    }
    const auto left_root=ace_sqrt_windows_i32(static_cast<std::int32_t>(left_energy),29U);
    const auto right_root=ace_sqrt_windows_i32(static_cast<std::int32_t>(right_energy),29U);
    const auto left_gain=ace_divide_windows_i32(5,1,32,static_cast<std::int32_t>(left_root+1U),3);
    const auto right_gain=ace_divide_windows_i32(5,1,32,static_cast<std::int32_t>(right_root+1U),3);
    for(std::size_t i=0;i<mid.size();++i){
        left[i]=static_cast<std::int32_t>((static_cast<std::int64_t>(left[i])*left_gain+0x4000000LL)>>27U);
        right[i]=static_cast<std::int32_t>((static_cast<std::int64_t>(right[i])*right_gain+0x4000000LL)>>27U);
    }
    mid=std::move(left);side=std::move(right);return true;
}

} // namespace dtsx

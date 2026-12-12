#pragma once

#include "io/p2_upmix_trig_tables.generated.hpp"
#include "io/p2_upmix_fft.hpp"
#include "dtsx/ace_spectral_i32.hpp"
#include <algorithm>
#include <utility>

namespace dtsx::io {

// Windows9FA20/x8687810. Five fixed CORDIC rotations, Q29 radians.
// Literal signed32 wrap/shift rules also define the zero-vector result.
[[nodiscard]] inline std::int32_t p2_upmix_atan2(std::int32_t y,std::int32_t x) noexcept {
    using namespace p2_upmix_fft_detail;
    std::int32_t angle=0;
    if(x<0){x=sub(0,x);const auto sign=y>>31;y=sub(0,y);angle=add(sign&0x36F0255E,1686629713);}
    auto vertical=y,horizontal=x;
    if(y<0){vertical=x;horizontal=sub(0,y);angle=sub(angle,843314857);}
    if(vertical>horizontal){const auto old=horizontal;horizontal=add(horizontal,vertical);vertical=sub(vertical,old);angle=add(angle,421657428);}
    if(horizontal<0x10000){
        vertical=static_cast<std::int32_t>(static_cast<std::uint32_t>(vertical)<<12);
        horizontal=static_cast<std::int32_t>(static_cast<std::uint32_t>(horizontal)<<12);
    }
    constexpr std::int32_t rotations[]{248918915,131521918,66762580};
    for(unsigned i=0;i<3;++i){
        const auto v=vertical>>(i+1),h=horizontal>>(i+1);
        if(vertical>=0){vertical=sub(vertical,h);horizontal=add(horizontal,v);angle=add(angle,rotations[i]);}
        else{vertical=add(vertical,h);horizontal=sub(horizontal,v);angle=sub(angle,rotations[i]);}
    }
    if(vertical>=0){vertical=sub(vertical,horizontal>>4);angle=add(angle,33510843);}
    else{vertical=add(vertical,horizontal>>4);angle=sub(angle,33510843);}
    return vertical>=0?add(angle,16771758):sub(angle,16771758);
}

// Windows9F8E0 / x8687710. Q30 input in[-1,1], Q29 radians output.
// Negative interpolation rounds downward before sign subtraction, as native.
[[nodiscard]] inline std::int32_t p2_upmix_asin(std::int32_t input) noexcept {
    using namespace p2_upmix_trig_tables;
    const auto magnitude = input < 0 ? 0U - static_cast<std::uint32_t>(input) : static_cast<std::uint32_t>(input);
    const auto index = (magnitude >> 22) & 0x1FFU;
    if (index >= 256) return input < 0 ? -arcsine[index] : arcsine[index];
    const bool fine = index >= 254;
    const unsigned q = fine ? 18 : 22;
    const auto lane = fine ? (magnitude >> 18) & 31U : index;
    const auto first = fine ? arcsine_fine[lane] : arcsine[lane];
    const auto next = fine ? arcsine_fine[lane + 1] : arcsine[lane + 1];
    const auto fraction = magnitude & ((1U << q) - 1U);
    const auto delta = input < 0 ? first - next : next - first;
    const auto interpolation = static_cast<std::int32_t>((static_cast<std::int64_t>(fraction) * delta) >> q);
    return input < 0 ? interpolation - first : first + interpolation;
}

// Windows9F890/x86876C0. Caller supplies Q30 cosine in[-1,1].
[[nodiscard]] inline std::int32_t p2_upmix_acos(std::int32_t value) noexcept {
    if (value <= 939524096) return 843314857 - p2_upmix_asin(value);
    const auto square = static_cast<std::int32_t>((static_cast<std::int64_t>(value) * value) >> 30);
    const auto root = dtsx::ace_sqrt_windows_i32(0x40000000 - square,30);
    return p2_upmix_asin(static_cast<std::int32_t>(root));
}

// Windows9FB40/9FCA0, x8687920/87A30: Q29 radians to Q31 sine/cosine.
// Angles outside[-pi,pi] follow native's endpoint reflection/clamp rule.
// INT_MIN is outside the native safe lookup domain.
[[nodiscard]] inline std::pair<std::int32_t,std::int32_t> p2_upmix_sincos(std::int32_t angle) noexcept {
    using namespace p2_upmix_trig_tables;
    const bool negative = angle < 0;
    auto magnitude = negative ? -angle : angle;
    const bool reflected = magnitude > 843314857;
    if (reflected) magnitude = (std::max)(0,1686629713 - magnitude);
    const auto index = static_cast<unsigned>(magnitude) >> 22;
    const auto fraction = static_cast<unsigned>(magnitude) & 0x3FFFFFU;
    const auto interpolate = [=](const auto& table, bool negate) {
        const auto first = negate ? -table[index] : table[index];
        const auto next = negate ? -table[index + 1] : table[index + 1];
        return first + static_cast<std::int32_t>((static_cast<std::int64_t>(fraction) * (next - first)) >> 22);
    };
    return {interpolate(sine,negative),interpolate(cosine,reflected)};
}

[[nodiscard]] inline std::int32_t p2_upmix_sin(std::int32_t angle) noexcept {
    return p2_upmix_sincos(angle).first;
}

namespace p2_upmix_trig_detail {
[[nodiscard]] inline std::int32_t high(std::int32_t a,std::int32_t b) noexcept {
    return static_cast<std::int32_t>((static_cast<std::int64_t>(a) * b) >> 32);
}

// WindowsD1D10/D1E00, x86AFBC0/AFCC0. Negative phases complement table
// words, rather than negating them; all polynomial products take high32 bits.
[[nodiscard]] inline std::int32_t turn_polynomial(bool negative,std::uint32_t phase,bool sine) noexcept {
    using namespace p2_upmix_fft_detail;
    const auto index = (phase >> 24) & ~1U;
    auto a = p2_upmix_trig_tables::turn_pairs[index + (sine ? 1 : 0)];
    auto b = p2_upmix_trig_tables::turn_pairs[index + (sine ? 0 : 1)];
    if (negative) { a = ~a; b = ~b; }
    const auto delta = static_cast<std::int32_t>((phase - ((index + 1U) << 24)) << 3);
    const auto x = high(1686629713,delta);
    const auto square = high(x,x);
    const auto linear = high(b,x);
    const auto cubic = high(high(sine ? -715827882 : 715827883,square),linear);
    const auto quadratic = high(a,square) >> 1;
    return sine ? add(sub(add(a,cubic),quadratic),linear)
                : sub(sub(add(a,cubic),quadratic),linear);
}
} // namespace p2_upmix_trig_detail

// WindowsD1EB0 / x86AFD60, phase unit is a full turn in2^32, output Q31.
[[nodiscard]] inline std::int32_t p2_upmix_sin_turns(std::int32_t phase) noexcept {
    const auto bits = static_cast<std::uint32_t>(phase);
    auto fold = bits * 2U;
    if (fold & 0x80000000U) fold = ~fold;
    const bool negative = phase < 0;
    if (fold < 0x40000000U) return p2_upmix_trig_detail::turn_polynomial(negative,fold,true);
    return p2_upmix_trig_detail::turn_polynomial(negative,
        fold == 0x40000000U ? 0x3FFFFFFFU : 0x80000000U - fold,false);
}

// WindowsD1DB0/x86AFC60, literal cosine fold (not a shifted sine lookup).
[[nodiscard]] inline std::int32_t p2_upmix_cos_turns(std::int32_t phase) noexcept {
    const auto bits=static_cast<std::uint32_t>(phase);auto fold=bits*2U;
    const bool negative=((bits^fold)&0x80000000U)!=0;
    if(bits&0x40000000U)fold=~fold;
    if(fold<0x40000000U)return p2_upmix_trig_detail::turn_polynomial(negative,fold,false);
    return p2_upmix_trig_detail::turn_polynomial(negative,fold==0x40000000U?0x3FFFFFFFU:0x80000000U-fold,true);
}

} // namespace dtsx::io

#pragma once
#include "io/p2_hull_panner.hpp"
#include <algorithm>

namespace dtsx::io {
namespace p2_spread_detail {
inline std::int32_t negate(std::int32_t value) noexcept {
    return static_cast<std::int32_t>(0U-static_cast<std::uint32_t>(value));
}
inline std::int32_t radians(std::int32_t degrees) noexcept {
    return static_cast<std::int32_t>((static_cast<std::int64_t>(degrees)*0x23BE8D4LL+0x40000000LL)>>31);
}
inline std::int32_t phase(std::int32_t radians_q22) noexcept {
    return static_cast<std::int32_t>((static_cast<std::int64_t>(radians_q22)*0x28BE60DBLL+0x200000LL)>>22);
}
inline std::int32_t cosine(std::int32_t radians_q22) noexcept {
    const auto turn=phase(radians_q22);
    return p2_upmix_cos_turns(turn<0?negate(turn):turn);
}
inline std::int32_t sine(std::int32_t radians_q22) noexcept {
    if(!radians_q22)return 0; // 349A0's explicit zero branch
    const auto turn=phase(radians_q22);const auto value=p2_upmix_sin_turns(turn<0?negate(turn):turn);
    return turn<0?negate(value):value;
}
inline P2Vector3 cross(const P2Vector3& a,const P2Vector3& b,unsigned q=31) noexcept {
    const auto product=[q](std::int32_t x,std::int32_t y){return static_cast<std::uint32_t>(
        (static_cast<std::int64_t>(x)*y+(std::int64_t{1}<<(q-1)))>>q);};
    return {static_cast<std::int32_t>(product(a[1],b[2])-product(a[2],b[1])),
        static_cast<std::int32_t>(product(a[2],b[0])-product(a[0],b[2])),
        static_cast<std::int32_t>(product(a[0],b[1])-product(a[1],b[0]))};
}
// 62170, Q31 normalization: divide by the largest signed absolute component,
// round three squares to Q29 separately, then divide by the Q29 length.
inline P2Vector3 normalize(const P2Vector3& input,unsigned q=31) noexcept {
    std::int32_t maximum=0;
    for(const auto value:input)maximum=(std::max)(maximum,value<0?negate(value):value);
    if(maximum<=0)return input;
    P2Vector3 scaled{};std::uint32_t sum=0;
    for(unsigned i=0;i<3;++i){
        scaled[i]=dtsx::ace_divide_windows_i32(32-q,input[i],32-q,maximum,32-q);
        const unsigned shift=q*2-29;
        sum+=static_cast<std::uint32_t>((static_cast<std::int64_t>(scaled[i])*scaled[i]+(std::int64_t{1}<<(shift-1)))>>shift);
    }
    const auto length=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(static_cast<std::int32_t>(sum),29));
    for(auto& value:scaled)value=dtsx::ace_divide_windows_i32(32-q,value,32-q,length,3);
    return scaled;
}
inline P2Matrix3 multiply(const P2Matrix3& a,const P2Matrix3& b) noexcept {
    P2Matrix3 result{};
    for(unsigned column=0;column<3;++column)for(unsigned row=0;row<3;++row){
        std::uint64_t sum=0x40000000;
        for(unsigned k=0;k<3;++k)sum+=static_cast<std::uint64_t>(static_cast<std::int64_t>(a[k*3+row])*b[column*3+k]);
        result[column*3+row]=static_cast<std::int32_t>(static_cast<std::int64_t>(sum)>>31);
    }
    return result;
}
// B1F50/B1FB0/B2010, Q31 column-major matrices, literal INT_MAX unity.
inline P2Matrix3 rotation(unsigned axis,std::int32_t angle) noexcept {
    const auto rad=radians(angle);const auto c=cosine(rad),s=sine(rad);
    if(axis==0)return {0x7fffffff,0,0,0,c,s,0,negate(s),c};
    if(axis==1)return {c,0,s,0,0x7fffffff,0,negate(s),0,c};
    return {c,s,0,negate(s),c,0,0,0,0x7fffffff};
}
}

// A2D00. Build the four Q30 corners used by the native spread-region
// integrator. Width/height are Q22 degrees in [0,360], elevation in [-90,90].
// Output is retained on invalid controls; azimuth/roll use native signed wrap.
// This geometry alone does not admit spread rendering or its initializer.
[[nodiscard]] inline int p2_make_spread_rectangle(std::uint32_t width,std::uint32_t height,
    std::int32_t azimuth,std::int32_t elevation,std::int32_t roll,
    std::array<P2Vector3,4>& output) noexcept {
    using namespace p2_spread_detail;
    if(width>0x5a000000U||height>0x5a000000U
        ||static_cast<std::uint32_t>(elevation)+0x16800000U>0x2d000000U)return -10006;
    const auto w=radians(static_cast<std::int32_t>(width))>>1;
    const auto h=radians(static_cast<std::int32_t>(height))>>1;
    const P2Vector3 horizontal{negate(cosine(w)),0,negate(sine(w))};
    const P2Vector3 vertical{0,negate(cosine(h)),negate(sine(h))};
    const auto corner=normalize(cross(vertical,horizontal));
    std::array<P2Vector3,4> next{corner,P2Vector3{corner[0],negate(corner[1]),corner[2]},
        P2Vector3{negate(corner[0]),negate(corner[1]),corner[2]},P2Vector3{negate(corner[0]),corner[1],corner[2]}};
    const auto matrix=multiply(multiply(rotation(1,azimuth),rotation(0,elevation)),rotation(2,roll));
    for(auto& point:next){
        P2Vector3 rotated{};
        // B1E80 is called with shift32, converting Q31 corners to Q30.
        for(unsigned row=0;row<3;++row){std::uint64_t sum=0x80000000ULL;
            for(unsigned column=0;column<3;++column)sum+=static_cast<std::uint64_t>(static_cast<std::int64_t>(matrix[column*3+row])*point[column]);
            rotated[row]=static_cast<std::int32_t>(static_cast<std::int64_t>(sum)>>32);}
        point=rotated;
    }
    output=next;return 0;
}
}

#pragma once
#include "io/p2_spread_polygon.hpp"

namespace dtsx::io {
struct P2SourcePosition final {
    std::uint32_t type=1;
    P2Vector3 coordinates{};
};

namespace p2_coordinate_detail {
inline std::int32_t degrees(std::int32_t radians) noexcept {
    return static_cast<std::int32_t>((static_cast<std::int64_t>(radians)*0x72977000LL+0x1000000LL)>>25);
}
// D3830, full fourteen-step CORDIC. This is distinct from the reduced
// upmixer atan2 at9FA20. Literal rotation words from RVA1390A4.
inline std::int32_t atan2(std::int32_t y,std::int32_t x) noexcept {
    using namespace p2_hull_detail;
    using p2_spread_detail::negate;
    std::int32_t angle=0;
    if(x<0){x=negate(x);const auto sign=y>>31;y=negate(y);angle=add(sign&0x36f0255e,0x6487ed51);}
    auto vertical=y,horizontal=x;
    if(y<0){vertical=x;horizontal=negate(y);angle=add(angle,-0x3243f6a9);}
    if(vertical>horizontal){const auto old=horizontal;horizontal=add(horizontal,vertical);vertical=add(vertical,negate(old));angle=add(angle,0x1921fb54);}
    if(horizontal<0x10000){
        vertical=static_cast<std::int32_t>(static_cast<std::uint32_t>(vertical)<<12);
        horizontal=static_cast<std::int32_t>(static_cast<std::uint32_t>(horizontal)<<12);
    }
    constexpr std::int32_t angles[]{248918912,131521920,66762580,33510844,16771758,8387926,
        4194219,2097141,1048575,524288,262144,131072,65536,32768};
    for(unsigned i=0;i<14;++i){
        const auto v=vertical>>(i+1),h=horizontal>>(i+1);
        if(vertical<0){vertical=add(vertical,h);horizontal=add(horizontal,negate(v));angle=add(angle,negate(angles[i]));}
        else{vertical=add(vertical,negate(h));horizontal=add(horizontal,v);angle=add(angle,angles[i]);}
    }
    return angle;
}
// 61D10 at Q30. The horizontal max excludes Y, and its near-axis branch
// deliberately uses the native536 threshold and asymmetric pi/2 constant.
inline std::int32_t elevation(const P2Vector3& v) noexcept {
    using p2_spread_detail::negate;
    const auto maximum=(std::max)(v[0]<0?negate(v[0]):v[0],v[2]<0?negate(v[2]):v[2]);
    if(maximum>0){
        const auto x=dtsx::ace_divide_windows_i32(2,v[0],2,maximum,2);
        const auto z=dtsx::ace_divide_windows_i32(2,v[2],2,maximum,2);
        const auto square=[](std::int32_t value){return static_cast<std::uint32_t>((static_cast<std::int64_t>(value)*value+0x40000000LL)>>31);};
        const auto sum=static_cast<std::int32_t>(square(x)+square(z));
        const auto root=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(sum,29));
        const auto horizontal=static_cast<std::int32_t>((static_cast<std::int64_t>(maximum)*root+0x20000000LL)>>30);
        if(horizontal>536)return atan2(v[1]>>1,horizontal);
    }
    return p2_hull_detail::add((v[1]>>31)&static_cast<std::int32_t>(0x9b7812b0U),0x3243f6a8);
}
inline bool valid_type(std::uint32_t type) noexcept {
    const auto base=type&3U;
    return (base==1||base==2)&&((type&9U)==1||(type&2U)!=0);
}
inline bool valid_position(const P2SourcePosition& source) noexcept {
    if(!valid_type(source.type))return false;
    if(!(source.type&2U))return true;
    const auto el=(source.type&8U)?source.coordinates[1]:degrees(source.coordinates[1]);
    return static_cast<std::uint32_t>(el)+0x16800000U<=0x2d000000U&&source.coordinates[2]>=0;
}
// 34AA0 with offset0, extent360 Q22 degrees, shift22. The native
// reciprocal/quantization is observable at exact multiples of360 degrees.
inline std::int32_t wrapped_azimuth(std::int32_t value) noexcept {
    const auto ratio=dtsx::ace_divide_windows_i32(22,value,22,0x5a000000,22);
    const auto whole=static_cast<std::int32_t>(static_cast<std::uint32_t>(ratio>>22)<<22);
    const auto product=static_cast<std::int32_t>((static_cast<std::int64_t>(whole)*0x5a000000LL+0x200000LL)>>22);
    return p2_hull_detail::add(value,p2_spread_detail::negate(product));
}
}

// 3AB10. Cartesian/polar conversion with literal type-bit/unit semantics.
// Preserve the destination type and all destination data on invalid input.
[[nodiscard]] inline int p2_convert_source_position(const P2SourcePosition& source,
    P2SourcePosition& destination) noexcept {
    using namespace p2_coordinate_detail;
    using p2_spread_detail::negate;
    if(!valid_position(source)||!valid_type(destination.type))return -10006;
    const auto input=source.coordinates;
    P2Vector3 result=input;
    if(source.type&1U){
        if(!(destination.type&1U)){
            result={atan2(input[0]>>1,negate(input[2]>>1)),elevation(input),
                static_cast<std::int32_t>(static_cast<std::uint32_t>(p2_spread_detail::magnitude(input))*2U)};
            if(destination.type&8U){result[0]=degrees(result[0]>>7);result[1]=degrees(result[1]>>7);}
        }
    }else if(destination.type&1U){
        const auto az=(source.type&8U)?p2_hull_detail::turns(input[0]):input[0];
        const auto el=(source.type&8U)?p2_hull_detail::turns(input[1]):input[1];
        result=p2_point_on_sphere(az,el,input[2]);
    }else if((source.type&8U)!=(destination.type&8U)){
        const auto convert=(source.type&8U)?p2_spread_detail::radians:degrees;
        result[0]=convert(input[0]);result[1]=convert(input[1]);
    }
    destination.coordinates=result;return 0;
}

// 3ADB0. Compare same-type positions using Cartesian epsilon<<6 or polar
// angular epsilon>>2 / radius epsilon<<6. Native signed absolute wraps.
[[nodiscard]] inline int p2_source_positions_equal(const P2SourcePosition& first,
    const P2SourcePosition& second,unsigned epsilon,unsigned& equal) noexcept {
    using namespace p2_coordinate_detail;
    if(epsilon>0x4189||!valid_position(first)||!valid_position(second)||first.type!=second.type)return -10006;
    auto a=first.coordinates,b=second.coordinates;
    if(!(first.type&1U)){a[0]=wrapped_azimuth(a[0]);b[0]=wrapped_azimuth(b[0]);}
    bool result=true;
    for(unsigned i=0;i<3;++i){
        if(!epsilon){result=result&&a[i]==b[i];continue;}
        const auto limit=static_cast<std::int32_t>((first.type&1U)||i==2?epsilon<<6:epsilon>>2);
        const auto delta=p2_hull_detail::add(a[i],p2_spread_detail::negate(b[i]));
        const auto magnitude=delta<0?p2_spread_detail::negate(delta):delta;
        result=result&&magnitude<=limit;
    }
    equal=result?1U:0U;return 0;
}
}

#pragma once
#include "io/p2_spread_polygon.hpp"

namespace dtsx::io {

// A1DE0. Endpoint construction, Q22 degree controls and Q30 output.
[[nodiscard]] inline int p2_make_spread_arc(std::uint32_t width,std::int32_t azimuth,
    std::int32_t elevation,std::int32_t roll,std::array<P2Vector3,2>& output) noexcept {
    using namespace p2_spread_detail;
    if(width>0x5a000000U||static_cast<std::uint32_t>(elevation)+0x16800000U>0x2d000000U)return -10006;
    const auto angle=radians(static_cast<std::int32_t>(width))>>1;
    const auto s=sine(angle),c=cosine(angle);
    const auto matrix=multiply(multiply(rotation(1,azimuth),rotation(0,elevation)),rotation(2,roll));
    std::array<P2Vector3,2> next{P2Vector3{negate(s),0,negate(c)},P2Vector3{s,0,negate(c)}};
    for(auto& point:next){
        P2Vector3 rotated{};
        for(unsigned row=0;row<3;++row){
            std::uint64_t sum=0x80000000ULL;
            for(unsigned column=0;column<3;++column)sum+=static_cast<std::uint64_t>(static_cast<std::int64_t>(matrix[column*3+row])*point[column]);
            rotated[row]=static_cast<std::int32_t>(static_cast<std::int64_t>(sum)>>32);
        }
        point=rotated;
    }
    output=next;return 0;
}

// A1F70. Integrate an open arc over native hull triangles.
[[nodiscard]] inline int p2_spread_arc_weights(std::vector<std::int32_t>& output,
    const P2HullPointPanner& hull,const std::vector<std::array<P2Vector3,3>>& triangles,
    const P2SpreadPolygon& arc) {
    using namespace p2_spread_detail;
    if(hull.channel_count>64)return -10006;
    output.assign(hull.channel_count,0);
    for(const auto& triangle:triangles){
        P2SpreadPolygon clip{},clipped{};
        clip.count=3;std::copy(triangle.begin(),triangle.end(),clip.vertices.begin());
        auto status=p2_clip_spread_arc(clipped,clip,arc,hull.tolerance);
        if(status<0)return status;
        if(!clipped.count)continue;
        const auto first=normalize(clipped.vertices[0],30),second=normalize(clipped.vertices[1],30);
        const auto cosine=dot(first,second,31);
        const auto ratio=dtsx::ace_divide_windows_i32(3,p2_hull_detail::add(0x20000000,negate(cosine)),
            3,p2_hull_detail::add(cosine,0x20000000),3);
        const auto scale=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32((std::max)(0,ratio),29));
        P2Vector3 vector{};
        for(unsigned j=0;j<3;++j)vector[j]=static_cast<std::int32_t>((static_cast<std::int64_t>(p2_hull_detail::add(first[j],second[j]))*scale+0x10000000LL)>>29);
        std::vector<std::int32_t> gains;std::int32_t coverage=0;
        status=hull.weights(vector,gains,coverage);
        if(status<0)return status;
        if(coverage<=0)return -10012;
        for(unsigned i=0;i<hull.channel_count;++i)output[i]=p2_hull_detail::add(output[i],coverage>0x400000
            ?dtsx::ace_divide_windows_i32(8,gains[i],8,coverage,10):gains[i]);
    }
    return 0;
}

// A2210. Wide arcs use two 179-degree halves, subtracting the complement.
[[nodiscard]] inline int p2_spread_arc_pan(std::vector<std::int32_t>& output,
    const P2HullPointPanner& hull,const std::vector<std::array<P2Vector3,3>>& triangles,
    std::int32_t width,std::int32_t azimuth,std::int32_t elevation,std::int32_t roll) {
    const auto integrate=[&](std::vector<std::int32_t>& gains,std::int32_t extent,std::int32_t az,std::int32_t el){
        std::array<P2Vector3,2> endpoints{};
        const auto status=p2_make_spread_arc(static_cast<std::uint32_t>(extent),az,el,roll,endpoints);
        if(status<0)return status;
        P2SpreadPolygon arc{};arc.count=2;std::copy(endpoints.begin(),endpoints.end(),arc.vertices.begin());
        return p2_spread_arc_weights(gains,hull,triangles,arc);
    };
    if(width<0x2d000000)return integrate(output,width,azimuth,elevation);
    if(hull.channel_count>64)return -10006;
    output.assign(hull.channel_count,0);
    const auto half=p2_hull_detail::degrees(179000);
    std::vector<std::int32_t> gains;
    auto status=integrate(gains,half,azimuth,elevation);
    if(status<0)return status;
    for(unsigned i=0;i<hull.channel_count;++i)output[i]=p2_hull_detail::add(output[i],gains[i]);
    const auto opposite=p2_hull_detail::add(azimuth,0x2d000000);
    const auto negative_elevation=p2_spread_detail::negate(elevation);
    status=integrate(gains,half,opposite,negative_elevation);
    if(status<0)return status;
    for(unsigned i=0;i<hull.channel_count;++i)output[i]=p2_hull_detail::add(output[i],gains[i]);
    if(width>=0x5a000000)return 0;
    status=integrate(gains,0x5a000000-width,opposite,negative_elevation);
    if(status<0)return status;
    for(unsigned i=0;i<hull.channel_count;++i)output[i]=p2_hull_detail::add(output[i],p2_spread_detail::negate(gains[i]));
    return 0;
}
}

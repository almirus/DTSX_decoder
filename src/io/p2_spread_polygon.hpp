#pragma once
#include "io/p2_spread_geometry.hpp"
#include <cstddef>

namespace dtsx::io {

// Native polygon storage: 64 Cartesian Q30 vertices, followed by a count.
struct P2SpreadPolygon final {
    std::array<P2Vector3,64> vertices{};
    std::uint32_t count=0;
};
static_assert(offsetof(P2SpreadPolygon,count)==0x300);

namespace p2_spread_detail {
// 61CA0: round each product before the wrapping three-component sum.
inline std::int32_t dot(const P2Vector3& a,const P2Vector3& b,unsigned q) noexcept {
    std::uint32_t sum=0;
    for(unsigned i=0;i<3;++i)sum+=static_cast<std::uint32_t>(
        (static_cast<std::int64_t>(a[i])*b[i]+(std::int64_t{1}<<(q-1)))>>q);
    return static_cast<std::int32_t>(sum);
}
// 34910 at q=30: sin(pi*x)/(pi*x), retaining both native conversions.
inline std::int32_t sinc(std::int32_t input) noexcept {
    if(!input)return 0x40000000;
    const auto angle=static_cast<std::int32_t>((static_cast<std::int64_t>(input)*0x6487ED51LL+0x20000000LL)>>30);
    const auto turn=static_cast<std::int32_t>((static_cast<std::int64_t>(angle)*0x28BE60DBLL+0x10000000LL)>>29);
    auto value=p2_upmix_sin_turns(turn<0?negate(turn):turn);
    if(angle<0)value=negate(value);
    return dtsx::ace_divide_windows_i32(2,value,1,angle,3);
}
// 61FB0 at Q30. Scale by max-absolute, round squares to Q29, then
// multiply the Q29 length by the original maximum with a Q30 shift.
inline std::int32_t magnitude(const P2Vector3& input) noexcept {
    std::int32_t maximum=0;
    for(auto value:input)maximum=(std::max)(maximum,value<0?negate(value):value);
    if(maximum<=0)return 0;
    std::uint32_t sum=0;
    for(auto value:input){
        const auto scaled=dtsx::ace_divide_windows_i32(2,value,2,maximum,2);
        sum+=static_cast<std::uint32_t>((static_cast<std::int64_t>(scaled)*scaled+0x40000000LL)>>31);
    }
    const auto length=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(static_cast<std::int32_t>(sum),29));
    return static_cast<std::int32_t>((static_cast<std::int64_t>(length)*maximum+0x20000000LL)>>30);
}
}

// A1060. Native spherical polygon integral. The Q30 edge crosses are divided
// by the native sinc values with explicit binary points, accumulated with
// signed32 wrap, then converted by the final native vector divide.
[[nodiscard]] inline int p2_spread_polygon_vector(P2Vector3& output,
    const P2SpreadPolygon& polygon) noexcept {
    using namespace p2_spread_detail;
    if(polygon.count<3)return -10006;
    if(polygon.count>64)return -10002;
    std::array<P2Vector3,64> vertices{};
    for(unsigned i=0;i<polygon.count;++i)vertices[i]=normalize(polygon.vertices[i],30);
    P2Vector3 sum{};
    for(unsigned i=0;i<polygon.count;++i){
        const auto& a=vertices[i];const auto& b=vertices[(i+1)%polygon.count];
        const auto cosine=(std::clamp)(dot(a,b,31),-0x20000000,0x20000000);
        const auto angle=p2_upmix_acos(cosine*2);
        const auto ratio=dtsx::ace_divide_windows_i32(2,angle,3,0x6487ED51,3);
        const auto divisor=sinc(ratio);
        const auto normal=cross(a,b,30);
        for(unsigned j=0;j<3;++j)sum[j]=p2_hull_detail::add(sum[j],
            dtsx::ace_divide_windows_i32(3,normal[j],2,divisor,2));
    }
    for(unsigned j=0;j<3;++j)output[j]=dtsx::ace_divide_windows_i32(2,sum[j],3,0x40000000,3);
    return 0;
}

// A18F0. Intersect subject with the inward hemispheres of clip's edges.
// Intersections are crosses of edge normals, normalized only after all cuts.
// Like native, errors retain output; success overwrites only live vertices.
[[nodiscard]] inline int p2_clip_spread_impl(P2SpreadPolygon& output,
    const P2SpreadPolygon& clip,const P2SpreadPolygon& subject,std::uint32_t epsilon,bool arc) noexcept {
    using namespace p2_spread_detail;
    if(clip.count<3||(arc?subject.count!=2:subject.count<3)||epsilon>0x4189)return -10006;
    // Both working copies append their first vertex. The final slot is reserved
    // for that closure, including after each intermediate clipping pass.
    if(clip.count>=64||subject.count>=64)return -10002;
    auto current=subject;
    const auto threshold=-static_cast<std::int32_t>(epsilon<<5);
    for(unsigned edge=0;edge<clip.count;++edge){
        const auto normal=cross(clip.vertices[edge],clip.vertices[(edge+1)%clip.count],30);
        if(current.count>=64)return -10002;
        P2SpreadPolygon next{};
        const auto append=[&](const P2Vector3& point){
            if(next.count>=64)return false;
            next.vertices[next.count++]=point;return true;
        };
        for(unsigned i=0;i<current.count;++i){
            const auto& a=current.vertices[i];
            const auto& b=current.vertices[(i+1)%current.count];
            const auto edge_normal=cross(a,b,30);
            const bool inside_a=dot(normal,a,31)>=threshold;
            const bool inside_b=dot(normal,b,31)>=threshold;
            if(inside_a&&!inside_b){
                const auto intersection=cross(edge_normal,normal,30);
                if(!append(a)||((!arc||i+1<current.count)&&!append(intersection)))return -10002;
            }else if(!inside_a&&inside_b){
                if((!arc||i+1<current.count)&&!append(cross(normal,edge_normal,30)))return -10002;
            }else if(inside_a&&inside_b){
                if(!append(a))return -10002;
            }
        }
        current=next;
    }
    for(unsigned i=0;i<current.count;++i)output.vertices[i]=normalize(current.vertices[i],30);
    output.count=current.count;
    return 0;
}

[[nodiscard]] inline int p2_clip_spread_polygon(P2SpreadPolygon& output,
    const P2SpreadPolygon& clip,const P2SpreadPolygon& subject,std::uint32_t epsilon) noexcept {
    return p2_clip_spread_impl(output,clip,subject,epsilon,false);
}

// A13F0. Open two-endpoint arc; never intersect the synthetic closing edge.
[[nodiscard]] inline int p2_clip_spread_arc(P2SpreadPolygon& output,
    const P2SpreadPolygon& clip,const P2SpreadPolygon& subject,std::uint32_t epsilon) noexcept {
    return p2_clip_spread_impl(output,clip,subject,epsilon,true);
}

// A27C0. Triangles retain the native vertex order, separately from the
// inverse matrices/channel indices used by A2530. No final normalization.
// The full spread initializer/dispatcher must be verified before admission.
[[nodiscard]] inline int p2_spread_region_weights(std::vector<std::int32_t>& output,
    const P2HullPointPanner& hull,const std::vector<std::array<P2Vector3,3>>& triangles,
    const P2SpreadPolygon& region) {
    using namespace p2_spread_detail;
    if(hull.channel_count>64)return -10006;
    output.assign(hull.channel_count,0);
    for(const auto& triangle:triangles){
        P2SpreadPolygon clip{},clipped{};
        clip.count=3;std::copy(triangle.begin(),triangle.end(),clip.vertices.begin());
        auto status=p2_clip_spread_polygon(clipped,clip,region,hull.tolerance);
        if(status<0)return status;
        if(!clipped.count)continue;
        P2Vector3 vector{};
        status=p2_spread_polygon_vector(vector,clipped);
        if(status<0)return status;
        const auto limit=static_cast<std::int32_t>((hull.tolerance+0x1000000U)<<5);
        if(magnitude(vector)>limit)return 0;
        std::vector<std::int32_t> gains;
        std::int32_t coverage=0;
        status=hull.weights(vector,gains,coverage);
        if(status<0)return status;
        if(coverage<=0)return -10012;
        for(unsigned i=0;i<hull.channel_count;++i)output[i]=p2_hull_detail::add(output[i],coverage>0x400000
            ?dtsx::ace_divide_windows_i32(8,gains[i],8,coverage,10):gains[i]);
    }
    return 0;
}
}

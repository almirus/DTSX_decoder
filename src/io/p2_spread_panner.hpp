#pragma once
#include "io/p2_spread_arc.hpp"
#include "io/p2_spread_tables.generated.hpp"

namespace dtsx::io {

// A0BA0. Q22 degrees in/out of the native millidegree quantizers. Raw hull
// gains remain Q24; channel normalization belongs to the custom renderer.
[[nodiscard]] inline int p2_spread_pan(std::vector<std::int32_t>& output,unsigned& found,
    const P2HullPointPanner& hull,const std::vector<std::array<P2Vector3,3>>& triangles,
    const std::vector<std::int32_t>& uniform,std::int32_t azimuth,std::int32_t elevation,
    std::uint32_t width,std::uint32_t height,std::int32_t roll) {
    using namespace p2_hull_detail;
    if(static_cast<std::uint32_t>(elevation)+0x16800000U>0x2d000000U||width>0x5a000000U||height>0x5a000000U)return -10006;
    const auto snap=[](std::int32_t spread){
        return spread>=179000&&spread<=180000?179000:spread>180000&&spread<=181000?181000:spread;
    };
    azimuth=degrees(millidegrees(azimuth));elevation=degrees(millidegrees(elevation));
    auto w=snap(millidegrees(static_cast<std::int32_t>(width)));
    auto h=snap(millidegrees(static_cast<std::int32_t>(height)));
    roll=degrees(millidegrees(roll));
    if(w>180000&&h>0&&h<180000)w=179000;
    else if(w>0&&w<180000&&h>180000)h=179000;
    const auto wd=static_cast<std::uint32_t>(degrees(w));
    const auto hd=static_cast<std::uint32_t>(degrees(h));
    int status=0;
    if(w==0&&h==0){
        if(static_cast<std::uint32_t>(elevation)+0x16800000U>0x2d000000U)return -10006;
        const auto direction=p2_point_on_sphere(turns(azimuth),turns(elevation),0x40000000);
        std::int32_t coverage=0;
        status=hull.weights(direction,output,coverage);
        if(status<0)return status;
        if(coverage<=0)return -10012;
    }else if(w==0&&h>0){
        status=p2_spread_arc_pan(output,hull,triangles,static_cast<std::int32_t>(hd),azimuth,elevation,add(roll,0x16800000));
    }else if(w>0&&h==0){
        status=p2_spread_arc_pan(output,hull,triangles,static_cast<std::int32_t>(wd),azimuth,elevation,roll);
    }else if(w<180000&&h<180000){
        std::array<P2Vector3,4> corners{};
        status=p2_make_spread_rectangle(wd,hd,azimuth,elevation,roll,corners);
        if(status<0)return status;
        P2SpreadPolygon region{};region.count=4;std::copy(corners.begin(),corners.end(),region.vertices.begin());
        status=p2_spread_region_weights(output,hull,triangles,region);
    }else if((w>180000&&h<180000)||(w<180000&&h>180000)){
        // Literal successful no-write branch after the mixed-spread snaps.
    }else if(w>=360000||h>=360000){
        if(uniform.size()!=hull.channel_count)return -10006;
        output=uniform;
    }else{
        std::array<P2Vector3,4> corners{};
        status=p2_make_spread_rectangle(0x5a000000U-wd,0x5a000000U-hd,add(azimuth,0x2d000000),elevation,roll,corners);
        if(status<0)return status;
        P2SpreadPolygon region{};region.count=4;std::copy(corners.begin(),corners.end(),region.vertices.begin());
        std::vector<std::int32_t> gains;
        status=p2_spread_region_weights(gains,hull,triangles,region);
        if(status<0)return status;
        if(uniform.size()!=hull.channel_count)return -10006;
        output.resize(hull.channel_count);
        for(unsigned i=0;i<hull.channel_count;++i)output[i]=add(uniform[i],p2_spread_detail::negate(gains[i]));
    }
    if(status<0)return status;
    found=1;return 0;
}

// Owned A07E0 geometry and uniform precomputation. The point-only kernel
// remains separately usable for direct A2530 parity fixtures.
struct P2SpreadHull final {
    P2HullPointPanner point;
    std::vector<std::array<P2Vector3,3>> triangles;
    std::vector<std::int32_t> uniform;

    [[nodiscard]] int initialize(const std::vector<P2Vector3>& vertices,unsigned epsilon=16,
        std::uint32_t layout_mask=0) {
        P2SpreadHull next;
        auto status=next.point.initialize(vertices,epsilon,layout_mask);
        if(status<0)return status;
        bool literal=false;
        const auto load=[&](const auto& source,const auto& weights){
            next.triangles.assign(source.begin(),source.end());
            next.uniform.assign(weights.begin(),weights.end());literal=true;
        };
        using namespace p2_spread_tables;
        switch(layout_mask&0xfffeffdfU){
        case 6:load(triangles_6,uniform_6);break;
        case 0xa006:load(triangles_40966,uniform_40966);break;
        case 7:load(triangles_7,uniform_7);break;
        case 0xa007:load(triangles_40967,uniform_40967);break;
        case 0x1f:case 0xa01f:case 0x180a01f:load(triangles_31,uniform_31);break;
        case 0x787:case 0xa787:case 0x180a787:load(triangles_1927,uniform_1927);break;
        default:break;
        }
        if(literal){
            if(next.uniform.size()!=vertices.size())return -10006;
        }else{
            for(const auto& face:next.point.faces)next.triangles.push_back({
                vertices[face.channels[0]],vertices[face.channels[1]],vertices[face.channels[2]]});
            next.uniform.assign(vertices.size(),0);
            std::vector<std::int32_t> gains;unsigned found=0;
            for(const int azimuth:{0,0x2d000000}){
                status=p2_spread_pan(gains,found,next.point,next.triangles,next.uniform,
                    azimuth,0,0x2d000000,0x2d000000,0);
                if(status<0)return status;
                if(!found)return -10012;
                for(unsigned i=0;i<vertices.size();++i)next.uniform[i]=p2_hull_detail::add(next.uniform[i],gains[i]);
            }
        }
        *this=std::move(next);return 0;
    }

    [[nodiscard]] int pan(std::int32_t azimuth,std::int32_t elevation,std::uint32_t width,
        std::uint32_t height,std::int32_t roll,std::vector<std::int32_t>& gains,unsigned& found) const {
        return p2_spread_pan(gains,found,point,triangles,uniform,azimuth,elevation,width,height,roll);
    }
};
}

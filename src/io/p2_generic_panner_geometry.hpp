#pragma once
#include "io/p2_panner_auxiliary.hpp"

namespace dtsx::io {
namespace p2_generic_detail {
using Angle=std::pair<std::int32_t,unsigned>;
// 9FD50: equal keys are permuted by the native three-way partition. Their
// order determines which channel receives an auxiliary gap endpoint.
inline void sort_angles(Angle* a,std::ptrdiff_t n) {
    if(n<7){
        for(std::ptrdiff_t i=1;i<n;++i)for(auto j=i;j>0&&a[j-1].first>a[j].first;--j)std::swap(a[j],a[j-1]);
        return;
    }
    const auto median=[&](std::ptrdiff_t x,std::ptrdiff_t y,std::ptrdiff_t z){
        return a[x].first<a[y].first?(a[y].first<a[z].first?y:a[x].first<a[z].first?z:x)
            :(a[y].first>a[z].first?y:a[x].first<a[z].first?x:z);
    };
    auto m=n/2;
    if(n>7){std::ptrdiff_t lo=0,hi=n-1;
        if(n>40){const auto d=n/8;lo=median(0,d,2*d);m=median(m-d,m,m+d);hi=median(hi-2*d,hi-d,hi);}
        m=median(lo,m,hi);
    }
    std::swap(a[0],a[m]);
    std::ptrdiff_t pa=1,pb=1,pc=n-1,pd=n-1;bool swapped=false;
    for(;;){
        while(pb<=pc&&a[pb].first<=a[0].first){if(a[pb].first==a[0].first){swapped=true;std::swap(a[pa++],a[pb]);}++pb;}
        while(pb<=pc&&a[pc].first>=a[0].first){if(a[pc].first==a[0].first){swapped=true;std::swap(a[pc],a[pd--]);}--pc;}
        if(pb>pc)break;
        std::swap(a[pb++],a[pc--]);swapped=true;
    }
    if(!swapped){
        for(std::ptrdiff_t i=1;i<n;++i)for(auto j=i;j>0&&a[j-1].first>a[j].first;--j)std::swap(a[j],a[j-1]);
        return;
    }
    auto width=(std::min)(pa,pb-pa);
    for(std::ptrdiff_t i=0;i<width;++i)std::swap(a[i],a[pb-width+i]);
    width=(std::min)(pd-pc,n-pd-1);
    for(std::ptrdiff_t i=0;i<width;++i)std::swap(a[pb+i],a[n-width+i]);
    if(pb-pa>1)sort_angles(a,pb-pa);
    if(pd-pc>1)sort_angles(a+n-(pd-pc),pd-pc);
}
inline int polar_channels(const P2ChannelLayout& layout,std::vector<P2SourcePosition>& positions,
    std::vector<unsigned>& bits) {
    if(!layout.valid())return -10012;
    for(unsigned i=0;i<layout.channel_count();++i){unsigned bit=0;
        const auto status=layout.bit_at(i,bit);if(status<0)return status;
        if((1U<<bit)&P2ChannelLayout::lfe_mask)continue;
        positions.push_back({10,p2_layout_tables::positions[bit]});bits.push_back(1U<<bit);
    }
    return 0;
}
inline int polar_channels(const P2ExplicitChannelLayout& layout,std::vector<P2SourcePosition>& positions,
    std::vector<unsigned>& bits) {
    const auto status=layout.require_valid();if(status<0)return status;
    for(const auto& channel:layout.channels){
        if(P2ExplicitChannelLayout::is_lfe(channel.label))continue;
        P2SourcePosition polar{10,{}};
        const auto converted=p2_convert_source_position(channel.position,polar);if(converted<0)return converted;
        positions.push_back(polar);bits.push_back(0);
    }
    return 0;
}
inline unsigned physical_type(const P2ChannelLayout& layout){return layout.type==0x10000U?layout.mask:0;}
inline unsigned physical_type(const P2ExplicitChannelLayout&){return 0;}
}

// 70960/70D60/70E40, 70A40, 70F10 and 71110. Geometry only; 6F8B0
// additionally constructs auxiliary gain rows before this hull can render.
struct P2GenericPannerGeometry final {
    unsigned ground_count=0,upper_needed=0,lower_needed=0,add_gap=0;
    unsigned first_index=0,second_index=0;
    P2SourcePosition first{10,{}},second{10,{}};
    std::vector<P2Vector3> directions;

    template<class Layout>
    [[nodiscard]] int prepare(const Layout& layout,unsigned limit=0x6400000U) {
        if(limit>0x167fffffU)return -10006;
        std::vector<P2SourcePosition> positions;std::vector<unsigned> bits;
        auto status=p2_generic_detail::polar_channels(layout,positions,bits);if(status<0)return status;
        P2GenericPannerGeometry next;next.upper_needed=next.lower_needed=1;
        const auto bound=static_cast<std::int32_t>(limit);
        for(const auto& p:positions){const auto el=p.coordinates[1];
            if(el>bound)next.upper_needed=0;
            if(el<-bound)next.lower_needed=0;
            if(el>=-bound&&el<=bound)++next.ground_count;
        }
        const auto mask=p2_generic_detail::physical_type(layout);
        if(next.ground_count>=2){
            std::vector<std::pair<std::int32_t,unsigned>> angles;
            for(unsigned i=0;i<positions.size();++i)
                angles.emplace_back(p2_coordinate_detail::wrapped_azimuth(positions[i].coordinates[0]),i);
            p2_generic_detail::sort_angles(angles.data(),static_cast<std::ptrdiff_t>(angles.size()));
            auto start=angles.back(),end=angles.front();
            auto gap=p2_hull_detail::add(end.first,0x5a000000-start.first);
            for(std::size_t i=1;i<angles.size();++i){const auto distance=angles[i].first-angles[i-1].first;
                if(distance>gap){gap=distance;start=angles[i-1];end=angles[i];}
            }
            if((gap>0x3c000000&&next.ground_count>3&&mask)
                ||(gap>0x2d000000&&(!mask||next.ground_count<=3))){
                const auto third=dtsx::ace_divide_windows_i32(10,gap,10,3,32);
                const auto origin=(std::min)(start.first,end.first);
                next.add_gap=1;next.first_index=start.second;next.second_index=end.second;
                next.first.coordinates={p2_hull_detail::add(origin,third),0,0x40000000};
                next.second.coordinates={p2_hull_detail::add(origin,p2_hull_detail::add(third,third)),0,0x40000000};
            }
        }
        unsigned adjusted=0;
        if(mask&&next.ground_count>3&&!(mask&0x1d8U)){
            if((mask&0x600U)==0x600U)adjusted=0x600U;
            else if((mask&0x60000U)==0x60000U)adjusted=0x60000U;
        }
        for(std::size_t i=0;i<positions.size();++i){
            if(bits[i]&adjusted)positions[i].coordinates[0]=bits[i]&(adjusted&(~adjusted+1U))?-0x1b800000:0x1b800000;
            auto unit=positions[i];unit.coordinates[2]=0x40000000;
            P2SourcePosition cart;status=p2_convert_source_position(unit,cart);if(status<0)return status;
            next.directions.push_back(cart.coordinates);
        }
        for(unsigned row=0;row<2;++row){
            if(!(row?next.lower_needed:next.upper_needed))continue;
            const auto elevation=row?-0xb400000:0xb400000;
            for(auto p:positions){
                if(p.coordinates[1]<-bound||p.coordinates[1]>bound)continue;
                p.coordinates[1]=elevation;P2SourcePosition cart;
                status=p2_convert_source_position(p,cart);if(status<0)return status;
                next.directions.push_back(cart.coordinates);
            }
            if(next.add_gap)for(auto p:{next.first,next.second}){
                p.coordinates[1]=elevation;P2SourcePosition cart;
                status=p2_convert_source_position(p,cart);if(status<0)return status;
                next.directions.push_back(cart.coordinates);
            }
        }
        if(next.add_gap)for(const auto& p:{next.first,next.second}){P2SourcePosition cart;
            status=p2_convert_source_position(p,cart);if(status<0)return status;
            next.directions.push_back(cart.coordinates);
        }
        *this=std::move(next);return 0;
    }
};
} // namespace dtsx::io

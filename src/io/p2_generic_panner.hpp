#pragma once
#include "io/p2_generic_panner_geometry.hpp"
#include "io/p2_custom_point_panner.hpp"

namespace dtsx::io {
// 6F8B0/70100 general renderer, selected after custom recipes. Auxiliary
// rows use Q24, unlike the Q30 recipe rows of the custom renderer.
struct P2GenericPanner final {
    P2GenericPannerGeometry geometry;
    P2SpreadHull spread;
    std::vector<unsigned> ground_indices,output_labels;
    std::vector<std::vector<std::int32_t>> auxiliary_gains;
    std::array<std::array<std::int32_t,2>,2> gap_gains{};
    unsigned coefficient_bits=15,fullrange_count=0;
    int upper_offset=-1,lower_offset=-1,gap_offset=-1;

private:
    static std::int32_t azimuth(const P2Vector3& v) noexcept {
        return p2_coordinate_detail::degrees(p2_coordinate_detail::atan2(v[0]>>1,p2_spread_detail::negate(v[2]>>1))>>7);
    }
    static std::int32_t warp(std::int32_t angle,std::int32_t minimum,std::int32_t maximum) noexcept {
        const auto span=maximum-minimum;
        const auto ratio=dtsx::ace_divide_windows_i32(10,p2_hull_detail::add(angle,p2_spread_detail::negate(maximum)),10,0x5a000000-span,10);
        return p2_hull_detail::add(maximum,p2_spread_detail::negate(static_cast<std::int32_t>((static_cast<std::int64_t>(span)*ratio+0x200000LL)>>22)));
    }
    static int physical_mask(const P2ChannelLayout& layout,unsigned& mask){
        if(!layout.valid())return -10012;mask=layout.physical_mask();return 0;
    }
    static int physical_mask(const P2ExplicitChannelLayout& layout,unsigned& mask){
        unsigned found=0;const auto status=layout.physical_layout(found,mask);
        return status<0?status:found?0:-10006;
    }
    static unsigned channel_count(const P2ChannelLayout& layout){return layout.channel_count();}
    static unsigned channel_count(const P2ExplicitChannelLayout& layout){return static_cast<unsigned>(layout.channels.size());}
    static int cartesian(const P2ChannelLayout& layout,unsigned index,P2SourcePosition& output){
        P2SourcePosition polar{10,{}};const auto status=layout.polar_position(index,polar.coordinates);
        return status<0?status:p2_convert_source_position(polar,output);
    }
    static int cartesian(const P2ExplicitChannelLayout& layout,unsigned index,P2SourcePosition& output){
        return layout.position(index,output);
    }

public:
    template<class Layout>
    [[nodiscard]] int prepare(const Layout& layout,unsigned epsilon=16,unsigned limit=0x6400000U,unsigned q=15) {
        if(epsilon>0x4189U||limit>0x167fffffU)return -10006;
        P2GenericPanner next;unsigned mask=0;
        std::vector<P2SourcePosition> positions;std::vector<unsigned> bits;
        auto status=p2_generic_detail::polar_channels(layout,positions,bits);if(status<0)return status;
        for(unsigned i=0;i<channel_count(layout);++i){unsigned label=0;
            status=layout.label_at(i,label);if(status<0)return status;
            if(P2ExplicitChannelLayout::is_lfe(label))continue;
            P2SourcePosition cart;status=cartesian(layout,i,cart);if(status<0)return status;
            const auto delta=0x20000000-p2_spread_detail::magnitude(cart.coordinates);
            if(delta<-static_cast<int>(epsilon*32U)||delta>static_cast<int>(epsilon*32U))return -10012;
        }
        status=next.geometry.prepare(layout,limit);if(status<0)return status;
        if(next.geometry.ground_count<2)return -10012;
        if(q<1||q>31)return -10006;
        status=physical_mask(layout,mask);if(status<0)return status;
        next.coefficient_bits=q;next.fullrange_count=static_cast<unsigned>(positions.size());
        for(unsigned i=0;i<channel_count(layout);++i){unsigned label=0;
            status=layout.label_at(i,label);if(status<0)return status;next.output_labels.push_back(label);
        }
        status=next.spread.initialize(next.geometry.directions,epsilon,mask);if(status<0)return status;
        const auto bound=static_cast<int>(limit);
        for(unsigned i=0;i<next.geometry.directions.size();++i){
            const auto el=p2_coordinate_detail::degrees(p2_coordinate_detail::elevation(next.geometry.directions[i])>>7);
            if(el>=-bound&&el<=bound)next.ground_indices.push_back(i);
        }
        const auto count=next.geometry.ground_count+2U*next.geometry.add_gap;
        if(next.ground_indices.size()!=count)return -10012;
        auto offset=next.fullrange_count;
        if(next.geometry.upper_needed){next.upper_offset=static_cast<int>(offset);offset+=count;}
        if(next.geometry.lower_needed){next.lower_offset=static_cast<int>(offset);offset+=count;}
        if(next.geometry.add_gap)next.gap_offset=static_cast<int>(offset);
        next.auxiliary_gains.assign(count,std::vector<std::int32_t>(count));
        for(unsigned row=0;row<count;++row){auto& weights=next.auxiliary_gains[row];
            if(next.upper_offset<0&&next.lower_offset<0)continue;
            const auto vertex=next.geometry.directions[(next.upper_offset>=0?next.upper_offset:next.lower_offset)+row];
            const auto az=azimuth(vertex);
            constexpr std::int32_t offsets[]{-0xb400000,0,0xb400000},scales[]{0x2d413cc0,0x40000000,0x2d413cc0};
            for(unsigned sample=0;sample<3;++sample){
                auto angle=p2_hull_detail::add(az,offsets[sample]);
                if(angle<-0x2d000000)angle+=0x5a000000;else if(angle>0x2d000000)angle-=0x5a000000;
                std::vector<std::int32_t> gains;unsigned found=0;
                status=next.spread.pan(angle,0,0,0,0,gains,found);if(status<0)return status;if(!found)return -10012;
                for(unsigned column=0;column<count;++column){
                    const auto contribution=static_cast<std::int32_t>((static_cast<std::int64_t>(gains[next.ground_indices[column]])*scales[sample]+0x20000000LL)>>30);
                    weights[column]=p2_panner_aux_detail::root(p2_hull_detail::add(p2_panner_aux_detail::square(weights[column],24),p2_panner_aux_detail::square(contribution,24)),24);
                }
            }
            p2_normalize_panner_gains(weights,count,true);
        }
        if(next.geometry.add_gap){
            const auto first=azimuth(next.geometry.directions[next.geometry.first_index]);
            const auto second=azimuth(next.geometry.directions[next.geometry.second_index]);
            const auto minimum=(std::min)(first,second),maximum=(std::max)(first,second);
            unsigned row=0;
            for(const auto& endpoint:{next.geometry.first,next.geometry.second}){
                std::vector<std::int32_t> gains;unsigned found=0;
                const auto angle=warp(p2_coordinate_detail::wrapped_azimuth(endpoint.coordinates[0]),minimum,maximum);
                status=next.spread.pan(angle,0,0,0,0,gains,found);if(status<0)return status;if(!found)return -10012;
                next.gap_gains[row++]={gains[next.geometry.first_index],gains[next.geometry.second_index]};
            }
        }
        *this=std::move(next);return 0;
    }

    [[nodiscard]] int pan(std::int32_t azimuth_value,std::int32_t elevation,
        unsigned width,unsigned height,std::int32_t roll,std::vector<std::int32_t>& output,
        unsigned power_weights=0,unsigned constant_power=1,unsigned direct=0) const {
        if(power_weights>1||constant_power>1||direct>1||output.size()!=output_labels.size())return -10006;
        std::vector<std::int32_t> gains;unsigned found=0;
        auto status=spread.pan(azimuth_value,elevation,width,height,roll,gains,found);if(status<0)return status;
        if(!found)return -10012;
        if(power_weights)for(auto& gain:gains)gain=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32((std::max)(gain,0),24));
        const auto merge=[&](unsigned target,std::int32_t contribution){
            gains[target]=power_weights?p2_panner_aux_detail::root(p2_hull_detail::add(p2_panner_aux_detail::square(gains[target],24),p2_panner_aux_detail::square(contribution,24)),24)
                :p2_hull_detail::add(gains[target],contribution);
        };
        for(const auto offset:{upper_offset,lower_offset})if(offset>=0)
            for(unsigned row=0;row<ground_indices.size();++row){const auto gain=gains[offset+row];if(!gain)continue;
                if(direct)merge(ground_indices[row],gain);
                else for(unsigned column=0;column<ground_indices.size();++column)
                    merge(ground_indices[column],static_cast<std::int32_t>((static_cast<std::int64_t>(auxiliary_gains[row][column])*gain+0x800000LL)>>24));
            }
        if(gap_offset>=0)for(unsigned row=0;row<2;++row){const auto gain=gains[gap_offset+row];if(!gain)continue;
            if(direct)merge(row?geometry.second_index:geometry.first_index,gain);
            else{
                merge(geometry.first_index,static_cast<std::int32_t>((static_cast<std::int64_t>(gap_gains[row][0])*gain+0x800000LL)>>24));
                merge(geometry.second_index,static_cast<std::int32_t>((static_cast<std::int64_t>(gap_gains[row][1])*gain+0x800000LL)>>24));
            }
        }
        p2_normalize_panner_gains(gains,fullrange_count,constant_power!=0);
        unsigned index=0,channel=0;
        for(const auto label:output_labels){
            if(!P2ExplicitChannelLayout::is_lfe(label))output[index]=(std::max)(0,(std::min)(0x1000000,gains[channel++]))>>((24U-coefficient_bits)&31U);
            ++index;
        }
        return 0;
    }
};

struct P2LayoutPanner final {
    P2CustomPanner custom;
    P2GenericPanner generic;
    bool use_custom=false;
    std::vector<unsigned> output_indices;

private:
    static int physical_mask(const P2ChannelLayout& layout,unsigned& found,unsigned& mask){
        if(!layout.valid())return -10012;found=1;mask=layout.physical_mask();return 0;
    }
    static int physical_mask(const P2ExplicitChannelLayout& layout,unsigned& found,unsigned& mask){
        return layout.physical_layout(found,mask);
    }
    static unsigned channel_count(const P2ChannelLayout& layout){return layout.channel_count();}
    static unsigned channel_count(const P2ExplicitChannelLayout& layout){return static_cast<unsigned>(layout.channels.size());}

public:
    // 43140/435C0. Try custom first, then replace an isolated side pair
    // with legacy surrounds and map the complete output back by label.
    template<class Layout>
    [[nodiscard]] int prepare(const Layout& layout,unsigned epsilon=16,
        unsigned elevation_limit=0x6400000U,unsigned q=15) {
        unsigned found=0,mask=0;
        auto status=physical_mask(layout,found,mask);if(status<0)return status;
        P2LayoutPanner next;next.use_custom=found&&P2CustomPointKernel::supports_point_layout({0x10000U,mask});
        if(!next.use_custom){
            unsigned side_left=0,side_right=0,other=0,index=0;
            status=layout.find_label(10,side_left,index);if(status<0)return status;
            status=layout.find_label(11,side_right,index);if(status<0)return status;
            for(unsigned label:{8U,9U,4U,5U}){unsigned present=0;
                status=layout.find_label(label,present,index);if(status<0)return status;other|=present;
            }
            if(side_left&&side_right&&!other){
                if(!found)return -10006;
                const P2ChannelLayout replaced{0x10000U,(mask&~0x600U)|0x18U};
                // 432A8 requires unchanged channel count, then every label.
                if(replaced.channel_count()!=channel_count(layout))return -10012;
                for(unsigned i=0;i<replaced.channel_count();++i){unsigned label=0,present=0;
                    status=replaced.label_at(i,label);if(status<0)return status;
                    if(label==4)label=10;else if(label==5)label=11;
                    status=layout.find_label(label,present,index);if(status<0)return status;
                    if(!present)return -10012;next.output_indices.push_back(index);
                }
                next.use_custom=P2CustomPointKernel::supports_point_layout(replaced);
                status=next.use_custom?next.custom.prepare(replaced,epsilon,elevation_limit,q)
                    :next.generic.prepare(replaced,epsilon,elevation_limit,q);
                if(status<0)return status;
                const auto count=next.use_custom?next.custom.kernel.output_labels.size():next.generic.output_labels.size();
                if(count!=next.output_indices.size())return -10012;
                *this=std::move(next);return 0;
            }
        }
        status=next.use_custom?next.custom.prepare(layout,epsilon,elevation_limit,q)
            :next.generic.prepare(layout,epsilon,elevation_limit,q);
        if(status<0)return status;
        *this=std::move(next);return 0;
    }

    [[nodiscard]] int pan(std::int32_t azimuth,std::int32_t elevation,
        unsigned width,unsigned height,std::int32_t roll,std::vector<std::int32_t>& output,
        unsigned power_weights=0,unsigned constant_power=1,unsigned direct=0) const {
        if(!output_indices.empty()&&output.size()!=output_indices.size())return -10006;
        const auto status=use_custom?custom.pan(azimuth,elevation,width,height,roll,output,power_weights,constant_power)
            :generic.pan(azimuth,elevation,width,height,roll,output,power_weights,constant_power,direct);
        if(status<0)return status;
        if(!output_indices.empty()){const auto gains=output;
            for(unsigned i=0;i<output_indices.size();++i)output[output_indices[i]]=gains[i];
        }
        return 0;
    }

    [[nodiscard]] int pan(std::int32_t azimuth,std::int32_t elevation,
        std::vector<std::int32_t>& output,unsigned power_weights=0,unsigned constant_power=1) const {
        return pan(azimuth,elevation,0,0,0,output,power_weights,constant_power,1);
    }
};
} // namespace dtsx::io

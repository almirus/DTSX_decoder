#pragma once

#include "io/p2_panner_auxiliary.hpp"
#include "io/p2_spread_panner.hpp"

namespace dtsx::io {

// 34610 / 346C0. Input/output Q24, sum with native signed32 wrap.
inline void p2_normalize_panner_gains(std::vector<std::int32_t>& gains,
    std::size_t count, bool constant_power) noexcept {
    std::int32_t sum=0;
    for(std::size_t i=0;i<count;++i)
        sum=p2_hull_detail::add(sum,constant_power?p2_panner_aux_detail::square(gains[i],24):gains[i]);
    const auto divisor=constant_power?static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(sum,24)):sum;
    if(divisor)for(std::size_t i=0;i<count;++i)gains[i]=dtsx::ace_divide_windows_i32(8,gains[i],8,divisor,8);
}

// Point-source portion of 72EA0/73230. This prepares the point kernel, not
// the full native initializer: non-table hulls additionally precompute spread
// weights at A0A25, which can fail independently of point-source geometry.
// All primary selector families have point recipes; spread/auto rendering
// still requires the separate native weight precomputation.
struct P2CustomPointKernel final {
    P2ChannelLayout layout;
    unsigned coefficient_bits=15;
    P2HullPointPanner hull;
    std::vector<P2Vector3> directions;
    std::vector<unsigned> output_labels;
    std::vector<std::vector<std::int32_t>> auxiliary_gains;

    [[nodiscard]] static bool supports_point_layout(const P2ChannelLayout& destination) noexcept {
        const auto mask=destination.physical_mask();
        // 72B60 accepts either recipe set; 72EA0 appends them independently.
        return p2_panner_primary_recipe(mask)||p2_panner_lower_recipe(mask);
    }

    [[nodiscard]] int prepare(const P2ChannelLayout& destination,
        unsigned epsilon=16, unsigned elevation_limit=0x6400000U, unsigned q=15) {
        return prepare_kernel(destination,epsilon,elevation_limit,q,nullptr);
    }

    [[nodiscard]] int prepare(const P2ExplicitChannelLayout& destination,
        unsigned epsilon=16,unsigned elevation_limit=0x6400000U,unsigned q=15) {
        unsigned found=0,mask=0;
        const auto status=destination.physical_layout(found,mask);if(status<0)return status;
        if(!found)return -10006;
        return prepare_kernel({0x10000U,mask},epsilon,elevation_limit,q,&destination);
    }

private:
    [[nodiscard]] int prepare_kernel(const P2ChannelLayout& destination,
        unsigned epsilon,unsigned elevation_limit,unsigned q,const P2ExplicitChannelLayout* explicit_layout) {
        if(!destination.valid())return -10012;
        if(!supports_point_layout(destination))return -10012;
        if(epsilon>0x4189U||elevation_limit>0x167fffffU||q<1||q>31)return -10006;
        P2CustomPointKernel next;next.layout=destination;next.coefficient_bits=q;
        std::vector<P2Vector3> vertices;
        auto status=explicit_layout?p2_panner_fullrange_directions(*explicit_layout,vertices)
            :p2_panner_fullrange_directions(destination,vertices);if(status<0)return status;
        const auto fullrange=vertices.size();
        const auto channels=explicit_layout?explicit_layout->channels.size():destination.channel_count();
        for(unsigned i=0;i<channels;++i){unsigned label=0;
            status=explicit_layout?explicit_layout->label_at(i,label):destination.label_at(i,label);
            if(status<0)return status;next.output_labels.push_back(label);}
        P2PannerAuxiliary common,pair;
        const auto primary=p2_panner_primary_recipe(destination.physical_mask());
        status=!primary?0:primary==0x7A070U?p2_panner_prepare_common(destination,common)
            :p2_panner_scanned_rows(primary)?p2_panner_prepare_scanned(destination,primary,common)
            :p2_panner_labelled_height_rows(primary)?p2_panner_prepare_labelled_height(destination,primary,common)
            :p2_panner_prepare_labelled_upper(destination,primary,common);
        if(status<0)return status;
        const auto lower=p2_panner_lower_recipe(destination.physical_mask());
        status=!lower?0:lower==0x718B0U?p2_panner_prepare_pair(destination,pair)
            :lower==0x71B60U?p2_panner_prepare_lower(destination,pair)
            :p2_panner_prepare_labelled_lower(destination,lower,pair);
        if(status<0)return status;
        vertices.insert(vertices.end(),common.directions.begin(),common.directions.end());
        vertices.insert(vertices.end(),pair.directions.begin(),pair.directions.end());
        next.auxiliary_gains=std::move(common.gains);
        next.auxiliary_gains.insert(next.auxiliary_gains.end(),pair.gains.begin(),pair.gains.end());
        for(auto& row:next.auxiliary_gains)row.resize(fullrange);
        status=next.hull.initialize(vertices,epsilon,destination.physical_mask());if(status<0)return status;
        next.directions=std::move(vertices);
        *this=std::move(next);return 0;
    }

public:

    [[nodiscard]] int pan(std::int32_t azimuth, std::int32_t elevation,
        std::vector<std::int32_t>& output, unsigned power_weights=0,
        unsigned constant_power=1) const {
        if(power_weights>1||constant_power>1||output.size()!=output_labels.size())return -10006;
        std::vector<std::int32_t> gains;unsigned found=0;
        const auto status=hull.pan(azimuth,elevation,gains,found);if(status<0)return status;
        if(!found)return -10012;
        return finish_gains(gains,output,power_weights,constant_power);
    }

    [[nodiscard]] int finish_gains(std::vector<std::int32_t>& gains,
        std::vector<std::int32_t>& output,unsigned power_weights,unsigned constant_power) const {
        if(power_weights)for(auto& gain:gains)
            gain=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32((std::max)(gain,0),24));
        const auto fullrange=directions.size()-auxiliary_gains.size();
        for(std::size_t row=0;row<auxiliary_gains.size();++row){
            const auto virtual_gain=gains[fullrange+row];if(!virtual_gain)continue;
            for(unsigned channel=0;channel<fullrange;++channel){
                const auto contribution=static_cast<std::int32_t>((static_cast<std::int64_t>(auxiliary_gains[row][channel])*virtual_gain+0x20000000LL)>>30);
                if(power_weights){const auto sum=p2_hull_detail::add(p2_panner_aux_detail::square(gains[channel],24),p2_panner_aux_detail::square(contribution,24));
                    gains[channel]=p2_panner_aux_detail::root(sum,24);
                }else gains[channel]=p2_hull_detail::add(gains[channel],contribution);
            }
        }
        p2_normalize_panner_gains(gains,fullrange,constant_power!=0);
        unsigned index=0,channel=0;
        for(const auto label:output_labels){
            if(!P2ExplicitChannelLayout::is_lfe(label)){const auto clipped=(std::max)(0,(std::min)(0x1000000,gains[channel++]));
                output[index]=clipped>>((24U-coefficient_bits)&31U);}
            ++index;
        }
        return 0;
    }
};

// Complete 72EA0/73230 custom renderer, including A07E0 uniform preparation.
// Separate from the raw point kernel so direct A2530 tests retain their scope.
struct P2CustomPanner final {
    P2CustomPointKernel kernel;
    P2SpreadHull spread;

    [[nodiscard]] int prepare(const P2ChannelLayout& destination,unsigned epsilon=16,
        unsigned elevation_limit=0x6400000U,unsigned q=15) {
        return prepare_layout(destination,epsilon,elevation_limit,q);
    }
    [[nodiscard]] int prepare(const P2ExplicitChannelLayout& destination,unsigned epsilon=16,
        unsigned elevation_limit=0x6400000U,unsigned q=15) {
        return prepare_layout(destination,epsilon,elevation_limit,q);
    }

private:
    template<class Layout> int prepare_layout(const Layout& destination,unsigned epsilon,
        unsigned elevation_limit,unsigned q) {
        P2CustomPanner next;
        auto status=next.kernel.prepare(destination,epsilon,elevation_limit,q);
        if(status<0)return status;
        status=next.spread.initialize(next.kernel.directions,epsilon,next.kernel.layout.physical_mask());
        if(status<0)return status;
        *this=std::move(next);return 0;
    }

public:

    [[nodiscard]] int pan(std::int32_t azimuth,std::int32_t elevation,
        std::uint32_t width,std::uint32_t height,std::int32_t roll,
        std::vector<std::int32_t>& output,unsigned power_weights=0,unsigned constant_power=1) const {
        if(power_weights>1||constant_power>1||output.size()!=kernel.output_labels.size())return -10006;
        std::vector<std::int32_t> gains;unsigned found=0;
        const auto status=spread.pan(azimuth,elevation,width,height,roll,gains,found);
        if(status<0)return status;
        if(!found)return -10012;
        return kernel.finish_gains(gains,output,power_weights,constant_power);
    }

    [[nodiscard]] int pan(std::int32_t azimuth,std::int32_t elevation,
        std::vector<std::int32_t>& output,unsigned power_weights=0,unsigned constant_power=1) const {
        return pan(azimuth,elevation,0,0,0,output,power_weights,constant_power);
    }
};

} // namespace dtsx::io

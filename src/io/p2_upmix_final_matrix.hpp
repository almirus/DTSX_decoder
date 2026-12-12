#pragma once
#include "io/p2_upmix_common.hpp"
#include "io/p2_upmix_topology.hpp"

namespace dtsx::io {
// Windows6B110/x8678AC0. Final matrix processing uses the LAST group's output
// descriptor order and the FIRST group's residual source pairs/secondary levels.
// Preserve repeated descriptors and pair memberships: they repeat the products.
inline void p2_upmix_finalize_matrix(std::int32_t* spectra,const P2UpmixTopologyOutput* outputs,unsigned output_count,
    const std::array<std::int32_t,2>* pairs,unsigned pair_count,const unsigned* band_sizes,
    const std::int32_t* secondary_levels,std::int32_t phase_blend,std::int32_t height_gain) noexcept {
    using namespace p2_upmix_fft_detail;
    for(unsigned o=0;o<output_count;++o){
        const auto channel=static_cast<unsigned>(outputs[o].target);
        if(!p2_upmix_surround(channel))continue;
        const auto phase=p2_upmix_topology_detail::height(channel)?phase_blend:sub(0x40000000,phase_blend);
        if(p2_upmix_left(channel))p2_upmix_rotate_turns(spectra+256*channel,sub(0,phase));
        if(p2_upmix_right(channel))p2_upmix_rotate_turns(spectra+256*channel,phase);
    }
    for(unsigned pair=0;pair<pair_count;++pair)for(unsigned o=0;o<output_count;++o){
        const auto channel=outputs[o].target;
        if(channel!=pairs[pair][0]&&channel!=pairs[pair][1])continue;
        auto* output=spectra+256*channel;unsigned bin=0;
        for(unsigned band=0;band<16;++band)for(unsigned j=0;j<band_sizes[band];++j,++bin){
            output[bin]=multiply(output[bin],secondary_levels[16*pair+band],29);
            output[128+bin]=multiply(output[128+bin],secondary_levels[16*pair+band],29);
        }
    }
    for(unsigned o=0;o<output_count;++o){
        const auto channel=outputs[o].target;if(!p2_upmix_topology_detail::height(channel))continue;
        auto* output=spectra+256*channel;
        for(unsigned i=0;i<128;++i){output[i]=multiply(output[i],height_gain,30);output[128+i]=multiply(output[128+i],height_gain,30);}
    }
}
} // namespace dtsx::io

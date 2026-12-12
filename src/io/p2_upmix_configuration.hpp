#pragma once
#include "io/p2_upmix_topology.hpp"

namespace dtsx::io {
template<unsigned Capacity>struct P2UpmixChannelBatch final {
    unsigned pair_count=0,mono_count=0,bypass_count=0;
    std::array<std::array<unsigned,2>,Capacity> pairs{};
    std::array<unsigned,Capacity> mono{},bypass{};
};
struct P2UpmixLfeConfiguration final {
    unsigned input_count=0,output_count=0,matched_count=0;
    std::array<unsigned,2> input_slots{},input_ordinals{},output_slots{},output_ordinals{},matched_inputs{};
};
struct P2UpmixConfigurationState final {
    P2UpmixTopologyPlan plan;
    std::array<P2UpmixTopologyGroup,3> groups{};
    P2UpmixTopologyRoutingFlags routing;
    std::int32_t normalization_gain=0;
    std::array<std::int32_t,3> baseline{};
    std::array<std::int32_t,13> input_slots{};
    std::array<std::int32_t,25> output_slots{};
    P2UpmixChannelBatch<13> analysis;
    P2UpmixChannelBatch<25> synthesis;
    P2UpmixLfeConfiguration lfe;
    unsigned configured=0;
};
namespace p2_upmix_configuration_detail {
template<unsigned N>inline void batch(P2UpmixChannelBatch<N>& output,const std::int32_t* flags,unsigned count) noexcept {
    output.pair_count=output.mono_count=output.bypass_count=0;unsigned processed=0;
    for(unsigned i=0;i<count;++i){
        if(flags[i]==1){
            if(!(processed&1))output.pairs[output.pair_count][0]=i;
            else output.pairs[output.pair_count++][1]=i;
            ++processed;
        }else output.bypass[output.bypass_count++]=i;
    }
    if(processed&1)output.mono[output.mono_count++]=output.pairs[output.pair_count][0];
}
inline unsigned lfe_indices(unsigned mask,std::array<unsigned,2>& slots,std::array<unsigned,2>& ordinals) noexcept {
    unsigned count=0;
    for(unsigned bit:{28U,29U})if(mask&(1U<<bit)){
        slots[count]=bit;ordinals[count]=p2_upmix_pcm_detail::ordinal(mask,1U<<bit);++count;
    }
    return count;
}
} // namespace p2_upmix_configuration_detail

// Windows65050/x8674310. All configuration writes follow native stage order,
// including partial updates before an LFE-count mismatch. The caller owns the
// previous state so inactive slots, dangling odd-pair words and tails persist.
[[nodiscard]] inline int p2_configure_upmix(const P2UpmixCoreConfig& config,P2UpmixConfigurationState& state) noexcept {
    auto status=p2_plan_upmix_topology(config,state.plan);if(status<0)return status;
    status=p2_build_upmix_topology(state.plan,state.groups);if(status<0)return status;
    std::int32_t root=0x4000000,gain=0x40000000;
    if(config.output_count){
        root=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(static_cast<std::int32_t>(config.output_count<<25),26));
        gain=dtsx::ace_divide_windows_i32(2,1,32,root,6);
    }
    state.normalization_gain=gain;state.baseline={gain,1071198272,0x40000000};
    if(p2_upmix_fft_detail::multiply(1071198272,gain,30)>0x20000000)
        state.baseline[1]=static_cast<std::int32_t>(static_cast<std::uint32_t>(root)<<3);
    const auto& first=state.groups[0];const auto& last=state.groups[state.plan.count-1];
    for(unsigned i=0;i<first.masks.input_count;++i)state.input_slots[i]=first.input_slots[i];
    for(unsigned i=0;i<config.output_count;++i)state.output_slots[i]=last.outputs[i].target;
    p2_classify_upmix_routing(state.groups,state.plan.count,state.routing);
    const auto input_lfes=p2_upmix_configuration_detail::lfe_indices(config.input_mask,state.lfe.input_slots,state.lfe.input_ordinals);
    if(input_lfes!=state.lfe.input_count)return -10012;
    p2_upmix_configuration_detail::batch(state.analysis,state.routing.inputs.data(),first.masks.input_count);
    p2_upmix_configuration_detail::batch(state.synthesis,state.routing.outputs.data(),config.output_count);
    const auto output_lfes=p2_upmix_configuration_detail::lfe_indices(config.output_mask,state.lfe.output_slots,state.lfe.output_ordinals);
    if(output_lfes!=state.lfe.output_count)return -10012;
    state.lfe.matched_count=0;
    for(unsigned o=0;o<state.lfe.output_count;++o){
        state.lfe.matched_inputs[o]=0;
        for(unsigned i=0;i<state.lfe.input_count;++i)if(state.lfe.input_slots[i]==state.lfe.output_slots[o]){
            state.lfe.matched_inputs[o]=state.lfe.input_ordinals[i];++state.lfe.matched_count;
        }
    }
    state.configured=1;return status;
}
} // namespace dtsx::io

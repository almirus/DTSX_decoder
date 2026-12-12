#pragma once
#include "io/p2_upmix_core.hpp"
#include "io/p2_upmix_topology_tables.generated.hpp"
#include "dtsx/ace_spectral_i32.hpp"
#include "io/p2_upmix_matrix_mixing.hpp"

namespace dtsx::io {
struct P2UpmixTopologyGroupMasks final {
    std::uint32_t input=0,output=0;
    unsigned input_count=0,output_count=0;
};
struct P2UpmixTopologyPlan final {
    unsigned count=0,table_index=0;
    std::array<P2UpmixTopologyGroupMasks,3> groups{};
    // Native's simple branch explicitly clears unused mask/count pairs.
    bool clear_unused=false;
};

struct P2UpmixTopologyOutput final {
    std::int32_t target=0,type=0,pair=0;
    std::array<std::int32_t,4> bounds{};
};
struct P2UpmixTopologyOmitted final {
    std::int32_t target=0,type=0;
    unsigned count=0;
    std::array<std::int32_t,13> sources{},gains{};
};
struct P2UpmixTopologyNormalization final {
    std::int32_t target=0;
    unsigned count=0;
    std::array<std::int32_t,28> sources{},gains{};
};
struct P2UpmixTopologyGroup final {
    P2UpmixTopologyGroupMasks masks;
    std::array<std::int32_t,28> input_slots{};
    std::array<P2UpmixTopologyOutput,28> outputs{};
    unsigned omitted_count=0;
    std::array<P2UpmixTopologyOmitted,28> omitted{};
    unsigned pair_count=0,residual_pair_count=0;
    std::array<std::array<std::int32_t,2>,16> pair_sources{};
    std::array<std::array<std::int32_t,4>,16> pair_bounds{};
    unsigned normalization_count=0;
    std::array<P2UpmixTopologyNormalization,13> normalization{};
    unsigned residual_channel_count=0,copy_count=0;
    std::array<std::int32_t,28> residual_channels{},copy_channels{};
    std::array<std::array<std::int32_t,2>,16> residual_indices{};
};
struct P2UpmixTopologyTables final {
    const std::int32_t* types;
    const std::int32_t* pairs; // two adjacent source slots per target
    const std::int32_t* angles;
};
struct P2UpmixTopologyRoutingFlags final {
    std::array<std::int32_t,13> inputs{};
    std::array<std::int32_t,28> outputs{};
};
[[nodiscard]] inline P2UpmixTopologyTables p2_upmix_topology_tables_for(const P2UpmixTopologyPlan& plan,unsigned group) noexcept {
    using namespace p2_upmix_topology_tables;
    const auto row=plan.table_index+(plan.count==1?0:15*group);
    return plan.count==1?P2UpmixTopologyTables{single_types.data()+28*row,single_pairs.data()+56*row,single_angles.data()+28*row}
        :P2UpmixTopologyTables{multi_types.data()+28*row,multi_pairs.data()+56*row,multi_angles.data()+28*row};
}

// Windows65580/x86747D0. Build input slots, output descriptors, omitted
// channels, deduplicated source pairs and initial bounds. Retains untouched
// fields of reused records, matching native topology reconfiguration.
[[nodiscard]] inline int p2_build_upmix_output_descriptors(P2UpmixTopologyGroup& group,P2UpmixTopologyTables tables) noexcept {
    using namespace p2_upmix_topology_tables;
    constexpr std::int32_t one=0x40000000;
    group.pair_count=group.residual_pair_count=group.omitted_count=0;
    unsigned next=0;
    for(unsigned i=0;i<group.masks.input_count;++i){
        while(next<32&&!(group.masks.input&(1U<<next)))++next;
        if(next>=31)return -10012;
        group.input_slots[i]=slot_indices[next++];
    }
    next=0;
    for(unsigned i=0;i<group.masks.output_count;++i){
        while(next<32&&!(group.masks.output&(1U<<next)))++next;
        if(next>=31)return -10012;
        group.outputs[i].target=slot_indices[next];group.outputs[i].type=tables.types[next++];
    }
    for(unsigned i=0;i<group.masks.input_count;++i){
        bool present=false,all_derived=true;
        for(unsigned o=0;o<group.masks.output_count;++o){const auto& out=group.outputs[o];
            present|=out.target==group.input_slots[i];if(out.type==0||out.type==1||out.type==2)all_derived=false;
        }
        if(!present){auto& omitted=group.omitted[group.omitted_count++];
            omitted.target=group.input_slots[i];omitted.type=all_derived?3:0;omitted.count=0;
        }
    }
    for(unsigned o=0;o<group.masks.output_count;++o){auto& out=group.outputs[o];
        if(out.type==0||out.type==3){out.pair=-1;out.bounds.fill(0);continue;}
        if(out.type==2)continue;
        if(out.type!=1&&out.type!=4&&out.type!=5&&out.type!=6)return -10012;
        const auto angle=tables.angles[out.target];out.bounds={0,angle,angle,one};
        const std::array<std::int32_t,2> sources{tables.pairs[2*out.target],tables.pairs[2*out.target+1]};
        unsigned pair=0;while(pair<group.pair_count&&sources!=group.pair_sources[pair])++pair;
        const bool added=pair==group.pair_count;
        if(added){if(pair>=16)return -10012;group.pair_sources[pair]=sources;++group.pair_count;}
        out.pair=pair;
        auto& bounds=group.pair_bounds[pair];
        if(out.type==6)continue;
        if(added){
            bounds=out.type==1?std::array<std::int32_t,4>{angle,one-angle,0,0}
                :out.type==4?std::array<std::int32_t,4>{angle,one-angle,one,one}
                :std::array<std::int32_t,4>{one,one,angle,one-angle};
            ++group.residual_pair_count;
        }else{
            const unsigned start=out.type==5?2:0;
            bounds[start]=(std::min)(bounds[start],angle);bounds[start+1]=(std::min)(bounds[start+1],one-angle);
        }
    }
    for(unsigned r=0;r<group.omitted_count;++r){auto& record=group.omitted[r];
        if(!record.count)continue;
        const auto root=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(static_cast<std::int32_t>(record.count<<25),25));
        const auto gain=dtsx::ace_divide_windows_i32(2,root,7,record.count,32);
        for(unsigned i=0;i<record.count;++i)record.gains[i]=gain;
    }
    return 0;
}

// Windows65C10/x8674DE0. Narrow descriptor bounds against direct sources
// and same-kind neighbours sharing a pair. Native64A00 calls this at64ED2;
// 65CE0 is inside this function, not its entry point.
[[nodiscard]] inline int p2_refine_upmix_output_bounds(P2UpmixTopologyGroup& group,const std::int32_t* angles) noexcept {
    constexpr std::int32_t one=0x40000000;
    for(unsigned o=0;o<group.masks.output_count;++o){auto& out=group.outputs[o];
        if(out.type==0||out.type==3)continue;
        if(out.type!=1&&out.type!=4&&out.type!=5&&out.type!=6)return -10012;
        const auto pair=group.pair_sources[out.pair];
        for(unsigned n=0;n<group.masks.output_count;++n){if(n==o)continue;const auto& other=group.outputs[n];
            if(other.type==(out.type==1?0:3)){
                if(other.target==pair[0]){out.bounds[0]=(std::max)(0,out.bounds[0]);out.bounds[1]=angles[out.target];}
                else if(other.target==pair[1]){out.bounds[2]=angles[out.target];out.bounds[3]=(std::min)(one,out.bounds[3]);}
            }
            if(other.type!=out.type)continue;
            const auto next=group.pair_sources[other.pair];
            // x8673C10 tests containment, not multiplicity or ordering.
            if(!((pair[0]==next[0]||pair[0]==next[1])&&(pair[1]==next[0]||pair[1]==next[1])))continue;
            if(out.type==6&&!((p2_upmix_center(out.target)&&p2_upmix_center(other.target))
                ||(p2_upmix_left(out.target)&&p2_upmix_left(other.target))||(p2_upmix_right(out.target)&&p2_upmix_right(other.target))))continue;
            const auto own_angle=angles[out.target];auto other_angle=angles[other.target];
            if(pair[0]==next[1]&&pair[1]==next[0])other_angle=one-other_angle;
            if(other_angle>own_angle){out.bounds[2]=own_angle;out.bounds[3]=(std::min)(out.bounds[3],other_angle);}
            else{out.bounds[0]=(std::max)(out.bounds[0],other_angle);out.bounds[1]=own_angle;}
        }
    }
    return 0;
}

namespace p2_upmix_topology_detail {
[[nodiscard]] inline bool height(int slot) noexcept {return (slot>=12&&slot<=20)||(slot>=24&&slot<=27);}
[[nodiscard]] inline bool auxiliary(int slot) noexcept {return slot>=21&&slot<=23;}
[[nodiscard]] inline bool in_plane(int slot,unsigned plane) noexcept {
    return plane==1?height(slot):plane==2?auxiliary(slot):(slot>=0&&slot<12);
}
inline bool nearest(P2UpmixTopologyOmitted& record,const P2UpmixTopologyGroup& group,unsigned plane) noexcept {
    using namespace p2_upmix_topology_tables;
    int positive=-1,negative=-1,forward=360,backward=-360;
    for(unsigned o=0;o<group.masks.output_count;++o){const auto slot=group.outputs[o].target;if(!in_plane(slot,plane))continue;
        const auto delta=azimuth_degrees[record.target]-azimuth_degrees[slot];
        if(delta>=0&&delta<forward){forward=delta;positive=slot;}
        if(delta+360>=0&&delta+360<forward){forward=delta+360;positive=slot;}
    }
    for(unsigned o=0;o<group.masks.output_count;++o){const auto slot=group.outputs[o].target;if(slot==positive||!in_plane(slot,plane))continue;
        const auto delta=azimuth_degrees[record.target]-azimuth_degrees[slot];
        if(delta<0&&delta>backward){backward=delta;negative=slot;}
        if(delta-360<0&&delta-360>backward){backward=delta-360;negative=slot;}
    }
    if(positive<0&&negative<0)return false;
    if(positive<0||negative<0){record.count=1;record.sources[0]=positive<0?negative:positive;record.gains[0]=0x40000000;return true;}
    record.count=2;record.sources[0]=positive;record.sources[1]=negative;
    const auto weight=[](int distance,int sum){
        const auto phase=dtsx::ace_divide_windows_i32(2,distance,32,sum,32);
        const auto magnitude=phase==INT32_MIN?INT32_MAX:phase<0?-phase:phase;
        return p2_upmix_cos_turns(magnitude)>>1;
    };
    record.gains[0]=weight(forward,forward-backward);
    record.gains[1]=weight(-backward,forward-backward);
    // 662E0's height branch has asymmetric native clamps: retain even its
    // first-word writes when the second weight is negative.
    if(plane==1){
        if(record.gains[0]<0)record.gains[0]=0;
        if(record.gains[0]>0x40000000)record.gains[1]=0x40000000;
        if(record.gains[1]<0)record.gains[0]=0;
        if(record.gains[1]>0x40000000)record.gains[1]=0x40000000;
    }else for(unsigned i=0;i<2;++i)record.gains[i]=(std::max)(0,(std::min)(0x40000000,record.gains[i]));
    return true;
}
} // namespace p2_upmix_topology_detail

// Windows662E0/x8675410. Route omitted slots to neighbours in their plane,
// falling back to the base plane. Zenith18 spreads equally across a plane.
// Then invert these routes into per-target normalization source/gain lists.
[[nodiscard]] inline int p2_build_upmix_omitted_routes(P2UpmixTopologyGroup& group) noexcept {
    using namespace p2_upmix_topology_detail;
    for(unsigned i=0;i<group.omitted_count;++i){auto& record=group.omitted[i];if(record.count)continue;
        if(record.target==18){
            for(unsigned plane:{1U,0U,2U}){
                for(unsigned o=0;o<group.masks.output_count;++o){const auto slot=group.outputs[o].target;if(!in_plane(slot,plane))continue;
                    if(record.count>=13)return -10012;record.sources[record.count++]=slot;
                }
                if(record.count)break;
            }
            if(record.count){
                const auto root=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(static_cast<std::int32_t>(record.count<<25),25));
                const auto gain=dtsx::ace_divide_windows_i32(2,root,7,record.count,32);
                for(unsigned s=0;s<record.count;++s)record.gains[s]=gain;
            }
        }else if(height(record.target)&&nearest(record,group,1))continue;
        else if(auxiliary(record.target)&&nearest(record,group,2))continue;
        else nearest(record,group,0);
    }
    group.normalization_count=0;
    for(unsigned i=0;i<group.omitted_count;++i){const auto& record=group.omitted[i];
        for(unsigned s=0;s<record.count;++s){
            unsigned target=0;while(target<group.normalization_count&&group.normalization[target].target!=record.sources[s])++target;
            if(target==group.normalization_count){if(target>=13)return -10012;auto& next=group.normalization[target];next.target=record.sources[s];next.count=0;++group.normalization_count;}
            auto& next=group.normalization[target];if(next.count>=28)return -10012;
            next.sources[next.count]=record.target;next.gains[next.count++]=record.gains[s];
        }
    }
    return 0;
}

// Windows66E90, extracted from the x8673C70 body. Stable deduplication of
// residual source slots and copy-back indices, in first-seen pair order.
[[nodiscard]] inline int p2_index_upmix_residual_channels(P2UpmixTopologyGroup& group) noexcept {
    group.residual_channel_count=group.copy_count=0;
    for(unsigned p=0;p<group.residual_pair_count;++p)for(unsigned side=0;side<2;++side){
        const auto source=group.pair_sources[p][side];unsigned index=0;
        while(index<group.residual_channel_count&&group.residual_channels[index]!=source)++index;
        if(index==group.residual_channel_count){if(index>=28)return -10012;group.residual_channels[group.residual_channel_count++]=source;}
        group.residual_indices[p][side]=index;
    }
    for(unsigned p=0;p<group.residual_pair_count;++p)for(unsigned side=0;side<2;++side){
        const auto source=group.residual_indices[p][side];unsigned index=0;
        while(index<group.copy_count&&group.copy_channels[index]!=source)++index;
        if(index==group.copy_count){if(index>=28)return -10012;group.copy_channels[group.copy_count++]=source;}
    }
    return 0;
}
// Final64A00 bound expansion. Output and residual bounds use DIFFERENT
// literal margins (2684355 vs2684354); retain each native32-bit operation.
inline void p2_expand_upmix_topology_bounds(P2UpmixTopologyGroup& group) noexcept {
    using namespace p2_upmix_fft_detail;constexpr int one=0x40000000;
    for(unsigned o=0;o<group.masks.output_count;++o){auto& output=group.outputs[o];
        if(output.type!=1&&output.type!=4&&output.type!=5)continue;auto& b=output.bounds;
        if(b[0]>0)b[0]=(std::min)(one,add(b[0],2684355));
        b[1]=(std::max)(0,sub(b[1],2684355));b[2]=(std::min)(one,add(b[2],2684355));
        if(b[3]<one)b[3]=(std::max)(0,sub(b[3],2684355));
    }
    for(unsigned p=0;p<group.pair_count;++p)for(auto& bound:group.pair_bounds[p])if(bound>0)bound=(std::max)(0,sub(bound,2684354));
}

// Complete64A00/x8673C70 descriptor construction after mask planning.
// Caller owns group storage across reconfigurations; unused words persist.
[[nodiscard]] inline int p2_build_upmix_topology(const P2UpmixTopologyPlan& plan,std::array<P2UpmixTopologyGroup,3>& groups) noexcept {
    for(unsigned g=0;g<(plan.clear_unused?3:plan.count);++g)groups[g].masks=plan.groups[g];
    for(unsigned g=0;g<plan.count;++g){auto& group=groups[g];const auto tables=p2_upmix_topology_tables_for(plan,g);
        auto status=p2_build_upmix_output_descriptors(group,tables);if(status<0)return status;
        status=p2_refine_upmix_output_bounds(group,tables.angles);if(status<0)return status;
        status=p2_build_upmix_omitted_routes(group);if(status<0)return status;
        status=p2_index_upmix_residual_channels(group);if(status<0)return status;
        p2_expand_upmix_topology_bounds(group);
    }
    return 0;
}

// Windows647E0/x8673A20. Mark inputs consumed by any pair, normalization or
// omitted route; a matching final output can bypass processing only if its
// original input was not consumed. Preserve inactive tail flags on reconfigure.
inline void p2_classify_upmix_routing(const std::array<P2UpmixTopologyGroup,3>& groups,unsigned count,
    P2UpmixTopologyRoutingFlags& flags) noexcept {
    const auto& first=groups[0];const auto& last=groups[count-1];
    for(unsigned i=0;i<first.masks.input_count;++i){const auto slot=first.input_slots[i];bool consumed=false;
        for(unsigned g=0;g<count;++g){const auto& group=groups[g];
            for(unsigned p=0;p<group.pair_count;++p)consumed|=slot==group.pair_sources[p][0]||slot==group.pair_sources[p][1];
            for(unsigned n=0;n<group.normalization_count;++n)consumed|=slot==group.normalization[n].target;
            for(unsigned n=0;n<group.omitted_count;++n)consumed|=slot==group.omitted[n].target&&group.omitted[n].count!=0;
        }
        flags.inputs[i]=consumed?1:0;
    }
    for(unsigned o=0;o<last.masks.output_count;++o){flags.outputs[o]=1;
        for(unsigned i=0;i<first.masks.input_count;++i)if(first.input_slots[i]==last.outputs[o].target&&!flags.inputs[i])flags.outputs[o]=0;
    }
}

// Mask planning prefix of Windows64A00/x8673C70, before65580/65C10/662E0
// build descriptors. The table index still follows the ORIGINAL input mask
// when config.input_count==1 forces group zero's analysis mask to stereo.
[[nodiscard]] inline int p2_plan_upmix_topology(const P2UpmixCoreConfig& config,P2UpmixTopologyPlan& output) noexcept {
    using namespace p2_upmix_topology_tables;
    const auto source=config.input_mask&0xCFFFFFFFU,target=config.output_mask&0xCFFFFFFFU;
    unsigned index=0;while(index<input_masks.size()&&source!=static_cast<unsigned>(input_masks[index]))++index;
    if(index==input_masks.size())return -10012;
    P2UpmixTopologyPlan plan;plan.table_index=index+(source==1);
    const auto set=[&](unsigned group,unsigned input,unsigned out){
        plan.groups[group]={input,out,p2_upmix_main_count(input),p2_upmix_main_count(out)};
    };
    if(!(config.input_mask&0xCFFFFFF8U)||!(config.output_mask&0x0FFFF000U)){
        plan.count=1;plan.clear_unused=true;set(0,source,target);
    }else{
        auto middle=static_cast<unsigned>(intermediate_masks[plan.table_index]);
        if(!(config.input_mask&1)&&!(config.output_mask&0xC01U))middle&=~1U;
        if(source==0x1E){
            if(config.output_mask&0x49000U)middle|=0x21;
            if(config.output_mask&0x20U)middle|=0x20;
        }
        set(0,source,middle);
        if(middle==target)plan.count=1;
        else{
            auto expanded=target;
            if(source!=0x1E){
                if(config.output_mask&0x20U)expanded=(expanded&~0x20U)|0xC0U;
                if(config.output_mask&0x1000U)expanded=(expanded&~0x1000U)|0x6000U;
                if(config.output_mask&0x8000U)expanded=(expanded&~0x8000U)|0x30000U;
                if(config.output_mask&0x40000U)expanded=(expanded&~0x40000U)|0x180000U;
            }
            set(1,middle,expanded);
            if(target==expanded)plan.count=2;
            else{plan.count=3;set(2,expanded,target);}
        }
    }
    if(config.input_count==1){plan.groups[0].input=6;plan.groups[0].input_count=p2_upmix_main_count(6);}
    output=plan;return 0;
}
} // namespace dtsx::io

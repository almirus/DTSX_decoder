#pragma once
#include "io/p2_upmix_configuration.hpp"
#include "io/p2_upmix_common.hpp"
#include "io/p2_upmix_matrix_statistics.hpp"
#include "io/p2_upmix_normalization.hpp"
#include "io/p2_upmix_reset.hpp"

namespace dtsx::io {
struct P2UpmixProcessingWorkspace final {
    std::array<std::array<std::int32_t,256>,28> residual{};
    std::array<std::array<std::array<std::int32_t,16>,4>,16> controls{};
    // Shared across groups. Secondary plane1 is written only by group zero.
    std::array<std::array<std::array<std::int32_t,16>,3>,5> levels{};
    std::array<std::int32_t,96> coefficients{};
    std::array<std::int32_t,144> steering{};
    P2UpmixPairStatisticsResult diagnostics;
    P2UpmixNormalizationWorkspace normalization;
    std::array<P2UpmixNormalizationRecord,13> normalization_records{};
};
[[nodiscard]] inline bool p2_upmix_matrix_group(const P2UpmixTopologyGroup& group) noexcept {
    return group.masks.input_count==2||(group.masks.input_count==3&&group.masks.input==7);
}

//3E0D0 group loop, composing6D540/67160 with residual snapshots, phase and
// normalization. All generic pair statistics precede matrix post-controls;
// output mixing precedes all residual mixing/copy-back. Descriptor order stays
// literal, including aliases and records that leave the shared scratch intact.
inline int p2_upmix_process_group(std::int32_t* spectra,unsigned group_index,const P2UpmixCoreConfig& core,
    const P2UpmixConfigurationState& configuration,const P2UpmixStatisticsConfig& statistics,
    P2UpmixHistoryState& history,P2UpmixProcessingWorkspace& work) noexcept {
    const auto& group=configuration.groups[group_index];const auto& first=configuration.groups[0];
    const auto matrix=p2_upmix_matrix_group(group),fixed=group_index==0&&core.input_count==1;
    std::array<unsigned,28> input{},output{};
    for(unsigned i=0;i<group.masks.input_count;++i)input[i]=static_cast<unsigned>(group.input_slots[i]);
    for(unsigned i=0;i<group.masks.output_count;++i)output[i]=static_cast<unsigned>(group.outputs[i].target);
    p2_upmix_apply_group_phase(spectra,first.masks.input_count,first.masks.input,group_index,0,
        input.data(),group.masks.input_count,output.data(),group.masks.output_count);
    for(unsigned c=0;c<group.residual_channel_count;++c)
        std::copy_n(spectra+256*group.residual_channels[c],256,work.residual[c].data());
    if(group.pair_count){
        for(unsigned p=0;p<group.pair_count;++p){
            const auto a=group.pair_sources[p][0],b=group.pair_sources[p][1];auto& pair=history.pairs[group_index][p];
            const auto status=p2_upmix_compute_pair_statistics(pair,statistics,spectra+256*a,spectra+256*a+128,
                spectra+256*b,spectra+256*b+128,work.diagnostics);if(status<0)return status;
            constexpr unsigned mapping[]{2,1,3,4};
            for(unsigned plane=0;plane<4;++plane)work.controls[p][plane]=pair.controls[mapping[plane]];
        }
        if(matrix){
            const P2UpmixMatrixStatisticsConfig config{statistics,configuration.baseline};
            for(unsigned p=0;p<group.pair_count;++p){
                P2UpmixMatrixStatisticsResult result;
                p2_upmix_compute_matrix_statistics(history.matrix,p,config,group_index,core.input_count==1,work.controls[p],result);
                for(unsigned plane=0;plane<5;++plane)if(plane!=1||result.writes_secondary)work.levels[plane][p]=result.levels[plane];
            }
        }
        const auto controls=[&](unsigned pair){return P2UpmixMixControls{work.controls[pair][0].data(),work.controls[pair][2].data(),work.controls[pair][3].data()};};
        auto* gains=work.coefficients.data();const auto* bands=statistics.band_sizes.data();
        for(unsigned o=0;o<group.masks.output_count;++o){
            const auto& record=group.outputs[o];const auto type=record.type;
            if(matrix?(type<4||type>6):type!=1)continue;
            const auto p=record.pair,a=group.pair_sources[p][0],b=group.pair_sources[p][1];const auto control=controls(p);
            const P2UpmixSteeringThresholds bounds{record.bounds[0],record.bounds[1],record.bounds[2],record.bounds[3]};
            if(matrix)p2_upmix_mix_matrix_output(spectra,record.target,a,b,type,bands,
                {control.direction,control.blend,control.diffuse,work.levels[type==4?2:type==5?3:4][p].data()},
                bounds,fixed,gains,work.steering.data());
            else p2_upmix_mix_output(spectra+256*a,spectra+256*b,spectra+256*record.target,bands,control,bounds,gains,gains+16);
        }
        for(unsigned p=0;p<group.residual_pair_count;++p){
            const auto a=group.pair_sources[p][0],b=group.pair_sources[p][1],ra=group.residual_indices[p][0],rb=group.residual_indices[p][1];
            const auto& bounds=group.pair_bounds[p];
            if(matrix)p2_upmix_mix_matrix_residual_pair(spectra+256*a,spectra+256*b,work.residual[ra].data(),work.residual[rb].data(),
                bands,controls(p),work.levels[0][p].data(),{bounds[0],bounds[1],bounds[2],bounds[3]},fixed,gains,gains+32);
            else p2_upmix_mix_residual_pair(spectra+256*a,spectra+256*b,work.residual[ra].data(),work.residual[rb].data(),
                bands,controls(p),bounds[0],bounds[1],gains,gains+32);
        }
        for(unsigned c=0;c<group.copy_count;++c){const auto index=group.copy_channels[c];
            p2_upmix_copy_residual(work.residual[index].data(),spectra+256*group.residual_channels[index]);}
    }
    p2_upmix_apply_group_phase(spectra,first.masks.input_count,first.masks.input,group_index,1,
        input.data(),group.masks.input_count,output.data(),group.masks.output_count);
    const auto count=group.omitted_count?group.normalization_count:0;
    for(unsigned r=0;r<count;++r){const auto& source=group.normalization[r];auto& target=work.normalization_records[r];
        target.target=source.target;target.count=source.count;
        for(unsigned i=0;i<source.count;++i){target.sources[i]=source.sources[i];target.gains[i]=source.gains[i];}}
    p2_upmix_normalize_group(spectra,work.normalization_records.data(),count,history.normalization[group_index],statistics,work.normalization);
    return 0;
}
} // namespace dtsx::io

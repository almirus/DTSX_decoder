#pragma once
#include "dtsx/speaker_mask.hpp"
#include "dtsx/p2_object_metadata.hpp"
#include "io/p2_object_renderer.hpp"
#include <cstddef>

namespace dtsx::io {
struct P2ObjectMatrixLayout final {
    std::uint32_t activity_mask=0;
    bool fallback=false;
};

// 4F9CF..4F9EE samples every fourth entry of F2DA0's quarter-step
// table: those61 values already belong to the P2 metadata gain table.
[[nodiscard]] inline bool p2_decode_object_matrix_coefficient(std::uint8_t code,std::int32_t& gain) noexcept {
    if(code>61)return false;
    gain=static_cast<std::int32_t>(dtsx::p2_mde::gain_q15[code>1?code-1:0]);return true;
}

// 4B310/4B360: matrix metadata uses grouped activity masks, unlike the physical
// panner layout. A failed fallback search can retain the intermediate7 index.
[[nodiscard]] inline bool p2_select_object_matrix(const std::vector<P2ObjectMatrixLayout>& layouts,
    unsigned selector,bool matrix_available,bool waveform_bound,std::uint32_t requested,unsigned& index){
    if(selector>1||!matrix_available||!waveform_bound)return false;
    const auto fullrange=requested&0xffffeff7U;
    for(unsigned i=0;i<layouts.size();++i)
        if((layouts[i].activity_mask&0xffffeff7U)==fullrange){index=i;return true;}
    std::uint32_t physical=0;
    for(const auto bit:dtsx::expand_speaker_activity_mask(requested))physical|=bit;
    const bool sides=(physical&0x1fU)==0x1fU,rears=(physical&0x607U)==0x607U;
    if(sides||rears){
        const bool canonical=(physical&0xfffeffdfU)==(sides?0x1fU:0x607U);
        for(unsigned i=0;i<layouts.size();++i)if((layouts[i].activity_mask&0xffffeff7U)==7){
            index=i;if(layouts[i].fallback||canonical)return true;break;
        }
    }
    for(unsigned i=0;i<layouts.size();++i){const auto& entry=layouts[i];
        const auto mask=entry.activity_mask&0xffffeff7U;
        if(mask==fullrange||(entry.fallback&&entry.activity_mask&&(mask|fullrange)==fullrange)){index=i;return true;}
    }
    return false;
}

// 4F895..4FB77 after matrix selection/coefficient-code expansion. Rows contain
// decoded Q15 coefficients; interaction applies a second, separately rounded product.
[[nodiscard]] inline bool p2_apply_object_matrix_rows(P2ObjectRenderer& renderer,std::uintptr_t id,
    std::uint32_t destination_mask,std::uint32_t source_activity,
    const std::vector<const std::int32_t*>& samples,const std::vector<std::vector<std::int32_t>>& rows,
    std::uint32_t gain_q15,const std::uint32_t* interaction_gain_q23=nullptr){
    const auto speakers=dtsx::expand_speaker_activity_mask(source_activity);
    if(rows.size()!=samples.size())return false;
    for(unsigned waveform=0;waveform<samples.size();++waveform){
        if(renderer.set_samples(id,waveform,samples[waveform])<0)return false;
        unsigned channel=0;
        for(unsigned bit=0;bit<32;++bit){const auto speaker=std::uint32_t{1}<<bit;
            if(!(destination_mask&speaker))continue;
            auto found=std::find(speakers.begin(),speakers.end(),speaker);
            if(found==speakers.end()&&(bit==9||bit==10))found=std::find(speakers.begin(),speakers.end(),speaker>>6);
            std::int32_t gain=0;
            if(found!=speakers.end()){
                const auto column=static_cast<std::size_t>(found-speakers.begin());
                if(column>=rows[waveform].size())return false;
                gain=static_cast<std::int32_t>((static_cast<std::uint64_t>(static_cast<std::uint32_t>(rows[waveform][column]))*gain_q15+0x4000U)>>15);
                if(interaction_gain_q23)
                    gain=static_cast<std::int32_t>((static_cast<std::uint64_t>(static_cast<std::uint32_t>(gain))*(*interaction_gain_q23)+0x400000U)>>23);
            }
            if(renderer.set_waveform_gain(id,waveform,channel++,gain,false)<0)return false;
        }
    }
    return true;
}

[[nodiscard]] inline bool p2_apply_object_matrix_codes(P2ObjectRenderer& renderer,std::uintptr_t id,
    std::uint32_t destination_mask,std::uint32_t source_activity,
    const std::vector<const std::int32_t*>& samples,const std::vector<std::vector<std::uint8_t>>& codes,
    std::uint32_t gain_q15,const std::uint32_t* interaction_gain_q23=nullptr){
    std::vector<std::vector<std::int32_t>> rows;
    for(const auto& code_row:codes){auto& row=rows.emplace_back(code_row.size());
        for(std::size_t i=0;i<row.size();++i)
            if(!p2_decode_object_matrix_coefficient(code_row[i],row[i]))return false;
    }
    return p2_apply_object_matrix_rows(renderer,id,destination_mask,source_activity,samples,rows,gain_q15,interaction_gain_q23);
}
} // namespace dtsx::io

#pragma once
#include "io/p2_object_matrix_update.hpp"

namespace dtsx::io {
struct P2ObjectDirectUpdate final {
    std::uint32_t id=0,source_activity=0;
    unsigned object_type=0;
    bool interaction_enabled=false;
    std::uint8_t chunk_key=0,channel_base=0;
    std::vector<std::uint8_t> waveform_offsets;
    std::vector<std::vector<std::uint8_t>> codes,noncoherent_codes;
    P2ObjectInteractionLimits limits;
};

// 4DCA0/4E460: side/rear aliases work in both directions. The single-bank
// route carries the last gain on a miss; the dual-bank route writes two zeros.
// DAMF can add ceiling destinations, so those renders zero unlisted destinations.
[[nodiscard]] inline bool p2_update_render_object_direct(P2ObjectRenderer& renderer,const P2ObjectMatrixUpdateState& state,
    const P2ObjectDirectUpdate& object,const std::vector<const std::int32_t*>& planes,std::uint32_t presentation_gain_q15,
    bool separate_noncoherent=false,bool explicit_destinations_only=false){
    if(!state.enabled||object.waveform_offsets.empty())return true;
    if(object.chunk_key>=state.chunk_offsets.size())return false;
    const unsigned base=state.chunk_offsets[object.chunk_key]+object.channel_base;
    const auto speakers=dtsx::expand_speaker_activity_mask(object.source_activity);
    const bool normal=state.mode!=2&&state.mode!=3;
    const auto interaction=object.interaction_enabled&&normal
        ?p2_resolve_object_interaction_gain(object.limits,state.interaction,object.id,object.object_type):0x800000U;
    std::int32_t gain=0;
    for(unsigned w=0;w<object.waveform_offsets.size();++w){
        const auto plane=base+object.waveform_offsets[w];
        if(plane>=planes.size()||renderer.set_samples(object.id,w,planes[plane])<0)return false;
        unsigned channel=0;
        for(unsigned bit=0;bit<32;++bit){const auto speaker=std::uint32_t{1}<<bit;
            if(!(state.destination_mask&speaker))continue;
            if(separate_noncoherent||explicit_destinations_only)gain=0;
            auto found=std::find(speakers.begin(),speakers.end(),speaker);
            if(found==speakers.end()){
                const auto alias=bit==9||bit==10?speaker>>6:bit==3||bit==4?speaker<<6:0;
                if(alias)found=std::find(speakers.begin(),speakers.end(),alias);
            }
            if(found!=speakers.end()){
                const auto column=static_cast<std::size_t>(found-speakers.begin());
                std::int32_t coefficient=0;
                if(w>=object.codes.size()||column>=object.codes[w].size()
                    ||!p2_decode_object_matrix_coefficient(object.codes[w][column],coefficient))return false;
                gain=static_cast<std::int32_t>((static_cast<std::uint64_t>(coefficient)*presentation_gain_q15+0x4000U)>>15);
                if(object.interaction_enabled&&normal)
                    gain=static_cast<std::int32_t>((static_cast<std::uint64_t>(static_cast<std::uint32_t>(gain))*interaction+0x400000U)>>23);
            }
            if(renderer.set_waveform_gain(object.id,w,channel,gain,false)<0)return false;
            if(separate_noncoherent){
                std::int32_t noncoherent=0;
                if(found!=speakers.end()){
                    const auto column=static_cast<std::size_t>(found-speakers.begin());
                    std::int32_t coefficient=0;
                    if(w>=object.noncoherent_codes.size()||column>=object.noncoherent_codes[w].size()
                        ||!p2_decode_object_matrix_coefficient(object.noncoherent_codes[w][column],coefficient))return false;
                    noncoherent=static_cast<std::int32_t>((static_cast<std::uint64_t>(coefficient)*presentation_gain_q15+0x4000U)>>15);
                    if(object.interaction_enabled&&normal)
                        noncoherent=static_cast<std::int32_t>((static_cast<std::uint64_t>(static_cast<std::uint32_t>(noncoherent))*interaction+0x400000U)>>23);
                }
                if(renderer.set_waveform_gain(object.id,w,channel,noncoherent,true)<0)return false;
            }else if(!normal&&renderer.set_waveform_gain(object.id,w,channel,0,true)<0)return false;
            ++channel;
        }
    }
    return true;
}
} // namespace dtsx::io

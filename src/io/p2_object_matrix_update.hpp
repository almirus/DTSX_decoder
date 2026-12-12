#pragma once
#include "io/p2_object_matrix.hpp"
#include "io/p2_object_interaction.hpp"

namespace dtsx::io {
// Decoded fields consumed by 4F510; p2_object_matrix_metadata.hpp bridges parsed F1.
struct P2ObjectMatrixUpdate final {
    std::uint32_t id=0;
    unsigned selector=0,object_type=0;
    bool matrix_available=false,waveform_bound=false,interaction_enabled=false;
    std::uint8_t chunk_key=0,channel_base=0;
    std::vector<std::uint8_t> waveform_offsets;
    std::vector<P2ObjectMatrixLayout> layouts;
    std::vector<std::vector<std::vector<std::uint8_t>>> codes;
    P2ObjectInteractionLimits limits;
};
struct P2ObjectMatrixUpdateState final {
    bool enabled=false;
    unsigned mode=0;
    std::uint32_t destination_mask=0,registered_objects=0;
    std::vector<std::uint8_t> chunk_offsets;
    P2ObjectInteractionState interaction;
};

// 4F510. A missing matrix removes the registration; a later binding/gain error
// retains it and all preceding setter writes. Disabled updates leave it untouched.
[[nodiscard]] inline bool p2_update_render_object_matrix(P2ObjectRenderer& renderer,P2ObjectMatrixUpdateState& state,
    const P2ObjectMatrixUpdate& object,const std::vector<const std::int32_t*>& planes,
    std::uint32_t gain_q15,std::uint32_t requested_activity){
    if(!state.enabled)return true;
    unsigned selected=0;
    if(!p2_select_object_matrix(object.layouts,object.selector,object.matrix_available,object.waveform_bound,requested_activity,selected)){
        if(renderer.unregister_object(object.id)<0)return false;--state.registered_objects;return true;
    }
    if(object.waveform_offsets.empty())return true;
    if(selected>=object.codes.size()||object.chunk_key>=state.chunk_offsets.size())return false;
    const unsigned base=state.chunk_offsets[object.chunk_key]+object.channel_base;
    std::vector<const std::int32_t*> samples;
    for(const auto offset:object.waveform_offsets){
        if(base+offset>=planes.size())return false;samples.push_back(planes[base+offset]);
    }
    const auto interaction=p2_resolve_object_interaction_gain(object.limits,state.interaction,object.id,object.object_type);
    return p2_apply_object_matrix_codes(renderer,object.id,state.destination_mask,object.layouts[selected].activity_mask,
        samples,object.codes[selected],gain_q15,object.interaction_enabled&&state.mode!=4?&interaction:nullptr);
}
} // namespace dtsx::io

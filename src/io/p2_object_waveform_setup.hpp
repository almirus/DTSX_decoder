#pragma once
#include "io/p2_object_presentation.hpp"
#include "dtsx/object_waveform_map.hpp"

namespace dtsx::io {
// 4C5B0: stop as soon as spatial reversal is required; later null records
// are not visited. A failed visited record retains the cleared flag.
[[nodiscard]] inline bool p2_object_requires_spatial_reverse(const std::vector<P2ObjectRenderPacket*>& packets,bool& required){
    if(packets.size()>32)return false;
    required=false;
    for(const auto* packet:packets){
        if(!packet)return false;
        const auto selector=static_cast<std::uint8_t>(packet->registration.selector);
        if(selector<1||selector>3){required=true;break;}
    }
    return true;
}

// 4C610: keyed waveform bases publish before lookup; earlier waveform bindings
// survive a later miss. Decoder slots use the existing native interval search.
[[nodiscard]] inline bool p2_bind_object_render_waveforms(const std::vector<P2ObjectRenderPacket*>& packets,
    const std::vector<dtsx::DecodedWaveformSlot>& slots,
    const std::vector<const std::vector<const std::int32_t*>*>& buffers,
    const std::vector<std::uint8_t>& waveform_bases,P2ObjectMatrixUpdateState& state){
    if(packets.size()>32)return false;
    state.chunk_offsets=waveform_bases;
    for(auto* packet:packets){
        if(!packet)return false;
        const auto key=packet->waveform_id;
        std::vector<dtsx::ObjectWaveformMapping> mapping;
        if(!dtsx::map_objects_to_decoded_waveforms({{packet->registration.id,key}},slots,mapping))return false;
        const auto slot=mapping[0].decoder_slot;
        if(slot>=buffers.size()||!buffers[slot])return false;
        packet->planes=*buffers[slot];
        // The earlier renderer views call native byte68 chunk_key; it is this waveform ID.
        packet->spatial.chunk_key=key;packet->direct.chunk_key=key;packet->matrix.chunk_key=key;
    }
    return true;
}
} // namespace dtsx::io

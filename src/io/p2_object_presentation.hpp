#pragma once
#include "io/p2_object_registration.hpp"
#include "io/p2_object_spatial_update.hpp"
#include "io/p2_object_direct_update.hpp"

namespace dtsx::io {
struct P2ObjectRenderPacket final {
    P2ObjectRenderRegistration registration;
    P2ObjectSpatialUpdate spatial;
    P2ObjectDirectUpdate direct;
    P2ObjectMatrixUpdate matrix;
    std::vector<const std::int32_t*> planes;
    std::uint8_t waveform_id=0;
    unsigned gain_code=61,alternate_gain_code=23;
    std::uint32_t matrix_activity=0;
    bool alternate_gain_present=false;
};
struct P2ObjectPresentationState final {
    P2ObjectMatrixUpdateState update;
    bool initialized=false,configured=false,use_object_gain=false;
    std::uint32_t blocks=0;
    std::array<std::uint32_t,32> direct_masks{};
};

// 4C6F0. A cache hit ignores new block/capacity arguments. Reconfiguration
// destroys renderer history, but retains outer direct masks/count/block parity.
[[nodiscard]] inline bool p2_prepare_object_presentation(P2ObjectRenderer& renderer,P2ObjectPresentationState& state,
    std::uint32_t destination_mask,unsigned maximum_samples,unsigned object_capacity,unsigned waveform_capacity,
    bool reverse_spatial){
    if(!state.initialized)return false;
    if(state.configured&&state.update.destination_mask==destination_mask)return true;
    renderer={};state.configured=false;state.update.destination_mask=destination_mask;
    const P2ChannelLayout layout{0x10000,destination_mask};
    const auto sources=state.update.mode==0||(state.update.mode==2&&reverse_spatial)?waveform_capacity*8U:0;
    if(sources){
        if(renderer.prepare(layout,object_capacity,waveform_capacity,sources,sources,maximum_samples,24,15)<0)return false;
    }else{
        if(!object_capacity||!layout.valid())return false;
        auto& gains=renderer.renderer.gains;gains.positions.resize(layout.channel_count());
        for(unsigned channel=0;channel<layout.channel_count();++channel){unsigned label=0;
            if(layout.label_at(channel,label)<0)return false;
            if(P2ExplicitChannelLayout::is_lfe(label))continue;
            P2SourcePosition polar{10,{}},cart;
            if(layout.polar_position(channel,polar.coordinates)<0||p2_convert_source_position(polar,cart)<0)return false;
            gains.positions[channel]=cart.coordinates;gains.fullrange.push_back(channel);
        }
        if(renderer.renderer.mixer.prepare(layout.channel_count(),waveform_capacity,maximum_samples,24,15)<0)return false;
        renderer.object_capacity=object_capacity;
    }
    state.configured=true;return true;
}

// 7A7F0 selector1/3, including the alternate minimum code23.
inline std::uint32_t p2_object_presentation_gain(unsigned code,bool alternate) noexcept {
    const auto index=alternate?(code<=22?22:code-1):(code<2?0:code-1);
    return dtsx::p2_mde::gain_q15[(std::min)(index,60U)];
}

// 4C830 /4CBC0 after layout preparation. Both render in place; the alternate
// path subtracts objects and routes selector1 through the dual-bank updater.
[[nodiscard]] inline bool p2_render_object_presentation(P2ObjectRenderer& renderer,P2ObjectPresentationState& state,
    const std::vector<const P2ObjectRenderPacket*>& packets,unsigned samples,std::int32_t* const* pcm,
    std::uint32_t presentation_gain_q15,bool alternate,bool& rendered,bool explicit_destinations_only=false){
    const auto mode=state.update.mode;
    if(!state.initialized||(alternate?(mode<2||mode>4):(mode!=0&&mode!=1&&mode!=5)))return false;
    rendered=false;
    if(packets.size()>32)return false;
    if(packets.empty()){renderer.unregister_all();return true;}
    if(!pcm)return false;
    if(state.update.enabled){
        if(!state.configured)return false;
        std::array<const P2ObjectRenderRegistration*,32> active{};
        for(std::size_t i=0;i<packets.size();++i)if(packets[i])active[i]=&packets[i]->registration;
        if(!p2_prune_render_objects(renderer,active.data(),packets.size()))return false;
        state.update.registered_objects=0;
        for(std::size_t i=0;i<packets.size();++i){
            if(!packets[i])return false;const auto& packet=*packets[i];const auto& registration=packet.registration;
            if(!p2_register_render_object(renderer,registration,mode,state.direct_masks[i]))return false;
            ++state.update.registered_objects;
            std::uint32_t gain=presentation_gain_q15;
            if(alternate||state.use_object_gain){
                gain=p2_object_presentation_gain(state.use_object_gain&&packet.alternate_gain_present
                    ?packet.alternate_gain_code:packet.gain_code,state.use_object_gain&&packet.alternate_gain_present);
                if(!alternate)gain=static_cast<std::uint32_t>((static_cast<std::uint64_t>(gain)*presentation_gain_q15+0x4000U)>>15);
            }
            const auto selector=registration.selector;
            bool success=true;
            if((!alternate&&mode==5)||(alternate&&mode==4)){
                if(selector<=3)success=packet.matrix.id==registration.id&&p2_update_render_object_matrix(renderer,state.update,packet.matrix,packet.planes,gain,
                    alternate?packet.matrix_activity:dtsx::speaker_mask_to_activity_mask(state.update.destination_mask));
            }else if(selector==0||(!alternate&&selector==1)){
                success=packet.spatial.id==registration.id&&p2_update_render_object_spatial(renderer,state.update,packet.spatial,packet.planes,gain,state.direct_masks[i]);
            }else if(selector==1||selector==2||selector==3){
                success=packet.direct.id==registration.id&&p2_update_render_object_direct(renderer,state.update,packet.direct,packet.planes,gain,selector!=3,explicit_destinations_only);
            }
            if(!success){
                if(renderer.unregister_object(registration.id)<0)return false;
                --state.update.registered_objects;return false;
            }
        }
    }
    if(!state.update.registered_objects)return true;
    if(renderer.renderer.mixer.set_block_samples(samples)<0)return false;
    if(renderer.renderer.mixer.set_smoothing_factor(mode==(alternate?2U:0U)?36:492)<0)return false;
    renderer.renderer.mixer.snap_gain=(state.blocks&1U)!=0;++state.blocks;
    std::vector<const std::int32_t*> bed;
    for(unsigned channel=0;channel<renderer.renderer.mixer.channels;++channel)bed.push_back(pcm[channel]);
    if(renderer.render(bed.data(),pcm,0,alternate?1:0)<0)return false;
    rendered=true;return true;
}
} // namespace dtsx::io

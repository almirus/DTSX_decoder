#pragma once
#include "io/p2_object_matrix_update.hpp"

namespace dtsx::io {
struct P2ObjectSpatialUpdate final {
    struct Source final {
        std::int32_t azimuth=0,elevation=0,radius=64;
        unsigned gain_code=61;
        std::int32_t width=0,height=0,roll=0;
    };
    struct Waveform final {std::uint8_t offset=0;std::vector<Source> sources;};
    std::uint32_t id=0,extended_sources=0,gain_q15=32768;
    std::uint64_t snap_sources=0;
    unsigned object_type=0,snap_degrees=0,preserve_separation=0,point_noncoherent=0,extended_bank=0;
    bool interaction_enabled=false;
    std::uint8_t chunk_key=0,channel_base=0;
    std::vector<Waveform> waveforms;
    P2ObjectInteractionLimits limits;
};

// 4EE00: source masks use the concatenated metadata list, while point and
// extended setter indices independently restart at each waveform.
[[nodiscard]] inline bool p2_update_render_object_spatial(P2ObjectRenderer& renderer,const P2ObjectMatrixUpdateState& state,
    const P2ObjectSpatialUpdate& object,const std::vector<const std::int32_t*>& planes,
    std::uint32_t presentation_gain_q15,std::uint32_t direct_mask){
    if(object.waveforms.empty())return true;
    if(object.chunk_key>=state.chunk_offsets.size())return false;
    const unsigned base=state.chunk_offsets[object.chunk_key]+object.channel_base;
    const auto shifted=[](std::int32_t value,unsigned bits){return static_cast<std::int32_t>(static_cast<std::uint32_t>(value)<<bits);};
    const bool interactive=object.interaction_enabled&&state.mode!=2&&state.mode!=3;
    const auto interaction=interactive?p2_resolve_object_interaction_gain(object.limits,state.interaction,object.id,object.object_type):0x800000U;
    unsigned source_index=0;
    for(unsigned w=0;w<object.waveforms.size();++w){const auto& waveform=object.waveforms[w];
        if(base+waveform.offset>=planes.size()||renderer.set_samples(object.id,w,planes[base+waveform.offset])<0)return false;
        unsigned point=0,extended=0;
        for(const auto& source:waveform.sources){const unsigned current=source_index++;
            if(!state.enabled||(direct_mask&(1U<<(current&31U))))continue;
            const bool ext=(object.extended_sources&(1U<<(current&31U)))!=0;
            const auto index=ext?extended:point;
            const auto set=[&](P2ObjectRenderer::SourceParameter parameter,std::int32_t value){
                return renderer.set_source_parameter(object.id,w,index,ext,parameter,value)>=0;
            };
            // Native deliberately ignores this setter's error before coordinates.
            if(ext)(void)set(P2ObjectRenderer::SourceParameter::Noncoherent,static_cast<std::int32_t>(object.extended_bank));
            const P2SourcePosition position{10,{shifted(source.azimuth,21),shifted(source.elevation,21),source.radius==1?0:shifted(source.radius,24)}};
            if(renderer.set_source_position(object.id,w,index,ext,&position)<0)return false;
            if(!source.gain_code||source.gain_code>61)return false;
            const auto coefficient=dtsx::p2_mde::gain_q15[source.gain_code-1];
            const auto combined=(coefficient*object.gain_q15+0x4000U)>>15;
            auto gain=static_cast<std::uint32_t>((static_cast<std::uint64_t>(combined)*presentation_gain_q15+0x4000U)>>15);
            if(interactive)gain=static_cast<std::uint32_t>((static_cast<std::uint64_t>(gain)*interaction+0x400000U)>>23);
            if(!set(P2ObjectRenderer::SourceParameter::Gain,static_cast<std::int32_t>(gain)))return false;
            if(ext){
                if(!set(P2ObjectRenderer::SourceParameter::Width,shifted(source.width,22))
                    ||!set(P2ObjectRenderer::SourceParameter::Height,shifted(source.height,22))
                    ||!set(P2ObjectRenderer::SourceParameter::Roll,shifted(source.roll,22))
                    ||!set(P2ObjectRenderer::SourceParameter::Normalization,1)
                    ||!set(P2ObjectRenderer::SourceParameter::PreserveSeparation,static_cast<std::int32_t>(object.preserve_separation)))return false;
                ++extended;
            }else{
                const auto snap=(object.snap_sources&(std::uint64_t{1}<<(current&63U)))?shifted(static_cast<std::int32_t>(object.snap_degrees),22):0;
                if(!set(P2ObjectRenderer::SourceParameter::SnapTolerance,snap)
                    ||!set(P2ObjectRenderer::SourceParameter::PreserveSeparation,static_cast<std::int32_t>(object.preserve_separation))
                    ||!set(P2ObjectRenderer::SourceParameter::Noncoherent,static_cast<std::int32_t>(object.point_noncoherent))
                    ||!set(P2ObjectRenderer::SourceParameter::Normalization,1))return false;
                ++point;
            }
        }
    }
    return true;
}
} // namespace dtsx::io

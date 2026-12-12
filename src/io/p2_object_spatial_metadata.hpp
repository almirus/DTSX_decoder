#pragma once
#include "dtsx/object_metadata_block.hpp"
#include "io/p2_object_registration.hpp"
#include "io/p2_object_spatial_update.hpp"
#include <utility>

namespace dtsx::io {
// 45B30/45E40 compact fields consumed by 4D930/4EE00.
[[nodiscard]] inline bool p2_make_spatial_object_metadata(const ObjectMetadataBlock& block,
    P2ObjectRenderRegistration& registration,P2ObjectSpatialUpdate& spatial){
    const auto& preamble=block.preamble;
    const auto& header=block.spatial_header;
    if(!block.metadata_present||!block.body_parsed||!block.object_id_available||!block.waveform_id_available
        ||(block.inter_object_metadata_present&&!block.interaction.parsed)
        ||preamble.metadata_mode>1||!preamble.waveform_count
        ||preamble.waveform_count>16||block.waveform_channel_base_offset>255||header.gain_code>61
        ||header.gain_exponent>3||preamble.point_source_count_by_waveform.size()!=preamble.waveform_count
        ||block.waveform_channel_offsets.size()!=preamble.waveform_count||block.points.size()>32)return false;
    P2ObjectRenderRegistration next_registration;
    P2ObjectSpatialUpdate next_spatial;
    next_registration.id=next_spatial.id=block.object_id;
    next_registration.selector=preamble.metadata_mode;
    next_registration.positions_present=block.positions_present;
    next_registration.sources_per_waveform=preamble.point_source_count_by_waveform;
    next_spatial.chunk_key=block.waveform_id;
    next_spatial.channel_base=static_cast<std::uint8_t>(block.waveform_channel_base_offset);
    next_spatial.object_type=block.spatial_group;
    next_spatial.interaction_enabled=block.inter_object_metadata_present;
    next_spatial.limits={block.interaction.boost,block.interaction.attenuation,block.interaction.present,
        block.interaction.alternate_boost,block.interaction.alternate_attenuation};
    next_spatial.gain_q15=header.gain_code<2?0:dtsx::p2_mde::gain_q15[header.gain_code-1]<<header.gain_exponent;
    next_spatial.snap_degrees=header.snap_tolerance_degrees;
    next_spatial.preserve_separation=header.flag_at_632;
    next_spatial.point_noncoherent=header.flag_at_660;
    next_spatial.extended_bank=header.flag_at_664;
    unsigned source=0;
    for(unsigned w=0;w<preamble.waveform_count;++w){
        P2ObjectSpatialUpdate::Waveform waveform;
        waveform.offset=block.waveform_channel_offsets[w];
        for(unsigned i=0;i<preamble.point_source_count_by_waveform[w];++i,++source){
            if(source>=block.points.size())return false;
            const auto& point=block.points[source];
            if(point.waveform_index!=w||point.point_source_index!=source||point.gain_code>61||point.source_type>3)return false;
            const auto bit=std::uint32_t{1}<<source;
            if(point.coherent_rendering)next_registration.active_positions|=bit;
            if(point.extended)next_registration.extended_sources|=bit;
            if(point.snap_to_nearest_speaker)next_spatial.snap_sources|=std::uint64_t{1}<<source;
            // Windows shifts a DWORD then sign-extends, including wrap at source16.
            const auto type=static_cast<std::uint32_t>(point.source_type)<<((2*source)&31U);
            next_registration.position_types|=(type&0x80000000U)?0xffffffff00000000ULL|type:type;
            next_registration.radius_codes.push_back(point.distance_code);
            waveform.sources.push_back({point.azimuth_code,point.elevation_code,static_cast<std::int32_t>(point.distance_code),
                point.gain_code,static_cast<std::int32_t>(point.width_degrees),static_cast<std::int32_t>(point.height_degrees),point.rotation_degrees});
        }
        next_spatial.waveforms.push_back(std::move(waveform));
    }
    if(source!=block.points.size())return false;
    next_spatial.extended_sources=next_registration.extended_sources;
    registration=std::move(next_registration);spatial=std::move(next_spatial);return true;
}
} // namespace dtsx::io

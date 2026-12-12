#pragma once

#include "bitstream/dtsx_bitstream.hpp"
#include "dtsx/object_metadata_header.hpp"
#include "dtsx/object_metadata_updates.hpp"

#include <cstdint>
#include <optional>
#include <vector>

namespace dtsx {

struct AlternativeRenderSet final {
    std::uint32_t speaker_activity_mask = 0;
    bool subset_allowed = false;
    std::vector<std::vector<std::uint8_t>> waveform_gain_codes;
};

struct ObjectInteractionMetadata final {
    bool parsed = false;
    bool present = false;
    std::uint32_t boost = 0;
    std::uint32_t attenuation = 0;
    std::uint32_t value_at_810 = 0;
    std::uint32_t value_at_814 = 0;
    std::uint32_t alternate_boost = 0;
    std::uint32_t alternate_attenuation = 0;
};

struct ObjectPresentationContext final {
    std::uint32_t speaker_activity_mask = 0;
    std::uint32_t reference_speaker_activity_mask = 0;
    std::uint8_t render_gain_code = 61;
    std::uint8_t alternative_render_gain_code = 61;
    bool alternative_render_gain_present = false;
};

struct ObjectMetadataBlock final {
    // Native binding+30 owns these fields independently of the current object body.
    std::optional<ObjectPresentationContext> presentation;
    bool metadata_present = false;
    bool object_id_available = false;
    std::uint32_t object_id = 0;
    std::uint32_t waveform_channel_base_offset = 0;
    bool waveform_id_available = false;
    std::uint8_t waveform_id = 0;
    std::vector<std::uint8_t> waveform_channel_offsets;
    ObjectMetadataPreamble preamble;
    bool group_assignment_present = false;
    std::uint8_t group_assignment = 0;
    bool group_assignment_coherent = false;
    bool spatial_group_present = false;
    std::uint8_t spatial_group = 15;
    bool inter_object_metadata_present = false;
    bool flag_at_580 = false;
    bool positions_present = false;
    ObjectInteractionMetadata interaction;
    ObjectSpatialHeader spatial_header;
    std::vector<PointSourceMetadata> points;
    std::vector<WaveformMetadataUpdate> updates;
    ModeThreeMetadata mode_three;
    bool alternative_rendering_present = false;
    std::uint8_t alternative_speaker_mask_bits = 0;
    std::vector<AlternativeRenderSet> alternative_render_sets;
    bool body_parsed = false;
};

[[nodiscard]] bool unpack_object_metadata_bodies(
    bitstream::Cursor& source,
    bool object_groups_present,
    std::uint8_t update_value_count,
    bool sequential_waveform_offsets,
    std::uint8_t waveform_offset_bits,
    std::vector<ObjectMetadataBlock>& blocks,
    bool positions_flag_present = false,
    std::uint8_t sequential_waveform_count = 16,
    bool retained_headers = false);

// Native permits cross-element bodies; this boundary gates only the optional tail.
[[nodiscard]] bool unpack_object_interaction_metadata(
    bitstream::Cursor& source, std::vector<ObjectMetadataBlock>& blocks,
    std::uint32_t interaction_tail_boundary = 0U);

} // namespace dtsx

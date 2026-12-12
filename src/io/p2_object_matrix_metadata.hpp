#pragma once
#include "dtsx/object_metadata_block.hpp"
#include "io/p2_object_matrix_update.hpp"
#include <utility>

namespace dtsx::io {
// 46850's per-layout banks and flags are consumed by 4B360/4F510.
[[nodiscard]] inline bool p2_make_matrix_object_metadata(const ObjectMetadataBlock& block,
    bool binding_available, P2ObjectMatrixUpdate& matrix) {
    if (!block.body_parsed || !block.object_id_available || block.preamble.metadata_mode > 3U
        || block.waveform_channel_base_offset > 255U || block.preamble.waveform_count > 16U
        || block.waveform_channel_offsets.size() != block.preamble.waveform_count
        || (block.inter_object_metadata_present && !block.interaction.parsed)) return false;
    P2ObjectMatrixUpdate next;
    next.id = block.object_id;
    next.selector = block.preamble.metadata_mode;
    next.object_type = block.spatial_group;
    next.matrix_available = block.alternative_rendering_present;
    next.waveform_bound = binding_available;
    next.interaction_enabled = block.inter_object_metadata_present;
    next.chunk_key = block.waveform_id;
    next.channel_base = static_cast<std::uint8_t>(block.waveform_channel_base_offset);
    next.waveform_offsets = block.waveform_channel_offsets;
    next.limits = {block.interaction.boost, block.interaction.attenuation, block.interaction.present,
        block.interaction.alternate_boost, block.interaction.alternate_attenuation};
    if (next.matrix_available) {
        if (block.alternative_render_sets.size() > 4U) return false;
        for (const auto& layout : block.alternative_render_sets) {
            if (layout.waveform_gain_codes.size() != block.preamble.waveform_count) return false;
            const auto columns = dtsx::expand_speaker_activity_mask(layout.speaker_activity_mask).size();
            for (const auto& row : layout.waveform_gain_codes) if (row.size() != columns) return false;
            next.layouts.push_back({layout.speaker_activity_mask, layout.subset_allowed});
            next.codes.push_back(layout.waveform_gain_codes);
        }
    }
    matrix = std::move(next);
    return true;
}
} // namespace dtsx::io

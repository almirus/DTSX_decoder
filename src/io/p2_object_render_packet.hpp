#pragma once
#include "io/p2_object_presentation.hpp"
#include "io/p2_object_spatial_metadata.hpp"
#include "io/p2_object_direct_metadata.hpp"
#include "io/p2_object_matrix_metadata.hpp"

namespace dtsx::io {
// Bridge parsed F1 fields into the existing forward/reverse presentation pipeline.
[[nodiscard]] inline bool p2_make_object_render_packet(const ObjectMetadataBlock& block,
    unsigned mode, bool binding_available,
    P2ObjectRenderPacket& packet) {
    if (!block.presentation || mode > 5U || !block.object_id_available || !block.waveform_id_available
        || !block.body_parsed || block.preamble.metadata_mode > 3U) return false;
    P2ObjectRenderPacket next;
    const auto& presentation = *block.presentation;
    next.waveform_id = block.waveform_id;
    next.matrix_activity = presentation.reference_speaker_activity_mask;
    next.gain_code = presentation.render_gain_code;
    next.alternate_gain_present = presentation.alternative_render_gain_present;
    next.alternate_gain_code = presentation.alternative_render_gain_code;
    if (!p2_make_matrix_object_metadata(block, binding_available, next.matrix)) return false;
    const auto selector = block.preamble.metadata_mode;
    if (selector <= 1U) {
        if (!p2_make_spatial_object_metadata(block, next.registration, next.spatial)) return false;
    } else {
        next.registration.id = block.object_id;
        next.registration.selector = selector;
        next.registration.positions_present = block.positions_present;
        next.registration.sources_per_waveform.assign(block.preamble.waveform_count, 0U);
    }
    if ((mode < 4U && selector >= 2U) || ((mode == 2U || mode == 3U) && selector == 1U)) {
        if (!p2_make_direct_object_metadata(block, presentation.speaker_activity_mask, next.direct)) return false;
    }
    packet = std::move(next);
    return true;
}
} // namespace dtsx::io

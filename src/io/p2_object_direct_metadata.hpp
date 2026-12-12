#pragma once
#include "dtsx/object_metadata_block.hpp"
#include "io/p2_object_direct_update.hpp"
#include <utility>

namespace dtsx::io {
// 45E40 supplies sparse mode1/2 or selected-channel mode3 banks to 4DCA0/4E460.
[[nodiscard]] inline bool p2_make_direct_object_metadata(const ObjectMetadataBlock& block,
    std::uint32_t source_activity, P2ObjectDirectUpdate& direct) {
    const auto count = block.preamble.waveform_count;
    const auto columns = dtsx::expand_speaker_activity_mask(source_activity).size();
    if (!block.metadata_present || !block.body_parsed || !block.object_id_available
        || !block.waveform_id_available || block.waveform_channel_base_offset > 255U
        || block.preamble.metadata_mode < 1U || block.preamble.metadata_mode > 3U
        || !count || count > 16U || block.waveform_channel_offsets.size() != count
        || (block.preamble.metadata_mode < 3U && block.updates.size() != count)
        || (block.preamble.metadata_mode == 3U && columns && block.mode_three.waveforms.size() != count)
        || (block.inter_object_metadata_present && !block.interaction.parsed)) return false;
    P2ObjectDirectUpdate next;
    next.id = block.object_id;
    next.source_activity = source_activity;
    next.object_type = block.spatial_group;
    next.interaction_enabled = block.inter_object_metadata_present;
    next.chunk_key = block.waveform_id;
    next.channel_base = static_cast<std::uint8_t>(block.waveform_channel_base_offset);
    next.waveform_offsets = block.waveform_channel_offsets;
    next.limits = {block.interaction.boost, block.interaction.attenuation, block.interaction.present,
        block.interaction.alternate_boost, block.interaction.alternate_attenuation};
    next.codes.assign(count, std::vector<std::uint8_t>(columns));
    next.noncoherent_codes = next.codes;
    for (unsigned w = 0; w < count; ++w) {
        if (block.preamble.metadata_mode == 3U) {
            if (!columns) continue;
            const auto& values = block.mode_three.waveforms[w].values;
            if (values.size() != columns) return false;
            for (const auto code : values) if (code > 61U) return false;
            next.codes[w] = values;
            continue;
        }
        const auto& update = block.updates[w];
        for (unsigned bank = 0; bank < 2; ++bank) {
            if (!(bank ? update.second_set_present : update.first_set_present)) continue;
            const auto& values = bank ? update.second_values : update.first_values;
            auto& codes = bank ? next.noncoherent_codes[w] : next.codes[w];
            for (const auto& value : values) {
                if (value.index >= columns || value.value > 61U) return false;
                codes[value.index] = value.value;
            }
        }
    }
    direct = std::move(next);
    return true;
}
} // namespace dtsx::io

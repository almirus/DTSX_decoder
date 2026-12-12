#include "dtsx/object_metadata_block.hpp"

namespace dtsx {

bool unpack_object_metadata_bodies(
    bitstream::Cursor& source,
    bool object_groups_present,
    std::uint8_t update_value_count,
    bool sequential_waveform_offsets,
    std::uint8_t waveform_offset_bits,
    std::vector<ObjectMetadataBlock>& blocks,
    bool positions_flag_present,
    std::uint8_t sequential_waveform_count,
    bool retained_headers) {
    if (sequential_waveform_offsets && sequential_waveform_count > 16U) return false;
    for (ObjectMetadataBlock& block : blocks) {
        if (!block.metadata_present) {
            continue;
        }

        const std::uint8_t mode = block.preamble.metadata_mode;
        if (!retained_headers) {
            (void)object_groups_present;
            block.spatial_group_present =
                source.extract_unsigned(1U) != 0U;
            block.spatial_group = block.spatial_group_present
                ? static_cast<std::uint8_t>(source.extract_unsigned(4U))
                : static_cast<std::uint8_t>(15U);

            block.inter_object_metadata_present =
                source.extract_unsigned(1U) != 0U;
            block.flag_at_580 =
                source.extract_unsigned(1U) != 0U;

            block.waveform_channel_offsets.assign(
                block.preamble.waveform_count, 0U);
            if (sequential_waveform_offsets) {
                for (std::uint32_t waveform = 0;
                     waveform < block.preamble.waveform_count && waveform < sequential_waveform_count;
                     ++waveform) {
                    block.waveform_channel_offsets[waveform] =
                        static_cast<std::uint8_t>(waveform);
                }
            } else {
                for (std::uint32_t waveform = 1;
                     waveform < block.preamble.waveform_count;
                     ++waveform) {
                    block.waveform_channel_offsets[waveform] =
                        static_cast<std::uint8_t>(
                            source.extract_unsigned(
                                waveform_offset_bits)
                            + 1U);
                }
            }

            // Windows45E40: mode1 implies positions; descriptor+30 gates the bit otherwise.
            block.positions_present = mode == 1U
                || (positions_flag_present && source.extract_unsigned(1U) != 0U);
            if (mode <= 1U) {
                block.spatial_header = unpack_object_spatial_header(source, block.preamble);
            }
        }
        if (mode <= 1U) {
            // 6548 folds opaque extents to width-only geometry for the next retained body.
            if (retained_headers && block.spatial_header.parser_config.extent_mode > 3U) {
                block.spatial_header.parser_config.extent_mode = 1U;
            }
            if (block.spatial_header.gain_code > 61U) {
                return false;
            }
            if (!unpack_spatial_metadata(
                    source, block.spatial_header.parser_config, block.points)) {
                return false;
            }
        }

        if (mode == 1U || mode == 2U) {
            block.updates = unpack_waveform_metadata_updates(
                source, block.preamble.waveform_count, update_value_count);
        } else if (mode == 3U) {
            block.mode_three = unpack_mode_three_metadata(
                source, block.preamble.waveform_count, update_value_count);
        }
        block.body_parsed = true;
    }
    return source.valid();
}

bool unpack_object_interaction_metadata(
    bitstream::Cursor& source, std::vector<ObjectMetadataBlock>& blocks,
    std::uint32_t interaction_tail_boundary) {
    for (auto& block : blocks) {
        block.interaction = {};
        block.interaction.boost = block.inter_object_metadata_present ? 6U : 0U;
    }
    const bool extension_present = source.remaining_bits() > interaction_tail_boundary
        && source.extract_unsigned(1U) != 0U;
    constexpr std::uint32_t attenuation[] = {0,3,6,9,12,20,30,200};
    constexpr std::uint32_t position[] = {0,15,30,45,60,90,120,180};
    bool alternate_found = false;
    std::uint32_t alternate_boost = 6, alternate_attenuation = 0;
    for (auto& block : blocks) {
        if (!extension_present) break;
        if (!block.inter_object_metadata_present) continue;
        auto& limits = block.interaction;
        limits.present = source.extract_unsigned(1U) != 0U;
        if (!limits.present) continue;
        const auto boost_code = source.extract_unsigned(2U);
        limits.boost = boost_code == 0U ? 0U : 3U << (boost_code - 1U);
        limits.attenuation = attenuation[source.extract_unsigned(3U)];
        if (block.preamble.metadata_mode < 2U) {
            limits.value_at_810 = position[source.extract_unsigned(3U)];
            limits.value_at_814 = position[source.extract_unsigned(3U)];
        }
        if (!alternate_found && block.spatial_group == 2U) {
            alternate_found = true;
            alternate_boost = limits.boost;
            alternate_attenuation = limits.attenuation;
        }
        limits.alternate_boost = alternate_boost;
        limits.alternate_attenuation = alternate_attenuation;
    }
    if (!source.valid()) return false;
    for (auto& block : blocks) block.interaction.parsed = true;
    return true;
}

} // namespace dtsx

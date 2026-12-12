#include "render/object_audio_renderer.hpp"

#include "dtsx/object_waveform_map.hpp"
#include "dtsx/speaker_mask.hpp"
#include "render/object_gain.hpp"
#include "render/object_mixer.hpp"
#include "io/p2_object_render_packet.hpp"
#include "io/p2_object_selection.hpp"
#include "io/p2_object_waveform_setup.hpp"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>
#include <string_view>
#include <utility>

namespace dtsx_decode {
namespace {

bool bound_f1_objects(const DecodedObjectAudioFrame& frame) {
    return std::all_of(frame.objects.begin(), frame.objects.end(), [](const auto& object) {
        return object.presentation && object.object_id_available && object.waveform_id_available;
    });
}

dtsx::ObjectPresentationContext object_presentation_context(
    const DecodedObjectAudioFrame& frame, const dtsx::ObjectMetadataBlock& object) {
    return object.presentation.value_or(dtsx::ObjectPresentationContext{
        frame.metadata_speaker_activity_mask, frame.metadata_speaker_activity_mask,
        frame.presentation_gain_code, frame.alternative_presentation_gain_code,
        frame.alternative_presentation_gain_present});
}

std::int32_t wrapping_gain_add(
    std::int32_t left,
    std::int32_t right) noexcept {
    return static_cast<std::int32_t>(
        static_cast<std::uint32_t>(left)
        + static_cast<std::uint32_t>(right));
}

std::int32_t multiply_q15(
    std::int32_t left,
    std::int32_t right) noexcept {
    return static_cast<std::int32_t>(
        (static_cast<std::int64_t>(left) * right + 0x4000LL)
        >> 15U);
}

std::int32_t q23_to_native_renderer_q15(
    std::int32_t gain) noexcept {
    if (gain < 0) {
        return static_cast<std::int32_t>(
            -((-static_cast<std::int64_t>(gain) + 0x80LL)
              >> 8U));
    }
    return static_cast<std::int32_t>(
        (static_cast<std::int64_t>(gain) + 0x80LL)
        >> 8U);
}

std::uint32_t layout_channel_speaker_mask(
    const std::string& channel) noexcept {
    std::uint32_t speaker_mask = 0U;
    const std::string_view dts_name = channel == "SL"
        ? std::string_view("LSS")
        : channel == "SR" ? std::string_view("RSS")
                           : std::string_view(channel);
    (void)dtsx::standard_speaker_mask(dts_name, speaker_mask);
    return speaker_mask;
}

bool equivalent_speaker_masks(
    std::uint32_t output,
    std::uint32_t metadata) noexcept {
    if (output == metadata) {
        return true;
    }
    return (output == (1U << 9U) && metadata == (1U << 3U))
        || (output == (1U << 10U) && metadata == (1U << 4U))
        || (output == (1U << 3U) && metadata == (1U << 9U))
        || (output == (1U << 4U) && metadata == (1U << 10U));
}

std::size_t metadata_speaker_index(
    std::uint32_t output_speaker,
    const std::vector<std::uint32_t>& metadata_speakers) noexcept {
    for (std::size_t index = 0U;
         index < metadata_speakers.size();
         ++index) {
        if (equivalent_speaker_masks(
                output_speaker, metadata_speakers[index])) {
            return index;
        }
    }
    return metadata_speakers.size();
}

std::size_t alternative_speaker_index(
    std::uint32_t output_speaker,
    const std::vector<std::uint32_t>& metadata_speakers) noexcept {
    for (std::size_t index = 0U;
         index < metadata_speakers.size();
         ++index) {
        if (output_speaker == metadata_speakers[index]
            || (output_speaker == (1U << 9U)
                && metadata_speakers[index] == (1U << 3U))
            || (output_speaker == (1U << 10U)
                && metadata_speakers[index] == (1U << 4U))) {
            return index;
        }
    }
    return metadata_speakers.size();
}

std::uint32_t physical_speaker_mask_from_activity(
    std::uint32_t activity_mask) noexcept {
    std::uint32_t result = 0U;
    for (const std::uint32_t speaker :
         dtsx::expand_speaker_activity_mask(activity_mask)) {
        result |= speaker;
    }
    return result;
}


std::uint8_t sparse_gain_code(
    const std::vector<dtsx::SixBitUpdate>& values,
    std::size_t index) noexcept {
    for (const dtsx::SixBitUpdate& value : values) {
        if (value.index == index) {
            return value.value;
        }
    }
    return 0U;
}

bool calculate_spatial_destination_gains(
    const dtsx::ObjectMetadataBlock& object,
    const LayoutPanner& panner,
    std::int32_t presentation_gain_q23,
    std::vector<std::vector<std::int32_t>>& waveform_gains,
    bool reverse_render_only = false) {
    if (waveform_gains.empty()) {
        return true;
    }
    const std::size_t destination_count =
        waveform_gains.front().size();
    for (const dtsx::PointSourceMetadata& point : object.points) {
        if (!dtsx::point_source_is_renderable(
                object.preamble.metadata_mode, point)) {
            continue;
        }
        if (reverse_render_only
            && !dtsx::point_source_is_reverse_renderable(point)) {
            continue;
        }
        if (point.waveform_index >= waveform_gains.size()) {
            return false;
        }
        const bool use_noncoherent_rendering =
            point.extended
            ? !object.spatial_header.flag_at_664
            : object.spatial_header.flag_at_660;
        std::vector<std::int32_t> panner_gains;
        if (!panner.gains_q15(
                point.coordinates,
                point.extended
                    ? static_cast<float>(point.width_degrees)
                    : 0.0F,
                point.extended
                    ? static_cast<float>(point.height_degrees)
                    : 0.0F,
                point.extended
                    ? static_cast<float>(point.rotation_degrees)
                    : 0.0F,
                point.snap_to_nearest_speaker,
                static_cast<float>(
                    object.spatial_header.snap_tolerance_degrees),
                object.spatial_header.flag_at_632,
                use_noncoherent_rendering,
                panner_gains)
            || panner_gains.size() != destination_count) {
            return false;
        }
        const std::uint8_t object_gain_code =
            object.spatial_header.gain_present
            ? object.spatial_header.gain_code
            : static_cast<std::uint8_t>(61U);
        const std::uint8_t object_gain_exponent =
            object.spatial_header.gain_present
            ? object.spatial_header.gain_exponent
            : static_cast<std::uint8_t>(0U);
        const std::int32_t source_gain =
            q23_to_native_renderer_q15(
                decode_object_source_gain_q23(
                    object_gain_code,
                    object_gain_exponent,
                    point.gain_code,
                    presentation_gain_q23));
        for (std::size_t destination = 0U;
             destination < destination_count;
             ++destination) {
            const std::int32_t contribution =
                multiply_q15(
                    panner_gains[destination],
                    source_gain);
            waveform_gains[point.waveform_index]
                          [destination] =
                wrapping_gain_add(
                    waveform_gains[point.waveform_index]
                                  [destination],
                    contribution);
        }
    }
    return true;
}

void calculate_explicit_destination_gains(
    const dtsx::ObjectMetadataBlock& object,
    const ChannelLayout& layout,
    const std::vector<std::uint32_t>& metadata_speakers,
    std::int32_t presentation_gain_q23,
    std::vector<std::vector<std::int32_t>>& coherent_waveform_gains,
    std::vector<std::vector<std::int32_t>>&
        noncoherent_waveform_gains,
    const std::vector<std::uint32_t>* matrix_speakers = nullptr) {
    const std::uint8_t mode = object.preamble.metadata_mode;
    const auto destinations = matrix_speakers ? matrix_speakers->size() : layout.channels.size();
    for (std::size_t waveform = 0U;
         waveform < coherent_waveform_gains.size();
         ++waveform) {
        for (std::size_t destination = 0U;
             destination < destinations;
             ++destination) {
            const std::size_t metadata_index =
                metadata_speaker_index(
                    matrix_speakers ? (*matrix_speakers)[destination]
                        : layout_channel_speaker_mask(layout.channels[destination]),
                    metadata_speakers);
            if (metadata_index == metadata_speakers.size()) {
                continue;
            }
            if (mode == 1U || mode == 2U) {
                if (waveform >= object.updates.size()) {
                    continue;
                }
                const dtsx::WaveformMetadataUpdate& update =
                    object.updates[waveform];
                const std::int32_t coherent =
                    q23_to_native_renderer_q15(
                        decode_object_destination_gain_q23(
                            sparse_gain_code(
                                update.first_values,
                                metadata_index),
                            presentation_gain_q23));
                const std::int32_t noncoherent =
                    q23_to_native_renderer_q15(
                        decode_object_destination_gain_q23(
                            sparse_gain_code(
                                update.second_values,
                                metadata_index),
                            presentation_gain_q23));
                coherent_waveform_gains[waveform][destination] = coherent;
                noncoherent_waveform_gains[waveform][destination] =
                    noncoherent;
            } else if (mode == 3U
                       && waveform
                           < object.mode_three.waveforms.size()) {
                const dtsx::ModeThreeWaveformValue& value =
                    object.mode_three.waveforms[waveform];
                if (metadata_index < value.values.size()) {
                    coherent_waveform_gains[waveform][destination] =
                        q23_to_native_renderer_q15(
                            decode_object_destination_gain_q23(
                                value.values[metadata_index],
                                presentation_gain_q23));
                }
            } else if (mode == 3U
                       && object.mode_three.fallback_gain_present
                       && object.mode_three.per_waveform_gain_present) {
                // The native mode-3 parser emits a fallback coefficient
                // when the destination update set is empty.  It applies to
                // every output destination that survived layout selection.
                coherent_waveform_gains[waveform][destination] =
                    q23_to_native_renderer_q15(
                        decode_object_destination_gain_q23(
                            object.mode_three.fallback_gain_code,
                            presentation_gain_q23));
            }
        }
    }
}

const dtsx::AlternativeRenderSet* find_alternative_render_set(
    const dtsx::ObjectMetadataBlock& object,
    std::uint32_t output_speaker_mask,
    std::uint32_t output_activity_mask) noexcept {
    constexpr std::uint32_t kIgnoredActivityChannels = 0x1008U;
    constexpr std::uint32_t kFiveChannelActivityMask = 7U;
    constexpr std::uint32_t kFiveChannelFrontBackMask = 0x1FU;
    constexpr std::uint32_t kFiveChannelFrontSideMask = 0x607U;

    const std::uint32_t normalized_output =
        output_activity_mask & ~kIgnoredActivityChannels;

    for (const dtsx::AlternativeRenderSet& render_set :
         object.alternative_render_sets) {
        if ((render_set.speaker_activity_mask
             & ~kIgnoredActivityChannels)
            == normalized_output) {
            return &render_set;
        }
    }

    const bool has_front_back_five =
        (output_speaker_mask & kFiveChannelFrontBackMask)
        == kFiveChannelFrontBackMask;
    const bool has_front_side_five =
        (output_speaker_mask & kFiveChannelFrontSideMask)
        == kFiveChannelFrontSideMask;
    if (has_front_back_five || has_front_side_five) {
        const std::uint32_t without_lfe_and_top_back_center =
            output_speaker_mask & 0xFFFEFFDFU;
        const bool is_plain_five_channel_layout =
            without_lfe_and_top_back_center
            == (has_front_side_five
                    ? kFiveChannelFrontSideMask
                    : kFiveChannelFrontBackMask);
        for (const dtsx::AlternativeRenderSet& render_set :
             object.alternative_render_sets) {
            if ((render_set.speaker_activity_mask
                 & ~kIgnoredActivityChannels)
                    == kFiveChannelActivityMask
                && (is_plain_five_channel_layout
                    || render_set.subset_allowed)) {
                return &render_set;
            }
        }
    }

    for (const dtsx::AlternativeRenderSet& render_set :
         object.alternative_render_sets) {
        const std::uint32_t set_mask =
            render_set.speaker_activity_mask;
        const std::uint32_t normalized_set =
            set_mask & ~kIgnoredActivityChannels;
        if (normalized_set == normalized_output
            || (render_set.subset_allowed
                && set_mask != 0U
                && ((set_mask | output_activity_mask)
                    & ~kIgnoredActivityChannels)
                    == normalized_output)) {
            return &render_set;
        }
    }
    return nullptr;
}

const dtsx::AlternativeRenderSet* find_alternative_render_set(
    const dtsx::ObjectMetadataBlock& object,
    const ChannelLayout& layout) noexcept {
    std::uint32_t output_speaker_mask = 0U;
    for (const std::string& channel : layout.channels) {
        output_speaker_mask |= layout_channel_speaker_mask(channel);
    }
    return find_alternative_render_set(
        object,
        output_speaker_mask,
        dtsx::speaker_mask_to_activity_mask(output_speaker_mask));
}

bool calculate_alternative_destination_gains(
    const dtsx::AlternativeRenderSet& render_set,
    const std::vector<std::uint32_t>& destination_speakers,
    std::int32_t presentation_gain_q23,
    std::vector<std::vector<std::int32_t>>& waveform_gains) {
    const std::vector<std::uint32_t> set_speakers =
        dtsx::expand_speaker_activity_mask(
            render_set.speaker_activity_mask);
    if (render_set.waveform_gain_codes.size()
        != waveform_gains.size()) {
        return false;
    }
    for (std::size_t waveform = 0U;
         waveform < waveform_gains.size();
         ++waveform) {
        if (render_set.waveform_gain_codes[waveform].size()
            != set_speakers.size()) {
            return false;
        }
        for (std::size_t destination = 0U;
             destination < destination_speakers.size();
             ++destination) {
            const std::size_t set_index =
                alternative_speaker_index(
                    destination_speakers[destination],
                    set_speakers);
            if (set_index == set_speakers.size()) {
                continue;
            }
            waveform_gains[waveform][destination] =
                q23_to_native_renderer_q15(
                    decode_object_destination_gain_q23(
                        render_set.waveform_gain_codes[
                            waveform][set_index],
                        presentation_gain_q23));
        }
    }
    return true;
}

bool calculate_alternative_destination_gains(
    const dtsx::AlternativeRenderSet& render_set,
    const ChannelLayout& layout,
    std::int32_t presentation_gain_q23,
    std::vector<std::vector<std::int32_t>>& waveform_gains) {
    std::vector<std::uint32_t> destination_speakers;
    destination_speakers.reserve(layout.channels.size());
    for (const std::string& channel : layout.channels) {
        destination_speakers.push_back(
            layout_channel_speaker_mask(channel));
    }
    return calculate_alternative_destination_gains(
        render_set,
        destination_speakers,
        presentation_gain_q23,
        waveform_gains);
}

bool has_native_reverse_spatial_source(
    const dtsx::ObjectMetadataBlock& object) noexcept {
    for (const dtsx::PointSourceMetadata& point : object.points) {
        if (dtsx::point_source_is_reverse_renderable(point)) {
            return true;
        }
    }
    return false;
}

} // namespace

ObjectAudioRenderer::ObjectAudioRenderer(
    const ChannelLayout& layout,
    bool verbose)
    : layout_(layout), panner_(layout), verbose_(verbose) {}

bool ObjectAudioRenderer::render_bound_objects(const DecodedObjectAudioFrame& frame,
    const std::vector<std::uint32_t>& speakers,
    std::vector<std::vector<std::int32_t>>& pcm, bool reverse, bool matrix_only) {
    const std::array<unsigned, 3> modes = reverse
        ? std::array<unsigned, 3>{4, 3, 2} : std::array<unsigned, 3>{1, 5, 0};
    if (frame.objects.empty()) {
        for (const auto mode : modes) native_renderers_[mode].unregister_all();
        return true;
    }
    if (!frame.samples_per_channel || frame.samples_per_channel % 256U || frame.objects.size() > 32U
        || speakers.size() != pcm.size()) return false;
    std::uint32_t mask = 0;
    for (const auto speaker : speakers) {
        if (!speaker || (speaker & (speaker - 1U)) || (mask & speaker)) return false;
        mask |= speaker;
    }
    for (const auto& channel : pcm) if (channel.size() != frame.samples_per_channel) return false;
    std::vector<std::uint8_t> bases(frame.waveform_base_by_id.size());
    for (std::size_t i = 0; i < bases.size(); ++i) {
        if (frame.waveform_base_by_id[i] == 0xFFFFFFFFU) continue;
        if (frame.waveform_base_by_id[i] > 255U) return false;
        bases[i] = static_cast<std::uint8_t>(frame.waveform_base_by_id[i]);
    }
    native_waveform_scratch_.resize(frame.waveform_channels.size());
    for (unsigned offset = 0; offset < frame.samples_per_channel; offset += 256U) {
        for (std::size_t c = 0; c < native_waveform_scratch_.size(); ++c) {
            if (frame.waveform_channels[c].size() < offset + 256U) return false;
            auto& scratch = native_waveform_scratch_[c];
            scratch.resize(256);
            std::copy_n(frame.waveform_channels[c].data() + offset, 256, scratch.data());
        }
        std::vector<std::int32_t*> output;
        for (unsigned bit = 0; bit < 32U; ++bit) if (mask & (1U << bit)) {
            const auto channel = std::find(speakers.begin(), speakers.end(), 1U << bit) - speakers.begin();
            output.push_back(pcm[channel].data() + offset);
        }
        for (const auto mode : modes) {
            if (matrix_only && mode != 1U) continue;
            auto& state = native_states_[mode];
            auto& renderer = native_renderers_[mode];
            state.initialized = true;
            state.update.mode = mode;
            state.update.chunk_offsets = bases;
            std::vector<dtsx::io::P2ObjectRenderPacket> packets(frame.objects.size());
            std::vector<dtsx::io::P2ObjectRenderPacket*> all;
            for (std::size_t i = 0; i < packets.size(); ++i) {
                if (matrix_only && frame.objects[i].preamble.metadata_mode < 2U) continue;
                if (!dtsx::io::p2_make_object_render_packet(frame.objects[i], mode, true, packets[i])) return false;
                for (const auto& channel : native_waveform_scratch_) packets[i].planes.push_back(channel.data());
                all.push_back(&packets[i]);
            }
            bool reverse_spatial = false;
            if (reverse && !dtsx::io::p2_object_requires_spatial_reverse(all, reverse_spatial)) return false;
            if (!dtsx::io::p2_prepare_object_presentation(renderer, state, mask, 256, 32, 512, reverse_spatial)) return false;
            std::array<dtsx::io::P2ObjectRenderPacket*, 32> selected{};
            unsigned count = 0;
            bool fallback = false;
            if (!dtsx::io::p2_select_render_objects(state, all, selected, count, fallback)) return false;
            std::vector<const dtsx::io::P2ObjectRenderPacket*> inputs(selected.begin(), selected.begin() + count);
            state.update.enabled = offset == 0;
            bool rendered = false;
            if (!dtsx::io::p2_render_object_presentation(renderer, state, inputs, 256, output.data(),
                    32768U, reverse, rendered, matrix_only)) return false;
        }
    }
    return true;
}

bool ObjectAudioRenderer::render(
    const DecodedObjectAudioFrame& frame,
    std::vector<std::vector<std::int32_t>>& output) {
    return render_objects(frame, output, nullptr);
}

bool ObjectAudioRenderer::render_matrix(
    const DecodedObjectAudioFrame& frame,
    const std::vector<std::uint32_t>& speakers,
    std::vector<std::vector<std::int32_t>>& output) {
    return render_objects(frame, output, &speakers);
}

bool ObjectAudioRenderer::render_objects(
    const DecodedObjectAudioFrame& frame,
    std::vector<std::vector<std::int32_t>>& output,
    const std::vector<std::uint32_t>* matrix_speakers) {
    const auto destinations = matrix_speakers ? matrix_speakers->size() : layout_.channels.size();
    output.assign(
        destinations,
        std::vector<std::int32_t>(
            frame.samples_per_channel, 0));
    if (bound_f1_objects(frame)) {
        if (matrix_speakers) {
            if (std::none_of(frame.objects.begin(), frame.objects.end(), [](const auto& object) {
                    return object.preamble.metadata_mode >= 2U;
                })) {
                native_renderers_[1].unregister_all();
                return true;
            }
            return render_bound_objects(frame, *matrix_speakers, output, false, true);
        }
        std::vector<std::uint32_t> speakers = layout_.native_speakers;
        if (speakers.empty()) {
            const bool sides = std::find(layout_.channels.begin(), layout_.channels.end(), "SL") != layout_.channels.end();
            const bool backs = std::find(layout_.channels.begin(), layout_.channels.end(), "BL") != layout_.channels.end();
            for (const auto& channel : layout_.channels) {
                std::string_view name = channel;
                if (!layout_.native_speaker_names) {
                    if (!sides && name == "BL") name = "SL";
                    else if (!sides && name == "BR") name = "SR";
                    else if (backs && name == "SL") name = "LSS";
                    else if (backs && name == "SR") name = "RSS";
                }
                std::uint32_t speaker = 0;
                if (!dtsx::standard_speaker_mask(name, speaker)) return false;
                speakers.push_back(speaker);
            }
        }
        return render_bound_objects(frame, speakers, output, false);
    }
    // shortcut: unbound legacy metadata keeps its renderer until its binding namespace is recovered.
    // Player renderers are distinct native instances: mode 0 handles
    // spatial metadata, mode 1 handles channel/1-to-1 metadata, and mode 5
    // handles layout-specific alternative render sets.
    std::array<std::vector<WaveformRenderBlock>, 3> render_groups;
    std::array<std::vector<GainKey>, 3> render_key_groups;
    std::vector<GainKey> render_keys;
    for (std::size_t object_index = 0;
         object_index < frame.objects.size();
         ++object_index) {
        const dtsx::ObjectMetadataBlock& object =
            frame.objects[object_index];
        if (matrix_speakers && object.preamble.metadata_mode < 2U) {
            continue;
        }
        const auto context = object_presentation_context(frame, object);
        const auto presentation_gain_q23 = decode_object_presentation_gain_q23(context.render_gain_code);
        const auto alternative_presentation_gain_q23 = context.alternative_render_gain_present
            ? decode_object_alternative_presentation_gain_q23(context.alternative_render_gain_code)
            : presentation_gain_q23;
        const auto metadata_speakers = dtsx::expand_speaker_activity_mask(context.speaker_activity_mask);
        const std::uint32_t object_id =
            object.object_id_available
            ? object.object_id
            : static_cast<std::uint32_t>(object_index);
        const auto point_counts =
            object.preamble.point_source_count_by_waveform;
        const auto previous_counts = point_source_counts_.find(object_id);
        if (previous_counts == point_source_counts_.end()
            || previous_counts->second != point_counts) {
            // homatic: set_point_source_count unregisters/re-registers the
            // object on a cardinality change, which resets per-destination
            // smoothing state for that object.
            for (auto state = gain_state_.begin();
                 state != gain_state_.end();) {
                if (std::get<1>(state->first) == object_id) {
                    state = gain_state_.erase(state);
                } else {
                    ++state;
                }
            }
            point_source_counts_[object_id] = point_counts;
        }
        std::vector<std::uint32_t> waveform_channels;
        if (!dtsx::object_waveform_channel_indices(
                object,
                waveform_channels,
                &frame.waveform_base_by_id)) {
            continue;
        }
        std::vector<std::vector<std::int32_t>> waveform_gains(
            waveform_channels.size(),
            std::vector<std::int32_t>(destinations, 0));
        std::vector<std::vector<std::int32_t>>
            noncoherent_waveform_gains(
                waveform_channels.size(),
                std::vector<std::int32_t>(
                    destinations, 0));
        const std::uint8_t metadata_mode =
            object.preamble.metadata_mode;
        std::int32_t maximum_destination_gain = 0;
        std::uint32_t renderer_mode = 0U;
        std::size_t renderer_group = 0U;
        if (metadata_mode > 1U) {
            renderer_mode = 1U;
            renderer_group = 1U;
            calculate_explicit_destination_gains(
                object,
                layout_,
                metadata_speakers,
                presentation_gain_q23,
                waveform_gains,
                noncoherent_waveform_gains, matrix_speakers);
        } else {
          const dtsx::AlternativeRenderSet* alternative =
              find_alternative_render_set(object, layout_);
          if (alternative != nullptr) {
              renderer_mode = 5U;
              renderer_group = 2U;
              if (!calculate_alternative_destination_gains(
                      *alternative,
                      layout_,
                      alternative_presentation_gain_q23,
                      waveform_gains)) {
                  return false;
              }
          } else {
            if (!calculate_spatial_destination_gains(
                    object,
                    panner_,
                    presentation_gain_q23,
                    waveform_gains)) {
                return false;
            }
          }
        }
        for (const auto& gains : waveform_gains) {
            for (const std::int32_t gain : gains) {
                maximum_destination_gain = (std::max)(
                    maximum_destination_gain,
                    static_cast<std::int32_t>(
                        gain < 0 ? -static_cast<std::int64_t>(gain)
                                 : gain));
            }
        }
        for (const auto& gains : noncoherent_waveform_gains) {
            for (const std::int32_t gain : gains) {
                maximum_destination_gain = (std::max)(
                    maximum_destination_gain,
                    static_cast<std::int32_t>(
                        gain < 0 ? -static_cast<std::int64_t>(gain)
                                 : gain));
            }
        }
        if (verbose_ && !reported_metadata_) {
            std::cerr
                << "Object renderer: id=" << object_id
                << " mode=" << static_cast<unsigned>(metadata_mode)
                << " waveforms=" << waveform_channels.size()
                << " waveformDecoderId="
                << static_cast<unsigned>(object.waveform_id)
                << " waveformBaseOffset="
                << object.waveform_channel_base_offset
                << " decodedWaveformChannels=";
            for (const std::uint32_t channel :
                 waveform_channels) {
                std::cerr << channel << ',';
            }
            std::cerr
                << " presentationGain="
                << static_cast<unsigned>(context.render_gain_code)
                << " alternativePresentationGain="
                << (context.alternative_render_gain_present
                        ? std::to_string(
                              context.alternative_render_gain_code)
                        : std::string("normal"))
                << " objectGainPresent="
                << (object.spatial_header.gain_present ? 1 : 0)
                << " objectGainExponent="
                << static_cast<unsigned>(
                       object.spatial_header.gain_exponent)
                << " objectGainCode="
                << static_cast<unsigned>(
                       object.spatial_header.gain_code)
                << " preserveSpatialSeparation="
                << (object.spatial_header.flag_at_632 ? 1 : 0)
                << " useNoncoherentRendering="
                << (object.spatial_header.flag_at_660 ? 1 : 0)
                << " maxGainQ15=" << maximum_destination_gain
                << '\n';
        }
        if (verbose_
            && maximum_destination_gain > reported_maximum_gain_) {
            reported_maximum_gain_ = maximum_destination_gain;
            std::cerr
                << "Object renderer gain: id=" << object_id
                << " mode=" << static_cast<unsigned>(metadata_mode)
                << " maxGainQ15=" << maximum_destination_gain
                << " presentationGain="
                << static_cast<unsigned>(context.render_gain_code)
                << " objectGainExponent="
                << static_cast<unsigned>(
                       object.spatial_header.gain_exponent)
                << " objectGainCode="
                << static_cast<unsigned>(
                       object.spatial_header.gain_code)
                << '\n';
        }
        bool waveform_channels_available = true;
        for (const std::uint32_t channel_index : waveform_channels) {
            if (channel_index >= frame.waveform_channels.size()
                || frame.waveform_channels[channel_index].size()
                    != frame.samples_per_channel) {
                waveform_channels_available = false;
                break;
            }
        }
        if (!waveform_channels_available) {
            continue;
        }

        // updateRendererWith3dChannelMetadata programs coherent and
        // noncoherent channel-renderer paths independently.  They must keep
        // separate EMA accumulators; summing their target gains before the
        // ramp changes transients whenever either path is updated sparsely.
        const std::size_t render_path_count =
            metadata_mode == 2U ? 2U : 1U;
        for (std::size_t path = 0U;
             path < render_path_count;
             ++path) {
            const auto& path_gains = path == 0U
                ? waveform_gains
                : noncoherent_waveform_gains;
            for (std::size_t waveform = 0;
                 waveform < waveform_channels.size();
                 ++waveform) {
                const std::uint32_t channel_index =
                    waveform_channels[waveform];
                WaveformRenderBlock block;
                block.samples =
                    frame.waveform_channels[channel_index].data();
                block.sample_count = frame.samples_per_channel;
                block.destination_gains.resize(destinations);
                for (std::size_t destination = 0;
                     destination < destinations;
                     ++destination) {
                    const GainKey key{
                        renderer_mode,
                        object_id,
                        static_cast<std::uint32_t>(waveform),
                        static_cast<std::uint32_t>(path),
                        static_cast<std::uint32_t>(destination),
                    };
                    NativeGainRamp& state = gain_state_[key];
                    const std::int32_t expected_base_gain =
                        renderer_mode == 0U ? 36 : 492;
                    if (state.fractional_bits == 0U ||
                        state.base_gain != expected_base_gain) {
                        state.fractional_bits = 15U;
                        state.base_gain = expected_base_gain;
                        state.accumulator = 0;
                    }
                    block.destination_gains[destination].ramp = state;
                    block.destination_gains[destination].destination_gain =
                        path_gains[waveform][destination];
                    render_key_groups[renderer_group].push_back(key);
                    render_keys.push_back(key);
                }
                render_groups[renderer_group].push_back(
                    std::move(block));
            }
        }
    }
    if (render_groups[0].empty()
        && render_groups[1].empty()
        && render_groups[2].empty()) {
        gain_state_.clear();
        return true;
    }
    reported_metadata_ = true;
    // DTSXDecFramePlayer renders the player instances in mode order 1, 5, 0.
    constexpr std::array<std::size_t, 3> kNativeForwardOrder{{1U, 2U, 0U}};
    for (const std::size_t group : kNativeForwardOrder) {
        if (render_groups[group].empty()) {
            continue;
        }
        const bool snap_gain_to_zero_db =
            (rendered_block_counts_[group] & 1U) != 0U;
        ++rendered_block_counts_[group];
        if (!render_object_waveforms(
                render_groups[group],
                output,
                15U,
                GainApplyMode::Add,
                false,
                snap_gain_to_zero_db)) {
            return false;
        }
    }
    for (std::size_t group = 0U;
         group < render_groups.size();
         ++group) {
        std::size_t key_index = 0U;
        for (const WaveformRenderBlock& block :
             render_groups[group]) {
            for (const DestinationGainState& gain :
                 block.destination_gains) {
                gain_state_[render_key_groups[group][key_index++]] =
                    gain.ramp;
            }
        }
    }
    for (auto state = gain_state_.begin();
         state != gain_state_.end();) {
        if (std::find(
                render_keys.begin(),
                render_keys.end(),
                state->first)
            == render_keys.end()) {
            state = gain_state_.erase(state);
        } else {
            ++state;
        }
    }
    return true;
}

bool ObjectAudioRenderer::remove_embedded_object_fold_down(
    DecodedObjectAudioFrame& frame) {
    const std::vector<std::uint32_t> bed_speakers =
        dtsx::expand_speaker_activity_mask(
            frame.bed_speaker_activity_mask);
    if (bound_f1_objects(frame)) return render_bound_objects(frame, bed_speakers, frame.bed_channels, true);
    if (frame.bed_channels.empty()
        || bed_speakers.size() != frame.bed_channels.size()) {
        return frame.objects.empty();
    }
    for (const auto& channel : frame.bed_channels) {
        if (channel.size() != frame.samples_per_channel) {
            return false;
        }
    }
    ChannelLayout bed_layout;
    bed_layout.name = "dtsx-native-bed";
    bed_layout.channels.reserve(bed_speakers.size());
    for (const std::uint32_t speaker : bed_speakers) {
        if (speaker == (1U << 5U)) {
            bed_layout.channels.emplace_back("LFE");
            continue;
        }
        float azimuth = 0.0F;
        float elevation = 0.0F;
        std::string_view name;
        if (!dtsx::standard_speaker_coordinates(
                speaker, azimuth, elevation, name)) {
            return false;
        }
        bed_layout.channels.emplace_back(name);
    }
    const LayoutPanner bed_panner(bed_layout);

    std::array<std::vector<WaveformRenderBlock>, 3> render_groups;
    std::array<std::vector<GainKey>, 3> render_key_groups;
    for (std::size_t object_index = 0U;
         object_index < frame.objects.size();
         ++object_index) {
        const dtsx::ObjectMetadataBlock& object =
            frame.objects[object_index];
        const auto context = object_presentation_context(frame, object);
        const auto presentation_gain_q23 = decode_object_presentation_gain_q23(context.render_gain_code);
        const auto alternative_presentation_gain_q23 = context.alternative_render_gain_present
            ? decode_object_alternative_presentation_gain_q23(context.alternative_render_gain_code)
            : presentation_gain_q23;
        const std::uint8_t metadata_mode =
            object.preamble.metadata_mode;
        if (metadata_mode > 3U
            || !object.metadata_present
            || !object.body_parsed) {
            if (verbose_ && !reported_reverse_metadata_) {
                std::cerr
                    << "Object reverse renderer: id="
                    << (object.object_id_available
                            ? object.object_id
                            : static_cast<std::uint32_t>(object_index))
                    << " mode="
                    << static_cast<unsigned>(
                           object.preamble.metadata_mode)
                    << " body=" << (object.body_parsed ? 1 : 0)
                    << " eligible=0\n";
            }
            continue;
        }
        std::vector<std::uint32_t> waveform_channels;
        if (!dtsx::object_waveform_channel_indices(
                object,
                waveform_channels,
                &frame.waveform_base_by_id)
            || waveform_channels.empty()) {
            continue;
        }
        const std::uint32_t source_activity_mask =
            context.reference_speaker_activity_mask;
        const dtsx::AlternativeRenderSet* alternative =
            metadata_mode <= 1U && source_activity_mask != 0U
            ? find_alternative_render_set(
                  object,
                  physical_speaker_mask_from_activity(
                      source_activity_mask),
                  source_activity_mask)
            : nullptr;

        if (alternative == nullptr
            && metadata_mode == 0U
            && !has_native_reverse_spatial_source(object)) {
            if (verbose_ && !reported_reverse_metadata_) {
                std::cerr
                    << "Object reverse renderer: id="
                    << (object.object_id_available
                            ? object.object_id
                            : static_cast<std::uint32_t>(object_index))
                    << " mode=0 body=1 eligible=0"
                    << " reason=no-native-reverse-source\n";
            }
            continue;
        }
        if (verbose_ && !reported_reverse_metadata_) {
            std::cerr
                << "Object reverse renderer: id="
                << (object.object_id_available
                        ? object.object_id
                        : static_cast<std::uint32_t>(object_index))
                << " mode="
                << static_cast<unsigned>(
                       object.preamble.metadata_mode)
                << " body=" << (object.body_parsed ? 1 : 0)
                << " sourceActivityMask=0x"
                << std::hex << source_activity_mask
                << " bedActivityMask=0x"
                << frame.bed_speaker_activity_mask
                << " metadataActivityMask=0x"
                << frame.metadata_speaker_activity_mask
                << std::dec
                << " alternatives="
                << object.alternative_render_sets.size()
                << " matched=" << (alternative != nullptr ? 1 : 0)
                << " alternativeMasks=";
            for (const dtsx::AlternativeRenderSet& render_set :
                 object.alternative_render_sets) {
                std::cerr
                    << "0x" << std::hex
                    << render_set.speaker_activity_mask
                    << (render_set.subset_allowed ? '+' : '-')
                    << std::dec << ',';
            }
            std::cerr << '\n';
        }
        std::vector<std::vector<std::int32_t>> waveform_gains(
            waveform_channels.size(),
            std::vector<std::int32_t>(bed_speakers.size(), 0));
        std::vector<std::vector<std::int32_t>>
            noncoherent_waveform_gains(
                waveform_channels.size(),
                std::vector<std::int32_t>(bed_speakers.size(), 0));
        std::uint32_t reverse_mode = 4U;
        std::int32_t smoothing_factor = 492;
        if (alternative != nullptr) {
            if (!calculate_alternative_destination_gains(
                    *alternative,
                    bed_speakers,
                    alternative_presentation_gain_q23,
                    waveform_gains)) {
                return false;
            }
        } else {
            reverse_mode = metadata_mode <= 1U ? 2U : 3U;
            smoothing_factor = reverse_mode == 2U ? 36 : 492;
            if (metadata_mode >= 1U) {
                const std::vector<std::uint32_t> metadata_speakers =
                    dtsx::expand_speaker_activity_mask(
                        context.speaker_activity_mask);
                calculate_explicit_destination_gains(
                    object,
                    bed_layout,
                    metadata_speakers,
                    presentation_gain_q23,
                    waveform_gains,
                    noncoherent_waveform_gains);
            } else if (metadata_mode == 0U) {
                if (!calculate_spatial_destination_gains(
                        object,
                        bed_panner,
                        presentation_gain_q23,
                        waveform_gains,
                        true)) {
                    return false;
                }
            }
        }

        const std::size_t reverse_group =
            static_cast<std::size_t>(reverse_mode - 2U);

        const std::uint32_t object_id =
            object.object_id_available
            ? object.object_id
            : static_cast<std::uint32_t>(object_index);
        const auto point_counts =
            object.preamble.point_source_count_by_waveform;
        const auto previous_counts =
            reverse_point_source_counts_.find(object_id);
        if (previous_counts == reverse_point_source_counts_.end()
            || previous_counts->second != point_counts) {
            for (auto state = reverse_gain_state_.begin();
                 state != reverse_gain_state_.end();) {
                if (std::get<1>(state->first) == object_id) {
                    state = reverse_gain_state_.erase(state);
                } else {
                    ++state;
                }
            }
            reverse_point_source_counts_[object_id] = point_counts;
        }
        const std::size_t render_path_count =
            metadata_mode == 1U || metadata_mode == 2U ? 2U : 1U;
        for (std::size_t path = 0U;
             path < render_path_count;
             ++path) {
            const auto& path_gains = path == 0U
                ? waveform_gains
                : noncoherent_waveform_gains;
            for (std::size_t waveform = 0U;
                 waveform < waveform_channels.size();
                 ++waveform) {
                const std::uint32_t channel_index =
                    waveform_channels[waveform];
                if (channel_index >= frame.waveform_channels.size()
                    || frame.waveform_channels[channel_index].size()
                        != frame.samples_per_channel) {
                    return false;
                }
                WaveformRenderBlock block;
                block.samples =
                    frame.waveform_channels[channel_index].data();
                block.sample_count = frame.samples_per_channel;
                block.destination_gains.resize(bed_speakers.size());
                for (std::size_t destination = 0U;
                     destination < bed_speakers.size();
                     ++destination) {
                    const GainKey key{
                        reverse_mode,
                        object_id,
                        static_cast<std::uint32_t>(waveform),
                        static_cast<std::uint32_t>(path),
                        static_cast<std::uint32_t>(destination),
                    };
                    NativeGainRamp& state = reverse_gain_state_[key];
                    if (state.fractional_bits == 0U
                        || state.base_gain != smoothing_factor) {
                        state.fractional_bits = 15U;
                        state.base_gain = smoothing_factor;
                        state.accumulator = 0;
                    }
                    block.destination_gains[destination].ramp =
                        state;
                    block.destination_gains[destination]
                        .destination_gain =
                        path_gains[waveform][destination];
                    render_key_groups[reverse_group].push_back(key);
                }
                render_groups[reverse_group].push_back(std::move(block));
            }
        }
    }

    if (render_groups[0].empty()
        && render_groups[1].empty()
        && render_groups[2].empty()) {
        reported_reverse_metadata_ = true;
        reverse_gain_state_.clear();
        return true;
    }
    reported_reverse_metadata_ = true;
    // Native control invokes reverse modes 4, 3, then 2. Each renderer owns
    // an independent alternating snap-to-0-dB block counter.
    constexpr std::array<std::size_t, 3> kNativeOrder{{2U, 1U, 0U}};
    for (const std::size_t group : kNativeOrder) {
        if (render_groups[group].empty()) {
            continue;
        }
        const bool snap_gain_to_zero_db =
            (reverse_block_counts_[group] & 1U) != 0U;
        ++reverse_block_counts_[group];
        if (!render_object_waveforms(
                render_groups[group],
                frame.bed_channels,
                15U,
                GainApplyMode::Subtract,
                false,
                snap_gain_to_zero_db)) {
            return false;
        }
        std::size_t key_index = 0U;
        for (const WaveformRenderBlock& block : render_groups[group]) {
            for (const DestinationGainState& gain :
                 block.destination_gains) {
                reverse_gain_state_[
                    render_key_groups[group][key_index++]] = gain.ramp;
            }
        }
    }
    for (auto state = reverse_gain_state_.begin();
         state != reverse_gain_state_.end();) {
        const std::size_t mode =
            static_cast<std::size_t>(std::get<0>(state->first));
        if (mode < 2U
            || mode > 4U
            || std::find(
                   render_key_groups[mode - 2U].begin(),
                   render_key_groups[mode - 2U].end(),
                   state->first)
               == render_key_groups[mode - 2U].end()) {
            state = reverse_gain_state_.erase(state);
        } else {
            ++state;
        }
    }
    return true;
}

} // namespace dtsx_decode

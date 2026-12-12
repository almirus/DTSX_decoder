#pragma once

#include "app/object_frame_decoder.hpp"
#include "audio/layout.hpp"
#include "render/gain_interpolator.hpp"
#include "render/layout_panner.hpp"
#include "io/p2_object_presentation.hpp"

#include <array>
#include <cstdint>
#include <map>
#include <tuple>
#include <vector>

namespace dtsx_decode {

class ObjectAudioRenderer final {
public:
    explicit ObjectAudioRenderer(
        const ChannelLayout& layout,
        bool verbose = false);

    [[nodiscard]] bool render(
        const DecodedObjectAudioFrame& frame,
        std::vector<std::vector<std::int32_t>>& output);
    [[nodiscard]] bool remove_embedded_object_fold_down(
        DecodedObjectAudioFrame& frame);
    [[nodiscard]] bool render_matrix(
        const DecodedObjectAudioFrame& frame,
        const std::vector<std::uint32_t>& speakers,
        std::vector<std::vector<std::int32_t>>& output);

private:
    [[nodiscard]] bool render_objects(const DecodedObjectAudioFrame& frame,
        std::vector<std::vector<std::int32_t>>& output,
        const std::vector<std::uint32_t>* matrix_speakers);
    [[nodiscard]] bool render_bound_objects(const DecodedObjectAudioFrame& frame,
        const std::vector<std::uint32_t>& speakers,
        std::vector<std::vector<std::int32_t>>& pcm, bool reverse, bool matrix_only = false);

    std::array<dtsx::io::P2ObjectRenderer, 6> native_renderers_;
    std::array<dtsx::io::P2ObjectPresentationState, 6> native_states_;
    std::vector<std::vector<std::int32_t>> native_waveform_scratch_;

    using GainKey =
        std::tuple<std::uint32_t,
                   std::uint32_t,
                   std::uint32_t,
                   std::uint32_t,
                   std::uint32_t>;

    ChannelLayout layout_;
    LayoutPanner panner_;
    bool verbose_ = false;
    bool reported_metadata_ = false;
    bool reported_reverse_metadata_ = false;
    std::int32_t reported_maximum_gain_ = 0;
    std::map<GainKey, NativeGainRamp> gain_state_;
    // Native dts_3d_object_renderer_t_set_point_source_count unregisters and
    // re-registers an object when its per-waveform point-source cardinality
    // changes. Keep the last raw counts so a metadata change resets only that
    // object's renderer ramps.
    std::map<std::uint32_t, std::vector<std::uint8_t>> point_source_counts_;
    std::array<std::uint32_t, 3> rendered_block_counts_{};
    std::map<GainKey, NativeGainRamp> reverse_gain_state_;
    std::map<std::uint32_t, std::vector<std::uint8_t>>
        reverse_point_source_counts_;
    std::array<std::uint32_t, 3> reverse_block_counts_{};
};

} // namespace dtsx_decode

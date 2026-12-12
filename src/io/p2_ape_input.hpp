#pragma once

#include "io/p2_downmix.hpp"
#include "io/p2_drc.hpp"
#include "io/p2_layout_matrix.hpp"

namespace dtsx::io {

// Default player mode0, object upmix enabled:2A32A..2A36A. This dispatch
// precedes297F0. Matrix stereo always goes through28F30 (unless explicit
// matrix output is selected); encoded surround does so for height outputs.
// Binaural is a distinct route and is not admitted by the internal renderer.
[[nodiscard]] inline bool p2_player_requires_object_upmix(
    std::uint32_t input_flags, std::uint32_t output_mask) noexcept {
    if (input_flags & 4U) return false;
    return (input_flags & 2U) != 0U
        || ((input_flags & 0x30U) != 0U && (output_mask & 0xF1F8E000U) != 0U);
}

struct P2ApeInputConfig final {
    std::uint32_t source_mask = 0;
    std::uint32_t source_flags = 0;
    std::uint32_t maximum_output_mask = 0;
    bool alternate_stereo = false;
    bool alternate_surround = false;
    bool fold_lfe = false;
    std::int32_t additional_correction = 0;
};

// Windows297F0, physical-bitmask matrix path. Other destination masks select
// the distinct layout engine at2999E. Its matching-fullrange branch is
// admitted here, along with custom point families at the fixed player profile.
// General layout cache at F74/F78 and2F530's panner pointer/latch78/88.
// Matching fullrange sets clear the pointer without clearing the latch.
struct P2ApeLayoutState final {
    std::uint32_t source_mask=0,destination_mask=0;
    bool cached=false,matrix_rendered=false,panner_available=false;
    // 2F530 mutates the working matrix before it can fail; F74/F78 only
    // advance after successful normalization. A later cache hit reuses that
    // partially built matrix and the last successful compensation.
    P2DownmixMatrix working_matrix;
    std::int32_t mix_correction=0;
};

struct P2ApeInput final {
    std::uint32_t output_mask = 0;
    std::uint32_t output_flags = 0;
    bool requires_layout_engine = false;
    bool layout_matrix_ready = false;
    bool passthrough = false;
    std::int32_t mix_correction = 0; // Q23 dB
    P2DownmixMatrix matrix;

    [[nodiscard]] int initialize(const P2ApeInputConfig& config, P2ApeLayoutState* retained = nullptr) {
        P2ApeInput next;
        next.output_mask = config.maximum_output_mask;
        if (!next.output_mask || (config.source_flags & 4U)) next.output_mask = config.source_mask;
        if (config.maximum_output_mask) {
            const auto speakers = config.maximum_output_mask & 0xFFFEFFDFU;
            next.requires_layout_engine = std::find(p2_downmix_tables::simple_output_masks.begin(),
                p2_downmix_tables::simple_output_masks.end(), speakers)
                == p2_downmix_tables::simple_output_masks.end();
        }
        next.output_flags = config.source_flags;
        const auto target = config.maximum_output_mask ? config.maximum_output_mask : config.source_mask;
        const bool alternate = config.alternate_surround
            && (config.source_mask == 0x180A03FU || config.source_mask == 0xA03FU
                || (config.source_mask | 32U) == 0xA7A7U)
            && (target == 63U || target == 31U || target == 1959U || target == 1927U);
        if (alternate && !next.requires_layout_engine) next.output_flags = 16U;
        if ((next.output_mask & 0xFFFEFFDFU) != 6U) next.output_flags &= ~2U;
        // 298DF's identity shortcut belongs only to the table route. The
        // general engine still normalizes its identity matrix at28925 and
        // applies the resulting compensation, including log10(scalar+1).
        next.passthrough = !next.requires_layout_engine && next.output_mask == config.source_mask;
        next.mix_correction = config.additional_correction;
        if (!next.passthrough && next.requires_layout_engine) {
            const P2ChannelLayout source{0x10000U, config.source_mask};
            const P2ChannelLayout destination{0x10000U, next.output_mask};
            unsigned matching = 0;
            const auto status = source.same_fullrange(destination, matching);
            if (status < 0) return status;
            {
                bool available=true;
                if(retained){
                    if(retained->destination_mask!=next.output_mask){
                        // 299D0..29A15 resets the layout engine on a changed target.
                        retained->matrix_rendered=false;retained->panner_available=false;
                    }
                    const bool rebuild=!retained->cached||retained->source_mask!=config.source_mask
                        ||retained->destination_mask!=next.output_mask;
                    if(!rebuild){
                        next.matrix=retained->working_matrix;
                        next.mix_correction=retained->mix_correction;
                        next.layout_matrix_ready=true;
                        *this=std::move(next);return 0;
                    }
                    if(rebuild){
                        if(matching)retained->panner_available=false;
                        else if(!retained->matrix_rendered){retained->panner_available=true;}
                    }
                    available=retained->panner_available;
                }
                const auto matrix_status = matching
                    ? p2_make_matching_layout_matrix(source, destination, 23U, 15U, true, next.matrix)
                    : p2_make_point_layout_matrix(source, destination, next.matrix, available);
                if (matrix_status < 0) {
                    if(retained&&!next.matrix.coefficients.empty())retained->working_matrix=std::move(next.matrix);
                    return matrix_status;
                }
                std::int32_t scalar = 0;
                const auto normalize_status = p2_normalize_layout_matrix(next.matrix, 1U, scalar);
                if (normalize_status < 0) return normalize_status;
                // General path computes compensation at 28925..2895D,
                // after building the matrix, before the first render block.
                const auto logarithm = p2_drc_log10(static_cast<std::int32_t>(
                    static_cast<std::uint32_t>(scalar) + 1U), 15U, 27U);
                next.mix_correction = static_cast<std::int32_t>(
                    static_cast<std::uint32_t>((static_cast<std::int64_t>(logarithm) * 20 + 8) >> 4)
                    + static_cast<std::uint32_t>(config.additional_correction));
                next.layout_matrix_ready = true;
                if(retained){retained->source_mask=config.source_mask;retained->destination_mask=next.output_mask;retained->cached=true;
                    retained->working_matrix=next.matrix;retained->mix_correction=next.mix_correction;}
            }
        }
        if (!next.passthrough && !next.requires_layout_engine) {
            P2DownmixConfig matrix_config;
            matrix_config.source_mask = config.source_mask;
            matrix_config.destination_mask = next.output_mask;
            matrix_config.alternate_stereo = config.alternate_stereo && config.source_mask != 6U;
            matrix_config.alternate_surround = alternate;
            matrix_config.fold_lfe = config.fold_lfe;
            const auto status = next.matrix.initialize(matrix_config);
            if (status < 0) return status;
            const auto scalar_plus_one = static_cast<std::int32_t>(
                static_cast<std::uint32_t>(next.matrix.saturation_prevention_scalar) + 1U);
            const auto logarithm = p2_drc_log10(scalar_plus_one, 15U, 27U);
            const auto correction = static_cast<std::int32_t>(
                (static_cast<std::int64_t>(logarithm) * 20 + 8) >> 4);
            next.mix_correction = static_cast<std::int32_t>(
                static_cast<std::uint32_t>(correction)
                + static_cast<std::uint32_t>(config.additional_correction));
        }
        *this = std::move(next);
        return 0;
    }
};

} // namespace dtsx::io

#pragma once

#include "io/p2_lnd_gain.hpp"
#include "io/p2_drc_tables.hpp"
#include "io/p2_stl.hpp"
#include "io/p2_pcm_gain.hpp"
#include "dtsx/uhd_frame.hpp"
#include <array>
#include <cstdint>

namespace dtsx::io {

struct P2LndLevels final {
    std::int32_t long_term_loudness = 0; // state+1C, Q23 dB
    std::int32_t codec_correction = 0;  // state+F08
    std::int32_t mix_correction = 0;    // state+20
    unsigned volume = 0U;              // state+28: 0/6/12/18 dB
    std::uint32_t physical_mask = 0U;   // state+90
};

struct P2LndControls final {
    bool normalize = false;            // controls+4
    std::int32_t target_loudness = 0;   // controls+8, Q23 dB
    bool drc = false;                  // controls+C
    unsigned limiter_mode = 0U;        // controls+1C
};

struct P2LndEndpoints final {
    std::int32_t bed = 0;
    std::int32_t lfe = 0;
};

inline std::int32_t p2_lnd_add(std::int32_t a, std::int32_t b) noexcept {
    return static_cast<std::int32_t>(static_cast<std::uint32_t>(a)
        + static_cast<std::uint32_t>(b));
}

// 27C5A..27C6E supplies this corrected reference to DRC as well as LnD.
inline bool p2_lnd_reference(const P2LndLevels& levels,
    std::int32_t& reference) noexcept {
    if (levels.volume > 3U) { return false; }
    auto value = static_cast<std::uint32_t>(levels.long_term_loudness)
        - static_cast<std::uint32_t>(levels.codec_correction)
        - static_cast<std::uint32_t>(levels.mix_correction)
        - levels.volume * 0x3000000U;
    reference = static_cast<std::int32_t>(value);
    return true;
}

// Windows 27BE0 endpoint composition. DRC measurement/compute is upstream;
// this function performs the bed/LFE split, output controls and fade only.
inline bool compose_p2_lnd_gain(const P2LndLevels& levels,
    const P2LndControls& controls, std::int32_t drc_gain,
    unsigned& fade_index, P2LndEndpoints& endpoints) noexcept {
    std::int32_t reference = 0;
    if (!p2_lnd_reference(levels, reference)) { return false; }
    auto bed = controls.drc ? drc_gain : 0;
    auto lfe = bed > 0 ? 0 : bed;
    if (controls.normalize) {
        const auto correction = static_cast<std::int32_t>(
            static_cast<std::uint32_t>(controls.target_loudness)
                - static_cast<std::uint32_t>(reference));
        bed = p2_lnd_add(bed, correction);
        lfe = p2_lnd_add(lfe, correction);
    } else {
        const auto volume = static_cast<std::int32_t>(levels.volume * 0x3000000U);
        bed = p2_lnd_add(bed, volume);
        lfe = p2_lnd_add(lfe, volume);
        const auto non_lfe = levels.physical_mask & 0xFFFEFFDFU;
        if (controls.limiter_mode == 0U
            || (controls.limiter_mode == 1U
                && (levels.physical_mask == 6U || non_lfe == 1U))) {
            const auto correction = p2_lnd_add(
                levels.codec_correction, levels.mix_correction);
            bed = p2_lnd_add(bed, correction);
            lfe = p2_lnd_add(lfe, correction);
        }
    }
    if (fade_index < detail::kP2LndFade.size()) {
        bed = p2_lnd_add(bed, detail::kP2LndFade[fade_index]);
        lfe = p2_lnd_add(lfe, detail::kP2LndFade[fade_index]);
        ++fade_index;
    }
    endpoints = {p2_lnd_gain_from_db(bed), p2_lnd_gain_from_db(lfe)};
    return true;
}

class P2LndProcessor final {
public:
    P2LndLevels levels;
    P2LndControls controls;
    unsigned measurement_mode = 0U;
    unsigned selected_preset = 0U;
    unsigned cut_percent = 100U;
    unsigned boost_percent = 100U;

    bool initialize(std::uint32_t sample_rate, std::uint32_t physical_mask,
        const std::array<unsigned, 3U>& default_presets) noexcept {
        P2DrcState drc;
        for (std::size_t i = 0U; i < default_presets.size(); ++i) {
            if (!set_p2_drc_curve(drc.presets[i], default_presets[i])
                || !set_p2_drc_smoothing(drc.presets[i], default_presets[i])) {
                return false;
            }
        }
        if (!stl_.initialize(sample_rate, measurement_mode == 1U, physical_mask)) {
            return false;
        }
        drc_ = drc;
        default_presets_ = default_presets;
        levels.physical_mask = physical_mask;
        previous_ = {};
        fade_index_ = static_cast<unsigned>(detail::kP2LndFade.size());
        sample_rate_ = sample_rate;
        initialized_ = true;
        return true;
    }

    // 29A80 MDE-to-APE branch: absent curve uses configured default; ordinary
    // curves set matching default smoothing; custom levels override it;
    // a custom curve without custom levels keeps configured smoothing.
    bool apply_static_metadata(
        const dtsx::UhdFrameHeader::StaticLndMetadata& metadata) noexcept {
        auto next = drc_;
        std::int32_t loudness = 0;
        if (!next.update_long_term_loudness(metadata.long_term_loudness_index,
                loudness)) { return false; }
        for (std::size_t i = 0U; i < next.presets.size(); ++i) {
            const auto& input = metadata.drc_presets[i];
            const auto curve = input.curve_present ? input.curve_index : default_presets_[i];
            if (!set_p2_drc_curve(next.presets[i], curve, &input.custom_curve)) {
                return false;
            }
            const auto smoothing = curve < 15U ? curve : default_presets_[i];
            if (!set_p2_drc_smoothing(next.presets[i], smoothing)
                || (input.custom_levels_present
                    && !set_p2_drc_smoothing(next.presets[i], 15U, &input.custom_levels))) {
                return false;
            }
        }
        drc_ = next;
        levels.long_term_loudness = loudness;
        return true;
    }

    bool restart_measurement_filters() noexcept {
        return initialized_ && stl_.set_filter_configuration(
            sample_rate_, measurement_mode == 1U);
    }

    // SetParam12 clears PCM/filter histories and both previous endpoints;
    // the next long-term update is allowed to seed EMA again.
    void reset_pcm_history() noexcept {
        previous_ = {};
        drc_.reset();
        (void)restart_measurement_filters();
    }

    // SetParam11 enables the21-block fade; initialization starts at21.
    void start_fade() noexcept { fade_index_ = 0U; }

    // STL reads the current bank (+158); gain reads the previous bank
    // (+1B8), before 241D0 publishes it. Both inputs are decoder PCM <<6.
    // Output returns to decoder24-bit domain.
    bool process_block(const std::int32_t* const* measurement_input,
        const std::int32_t* const* delayed_input,
        std::int32_t* const* output, std::size_t channels,
        bool metadata_available, P2LndEndpoints* endpoints = nullptr) noexcept {
        if (!initialized_ || channels == 0U || channels > 12U) { return false; }
        auto active = controls;
        active.drc = active.drc && metadata_available;
        active.normalize = active.normalize && metadata_available;
        std::int32_t reference = 0;
        if (!p2_lnd_reference(levels, reference)) { return false; }
        std::int32_t gain = 0;
        if (active.drc) {
            std::int64_t measured = 0;
            if (!stl_.measure(measurement_input, channels, 256U, measurement_mode, measured)
                || !drc_.compute(measured, reference, selected_preset,
                    cut_percent, boost_percent, gain)) { return false; }
        }
        P2LndEndpoints current;
        if (!compose_p2_lnd_gain(levels, active, gain, fade_index_, current)
            || !apply_p2_pcm_gain(current.bed, previous_.bed,
                current.lfe, previous_.lfe, delayed_input, output,
                levels.physical_mask, channels, 256U)) { return false; }
        previous_ = current;
        if (endpoints != nullptr) { *endpoints = current; }
        return true;
    }

    [[nodiscard]] P2LndEndpoints previous_endpoints() const noexcept { return previous_; }
    [[nodiscard]] const P2DrcState& drc_state() const noexcept { return drc_; }

private:
    P2DrcState drc_;
    P2StlMeasure stl_;
    std::array<unsigned, 3U> default_presets_{};
    P2LndEndpoints previous_;
    unsigned fade_index_ = 21U;
    std::uint32_t sample_rate_ = 0U;
    bool initialized_ = false;
};

} // namespace dtsx::io

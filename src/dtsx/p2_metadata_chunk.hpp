#pragma once

#include "dtsx/p2_object_store.hpp"
#include <array>
#include <limits>

namespace dtsx {

// Windows25BA0/x8625400. Absent optional fields retain their previous
// values; their presence flags are updated independently.
template<class Reader, class Metadata>
[[nodiscard]] bool p2_read_static_lnd_metadata(Reader& source, Metadata& metadata) noexcept {
    auto next = metadata;
    if (!source.read(6U, next.long_term_loudness_index)
        || !source.read(2U, next.control_selector)) return false;
    std::uint32_t value = 0;
    for (auto& preset : next.drc_presets) {
        if (!source.read(1U, value)) return false;
        preset.curve_present = value != 0U;
        if (preset.curve_present) {
            if (!source.read(4U, preset.curve_index)) return false;
            if (preset.curve_index == 15U) {
                if (!source.read(15U, value)) return false;
                constexpr std::array<std::uint32_t, 7> divisors{3240,1080,270,90,18,6,1};
                for (std::size_t i = 0; i < divisors.size(); ++i) {
                    preset.custom_curve[i] = value / divisors[i];
                    value %= divisors[i];
                }
            }
        }
        if (!source.read(1U, value)) return false;
        preset.custom_levels_present = value != 0U;
        if (preset.custom_levels_present)
            for (auto& level : preset.custom_levels) if (!source.read(6U, level)) return false;
    }
    metadata = next;
    return true;
}

struct P2MetadataChunkUpdate final {
    std::uint32_t presentation = 0;
    bool object_updated = false;
    bool lnd_updated = false;
};

// Windows25E00/x8625620, full-channel-mix branch. Persistent object/LnD
// ownership is separate from the per-chunk update indicators. The template
// accepts the caller's typed LnD record without depending on the UHD demux.
template<class Metadata> struct P2FullMixMetadataState final {
    P2ObjectStore objects;
    Metadata lnd{};
    bool lnd_valid = false;
    std::array<std::array<std::int32_t, 4>, 32> presentation_scaling{};
    std::uint32_t selected_object_count = 0;
    std::uint32_t selected_object_id = 0;
    std::uint32_t lnd_received = 0;
    std::uint32_t lnd_expected = 0;
    bool lnd_changed = false;
    bool lnd_signaled = false;

    template<class Reader> [[nodiscard]] int unpack(Reader& source,
        std::size_t chunk_bytes, bool sync, std::uint32_t duration,
        std::uint32_t accepted_presentations, std::uint32_t selectable_presentations,
        std::uint32_t selected_presentation, P2MetadataChunkUpdate& update) noexcept {
        update = {};
        const auto start = source.position();
        if (chunk_bytes > (std::numeric_limits<std::size_t>::max() - start) / 8U) return -1019;
        const auto end = start + chunk_bytes * 8U;
        std::uint32_t value = 0;
        if (!source.read(8U, value)) return -1019;
        if (value != 1U) return -1016;
        unsigned index = 0;
        while (index < 3U) {
            if (!source.read(1U, value)) return -1019;
            if (!value) break;
            ++index;
        }
        constexpr std::array<unsigned, 4> widths{0,2,4,4};
        if (!source.read(widths[index], value)) return -1019;
        for (unsigned i = 0; i < index; ++i) value += 1U << widths[i];
        if (value > 31U) return -1019;
        update.presentation = value;
        const auto bit = 1U << value;
        if (accepted_presentations & bit) {
            if (value == selected_presentation) {
                selected_object_count = 1;
                selected_object_id = 256;
            }
            if (selectable_presentations & bit) {
                if (sync) {
                    auto& scaling = presentation_scaling[value];
                    for (unsigned i = 4; i-- > 0;) {
                        if (!source.read(1U, value)) return -1019;
                        if (value) {
                            if (!source.read(5U, value)) return -1019;
                            scaling[i] = static_cast<std::int32_t>(value) - 25;
                        } else scaling[i] = i == 3U ? 32768 : scaling[i + 1U];
                    }
                }
                lnd_signaled = false;
                if (sync) {
                    if (!source.read(1U, value)) return -1019;
                    lnd_signaled = value != 0;
                    if (lnd_signaled) {
                        lnd_received = 0;
                        lnd_expected = 1;
                        lnd_changed = true;
                        ++lnd_received;
                        if (!p2_read_static_lnd_metadata(source, lnd)) return -1019;
                        lnd_valid = true;
                        update.lnd_updated = true;
                    }
                }
            }
            constexpr std::uint32_t full_mix_id = 256;
            if (!objects.extract(source, &full_mix_id, 1U, sync, duration)) return -1019;
            update.object_updated = true;
        }
        // SkipReservedandAlignFields permits at most256 padding bits.
        if (source.position() > end || end - source.position() > 256U
            || !source.skip(end - source.position())) return -1019;
        return 0;
    }
};

} // namespace dtsx

#pragma once

#include "dtsx/p2_object_metadata.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace dtsx {

// Windows x64 23F80. This APE input mask conversion has an additional
// activity20 alias for FL/FR; ACEW's registration table has only20 entries.
[[nodiscard]] inline std::uint32_t p2_waveform_speaker_mask(std::uint32_t activity) noexcept {
    constexpr std::array<std::uint32_t, 21> speakers{
        1,6,24,32,64,0xA000,0x180,0x4000,0x80000,0x1800,0x60000,
        0x600,0x10000,0x300000,0x400000,0x1800000,0x2000000,
        0xC000000,0x30000000,0xC0000000,6};
    std::uint32_t result = 0;
    for (unsigned i = 0; i < speakers.size(); ++i)
        if (activity & (1U << i)) result |= speakers[i];
    return result;
}

template<class Sample> struct P2WaveformInput final {
    std::uint32_t channel_count = 0;
    std::uint32_t sample_count = 0;
    std::uint32_t bit_depth = 24;
    std::uint32_t reserved = 0;
    std::uint32_t speaker_mask = 0;
    std::uint32_t format_flags = 0;
    std::array<Sample*, 32> channels{};
};

// Windows23E00 / x86sub_10023AB0: reorder registered activity-group pointers
// into ascending physical speaker bits. Null pointers and duplicate aliases
// follow native's first non-null search, rather than a fabricated permutation.
template<class Sample> void p2_remap_waveform_input(P2WaveformInput<Sample>& input) noexcept {
    constexpr std::uint32_t right_speakers = 0xA9249514U;
    const auto activity = input.speaker_mask;
    const auto physical = p2_waveform_speaker_mask(activity);
    std::array<Sample*, 32> output{};
    unsigned count = 0;
    for (unsigned bit = 0; bit < 32; ++bit) {
        if (!(physical & (1U << bit))) continue;
        Sample* selected = nullptr;
        unsigned source = 0;
        for (unsigned group = 0; group < 32 && !selected; ++group) {
            if (!(activity & (1U << group))) continue;
            const auto expanded = p2_waveform_speaker_mask(1U << group);
            if (expanded & (1U << bit)) {
                const unsigned offset = (right_speakers & (1U << bit)) ? 1 : 0;
                if (source + offset < input.channels.size()) selected = input.channels[source + offset];
            }
            source += (expanded & right_speakers) ? 2 : 1;
        }
        output[count++] = selected;
    }
    // Native copies only count pointers, preserving the unused tail.
    for (unsigned i = 0; i < count; ++i) input.channels[i] = output[i];
    input.channel_count = count;
    input.speaker_mask = physical;
}

// Windows24E90 / x86sub_10024910. The caller searches chunk waveform IDs
// using object word6. Streamset ID (word7) is a separate ACEW registration key.
// Visited records have their flags cleared even if no waveform matches.
template<class Sample> [[nodiscard]] P2WaveformInput<Sample>* p2_bind_object_waveform(
    const P2ChannelObjectMetadata& object,
    const std::vector<std::uint32_t>& waveform_ids,
    std::vector<P2WaveformInput<Sample>>& waveforms) noexcept {
    for (std::size_t i = 0; i < waveforms.size() && i < waveform_ids.size(); ++i) {
        auto& input = waveforms[i];
        input.format_flags = 0;
        if (waveform_ids[i] != object.waveform_id) continue;
        if (object.channel_mask_present) {
            input.speaker_mask = object.activity_mask;
            const auto without_lfe = object.activity_mask & ~8U;
            if (object.representation == 3 && without_lfe == 2) input.format_flags = 4;
            else if (object.representation == 1 && without_lfe == 2) input.format_flags = 2;
            else if (object.representation == 2 && (without_lfe == 7 || without_lfe == 2115))
                input.format_flags = 16;
            if (object.object_id == 256 && object.type1_certified) input.format_flags |= 8;
            p2_remap_waveform_input(input);
        }
        return &input;
    }
    return nullptr;
}

} // namespace dtsx

#pragma once

#include "dtsx/p2_waveform_binding.hpp"

namespace dtsx {

template<class Sample> struct P2ObjectWaveformContext final {
    std::vector<const P2ChannelObjectMetadata*> objects;
    std::vector<std::uint32_t> waveform_ids;
    std::vector<P2WaveformInput<Sample>> waveforms;
};

template<class Sample> struct P2ObjectWaveformPair final {
    const P2ChannelObjectMetadata* object = nullptr;
    P2WaveformInput<Sample>* waveform = nullptr;
};

// Windows24E90/x8624910. Pair storage belongs to the caller. A lookup miss
// writes the object pointer but retains the old waveform pointer, including
// a null pointer. Visited waveform flags are cleared by the single-object
// binder, even when no match is found. Output beyond count is untouched.
template<class Sample> [[nodiscard]] int p2_bind_object_waveforms(
    P2ObjectWaveformContext<Sample>* contexts, std::size_t context_count,
    P2ObjectWaveformPair<Sample>* pairs, std::size_t capacity,
    std::size_t& count) noexcept {
    if (context_count && !contexts) return -1001;
    std::size_t required = 0;
    for (std::size_t i = 0; i < context_count; ++i) {
        const auto& context = contexts[i];
        if (context.objects.size() > capacity - required
            || context.waveform_ids.size() < context.waveforms.size()) return -1001;
        for (const auto* object : context.objects) if (!object) return -1001;
        required += context.objects.size();
    }
    if (required && !pairs) return -1001;
    std::size_t at = 0;
    for (std::size_t i = 0; i < context_count; ++i) {
        auto& context = contexts[i];
        for (const auto* object : context.objects) {
            auto& pair = pairs[at++];
            pair.object = object;
            if (auto* waveform = p2_bind_object_waveform(*object,
                    context.waveform_ids, context.waveforms)) pair.waveform = waveform;
        }
    }
    count = at;
    return 0;
}

// Windows24E00/x8624890. The native x64 row has five written dwords,
// one retained alignment word, an auxiliary pointer and a waveform pointer.
// Preserve that retained word and rows whose rendering selector is above1.
template<class Sample> struct P2ApeObjectInput final {
    std::uint32_t object_id = 0;
    std::uint32_t reserved = 0;
    std::uint32_t channel_count = 0;
    std::uint32_t speaker_mask = 0;
    std::uint32_t flags = 0;
    std::uint32_t retained_alignment_word = 0;
    void* auxiliary = nullptr;
    P2WaveformInput<Sample>* waveform = nullptr;
};

template<class Sample> [[nodiscard]] int p2_make_ape_object_inputs(
    const P2ObjectWaveformPair<Sample>* pairs, std::size_t pair_count,
    P2ApeObjectInput<Sample>* output, std::size_t capacity,
    std::size_t& count) noexcept {
    if (pair_count && !pairs) return -1001;
    std::size_t required = 0;
    for (std::size_t i = 0; i < pair_count; ++i) {
        if (!pairs[i].object) return -1001;
        if (!pairs[i].object->full_mix) continue;
        if (required == capacity || !output
            || (pairs[i].object->rendering_selector <= 1U && !pairs[i].waveform)) return -1001;
        ++required;
    }
    std::size_t at = 0;
    for (std::size_t i = 0; i < pair_count; ++i) {
        const auto& object = *pairs[i].object;
        if (!object.full_mix) continue;
        auto& row = output[at++];
        if (object.rendering_selector > 1U) continue;
        row.object_id = object.object_id;
        row.reserved = 0;
        row.channel_count = object.channel_count;
        row.speaker_mask = pairs[i].waveform->speaker_mask;
        row.flags = 0;
        row.auxiliary = nullptr;
        row.waveform = pairs[i].waveform;
    }
    count = at;
    return 0;
}

// Windows24C00..24C48/x8624580: assemble ACEW triples for one audio
// chunk, retaining object order. Chunk index, waveform ID and streamset ID
// are three distinct keys. Neither active nor full-mix filters this list.
[[nodiscard]] inline std::vector<std::array<std::uint32_t, 3>>
p2_object_streamset_descriptors(const std::vector<const P2ChannelObjectMetadata*>& objects,
    std::uint32_t audio_chunk_index) {
    std::vector<std::array<std::uint32_t, 3>> result;
    for (const auto* object : objects)
        if (object && object->audio_chunk_index == audio_chunk_index)
            result.push_back(object->registration_descriptor());
    return result;
}

} // namespace dtsx

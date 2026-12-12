#pragma once

#include "dtsx/metadata_chunk.hpp"
#include "dtsx/decoder_audio_resources.hpp"
#include "dtsx/preliminary_metadata.hpp"

#include <array>
#include <optional>

namespace dtsx {

// 47E80 assigns primary F1 descriptors by slot within the physical parent stream.
class AudioPresentationBindingCache final {
public:
    // Report reallocation so decoded slot histories reset with their descriptors.
    bool prepare(const std::vector<MetadataChunkLocation>& chunks,
        const std::vector<DecoderAudioResourceAsset>* audio_resources = nullptr,
        std::uint8_t audio_parent = 0xFFU) {
        auto next_counts = counts_;
        std::array<bool, 5> seen{}, invalid{};
        for (const auto& chunk : chunks) {
            const auto owner = chunk.parent_stream;
            if (owner >= states_.size()) continue;
            if (!seen[owner]) next_counts[owner] = {};
            seen[owner] = true;
            invalid[owner] = invalid[owner] || !chunk.envelope.crc_valid;
            for (const auto& element : chunk.envelope.elements) {
                if (element.chunk_id >= 2U && element.chunk_id <= 4U) {
                    ++next_counts[owner][element.chunk_id - 2U];
                } else if (element.chunk_id == 241U) {
                    ++next_counts[owner][element.primary ? 3U : 4U];
                }
            }
        }
        if (audio_resources != nullptr && audio_parent < requested_audio_.size()) {
            requested_audio_[audio_parent] = *audio_resources;
        }
        bool grow = false;
        for (std::size_t owner = 0; owner < states_.size(); ++owner) {
            if (invalid[owner]) next_counts[owner] = counts_[owner];
            for (std::size_t pool = 0; pool < 5U; ++pool) {
                grow = grow || next_counts[owner][pool] > capacities_[owner][pool];
            }
            grow = grow || decoder_audio_resources_grow(requested_audio_[owner], allocated_audio_[owner]);
            enabled_[owner] = seen[owner] && !invalid[owner];
            next_slot_[owner] = 0;
            preceding_[owner].clear();
        }
        counts_ = next_counts;
        // 33300/5FFB0: growth reallocates descriptors; shrinking keeps allocated slots.
        if (grow) {
            capacities_ = counts_;
            allocated_audio_ = requested_audio_;
            states_ = {};
        }
        for (std::size_t owner = 0; owner < states_.size(); ++owner) {
            states_[owner].resize(capacities_[owner][3]);
        }
        return grow;
    }

    std::optional<AudioPresentationMetadata>* next(std::uint8_t owner) noexcept {
        if (owner >= states_.size() || !enabled_[owner]) return nullptr;
        const auto slot = next_slot_[owner]++;
        return slot < counts_[owner][3] && slot < states_[owner].size() ? &states_[owner][slot] : nullptr;
    }

    std::vector<AudioPresentationMetadata>* preceding(std::uint8_t owner) noexcept {
        return owner < states_.size() && enabled_[owner] ? &preceding_[owner] : nullptr;
    }

private:
    std::array<std::vector<DecoderAudioResourceAsset>, 5> requested_audio_, allocated_audio_;
    std::array<std::array<std::size_t, 5>, 5> counts_{}, capacities_{};
    std::array<std::vector<std::optional<AudioPresentationMetadata>>, 5> states_;
    std::array<std::vector<AudioPresentationMetadata>, 5> preceding_;
    std::array<std::size_t, 5> next_slot_{};
    std::array<bool, 5> enabled_{};
};

} // namespace dtsx

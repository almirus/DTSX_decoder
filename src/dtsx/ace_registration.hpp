#pragma once

#include "dtsx/speaker_mask.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace dtsx {

// ACEW RegisterObjs, Windows x64 24690: one 100-byte SDK descriptor.
// Register does not clear old channel/LFE entries; reset (247C0) does.
struct AceStreamsetRegistration final {
    std::array<std::uint32_t, 25> words{};

    void reset_channels() noexcept {
        for (std::size_t i = 5; i < words.size(); ++i) words[i] = 0;
    }

    bool register_channels(std::uint32_t id, std::uint32_t rate,
        std::uint32_t duration, std::uint32_t channels, std::uint32_t mask) {
        // Native storage has ten entries. Reject overflow before any writes.
        if (channels > 10 || speaker_count_from_activity_mask(mask) > 10)
            return false;
        words[0] = id; words[1] = rate; words[2] = duration;
        words[3] = channels;
        std::uint32_t physical = 0, group = 0;
        constexpr std::array<unsigned, 20> widths{
            1,2,2,1,1,2,2,1,1,2,2,2,1,2,1,2,1,2,2,2};
        for (unsigned activity = 0; activity < widths.size(); ++activity) {
            if (!(mask & (1U << activity))) continue;
            if (activity == 3 || activity == 12) words[15 + physical] = 1;
            for (unsigned c = 0; c < widths[activity]; ++c)
                words[5 + physical++] = group;
            ++group;
        }
        words[4] = group;
        return true;
    }

    // StreamsetDecoder_Decode: nth matching non-LFE width, or nth LFE
    // group irrespective of width, then validate the gathered pointer count.
    [[nodiscard]] std::vector<std::uint32_t> payload_channels(
        unsigned occurrence, unsigned width, bool lfe = false) const {
        if (words[3] > 10 || words[4] > 10) return {};
        std::array<unsigned, 10> counts{};
        std::array<bool, 10> low_frequency{};
        for (unsigned c = 0; c < words[3]; ++c) {
            const auto g = words[5 + c];
            if (g >= words[4]) return {};
            ++counts[g]; low_frequency[g] = low_frequency[g] || words[15 + c] != 0;
        }
        for (unsigned g = 0; g < words[4]; ++g) {
            if (low_frequency[g] != lfe || (!lfe && counts[g] != width)) continue;
            if (occurrence-- != 0) continue;
            std::vector<std::uint32_t> result;
            for (unsigned c = 0; c < words[3]; ++c)
                if (words[5 + c] == g) result.push_back(c);
            return result.size() == width ? result : std::vector<std::uint32_t>{};
        }
        return {};
    }
};

[[nodiscard]] inline std::vector<std::uint32_t> ace_payload_physical_channels(
    std::uint32_t mask, unsigned occurrence, unsigned width, bool lfe = false) {
    AceStreamsetRegistration registration;
    if (!registration.register_channels(0, 0, 0,
            speaker_count_from_activity_mask(mask), mask)) return {};
    return registration.payload_channels(occurrence, width, lfe);
}

} // namespace dtsx

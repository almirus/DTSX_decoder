#pragma once

#include <array>
#include <cstdint>
#include <vector>

namespace dtsx {

struct DecoderCodecResources final {
    std::uint32_t codecs = 0;
    std::int32_t channels = 0;
    std::int32_t channel_sets = 0;
    std::uint32_t reserved = 0;
};

struct DecoderPrimaryAudioSources final {
    std::array<std::uint32_t, 10> present{}; // native component flags, +0..24
    std::uint32_t coding_mode = 0;
    DecoderCodecResources extended_channels; // +16C8/+16CC
    DecoderCodecResources xll;               // +1708/+170C, mode0
    DecoderCodecResources xll_only;          // +16B8/+16BC, mode1
    DecoderCodecResources lbr;               // +16E8/+16EC, mode0
    DecoderCodecResources lbr_only;          // +16B0/+16B4, mode2
};

// 7CD00: base resources precede metadata additions; XLL/LBR replace counts.
inline DecoderCodecResources decoder_primary_audio_resources(
    const DecoderPrimaryAudioSources& source, bool asset_enabled) noexcept {
    DecoderCodecResources result;
    const auto& present = source.present;
    if (present[0]) { result.codecs |= 1U; result.channels = 5; }
    if (present[2]) { result.codecs |= 2U; ++result.channels; }
    if (present[3]) {
        result.codecs |= 4U;
        result.channels += source.extended_channels.channels;
        result.channel_sets += source.extended_channels.channel_sets;
    }
    if (present[1]) result.codecs |= 8U;
    if (!asset_enabled) return result;
    const auto replace = [&result](std::uint32_t codec, const DecoderCodecResources& geometry) {
        result.codecs |= codec;
        result.channels = geometry.channels;
        result.channel_sets = geometry.channel_sets;
    };
    if (source.coding_mode == 0U) {
        if (present[4]) { result.codecs |= 0x10U; result.channels = 5; result.channel_sets = 0; }
        if (present[6]) {
            result.codecs |= 0x40U;
            result.channels += source.extended_channels.channels;
            result.channel_sets += source.extended_channels.channel_sets;
        }
        if (present[7]) result.codecs |= 0x80U;
        if (present[9]) replace(0x20U, source.xll);
        if (present[5]) result.codecs |= 0x100U;
        if (present[8]) replace(0x200U, source.lbr);
    } else if (source.coding_mode == 1U && present[9]) replace(0x20U, source.xll_only);
    else if (source.coding_mode == 2U && present[8]) replace(0x200U, source.lbr_only);
    return result;
}

// 33300 asset record, native+54..CC; unnamed flags retain their native ordering.
struct DecoderAudioResourceAsset final {
    std::array<std::uint32_t, 7> flags{};
    std::uint32_t object_decoder_count = 0;
    DecoderCodecResources primary;
    std::array<DecoderCodecResources, 4> objects{};
    std::array<std::uint32_t, 3> object_buffers{};
};
static_assert(sizeof(DecoderAudioResourceAsset) == 0x7CU);

inline bool decoder_codec_resources_grow(const DecoderCodecResources& requested,
    const DecoderCodecResources& allocated) noexcept {
    return (requested.codecs | allocated.codecs) != allocated.codecs
        || requested.channels > allocated.channels
        || requested.channel_sets > allocated.channel_sets;
}

// 4A150: the legacy Core-only resource preset is used only without render metadata/objects.
inline bool decoder_audio_resources_core_only(
    const std::vector<DecoderAudioResourceAsset>& assets) noexcept {
    for (const auto& asset : assets) {
        if (asset.flags[0] == 0U || asset.flags[4] == 1U || asset.flags[5] == 1U
            || asset.flags[1] == 1U || asset.flags[2] == 1U || asset.object_decoder_count != 0U) return false;
    }
    return true;
}

inline bool decoder_audio_resources_grow(
    const std::vector<DecoderAudioResourceAsset>& requested,
    const std::vector<DecoderAudioResourceAsset>& allocated) noexcept {
    if (requested.size() > allocated.size()) return true;
    for (std::size_t i = 0; i < requested.size(); ++i) {
        const auto& next = requested[i];
        const auto& old = allocated[i];
        if (next.flags[0] == 1U && (old.flags[0] == 0U
            || (old.flags[0] == 1U && decoder_codec_resources_grow(next.primary, old.primary)))) return true;
        if (next.object_decoder_count > old.object_decoder_count
            || next.object_decoder_count > next.objects.size()) return true;
        for (std::size_t object = 0; object < next.object_decoder_count; ++object) {
            if (decoder_codec_resources_grow(next.objects[object], old.objects[object])) return true;
        }
        for (std::size_t flag = 1; flag < next.flags.size(); ++flag) {
            if (next.flags[flag] == 1U && old.flags[flag] == 0U) return true;
        }
        if (next.flags[2] == 1U && old.flags[2] == 1U) {
            for (std::size_t buffer = 0; buffer < next.object_buffers.size(); ++buffer) {
                if (next.object_buffers[buffer] > old.object_buffers[buffer]) return true;
            }
        }
    }
    return false;
}

} // namespace dtsx

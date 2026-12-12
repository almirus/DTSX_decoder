#pragma once

#include "dtsx/decoder_audio_resources.hpp"
#include "dtsx/metadata_audio_binding.hpp"

namespace dtsx {

struct MetadataAudioResourceGroup final {
    std::vector<const MetadataAudioBinding*> metadata;
    std::vector<const MetadataAudioLink*> audio;
};

inline bool metadata_audio_bed_source(std::uint8_t type) noexcept {
    return type == 0x40U || type == 0x45U || type == 0x49U || type == 0x4AU;
}

// 7CA10 receives the leading bed rows from 7CE90; it keeps every source copy.
inline MetadataAudioResourceGroup metadata_audio_bed_group(
    const std::vector<MetadataAudioBinding>& selected, const std::vector<MetadataAudioLink>& producers) {
    MetadataAudioResourceGroup group;
    for (const auto& record : selected) {
        const auto links = metadata_audio_links(record, producers);
        if (!links.empty() && !metadata_audio_bed_source(links.front()->type)) break;
        group.metadata.push_back(&record);
        group.audio.insert(group.audio.end(), links.begin(), links.end());
    }
    return group;
}

// 7CE90: physical pointer identity suppresses adjacent repeats across rows.
inline std::vector<MetadataAudioResourceGroup> metadata_audio_object_groups(
    const std::vector<MetadataAudioBinding>& selected, const std::vector<MetadataAudioLink>& producers) {
    std::vector<MetadataAudioResourceGroup> groups;
    const MetadataAudioLink* previous = nullptr;
    for (const auto& record : selected) {
        const auto links = metadata_audio_links(record, producers);
        if (groups.empty() && (links.empty() || metadata_audio_bed_source(links.front()->type))) continue;
        for (const auto* link : links) {
            if (link == previous) continue;
            if (!metadata_audio_bed_source(link->type)) groups.emplace_back();
            groups.back().audio.push_back(link);
            previous = link;
        }
        groups.back().metadata.push_back(&record);
    }
    for (auto& group : groups) {
        const auto aux = std::find_if(group.audio.begin(), group.audio.end(),
            [](const auto* link) { return link->type == 0x49U; });
        if (aux != group.audio.end()) group.audio.erase(aux);
    }
    return groups;
}

// 7CB60/4AC30: allocation requirements are independent of decoded PCM width.
inline bool metadata_audio_object_resources(const MetadataAudioResourceGroup& group,
    const std::vector<MetadataAudioBinding>& selected, bool primary_override,
    DecoderCodecResources& output) noexcept {
    output = {};
    if (group.audio.empty()) return false;
    switch (group.audio.front()->type) {
    case 0x40: case 0x41: output.codecs = 0x800U; break;
    case 0x44: case 0x45: output.codecs = 0x400U; break;
    case 0x46: case 0x47: case 0x48: case 0x4A: output.codecs = 0x2000U; break;
    default: return false;
    }
    bool objects = false;
    for (const auto* record : group.metadata) {
        if (record->tag == 2U || record->tag == 3U) {
            output.channels += record->channel_count;
            ++output.channel_sets;
        }
        objects |= record->tag == 241U;
    }
    if (objects) {
        auto bed = selected.rbegin();
        while (bed != selected.rend() && bed->tag == 241U) ++bed;
        if (bed == selected.rend()) {
            output.channels = primary_override ? 32 : 14;
            output.channel_sets = primary_override ? 16 : 14;
        } else {
            output.channels = 16 - static_cast<int>(speaker_count_from_activity_mask(bed->speaker_activity_mask & 0xFFFFEFF7U));
            output.channel_sets = output.channels;
        }
    }
    return true;
}

// 4AB89..4AC1B: metadata bed capacity adds to the base codec requirements.
inline bool add_metadata_audio_bed_resources(const MetadataAudioResourceGroup& group,
    const std::vector<MetadataAudioBinding>& selected, bool primary_override,
    DecoderCodecResources& primary) noexcept {
    if (group.audio.empty()) return true;
    DecoderCodecResources added;
    if (!metadata_audio_object_resources(group, selected, primary_override, added)) return false;
    if (added.codecs == 0x2000U) primary.codecs |= 0x200U;
    else {
        primary.codecs |= added.codecs == 0x800U ? 0x40U : 0x20U;
        primary.channels = (std::min)(primary.channels + added.channels, 13);
        primary.channel_sets = (std::min)(primary.channel_sets + added.channel_sets,
            added.codecs == 0x800U ? 32 : 16);
    }
    return true;
}

} // namespace dtsx

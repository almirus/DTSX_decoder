#pragma once

#include "dtsx/preliminary_metadata.hpp"
#include "dtsx/speaker_mask.hpp"
#include <algorithm>
#include <cstdint>
#include <vector>

namespace dtsx {

struct MetadataAudioLink final {
    std::uint8_t type = 0;
    std::uint8_t owner = 0;
    std::uint8_t id = 0;
};

// 7AE80 scans one association byte per declared extent, independently of codec.
inline bool unpack_metadata_audio_producers(bitstream::Cursor source, std::uint8_t association_mode,
    const std::vector<std::uint8_t>& types, const std::vector<std::uint16_t>& extents,
    std::vector<MetadataAudioLink>& output) {
    if (types.size() != extents.size()) return false;
    const unsigned owner_bits = association_mode == 1U ? 0U : association_mode == 2U ? 1U
        : association_mode == 3U || association_mode == 4U ? 2U : 3U;
    std::vector<MetadataAudioLink> next;
    next.reserve(types.size());
    for (std::size_t i = 0; i < types.size(); ++i) {
        if (!extents[i] || extents[i] > source.remaining_bits() / 8U) return false;
        const auto header = source.extract_unsigned(8U);
        next.push_back({types[i], static_cast<std::uint8_t>(header >> (8U - owner_bits)),
            static_cast<std::uint8_t>(header & ((1U << (8U - owner_bits)) - 1U))});
        source.fast_forward(static_cast<std::int32_t>(8U * (extents[i] - 1U)));
    }
    if (!source.valid()) return false;
    output = std::move(next);
    return true;
}

// 7C510/7BDB0 record fields consumed by selection, validation and resource sizing.
struct MetadataAudioBinding final {
    std::uint8_t tag = 0;                 // +4
    std::uint8_t association = 0;         // +5
    std::uint32_t selectable = 0;        // +C
    std::uint8_t format = 0;              // +10
    std::uint8_t presentation = 0;        // +11
    std::uint32_t independent = 0;       // +14
    std::uint8_t configuration = 0;       // +20
    std::uint32_t speaker_activity_mask = 0; // +24
    std::uint32_t primary = 0;           // +60
    std::uint8_t channel_count = 0;      // +61, type2/3/4
    std::uint8_t channel_audio_id = 0;    // +62, type2/3
    std::uint8_t legacy_audio_id = 0;     // +68, type1
    std::vector<std::uint8_t> waveform_ids; // +6A/+75, primary F1
    std::vector<MetadataAudioLink> audio;
};

// 7AE80: metadata order builds the producer pool. Copies remain distinct, and
// the original physical count is checked between records, not between sources.
inline std::vector<MetadataAudioLink> metadata_audio_producer_pool(
    const std::vector<MetadataAudioBinding>& records, const std::vector<MetadataAudioLink>& physical) {
    std::vector<MetadataAudioLink> result;
    for (const auto& record : records) {
        if (result.size() >= physical.size()) break;
        for (const auto& producer : physical) {
            if (producer.owner != record.association) continue;
            const bool match = (record.tag == 2U || record.tag == 3U)
                ? producer.id == record.channel_audio_id
                : record.tag == 241U && record.primary == 1U
                    && std::find(record.waveform_ids.begin(), record.waveform_ids.end(), producer.id) != record.waveform_ids.end();
            if (match) result.push_back(producer);
        }
    }
    return result;
}

// 7C510 resource scan. It reads common fields and waveform references, not
// spatial bodies; its cached/LnD handling is separate from the 46A30 decoder.
inline bool unpack_metadata_audio_binding(bitstream::Cursor source, std::uint8_t association_mode,
    MetadataAudioBinding& output, const std::vector<MetadataAudioBinding>* preceding = nullptr) {
    if (!association_mode) return false;
    const auto header = unpack_preliminary_metadata_header(source, association_mode);
    MetadataAudioBinding next;
    next.tag = header.chunk_id;
    next.primary = (header.chunk_id & 0x80U) ? static_cast<unsigned>(header.primary) : header.selector;
    next.format = 2U;
    next.association = static_cast<std::uint8_t>(header.raw_flags >>
        (association_mode == 1U ? 8U : association_mode == 2U ? 7U : association_mode <= 4U ? 6U : 5U));
    const auto mask = [&source]() { const auto width = 4U * (source.extract_unsigned(3U) + 1U); return source.extract_unsigned(width); };
    if (next.tag == 241U) {
        if (next.primary) {
            next.presentation = static_cast<std::uint8_t>(source.extract_unsigned(4U));
            next.selectable = source.extract_unsigned(1U);
            next.format = static_cast<std::uint8_t>(source.extract_unsigned(4U) + 1U);
            source.fast_forward(1);
            if (source.extract_unsigned(1U)) source.fast_forward(1);
            unsigned count = 0, width = 0, shared = 0;
            bool groups = false;
            if (header.short_form) source.fast_forward(4);
            else if (source.extract_unsigned(1U)) {
                count = source.extract_unsigned(4U) + 1U;
                if (source.extract_unsigned(1U)) source.fast_forward(4);
                else {
                    if (source.extract_unsigned(1U)) source.fast_forward(11);
                    const bool channels = source.extract_unsigned(1U) != 0U;
                    if (channels) {
                        next.independent = source.extract_unsigned(1U);
                        source.fast_forward(2);
                        next.configuration = static_cast<std::uint8_t>(source.extract_unsigned(next.independent ? 3U : 4U));
                        next.speaker_activity_mask = mask();
                        if (source.extract_unsigned(1U)) source.fast_forward(6);
                        if (source.extract_unsigned(1U)) source.fast_forward(6);
                    } else if (source.extract_unsigned(1U)) next.speaker_activity_mask = mask();
                    groups = source.extract_unsigned(1U) != 0U;
                    if (groups) {
                        const auto group_count = source.extract_unsigned(3U) + 1U;
                        const auto relations = channels ? source.extract_unsigned(4U) + 1U : 0U;
                        for (unsigned i = 0; i < group_count; ++i) {
                            source.fast_forward(3);
                            const auto bits = channels ? source.extract_unsigned(3U) : 0U;
                            // 7C069/7C073 skip two width fields before the relation table.
                            source.fast_forward(static_cast<std::int32_t>(bits * (relations + 2U)));
                        }
                    }
                    if (channels && source.extract_unsigned(1U)) source.fast_forward(6);
                }
                width = source.extract_unsigned(2U);
                shared = source.extract_unsigned(1U);
                source.fast_forward(1);
            }
            next.waveform_ids.assign(count, 0U);
            for (unsigned i = 0; i < count; ++i) {
                const bool present = source.extract_unsigned(1U) != 0U;
                if (shared) source.fast_forward(static_cast<std::int32_t>(2U * (width + 2U)));
                if (!shared || present) {
                    next.waveform_ids[i] = static_cast<std::uint8_t>(source.extract_unsigned(width + 2U));
                    source.fast_forward(static_cast<std::int32_t>(width + 3U));
                }
                if (!present) continue;
                const auto mode = source.extract_unsigned(2U);
                const auto waveforms = source.extract_unsigned(width + 1U) + 1U;
                source.fast_forward(static_cast<std::int32_t>(2U * waveforms));
                if (mode < 2U) {
                    if (source.extract_unsigned(1U)) source.fast_forward(4);
                    if (source.extract_unsigned(3U) > 3U) source.fast_forward(6);
                    source.fast_forward(static_cast<std::int32_t>(3U * waveforms));
                }
                if (groups && source.extract_unsigned(1U)) source.fast_forward(4);
            }
        } else source.fast_forward(3);
    } else if (next.tag >= 2U && next.tag <= 4U) {
        std::uint32_t reference_mask = 0;
        next.selectable = source.extract_unsigned(1U);
        next.format = static_cast<std::uint8_t>(source.extract_unsigned(4U) + 1U);
        next.presentation = static_cast<std::uint8_t>(source.extract_unsigned(4U));
        if (source.extract_unsigned(1U)) source.fast_forward(1);
        next.independent = source.extract_unsigned(1U);
        if (next.independent) {
            source.fast_forward(2);
            next.configuration = static_cast<std::uint8_t>(source.extract_unsigned(3U));
            reference_mask = mask();
        } else {
            next.configuration = static_cast<std::uint8_t>(source.extract_unsigned(4U));
            if (preceding) for (const auto& previous : *preceding) {
                if ((previous.tag != 241U || previous.primary == 1U)
                    && previous.association == next.association && previous.presentation == next.configuration) {
                    reference_mask = previous.speaker_activity_mask;
                    break;
                }
            }
        }
        if (source.extract_unsigned(1U)) {
            source.fast_forward(6);
            if (source.extract_unsigned(1U)) source.fast_forward(6);
        }
        next.speaker_activity_mask = mask();
        if (next.tag <= 3U) {
            next.channel_audio_id = static_cast<std::uint8_t>(source.extract_unsigned(5U));
            source.fast_forward(6);
            const bool first = source.extract_unsigned(1U) != 0U;
            const bool second = source.extract_unsigned(1U) != 0U;
            if (second) source.fast_forward(6);
            if (first && second && source.extract_unsigned(1U)) source.fast_forward(6);
        } else source.fast_forward(4);
        next.channel_count = static_cast<std::uint8_t>(next.tag == 3U
            ? source.extract_unsigned(4U) + 1U
            : speaker_count_from_activity_mask(next.speaker_activity_mask & ~reference_mask));
    } else if (next.tag == 1U) {
        next.presentation = static_cast<std::uint8_t>(source.extract_unsigned(4U));
        source.fast_forward(1);
        next.selectable = source.extract_unsigned(1U);
        next.format = static_cast<std::uint8_t>(source.extract_unsigned(4U) + 1U);
        // 7C77D retains the legacy selector here rather than the explicit mask.
        if (!source.extract_unsigned(2U)) (void)mask();
        else next.speaker_activity_mask = 2U;
        next.legacy_audio_id = static_cast<std::uint8_t>(source.extract_unsigned(3U));
    } else return false;
    if (!source.valid()) return false;
    output = std::move(next);
    return true;
}

// 7AA30: visited entries survive an exhausted search, and the selected slot is
// marked immediately. Secondary F1 bypasses the association/format checks.
inline const MetadataAudioBinding* next_metadata_audio_binding(
    const std::vector<MetadataAudioBinding>& records, unsigned independent,
    unsigned format, std::uint8_t association, std::uint8_t configuration,
    std::vector<std::uint8_t>& visited, bool primary_override) noexcept {
    if (visited.size() < records.size()) return nullptr;
    for (std::size_t i = 0; i < records.size(); ++i) {
        if (visited[i]) continue;
        const auto& record = records[i];
        const bool f1 = record.tag == 241U;
        if (!(f1 && record.primary == 0U)) {
            const bool simple = record.tag == 1U || (primary_override && f1 && record.primary == 1U);
            if (record.association != association) continue;
            if (!simple && (record.independent != independent || record.configuration != configuration)) continue;
            if (record.selectable == 1U) {
                if (record.format != format) continue;
            } else if (record.selectable != 0U || record.format > format) continue;
            if (!simple && !f1 && (record.tag < 2U || record.tag > 4U)) continue;
        }
        visited[i] = 1U;
        return &record;
    }
    return nullptr;
}

// 7A860: match physical producers in their stored order. A preceding type49
// entry with the same ID moves behind the new match; duplicates remain visible.
inline std::vector<const MetadataAudioLink*> metadata_audio_links(
    const MetadataAudioBinding& record, const std::vector<MetadataAudioLink>& producers) {
    std::vector<const MetadataAudioLink*> result;
    for (const auto& producer : producers) {
        if (producer.owner != record.association) continue;
        bool match = false;
        if (record.tag == 1U) match = producer.id == record.legacy_audio_id;
        else if (record.tag == 2U || record.tag == 3U) match = producer.id == record.channel_audio_id;
        else if (record.tag == 241U && record.primary == 1U) {
            match = std::find(record.waveform_ids.begin(), record.waveform_ids.end(), producer.id) != record.waveform_ids.end();
        }
        if (!match) continue;
        result.push_back(&producer);
        const auto count = result.size();
        if (record.tag != 1U && count > 1U && result[count - 2U]->type == 0x49U
            && result[count - 2U]->id == producer.id) std::swap(result[count - 2U], result[count - 1U]);
    }
    return result;
}

// 7AB60: the first linked record selects the presentation used for subsequent
// dependent records. Secondary F1 has no audio links and leaves that selection.
inline std::vector<MetadataAudioBinding> collect_metadata_audio_bindings(
    const std::vector<MetadataAudioBinding>& records, const std::vector<MetadataAudioLink>& producers,
    unsigned format, std::uint8_t association, std::uint8_t configuration, bool primary_override) {
    std::vector<MetadataAudioBinding> result;
    std::vector<std::uint8_t> visited(records.size());
    unsigned independent = 1U;
    while (const auto* record = next_metadata_audio_binding(records, independent, format,
            association, configuration, visited, primary_override)) {
        result.push_back(*record);
        auto& linked = result.back();
        linked.audio.clear();
        if (record->tag == 241U && record->primary == 0U) continue;
        for (const auto* producer : metadata_audio_links(*record, producers)) linked.audio.push_back(*producer);
        independent = 0U;
        configuration = record->presentation;
    }
    return result;
}

// 7C7D0: type49 is excluded from duplicate tests, but cannot be the sole
// audio link of a type2/3 or primary F1 record. Identity is owner+ID, not type.
inline bool valid_metadata_audio_bindings(const std::vector<MetadataAudioBinding>& records) noexcept {
    for (const auto& record : records) {
        if (record.tag != 2U && record.tag != 3U && !(record.tag == 241U && record.primary == 1U)) continue;
        const auto& links = record.audio;
        if (links.empty() || (links.size() == 1U && links[0].type == 0x49U)) return false;
        for (std::size_t i = 0; i < links.size(); ++i) {
            if (links[i].type == 0x49U) continue;
            for (std::size_t j = i + 1U; j < links.size(); ++j) {
                if (links[j].type != 0x49U && links[i].owner == links[j].owner && links[i].id == links[j].id) return false;
            }
        }
    }
    return true;
}

} // namespace dtsx

#pragma once

#include "dtsx/p2_object_metadata.hpp"
#include "dtsx/p2_metadata_chunk.hpp"

#include <cstddef>
#include <cstdint>
#include <array>
#include <vector>

namespace dtsx {

constexpr std::uint32_t kUhdSyncFrameWord = 0x40411BF2U;
constexpr std::uint32_t kUhdNonSyncFrameWord = 0x71C442E8U;
constexpr std::uint32_t kUhdSyncFrameWord16LE = 0x4140F21BU;
constexpr std::uint32_t kUhdNonSyncFrameWord16LE = 0xC471E842U;

struct UhdChunk final {
    std::uint32_t index = 0U;
    std::uint32_t id = 0U;
    std::uint32_t offset = 0U;
    std::uint32_t size = 0U;
    bool crc_present = false;
};

struct UhdFrameHeader final {
    struct StaticLndMetadata final {
        struct DrcPreset final {
            bool curve_present = false;
            std::uint32_t curve_index = 0U;
            // Index 15 encodes seven parameters in mixed radix.
            std::array<std::uint32_t, 7U> custom_curve{};
            bool custom_levels_present = false;
            std::array<std::uint32_t, 6U> custom_levels{};
        };
        std::uint32_t long_term_loudness_index = 0U;
        std::uint32_t control_selector = 0U;
        std::array<DrcPreset, 3U> drc_presets{};
    };
    struct MetadataObjectAssociation final {
        std::uint32_t object_id = 0U;
        std::uint32_t representation_type = 0U;
        std::uint32_t audio_chunk_index = 0U;
        std::uint32_t navigation_index = 0U;
        std::uint32_t channel_layout_index = 0U;
        std::uint32_t channel_activity_mask = 0U;
        // Generic UHD probe associations. These are distinct from the native
        // P2 channel-object record below; its streamset descriptor is carried
        // by P2ChannelObjectMetadata, independently of object type.
        std::uint32_t registration_channel_count = 0U;
        std::uint32_t registration_layout_mask = 0U;
        std::array<std::uint32_t, 3U> registration_descriptor{};
    };
    struct ThreeDObjectMetadata final {
        std::uint32_t object_id = 0U;
        std::uint32_t layout_mask = 0U;
        // Native dtsx2ExtractREObjectMD returns the selected layout's speaker
        // count alongside the mask; it sizes the per-layout speaker sets.
        std::uint32_t speaker_count = 0U;
        std::vector<std::uint32_t> speaker_indices;
    };
    bool sync_frame = false;
    bool full_channel_based_mix = false;
    std::uint32_t major_version = 0U;
    std::uint32_t minor_version = 0U;
    std::uint32_t ftoc_size = 0U;
    std::uint32_t frame_size = 0U;
    std::uint32_t base_duration = 0U;
    std::uint32_t frame_duration = 0U;
    std::uint32_t clock_rate = 0U;
    std::uint32_t sample_rate = 0U;
    std::uint32_t samples_per_channel = 0U;
    std::uint32_t channel_layout_index = 0U;
    std::uint32_t speaker_activity_mask = 0U;
    bool type1_certified_content = false;
    bool has_full_mix_object_metadata = false;
    bool full_mix_object_metadata_updated = false;
    bool full_mix_object_metadata_parse_failed = false;
    P2ChannelObjectMetadata full_mix_object_metadata;
    std::vector<UhdChunk> metadata_chunks;
    std::vector<UhdChunk> audio_chunks;
    // Raw metadata chunk payloads are retained for the P2 MDE/object pass.
    // The FTOC only describes their extents; MDE unpacking consumes the
    // payload bitstream separately from ACE audio chunks.
    std::vector<std::vector<std::uint8_t>> metadata_payloads;
    // Object IDs from native P2 metadata chunk type 1 (Table 6-2/6-6).
    // Empty means that the chunk was absent or its object-list fields were
    // not complete in the available frame, not that the stream has zero
    // objects.
    std::uint32_t metadata_audio_presentation_index = 0U;
    // Static LnD survives frames without an update (MDChunk_UnpackMDChunk).
    // Keep effective validity separate from this frame's update flag.
    bool has_static_lnd_metadata = false;
    bool static_lnd_metadata_updated = false;
    StaticLndMetadata static_lnd_metadata;
    std::vector<std::uint32_t> metadata_object_ids;
    std::vector<MetadataObjectAssociation> metadata_object_associations;
    // Representation types 4/5 use the native 3D-object metadata branch;
    // they do not carry the channel-mask association fields below.
    bool has_3d_object_metadata = false;
    std::vector<ThreeDObjectMetadata> three_d_object_metadata;
    // Associations whose MDE audio-chunk index cannot be resolved by the
    // native two-entry DTSX2_MDE_GetAudioChunk contract are retained for
    // diagnostics instead of being silently treated as decoded PCM.
    std::vector<std::uint32_t> unresolved_object_audio_chunk_indices;
};

struct UhdFrameParserState final {
    bool initialized = false;
    bool full_channel_based_mix = false;
    std::uint32_t major_version = 0U;
    std::uint32_t minor_version = 0U;
    std::uint32_t base_duration = 0U;
    std::uint32_t frame_duration = 0U;
    std::uint32_t clock_rate = 0U;
    std::uint32_t sample_rate = 0U;
    std::uint32_t audio_presentation_count = 0U;
    bool interact_obj_limits_present = false;
    std::vector<bool> presentation_selectable;
    std::vector<std::uint32_t> presentation_explicit_list_masks;
    struct AudioChunk final {
        std::uint32_t index = 0U;
        std::uint32_t id = 0U;
        bool present = false;
    };
    std::vector<AudioChunk> audio_chunks;
    // Retained diagnostic field; the inspected P2 parser treats the tail as
    // opaque reserved bits and never enables persistent PBR parsing.
    bool pbr_smoothing_enabled = false;
    std::array<bool, 32U> static_lnd_metadata_valid{};
    std::array<UhdFrameHeader::StaticLndMetadata, 32U> static_lnd_metadata{};
    struct FullMixLayout final {
        std::uint32_t index = 0U;
        std::uint32_t activity_mask = 0U;
        bool type1_certified = false;
    };
    // MDE's static object/layout state survives non-sync access units.
    std::array<FullMixLayout, 32U> full_mix_layouts{};
    std::uint32_t full_mix_presentation = 0U;
    std::array<bool, 32U> full_mix_object_valid{};
    std::array<P2ChannelObjectMetadata, 32U> full_mix_objects{};
    P2FullMixMetadataState<UhdFrameHeader::StaticLndMetadata> full_mix_metadata;
};

enum class UhdHeaderParseResult {
    NeedMoreData,
    Complete,
    Invalid,
    Unsupported,
};

[[nodiscard]] bool parse_uhd_full_mix_metadata(
    const std::vector<std::uint8_t>& frame,
    UhdFrameHeader& header) noexcept;

[[nodiscard]] UhdHeaderParseResult parse_uhd_frame_header(
    const std::vector<std::uint8_t>& bytes,
    UhdFrameParserState& state,
    UhdFrameHeader& header) noexcept;

} // namespace dtsx

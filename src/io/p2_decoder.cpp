#include "dtsx/ace_waveform_geometry.hpp"
#include "io/p2_ape_input.hpp"
#include "io/p2_decoder.hpp"

#include "app/object_frame_decoder.hpp"
#include "app/progress.hpp"
#include "audio/layout.hpp"
#include "dtsx/ace_frame.hpp"
#include "dtsx/ace_lfe.hpp"
#include "dtsx/ace_registration.hpp"
#include "dtsx/p2_object_binding.hpp"
#include "dtsx/ace_pcm.hpp"
#include "dtsx/ace_stream.hpp"
#include "dtsx/speaker_mask.hpp"
#include "dtsx/uhd_frame.hpp"
#include "io/damf_writer.hpp"
#include "io/dts_frame_reader.hpp"
#include "io/p2_pcm_alignment.hpp"
#include "io/p2_pcm_limiter.hpp"
#include "io/p2_lnd.hpp"
#include "io/p2_player_recovery.hpp"
#include "io/p2_player_output_profile.hpp"
#include "io/p2_upmix_player.hpp"
#include "dtsx/ace_spectral_payload.hpp"
#include "dtsx/ace_synthesis_i32.hpp"
#include "dtsx/ace_mdct.hpp"
#include "dtsx/ace_lts.hpp"
#include "dtsx/ace_deemphasis.hpp"
#include "io/object_stem_writer.hpp"
#include "io/wav_writer.hpp"
#include "render/object_audio_renderer.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#endif

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cmath>
#include <cstdlib>
#include <cwctype>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>
#include <unordered_map>
#include <map>
#include <set>

namespace dtsx_decode {
namespace {

// The embedded DTSXDecoder.dll oracle exists only in the Windows build.  The
// internal ACE decoder below is fully portable and is the product default, so a
// non-Windows build compiles the same translation unit without the oracle.
#ifdef _WIN32
using NativeGetSize = unsigned(__cdecl*)(int);
using NativeCreate = int(__cdecl*)(void**, int, void*);
using NativeDecode = int(__cdecl*)(void*, void*, void**, void*);
using NativeSetParameter =
    int(__cdecl*)(void*, int, unsigned*, unsigned);
using NativeDestroy = int(__cdecl*)(void*);

constexpr std::uintptr_t kGetSizeRva = 0x1A7D0U;
constexpr std::uintptr_t kCreateRva = 0x1A870U;
constexpr std::uintptr_t kDecodeRva = 0x1A3F0U;
constexpr std::uintptr_t kSetParameterRva = 0x1AB30U;
constexpr std::uintptr_t kDestroyRva = 0x1A780U;
#endif

class InternalAceDecodeError final : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

#ifdef _WIN32
template <class Function>
Function native_function(HMODULE module, std::uintptr_t rva) {
    return reinterpret_cast<Function>(
        reinterpret_cast<std::uintptr_t>(module) + rva);
}

// The native oracle is the differential reference for the regression gates, not
// a decoding dependency: the internal ACE decoder below produces authoritative
// PCM on its own.  It is therefore an external file instead of an embedded
// resource, so the shipped decoder contains no DTSXDecoder.dll at all.
[[nodiscard]] std::filesystem::path resolve_p2_oracle_path(
    const std::filesystem::path& configured) {
    // LoadLibraryExW rejects the LOAD_LIBRARY_SEARCH_* flags with a relative
    // path (ERROR_INVALID_PARAMETER), so every candidate is resolved first.
    const auto absolute = [](const std::filesystem::path& path) {
        std::error_code error;
        const std::filesystem::path resolved =
            std::filesystem::weakly_canonical(path, error);
        if (!error && !resolved.empty()) {
            return resolved;
        }
        std::error_code fallback_error;
        const std::filesystem::path fallback =
            std::filesystem::absolute(path, fallback_error);
        return fallback_error ? path : fallback;
    };
    const auto usable = [](const std::filesystem::path& path) {
        std::error_code error;
        return std::filesystem::is_regular_file(path, error);
    };
    if (!configured.empty()) {
        if (usable(configured)) {
            return absolute(configured);
        }
        throw std::runtime_error(
            "P2 oracle DLL does not exist: " + configured.string());
    }
    if (const char* environment = std::getenv("DTSX_P2_ORACLE_DLL")) {
        const std::filesystem::path from_environment(environment);
        if (usable(from_environment)) {
            return absolute(from_environment);
        }
        throw std::runtime_error(
            "DTSX_P2_ORACLE_DLL points to a missing file: "
            + from_environment.string());
    }
    std::array<wchar_t, 32768> executable_path{};
    const DWORD length = GetModuleFileNameW(
        nullptr,
        executable_path.data(),
        static_cast<DWORD>(executable_path.size()));
    if (length != 0U && length < executable_path.size()) {
        const std::filesystem::path directory =
            std::filesystem::path(
                std::wstring(executable_path.data(), length)).parent_path();
        const std::array<std::filesystem::path, 3> candidates{{
            directory / L"DTSXDecoder.dll",
            // Repository build layout: bin\Release\dtsx-decode.exe next to
            // bin\win\x64\DTSXDecoder.dll.
            directory / L".." / L"win" / L"x64" / L"DTSXDecoder.dll",
            // Regression harnesses are built into out\, so one level up plus
            // bin\win\x64 reaches the same repository location.
            directory / L".." / L"bin" / L"win" / L"x64"
                / L"DTSXDecoder.dll",
        }};
        for (const std::filesystem::path& candidate : candidates) {
            if (usable(candidate)) {
                return absolute(candidate);
            }
        }
    }
    throw std::runtime_error(
        "the native P2 oracle DTSXDecoder.dll is not embedded and was not "
        "found; pass --p2-oracle-dll PATH or set DTSX_P2_ORACLE_DLL to enable "
        "--p2-decoder dll/internal (the default --p2-decoder internal-only "
        "needs no oracle)");
}
#endif // _WIN32

bool is_elementary_dts(const std::filesystem::path& path) {
    std::wstring extension = path.extension().wstring();
    std::transform(
        extension.begin(),
        extension.end(),
        extension.begin(),
        [](wchar_t value) {
            return static_cast<wchar_t>(std::towlower(value));
        });
    return extension == L".dts" || extension == L".dtshd";
}

std::string_view layout_native_speaker_name(
    const ChannelLayout& layout,
    const std::string& name) {
    if (layout.native_speaker_names) return name;
    const bool has_side_pair =
        std::find(
            layout.channels.begin(),
            layout.channels.end(),
            "SL") != layout.channels.end();
    const bool has_back_pair =
        std::find(
            layout.channels.begin(),
            layout.channels.end(),
            "BL") != layout.channels.end();
    if (!has_side_pair && name == "BL") {
        return "SL";
    }
    if (!has_side_pair && name == "BR") {
        return "SR";
    }
    if (has_back_pair && name == "SL") {
        return "LSS";
    }
    if (has_back_pair && name == "SR") {
        return "RSS";
    }
    return name;
}

std::uint32_t layout_speaker_mask(
    const ChannelLayout& layout,
    const std::string& name) {
    std::uint32_t speaker = 0U;
    if (!dtsx::standard_speaker_mask(
            layout_native_speaker_name(layout, name), speaker)) {
        throw std::runtime_error(
            "P2 output layout contains an unknown speaker");
    }
    return speaker;
}

std::uint32_t requested_activity_mask(
    const ChannelLayout& layout) {
    std::uint32_t physical_mask = 0U;
    if (!layout.native_speakers.empty()) {
        if (layout.native_speakers.size() != layout.channels.size()) {
            throw std::runtime_error("P2 output layout physical slot count differs from channel count");
        }
        for (const auto speaker : layout.native_speakers) {
            if (!speaker || (speaker & (speaker - 1U)) || (physical_mask & speaker)) {
                throw std::runtime_error("P2 output layout contains an invalid physical speaker");
            }
            physical_mask |= speaker;
        }
    } else {
        for (const std::string& name : layout.channels) {
            physical_mask |= layout_speaker_mask(layout, name);
        }
    }
    return dtsx::speaker_mask_to_activity_mask(physical_mask);
}

std::uint32_t output_slot(
    const std::string& name,
    std::uint32_t physical_mask,
    std::uint32_t explicit_speaker = 0U) {
    std::uint32_t speaker = explicit_speaker;
    if (!speaker && !dtsx::standard_speaker_mask(name, speaker)) {
        return 32U;
    }
    if ((physical_mask & speaker) != 0U) {
        for (std::uint32_t bit = 0U; bit < 32U; ++bit) {
            if (speaker == (1U << bit)) {
                return bit;
            }
        }
    }
    if (name == "BL") {
        return (physical_mask & (1U << 3U)) != 0U ? 3U : 32U;
    }
    if (name == "BR") {
        return (physical_mask & (1U << 4U)) != 0U ? 4U : 32U;
    }
    if (name == "SL") {
        if ((physical_mask & (1U << 9U)) != 0U) {
            return 9U;
        }
        return (physical_mask & (1U << 7U)) != 0U ? 7U : 32U;
    }
    if (name == "SR") {
        if ((physical_mask & (1U << 10U)) != 0U) {
            return 10U;
        }
        return (physical_mask & (1U << 8U)) != 0U ? 8U : 32U;
    }
    return 32U;
}

std::array<std::uint32_t, 2> ace_routing_slots(
    std::uint32_t physical_mask,
    std::uint32_t stream_index,
    bool stereo,
    std::uint32_t coded_channel_count = 0U,
    bool lfe = false) {
    std::array<std::uint32_t, 2> result{32U, 32U};
    const auto speakers = dtsx::expand_speaker_activity_mask(physical_mask);
    const auto channels = dtsx::ace_payload_physical_channels(
        physical_mask, stream_index, stereo ? 2U : 1U, lfe);
    for (std::size_t c = 0; c < channels.size(); ++c) {
        if (coded_channel_count != 0U && c >= coded_channel_count) continue;
        for (std::uint32_t bit = 0; bit < 32; ++bit)
            if (speakers[channels[c]] == (1U << bit)) result[c] = bit;
    }
    return result;
}

std::int32_t ace_float_to_q31(float value) noexcept {
    if (!std::isfinite(value)) {
        return 0;
    }
    const float clamped = (std::max)(-1.0F, (std::min)(1.0F, value));
    const double scaled = static_cast<double>(clamped) * 2147483648.0;
    if (scaled >= 2147483647.0) {
        return 2147483647;
    }
    if (scaled <= -2147483648.0) {
        return static_cast<std::int32_t>(-2147483647 - 1);
    }
    return static_cast<std::int32_t>(std::lrint(scaled));
}

std::int32_t ace_float_to_pcm24(float value) noexcept {
    if (!std::isfinite(value)) {
        return 0;
    }
    // Homatic/Sony dts_flib_pcmcopy_f32_to_i32_24bit_decoder uses a
    // 8388600.0 scale, sign-dependent +/-0.5 rounding and truncation before
    // the 24-bit clamp.  Using lrint(value*2^23) here creates avoidable
    // one-LSB differential mismatches against the native PCM path.
    const double scaled = static_cast<double>(value) * 8388600.0;
    const double rounded = scaled + (scaled >= 0.0 ? 0.5 : -0.5);
    if (rounded >= 8388607.0) {
        return 8388607;
    }
    if (rounded <= -8388608.0) {
        return -8388608;
    }
    return static_cast<std::int32_t>(rounded);
}

std::size_t ace_short_transform_block_size(
    const std::array<std::uint32_t, 22>& block_counts) noexcept {
    std::uint32_t block_count = 1U;
    for (const std::uint32_t value : block_counts) {
        block_count = (std::max)(block_count, value == 0U ? 1U : value);
    }
    if (block_count == 0U || 1024U % block_count != 0U
        || (block_count & (block_count - 1U)) != 0U) {
        return 0U;
    }
    // DTSAceMdct_SetWindowSize(1 << v61) after the ACE short-transform bit
    // (v61 = 7) yields 128.  BandDequant a1[2] = 1024 >> 7 = 8, so
    // Inverse_Process runs eight 128-point transforms.  The previous
    // 1024/(factor/2) mapping produced 256 when every band used the default
    // TF of 8 and deinterleaved with stride 4 against a stride-8 reshape.
    (void)block_count;
    return 128U;
}

std::uint32_t ace_block_shift(
    const std::array<std::uint32_t, 22>& block_counts) noexcept {
    std::uint32_t block_count = 1U;
    for (const std::uint32_t value : block_counts) {
        block_count = (std::max)(block_count, value == 0U ? 1U : value);
    }
    std::uint32_t shift = 0U;
    while (block_count > 1U && (block_count & 1U) == 0U) {
        block_count >>= 1U;
        ++shift;
    }
    return block_count == 1U ? shift : 0U;
}

// DTSAceStreamDecoder: v22 starts at -1 and increments while
// transform_size < (1024 >> v22).  THF SetCommonParam stores this as a2[5].
std::uint32_t ace_thf_transform_shift(std::size_t transform_size) noexcept {
    if (transform_size == 0U || transform_size > 1024U) {
        return 0U;
    }
    std::uint32_t shift = static_cast<std::uint32_t>(-1);
    do {
        ++shift;
        if (shift >= 31U) {
            return 0U;
        }
    } while (transform_size < (1024U >> shift));
    return shift;
}


bool use_native_mdct_candidate() noexcept {
    const char* value = std::getenv("DTSX_P2_NATIVE_MDCT_CANDIDATE");
    return value != nullptr && value[0] == '1';
}


bool apply_internal_lts(
    dtsx::AceLtsHistory& state,
    std::vector<float>& samples,
    bool enabled,
    std::uint32_t lag,
    std::uint32_t filter_index) noexcept {
    return dtsx::ace_lts_process_f32(state, samples, enabled, lag, filter_index);
}

bool apply_internal_deemphasis(
    std::unordered_map<std::uint64_t, float>& states,
    std::uint64_t key,
    std::vector<float>& samples) noexcept {
    if (samples.empty()) {
        return false;
    }
    const float previous = states[key];
    states[key] = dtsx::ace_deemphasis_channel(samples, previous);
    return true;
}

// DTSAceStreamDecoder_Process keeps the de-emphasis enable flag delayed by
// one frame: v47 = state[+20]; state[+16] = v47; state[+20] = (a5[4] == 0);
// FilterProcess runs only when v47 is set.
// C5197/C51A2 initialize the first queued flag to1 before header handoff.
bool consume_delayed_deemphasis_flag(
    std::unordered_map<std::uint64_t, bool>& delayed,
    std::uint64_t stream_key,
    bool current_enabled) noexcept {
    const bool apply = delayed.try_emplace(stream_key,true).first->second;
    delayed[stream_key] = current_enabled;
    return apply;
}

std::uint64_t stream_channel_state_key(
    std::uint64_t stream_key,
    std::size_t channel) noexcept {
    // Preserve the ACE namespace (stereo bit and audio-chunk index) in the
    // upper bits.  Channel-local state is mixed only into the stream index;
    // this lets a geometry reset discard one native ACEW instance without
    // touching the other chunk's MDCT/LTS/de-emphasis history.
    constexpr std::uint64_t kLowMask = 0x00000000FFFFFFFFULL;
    const std::uint64_t salt = static_cast<std::uint64_t>(channel + 1U)
        * 0x9E3779B97F4A7C15ULL;
    return (stream_key & ~kLowMask)
        | ((stream_key ^ salt) & kLowMask);
}

std::uint64_t ace_payload_state_key(
    std::uint32_t audio_chunk_index,
    std::uint32_t stream_set_id,
    std::uint32_t stream_index,
    bool stereo) noexcept {
    // homatic keeps main and object ACEW instances in separate decoder
    // states.  The FTOC/MDE audio-chunk index is the only source-level
    // discriminator available before the native object key is resolved;
    // retain it in the state namespace so two chunks cannot share MDCT/LTS
    // history when object-chunk decoding is enabled.
    return (static_cast<std::uint64_t>(stereo) << 63U)
        | (static_cast<std::uint64_t>(audio_chunk_index & 0x7FFFU) << 48U)
        | (static_cast<std::uint64_t>(stream_set_id) << 32U)
        | stream_index;
}

struct NativeInputPacket final {
    const void* data = nullptr;
    std::uint32_t size = 0U;
    std::uint32_t flags = 0U;
    std::uintptr_t reserved = 0U;
};

struct NativePacketList final {
    NativeInputPacket* packets = nullptr;
    std::uintptr_t count = 0U;
};

struct NativeOutputRecord final {
    std::uint32_t bit_depth = 0U;
    std::uint32_t sample_rate = 0U;
    std::uint32_t physical_mask = 0U;
    std::uint32_t channel_count = 0U;
    std::uint32_t sample_count = 0U;
    std::uint32_t alignment = 0U;
    std::array<const std::int32_t*, 32> channels{};
};

static_assert(offsetof(NativeInputPacket, flags) == 12U);
static_assert(offsetof(NativeOutputRecord, channels) == 24U);

class NativeP2Decoder final {
public:
    struct AceChunkGeometry final {
        bool initialized = false;
        std::uint32_t sample_rate = 0U;
        std::uint32_t frame_duration = 0U;
        std::uint32_t bandwidth_mode = 0U;
        std::vector<dtsx::AceStreamSetHeader> stream_sets;
    };

    struct InternalAceBus final {
        std::uint64_t stream_key = 0U;
        std::uint64_t frame_index = 0U;
        std::uint32_t audio_chunk_index = 0U;
        bool object_audio = false;
        bool object_mask_from_metadata = false;
        std::uint32_t stream_set_id = 0U;
        std::uint32_t stream_index = 0U;
        std::uint32_t channel_ordinal = 0U;
        std::uint32_t coding_mode = 0U;
        std::uint32_t effective_channel_count = 0U;
        std::uint32_t coded_channel_count = 0U;
        std::uint32_t physical_mask = 0U;
        std::uint32_t sample_rate = 0U;
        std::uint32_t frame_duration = 0U;
        std::uint32_t bandwidth_mode = 0U;
        dtsx::AceStreamType payload_type = dtsx::AceStreamType::Mono;
        bool stereo = false;
        bool short_transform = false;
        bool spectral_hole_fill = false;
        bool temporal_hole_fill = false;
        bool lts_enabled = false;
        std::uint32_t lts_lag = 0U;
        std::uint32_t lts_filter_index = 0U;
        bool lts_filter_reused = false;
        bool mdct_history_initialized = false;
        std::uint32_t previous_mdct_transform_size = 0U;
        std::int32_t lts_center_q31 = 0;
        std::int32_t lts_adjacent_q31 = 0;
        std::int32_t lts_outer_q31 = 0;
        std::array<std::uint32_t, 2> routing_slots{32U, 32U};
        std::array<std::uint32_t, 22> band_block_count{};
        std::array<std::uint32_t, 22> bit_allocation{};
        float peak = 0.0F;
        // Per-stream diagnostic snapshots. Native THF runs on this mono/stereo
        // stream before MDCT; its 7/10 selector is the transform exponent.
        std::vector<std::vector<float>> spectral_coefficients;
        // CalcBlockSqNorms state captured for each local ACE stream.  These
        // planes use the local ACE stream's storage channel order.
        std::vector<std::vector<float>> temporal_hole_fill_norms;
        std::vector<std::vector<std::uint8_t>> temporal_hole_fill_active;
        std::vector<std::vector<float>> pcm;
        // Non-LFE: integer synthesis before PCM24 conversion. LFE: native
        // PCM24 output scaled exactly by 256 for the shared bus interface.
        std::vector<std::vector<std::int32_t>> pcm_q31;

        [[nodiscard]] std::size_t pcm_channel_count() const noexcept {
            return (std::max)(pcm.size(), pcm_q31.size());
        }
    };

    struct InternalPcmFrame final {
        std::uint32_t sample_rate = 0U;
        std::uint32_t sample_count = 0U;
        std::uint32_t physical_mask = 0U;
        std::vector<std::uint32_t> slots;
        std::vector<std::vector<std::int64_t>> pcm;
        std::vector<std::vector<double>> waveform;
        std::vector<bool> present;
        bool complete = false;
    };

    enum class InternalDecodeResult {
        Complete,
        Recovering,
        MalformedAce,
        Unsupported,
        RendererError,
    };

    explicit NativeP2Decoder(
        std::uint32_t output_activity_mask,
        bool internal_pcm_requested,
        bool initialize_native_oracle = true,
        const std::filesystem::path& oracle_path = {}) {
        for (const auto speaker : dtsx::expand_speaker_activity_mask(output_activity_mask)) {
            configured_output_physical_mask_ |= speaker;
        }
        // The internal ACE decoder is the authoritative P2 path.  The external
        // DLL oracle is opt-in and only exists in the Windows build.
        prefer_internal_pcm_ = internal_pcm_requested
            || std::getenv("DTSX_P2_INTERNAL_PCM") != nullptr;
        if (!initialize_native_oracle) {
            if (!dtsx::io::p2_player_profile5_activity_supported(output_activity_mask)) {
                throw std::runtime_error("native P2 speaker configuration failed: -1001");
            }
            return;
        }
#ifdef _WIN32
        try {
            const std::filesystem::path dll =
                resolve_p2_oracle_path(oracle_path);
            module_ = LoadLibraryExW(
                dll.c_str(),
                nullptr,
                LOAD_LIBRARY_SEARCH_DLL_LOAD_DIR
                    | LOAD_LIBRARY_SEARCH_SYSTEM32);
            if (module_ == nullptr) {
                throw std::runtime_error(
                    "cannot load the P2 oracle " + dll.string()
                    + ", Windows error "
                    + std::to_string(GetLastError()));
            }
            get_size_ =
                native_function<NativeGetSize>(module_, kGetSizeRva);
            create_ =
                native_function<NativeCreate>(module_, kCreateRva);
            decode_ =
                native_function<NativeDecode>(module_, kDecodeRva);
            set_parameter_ =
                native_function<NativeSetParameter>(
                    module_, kSetParameterRva);
            destroy_ =
                native_function<NativeDestroy>(module_, kDestroyRva);

            memory_.resize(get_size_(5) + 8U);
            const int created =
                create_(&decoder_, 5, memory_.data());
            if (created < 0 || decoder_ == nullptr) {
                throw std::runtime_error(
                    "native P2 decoder creation failed: "
                    + std::to_string(created));
            }
            unsigned mask = output_activity_mask;
            const int configured =
                set_parameter_(decoder_, 102, &mask, sizeof(mask));
            if (configured < 0) {
                throw std::runtime_error(
                    "native P2 speaker configuration failed: "
                    + std::to_string(configured));
            }
            unsigned mode = 0U;
            const int output_mode =
                set_parameter_(decoder_, 100, &mode, sizeof(mode));
            if (output_mode < 0) {
                throw std::runtime_error(
                    "native P2 output mode configuration failed: "
                    + std::to_string(output_mode));
            }
            const int decode_mode =
                set_parameter_(decoder_, 106, &mode, sizeof(mode));
            if (decode_mode < 0) {
                throw std::runtime_error(
                    "native P2 decode mode configuration failed: "
                    + std::to_string(decode_mode));
            }
        } catch (...) {
            release();
            throw;
        }
#else
        (void)internal_pcm_requested;
        throw std::runtime_error(
            "the embedded DTSXDecoder.dll P2 oracle is only available on "
            "Windows; use --p2-decoder internal-only (the default)");
#endif
    }

    ~NativeP2Decoder() {
        release();
    }

    NativeP2Decoder(const NativeP2Decoder&) = delete;
    NativeP2Decoder& operator=(const NativeP2Decoder&) = delete;

    [[nodiscard]] std::uint64_t internal_spectral_payloads() const noexcept {
        return internal_spectral_payloads_;
    }

    [[nodiscard]] std::uint64_t internal_spectral_failures() const noexcept {
        return internal_spectral_failures_;
    }

    [[nodiscard]] const std::string& internal_last_failure() const noexcept {
        return internal_last_failure_;
    }

    [[nodiscard]] std::uint64_t internal_parse_failures() const noexcept {
        return internal_parse_failures_;
    }

    [[nodiscard]] std::uint64_t internal_bus_frames() const noexcept {
        return internal_bus_frames_;
    }

    [[nodiscard]] std::uint64_t internal_integer_synthesis_frames() const noexcept {
        return internal_integer_synthesis_frames_;
    }
    [[nodiscard]] std::uint64_t internal_synthesis_frames() const noexcept {
        return internal_synthesis_frames_;
    }

    [[nodiscard]] std::uint64_t internal_synthesis_failures() const noexcept {
        return internal_synthesis_failures_;
    }

    [[nodiscard]] std::uint64_t internal_short_transform_frames() const noexcept {
        return internal_short_transform_frames_;
    }

    [[nodiscard]] std::uint64_t internal_routed_buses() const noexcept {
        return internal_routed_buses_;
    }

    [[nodiscard]] std::size_t internal_history_banks() const noexcept {
        return ace_mdct_histories_.size();
    }

    [[nodiscard]] std::uint64_t internal_lfe_checked() const noexcept {
        return internal_lfe_checked_;
    }

    [[nodiscard]] std::uint64_t internal_lfe_mismatches() const noexcept {
        return internal_lfe_mismatches_;
    }

    // Largest per-sample gap between the raw ACE LFE band and the native LFE
    // channel; the diagnostic below uses it to show that the two are separated
    // by the shared output processing rather than by a decoder difference.
    [[nodiscard]] std::int32_t internal_lfe_max_difference() const noexcept {
        return internal_lfe_max_difference_;
    }

    [[nodiscard]] std::uint64_t internal_pcm_selected() const noexcept {
        return internal_pcm_selected_;
    }

    [[nodiscard]] std::uint64_t internal_pcm_gate_rejections() const noexcept {
        return internal_pcm_gate_rejections_;
    }

    [[nodiscard]] std::uint64_t internal_renderer_recoveries() const noexcept {
        return internal_renderer_recoveries_;
    }

    [[nodiscard]] std::uint64_t internal_renderer_geometry_mismatches() const noexcept {
        return internal_renderer_geometry_mismatches_;
    }

    [[nodiscard]] int last_native_result() const noexcept { return last_native_result_; }

    [[nodiscard]] std::uint64_t internal_temporal_hole_fill_frames() const noexcept {
        return internal_temporal_hole_fill_frames_;
    }

    [[nodiscard]] std::uint64_t internal_long_transform_rejections() const noexcept {
        return internal_long_transform_rejections_;
    }

    [[nodiscard]] std::uint64_t internal_pcm_compared_samples() const noexcept {
        return internal_pcm_compared_samples_;
    }

    [[nodiscard]] std::uint64_t internal_pcm_mismatch_samples() const noexcept {
        return internal_pcm_mismatch_samples_;
    }

    [[nodiscard]] std::int64_t internal_pcm_max_abs_error() const noexcept {
        return internal_pcm_max_abs_error_;
    }

    [[nodiscard]] std::uint64_t internal_pcm_audible_samples() const noexcept {
        return internal_pcm_audible_samples_;
    }

    [[nodiscard]] std::uint64_t
    internal_pcm_audible_mismatches() const noexcept {
        return internal_pcm_audible_mismatches_;
    }

    [[nodiscard]] double internal_pcm_correlation() const noexcept {
        return internal_pcm_self_ > 0.0
            ? internal_pcm_cross_ / internal_pcm_self_ : 0.0;
    }

    [[nodiscard]] const std::vector<InternalAceBus>&
    last_internal_ace_buses() const noexcept {
        return last_internal_ace_buses_;
    }

    // Typed native object/waveform input before STL/DRC/LnD and output delay.
    [[nodiscard]] const auto& last_ape_pcm24() const noexcept { return last_ape_pcm24_; }
    [[nodiscard]] auto last_lnd_endpoints() const noexcept { return p2_lnd_.previous_endpoints(); }
    [[nodiscard]] const auto& last_lnd_levels() const noexcept { return p2_lnd_.levels; }

    [[nodiscard]] const auto& last_bound_waveform_input() const noexcept {
        return last_bound_waveform_input_;
    }

    // Object ACE buses keyed by resolved MDE audio_chunk_index. Unresolved
    // chunks are omitted. This exports waveforms before APE object mixing.
    [[nodiscard]] DecodedObjectAudioFrame last_object_audio_frame(
        std::uint32_t sample_rate) const {
        DecodedObjectAudioFrame decoded;
        decoded.sample_rate = sample_rate;
        std::set<std::uint32_t> unresolved(
            unresolved_object_audio_chunk_indices_.begin(),
            unresolved_object_audio_chunk_indices_.end());
        std::map<std::uint32_t, std::vector<const InternalAceBus*>> by_chunk;
        for (const InternalAceBus& bus : last_internal_ace_buses_) {
            if (!bus.object_audio
                || unresolved.find(bus.audio_chunk_index)
                    != unresolved.end()) {
                continue;
            }
            by_chunk[bus.audio_chunk_index].push_back(&bus);
        }
        std::set<std::uint32_t> emitted_chunks;
        for (const auto& association : metadata_object_associations_) {
            if (unresolved.find(association.audio_chunk_index)
                    != unresolved.end()
                || emitted_chunks.find(association.audio_chunk_index)
                    != emitted_chunks.end()) {
                continue;
            }
            const auto found = by_chunk.find(association.audio_chunk_index);
            if (found == by_chunk.end() || found->second.empty()) {
                continue;
            }
            // FrameDecoder preserves header streamset order. Within each
            // streamset ACEW output pointers are in registered physical order,
            // even though payloads arrive as LFE, mono, then stereo.
            struct Channel final {
                const InternalAceBus* bus;
                std::size_t source;
                std::uint32_t physical;
            };
            std::vector<std::uint32_t> streamsets;
            for (const auto* bus : found->second)
                if (std::find(streamsets.begin(), streamsets.end(), bus->stream_set_id)
                    == streamsets.end()) streamsets.push_back(bus->stream_set_id);
            std::vector<Channel> channels;
            for (const auto streamset : streamsets) {
                const auto begin = channels.size();
                for (const auto* bus : found->second) {
                    if (bus->stream_set_id != streamset) continue;
                    const auto physical = dtsx::ace_payload_physical_channels(
                        bus->physical_mask, bus->stream_index, bus->coded_channel_count,
                        bus->payload_type == dtsx::AceStreamType::Lfe);
                    if (physical.size() != bus->pcm_channel_count()) continue;
                    for (std::size_t c = 0; c < physical.size(); ++c)
                        channels.push_back({bus, c, physical[c]});
                }
                std::stable_sort(channels.begin() + static_cast<std::ptrdiff_t>(begin),
                    channels.end(), [](const Channel& a, const Channel& b) {
                        return a.physical < b.physical;
                    });
            }
            if (channels.empty()) continue;
            dtsx::ObjectMetadataBlock object;
            object.metadata_present = true;
            object.object_id_available = true;
            object.object_id = association.object_id;
            object.waveform_id_available = true;
            object.waveform_id = 0U;
            object.waveform_channel_base_offset = static_cast<std::uint32_t>(
                decoded.waveform_channels.size());
            std::uint8_t waveform_offset = 0U;
            for (const auto& registered : channels) {
                const auto* bus = registered.bus;
                const auto channel = registered.source;
                std::vector<std::int32_t> samples;
                if (channel < bus->pcm_q31.size()) {
                    // ACEW registers the integer synthesis plane. The
                    // independent float diagnostic is not the object PCM
                    // source when its Q31 plane is available.
                    samples.reserve(bus->pcm_q31[channel].size());
                    for (const auto value : bus->pcm_q31[channel]) {
                        samples.push_back(dtsx::ace_pcm24_from_q31(value));
                    }
                } else {
                    samples.reserve(bus->pcm[channel].size());
                    for (const float value : bus->pcm[channel]) {
                        samples.push_back(ace_float_to_pcm24(value));
                    }
                }
                if (decoded.samples_per_channel == 0U
                    && !samples.empty()) {
                    decoded.samples_per_channel =
                        static_cast<std::uint32_t>(samples.size());
                }
                decoded.waveform_channels.push_back(std::move(samples));
                const std::uint32_t slot = channel < bus->routing_slots.size()
                    ? bus->routing_slots[channel] : 32U;
                decoded.waveform_speaker_masks.push_back(
                    slot < 32U ? (1U << slot) : 0U);
                decoded.waveform_source_activity_masks.push_back(
                    bus->physical_mask);
                decoded.waveform_is_supplemental.push_back(false);
                object.waveform_channel_offsets.push_back(waveform_offset);
                if (waveform_offset
                    < std::numeric_limits<std::uint8_t>::max()) {
                    ++waveform_offset;
                }
            }
            object.preamble.waveform_count = waveform_offset;
            object.preamble.waveform_types.assign(waveform_offset, 0U);
            decoded.objects.push_back(std::move(object));
            emitted_chunks.insert(association.audio_chunk_index);
        }
        return decoded;
    }

    [[nodiscard]] const std::set<std::uint32_t>&
    metadata_object_ids() const noexcept {
        return metadata_object_ids_;
    }

    [[nodiscard]] const std::vector<dtsx::UhdFrameHeader::MetadataObjectAssociation>&
    metadata_object_associations() const noexcept {
        return metadata_object_associations_;
    }

    [[nodiscard]] const std::vector<std::uint32_t>&
    unresolved_object_audio_chunk_indices() const noexcept {
        return unresolved_object_audio_chunk_indices_;
    }

    [[nodiscard]] bool has_3d_object_metadata() const noexcept {
        return has_3d_object_metadata_;
    }

    [[nodiscard]] const std::vector<dtsx::UhdFrameHeader::ThreeDObjectMetadata>&
    three_d_object_metadata() const noexcept {
        return three_d_object_metadata_;
    }

    InternalDecodeResult decode_without_oracle(
        const dtsx::ElementaryFrame& frame,
        const ChannelLayout& layout,
        std::vector<std::vector<std::int32_t>>& planar,
        std::uint32_t& sample_rate) {
        planar.clear();
        sample_rate = 0U;
        last_internal_render_result_ = 0;
        last_internal_ace_buses_.clear();
        last_bound_waveform_input_.reset();
        last_ape_pcm24_.clear();
        const auto frame_index = internal_frame_index_++;
        last_uhd_sync_frame_ = false;
        p2_renderer_recovery_frame_ = false;
        p2_renderer_format_changed_ = false;
        std::optional<dtsx::AceFrameHeader> header;
        const auto parse_failure = [&](const std::exception& error, bool codec_failure=false) {
            ++internal_parse_failures_;
            if (internal_last_failure_.empty()) {
                internal_last_failure_ = "frame " + std::to_string(frame_index) + ": " + error.what();
            }
            if(codec_failure)reset_internal_streams();else reset_internal_state();
        };
        try {
            header = parse_ace(frame, frame_index);
            internal_object_audio_present_ = !active_object_audio_chunk_indices_.empty()
                || std::any_of(last_internal_ace_buses_.begin(), last_internal_ace_buses_.end(),
                    [](const InternalAceBus& bus) { return bus.object_audio; });
        } catch (const InternalAceDecodeError& error) {
            parse_failure(error,true);
            // 1A5F1 uses the same SetParam200 stream reset for DSP1 and
            // DSP2 errors. APE's cache and its prior codec compensation live
            // outside those streams and survive the ACE failure too.
            // P2 maps ACE codec failures to -1020 and waits for the next sync.
            p2_player_recovery_.note_failure(-1020);
            return InternalDecodeResult::MalformedAce;
        } catch (const std::exception& error) {
            parse_failure(error);
            return InternalDecodeResult::Unsupported;
        }
        if (!header.has_value()) {
            // Muted non-sync AUs retain the last successful output clock.
            if (own_output_sample_rate_ == 0U || own_output_sample_count_ == 0U) {
                return InternalDecodeResult::Unsupported;
            }
            sample_rate = own_output_sample_rate_;
            planar.assign(layout.channels.size(), std::vector<std::int32_t>(own_output_sample_count_, 0));
            return InternalDecodeResult::Recovering;
        }
        own_output_sample_rate_ = header->sample_rate;
        own_output_sample_count_ = header->frame_duration;
        p2_renderer_recovery_frame_ = p2_player_recovery_.consume_success(0, last_uhd_sync_frame_);
        if (!last_internal_ace_buses_.empty()) { ++internal_bus_frames_; }
        auto rendered = render_internal_pcm(layout);
        // The oracle-free backend requires the complete integer synthesis
        // path; a legacy float diagnostic cannot silently cover a failed stage.
        const bool integer_complete = std::all_of(
            last_internal_ace_buses_.begin(), last_internal_ace_buses_.end(),
            [&rendered](const InternalAceBus& bus) {
                return bus.pcm_q31.size() == bus.pcm_channel_count()
                    && !bus.pcm_q31.empty()
                    && std::all_of(bus.pcm_q31.begin(), bus.pcm_q31.end(),
                        [&rendered](const auto& plane) { return plane.size() == rendered.sample_count; });
            });
        if (!rendered.complete || !integer_complete) {
            if(last_internal_render_result_<0){
                // 24CF4 maps DSP2 failures to-1021. The outer1A5F1 path
                // resets codec streams; the APE layout cache survives.
                reset_internal_streams();
                p2_player_recovery_.note_failure(-1021);
                return InternalDecodeResult::RendererError;
            }
            p2_lnd_continuity_safe_ = false;
            return InternalDecodeResult::Unsupported;
        }
        sample_rate = rendered.sample_rate;
        planar.assign(rendered.pcm.size(), std::vector<std::int32_t>(rendered.sample_count));
        for (std::size_t channel = 0U; channel < planar.size(); ++channel) {
            for (std::size_t sample = 0U; sample < rendered.sample_count; ++sample) {
                planar[channel][sample] = static_cast<std::int32_t>((std::clamp)(
                    rendered.pcm[channel][sample], std::int64_t{-8388608}, std::int64_t{8388607}));
            }
        }
        ++internal_pcm_selected_;
        return InternalDecodeResult::Complete;
    }

    // `recover_codec_errors` reproduces native `dtsx_decoder_process`: a codec
    // failure resets the frame player streams, publishes no PCM for that access
    // unit (`*a5 = 0`, so the file player writes nothing) and lets the stream
    // continue at the next sync frame.  Playback only ends on a stream-level
    // error, not on a single malformed ACE frame.
    InternalDecodeResult decode(
        const dtsx::ElementaryFrame& frame,
        const ChannelLayout& layout,
        std::uint32_t requested_sample_rate,
        std::vector<std::vector<std::int32_t>>& planar,
        std::uint32_t& sample_rate,
        bool recover_codec_errors = false) {
#ifdef _WIN32
        if (decoder_ == nullptr) { throw std::logic_error("native P2 oracle is not initialized"); }
        last_internal_ace_buses_.clear();
        last_bound_waveform_input_.reset();
        last_ape_pcm24_.clear();
        const std::uint64_t frame_index = internal_frame_index_++;
        last_uhd_sync_frame_ = false;
        p2_renderer_recovery_frame_ = false;
        p2_renderer_format_changed_ = false;
        std::optional<dtsx::AceFrameHeader> ace_header;
        try {
            ace_header = parse_ace(frame, frame_index);
            if (!last_internal_ace_buses_.empty()) {
                ++internal_bus_frames_;
            }
            // Homatic calls DTSHD_UHDAssetDecoder_SetObjPresentFlag from the
            // frame-segment control path, before object PCM is decoded.  A
            // failed/missing object ACE bus must therefore still keep the
            // internal bed candidate gated for this access unit; basing the
            // flag only on successfully synthesized buses could select an
            // incomplete bed as authoritative PCM.
            internal_object_audio_present_ = std::any_of(
                last_internal_ace_buses_.begin(),
                last_internal_ace_buses_.end(),
                [](const InternalAceBus& bus) noexcept {
                    return bus.object_audio;
                }) || !active_object_audio_chunk_indices_.empty();
        } catch (const std::exception& error) {
            // Internal P2 parsing is still a gated diagnostic path.  A
            // missing/unported ACE branch must never disable the native DLL
            // oracle/fallback that supplies authoritative PCM.
            ++internal_spectral_failures_;
            ++internal_parse_failures_;
            if (internal_last_failure_.empty()) {
                internal_last_failure_ = "frame " + std::to_string(frame_index)
                    + ": " + error.what();
            }
            // Keep persistent ACE stream/MDCT/LTS state across an AU that the
            // internal parser cannot consume.  The native wrapper retains
            // registration and predictive state while DLL decoding continues;
            // resetting here would make every following non-sync continuation
            // fail until another full sync frame.  Only discard per-AU
            // products assembled before the failure.
            last_internal_ace_buses_.clear();
        last_bound_waveform_input_.reset();
        last_ape_pcm24_.clear();
            internal_object_audio_present_ = false;
            active_object_audio_chunk_indices_.clear();
        }
        NativeInputPacket packet{
            frame.bytes.data(),
            static_cast<std::uint32_t>(frame.bytes.size()),
            16U,
            0U,
        };
        NativePacketList packets{&packet, 1U};
        std::array<std::uint8_t, 512> output_storage{};
        void* output = output_storage.data();
        std::array<std::uint8_t, 160> decode_status{};
        int result = decode_(
            decoder_,
            &packets,
            &output,
            decode_status.data());
        // homatic P2 wrapper recovery: DSP1 decode retries once after
        // clearing parameter 200 when the frame reports -1022.  Keep the
        // retry bounded and use a fresh output pointer/status buffer exactly
        // as the native call sequence does.
        if (result == -1022 && set_parameter_ != nullptr) {
            std::uint32_t reset = 0U;
            if (set_parameter_(decoder_, 200, &reset, sizeof(reset)) >= 0) {
                output = output_storage.data();
                decode_status.fill(0U);
                result = decode_(
                    decoder_,
                    &packets,
                    &output,
                    decode_status.data());
            }
        }
        last_native_result_ = result;
        if (result < 0 || output == nullptr) {
            // Native 1526/1533 failure path: reset the streams, log the failing
            // status and advance to the next access unit with zero output.
            if(result==-1020||result==-1021)reset_internal_streams();else reset_internal_state();
            p2_player_recovery_.note_failure(result);
            if (recover_codec_errors) {
                planar.clear();
                sample_rate = 0U;
                return InternalDecodeResult::MalformedAce;
            }
            throw std::runtime_error(
                "native P2 frame decode failed: "
                + std::to_string(result));
        }

        const auto* record =
            static_cast<const NativeOutputRecord*>(output);
        if (record->bit_depth != 24U
            || record->sample_rate == 0U
            || record->sample_count == 0U
            || record->sample_count > 8192U) {
            throw std::runtime_error(
                "native P2 decoder returned an invalid PCM record");
        }
        p2_renderer_recovery_frame_ = p2_player_recovery_.consume_success(
            result, last_uhd_sync_frame_);
        bool temporal_hole_fill_present = false;
        for (const InternalAceBus& bus : last_internal_ace_buses_) {
            temporal_hole_fill_present = temporal_hole_fill_present
                || bus.temporal_hole_fill;
            if (bus.routing_slots[0] < 32U
                || (bus.stereo && bus.routing_slots[1] < 32U)) {
                ++internal_routed_buses_;
            }
        }
        if (temporal_hole_fill_present) {
            ++internal_temporal_hole_fill_frames_;
        }
        internal_pcm_frame_exact_ = false;
        compare_internal_pcm(*record, layout);
        if (ace_header.has_value()
            && (record->sample_rate != ace_header->sample_rate
                || record->sample_count != ace_header->frame_duration)) {
            throw std::runtime_error(
                "native P2 PCM geometry differs from internal ACE header");
        }
        if (requested_sample_rate != 0U
            && requested_sample_rate != record->sample_rate) {
            throw std::runtime_error(
                "native P2 sample rate differs from --sample-rate");
        }
        sample_rate = record->sample_rate;
        planar.assign(
            layout.channels.size(),
            std::vector<std::int32_t>(record->sample_count, 0));
        for (std::size_t channel = 0U;
             channel < layout.channels.size();
             ++channel) {
            const std::uint32_t slot =
                output_slot(
                    layout.channels[channel],
                    record->physical_mask,
                    layout.native_speakers.empty() ? 0U : layout.native_speakers[channel]);
            if (slot >= record->channels.size()
                || record->channels[slot] == nullptr) {
                continue;
            }
            std::copy_n(
                record->channels[slot],
                record->sample_count,
                planar[channel].begin());
        }
        if (prefer_internal_pcm_ && use_internal_pcm_if_complete(
                layout, record->sample_count, planar)) {
            ++internal_pcm_selected_;
            if (std::getenv("DTSX_P2_INTERNAL_PCM_VERBOSE") != nullptr) {
                std::cerr << "Internal ACE PCM selected for this frame\n";
            }
        }
        // Informational only, and deliberately NOT called an oracle.  This
        // compares the raw ACE LFE bus (indexed by its routing speaker bit)
        // with the native LFE channel of the output record.
        //
        // Measured on kinsetsu-5.1.4.dts.  The bus IS part of the renderer
        // input (`chunk == main`), and for every frame the rendered slot equals
        // the native channel exactly, while the raw bus differs: frame 607
        // raw 19803 -> rendered/native -1012, frame 609 raw 168303 ->
        // 34422, frame 611 raw -238804 -> 132204.  The APE render and the
        // output limiter sit between the two, so the gap is structural and
        // cannot be removed by choosing a lag (full-frame overlap at lags
        // 0/1024/2048/3072 gives total absolute errors
        // 1793601/214455/214482/214482 on frame 606 and
        // 46619786/30288052/29161262/29161289 on frame 607).
        //
        // Coverage conclusion: because the raw bus is the render input and the
        // rendered slot matches the native channel bit-exactly on all channels
        // and frames, the internal ACE LFE reconstruction IS covered by the PCM
        // differential - an error in this bus would have to survive the render
        // unchanged to pass it.  This counter must never be read the other way
        // round.
        for (const auto& bus : last_internal_ace_buses_) {
            if (bus.object_audio || bus.payload_type != dtsx::AceStreamType::Lfe)
                continue;
            for (std::size_t c = 0; c < bus.pcm_q31.size(); ++c) {
                const auto slot = bus.routing_slots[c];
                if (slot >= record->channels.size() || !record->channels[slot]
                    || bus.pcm_q31[c].size() != record->sample_count) continue;
                ++internal_lfe_checked_;
                std::int32_t frame_max_difference = 0;
                for (std::size_t i = 0; i < record->sample_count; ++i) {
                    const std::int32_t own = dtsx::ace_pcm24_from_q31(
                        bus.pcm_q31[c][i]);
                    const std::int32_t difference =
                        own - record->channels[slot][i];
                    frame_max_difference = (std::max)(
                        frame_max_difference,
                        difference < 0 ? -difference : difference);
                }
                if (frame_max_difference > internal_lfe_max_difference_) {
                    internal_lfe_max_difference_ = frame_max_difference;
                }
                if (frame_max_difference != 0) {
                    ++internal_lfe_mismatches_;
                }
            }
        }
        return InternalDecodeResult::Complete;
#else
        (void)frame;
        (void)layout;
        (void)requested_sample_rate;
        (void)planar;
        (void)sample_rate;
        (void)recover_codec_errors;
        throw std::logic_error(
            "the embedded DTSXDecoder.dll P2 oracle is only available on "
            "Windows; use --p2-decoder internal-only (the default)");
#endif
    }

private:
    // 1A5F1 -> SetParam200 resets predictive/PCM histories, not the APE
    // engine, retained upmix processor or its installed compensation.
    void reset_internal_streams() noexcept {
        auto layout_state=std::move(p2_ape_layout_state_);
        auto upmix_player=std::move(p2_upmix_player_);
        const auto upmix_correction=p2_upmix_correction_;
        reset_internal_state();
        p2_ape_layout_state_=std::move(layout_state);
        p2_upmix_player_=std::move(upmix_player);
        p2_upmix_correction_=upmix_correction;
    }

    void reset_internal_state() noexcept {
        uhd_state_ = {};
        ace_frame_states_.clear();
        ace_stream_states_.clear();
        ace_mdct_histories_.clear();
        ace_integer_pcm_histories_.clear();
        ace_lts_histories_.clear();
        ace_deemphasis_states_.clear();
        ace_deemphasis_delayed_.clear();
        ace_chunk_geometries_.clear();
        ace_lfe_states_.clear();
        last_internal_ace_buses_.clear();
        last_bound_waveform_input_.reset();
        last_ape_pcm24_.clear();
        active_object_audio_chunk_indices_.clear();
        internal_pcm_frame_exact_ = false;
        internal_object_audio_present_ = false;
        p2_pcm_alignment_ = {};
        p2_pcm_limiters_ = {};
        p2_linked_pcm_limiter_.reset();
        p2_lnd_ = {};
        p2_lnd_initialized_ = false;
        p2_lnd_continuity_safe_ = true;
        p2_player_recovery_.reset();
        p2_upmix_player_.reset();
        p2_ape_layout_state_ = {};
        p2_upmix_correction_ = 0;
        p2_render_input_geometry_ = {};
        p2_renderer_format_changed_ = false;
        p2_renderer_recovery_frame_ = false;
        last_uhd_sync_frame_ = false;
        last_full_mix_object_.reset();
        last_main_waveform_id_ = 0;
        last_lnd_metadata_available_ = false;
        last_lnd_metadata_ = {};
        p2_alignment_sample_rate_ = 0U;
        p2_alignment_mask_ = 0U;
        last_aligned_internal_pcm_.clear();
        ace_thf_stream_histories_.clear();
        ace_streamset_prng_.clear();
    }

    InternalPcmFrame render_internal_pcm(const ChannelLayout& layout) {
        InternalPcmFrame rendered;
        if (last_internal_ace_buses_.empty()) {
            if (p2_lnd_initialized_) { p2_lnd_continuity_safe_ = false; }
            return rendered;
        }
        const auto sample_rate = last_internal_ace_buses_.front().sample_rate;
        const auto sample_count = last_internal_ace_buses_.front().frame_duration;
        const auto requested_mask = configured_output_physical_mask_;
        const auto physical_mask = dtsx::io::p2_player_processing_mask(requested_mask);
        const auto processing_channels = dtsx::io::P2ChannelLayout::popcount(physical_mask);
        if (sample_rate == 0U || sample_count == 0U
            || sample_count % dtsx::io::P2PcmLimiter::block_samples != 0U) {
            return rendered;
        }
        rendered.sample_rate = sample_rate;
        rendered.sample_count = sample_count;
        rendered.physical_mask = requested_mask;
        const std::size_t slot_count = (std::min)(std::size_t{32U}, layout.channels.size());
        auto& physical_slots = rendered.slots;
        physical_slots.resize(slot_count, 32U);
        for (std::size_t slot = 0U; slot < slot_count; ++slot) {
            physical_slots[slot] = output_slot(layout.channels[slot], requested_mask,
                layout.native_speakers.empty() ? 0U : layout.native_speakers[slot]);
        }
        auto& accum = rendered.pcm;
        auto& raw_accum = rendered.waveform;
        auto& present = rendered.present;
        accum.assign(slot_count, std::vector<std::int64_t>(sample_count, 0));
        raw_accum.assign(slot_count, std::vector<double>(sample_count, 0.0));
        present.assign(slot_count, false);
        last_bound_waveform_input_.reset();
        last_ape_pcm24_.clear();
        if (last_full_mix_object_
            && std::getenv("DTSX_P2_SKIP_THF_COMPARE") == nullptr) {
            const std::vector<const dtsx::P2ChannelObjectMetadata*> objects{&*last_full_mix_object_};
            const auto descriptors = dtsx::p2_object_streamset_descriptors(objects, last_main_waveform_id_);
            if (descriptors.size() != 1U) return rendered;
            const auto& descriptor = descriptors.front();
            dtsx::AceStreamsetRegistration registration;
            if (!registration.register_channels(descriptor[0], sample_rate,
                    sample_count, descriptor[1], descriptor[2])) return rendered;
            dtsx::P2WaveformInput<const std::int32_t> input;
            input.channel_count = descriptor[1];
            input.sample_count = sample_count;
            if (input.channel_count > input.channels.size()) return rendered;
            for (const auto& bus : last_internal_ace_buses_) {
                if (bus.object_audio || bus.audio_chunk_index != last_main_waveform_id_
                    || bus.stream_set_id != descriptor[0]) continue;
                const auto physical = registration.payload_channels(
                    bus.stream_index, bus.coded_channel_count,
                    bus.payload_type == dtsx::AceStreamType::Lfe);
                if (physical.size() != bus.pcm_q31.size()) return rendered;
                for (std::size_t c = 0; c < physical.size(); ++c) {
                    if (physical[c] >= input.channel_count
                        || bus.pcm_q31[c].size() != sample_count
                        || input.channels[physical[c]] != nullptr) return rendered;
                    input.channels[physical[c]] = bus.pcm_q31[c].data();
                }
            }
            for (unsigned c = 0; c < input.channel_count; ++c)
                if (!input.channels[c]) return rendered;
            dtsx::P2ObjectWaveformContext<const std::int32_t> context;
            context.objects = objects;
            context.waveform_ids = {last_main_waveform_id_};
            context.waveforms = {input};
            dtsx::P2ObjectWaveformPair<const std::int32_t> pair;
            dtsx::P2ApeObjectInput<const std::int32_t> ape_input;
            std::size_t pairs = 0, inputs = 0;
            if (dtsx::p2_bind_object_waveforms(&context, 1U, &pair, 1U, pairs) < 0
                || dtsx::p2_make_ape_object_inputs(&pair, pairs, &ape_input, 1U, inputs) < 0
                || inputs != 1U) return rendered;
            const auto* bound = ape_input.waveform;
            if (!bound) return rendered;
            // Representation flags can change without native frame-state1
            // (for example direct stereo returning to matrix stereo).
            const std::array<std::uint32_t,4> geometry{bound->speaker_mask,
                bound->channel_count, sample_rate, sample_count};
            if (p2_render_input_geometry_[2] != 0 && p2_render_input_geometry_ != geometry)
                p2_renderer_format_changed_ = true;
            p2_render_input_geometry_ = geometry;
            // 24E90 marks matrix-stereo(2), certified type1(8), or
            // encoded surround(16). Default player2A030 dispatches some
            // representations through28F30 before the physical-mask matrix.
            if ((bound->format_flags & ~(2U | 8U | 16U)) != 0) return rendered;
            last_bound_waveform_input_ = *bound;
        }
        const bool skip_thf_compare =
            std::getenv("DTSX_P2_SKIP_THF_COMPARE") != nullptr;
        for (const InternalAceBus& bus : last_internal_ace_buses_) {
            if (last_bound_waveform_input_ || bus.object_audio
                || (skip_thf_compare && bus.temporal_hole_fill)) {
                continue;
            }
            for (std::size_t source = 0U;
                 source < bus.pcm_channel_count() && source < 2U; ++source) {
                const bool integer = source < bus.pcm_q31.size()
                    && bus.pcm_q31[source].size() == sample_count;
                const bool floating = source < bus.pcm.size()
                    && bus.pcm[source].size() == sample_count;
                const std::uint32_t bit = bus.routing_slots[source];
                if (bit >= 32U || (!integer && !floating)) {
                    continue;
                }
                for (std::size_t slot = 0U; slot < slot_count; ++slot) {
                    const std::uint32_t physical_slot = physical_slots[slot];
                    if (physical_slot >= 32U
                        || physical_slot != bit) {
                        continue;
                    }
                    present[slot] = true;
                    for (std::size_t sample = 0U;
                         sample < sample_count; ++sample) {
                        const double value = integer
                            ?static_cast<double>(bus.pcm_q31[source][sample])/2147483648.0
                            :static_cast<double>(bus.pcm[source][sample]);
                        if (!std::isfinite(value)) {
                            continue;
                        }
                        // Integer synthesis feeds C4A70's PCM24 conversion
                        // directly. Legacy candidates project normalized float.
                        accum[slot][sample] += static_cast<std::int64_t>(
                            dtsx::ace_pcm24_from_q31(
                                integer?bus.pcm_q31[source][sample]:ace_float_to_q31(static_cast<float>(value))));
                        raw_accum[slot][sample] += static_cast<double>(value);
                    }
                }
            }
        }
        bool matrix_rendered = false;
        bool upmix_rendered = false;
        std::int32_t mix_correction = 0;
        if (last_bound_waveform_input_) {
            const auto& input = *last_bound_waveform_input_;
            dtsx::io::P2ApeInputConfig config;
            config.source_mask = input.speaker_mask;
            config.source_flags = input.format_flags;
            config.maximum_output_mask = physical_mask;
            // Player mode0 enables the alternate surround downmix control;
            // 297F0 applies it only to its listed source/target pairs.
            config.alternate_surround = true;
            std::vector<std::vector<std::int32_t>> source(input.channel_count,
                std::vector<std::int32_t>(sample_count));
            std::vector<std::vector<std::int32_t>> mixed(processing_channels,
                std::vector<std::int32_t>(sample_count));
            std::vector<std::int32_t*> out(processing_channels);
            for (unsigned c = 0; c < input.channel_count; ++c) {
                if (!input.channels[c]) return rendered;
                for (unsigned i = 0; i < sample_count; ++i)
                    source[c][i] = dtsx::ace_pcm24_from_q31(input.channels[c][i]);
            }
            bool upmixed = false;
            if (dtsx::io::p2_player_requires_object_upmix(input.format_flags, physical_mask)) {
                if (!p2_upmix_player_) p2_upmix_player_ = std::make_unique<dtsx::io::P2UpmixPlayer>();
                p2_upmix_player_->input_gain = 23198;
                // Default2A030 selects physical63 for matrix stereo before APE.
                const auto target = (input.format_flags & 2U) ? 63U : physical_mask;
                const auto activity = dtsx::io::p2_upmix_activity_mask(target);
                const bool eligible = dtsx::io::p2_upmix_eligible(input.speaker_mask, target);
                std::vector<std::vector<std::int32_t>> expanded;
                std::uint32_t expanded_mask = 0;
                for (unsigned offset = 0; eligible && offset < sample_count; offset += 256) {
                    dtsx::io::P2UpmixPcmFrame frame;
                    frame.sample_rate = sample_rate; frame.sample_count = 256;
                    frame.speaker_mask = input.speaker_mask; frame.flags = input.format_flags;
                    unsigned c = 0;
                    for (unsigned bit = 0; bit < 32; ++bit) if (input.speaker_mask & (1U << bit)) {
                        if (c >= source.size()) return rendered;
                        frame.channels[bit] = source[c++].data() + offset;
                    }
                    if (c != source.size()) return rendered;
                    bool ready = false;
                    if (p2_upmix_player_->process(frame, activity, ready) != 1) return rendered;
                    if (!offset) {
                        upmixed = ready;
                        if (ready) {
                            expanded_mask = p2_upmix_player_->output_frame.speaker_mask;
                            unsigned channels = 0;
                            for (auto mask = expanded_mask; mask; mask &= mask - 1) ++channels;
                            expanded.assign(channels, std::vector<std::int32_t>(sample_count));
                        }
                    }
                    if (ready != upmixed) return rendered;
                    if (ready) {
                        const auto& processed = p2_upmix_player_->output_frame;
                        if (processed.speaker_mask != expanded_mask) return rendered;
                        c = 0;
                        for (unsigned bit = 0; bit < 32; ++bit) if (expanded_mask & (1U << bit)) {
                            if (!processed.channels[bit]) return rendered;
                            std::copy_n(processed.channels[bit], 256, expanded[c++].data() + offset);
                        }
                    }
                }
                if (upmixed) {
                    source = std::move(expanded);
                    config.source_mask = expanded_mask; config.source_flags = 0;
                    p2_upmix_correction_ = dtsx::io::p2_upmix_player_correction();
                }
            }
            // Native player retains the codec compensation after a ready
            // upmix, including subsequent frames that bypass the upmixer.
            config.additional_correction = p2_upmix_correction_;
            dtsx::io::P2ApeInput ape;
            const auto ape_status=ape.initialize(config,&p2_ape_layout_state_);
            if(ape_status<0){last_internal_render_result_=ape_status;return rendered;}
            if ((ape.requires_layout_engine
                    && !ape.layout_matrix_ready && !(upmixed && ape.passthrough))
                || ape.output_mask != physical_mask) return rendered;
            mix_correction = ape.mix_correction;
            std::vector<const std::int32_t*> in(source.size());
            for (std::size_t c = 0; c < source.size(); ++c) in[c] = source[c].data();
            for (std::size_t c = 0; c < processing_channels; ++c) out[c] = mixed[c].data();
            if (!ape.passthrough) {
                // Native286C0 uses2D1C0 (table) or305A0 (layout engine)
                // on256-sample blocks, without clipping. Both use the same
                // contribution rounding for a stationary matrix.
                // After a failed general initialization the native cache can
                // retain a working descriptor with fewer inputs than this AU.
                const auto matrix_inputs=ape.requires_layout_engine?ape.matrix.coefficients.size():source.size();
                if(matrix_inputs>source.size())return rendered;
                if (ape.matrix.render(in.data(), out.data(), matrix_inputs,
                        processing_channels, static_cast<std::int32_t>(sample_count)) < 0) return rendered;
                if(ape.requires_layout_engine)p2_ape_layout_state_.matrix_rendered=true;
                matrix_rendered = true;
            }
            last_ape_pcm24_ = ape.passthrough ? source : mixed;
            upmix_rendered = upmixed;
            unsigned channel = 0;
            for (unsigned bit = 0; bit < 32; ++bit) {
                if (!(physical_mask & (1U << bit))) continue;
                for (std::size_t slot = 0; slot < slot_count; ++slot) {
                    if (physical_slots[slot] != bit) continue;
                    present[slot] = true;
                    for (unsigned i = 0; i < sample_count; ++i) {
                        const auto value = ape.passthrough ? source[channel][i] : mixed[channel][i];
                        accum[slot][i] = value;
                        // Diagnostic waveform follows native's quantized matrix
                        // output; direct passthrough keeps its Q31 diagnostic.
                        raw_accum[slot][i] = ape.passthrough && !upmixed
                            ? static_cast<double>(input.channels[channel][i]) / 2147483648.0
                            : static_cast<double>(value) / 8388608.0;
                    }
                }
                ++channel;
            }
        }
        // The renderer, rather than ACE's transform, owns this history.
        // Keep raw bus exports unchanged and advance output timing once per AU.
        if (p2_alignment_sample_rate_ != sample_rate
            || p2_alignment_mask_ != physical_mask) {
            p2_pcm_alignment_ = {};
            p2_pcm_limiters_ = {};
            p2_linked_pcm_limiter_.reset();
            p2_lnd_ = {};
            // Windows75D0 configures default curves2/1/11; current API
            // output/decode mode0 disables normalization, with DRC enabled
            // only when static LnD is available (29A80).
            p2_lnd_.controls.drc = true;
            // Default player selects linked BF50 for the physical stereo pair.
            p2_lnd_.controls.limiter_mode = physical_mask == 6U ? 1U : 0U;
            p2_lnd_.controls.target_loudness = -167772156;
            p2_lnd_initialized_ = p2_lnd_.initialize(
                sample_rate, physical_mask, {2U, 1U, 11U});
            p2_lnd_continuity_safe_ = p2_lnd_initialized_;
            p2_alignment_sample_rate_ = sample_rate;
            p2_alignment_mask_ = physical_mask;
        }
        p2_lnd_.levels.mix_correction = mix_correction;
        // A030 frame-state1 invokes SetParam11|2; dirty configuration then
        // drives29A80's SetParam12/3/2/10 before LnD, clearing PCM histories.
        if ((p2_renderer_recovery_frame_ || p2_renderer_format_changed_) && p2_lnd_initialized_) {
            if (p2_renderer_recovery_frame_) ++internal_renderer_recoveries_;
            p2_pcm_alignment_ = {};
            p2_pcm_limiters_ = {};
            p2_linked_pcm_limiter_.reset();
            p2_lnd_.reset_pcm_history();
            p2_lnd_.start_fade();
            // 2A396 renders the first current bank before 2A436 applies
            // dirty SetParam12/3/2/10. That reset clears both PCM banks,
            // including the 256 samples just rendered by the retained upmix.
            for(std::size_t slot=0;slot<slot_count;++slot){
                std::fill_n(accum[slot].begin(),(std::min)(sample_count,256U),0);
                std::fill_n(raw_accum[slot].begin(),(std::min)(sample_count,256U),0.0);
            }
            p2_lnd_continuity_safe_ = true;
        }
        bool frame_lnd_safe = p2_lnd_continuity_safe_;
        if (last_lnd_metadata_available_
            && !p2_lnd_.apply_static_metadata(last_lnd_metadata_)) {
            frame_lnd_safe = false;
        }
        std::array<std::size_t, 12U> compact_slots{};
        std::size_t channels = 0U;
        for (unsigned bit = 0U; bit < 32U; ++bit) {
            if ((physical_mask & (std::uint32_t{1} << bit)) == 0U) { continue; }
            auto found = std::find(physical_slots.begin(), physical_slots.end(), bit);
            if (found == physical_slots.end() || channels == compact_slots.size()) {
                frame_lnd_safe = false;
                continue;
            }
            compact_slots[channels++] = static_cast<std::size_t>(found - physical_slots.begin());
        }
        unsigned active_channels = 0U;
        for (unsigned bit = 0U; bit < 32U; ++bit) {
            if ((physical_mask & (std::uint32_t{1} << bit)) != 0U) { ++active_channels; }
        }
        const bool complete_lnd_geometry = channels == active_channels && channels != 0U;
        frame_lnd_safe = frame_lnd_safe && complete_lnd_geometry;
        for (std::size_t channel = 0U; channel < channels; ++channel) {
            if (!present[compact_slots[channel]]) { frame_lnd_safe = false; }
        }
        if (!frame_lnd_safe) { p2_lnd_continuity_safe_ = false; }
        const auto to_renderer = [](std::int64_t pcm) {
            return static_cast<std::int32_t>(static_cast<std::uint32_t>(pcm) << 6U);
        };
        for (std::size_t offset = 0U; offset < sample_count; offset += 256U) {
            std::array<std::array<std::int32_t, 256U>, 12U> current{}, delayed{}, gained{};
            std::array<const std::int32_t*, 12U> measurement{}, gain_input{};
            std::array<std::int32_t*, 12U> gain_output{};
            for (std::size_t channel = 0U; channel < channels; ++channel) {
                const auto slot = compact_slots[channel];
                measurement[channel] = current[channel].data();
                gain_input[channel] = delayed[channel].data();
                gain_output[channel] = gained[channel].data();
                for (std::size_t i = 0U; i < 256U; ++i) {
                    current[channel][i] = to_renderer(accum[slot][offset + i]);
                }
            }
            // STL reads current raw PCM; gain acts on the previous raw bank.
            // Delay before applying gain, while retaining current STL input.
            for (std::size_t slot = 0U; slot < slot_count; ++slot) {
                const auto bit = physical_slots[slot];
                if (bit >= 32U) {
                    present[slot] = false;
                    continue;
                }
                for (std::size_t i = 0U; i < 256U; ++i) {
                    const auto value = p2_pcm_alignment_[bit].process_previous_block(
                        P2AlignmentSample{accum[slot][offset + i], raw_accum[slot][offset + i]});
                    accum[slot][offset + i] = value.pcm;
                    raw_accum[slot][offset + i] = value.waveform;
                }
            }
            for (std::size_t channel = 0U; channel < channels; ++channel) {
                const auto slot = compact_slots[channel];
                for (std::size_t i = 0U; i < 256U; ++i) {
                    delayed[channel][i] = to_renderer(accum[slot][offset + i]);
                }
            }
            const auto previous = p2_lnd_.previous_endpoints();
            dtsx::io::P2LndEndpoints endpoints;
            const bool lnd_applied = complete_lnd_geometry && p2_lnd_initialized_
                && p2_lnd_.process_block(measurement.data(), gain_input.data(),
                    gain_output.data(), channels, last_lnd_metadata_available_, &endpoints);
            if (!lnd_applied) {
                frame_lnd_safe = false;
                p2_lnd_continuity_safe_ = false;
            }
            if (lnd_applied) {
                for (std::size_t channel = 0U; channel < channels; ++channel) {
                    const auto slot = compact_slots[channel];
                    const bool lfe = physical_slots[slot] == 5U || physical_slots[slot] == 16U;
                    const auto before = lfe ? previous.lfe : previous.bed;
                    const auto after = lfe ? endpoints.lfe : endpoints.bed;
                    // 256-sample native reciprocal is exactly2^23 inQ31.
                    const auto step = ((static_cast<std::int64_t>(after) - before)
                        * 8388608 + 0x40000000LL) >> 31;
                    std::int64_t gain = before;
                    for (std::size_t i = 0U; i < 256U; ++i) {
                        gain += step;
                        accum[slot][offset + i] = gained[channel][i];
                        raw_accum[slot][offset + i] *= static_cast<double>(gain) / 2097152.0;
                    }
                }
            }
            std::array<std::array<double, 256U>, 12U> limiter_gains{};
            if (physical_mask == 6U && complete_lnd_geometry) {
                std::array<std::int64_t*, 12U> planes{};
                std::array<double*, 12U> gains{};
                for (std::size_t channel = 0; channel < channels; ++channel) {
                    planes[channel] = accum[compact_slots[channel]].data() + offset;
                    gains[channel] = limiter_gains[channel].data();
                }
                p2_linked_pcm_limiter_.process(planes.data(), channels, gains.data());
            }
            for (std::size_t slot = 0U; slot < slot_count; ++slot) {
                const auto bit = physical_slots[slot];
                if (bit >= 32U) { continue; }
                std::array<double, 256U> gains{};
                if (physical_mask == 6U && complete_lnd_geometry) {
                    const auto found = std::find(compact_slots.begin(), compact_slots.begin() + channels, slot);
                    if (found == compact_slots.begin() + channels) continue;
                    gains = limiter_gains[static_cast<std::size_t>(found - compact_slots.begin())];
                } else {
                    p2_pcm_limiters_[bit].process(accum[slot].data() + offset, gains.data());
                }
                for (std::size_t i = 0U; i < 256U; ++i) {
                    const auto value = p2_pcm_alignment_[bit].process_lookahead(
                        P2AlignmentSample{0, raw_accum[slot][offset + i]});
                    raw_accum[slot][offset + i] = value.waveform * gains[i];
                }
            }
        }
        // 2716D/27191 render one LFE through the 12-channel APE/STL path.
        // 26A8E..26B0F scales the finished primary and copies it to LFE2.
        if((requested_mask&0x10020U)==0x10020U){
            const auto primary=std::find(physical_slots.begin(),physical_slots.end(),5U);
            const auto secondary=std::find(physical_slots.begin(),physical_slots.end(),16U);
            if(primary==physical_slots.end()||secondary==physical_slots.end())return rendered;
            const auto left=static_cast<std::size_t>(primary-physical_slots.begin());
            const auto right=static_cast<std::size_t>(secondary-physical_slots.begin());
            for(unsigned i=0;i<sample_count;++i){
                const auto value=dtsx::io::p2_player_split_lfe(static_cast<std::int32_t>(accum[left][i]));
                accum[left][i]=accum[right][i]=value;
                raw_accum[left][i]*=static_cast<double>(0x5A824080)/2147483648.0;
                raw_accum[right][i]=raw_accum[left][i];
            }
            present[right]=present[left];
        }
        std::uint32_t input_physical_mask = 0U;
        const auto input_activity_mask = last_internal_ace_buses_.front().physical_mask;
        for (const auto speaker : dtsx::expand_speaker_activity_mask(input_activity_mask)) {
            input_physical_mask |= speaker;
        }
        const auto main_chunk = last_internal_ace_buses_.front().audio_chunk_index;
        // Homatic 1E7294 copies the MDCT exponent into THF state[1]; 1E7360
        // branches on 7/10 there, with storage channel count passed separately.
        // Per-stream THF is already synthesized before MDCT. Output speaker
        // count does not select a THF algorithm. Physical-mask matrices run
        // above; the general layout engine and object mixing remain unported.
        const bool direct_bed = (input_physical_mask == physical_mask || matrix_rendered || upmix_rendered)
            && std::all_of(last_internal_ace_buses_.begin(), last_internal_ace_buses_.end(),
                [input_activity_mask, main_chunk](const InternalAceBus& bus) {
                    return bus.physical_mask == input_activity_mask && bus.audio_chunk_index == main_chunk;
                });
        const bool frame_geometry_supported = uhd_state_.clock_rate != 0U
            && uhd_state_.sample_rate == sample_rate
            && static_cast<std::uint64_t>(uhd_state_.frame_duration) * sample_rate
                == static_cast<std::uint64_t>(sample_count) * uhd_state_.clock_rate;
        rendered.complete = frame_lnd_safe && direct_bed && frame_geometry_supported
            && !internal_object_audio_present_
            && std::all_of(present.begin(), present.end(), [](bool value) { return value; })
            && std::all_of(last_internal_ace_buses_.begin(), last_internal_ace_buses_.end(),
                [sample_rate, sample_count](const InternalAceBus& bus) {
                    return bus.sample_rate == sample_rate && bus.frame_duration == sample_count;
                });
        return rendered;
    }

    void compare_internal_pcm(const NativeOutputRecord& record, const ChannelLayout& layout) {
        internal_pcm_frame_exact_ = false;
        last_aligned_internal_pcm_.clear();
        auto rendered = render_internal_pcm(layout);
        if (rendered.pcm.empty()) { return; }
        // Native geometry validates the independently built candidate; it is
        // never used to construct its buffers, timing or loudness processing.
        if (rendered.sample_rate != record.sample_rate
            || rendered.sample_count != record.sample_count
            || rendered.physical_mask != record.physical_mask) {
            ++internal_renderer_geometry_mismatches_;
            return;
        }
        auto& accum = rendered.pcm;
        auto& raw_accum = rendered.waveform;
        auto& present = rendered.present;
        const std::size_t slot_count = accum.size();
        std::vector<std::uint32_t> native_slots(slot_count, 32U);
        for (std::size_t slot = 0U; slot < slot_count; ++slot) {
            native_slots[slot] = output_slot(layout.channels[slot], record.physical_mask,
                layout.native_speakers.empty() ? 0U : layout.native_speakers[slot]);
        }
        std::vector<std::uint64_t> slot_mismatch_samples(slot_count, 0U);
        std::vector<std::int64_t> slot_max_abs_error(slot_count, 0);
        std::uint64_t frame_compared_samples = 0U;
        std::uint64_t frame_mismatch_samples = 0U;
        for (std::size_t slot = 0U; slot < slot_count; ++slot) {
            const std::uint32_t native_slot = native_slots[slot];
            if (native_slot >= record.channels.size()
                || record.channels[native_slot] == nullptr) { continue; }
            // Missing internal buses invalidate selection, but elapsed output
            // time still advances. Otherwise a recovered bus reuses stale PCM.
            if (!present[slot]) {
                continue;
            }
            // Pre-quantisation waveform correlation is a diagnostic magnitude
            // per frame/speaker. It does not prove level or sign equivalence;
            // the PCM comparison below checks both with the physical slot.
            double cross = 0.0;
            double self = 0.0;
            double reference_energy = 0.0;
            for (std::size_t sample = 0U;
                 sample < record.sample_count; ++sample) {
                const double reference = static_cast<double>(
                    record.channels[native_slot][sample]);
                cross += raw_accum[slot][sample] * reference;
                self += raw_accum[slot][sample] * raw_accum[slot][sample];
                reference_energy += reference * reference;
            }
            if (self > 0.0 && reference_energy > 0.0) {
                internal_pcm_cross_ += std::fabs(
                    cross / std::sqrt(self * reference_energy));
                internal_pcm_self_ += 1.0;
                if (std::getenv("DTSX_P2_CORR_TRACE") != nullptr) {
                    std::cerr << "CORR "
                              << (internal_frame_index_ == 0U
                                  ? 0U : internal_frame_index_ - 1U)
                              << ' ' << slot << ' '
                              << (cross / std::sqrt(self * reference_energy))
                              << '\n';
                }
            }
            for (std::size_t sample = 0U;
                 sample < record.sample_count; ++sample) {
                const std::int64_t reference =
                    static_cast<std::int64_t>(record.channels[native_slot][sample]);
                const std::int64_t error = accum[slot][sample] - reference;
                const std::int64_t absolute = error < 0 ? -error : error;
                ++internal_pcm_compared_samples_;
                ++frame_compared_samples;
                // A reference of digital silence is matched by any decoder
                // that emits nothing, so silent samples cannot evidence
                // LSB-exactness.  Track the audible subset separately.
                if (reference != 0 || accum[slot][sample] != 0) {
                    ++internal_pcm_audible_samples_;
                    if (error != 0) {
                        ++internal_pcm_audible_mismatches_;
                    }
                }
                internal_pcm_max_abs_error_ =
                    (std::max)(internal_pcm_max_abs_error_, absolute);
                if (error != 0) {
                    ++internal_pcm_mismatch_samples_;
                    ++frame_mismatch_samples;
                    ++slot_mismatch_samples[slot];
                    slot_max_abs_error[slot] = (std::max)(
                        slot_max_abs_error[slot], absolute);
                    internal_pcm_frame_exact_ = false;
                }
            }
        }
        internal_pcm_frame_exact_ = rendered.complete
            && frame_compared_samples == static_cast<std::uint64_t>(record.sample_count) * slot_count
            && frame_mismatch_samples == 0U
            && std::all_of(present.begin(), present.end(), [](bool value) { return value; });
        last_aligned_internal_pcm_ = accum;
        const bool verbose_buses =
            std::getenv("DTSX_P2_INTERNAL_PCM_VERBOSE_BUSES") != nullptr;
        const auto dump_buses = [this] {
            for (const InternalAceBus& bus : last_internal_ace_buses_) {
                std::cerr << "  bus chunk=" << bus.audio_chunk_index
                          << " set=" << bus.stream_set_id
                          << " stream=" << bus.stream_index
                          << " channels=" << bus.coded_channel_count
                          << " stereo=" << bus.stereo
                          << " object=" << bus.object_audio
                          << " thf=" << bus.temporal_hole_fill
                          << " coding=" << bus.coding_mode
                          << " effective-ch="
                          << bus.effective_channel_count
                          << " current-mdct="
                          << (bus.short_transform
                                  ? ace_short_transform_block_size(
                                      bus.band_block_count)
                                  : 1024U)
                          << " prev-mdct="
                          << bus.previous_mdct_transform_size
                          << " slots=" << bus.routing_slots[0]
                          << ',' << bus.routing_slots[1]
                          // The LFE payload shares the stream numbering with the
                          // bed streams; routing consumers must be able to tell
                          // the dedicated LFE bus apart from a bed channel.
                          << " lfe="
                          << (bus.payload_type == dtsx::AceStreamType::Lfe
                                  ? 1 : 0)
                          << '\n';
            }
        };
        // Registered bus geometry is a static property of the frame, so the
        // routing dump must stay available on frames that match the oracle
        // exactly and therefore produce no mismatch diagnostics.
        if (verbose_buses && internal_pcm_frame_exact_) {
            std::cerr << "Internal ACE PCM buses frame "
                      << (internal_frame_index_ == 0U
                              ? 0U : internal_frame_index_ - 1U)
                      << " exact=1\n";
            dump_buses();
        }
        if (!internal_pcm_frame_exact_
            && std::getenv("DTSX_P2_INTERNAL_PCM_VERBOSE") != nullptr) {
            std::cerr << "Internal ACE PCM mismatch frame "
                      << (internal_frame_index_ == 0U
                              ? 0U : internal_frame_index_ - 1U)
                      << " samples=" << frame_compared_samples
                      << " mismatches=" << frame_mismatch_samples;
            if (!last_internal_ace_buses_.empty()) {
                const InternalAceBus& bus = last_internal_ace_buses_.front();
                std::uint32_t max_block = 0U;
                for (const std::uint32_t value : bus.band_block_count) {
                    max_block = (std::max)(max_block, value);
                }
                std::cerr << " short=" << bus.short_transform
                          << " lts=" << bus.lts_enabled
                          << " max-block=" << max_block
                          << " prev-mdct="
                          << bus.previous_mdct_transform_size
                          << " thf=" << bus.temporal_hole_fill;
            }
            std::cerr << '\n';
            if (verbose_buses) {
                dump_buses();
            }
            for (std::size_t slot = 0U; slot < slot_count; ++slot) {
                if (slot_mismatch_samples[slot] == 0U) {
                    continue;
                }
                std::cerr << "  slot=" << slot
                          << " native-slot=" << native_slots[slot]
                          << " mismatch-samples="
                          << slot_mismatch_samples[slot]
                          << " max-abs-error=" << slot_max_abs_error[slot]
                          << '\n';
            }
            std::size_t printed = 0U;
            for (std::size_t slot = 0U;
                 slot < slot_count && printed < 16U; ++slot) {
                const auto native_slot=native_slots[slot];
                if (!present[slot] || native_slot>=record.channels.size()
                    || record.channels[native_slot] == nullptr) {
                    continue;
                }
                for (std::size_t sample = 0U;
                     sample < record.sample_count && printed < 16U; ++sample) {
                    const std::int64_t error = accum[slot][sample]
                        - static_cast<std::int64_t>(record.channels[native_slot][sample]);
                    if (error != 0) {
                        std::cerr << "  slot=" << slot
                                  << " native-slot=" << native_slot
                                  << " sample=" << sample
                                  << " error=" << error << '\n';
                        ++printed;
                    }
                }
            }
        }
    }

    bool use_internal_pcm_if_complete(
        const ChannelLayout& layout,
        std::uint32_t sample_count,
        std::vector<std::vector<std::int32_t>>& planar) {
        if (last_internal_ace_buses_.empty()
            || planar.size() != layout.channels.size()) {
            return false;
        }
        // DSP2 routes object chunks through a separate object processor and
        // APE_RenderObjects. Direct ACE buses cannot reproduce that final
        // mix, so never select them as authoritative PCM for such a frame.
        if (internal_object_audio_present_) {
            ++internal_pcm_gate_rejections_;
            return false;
        }
        // Internal PCM is a diagnostic candidate only until the current
        // access unit has passed the DLL differential gate.  Never replace
        // authoritative output based on a previous frame's counters.
        if (!internal_pcm_frame_exact_) {
            ++internal_pcm_gate_rejections_;
            return false;
        }
        // Reuse exactly the candidate checked above. Reassembling raw buses
        // here would omit output timing or advance the history a second time.
        const auto& accum = last_aligned_internal_pcm_;
        if (accum.size() != planar.size()
            || std::any_of(accum.begin(), accum.end(), [sample_count](const auto& plane) {
                return plane.size() != sample_count;
            })) {
            return false;
        }
        for (std::size_t channel = 0U; channel < planar.size(); ++channel) {
            for (std::size_t sample = 0U; sample < sample_count; ++sample) {
                planar[channel][sample] = static_cast<std::int32_t>(
                    (std::max)(static_cast<std::int64_t>(-8388608),
                        (std::min)(static_cast<std::int64_t>(8388607),
                            accum[channel][sample])));
            }
        }
        return true;
    }

    std::optional<dtsx::AceFrameHeader> parse_ace(
        const dtsx::ElementaryFrame& frame,
        std::uint64_t frame_index) {
        const bool non_sync = frame.bytes.size() >= 4U
            && ((static_cast<std::uint32_t>(frame.bytes[0]) << 24U)
                | (static_cast<std::uint32_t>(frame.bytes[1]) << 16U)
                | (static_cast<std::uint32_t>(frame.bytes[2]) << 8U)
                | static_cast<std::uint32_t>(frame.bytes[3]))
                    == dtsx::kUhdNonSyncFrameWord;
        if (p2_player_recovery_.awaiting_sync() && non_sync) {
            // DSP1 returns 6000 without calling any ACE stream decoder until
            // a sync frame arrives after -1020. Do not parse or advance ACE
            // predictive histories on these muted recovery access units.
            last_lnd_metadata_available_ = false;
            active_object_audio_chunk_indices_.clear();
            return std::nullopt;
        }
        dtsx::UhdFrameHeader uhd_header;
        if (dtsx::parse_uhd_frame_header(
                frame.bytes,
                uhd_state_,
                uhd_header)
            != dtsx::UhdHeaderParseResult::Complete) {
            throw std::runtime_error(
                "internal DTS-UHD FTOC parse failed during P2 decode");
        }
        last_full_mix_object_.reset();
        if (uhd_header.has_full_mix_object_metadata)
            last_full_mix_object_ = uhd_header.full_mix_object_metadata;
        // MDE retains the parsed presets when a sync chunk omits LnD, but
        // 29A80 disables normalization/DRC using that chunk's presence flag.
        // On access units without a metadata chunk the flag itself persists.
        last_lnd_metadata_available_ = uhd_header.has_static_lnd_metadata
            && uhd_state_.full_mix_metadata.lnd_signaled;
        last_uhd_sync_frame_ = uhd_header.sync_frame;
        last_lnd_metadata_ = uhd_header.static_lnd_metadata;
        if (uhd_header.full_mix_object_metadata_parse_failed) {
            throw std::runtime_error("internal P2 full-mix object metadata is incomplete");
        }
        // dtsx2FTOC_ExtractStreamParams (Homatic 1A9D00, Sony counterpart)
        // admits the full channel-based P2 profile only for clock selector2
        // and sample-rate multiplier0. ACE's 44.1k header table is independent
        // of this outer profile; do not turn a header-only capability into
        // successful P2 PCM for a stream the profile rejects.
        if (uhd_header.full_channel_based_mix
            && (uhd_header.clock_rate != 48000U || uhd_header.sample_rate != 48000U)) {
            throw std::runtime_error(
                "internal P2 full-mix profile requires 48000 Hz clock and sample rate");
        }
        metadata_object_ids_.insert(
            uhd_header.metadata_object_ids.begin(),
            uhd_header.metadata_object_ids.end());
        for (const auto& association :
             uhd_header.metadata_object_associations) {
            const auto known = std::find_if(
                metadata_object_associations_.begin(),
                metadata_object_associations_.end(),
                [&association](const auto& candidate) {
                    return candidate.object_id == association.object_id
                        && candidate.representation_type
                            == association.representation_type
                        && candidate.audio_chunk_index
                            == association.audio_chunk_index
                        && candidate.navigation_index
                            == association.navigation_index
                        && candidate.channel_layout_index
                            == association.channel_layout_index
                        && candidate.channel_activity_mask
                            == association.channel_activity_mask;
                });
            if (known == metadata_object_associations_.end()) {
                metadata_object_associations_.push_back(association);
            }
        }
        has_3d_object_metadata_ =
            has_3d_object_metadata_ || uhd_header.has_3d_object_metadata;
        for (const auto& object : uhd_header.three_d_object_metadata) {
            const auto found = std::find_if(
                three_d_object_metadata_.begin(),
                three_d_object_metadata_.end(),
                [&object](const auto& candidate) {
                    return candidate.object_id == object.object_id
                        && candidate.layout_mask == object.layout_mask
                        && candidate.speaker_indices == object.speaker_indices;
                });
            if (found == three_d_object_metadata_.end()) {
                three_d_object_metadata_.push_back(object);
            }
        }
        for (const std::uint32_t chunk_index :
             uhd_header.unresolved_object_audio_chunk_indices) {
            if (std::find(
                    unresolved_object_audio_chunk_indices_.begin(),
                    unresolved_object_audio_chunk_indices_.end(),
                    chunk_index)
                == unresolved_object_audio_chunk_indices_.end()) {
                unresolved_object_audio_chunk_indices_.push_back(chunk_index);
            }
        }
        // SetFrameSegments is per-access-unit state in the native wrapper;
        // object-audio chunk presence must not leak from a prior frame with
        // metadata into a frame that carries no associations.
        active_object_audio_chunk_indices_.clear();
        if (!uhd_header.metadata_object_associations.empty()) {
            for (const auto& association :
                 uhd_header.metadata_object_associations) {
                if (std::find(
                           active_object_audio_chunk_indices_.begin(),
                           active_object_audio_chunk_indices_.end(),
                           association.audio_chunk_index)
                        != active_object_audio_chunk_indices_.end()) {
                    continue;
                }
                active_object_audio_chunk_indices_.push_back(
                    association.audio_chunk_index);
            }
        }
        const auto main_chunk = std::find_if(
            uhd_header.audio_chunks.begin(),
            uhd_header.audio_chunks.end(),
            [](const dtsx::UhdChunk& candidate) {
                return candidate.id == 1U;
            });
        if (main_chunk == uhd_header.audio_chunks.end()) {
            throw std::runtime_error(
                "DTS-UHD frame has no valid ACE audio chunk");
        }
        const std::uint32_t main_audio_chunk_index = main_chunk->index;
        last_main_waveform_id_ = main_audio_chunk_index;
        // Native DSP1 decodes every FTOC audio chunk through the asset
        // decoder, but the separate object decoder is entered only for
        // chunks returned by DTSX2_MDE_GetAudioChunk from an object record.
        // A non-main chunk is therefore not automatically object audio: it
        // may be an unmapped supplemental channel-set.  Keep this distinction
        // for bus routing/export instead of classifying all chunk indices
        // other than the main one as objects.
        const auto is_object_audio_chunk = [this, main_audio_chunk_index](
                                                std::uint32_t chunk_index) {
            if (chunk_index == main_audio_chunk_index) {
                return false;
            }
            return std::find(
                       active_object_audio_chunk_indices_.begin(),
                       active_object_audio_chunk_indices_.end(),
                       chunk_index)
                != active_object_audio_chunk_indices_.end();
        };
        const auto activity_mask_for_chunk = [&uhd_header,
                                               &is_object_audio_chunk](
                                                  std::uint32_t chunk_index) {
            if (!is_object_audio_chunk(chunk_index)) {
                return std::pair<std::uint32_t, bool>{
                    uhd_header.speaker_activity_mask, false};
            }
            std::uint32_t mask = 0U;
            bool found = false;
            bool consistent = true;
            for (const auto& association :
                 uhd_header.metadata_object_associations) {
                if (association.audio_chunk_index != chunk_index) {
                    continue;
                }
                if (!found) {
                    mask = association.channel_activity_mask;
                    found = true;
                } else if (association.channel_activity_mask != mask) {
                    consistent = false;
                }
            }
            // Native object decoder registers a channel mask from the object
            // record. If multiple records disagree, retain the FTOC mask and
            // keep the bus diagnostic rather than inventing a merge.
            if (!found || !consistent || mask == 0U) {
                return std::pair<std::uint32_t, bool>{
                    uhd_header.speaker_activity_mask, false};
            }
            return std::pair<std::uint32_t, bool>{mask, true};
        };
        std::vector<const dtsx::UhdChunk*> selected_chunks;
        selected_chunks.push_back(&*main_chunk);
        for (const auto& association :
             uhd_header.metadata_object_associations) {
            const auto object_chunk = std::find_if(
                uhd_header.audio_chunks.begin(),
                uhd_header.audio_chunks.end(),
                [&association](const dtsx::UhdChunk& candidate) {
                    return candidate.index == association.audio_chunk_index;
                });
            if (object_chunk != uhd_header.audio_chunks.end()
                && std::find(
                       selected_chunks.begin(), selected_chunks.end(),
                       &*object_chunk) == selected_chunks.end()) {
                selected_chunks.push_back(&*object_chunk);
            }
        }
        for (const std::uint32_t object_chunk_index :
             active_object_audio_chunk_indices_) {
            const auto object_chunk = std::find_if(
                uhd_header.audio_chunks.begin(),
                uhd_header.audio_chunks.end(),
                [object_chunk_index](const dtsx::UhdChunk& candidate) {
                    return candidate.index == object_chunk_index;
                });
            if (object_chunk != uhd_header.audio_chunks.end()
                && std::find(
                       selected_chunks.begin(), selected_chunks.end(),
                       &*object_chunk) == selected_chunks.end()) {
                selected_chunks.push_back(&*object_chunk);
            }
        }
        // DTSHD_UHDAssetDecoder_SetFrameSegments receives the complete FTOC
        // segment list and DecodeSubframe walks every ACE audio chunk.  Do
        // not make metadata association the admission criterion: a valid
        // supplemental/object chunk may be intentionally unmapped by MDE and
        // still has to produce an independent PCM bus.
        for (const dtsx::UhdChunk& candidate : uhd_header.audio_chunks) {
            if (candidate.id != 1U
                || std::find(
                       selected_chunks.begin(), selected_chunks.end(),
                       &candidate) != selected_chunks.end()) {
                continue;
            }
            selected_chunks.push_back(&candidate);
        }
        dtsx::AceFrameHeader main_ace_header;
        bool first_chunk = true;
        for (const dtsx::UhdChunk* chunk : selected_chunks) {
            const std::size_t first_bus = last_internal_ace_buses_.size();
            if (chunk == nullptr
                || chunk->offset > frame.bytes.size()
                || chunk->size > frame.bytes.size() - chunk->offset) {
                throw InternalAceDecodeError(
                    "internal DTS-UHD ACE audio chunk is malformed");
            }
            dtsx::AceFrameHeader ace_header;
            dtsx::AceFrameParserState& chunk_parser_state =
                ace_frame_states_[chunk->index];
            const auto frame_parse_result = dtsx::parse_ace_frame_header(
                    frame.bytes.data() + chunk->offset,
                    chunk->size,
                    chunk_parser_state,
                    ace_header);
            if (frame_parse_result != dtsx::AceFrameParseResult::Complete) {
                if (frame_parse_result == dtsx::AceFrameParseResult::Unsupported) {
                    // Unsupported here denotes C34A0's -10012 header codes;
                    // valid-but-unported waveform geometry is checked below.
                    throw InternalAceDecodeError(
                        "internal DTS-UHD ACE frame header is rejected by codec");
                }
                std::string prefix;
                const std::size_t preview = (std::min)(
                    static_cast<std::size_t>(8U),
                    static_cast<std::size_t>(chunk->size));
                static constexpr char hex[] = "0123456789abcdef";
                for (std::size_t index = 0U; index < preview; ++index) {
                    const std::uint8_t byte =
                        frame.bytes[chunk->offset + index];
                    prefix.push_back(hex[byte >> 4U]);
                    prefix.push_back(hex[byte & 0x0FU]);
                }
                throw InternalAceDecodeError(
                    "internal DTS-UHD ACE frame header is malformed (chunk "
                    + std::to_string(chunk->index) + ", result "
                    + std::to_string(static_cast<int>(frame_parse_result))
                    + ", offset " + std::to_string(chunk->offset)
                    + ", size " + std::to_string(chunk->size)
                    + ", bytes " + prefix + ")");
            }
            if (first_chunk) {
                main_ace_header = ace_header;
                first_chunk = false;
            }
        // homatic_libHwAudio_dtsx.so updates frame segments before every
        // DecodeSubframe.  A changed ACE stream-set topology therefore cannot
        // reuse the previous ACEW registration/history even when the PCM
        // geometry (rate and duration) is unchanged.  Compare the fields that
        // define the native stream-set registration and reset state exactly at
        // that boundary.
        const auto same_stream_set_topology = [](
            const std::vector<dtsx::AceStreamSetHeader>& lhs,
            const std::vector<dtsx::AceStreamSetHeader>& rhs) noexcept {
            if (lhs.size() != rhs.size()) {
                return false;
            }
            for (std::size_t index = 0U; index < lhs.size(); ++index) {
                const auto& a = lhs[index];
                const auto& b = rhs[index];
                if (a.id != b.id || a.lfe_channels != b.lfe_channels
                    || a.mono_bandwidth_modes != b.mono_bandwidth_modes
                    || a.stereo_bandwidth_modes != b.stereo_bandwidth_modes) {
                    return false;
                }
            }
            return true;
        };
        AceChunkGeometry& previous_geometry =
            ace_chunk_geometries_[chunk->index];
        const bool topology_changed = previous_geometry.initialized
            && !same_stream_set_topology(
                previous_geometry.stream_sets, ace_header.stream_sets);
        if (previous_geometry.initialized
            && (previous_geometry.sample_rate != ace_header.sample_rate
                || previous_geometry.frame_duration != ace_header.frame_duration
                || topology_changed)) {
            if (chunk->index == last_main_waveform_id_) p2_renderer_format_changed_ = true;
            // DTSX2_ACEW_SetFrameInitParams/Reset keeps streamset decoder,
            // MDCT, LTS and de-emphasis histories tied to frame geometry.
            // Never carry predictive state across a geometry reinitialization.
            const std::uint64_t chunk_namespace =
                (static_cast<std::uint64_t>(chunk->index & 0x7FFFU)
                 << 48U);
            const auto same_chunk = [chunk_namespace](std::uint64_t key) {
                return (key & 0x7FFF000000000000ULL) == chunk_namespace;
            };
            const auto erase_chunk = [same_chunk](auto& states) {
                for (auto iterator = states.begin(); iterator != states.end();) {
                    if (same_chunk(iterator->first)) {
                        iterator = states.erase(iterator);
                    } else {
                        ++iterator;
                    }
                }
            };
            erase_chunk(ace_stream_states_);
            erase_chunk(ace_mdct_histories_);
            erase_chunk(ace_integer_pcm_histories_);
            erase_chunk(ace_lts_histories_);
            erase_chunk(ace_deemphasis_states_);
            erase_chunk(ace_deemphasis_delayed_);
            erase_chunk(ace_thf_stream_histories_);
            erase_chunk(ace_streamset_prng_);
            ace_frame_states_.erase(chunk->index);
        }
        previous_geometry.initialized = true;
        previous_geometry.sample_rate = ace_header.sample_rate;
        previous_geometry.frame_duration = ace_header.frame_duration;
        previous_geometry.stream_sets = ace_header.stream_sets;
        std::uint32_t chunk_channel_ordinal = 0U;
        for (const dtsx::AceStreamPayload& payload
             : ace_header.stream_payloads) {
            if (payload.stream_set_index >= ace_header.stream_sets.size()
                || payload.offset > chunk->size
                || payload.size > chunk->size - payload.offset) {
                throw InternalAceDecodeError(
                    "internal DTS-UHD ACE stream payload is malformed");
            }
            // DTSAceStreamsetDecoder_Decode: dtsAce_PRNGRandUint on the
            // streamset decoder dword, then BandDequant_SetRandomSeed.
            const std::uint64_t streamset_prng_key =
                (static_cast<std::uint64_t>(chunk->index & 0x7FFFU) << 48U)
                | ace_header.stream_sets[payload.stream_set_index].id;
            const std::uint32_t band_dequant_seed =
                dtsx::ace_prng_rand_uint(
                    ace_streamset_prng_.try_emplace(streamset_prng_key,
                        dtsx::kAceStreamsetInitialSeed).first->second);
            if (payload.type != dtsx::AceStreamType::Lfe) {
                // A 512-sample stream uses format1 band geometry throughout
                // allocation/dequantization/THF. Truncating a format0 synthesis
                // plane is not that algorithm. Admit it after those stages are
                // ported together; the frame parser itself follows C34A0.
                if (ace_header.frame_duration != 1024U) {
                    throw std::runtime_error(
                        "internal ACE waveform frame geometry is unsupported");
                }
                const bool stereo =
                    payload.type == dtsx::AceStreamType::Stereo;
                const std::uint64_t key = ace_payload_state_key(
                    chunk->index,
                    ace_header.stream_sets[payload.stream_set_index].id,
                    payload.stream_index,
                    stereo);
                auto found = ace_stream_states_.find(key);
                auto history = ace_mdct_histories_.find(key);
                if (history == ace_mdct_histories_.end()) {
                    history = ace_mdct_histories_.emplace(
                        key, dtsx::AceMdctHistoryBank{}).first;
                    history->second.reset(stereo ? 2U : 1U);
                }
                const dtsx::AceStreamPrefixState* previous =
                    found != ace_stream_states_.end()
                    ? &found->second : nullptr;
                const std::uint32_t previous_mdct_transform_size =
                    static_cast<std::uint32_t>(
                        history->second.previous_transform_size());
                dtsx::AceStreamPrefixState next = previous != nullptr
                    ? *previous : dtsx::AceStreamPrefixState{};
                dtsx::AceStreamPrefix prefix;
                if (dtsx::parse_ace_stream_prefix(
                        frame.bytes.data() + chunk->offset + payload.offset,
                        payload.size,
                        stereo,
                        ace_header.stream_sets[payload.stream_set_index]
                            .predictive,
                        ace_header.sample_rate,
                        payload.bandwidth_mode,
                        previous,
                        next,
                        prefix) != dtsx::AceStreamParseResult::Complete) {
                    throw InternalAceDecodeError(
                        "internal DTS-UHD ACE stream prefix is malformed");
                }
                std::vector<std::vector<std::int32_t>> integer_pcm;
                const auto synthesize_integer = [&](dtsx::AceIntegerSynthesisFrame input) {
                    const unsigned channels=stereo?2U:1U;
                    dtsx::AceThfIntegerControl control;
                    control.channels=channels;control.first=prefix.first_effective_channel;
                    control.last=control.first+prefix.effective_channel_count-1U;
                    control.off=prefix.coding_mode==dtsx::AceCodingMode::Off;
                    control.enabled=prefix.temporal_hole_fill;
                    dtsx::AceWaveformGeometry geometry;
                    if (!geometry.initialize(ace_header.sample_rate, ace_header.frame_duration,
                            prefix.short_transform ? 7U : 10U)) return false;
                    if(!dtsx::ace_thf_set_common_windows_i32(control,ace_header.sample_rate,
                        channels,geometry.exponent,geometry.format,prefix.effective_bands))return false;
                    control.bounds = geometry.bounds;
                    for(unsigned b=0;b<22U;++b){
                        control.allocation[b]=static_cast<std::int32_t>(prefix.allocation[b]);
                        control.modes[b]=static_cast<std::int32_t>(prefix.stereo_coding[b]);}
                    auto& state=ace_integer_pcm_histories_[key];
                    if(state.channels!=channels&&!state.reset(channels))return false;
                    if(!dtsx::ace_synthesize_pcm_i32(state,input,control,prefix.lts_enabled,
                        prefix.lts_lag,prefix.lts_filter_index,ace_header.deemphasis_enabled,
                        1825361152,integer_pcm))return false;
                    // CA9A7's Windows MDCT always owns a1024-word plane.
                    // A different stream size requires the coordinated format path.
                    if (geometry.samples != 1024U) { integer_pcm.clear(); return false; }
                    ++internal_integer_synthesis_frames_;
                    return true;
                };
                if (prefix.num_coded_bands == 0U
                    && prefix.coding_mode == dtsx::AceCodingMode::Off
                    && prefix.effective_channel_count != 0U) {
                    dtsx::AceIntegerSynthesisFrame silent; silent.coefficients.assign((stereo?2U:1U)*1024U,0); silent.seed=band_dequant_seed; (void)synthesize_integer(std::move(silent));
                    InternalAceBus bus;
                    bus.stream_key = key;
                    bus.audio_chunk_index = chunk->index;
                    bus.object_audio = is_object_audio_chunk(chunk->index);
                    const auto [activity_mask, from_metadata] =
                        activity_mask_for_chunk(chunk->index);
                    bus.stream_set_id = ace_header.stream_sets[
                        payload.stream_set_index].id;
                    bus.stream_index = payload.stream_index;
                    bus.channel_ordinal = chunk_channel_ordinal;
                    bus.coding_mode = static_cast<std::uint32_t>(
                        prefix.coding_mode);
                    bus.effective_channel_count =
                        prefix.effective_channel_count;
                    bus.coded_channel_count = payload.channel_count;
                    bus.physical_mask = activity_mask;
                    bus.object_mask_from_metadata = from_metadata;
                    bus.payload_type = payload.type;
                    bus.bandwidth_mode = payload.bandwidth_mode;
                    bus.stereo = stereo;
                    bus.frame_index = internal_frame_index_;
                    bus.sample_rate = ace_header.sample_rate;
                    bus.frame_duration = ace_header.frame_duration;
                    bus.routing_slots = ace_routing_slots(
                        bus.physical_mask, bus.stream_index, stereo,
                        bus.coded_channel_count);
                    // Sony ProcessSilence selects the long transform and
                    // FillSilence zeros its spectral plane. It still runs
                    // THF state, MDCT history, LTS and delayed de-emphasis:
                    // a silent spectrum does not imply a silent PCM frame.
                    if (ace_header.frame_duration
                        != dtsx::AceMdctHistoryBank::kHistorySamples) {
                        throw std::runtime_error(
                            "internal ACE silence frame geometry is unsupported");
                    }
                    bus.spectral_coefficients.assign(
                        stereo ? 2U : 1U,
                        std::vector<float>(ace_header.frame_duration, 0.0F));
                    dtsx::AceScalarMatrix silence_lognorm{};
                    for (auto& channel_norms : silence_lognorm) {
                        channel_norms.fill(-32768);
                    }
                    std::uint32_t thf_seed = band_dequant_seed;
                    bool synthesis_ok = dtsx::ace_temporal_hole_fill_process(
                        bus.spectral_coefficients, prefix.allocation,
                        ace_header.sample_rate, payload.bandwidth_mode,
                        prefix.effective_bands, 0U, false, false,
                        ace_thf_stream_histories_[key], thf_seed,
                        &prefix.stereo_coding, &silence_lognorm,
                        prefix.coding_mode);
                    // TRANSFORM(0) is exactly zero; the history/overlap stage
                    // below supplies the delayed waveform and transition tail.
                    bus.pcm = bus.spectral_coefficients;
                    const bool apply_deemphasis = consume_delayed_deemphasis_flag(
                        ace_deemphasis_delayed_, key,
                        ace_header.deemphasis_enabled);
                    ++internal_synthesis_frames_;
                    for (std::size_t channel = 0U;
                         channel < bus.pcm.size() && synthesis_ok; ++channel) {
                        auto& samples = bus.pcm[channel];
                        const std::uint64_t channel_key =
                            stream_channel_state_key(key, channel);
                        synthesis_ok = dtsx::ace_mdct_overlap_frame_f32(
                            history->second, channel, samples, 1024U,
                            previous_mdct_transform_size)
                            && apply_internal_lts(ace_lts_histories_[channel_key],
                                samples, false, 0U, 0U)
                            && (!apply_deemphasis
                                || apply_internal_deemphasis(
                                    ace_deemphasis_states_, channel_key, samples));
                        if (synthesis_ok) {
                            dtsx::ace_apply_native_pcm_scale(samples);
                            for (const float sample : samples) {
                                bus.peak = (std::max)(bus.peak, std::fabs(sample));
                            }
                        }
                    }
                    if (synthesis_ok) {
                        last_internal_ace_buses_.push_back(std::move(bus));
                    } else {
                        ++internal_synthesis_failures_;
                    }
                }
                // Off uses silence synthesis above. Every other mode runs
                // BandDequant across all effective bands, including frames
                // with zero coded bands (SHF and final norm refinement).
                if (prefix.coding_mode != dtsx::AceCodingMode::Off) {
                    bool spectral_ok = false;
                    if (stereo) {
                        dtsx::AceStereoSpectralPayload spectral;
                        std::uint32_t hole_fill_seed = band_dequant_seed;
                        spectral_ok = dtsx::consume_ace_stereo_spectral_payload(
                            frame.bytes.data() + chunk->offset + payload.offset,
                            payload.size, ace_header.sample_rate, prefix,
                            spectral,
                            &hole_fill_seed);
                        if (spectral_ok) {
                            dtsx::AceIntegerSynthesisFrame integer_input;
                            if(dtsx::ace_prepare_synthesis_i32(ace_header.sample_rate,stereo?2U:1U,prefix,spectral,integer_input))
                                (void)synthesize_integer(std::move(integer_input));
                            if (!dtsx::commit_ace_stream_lognorm(
                                    next, prefix, spectral.finalized_lognorm_q10)) {
                                throw InternalAceDecodeError(
                                    "internal ACE finalized predictor is malformed");
                            }
                            std::vector<std::vector<float>> left;
                            std::vector<std::vector<float>> right;
                            left.reserve(spectral.bands.size());
                            right.reserve(spectral.bands.size());
                            for (const auto& band : spectral.bands) {
                                left.push_back(band.left_spectrum);
                                right.push_back(band.right_spectrum);
                            }
                            std::vector<float> left_coefficients;
                            std::vector<float> right_coefficients;
                            const bool left_ok =
                                dtsx::ace_pack_spectral_frame(
                                    ace_header.sample_rate, left,
                                    left_coefficients);
                            const bool right_ok =
                                dtsx::ace_pack_spectral_frame(
                                    ace_header.sample_rate, right,
                                    right_coefficients);
                            const bool packed_ok = left_ok && right_ok;
                            const std::size_t thf_transform =
                                spectral.short_transform
                                ? ace_short_transform_block_size(
                                      spectral.band_block_count)
                                : 1024U;
                            const std::uint32_t thf_shift =
                                ace_thf_transform_shift(thf_transform);
                            if (packed_ok) {
                                std::vector<std::vector<float>> thf_planes{
                                    left_coefficients, right_coefficients};
                                // Native GetRandomSeed forwards the state after
                                // SpectralHoleFill, not the stream's initial seed.
                                std::uint32_t thf_seed = hole_fill_seed;
                                std::array<std::int32_t, 22> thf_beta{};
                                for (std::size_t band = 0U;
                                     band < spectral.bands.size()
                                     && band < thf_beta.size(); ++band) {
                                    thf_beta[band] = spectral.bands[band]
                                        .mid_side_ratio.beta_q15;
                                }
                                if (dtsx::ace_temporal_hole_fill_process(
                                        thf_planes,
                                        prefix.allocation,
                                        ace_header.sample_rate,
                                        payload.bandwidth_mode,
                                        static_cast<std::uint32_t>(
                                            spectral.bands.size()),
                                        thf_shift,
                                        spectral.short_transform,
                                        prefix.temporal_hole_fill,
                                        ace_thf_stream_histories_[key],
                                        thf_seed,
                                        &prefix.stereo_coding,
                                        &spectral.finalized_lognorm_q10,
                                        prefix.coding_mode,
                                        &thf_beta)
                                    && thf_planes.size() == 2U) {
                                    left_coefficients = std::move(
                                        thf_planes[0]);
                                    right_coefficients = std::move(
                                        thf_planes[1]);
                                }
                            }
                            std::vector<float> left_samples;
                            std::vector<float> right_samples;
                            const std::size_t short_block_size =
                                ace_short_transform_block_size(
                                    spectral.band_block_count);
                            const bool transform_ok = packed_ok
                                && (spectral.short_transform
                                    ? (short_block_size != 0U
                                       && (use_native_mdct_candidate()
                                           ? dtsx::ace_inverse_transform_packed_blocks_native_candidate(
                                                 left_coefficients,
                                                 short_block_size, left_samples)
                                           : dtsx::ace_inverse_transform_packed_blocks(
                                                 left_coefficients,
                                                 short_block_size, left_samples))
                                       && (use_native_mdct_candidate()
                                           ? dtsx::ace_inverse_transform_packed_blocks_native_candidate(
                                                 right_coefficients,
                                                 short_block_size, right_samples)
                                           : dtsx::ace_inverse_transform_packed_blocks(
                                                 right_coefficients,
                                                 short_block_size, right_samples)))
                                    : (use_native_mdct_candidate()
                                       ? (dtsx::ace_inverse_transform_native_candidate(
                                              left_coefficients, left_samples)
                                          && dtsx::ace_inverse_transform_native_candidate(
                                              right_coefficients, right_samples))
                                       : (dtsx::ace_inverse_transform_reference(
                                              left_coefficients, left_samples)
                                          && dtsx::ace_inverse_transform_reference(
                                              right_coefficients, right_samples))));
                            const bool overlap_ok = transform_ok
                                && dtsx::ace_mdct_overlap_frame_f32(
                                    history->second, 0U, left_samples,
                                    spectral.short_transform
                                        ? short_block_size : 1024U,
                                    previous_mdct_transform_size)
                                && dtsx::ace_mdct_overlap_frame_f32(
                                    history->second, 1U, right_samples,
                                    spectral.short_transform
                                        ? short_block_size : 1024U,
                                    previous_mdct_transform_size);
                            if (!overlap_ok && left_samples.size() > 512U) {
                                ++internal_long_transform_rejections_;
                            }
                            const bool lts_ok = overlap_ok
                                && apply_internal_lts(
                                    ace_lts_histories_[
                                        stream_channel_state_key(key, 0U)],
                                    left_samples,
                                    prefix.lts_enabled,
                                    prefix.lts_lag,
                                    prefix.lts_filter_index)
                                && apply_internal_lts(
                                    ace_lts_histories_[
                                        stream_channel_state_key(key, 1U)],
                                    right_samples,
                                    prefix.lts_enabled,
                                    prefix.lts_lag,
                                    prefix.lts_filter_index);
                            const bool apply_deemphasis =
                                consume_delayed_deemphasis_flag(
                                    ace_deemphasis_delayed_, key,
                                    ace_header.deemphasis_enabled);
                            const bool deemphasis_ok = lts_ok
                                && (!apply_deemphasis
                                    || (apply_internal_deemphasis(
                                        ace_deemphasis_states_,
                                        stream_channel_state_key(key, 0U),
                                        left_samples)
                                        && apply_internal_deemphasis(
                                            ace_deemphasis_states_,
                                            stream_channel_state_key(key, 1U),
                                            right_samples)));
                            // The Sony x64 float path runs de-emphasis and
                            // then the 2^-15 PCM scale; the saturating left
                            // shift only exists in the ARM32 Q31 build.
                            if (deemphasis_ok) {
                                dtsx::ace_apply_native_pcm_scale(left_samples);
                                dtsx::ace_apply_native_pcm_scale(right_samples);
                                if (left_samples.size()
                                        != ace_header.frame_duration
                                    || right_samples.size()
                                        != ace_header.frame_duration) {
                                    ++internal_synthesis_failures_;
                                } else {
                                    float peak = 0.0F;
                                    for (const auto& channel :
                                         {left_samples, right_samples}) {
                                        for (const float sample : channel) {
                                            peak = (std::max)(peak,
                                                std::fabs(sample));
                                        }
                                    }
                                    InternalAceBus bus;
                                    bus.stream_key = key;
                                    bus.audio_chunk_index = chunk->index;
                                    bus.object_audio =
                                        is_object_audio_chunk(chunk->index);
                                    const auto [activity_mask, from_metadata] =
                                        activity_mask_for_chunk(chunk->index);
                                    bus.stream_set_id = ace_header.stream_sets[
                                    payload.stream_set_index].id;
                                    bus.stream_index = payload.stream_index;
                                    bus.channel_ordinal =
                                        chunk_channel_ordinal;
                                    bus.coding_mode = static_cast<std::uint32_t>(
                                        prefix.coding_mode);
                                    bus.effective_channel_count =
                                        prefix.effective_channel_count;
                                    bus.coded_channel_count = payload.channel_count;
                                    bus.physical_mask = activity_mask;
                                    bus.object_mask_from_metadata =
                                        from_metadata;
                                    bus.payload_type = payload.type;
                                    bus.bandwidth_mode = payload.bandwidth_mode;
                                    bus.stereo = true;
                                    bus.short_transform = spectral.short_transform;
                                    bus.spectral_hole_fill =
                                        prefix.spectral_hole_fill;
                                    bus.temporal_hole_fill =
                                        prefix.temporal_hole_fill;
                                    if (spectral.short_transform) {
                                        ++internal_short_transform_frames_;
                                    }
                                    bus.lts_enabled = prefix.lts_enabled;
                                    bus.lts_lag = prefix.lts_lag;
                                    bus.lts_filter_index = prefix.lts_filter_index;
                                    bus.lts_filter_reused = prefix.lts_filter_reused;
                                    (void)dtsx::ace_lts_filter_coefficients(
                                    prefix.lts_filter_index,
                                    bus.lts_center_q31,
                                    bus.lts_adjacent_q31,
                                bus.lts_outer_q31);
                                    bus.mdct_history_initialized =
                                    history->second.channel_count() != 0U;
                                    bus.previous_mdct_transform_size =
                                        previous_mdct_transform_size;
                                    bus.routing_slots = ace_routing_slots(
                                        bus.physical_mask,
                                        bus.stream_index, true,
                                        bus.coded_channel_count);
                                    bus.band_block_count = spectral.band_block_count;
                                    bus.bit_allocation = prefix.allocation;
                                    bus.peak = peak;
                                    {
                                        const std::vector<std::vector<float>>
                                            thf_coefficients{
                                                left_coefficients,
                                                right_coefficients};
                                        (void)dtsx::ace_temporal_hole_fill_calc_block_sq_norms(
                                            thf_coefficients,
                                            ace_header.sample_rate,
                                            payload.bandwidth_mode,
                                            static_cast<std::uint32_t>(
                                                spectral.bands.size()),
                                            2U,
                                            dtsx::ace_thf_block_sample_stride(
                                                0U),
                                            dtsx::ace_thf_energy_bin_shift(
                                                spectral.short_transform),
                                            bus.temporal_hole_fill_norms,
                                            bus.temporal_hole_fill_active);
                                    }
                                    bus.spectral_coefficients.emplace_back(
                                        std::move(left_coefficients));
                                    bus.spectral_coefficients.emplace_back(
                                        std::move(right_coefficients));
                                    bus.pcm.emplace_back(std::move(left_samples));
                                    bus.pcm.emplace_back(std::move(right_samples));
                                    last_internal_ace_buses_.push_back(std::move(bus));
                                }
                            }
                            ++internal_synthesis_frames_;
                            if (!left_ok || !right_ok || !transform_ok
                                || !overlap_ok || !lts_ok
                                || !deemphasis_ok) {
                                ++internal_synthesis_failures_;
                            }
                        }
                    } else {
                        dtsx::AceSpectralPayload spectral;
                        std::uint32_t hole_fill_seed = band_dequant_seed;
                        spectral_ok = dtsx::consume_ace_mono_spectral_payload(
                            frame.bytes.data() + chunk->offset + payload.offset,
                            payload.size, ace_header.sample_rate, prefix,
                            spectral,
                            &hole_fill_seed);
                        if (spectral_ok) {
                            dtsx::AceIntegerSynthesisFrame integer_input;
                            if(dtsx::ace_prepare_synthesis_i32(ace_header.sample_rate,stereo?2U:1U,prefix,spectral,integer_input))
                                (void)synthesize_integer(std::move(integer_input));
                            if (!dtsx::commit_ace_stream_lognorm(
                                    next, prefix, spectral.finalized_lognorm_q10)) {
                                throw InternalAceDecodeError(
                                    "internal ACE finalized predictor is malformed");
                            }
                            std::vector<float> coefficients;
                            const bool packed_ok =
                                dtsx::ace_pack_spectral_frame(
                                    ace_header.sample_rate,
                                    spectral.spectra,
                                    coefficients);
                            if (packed_ok) {
                                std::vector<std::vector<float>> thf_planes{
                                    coefficients};
                                std::uint32_t thf_seed = hole_fill_seed;
                                const std::size_t thf_transform =
                                    spectral.short_transform
                                    ? ace_short_transform_block_size(
                                          spectral.band_block_count)
                                    : 1024U;
                                const std::uint32_t thf_shift =
                                    ace_thf_transform_shift(thf_transform);
                                if (dtsx::ace_temporal_hole_fill_process(
                                        thf_planes,
                                        prefix.allocation,
                                        ace_header.sample_rate,
                                        payload.bandwidth_mode,
                                        static_cast<std::uint32_t>(
                                            spectral.spectra.size()),
                                        thf_shift,
                                        spectral.short_transform,
                                        prefix.temporal_hole_fill,
                                        ace_thf_stream_histories_[key],
                                        thf_seed,
                                        &prefix.stereo_coding,
                                        &spectral.finalized_lognorm_q10,
                                        prefix.coding_mode)
                                    && !thf_planes.empty()) {
                                    coefficients = std::move(thf_planes[0]);
                                }
                            }
                            std::vector<float> samples;
                            ++internal_synthesis_frames_;
                            const std::size_t short_block_size =
                                ace_short_transform_block_size(
                                    spectral.band_block_count);
                            const bool transform_ok = packed_ok
                                && (spectral.short_transform
                                    ? (short_block_size != 0U
                                       && (use_native_mdct_candidate()
                                           ? dtsx::ace_inverse_transform_packed_blocks_native_candidate(
                                                 coefficients, short_block_size,
                                                 samples)
                                           : dtsx::ace_inverse_transform_packed_blocks(
                                                 coefficients, short_block_size,
                                                 samples)))
                                    : (use_native_mdct_candidate()
                                       ? dtsx::ace_inverse_transform_native_candidate(
                                             coefficients, samples)
                                       : dtsx::ace_inverse_transform_reference(
                                             coefficients, samples)));
                            const bool overlap_ok = transform_ok
                                && dtsx::ace_mdct_overlap_frame_f32(
                                    history->second, 0U, samples,
                                    spectral.short_transform
                                        ? short_block_size : 1024U,
                                    previous_mdct_transform_size);
                            if (!overlap_ok && samples.size() > 512U) {
                                ++internal_long_transform_rejections_;
                            }
                            const bool lts_ok = overlap_ok
                                && apply_internal_lts(
                                    ace_lts_histories_[
                                        stream_channel_state_key(key, 0U)],
                                    samples,
                                    prefix.lts_enabled,
                                    prefix.lts_lag,
                                    prefix.lts_filter_index);
                            const bool apply_deemphasis =
                                consume_delayed_deemphasis_flag(
                                    ace_deemphasis_delayed_, key,
                                    ace_header.deemphasis_enabled);
                            const bool deemphasis_ok = lts_ok
                                && (!apply_deemphasis
                                    || apply_internal_deemphasis(
                                        ace_deemphasis_states_,
                                        stream_channel_state_key(key, 0U),
                                        samples));
                            // The Sony x64 float path runs de-emphasis and
                            // then the 2^-15 PCM scale; the saturating left
                            // shift only exists in the ARM32 Q31 build.
                            if (deemphasis_ok) {
                                dtsx::ace_apply_native_pcm_scale(samples);
                                if (samples.size() != ace_header.frame_duration) {
                                    ++internal_synthesis_failures_;
                                } else {
                                    float peak = 0.0F;
                                    for (const float sample : samples) {
                                        peak = (std::max)(peak, std::fabs(sample));
                                    }
                                    InternalAceBus bus;
                                    bus.stream_key = key;
                                    bus.audio_chunk_index = chunk->index;
                                    bus.object_audio =
                                        is_object_audio_chunk(chunk->index);
                                    const auto [activity_mask, from_metadata] =
                                        activity_mask_for_chunk(chunk->index);
                                    bus.stream_set_id = ace_header.stream_sets[
                                    payload.stream_set_index].id;
                                    bus.stream_index = payload.stream_index;
                                    bus.channel_ordinal =
                                        chunk_channel_ordinal;
                                    bus.coding_mode = static_cast<std::uint32_t>(
                                        prefix.coding_mode);
                                    bus.effective_channel_count =
                                        prefix.effective_channel_count;
                                    bus.coded_channel_count = payload.channel_count;
                                    bus.physical_mask = activity_mask;
                                    bus.object_mask_from_metadata =
                                        from_metadata;
                                    bus.payload_type = payload.type;
                                    bus.bandwidth_mode = payload.bandwidth_mode;
                                    bus.stereo = false;
                                    bus.short_transform = spectral.short_transform;
                                    bus.spectral_hole_fill =
                                        prefix.spectral_hole_fill;
                                    bus.temporal_hole_fill =
                                        prefix.temporal_hole_fill;
                                    if (spectral.short_transform) {
                                        ++internal_short_transform_frames_;
                                    }
                                    bus.lts_enabled = prefix.lts_enabled;
                                    bus.lts_lag = prefix.lts_lag;
                                    bus.lts_filter_index = prefix.lts_filter_index;
                                    bus.lts_filter_reused = prefix.lts_filter_reused;
                                    (void)dtsx::ace_lts_filter_coefficients(
                                    prefix.lts_filter_index,
                                    bus.lts_center_q31,
                                    bus.lts_adjacent_q31,
                                bus.lts_outer_q31);
                                    bus.mdct_history_initialized =
                                        history->second.channel_count() != 0U;
                                    bus.previous_mdct_transform_size =
                                        previous_mdct_transform_size;
                                    bus.routing_slots = ace_routing_slots(
                                        bus.physical_mask,
                                        bus.stream_index, false,
                                        bus.coded_channel_count);
                                    bus.band_block_count = spectral.band_block_count;
                                    bus.bit_allocation = prefix.allocation;
                                    bus.peak = peak;
                                    {
                                        const std::vector<std::vector<float>>
                                            thf_coefficients{coefficients};
                                        (void)dtsx::ace_temporal_hole_fill_calc_block_sq_norms(
                                            thf_coefficients,
                                            ace_header.sample_rate,
                                            payload.bandwidth_mode,
                                            static_cast<std::uint32_t>(
                                                spectral.spectra.size()),
                                            1U,
                                            dtsx::ace_thf_block_sample_stride(
                                                0U),
                                            dtsx::ace_thf_energy_bin_shift(
                                                spectral.short_transform),
                                            bus.temporal_hole_fill_norms,
                                            bus.temporal_hole_fill_active);
                                    }
                                    bus.spectral_coefficients.emplace_back(
                                        std::move(coefficients));
                                    bus.pcm.emplace_back(std::move(samples));
                                    last_internal_ace_buses_.push_back(std::move(bus));
                                }
                            } else {
                                ++internal_synthesis_failures_;
                            }
                        }
                    }
                    ++internal_spectral_payloads_;
                    if (!spectral_ok) {
                        ++internal_spectral_failures_;
                    }
                }
                if (!integer_pcm.empty()) {
                    // CA150 registers the integer decoder outputs regardless
                    // of whether the separate float diagnostic can synthesize
                    // the same stream. Retain its metadata when available.
                    auto bus = std::find_if(
                        last_internal_ace_buses_.begin(),
                        last_internal_ace_buses_.end(),
                        [key](const InternalAceBus& candidate) {
                            return candidate.stream_key == key;
                        });
                    if (bus == last_internal_ace_buses_.end()) {
                        InternalAceBus registered;
                        registered.stream_key = key;
                        registered.audio_chunk_index = chunk->index;
                        registered.object_audio = is_object_audio_chunk(chunk->index);
                        const auto [activity_mask, from_metadata] =
                            activity_mask_for_chunk(chunk->index);
                        registered.stream_set_id = ace_header.stream_sets[
                            payload.stream_set_index].id;
                        registered.stream_index = payload.stream_index;
                        registered.channel_ordinal = chunk_channel_ordinal;
                        registered.coding_mode = static_cast<std::uint32_t>(prefix.coding_mode);
                        registered.effective_channel_count = prefix.effective_channel_count;
                        registered.coded_channel_count = payload.channel_count;
                        registered.physical_mask = activity_mask;
                        registered.object_mask_from_metadata = from_metadata;
                        registered.payload_type = payload.type;
                        registered.bandwidth_mode = payload.bandwidth_mode;
                        registered.stereo = stereo;
                        registered.frame_index = internal_frame_index_;
                        registered.sample_rate = ace_header.sample_rate;
                        registered.frame_duration = ace_header.frame_duration;
                        registered.short_transform = prefix.short_transform;
                        registered.spectral_hole_fill = prefix.spectral_hole_fill;
                        registered.temporal_hole_fill = prefix.temporal_hole_fill;
                        registered.lts_enabled = prefix.lts_enabled;
                        registered.lts_lag = prefix.lts_lag;
                        registered.lts_filter_index = prefix.lts_filter_index;
                        registered.lts_filter_reused = prefix.lts_filter_reused;
                        (void)dtsx::ace_lts_filter_coefficients(prefix.lts_filter_index,
                            registered.lts_center_q31, registered.lts_adjacent_q31,
                            registered.lts_outer_q31);
                        registered.mdct_history_initialized = true;
                        registered.previous_mdct_transform_size = previous_mdct_transform_size;
                        registered.bit_allocation = prefix.allocation;
                        registered.routing_slots = ace_routing_slots(activity_mask,
                            payload.stream_index, stereo, payload.channel_count);
                        last_internal_ace_buses_.push_back(std::move(registered));
                        bus = std::prev(last_internal_ace_buses_.end());
                    }
                    bus->pcm_q31 = std::move(integer_pcm);
                }
                ace_stream_states_[key] = next;
                // StreamsetDecoder registers both outputs of a stereo
                // decoder even in Left/Right mode. The inactive channel
                // still carries MDCT/LTS/de-emphasis history into its slot.
                chunk_channel_ordinal += payload.channel_count;
                continue;
            }
            dtsx::AceLfeStreamData lfe;
            if (dtsx::parse_ace_lfe_stream(
                    frame.bytes.data() + chunk->offset + payload.offset,
                    payload.size,
                    payload.channel_count,
                    ace_header.frame_duration,
                    ace_header.stream_sets[payload.stream_set_index]
                        .predictive,
                    lfe) != dtsx::AceLfeParseResult::Complete) {
                throw InternalAceDecodeError(
                    "internal DTS-UHD ACE LFE stream is malformed");
            }
            const std::uint64_t key = ace_payload_state_key(
                chunk->index,
                ace_header.stream_sets[payload.stream_set_index].id,
                payload.stream_index,
                false);
            std::vector<std::vector<std::int32_t>> lfe_pcm;
            auto& lfe_state=ace_lfe_states_[key];
            // C52B6 -> CB020 passes config[3] by value on EVERY LFE payload;
            // synthetic noise does not continue a private inter-frame PRNG.
            lfe_state.random_state=band_dequant_seed;
            if (!dtsx::decode_ace_lfe_stream_pcm24(
                    lfe,
                    ace_header.frame_duration,
                    lfe_state,
                    lfe_pcm)) {
                throw InternalAceDecodeError(
                    "internal DTS-UHD ACE LFE synthesis failed");
            }
            const auto [activity_mask, from_metadata] =
                activity_mask_for_chunk(chunk->index);
            const auto channels = dtsx::ace_payload_physical_channels(
                activity_mask, payload.stream_index, payload.channel_count, true);
            if (channels.size() != lfe_pcm.size() || channels.size() > 2U) {
                throw std::runtime_error("internal ACE LFE group registration is unsupported");
            }
            InternalAceBus bus;
            // LFE and mono have independent decoder instances and occurrence
            // counters. Bit31 keeps their bus identity distinct within a chunk.
            bus.stream_key = key | (std::uint64_t{1} << 31U);
            bus.audio_chunk_index = chunk->index;
            bus.object_audio = is_object_audio_chunk(chunk->index);
            bus.object_mask_from_metadata = from_metadata;
            bus.stream_set_id = ace_header.stream_sets[payload.stream_set_index].id;
            bus.stream_index = payload.stream_index;
            bus.channel_ordinal = channels.front();
            bus.coded_channel_count = payload.channel_count;
            bus.effective_channel_count = payload.channel_count;
            bus.physical_mask = activity_mask;
            bus.payload_type = dtsx::AceStreamType::Lfe;
            bus.pcm_q31 = std::move(lfe_pcm);
            for (auto& plane : bus.pcm_q31)
                for (auto& sample : plane)
                    sample = static_cast<std::int32_t>(static_cast<std::int64_t>(sample) * 256);
            last_internal_ace_buses_.push_back(std::move(bus));
        }
        for (std::size_t index = first_bus; index < last_internal_ace_buses_.size(); ++index) {
            auto& bus = last_internal_ace_buses_[index];
            // ACEW registers input channels from MDE's activity mask before
            // APE chooses an output layout. NativeOutputRecord describes that
            // final layout and must not redefine encoded waveform geometry.
            bus.frame_index = frame_index;
            bus.sample_rate = ace_header.sample_rate;
            bus.frame_duration = ace_header.frame_duration;
            bus.routing_slots = ace_routing_slots(
                bus.physical_mask, bus.stream_index, bus.stereo,
                bus.coded_channel_count,
                bus.payload_type == dtsx::AceStreamType::Lfe);
        }
        }
        return main_ace_header;
    }

    void release() noexcept {
#ifdef _WIN32
        if (decoder_ != nullptr && destroy_ != nullptr) {
            destroy_(decoder_);
            decoder_ = nullptr;
        }
        if (module_ != nullptr) {
            FreeLibrary(module_);
            module_ = nullptr;
        }
#else
        decoder_ = nullptr;
#endif
    }

    // Output clock survives ACE error recovery; predictor/renderer reset does not erase it.
    std::uint32_t own_output_sample_rate_ = 0U;
    std::uint32_t own_output_sample_count_ = 0U;
#ifdef _WIN32
    HMODULE module_ = nullptr;
    NativeGetSize get_size_ = nullptr;
    NativeCreate create_ = nullptr;
    NativeDecode decode_ = nullptr;
    NativeSetParameter set_parameter_ = nullptr;
    NativeDestroy destroy_ = nullptr;
#endif
    int last_native_result_ = 0;
    std::vector<std::uint8_t> memory_;
    void* decoder_ = nullptr;
    bool prefer_internal_pcm_ = false;
    dtsx::UhdFrameParserState uhd_state_;
    std::unordered_map<std::uint32_t, dtsx::AceFrameParserState>
        ace_frame_states_;
    std::unordered_map<std::uint64_t, dtsx::AceStreamPrefixState>
        ace_stream_states_;
    std::unordered_map<std::uint64_t, dtsx::AceMdctHistoryBank>
        ace_mdct_histories_;
    std::unordered_map<std::uint64_t,dtsx::AceIntegerPcmHistory> ace_integer_pcm_histories_;
    std::uint64_t internal_integer_synthesis_frames_=0;
    std::unordered_map<std::uint64_t, dtsx::AceLtsHistory>
        ace_lts_histories_;
    std::unordered_map<std::uint64_t, float> ace_deemphasis_states_;
    std::unordered_map<std::uint64_t, bool> ace_deemphasis_delayed_;
    struct P2AlignmentSample {
        std::int64_t pcm = 0;
        double waveform = 0.0;
    };
    std::array<dtsx::io::P2PcmAlignment<P2AlignmentSample>, 32U> p2_pcm_alignment_{};
    std::array<dtsx::io::P2PcmLimiter, 32U> p2_pcm_limiters_{};
    dtsx::io::P2LinkedPcmLimiter p2_linked_pcm_limiter_;
    dtsx::io::P2LndProcessor p2_lnd_;
    bool p2_lnd_initialized_ = false;
    bool p2_lnd_continuity_safe_ = true;
    bool last_lnd_metadata_available_ = false;
    dtsx::io::P2PlayerRecovery p2_player_recovery_;
    bool p2_renderer_recovery_frame_ = false;
    bool p2_renderer_format_changed_ = false;
    std::array<std::uint32_t,4> p2_render_input_geometry_{};
    std::vector<std::vector<std::int32_t>> last_ape_pcm24_;
    std::unique_ptr<dtsx::io::P2UpmixPlayer> p2_upmix_player_;
    dtsx::io::P2ApeLayoutState p2_ape_layout_state_;
    int last_internal_render_result_ = 0;
    std::int32_t p2_upmix_correction_ = 0;
    std::optional<dtsx::P2ChannelObjectMetadata> last_full_mix_object_;
    std::optional<dtsx::P2WaveformInput<const std::int32_t>> last_bound_waveform_input_;
    std::uint32_t last_main_waveform_id_ = 0;
    bool last_uhd_sync_frame_ = false;
    std::uint64_t internal_renderer_recoveries_ = 0U;
    std::uint64_t internal_renderer_geometry_mismatches_ = 0U;
    std::uint32_t configured_output_physical_mask_ = 0U;
    dtsx::UhdFrameHeader::StaticLndMetadata last_lnd_metadata_;
    std::uint32_t p2_alignment_sample_rate_ = 0U;
    std::uint32_t p2_alignment_mask_ = 0U;
    std::vector<std::vector<std::int64_t>> last_aligned_internal_pcm_;
    std::unordered_map<std::uint32_t, AceChunkGeometry>
        ace_chunk_geometries_;
    std::unordered_map<std::uint64_t, dtsx::AceLfeDecoderState>
        ace_lfe_states_;
    std::unordered_map<std::uint64_t, dtsx::AceTemporalHoleFillHistory>
        ace_thf_stream_histories_;
    std::unordered_map<std::uint64_t, std::uint32_t> ace_streamset_prng_;
    std::uint64_t internal_spectral_payloads_ = 0U;
    std::uint64_t internal_spectral_failures_ = 0U;
    std::uint64_t internal_parse_failures_ = 0U;
    std::string internal_last_failure_;
    std::uint64_t internal_bus_frames_ = 0U;
    std::uint64_t internal_frame_index_ = 0U;
    std::uint64_t internal_synthesis_frames_ = 0U;
    std::uint64_t internal_synthesis_failures_ = 0U;
    std::uint64_t internal_short_transform_frames_ = 0U;
    std::uint64_t internal_routed_buses_ = 0U;
    std::uint64_t internal_lfe_checked_ = 0U;
    std::int32_t internal_lfe_max_difference_ = 0;
    std::uint64_t internal_lfe_mismatches_ = 0U;
    std::uint64_t internal_pcm_selected_ = 0U;
    std::uint64_t internal_pcm_gate_rejections_ = 0U;
    bool internal_pcm_frame_exact_ = false;
    bool internal_object_audio_present_ = false;
    std::uint64_t internal_temporal_hole_fill_frames_ = 0U;
    std::uint64_t internal_long_transform_rejections_ = 0U;
    std::uint64_t internal_pcm_compared_samples_ = 0U;
    std::uint64_t internal_pcm_mismatch_samples_ = 0U;
    std::uint64_t internal_pcm_audible_samples_ = 0U;
    std::uint64_t internal_pcm_audible_mismatches_ = 0U;
    double internal_pcm_cross_ = 0.0;
    double internal_pcm_self_ = 0.0;
    std::int64_t internal_pcm_max_abs_error_ = 0;
    std::vector<InternalAceBus> last_internal_ace_buses_;
    std::set<std::uint32_t> metadata_object_ids_;
    std::vector<dtsx::UhdFrameHeader::MetadataObjectAssociation>
        metadata_object_associations_;
    std::vector<std::uint32_t> unresolved_object_audio_chunk_indices_;
    std::vector<std::uint32_t> active_object_audio_chunk_indices_;
    bool has_3d_object_metadata_ = false;
    std::vector<dtsx::UhdFrameHeader::ThreeDObjectMetadata>
        three_d_object_metadata_;
};

} // namespace

bool input_is_dts_uhd(const Options& options) {
    Options probe_options = options;
    probe_options.probe = true;
    DtsFrameReader reader(probe_options);
    dtsx::ElementaryFrame frame;
    if (!reader.read(frame)) {
        return false;
    }
    const bool dts_uhd =
        frame.packing == dtsx::StreamPacking::DtsUhd;
    if (!is_elementary_dts(options.input)) {
        while (reader.read(frame)) {
        }
    }
    return dts_uhd;
}

namespace {

std::uint32_t p2_damf_activity(const dtsx::ElementaryFrame& frame,
                              dtsx::UhdFrameParserState& state) {
    dtsx::UhdFrameHeader header;
    if (frame.packing != dtsx::StreamPacking::DtsUhd
        || dtsx::parse_uhd_frame_header(frame.bytes, state, header)
            != dtsx::UhdHeaderParseResult::Complete
        || header.full_mix_object_metadata_parse_failed) {
        throw std::runtime_error("cannot read DTS-UHD/P2 scene metadata for DAMF");
    }
    if (!header.full_channel_based_mix || !header.has_full_mix_object_metadata
        || header.has_3d_object_metadata || !header.metadata_object_associations.empty()
        || !header.unresolved_object_audio_chunk_indices.empty()) {
        throw std::runtime_error("DAMF requires a P2 channel-based full mix; separate P2 object scenes are unsupported");
    }
    return header.speaker_activity_mask;
}

ChannelLayout p2_damf_layout(std::uint32_t activity) {
    ChannelLayout layout;
    layout.native_speakers = dtsx::expand_speaker_activity_mask(activity);
    for (const auto speaker : layout.native_speakers) {
        std::string_view name;
        if (speaker == dtsx::kPhysicalLfeSpeakerMask) {
            name = "LFE";
        } else if (speaker == (1U << 20)) {
            name = "Lts";
        } else if (speaker == (1U << 21)) {
            name = "Rts";
        } else if (!dtsx::standard_speaker_name(speaker, name)) {
            throw std::runtime_error("P2 speaker has no supported DAMF position");
        }
        layout.channels.emplace_back(name);
    }
    if (layout.channels.empty() || requested_activity_mask(layout) != activity) {
        throw std::runtime_error("P2 has no usable native speaker layout for DAMF");
    }
    return layout;
}

} // namespace

void decode_p2_stream(
    const Options& options,
    const std::filesystem::path& output,
    bool write_main_output) {
    const bool damf_output = options.output_format == OutputFormat::Damf;
    if (!damf_output && options.layout.empty()) {
        throw std::runtime_error("--layout is required for P2 decode");
    }
    DtsFrameReader reader(options);
    dtsx::ElementaryFrame frame;
    dtsx::UhdFrameParserState damf_state;
    std::uint32_t damf_activity = 0;
    if (damf_output) {
        if (!reader.read(frame)) {
            throw std::runtime_error("P2 decoder produced no PCM frames");
        }
        damf_activity = p2_damf_activity(frame, damf_state);
    }
    auto layout = damf_output
        ? std::optional<ChannelLayout>(p2_damf_layout(damf_activity))
        : find_layout(options.layout);
    if (!layout) {
        throw std::runtime_error(
            "unsupported --layout; supported: "
            + supported_layouts_text());
    }
    if (options.dolby_output && !damf_output) {
        layout = dolby_ordered_layout(*layout);
    }
    NativeP2Decoder decoder(
        requested_activity_mask(*layout), options.p2_internal,
        !options.p2_without_oracle, options.p2_oracle_dll);
    if (options.p2_without_oracle) {
        std::cerr << "P2 backend: internal ACE (no DLL)\n";
    } else if (options.p2_internal) {
        std::cerr << "P2 backend: internal ACE (DLL fallback enabled)\n";
    } else {
        std::cerr << "P2 backend: external DTSXDecoder.dll (oracle)\n";
    }
    ProgressReporter progress;
    std::error_code size_error;
    const std::uint64_t elementary_size =
        std::filesystem::file_size(options.input, size_error);
    progress.update("decode P2", size_error ? -1 : 0);
    std::unique_ptr<WavWriter> writer;
    std::unique_ptr<DamfWriter> damf;
    if (damf_output) {
        damf = std::make_unique<DamfWriter>(output, options.overwrite);
    }
    std::unique_ptr<MonoTrackWriter> mono_writer;
    std::vector<std::vector<std::int32_t>> planar;
    std::uint32_t sample_rate = 0U;
    std::uint64_t access_unit_count = 0U;
    std::uint64_t codec_error_count = 0U;
    std::uint64_t muted_unit_count = 0U;
    std::uint64_t encoded_byte_count = 0U;
    std::uint64_t decoded_frame_count = 0U;
    std::unordered_map<std::uint64_t, std::unique_ptr<WavWriter>> bus_writers;
    std::unordered_map<std::uint64_t, std::array<std::uint32_t, 10U>> bus_info;
    std::unordered_map<std::uint64_t, bool> bus_temporal_hole_fill;
    std::unordered_map<std::uint64_t, bool> bus_spectral_hole_fill;
    std::ofstream streamset_oracle;
    std::unique_ptr<ObjectStemWriter> object_stem_writer;
    std::uint64_t object_sample_position = 0U;
    const bool export_buses = options.objects_output_directory_explicit;
    if (export_buses) {
        std::error_code directory_error;
        std::filesystem::create_directories(
            options.objects_output_directory, directory_error);
        if (directory_error) {
            throw std::runtime_error(
                "cannot create P2 object output directory: "
                + directory_error.message());
        }
        streamset_oracle.open(
            options.objects_output_directory / L"streamset_pcm.jsonl",
            std::ios::binary | std::ios::trunc);
        if (!streamset_oracle) {
            throw std::runtime_error(
                "cannot write P2 stream-set oracle JSONL");
        }
    }
    for (bool prefetched = damf_output; prefetched || reader.read(frame); prefetched = false) {
        if (damf && !prefetched && p2_damf_activity(frame, damf_state) != damf_activity) {
            throw std::runtime_error("P2 native speaker layout changed during DAMF export");
        }
        if (frame.packing != dtsx::StreamPacking::DtsUhd) {
            throw std::runtime_error(
                "P2 decoder received a non-DTS-UHD frame");
        }
        bool codec_error = false;
        bool muted_unit = false;
        if (options.p2_without_oracle) {
            const auto result = decoder.decode_without_oracle(
                frame, *layout, planar, sample_rate);
            if (result == NativeP2Decoder::InternalDecodeResult::Unsupported) {
                throw std::runtime_error(
                    "internal-only P2: unsupported frame or output layout at access unit "
                    + std::to_string(access_unit_count)
                    + "; general layout engine, object mixing and sample-rate conversion are not implemented"
                    + (decoder.internal_last_failure().empty()
                        ? std::string{} : "; " + decoder.internal_last_failure()));
            }
            codec_error = result == NativeP2Decoder::InternalDecodeResult::MalformedAce
                || result == NativeP2Decoder::InternalDecodeResult::RendererError;
            muted_unit =
                result == NativeP2Decoder::InternalDecodeResult::Recovering;
            if (options.sample_rate != 0U && options.sample_rate != sample_rate
                && !codec_error) {
                throw std::runtime_error(
                    "internal-only P2: sample-rate conversion is not implemented (decoded "
                    + std::to_string(sample_rate) + " Hz, requested "
                    + std::to_string(options.sample_rate) + " Hz)");
            }
        } else {
            codec_error =
                decoder.decode(
                    frame, *layout, options.sample_rate, planar, sample_rate,
                    true)
                == NativeP2Decoder::InternalDecodeResult::MalformedAce;
        }
        if (muted_unit) { ++muted_unit_count; }
        if (codec_error) {
            // Native publishes no PCM for a failed access unit and resumes at
            // the next sync frame; the stream is not terminated.
            planar.clear();
            sample_rate = 0U;
            ++codec_error_count;
            encoded_byte_count += frame.bytes.size();
            ++access_unit_count;
            continue;
        }
        if (!planar.empty()) {
            decoded_frame_count += planar.front().size();
        }
        std::unordered_map<std::uint64_t, bool> active_buses;
        if (export_buses && !decoder.last_internal_ace_buses().empty()) {
            const std::optional<ChannelLayout> mono_layout =
                find_layout("mono");
            if (!mono_layout) {
                throw std::runtime_error(
                    "internal error: mono layout is unavailable");
            }
            for (const NativeP2Decoder::InternalAceBus& bus :
                 decoder.last_internal_ace_buses()) {
                for (std::size_t channel = 0U;
                     channel < bus.pcm_channel_count(); ++channel) {
                    const bool lfe_bus = bus.payload_type == dtsx::AceStreamType::Lfe;
                    const std::uint64_t key =
                        (static_cast<std::uint64_t>(lfe_bus) << 63U)
                        | (static_cast<std::uint64_t>(bus.audio_chunk_index)
                         << 48U)
                        | (static_cast<std::uint64_t>(bus.stream_set_id) << 32U)
                        ^ (static_cast<std::uint64_t>(bus.stream_index) << 2U)
                        ^ (static_cast<std::uint64_t>(bus.stereo) << 1U)
                        ^ static_cast<std::uint64_t>(channel);
                    active_buses[key] = true;
                    const dtsx::AceWaveformRegistration registration =
                        dtsx::ace_make_waveform_registration(
                            bus.stream_set_id,
                            bus.stream_index,
                            bus.physical_mask,
                            bus.stereo, lfe_bus);
                    std::uint32_t object_id = 0xFFFFFFFFU;
                    for (const auto& association :
                         decoder.metadata_object_associations()) {
                        if (association.audio_chunk_index
                                == bus.audio_chunk_index
                            && (bus.physical_mask == 0U
                                || association.channel_activity_mask == 0U
                                || (association.channel_activity_mask
                                    & bus.physical_mask) != 0U)) {
                            object_id = association.object_id;
                            break;
                        }
                    }
                    bus_info[key] = {
                        bus.audio_chunk_index,
                        registration.stream_set_id,
                        registration.stream_index,
                        static_cast<std::uint32_t>(channel),
                        bus.routing_slots[channel],
                        registration.first_channel,
                        registration.channel_count,
                        channel < registration.relabel_flags.size()
                            ? registration.relabel_flags[channel]
                            : ((registration.left_relabel ? 1U : 0U)
                               | (registration.right_relabel ? 2U : 0U)),
                        bus.object_audio ? 1U : 0U,
                        object_id,
                    };
                    bus_temporal_hole_fill[key] = bus.temporal_hole_fill;
                    bus_spectral_hole_fill[key] = bus.spectral_hole_fill;
                    auto found = bus_writers.find(key);
                    if (found == bus_writers.end()) {
                        std::wstring suffix =
                            lfe_bus ? L"_lfe" : bus.stereo ? L"_stereo" : L"_mono";
                        suffix += channel == 0U ? L"_L" : L"_R";
                        const auto path = options.objects_output_directory
                            / (L"p2_chunk_"
                               + std::to_wstring(bus.audio_chunk_index)
                               + L"_streamset_"
                               + std::to_wstring(bus.stream_set_id)
                               + L"_stream_"
                               + std::to_wstring(bus.stream_index)
                               + suffix + L".wav");
                        auto writer_ptr = std::make_unique<WavWriter>(
                            path, *mono_layout, sample_rate,
                            options.overwrite, OutputFormat::Wav, false);
                        found = bus_writers.emplace(
                            key, std::move(writer_ptr)).first;
                    }
                    std::vector<std::int32_t> pcm;
                    if (channel < bus.pcm_q31.size()) {
                        pcm.reserve(bus.pcm_q31[channel].size());
                        for (const std::int32_t value : bus.pcm_q31[channel]) {
                            pcm.push_back(dtsx::ace_pcm24_from_q31(value));
                        }
                    } else {
                        pcm.reserve(bus.pcm[channel].size());
                        for (const float value : bus.pcm[channel]) {
                            pcm.push_back(ace_float_to_pcm24(value));
                        }
                    }
                    found->second->write_mono_24(pcm, pcm.size());
                }
            }
        }
        if (export_buses && !bus_writers.empty() && !planar.empty()) {
            const std::vector<std::int32_t> silence(planar.front().size(), 0);
            for (auto& entry : bus_writers) {
                if (active_buses.find(entry.first) == active_buses.end()) {
                    entry.second->write_mono_24(silence, silence.size());
                }
            }
        }
        if (export_buses && streamset_oracle) {
            for (const auto& entry : active_buses) {
                const auto info = bus_info.find(entry.first);
                if (info == bus_info.end()) {
                    continue;
                }
                const auto& value = info->second;
                const bool stereo = (entry.first & 2U) != 0U;
                const bool lfe_bus = (entry.first >> 63U) != 0U;
                streamset_oracle
                    << "{\"accessUnit\":" << access_unit_count
                    << ",\"audioChunkIndex\":" << value[0]
                    << ",\"streamSetId\":" << value[1]
                    << ",\"streamIndex\":" << value[2]
                    << ",\"channel\":" << value[3]
                    << ",\"routingSlot\":" << value[4]
                    << ",\"stereo\":" << (stereo ? "true" : "false")
                    << ",\"lfe\":" << (lfe_bus ? "true" : "false")
                    << ",\"objectAudio\":"
                    << (value[8] != 0U ? "true" : "false")
                    << ",\"objectId\":";
                if (value[9] == 0xFFFFFFFFU) {
                    streamset_oracle << "null";
                } else {
                    streamset_oracle << value[9];
                }
                streamset_oracle
                    << ",\"sampleRate\":" << sample_rate
                    << ",\"sampleCount\":"
                    << (planar.empty() ? 0U : planar.front().size())
                    << ",\"pcmFile\":\"p2_chunk_"
                    << value[0] << "_streamset_" << value[1]
                    << "_stream_" << value[2]
                    << (lfe_bus ? "_lfe" : stereo ? "_stereo" : "_mono")
                    << (value[3] == 0U ? "_L.wav" : "_R.wav")
                    << "\"}\n";
            }
            streamset_oracle.flush();
        }
        if (export_buses && sample_rate != 0U) {
            DecodedObjectAudioFrame object_frame =
                decoder.last_object_audio_frame(sample_rate);
            const std::uint32_t object_duration =
                object_frame.samples_per_channel;
            if (object_duration != 0U && !object_frame.objects.empty()) {
                if (object_stem_writer == nullptr) {
                    object_stem_writer = std::make_unique<ObjectStemWriter>(
                        options.objects_output_directory,
                        sample_rate,
                        options.overwrite);
                }
                if (!object_stem_writer->write(
                        object_frame,
                        object_sample_position,
                        object_duration)) {
                    throw std::runtime_error(
                        "cannot write P2 object ACE stems");
                }
                object_sample_position += object_duration;
                // Existing renderer API only; result is not mixed into the
                // DLL-authoritative bed for this access unit.
                ObjectAudioRenderer object_renderer(*layout);
                std::vector<std::vector<std::int32_t>> unused_object_mix;
                (void)object_renderer.render(
                    object_frame, unused_object_mix);
            }
        }
        if (writer == nullptr && write_main_output && !damf) {
            writer = std::make_unique<WavWriter>(
                output,
                *layout,
                sample_rate,
                options.overwrite,
                options.output_format,
                options.dolby_output);
            if (options.mono_tracks) {
                mono_writer = std::make_unique<MonoTrackWriter>(
                    options.mono_tracks_directory,
                    *layout,
                    sample_rate,
                    options.overwrite);
            }
        }
        const std::uint64_t frame_limit =
            duration_frame_limit(options, sample_rate);
        std::size_t frames_to_write = 0U;
        if (damf && !planar.empty() && !planar.front().empty()) {
            DecodedObjectAudioFrame scene;
            scene.sample_rate = sample_rate;
            scene.samples_per_channel = static_cast<std::uint32_t>(planar.front().size());
            scene.bed_speaker_activity_mask = damf_activity;
            scene.bed_channels.swap(planar);
            const auto samples = static_cast<std::uint32_t>((std::min<std::uint64_t>)(
                scene.samples_per_channel, frame_limit - damf->frames_written()));
            damf->write(scene, samples);
            scene.bed_channels.swap(planar);
        }
        if (write_main_output && writer != nullptr) {
            const std::uint64_t remaining =
                frame_limit - std::min(
                    frame_limit, writer->frames_written());
            frames_to_write = static_cast<std::size_t>(
                std::min<std::uint64_t>(
                    remaining,
                    planar.empty() ? 0U : planar.front().size()));
            writer->write_planar_24(planar, frames_to_write);
        }
        if (mono_writer != nullptr && frames_to_write != 0U) {
            mono_writer->write_planar_24(planar, frames_to_write);
        }
        encoded_byte_count += frame.bytes.size();
        if (options.duration_seconds != 0U) {
            progress.update(
                "decode P2",
                static_cast<int>(
                    std::min<std::uint64_t>(
                        99U,
                    (writer != nullptr ? writer->frames_written()
                                       : decoded_frame_count) * 100U
                            / frame_limit)));
        } else if (!size_error && elementary_size != 0U) {
            progress.update(
                "decode P2",
                static_cast<int>(
                    std::min<std::uint64_t>(
                        99U,
                        encoded_byte_count * 100U
                            / elementary_size)));
        }
        ++access_unit_count;
        if ((writer && writer->frames_written() >= frame_limit)
            || (damf && damf->frames_written() >= frame_limit)) {
            break;
        }
    }
    if (write_main_output && !damf && writer == nullptr) {
        throw std::runtime_error(
            "P2 decoder produced no PCM frames");
    }
    if (writer != nullptr) {
        writer->close();
    }
    if (damf) {
        damf->close();
    }
    if (mono_writer != nullptr) {
        mono_writer->close();
    }
    for (auto& entry : bus_writers) {
        entry.second->close();
    }
    if (object_stem_writer != nullptr) {
        object_stem_writer->close();
    }
    if (streamset_oracle) {
        streamset_oracle.close();
    }
    if (export_buses && !bus_info.empty()) {
        const auto sidecar = options.objects_output_directory / L"p2-buses.json";
        std::ofstream metadata(sidecar, std::ios::binary | std::ios::trunc);
        if (!metadata) {
            throw std::runtime_error("cannot create P2 bus metadata");
        }
        metadata << "{\"pcmSource\":\"internal-ace-diagnostic\","
                    "\"associationStatus\":\"mde-chunk-object-stems\","
                    "\"has3DObjectMetadata\":"
                 << (decoder.has_3d_object_metadata() ? "true" : "false")
                 << ","
                    "\"sampleRate\":" << sample_rate
                 << ",\"metadataObjectIds\":[";
        bool first_object_id = true;
        for (const std::uint32_t object_id : decoder.metadata_object_ids()) {
            if (!first_object_id) {
                metadata << ',';
            }
            first_object_id = false;
            metadata << object_id;
        }
        metadata << "],\"metadataObjectAssociations\":[";
        bool first_association = true;
        for (const auto& association : decoder.metadata_object_associations()) {
            if (!first_association) {
                metadata << ',';
            }
            first_association = false;
            metadata << "{\"objectId\":" << association.object_id
                     << ",\"representationType\":"
                     << association.representation_type
                     << ",\"audioChunkIndex\":"
                     << association.audio_chunk_index
                     << ",\"navigationIndex\":"
                     << association.navigation_index
                     << ",\"channelLayoutIndex\":"
                     << association.channel_layout_index
                     << ",\"channelActivityMask\":"
                     << association.channel_activity_mask
                     << ",\"registrationChannelCount\":"
                     << association.registration_channel_count
                     << ",\"registrationLayoutMask\":"
                     << association.registration_layout_mask
                     << ",\"registrationDescriptor\":["
                     << association.registration_descriptor[0] << ','
                     << association.registration_descriptor[1] << ','
                     << association.registration_descriptor[2] << "]}";
        }
        metadata << "],\"unresolvedObjectAudioChunkIndices\":[";
        for (std::size_t index = 0U;
             index < decoder.unresolved_object_audio_chunk_indices().size();
             ++index) {
            if (index != 0U) {
                metadata << ',';
            }
            metadata << decoder.unresolved_object_audio_chunk_indices()[index];
        }
        metadata << "],\"threeDObjectMetadata\":[";
        bool first_3d = true;
        for (const auto& object : decoder.three_d_object_metadata()) {
            if (!first_3d) {
                metadata << ',';
            }
            first_3d = false;
            metadata << "{\"objectId\":" << object.object_id
                     << ",\"layoutMask\":" << object.layout_mask
                     << ",\"speakerIndices\":[";
            for (std::size_t index = 0U;
                 index < object.speaker_indices.size(); ++index) {
                if (index != 0U) {
                    metadata << ',';
                }
                metadata << object.speaker_indices[index];
            }
            metadata << "]}";
        }
        metadata << "],\"buses\":[";
        bool first_bus = true;
        for (const auto& entry : bus_info) {
            if (!first_bus) {
                metadata << ',';
            }
            first_bus = false;
            const auto& info = entry.second;
            const std::uint32_t physical_mask = info[4] < 32U
                ? (1U << info[4]) : 0U;
            const bool stereo = (entry.first & 2U) != 0U;
            const bool lfe_bus = (entry.first >> 63U) != 0U;
            metadata << "{\"audioChunkIndex\":" << info[0]
                     << ",\"streamSetId\":" << info[1]
                     << ",\"streamIndex\":" << info[2]
                     << ",\"objectAudio\":"
                     << (info[8] != 0U ? "true" : "false")
                     << ",\"objectId\":";
            if (info[9] == 0xFFFFFFFFU) {
                metadata << "null";
            } else {
                metadata << info[9];
            }
            metadata << ",\"objectIds\":[";
            bool first_bus_object_id = true;
            for (const auto& association :
                 decoder.metadata_object_associations()) {
                if (association.audio_chunk_index != info[0]
                    || std::find(
                           decoder.metadata_object_ids().begin(),
                           decoder.metadata_object_ids().end(),
                           association.object_id)
                        == decoder.metadata_object_ids().end()
                    || (info[4] < 32U
                        && association.channel_activity_mask != 0U
                        && (association.channel_activity_mask
                            & (1U << info[4])) == 0U)) {
                    continue;
                }
                if (!first_bus_object_id) {
                    metadata << ',';
                }
                first_bus_object_id = false;
                metadata << association.object_id;
            }
            metadata << ']'
                     << ",\"stereo\":" << (stereo ? "true" : "false")
                     << ",\"lfe\":" << (lfe_bus ? "true" : "false")
                     << ",\"channel\":" << info[3]
                     << ",\"physicalSpeakerMask\":" << physical_mask
                     << ",\"registrationFirstChannel\":" << info[5]
                     << ",\"registrationChannelCount\":" << info[6]
                     << ",\"leftRelabel\":"
                     << ((info[7] & 1U) != 0U ? "true" : "false")
                     << ",\"rightRelabel\":"
                     << ((info[7] & 2U) != 0U ? "true" : "false")
                     << ",\"temporalHoleFill\":"
                     << (bus_temporal_hole_fill.find(entry.first)
                                 != bus_temporal_hole_fill.end()
                             && bus_temporal_hole_fill.at(entry.first)
                         ? "true" : "false")
                     << ",\"spectralHoleFill\":"
                     << (bus_spectral_hole_fill.find(entry.first)
                                 != bus_spectral_hole_fill.end()
                             && bus_spectral_hole_fill.at(entry.first)
                         ? "true" : "false")
                     << ",\"file\":\"p2_chunk_"
                     << info[0] << "_streamset_" << info[1]
                     << "_stream_" << info[2]
                     << (lfe_bus ? "_lfe" : stereo ? "_stereo" : "_mono")
                     << (info[3] == 0U ? "_L.wav\"}" : "_R.wav\"}");
        }
        metadata << "]}\n";
    } else if (export_buses) {
        std::cerr << "warning: no internal ACE waveform buses observed\n";
    }
    progress.done("decode P2");
    std::cerr << "Frames: " << (damf ? damf->frames_written()
        : writer ? writer->frames_written() : 0U) << '\n';
    std::cerr << "P2 access units: " << access_unit_count << '\n';
    if (codec_error_count != 0U) {
        std::cerr << "P2 codec errors recovered: " << codec_error_count
                  << " access units (native publishes no PCM and resumes at the "
                     "next sync frame)\n";
    }
    if (muted_unit_count != 0U) {
        std::cerr << "P2 muted access units: " << muted_unit_count
                  << " (silence while the stream resynchronizes)\n";
    }
    if (decoder.internal_parse_failures() != 0U) {
        std::cerr << "Internal ACE parse fallback: "
                  << decoder.internal_parse_failures()
                  << " access units delegated to DLL\n";
        if (!decoder.internal_last_failure().empty()) {
            std::cerr << "Internal ACE first failure: "
                      << decoder.internal_last_failure() << '\n';
        }
    }
    if (decoder.internal_bus_frames() != 0U) {
        std::cerr << "Internal ACE PCM buses: "
                  << decoder.internal_bus_frames()
                  << " access units\n";
    }
    if (decoder.internal_spectral_payloads() != 0U) {
        const std::uint64_t spectral_failures =
            decoder.internal_spectral_failures();
        const std::uint64_t spectral_passed =
            decoder.internal_spectral_payloads() > spectral_failures
            ? decoder.internal_spectral_payloads() - spectral_failures : 0U;
        std::cerr << "Internal ACE spectral gate: "
                  << spectral_passed
                  << '/' << decoder.internal_spectral_payloads()
                  << " payloads passed";
        if (spectral_failures != 0U) {
            std::cerr << " (" << spectral_failures
                      << " pending synthesis/parsing)";
        }
        std::cerr << '\n';
    }
    if (decoder.internal_integer_synthesis_frames() != 0U) {
        std::cerr << "Internal ACE integer synthesis: "
                  << decoder.internal_integer_synthesis_frames() << " frames\n";
    }
    if (decoder.internal_synthesis_frames() != 0U) {
        const std::uint64_t synthesis_failures =
            decoder.internal_synthesis_failures();
        const std::uint64_t synthesis_passed =
            decoder.internal_synthesis_frames() > synthesis_failures
            ? decoder.internal_synthesis_frames() - synthesis_failures : 0U;
        std::cerr << "Internal ACE synthesis packing: "
                  << synthesis_passed
                  << '/' << decoder.internal_synthesis_frames();
        if (synthesis_failures != 0U) {
            std::cerr << " (" << synthesis_failures
                      << " failed)";
        }
        std::cerr << '\n';
    }
    if (decoder.internal_short_transform_frames() != 0U) {
        std::cerr << "Internal ACE short-transform frames: "
                  << decoder.internal_short_transform_frames() << '\n';
    }
    if (decoder.internal_routed_buses() != 0U) {
        std::cerr << "Internal ACE routed buses: "
                  << decoder.internal_routed_buses() << '\n';
    }
    if (decoder.internal_history_banks() != 0U) {
        std::cerr << "Internal ACE MDCT history banks: "
                  << decoder.internal_history_banks() << '\n';
    }
    if (decoder.internal_lfe_checked() != 0U) {
        const std::uint64_t lfe_mismatches = decoder.internal_lfe_mismatches();
        const std::uint64_t lfe_exact = decoder.internal_lfe_checked()
            > lfe_mismatches ? decoder.internal_lfe_checked() - lfe_mismatches
                             : 0U;
        std::cerr << "Internal ACE raw LFE band vs native LFE channel: "
                  << lfe_exact
                  << '/' << decoder.internal_lfe_checked()
                  << " frames identical, max abs difference "
                  << decoder.internal_lfe_max_difference()
                  << " LSB (raw band vs final channel, no fixed lag matches; "
                     "informational only - the PCM differential below is the "
                     "gate)";
        if (lfe_mismatches != 0U) {
            std::cerr << " [" << lfe_mismatches << ']';
        }
        std::cerr << '\n';
    }
    if (decoder.internal_pcm_selected() != 0U) {
        std::cerr << "Internal ACE PCM selected: "
                  << decoder.internal_pcm_selected() << " frames\n";
    }
    if (decoder.internal_pcm_gate_rejections() != 0U) {
        std::cerr << "Internal ACE PCM gate rejections: "
                  << decoder.internal_pcm_gate_rejections() << " frames\n";
    }
    if (decoder.internal_pcm_compared_samples() != 0U) {
        std::cerr << "Internal ACE PCM differential: "
                  << (decoder.internal_pcm_compared_samples()
                      - decoder.internal_pcm_mismatch_samples())
                  << '/' << decoder.internal_pcm_compared_samples()
                  << " samples exact, max abs error "
                  << decoder.internal_pcm_max_abs_error() << " LSB\n";
        std::cerr << "Internal ACE PCM audible differential: "
                  << (decoder.internal_pcm_audible_samples()
                      - decoder.internal_pcm_audible_mismatches())
                  << '/' << decoder.internal_pcm_audible_samples()
                  << " non-silent samples exact\n";
        std::cerr << "Internal ACE PCM mean waveform correlation: "
                  << decoder.internal_pcm_correlation() << '\n';
    }
    if (decoder.internal_temporal_hole_fill_frames() != 0U) {
        std::cerr << "Internal ACE temporal-hole-fill frames: "
                  << decoder.internal_temporal_hole_fill_frames()
                  << "\n";
    }
    if (decoder.internal_long_transform_rejections() != 0U) {
        std::cerr << "Internal ACE long-transform overlap rejected: "
                  << decoder.internal_long_transform_rejections()
                  << " frames\n";
    }
    if (options.verbose) {
        std::cerr << "P2 elementary bytes: "
                  << encoded_byte_count << '\n';
    }
}

} // namespace dtsx_decode

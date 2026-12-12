#include "io/damf_writer.hpp"

#include "app/object_frame_decoder.hpp"
#include "dtsx/object_waveform_map.hpp"
#include "dtsx/speaker_mask.hpp"
#include "render/object_audio_renderer.hpp"
#include "render/object_gain.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <locale>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>

namespace dtsx_decode {
namespace {

namespace fs = std::filesystem;
constexpr std::size_t kBlockFrames = 4096;
constexpr std::array<const char*, 10> kBedRoles{
    "L", "R", "C", "LFE", "Lss", "Rss", "Lrs", "Rrs", "Lts", "Rts"};

std::size_t height_object_index(std::uint32_t speaker) {
    const auto& masks = dtsx::kStandardHeightSpeakerMasks;
    return static_cast<std::size_t>(std::find(masks.begin(), masks.end(), speaker) - masks.begin());
}

std::array<double, 3> room_position(const dtsx::PointSourceMetadata& point) {
    constexpr double radians_per_code = 3.14159265358979323846 / 360.0;
    const double az = point.azimuth_code * radians_per_code;
    const double el = point.elevation_code * radians_per_code;
    const auto radius = point.coordinates.distance;
    return {radius * std::sin(az) * std::cos(el),
        radius * std::cos(az) * std::cos(el), radius * std::sin(el)};
}

unsigned bed_id(std::uint32_t speaker) {
    // Both DTS side pairs have the same DAMF role, depending on the source bed.
    switch (speaker) {
    case 1U << 1: return 0;
    case 1U << 2: return 1;
    case 1U << 0: return 2;
    case 1U << 5: return 3;
    case 1U << 3:
    case 1U << 9: return 4;
    case 1U << 4:
    case 1U << 10: return 5;
    case 1U << 7: return 6;
    case 1U << 8: return 7;
    case 1U << 20: return 8;
    case 1U << 21: return 9;
    default:
        throw std::runtime_error("DTS:X physical speaker has no supported DAMF bed role");
    }
}

void write_be(std::ostream& out, std::uint64_t value, unsigned bytes) {
    while (bytes != 0) {
        --bytes;
        out.put(static_cast<char>((value >> (8 * bytes)) & 0xFF));
    }
}

void close_checked(std::ofstream& file) {
    file.close();
    if (!file) {
        throw std::runtime_error("cannot finish DAMF output");
    }
}

void yaml_filename(std::ostream& out, const fs::path& path) {
    constexpr char hex[] = "0123456789ABCDEF";
    out.put('"');
    for (const unsigned char ch : path.filename().u8string()) {
        if (ch < 32 || ch == 127) {
            out << "\\x" << hex[ch >> 4] << hex[ch & 15];
        } else {
            if (ch == '"' || ch == '\\') {
                out.put('\\');
            }
            out.put(static_cast<char>(ch));
        }
    }
    out.put('"');
}

struct StagingDirectory {
    ~StagingDirectory() {
        if (!path.empty()) {
            std::error_code error;
            fs::remove_all(path, error);
        }
    }
    fs::path path;
};

struct Lane {
    Lane(const fs::path& directory, unsigned id)
        : pcm(directory / std::to_string(id),
              std::ios::in | std::ios::out | std::ios::binary | std::ios::trunc) {
        if (!pcm) {
            throw std::runtime_error("cannot create temporary DAMF PCM");
        }
    }

    void write(std::uint64_t first, std::uint32_t count,
               const std::vector<std::int32_t>& samples) {
        if (first < end || samples.size() < count) {
            throw std::runtime_error("invalid DAMF waveform timeline");
        }
        std::array<char, kBlockFrames * 3> buffer{};
        while (end < first) {
            const auto gap = std::min<std::uint64_t>(first - end, kBlockFrames);
            pcm.write(buffer.data(), static_cast<std::streamsize>(gap * 3));
            end += gap;
        }
        for (std::size_t offset = 0; offset < count; offset += kBlockFrames) {
            const auto block = std::min<std::size_t>(count - offset, kBlockFrames);
            for (std::size_t i = 0; i < block; ++i) {
                const auto sample = samples[offset + i];
                if (sample < -8388608 || sample > 8388607) {
                    throw std::runtime_error("DTS:X sample exceeds DAMF PCM24 range");
                }
                const auto bits = static_cast<std::uint32_t>(sample);
                for (unsigned byte = 0; byte < 3; ++byte) {
                    buffer[i * 3 + byte] = static_cast<char>((bits >> (8 * byte)) & 0xFF);
                }
            }
            pcm.write(buffer.data(), static_cast<std::streamsize>(block * 3));
        }
        if (!pcm) {
            throw std::runtime_error("cannot write temporary DAMF PCM");
        }
        end += count;
    }

    void read(std::uint64_t first, std::size_t count, char* buffer) {
        const auto available = first < end
            ? std::min<std::uint64_t>(count, end - first) : 0;
        if (available && !pcm.read(buffer, static_cast<std::streamsize>(available * 3))) {
            throw std::runtime_error("cannot read temporary DAMF PCM");
        }
        std::fill(buffer + available * 3, buffer + count * 3, '\0');
    }

    std::fstream pcm;
    std::uint64_t end = 0;
    std::optional<std::tuple<std::array<double, 3>, bool, int>> last_event;
};

} // namespace

struct DamfWriter::Impl {
    Impl(const fs::path& manifest, bool replace, bool render_matrix)
        : paths{manifest, fs::path(manifest).concat(L".audio"),
                fs::path(manifest).concat(L".metadata")}, overwrite(replace) {
        if (render_matrix) {
            matrix_renderer.emplace(*find_layout("7.1.4"));
        }
        check_outputs();
        auto work = paths[0];
        work.concat(L".tmp");
        if (!fs::create_directory(work)) {
            throw std::runtime_error("DAMF staging directory already exists");
        }
        staging.path = std::move(work);
        metadata.open(staging.path / "metadata", std::ios::binary);
        metadata.imbue(std::locale::classic());
        if (!metadata) {
            throw std::runtime_error("cannot create DAMF metadata output");
        }
    }

    void check_outputs() const {
        for (const auto& path : paths) {
            const auto status = fs::symlink_status(path);
            if (fs::exists(status) && (!overwrite || !fs::is_regular_file(status))) {
                throw std::runtime_error("DAMF output already exists; --overwrite replaces regular files only");
            }
        }
    }

    void write_object(const std::tuple<std::uint64_t, unsigned, unsigned>& key,
                      const std::array<double, 3>& position, bool snap, int gain,
                      const std::vector<std::int32_t>& pcm, std::uint32_t samples) {
        const auto next_id = static_cast<unsigned>(kBedRoles.size() + object_ids.size());
        const auto id = object_ids.try_emplace(key, next_id).first->second;
        if (id >= 128) {
            throw std::runtime_error("DAMF supports at most 118 object slots");
        }
        auto& lane = lanes.try_emplace(id, staging.path, id).first->second;
        lane.write(frames, samples, pcm);
        const auto event = std::make_tuple(position, snap, gain);
        if (event == lane.last_event) {
            return;
        }
        // DAMF room coordinates are right, front, up.
        metadata << "  - ID: " << id << "\n    samplePos: " << frames
            << "\n    active: true\n    pos: [" << position[0] << ", " << position[1]
            << ", " << position[2] << "]\n    snap: " << (snap ? "true" : "false")
            << "\n    elevation: true\n    zones: all\n    gain: ";
        if (gain <= 0) {
            metadata << "-inf";
        } else {
            metadata << 20.0 * std::log10(gain / 8388608.0);
        }
        // shortcut: positions use frame timestamps, add native smoothing once its DAMF equivalent is known.
        metadata << "\n    rampLength: 0\n";
        lane.last_event = event;
    }

    bool write_height(std::uint32_t speaker,
                      const std::vector<std::int32_t>& pcm, std::uint32_t samples) {
        const auto index = height_object_index(speaker);
        if (index == dtsx::kStandardHeightSpeakerMasks.size()) {
            return false;
        }
        // The four room ceiling corners snap to TFL, TFR, TBL, TBR in Dolby's 7.1.4 renderer.
        const std::array<double, 3> position{index % 2 == 0 ? -1.0 : 1.0,
            index < 2 ? 1.0 : -1.0, 1.0};
        write_object({(std::uint64_t{2} << 32) | speaker, 0, 0},
            position, true, 0x800000, pcm, samples);
        return true;
    }

    void publish() {
        check_outputs();
        const std::array<const char*, 3> names{"manifest", "audio", "metadata"};
        // Publish the manifest only after both sidecars are in place.
        constexpr std::array<std::size_t, 3> order{1, 2, 0};
        std::array<fs::path, 3> backups;
        std::array<bool, 3> moved{};
        try {
            for (std::size_t i = 0; i < paths.size(); ++i) {
                if (fs::exists(paths[i])) {
                    auto backup = staging.path / (std::string(names[i]) + ".bak");
                    fs::rename(paths[i], backup);
                    backups[i] = std::move(backup);
                }
            }
            for (const auto i : order) {
                fs::rename(staging.path / names[i], paths[i]);
                moved[i] = true;
            }
        } catch (...) {
            bool restored = true;
            for (std::size_t i = 0; i < paths.size(); ++i) {
                std::error_code error;
                if (moved[i]) {
                    fs::remove(paths[i], error);
                    restored = restored && !error;
                }
                if (!backups[i].empty()) {
                    fs::rename(backups[i], paths[i], error);
                    restored = restored && !error;
                }
            }
            if (!restored) {
                staging.path.clear();
                throw std::runtime_error("cannot restore previous DAMF files; backups remain in the .atmos.tmp directory");
            }
            throw;
        }
    }

    StagingDirectory staging;
    std::array<fs::path, 3> paths;
    bool overwrite;
    std::ofstream metadata;
    std::map<unsigned, Lane> lanes;
    std::map<std::tuple<std::uint64_t, unsigned, unsigned>, unsigned> object_ids;
    std::optional<ObjectAudioRenderer> matrix_renderer;
    std::vector<std::uint32_t> speakers;
    std::uint32_t rate = 0;
    std::uint64_t frames = 0;
};

DamfWriter::DamfWriter(const fs::path& manifest, bool overwrite, bool render_matrix)
    : impl_(std::make_unique<Impl>(manifest, overwrite, render_matrix)) {}

DamfWriter::~DamfWriter() = default;

void DamfWriter::write(const DecodedObjectAudioFrame& frame, std::uint32_t samples) {
    auto& out = *impl_;
    const auto speakers = dtsx::expand_speaker_activity_mask(frame.bed_speaker_activity_mask);
    if (!frame.sample_rate || !samples || speakers.size() != frame.bed_channels.size()
        || frame.waveform_speaker_masks.size() != frame.waveform_channels.size()) {
        throw std::runtime_error("missing DTS:X scene clock or speaker bindings");
    }
    if (out.rate == 0) {
        out.rate = frame.sample_rate;
        out.speakers = speakers;
        out.metadata << "sampleRate: " << out.rate << "\nevents:\n";
        out.metadata.precision(12);
        for (const auto speaker : speakers) {
            if (height_object_index(speaker) < dtsx::kStandardHeightSpeakerMasks.size()) {
                continue;
            }
            const auto id = bed_id(speaker);
            if (!out.lanes.try_emplace(id, out.staging.path, id).second) {
                throw std::runtime_error("multiple DTS:X speakers share a DAMF bed role");
            }
            out.metadata << "  - ID: " << id << "\n    samplePos: 0\n"
                "    active: true\n    gain: 0\n    rampLength: 0\n";
        }
    }
    if (out.rate != frame.sample_rate || speakers != out.speakers) {
        throw std::runtime_error("DTS:X bed or sample rate changed during DAMF export");
    }
    std::vector<bool> used(frame.waveform_channels.size());
    std::vector<bool> matrix_waveforms(used.size());
    auto matrix_speakers = speakers;
    for (const auto speaker : dtsx::kStandardHeightSpeakerMasks) {
        if (std::find(speakers.begin(), speakers.end(), speaker) == speakers.end()) {
            matrix_speakers.push_back(speaker);
        }
    }
    std::vector<bool> matrix_destinations(matrix_speakers.size());
    std::vector<std::vector<std::int32_t>> matrix_pcm;
    for (const auto& object : frame.objects) {
        const auto mode = object.preamble.metadata_mode;
        if (mode < 2U) {
            continue;
        }
        if (!out.matrix_renderer) {
            std::cerr << "warning: DTS:X matrix objects detected; rerun with --damf-render-matrix to include them\n";
            throw std::runtime_error("DAMF export stopped because matrix rendering is disabled");
        }
        std::vector<std::uint32_t> waveforms;
        if (mode > 3U || !object.body_parsed
            || !dtsx::object_waveform_channel_indices(object, waveforms, &frame.waveform_base_by_id)
            || waveforms.empty()) {
            throw std::runtime_error("invalid DTS:X matrix object binding");
        }
        for (const auto waveform : waveforms) {
            if (waveform >= used.size()
                || frame.waveform_channels[waveform].size() != frame.samples_per_channel) {
                throw std::runtime_error("DTS:X matrix object references a missing waveform");
            }
            matrix_waveforms[waveform] = true;
        }
        const auto targets = dtsx::expand_speaker_activity_mask(object.presentation
            ? object.presentation->speaker_activity_mask : frame.metadata_speaker_activity_mask);
        if (targets.empty()
            || (mode == 2U && object.updates.size() != waveforms.size())
            || (mode == 3U && object.mode_three.waveforms.size() != waveforms.size()
                && !(object.mode_three.fallback_gain_present && object.mode_three.per_waveform_gain_present))) {
            throw std::runtime_error("missing DTS:X matrix destinations or gains");
        }
        for (const auto target : targets) {
            auto destination = std::find(matrix_speakers.begin(), matrix_speakers.end(), target);
            if (destination == matrix_speakers.end()) {
                const auto alternate = target == (1U << 3) || target == (1U << 4) ? target << 6
                    : target == (1U << 9) || target == (1U << 10) ? target >> 6 : 0U;
                destination = std::find(matrix_speakers.begin(), matrix_speakers.end(), alternate);
            }
            if (destination == matrix_speakers.end()) {
                throw std::runtime_error("DTS:X matrix targets a speaker outside the DAMF export layout");
            }
            matrix_destinations[destination - matrix_speakers.begin()] = true;
        }
    }
    if (out.matrix_renderer && !out.matrix_renderer->render_matrix(frame, matrix_speakers, matrix_pcm)) {
        throw std::runtime_error("cannot render DTS:X matrix objects for DAMF");
    }
    for (std::size_t i = 0; i < matrix_pcm.size(); ++i) {
        matrix_destinations[i] = matrix_destinations[i]
            || std::any_of(matrix_pcm[i].begin(), matrix_pcm[i].end(), [](auto value) { return value != 0; });
    }
    const auto write_speaker = [&](std::uint32_t speaker, const std::vector<std::int32_t>& pcm) {
        const auto slot = std::find(matrix_speakers.begin(), matrix_speakers.end(), speaker)
            - matrix_speakers.begin();
        const auto* source = &pcm;
        if (matrix_destinations[slot]) {
            if (pcm.size() < samples) {
                throw std::runtime_error("short DTS:X speaker waveform during DAMF matrix render");
            }
            auto& mixed = matrix_pcm[slot];
            for (std::size_t i = 0; i < samples; ++i) {
                const auto sum = static_cast<std::int64_t>(mixed[i]) + pcm[i];
                if (sum < -8388608 || sum > 8388607) {
                    throw std::runtime_error("DTS:X matrix mix exceeds DAMF PCM24 range");
                }
                mixed[i] = static_cast<std::int32_t>(sum);
            }
            source = &mixed;
        }
        matrix_destinations[slot] = false;
        if (!out.write_height(speaker, *source, samples)) {
            out.lanes.at(bed_id(speaker)).write(out.frames, samples, *source);
        }
    };
    for (std::size_t i = 0; i < speakers.size(); ++i) {
        write_speaker(speakers[i], frame.bed_channels[i]);
    }
    for (std::size_t slot = 0; slot < frame.objects.size(); ++slot) {
        const auto& object = frame.objects[slot];
        if (object.preamble.metadata_mode >= 2U) {
            continue;
        }
        // Legacy presentations retain objects by slot when they have no explicit ID.
        const auto source_id = object.object_id_available
            ? object.object_id : ((std::uint64_t{1} << 32) | slot);
        std::vector<std::uint32_t> waveforms;
        if (object.points.empty()
            || !dtsx::object_waveform_channel_indices(object, waveforms, &frame.waveform_base_by_id)) {
            throw std::runtime_error("DTS:X object has no supported DAMF point-source binding");
        }
        std::vector<unsigned> point_index(waveforms.size());
        for (const auto& point : object.points) {
            if (point.waveform_index >= waveforms.size()
                || waveforms[point.waveform_index] >= frame.waveform_channels.size()) {
                throw std::runtime_error("DTS:X point source references a missing waveform");
            }
            if (point.source_type > 1 || point.width_degrees || point.height_degrees
                || point.rotation_degrees) {
                throw std::runtime_error("DTS:X point geometry is outside the supported DAMF profile");
            }
            const auto waveform = waveforms[point.waveform_index];
            used[waveform] = true;
            const auto key = std::make_tuple(source_id, point.waveform_index,
                point_index[point.waveform_index]++);
            const auto& header = object.spatial_header;
            const auto presentation_gain = object.presentation
                ? object.presentation->render_gain_code : frame.presentation_gain_code;
            const auto gain = decode_object_source_gain_q23(
                header.gain_present ? header.gain_code : 61U,
                header.gain_present ? header.gain_exponent : 0U,
                point.gain_code, decode_object_presentation_gain_q23(presentation_gain));
            out.write_object(key, room_position(point), point.snap_to_nearest_speaker,
                gain, frame.waveform_channels[waveform], samples);
        }
    }
    for (std::size_t i = 0; i < used.size() && i < frame.waveform_is_supplemental.size(); ++i) {
        if (!used[i] && !matrix_waveforms[i] && frame.waveform_is_supplemental[i]
            && height_object_index(frame.waveform_speaker_masks[i]) < dtsx::kStandardHeightSpeakerMasks.size()) {
            write_speaker(frame.waveform_speaker_masks[i], frame.waveform_channels[i]);
            used[i] = true;
        }
    }
    for (std::size_t i = 0; i < matrix_destinations.size(); ++i) {
        if (matrix_destinations[i]) {
            out.write_height(matrix_speakers[i], matrix_pcm[i], samples);
        }
    }
    for (std::size_t i = 0; i < used.size(); ++i) {
        const auto& pcm = frame.waveform_channels[i];
        if (used[i] || matrix_waveforms[i]
            || std::none_of(pcm.begin(), pcm.end(), [](auto value) { return value != 0; })) {
            continue;
        }
        bool duplicate = false;
        if (i < frame.waveform_is_supplemental.size() && frame.waveform_is_supplemental[i]) {
            for (std::size_t other = 0; other < used.size() && !duplicate; ++other) {
                duplicate = (used[other] || matrix_waveforms[other]) && pcm == frame.waveform_channels[other];
            }
        }
        if (!duplicate) {
            throw std::runtime_error("DTS:X waveform " + std::to_string(i)
                + " has no supported DAMF bed role or point-source binding");
        }
    }
    out.frames += samples;
    if (!out.metadata) {
        throw std::runtime_error("cannot write DAMF metadata");
    }
}

void DamfWriter::close() {
    auto& out = *impl_;
    if (out.lanes.empty() || !out.frames) {
        throw std::runtime_error("no DTS:X scene to export to DAMF");
    }
    close_checked(out.metadata);

    std::ofstream audio(out.staging.path / "audio", std::ios::binary);
    const auto stride = out.lanes.size() * 3;
    if (out.frames > (std::numeric_limits<std::int64_t>::max() - 4U) / stride) {
        throw std::runtime_error("DAMF CAF size exceeds signed 64-bit range");
    }
    // CAF 1.0 fields are big-endian and the packed integer payload is little-endian.
    audio.write("caff", 4);
    write_be(audio, 1, 2);
    write_be(audio, 0, 2);
    audio.write("desc", 4);
    write_be(audio, 32, 8);
    const auto rate = static_cast<double>(out.rate);
    std::uint64_t rate_bits;
    static_assert(sizeof(rate_bits) == sizeof(rate));
    std::memcpy(&rate_bits, &rate, sizeof(rate_bits));
    write_be(audio, rate_bits, 8);
    audio.write("lpcm", 4);
    write_be(audio, 2, 4);
    write_be(audio, stride, 4);
    write_be(audio, 1, 4);
    write_be(audio, out.lanes.size(), 4);
    write_be(audio, 24, 4);
    audio.write("data", 4);
    write_be(audio, out.frames * stride + 4, 8);
    write_be(audio, 0, 4);
    for (auto& entry : out.lanes) {
        entry.second.pcm.seekg(0);
    }
    std::array<char, kBlockFrames * 3> plane{};
    std::vector<char> packed(stride * kBlockFrames);
    for (std::uint64_t first = 0; first < out.frames; first += kBlockFrames) {
        const auto count = static_cast<std::size_t>(
            std::min<std::uint64_t>(out.frames - first, kBlockFrames));
        std::size_t offset = 0;
        for (auto& entry : out.lanes) {
            entry.second.read(first, count, plane.data());
            for (std::size_t i = 0; i < count; ++i) {
                std::copy_n(plane.data() + i * 3, 3, packed.data() + i * stride + offset);
            }
            offset += 3;
        }
        if (!audio.write(packed.data(), static_cast<std::streamsize>(count * stride))) {
            throw std::runtime_error("cannot write DAMF CAF audio");
        }
    }
    close_checked(audio);

    std::ofstream manifest(out.staging.path / "manifest", std::ios::binary);
    manifest << "version: 0.5.0\npresentations:\n  - type: home\n"
        "    simplified: false\n    audio: ";
    yaml_filename(manifest, out.paths[1]);
    manifest << "\n    metadata: ";
    yaml_filename(manifest, out.paths[2]);
    manifest << "\n    offset: 0.0\n    ffoa: 0\n    fps: 24\n    bedInstances:\n";
    manifest << (out.lanes.begin()->first >= kBedRoles.size()
        ? "      - channels: []\n" : "      - channels:\n");
    for (const auto& entry : out.lanes) {
        if (entry.first < kBedRoles.size()) {
            manifest << "          - channel: " << kBedRoles[entry.first]
                << "\n            ID: " << entry.first << '\n';
        }
    }
    manifest << (out.object_ids.empty() ? "    objects: []\n" : "    objects:\n");
    for (auto id = kBedRoles.size(); id < kBedRoles.size() + out.object_ids.size(); ++id) {
        manifest << "      - ID: " << id << '\n';
    }
    close_checked(manifest);
    out.publish();
}

std::uint64_t DamfWriter::frames_written() const {
    return impl_->frames;
}

} // namespace dtsx_decode

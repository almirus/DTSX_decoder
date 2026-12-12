#include "app/object_frame_decoder.hpp"
#include "io/damf_writer.hpp"
#include "render/object_audio_renderer.hpp"

#include <cassert>
#include <fstream>
#include <iostream>
#include <iterator>
#include <sstream>
#include <stdexcept>

namespace {

std::string read_file(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

int pcm24(const std::string& caf, unsigned frame, unsigned lane, unsigned channels = 8) {
    const auto offset = 68U + (frame * channels + lane) * 3U;
    const auto byte = [&](unsigned i) { return static_cast<unsigned char>(caf.at(offset + i)); };
    const int value = byte(0) | (byte(1) << 8) | (byte(2) << 16);
    return value < 0x800000 ? value : value - 0x1000000;
}

void matrix_test(const std::filesystem::path& manifest, unsigned mode, bool bound) {
    constexpr unsigned samples = 512;
    dtsx_decode::DecodedObjectAudioFrame frame;
    frame.sample_rate = 48000;
    frame.samples_per_channel = samples;
    frame.bed_speaker_activity_mask = frame.metadata_speaker_activity_mask = 1;
    frame.bed_channels.assign(1, std::vector<std::int32_t>(samples, 500));
    frame.waveform_channels.assign(1, std::vector<std::int32_t>(samples, 100000));
    frame.waveform_base_by_id = {0};
    frame.waveform_speaker_masks = {0};
    auto& object = frame.objects.emplace_back();
    object.object_id_available = object.metadata_present = object.body_parsed
        = object.waveform_id_available = true;
    object.object_id = 52;
    object.preamble.metadata_mode = static_cast<std::uint8_t>(mode);
    object.preamble.waveform_count = 1;
    object.waveform_channel_offsets = {0};
    if (bound) {
        object.presentation = dtsx::ObjectPresentationContext{1, 1, 61, 61, false};
    }

    dtsx_decode::DamfWriter writer(manifest, false, true);
    dtsx_decode::ObjectAudioRenderer reference(*dtsx_decode::find_layout("mono"));
    std::vector<int> expected;
    for (const auto gain : {std::uint8_t{61}, std::uint8_t{30}}) {
        if (mode == 2) {
            object.updates.resize(1);
            object.updates.front().first_set_present = true;
            object.updates.front().first_mask = 1;
            object.updates.front().first_values = {{0, gain}};
        } else {
            object.mode_three.waveforms.resize(1);
            object.mode_three.waveforms.front().values = {gain};
        }
        if (expected.empty()) {
            auto rejected_path = manifest;
            rejected_path.replace_extension(".disabled.atmos");
            bool rejected = false;
            std::ostringstream warning;
            auto* previous = std::cerr.rdbuf(warning.rdbuf());
            try {
                dtsx_decode::DamfWriter disabled(rejected_path, false);
                disabled.write(frame, samples);
            } catch (const std::runtime_error& error) {
                rejected = std::string(error.what()).find("matrix rendering is disabled") != std::string::npos;
            }
            std::cerr.rdbuf(previous);
            assert(rejected && !std::filesystem::exists(rejected_path));
            assert(warning.str().find("warning: DTS:X matrix objects detected; rerun with --damf-render-matrix")
                != std::string::npos);
        }
        std::vector<std::vector<std::int32_t>> pcm;
        assert(reference.render(frame, pcm));
        for (const int sample : pcm.at(0)) {
            expected.push_back(sample + 500);
        }
        writer.write(frame, samples);
    }
    writer.close();
    const auto audio = read_file(std::filesystem::path(manifest).concat(L".audio"));
    assert(audio.size() == 68 + 2 * samples * 3);
    assert(expected[samples - 1] > expected.back() && expected.back() > 500);
    for (unsigned i = 0; i < expected.size(); ++i) {
        assert(pcm24(audio, i, 0, 1) == expected[i]);
    }
    assert(read_file(manifest).find("objects: []") != std::string::npos);
}

} // namespace

// Pass an unused .atmos path in an existing scratch directory.
int main(int argc, char** argv) {
    assert(argc == 2);
    const auto manifest = std::filesystem::u8path(argv[1]);
    dtsx_decode::DecodedObjectAudioFrame frame;
    frame.sample_rate = 48000;
    frame.samples_per_channel = 1;
    frame.bed_speaker_activity_mask = 0x23; // DTS order C, L, R, TFL, TFR.
    frame.bed_channels = {{30}, {10}, {20}, {40}, {50}};
    frame.waveform_channels = {{60}, {70}};
    frame.waveform_speaker_masks = {1U << 23, 1U << 24};
    frame.waveform_is_supplemental = {true, true};

    dtsx_decode::DamfWriter writer(manifest, false);
    writer.write(frame, 1);
    auto& object = frame.objects.emplace_back();
    object.object_id_available = true;
    object.object_id = 52;
    object.metadata_present = true;
    object.waveform_id_available = true;
    object.preamble.waveform_count = 1;
    object.waveform_channel_offsets = {0};
    frame.waveform_channels = {{-250}, {70}, {60}};
    frame.waveform_speaker_masks = {0, 1U << 24, 1U << 23};
    frame.waveform_is_supplemental = {false, true, true};
    auto& point = object.points.emplace_back();
    point.distance_code = 64;
    point.coordinates.distance = 1;
    writer.write(frame, 1);

    point.azimuth_code = 180;
    writer.write(frame, 1);
    frame.waveform_channels.clear();
    frame.waveform_speaker_masks.clear();
    frame.objects.clear();
    writer.write(frame, 1);
    writer.close();

    const auto yaml = read_file(manifest);
    const auto metadata = read_file(std::filesystem::path(manifest).concat(L".metadata"));
    const auto audio = read_file(std::filesystem::path(manifest).concat(L".audio"));
    assert(writer.frames_written() == 4 && audio.size() == 68 + 4 * 8 * 3);
    assert(yaml.find("channel: L\n            ID: 0") != std::string::npos);
    assert(yaml.find("channel: C\n            ID: 2") != std::string::npos);
    assert(yaml.find("objects:\n      - ID: 10") != std::string::npos);
    const auto fixed = [&](unsigned id, const char* position) {
        const auto key = "ID: " + std::to_string(id) + "\n";
        const auto event = key + "    samplePos: 0\n    active: true\n    pos: [" + position
            + ", 1]\n    snap: true";
        assert(metadata.find(event) != std::string::npos);
        assert(metadata.find(key, metadata.find(event) + 1) == std::string::npos);
    };
    fixed(10, "-1, 1");
    fixed(11, "1, 1");
    fixed(12, "-1, -1");
    fixed(13, "1, -1");
    assert(metadata.find("ID: 14\n    samplePos: 1\n    active: true\n    pos: [0, 1, 0]") != std::string::npos);
    assert(metadata.find("ID: 14\n    samplePos: 2\n    active: true\n    pos: [1, ") != std::string::npos);
    assert(pcm24(audio, 0, 0) == 10 && pcm24(audio, 0, 1) == 20 && pcm24(audio, 0, 2) == 30);
    for (unsigned frame_index = 0; frame_index < 4; ++frame_index) {
        assert(pcm24(audio, frame_index, 3) == 40 && pcm24(audio, frame_index, 4) == 50);
        assert(pcm24(audio, frame_index, 5) == (frame_index < 3 ? 60 : 0));
        assert(pcm24(audio, frame_index, 6) == (frame_index < 3 ? 70 : 0));
    }
    assert(pcm24(audio, 0, 7) == 0 && pcm24(audio, 1, 7) == -250
        && pcm24(audio, 2, 7) == -250 && pcm24(audio, 3, 7) == 0);

    for (const auto mode : {2U, 3U}) {
        for (const bool bound : {false, true}) {
            const auto suffix = "-matrix-" + std::to_string(mode) + (bound ? "-bound" : "-legacy");
            auto path = manifest;
            path.replace_extension();
            path += suffix + ".atmos";
            matrix_test(path, mode, bound);
        }
    }
}

#pragma once

#include <cstdint>
#include <filesystem>
#include <memory>

namespace dtsx_decode {

struct DecodedObjectAudioFrame;

class DamfWriter final {
public:
    DamfWriter(const std::filesystem::path& manifest, bool overwrite,
               bool render_matrix = false);
    ~DamfWriter();

    void write(const DecodedObjectAudioFrame& frame, std::uint32_t samples);
    void close();
    std::uint64_t frames_written() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace dtsx_decode

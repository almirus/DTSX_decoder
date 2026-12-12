#pragma once

#include "options.hpp"

#include <filesystem>

namespace dtsx_decode {

// `.dts`/`.dtshd` elementary streams are parsed by the internal reader and must
// work without FFmpeg; containers still need it for demux.
[[nodiscard]] bool is_elementary_dts(const std::filesystem::path& path);

int run_pipeline(const Options& options);

} // namespace dtsx_decode

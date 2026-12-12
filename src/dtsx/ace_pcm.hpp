#pragma once

#include <cstdint>

namespace dtsx {

// Windows C4A70 calls D6300(format1 -> format2), which dispatches to E0790.
// Signed Q31 to signed PCM24: round half toward +infinity, with saturation
// at the positive24-bit endpoint. Int64 addition avoids overflowing Q31.
[[nodiscard]] inline std::int32_t ace_pcm24_from_q31(std::int32_t value) noexcept {
    if (value >= 0x7FFFFF80) { return 0x7FFFFF; }
    return static_cast<std::int32_t>((static_cast<std::int64_t>(value) + 128) >> 8);
}

} // namespace dtsx

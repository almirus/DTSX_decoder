#pragma once

#include "dtsx/ace_stream.hpp"
#include <algorithm>
#include <array>
#include <cstdint>

namespace dtsx {

// CA267 / Homatic DTSAceStreamDecoder_Process: format comes from the full
// stream plane. The MDCT exponent is separate (7 for short, 10 for long).
// Band helpers are Windows CAB00/CAB30/CAAD0 and GetLogBandSize.
struct AceWaveformGeometry final {
    unsigned sample_rate = 0;
    unsigned samples = 0;
    unsigned format = 0;
    unsigned exponent = 0;
    unsigned blocks = 0;
    std::array<std::uint16_t, 23> bounds{}; // original, unshifted table

    [[nodiscard]] bool initialize(unsigned rate, unsigned count,
                                  unsigned transform_exponent) noexcept {
        if ((rate != 44100U && rate != 48000U) || count < 128U || count > 1024U
            || (count & (count - 1U)) != 0U
            || transform_exponent < 7U || transform_exponent > 10U) return false;
        AceWaveformGeometry next;
        next.sample_rate = rate;
        next.samples = count;
        next.exponent = transform_exponent;
        while (count < (1024U >> next.format)) ++next.format;
        next.blocks = count >> transform_exponent;
        // Process rejects a plane that is not a multiple of the transform.
        if (count != (next.blocks << transform_exponent)) return false;
        unsigned boundary = 0;
        for (unsigned band = 0; band < 22U; ++band) {
            next.bounds[band] = static_cast<std::uint16_t>(boundary);
            boundary += ace_stream_band_size(rate, band);
        }
        next.bounds[22] = static_cast<std::uint16_t>(boundary);
        *this = next;
        return true;
    }

    [[nodiscard]] unsigned band_start(unsigned band) const noexcept {
        return bounds[(std::min)(band, 21U)] >> (format & 31U);
    }
    [[nodiscard]] unsigned band_end(unsigned band) const noexcept {
        return bounds[(std::min)(band, 21U) + 1U] >> (format & 31U);
    }
    [[nodiscard]] unsigned band_size(unsigned band) const noexcept {
        if (band >= 22U) return 0;
        return (bounds[band + 1U] - bounds[band]) >> (format & 31U);
    }
    [[nodiscard]] std::int32_t log_band_size_q4(unsigned band) const noexcept {
        // Native subtracts the format itself, not 16*format.
        return ace_log_band_size_q4(sample_rate, band) - static_cast<std::int32_t>(format);
    }
};

} // namespace dtsx

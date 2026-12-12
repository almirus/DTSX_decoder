#pragma once

#include "io/p2_upmix_fft_tables.generated.hpp"

namespace dtsx::io {

namespace p2_upmix_fft_detail {
[[nodiscard]] inline std::int32_t add(std::int32_t a, std::int32_t b) noexcept {
    return static_cast<std::int32_t>(static_cast<std::uint32_t>(a) + static_cast<std::uint32_t>(b));
}
[[nodiscard]] inline std::int32_t sub(std::int32_t a, std::int32_t b) noexcept {
    return static_cast<std::int32_t>(static_cast<std::uint32_t>(a) - static_cast<std::uint32_t>(b));
}
[[nodiscard]] inline std::int32_t multiply(std::int32_t a, std::int32_t b, unsigned q) noexcept {
    return static_cast<std::int32_t>((static_cast<std::int64_t>(a) * b + (1LL << (q - 1))) >> q);
}
} // namespace p2_upmix_fft_detail

// N256 instance of WindowsD1F30/D2AB0/D2480 (x86AFE00/B0B90/B0330),
// used by the128-sample fixed-point upmix analysis/synthesis filterbank.
// The native no-scratch interface mutates inputs when a preshift is required.
// Input/output planes must be disjoint, as in the filterbank call sites.
[[nodiscard]] inline int p2_upmix_fft256(std::int32_t* real, std::int32_t* imaginary,
    std::int32_t* out_real, std::int32_t* out_imaginary, unsigned scale) noexcept {
    using namespace p2_upmix_fft_detail;
    if (!real || !imaginary || !out_real || !out_imaginary) return -10006;
    const unsigned preshift = scale > 8 ? 2 : scale > 6 ? scale - 6 : 0;
    const unsigned full_stages = scale <= 6 ? 6 - scale : 0;
    if (preshift) for (unsigned i = 0; i < 256; ++i) {
        real[i] >>= preshift; imaginary[i] >>= preshift;
    }
    // D2AB0 combines bit reversal with the first (unscaled) butterflies.
    for (unsigned i = 0; i < 256; ++i) {
        unsigned reverse = 0;
        for (unsigned bit = 0; bit < 8; ++bit) reverse = (reverse << 1) | ((i >> bit) & 1U);
        out_real[i] = real[reverse]; out_imaginary[i] = imaginary[reverse];
    }
    for (unsigned i = 0; i < 256; i += 2) {
        const auto r = out_real[i], s = out_real[i + 1];
        const auto a = out_imaginary[i], b = out_imaginary[i + 1];
        out_real[i] = add(r,s); out_real[i + 1] = sub(r,s);
        out_imaginary[i] = add(a,b); out_imaginary[i + 1] = sub(a,b);
    }
    // D2E40 uses literal {1,0,1,0}/{0,-1,0,-1}, then lane shuffles.
    for (unsigned i = 0; i < 256; i += 4) for (unsigned j = 0; j < 2; ++j) {
        const auto r = out_real[i + j], a = out_imaginary[i + j];
        const auto br = out_real[i + j + 2], bi = out_imaginary[i + j + 2];
        const auto tr = j ? bi : br;
        const auto ti = j ? sub(0,br) : bi;
        out_real[i + j] = add(r,tr); out_real[i + j + 2] = sub(r,tr);
        out_imaginary[i + j] = add(a,ti); out_imaginary[i + j + 2] = sub(a,ti);
    }
    unsigned stage = 0;
    for (unsigned length = 8; length <= 256; length *= 2, ++stage) {
        const bool half = stage >= full_stages;
        const unsigned q = half ? 31 : 30;
        for (unsigned base = 0; base < 256; base += length) for (unsigned j = 0; j < length / 2; ++j) {
            const auto a = base + j, b = a + length / 2;
            const auto root = j * (256 / length);
            const auto c = p2_upmix_fft_tables::cosine[root], s = p2_upmix_fft_tables::sine[root];
            // Round the four products separately before adding/subtracting.
            const auto tr = sub(multiply(out_real[b],c,q), multiply(out_imaginary[b],s,q));
            const auto ti = add(multiply(out_imaginary[b],c,q), multiply(out_real[b],s,q));
            const auto ar = out_real[a] >> (half ? 1 : 0), ai = out_imaginary[a] >> (half ? 1 : 0);
            out_real[a] = add(ar,tr); out_real[b] = sub(ar,tr);
            out_imaginary[a] = add(ai,ti); out_imaginary[b] = sub(ai,ti);
        }
    }
    // D1F30's extra postshift applies only to the first N/2 outputs.
    if (scale > 8) for (unsigned i = 0; i < 128; ++i) {
        out_real[i] >>= (scale - 8) & 31U;
        out_imaginary[i] >>= (scale - 8) & 31U;
    }
    return 0;
}

} // namespace dtsx::io

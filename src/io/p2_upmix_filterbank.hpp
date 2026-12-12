#pragma once

#include "io/p2_upmix_fft.hpp"
#include "io/p2_upmix_filterbank_tables.generated.hpp"
#include <algorithm>
#include <array>

namespace dtsx::io {

// Coefficient/history view corresponding to Windows filterbank fields0..38h.
// History is owned by the caller; modulation arrays have256 entries, prototype
// has taps entries. Analysis and synthesis setups supply their own prototype.
// No native descriptor or runtime library is used by this path.
struct P2UpmixFilterbankState final {
    const std::int32_t* post_first = nullptr;
    const std::int32_t* post_second = nullptr;
    const std::int32_t* pre_first = nullptr;
    const std::int32_t* pre_second = nullptr;
    unsigned block = 128;
    unsigned taps = 1024;
    std::int32_t* history = nullptr;
    unsigned offset = 0;
    const std::int32_t* prototype = nullptr;
};

// Windows63A70/x8672EE0, with the literal common setup selected by3DD90.
// The caller supplies storage for1024 history words, kept separate per channel
// and separately for analysis/synthesis. Reset uses this same initialization.
[[nodiscard]] inline int p2_initialize_upmix_filterbank(P2UpmixFilterbankState& state,
    std::int32_t* history) noexcept {
    if (!history) return -10006;
    using namespace p2_upmix_filterbank_tables;
    state = {post_first.data(),post_second.data(),pre_first.data(),pre_second.data(),
        128,1024,history,0,prototype.data()};
    std::fill_n(history,1024,0);
    return 0;
}

namespace p2_upmix_filterbank_detail {
[[nodiscard]] inline bool valid(const P2UpmixFilterbankState& state) noexcept {
    return state.block == 128 && state.taps >= 256 && state.taps % 256 == 0
        && state.offset % 128 == 0 && state.offset < state.taps
        && state.post_first && state.post_second && state.pre_first && state.pre_second
        && state.history && state.prototype;
}

inline void accumulate(const P2UpmixFilterbankState& state, const std::int32_t* input,
    std::array<std::int32_t,256>& values) noexcept {
    for (unsigned i = 0; i < 128; ++i) state.history[state.offset + i] = input[127 - i];
    unsigned ring = state.offset;
    for (unsigned i = 0; i < state.taps; ++i) {
        const auto v = p2_upmix_fft_detail::multiply(state.history[ring], state.prototype[i], 26);
        values[i % 256] = p2_upmix_fft_detail::add(values[i % 256], v);
        if (++ring == state.taps) ring = 0;
    }
}

inline void advance(P2UpmixFilterbankState& state) noexcept {
    state.offset = state.offset ? state.offset - 128 : state.taps - 128;
}

inline void overlap(P2UpmixFilterbankState& state, const std::array<std::int32_t,256>& time) noexcept {
    using namespace p2_upmix_fft_detail;
    for (unsigned i = state.taps; i-- > 0;) {
        const auto product = multiply(state.prototype[i],time[i % 256],28);
        state.history[i] = i >= 128 ? add(state.history[i - 128],product) : product;
    }
}
} // namespace p2_upmix_filterbank_detail

// Windows632F0 / x86sub_100727E0: mono analysis, 128 real PCM samples
// become128 complex bands. Product rounding precedes each wrapping sum.
[[nodiscard]] inline int p2_upmix_analyze_mono(P2UpmixFilterbankState& state,
    const std::int32_t* input, std::int32_t* real, std::int32_t* imaginary) noexcept {
    using namespace p2_upmix_fft_detail;
    if (!p2_upmix_filterbank_detail::valid(state)) return -10012;
    if (!input || !real || !imaginary) return -10006;
    std::array<std::int32_t,256> accumulator{}, re{}, im{}, fft_re{}, fft_im{};
    p2_upmix_filterbank_detail::accumulate(state, input, accumulator);
    p2_upmix_filterbank_detail::advance(state);
    for (unsigned i = 0; i < 256; ++i) {
        im[i] = multiply(accumulator[i],state.pre_first[i],31);
        re[i] = multiply(accumulator[i],state.pre_second[i],31);
    }
    const auto result = p2_upmix_fft256(re.data(),im.data(),fft_re.data(),fft_im.data(),8);
    if (result < 0) return result;
    for (unsigned i = 0; i < 128; ++i) {
        real[i] = sub(multiply(state.post_first[i],fft_im[i],32), multiply(state.post_second[i],fft_re[i],32));
        imaginary[i] = add(multiply(state.post_first[i],fft_re[i],32), multiply(state.post_second[i],fft_im[i],32));
    }
    return result;
}

// Windows63610 / x86sub_10072AA0 packs two channels into a single complex
// FFT, then separates mirrored bins. Both rings follow the first ring's cursor.
[[nodiscard]] inline int p2_upmix_analyze_pair(P2UpmixFilterbankState& left,
    P2UpmixFilterbankState& right, const std::int32_t* left_input, const std::int32_t* right_input,
    std::int32_t* left_real, std::int32_t* left_imaginary,
    std::int32_t* right_real, std::int32_t* right_imaginary) noexcept {
    using namespace p2_upmix_fft_detail;
    if (!p2_upmix_filterbank_detail::valid(left) || !p2_upmix_filterbank_detail::valid(right)
        || left.taps != right.taps) return -10012;
    if (!left_input || !right_input || !left_real || !left_imaginary || !right_real || !right_imaginary) return -10006;
    std::array<std::int32_t,256> a{}, b{}, re{}, im{}, fft_re{}, fft_im{};
    auto right_view = left;
    right_view.history = right.history; // Native uses first prototype/modulations/offset for both.
    p2_upmix_filterbank_detail::accumulate(left,left_input,a);
    p2_upmix_filterbank_detail::accumulate(right_view,right_input,b);
    p2_upmix_filterbank_detail::advance(left);
    right.offset = left.offset;
    for (unsigned i = 0; i < 256; ++i) {
        re[i] = add(multiply(b[i],left.pre_first[i],31), multiply(a[i],left.pre_second[i],31));
        im[i] = sub(multiply(a[i],left.pre_first[i],31), multiply(b[i],left.pre_second[i],31));
    }
    const auto result = p2_upmix_fft256(re.data(),im.data(),fft_re.data(),fft_im.data(),8);
    if (result < 0) return result;
    for (unsigned i = 0; i < 128; ++i) {
        const auto mirror = 255 - i;
        const auto a0 = sub(multiply(fft_im[i],left.post_first[i],32), multiply(fft_re[i],left.post_second[i],32));
        const auto b0 = add(multiply(fft_im[i],left.post_second[i],32), multiply(fft_re[i],left.post_first[i],32));
        const auto a1 = sub(multiply(fft_im[mirror],left.post_first[mirror],32), multiply(fft_re[mirror],left.post_second[mirror],32));
        const auto b1 = add(multiply(fft_im[mirror],left.post_second[mirror],32), multiply(fft_re[mirror],left.post_first[mirror],32));
        left_real[i] = sub(a0,a1) >> 1;
        left_imaginary[i] = add(b1,b0) >> 1;
        right_real[i] = sub(b0,b1) >> 1;
        right_imaginary[i] = sub(0,add(a1,a0)) >> 1;
    }
    return result;
}

// Windows63B10 / x86sub_10072F60: mono synthesis. The FFT uses scale6;
// overlap products round at Q28, output doubles with native32-bit wrapping.
[[nodiscard]] inline int p2_upmix_synthesize_mono(P2UpmixFilterbankState& state,
    const std::int32_t* real, const std::int32_t* imaginary, std::int32_t* output) noexcept {
    using namespace p2_upmix_fft_detail;
    if (!p2_upmix_filterbank_detail::valid(state)) return -10012;
    if (!real || !imaginary || !output) return -10006;
    std::array<std::int32_t,256> re{},im{},fft_re{},fft_im{},time{};
    for (unsigned i = 0; i < 128; ++i) {
        re[i] = add(multiply(real[i],state.post_first[i],30),multiply(imaginary[i],state.post_second[i],30));
        im[i] = sub(multiply(imaginary[i],state.post_first[i],30),multiply(real[i],state.post_second[i],30));
    }
    const auto result = p2_upmix_fft256(re.data(),im.data(),fft_re.data(),fft_im.data(),6);
    if (result < 0) return result;
    for (unsigned i = 0; i < 256; ++i)
        time[i] = add(multiply(fft_im[i],state.pre_second[i],31),multiply(fft_re[i],state.pre_first[i],31));
    p2_upmix_filterbank_detail::overlap(state,time);
    for (unsigned i = 0; i < 128; ++i) {
        const auto sample = state.history[state.taps - 1 - i];
        output[i] = add(sample,sample);
    }
    return result;
}

// Windows63F40 / x86sub_100732E0: paired synthesis, shared transform and
// prototype. Separate history planes are shifted backwards before output.
[[nodiscard]] inline int p2_upmix_synthesize_pair(P2UpmixFilterbankState& left,
    P2UpmixFilterbankState& right, const std::int32_t* left_real, const std::int32_t* left_imaginary,
    const std::int32_t* right_real, const std::int32_t* right_imaginary,
    std::int32_t* left_output, std::int32_t* right_output) noexcept {
    using namespace p2_upmix_fft_detail;
    if (!p2_upmix_filterbank_detail::valid(left) || !p2_upmix_filterbank_detail::valid(right)
        || left.taps != right.taps) return -10012;
    if (!left_real || !left_imaginary || !right_real || !right_imaginary || !left_output || !right_output) return -10006;
    std::array<std::int32_t,256> re{},im{},fft_re{},fft_im{},a{},b{};
    for (unsigned i = 0; i < 128; ++i) {
        const auto sum = add(left_imaginary[i],right_real[i]);
        const auto difference = sub(left_real[i],right_imaginary[i]);
        const auto mirror = 255 - i;
        const auto mirror_sum = sub(left_imaginary[i],right_real[i]);
        const auto mirror_difference = sub(0,add(left_real[i],right_imaginary[i]));
        re[i] = add(multiply(left.post_first[i],difference,30),multiply(left.post_second[i],sum,30));
        im[i] = sub(multiply(left.post_first[i],sum,30),multiply(left.post_second[i],difference,30));
        re[mirror] = add(multiply(left.post_first[mirror],mirror_difference,30),multiply(left.post_second[mirror],mirror_sum,30));
        im[mirror] = sub(multiply(left.post_first[mirror],mirror_sum,30),multiply(left.post_second[mirror],mirror_difference,30));
    }
    const auto result = p2_upmix_fft256(re.data(),im.data(),fft_re.data(),fft_im.data(),6);
    if (result < 0) return result;
    for (unsigned i = 0; i < 256; ++i) {
        a[i] = add(multiply(fft_im[i],left.pre_second[i],31),multiply(fft_re[i],left.pre_first[i],31));
        b[i] = sub(multiply(fft_im[i],left.pre_first[i],31),multiply(fft_re[i],left.pre_second[i],31));
    }
    p2_upmix_filterbank_detail::overlap(left,a);
    auto right_view = left; right_view.history = right.history;
    p2_upmix_filterbank_detail::overlap(right_view,b);
    for (unsigned i = 0; i < 128; ++i) {
        left_output[i] = left.history[left.taps - 1 - i];
        right_output[i] = right.history[left.taps - 1 - i];
    }
    return result;
}

} // namespace dtsx::io

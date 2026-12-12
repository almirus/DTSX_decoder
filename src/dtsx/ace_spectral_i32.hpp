#pragma once

#include "dtsx/ace_pow2_table.generated.hpp"

#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace dtsx {

// Windows D1C80 restoring square root. The sign bit is cleared before
// processing; odd input binary points double the bits and halve the result.
inline std::uint32_t ace_sqrt_windows_i32(const std::int32_t value,
                                         const unsigned input_fraction) noexcept {
    if (input_fraction > 31U) return 0U;
    auto bits = static_cast<std::uint32_t>(value) & 0x7FFFFFFFU;
    const bool odd = (input_fraction & 1U) != 0U;
    if (odd) bits <<= 1U;
    const unsigned iterations = (input_fraction + (odd ? 1U : 0U)) / 2U + 16U;
    std::uint32_t root = 0U, remainder = 0U;
    for (unsigned i = 0U; i < iterations; ++i) {
        const auto trial = root * 4U + 1U;
        remainder = (remainder * 4U) | (bits >> 30U);
        bits <<= 2U;
        root *= 2U;
        if (remainder >= trial) {
            remainder -= trial; ++root;
        }
    }
    return odd ? root >> 1U : root;
}

// Windows D1A40. Reciprocal refinement uses zero-extended32-bit operands;
// all64-bit shift counts are masked by63, including large right shifts.
inline std::int32_t ace_divide_windows_i32(const int numerator_point,
                                          const std::int32_t numerator,
                                          const int denominator_point,
                                          const std::int32_t denominator,
                                          const int output_point) noexcept {
    if (denominator == 0) return (std::numeric_limits<std::int32_t>::max)();
    auto normalized = denominator < 0 ? 0U - static_cast<std::uint32_t>(denominator)
                                    : static_cast<std::uint32_t>(denominator);
    unsigned zeros = 0U;
    for (auto bits = normalized; (bits & 0x80000000U) == 0U; bits <<= 1U) ++zeros;
    const unsigned exponent = zeros + (zeros == 0U ? 2U : 1U);
    if (zeros != 0U) normalized <<= zeros - 1U;
    const auto high_product = [](const std::uint32_t a, const std::uint32_t b) {
        return static_cast<std::uint32_t>((static_cast<std::uint64_t>(a) * b) >> 32U);
    };
    const auto estimate0 = 0x76CF41F2U - 2U * normalized;
    const auto error0 = 0U - 2U * high_product(normalized, estimate0);
    const auto estimate1 = 2U * high_product(error0, estimate0);
    const auto error1 = 0U - 2U * high_product(estimate1, normalized);
    const auto estimate2 = 2U * high_product(error1, estimate1);
    const auto error2 = 0U - 2U * high_product(estimate2, normalized);
    const auto reciprocal_bits = high_product(error2, estimate2);
    const auto reciprocal = static_cast<std::int32_t>(denominator < 0 ? 0U - reciprocal_bits : reciprocal_bits);
    const auto shift = static_cast<std::int32_t>(exponent + static_cast<std::uint32_t>(denominator_point)
        - static_cast<std::uint32_t>(numerator_point) - static_cast<std::uint32_t>(output_point) + 1U);
    const auto product = static_cast<std::int64_t>(numerator) * reciprocal;
    std::int64_t result = 0;
    if (shift < 0 || shift == 32) {
        const auto count = (32U - static_cast<std::uint32_t>(shift)) & 63U;
        result = product >> count;
    } else if (shift >= 32) {
        const auto count = (static_cast<std::uint32_t>(shift) - 32U) & 63U;
        result = static_cast<std::int64_t>(static_cast<std::uint64_t>(product) << count);
    } else {
        const auto bias = std::uint64_t{1} << (31U - static_cast<unsigned>(shift));
        const auto rounded = static_cast<std::int64_t>(static_cast<std::uint64_t>(product) + bias);
        result = rounded >> (32U - static_cast<unsigned>(shift));
    }
    if (result > (std::numeric_limits<std::int32_t>::max)()) return (std::numeric_limits<std::int32_t>::max)();
    if (result < (std::numeric_limits<std::int32_t>::min)()) return (std::numeric_limits<std::int32_t>::min)();
    return static_cast<std::int32_t>(result);
}

// Windows D65B0 polynomial integer square root. Positive signed64 domain;
// non-positive input returns zero. Literal constants/rounding from the body.
inline std::uint32_t ace_sqrt_windows_i64(std::int64_t value) noexcept {
    if (value <= 0) return 0U;
    unsigned leading = 0U;
    while (value < 0x4000000000000000LL) {
        value *= 2; ++leading;
    }
    const auto mantissa = static_cast<std::int64_t>(static_cast<std::uint64_t>(value) >> 32U);
    const auto square = (mantissa * mantissa + 0x80000000LL) >> 32U;
    const auto fourth = (square * square + 0x80000000LL) >> 32U;
    const auto cube = (mantissa * square + 0x80000000LL) >> 32U;
    const unsigned half = leading / 2U;
    const auto polynomial = (std::int64_t{1} << (half + 27U))
        - fourth * 0x150629D6LL + cube * 0x2BD1AA77LL
        - square * 0x2841F6C8LL + 0x029CE43590000000LL
        + mantissa * 0x1D341A25LL;
    auto result = static_cast<std::uint32_t>(polynomial >> (half + 28U));
    if ((leading & 1U) != 0U) {
        result = static_cast<std::uint32_t>((static_cast<std::int64_t>(result)
            * 0x5A82799ALL + 0x40000000LL) >> 31U);
    }
    return result;
}

// CCB50 L2Normalize: each square is shifted by2 BEFORE summation, with a
// wrapping64 accumulator. Root+floor wraps32 and selects distinct divisor
// binary points and output round/shift branches. Supports native in-place
// operation through the vector wrapper; integer bins are never clamped.
inline bool ace_l2_normalize_windows_i32(std::vector<std::int32_t>& data,
                                        const std::int32_t target,
                                        const std::int32_t floor,
                                        const unsigned fractional_shift) noexcept {
    if (data.empty() || data.size() > 1024U || fractional_shift > 9U) return false;
    std::uint64_t square_sum = 0U;
    for (const auto value : data) {
        square_sum += static_cast<std::uint64_t>(static_cast<std::int64_t>(value) * value) >> 2U;
    }
    const auto root = ace_sqrt_windows_i64(static_cast<std::int64_t>(square_sum));
    const auto norm = static_cast<std::int32_t>(root + static_cast<std::uint32_t>(floor));
    const unsigned right = 9U - fractional_shift;
    if (norm < static_cast<std::int32_t>(1U << right)) {
        const auto gain = ace_divide_windows_i32(14, target, 5, norm, static_cast<int>(fractional_shift + 23U));
        for (auto& value : data) {
            const auto product = static_cast<std::int64_t>(value) * gain;
            value = static_cast<std::int32_t>(static_cast<std::uint32_t>((product + 1LL) >> 1U)
                << fractional_shift);
        }
    } else {
        const auto gain = ace_divide_windows_i32(6, target, 5, norm, static_cast<int>(fractional_shift + 23U));
        // CCB50 uses a64-bit masked shift for its rounding bias (shift9 is
        // included:8-9 wraps to63, followed by native wrap64 addition).
        const auto bias = std::uint64_t{1} << ((8U - fractional_shift) & 63U);
        for (auto& value : data) {
            const auto product = static_cast<std::int64_t>(value) * gain;
            const auto rounded = static_cast<std::int64_t>(static_cast<std::uint64_t>(product) + bias);
            value = static_cast<std::int32_t>(rounded >> right);
        }
    }
    return true;
}

// Windows D6180. Fraction counts in the supported fixed-point domain0..31.
// Unlike the ARM helper, left shifts use masked x86 counts and right-shift
// rounding wraps32 before the arithmetic shift.
inline std::int32_t ace_pow2_windows_i32(const std::int32_t value,
                                        const unsigned input_fraction,
                                        const unsigned output_fraction) noexcept {
    if (input_fraction > 31U || output_fraction > 31U) return 0;
    const auto whole = value >> input_fraction;
    const auto fraction = (static_cast<std::uint32_t>(value)
        - (static_cast<std::uint32_t>(whole) << input_fraction))
        << (31U - input_fraction);
    const auto index = (fraction >> 24U) * 2U;
    const auto base = static_cast<std::int32_t>(
        ((static_cast<std::int64_t>(native_pow2::kTable[index + 1U])
            * (fraction & 0xFFFFFFU) - 0x80000000LL) >> 32U)
        + native_pow2::kTable[index]);
    const auto shift = static_cast<std::int32_t>(static_cast<std::uint32_t>(whole)
        + output_fraction - 29U);
    if (shift >= 0) {
        const auto count = static_cast<unsigned>(shift) & 31U;
        const auto result = static_cast<std::int32_t>(static_cast<std::uint32_t>(base) << count);
        return (result >> count) == base ? result
            : base < 0 ? (std::numeric_limits<std::int32_t>::min)()
                       : (std::numeric_limits<std::int32_t>::max)();
    }
    const auto right = 0U - static_cast<std::uint32_t>(shift);
    if (right > 31U) return 0;
    const auto rounded = static_cast<std::uint32_t>(base) + (1U << (right - 1U));
    return static_cast<std::int32_t>(rounded) >> right;
}

// CA858..CA8B1: normalized Q29 bins times Q10 gain, individually rounded
// by+2^28 >>29 into the native integer spectral plane. The controller
// overwrites its lognorm with this linear gain (including zero for uncoded
// bands or lognorm<=-32768). No floating coefficient projection.
inline bool ace_unnormalize_band_i32(std::vector<std::int32_t>& band,
                                    const std::int32_t lognorm_q10,
                                    const bool coded,
                                    std::int32_t& gain_q10) noexcept {
    if (band.empty()) return false;
    gain_q10 = coded && lognorm_q10 > -32768
        ? ace_pow2_windows_i32(lognorm_q10, 10U, 10U) : 0;
    for (auto& value : band) {
        value = static_cast<std::int32_t>((static_cast<std::int64_t>(value)
            * gain_q10 + 0x10000000LL) >> 29U);
    }
    return true;
}

inline std::int32_t ace_spectral_wrap_add(const std::int32_t a, const std::int32_t b) noexcept {
    return static_cast<std::int32_t>(static_cast<std::uint32_t>(a) + static_cast<std::uint32_t>(b));
}
inline std::int32_t ace_spectral_wrap_sub(const std::int32_t a, const std::int32_t b) noexcept {
    return static_cast<std::int32_t>(static_cast<std::uint32_t>(a) - static_cast<std::uint32_t>(b));
}

// Windows CC420: Haar forward/reverse on a frequency-major rectangle.
// False means native geometry skipped the stage; dimensions/output remain
// unchanged. Native successful butterflies wrap32, without normalization.
// Input and output must be separate planes, at most1024 words.
inline bool ace_haar_stage_i32(const std::vector<std::int32_t>& input,
                              std::vector<std::int32_t>& output,
                              const bool forward,
                              const std::uint32_t start_div,
                              const std::uint32_t frequencies,
                              const std::uint32_t times,
                              std::uint32_t& output_frequencies,
                              std::uint32_t& output_times,
                              const bool allow_empty_rectangle = false) noexcept {
    if (&input == &output || input.size() > 1024U
        || (!allow_empty_rectangle && (frequencies == 0U || times == 0U)) || input.size() != output.size()
        || (allow_empty_rectangle ? input.size() < static_cast<std::size_t>(frequencies) * times
                                  : input.size() != static_cast<std::size_t>(frequencies) * times)
        || (forward ? (times & 1U) != 0U : ((frequencies | start_div) & 1U) != 0U)) return false;
    const auto half_times = forward ? times / 2U : times;
    const auto rows = forward ? frequencies : frequencies / 2U;
    const auto parity = forward ? (~start_div & 1U) : (~(start_div >> 1U) & 1U);
    for (std::uint32_t time = 0U; time < half_times; ++time) {
        for (std::uint32_t row = 0U; row < rows; ++row) {
            const auto low_at = forward ? row * times + time * 2U : row * times * 2U + time;
            const auto high_at = low_at + (forward ? 1U : times);
            const auto low = input[low_at], high = input[high_at];
            const auto sum = ace_spectral_wrap_add(low, high);
            const auto difference = ace_spectral_wrap_sub(low, high);
            if (forward) {
                const auto first = row * times + time;
                output[first] = (row & 1U) == parity ? difference : sum;
                output[first + half_times] = (row & 1U) == parity ? sum : difference;
            } else {
                const auto first = row * times * 2U + time * 2U;
                output[first] = sum;
                output[first + 1U] = (row & 1U) == parity
                    ? ace_spectral_wrap_sub(high, low) : difference;
            }
        }
    }
    output_frequencies = forward ? frequencies * 2U : frequencies / 2U;
    output_times = forward ? times / 2U : times * 2U;
    return true;
}

// Windows CC6F0 (band, final>>30) / CC920 (buffer, final>>28).
// These two source entries differ in their final binary point. Geometry-
// rejected stages leave scale and live data unchanged. Scale accumulates
// rounded Q30 products with the literal source approximation0x5A827980.
// This vector wrapper initializes destination/scratch from the input plane;
// output dimensions retain their caller-supplied initial values until the
// corresponding native successful stage/final copy updates them.
// A scratch_output request also retains native empty-rectangle stages,
// needed when CD160 initializes output dimensions to zero and aliases its
// source with scratch. The returned scratch is before final gain scaling.
inline bool ace_hadamard_reshape_i32(std::vector<std::int32_t>& data,
                                   const std::int32_t mode,
                                   const std::uint32_t start_div,
                                   const std::uint32_t frequencies,
                                   const std::uint32_t times,
                                   const bool buffer_path,
                                   std::uint32_t& output_frequencies,
                                   std::uint32_t& output_times,
                                   std::vector<std::int32_t>* scratch_output = nullptr) noexcept {
    if (data.empty() || data.size() > 1024U || mode < -10 || mode > 10
        || frequencies == 0U || times == 0U
        || data.size() != static_cast<std::size_t>(frequencies) * times) return false;
    const auto source = data;
    auto destination = data, scratch = data;
    const std::vector<std::int32_t>* live = &source;
    auto dim_freq = frequencies, dim_time = times, origin = start_div;
    std::int32_t scale = 0x8000000;
    const auto stages = static_cast<unsigned>(mode < 0 ? -mode : mode);
    for (unsigned stage = 0U; stage < stages; ++stage) {
        // CC6F0/CC920 alternate TWO dimension pairs as well as buffers.
        // On an odd rejected stage, the cached local dimensions remain
        // unchanged, even if the preceding even stage changed external ones.
        const bool odd = (stage & 1U) != 0U;
        auto& target = odd ? scratch : destination;
        const auto& input = odd ? destination : stage == 0U ? source : scratch;
        bool processed = false;
        if (odd) {
            processed = ace_haar_stage_i32(input, target, mode > 0, origin,
                output_frequencies, output_times, dim_freq, dim_time, scratch_output != nullptr);
        } else {
            processed = ace_haar_stage_i32(input, target, mode > 0, origin,
                dim_freq, dim_time, output_frequencies, output_times, scratch_output != nullptr);
        }
        if (processed) {
            live = &target;
            origin = mode > 0 ? origin * 2U : origin / 2U;
            scale = static_cast<std::int32_t>((static_cast<std::int64_t>(scale)
                * 0x5A827980LL + 0x20000000LL) >> 30U);
        }
    }
    const auto gain = ace_divide_windows_i32(2, 1, 32, scale, 5);
    const auto shift = buffer_path ? 28U : 30U;
    const auto bias = buffer_path ? 0x8000000LL : 0x20000000LL;
    for (std::size_t i = 0U; i < data.size(); ++i) {
        data[i] = static_cast<std::int32_t>((static_cast<std::int64_t>((*live)[i]) * gain + bias) >> shift);
    }
    if (live != &destination) {
        output_frequencies = dim_freq; output_times = dim_time;
    }
    if (scratch_output != nullptr) *scratch_output = std::move(scratch);
    return true;
}

} // namespace dtsx

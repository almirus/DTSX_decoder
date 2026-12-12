#include "render/object_gain.hpp"
#include "dtsx/p2_object_metadata.hpp"

#include <algorithm>

namespace dtsx_decode {
namespace {

constexpr auto& kScaleCoefficientTable = dtsx::p2_mde::gain_q15;

} // namespace

std::int32_t decode_object_presentation_gain_q23(
    std::uint8_t gain_code) noexcept {
    std::size_t table_index = 0U;
    if (gain_code > 1U) {
        table_index = std::min<std::size_t>(
            static_cast<std::size_t>(gain_code - 1U),
            kScaleCoefficientTable.size() - 1U);
    }
    return kScaleCoefficientTable[table_index] << 8U;
}

std::int32_t decode_object_alternative_presentation_gain_q23(
    std::uint8_t gain_code) noexcept {
    const std::uint8_t clamped_code =
        gain_code < 23U ? 23U : gain_code;
    const std::size_t table_index = std::min<std::size_t>(
        static_cast<std::size_t>(clamped_code - 1U),
        kScaleCoefficientTable.size() - 1U);
    return kScaleCoefficientTable[table_index] << 8U;
}

std::int32_t decode_object_point_gain_q23(
    std::uint8_t gain_code,
    std::int32_t object_gain_q15,
    std::int32_t presentation_gain_q23) noexcept {
    if (gain_code == 0U || gain_code > kScaleCoefficientTable.size()) {
        return 0;
    }
    const std::uint32_t wrapped_product =
        static_cast<std::uint32_t>(object_gain_q15)
            * static_cast<std::uint32_t>(
                kScaleCoefficientTable[gain_code - 1U])
        + 0x4000U;
    const std::uint32_t object_point_gain =
        wrapped_product >> 15U;
    return static_cast<std::int32_t>(
        (static_cast<std::int64_t>(presentation_gain_q23)
             * object_point_gain
         + 0x4000LL)
        >> 15U);
}

std::int32_t decode_object_source_gain_q23(
    std::uint8_t object_gain_code,
    std::uint8_t object_gain_exponent,
    std::uint8_t point_gain_code,
    std::int32_t presentation_gain_q23) noexcept {
    if (object_gain_code == 0U
        || object_gain_code > kScaleCoefficientTable.size()
        || object_gain_exponent > 3U) {
        return 0;
    }
    const std::int32_t object_gain_q15 =
        kScaleCoefficientTable[object_gain_code - 1U]
        << object_gain_exponent;
    return decode_object_point_gain_q23(
        point_gain_code,
        object_gain_q15,
        presentation_gain_q23);
}

std::int32_t decode_object_destination_gain_q23(
    std::uint8_t gain_code,
    std::int32_t presentation_gain_q23) noexcept {
    if (gain_code > 61U) {
        return 0;
    }
    const auto coefficient = kScaleCoefficientTable[gain_code > 1U ? gain_code - 1U : 0U];
    // 4F9CF samples every fourth F2DA0 entry and rounds in Q15 before PCM mixing.
    return static_cast<std::int32_t>(
        ((static_cast<std::int64_t>(presentation_gain_q23 >> 8U)
             * coefficient
         + 0x4000LL)
        >> 15U) * 256);
}

} // namespace dtsx_decode

#pragma once

#include "dtsx/ace_lfe.hpp"
#include "io/p2_drc_tables.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace dtsx::io {

struct P2DrcPreset final {
    // Q24 input/output dB coordinates, native state +48*preset.
    std::array<std::array<std::int32_t, 2U>, 6U> curve{};
    std::uint32_t point_count = 0U;
    // Fast/slow attack, fast/slow release, attack/release thresholds.
    // Coefficients Q30, thresholds use native Q21/Q30 respectively.
    std::array<std::int32_t, 6U> smoothing{};
};

// Windows 2B060, called with four arguments by 28BF7/28C28/28C59.
inline bool set_p2_drc_curve(P2DrcPreset& preset, std::uint32_t index,
    const std::array<std::uint32_t, 7U>* custom = nullptr) noexcept {
    if (index > 15U) { return false; }
    decltype(preset.curve) curve{};
    std::uint32_t count = 0U;
    if (index < 15U) {
        const auto offset = static_cast<std::size_t>(index) * 13U;
        count = static_cast<std::uint32_t>(detail::kP2DrcDefaultCurve[offset + 12U]);
        for (std::size_t i = 0U; i < count; ++i) {
            curve[i] = {detail::kP2DrcDefaultCurve[offset + i * 2U],
                detail::kP2DrcDefaultCurve[offset + i * 2U + 1U]};
        }
    } else {
        constexpr std::array<std::uint32_t, 7U> limits{7U, 3U, 4U, 3U, 5U, 3U, 6U};
        if (custom == nullptr) { return false; }
        for (std::size_t i = 0U; i < limits.size(); ++i) {
            if ((*custom)[i] >= limits[i]) { return false; }
        }
        const auto down_null = detail::kP2DrcDownwardNullEnd[(*custom)[0U]];
        const auto down_ratio1 = detail::kP2DrcDownwardRatio1[(*custom)[1U]];
        const auto down_ratio2 = detail::kP2DrcDownwardRatio2[(*custom)[2U]];
        const auto down_knee = detail::kP2DrcDownwardKnee[(*custom)[3U]];
        const auto up_null = detail::kP2DrcUpwardNullEnd[(*custom)[4U]];
        const auto up_ratio = detail::kP2DrcUpwardRatio1[(*custom)[5U]];
        const auto up_knee = detail::kP2DrcUpwardKnee[(*custom)[6U]];
        // D1BB0(num,den,31) -> D1A40(1,num,32,den,32).
        const auto inverse = [](std::int32_t ratio) {
            return dtsx::ace_fixed_divide_native(1, 0x1000000, 32, ratio, 32);
        };
        const auto mul = [](std::int32_t gain, std::int32_t value) {
            return static_cast<std::int32_t>(
                (static_cast<std::int64_t>(gain) * value + 0x40000000LL) >> 31);
        };
        const auto up_delta = mul(inverse(up_ratio), -up_knee);
        const auto down_inverse = inverse(down_ratio1);
        curve[0U] = {up_null - 838860800,
            up_null - 838860800 - up_knee - up_delta};
        curve[1U] = {up_knee + up_null, up_null - up_delta};
        curve[2U] = {up_null, up_null};
        curve[3U] = {down_null, down_null};
        if (down_ratio2 == 0 || down_knee == 0) {
            count = 5U;
            curve[4U] = {down_null + 671088640,
                down_null + mul(down_inverse, 671088640)};
        } else {
            count = 6U;
            const auto first_delta = mul(down_inverse, down_knee);
            curve[4U] = {down_null + down_knee, down_null + first_delta};
            curve[5U] = {down_null + 671088640,
                down_null + first_delta + mul(inverse(down_ratio2), 671088640 - down_knee)};
        }
    }
    preset.curve = curve;
    preset.point_count = count;
    return true;
}

// Windows 2B390: selector15 reads six independently bounded6-bit indices.
inline bool set_p2_drc_smoothing(P2DrcPreset& preset, std::uint32_t index,
    const std::array<std::uint32_t, 6U>* custom = nullptr) noexcept {
    if (index > 15U) { return false; }
    if (index < 15U) {
        for (std::size_t i = 0U; i < preset.smoothing.size(); ++i) {
            preset.smoothing[i] = detail::kP2DrcDefaultSmoothing[index * 6U + i];
        }
        return true;
    }
    if (custom == nullptr) { return false; }
    for (auto value : *custom) { if (value >= 64U) { return false; } }
    preset.smoothing = {
        detail::kP2DrcFastAttack[(*custom)[0U]],
        detail::kP2DrcSlowAttack[(*custom)[1U]],
        detail::kP2DrcFastRelease[(*custom)[2U]],
        detail::kP2DrcSlowRelease[(*custom)[3U]],
        detail::kP2DrcAttackThreshold[(*custom)[4U]],
        detail::kP2DrcReleaseThreshold[(*custom)[5U]]};
    return true;
}

// Curve section of Windows 2AC50 (2ADE7..2AEED). Input is the Q24 dB
// level after EMA/log10 and reference-loudness subtraction; output Q23 dB.
// Measurement and EMA are deliberately separate from this transfer curve.
inline bool evaluate_p2_drc_curve(const P2DrcPreset& preset,
    std::int32_t level, std::uint32_t cut_percent, std::uint32_t boost_percent,
    std::int32_t& gain) noexcept {
    if (preset.point_count < 2U || preset.point_count > preset.curve.size()
        || cut_percent > 100U || boost_percent > 100U) { return false; }
    if (level < preset.curve[0U][0U]) { level = preset.curve[0U][0U]; }
    const auto last = preset.point_count - 1U;
    if (level > preset.curve[last][0U]) { level = preset.curve[last][0U]; }
    std::size_t upper = 1U;
    while (upper < last && level > preset.curve[upper][0U]) { ++upper; }
    const auto x0 = preset.curve[upper - 1U][0U];
    const auto y0 = preset.curve[upper - 1U][1U];
    const auto x1 = preset.curve[upper][0U];
    const auto y1 = preset.curve[upper][1U];
    auto mapped = level;
    const auto near_unity = [](std::int32_t x, std::int32_t y) {
        return static_cast<std::uint32_t>(x - y + 16777) <= 33554U;
    };
    if (!near_unity(x0, y0) || !near_unity(x1, y1)) {
        // D1BB0(y1-y0,x1-x0,24) -> D1A40(8,num,32,den,32).
        const auto slope = dtsx::ace_fixed_divide_native(8, y1 - y0,
            32, x1 - x0, 32);
        mapped = y0 + static_cast<std::int32_t>(
            (static_cast<std::int64_t>(slope) * (level - x0) + 0x800000LL) >> 24);
    }
    const auto delta = mapped - level;
    const auto percent = delta > 0 ? boost_percent : cut_percent;
    const auto scale = static_cast<std::int32_t>(percent * 21474836U);
    auto value = (static_cast<std::int64_t>(delta) * scale + 0x80000000LL) >> 32;
    if (value > 335544320) { value = 335544320; }
    if (value < -335544320) { value = -335544320; }
    gain = static_cast<std::int32_t>(value);
    return true;
}

// Windows D19E0. Split64x32 multiplication preserves the native low-word
// truncation, high-word accumulation and x86 shifts, without host int128.
inline std::int64_t p2_drc_multiply(std::int64_t input,
    std::int32_t coefficient, unsigned binary_point) noexcept {
    if (binary_point > 94U) { return 0; }
    const auto low = static_cast<std::uint64_t>(
        static_cast<std::int64_t>(static_cast<std::uint32_t>(input)) * coefficient);
    const auto high = static_cast<std::uint64_t>((input >> 32) * coefficient)
        + (low >> 32U);
    if (binary_point < 32U) {
        return static_cast<std::int64_t>((high << (32U - binary_point))
            | (static_cast<std::uint64_t>(static_cast<std::uint32_t>(low)) >> binary_point));
    }
    return static_cast<std::int64_t>(high) >> ((binary_point - 32U) & 63U);
}

// D14C0. DRC caller2ADA3 uses outputQ24; APE mix correction usesQ27.
inline std::int32_t p2_drc_log10(std::int32_t input,
    unsigned input_binary_point, unsigned output_binary_point = 24U) noexcept {
    if (input < 0) { return 0; }
    if (input == 0) { return std::numeric_limits<std::int32_t>::min(); }
    unsigned normalization = 0U;
    while (input < 0x40000000) { input *= 2; ++normalization; }
    const auto index = static_cast<std::size_t>((input - 0x40000000) >> 23) * 2U;
    const auto fraction = static_cast<std::int32_t>(
        (static_cast<std::int64_t>(detail::kP2DrcLog2[index + 1U])
            * (input & 0x7FFFFF) + 0x10000000LL) >> 29)
        + detail::kP2DrcLog2[index];
    const auto integer = (31U - normalization - input_binary_point) << (output_binary_point & 31U);
    const auto log2 = static_cast<std::int32_t>(
        static_cast<std::uint32_t>(fraction >> ((31U - output_binary_point) & 31U)) + integer);
    return static_cast<std::int32_t>((static_cast<std::int64_t>(log2)
        * 0x268826A1LL + 0x40000000LL) >> 31);
}

class P2DrcState final {
public:
    std::array<P2DrcPreset, 3U> presets{};

    void reset() noexcept { energy_ = 0; initialized_ = false; }

    // 2B360 initializes the shared EMA once; subsequent metadata updates
    // must not restart it. Input comes from the long-term loudness table.
    void initialize_energy(std::int32_t energy) noexcept {
        if (!initialized_) {
            energy_ = static_cast<std::int64_t>(energy) * 262144;
            initialized_ = true;
        }
    }

    [[nodiscard]] std::int64_t energy() const noexcept { return energy_; }

    // 2B9F0 updates the measured loudness even after EMA initialization;
    // only the second table value is subject to the once-per-reset guard.
    bool update_long_term_loudness(unsigned index,
        std::int32_t& loudness) noexcept {
        if (index >= 64U) { return false; }
        initialize_energy(detail::kP2DrcLongTermLoudness[index * 2U + 1U]);
        loudness = detail::kP2DrcLongTermLoudness[index * 2U];
        return true;
    }

    // Windows 2AC50 seven-argument contract: measured STL and reference
    // loudness, preset, cut/boost percentages. Measurement is upstream.
    bool compute(std::int64_t measured, std::int32_t reference,
        unsigned preset_index, unsigned cut_percent, unsigned boost_percent,
        std::int32_t& gain) noexcept {
        if (preset_index >= presets.size() || cut_percent > 100U
            || boost_percent > 100U) { return false; }
        const auto& preset = presets[preset_index];
        if (preset.point_count < 2U || preset.point_count > preset.curve.size()) {
            return false;
        }
        const auto& smoothing = preset.smoothing;
        const auto attack_threshold = p2_drc_multiply(energy_, smoothing[4U], 21U);
        const auto release_threshold = p2_drc_multiply(energy_, smoothing[5U], 30U);
        auto alpha = smoothing[3U];
        if (measured > attack_threshold) { alpha = smoothing[0U]; }
        else if (measured > energy_) { alpha = smoothing[1U]; }
        else if (measured < release_threshold) { alpha = smoothing[2U]; }
        // D1890 truncates each product separately, then adds the terms.
        const auto current = p2_drc_multiply(measured, 0x40000000 - alpha, 30U);
        const auto previous = p2_drc_multiply(energy_, alpha, 30U);
        energy_ = static_cast<std::int64_t>(static_cast<std::uint64_t>(current)
            + static_cast<std::uint64_t>(previous));
        auto normalized = static_cast<std::uint64_t>(energy_);
        unsigned shifts = 0U;
        while ((normalized & 0xC000000000000000ULL) == 0U && shifts < 63U) {
            normalized <<= 1U; ++shifts;
        }
        const auto log = p2_drc_log10(static_cast<std::int32_t>(
            static_cast<std::uint32_t>(normalized >> 32U) + 1U), shifts + 14U);
        const auto db = static_cast<std::int32_t>(static_cast<std::uint32_t>(log) * 10U);
        const auto neg_reference = static_cast<std::int32_t>(
            0U - static_cast<std::uint32_t>(reference) * 2U);
        auto adjusted = static_cast<std::int64_t>(db) + neg_reference;
        if (adjusted > std::numeric_limits<std::int32_t>::max()) {
            adjusted = std::numeric_limits<std::int32_t>::max();
        }
        if (adjusted < std::numeric_limits<std::int32_t>::min()) {
            adjusted = std::numeric_limits<std::int32_t>::min();
        }
        return evaluate_p2_drc_curve(preset, static_cast<std::int32_t>(adjusted),
            cut_percent, boost_percent, gain);
    }

private:
    std::int64_t energy_ = 0;
    bool initialized_ = false;
};

} // namespace dtsx::io

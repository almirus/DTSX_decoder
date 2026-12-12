#pragma once

#include "io/p2_drc.hpp"
#include <array>
#include <cstddef>
#include <cstdint>

namespace dtsx::io {

class P2StlBiquad final {
public:
    void initialize(const std::int32_t* coefficients) noexcept {
        coefficients_ = coefficients;
        history_ = {};
    }

    // D1690: five products, one64-bit wrapping sum, rounding and arithmetic
    // shift. Output/history wrap to32 bits, without saturating the biquad.
    std::int32_t process(std::int32_t input) noexcept {
        const auto neg = [](std::int32_t value) {
            return static_cast<std::int32_t>(0U - static_cast<std::uint32_t>(value));
        };
        const auto product = [](std::int32_t a, std::int32_t b) {
            return static_cast<std::uint64_t>(static_cast<std::int64_t>(a) * b);
        };
        const auto sum = product(history_[2U], neg(coefficients_[0U]))
            + product(history_[3U], neg(coefficients_[1U]))
            + product(history_[0U], coefficients_[3U])
            + product(input, coefficients_[2U])
            + product(history_[1U], coefficients_[4U]);
        const auto rounding_shift = static_cast<unsigned>(coefficients_[5U] + 27) & 63U;
        const auto shift = static_cast<unsigned>(coefficients_[5U] + 28) & 63U;
        const auto result = static_cast<std::int32_t>(
            static_cast<std::int64_t>(sum + (std::uint64_t{1} << rounding_shift)) >> shift);
        history_ = {input, history_[0U], result, history_[2U]};
        return result;
    }

private:
    const std::int32_t* coefficients_ = nullptr;
    std::array<std::int32_t, 4U> history_{};
};

// 2B920 -> A7F0/D1690 -> AA40 -> A850. Buffers are compact physical
// speaker order; the input is native renderer PCM (decoder24-bit <<6).
class P2StlMeasure final {
public:
    bool initialize(std::uint32_t sample_rate, bool alternate_filter,
        std::uint32_t physical_mask) noexcept {
        if (!set_filter_configuration(sample_rate, alternate_filter)) { return false; }
        return set_channel_weights(physical_mask);
    }

    // AB70 (SetCoeffs): stream parameter changes restart the biquads while
    // preserving channel weights. This differs from A8C0 initialization.
    bool set_filter_configuration(std::uint32_t sample_rate,
        bool alternate_filter) noexcept {
        std::size_t rate = 0U;
        while (rate < detail::kP2StlRates.size()
            && static_cast<std::uint32_t>(detail::kP2StlRates[rate]) != sample_rate) {
            ++rate;
        }
        if (rate == detail::kP2StlRates.size()) { return false; }
        for (std::size_t i = 0U; i < first_.size(); ++i) {
            first_[i].initialize((alternate_filter ? detail::kP2StlAlternate.data()
                : detail::kP2StlFirst.data()) + rate * 6U);
            second_[i].initialize(detail::kP2StlSecond.data() + rate * 6U);
        }
        initialized_ = true;
        return true;
    }

    // AAA0 changes the compact channel weights without restarting filters.
    bool set_channel_weights(std::uint32_t physical_mask) noexcept {
        std::array<std::int32_t, 12U> weights{};
        std::size_t channels = 0U;
        for (unsigned bit = 0U; bit < 32U; ++bit) {
            if ((physical_mask & (std::uint32_t{1} << bit)) != 0U) {
                if (channels == weights.size()) { return false; }
                weights[channels++] = detail::kP2StlWeights[bit];
            }
        }
        // AAA0: mask zero restores unity weights for all12 compact slots.
        if (physical_mask == 0U) { weights.fill(0x40000000); }
        weights_ = weights;
        return true;
    }

    bool measure(const std::int32_t* const* pcm, std::size_t channels,
        std::size_t samples, unsigned mode, std::int64_t& energy) noexcept {
        if (!initialized_ || channels > first_.size() || mode > 2U
            || (channels != 0U && pcm == nullptr)) { return false; }
        for (std::size_t i = 0U; i < channels; ++i) {
            if (pcm[i] == nullptr) { return false; }
        }
        std::uint64_t total = 0U;
        for (std::size_t channel = 0U; channel < channels; ++channel) {
            std::uint64_t power = 0U;
            for (std::size_t sample = 0U; sample < samples; ++sample) {
                auto value = pcm[channel][sample];
                if (mode != 2U) {
                    value = first_[channel].process(value);
                    if (mode == 0U) { value = second_[channel].process(value); }
                }
                power += (static_cast<std::int64_t>(value) * value + 0x800LL) >> 12;
            }
            total += static_cast<std::uint64_t>(p2_drc_multiply(
                static_cast<std::int64_t>(power), weights_[channel], 30U));
        }
        // A850 resets the block power accumulator after publishing it.
        energy = p2_drc_multiply(static_cast<std::int64_t>(total) >> 8,
            0x6D2BF300, 31U);
        if (mode != 2U) { energy = p2_drc_multiply(energy, 0x50615F80, 29U); }
        return true;
    }

private:
    std::array<P2StlBiquad, 12U> first_{};
    std::array<P2StlBiquad, 12U> second_{};
    std::array<std::int32_t, 12U> weights_{};
    bool initialized_ = false;
};

} // namespace dtsx::io

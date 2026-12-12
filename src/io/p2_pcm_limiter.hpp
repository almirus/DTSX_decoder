#pragma once

#include "dtsx/ace_lfe.hpp"
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace dtsx::io {

// Windows 2BA50 / x86 sub_10029D40, default P2 limiter mode 0.
// PCM and peak envelopes are integer; coefficients are Q22. Each channel
// retains its own 32-sample envelope, moving sum and lookahead PCM history.
class P2PcmLimiter final {
public:
    static constexpr std::size_t lookahead_samples = 32U;
    static constexpr std::size_t block_samples = 256U;

    P2PcmLimiter() noexcept { reset(); }

    void reset() noexcept {
        history_ = {};
        envelope_ = {};
        previous_peak_ = 0;
        envelope_sum_ = 0;
        // C540: default output level Q22 0x400000. D1BB0 requests Q22
        // division through D1A40(32-22, numerator, 32, denominator, 32).
        const auto level = divide(0x2000000, 0x400000);
        ceiling_ = level >> 3;
        lower_ = static_cast<std::int32_t>((std::int64_t{3565162} * level) >> 25);
        upper_ = static_cast<std::int32_t>((std::int64_t{3984587} * level) >> 25);
    }

    // Exactly one native 256-sample PCM block. gains describes the applied
    // amplitude change after lookahead, for waveform diagnostics only.
    void process(std::int64_t* pcm, double* gains = nullptr,
        const std::array<std::int32_t, 8U>* linked_peaks = nullptr) noexcept {
        std::array<std::int32_t, block_samples> input{};
        std::array<std::int32_t, block_samples> delayed{};
        for (std::size_t i = 0; i < block_samples; ++i) {
            input[i] = static_cast<std::int32_t>((std::clamp)(pcm[i],
                std::int64_t{INT32_MIN}, std::int64_t{INT32_MAX}));
            delayed[i] = i < lookahead_samples ? history_[i] : input[i - lookahead_samples];
        }
        // BA50 BBB0..BC4E: neighboring 32-sample maxima, divided by two.
        std::array<std::int32_t, 8U> peaks{};
        auto previous = previous_peak_;
        for (std::size_t block = 0; block < peaks.size(); ++block) {
            std::int32_t peak = 0;
            for (std::size_t i = 0; i < lookahead_samples; ++i) {
                const auto value = input[block * lookahead_samples + i];
                const auto magnitude = value == INT32_MIN ? INT32_MAX
                    : value < 0 ? -value : value;
                peak = (std::max)(peak, magnitude);
            }
            peaks[block] = (std::max)(previous, peak) >> 1;
            previous = peak;
        }
        previous_peak_ = previous;
        if (linked_peaks != nullptr) peaks = *linked_peaks;
        for (std::size_t i = 0; i < block_samples; ++i) {
            const auto slot = i % lookahead_samples;
            const auto previous_envelope = envelope_[(slot + 31U) % lookahead_samples];
            const auto peak = peaks[i / lookahead_samples];
            std::int32_t coefficient = 788796;
            if (peak <= 2 * previous_envelope
                && peak <= (std::max)(lower_, previous_envelope)) {
                coefficient = peak > ((std::int64_t{5930745} * previous_envelope) >> 22)
                    ? 1747 : 874;
            }
            // Native truncates each product separately, without rounding.
            const auto updated = static_cast<std::int32_t>(
                ((std::int64_t{0x400000 - coefficient} * previous_envelope) >> 22)
                + ((std::int64_t{coefficient} * peak) >> 22));
            envelope_sum_ += updated - envelope_[slot];
            envelope_[slot] = updated;
            const auto mean = (std::max)(std::int32_t{1},
                static_cast<std::int32_t>(envelope_sum_ >> 5));
            std::int64_t sample = delayed[i];
            if (mean > lower_) {
                auto target = (lower_ + mean) >> 1;
                if (target > upper_) { target = (target + upper_) >> 1; }
                if (target < mean) {
                    const auto gain = divide((std::min)(target, ceiling_) >> 1, mean);
                    sample = (sample * gain) >> 21;
                }
            }
            const auto limit = std::int64_t{2} * ceiling_ - 1;
            pcm[i] = (std::clamp)(sample, -limit, limit);
            if (gains != nullptr) {
                gains[i] = delayed[i] == 0 ? 1.0
                    : static_cast<double>(pcm[i]) / delayed[i];
            }
        }
        // Native retains the current tail BEFORE output clip. Samples i>=32
        // modify input[i-32]; the last 32 inputs have not yet received gain.
        std::copy_n(input.end() - lookahead_samples, lookahead_samples, history_.begin());
    }

private:
    static std::int32_t divide(std::int32_t numerator, std::int32_t denominator) noexcept {
        return dtsx::ace_fixed_divide_native(10, numerator, 32, denominator, 32);
    }
    std::array<std::int32_t, lookahead_samples> history_{};
    std::array<std::int32_t, lookahead_samples> envelope_{};
    std::int32_t previous_peak_ = 0;
    std::int64_t envelope_sum_ = 0;
    std::int32_t ceiling_ = 0;
    std::int32_t lower_ = 0;
    std::int32_t upper_ = 0;
};

// BF50 / x86sub_1002A2C0: one envelope is driven by the maximum of all
// channels in a group. Histories remain per-channel. The envelope arithmetic
// and final clip are identical to BA50, so reuse the verified scalar kernel.
class P2LinkedPcmLimiter final {
public:
    void reset() noexcept {
        previous_peak_ = 0;
        for (auto& channel : channels_) channel.reset();
    }
    bool process(std::int64_t* const* pcm, std::size_t count,
        double* const* gains = nullptr) noexcept {
        if (!pcm || count == 0 || count > channels_.size()) return false;
        for (std::size_t c = 0; c < count; ++c) if (!pcm[c]) return false;
        std::array<std::int32_t, 8> peaks{};
        for (std::size_t block = 0; block < peaks.size(); ++block) {
            std::int32_t peak = 0;
            for (std::size_t c = 0; c < count; ++c)
                for (std::size_t i = 0; i < 32; ++i) {
                    const auto value = static_cast<std::int32_t>((std::clamp)(
                        pcm[c][block * 32 + i], std::int64_t{INT32_MIN}, std::int64_t{INT32_MAX}));
                    const auto magnitude = value == INT32_MIN ? INT32_MAX : value < 0 ? -value : value;
                    peak = (std::max)(peak, magnitude);
                }
            peaks[block] = (std::max)(peak, previous_peak_) >> 1;
            previous_peak_ = peak;
        }
        for (std::size_t c = 0; c < count; ++c)
            channels_[c].process(pcm[c], gains ? gains[c] : nullptr, &peaks);
        return true;
    }
private:
    std::array<P2PcmLimiter, 12> channels_{};
    std::int32_t previous_peak_ = 0;
};

} // namespace dtsx::io

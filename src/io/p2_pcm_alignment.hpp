#pragma once

#include <array>
#include <cstddef>
#include <utility>

namespace dtsx::io {

// Windows P2 output timing, after ACE synthesis and PCM domain conversion.
// 286C0 fills the current256-sample bank, which STL measures. 27E32 gains
// the previous bank; 27E49 calls241D0 and publishes it. Mode0 calls BA50:
// C540 initializes its 32-sample history, BE30/BE90 prepend that history,
// and BEC0 retains the current tail. Initialization clears both histories.
// P2PcmLimiter owns limiter dynamics when process_previous_block is used.
// process retains the timing-only composition for stage fixtures.
template <typename Sample>
class P2PcmAlignment final {
public:
    static constexpr std::size_t block_samples = 256U;
    static constexpr std::size_t lookahead_samples = 32U;

    void reset() noexcept {
        previous_block_ = {};
        lookahead_ = {};
        block_position_ = 0U;
        lookahead_position_ = 0U;
    }

    Sample process(Sample current) noexcept {
        return process_lookahead(process_previous_block(current));
    }

    Sample process_previous_block(Sample current) noexcept {
        std::swap(current, previous_block_[block_position_]);
        block_position_ = (block_position_ + 1U) % block_samples;
        return current;
    }

    Sample process_lookahead(Sample current) noexcept {
        std::swap(current, lookahead_[lookahead_position_]);
        lookahead_position_ = (lookahead_position_ + 1U) % lookahead_samples;
        return current;
    }

private:
    std::array<Sample, block_samples> previous_block_{};
    std::array<Sample, lookahead_samples> lookahead_{};
    std::size_t block_position_ = 0U;
    std::size_t lookahead_position_ = 0U;
};

} // namespace dtsx::io

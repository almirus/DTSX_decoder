#pragma once

#include <cstdint>
#include <vector>

namespace dtsx {

// ETSI TS 103 491 §9.10.8.3.1. State is carried between ACE frames.
[[nodiscard]] float ace_deemphasis_channel(
    std::vector<float>& samples,
    float previous) noexcept;

// Native DTSAceDeEmphasis_FilterProcess fixed-point recurrence. `coefficient`
// is Q31. Input is signed Q28; the doubled recurrence emits signed Q29
// and carries Q29 history. This is why the final shift changes from3 to2.
[[nodiscard]] std::int32_t ace_deemphasis_channel_q31(
    std::vector<std::int32_t>& samples,
    std::int32_t previous,
    std::int32_t coefficient) noexcept;

// Final native ACE PCM shift/saturation after LTS and optional de-emphasis.
// Windows CAA70 uses shift=2 for Q29 after de-emphasis, otherwise3 for Q28.
void ace_finalize_pcm_q28(
    std::vector<std::int32_t>& samples,
    bool deemphasis_applied) noexcept;

} // namespace dtsx

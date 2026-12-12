#pragma once

#include "dtsx/ace_spectral_i32.hpp"
#include "dtsx/ace_vq.hpp"

#include <algorithm>
#include <vector>

namespace dtsx {

// Windows C58E0 for the SHF interval [-2^27,2^27]. The updated seed is
// zero-extended for the64-bit range multiply, then rounded by+2^31 >>32.
inline std::int32_t ace_shf_random_windows_i32(std::uint32_t& seed) noexcept {
    seed = seed * 0x3557EE19U + 0x6D2BD856U;
    const auto offset = (static_cast<std::uint64_t>(seed) * 0x10000000U + 0x80000000ULL) >> 32U;
    return static_cast<std::int32_t>(offset) - 0x8000000;
}

// Windows CB6D0 SpectralHoleFill partition. Nonzero pulses preserve data;
// disabled zero-pulse partitions clear it. Enabled partitions copy a source
// containing ANY nonzero word, otherwise generate one PRNG word per sample.
// Rounded square-high terms accumulate with wrap32, D1C80 point22 and
// D1A40(6,target,3,root+1,10) normalize by individually rounded >>24.
// Source must be a real integer SHF slice; float projection is not accepted.
inline bool ace_spectral_hole_fill_windows_i32(std::vector<std::int32_t>& data,
                                              const std::vector<std::int32_t>* source,
                                              const unsigned pulses,
                                              const bool enabled,
                                              const std::int32_t target,
                                              std::uint32_t& seed) noexcept {
    if (data.size() > 1024U) return false;
    if (pulses != 0U || data.empty()) return true;
    if (!enabled) {
        std::fill(data.begin(), data.end(), 0);
        return true;
    }
    if (source != nullptr && source->size() != data.size()) return false;
    if (source != nullptr && std::any_of(source->begin(), source->end(), [](const std::int32_t value) { return value != 0; })) {
        data = *source;
    } else {
        for (auto& value : data) value = ace_shf_random_windows_i32(seed);
    }
    std::uint32_t energy = 0U;
    for (const auto value : data) {
        energy += static_cast<std::uint32_t>((static_cast<std::int64_t>(value) * value + 0x80000000LL) >> 32U);
    }
    const auto root = ace_sqrt_windows_i32(static_cast<std::int32_t>(energy), 22U);
    const auto gain = ace_divide_windows_i32(6, target, 3, static_cast<std::int32_t>(root + 1U), 10);
    for (auto& value : data) value = static_cast<std::int32_t>((static_cast<std::int64_t>(value) * gain + 0x800000LL) >> 24U);
    return true;
}

// Apply the partition kernel to an internally decoded VQ band in its coded
// leaf order, preserving PRNG chronology and per-child beta endpoint flags.
// Input plane is the assembled/smoothed integer VQ band. The caller supplies
// the integer PrepareSrc slice explicitly; no native or float state is read.
inline bool ace_apply_shf_vq_windows_i32(std::vector<std::int32_t>& spectrum,
                                        const AceVqPayloadResult& payload,
                                        const std::vector<std::int32_t>* source,
                                        const bool enabled,
                                        std::uint32_t& seed) noexcept {
    if (spectrum.empty() || spectrum.size() > 1024U
        || (source != nullptr && source->size() != spectrum.size())) return false;
    std::vector<bool> covered(spectrum.size(), false);
    for (const auto& leaf : payload.leaves) {
        if (leaf.components == 0U || leaf.component_offset > spectrum.size()
            || leaf.components > spectrum.size() - leaf.component_offset) return false;
        for (std::size_t i = leaf.component_offset; i < leaf.component_offset + leaf.components; ++i) {
            if (covered[i]) return false;
            covered[i] = true;
        }
    }
    if (!std::all_of(covered.begin(),covered.end(),[](const bool value){return value;})) return false;
    auto working = spectrum;
    auto next_seed = seed;
    for (const auto& leaf : payload.leaves) {
        const auto begin = static_cast<std::ptrdiff_t>(leaf.component_offset);
        const auto end = begin + static_cast<std::ptrdiff_t>(leaf.components);
        std::vector<std::int32_t> partition(working.begin()+begin,working.begin()+end), previous;
        if (source != nullptr) previous.assign(source->begin()+begin,source->begin()+end);
        if (!ace_spectral_hole_fill_windows_i32(partition,source != nullptr ? &previous : nullptr,
                leaf.pulses,enabled && leaf.hole_fill_enabled,leaf.gain_q29,next_seed)) return false;
        std::copy(partition.begin(),partition.end(),working.begin()+begin);
    }
    spectrum = std::move(working);
    seed = next_seed;
    return true;
}

} // namespace dtsx

#pragma once
#include "dtsx/ace_spectral_i32.hpp"

namespace dtsx::io {
struct P2ObjectInteractionLimits final {
    std::uint32_t boost=0,attenuation=0;
    bool alternate_present=false;
    std::uint32_t alternate_boost=0,alternate_attenuation=0;
};
struct P2ObjectInteractionState final {
    struct Gain final {std::uint32_t id=0,value=0x800000;};
    bool global=false;
    std::uint32_t global_gain=0x800000;
    std::vector<std::uint32_t> bound_objects;
    std::vector<Gain> gains;
};

namespace p2_object_interaction_detail {
// D1610 with Q23 input/output, preserving normalization and x86 pow2 rounding.
inline std::int32_t exp(std::int32_t value) noexcept {
    if(!value)return 0x800000;
    auto negative=value<0?static_cast<std::int64_t>(value):-static_cast<std::int64_t>(value);
    unsigned q=23;
    while(negative>-0x10000000LL&&q<31){negative*=2;value=static_cast<std::int32_t>(static_cast<std::uint32_t>(value)<<1);++q;}
    const auto shift=(std::max)(29U,q);
    const auto logarithm=static_cast<std::int32_t>((static_cast<std::int64_t>(value)*0x6a4d3c26+0x10000000LL)>>shift);
    return dtsx::ace_pow2_windows_i32(logarithm,q-shift+29,23);
}
}

// 4B170. Alternate limits can only tighten the base interval. The native
// clamp compares unsigned words, including large caller-supplied gains.
[[nodiscard]] inline std::uint32_t p2_clamp_object_interaction_gain(const P2ObjectInteractionLimits& limits,
    bool alternate,std::uint32_t gain_q23) noexcept {
    const auto boost=alternate&&limits.alternate_present?(std::min)(limits.boost,limits.alternate_boost):limits.boost;
    const auto attenuation=alternate&&limits.alternate_present?(std::min)(limits.attenuation,limits.alternate_attenuation):limits.attenuation;
    const auto exponent=[](std::uint32_t value){
        return value*0x66666U+static_cast<std::uint32_t>((static_cast<std::uint64_t>(value)*0x340000U+0x400000U)>>23);
    };
    const auto minimum=attenuation?static_cast<std::uint32_t>(p2_object_interaction_detail::exp(static_cast<std::int32_t>(0U-exponent(attenuation)))):0x800000U;
    const auto maximum=boost?static_cast<std::uint32_t>(p2_object_interaction_detail::exp(static_cast<std::int32_t>(exponent(boost)))):0x800000U;
    return (std::min)((std::max)(gain_q23,minimum),maximum);
}

// 4FA1B..4FB10: a per-object gain is eligible only when its object is bound.
[[nodiscard]] inline std::uint32_t p2_resolve_object_interaction_gain(const P2ObjectInteractionLimits& limits,
    const P2ObjectInteractionState& state,std::uint32_t id,unsigned object_type) noexcept {
    std::uint32_t gain=0x800000;
    const bool alternate=state.global&&object_type==2;
    if(alternate)gain=state.global_gain;
    else if(!state.global&&std::find(state.bound_objects.begin(),state.bound_objects.end(),id)!=state.bound_objects.end())
        for(const auto& value:state.gains)if(value.id==id){gain=value.value;break;}
    return p2_clamp_object_interaction_gain(limits,alternate,gain);
}
} // namespace dtsx::io

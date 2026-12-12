#pragma once

#include "io/p2_upmix_steering.hpp"

namespace dtsx::io {

// The upmixer stores each 128-bin complex channel as real[128],imaginary[128].
// Band sizes are the 16-entry partition produced by 63160 (sum 128).
struct P2UpmixMixControls final {
    const std::int32_t* direction;
    const std::int32_t* blend;
    const std::int32_t* diffuse;
};

// Windows6D000/x8679EB0, one type-1 output descriptor. Each product is
// independently rounded at Q29 before wrapping addition, including extremes.
// Output can alias a source channel, as in the native per-bin write order.
inline void p2_upmix_mix_output(const std::int32_t* a,const std::int32_t* b,
    std::int32_t* output,const unsigned* bands,P2UpmixMixControls controls,
    P2UpmixSteeringThresholds thresholds,std::int32_t* gain_a,std::int32_t* gain_b) noexcept {
    using namespace p2_upmix_fft_detail;
    p2_upmix_steer_mix(controls.direction,controls.blend,controls.diffuse,gain_a,gain_b,thresholds,16);
    unsigned bin=0;
    for(unsigned band=0;band<16;++band)for(unsigned j=0;j<bands[band];++j,++bin){
        output[bin]=add(multiply(a[bin],gain_a[band],29),multiply(b[bin],gain_b[band],29));
        output[128+bin]=add(multiply(a[128+bin],gain_a[band],29),multiply(b[128+bin],gain_b[band],29));
    }
}

// Windows6D5E0/x867A130, one residual pair. sine/cosine each have 32 words:
// first 16 for A, next 16 for B. Native updates A before B within each bin;
// preserve that order rather than snapshotting all four source components.
inline void p2_upmix_mix_residual_pair(const std::int32_t* a,const std::int32_t* b,
    std::int32_t* residual_a,std::int32_t* residual_b,const unsigned* bands,
    P2UpmixMixControls controls,std::int32_t first,std::int32_t second,
    std::int32_t* sine,std::int32_t* cosine) noexcept {
    using namespace p2_upmix_fft_detail;
    p2_upmix_steer_dual(controls.direction,controls.blend,controls.diffuse,sine,cosine,first,second,16);
    unsigned bin=0;
    for(unsigned band=0;band<16;++band)for(unsigned j=0;j<bands[band];++j,++bin){
        residual_a[bin]=sub(multiply(residual_a[bin],sine[band],29),multiply(b[bin],cosine[band],29));
        residual_a[128+bin]=sub(multiply(residual_a[128+bin],sine[band],29),multiply(b[128+bin],cosine[band],29));
        residual_b[bin]=sub(multiply(residual_b[bin],sine[16+band],29),multiply(a[bin],cosine[16+band],29));
        residual_b[128+bin]=sub(multiply(residual_b[128+bin],sine[16+band],29),multiply(a[128+bin],cosine[16+band],29));
    }
}

// Windows6A870/x8678560, matrix residual pair. Unlike6D5E0 this uses two
// generalized bases with Q28 levels and Q31 spectral products. Group zero
// can force the half-blend specified by the representation descriptor.
inline void p2_upmix_mix_matrix_residual_pair(const std::int32_t* a,const std::int32_t* b,
    std::int32_t* residual_a,std::int32_t* residual_b,const unsigned* bands,
    P2UpmixMixControls controls,const std::int32_t* level,P2UpmixSteeringThresholds thresholds,
    bool fixed_blend,std::int32_t* sine,std::int32_t* cosine) noexcept {
    using namespace p2_upmix_fft_detail;
    const P2UpmixSteeringInputs input{controls.direction,controls.blend,controls.diffuse,level};
    p2_upmix_steer_general_basis(input,sine,cosine,thresholds.first,thresholds.third,false,fixed_blend,0x20000000,16);
    p2_upmix_steer_general_basis(input,sine+16,cosine+16,thresholds.second,thresholds.fourth,true,fixed_blend,0x20000000,16);
    unsigned bin=0;
    for(unsigned band=0;band<16;++band)for(unsigned j=0;j<bands[band];++j,++bin){
        residual_a[bin]=sub(multiply(residual_a[bin],sine[band],31),multiply(b[bin],cosine[band],31));
        residual_a[128+bin]=sub(multiply(residual_a[128+bin],sine[band],31),multiply(b[128+bin],cosine[band],31));
        residual_b[bin]=sub(multiply(residual_b[bin],sine[16+band],31),multiply(a[bin],cosine[16+band],31));
        residual_b[128+bin]=sub(multiply(residual_b[128+bin],sine[16+band],31),multiply(a[128+bin],cosine[16+band],31));
    }
}

// Residual mixers' final copy-back runs after every pair has been updated.
inline void p2_upmix_copy_residual(const std::int32_t* residual,std::int32_t* output) noexcept {
    std::copy_n(residual,128,output);
    std::copy_n(residual+128,128,output+128);
}

} // namespace dtsx::io

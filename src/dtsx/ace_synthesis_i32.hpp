#pragma once

#include "dtsx/ace_spectral_payload.hpp"
#include "dtsx/ace_waveform_geometry.hpp"
#include "dtsx/ace_thf_i32.hpp"
#include "dtsx/ace_mdct.hpp"
#include "dtsx/ace_lts.hpp"
#include "dtsx/ace_deemphasis.hpp"

namespace dtsx {

// Native channel axis is preserved (Right remains channel1). The storage
// channel count is distinct from the active scalar channel count.
struct AceIntegerSynthesisFrame final {
    unsigned plane_samples = 1024U;
    std::vector<std::int32_t> coefficients;
    AceThfNormMatrixI32 norms{};
    std::array<std::int32_t,22> beta{};
    std::uint32_t seed=0;
};

inline bool ace_prepare_synthesis_i32(const unsigned rate,const unsigned channels,
    const AceStreamPrefix& prefix,const AceSpectralPayload& payload,
    AceIntegerSynthesisFrame& output) noexcept {
    if(channels==0U||channels>2U||prefix.first_effective_channel>=channels||
       prefix.effective_channel_count!=1U||payload.spectra_i32.size()!=prefix.effective_bands)return false;
    AceWaveformGeometry geometry;
    if (!geometry.initialize(rate,prefix.stream_samples,prefix.short_transform?7U:10U)
        || geometry.format!=prefix.stream_format) return false;
    AceIntegerSynthesisFrame next;next.plane_samples=geometry.samples;std::vector<std::int32_t> packed;
    if(!ace_pack_spectral_frame_i32(geometry,payload.spectra_i32,packed))return false;
    next.coefficients.assign(channels*geometry.samples,0);
    std::copy(packed.begin(),packed.end(),next.coefficients.begin()+prefix.first_effective_channel*geometry.samples);
    for(unsigned c=0;c<channels;++c)for(unsigned b=0;b<22U;++b)next.norms[c*22U+b]=payload.linear_norm_q10[c][b];
    next.seed=payload.integer_final_seed;output=std::move(next);return true;
}

inline bool ace_prepare_synthesis_i32(const unsigned rate,const unsigned channels,
    const AceStreamPrefix& prefix,const AceStereoSpectralPayload& payload,
    AceIntegerSynthesisFrame& output) noexcept {
    if(channels!=2U||prefix.first_effective_channel>=channels||prefix.effective_channel_count==0U||
       prefix.effective_channel_count>channels-prefix.first_effective_channel||payload.bands.size()!=prefix.effective_bands)return false;
    AceWaveformGeometry geometry;
    if (!geometry.initialize(rate,prefix.stream_samples,prefix.short_transform?7U:10U)
        || geometry.format!=prefix.stream_format) return false;
    AceIntegerSynthesisFrame next;next.plane_samples=geometry.samples;next.coefficients.assign(2U*geometry.samples,0);
    for(unsigned c=0;c<2U;++c){
        std::vector<std::vector<std::int32_t>> bands;bands.reserve(payload.bands.size());
        for(const auto& band:payload.bands)bands.push_back(c==0U?band.left_spectrum_i32:band.right_spectrum_i32);
        std::vector<std::int32_t> packed;if(!ace_pack_spectral_frame_i32(geometry,bands,packed))return false;
        std::copy(packed.begin(),packed.end(),next.coefficients.begin()+c*geometry.samples);
        for(unsigned b=0;b<22U;++b)next.norms[c*22U+b]=payload.linear_norm_q10[c][b];
    }
    for(unsigned b=0;b<payload.bands.size();++b)next.beta[b]=payload.bands[b].mid_side_ratio.beta_q15;
    next.seed=payload.integer_final_seed;output=std::move(next);return true;
}

// The caller supplies decoded C9920 configuration/control and persistent THF
// history. Frame coefficients and norms originate solely from the own parser.
inline bool ace_apply_synthesis_thf_i32(AceIntegerSynthesisFrame& frame,
    AceThfIntegerHistory& history,AceThfIntegerControl control) noexcept {
    control.beta=frame.beta;
    return ace_thf_process_windows_i32(history,frame.seed,frame.coefficients,frame.norms,control);
}

struct AceIntegerPcmHistory final {
    AceThfIntegerHistory thf;
    AceMdctHistoryBank mdct;
    std::array<AceLtsHistory,2> lts{};
    std::array<std::int32_t,2> deemphasis{};
    unsigned channels=0U;
    std::size_t previous_transform=1024U;
    // C5197/C51A2 initialize both applied/queued flags to1.
    bool pending_deemphasis=true;

    bool reset(const unsigned count) noexcept {
        if(count==0U||count>2U)return false;
        if(!thf.initialize(count))return false;
        mdct.reset(count);lts={};deemphasis.fill(0);
        channels=count;previous_transform=1024U;pending_deemphasis=true;return true;
    }
};

// CA9A7..CAAA8: delayed MDCT, queued LTS controls, delayed de-emphasis,
// then saturating shift3 (Q28) or shift2 (Q29). The full1024 plane must be
// retained for synthesis/history even when the caller exports fewer samples.
inline bool ace_synthesize_pcm_i32(AceIntegerPcmHistory& history,
    AceIntegerSynthesisFrame& frame,const AceThfIntegerControl& control,
    const bool lts_enabled,const unsigned lag,const unsigned filter,
    const bool incoming_deemphasis,const std::int32_t deemphasis_coefficient,
    std::vector<std::vector<std::int32_t>>& pcm) noexcept {
    if(frame.plane_samples!=1024U||frame.coefficients.size()!=control.channels*1024U||
       history.channels!=control.channels||history.channels==0U||history.channels>2U||
       (control.exponent!=7U&&control.exponent!=8U&&control.exponent!=9U&&control.exponent!=10U))return false;
    auto next=history;auto input=frame;std::vector<std::vector<std::int32_t>> output(control.channels);
    if(!ace_apply_synthesis_thf_i32(input,next.thf,control))return false;
    const std::size_t size=std::size_t{1}<<control.exponent;
    const bool apply_deemphasis=next.pending_deemphasis;
    for(unsigned c=0;c<control.channels;++c){
        auto& samples=output[c];samples.assign(input.coefficients.begin()+c*1024U,input.coefficients.begin()+(c+1U)*1024U);
        if(!ace_mdct_inverse_frame_q28(next.mdct,c,samples,size,next.previous_transform)||
           !ace_lts_process_q31(next.lts[c],samples,lts_enabled,lag,filter))return false;
        if(apply_deemphasis)next.deemphasis[c]=ace_deemphasis_channel_q31(samples,next.deemphasis[c],deemphasis_coefficient);
        ace_finalize_pcm_q28(samples,apply_deemphasis);
    }
    next.previous_transform=size;next.mdct.set_transform_size(size);
    next.pending_deemphasis=incoming_deemphasis;
    history=std::move(next);frame=std::move(input);pcm=std::move(output);return true;
}

} // namespace dtsx

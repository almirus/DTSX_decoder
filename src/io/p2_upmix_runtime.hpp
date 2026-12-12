#pragma once
#include "io/p2_upmix_configuration.hpp"
#include "io/p2_upmix_reset.hpp"
#include "io/p2_upmix_mono.hpp"
#include "io/p2_upmix_final_matrix.hpp"
#include "io/p2_upmix_global_energy.hpp"
#include "io/p2_upmix_lfe_delay.hpp"
#include "io/p2_upmix_transport.hpp"
#include "io/p2_upmix_processing.hpp"

namespace dtsx::io {
struct P2UpmixInitializationState final {
    unsigned sample_rate=0;
    P2UpmixStatisticsConfig statistics;
    P2UpmixPcmCorrectionConfig correction;
    std::int32_t correction_scale=0;
    std::array<const std::int32_t*,4> modulation{};
    P2UpmixCoreConfig core;
    unsigned taps=0,position=0;
    unsigned input_lfe_count=0,output_lfe_count=0,configured=0;
};

// Windows3DD90/x8652840. Filterbank allocation capacities precede the default
// configuration and are not the configured input/output channel counts.
// transform_available represents63A70's required transform handle; the own
// runtime always supplies its internal FFT. Keep the native early-error order.
[[nodiscard]] inline int p2_initialize_upmix(P2UpmixInitializationState& state,P2UpmixHistoryState& history,
    unsigned analysis_capacity,unsigned synthesis_capacity,P2UpmixAnalysisHistoryView* analysis,
    P2UpmixFilterbankState* synthesis,bool transform_available=true) noexcept {
    using namespace p2_upmix_filterbank_tables;
    state.modulation={post_first.data(),post_second.data(),pre_first.data(),pre_second.data()};
    if(state.sample_rate!=44100){
        state.sample_rate=44100;
        const auto status=p2_initialize_upmix_statistics(44100,state.statistics);if(status<0)return status;
        (void)p2_initialize_upmix_pcm_correction(44100,state.correction);state.correction_scale=0x40000000;
    }
    const auto count=analysis_capacity==1?2:analysis_capacity;
    for(unsigned i=0;i<count;++i){
        if(!transform_available)return -10006;
        const auto status=p2_initialize_upmix_filterbank(*analysis[i].filter,analysis[i].filter->history);if(status<0)return status;
    }
    for(unsigned i=0;i<synthesis_capacity;++i){
        if(!transform_available)return -10006;
        const auto status=p2_initialize_upmix_filterbank(synthesis[i],synthesis[i].history);if(status<0)return status;
    }
    state.taps=1024;state.position=0;history.mono_cursor=0;history.correction.cursor=0;
    state.configured=0;state.input_lfe_count=state.output_lfe_count=0;
    state.core={0x101F,p2_upmix_main_count(0x101F),0x360DF,0x360DF&~0xE00000U,
        p2_upmix_main_count(0x360DF&~0xE00000U),1,
        static_cast<unsigned>(dtsx::ace_divide_windows_i32(2,63,32,90,32))};
    return p2_reset_upmix(&history,analysis_capacity,synthesis_capacity,state.core.input_count,
        analysis,synthesis,state.configured);
}

// Own fixed-capacity storage for the native13-input/25-output contract. Views
// point into this object, so copying/moving is forbidden. No DLL state or memory
// layout is needed to initialize, configure or reset the runtime.
class P2UpmixRuntime final {
public:
    P2UpmixInitializationState initialization;
    P2UpmixConfigurationState configuration;
    P2UpmixHistoryState history;
    P2UpmixGlobalEnergyWorkspace global_energy;
    P2UpmixProcessingWorkspace processing;
    std::array<std::int32_t,28*256> spectra{};
    std::array<std::array<std::int32_t,128>,2> lfe_input{};
    std::array<std::array<std::int32_t,128>,2> mono_input{};
    std::array<std::int64_t,128> input_energy_bins{};
    unsigned synthesis_bypass_cursor=0;
    std::array<P2UpmixFilterbankState,13> analysis{};
    std::array<P2UpmixFilterbankState,25> synthesis{};
    std::array<std::array<std::int32_t,1024>,13> analysis_history{};
    std::array<std::array<std::int32_t,128>,13> analysis_extra{};
    std::array<std::array<std::int32_t,1024>,25> synthesis_history{};
    std::array<P2UpmixAnalysisHistoryView,13> analysis_views{};
    unsigned analysis_capacity=0,synthesis_capacity=0;

    P2UpmixRuntime() noexcept {
        for(unsigned i=0;i<13;++i){analysis[i].history=analysis_history[i].data();analysis_views[i]={&analysis[i],analysis_extra[i].data()};}
        for(unsigned i=0;i<25;++i)synthesis[i].history=synthesis_history[i].data();
    }
    P2UpmixRuntime(const P2UpmixRuntime&)=delete;
    P2UpmixRuntime& operator=(const P2UpmixRuntime&)=delete;
    [[nodiscard]] int initialize(unsigned inputs,unsigned outputs) noexcept {
        if(inputs>13||outputs>25)return -10012;
        analysis_capacity=inputs;synthesis_capacity=outputs;
        const auto status=p2_initialize_upmix(initialization,history,inputs,outputs,analysis_views.data(),synthesis.data());
        configuration.configured=initialization.configured;
        configuration.lfe.input_count=initialization.input_lfe_count;configuration.lfe.output_count=initialization.output_lfe_count;
        return status;
    }
    [[nodiscard]] int reset() noexcept {
        const auto status=p2_reset_upmix(&history,analysis_capacity,synthesis_capacity,initialization.core.input_count,
            analysis_views.data(),synthesis.data(),configuration.configured);
        initialization.configured=configuration.configured;return status;
    }
    [[nodiscard]] int configure() noexcept {
        const auto status=p2_configure_upmix(initialization.core,configuration);
        initialization.configured=configuration.configured;return status;
    }
    [[nodiscard]] int split_mono(const std::int32_t* input,int samples,std::int32_t* sum,std::int32_t* difference) noexcept {
        return p2_upmix_split_mono(input,samples,initialization.core.input_count,initialization.sample_rate,history,sum,difference);
    }
    [[nodiscard]] int analyze_pcm(const std::int32_t* const* input,std::int32_t* channel_spectra) noexcept {
        const auto mono=initialization.core.input_count==1;
        if(mono){const auto status=split_mono(input[0],128,mono_input[0].data(),mono_input[1].data());if(status<0)return status;}
        return p2_upmix_analyze_pcm(input,mono,mono_input,configuration.analysis,configuration.input_slots.data(),analysis_views.data(),channel_spectra);
    }
    [[nodiscard]] int synthesize_pcm(const std::int32_t* channel_spectra,std::int32_t* const* output) noexcept {
        return p2_upmix_synthesize_pcm(channel_spectra,output,configuration.synthesis,configuration.output_slots.data(),synthesis.data(),synthesis_bypass_cursor);
    }
    void measure_input_energy(const std::int32_t* channel_spectra) noexcept {
        p2_upmix_measure_input_energy(channel_spectra,configuration.input_slots.data(),configuration.routing.inputs.data(),
            configuration.groups[0].masks.input_count,initialization.statistics.band_sizes.data(),input_energy_bins,global_energy.input_bands);
    }
    void finalize_matrix(std::int32_t* channel_spectra,const std::int32_t* secondary_levels) noexcept {
        const auto& first=configuration.groups[0];const auto& last=configuration.groups[configuration.plan.count-1];
        p2_upmix_finalize_matrix(channel_spectra,last.outputs.data(),last.masks.output_count,first.pair_sources.data(),first.residual_pair_count,
            initialization.statistics.band_sizes.data(),secondary_levels,static_cast<std::int32_t>(initialization.core.word6),configuration.normalization_gain);
    }
    void normalize_global_energy(std::int32_t* channel_spectra) noexcept {
        p2_upmix_normalize_global_energy(channel_spectra,configuration.output_slots.data(),configuration.routing.outputs.data(),
            initialization.core.output_count,initialization.statistics,history.global_energy_gain,global_energy);
    }
    void delay_lfe(const std::int32_t* const* input,std::int32_t* const* output) noexcept {
        p2_upmix_delay_lfe(input,output,configuration.lfe,history.time,initialization.taps,initialization.position,lfe_input);
    }
    // Windows3E0D0/x8652B50: one128-sample block, including configuration on
    // first use. Output planes include auxiliaries; preparation clears them
    // before validation and compacts the other planes for synthesis and LFEs.
    [[nodiscard]] int process(const std::int32_t* const* input,std::int32_t* const* output) noexcept {
        std::array<std::int32_t*,30> compact{};
        (void)p2_prepare_upmix_core_output(initialization.core.word2,output,compact.data(),128);
        if(!configuration.configured){
            auto status=p2_validate_upmix_core(&initialization.core);if(status<0)return status;
            status=configure();if(status<0)return status;
        }
        auto status=analyze_pcm(input,spectra.data());if(status<0)return status;
        measure_input_energy(spectra.data());
        for(unsigned g=0;g<configuration.plan.count;++g){
            status=p2_upmix_process_group(spectra.data(),g,initialization.core,configuration,initialization.statistics,history,processing);
            if(status<0)return status;
        }
        if(p2_upmix_matrix_group(configuration.groups[0]))finalize_matrix(spectra.data(),processing.levels[1][0].data());
        normalize_global_energy(spectra.data());
        status=synthesize_pcm(spectra.data(),compact.data());if(status<0)return status;
        if(initialization.core.word5==1&&initialization.core.input_count==2){
            const auto& last=configuration.groups[configuration.plan.count-1];
            for(unsigned o=0;o<initialization.core.output_count;++o)
                p2_upmix_correct_pcm(compact[o],128,last.outputs[o].target,initialization.correction,history.correction);
        }
        delay_lfe(input,compact.data());return 0;
    }
};
} // namespace dtsx::io

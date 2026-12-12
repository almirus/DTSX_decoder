#pragma once
#include "io/p2_upmix_matrix_mixing.hpp"

namespace dtsx::io {
[[nodiscard]] inline bool p2_upmix_surround(unsigned c) noexcept {
    // Windows9F850/x8687610.
    return c==3||c==4||c==5||c==6||c==7||c==8||c==9||c==15||c==16||c==17||c==18||c==19||c==20||c==26||c==27;
}

// Windows6A630/x8678320. first_count/kind are core[4]/core[3]; keep
// these explicit until topology construction gives them a stronger type.
inline void p2_upmix_apply_group_phase(std::int32_t* spectra,unsigned first_count,unsigned first_kind,
    unsigned group,unsigned stage,const unsigned* inputs,unsigned input_count,const unsigned* outputs,unsigned output_count) noexcept {
    if(first_count!=2&&(first_count!=3||first_kind!=7))return;
    if(stage==0){
        if(group==1){
            if(std::find(inputs,inputs+input_count,0U)!=inputs+input_count)p2_upmix_rotate_quarter(spectra,true);
        }else if(group==2){
            for(unsigned i=0;i<input_count;++i){const auto channel=inputs[i];if(!p2_upmix_surround(channel))continue;
                if(p2_upmix_left(channel))p2_upmix_rotate_turns(spectra+256*channel,-0x20000000);
                if(p2_upmix_right(channel))p2_upmix_rotate_turns(spectra+256*channel,0x20000000);
            }
        }
    }else if(stage==1){
        if(group==1){
            for(unsigned i=0;i<output_count;++i)if(outputs[i]==0)p2_upmix_rotate_quarter(spectra,false);
        }else if(group==2){
            for(unsigned i=0;i<output_count;++i){const auto channel=outputs[i];if(!p2_upmix_surround(channel))continue;
                if(p2_upmix_left(channel))p2_upmix_rotate_turns(spectra+256*channel,0x20000000);
                if(p2_upmix_right(channel))p2_upmix_rotate_turns(spectra+256*channel,-0x20000000);
            }
        }
    }
}

struct P2UpmixPcmCorrectionConfig final {
    unsigned delay=0;
    std::int32_t previous_feed=0,current_feed=0,feedback=0;
};
[[nodiscard]] inline int p2_initialize_upmix_pcm_correction(unsigned rate,P2UpmixPcmCorrectionConfig& config) noexcept {
    if(rate==32000)config={8,249907456,249907456,-573926976};
    else if(rate==44100)config={11,191476368,191476368,-690789184};
    else if(rate==48000)config={12,178145232,178145232,-717451328};
    else return -10012;
    return 0;
}
struct P2UpmixPcmCorrectionState final {
    std::array<std::int32_t,14> history{};
    unsigned cursor=0;
    std::int32_t previous_input=0,previous_output=0;
};
// Windows6AF10/x8678910, one output descriptor. Nonzero physical slots
// are untouched. State is shared between calls/channels; caller keeps descriptor
// order. Native permits empty sample counts, including a no-op state transition.
inline void p2_upmix_correct_pcm(std::int32_t* pcm,unsigned count,unsigned slot,
    const P2UpmixPcmCorrectionConfig& config,P2UpmixPcmCorrectionState& state) noexcept {
    using namespace p2_upmix_fft_detail;
    if(slot)return;
    for(unsigned i=0;i<count;++i){
        const auto original=pcm[i],delayed=state.history[state.cursor];
        const auto filtered=sub(add(multiply(state.previous_input,config.current_feed,23),multiply(delayed,config.previous_feed,23)),multiply(state.previous_output,config.feedback,30));
        state.previous_input=delayed;state.previous_output=filtered;
        const auto correction=static_cast<std::int32_t>((854928640LL*filtered+0x2000000000LL)>>32)>>6;
        pcm[i]=multiply(add(pcm[i],correction),2110716288,31);
        state.history[state.cursor++]=original;if(state.cursor>=config.delay)state.cursor=0;
    }
}
} // namespace dtsx::io

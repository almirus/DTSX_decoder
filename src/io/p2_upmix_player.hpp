#pragma once
#include "io/p2_upmix_runtime.hpp"
#include "io/p2_drc.hpp"

namespace dtsx::io {
// Windows62400/x866D660, normalized physical source layouts. The x64 list
// includes both physical surround aliases and removes both LFE distinctions.
[[nodiscard]] inline bool p2_upmix_source_eligible(std::uint32_t source) noexcept {
    constexpr std::array<std::uint32_t,20> supported{0x26,0x27,0x3E,0x3F,0x66,0x67,0x7F,0x1BF,0x626,0x627,
        0x667,0x7A7,0xA03E,0xA03F,0xA1BF,0xA7A7,0x180A03E,0x180A03F,0x180A1BF,0x180A7A7};
    const auto normalized=(source&~0x10000U)|0x20U;
    return std::find(supported.begin(),supported.end(),normalized)!=supported.end();
}
// Windows3CD30/x8651AE0, thin2E190's eligibility check. The actual x64
// target helper5DD40 was inspected: literal mov eax,1;ret. Normalize physical
// surround9/10 to3/4 and require a destination outside the source's main bed.
[[nodiscard]] inline bool p2_upmix_eligible(std::uint32_t source,std::uint32_t target) noexcept {
    if(!p2_upmix_source_eligible(source))return false;
    if(source&0x600U)source=(source&~0x600U)|0x18U;
    if(target&0x600U)target=(target&~0x600U)|0x18U;
    target&=~0x10020U;
    return (source&target)!=target;
}
[[nodiscard]] inline std::int32_t p2_upmix_player_correction() noexcept {
    return -static_cast<std::int32_t>((20LL*p2_drc_log10(23199,15,27)+8)>>4);
}

// Windows2EB00/x862EF70, frame wrapper used by28F30 through2E190. Activity
// masks belong to this interface; the core uses PARMA masks. Input gain is an
// in-place Q15 operation before gather. Output backing and all histories persist.
class P2UpmixPlayer final {
public:
    P2UpmixRuntime runtime;
    P2UpmixPcmFrame output_frame;
    std::int32_t input_gain=0x8000;
    bool skip_input_gain=false,split_auxiliary=false;
    std::array<std::array<std::int32_t,128>,15> input_planes{};
    std::array<std::array<std::int32_t,128>,30> output_planes{};
    std::array<std::array<std::int32_t,256>,32> backing{};
    bool configured=false;
    std::uint32_t source_parma=0,target_parma=0,configured_rate=0;
    unsigned matrix_mode=1,phase_degrees=63;

    P2UpmixPlayer() noexcept {(void)runtime.initialize(13,25);}
    P2UpmixPlayer(const P2UpmixPlayer&)=delete;
    P2UpmixPlayer& operator=(const P2UpmixPlayer&)=delete;

    [[nodiscard]] int process(P2UpmixPcmFrame& input,std::uint32_t target_activity,bool& ready) noexcept {
        ready=false;
        if((target_activity&0x804)==0x804)target_activity&=~4U;
        if(input.sample_rate!=32000&&input.sample_rate!=44100&&input.sample_rate!=48000)return 1;
        const auto source_activity=p2_upmix_activity_mask(input.speaker_mask);
        const auto input_lfe=source_activity&0x1008U,output_lfe=target_activity&0x1008U;
        if(input_lfe&&output_lfe&&input_lfe!=output_lfe)target_activity=(target_activity&~output_lfe)|input_lfe;
        const auto source_main=source_activity&~0x1008U,target_main=target_activity&~0x1008U;
        if(source_main==target_main)return 1;
        const auto count=[](std::uint32_t mask){unsigned value=0;for(;mask;mask&=mask-1)++value;return value;};
        const auto in_count=count(p2_upmix_physical_mask(source_main)),out_count=count(p2_upmix_physical_mask(target_main));
        if(in_count>13||out_count>28)return 0;
        if(in_count==out_count&&(((source_main&0x800)&&(target_main&4)&&((target_main&~0x804U)|0x800U)==source_main)
            ||((source_main&4)&&(target_main&0x800)&&((target_main&~0x804U)|4U)==source_main)))return 1;
        const auto source=p2_upmix_parma_mask(source_activity),target=p2_upmix_parma_mask(target_activity);
        if(!configured||source_parma!=source||target_parma!=target||configured_rate!=input.sample_rate){
            if(configured){
                if(runtime.initialize(13,25)<0)return 0;
                runtime.spectra.fill(0);runtime.processing={};
            }
            if(runtime.initialization.sample_rate!=input.sample_rate){
                if(p2_initialize_upmix_statistics(input.sample_rate,runtime.initialization.statistics)<0
                    ||p2_initialize_upmix_pcm_correction(input.sample_rate,runtime.initialization.correction)<0)return 0;
                runtime.initialization.sample_rate=input.sample_rate;runtime.initialization.correction_scale=0x40000000;
            }
            const auto clean=target&~0xE00000U;
            auto& core=runtime.initialization.core;
            core.input_mask=source;core.input_count=p2_upmix_main_count(source);core.word2=target;core.output_mask=clean;core.output_count=p2_upmix_main_count(clean);
            auto& lfe=runtime.configuration.lfe;lfe.input_count=!!(source&0x10000000U)+!!(source&0x20000000U);lfe.output_count=!!(clean&0x10000000U)+!!(clean&0x20000000U);
            if(matrix_mode>1||phase_degrees>90)return 0;
            core.word5=matrix_mode;core.word6=static_cast<unsigned>(dtsx::ace_divide_windows_i32(2,phase_degrees,32,90,32));
            runtime.configuration.configured=0;source_parma=source;target_parma=target;configured_rate=input.sample_rate;configured=true;
        }
        // x64 explicitly bounds the frame to256samples before buffer writes.
        if(input.sample_count>256||(input.sample_count&127))return 0;
        output_frame=input;
        if(!skip_input_gain&&input_gain!=0x8000)for(auto* channel:input.channels)if(channel)
            for(unsigned i=0;i<input.sample_count;++i)channel[i]=p2_upmix_fft_detail::multiply(channel[i],input_gain,15);
        std::array<std::int32_t*,15> gathered{};std::array<std::int32_t*,30> rendered{};std::array<std::int32_t*,32> published{};
        for(unsigned c=0;c<15;++c)gathered[c]=input_planes[c].data();
        for(unsigned c=0;c<30;++c)rendered[c]=output_planes[c].data();
        for(unsigned c=0;c<32;++c)published[c]=backing[c].data();
        for(unsigned block=0;block<input.sample_count/128;++block){
            if(p2_upmix_gather_pcm(input,gathered.data(),source_activity,block,128)!=1
                ||runtime.process(gathered.data(),rendered.data())!=0
                ||p2_upmix_scatter_pcm(rendered.data(),published.data(),output_frame,target_activity,block,128)!=1)return 0;
        }
        const auto scale=[&](unsigned source_bit,unsigned target_bit,std::int32_t gain){
            const auto* in=output_frame.channels[source_bit];auto* out=output_frame.channels[target_bit];if(!in||!out)return;
            for(unsigned i=0;i<output_frame.sample_count;++i)out[i]=p2_upmix_fft_detail::multiply(in[i],gain,15);
        };
        if(split_auxiliary){
            if((target_activity&0x10001)==0x10001){scale(0,25,18427);scale(0,0,29205);}
            if((target_activity&0x20002)==0x20002){scale(1,26,16423);scale(1,1,26029);scale(2,27,16423);scale(2,2,26029);}
        }
        ready=true;return 1;
    }
};
} // namespace dtsx::io

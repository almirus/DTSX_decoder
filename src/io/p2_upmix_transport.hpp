#pragma once
#include "io/p2_upmix_configuration.hpp"
#include "io/p2_upmix_reset.hpp"

namespace dtsx::io {
// Analysis consumes each channel's PREVIOUS128 PCM words. Only after processing
// that pair/mono/bypass record are its delayed PCM words replaced. Mono input
// supplies the two already split, scaled spans; other inputs wrap-left-shift3.
inline int p2_upmix_analyze_pcm(const std::int32_t* const* input,bool mono,
    const std::array<std::array<std::int32_t,128>,2>& split,const P2UpmixChannelBatch<13>& batch,
    const std::int32_t* slots,P2UpmixAnalysisHistoryView* channels,std::int32_t* spectra) noexcept {
    const auto retain=[&](unsigned channel){
        auto* extra=channels[channel].extra;
        for(unsigned i=0;i<128;++i)extra[i]=mono?split[channel][i]:static_cast<std::int32_t>(static_cast<std::uint32_t>(input[channel][i])<<3);
    };
    for(unsigned p=0;p<batch.pair_count;++p){
        const auto a=batch.pairs[p][0],b=batch.pairs[p][1];auto* left=spectra+256*slots[a];auto* right=spectra+256*slots[b];
        const auto status=p2_upmix_analyze_pair(*channels[a].filter,*channels[b].filter,channels[a].extra,channels[b].extra,
            left,left+128,right,right+128);if(status<0)return status;
        retain(a);retain(b);
    }
    for(unsigned p=0;p<batch.mono_count;++p){
        const auto a=batch.mono[p];auto* target=spectra+256*slots[a];
        const auto status=p2_upmix_analyze_mono(*channels[a].filter,channels[a].extra,target,target+128);if(status<0)return status;
        retain(a);
    }
    for(unsigned p=0;p<batch.bypass_count;++p){
        const auto a=batch.bypass[p];auto* target=spectra+256*slots[a];
        std::copy_n(channels[a].extra,128,target);std::fill_n(target+128,128,0);retain(a);
    }
    return 0;
}

// Synthesis follows pair, mono, then bypass order. Bypassed channels use896 of
// their1024 history words and emit arithmetic>>3; their shared cursor advances
// even if no bypass record is present. This cursor is distinct from LFE80F4.
inline int p2_upmix_synthesize_pcm(const std::int32_t* spectra,std::int32_t* const* output,
    const P2UpmixChannelBatch<25>& batch,const std::int32_t* slots,P2UpmixFilterbankState* channels,unsigned& cursor) noexcept {
    for(unsigned p=0;p<batch.pair_count;++p){
        const auto a=batch.pairs[p][0],b=batch.pairs[p][1];const auto* left=spectra+256*slots[a];const auto* right=spectra+256*slots[b];
        const auto status=p2_upmix_synthesize_pair(channels[a],channels[b],left,left+128,right,right+128,output[a],output[b]);if(status<0)return status;
    }
    for(unsigned p=0;p<batch.mono_count;++p){
        const auto a=batch.mono[p];const auto* source=spectra+256*slots[a];
        const auto status=p2_upmix_synthesize_mono(channels[a],source,source+128,output[a]);if(status<0)return status;
    }
    for(unsigned p=0;p<batch.bypass_count;++p){
        const auto a=batch.bypass[p];const auto* source=spectra+256*slots[a];auto* delay=channels[a].history+cursor;
        for(unsigned i=0;i<128;++i){output[a][i]=delay[i]>>3;delay[i]=source[i];}
    }
    cursor+=128;if(cursor>=896)cursor=0;return 0;
}
} // namespace dtsx::io

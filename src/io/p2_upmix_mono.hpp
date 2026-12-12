#pragma once
#include "io/p2_upmix_reset.hpp"

namespace dtsx::io {
// Windows67020/x86760A0, before the analysis bank for a single input channel.
// Outputs are the sum/difference of input and its rate-dependent delay. Native
// integer additions wrap before the Q28 product; the histories are shared with
// 3D220 reset. The caller supplies separate output spans of sample_count words.
[[nodiscard]] inline int p2_upmix_split_mono(const std::int32_t* input,int sample_count,
    unsigned input_count,unsigned rate,P2UpmixHistoryState& state,
    std::int32_t* sum,std::int32_t* difference) noexcept {
    if(input_count!=1)return -10012;
    const unsigned delay=rate==32000?90:rate==44100?123:rate==48000?134:0;
    using namespace p2_upmix_fft_detail;
    for(int i=0;i<sample_count;++i){
        const auto current=input[i],previous=state.mono_delay[state.mono_cursor];
        state.mono_delay[state.mono_cursor]=current;
        if(++state.mono_cursor>=delay)state.mono_cursor=0;
        sum[i]=multiply(1520301952,add(previous,current),28);
        difference[i]=multiply(1520301952,sub(current,previous),28);
    }
    return 0;
}
} // namespace dtsx::io

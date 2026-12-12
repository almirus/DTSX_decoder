#pragma once
#include "io/p2_upmix_configuration.hpp"
#include <algorithm>

namespace dtsx::io {
// Inlined3E0D0 tail4245B..429E1. Compact matched-input ordinals are consumed
// in their stored order, then missing LFEs feed zeros. Gather precedes every
// output write, including aliased PCM planes. The shared cursor advances even
// when there are no output LFEs; reset3D220 preserves it.
inline void p2_upmix_delay_lfe(const std::int32_t* const* input,std::int32_t* const* output,
    const P2UpmixLfeConfiguration& config,std::array<std::array<std::int32_t,1024>,2>& delay,
    unsigned taps,unsigned& cursor,std::array<std::array<std::int32_t,128>,2>& scratch) noexcept {
    for(unsigned c=0;c<config.matched_count;++c)std::copy_n(input[config.matched_inputs[c]],128,scratch[c].data());
    for(unsigned c=config.matched_count;c<config.output_count;++c)scratch[c].fill(0);
    for(unsigned i=0;i<128;++i){
        for(unsigned c=0;c<config.output_count;++c){
            output[config.output_ordinals[c]][i]=delay[c][cursor];delay[c][cursor]=scratch[c][i];
        }
        if(++cursor>=taps)cursor=0;
    }
}
} // namespace dtsx::io

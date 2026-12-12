#pragma once

#include "dtsx/ace_spectral_i32.hpp"
#include <algorithm>

namespace dtsx {

// Literal CC6F0/CC920 two-plane scheduler, including input==scratch and
// caller-supplied output/scratch tails when a geometry stage is rejected.
inline bool ace_hadamard_planes_windows_i32(
    const std::vector<std::int32_t>& input, std::vector<std::int32_t>& output,
    std::vector<std::int32_t>& scratch, const std::int32_t mode,
    const unsigned start_div, const unsigned frequencies, const unsigned times,
    const bool buffer_path, unsigned& output_frequencies, unsigned& output_times) noexcept {
    if(input.size()>1024U||input.size()!=output.size()||input.size()!=scratch.size()
        ||&output==&scratch||&input==&output||mode < -10||mode>10
        ||static_cast<std::size_t>(frequencies)*times>input.size())return false;
    auto dim_freq=frequencies,dim_time=times,origin=start_div;
    const std::vector<std::int32_t>* live=&input;
    std::int32_t scale=0x8000000;
    const auto stages=static_cast<unsigned>(mode<0?-mode:mode);
    for(unsigned stage=0;stage<stages;++stage){
        const bool odd=(stage&1U)!=0U;
        bool processed;
        if(odd)processed=ace_haar_stage_i32(output,scratch,mode>0,origin,
            output_frequencies,output_times,dim_freq,dim_time,true);
        else processed=ace_haar_stage_i32(stage==0U?input:scratch,output,mode>0,origin,
            dim_freq,dim_time,output_frequencies,output_times,true);
        if(processed){
            live=odd?&scratch:&output;
            origin=mode>0?origin*2U:origin/2U;
            scale=static_cast<std::int32_t>((static_cast<std::int64_t>(scale)*0x5A827980LL+0x20000000LL)>>30U);
        }
    }
    if(live!=&output){output_frequencies=dim_freq;output_times=dim_time;}
    const auto active=static_cast<std::size_t>(output_frequencies)*output_times;
    if(active>output.size())return false;
    const auto gain=ace_divide_windows_i32(2,1,32,scale,5);
    for(std::size_t i=0;i<active;++i)output[i]=static_cast<std::int32_t>(
        (static_cast<std::int64_t>((*live)[i])*gain+(buffer_path?0x8000000LL:0x20000000LL))>>(buffer_path?28U:30U));
    return true;
}

// CD160 after CCCE0 succeeds. VQ data is time-major at the effective TF
// block count; transpose into the shared scratch, then CC6F0 with that same
// scratch as both input and workspace. Nondivisible tails retain old scratch.
inline bool ace_forward_tf_band_windows_i32(
    std::vector<std::int32_t>& band, std::vector<std::int32_t>& scratch,
    const unsigned slots, const std::int32_t tf_mode, const unsigned band_start) noexcept {
    if(band.size()>1024U||scratch.size()<band.size()||slots==0U||slots>8U
        ||tf_mode < -10||tf_mode>10)return false;
    const auto count=static_cast<unsigned>(band.size());
    if(tf_mode==0&&(slots==1U||slots==count))return true;
    const unsigned effective_slots=tf_mode>0?slots<<static_cast<unsigned>(tf_mode)
        :tf_mode<0?slots>>static_cast<unsigned>(-tf_mode):slots;
    if(effective_slots==0U)return false;
    const unsigned rows=count/effective_slots;
    auto next=band;auto work=scratch;
    unsigned in=0U;
    for(unsigned column=0;column<effective_slots;++column)
        for(unsigned row=0;row<rows;++row)work[row*effective_slots+column]=band[in++];
    if(tf_mode==0){std::copy_n(work.begin(),count,next.begin());}
    else{
        std::vector<std::int32_t> buffer(work.begin(),work.begin()+count);
        unsigned output_freq=0U,output_time=0U;
        if(!ace_hadamard_planes_windows_i32(buffer,next,buffer,tf_mode,
            band_start/effective_slots,rows,effective_slots,false,output_freq,output_time))return false;
        std::copy(buffer.begin(),buffer.end(),work.begin());
    }
    band=std::move(next);scratch=std::move(work);return true;
}

} // namespace dtsx

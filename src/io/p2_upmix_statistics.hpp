#pragma once

#include "io/p2_upmix_steering.hpp"
#include <array>
#include <limits>

namespace dtsx::io {

struct P2UpmixStatisticsConfig final {
    std::array<std::int32_t,9> smoothing{};
    std::array<unsigned,16> band_sizes{};
};

// Windows42B70/63160, x8653C40/72660. Static128-bin critical-band
// partitions and Q30 temporal coefficients; no floating-point time constants.
[[nodiscard]] inline int p2_initialize_upmix_statistics(unsigned rate,P2UpmixStatisticsConfig& config) noexcept {
    P2UpmixStatisticsConfig next;
    if(rate==32000){
        next.smoothing={503111424,290984064,290984064,78534144,25564224,6429568,290984064,78534144,25564224};
        next.band_sizes={1,1,2,2,2,2,2,2,3,5,6,9,11,14,21,45};
    }else if(rate==44100){
        next.smoothing={395032896,220068480,220068480,57576576,18611200,4669312,220068480,57576576,18611200};
        next.band_sizes={1,1,1,1,1,2,2,2,2,4,5,7,9,12,20,58};
    }else if(rate==48000){
        next.smoothing={369259840,204010944,204010944,53016000,17111168,4290688,204010944,53016000,17111168};
        next.band_sizes={1,1,1,1,1,1,2,2,2,4,5,6,8,12,19,62};
    }else return -10012;
    config=next;return 0;
}

struct P2UpmixPairStatisticsState final {
    // A/B powers and normalized sum/difference powers, each16 bands.
    std::array<std::array<std::int32_t,16>,4> energy{};
    // Adaptive response, balance, angle, coherence, diffuse control histories.
    std::array<std::array<std::int32_t,16>,5> controls{};
};

// Windows3D220/x8651B50 reset. Energy planes start at zero, while the
// temporal controls have distinct literal initial values.
inline void p2_reset_upmix_pair_statistics(P2UpmixPairStatisticsState& state) noexcept {
    state={};
    constexpr std::int32_t initial[]{0x40000000,0x20000000,0x20000000,0x40000000,0};
    for(unsigned i=0;i<5;++i)state.controls[i].fill(initial[i]);
}

struct P2UpmixPairStatisticsResult final {
    std::array<std::array<std::int32_t,128>,4> bins{};
    std::array<std::array<std::int32_t,16>,4> bands{};
    std::array<int,16> shifts{};
};

namespace p2_upmix_statistics_detail {
using namespace p2_upmix_fft_detail;
[[nodiscard]] inline std::int32_t abs_saturated(std::int32_t value) noexcept {
    return value==INT32_MIN ? INT32_MAX : value<0 ? -value : value;
}
[[nodiscard]] inline int headroom(std::int32_t value) noexcept {
    if(!value)return 30;
    unsigned count=0;
    for(auto bits=static_cast<std::uint32_t>(value);!(bits&0x80000000U);bits<<=1)++count;
    return static_cast<int>(count)-2;
}
[[nodiscard]] inline std::int32_t shift(std::int32_t value,int count) noexcept {
    return count<0 ? value>>1 : static_cast<std::int32_t>(static_cast<std::uint32_t>(value)<<count);
}
[[nodiscard]] inline std::int32_t smooth(std::int32_t previous,std::int32_t value,std::int32_t coefficient) noexcept {
    return add(multiply(previous,sub(0x40000000,coefficient),30),multiply(value,coefficient,30));
}
[[nodiscard]] inline std::int32_t saturate(std::int64_t value) noexcept {
    return static_cast<std::int32_t>((std::max)(std::int64_t{INT32_MIN},(std::min)(std::int64_t{INT32_MAX},value)));
}
[[nodiscard]] inline std::int32_t epsilon(int shift,int offset) noexcept {
    const auto power=(std::max)(0,2*shift-offset);
    return static_cast<std::int32_t>(4611686LL>>((62U-static_cast<unsigned>(power))&63U));
}
} // namespace p2_upmix_statistics_detail

// One pair of Windows6DB20/x867A460: normalise spectra per band, derive
// powers/correlation, smooth them and update all five temporal controls.
// Diagnostics expose exactly the scratch planes written by the native stage.
[[nodiscard]] inline int p2_upmix_compute_pair_statistics(P2UpmixPairStatisticsState& state,
    const P2UpmixStatisticsConfig& config,const std::int32_t* ar,const std::int32_t* ai,
    const std::int32_t* br,const std::int32_t* bi,P2UpmixPairStatisticsResult& result) noexcept {
    using namespace p2_upmix_statistics_detail;
    if(!ar||!ai||!br||!bi)return -10006;
    unsigned total=0;for(auto count:config.band_sizes){if(count>128-total)return -10012;total+=count;}
    if(total!=128)return -10012;
    P2UpmixPairStatisticsResult next;
    unsigned bin=0;
    for(unsigned band=0;band<16;++band){
        const auto end=bin+config.band_sizes[band];std::int32_t peak=0;
        for(unsigned i=bin;i<end;++i)
            peak=(std::max)({peak,abs_saturated(ar[i]),abs_saturated(ai[i]),abs_saturated(br[i]),abs_saturated(bi[i])});
        const auto scale=headroom(peak);next.shifts[band]=scale;
        for(unsigned i=bin;i<end;++i){
            const auto a=shift(ar[i],scale),b=shift(ai[i],scale),c=shift(br[i],scale),d=shift(bi[i],scale);
            const auto pa=add(multiply(a,a,31),multiply(b,b,31));
            const auto pb=add(multiply(c,c,31),multiply(d,d,31));
            const auto ra=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(add(pa,1),31));
            const auto rb=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(add(pb,1),31));
            const auto ua=dtsx::ace_divide_windows_i32(3,a,1,ra,1),va=dtsx::ace_divide_windows_i32(3,b,1,ra,1);
            const auto ub=dtsx::ace_divide_windows_i32(3,c,1,rb,1),vb=dtsx::ace_divide_windows_i32(3,d,1,rb,1);
            const auto sum_re=add(ua,ub),sum_im=add(va,vb),dif_re=sub(ua,ub),dif_im=sub(va,vb);
            next.bins[0][i]=pa;next.bins[1][i]=pb;
            next.bins[2][i]=multiply(add(pa,pb),add(multiply(sum_re,sum_re,30),multiply(sum_im,sum_im,30)),30);
            next.bins[3][i]=multiply(add(pa,pb),add(multiply(dif_re,dif_re,30),multiply(dif_im,dif_im,30)),30);
        }
        for(unsigned plane=0;plane<4;++plane){
            std::int64_t sum=0;for(unsigned i=bin;i<end;++i)sum+=next.bins[plane][i];
            next.bands[plane][band]=static_cast<std::int32_t>(sum>>6);
        }
        bin=end;
    }
    constexpr std::int32_t one=0x40000000,half=0x20000000;
    const auto& p=config.smoothing;
    for(unsigned band=0;band<16;++band){
        bool rising=false;for(unsigned plane=0;plane<4;++plane)rising|=next.bands[plane][band]>state.energy[plane][band];
        const auto coefficient=rising?p[0]:p[1];
        for(unsigned plane=0;plane<4;++plane)state.energy[plane][band]=smooth(state.energy[plane][band],next.bands[plane][band],coefficient);
        const auto ea=state.energy[0][band],eb=state.energy[1][band],sum=state.energy[2][band],difference=state.energy[3][band];
        const auto balance=dtsx::ace_divide_windows_i32(2,ea,7,add(add(ea,eb),epsilon(next.shifts[band],6)),7);
        const auto ratio=dtsx::ace_divide_windows_i32(2,sum,9,add(add(sum,difference),epsilon(next.shifts[band],4)),9);
        const auto scaled=saturate((1288490240LL*sub(ratio,89478480)+half)>>30);
        const auto coherence=(std::max)(0,(std::min)(one,scaled));
        const auto x=sub(balance,half),y=sub(coherence,half);
        const auto distance=(std::min)(half,add(multiply(x,x,29),multiply(y,y,29)));
        const auto response=add(distance,distance),old_response=state.controls[0][band];
        std::int32_t attack=0;
        if(response>=966367616)attack=response>old_response?p[2]:p[3];
        else if(response>=751619264)attack=response>old_response?p[3]:p[4];
        else if(response>=0x10000000&&response>old_response)attack=p[4];
        else attack=p[5];
        state.controls[0][band]=smooth(old_response,response,attack);
        const auto root=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(balance,30));
        const auto angle=p2_upmix_acos((std::min)(one,root));
        // Native x64 doubles the Q29 angle before Q31 multiplication.
        const auto angle_control=multiply(add(angle,angle),1367130496,31);
        state.controls[1][band]=smooth(state.controls[1][band],balance,attack);
        state.controls[2][band]=smooth(state.controls[2][band],angle_control,attack);
        state.controls[3][band]=smooth(state.controls[3][band],coherence,attack);
        const auto adjusted=sub(saturate((1288490240LL*state.controls[1][band]+half)>>30),644245120);
        const auto clipped=(std::max)(-half,(std::min)(half,adjusted));
        const auto cy=sub(state.controls[3][band],half);
        const auto spread=(std::min)(half,add(multiply(clipped,clipped,29),multiply(cy,cy,29)));
        const auto diffuse=sub(one,add(spread,spread)),old_diffuse=state.controls[4][band];
        const auto release=diffuse<107374184?(diffuse<old_diffuse?p[6]:p[7])
            :(diffuse<half&&diffuse<old_diffuse?p[7]:p[8]);
        state.controls[4][band]=smooth(old_diffuse,diffuse,release);
    }
    result=next;return 0;
}

} // namespace dtsx::io

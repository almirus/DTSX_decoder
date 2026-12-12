#pragma once

#include "io/p2_upmix_statistics.hpp"

namespace dtsx::io {

struct P2UpmixMatrixStatisticsConfig final {
    P2UpmixStatisticsConfig pair;
    std::array<std::int32_t,3> baseline{};
};
struct P2UpmixMatrixStatisticsState final {
    // Shared between topology groups, indexed by pair, as in F990..FC90.
    std::array<std::array<std::array<std::int32_t,16>,3>,5> controls{};
};
inline void p2_reset_upmix_matrix_statistics(P2UpmixMatrixStatisticsState& state) noexcept {
    for(unsigned p=0;p<5;++p)for(auto& pair:state.controls[p])pair.fill(p==1?0x20000000:0x40000000);
}
struct P2UpmixMatrixStatisticsResult final {
    std::array<std::array<std::int32_t,16>,5> levels{};
    bool writes_secondary=false;
};

// Post-pair part of Windows6B9C0/x8678EB0. Generic6DB20 pair powers and
// histories must advance first even when fixed controls override its outputs.
// The secondary level plane is untouched outside group zero.
inline void p2_upmix_compute_matrix_statistics(P2UpmixMatrixStatisticsState& state,unsigned pair,
    const P2UpmixMatrixStatisticsConfig& config,unsigned group,bool descriptor_fixed,
    std::array<std::array<std::int32_t,16>,4>& controls,P2UpmixMatrixStatisticsResult& result) noexcept {
    using namespace p2_upmix_statistics_detail;
    using namespace p2_upmix_steering_detail;
    const auto& p=config.pair.smoothing;
    result.writes_secondary=group==0;
    if(group==0&&descriptor_fixed){
        constexpr std::int32_t fixed_controls[]{half,half,912680576,0};
        constexpr std::int32_t fixed_levels[]{760150976,half,one,479622848,760150976};
        for(unsigned i=0;i<4;++i)controls[i].fill(fixed_controls[i]);
        for(unsigned i=0;i<5;++i)result.levels[i].fill(fixed_levels[i]);
        return; // Does not update the five matrix histories.
    }
    const auto coefficient=[&](int target,int previous,bool secondary){
        if(secondary){
            if(target<563714432)return p[target<previous?6:7];
            return p[target<751619264&&target<previous?7:8];
        }
        if(target>1020054720)return p[target>previous?6:7];
        return p[target>751619264&&target>previous?7:8];
    };
    for(unsigned b=0;b<16;++b){
        const auto balance=controls[1][b],coherence=controls[2][b];
        for(unsigned side=0;side<2;++side){
            const auto x=sub(balance,half),y=side?sub(half,coherence):sub(coherence,half);
            auto distance=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(add(multiply(x,x,29),multiply(y,y,29)),29));
            const auto angle=p2_upmix_atan2(y,x);
            if(angle<0){
                const auto phase=sub(multiply(-1367130496,angle,31),half);
                const auto magnitude=phase==INT32_MIN?INT32_MAX:phase<0?-phase:phase;
                distance=multiply((std::max)(0,sub(magnitude,0x10000000)),distance,28);
            }
            const auto target=(std::min)(one,add(config.baseline[0],multiply(distance,sub(one,config.baseline[0]),29)));
            auto& previous=state.controls[2+side][pair][b];
            previous=smooth(previous,target,coefficient(target,previous,false));result.levels[2+side][b]=previous;
        }
        const auto adjusted=sub(saturate((1288490240LL*balance+half)>>30),644245120);
        const auto x=(std::max)(-half,(std::min)(half,adjusted)),y=sub(coherence,half);
        const auto distance=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(add(multiply(x,x,29),multiply(y,y,29)),29));
        const auto target=(std::min)(one,add(config.baseline[0],multiply(distance,sub(one,config.baseline[0]),29)));
        auto& previous=state.controls[0][pair][b];
        previous=smooth(previous,target,coefficient(target,previous,false));result.levels[0][b]=previous;
        if(group==0){
            const auto secondary=(std::max)(half,add(config.baseline[1],multiply(distance,sub(half,config.baseline[1]),29)));
            auto& old=state.controls[1][pair][b];
            old=smooth(old,secondary,coefficient(secondary,old,true));result.levels[1][b]=old;
        }
        const auto residual=(std::min)(one,add(config.baseline[2],multiply(sub(half,distance),sub(one,config.baseline[2]),29)));
        auto& old=state.controls[4][pair][b];
        old=smooth(old,residual,coefficient(residual,old,false));result.levels[4][b]=old;
    }
}

} // namespace dtsx::io

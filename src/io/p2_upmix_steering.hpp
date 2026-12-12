#pragma once

#include "io/p2_upmix_trig.hpp"

namespace dtsx::io {

// Parallel control planes consumed by native steering kernels. The fourth
// plane multiplies complex outputs at Q28. First three planes use Q30.
struct P2UpmixSteeringInputs final {
    const std::int32_t* direction;
    const std::int32_t* blend;
    const std::int32_t* diffuse;
    const std::int32_t* level;
};
struct P2UpmixSteeringThresholds final {
    std::int32_t first,second,third,fourth;
};

namespace p2_upmix_steering_detail {
using namespace p2_upmix_fft_detail;
inline constexpr std::int32_t one = 0x40000000;
inline constexpr std::int32_t half = 0x20000000;
[[nodiscard]] inline std::int32_t root(std::int32_t value) noexcept {
    return value > 0 ? static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(value,30)) : 0;
}
[[nodiscard]] inline std::int32_t bounded_root(std::int32_t value) noexcept {
    return (std::min)(one,root(value));
}
[[nodiscard]] inline std::int32_t threshold_sine(std::int32_t phase) noexcept {
    if (!phase) return 0;
    const auto magnitude = phase == INT32_MIN ? INT32_MAX : phase < 0 ? -phase : phase;
    const auto result = p2_upmix_sin_turns(magnitude);
    return phase < 0 ? sub(0,result) : result;
}
inline void output(std::int32_t angle,std::int32_t level,std::int32_t& first,std::int32_t& second) noexcept {
    const auto pair = p2_upmix_sincos(angle);
    first = multiply(level,pair.first,28);
    second = multiply(level,pair.second,28);
}
} // namespace p2_upmix_steering_detail

// Windows68570/x86772A0. Form a complex basis and its residual coefficient.
inline void p2_upmix_steer_basis(P2UpmixSteeringInputs in,std::int32_t* first,std::int32_t* second,
    std::int32_t* residual,bool inverse,bool fixed_blend,std::int32_t blend_override,unsigned count) noexcept {
    using namespace p2_upmix_steering_detail;
    for (unsigned i = 0; i < count; ++i) {
        const auto dry = sub(one,in.diffuse[i]);
        const auto blend = fixed_blend ? blend_override : in.blend[i];
        const auto weight = fixed_blend ? blend_override : add(multiply(dry,sub(blend,one),30),one);
        const auto phase = multiply(dry,inverse ? sub(one,in.direction[i]) : in.direction[i],30);
        const auto sine = p2_upmix_sin(multiply(843314880,phase,30));
        const auto square = multiply(sine,sine,27);
        std::int32_t upper = phase;
        if (phase <= 534186560) {
            const auto v = multiply(541120832,sub(1065308800,square),29);
            upper = add(phase,multiply(1367130496,p2_upmix_asin(bounded_root(v)),30));
        }
        const auto center = phase > one ? 0 : root(sub(one,square >> 1));
        std::int32_t lower = 0,edge = one;
        if (phase <= 256300464) {
            lower = root(multiply(2001469952,sub(288018688,square),29));
            edge = sub(one,multiply(1367130496,p2_upmix_asin((std::min)(one,lower)),31));
        }
        const auto angular = add(multiply(weight,upper,31),multiply(sub(one,weight),sub(edge,phase >> 1),30));
        output(multiply(843314880,angular,29),in.level[i],first[i],second[i]);
        residual[i] = add(multiply(blend,center,30),multiply(sub(one,blend),lower,30));
    }
}

// Windows68910/x8677580. Generalized basis with independently supplied
// angular bounds. The caller's seventh native argument is unused. Threshold
// reciprocals use point6 (the fixed68570 basis has different constants).
inline void p2_upmix_steer_general_basis(P2UpmixSteeringInputs in,std::int32_t* first,std::int32_t* second,
    std::int32_t lower_bound,std::int32_t upper_bound,bool inverse,bool fixed_blend,
    std::int32_t blend_override,unsigned count) noexcept {
    using namespace p2_upmix_steering_detail;
    const auto s0=threshold_sine(lower_bound),s1=threshold_sine(upper_bound);
    const auto sq0=multiply(s0,s0,31),sq1=multiply(s1,s1,31);
    const auto reciprocal0=dtsx::ace_divide_windows_i32(6,1,32,sq0,1);
    const auto reciprocal1=dtsx::ace_divide_windows_i32(6,1,32,sq1,1);
    if(!first||!second)return;
    for(unsigned i=0;i<count;++i){
        const auto dry=sub(one,in.diffuse[i]);
        const auto weight=fixed_blend?blend_override:add(multiply(dry,sub(in.blend[i],one),30),one);
        const auto phase=multiply(dry,inverse?sub(one,in.direction[i]):in.direction[i],30);
        const auto sine=p2_upmix_sin(multiply(843314880,phase,30));
        const auto square=multiply(sine,sine,27);
        auto upper=phase;
        if(phase<=lower_bound)
            upper=add(phase,multiply(1367130496,p2_upmix_asin(bounded_root(multiply(reciprocal0,sub(sq0,square),27))),30));
        auto edge=one;
        if(phase<=upper_bound)
            edge=sub(one,multiply(1367130496,p2_upmix_asin(bounded_root(multiply(reciprocal1,sub(sq1,square),27))),31));
        const auto angular=add(multiply(weight,upper,31),multiply(sub(one,weight),sub(edge,phase>>1),30));
        output(multiply(843314880,angular,29),in.level[i],first[i],second[i]);
    }
}

// Windows67A20/x8676860. Four-threshold transition with residual output.
inline void p2_upmix_steer_transition(P2UpmixSteeringInputs in,std::int32_t* first,std::int32_t* second,
    std::int32_t* residual,P2UpmixSteeringThresholds t,unsigned count) noexcept {
    using namespace p2_upmix_steering_detail;
    const auto s0 = threshold_sine(t.first),s1 = threshold_sine(t.second);
    const auto s2 = threshold_sine(t.third),s3 = threshold_sine(t.fourth);
    const auto sq1 = multiply(s1,s1,31),sq3 = multiply(s3,s3,31);
    const auto inverse1 = dtsx::ace_divide_windows_i32(5,1,32,sub(sq1,multiply(s0,s0,31)),1);
    const auto inverse2 = dtsx::ace_divide_windows_i32(5,1,32,sub(sq3,multiply(s2,s2,31)),1);
    const auto midpoint = add(t.second,t.third) >> 1;
    const auto anchor = sub(one,midpoint);
    for (unsigned i = 0; i < count; ++i) {
        const auto dry = sub(one,in.diffuse[i]);
        const auto weight = add(multiply(dry,sub(in.blend[i],half),30),half);
        const auto phase = add(multiply(dry,sub(in.direction[i],anchor),30),anchor);
        std::int32_t remaining = 0,angle = 0;
        if (phase <= t.first) angle = sub(0,phase) >> 1;
        else if (phase <= t.second) {
            const auto s = p2_upmix_sin(multiply(843314880,phase,30));
            const auto energy = multiply(inverse1,sub(sq1,multiply(s,s,27)),28);
            remaining = root(sub(one,energy));
            angle = sub(multiply(1367130496,p2_upmix_asin((std::min)(one,remaining)),31),phase >> 1);
        } else if (phase <= t.third) {
            remaining = one; angle = sub(half,phase >> 1);
        } else if (phase <= t.fourth) {
            const auto s = p2_upmix_sin(multiply(843314880,phase,30));
            const auto energy = multiply(inverse2,sub(sq3,multiply(s,s,27)),28);
            remaining = root(energy);
            angle = add(sub(multiply(1367130496,p2_upmix_asin(bounded_root(sub(one,energy))),31),phase >> 1),half);
        } else angle = sub(one,phase >> 1);
        const auto angular = add(multiply(weight,phase,31),multiply(sub(one,weight),angle,30));
        output(multiply(843314880,angular,29),in.level[i],first[i],second[i]);
        residual[i] = multiply(sub(one,in.blend[i]),remaining,30);
    }
}

// Windows67F80/x8676D40. Directional transition used for direct components.
// mode0/1 selects the two basis orientations; native clears other modes.
inline void p2_upmix_steer_direction(P2UpmixSteeringInputs in,std::int32_t* first,std::int32_t* second,
    unsigned mode,P2UpmixSteeringThresholds t,unsigned count) noexcept {
    using namespace p2_upmix_steering_detail;
    if (mode >= 2) { std::fill_n(first,count,0);std::fill_n(second,count,0);return; }
    const auto s0 = threshold_sine(t.first),s1 = threshold_sine(t.second);
    const auto s2 = threshold_sine(t.third),s3 = threshold_sine(t.fourth);
    const auto sq1 = multiply(s1,s1,31),sq3 = multiply(s3,s3,31);
    const auto inverse1 = dtsx::ace_divide_windows_i32(6,1,32,sub(sq1,multiply(s0,s0,31)),1);
    const auto inverse2 = dtsx::ace_divide_windows_i32(6,1,32,sub(sq3,multiply(s2,s2,31)),1);
    const auto anchor = sub(sub(one,t.second >> 1),t.third >> 1);
    for (unsigned i = 0; i < count; ++i) {
        const auto dry = sub(one,in.diffuse[i]);
        const auto weight = add(multiply(dry,sub(in.blend[i],half),30),half);
        const auto phase = add(multiply(dry,sub(in.direction[i],anchor),30),anchor);
        const auto direct = phase >> 1;
        std::int32_t angle = 0;
        if (phase <= t.first) angle = sub(0,phase) >> 1;
        else if (phase <= t.second) {
            const auto s = p2_upmix_sin(multiply(843314880,phase,30));
            const auto energy = multiply(inverse1,sub(sq1,multiply(s,s,27)),27);
            angle = sub(multiply(1367130496,p2_upmix_asin(bounded_root(sub(one,energy))),31),direct);
        } else if (phase <= t.third) angle = sub(half,direct);
        else if (phase <= t.fourth) {
            const auto s = p2_upmix_sin(multiply(843314880,phase,30));
            const auto energy = multiply(inverse2,sub(sq3,multiply(s,s,27)),27);
            angle = add(sub(multiply(1367130496,p2_upmix_asin(bounded_root(sub(one,energy))),31),direct),half);
        } else angle = sub(one,direct);
        const auto a = mode == 1 ? direct : angle;
        const auto b = mode == 1 ? angle : direct;
        const auto angular = add(multiply(weight,a,30),multiply(sub(one,weight),b,30));
        output(multiply(843314880,angular,29),in.level[i],first[i],second[i]);
    }
}

// Windows67520/x8676420: combine basis/transition controls into a steered
// complex pair. Workspace has nine16-word planes and retains native layout.
inline void p2_upmix_steer_pair(P2UpmixSteeringInputs in,std::int32_t* first,std::int32_t* second,
    bool fixed_blend,std::int32_t blend_override,P2UpmixSteeringThresholds t,
    unsigned mode,std::int32_t* workspace,unsigned count) noexcept {
    using namespace p2_upmix_steering_detail;
    if (mode != 1 && mode != 2) {std::fill_n(first,count,0);std::fill_n(second,count,0);return;}
    p2_upmix_steer_basis(in,workspace,workspace+16,workspace+64,mode==2,fixed_blend,blend_override,count);
    const auto transition = mode==1 ? P2UpmixSteeringThresholds{256300464,354249408,359618112,719492416}
        : P2UpmixSteeringThresholds{354249408,714123712,719492416,817441344};
    p2_upmix_steer_transition(in,workspace+32,workspace+48,workspace+80,transition,count);
    for (unsigned i=0;i<count;++i) {
        workspace[96+i]=half;workspace[112+i]=one;
        const auto square=multiply(workspace[64+i],workspace[64+i],30);
        const auto denominator=add(add(square,multiply(workspace[80+i],workspace[80+i],30)),1);
        const auto ratio=dtsx::ace_divide_windows_i32(2,square,2,denominator,2);
        // The scalar is unsigned-positive2734260992 in native64-bit multiply.
        workspace[128+i]=static_cast<std::int32_t>((2734260992LL*p2_upmix_acos((std::min)(one,static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(ratio,30))))+0x40000000LL)>>31);
    }
    p2_upmix_steer_direction({workspace+128,workspace+96,in.diffuse,workspace+112},first,second,0,t,count);
    for (unsigned i=0;i<count;++i) {
        const auto a=first[i],b=second[i];
        if(mode==1) {
            first[i]=add(multiply(a,workspace[i],32),multiply(b,workspace[32+i],32));
            second[i]=sub(multiply(b,sub(0,workspace[48+i]),32),multiply(a,workspace[16+i],32));
        } else {
            first[i]=sub(multiply(b,sub(0,workspace[32+i]),32),multiply(a,workspace[16+i],32));
            second[i]=add(multiply(a,workspace[i],32),multiply(b,workspace[48+i],32));
        }
    }
}

// Windows67210/x8676230. Two steered pairs plus a center basis. The mute
// branch clears only the first pair, preserving the other four output planes.
inline void p2_upmix_steer_triplet(P2UpmixSteeringInputs in,std::int32_t* first,std::int32_t* second,
    std::int32_t* third,std::int32_t* fourth,std::int32_t* center_first,std::int32_t* center_second,
    bool fixed_blend,std::int32_t blend_override,P2UpmixSteeringThresholds t,
    bool mute,std::int32_t* workspace,unsigned count) noexcept {
    if (mute) {std::fill_n(first,count,0);std::fill_n(second,count,0);return;}
    p2_upmix_steer_pair(in,first,second,fixed_blend,blend_override,t,1,workspace,count);
    p2_upmix_steer_pair(in,third,fourth,fixed_blend,blend_override,t,2,workspace,count);
    std::fill_n(workspace,count,0x20000000);std::fill_n(workspace+16,count,0x40000000);
    p2_upmix_steer_direction({in.direction,workspace,in.diffuse,workspace+16},center_first,center_second,
        0,{0,534186560,539555264,0x40000000},count);
}

// Windows6C7C0/x8679700: raw Q31 mixing coefficients. The phase product
// is rounded at Q31 before addition, unlike67F80's prior arithmetic halfshift.
inline void p2_upmix_steer_mix(const std::int32_t* direction,const std::int32_t* blend,
    const std::int32_t* diffuse,std::int32_t* first,std::int32_t* second,
    P2UpmixSteeringThresholds t,unsigned count) noexcept {
    using namespace p2_upmix_steering_detail;
    const auto s0=threshold_sine(t.first),s1=threshold_sine(t.second);
    const auto s2=threshold_sine(t.third),s3=threshold_sine(t.fourth);
    const auto sq1=multiply(s1,s1,31),sq3=multiply(s3,s3,31);
    const auto inverse1=dtsx::ace_divide_windows_i32(6,1,32,sub(sq1,multiply(s0,s0,31)),1);
    const auto inverse2=dtsx::ace_divide_windows_i32(6,1,32,sub(sq3,multiply(s2,s2,31)),1);
    const auto anchor=sub(sub(one,t.second>>1),t.third>>1);
    for(unsigned i=0;i<count;++i){
        const auto dry=sub(one,diffuse[i]);
        const auto weight=add(multiply(dry,sub(blend[i],half),30),half);
        const auto phase=add(multiply(dry,sub(direction[i],anchor),30),anchor);
        std::int32_t angle=0;
        if(phase<=t.first)angle=sub(0,phase)>>1;
        else if(phase<=t.second){
            const auto s=p2_upmix_sin(multiply(843314880,phase,30));
            const auto energy=multiply(inverse1,sub(sq1,multiply(s,s,27)),27);
            angle=sub(multiply(1367130496,p2_upmix_asin(bounded_root(sub(one,energy))),31),phase>>1);
        }else if(phase<=t.third)angle=sub(half,phase>>1);
        else if(phase<=t.fourth){
            const auto s=p2_upmix_sin(multiply(843314880,phase,30));
            const auto energy=multiply(inverse2,sub(sq3,multiply(s,s,27)),27);
            angle=add(sub(multiply(1367130496,p2_upmix_asin(bounded_root(sub(one,energy))),31),phase>>1),half);
        }else angle=sub(one,phase>>1);
        const auto angular=add(multiply(sub(one,weight),phase,31),multiply(weight,angle,30));
        const auto pair=p2_upmix_sincos(multiply(843314880,angular,29));
        first[i]=pair.first;second[i]=pair.second;
    }
}

// Windows6CC40/x8679B50: paired coefficient blocks for the two directions.
// first/second each contain count entries for A followed by count for B.
inline void p2_upmix_steer_dual(const std::int32_t* direction,const std::int32_t* blend,
    const std::int32_t* diffuse,std::int32_t* first,std::int32_t* second,
    std::int32_t threshold_a,std::int32_t threshold_b,unsigned count) noexcept {
    using namespace p2_upmix_steering_detail;
    const auto sa=threshold_sine(threshold_a),sb=threshold_sine(threshold_b);
    const auto sqa=multiply(sa,sa,31),sqb=multiply(sb,sb,31);
    const auto inverse_a=dtsx::ace_divide_windows_i32(4,1,32,sqa,1);
    const auto inverse_b=dtsx::ace_divide_windows_i32(4,1,32,sqb,1);
    for(unsigned i=0;i<count;++i){
        const auto dry=sub(one,diffuse[i]);
        const auto weight=add(multiply(dry,sub(blend[i],half),30),half);
        auto a=multiply(direction[i],dry,30);
        auto b=multiply(dry,sub(one,direction[i]),30);
        const auto bend=[](std::int32_t phase,std::int32_t threshold,std::int32_t square,std::int32_t inverse){
            if(phase>threshold)return phase;
            const auto s=p2_upmix_sin(multiply(843314880,phase,30));
            const auto v=multiply(inverse,sub(square,multiply(s,s,27)),29);
            return add(phase,multiply(1367130496,p2_upmix_asin(bounded_root(v)),30));
        };
        a=bend(a,threshold_a,sqa,inverse_a);b=bend(b,threshold_b,sqb,inverse_b);
        const auto ca=p2_upmix_sincos(multiply(843314880,add(sub(one,weight),multiply(weight,a,30)),30));
        const auto cb=p2_upmix_sincos(multiply(843314880,add(sub(one,weight),multiply(weight,b,30)),30));
        first[i]=ca.first;second[i]=ca.second;first[count+i]=cb.first;second[count+i]=cb.second;
    }
}

} // namespace dtsx::io

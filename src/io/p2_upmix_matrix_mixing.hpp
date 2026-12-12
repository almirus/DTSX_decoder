#pragma once
#include "io/p2_upmix_mixing.hpp"

namespace dtsx::io {
// PARMA slot classifiers, x86875C0/87670/87530.
[[nodiscard]] inline bool p2_upmix_left(unsigned c) noexcept {
    return c==1||c==3||c==6||c==8||c==10||c==13||c==16||c==19||c==22||c==24||c==26;
}
[[nodiscard]] inline bool p2_upmix_right(unsigned c) noexcept {
    return c==2||c==4||c==7||c==9||c==11||c==14||c==17||c==20||c==23||c==25||c==27;
}
[[nodiscard]] inline bool p2_upmix_center(unsigned c) noexcept {
    return c==0||c==5||c==12||c==15||c==18||c==21;
}
// 9F6E0/x8687430. Preserve separate Q31 rounding even at quarter turns.
inline void p2_upmix_rotate_turns(std::int32_t* channel,std::int32_t phase) noexcept {
    using namespace p2_upmix_fft_detail;
    const auto magnitude=phase==INT32_MIN?INT32_MAX:phase<0?-phase:phase;
    const auto cosine=p2_upmix_cos_turns(magnitude),sine=!phase?0:phase<0?sub(0,p2_upmix_sin_turns(magnitude)):p2_upmix_sin_turns(magnitude);
    for(unsigned i=0;i<128;++i){const auto real=channel[i],imag=channel[128+i];
        channel[i]=sub(multiply(real,cosine,31),multiply(imag,sine,31));
        channel[128+i]=add(multiply(imag,cosine,31),multiply(real,sine,31));
    }
}
inline void p2_upmix_rotate_quarter(std::int32_t* channel,bool negative) noexcept {
    p2_upmix_rotate_turns(channel,negative?-0x40000000:0x40000000);
}

// Windows68CE0/x86778C0, one type4/5/6 descriptor. Coefficients reserve
// six16-word planes; steering workspace reserves144words (only type6 writes).
// All reads in the complex triplet precede its target writes, preserving aliases.
inline void p2_upmix_mix_matrix_output(std::int32_t* spectra,unsigned target,unsigned a,unsigned b,unsigned type,
    const unsigned* bands,P2UpmixSteeringInputs controls,P2UpmixSteeringThresholds thresholds,
    bool fixed_blend,std::int32_t* coefficient,std::int32_t* workspace) noexcept {
    using namespace p2_upmix_fft_detail;
    const auto left=p2_upmix_left(target),right=p2_upmix_right(target);
    if(type==4||type==5)p2_upmix_steer_direction(controls,coefficient,coefficient+16,type==5?1:0,thresholds,16);
    else if(type==6){
        if(left||right)p2_upmix_steer_pair(controls,coefficient,coefficient+16,fixed_blend,0x20000000,thresholds,left?1:2,workspace,16);
        else p2_upmix_steer_triplet(controls,coefficient,coefficient+16,coefficient+32,coefficient+48,coefficient+64,coefficient+80,
            fixed_blend,0x20000000,thresholds,false,workspace,16);
    }else return;
    auto* out=spectra+target*256;const auto* ca=spectra+a*256;const auto* cb=spectra+b*256;
    unsigned bin=0;
    for(unsigned band=0;band<16;++band)for(unsigned i=0;i<bands[band];++i,++bin){
        const auto g0=coefficient[band],g1=coefficient[16+band];
        if(type==6&&!left&&!right){
            const auto g2=coefficient[32+band],g3=coefficient[48+band],g4=coefficient[64+band],g5=coefficient[80+band];
            const auto real=add(multiply(ca[bin],g0,30),multiply(cb[bin],g1,30));
            const auto imag=add(multiply(ca[128+bin],g0,30),multiply(cb[128+bin],g1,30));
            const auto rotated_imag=add(multiply(1518500224,imag,31),multiply(-1518500224,real,31));
            const auto rotated_real=sub(multiply(1518500224,real,31),multiply(-1518500224,imag,31));
            const auto other_imag=multiply(1518500224,add(multiply(ca[128+bin],g2,30),multiply(cb[128+bin],g3,30)),31);
            const auto other_real=multiply(1518500224,add(multiply(ca[bin],g2,30),multiply(cb[bin],g3,30)),31);
            out[bin]=add(multiply(g4,rotated_real,31),multiply(g5,sub(other_real,other_imag),31));
            out[128+bin]=add(multiply(g4,rotated_imag,31),multiply(g5,add(other_real,other_imag),31));
        }else{
            const auto q=type==6?30U:31U;
            out[bin]=type==5?sub(multiply(ca[bin],g0,q),multiply(cb[bin],g1,q)):add(multiply(ca[bin],g0,q),multiply(cb[bin],g1,q));
            out[128+bin]=type==5?sub(multiply(ca[128+bin],g0,q),multiply(cb[128+bin],g1,q)):add(multiply(ca[128+bin],g0,q),multiply(cb[128+bin],g1,q));
        }
    }
    if(type==5){
        if((left&&p2_upmix_right(a)&&p2_upmix_left(b))||(right&&p2_upmix_left(a)&&p2_upmix_right(b)))
            for(unsigned i=0;i<256;++i)out[i]=sub(0,out[i]);
        if(left||right)p2_upmix_rotate_quarter(out,right);
        if(p2_upmix_center(target))p2_upmix_rotate_quarter(out,false);
    }
}
} // namespace dtsx::io

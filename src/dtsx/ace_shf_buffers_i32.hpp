#pragma once

#include "dtsx/ace_spectral_i32.hpp"

#include <vector>
#include <utility>
#include <array>
#include <algorithm>

namespace dtsx {

struct AceShfIntegerBandBuffers final {
    std::vector<std::int32_t> left, right, work_left, work_right;
    void reset(const std::size_t count) {
        left.assign(count,0);right.assign(count,0);
        work_left.assign(count,0);work_right.assign(count,0);
    }
};

// CB4A0 fields +50/+58/+5C and +30..4C. These persist between bands;
// frame initialization is a separate controller operation.
struct AceShfIntegerSourceControl final {
    std::uint32_t mask_active = 0U;
    std::uint32_t previous_dense = 1U;
    std::uint32_t source_band = 0U;
    std::array<std::uint32_t,8> empty_columns{};
};

struct AceShfIntegerSourceShadow final {
    std::vector<std::int32_t> left, right;
    bool ready = false;
    void reset(const std::size_t count) {
        left.assign(count,0); right.assign(count,0); ready=false;
    }
    const std::vector<std::int32_t>* source(const unsigned channel) const noexcept {
        return ready && channel<2U ? (channel==0U?&left:&right) : nullptr;
    }
};

// CBCF0 after CB4A0: selected_start is CAB30(source_band, format).
// A disabled source only clears +54; old shadow samples remain untouched.
inline bool ace_build_shf_source_shadow_windows_i32(
    AceShfIntegerSourceShadow& shadow,
    const AceShfIntegerSourceControl& control,
    const AceShfIntegerBandBuffers& planes,
    const unsigned selected_start, const unsigned count,
    const unsigned slots, const unsigned coding,
    const unsigned mode, const unsigned force_source) noexcept {
    if(count>1024U||slots==0U||slots>8U||coding>3U)return false;
    if(control.source_band==0U||(slots==1U&&force_source==0U&&mode==3U)){
        shadow.ready=false;return true;
    }
    const unsigned begin=selected_start>count?selected_start-count:0U;
    const auto& first=coding==2U?planes.left:planes.work_left;
    const auto& second=coding==2U?planes.right:planes.work_right;
    if(shadow.left.size()<count||shadow.right.size()<count
        ||begin>first.size()||count>first.size()-begin
        ||(coding!=0U&&(begin>second.size()||count>second.size()-begin)))return false;
    auto next=shadow;
    std::copy_n(first.begin()+begin,count,next.left.begin());
    if(coding!=0U)std::copy_n(second.begin()+begin,count,next.right.begin());
    if(slots!=1U&&control.mask_active!=0U){
        for(unsigned column=0;column<slots;++column){
            if(control.empty_columns[column]==0U)continue;
            for(unsigned row=0;row<count/slots;++row){
                const auto at=row*slots+column;
                next.left[at]=0;next.right[at]=0;
            }
        }
    }
    next.ready=true;shadow=std::move(next);return true;
}

// CD160's in-place source preparation, before decoding the VQ tree.
// The shadow remains transformed between bands, including its unused tail.
inline bool ace_prepare_shf_source_layout_windows_i32(
    AceShfIntegerSourceShadow& shadow, const unsigned channel,
    const unsigned count, const unsigned slots,
    const std::int32_t tf_mode, const unsigned band_start) noexcept {
    if(!shadow.ready||channel>1U)return true;
    if(count>1024U||slots==0U||slots>8U||tf_mode < -10||tf_mode>10)return false;
    auto& plane=channel==0U?shadow.left:shadow.right;
    if(plane.size()<count)return false;
    const unsigned rows=count/slots,active=rows*slots;
    if(active==0U)return true;
    if(tf_mode==0){
        if(slots==1U||slots==count)return true;
        const auto input=plane;
        unsigned out=0;
        for(unsigned column=0;column<slots;++column)
            for(unsigned row=0;row<rows;++row)plane[out++]=input[row*slots+column];
        return true;
    }
    std::vector<std::int32_t> data(plane.begin(),plane.begin()+active);
    for(auto& sample:data)sample>>=2U;
    unsigned slot_shift=0U;
    for(unsigned value=slots>>1U;value!=0U;value>>=1U)++slot_shift;
    std::uint32_t frequencies=0U,times=0U;
    std::vector<std::int32_t> scratch;
    if(!ace_hadamard_reshape_i32(data,-tf_mode,band_start>>slot_shift,rows,slots,true,frequencies,times,&scratch)
        ||static_cast<std::size_t>(frequencies)*times>active)return false;
    auto next=plane;unsigned out=0U;
    // CC920 uses the shadow itself as scratch. Geometry rejection can leave
    // zero output dimensions; its shifted/intermediate samples still persist.
    std::copy(scratch.begin(),scratch.end(),next.begin());
    for(unsigned time=0;time<times;++time)
        for(unsigned frequency=0;frequency<frequencies;++frequency)
            next[out++]=data[frequency*times+time];
    plane=std::move(next);return true;
}

// Windows CB4A0 PrepareSrcBand's selector/mask step. `planes` are full
// integer source planes, not float spectra. Scans the adjacent tail at
// max(current_start-count,0), independently of the selected source band.
inline bool ace_prepare_shf_source_control_windows_i32(
    AceShfIntegerSourceControl& state,
    const AceShfIntegerBandBuffers& planes,
    const unsigned current_band,
    const unsigned current_start,
    const unsigned count,
    const unsigned slots,
    const unsigned coding,
    const std::int32_t allocation) noexcept {
    if(current_band>=22U||count>1024U||slots==0U||slots>8U||coding>3U)return false;
    auto next=state;
    const unsigned channels=coding==0U?1U:2U;
    if(current_start>=count&&(next.previous_dense!=0U||next.source_band==0U)){
        next.source_band=current_band;next.mask_active=0U;
    }
    if(slots!=1U&&next.source_band<current_band){
        const unsigned begin=current_start>count?current_start-count:0U;
        const auto& first=coding>1U?planes.left:planes.work_left;
        if(begin>first.size()||count>first.size()-begin
            ||(coding>1U&&(begin>planes.work_right.size()||count>planes.work_right.size()-begin)))return false;
        const unsigned rows=count/slots;
        unsigned active=count;
        std::array<std::uint32_t,8> empty{};
        for(unsigned column=0;column<slots;++column){
            bool nonzero=false;
            for(unsigned row=0;row<rows;++row){
                const auto at=begin+row*slots+column;
                if(first[at]!=0||(coding>1U&&planes.work_right[at]!=0)){nonzero=true;break;}
            }
            empty[column]=nonzero?0U:1U;
            if(!nonzero)active-=rows;
        }
        if(allocation>static_cast<std::int32_t>(active*channels)){
            next.source_band=current_band;next.mask_active=1U;
            std::copy_n(empty.begin(),slots,next.empty_columns.begin());
        }
    }
    next.previous_dense=allocation>static_cast<std::int32_t>(count*channels)?1U:0U;
    state=next;return true;
}

// Windows CBF20 StoreCurrentBand, on the current band's four source slices.
// All scalar/L2 binary points, wrapping intermediates and energy comparison
// precede scalar UnNormalize. Does not invent frame controller metadata.
inline bool ace_store_shf_band_windows_i32(AceShfIntegerBandBuffers& buffers,
                                          const std::vector<std::int32_t>& input_left,
                                          const std::vector<std::int32_t>& input_right,
                                          const unsigned coding,
                                          const std::int32_t left_lognorm_q10,
                                          const std::int32_t right_lognorm_q10,
                                          const bool skip = false) noexcept {
    if (skip) return true;
    const auto count = input_left.size();
    if (coding > 3U || count > 1024U || buffers.left.size()!=count || buffers.right.size()!=count
        || buffers.work_left.size()!=count || buffers.work_right.size()!=count
        || (coding != 0U && input_right.size()!=count)) return false;
    if (count == 0U) return true;
    auto next = buffers;
    const auto band_size_q23 = static_cast<std::int32_t>(static_cast<std::uint32_t>(count) << 23U);
    const auto target = static_cast<std::int32_t>(ace_sqrt_windows_i32(band_size_q23,23U) << 4U);
    const auto scale = [target](const std::int32_t value) {
        return static_cast<std::int32_t>((static_cast<std::int64_t>(value)*target+0x10000000LL)>>29U);
    };
    if (coding == 0U) {
        for(std::size_t i=0;i<count;++i)next.work_left[i]=scale(input_left[i]);
        buffers=std::move(next);return true;
    }
    for(std::size_t i=0;i<count;++i){next.left[i]=scale(input_left[i]);next.right[i]=scale(input_right[i]);}
    const auto left_gain=coding==1U?ace_pow2_windows_i32(left_lognorm_q10,10U,13U):0x2000;
    const auto right_gain=coding==1U?ace_pow2_windows_i32(right_lognorm_q10,10U,13U):0x2000;
    const bool high=left_gain>=0x20000000||right_gain>=0x20000000;
    const auto shift=high?36U:30U;
    const auto bias=high?0x800000000LL:0x20000000LL;
    std::uint64_t mid_energy=0U,side_energy=0U;
    for(std::size_t i=0;i<count;++i){
        const auto a=static_cast<std::int32_t>((static_cast<std::int64_t>(next.left[i])*left_gain+bias)>>shift);
        const auto b=static_cast<std::int32_t>((static_cast<std::int64_t>(next.right[i])*right_gain+bias)>>shift);
        const auto mid=ace_spectral_wrap_add(a,b),side=ace_spectral_wrap_sub(a,b);
        next.work_left[i]=mid;next.work_right[i]=side;
        mid_energy+=(static_cast<std::uint64_t>(static_cast<std::int64_t>(mid)*mid)+(high?128U:0U))>>(high?8U:2U);
        side_energy+=(static_cast<std::uint64_t>(static_cast<std::int64_t>(side)*side)+(high?128U:0U))>>(high?8U:2U);
    }
    if(!ace_l2_normalize_windows_i32(next.work_left,target,1,high?6U:0U)
        ||!ace_l2_normalize_windows_i32(next.work_right,target,1,high?6U:0U))return false;
    if(coding==1U){
        if(static_cast<std::int64_t>(mid_energy)>=static_cast<std::int64_t>(side_energy))next.work_right=next.work_left;
        else next.work_left=next.work_right;
    }
    buffers=std::move(next);return true;
}

} // namespace dtsx

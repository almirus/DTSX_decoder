#pragma once

#include "dtsx/ace_shf_buffers_i32.hpp"
#include "dtsx/ace_shf_i32.hpp"

namespace dtsx {

using AceShfBandBoundaries = std::array<std::uint16_t,23>;
using AceShfLogNorms = std::array<std::int32_t,44>;

inline unsigned ace_shf_band_start_i32(const AceShfBandBoundaries& bounds,
                                     const unsigned band, const unsigned format) noexcept {
    return bounds[band<22U?band:21U]>>(format&31U);
}

inline unsigned ace_shf_band_count_i32(const AceShfBandBoundaries& bounds,
                                     const unsigned band, const unsigned format) noexcept {
    return band<22U?static_cast<unsigned>((static_cast<int>(bounds[band+1])-bounds[band])>>(format&31U)):0U;
}

// CB870: a previous coding2/3 -> coding1 transition rebuilds ALL earlier
// bands from stored L/R, normalizes only the stronger component, then copies
// it into the weaker one. The fractional shift is sticky within this call.
inline bool ace_shf_stereo_to_mono_transition_windows_i32(
    AceShfIntegerBandBuffers& planes, const AceShfBandBoundaries& bounds,
    const AceShfLogNorms& norms, const unsigned format,
    const unsigned current_band, const unsigned previous_coding,
    const unsigned current_coding) noexcept {
    if((previous_coding!=2U&&previous_coding!=3U)||current_coding!=1U)return true;
    if(current_band>22U)return false;
    for(unsigned band=0;band<current_band;++band){
        const auto start=ace_shf_band_start_i32(bounds,band,format);
        const auto count=ace_shf_band_count_i32(bounds,band,format);
        if(count>1024U)return false;
        for(const auto* plane:{&planes.left,&planes.right,&planes.work_left,&planes.work_right})
            if(start>plane->size()||count>plane->size()-start)return false;
    }
    auto next=planes;unsigned fractional_shift=0U;
    for(unsigned band=0;band<current_band;++band){
        const auto start=ace_shf_band_start_i32(bounds,band,format);
        const auto count=ace_shf_band_count_i32(bounds,band,format);
        const auto target=static_cast<std::int32_t>(ace_sqrt_windows_i32(
            static_cast<std::int32_t>(count<<23U),23U)<<4U);
        const auto left_gain=ace_pow2_windows_i32(norms[band],10U,10U);
        const auto right_gain=ace_pow2_windows_i32(norms[22U+band],10U,10U);
        const bool high=left_gain>=0x4000000||right_gain>=0x4000000;
        if(high)fractional_shift=6U;
        if(count==0U)continue;
        const unsigned shift=high?33U:27U;
        const auto bias=high?0x100000000LL:0x4000000LL;
        std::vector<std::int32_t> mid(count),side(count);
        std::uint64_t mid_energy=0U,side_energy=0U;
        for(unsigned i=0;i<count;++i){
            const auto a=static_cast<std::int32_t>((static_cast<std::int64_t>(next.left[start+i])*left_gain+bias)>>shift);
            const auto b=static_cast<std::int32_t>((static_cast<std::int64_t>(next.right[start+i])*right_gain+bias)>>shift);
            mid[i]=ace_spectral_wrap_add(a,b);side[i]=ace_spectral_wrap_sub(a,b);
            mid_energy+=(static_cast<std::uint64_t>(static_cast<std::int64_t>(mid[i])*mid[i])+(high?128U:0U))>>(high?8U:2U);
            side_energy+=(static_cast<std::uint64_t>(static_cast<std::int64_t>(side[i])*side[i])+(high?128U:0U))>>(high?8U:2U);
        }
        auto& strongest=static_cast<std::int64_t>(mid_energy)>=static_cast<std::int64_t>(side_energy)?mid:side;
        if(!ace_l2_normalize_windows_i32(strongest,target,1,fractional_shift))return false;
        std::copy(strongest.begin(),strongest.end(),next.work_left.begin()+start);
        std::copy(strongest.begin(),strongest.end(),next.work_right.begin()+start);
    }
    planes=std::move(next);return true;
}

// Frame-owned equivalent of CBBD0/CB410/CBF20. All source planes and shadow
// history are internal; TF band vectors are explicit integer inputs.
struct AceShfIntegerFrameState final {
    AceShfIntegerBandBuffers planes;
    AceShfIntegerSourceControl control;
    AceShfIntegerSourceShadow shadow;
    unsigned current_band=0U, skip=0U, coding=0U, previous_coding=0U;

    // C64F0 clears the parent BandDequant object, also on recovery. This is
    // distinct from CBBD0's per-frame buffer initialization below.
    void reset_decoder() noexcept {
        planes={};control={};control.previous_dense=0U;shadow={};
        current_band=skip=coding=previous_coding=0U;
    }

    bool initialize(const AceShfBandBoundaries& bounds, const unsigned maximum_band,
                    const unsigned format) noexcept {
        const auto plane_size=ace_shf_band_start_i32(bounds,21U,format);
        const auto shadow_size=ace_shf_band_count_i32(bounds,maximum_band,format);
        if(plane_size>1024U||shadow_size>1024U)return false;
        planes.reset(plane_size);control={};
        const bool ready=shadow.ready;shadow.reset(shadow_size);shadow.ready=ready;
        // CBBD0 leaves +54 ready untouched, but clears all four band fields.
        current_band=skip=coding=previous_coding=0U;return true;
    }

    bool begin_band(const AceShfBandBoundaries& bounds, const AceShfLogNorms& norms,
                    const unsigned format, const unsigned band, const unsigned skip_band,
                    const unsigned new_coding, const unsigned slots,
                    const std::int32_t allocation, const unsigned mode,
                    const unsigned force_source) noexcept {
        if(band>=22U||new_coding>3U||slots==0U||slots>8U)return false;
        auto next=*this;
        next.current_band=band;next.skip=skip_band;
        next.previous_coding=next.coding;next.coding=new_coding;
        if(!ace_shf_stereo_to_mono_transition_windows_i32(next.planes,bounds,norms,format,
            band,next.previous_coding,new_coding))return false;
        const auto start=ace_shf_band_start_i32(bounds,band,format);
        const auto count=ace_shf_band_count_i32(bounds,band,format);
        if(!ace_prepare_shf_source_control_windows_i32(next.control,next.planes,band,start,count,slots,new_coding,allocation)
            ||!ace_build_shf_source_shadow_windows_i32(next.shadow,next.control,next.planes,
                ace_shf_band_start_i32(bounds,next.control.source_band,format),count,slots,new_coding,mode,force_source))return false;
        *this=std::move(next);return true;
    }

    bool store_band(const AceShfBandBoundaries& bounds, const AceShfLogNorms& norms,
                    const unsigned format, const std::vector<std::int32_t>& left,
                    const std::vector<std::int32_t>& right) noexcept {
        if(skip!=0U)return true;
        if(current_band>=22U||coding>3U)return false;
        const auto start=ace_shf_band_start_i32(bounds,current_band,format);
        const auto count=ace_shf_band_count_i32(bounds,current_band,format);
        if(count>1024U||left.size()!=count||(coding!=0U&&right.size()!=count))return false;
        if(count==0U)return true;
        AceShfIntegerBandBuffers slice;
        std::vector<std::int32_t>* slices[]={&slice.left,&slice.right,&slice.work_left,&slice.work_right};
        std::vector<std::int32_t>* full[]={&planes.left,&planes.right,&planes.work_left,&planes.work_right};
        for(unsigned p=0;p<4;++p){
            if(start>full[p]->size()||count>full[p]->size()-start)return false;
            slices[p]->assign(full[p]->begin()+start,full[p]->begin()+start+count);
        }
        if(!ace_store_shf_band_windows_i32(slice,left,right,coding,norms[current_band],norms[22U+current_band]))return false;
        for(unsigned p=0;p<4;++p)std::copy(slices[p]->begin(),slices[p]->end(),full[p]->begin()+start);
        return true;
    }

    // CD160 -> CCCE0/CB6D0, on an internally assembled/smoothed VQ band.
    // Caller order is the coded partition order; the seed is committed only
    // with the complete band and never inferred from float spectra.
    bool fill_decoded_band(const AceShfBandBoundaries& bounds, const unsigned format,
                           const unsigned channel, const unsigned slots,
                           const std::int32_t tf_mode, const bool shf_present,
                           const bool fill_enabled, const AceVqPayloadResult& payload,
                           std::vector<std::int32_t>& spectrum, std::uint32_t& seed) noexcept {
        if(!shf_present)return true;
        if(channel>1U||current_band>=22U
            ||spectrum.size()!=ace_shf_band_count_i32(bounds,current_band,format))return false;
        auto next_shadow=shadow;auto next_spectrum=spectrum;auto next_seed=seed;
        if(!ace_prepare_shf_source_layout_windows_i32(next_shadow,channel,
            static_cast<unsigned>(spectrum.size()),slots,tf_mode,
            ace_shf_band_start_i32(bounds,current_band,format)))return false;
        const auto* source=next_shadow.source(channel);std::vector<std::int32_t> slice;
        if(source!=nullptr){
            if(source->size()<spectrum.size())return false;
            slice.assign(source->begin(),source->begin()+spectrum.size());
        }
        if(!spectrum.empty()&&!ace_apply_shf_vq_windows_i32(next_spectrum,payload,
            source!=nullptr?&slice:nullptr,fill_enabled,next_seed))return false;
        shadow=std::move(next_shadow);spectrum=std::move(next_spectrum);seed=next_seed;return true;
    }
};

} // namespace dtsx

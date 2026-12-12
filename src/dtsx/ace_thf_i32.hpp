#pragma once

#include "dtsx/ace_spectral_i32.hpp"
#include "dtsx/ace_thf_tables_i32.generated.hpp"
#include "dtsx/ace_vq.hpp"
#include <algorithm>
#include <array>
#include <limits>

namespace dtsx {

using AceThfNormMatrixI32=std::array<std::int32_t,44>;
using AceThfEnergyMatrixI64=std::array<std::int64_t,44>;

struct AceThfIntegerEnergies final {
    std::array<std::int64_t,16> block_max{};
    AceThfEnergyMatrixI64 band_min{}, history{};
    std::uint8_t any_hole=0;
    std::array<std::uint8_t,22> band_holes{};
    std::array<std::uint8_t,16> block_holes{};
    std::array<std::uint8_t,352> bin_holes{};
    AceThfIntegerEnergies() noexcept {
        history.fill((std::numeric_limits<std::int64_t>::max)());reset_frame();
    }
    void reset_frame() noexcept {
        block_max.fill(0);band_min.fill((std::numeric_limits<std::int64_t>::max)());
        any_hole=0;band_holes.fill(0);block_holes.fill(0);bin_holes.fill(0);
    }
};

struct AceThfIntegerHistory final {
    AceThfNormMatrixI32 previous{}, older{};
    AceThfIntegerEnergies energies;
    std::uint32_t confidence=0U;
    // C9220 initializes both norm histories to zero and energy to INT64_MAX.
    bool initialize(const unsigned channels) noexcept {
        if(channels==0U||channels>2U)return false;
        previous.fill(0);older.fill(0);energies=AceThfIntegerEnergies{};
        confidence=0U;return true;
    }
    // C9460's counter/reset precedes Off and transform-size branches.
    bool begin_frame(const unsigned exponent,const unsigned channels) noexcept {
        if(channels>2U)return false;
        confidence=exponent==10U?0U:confidence+1U;
        if(confidence==0U)std::fill_n(energies.history.begin(),channels*22U,
            (std::numeric_limits<std::int64_t>::max)());
        energies.reset_frame();return true;
    }
    // CEB10: long rotates previous into older; short takes signed minimum
    // into previous without rotating older. Both clear bands above bandwidth.
    bool update_norms(const AceThfNormMatrixI32& current,const unsigned exponent,
                      const unsigned bands,const unsigned channels) noexcept {
        if(channels>2U||bands>22U||(exponent!=7U&&exponent!=10U))return false;
        for(unsigned c=0;c<channels;++c)for(unsigned b=0;b<22U;++b){
            const auto at=c*22U+b;
            if(exponent==10U){older[at]=previous[at];previous[at]=current[at];}
            else previous[at]=(std::min)(previous[at],current[at]);
            if(b>=bands){previous[at]=0;older[at]=0;}
        }
        return true;
    }
};

// CE1F0 CalcBlockSqNorms. Input planes are contiguous channel*1024 words.
// Raw zero sums mark holes before stride multiplication. Products/sums wrap
// at64 bits; maxima/minima/history comparisons use signed64, with minima
// accepting only energy>1. No square-root/float projection in this stage.
inline bool ace_thf_block_energies_windows_i32(
    const std::vector<std::int32_t>& coefficients,const std::array<std::uint16_t,23>& bounds,
    AceThfIntegerEnergies& state,const unsigned bands,const unsigned format,
    const unsigned blocks,const unsigned energy_shift,const unsigned channels) noexcept {
    if(bands>22U||blocks>8U||channels>2U)return false;
    for(unsigned band=0;band<bands;++band){
        const unsigned start=bounds[band]>>(format&31U);
        const auto count=static_cast<unsigned>((static_cast<int>(bounds[band+1])-bounds[band])>>(format&31U));
        const auto rows=count>>(energy_shift&31U);
        if(count>1024U||start>1024U)return false;
        if(channels!=0U&&blocks!=0U&&rows!=0U){
            const auto end=static_cast<std::size_t>(channels-1U)*1024U+start+static_cast<std::size_t>(rows)*blocks;
            if(end>coefficients.size())return false;
        }
    }
    auto next=state;
    for(unsigned channel=0;channel<channels;++channel)for(unsigned band=0;band<bands;++band){
        const unsigned start=bounds[band]>>(format&31U);
        const auto count=static_cast<unsigned>((static_cast<int>(bounds[band+1])-bounds[band])>>(format&31U));
        const auto rows=count>>(energy_shift&31U);
        const auto band_at=channel*22U+band;
        for(unsigned block=0;block<blocks;++block){
            std::uint64_t sum=0U;
            for(unsigned row=0;row<rows;++row){
                const auto value=static_cast<std::int64_t>(coefficients[channel*1024U+start+row*blocks+block]);
                sum+=static_cast<std::uint64_t>(value*value);
            }
            const auto block_at=channel*8U+block;
            if(sum==0U){
                next.any_hole=1U;next.band_holes[band]=1U;
                next.block_holes[block_at]=1U;next.bin_holes[band_at*8U+block]=1U;
            }
            const auto energy=static_cast<std::int64_t>(sum*blocks);
            if(energy>next.block_max[block_at])next.block_max[block_at]=energy;
            if(energy>1&&energy<next.band_min[band_at])next.band_min[band_at]=energy;
        }
        if(next.band_min[band_at]<next.history[band_at])next.history[band_at]=next.band_min[band_at];
    }
    state=std::move(next);return true;
}

// CE4C0 computes the table index through two separately rounded products,
// truncating the first result to signed32 and wrapping the final index bias.
inline unsigned ace_thf_allocation_index_windows_i32(const std::int32_t reciprocal_q31,
                                                     const std::int32_t allocation) noexcept {
    const auto first=static_cast<std::int32_t>((static_cast<std::int64_t>(reciprocal_q31)*allocation+8LL)>>4U);
    const auto second=(static_cast<std::int64_t>(first)*10LL+8LL)>>4U;
    const auto index=(static_cast<std::uint32_t>(second)+0x7FFFFFU)>>23U;
    return (std::min)(index,99U);
}

inline bool ace_thf_norm_threshold_allocation_windows_i32(
    const AceThfNormMatrixI32& norms,std::array<std::int32_t,2>& output,
    const unsigned band,const unsigned first,const unsigned last,
    const std::int32_t reciprocal_q31,const std::int32_t allocation) noexcept {
    if(first>last)return true;
    if(band>=22U||last>=2U)return false;
    const auto scale=thf_windows::kBitAllocationThresholds[ace_thf_allocation_index_windows_i32(reciprocal_q31,allocation)];
    for(unsigned c=first;c<=last;++c)output[c]=static_cast<std::int32_t>(
        (static_cast<std::int64_t>(norms[c*22U+band])*scale+0x20000000LL)>>30U);
    return true;
}

// CE440 signed minimum of previous, historical and predicted norms.
inline bool ace_thf_predicted_norm_windows_i32(
    const AceThfNormMatrixI32& previous,const AceThfNormMatrixI32& history,
    const AceThfNormMatrixI32& predicted,std::array<std::int32_t,2>& output,
    const unsigned band,const unsigned first,const unsigned last) noexcept {
    if(first>last)return true;
    if(band>=22U||last>=2U)return false;
    for(unsigned c=first;c<=last;++c){
        const auto at=c*22U+band;
        output[c]=(std::min)(previous[at],(std::min)(history[at],predicted[at]));
    }
    return true;
}

// CE560 uses integer sentinel for confidence<=2; otherwise the exact
// Windows D65B0 polynomial sqrt of the signed64 per-channel band history.
inline bool ace_thf_low_confidence_threshold_windows_i32(
    const AceThfEnergyMatrixI64& history,std::array<std::int32_t,2>& output,
    const unsigned band,const unsigned first,const unsigned last,const unsigned confidence) noexcept {
    if(first>last)return true;
    if(band>=22U||last>=2U)return false;
    for(unsigned c=first;c<=last;++c)output[c]=confidence<=2U?0x7FFFFFFF
        :static_cast<std::int32_t>(ace_sqrt_windows_i64(history[c*22U+band]));
    return true;
}

// CE5F0: sqrt only entries whose BYTE activity flag is exactly1, not any
// nonzero value. Block matrices use native channel*8+block addressing.
inline bool ace_thf_offset_threshold_windows_i32(
    const std::array<std::uint8_t,16>& active,const std::array<std::int64_t,16>& energy,
    std::array<std::int32_t,16>& output,const unsigned blocks,
    const unsigned first,const unsigned last) noexcept {
    if(first>last)return true;
    if(blocks>8U||last>=2U)return false;
    for(unsigned c=first;c<=last;++c)for(unsigned b=0;b<blocks;++b){
        const auto at=c*8U+b;
        if(active[at]==1U)output[at]=static_cast<std::int32_t>(ace_sqrt_windows_i64(energy[at]));
    }
    return true;
}

// CDF90 CalcBinNoiseLevels: Q30 interpolation of the minimum norm threshold
// and block offset. The floor is current_norm * 0x346DC in Q31; the final
// per-band multiplier is the literal state+40 reciprocal in Q31.
inline bool ace_thf_bin_noise_levels_windows_i32(
    const AceThfNormMatrixI32& previous,const AceThfNormMatrixI32& older,
    const AceThfNormMatrixI32& current,const std::array<std::int32_t,2>& predicted,
    const std::array<std::int32_t,2>& allocation,const std::array<std::int32_t,2>& confidence,
    const std::array<std::int32_t,16>& offset,const std::array<std::int32_t,22>& reciprocal,
    std::array<std::int32_t,16>& output,const unsigned blocks,const unsigned band,
    const unsigned first,const unsigned last) noexcept {
    if(first>last)return true;
    if(last>=2U||band>=22U||blocks>8U)return false;
    for(unsigned channel=first;channel<=last;++channel){
        const auto at=channel*22U+band;
        const auto norm=current[at];
        const auto floor=static_cast<std::int32_t>((static_cast<std::int64_t>(norm)*0x346DC+0x40000000LL)>>31U);
        const auto threshold=(std::min)(confidence[channel],(std::min)(allocation[channel],predicted[channel]));
        if(threshold<floor){
            for(unsigned block=0;block<blocks;++block)output[channel*8U+block]=0;
            continue;
        }
        const auto history=(std::min)(previous[at],older[at]);
        const auto denominator=static_cast<std::int32_t>(static_cast<std::uint32_t>(history)+1U);
        std::int32_t weight=0;
        if(norm<=denominator){
            const auto ratio=ace_divide_windows_i32(2,norm,22,denominator,22);
            const auto delta=static_cast<std::int32_t>(static_cast<std::uint32_t>(ratio)-0x2D4EFBC0U);
            const auto scaled=(static_cast<std::int64_t>(delta)*0x6D919580+0x10000000LL)>>29U;
            std::int32_t clipped=0;
            if(scaled>(std::numeric_limits<std::int32_t>::max)())clipped=0x40000000;
            else if(scaled>=(std::numeric_limits<std::int32_t>::min)())
                // Explicit template argument: `scaled` keeps the promoted
                // (`long long`) type of the 64-bit literal expression, which is
                // a distinct type from std::int64_t on LP64 targets.
                clipped=static_cast<std::int32_t>((std::clamp<std::int64_t>)(scaled,0,0x40000000));
            weight=0x40000000-clipped;
        }
        const auto base=(static_cast<std::int64_t>(0x40000000-weight)*threshold+0x20000000LL)>>30U;
        for(unsigned block=0;block<blocks;++block){
            const auto block_at=channel*8U+block;
            const auto limited=(std::min)(threshold,offset[block_at]);
            const auto partial=(static_cast<std::int64_t>(limited)*weight+0x20000000LL)>>30U;
            const auto interpolated=static_cast<std::int32_t>(static_cast<std::uint32_t>(partial)+static_cast<std::uint32_t>(base));
            output[block_at]=interpolated<floor?0:static_cast<std::int32_t>(
                (static_cast<std::int64_t>(reciprocal[band])*interpolated+0x40000000LL)>>31U);
        }
    }
    return true;
}

// CE680 FillHolesWithNoise. C5910 supplies a sign; coherent stereo additionally
// advances C58D0 for each row and compares its unsigned >>3 result with the
// squared C56B0 left norm. Re-normalize the WHOLE changed band after all blocks.
inline bool ace_thf_fill_holes_windows_i32(
    std::vector<std::int32_t>& coefficients,std::uint32_t& seed,
    const std::array<std::uint16_t,23>& bounds,const unsigned format,
    const std::array<std::int32_t,22>& beta,const std::array<std::int32_t,22>& modes,
    const std::array<std::int32_t,16>& levels,const std::array<std::uint8_t,352>& holes,
    const AceThfNormMatrixI32& norms,const unsigned blocks,const unsigned shift,
    const unsigned band,const unsigned first,const unsigned last,const unsigned channels) noexcept {
    if(first>last)return false;
    if(last>=2U||channels>2U||band>=22U||blocks>8U||coefficients.size()<(last+1U)*1024U)return false;
    const auto bounded=(std::min)(band,21U);
    const unsigned start=bounds[bounded]>>(format&31U),end=bounds[bounded+1U]>>(format&31U);
    const auto count=band<22U?static_cast<unsigned>((static_cast<int>(bounds[band+1])-bounds[band])>>(format&31U)):0U;
    const auto rows=count>>(shift&31U);
    if(end<start||end>1024U||count>1024U||start+count>1024U||
       (rows!=0U&&blocks!=0U&&start+(rows-1U)*blocks+blocks>1024U))return false;
    const bool paired=channels==2U&&(modes[band]==1||modes[band]==3);
    std::int32_t left=0,right=0,delta=0;
    // Validate beta only when the native coherent branch will actually use it.
    for(unsigned block=0;block<blocks;++block){
        bool all_holes=paired;
        for(unsigned c=first;c<=last;++c)all_holes=all_holes&&holes[(c*22U+band)*8U+block]!=0U;
        if(all_holes&&(levels[first*8U+block]>0||levels[last*8U+block]>0)&&
           !ace_beta_norms_windows_i32(beta[band],count,left,right,delta))return false;
    }
    std::array<bool,2> changed{};
    const auto sign=[&]() noexcept {
        seed=0x61C88639U-seed*0x53A9B4FBU;
        return (seed>>31U)!=0U?1:-1;
    };
    const auto signed_level=[](const int polarity,const std::int32_t level) noexcept {
        return static_cast<std::int32_t>(static_cast<std::uint32_t>(polarity)*static_cast<std::uint32_t>(level));
    };
    for(unsigned block=0;block<blocks;++block){
        bool all_holes=paired;
        for(unsigned c=first;c<=last;++c)all_holes=all_holes&&holes[(c*22U+band)*8U+block]!=0U;
        if(all_holes){
            const auto a=levels[first*8U+block],b=levels[last*8U+block];
            if(a<=0&&b<=0)continue;
            (void)ace_beta_norms_windows_i32(beta[band],count,left,right,delta);
            const auto probability=static_cast<std::int32_t>((static_cast<std::int64_t>(left)*left+0x10000000LL)>>29U);
            for(unsigned row=0;row<rows;++row){
                const auto polarity=sign();const auto second=signed_level(polarity,b);
                seed=seed*0x3557EE19U+0x6D2BD856U;
                const auto at=start+row*blocks+block;
                coefficients[first*1024U+at]=signed_level(polarity,a);
                coefficients[last*1024U+at]=static_cast<std::int32_t>(seed>>3U)<probability?second:
                    static_cast<std::int32_t>(0U-static_cast<std::uint32_t>(second));
            }
            changed[first]=changed[last]=true;
        }else for(unsigned c=first;c<=last;++c){
            const auto level=levels[c*8U+block];
            if(holes[(c*22U+band)*8U+block]==0U||level<=0)continue;
            for(unsigned row=0;row<rows;++row)
                coefficients[c*1024U+start+row*blocks+block]=signed_level(sign(),level);
            changed[c]=true;
        }
    }
    for(unsigned c=first;c<=last;++c)if(changed[c]){
        std::uint64_t energy=0;
        for(unsigned i=0;i<count;++i){const auto value=static_cast<std::int64_t>(coefficients[c*1024U+start+i]);energy+=static_cast<std::uint64_t>(value*value);}
        const auto root=ace_sqrt_windows_i64(static_cast<std::int64_t>(energy));
        const auto gain=ace_divide_windows_i32(14,norms[c*22U+band],22,static_cast<std::int32_t>(root+1U),22);
        for(unsigned i=start;i<end;++i)
            coefficients[c*1024U+i]=static_cast<std::int32_t>((static_cast<std::int64_t>(coefficients[c*1024U+i])*gain+0x20000LL)>>18U);
    }
    return true;
}

struct AceThfIntegerControl final {
    unsigned exponent=10U,format=0U,bands=22U,first=0U,last=0U,channels=1U;
    bool off=false,enabled=false;
    std::array<std::uint16_t,23> bounds{};
    std::array<std::int32_t,22> reciprocal_allocation{},reciprocal_noise{},allocation{},beta{},modes{};
};

// C9920 selects the allocation plane with the stream's storage channel count
// (CA8FF), including inactive L/R channels in Left/Right coding modes;
// the noise reciprocal does not depend on that count. Baseline mono/stereo.
inline bool ace_thf_set_common_windows_i32(AceThfIntegerControl& control,
    const unsigned rate,const unsigned channels,const unsigned exponent,
    const unsigned format,const unsigned bands) noexcept {
    if((rate!=44100U&&rate!=48000U)||channels==0U||channels>2U||
       (exponent!=7U&&exponent!=10U)||format>3U||bands>22U)return false;
    const auto& total=rate==44100U?thf_windows::kReciprocalTotalBins44100:thf_windows::kReciprocalTotalBins48000;
    control.reciprocal_noise=rate==44100U?thf_windows::kReciprocalSqrtBins44100:thf_windows::kReciprocalSqrtBins48000;
    std::copy_n(total.begin()+(channels-1U)*22U,22U,control.reciprocal_allocation.begin());
    control.exponent=exponent;control.format=format;control.bands=bands;return true;
}

// C9460 orchestration. Metadata/configuration are caller inputs; no native
// temporary energies, thresholds, noise levels or coefficients are consulted.
inline bool ace_thf_process_windows_i32(
    AceThfIntegerHistory& history,std::uint32_t& seed,
    std::vector<std::int32_t>& coefficients,const AceThfNormMatrixI32& norms,
    const AceThfIntegerControl& control) noexcept {
    if(control.channels==0U||control.channels>2U||control.bands>22U||
       control.first>control.last||control.last>=control.channels||control.format>3U||
       coefficients.size()<control.channels*1024U)return false;
    auto next=history;auto next_seed=seed;auto output=coefficients;
    if(!next.begin_frame(control.exponent,control.channels))return false;
    if(!control.off&&control.exponent==7U){
        const unsigned blocks=8U>>control.format;
        if(!ace_thf_block_energies_windows_i32(output,control.bounds,next.energies,
            control.bands,control.format,blocks,3U,control.channels))return false;
        if(next.energies.any_hole!=0U&&control.enabled){
            std::array<std::int32_t,16> offset{};
            if(!ace_thf_offset_threshold_windows_i32(next.energies.block_holes,next.energies.block_max,
                offset,blocks,control.first,control.last))return false;
            for(unsigned band=0;band<control.bands;++band){
                if(next.energies.band_holes[band]==0U)continue;
                std::array<std::int32_t,2> predicted{},allocation{},confidence{};
                std::array<std::int32_t,16> levels{};
                if(!ace_thf_predicted_norm_windows_i32(next.previous,next.older,norms,predicted,band,control.first,control.last)||
                   !ace_thf_norm_threshold_allocation_windows_i32(norms,allocation,band,control.first,control.last,
                       control.reciprocal_allocation[band],control.allocation[band])||
                   !ace_thf_low_confidence_threshold_windows_i32(next.energies.history,confidence,band,control.first,control.last,next.confidence)||
                   !ace_thf_bin_noise_levels_windows_i32(next.previous,next.older,norms,predicted,allocation,confidence,
                       offset,control.reciprocal_noise,levels,blocks,band,control.first,control.last)||
                   !ace_thf_fill_holes_windows_i32(output,next_seed,control.bounds,control.format,control.beta,control.modes,
                       levels,next.energies.bin_holes,norms,blocks,3U,band,control.first,control.last,
                       control.last-control.first+1U))return false;
            }
        }
    }
    // C9460 ignores CEB10's unsupported-exponent return.
    (void)next.update_norms(norms,control.exponent,control.bands,control.channels);
    history=std::move(next);seed=next_seed;coefficients=std::move(output);return true;
}

} // namespace dtsx

#pragma once
#include "io/p2_upmix_normalization.hpp"

namespace dtsx::io {
struct P2UpmixGlobalEnergyWorkspace final {
    std::array<std::int64_t,16> input_bands{};
    std::array<std::int64_t,128> output_bins{};
    std::array<std::int64_t,16> output_bands{};
    std::array<std::int32_t,16> band_gains{};
    std::array<std::int32_t,128> bin_gains{};
};

// Inlined4149E..41635 before group processing. Unlike output measurement, each
// component square is shifted by1. Keep each per-bin signed64 wrapping sum and
// the common630A0 reduction (each bin>>6 before summing bands).
inline void p2_upmix_measure_input_energy(const std::int32_t* spectra,const std::int32_t* slots,
    const std::int32_t* consumed,unsigned count,const unsigned* band_sizes,
    std::array<std::int64_t,128>& bins,std::array<std::int64_t,16>& bands) noexcept {
    bins.fill(0);
    for(unsigned c=0;c<count;++c)if(consumed[c]==1){
        const auto* channel=spectra+256*slots[c];
        for(unsigned i=0;i<128;++i){const auto real=static_cast<std::int64_t>(channel[i]),imag=static_cast<std::int64_t>(channel[128+i]);
            bins[i]=static_cast<std::int64_t>(static_cast<std::uint64_t>(bins[i])+(real*real>>1)+(imag*imag>>1));}
    }
    p2_upmix_normalization_detail::reduce(bins.data(),band_sizes,bands.data());
}

// Inlined Windows3E0D0 interval417D7..41D5B, after final matrix and before
// synthesis. Input bands were measured before group processing. Both channel
// passes follow compact output order, including repeated physical slots.
inline void p2_upmix_normalize_global_energy(std::int32_t* spectra,const std::int32_t* output_slots,
    const std::int32_t* processed,unsigned output_count,const P2UpmixStatisticsConfig& config,
    std::array<std::int32_t,16>& history,P2UpmixGlobalEnergyWorkspace& work) noexcept {
    using namespace p2_upmix_fft_detail;
    work.output_bins.fill(0);
    for(unsigned c=0;c<output_count;++c)if(processed[c]==1){
        const auto* channel=spectra+256*output_slots[c];
        for(unsigned i=0;i<128;++i){
            const auto real=static_cast<std::int64_t>(channel[i]),imag=static_cast<std::int64_t>(channel[128+i]);
            work.output_bins[i]=static_cast<std::int64_t>(static_cast<std::uint64_t>(work.output_bins[i])+(real*real>>3)+(imag*imag>>3));
        }
    }
    p2_upmix_normalization_detail::reduce(work.output_bins.data(),config.band_sizes.data(),work.output_bands.data());
    unsigned bin=0;
    for(unsigned band=0;band<16;++band){
        work.input_bands[band]>>=2;
        work.output_bands[band]=static_cast<std::int64_t>(static_cast<std::uint64_t>(work.output_bands[band])+8);
        const auto maximum=(std::max)(work.input_bands[band],work.output_bands[band]);
        const auto headroom=p2_upmix_normalization_detail::headroom64(maximum),shift=headroom>1?headroom-1:0;
        const auto numerator=static_cast<std::int32_t>((static_cast<std::uint64_t>(work.input_bands[band])<<shift)>>32);
        const auto denominator=static_cast<std::int32_t>((static_cast<std::uint64_t>(work.output_bands[band])<<shift)>>32);
        auto ratio=dtsx::ace_divide_windows_i32(5,numerator,1,denominator,1);
        ratio=(std::max)(13421773,(std::min)(1342177280,ratio));
        const auto coefficient=config.smoothing[ratio>history[band]?0:1];
        history[band]=add(multiply(history[band],sub(0x40000000,coefficient),30),multiply(ratio,coefficient,30));
        work.band_gains[band]=static_cast<std::int32_t>(static_cast<std::uint32_t>(dtsx::ace_sqrt_windows_i32(history[band],27))<<2);
        for(unsigned j=0;j<config.band_sizes[band];++j)work.bin_gains[bin++]=work.band_gains[band];
    }
    for(unsigned c=0;c<output_count;++c)if(processed[c]==1){
        auto* channel=spectra+256*output_slots[c];
        for(unsigned i=0;i<128;++i){channel[i]=multiply(channel[i],work.bin_gains[i],29);channel[128+i]=multiply(channel[128+i],work.bin_gains[i],29);}
    }
}
} // namespace dtsx::io

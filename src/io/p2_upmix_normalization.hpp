#pragma once

#include "io/p2_upmix_statistics.hpp"

namespace dtsx::io {

struct P2UpmixNormalizationRecord final {
    unsigned target=0,count=0;
    std::array<unsigned,28> sources{};
    std::array<std::int32_t,28> gains{}; // Q30
};
struct P2UpmixNormalizationState final {
    std::array<std::array<std::int32_t,16>,13> energy_ratio{};
};
inline void p2_reset_upmix_normalization(P2UpmixNormalizationState& state) noexcept {
    for(auto& record:state.energy_ratio)record.fill(0x40000000);
}
struct P2UpmixNormalizationWorkspace final {
    std::array<std::int64_t,128> bins{};
    std::array<std::int64_t,16> measured{};
    std::array<std::array<std::int64_t,16>,13> expected{};
    std::array<std::int32_t,16> gains{};
};

namespace p2_upmix_normalization_detail {
// D19E0/x86AF7F0 at Q30. Retain the full signed96-bit product's low64
// shifted bits without relying on compiler-specific 128-bit integers.
[[nodiscard]] inline std::int64_t multiply64(std::int64_t value,std::int32_t factor) noexcept {
    const auto low=static_cast<std::int64_t>(static_cast<std::uint32_t>(value))*factor;
    const auto high=(value>>32)*factor+static_cast<std::int64_t>(static_cast<std::uint64_t>(low)>>32);
    return static_cast<std::int64_t>((static_cast<std::uint64_t>(high)<<2)
        |(static_cast<std::uint32_t>(low)>>30));
}
[[nodiscard]] inline std::int64_t energy(const std::int32_t* channel,unsigned bin) noexcept {
    const auto real=static_cast<std::int64_t>(channel[bin]),imag=static_cast<std::int64_t>(channel[128+bin]);
    return static_cast<std::int64_t>(static_cast<std::uint64_t>(real*real)+static_cast<std::uint64_t>(imag*imag));
}
// 630A0/x8672560: shift EACH signed64 bin before the wrapping band sum.
inline void reduce(const std::int64_t* bins,const unsigned* sizes,std::int64_t* bands) noexcept {
    unsigned bin=0;
    for(unsigned b=0;b<16;++b){
        std::uint64_t sum=0;
        for(unsigned j=0;j<sizes[b];++j)sum+=static_cast<std::uint64_t>(bins[bin++]>>6);
        bands[b]=static_cast<std::int64_t>(sum);
    }
}
[[nodiscard]] inline unsigned headroom64(std::int64_t value) noexcept {
    if(!value)return 64;
    unsigned count=0;for(auto bits=static_cast<std::uint64_t>(value);!(bits&(1ULL<<63));bits<<=1)++count;
    return count;
}
} // namespace p2_upmix_normalization_detail

// Windows6E640/x867AED0. All expected energies are captured before any mixing;
// all descriptor additions precede normalization. Descriptor order matters for
// shared targets/sources. State belongs to one topology group, reset by3D220.
inline void p2_upmix_normalize_group(std::int32_t* spectra,const P2UpmixNormalizationRecord* records,
    unsigned count,P2UpmixNormalizationState& state,const P2UpmixStatisticsConfig& config,
    P2UpmixNormalizationWorkspace& work) noexcept {
    using namespace p2_upmix_fft_detail;
    using namespace p2_upmix_normalization_detail;
    for(unsigned r=0;r<count;++r){
        const auto& record=records[r];
        for(unsigned i=0;i<128;++i)work.bins[i]=energy(spectra+256*record.target,i);
        for(unsigned s=0;s<record.count;++s){
            const auto square=multiply(record.gains[s],record.gains[s],30);
            for(unsigned i=0;i<128;++i)work.bins[i]=static_cast<std::int64_t>(
                static_cast<std::uint64_t>(work.bins[i])+static_cast<std::uint64_t>(multiply64(energy(spectra+256*record.sources[s],i),square)));
        }
        reduce(work.bins.data(),config.band_sizes.data(),work.expected[r].data());
    }
    for(unsigned r=0;r<count;++r){
        const auto& record=records[r];auto* target=spectra+256*record.target;
        for(unsigned s=0;s<record.count;++s){
            const auto* source=spectra+256*record.sources[s];
            for(unsigned i=0;i<128;++i){
                target[i]=add(target[i],multiply(source[i],record.gains[s],30));
                target[128+i]=add(target[128+i],multiply(source[128+i],record.gains[s],30));
            }
        }
    }
    for(unsigned r=0;r<count;++r){
        auto* target=spectra+256*records[r].target;
        for(unsigned i=0;i<128;++i)work.bins[i]=energy(target,i);
        reduce(work.bins.data(),config.band_sizes.data(),work.measured.data());
        for(unsigned b=0;b<16;++b){
            work.measured[b]=static_cast<std::int64_t>(static_cast<std::uint64_t>(work.measured[b])+70);
            const auto maximum=(std::max)(work.expected[r][b],work.measured[b]);
            const auto headroom=headroom64(maximum);const auto shift=headroom>1?headroom-1:0;
            const auto numerator=static_cast<std::int32_t>((static_cast<std::uint64_t>(work.expected[r][b])<<shift)>>32);
            const auto denominator=static_cast<std::int32_t>((static_cast<std::uint64_t>(work.measured[b])<<shift)>>32);
            auto ratio=dtsx::ace_divide_windows_i32(2,numerator,1,denominator,1);
            ratio=(std::max)(107374184,(std::min)(0x40000000,ratio));
            auto& history=state.energy_ratio[r][b];
            const auto coefficient=config.smoothing[ratio>history?0:1];
            history=add(multiply(ratio,coefficient,30),multiply(history,sub(0x40000000,coefficient),30));
            work.gains[b]=static_cast<std::int32_t>(dtsx::ace_sqrt_windows_i32(history,30));
        }
        unsigned bin=0;
        for(unsigned b=0;b<16;++b)for(unsigned i=0;i<config.band_sizes[b];++i,++bin){
            target[bin]=multiply(target[bin],work.gains[b],30);
            target[128+bin]=multiply(target[128+bin],work.gains[b],30);
        }
    }
}

} // namespace dtsx::io

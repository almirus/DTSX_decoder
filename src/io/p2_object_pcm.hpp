#pragma once
#include "io/p2_object_gains.hpp"

namespace dtsx::io {
struct P2ObjectGainRamp final {
    std::int32_t accumulator=0,factor=0;
    unsigned fractional_bits=15;
    void set_gain(std::int32_t gain) noexcept {
        accumulator=fractional_bits<23?static_cast<std::int32_t>(static_cast<unsigned>(gain)<<(23-fractional_bits)):gain;
    }
};

// A4870. Native scalar IIR, with a Q23 accumulator for lower precisions.
inline int p2_apply_object_gain(P2ObjectGainRamp& ramp,std::int32_t target,
    const std::int32_t* input,std::int32_t* output,unsigned samples,unsigned signal_bits,
    unsigned subtract,bool snap) noexcept {
    if(subtract>1)return -10012;
    const auto promotion=ramp.fractional_bits<23?23-ramp.fractional_bits:0;
    const unsigned q=(std::max)(23U,ramp.fractional_bits);
    const auto unity=static_cast<std::int32_t>(1U<<q);
    const auto factor=static_cast<std::int32_t>(static_cast<unsigned>(ramp.factor)<<promotion);
    target=static_cast<std::int32_t>(static_cast<unsigned>(target)<<promotion);
    const auto delta=p2_hull_detail::add(unity,p2_spread_detail::negate(factor));
    const auto base=static_cast<std::int64_t>(target)*factor;
    auto current=ramp.accumulator;std::int32_t previous=0;
    for(unsigned i=0;i<samples;++i){
        previous=current;
        const auto sum=static_cast<std::uint64_t>(static_cast<std::int64_t>(current)*delta)+static_cast<std::uint64_t>(base);
        current=static_cast<std::int32_t>(static_cast<std::int64_t>(sum)>>q);
        const auto value=static_cast<std::int32_t>((static_cast<std::int64_t>(current>>promotion)*input[i]+(std::int64_t{1}<<(signal_bits-1)))>>signal_bits);
        output[i]=p2_hull_detail::add(output[i],subtract?p2_spread_detail::negate(value):value);
    }
    if(snap&&current==previous&&current!=target&&target==unity)current=target;
    ramp.accumulator=current;return 0;
}

// A43A0..A54F9. This DLL's noncoherent filters B20A0/B21E0 copy PCM;
// keep the native two-pass ordering and separate gain histories nevertheless.
struct P2ObjectPcmMixer final {
    struct Waveform final {
        std::uintptr_t id=0;
        const std::int32_t* samples=nullptr;
        std::vector<std::int32_t> coherent,noncoherent;
        std::vector<P2ObjectGainRamp> coherent_ramps,noncoherent_ramps;
        bool rendered=false;
    };
    unsigned channels=0,capacity=0,maximum_samples=0,block_samples=1,signal_bits=23,coefficient_bits=15;
    std::int32_t smoothing_factor=0;
    bool ready=false,snap_gain=false;
    std::vector<Waveform> waveforms;

    [[nodiscard]] int prepare(unsigned destinations,unsigned waveform_capacity,unsigned maximum_block,
        unsigned signal_q=23,unsigned coefficient_q=15){
        if(!destinations||!waveform_capacity||!maximum_block||signal_q<1||signal_q>31||coefficient_q<1||coefficient_q>31)return -10006;
        P2ObjectPcmMixer next;next.channels=destinations;next.capacity=waveform_capacity;next.maximum_samples=maximum_block;
        next.signal_bits=signal_q;next.coefficient_bits=coefficient_q;
        next.smoothing_factor=0x240b78>>(31-coefficient_q);*this=std::move(next);return 0;
    }
    [[nodiscard]] int register_waveform(std::uintptr_t id){
        if(find(id))return -10012;if(waveforms.size()==capacity)return -10002;
        Waveform next;next.id=id;next.coherent.assign(channels,0);next.noncoherent.assign(channels,0);
        next.coherent_ramps.assign(channels,{0,smoothing_factor,coefficient_bits});next.noncoherent_ramps=next.coherent_ramps;
        waveforms.push_back(std::move(next));return 0;
    }
    [[nodiscard]] int unregister_waveform(std::uintptr_t id){
        for(std::size_t i=0;i<waveforms.size();++i)if(waveforms[i].id==id){
            if(i+1<waveforms.size())waveforms[i]=std::move(waveforms.back());waveforms.pop_back();return 0;
        }
        return -10012;
    }
    void unregister_all() noexcept {waveforms.clear();}
    [[nodiscard]] Waveform* find(std::uintptr_t id) noexcept {
        for(auto& waveform:waveforms)if(waveform.id==id)return &waveform;return nullptr;
    }
    [[nodiscard]] int set_samples(std::uintptr_t id,const std::int32_t* samples) noexcept {
        auto* waveform=find(id);if(!waveform)return -10012;if(!samples)return -10006;
        if(waveform->samples!=samples){waveform->samples=samples;ready=true;
            for(const auto& value:waveforms)if(!value.samples)ready=false;
        }
        return 0;
    }
    [[nodiscard]] int set_gain(std::uintptr_t id,unsigned channel,std::int32_t gain,bool noncoherent) noexcept {
        auto* waveform=find(id);if(!waveform)return -10012;if(channel>=channels||gain<0)return -10006;
        auto& values=noncoherent?waveform->noncoherent:waveform->coherent;
        auto& ramps=noncoherent?waveform->noncoherent_ramps:waveform->coherent_ramps;
        if(values[channel]!=gain){values[channel]=gain;if(!waveform->rendered)ramps[channel].set_gain(gain);}
        return 0;
    }
    [[nodiscard]] int set_smoothing_factor(std::int32_t factor) noexcept {
        const auto unity=static_cast<std::int32_t>(1U<<coefficient_bits);
        if(factor<0||factor>unity)return -10006;
        if(factor!=smoothing_factor){smoothing_factor=factor;
            for(auto& waveform:waveforms)for(auto* ramps:{&waveform.coherent_ramps,&waveform.noncoherent_ramps})
                for(auto& ramp:*ramps)ramp.factor=factor;
        }
        return 0;
    }
    [[nodiscard]] int set_block_samples(unsigned samples) noexcept {
        // Native caller allocates maximum_samples; enforce that owned-memory boundary.
        if(!samples||(samples&(samples-1U))||samples>maximum_samples)return -10006;
        block_samples=samples;return 0;
    }
    [[nodiscard]] int render(const std::int32_t* const* bed,std::int32_t* const* output,
        unsigned clip=0,unsigned subtract=0){
        if(!ready||!bed||!output||subtract>1)return -10006;
        for(unsigned channel=0;channel<channels;++channel)if(!bed[channel]||!output[channel])return -10006;
        if(waveforms.empty())return 0;
        for(const auto& waveform:waveforms)if(!waveform.samples)return -10006;
        std::vector<std::vector<std::int32_t>> input;
        for(const auto& waveform:waveforms)input.emplace_back(waveform.samples,waveform.samples+block_samples);
        std::vector<std::vector<std::int32_t>> noncoherent(channels,std::vector<std::int32_t>(block_samples));
        for(std::size_t i=0;i<waveforms.size();++i)for(unsigned channel=0;channel<channels;++channel){auto& waveform=waveforms[i];
            auto& ramp=waveform.noncoherent_ramps[channel];
            if(waveform.noncoherent[channel]||ramp.accumulator)
                (void)p2_apply_object_gain(ramp,waveform.noncoherent[channel],input[i].data(),noncoherent[channel].data(),block_samples,coefficient_bits,0,snap_gain);
        }
        for(unsigned channel=0;channel<channels;++channel)for(unsigned i=0;i<block_samples;++i)
            output[channel][i]=p2_hull_detail::add(bed[channel][i],subtract?p2_spread_detail::negate(noncoherent[channel][i]):noncoherent[channel][i]);
        for(std::size_t i=0;i<waveforms.size();++i)for(unsigned channel=0;channel<channels;++channel){auto& waveform=waveforms[i];
            auto& ramp=waveform.coherent_ramps[channel];
            if(waveform.coherent[channel]||ramp.accumulator)
                (void)p2_apply_object_gain(ramp,waveform.coherent[channel],input[i].data(),output[channel],block_samples,coefficient_bits,subtract,snap_gain);
        }
        for(auto& waveform:waveforms)waveform.rendered=true;
        if(clip&1U){const auto minimum=static_cast<std::int32_t>(-(std::int64_t{1}<<signal_bits));
            const auto maximum=static_cast<std::int32_t>((std::int64_t{1}<<signal_bits)-1);
            for(unsigned channel=0;channel<channels;++channel)for(unsigned i=0;i<block_samples;++i)
                output[channel][i]=(std::max)(minimum,(std::min)(maximum,output[channel][i]));
        }
        return 0;
    }
};

// 813A0: calculate and install each bank before rendering. A failed gain
// calculation retains preceding setter writes and never advances PCM ramps.
struct P2ObjectWaveformRenderer final {
    P2ObjectGainCalculator gains;
    P2ObjectPcmMixer mixer;
    bool gains_disabled=false;

    template<class Layout>
    [[nodiscard]] int prepare(const Layout& layout,unsigned waveform_capacity,unsigned maximum_samples,
        unsigned signal_bits=23,unsigned coefficient_bits=15){
        P2ObjectWaveformRenderer next;
        auto status=next.gains.prepare(layout,16,0x6400000U,coefficient_bits);if(status<0)return status;
        status=next.mixer.prepare(static_cast<unsigned>(next.gains.positions.size()),waveform_capacity,maximum_samples,signal_bits,coefficient_bits);
        if(status<0)return status;*this=std::move(next);return 0;
    }
    [[nodiscard]] int render(std::vector<P2ObjectWaveformGains>& waveforms,
        const std::int32_t* const* bed,std::int32_t* const* output,unsigned clip=0,unsigned subtract=0){
        const auto status=gains.calculate_and_store(waveforms,[&](std::size_t index,unsigned channel,std::int32_t gain,bool nc){
            return mixer.set_gain(waveforms[index].id,channel,gain,nc);
        },gains_disabled);
        return status<0?status:mixer.render(bed,output,clip,subtract);
    }
};
} // namespace dtsx::io

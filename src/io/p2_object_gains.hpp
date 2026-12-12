#pragma once
#include "io/p2_generic_panner.hpp"
#include "io/p2_downmix.hpp"

namespace dtsx::io {
struct P2ObjectSourceGains final {
    P2SourcePosition position{10,{0,0,0x40000000}};
    std::int32_t gain=32768;
    std::int32_t snap_tolerance=0;
    unsigned width=0,height=0;
    std::int32_t roll=0;
    unsigned power_weights=0,constant_power=1;
    std::uint8_t flags=4; // noncoherent/preserve-separation/dirty
    std::vector<std::int32_t> cached;
};

struct P2ObjectWaveformGains final {
    std::uintptr_t id=0;
    std::vector<P2ObjectSourceGains> points,extended;
    std::vector<std::int32_t> coherent,noncoherent;
};

// 7FAB0: per-waveform source gains, before the complex channel PCM mixer.
// Point and extended source flags intentionally select opposite gain banks.
struct P2ObjectGainCalculator final {
    P2LayoutPanner panner;
    unsigned coefficient_bits=15;
    std::vector<unsigned> fullrange;
    std::vector<P2Vector3> positions;

private:
    static unsigned count(const P2ChannelLayout& layout){return layout.channel_count();}
    static unsigned count(const P2ExplicitChannelLayout& layout){return static_cast<unsigned>(layout.channels.size());}
    static int position(const P2ChannelLayout& layout,unsigned channel,P2SourcePosition& output){
        P2SourcePosition polar{10,{}};const auto status=layout.polar_position(channel,polar.coordinates);
        return status<0?status:p2_convert_source_position(polar,output);
    }
    static int position(const P2ExplicitChannelLayout& layout,unsigned channel,P2SourcePosition& output){
        return layout.position(channel,output);
    }
    [[nodiscard]] int source_gains(P2ObjectSourceGains& source,bool extended) const {
        auto& gains=source.cached;
        const auto unity=p2_downmix_detail::precision(32768,15,static_cast<int>(coefficient_bits));
        P2SourcePosition polar{10,{}};
        if(extended){const auto status=p2_convert_source_position(source.position,polar);if(status<0)return status;}
        else polar=source.position;
        if(fullrange.size()==1){
            std::fill(gains.begin(),gains.end(),0);gains[fullrange[0]]=unity;
        }else{
            // Native point path reads the stored polar words directly.
            const auto status=panner.pan(polar.coordinates[0],polar.coordinates[1],extended?source.width:0,
                extended?source.height:0,extended?source.roll:0,gains,
                source.power_weights,source.constant_power,(source.flags>>1)&1U);
            if(status<0)return status;
        }
        if(!extended&&source.snap_tolerance>0){
            const auto radians=static_cast<std::int32_t>((static_cast<std::int64_t>(source.snap_tolerance)*0x23be8d4LL+0x40000000LL)>>31);
            const auto limit=static_cast<std::int32_t>((static_cast<std::int64_t>(radians)*radians+0x200000LL)>>22)>>2;
            const auto& point=source.position.coordinates;
            const auto cart=p2_point_on_sphere(p2_hull_detail::turns(point[0]),p2_hull_detail::turns(point[1]),point[2]);
            unsigned selected=static_cast<unsigned>(positions.size());std::int32_t closest=0x7a120000;
            for(const auto channel:fullrange){std::int32_t distance=0;
                for(unsigned lane=0;lane<3;++lane){
                    const auto delta=p2_hull_detail::add(cart[lane],p2_spread_detail::negate(positions[channel][lane]));
                    const auto square=static_cast<std::int32_t>((static_cast<std::int64_t>(delta)*delta+0x2000000000LL)>>38);
                    distance=p2_hull_detail::add(distance,square);
                }
                if(distance<=limit&&(distance>>11)<closest){selected=channel;closest=distance>>11;}
            }
            if(selected<positions.size()){std::fill(gains.begin(),gains.end(),0);gains[selected]=unity;}
        }
        source.flags&=~4U;
        return 0;
    }

public:
    template<class Layout>
    [[nodiscard]] int prepare(const Layout& layout,unsigned epsilon=16,unsigned elevation_limit=0x6400000U,unsigned q=15){
        if(epsilon>0x4189U||elevation_limit>0x167fffffU||q<1||q>31)return -10006;
        P2ObjectGainCalculator next;next.coefficient_bits=q;next.positions.resize(count(layout));
        for(unsigned i=0;i<next.positions.size();++i){unsigned label=0;
            auto status=layout.label_at(i,label);if(status<0)return status;
            if(P2ExplicitChannelLayout::is_lfe(label))continue;
            P2SourcePosition cart;status=position(layout,i,cart);if(status<0)return status;
            next.fullrange.push_back(i);next.positions[i]=cart.coordinates;
        }
        if(next.fullrange.empty())return -10012;
        if(next.fullrange.size()!=1){const auto status=next.panner.prepare(layout,epsilon,elevation_limit,q);if(status<0)return status;}
        *this=std::move(next);return 0;
    }

    [[nodiscard]] int calculate(std::vector<P2ObjectWaveformGains>& waveforms,bool disabled=false) const {
        return calculate_and_store(waveforms,[](std::size_t,unsigned,std::int32_t,bool){return 0;},disabled);
    }

    template<class Store>
    [[nodiscard]] int calculate_and_store(std::vector<P2ObjectWaveformGains>& waveforms,Store&& store,bool disabled=false) const {
        if(disabled)return 0;
        const auto channels=positions.size();
        // Validate owned storage before mutation; native registration owns these sizes.
        for(const auto& waveform:waveforms){
            if(waveform.points.size()>255||waveform.extended.size()>255)return -10006;
            if(waveform.coherent.size()!=channels||waveform.noncoherent.size()!=channels)return -10006;
            for(const auto* sources:{&waveform.points,&waveform.extended})
                for(const auto& source:*sources)if(source.cached.size()!=channels)return -10006;
        }
        for(std::size_t index=0;index<waveforms.size();++index){auto& waveform=waveforms[index];
            if(waveform.points.empty()&&waveform.extended.empty())continue;
            std::vector<std::int32_t> coherent(channels),noncoherent(channels);
            for(unsigned extended=0;extended<2;++extended)
                for(auto& source:extended?waveform.extended:waveform.points){
                    if(source.flags&4U){const auto status=source_gains(source,extended!=0);if(status<0)return status;}
                    auto& output=((source.flags&1U)!=extended)?noncoherent:coherent;
                    for(unsigned channel=0;channel<channels;++channel){
                        const auto contribution=static_cast<std::int32_t>((static_cast<std::int64_t>(source.cached[channel])*source.gain+(std::int64_t{1}<<(coefficient_bits-1)))>>coefficient_bits);
                        output[channel]=p2_hull_detail::add(output[channel],contribution);
                    }
                }
            for(unsigned channel=0;channel<channels;++channel){
                if(coherent[channel]<0)return -10006;
                auto status=store(index,channel,coherent[channel],false);if(status<0)return status;
                waveform.coherent[channel]=coherent[channel];
                if(noncoherent[channel]<0)return -10006;
                status=store(index,channel,noncoherent[channel],true);if(status<0)return status;
                waveform.noncoherent[channel]=noncoherent[channel];
            }
        }
        return 0;
    }
};
} // namespace dtsx::io

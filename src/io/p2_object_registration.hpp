#pragma once
#include "io/p2_object_renderer.hpp"

namespace dtsx::io {
// Decoded renderer metadata consumed by 4D930, not an on-wire grammar.
struct P2ObjectRenderRegistration final {
    std::uint32_t id=0;
    unsigned selector=0;
    bool positions_present=false;
    std::vector<std::uint8_t> sources_per_waveform;
    std::uint32_t active_positions=0,extended_sources=0;
    std::uint64_t position_types=0;
    std::vector<unsigned> radius_codes;
};

// 4D930. Existing IDs retain their registration and the caller's direct mask.
// Source masks address the concatenated source list, not waveform indices.
[[nodiscard]] inline bool p2_register_render_object(P2ObjectRenderer& renderer,
    const P2ObjectRenderRegistration& object,unsigned mode,std::uint32_t& direct_mask){
    for(const auto& value:renderer.objects)if(value.id==object.id)return true;
    // Native caller supplies at most32 rows to the fixed registration workspace.
    if(object.sources_per_waveform.size()>32)return false;
    unsigned counts[32][2]{};direct_mask=0;
    if((mode==0&&object.selector<=1)||(mode==2&&object.selector==0)){
        unsigned source=0;
        for(std::size_t waveform=0;waveform<object.sources_per_waveform.size();++waveform)
            for(unsigned i=0;i<object.sources_per_waveform[waveform];++i,++source){
                const auto bit=std::uint32_t{1}<<(source&31U);
                const auto type=static_cast<unsigned>(object.position_types>>((source&31U)*2))&3U;
                bool direct=false;
                if(mode==2)direct=object.selector<=1&&(!object.positions_present||!(object.active_positions&bit));
                else if(object.selector<=1&&!(object.active_positions&bit)){
                    if(source>=object.radius_codes.size())return false;
                    direct=object.radius_codes[source]!=64;
                }
                if(direct||type>=2)direct_mask|=bit;
                else ++counts[waveform][(object.extended_sources&bit)!=0];
            }
    }
    return renderer.register_object(object.id,static_cast<unsigned>(object.sources_per_waveform.size()),counts)==0;
}

// 4DBB0. A null record terminates each native lookup, and ID0 is skipped.
[[nodiscard]] inline bool p2_prune_render_objects(P2ObjectRenderer& renderer,
    const P2ObjectRenderRegistration* const* active,std::size_t count){
    if(count&&!active)return false;
    std::vector<std::uintptr_t> removed;
    for(const auto& object:renderer.objects){
        if(!object.id)continue;
        bool found=false;
        for(std::size_t i=0;i<count&&active[i];++i)
            if(active[i]->id==static_cast<std::uint32_t>(object.id)){found=true;break;}
        if(!found)removed.push_back(object.id);
    }
    for(const auto id:removed)if(renderer.unregister_object(id)<0)return false;
    return true;
}
} // namespace dtsx::io

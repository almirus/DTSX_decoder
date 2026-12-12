#pragma once
#include "io/p2_object_pcm.hpp"

namespace dtsx::io {
// 81020/83300: logical sources compact stably; the PCM mixer swaps its last
// waveform into the removed slot and keeps the surviving waveform's ramps.
struct P2ObjectRenderer final {
    struct Object final {std::uintptr_t id;unsigned waveforms;};
    enum class SourceParameter {Gain,SnapTolerance,Width,Height,Roll,Normalization,PreserveSeparation,Noncoherent};
    P2ObjectWaveformRenderer renderer;
    std::vector<Object> objects;
    std::vector<P2ObjectWaveformGains> waveforms;
    unsigned object_capacity=0,point_capacity=0,extended_capacity=0;
    std::uint32_t next_waveform_id=0;

    template<class Layout>
    [[nodiscard]] int prepare(const Layout& layout,unsigned objects_max,unsigned waveforms_max,
        unsigned points_max,unsigned extended_max,unsigned maximum_samples,unsigned signal_bits=23,unsigned coefficient_bits=15){
        if(!objects_max)return -10006;
        P2ObjectRenderer next;
        const auto status=next.renderer.prepare(layout,waveforms_max,maximum_samples,signal_bits,coefficient_bits);
        if(status<0)return status;
        next.object_capacity=objects_max;next.point_capacity=points_max;next.extended_capacity=extended_max;
        *this=std::move(next);return 0;
    }
    [[nodiscard]] int register_object(std::uintptr_t id,unsigned count,const unsigned (*sources)[2]){
        for(const auto& object:objects)if(object.id==id)return -10012;
        if(!sources||!count||count>255)return -10006;
        unsigned points=0,extended=0;
        for(unsigned i=0;i<count;++i){
            if(sources[i][0]>255||sources[i][1]>255)return -10006;
            points+=sources[i][0];extended+=sources[i][1];
        }
        if(objects.size()>=object_capacity||count>renderer.mixer.capacity-waveforms.size())return -10002;
        for(const auto& waveform:waveforms){points+=static_cast<unsigned>(waveform.points.size());extended+=static_cast<unsigned>(waveform.extended.size());}
        if(points>point_capacity||extended>extended_capacity)return -10002;
        const auto channels=renderer.gains.positions.size();
        P2ObjectSourceGains source;
        source.gain=p2_downmix_detail::precision(32768,15,static_cast<int>(renderer.gains.coefficient_bits));
        source.cached.assign(channels,0);
        for(unsigned i=0;i<count;++i){
            P2ObjectWaveformGains waveform;waveform.id=next_waveform_id++;
            const auto status=renderer.mixer.register_waveform(waveform.id);if(status<0)return status;
            waveform.points.assign(sources[i][0],source);waveform.extended.assign(sources[i][1],source);
            waveform.coherent.assign(channels,0);waveform.noncoherent.assign(channels,0);
            waveforms.push_back(std::move(waveform));
        }
        objects.push_back({id,count});return 0;
    }
    [[nodiscard]] int unregister_object(std::uintptr_t id){
        std::size_t first=0;
        for(std::size_t i=0;i<objects.size();++i){
            const auto count=objects[i].waveforms;
            if(objects[i].id==id){
                for(std::size_t j=first;j<first+count;++j){
                    const auto status=renderer.mixer.unregister_waveform(waveforms[j].id);if(status<0)return status;
                }
                waveforms.erase(waveforms.begin()+first,waveforms.begin()+first+count);
                objects.erase(objects.begin()+i);return 0;
            }
            first+=count;
        }
        return -10012;
    }
    void unregister_all() noexcept {objects.clear();waveforms.clear();renderer.mixer.unregister_all();}
    // 81430/82250: compare in the incoming coordinate type before storing;
    // an equal position keeps the old type, words and dirty flag.
    [[nodiscard]] int set_source_position(std::uintptr_t id,unsigned waveform,unsigned index,bool extended,
        const P2SourcePosition* position){
        P2ObjectSourceGains* source=nullptr;
        const auto status=find_source(id,waveform,index,extended,source);if(status<0)return status;
        if(!position||!p2_coordinate_detail::valid_position(*position))return -10006;
        P2SourcePosition previous{position->type,{}};
        auto result=p2_convert_source_position(source->position,previous);if(result<0)return result;
        unsigned equal=0;result=p2_source_positions_equal(*position,previous,16,equal);if(result<0)return result;
        if(!equal){source->position=*position;source->flags|=4;}return 0;
    }
    // 81660..82D14. Gain/bank changes reuse geometry; other changed controls
    // invalidate it. Validation follows object/waveform/source lookup.
    [[nodiscard]] int set_source_parameter(std::uintptr_t id,unsigned waveform,unsigned index,bool extended,
        SourceParameter parameter,std::int32_t value){
        P2ObjectSourceGains* source=nullptr;
        const auto status=find_source(id,waveform,index,extended,source);if(status<0)return status;
        const auto update=[&](auto& field,auto next,bool dirty=true){
            if(field!=next){field=next;if(dirty)source->flags|=4;}return 0;
        };
        const auto word=static_cast<unsigned>(value);
        switch(parameter){
        case SourceParameter::Gain:return value<0?-10006:update(source->gain,value,false);
        case SourceParameter::SnapTolerance:return extended||word>0x5a000000U?-10006:update(source->snap_tolerance,value);
        case SourceParameter::Width:return !extended||word>0x5a000000U?-10006:update(source->width,word);
        case SourceParameter::Height:return !extended||word>0x5a000000U?-10006:update(source->height,word);
        case SourceParameter::Roll:return !extended?-10006:update(source->roll,value);
        case SourceParameter::Normalization:return word>1?-10006:update(source->constant_power,word);
        case SourceParameter::PreserveSeparation:
        case SourceParameter::Noncoherent:{
            if(word>1)return -10006;
            const unsigned bit=parameter==SourceParameter::PreserveSeparation?2U:1U;
            if(((source->flags&bit)!=0)!=(word!=0)){
                source->flags=static_cast<std::uint8_t>((source->flags&~bit)|(word?bit:0));
                if(bit==2)source->flags|=4;
            }
            return 0;
        }
        }
        return -10006;
    }
    [[nodiscard]] int set_samples(std::uintptr_t id,unsigned waveform,const std::int32_t* samples){
        P2ObjectWaveformGains* found=nullptr;
        const auto status=find_waveform(id,waveform,found);return status<0?status:renderer.mixer.set_samples(found->id,samples);
    }
    // 82F10/830E0: direct banks require zero sources, unless calculation is disabled.
    [[nodiscard]] int set_waveform_gain(std::uintptr_t id,unsigned waveform,unsigned channel,std::int32_t gain,bool noncoherent){
        P2ObjectWaveformGains* found=nullptr;
        const auto status=find_waveform(id,waveform,found);if(status<0)return status;
        if((!found->points.empty()||!found->extended.empty())&&!renderer.gains_disabled)return -10006;
        return renderer.mixer.set_gain(found->id,channel,gain,noncoherent);
    }
    [[nodiscard]] int render(const std::int32_t* const* bed,std::int32_t* const* output,unsigned clip=0,unsigned subtract=0){
        return renderer.render(waveforms,bed,output,clip,subtract);
    }
private:
    [[nodiscard]] int find_waveform(std::uintptr_t id,unsigned waveform,P2ObjectWaveformGains*& found){
        std::size_t first=0;
        for(const auto& object:objects){
            if(object.id==id){if(waveform>=object.waveforms)return -10006;found=&waveforms[first+waveform];return 0;}
            first+=object.waveforms;
        }
        return -10012;
    }
    [[nodiscard]] int find_source(std::uintptr_t id,unsigned waveform,unsigned index,bool extended,P2ObjectSourceGains*& found){
        P2ObjectWaveformGains* value=nullptr;
        const auto status=find_waveform(id,waveform,value);if(status<0)return status;
        auto& sources=extended?value->extended:value->points;
        if(index>=sources.size())return -10006;found=&sources[index];return 0;
    }
};
} // namespace dtsx::io

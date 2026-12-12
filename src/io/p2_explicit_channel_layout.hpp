#pragma once
#include "io/p2_channel_layout.hpp"
#include "io/p2_object_coordinates.hpp"
#include <vector>

namespace dtsx::io {
struct P2ChannelDescriptor final {
    std::uint32_t label=0;
    P2SourcePosition position;
};
static_assert(sizeof(P2ChannelDescriptor)==20);

// 39460 uses raw angle differences, not a wrapped azimuth or nearest speaker.
[[nodiscard]] inline int p2_position_speaker_bit(const P2SourcePosition& position,
    unsigned& found,unsigned& bit) noexcept {
    found=0;
    P2SourcePosition polar{10,{}};
    const auto status=p2_convert_source_position(position,polar);if(status<0)return status;
    const auto within=[](std::int32_t a,std::int32_t b,std::int32_t epsilon){
        const auto delta=p2_hull_detail::add(a,p2_spread_detail::negate(b));
        return (delta<0?p2_spread_detail::negate(delta):delta)<=epsilon;
    };
    if(!within(polar.coordinates[2],0x40000000,0x431))return 0;
    for(unsigned i=0;i<32;++i){
        const auto& p=p2_layout_tables::positions[i];
        if(within(polar.coordinates[0],p[0],4)&&within(polar.coordinates[1],p[1],4)){
            found=1;bit=1U<<i;return 0;
        }
    }
    return 0;
}

// Owned type0 channel layout. No pointers into the reference DLL or another
// layout. Labels0 are anonymous; labels6/17 designate the two LFE channels.
struct P2ExplicitChannelLayout final {
    std::vector<P2ChannelDescriptor> channels;

    // 35380/39DF0: known labels override coordinates; an unrecognized
    // anonymous position leaves the caller's old mask intact.
    [[nodiscard]] int physical_layout(unsigned& found,unsigned& mask) const noexcept {
        const auto status=require_valid();if(status<0)return status;
        unsigned result=0,recognized=1;
        for(const auto& channel:channels){
            unsigned bit=0;
            if(channel.label){
                bool mapped=false;
                for(unsigned i=0;i<32;++i)if(p2_layout_tables::labels[i]==channel.label){bit=1U<<i;mapped=true;break;}
                if(!mapped)return -10012;
            }else{
                const auto result_status=p2_position_speaker_bit(channel.position,recognized,bit);
                if(result_status<0)return result_status;
                if(!recognized)break;
            }
            result|=bit;
        }
        found=recognized;if(found)mask=result;return 0;
    }

    // BAC0: validate every position, then ordered pairs. Equal nonzero labels
    // and coincident positions invalidate the layout without an error status.
    // Mixed position types convert into the first type and compare at epsilon16.
    [[nodiscard]] int validate(unsigned& valid) const noexcept {
        if(channels.empty()){valid=0;return 0;}
        for(const auto& channel:channels)if(!p2_coordinate_detail::valid_position(channel.position)){
            valid=0;return 0;
        }
        for(std::size_t i=0;i<channels.size();++i)for(std::size_t j=0;j<channels.size();++j){
            if(i==j)continue;
            const auto& a=channels[i];const auto& b=channels[j];
            if(a.label&&a.label==b.label){valid=0;return 0;}
            P2SourcePosition converted;converted.type=a.position.type;
            auto status=p2_convert_source_position(b.position,converted);
            if(status<0)return status;
            unsigned equal=0;
            status=p2_source_positions_equal(a.position,converted,a.position.type==b.position.type?0U:16U,equal);
            if(status<0)return status;
            if(equal){valid=0;return 0;}
        }
        valid=1;return 0;
    }

    [[nodiscard]] int require_valid() const noexcept {
        unsigned valid=0;const auto status=validate(valid);
        return status<0?status:valid?0:-10012;
    }
    [[nodiscard]] static bool is_lfe(std::uint32_t label) noexcept {return label==6||label==17;}
    [[nodiscard]] int channel_count(unsigned& count) const noexcept {
        const auto status=require_valid();if(status<0)return status;
        count=static_cast<unsigned>(channels.size());return 0;
    }
    [[nodiscard]] int fullrange_count(unsigned& count) const noexcept {
        const auto status=require_valid();if(status<0)return status;
        count=0;for(const auto& c:channels)count+=!is_lfe(c.label);return 0;
    }
    [[nodiscard]] int lfe_count(unsigned& count) const noexcept {
        const auto status=require_valid();if(status<0)return status;
        count=0;for(const auto& c:channels)count+=is_lfe(c.label);return 0;
    }
    [[nodiscard]] int label_at(unsigned index,unsigned& label) const noexcept {
        const auto status=require_valid();if(status<0)return status;
        if(index>=channels.size())return -10006;
        label=channels[index].label;return 0;
    }
    [[nodiscard]] int fullrange_at(unsigned index,unsigned& fullrange) const noexcept {
        const auto status=require_valid();if(status<0)return status;
        if(index>=channels.size())return -10006;
        fullrange=!is_lfe(channels[index].label);return 0;
    }
    [[nodiscard]] int find_label(unsigned label,unsigned& found,unsigned& index) const noexcept {
        const auto status=require_valid();if(status<0)return status;
        if(!label)return -10006;
        for(unsigned i=0;i<channels.size();++i)if(channels[i].label==label){found=1;index=i;return 0;}
        found=0;return 0;
    }
    [[nodiscard]] int position(unsigned index,P2SourcePosition& output) const noexcept {
        const auto status=require_valid();if(status<0)return status;
        if(!p2_coordinate_detail::valid_type(output.type)||index>=channels.size())return -10006;
        return p2_convert_source_position(channels[index].position,output);
    }

    // 35170 compares fullrange labels, not positions or channel ordering.
    // An anonymous fullrange label propagates find_label's error after the
    // result has already been set to1, matching native's partial output.
    [[nodiscard]] int same_fullrange(const P2ExplicitChannelLayout& other,unsigned& equal) const noexcept {
        auto status=require_valid();if(status<0)return status;
        status=other.require_valid();if(status<0)return status;
        unsigned a=0,b=0;
        status=fullrange_count(a);if(status<0)return status;
        status=other.fullrange_count(b);if(status<0)return status;
        if(a!=b){equal=0;return 0;}
        equal=1;
        for(const auto& channel:channels){
            if(is_lfe(channel.label))continue;
            unsigned found=0,index=0;
            status=other.find_label(channel.label,found,index);if(status<0)return status;
            if(!found){equal=0;return 0;}
        }
        return 0;
    }

    // 7A630: skip LFE, obtain polar coordinates, force unit radius and
    // convert to Cartesian Q30. Writes completed rows before a later error;
    // the returned count advances only after the whole layout succeeds.
    [[nodiscard]] int prepare_directions(P2Vector3* output,std::size_t capacity,unsigned& count) const noexcept {
        const auto status=require_valid();if(status<0)return status;
        unsigned needed=0;for(const auto& c:channels)needed+=!is_lfe(c.label);
        if(needed>capacity||(needed&&!output))return -10006;
        unsigned written=0;
        for(unsigned i=0;i<channels.size();++i){
            if(is_lfe(channels[i].label))continue;
            P2SourcePosition polar{10,{}},cartesian;
            auto result=position(i,polar);if(result<0)return result;
            polar.coordinates[2]=0x40000000;
            result=p2_convert_source_position(polar,cartesian);if(result<0)return result;
            output[written++]=cartesian.coordinates;
        }
        count=written;return 0;
    }
};
}

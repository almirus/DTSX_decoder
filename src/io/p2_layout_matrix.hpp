#pragma once

#include "io/p2_channel_layout.hpp"
#include "io/p2_downmix.hpp"
#include "io/p2_generic_panner.hpp"

namespace dtsx::io {

namespace p2_layout_detail {
inline int valid(const P2ChannelLayout& layout) noexcept {return layout.valid()?0:-10012;}
inline int valid(const P2ExplicitChannelLayout& layout) noexcept {return layout.require_valid();}
inline unsigned count(const P2ChannelLayout& layout) noexcept {return layout.channel_count();}
inline unsigned count(const P2ExplicitChannelLayout& layout) noexcept {return static_cast<unsigned>(layout.channels.size());}
inline unsigned lfe_count(const P2ChannelLayout& layout) noexcept {return layout.lfe_count();}
inline unsigned lfe_count(const P2ExplicitChannelLayout& layout) noexcept {
    unsigned n=0;for(const auto& c:layout.channels)n+=P2ExplicitChannelLayout::is_lfe(c.label);return n;
}

template<class Source,class Destination>
int route_lfe(const Source& source,const Destination& destination,P2DownmixMatrix& matrix,bool normalize_split) {
    const auto source_lfe=lfe_count(source),destination_lfe=lfe_count(destination);
    if(source_lfe>2||destination_lfe>2)return -10006;
    if(!source_lfe||!destination_lfe)return 0;
    const auto unity=static_cast<std::int32_t>(1U<<matrix.fractional_bits);
    if(source_lfe==destination_lfe){
        for(unsigned label:{6U,17U}){
            unsigned sf=0,si=0,df=0,di=0;
            auto status=source.find_label(label,sf,si);if(status<0)return status;
            status=destination.find_label(label,df,di);if(status<0)return status;
            if(sf!=df)return -10012;
            if(sf)matrix.coefficients[si][di]=unity;
        }
    }else{
        const auto gain=source_lfe<destination_lfe&&normalize_split
            ?p2_downmix_detail::precision(23170,15,matrix.fractional_bits):unity;
        for(unsigned i=0;i<count(source);++i){
            unsigned label=0;auto status=source.label_at(i,label);if(status<0)return status;
            if(!P2ExplicitChannelLayout::is_lfe(label))continue;
            for(unsigned j=0;j<count(destination);++j){
                status=destination.label_at(j,label);if(status<0)return status;
                if(P2ExplicitChannelLayout::is_lfe(label))matrix.coefficients[i][j]=gain;
            }
        }
    }
    return 0;
}

// 2FB18/2FBC4: errors after allocation must publish the partially written native matrix.
template<class Source,class Destination>
int make_matching_matrix(const Source& source,const Destination& destination,
    unsigned signal_bits,unsigned coefficient_bits,bool normalize_lfe_split,P2DownmixMatrix& result) {
    auto status=valid(source);if(status<0)return status;
    status=valid(destination);if(status<0)return status;
    if(signal_bits<1||signal_bits>31||coefficient_bits<1||coefficient_bits>31)return -10006;
    P2DownmixMatrix next;
    next.fractional_bits=coefficient_bits;
    next.unity_coefficient=0; //305A0 always multiplies, including negative Q31 unity.
    next.clip_minimum=static_cast<std::int32_t>(0U-(1U<<signal_bits));
    next.clip_maximum=static_cast<std::int32_t>((1U<<signal_bits)-1U);
    const auto inputs=count(source),outputs=count(destination);
    next.coefficients.assign(inputs,std::vector<std::int32_t>(outputs));
    const auto fail=[&](int error){result=std::move(next);return error;};
    const auto source_lfe=lfe_count(source),destination_lfe=lfe_count(destination);
    if(inputs-source_lfe!=outputs-destination_lfe)return fail(-10012);
    for(unsigned i=0;i<inputs;++i){
        unsigned label=0;status=source.label_at(i,label);if(status<0)return fail(status);
        if(P2ExplicitChannelLayout::is_lfe(label))continue;
        unsigned found=0,index=0;
        status=destination.find_label(label,found,index);if(status<0)return fail(status);
        if(!found)return fail(-10012);
    }
    for(unsigned i=0;i<inputs;++i){
        unsigned label=0;status=source.label_at(i,label);if(status<0)return fail(status);
        if(P2ExplicitChannelLayout::is_lfe(label))continue;
        unsigned found=0,index=0;
        status=destination.find_label(label,found,index);if(status<0)return fail(status);
        if(!found)return fail(-10012);
        next.coefficients[i][index]=p2_downmix_detail::precision(32768,15,coefficient_bits);
    }
    status=route_lfe(source,destination,next,normalize_lfe_split);if(status<0)return fail(status);
    result=std::move(next);return 0;
}
}

[[nodiscard]] inline int p2_make_matching_layout_matrix(const P2ExplicitChannelLayout& source,
    const P2ExplicitChannelLayout& destination,unsigned signal_bits,unsigned coefficient_bits,
    bool normalize_lfe_split,P2DownmixMatrix& result) {
    return p2_layout_detail::make_matching_matrix(source,destination,signal_bits,coefficient_bits,normalize_lfe_split,result);
}
[[nodiscard]] inline int p2_make_matching_layout_matrix(const P2ExplicitChannelLayout& source,
    const P2ChannelLayout& destination,unsigned signal_bits,unsigned coefficient_bits,
    bool normalize_lfe_split,P2DownmixMatrix& result) {
    return p2_layout_detail::make_matching_matrix(source,destination,signal_bits,coefficient_bits,normalize_lfe_split,result);
}
[[nodiscard]] inline int p2_make_matching_layout_matrix(const P2ChannelLayout& source,
    const P2ExplicitChannelLayout& destination,unsigned signal_bits,unsigned coefficient_bits,
    bool normalize_lfe_split,P2DownmixMatrix& result) {
    return p2_layout_detail::make_matching_matrix(source,destination,signal_bits,coefficient_bits,normalize_lfe_split,result);
}

// Windows 30320. Unlike the table downmixer, the general layout engine
// rejects negative coefficients before normalizing each output column.
[[nodiscard]] inline int p2_normalize_layout_matrix(P2DownmixMatrix& matrix,
    unsigned mode, std::int32_t& scalar) noexcept {
    using namespace p2_downmix_detail;
    if (matrix.fractional_bits < 1 || matrix.fractional_bits > 31) return -10006;
    const auto outputs = matrix.coefficients.empty() ? 0U : matrix.coefficients.front().size();
    for (const auto& row : matrix.coefficients)
        if (row.size() != outputs) return -10006;
    for (const auto& row : matrix.coefficients)
        for (const auto value : row) if (value < 0) return -10012;
    if (mode > 1) return -10012;
    const auto unity = precision(32768, 15, matrix.fractional_bits);
    std::uint64_t maximum = mode ? static_cast<std::uint64_t>(static_cast<std::int64_t>(unity) * unity)
        : static_cast<std::uint64_t>(static_cast<std::int64_t>(unity));
    for (std::size_t out = 0; out < outputs; ++out) {
        std::uint64_t sum = 0;
        for (const auto& row : matrix.coefficients) {
            const auto value = static_cast<std::int64_t>(row[out]);
            sum += static_cast<std::uint64_t>(mode ? value * value : value);
        }
        const auto magnitude = absolute(sum);
        if (static_cast<std::int64_t>(magnitude) > static_cast<std::int64_t>(maximum)) maximum = magnitude;
    }
    const auto divisor = mode ? static_cast<std::int32_t>(root(maximum)) : static_cast<std::int32_t>(maximum);
    if (divisor)
        for (auto& row : matrix.coefficients)
            for (auto& value : row) value = divide(value, divisor, matrix.fractional_bits);
    scalar = divisor;
    matrix.saturation_prevention_scalar = divisor;
    return 0;
}

// Confirmed non-panner branch of 2F530: matching fullrange sets plus the
// separate LFE routing at 2FBC4. The caller must check same_fullrange first.
// Changed fullrange sets use the separate point-panner matrix builder below.
[[nodiscard]] inline int p2_make_matching_layout_matrix(const P2ChannelLayout& source,
    const P2ChannelLayout& destination, unsigned signal_bits, unsigned coefficient_bits,
    bool normalize_lfe_split, P2DownmixMatrix& result) {
    unsigned matching = 0;
    const auto status = source.same_fullrange(destination, matching);
    if (status < 0) return status;
    if (!matching) return -10012;
    if (signal_bits < 1 || signal_bits > 31 || coefficient_bits < 1 || coefficient_bits > 31) return -10006;
    const auto source_mask = source.physical_mask(), destination_mask = destination.physical_mask();
    const auto source_lfe = source.lfe_count(), destination_lfe = destination.lfe_count();
    if (source_lfe == destination_lfe && source_lfe
        && (source_mask & P2ChannelLayout::lfe_mask) != (destination_mask & P2ChannelLayout::lfe_mask))
        return -10012;
    P2DownmixMatrix next;
    next.fractional_bits = coefficient_bits;
    next.unity_coefficient = static_cast<std::int32_t>(1U << coefficient_bits);
    next.clip_minimum = static_cast<std::int32_t>(0U - (1U << signal_bits));
    next.clip_maximum = static_cast<std::int32_t>((1U << signal_bits) - 1U);
    next.coefficients.assign(source.channel_count(), std::vector<std::int32_t>(destination.channel_count()));
    for (unsigned in_bit = 0; in_bit < 32; ++in_bit) {
        if (!(source_mask & (1U << in_bit))) continue;
        for (unsigned out_bit = 0; out_bit < 32; ++out_bit) {
            if (!(destination_mask & (1U << out_bit))) continue;
            const bool input_lfe = (P2ChannelLayout::lfe_mask & (1U << in_bit)) != 0;
            const bool output_lfe = (P2ChannelLayout::lfe_mask & (1U << out_bit)) != 0;
            // Fullrange uses 33F40; LFE unity uses a literal shift. These
            // differ at non-default precision because 33F40 masks x86 counts.
            auto gain = in_bit == out_bit ? (input_lfe ? next.unity_coefficient
                : p2_downmix_detail::precision(32768, 15, coefficient_bits)) : 0;
            if (input_lfe && output_lfe && source_lfe != destination_lfe)
                gain = source_lfe < destination_lfe && normalize_lfe_split
                    ? p2_downmix_detail::precision(23170, 15, coefficient_bits) : next.unity_coefficient;
            next.coefficients[p2_downmix_detail::index(source_mask, in_bit)]
                [p2_downmix_detail::index(destination_mask, out_bit)] = gain;
        }
    }
    // 305A0 always uses the signed multiply helper D1C10, including Q31's
    // negative literal unity. Disable the table renderer's unity shortcut.
    next.unity_coefficient = 0;
    result = std::move(next);
    return 0;
}

// 2F880..2FB0E for custom and generic point families, using the
// player's fixed epsilon16, elevation threshold25deg and pan controls0/1.
// Uses the full custom initializer, including non-table uniform weights.
namespace p2_layout_detail {
inline int position(const P2ChannelLayout& layout,unsigned index,P2SourcePosition& output) noexcept {
    return layout.polar_position(index,output.coordinates);
}
inline int position(const P2ExplicitChannelLayout& layout,unsigned index,P2SourcePosition& output) noexcept {
    return layout.position(index,output);
}
template<class Source,class Destination>
int make_point_matrix(const Source& source,const Destination& destination,
    P2DownmixMatrix& result,bool panner_available) {
    auto status=valid(source);if(status<0)return status;
    status=valid(destination);if(status<0)return status;
    P2DownmixMatrix next;
    next.fractional_bits=15;next.unity_coefficient=0;
    next.clip_minimum=-8388608;next.clip_maximum=8388607;
    next.coefficients.assign(count(source),std::vector<std::int32_t>(count(destination)));
    const auto fail=[&](int error){result=std::move(next);return error;};
    P2LayoutPanner panner;
    if(panner_available){status=panner.prepare(destination);if(status<0)return fail(status);}
    bool height_present=false;
    for(unsigned j=0;j<count(destination);++j){
        unsigned label=0;(void)destination.label_at(j,label);
        if(P2ExplicitChannelLayout::is_lfe(label))continue;
        P2SourcePosition target{10,{}};status=position(destination,j,target);if(status<0)return fail(status);
        if(target.coordinates[1]>0x6400000&&target.coordinates[1]!=0x16800000)height_present=true;
    }
    for(unsigned i=0;i<count(source);++i){
        unsigned label=0;status=source.label_at(i,label);if(status<0)return fail(status);
        if(P2ExplicitChannelLayout::is_lfe(label))continue;
        P2SourcePosition input{10,{}};
        status=position(source,i,input);if(status<0)return fail(status);
        bool matched=false;
        for(unsigned j=0;j<count(destination);++j){
            unsigned destination_label=0;(void)destination.label_at(j,destination_label);
            if(P2ExplicitChannelLayout::is_lfe(destination_label))continue;
            P2SourcePosition target{10,{}};
            status=position(destination,j,target);if(status<0)return fail(status);
            unsigned equal=0;status=p2_source_positions_equal(input,target,16,equal);if(status<0)return fail(status);
            if(equal){next.coefficients[i][j]=32768;matched=true;break;}
        }
        if(matched)continue;
        if(!height_present)input.coordinates[1]=(std::min)(input.coordinates[1],0);
        if(!panner_available)return fail(-10006);
        status=panner.pan(input.coordinates[0],input.coordinates[1],next.coefficients[i],0,1);
        if(status<0)return fail(status);
    }
    status=p2_layout_detail::route_lfe(source,destination,next,true);if(status<0)return fail(status);
    result=std::move(next);return 0;
}
}

[[nodiscard]] inline int p2_make_point_layout_matrix(const P2ExplicitChannelLayout& source,
    const P2ChannelLayout& destination,P2DownmixMatrix& result,bool panner_available=true) {
    return p2_layout_detail::make_point_matrix(source,destination,result,panner_available);
}
[[nodiscard]] inline int p2_make_point_layout_matrix(const P2ChannelLayout& source,
    const P2ExplicitChannelLayout& destination,P2DownmixMatrix& result,bool panner_available=true) {
    return p2_layout_detail::make_point_matrix(source,destination,result,panner_available);
}
[[nodiscard]] inline int p2_make_point_layout_matrix(const P2ExplicitChannelLayout& source,
    const P2ExplicitChannelLayout& destination,P2DownmixMatrix& result,bool panner_available=true) {
    return p2_layout_detail::make_point_matrix(source,destination,result,panner_available);
}

[[nodiscard]] inline int p2_make_point_layout_matrix(const P2ChannelLayout& source,
    const P2ChannelLayout& destination, P2DownmixMatrix& result, bool panner_available = true) {
    if(!source.valid()||!destination.valid())return -10012;
    const auto source_mask=source.physical_mask(),destination_mask=destination.physical_mask();
    const auto fullrange=destination_mask&~P2ChannelLayout::lfe_mask;
    P2DownmixMatrix next;
    const auto lfe_status=p2_make_matching_layout_matrix(
        {0x10000U,fullrange|(source_mask&P2ChannelLayout::lfe_mask)},destination,23,15,true,next);
    if(lfe_status<0)return lfe_status;
    const auto lfe_coefficients=std::move(next.coefficients);
    next.coefficients.assign(source.channel_count(),std::vector<std::int32_t>(destination.channel_count()));
    P2LayoutPanner panner;
    if(panner_available){const auto status=panner.prepare(destination);if(status<0)return status;}
    bool height_present=false;
    for(unsigned target=0;target<32;++target)if(fullrange&(1U<<target)){
        const auto elevation=p2_layout_tables::positions[target][1];
        if(elevation>0x6400000&&elevation!=0x16800000)height_present=true;
    }
    for(unsigned bit=0;bit<32;++bit){
        if(!(source_mask&(1U<<bit)))continue;
        auto& row=next.coefficients[p2_downmix_detail::index(source_mask,bit)];
        if(P2ChannelLayout::lfe_mask&(1U<<bit)){
            row=lfe_coefficients[p2_downmix_detail::index(fullrange|(source_mask&P2ChannelLayout::lfe_mask),bit)];
            continue;
        }
        auto position=p2_layout_tables::positions[bit];bool matched=false;
        for(unsigned target=0;target<32;++target){
            if(!(fullrange&(1U<<target)))continue;
            // Literal native physical positions are separated by many more
            // than the epsilon16 comparison's four Q22 angle units (34B70).
            if(position==p2_layout_tables::positions[target]){
                row[p2_downmix_detail::index(destination_mask,target)]=32768;matched=true;break;
            }
        }
        if(matched)continue;
        // 2FAEF -> 43490 rejects a null cached point-panner with -10006.
        if(!panner_available){result=std::move(next);return -10006;}
        // 2F90C..2F91D excludes the zenith from this height-presence test.
        if(!height_present)position[1]=(std::min)(position[1],0);
        const auto pan_status=panner.pan(position[0],position[1],row,0,1);
        if(pan_status<0){result=std::move(next);return pan_status;}
    }
    result=std::move(next);return 0;
}

} // namespace dtsx::io

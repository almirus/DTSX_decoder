#pragma once

#include "io/p2_channel_layout.hpp"
#include "io/p2_explicit_channel_layout.hpp"
#include "io/p2_panner_aux_tables.generated.hpp"

namespace dtsx::io {

namespace p2_panner_aux_detail {
// Windows D38F0, signed64 input. Keep the native 32-bit root accumulator.
inline std::int32_t root(std::int64_t input, unsigned q) noexcept {
    std::uint64_t bits = static_cast<std::uint64_t>(input) & 0x7FFFFFFFFFFFFFFFULL;
    const bool odd = (q & 1U) != 0;
    if (odd) bits <<= 1U;
    const unsigned iterations = (q + (odd ? 1U : 0U)) / 2U + 32U;
    std::uint64_t remainder = 0;
    std::uint32_t result = 0;
    for (unsigned i = 0; i < iterations; ++i) {
        remainder = (remainder << 2U) | (bits >> 62U);
        bits <<= 2U;
        result *= 2U;
        const auto trial = static_cast<std::uint64_t>(result) * 2U + 1U;
        if (remainder >= trial) { remainder -= trial; ++result; }
    }
    return odd ? static_cast<std::int32_t>(result) >> 1 : static_cast<std::int32_t>(result);
}
inline std::int32_t square(std::int32_t value, unsigned q) noexcept {
    return static_cast<std::int32_t>((static_cast<std::int64_t>(value) * value + (1LL << (q-1U))) >> q);
}
inline std::int32_t accumulate_power(std::int32_t a, std::int32_t b) noexcept {
    return root(p2_hull_detail::add(square(a,30),square(b,30)),30);
}
}

struct P2PannerAuxiliary final {
    std::vector<P2Vector3> directions; // Q30 Cartesian, native recipe order
    std::vector<std::vector<std::int32_t>> gains; // auxiliary -> fullrange, Q30
};

// The type0 branch uses owned channel descriptors and native coordinate
// conversion. It does not infer a physical speaker mask from arbitrary labels.
[[nodiscard]] inline int p2_panner_fullrange_directions(const P2ExplicitChannelLayout& layout,
    std::vector<P2Vector3>& directions) {
    auto next=directions;
    next.resize((std::max)(next.size(),layout.channels.size()));
    unsigned count=0;
    const auto status=layout.prepare_directions(next.data(),next.size(),count);
    if(status<0)return status;
    next.resize(count);directions=std::move(next);return 0;
}

// Physical preparation shared by the custom panner: 7A630 / ARM192574.
[[nodiscard]] inline int p2_panner_fullrange_directions(const P2ChannelLayout& layout,
    std::vector<P2Vector3>& directions) {
    if (!layout.valid()) return -10012;
    std::vector<P2Vector3> next;
    const auto mask = layout.physical_mask() & ~P2ChannelLayout::lfe_mask;
    for (unsigned bit = 0; bit < 32; ++bit) if (mask & (1U<<bit)) {
        auto polar = p2_layout_tables::positions[bit];
        polar[2] = 0x40000000;
        P2SourcePosition position;
        const auto status = p2_convert_source_position({10,polar},position);
        if (status < 0) return status;
        next.push_back(position.coordinates);
    }
    directions = std::move(next);
    return 0;
}

// Ground anchor scans shared by 7A070 and 71B60. The caller removes LFE.
// Equal azimuth distances and extrema choose the later channel.
[[nodiscard]] inline int p2_panner_ground_anchors(const P2ChannelLayout& fullrange,
    std::array<unsigned,4>& anchors) noexcept {
    if (!fullrange.valid()) return -10012;
    const auto count = fullrange.channel_count();
    std::int32_t left_distance=0x5A000000,right_distance=0x5A000000;
    std::int32_t minimum=0x5A000000,maximum=-0x5A000000;
    bool found=false;
    for (unsigned channel=0;channel<count;++channel) {
        P2Vector3 polar{};
        const auto status=fullrange.polar_position(channel,polar);
        if(status<0)return status;
        if(polar[1]<-4||polar[1]>4)continue;
        const auto left=static_cast<std::int32_t>(0xF6000000U-static_cast<std::uint32_t>(polar[0]));
        const auto right=static_cast<std::int32_t>(0xA000000U-static_cast<std::uint32_t>(polar[0]));
        const auto ld=left<0?0U-static_cast<std::uint32_t>(left):static_cast<std::uint32_t>(left);
        const auto rd=right<0?0U-static_cast<std::uint32_t>(right):static_cast<std::uint32_t>(right);
        if(static_cast<std::uint32_t>(left_distance)>=ld){left_distance=static_cast<std::int32_t>(ld);anchors[0]=channel;}
        if(static_cast<std::uint32_t>(right_distance)>=rd){right_distance=static_cast<std::int32_t>(rd);anchors[1]=channel;}
        if(minimum>=polar[0]){minimum=polar[0];anchors[2]=channel;}
        if(maximum<=polar[0]){maximum=polar[0];anchors[3]=channel;}
        found=true;
    }
    if(!found)return -10006;
    return 0;
}

// Windows 7A070, six auxiliary directions.
[[nodiscard]] inline int p2_panner_prepare_common(const P2ChannelLayout& layout, P2PannerAuxiliary& output) {
    const P2ChannelLayout fullrange{0x10000U,layout.physical_mask() & ~P2ChannelLayout::lfe_mask};
    if (!fullrange.valid()) return -10012;
    output.gains.assign(6,std::vector<std::int32_t>(fullrange.channel_count()));
    std::array<unsigned,4> anchors{};
    const auto anchor_status=p2_panner_ground_anchors(fullrange,anchors);if(anchor_status<0)return anchor_status;
    for(unsigned row=0;row<6;++row)
        for(unsigned column=0;column<4;++column){auto& value=output.gains[row][anchors[column]];
            value=p2_panner_aux_detail::accumulate_power(value,p2_panner_aux_tables::gains[column][row]);}
    output.directions.resize(6);
    for(unsigned row=0;row<6;++row){const auto& p=p2_panner_aux_tables::positions[row];
        const auto status=p2_polar_to_cartesian({p[0],p[1],0x40000000},output.directions[row]);if(status<0)return status;}
    return 0;
}

// Windows 71B60. Four lower directions use the same four ground scans,
// with the 7A070 literal coefficient columns rotated by two positions.
[[nodiscard]] inline int p2_panner_prepare_lower(const P2ChannelLayout& layout, P2PannerAuxiliary& output) {
    const P2ChannelLayout fullrange{0x10000U,layout.physical_mask() & ~P2ChannelLayout::lfe_mask};
    if(!fullrange.valid())return -10012;
    output.gains.assign(4,std::vector<std::int32_t>(fullrange.channel_count()));
    std::array<unsigned,4> anchors{};
    const auto status=p2_panner_ground_anchors(fullrange,anchors);if(status<0)return status;
    for(unsigned row=0;row<4;++row)for(unsigned column=0;column<4;++column){
        auto& gain=output.gains[row][anchors[column]];
        gain=p2_panner_aux_detail::accumulate_power(gain,p2_panner_aux_tables::gains[(column+2)%4][row]);
    }
    output.directions.resize(4);
    for(unsigned row=0;row<4;++row){const auto& p=p2_panner_aux_tables::pair_positions[row];
        const auto result=p2_polar_to_cartesian({p[0],p[1],0x40000000},output.directions[row]);if(result<0)return result;}
    return 0;
}

// Windows 720E0 / 72430 / 72810 and 75130 / 74D50 / 76250. Each upper
// body differs from its lower counterpart only in the two angle-table loads.
// All labels must exist before any gains
// are accumulated; missing labels leave the zeroed rows and directions intact.
[[nodiscard]] inline int p2_panner_prepare_labelled_auxiliary(const P2ChannelLayout& layout,
    unsigned recipe, bool upper, P2PannerAuxiliary& output) {
    if(recipe!=0x720E0U&&recipe!=0x72430U&&recipe!=0x72810U)return -10012;
    const P2ChannelLayout fullrange{0x10000U,layout.physical_mask() & ~P2ChannelLayout::lfe_mask};
    if(!fullrange.valid())return -10012;
    output.gains.assign(4,std::vector<std::int32_t>(fullrange.channel_count()));
    const bool rear=recipe==0x72810U,center=recipe==0x72430U;
    const unsigned labels[5]{2,3,rear?8U:4U,rear?9U:5U,7};
    const unsigned columns=center?5:4;
    std::array<unsigned,5> anchors{};
    for(unsigned column=0;column<columns;++column){unsigned found=0;
        const auto status=fullrange.find_label(labels[column],found,anchors[column]);
        if(status<0)return status;
        if(!found)return -10012;
    }
    for(unsigned row=0;row<4;++row)for(unsigned column=0;column<columns;++column){
        const auto coefficient=column<2?p2_panner_aux_tables::gains[column+2][row]
            :rear?p2_panner_aux_tables::gains[column-2][row]
            :p2_panner_aux_tables::labelled_gains[center?column:column-2][row];
        auto& gain=output.gains[row][anchors[column]];
        gain=p2_panner_aux_detail::accumulate_power(gain,coefficient);
    }
    output.directions.resize(4);
    for(unsigned row=0;row<4;++row){const auto& p=upper?p2_panner_aux_tables::positions[row+2]
            :p2_panner_aux_tables::pair_positions[row];
        const auto status=p2_polar_to_cartesian({p[0],p[1],0x40000000},output.directions[row]);
        if(status<0)return status;}
    return 0;
}

[[nodiscard]] inline int p2_panner_prepare_labelled_lower(const P2ChannelLayout& layout,
    unsigned recipe, P2PannerAuxiliary& output) {
    return p2_panner_prepare_labelled_auxiliary(layout,recipe,false,output);
}

[[nodiscard]] inline int p2_panner_prepare_labelled_upper(const P2ChannelLayout& layout,
    unsigned recipe, P2PannerAuxiliary& output) {
    const unsigned lower=recipe==0x75130U?0x720E0U:recipe==0x74D50U?0x72430U:recipe==0x76250U?0x72810U:0;
    return p2_panner_prepare_labelled_auxiliary(layout,lower,true,output);
}

[[nodiscard]] inline unsigned p2_panner_labelled_height_rows(unsigned recipe) noexcept {
    switch(recipe){
    case 0x73F70:case 0x74630:case 0x75480:case 0x75DF0:return 4;
    case 0x743D0:case 0x74A90:case 0x758E0:case 0x75BA0:return 2;
    default:return 0;
    }
}

// Windows labelled height families. Preserve native label/column order,
// including the columns that route virtual directions to ground speakers.
[[nodiscard]] inline int p2_panner_prepare_labelled_height(const P2ChannelLayout& layout,
    unsigned recipe, P2PannerAuxiliary& output) {
    const auto rows=p2_panner_labelled_height_rows(recipe);
    if(!rows)return -10012;
    const P2ChannelLayout fullrange{0x10000U,layout.physical_mask() & ~P2ChannelLayout::lfe_mask};
    if(!fullrange.valid())return -10012;
    output.gains.assign(rows,std::vector<std::int32_t>(fullrange.channel_count()));
    std::array<unsigned,6> labels{},rvas{},anchors{};
    std::array<std::array<std::int32_t,4>,6> coefficients{};
    unsigned columns=6;
    if(rows==4){
        labels={2,3,4,5,15,23};
        rvas={0xF2BD0,0xF2C00,0xF2C50,0xF2D00,0xF2C10,0xF2D30};
        if(recipe==0x75480||recipe==0x75DF0){labels[2]=8;labels[3]=9;}
        if(recipe==0x74630||recipe==0x75DF0){labels[4]=21;labels[5]=22;
            if(recipe==0x74630)rvas={0xF2BD0,0xF2C00,0xF2CD0,0xF2CF0,0xF2C80,0xF2D40};
            else rvas={0xF2BD0,0xF2C00,0xF2C50,0xF2D00,0xF2C60,0xF2D10};
        }
        for(unsigned column=0;column<columns;++column)
            for(unsigned table=0;table<p2_panner_aux_tables::height_gain_rvas.size();++table)
                if(rvas[column]==p2_panner_aux_tables::height_gain_rvas[table])
                    coefficients[column]=p2_panner_aux_tables::height_gains[table];
    }else{
        columns=recipe==0x74A90||recipe==0x758E0?3U:2U;
        labels={4,5,23,0,0,0};
        if(recipe==0x758E0||recipe==0x75BA0){labels[0]=8;labels[1]=9;}
        if(recipe==0x743D0){ // Immediate stack literals, 74401..74422.
            coefficients[0]={0x3CB78040,0x143C9EE0,0,0};
            coefficients[1]={0x143C9EE0,0x3CB78040,0,0};
        }else if(recipe==0x75BA0){
            coefficients[0][0]=0x40000000;coefficients[1][1]=0x40000000;
        }else{
            coefficients[0][0]=0x2D412040;coefficients[1][1]=0x2D412040;
            coefficients[2]={0x2D412040,0x2D412040,0,0};
        }
    }
    for(unsigned column=0;column<columns;++column){unsigned found=0;
        const auto status=fullrange.find_label(labels[column],found,anchors[column]);
        if(status<0)return status;
        if(!found)return -10012;
    }
    for(unsigned row=0;row<rows;++row)for(unsigned column=0;column<columns;++column){
        auto& gain=output.gains[row][anchors[column]];
        gain=p2_panner_aux_detail::accumulate_power(gain,coefficients[column][row]);
    }
    output.directions.resize(rows);
    for(unsigned row=0;row<rows;++row){const auto& p=p2_panner_aux_tables::positions[row+(rows==4?2:4)];
        const auto status=p2_polar_to_cartesian({p[0],p[1],0x40000000},output.directions[row]);
        if(status<0)return status;
    }
    return 0;
}

[[nodiscard]] inline unsigned p2_panner_scanned_rows(unsigned recipe) noexcept {
    switch(recipe){case 0x765A0:case 0x77230:case 0x76BB0:case 0x791B0:
    case 0x77840:case 0x77F00:case 0x78710:case 0x79820:return 4;
    case 0x78D00:return 2;default:return 0;}
}

inline std::int32_t p2_panner_auxiliary_coefficient(unsigned rva,unsigned row) noexcept {
    switch(rva){
    case 0:return 0;
    case 0xF2C90:return p2_panner_aux_tables::gains[0][row];
    case 0xF2D60:return p2_panner_aux_tables::gains[1][row];
    case 0xF2BE0:return p2_panner_aux_tables::gains[2][row];
    case 0xF2C30:return p2_panner_aux_tables::gains[3][row];
    default:
        for(unsigned i=0;i<p2_panner_aux_tables::height_gain_rvas.size();++i)
            if(rva==p2_panner_aux_tables::height_gain_rvas[i])return p2_panner_aux_tables::height_gains[i][row];
        return 0;
    }
}

// 73570 / 73690, called on layouts with LFE removed. Prefer a smaller azimuth
// distance, then a strictly smaller absolute elevation within four angle units.
[[nodiscard]] inline int p2_panner_nearest_azimuth(const P2ChannelLayout& fullrange,
    std::int32_t azimuth,bool rear_only,unsigned& index) noexcept {
    if(!fullrange.valid())return -10012;
    const auto absolute=[](std::int32_t value){return value<0
        ?static_cast<std::int32_t>(0U-static_cast<std::uint32_t>(value)):value;};
    std::int32_t distance=0x5A000000,elevation=0x16800000;bool found=false;
    for(unsigned channel=0;channel<fullrange.channel_count();++channel){P2Vector3 polar{};
        const auto status=fullrange.polar_position(channel,polar);if(status<0)return status;
        if(rear_only&&absolute(polar[0])<0x16800000)continue;
        const auto next=absolute(static_cast<std::int32_t>(static_cast<std::uint32_t>(azimuth)-static_cast<std::uint32_t>(polar[0])));
        const auto height=absolute(polar[1]);
        if(next<distance){distance=next;elevation=height;}
        else if(absolute(static_cast<std::int32_t>(static_cast<std::uint32_t>(distance)-static_cast<std::uint32_t>(next)))<=4&&height<elevation){elevation=height;}
        else continue;
        index=channel;found=true;
    }
    return found?0:-10006;
}

// 78D00 / 79820. Native prioritizes the rear height pair, then the
// side-ground pair plus rear center height, then azimuth-nearest fallbacks.
[[nodiscard]] inline int p2_panner_prepare_rear_auxiliary(const P2ChannelLayout& fullrange,
    unsigned recipe,P2PannerAuxiliary& output) {
    const bool upper=recipe==0x79820;
    const unsigned rows=upper?4:2;
    std::array<unsigned,7> anchors{};
    std::array<std::array<std::int32_t,4>,7> coefficients{};unsigned count=0;
    const auto find=[&](unsigned label,unsigned& index){unsigned found=0;
        const auto status=fullrange.find_label(label,found,index);return status<0?status:found?0:-10012;};
    if(upper){
        std::array<unsigned,4> ground{};const auto status=p2_panner_ground_anchors(fullrange,ground);if(status<0)return status;
        anchors[0]=ground[0];anchors[1]=ground[1];
        for(unsigned side=0;side<2;++side){const auto result=find(21+side,anchors[2+side]);if(result<0)return result;
            for(unsigned row=0;row<rows;++row)coefficients[side][row]=coefficients[2+side][row]
                =p2_panner_auxiliary_coefficient(side?0xF2D00:0xF2C50,row);}
        count=4;
    }
    const auto mask=fullrange.physical_mask();
    if((mask&0x1800000U)==0x1800000U){
        for(unsigned side=0;side<2;++side){const auto result=find(24+side,anchors[count+side]);if(result<0)return result;
            coefficients[count+side][side]=0x40000000;}
        count+=2;
    }else if((mask&0x400600U)==0x400600U){
        for(unsigned side=0;side<3;++side){const auto result=find(side<2?10+side:23,anchors[count+side]);if(result<0)return result;
            if(side!=1)coefficients[count+side][0]=0x2D412040;
            if(side!=0)coefficients[count+side][1]=0x2D412040;}
        count+=3;
    }else{
        for(unsigned side=0;side<2;++side){const auto result=p2_panner_nearest_azimuth(fullrange,side?0x16800000:-0x16800000,!upper,anchors[count+side]);
            if(result<0)return result;coefficients[count+side][side]=0x40000000;}
        count+=2;
    }
    for(unsigned row=0;row<rows;++row)for(unsigned column=0;column<count;++column){auto& gain=output.gains[row][anchors[column]];
        gain=p2_panner_aux_detail::accumulate_power(gain,coefficients[column][row]);}
    output.directions.resize(rows);
    for(unsigned row=0;row<rows;++row){const auto& p=p2_panner_aux_tables::positions[row];
        const auto status=p2_polar_to_cartesian({p[0],p[1],0x40000000},output.directions[row]);if(status<0)return status;}
    return 0;
}

// Windows765A0/77230/76BB0/791B0/77840/77F00/78710/78D00/79820:
// ground scans in native order, followed
// by required height labels. Zero columns still perform power accumulation.
[[nodiscard]] inline int p2_panner_prepare_scanned(const P2ChannelLayout& layout,
    unsigned recipe,P2PannerAuxiliary& output) {
    const auto rows=p2_panner_scanned_rows(recipe);if(!rows)return -10012;
    const P2ChannelLayout fullrange{0x10000U,layout.physical_mask() & ~P2ChannelLayout::lfe_mask};
    if(!fullrange.valid())return -10012;
    output.gains.assign(rows,std::vector<std::int32_t>(fullrange.channel_count()));
    if(recipe==0x78D00||recipe==0x79820)return p2_panner_prepare_rear_auxiliary(fullrange,recipe,output);
    std::array<unsigned,4> ground{};
    const auto status=p2_panner_ground_anchors(fullrange,ground);if(status<0)return status;
    std::array<unsigned,8> anchors{ground[0],ground[1],ground[2],ground[3],0,0,0,0};
    std::array<unsigned,8> rvas{};std::array<std::array<unsigned,2>,4> labels{};unsigned count=5,first_label=4;
    switch(recipe){
    case 0x765A0:rvas={0,0,0xF2C70,0xF2D20,0xF2D30};labels[0]={15,0};break;
    case 0x77230:rvas={0xF2C90,0xF2D60,0xF2BC0,0xF2BF0,0xF2C20};labels[0]={23,0};break;
    case 0x76BB0:rvas={0xF2C50,0xF2D00,0xF2BD0,0xF2C00,0xF2D30,0xF2C10};labels[0]={15,0};labels[1]={23,0};count=6;break;
    case 0x791B0:rvas={0,0,0xF2BE0,0xF2C30,0xF2C90,0xF2D60};labels[0]={21,0};labels[1]={22,0};count=6;break;
    case 0x77840:rvas={0,0,0xF2BE0,0xF2C30,0xF2C90,0xF2D60};labels[0]={29,14};labels[1]={30,16};count=6;break;
    case 0x77F00:rvas={0xF2C50,0xF2D00,0xF2BD0,0xF2C00,0xF2BD0,0xF2C00,0xF2C50,0xF2D00};
        labels={{{24,31},{25,32},{31,24},{32,25}}};count=8;break;
    case 0x78710:rvas={0xF2C50,0xF2D00,0xF2BE0,0xF2C30,0xF2C50,0xF2D00};
        labels={{{10,21},{11,22},{21,0},{22,0}}};first_label=2;count=6;break;
    }
    for(unsigned column=first_label;column<count;++column){unsigned found=0;
        for(const auto label:labels[column-first_label])if(label&&!found){
            const auto result=fullrange.find_label(label,found,anchors[column]);if(result<0)return result;
        }
        if(!found)return -10012;
    }
    for(unsigned row=0;row<rows;++row)for(unsigned column=0;column<count;++column){auto& gain=output.gains[row][anchors[column]];
        gain=p2_panner_aux_detail::accumulate_power(gain,p2_panner_auxiliary_coefficient(rvas[column],row));}
    output.directions.resize(rows);
    for(unsigned row=0;row<rows;++row){const auto index=row<2?row:row+((recipe==0x765A0||recipe==0x791B0||recipe==0x77840)?2:0);
        const auto& p=p2_panner_aux_tables::positions[index];
        const auto result=p2_polar_to_cartesian({p[0],p[1],0x40000000},output.directions[row]);if(result<0)return result;}
    return 0;
}

// Windows 737C0. The first matching mask branch is terminal even when its
// required pairs are missing. Returned RVAs identify recipes, never DLL calls.
[[nodiscard]] inline unsigned p2_panner_primary_recipe(std::uint32_t mask) noexcept {
    mask&=~P2ChannelLayout::lfe_mask;
    const auto paired=[=](std::uint32_t group){return !(mask&group)||(mask&group)==group;};
    const auto complete=[=](std::uint32_t group){return (mask&group)==group;};
    const bool front=(complete(6U)||complete(0x1800U)||complete(0x60000U))
        &&paired(6U)&&paired(0x1800U)&&paired(0x60000U);
    const bool surround=complete(0x18U)!=complete(0x600U) && paired(0x18U)&&paired(0x600U);
    const bool height=complete(0xA000U)!=complete(0x30000000U) && paired(0xA000U)&&paired(0x30000000U);
    if(!(mask&0xFFF9E1F8U))return front&&paired(0x600U)?0x7A070U:0;
    if(!(mask&0xFFB9E1F8U))return front&&(mask&0x400000U)&&paired(0x600U)?0x77230U:0;
    if(!(mask&0x3E39E1F8U))return front&&(complete(0x1800000U)||complete(0xC0000000U))
        &&paired(0x1800000U)&&paired(0xC0000000U)&&paired(0x600U)?0x77F00U:0;
    if(!(mask&0xFFF9A1F8U))return front&&(mask&0x4000U)&&paired(0x600U)?0x765A0U:0;
    if(!(mask&0xFFB9A1F8U))return front&&complete(0x404000U)&&paired(0x600U)?0x76BB0U:0;
    if(!(mask&0xFFC9E1F8U))return front&&complete(0x300000U)&&paired(0x600U)?0x78710U:0;
    if(!(mask&0xCFF901F8U))return front&&(complete(0xA000U)||complete(0x30000000U))
        &&paired(0xA000U)&&paired(0x30000000U)&&paired(0x600U)?0x77840U:0;
    if(!(mask&0xCFC901F8U))return front&&(complete(0xA000U)||complete(0x30000000U)||(mask&0x4000U))
        &&paired(0xA000U)&&paired(0x30000000U)&&complete(0x300000U)&&paired(0x600U)?0x791B0U:0;
    if(!(mask&0x3E09E1F8U))return front&&(complete(0x1800000U)||complete(0xC0000000U)||(mask&0x400000U))
        &&paired(0x1800000U)&&paired(0xC0000000U)&&complete(0x300000U)&&paired(0x600U)?0x79820U:0;
    if(!(mask&0x0E0901F8U))return front&&(complete(0xA000U)||complete(0x30000000U)||(mask&0x4000U))
        &&paired(0xA000U)&&paired(0x30000000U)
        &&(complete(0x1800000U)||complete(0xC0000000U)||(mask&0x400000U))
        &&paired(0x1800000U)&&paired(0xC0000000U)&&paired(0x600U)&&paired(0x300000U)?0x78D00U:0;
    if(!(mask&0xFFF9E7E0U))return complete(0x1EU)&&paired(0x60000U)&&paired(0x1800U)?0x75130U:0;
    if(!(mask&0xFFF9E7A0U))return complete(6U)&&complete(0x18U)&&(mask&0x40U)
        &&paired(0x60000U)&&paired(0x1800U)?0x74D50U:0;
    if(!(mask&0xFFF9E020U))return complete(6U)&&complete(0x180U)&&surround
        &&paired(0x60000U)&&paired(0x1800U)?0x76250U:0;
    if(mask==0xA01EU||mask==0xA01FU||mask==0x3000001EU||mask==0x3000001FU)return 0x743D0U;
    if(mask==0x30001EU||mask==0x30001FU)return 0x74630U;
    if(mask==0x40401EU||mask==0x40401FU)return 0x73F70U;
    if(mask==0x3040001EU||mask==0x3040001FU||mask==0x40A01EU||mask==0x40A01FU)return 0x74A90U;
    if(!(mask&0xCFF95860U))return complete(6U)&&complete(0x180U)&&surround&&height&&paired(0x60000U)?0x75BA0U:0;
    if(!(mask&0xFFC9F860U))return complete(6U)&&complete(0x180U)&&surround&&complete(0x300000U)&&paired(0x60000U)?0x75DF0U:0;
    if(!(mask&0xFFB9B860U))return complete(6U)&&complete(0x180U)&&surround&&complete(0x404000U)&&paired(0x60000U)?0x75480U:0;
    if(!(mask&0xCFB95860U))return complete(6U)&&complete(0x180U)&&surround&&height&&(mask&0x400000U)&&paired(0x60000U)?0x758E0U:0;
    return 0;
}

[[nodiscard]] inline bool p2_panner_uses_common_ground(std::uint32_t mask) noexcept {
    return p2_panner_primary_recipe(mask)==0x7A070U;
}

// Literal F26F0 map. RVA is an identifier only; no native function is called.
[[nodiscard]] inline unsigned p2_panner_lower_recipe(std::uint32_t mask) noexcept {
    const auto filtered=mask&~P2ChannelLayout::lfe_mask&0xE0F1FFFU;
    for(const auto& recipe:p2_panner_aux_tables::recipes)if(recipe[0]==filtered)return recipe[1];
    return 0;
}

// Windows 718B0, four lower directions for a two-anchor layout. Each side
// selects the first available native label; this is not azimuth sorting.
[[nodiscard]] inline int p2_panner_prepare_pair(const P2ChannelLayout& layout, P2PannerAuxiliary& output) {
    const P2ChannelLayout fullrange{0x10000U,layout.physical_mask() & ~P2ChannelLayout::lfe_mask};
    if (!fullrange.valid()) return -10012;
    output.gains.assign(4,std::vector<std::int32_t>(fullrange.channel_count()));
    std::array<unsigned,2> anchors{};
    constexpr unsigned labels[2][3]{{2,18,12},{3,19,13}};
    for(unsigned side=0;side<2;++side){unsigned found=0;
        for(unsigned i=0;i<3&&!found;++i){const auto status=fullrange.find_label(labels[side][i],found,anchors[side]);if(status<0)return status;}
        if(!found)return -10012;
    }
    for(unsigned row=0;row<4;++row)
        for(unsigned side=0;side<2;++side){auto& value=output.gains[row][anchors[side]];
            value=p2_panner_aux_detail::accumulate_power(value,p2_panner_aux_tables::pair_gains[side][row]);}
    output.directions.resize(4);
    for(unsigned row=0;row<4;++row){const auto& p=p2_panner_aux_tables::pair_positions[row];
        const auto status=p2_polar_to_cartesian({p[0],p[1],0x40000000},output.directions[row]);if(status<0)return status;}
    return 0;
}

} // namespace dtsx::io

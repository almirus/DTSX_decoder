#pragma once
#include "io/p2_object_presentation.hpp"

namespace dtsx::io {
// 4CFA0. Publish each selected slot immediately, but publish the count only
// after the complete scan. A late failure retains earlier slot/flag writes.
[[nodiscard]] inline bool p2_select_render_objects(const P2ObjectPresentationState& state,
    const std::vector<P2ObjectRenderPacket*>& packets,std::array<P2ObjectRenderPacket*,32>& selected,
    unsigned& count,bool& spatial_fallback){
    if(packets.size()>32)return false;
    const auto output_activity=dtsx::speaker_mask_to_activity_mask(state.update.destination_mask);
    unsigned next=0;
    for(auto* packet:packets){
        if(!packet||!packet->matrix.waveform_bound)return false;
        const auto& object=packet->registration;
        const auto matrix=[&](std::uint32_t activity){unsigned index=0;
            return p2_select_object_matrix(packet->matrix.layouts,object.selector,packet->matrix.matrix_available,true,activity,index);
        };
        bool use=false;
        switch(state.update.mode){
        case 0:
            if(object.selector<=1&&!matrix(output_activity)){
                unsigned source=0;
                for(const auto sources:object.sources_per_waveform){for(unsigned i=0;i<sources;++i,++source){
                    const auto bit=1U<<(source&31U);
                    const auto type=static_cast<unsigned>(object.position_types>>((source&31U)*2))&3U;
                    if(!(object.active_positions&bit)){
                        if(source>=object.radius_codes.size())return false;
                        if(object.radius_codes[source]!=64)continue;
                    }
                    if(type<2){use=true;break;}
                }if(use)break;}
            }
            break;
        case 1:use=object.selector>=2;break;
        case 2:
            if(!object.positions_present||matrix(packet->matrix_activity)){
                if(object.selector<=1)spatial_fallback=true;
            }else if(object.selector<=1){
                use=object.selector==1;
                unsigned source=0;
                for(const auto sources:object.sources_per_waveform)for(unsigned i=0;i<sources;++i,++source)
                    if((object.active_positions&(1U<<(source&31U)))
                        &&((object.position_types>>((source&31U)*2))&3U)<2)use=true;
                if(use)spatial_fallback=true;
            }
            break;
        case 3:use=object.positions_present&&!matrix(packet->matrix_activity)&&object.selector>=2;break;
        case 4:use=object.positions_present&&matrix(packet->matrix_activity);break;
        case 5:use=object.selector<=1&&matrix(output_activity);break;
        default:break;
        }
        if(use)selected[next++]=packet;
    }
    count=next;return true;
}
} // namespace dtsx::io

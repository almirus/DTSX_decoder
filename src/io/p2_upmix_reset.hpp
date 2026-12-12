#pragma once
#include "io/p2_upmix_common.hpp"
#include "io/p2_upmix_filterbank.hpp"
#include "io/p2_upmix_matrix_statistics.hpp"
#include "io/p2_upmix_normalization.hpp"

namespace dtsx::io {
// Persistent sample/adaptive state owned independently of the configuration.
// Reset deliberately preserves both delay cursors (3DD90 initializes them).
struct P2UpmixHistoryState final {
    std::array<std::array<std::int32_t,1024>,2> time{};
    std::array<std::int32_t,134> mono_delay{};
    unsigned mono_cursor=0;
    P2UpmixPcmCorrectionState correction;
    std::array<std::int32_t,16> global_energy_gain{};
    std::array<std::array<P2UpmixPairStatisticsState,16>,3> pairs{};
    P2UpmixMatrixStatisticsState matrix;
    std::array<P2UpmixNormalizationState,3> normalization{};
};
struct P2UpmixAnalysisHistoryView final {
    P2UpmixFilterbankState* filter=nullptr;
    std::int32_t* extra=nullptr; // 128 analysis overlap words
};

// Windows3D220/x8651B50. Counts are allocated channel capacities; mono input
// forces two analysis states. Descriptors, coefficients and inactive channels
// retain their previous values. Storage is supplied by the runtime owner.
[[nodiscard]] inline int p2_reset_upmix(P2UpmixHistoryState* state,unsigned analysis_capacity,
    unsigned synthesis_capacity,unsigned input_count,P2UpmixAnalysisHistoryView* analysis,
    P2UpmixFilterbankState* synthesis,unsigned& configured) noexcept {
    if(!state)return -10006;
    for(auto& time:state->time)time.fill(0);
    state->mono_delay.fill(0);state->correction.history.fill(0);
    state->correction.previous_input=state->correction.previous_output=0;
    state->global_energy_gain.fill(0x08000000);
    p2_reset_upmix_matrix_statistics(state->matrix);
    for(unsigned g=0;g<3;++g){
        for(auto& pair:state->pairs[g])p2_reset_upmix_pair_statistics(pair);
        p2_reset_upmix_normalization(state->normalization[g]);
    }
    const auto count=input_count==1?2:analysis_capacity;
    for(unsigned i=0;i<count;++i){
        std::fill_n(analysis[i].extra,128,0);
        std::fill_n(analysis[i].filter->history,1024,0);analysis[i].filter->offset=0;
    }
    for(unsigned i=0;i<synthesis_capacity;++i){
        std::fill_n(synthesis[i].history,1024,0);synthesis[i].offset=0;
    }
    configured=0;return 0;
}
} // namespace dtsx::io

#pragma once

#include <array>
#include <cstdint>

namespace dtsx {

// Windows P2 257E0/25630/259E0, Sony dtsx2ExtractObjectMetadata and
// dtsx2ExtractInvQuantMultiUpdtObjMD. The 512-sample update axis is independent
// of ACE stream width and of the output speaker count.
struct P2ObjectUpdate final {
    std::uint32_t speaker_count = 0U;
    std::uint32_t activity_mask = 0U;
    std::uint32_t retained_word = 0U;
    std::uint32_t gain_q15 = 0U;
};

struct P2ChannelObjectMetadata final {
    std::uint32_t object_id = 256U;
    bool active = false;
    // Native object word2; 24E00 writes an APE descriptor only for0/1.
    std::uint32_t rendering_selector = 0U;
    bool static_object = false;
    bool full_mix = false;
    std::uint32_t representation = 0U;
    // Native object word6: waveform lookup key, distinct from chunk index.
    std::uint32_t waveform_id = 0U;
    std::uint32_t stream_set_id = 0U;
    std::uint32_t object_type = 0U;
    std::uint32_t channel_count = 0U;
    std::uint32_t audio_chunk_index = 0U;
    std::uint32_t spread_q31 = 0U;
    bool spread_present = false;
    bool channel_mask_present = false;
    bool re_metadata_present = false;
    bool gain_present = false;
    std::uint32_t activity_mask = 0U;
    std::uint32_t layout_index = 0U;
    bool block_update = false;
    bool type1_certified = false;
    std::array<P2ObjectUpdate, 2U> updates{};

    [[nodiscard]] std::array<std::uint32_t, 3U> registration_descriptor() const noexcept {
        return {stream_set_id, channel_count, channel_mask_present ? activity_mask : 0U};
    }
};

namespace p2_mde {
inline constexpr std::array<std::uint32_t, 14U> layouts{
    1U, 2U, 6U, 15U, 31U, 2123U, 47U, 32815U, 34987U, 34923U,
    261115U, 3U, 7U, 2115U};
inline constexpr std::array<std::uint32_t, 61U> gain_q15{
    0U,41U,52U,65U,82U,104U,130U,164U,207U,260U,328U,413U,519U,654U,
    823U,1036U,1163U,1305U,1464U,1642U,1843U,2068U,2320U,2603U,2920U,
    3277U,3677U,4125U,4629U,5193U,5827U,6172U,6538U,6925U,7336U,7771U,
    8231U,8719U,9235U,9783U,10362U,10976U,11627U,12315U,13045U,13818U,
    14637U,15504U,16423U,17396U,18427U,19519U,20675U,21900U,23170U,
    24573U,26029U,27571U,29205U,30935U,32768U};
inline constexpr std::array<std::uint32_t, 32U> spread_q31{
    0U,329638752U,644245120U,930934144U,1181975040U,1393931648U,1567448320U,
    1705960960U,1814408960U,1897946112U,1961511552U,2009400448U,2045263488U,
    2071892224U,2091863808U,2106466688U,2117418880U,2125364608U,2131162752U,
    2135457792U,2138678912U,2141041152U,2142759168U,2144047616U,2144906624U,
    2145550976U,2145980416U,2146409856U,2146624640U,2146839424U,2147054208U,
    2147268864U};

// 242E0 returns a byte; bits above the native 20-entry layout are ignored.
inline std::uint32_t speaker_count(const std::uint32_t mask) noexcept {
    constexpr std::array<unsigned, 20U> widths{
        1U,2U,2U,1U,1U,2U,2U,1U,1U,2U,2U,2U,1U,2U,1U,2U,1U,2U,2U,2U};
    unsigned count = 0U;
    for (unsigned bit = 0U; bit < widths.size(); ++bit) {
        if ((mask & (std::uint32_t{1U} << bit)) != 0U) { count += widths[bit]; }
    }
    return count;
}

template<class Reader>
bool read_layout(Reader& source, std::uint32_t& mask) noexcept {
    constexpr std::array<unsigned, 4U> widths{12U,16U,20U,32U};
    unsigned index = 0U;
    std::uint32_t bit = 0U;
    while (index < 3U) {
        if (!source.read(1U, bit)) { return false; }
        if (bit == 0U) { break; }
        ++index;
    }
    return source.read(widths[index], mask);
}

// dtsx2GetumFulBWWaveFormsInObj, as inlined by the shipped 64-bit decoder.
// The call site feeding dtsx2ExtractREObjectMD (RVA 0x259E0) is at RVA
// 0x25755..0x25785 and disassembles as:
//   8B 4B 44          mov  ecx, [rbx+44h]   ; object mask (record +68)
//   83 E1 F7          and  ecx, 0FFFFFFF7h  ; v8  = mask without primary LFE
//   8B E9 / 0F BA F5 0C  mov ebp, ecx / bts ebp, 12
//                                          ; v28 = v8 with secondary LFE forced
//   85 D2 / 0F 44 73 44  test edx,edx / cmovz esi,[rbx+44h]
//                                          ; v22 = requested ? requested : mask
//   81 E6 F7 EF FF FF and  esi, 0FFFFEFF7h ; v26 = v22 without both LFE bits
//   E8 ...            call 242E0h          ; v23 = GetNumSpeakersInLayout(v8)
//   ...               call 259E0h          ; (a4=v26, a5=v28, a6=v23)
// These three values are the native arguments for the RE-object layout
// selection, so both P2 object paths must derive them here and nowhere else.
struct P2FullBandwidthWaveforms final {
    std::uint32_t selected_layout = 0U;
    std::uint32_t reference_layout = 0U;
    std::uint32_t speaker_rows = 0U;
};

inline P2FullBandwidthWaveforms full_bandwidth_waveforms(
    const std::uint32_t object_mask,
    const std::uint32_t requested_mask) noexcept {
    const std::uint32_t without_primary_lfe = object_mask & 0xFFFFFFF7U;
    P2FullBandwidthWaveforms result;
    result.selected_layout =
        (requested_mask != 0U ? requested_mask : object_mask) & 0xFFFFEFF7U;
    result.reference_layout = without_primary_lfe | 0x1000U;
    result.speaker_rows = speaker_count(without_primary_lfe);
    return result;
}

template<class Reader>
bool read_re_update(Reader& source, P2ObjectUpdate& update, const bool initial,
    const std::uint32_t selected_layout, const std::uint32_t reference_layout,
    const std::uint32_t reference_speakers) noexcept {
    std::uint32_t value = 0U;
    if (!initial) {
        if (!source.read(1U, value)) { return false; }
        if (value == 0U) { return true; }
    }
    if (reference_layout != 0U && !source.read(1U, value)) { return false; }
    if (!source.read(2U, value)) { return false; }
    const unsigned candidates = value + 1U;
    update.speaker_count = 0U;
    update.activity_mask = 0U;
    bool selected = false;
    for (unsigned candidate = 0U; candidate < candidates; ++candidate) {
        std::uint32_t flags = 0U, mask = 0U, subset = 0U;
        if (!source.read(1U, flags) || !read_layout(source, mask)
            || !source.read(1U, subset)) { return false; }
        const unsigned speakers = speaker_count(mask);
        const bool compatible = subset != 0U
            ? (mask & selected_layout) == mask : mask == selected_layout;
        if ((compatible && !selected)
            || (compatible == selected && speakers > update.speaker_count)) {
            selected = compatible;
            update.speaker_count = speakers;
            update.activity_mask = mask;
        }
        // Each candidate's matrix immediately follows its header. P2 consumes
        // and validates these codes; its persisted block retains count/mask.
        for (unsigned row = 0U; row < reference_speakers; ++row) {
            std::uint32_t active = 0U;
            if (!source.read(speakers, active)) { return false; }
            for (unsigned column = 0U; column < speakers; ++column) {
                if ((active & (std::uint32_t{1U} << column)) == 0U) { continue; }
                if ((flags != 0U && !source.read(1U, value))
                    || !source.read(6U, value) || value > 60U) { return false; }
            }
        }
    }
    return true;
}
} // namespace p2_mde

template<class Reader>
[[nodiscard]] bool parse_p2_channel_object_metadata(Reader& source,
    P2ChannelObjectMetadata& state, const bool initial,
    const std::uint32_t frame_duration, const std::uint32_t output_layout = 0U) noexcept {
    if (!initial && state.static_object) { return true; }
    auto next = state;
    std::uint32_t value = 0U;
    if (next.object_id == 256U) { next.full_mix = true; }
    if (initial) {
        if (!source.read(3U, next.representation) || next.representation > 3U) { return false; }
        next.channel_mask_present = true;
        next.type1_certified = false;
        if (next.object_id == 256U) {
            next.active = true;
            next.audio_chunk_index = 0U;
            next.stream_set_id = 0U;
            next.object_type = 7U;
        }
        next.layout_index = 1U;
        if (next.representation != 3U && !source.read(4U, next.layout_index)) { return false; }
        if (next.layout_index < p2_mde::layouts.size()) {
            next.activity_mask = p2_mde::layouts[next.layout_index];
        } else if (!source.read(next.layout_index == 14U ? 16U : 32U, next.activity_mask)) {
            return false;
        }
        next.type1_certified = next.object_id == 256U && next.layout_index == 14U
            && (next.activity_mask == 15U || next.activity_mask == 47U || next.activity_mask == 32815U);
        next.channel_count = p2_mde::speaker_count(next.activity_mask);
        next.re_metadata_present = false;
        if (next.layout_index >= 2U) {
            if (!source.read(1U, value)) { return false; }
            next.re_metadata_present = value != 0U;
        }
    }
    const unsigned blocks = frame_duration >> 9U;
    if (blocks > 2U) { return false; }
    unsigned previous = blocks - 1U;
    for (unsigned block = 0U; block < blocks; ++block) {
        // Native sets the destination gain before copying the previous bank;
        // aliasing in a one-bank update preserves this exact order.
        next.updates[block].gain_q15 = 32768U;
        if (initial && block == 0U) { next.block_update = true; }
        else if (next.object_id == 256U) { next.block_update = false; }
        next.updates[block] = next.updates[previous];
        previous = block;
        if (!next.block_update) { continue; }
        if (initial && block == 0U) {
            if (!source.read(1U, value)) { return false; }
            next.gain_present = value != 0U;
        }
        auto& update = next.updates[block];
        update.gain_q15 = 0U;
        if (next.gain_present) {
            if (!source.read(1U, value)) { return false; }
            if (value != 0U) {
                if (!source.read(6U, value) || value > 60U) { return false; }
                update.gain_q15 = p2_mde::gain_q15[value];
            }
        }
        if (next.re_metadata_present) {
            // Native only runs the RE update when the object carries a channel
            // mask; otherwise all three arguments stay zero.
            const p2_mde::P2FullBandwidthWaveforms waveforms =
                next.channel_mask_present
                ? p2_mde::full_bandwidth_waveforms(
                    next.activity_mask, output_layout)
                : p2_mde::P2FullBandwidthWaveforms{};
            if (!p2_mde::read_re_update(source, update, initial,
                    waveforms.selected_layout, waveforms.reference_layout,
                    waveforms.speaker_rows)) {
                return false;
            }
        }
    }
    if (next.re_metadata_present) {
        if (initial) {
            if (!source.read(1U, value)) { return false; }
            next.spread_present = value != 0U;
        }
        if (next.spread_present) {
            if (!source.read(1U, value)) { return false; }
            if (value != 0U) {
                if (!source.read(5U, value)) { return false; }
                next.spread_q31 = p2_mde::spread_q31[value];
            }
        }
    }
    state = next;
    return true;
}
} // namespace dtsx

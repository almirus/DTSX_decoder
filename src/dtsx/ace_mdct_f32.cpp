#include "dtsx/ace_mdct.hpp"
#include "dtsx/ace_mdct_swap_table.generated.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

namespace dtsx {
namespace {

constexpr float kQ31ToFloat = 1.0F / 2147483648.0F;

float q31_twiddle_f32(const std::int32_t value) noexcept {
    return static_cast<float>(value) * kQ31ToFloat;
}

bool idle_tables_f32(
    const std::uint32_t order,
    std::vector<float>& ltw,
    std::vector<float>& utw) noexcept {
    std::vector<std::int32_t> ltw_q31;
    std::vector<std::int32_t> utw_q31;
    if (!ace_mdct_idle_tables(order, ltw_q31, utw_q31)) {
        return false;
    }
    ltw.resize(ltw_q31.size());
    utw.resize(utw_q31.size());
    for (std::size_t index = 0U; index < ltw_q31.size(); ++index) {
        ltw[index] = q31_twiddle_f32(ltw_q31[index]);
        utw[index] = q31_twiddle_f32(utw_q31[index]);
    }
    return true;
}

struct PairF final {
    float first = 0.0F;
    float second = 0.0F;
};

PairF add_f(const PairF a, const PairF b) noexcept {
    return {a.first + b.first, a.second + b.second};
}

PairF sub_f(const PairF a, const PairF b) noexcept {
    return {a.first - b.first, a.second - b.second};
}

PairF mul_f(const PairF a, const PairF b) noexcept {
    return {a.first * b.first, a.second * b.second};
}

PairF reverse_f(const PairF value) noexcept {
    return {value.second, value.first};
}

PairF load_f(
    const std::vector<float>& values, const std::size_t offset) noexcept {
    return {values[offset], values[offset + 1U]};
}

void store_f(
    std::vector<float>& values,
    const std::size_t offset,
    const PairF value) noexcept {
    values[offset] = value.first;
    values[offset + 1U] = value.second;
}

bool bitreversal_f32(
    std::vector<float>& values, const std::uint32_t exponent) noexcept {
    if (values.size() != 1024U || exponent < 7U || exponent > 10U) {
        return false;
    }
    using namespace native_mdct_swap_tables;
    const auto apply = [&values](const auto& table) noexcept {
        for (std::size_t i = 0U; i < table.size(); i += 4U) {
            const std::size_t a = table[i];
            const std::size_t b = table[i + 1U];
            const std::size_t c = table[i + 2U];
            const std::size_t d = table[i + 3U];
            if (a >= values.size() || b >= values.size()
                || c >= values.size() || d >= values.size()) {
                return false;
            }
            const float va = values[a];
            const float vc = values[c];
            values[a] = values[b];
            values[c] = values[d];
            values[b] = va;
            values[d] = vc;
        }
        return true;
    };
    switch (exponent - 7U) {
    case 0U:
        return apply(kSwapTable0);
    case 1U:
        return apply(kSwapTable1);
    case 2U:
        return apply(kSwapTable2);
    default:
        return apply(kSwapTable3);
    }
}

bool walsh_tcl_f32(
    std::vector<float>& values, const std::uint32_t exponent) noexcept {
    if (values.size() != 1024U || exponent < 7U || exponent > 10U) {
        return false;
    }
    std::uint32_t outer_count = 1U;
    for (std::size_t span = std::size_t{1U} << (exponent - 1U);
         span != 0U; span >>= 1U, outer_count <<= 1U) {
        const std::size_t lane_stride = 4U * span;
        for (std::uint32_t outer = 0U; outer < outer_count; outer += 2U) {
            const std::size_t base = static_cast<std::size_t>(outer / 2U)
                * lane_stride;
            for (std::size_t offset = 0U; offset < span; ++offset) {
                const std::size_t low = base + offset;
                const std::size_t high = low + span;
                const float left = values[low];
                const float right = values[high];
                values[low] = left + right;
                values[high] = left - right;
            }
        }
        for (std::uint32_t outer = 1U; outer < outer_count; outer += 2U) {
            const std::size_t base = 2U * span
                + static_cast<std::size_t>((outer - 1U) / 2U)
                    * lane_stride;
            for (std::size_t offset = 0U; offset < span; ++offset) {
                const std::size_t low = base + offset;
                const std::size_t high = low + span;
                const float left = values[low];
                const float right = values[high];
                values[low] = left - right;
                values[high] = right + left;
            }
        }
    }
    return true;
}

bool reverse_prefix_f32(
    std::vector<float>& values, const std::size_t length) noexcept {
    if (length < 16U || length > 1024U || (length & 15U) != 0U
        || length > values.size()) {
        return false;
    }
    for (std::size_t left = 0U, right = length - 1U;
         left < right; ++left, --right) {
        const float swap = values[left];
        values[left] = values[right];
        values[right] = swap;
    }
    return true;
}

bool backward_rotate_initial_f32(
    std::vector<float>& values, const std::uint32_t exponent) noexcept {
    if (exponent < 3U || exponent > 10U
        || (values.size() != (std::size_t{1U} << exponent)
            && values.size() != 1024U)) {
        return false;
    }
    std::vector<float> ltw1;
    std::vector<float> utw1;
    std::vector<float> ltw2;
    std::vector<float> utw2;
    std::vector<float> ltw3;
    std::vector<float> utw3;
    if (!idle_tables_f32(1U, ltw1, utw1)
        || !idle_tables_f32(2U, ltw2, utw2)
        || !idle_tables_f32(3U, ltw3, utw3)
        || ltw1.empty() || utw1.empty()
        || ltw2.size() < 2U || utw2.size() < 2U
        || ltw3.size() < 4U || utw3.size() < 4U) {
        return false;
    }
    // Sony AArch64 A7700 uses four float lanes, not the ARM32 two-lane
    // transpose. Keep the vld2 / trn / zip / ext lane order explicitly.
    const std::size_t blocks = (std::size_t{1U} << exponent) / 8U;
    for (std::size_t block = 0U; block < blocks; ++block) {
        const std::size_t base = block * 8U;
        std::array<float, 4> even{};
        std::array<float, 4> odd{};
        for (std::size_t lane = 0U; lane < 4U; ++lane) {
            const float x = values[base + 2U * lane];
            const float p = values[base + 2U * lane + 1U] - ltw1[0] * x;
            even[lane] = x + utw1[0] * p;
            odd[lane] = p - ltw1[0] * even[lane];
        }
        const std::array<float, 4> trn1{
            even[0], odd[0], even[2], odd[2]};
        const std::array<float, 4> trn2{
            odd[1], even[1], odd[3], even[3]};
        std::array<float, 4> rotated{};
        std::array<float, 4> residual{};
        for (std::size_t lane = 0U; lane < 4U; ++lane) {
            const float p = trn2[lane] - ltw2[lane % 2U] * trn1[lane];
            rotated[lane] = trn1[lane] + utw2[lane % 2U] * p;
            residual[lane ^ 1U] = p - ltw2[lane % 2U] * rotated[lane];
        }
        // trn1/trn2 followed by zip1/zip2 and ext(..., 8).
        const std::array<float, 4> low{
            rotated[0], rotated[1], residual[0], residual[1]};
        const std::array<float, 4> high{
            residual[3], residual[2], rotated[3], rotated[2]};
        for (std::size_t lane = 0U; lane < 4U; ++lane) {
            const float p = high[lane] - ltw3[lane] * low[lane];
            const float y = low[lane] + utw3[lane] * p;
            values[base + lane] = y;
            values[base + 7U - lane] = p - ltw3[lane] * y;
        }
    }
    return true;
}

bool backward_rotate_f32(
    std::vector<float>& values, const std::uint32_t exponent) noexcept {
    if (!backward_rotate_initial_f32(values, exponent)
        || exponent < 3U || exponent > 10U) {
        return false;
    }
    std::vector<float> ltw;
    std::vector<float> utw;
    const auto get_tables = [&ltw, &utw](const std::uint32_t order) {
        return idle_tables_f32(order, ltw, utw);
    };
    bool valid_access = true;
    const auto load = [&values, &valid_access](
                          const std::int64_t byte_offset) noexcept {
        if (byte_offset < 0 || (byte_offset & 3LL) != 0
            || static_cast<std::uint64_t>(byte_offset / 4 + 1)
                   >= values.size()) {
            valid_access = false;
            return PairF{};
        }
        const std::size_t index = static_cast<std::size_t>(byte_offset / 4);
        return PairF{values[index], values[index + 1U]};
    };
    const auto store = [&values, &valid_access](
                           const std::int64_t byte_offset,
                           const PairF pair) noexcept {
        if (byte_offset < 0 || (byte_offset & 3LL) != 0
            || static_cast<std::uint64_t>(byte_offset / 4 + 1)
                   >= values.size()) {
            valid_access = false;
            return;
        }
        const std::size_t index = static_cast<std::size_t>(byte_offset / 4);
        values[index] = pair.first;
        values[index + 1U] = pair.second;
    };
    const std::uint32_t half = 1U << (exponent - 1U);
    std::uint32_t v33 = half >> 3U;
    std::uint32_t v34 = 16U;
    std::uint32_t v107 = 3U;
    const std::uint32_t v102 = exponent - 2U;
    while (v107 < v102) {
        if (v33 != 0U && v34 >= 16U) {
            const std::uint32_t groups = v33;
            const std::uint32_t inner = v34 >> 4U;
            if (!get_tables(v107 + 1U)) {
                return false;
            }
            for (std::uint32_t group = 0U; group < groups; ++group) {
                std::int64_t v38 = static_cast<std::int64_t>(4U * v34)
                    + static_cast<std::int64_t>(group)
                        * static_cast<std::int64_t>(4U * v34);
                const std::int64_t v37 =
                    static_cast<std::int64_t>(group) * 4LL
                    * static_cast<std::int64_t>(v34);
                for (std::uint32_t item = 0U; item < inner; ++item) {
                    const std::int64_t a2_offset = v37
                        + static_cast<std::int64_t>(item) * 32LL;
                    const std::int64_t v48_offset = -32LL + v38;
                    const std::int64_t v45_offset = -8LL + v38;
                    const PairF v52 = load(a2_offset);
                    const PairF v58 = load(a2_offset + 16LL);
                    const PairF v56 = load(a2_offset + 8LL);
                    const PairF v57 = load(a2_offset + 24LL);
                    const std::size_t tw = static_cast<std::size_t>(item) * 8U;
                    if (tw + 7U >= ltw.size() || tw + 7U >= utw.size()) {
                        return false;
                    }
                    const PairF v59 = sub_f(
                        reverse_f(load(v48_offset + 24LL)),
                        mul_f(v52, {ltw[tw], ltw[tw + 1U]}));
                    const PairF v61 = sub_f(
                        reverse_f(load(v48_offset + 16LL)),
                        mul_f(v56, {ltw[tw + 2U], ltw[tw + 3U]}));
                    const PairF v65 = sub_f(
                        reverse_f(load(v48_offset)),
                        mul_f(v57, {ltw[tw + 6U], ltw[tw + 7U]}));
                    const PairF v67 = sub_f(
                        reverse_f(load(v48_offset + 8LL)),
                        mul_f(v58, {ltw[tw + 4U], ltw[tw + 5U]}));
                    const PairF v68 = add_f(
                        mul_f(v59, {utw[tw], utw[tw + 1U]}), v52);
                    const PairF v69 = add_f(
                        mul_f(v65, {utw[tw + 6U], utw[tw + 7U]}), v57);
                    const PairF v70 = add_f(
                        mul_f(v61, {utw[tw + 2U], utw[tw + 3U]}), v56);
                    const PairF v71 = mul_f(
                        v69, {ltw[tw + 6U], ltw[tw + 7U]});
                    const PairF v72 = add_f(
                        mul_f(v67, {utw[tw + 4U], utw[tw + 5U]}), v58);
                    store(a2_offset, v68);
                    store(a2_offset + 8LL, v70);
                    store(a2_offset + 24LL, v69);
                    store(a2_offset + 16LL, v72);
                    store(v45_offset, reverse_f(sub_f(v59,
                        mul_f(v68, {ltw[tw], ltw[tw + 1U]}))));
                    store(v45_offset - 8LL, reverse_f(sub_f(v61,
                        mul_f(v70, {ltw[tw + 2U], ltw[tw + 3U]}))));
                    store(v45_offset - 16LL, reverse_f(sub_f(v67,
                        mul_f(v72, {ltw[tw + 4U], ltw[tw + 5U]}))));
                    store(v45_offset - 24LL, reverse_f(sub_f(v65, v71)));
                    v38 -= 32LL;
                }
            }
        }
        v33 >>= 1U;
        ++v107;
        v34 <<= 1U;
    }
    v34 = (v102 < 4U ? 16U : (1U << (exponent - 1U)));
    if ((v34 >> 2U) == 0U) {
        return true;
    }
    std::vector<float> ltw_next;
    std::vector<float> utw_next;
    if (!get_tables(v102 + 1U) || ltw.size() < 2U || utw.size() < 2U
        || !idle_tables_f32(v102 + 2U, ltw_next, utw_next)
        || ltw_next.size() < 8U || utw_next.size() < 8U) {
        return false;
    }
    const std::uint32_t count = v34 >> 2U;
    for (std::uint32_t index = 0U; index < count; ++index) {
        const std::int64_t offset = static_cast<std::int64_t>(index) * 8LL;
        const std::int64_t front_hi =
            static_cast<std::int64_t>(8U * v34 - 8U) - offset;
        const std::int64_t front_lo =
            static_cast<std::int64_t>(4U * v34 - 8U) - offset;
        const std::int64_t out_hi = static_cast<std::int64_t>(4U * v34)
            + offset;
        const std::size_t twiddle_offset =
            static_cast<std::size_t>(offset / 4LL);
        const std::size_t front_twiddle_offset =
            static_cast<std::size_t>(front_lo / 4LL);
        const PairF v87 = load(offset);
        const PairF v91 = load_f(ltw, twiddle_offset);
        const PairF v83 = load_f(utw, twiddle_offset);
        const PairF ltw1_1 = load_f(ltw_next, twiddle_offset);
        const PairF utw1_1 = load_f(utw_next, twiddle_offset);
        const PairF v90 = reverse_f(load_f(ltw_next, front_twiddle_offset));
        const PairF v92 = reverse_f(load_f(utw_next, front_twiddle_offset));
        const PairF v93 = sub_f(reverse_f(load(front_lo)), mul_f(v87, v91));
        const PairF v94 = sub_f(
            reverse_f(load(front_hi)), mul_f(load(out_hi), v91));
        const PairF v95 = add_f(mul_f(v93, v83), v87);
        const PairF v96 = add_f(mul_f(v94, v83), load(out_hi));
        const PairF v97 = sub_f(v93, mul_f(v95, v91));
        const PairF v98 = sub_f(
            sub_f(v94, mul_f(v96, v91)), mul_f(v95, ltw1_1));
        const PairF v99 = sub_f(v96, mul_f(v97, v90));
        const PairF v100 = add_f(mul_f(v98, utw1_1), v95);
        const PairF v101 = add_f(mul_f(v99, v92), v97);
        store(offset, v100);
        store(front_lo, reverse_f(v101));
        store(out_hi, sub_f(v99, mul_f(v101, v90)));
        store(front_hi, reverse_f(sub_f(v98, mul_f(v100, ltw1_1))));
    }
    return valid_access;
}

} // namespace

bool ace_mdct_native_transform_f32(
    std::vector<float>& values, const std::uint32_t exponent) noexcept {
    if (exponent < 7U || exponent > 10U || values.size() != 1024U) {
        return false;
    }
    if (!bitreversal_f32(values, exponent)
        || !walsh_tcl_f32(values, exponent)
        || !backward_rotate_f32(values, exponent)
        || !reverse_prefix_f32(values, std::size_t{1U} << exponent)) {
        return false;
    }
    for (std::size_t index = 0U; index < (std::size_t{1U} << exponent);
         ++index) {
        if (!std::isfinite(values[index])) {
            return false;
        }
    }
    return true;
}

} // namespace dtsx

#pragma once

#include "io/p2_upmix_trig.hpp"
#include "io/p2_hull_tables.generated.hpp"
#include <array>
#include <cstdint>
#include <vector>

namespace dtsx::io {

using P2Vector3 = std::array<std::int32_t, 3>;
using P2Matrix3 = std::array<std::int32_t, 9>; // native column-major storage

namespace p2_hull_detail {
inline std::int32_t add(std::int32_t a, std::int32_t b) noexcept {
    return static_cast<std::int32_t>(static_cast<std::uint32_t>(a) + static_cast<std::uint32_t>(b));
}
inline std::int32_t multiply_q31(std::int32_t a, std::int32_t b) noexcept {
    return static_cast<std::int32_t>((static_cast<std::int64_t>(a) * b + 0x40000000LL) >> 31);
}
// Windows 34080 / 344B0. Quantize to native millidegrees and back; this
// reciprocal implementation is intentionally not replaced by integer /1000.
inline std::int32_t millidegrees(std::int32_t value) noexcept {
    const auto rounded = static_cast<std::int32_t>((static_cast<std::int64_t>(value) * 0x7D000000LL + 0x40000000LL) >> 31);
    return static_cast<std::int32_t>((static_cast<std::int64_t>(rounded) + 0x800) >> 12);
}
inline std::int32_t degrees(std::int32_t value) noexcept {
    return dtsx::ace_divide_windows_i32(10, value, 32, 0x7D000000, 11);
}
inline std::int32_t turns(std::int32_t degrees_q22) noexcept {
    const auto radians_q22 = static_cast<std::int32_t>((static_cast<std::int64_t>(degrees_q22) * 0x23BE8D4LL + 0x40000000LL) >> 31);
    return static_cast<std::int32_t>((static_cast<std::int64_t>(radians_q22) * 0x28BE60DBLL + 0x200000LL) >> 22);
}
}

// Windows 62320. Full-turn phases in 2^32, radius and Cartesian result Q30.
// Round each multiply separately, including negation before the Z product.
[[nodiscard]] inline P2Vector3 p2_point_on_sphere(std::int32_t azimuth_turns,
    std::int32_t elevation_turns, std::int32_t radius) noexcept {
    using namespace p2_hull_detail;
    const auto elevation_cosine = p2_upmix_cos_turns(elevation_turns);
    const auto elevation_sine = p2_upmix_sin_turns(elevation_turns);
    const auto negative_azimuth_cosine = static_cast<std::int32_t>(0U
        - static_cast<std::uint32_t>(p2_upmix_cos_turns(azimuth_turns)));
    return {multiply_q31(multiply_q31(p2_upmix_sin_turns(azimuth_turns), elevation_cosine), radius),
        multiply_q31(elevation_sine, radius),
        multiply_q31(multiply_q31(negative_azimuth_cosine, elevation_cosine), radius)};
}

// Polar type10 -> Cartesian type1 portion of 3AB10. No float conversion.
[[nodiscard]] inline int p2_polar_to_cartesian(const P2Vector3& polar, P2Vector3& cartesian) noexcept {
    if (static_cast<std::uint32_t>(polar[1]) + 0x16800000U > 0x2D000000U || polar[2] < 0) return -10006;
    cartesian = p2_point_on_sphere(p2_hull_detail::turns(polar[0]), p2_hull_detail::turns(polar[1]), polar[2]);
    return 0;
}

// Windows B1E80: wrap the three-product accumulator at 64 bits and round
// once per output component. This differs from three rounded multiplies.
[[nodiscard]] inline P2Vector3 p2_matrix3_multiply(const P2Matrix3& matrix,
    const P2Vector3& input) noexcept {
    P2Vector3 result{};
    for (unsigned row = 0; row < 3; ++row) {
        std::uint64_t sum = 0x20000000ULL;
        for (unsigned column = 0; column < 3; ++column)
            sum += static_cast<std::uint64_t>(static_cast<std::int64_t>(matrix[column * 3 + row]) * input[column]);
        result[row] = static_cast<std::int32_t>(static_cast<std::int64_t>(sum) >> 30);
    }
    return result;
}

struct P2HullFace final {
    P2Matrix3 inverse{};
    std::array<unsigned, 3> channels{};
};

// B17F0 / B1910, Q30 input. Native determinant rounds twice per triple
// product; the adjugate rounds both products before subtracting them.
[[nodiscard]] inline std::int32_t p2_matrix3_determinant(const P2Matrix3& matrix) noexcept {
    const auto product = [](std::int32_t a, std::int32_t b) {
        return static_cast<std::int32_t>((static_cast<std::int64_t>(a) * b + 0x20000000LL) >> 30);
    };
    const auto triple = [&](unsigned a, unsigned b, unsigned c) {
        return static_cast<std::uint32_t>(product(product(matrix[a], matrix[b]), matrix[c]));
    };
    return static_cast<std::int32_t>(triple(0,4,8) - triple(0,5,7) - triple(1,3,8)
        - triple(2,4,6) + triple(1,5,6) + triple(2,3,7));
}

[[nodiscard]] inline P2Matrix3 p2_matrix3_inverse(const P2Matrix3& matrix, unsigned output_q = 24) noexcept {
    P2Matrix3 result{};
    const auto determinant = p2_matrix3_determinant(matrix);
    if (!determinant) return result;
    constexpr unsigned pairs[9][4]{{4,8,7,5},{7,2,1,8},{1,5,4,2},
        {6,5,3,8},{0,8,6,2},{3,2,0,5},{3,7,6,4},{6,1,0,7},{0,4,3,1}};
    const auto product = [&](unsigned a, unsigned b) {
        return static_cast<std::uint32_t>((static_cast<std::int64_t>(matrix[a]) * matrix[b] + 0x20000000LL) >> 30);
    };
    for (unsigned lane = 0; lane < 9; ++lane) {
        const auto& p = pairs[lane];
        const auto cofactor = static_cast<std::int32_t>(product(p[0],p[1]) - product(p[2],p[3]));
        result[lane] = dtsx::ace_divide_windows_i32(32U-output_q, cofactor, 2, determinant, 2);
    }
    return result;
}

// Point-source kernel of Windows A0BA0 -> A2530. Hull construction and
// nonzero source spread are separate stages; faces are owned, never DLL views.
struct P2HullPointPanner final {
    unsigned channel_count = 0;
    unsigned tolerance = 16;
    std::vector<P2HullFace> faces;

    // A2FA0: literal families first, otherwise enumerate triples in native
    // order, reject interior planes and reverse inward-facing triples.
    [[nodiscard]] int initialize(const std::vector<P2Vector3>& vertices, unsigned epsilon = 16,
        std::uint32_t layout_mask = 0) {
        if (vertices.empty() || vertices.size() > 64 || epsilon > 0x4189U) return -10006;
        P2HullPointPanner next;
        next.channel_count = static_cast<unsigned>(vertices.size());
        next.tolerance = epsilon;
        const p2_hull_tables::Face* literal_faces = nullptr;
        std::size_t literal_count = 0;
        const auto use_literal = [&](const auto& table) { literal_faces = table.data(); literal_count = table.size(); };
        // A2FA0's literal branches share the 5px/7px hulls across heights.
        switch (layout_mask & 0xFFFEFFDFU) {
        case 6: use_literal(p2_hull_tables::faces_6); break;
        case 0xA006: use_literal(p2_hull_tables::faces_40966); break;
        case 7: use_literal(p2_hull_tables::faces_7); break;
        case 0xA007: use_literal(p2_hull_tables::faces_40967); break;
        case 0x1F: case 0xA01F: case 0x180A01F: use_literal(p2_hull_tables::faces_31); break;
        case 0x787: case 0xA787: case 0x180A787: use_literal(p2_hull_tables::faces_1927); break;
        default: break;
        }
        if (literal_faces) {
            for (std::size_t i = 0; i < literal_count; ++i) {
                const auto& face = literal_faces[i];
                for (const auto channel : face.channels) if (channel >= vertices.size()) return -10006;
                next.faces.push_back({face.inverse,face.channels});
            }
            *this = std::move(next);
            return 0;
        }
        const auto side_tolerance = static_cast<std::int32_t>(epsilon << 6);
        const auto significance = [&](std::int32_t value) {
            return value > side_tolerance || value < -side_tolerance;
        };
        const auto product = [](std::int32_t a, std::int32_t b) {
            return static_cast<std::int32_t>((static_cast<std::int64_t>(a) * b + 0x20000000LL) >> 30);
        };
        const auto orientation = [&](const std::array<unsigned,3>& channels) {
            int previous = 2;
            for (unsigned edge = 0; edge < 3; ++edge) {
                const auto& a = vertices[channels[edge]];
                const auto& b = vertices[channels[(edge+1)%3]];
                P2Vector3 normal{};
                for (unsigned lane = 0; lane < 3; ++lane)
                    normal[lane] = p2_hull_detail::add(product(a[(lane+1)%3], b[(lane+2)%3]),
                        static_cast<std::int32_t>(0U-static_cast<std::uint32_t>(product(a[(lane+2)%3], b[(lane+1)%3]))));
                bool positive = true, negative = true;
                for (const auto channel : channels) {
                    const auto& v = vertices[channel];
                    const auto dot = p2_hull_detail::add(p2_hull_detail::add(product(normal[0],v[0]),
                        product(normal[1],v[1])), product(normal[2],v[2]));
                    positive = positive && dot >= -side_tolerance;
                    negative = negative && dot <= side_tolerance;
                }
                const int sign = positive != negative ? (positive ? 1 : -1) : 0;
                if (previous == 2) previous = sign;
                else if (previous != sign) previous = 0;
            }
            return previous;
        };
        for (unsigned i = 0; i < vertices.size(); ++i)
            for (unsigned j = i+1; j < vertices.size(); ++j)
                for (unsigned k = j+1; k < vertices.size(); ++k) {
                    std::array<unsigned,3> channels{i,j,k};
                    P2Matrix3 matrix{};
                    for (unsigned column = 0; column < 3; ++column)
                        std::copy(vertices[channels[column]].begin(), vertices[channels[column]].end(), matrix.begin()+column*3);
                    const bool upper = vertices[i][1] >= -side_tolerance && vertices[j][1] >= -side_tolerance && vertices[k][1] >= -side_tolerance;
                    const bool lower = vertices[i][1] <= side_tolerance && vertices[j][1] <= side_tolerance && vertices[k][1] <= side_tolerance;
                    if ((!upper && !lower) || !significance(p2_matrix3_determinant(matrix))) continue;
                    auto inverse = p2_matrix3_inverse(matrix);
                    bool exterior = true;
                    for (unsigned other = 0; other < vertices.size() && exterior; ++other) {
                        if (other == i || other == j || other == k) continue;
                        if (!(upper && lower)) {
                            if (upper && vertices[other][1] < -side_tolerance) continue;
                            if (lower && vertices[other][1] > side_tolerance) continue;
                        }
                        const auto gain = p2_matrix3_multiply(inverse, vertices[other]);
                        const auto sum = p2_hull_detail::add(p2_hull_detail::add(gain[0], gain[1]), gain[2]);
                        if (sum > static_cast<std::int32_t>(0x1000000U + epsilon * 100U)) exterior = false;
                    }
                    if (!exterior) continue;
                    if (static_cast<unsigned>(side_tolerance) > 0x4189U) return -10006;
                    if (orientation(channels) == -1) {
                        std::swap(channels[0], channels[2]);
                        for (unsigned lane = 0; lane < 3; ++lane) std::swap(matrix[lane], matrix[6+lane]);
                        inverse = p2_matrix3_inverse(matrix);
                    }
                    next.faces.push_back({inverse,channels});
                }
        *this = std::move(next);
        return 0;
    }

    [[nodiscard]] int weights(const P2Vector3& direction, std::vector<std::int32_t>& output,
        std::int32_t& coverage) const {
        if (tolerance > 0x4189U || channel_count > 64) return -10006;
        for (const auto& face : faces)
            for (const auto channel : face.channels) if (channel >= channel_count) return -10006;
        output.assign(channel_count, 0);
        std::int32_t accumulated_coverage = 0;
        for (const auto& face : faces) {
            const auto gain = p2_matrix3_multiply(face.inverse, direction);
            const auto threshold = -static_cast<std::int32_t>(tolerance);
            if (gain[0] < threshold || gain[1] < threshold || gain[2] < threshold) continue;
            const auto t = static_cast<std::int32_t>(tolerance);
            const unsigned positive = (gain[0] > t) + (gain[1] > t) + (gain[2] > t);
            // Native reads all three old lanes before writing any result.
            const P2Vector3 old{output[face.channels[0]], output[face.channels[1]], output[face.channels[2]]};
            for (unsigned lane = 0; lane < 3; ++lane)
                output[face.channels[lane]] = p2_hull_detail::add(old[lane], positive == 2 ? gain[lane] >> 1 : gain[lane]);
            accumulated_coverage = p2_hull_detail::add(accumulated_coverage, positive == 2 ? 0x200000 : 0x400000);
        }
        if (accumulated_coverage > 0x400000)
            for (auto& value : output)
                value = dtsx::ace_divide_windows_i32(8, value, 8, accumulated_coverage, 10);
        coverage = accumulated_coverage;
        return 0;
    }

    [[nodiscard]] int pan(std::int32_t azimuth, std::int32_t elevation,
        std::vector<std::int32_t>& output, unsigned& found) const {
        if (static_cast<std::uint32_t>(elevation) + 0x16800000U > 0x2D000000U) return -10006;
        const auto rounded_azimuth = p2_hull_detail::degrees(p2_hull_detail::millidegrees(azimuth));
        const auto rounded_elevation = p2_hull_detail::degrees(p2_hull_detail::millidegrees(elevation));
        if (static_cast<std::uint32_t>(rounded_elevation) + 0x16800000U > 0x2D000000U) return -10006;
        const auto direction = p2_point_on_sphere(p2_hull_detail::turns(rounded_azimuth),
            p2_hull_detail::turns(rounded_elevation), 0x40000000);
        std::int32_t coverage = 0;
        const auto status = weights(direction, output, coverage);
        if (status < 0) return status;
        if (coverage <= 0) return -10012;
        found = 1;
        return 0;
    }
};

} // namespace dtsx::io

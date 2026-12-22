// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <unordered_map>
#include <vector>

namespace IFol::GrassBend
{
    inline constexpr int   kMaxBands = 10;
    inline constexpr float kBandHeight = 12.0f;
    inline constexpr float kTallBand = 24.0f;
    inline constexpr float kTipShare = 1.5f;
    inline constexpr int   kRowWords = 16;

    inline std::uint16_t ToHalf(float a_value)
    {
        std::uint32_t x = 0;
        std::memcpy(&x, &a_value, sizeof(x));
        const std::uint32_t sign = (x >> 16) & 0x8000u;
        const std::int32_t  exp = static_cast<std::int32_t>((x >> 23) & 0xFFu) - 127 + 15;
        std::uint32_t       man = x & 0x7FFFFFu;
        if (exp <= 0) {
            if (exp < -10) {
                return static_cast<std::uint16_t>(sign);
            }
            man |= 0x800000u;
            const std::uint32_t shift = static_cast<std::uint32_t>(14 - exp);
            std::uint32_t       half = man >> shift;
            if ((man >> (shift - 1)) & 1u) {
                ++half;
            }
            return static_cast<std::uint16_t>(sign | half);
        }
        if (exp >= 31) {
            return static_cast<std::uint16_t>(sign | 0x7BFFu);
        }
        std::uint32_t half = (static_cast<std::uint32_t>(exp) << 10) | (man >> 13);
        if (man & 0x1000u) {
            ++half;
        }
        return static_cast<std::uint16_t>(sign | half);
    }

    inline float FromHalf(std::uint16_t a_h)
    {
        const std::uint32_t sign = (a_h >> 15) & 1u, exp = (a_h >> 10) & 0x1Fu, man = a_h & 0x3FFu;
        float               v = 0.0f;
        if (exp == 0) {
            v = std::ldexp(static_cast<float>(man), -24);
        } else if (exp != 31) {
            v = std::ldexp(static_cast<float>(man | 0x400u), static_cast<int>(exp) - 25);
        }
        return sign ? -v : v;
    }

    enum class Kind : std::uint8_t
    {
        kSkip,
        kByte,
        kFloat,
        kHalf
    };

    struct Layout
    {
        std::uint32_t     stride{ 0 };
        std::uint32_t     posOffset{ 0 };
        bool              posFloat{ true };
        std::vector<Kind> kinds;

        bool Make(std::uint32_t a_stride, std::uint32_t a_pos, std::int32_t a_uv, std::int32_t a_uv2)
        {
            stride = a_stride;
            posOffset = a_pos;
            if (stride < 8 || stride > 64 || a_uv < 0) {
                return false;
            }
            const auto uv = static_cast<std::uint32_t>(a_uv);
            posFloat = uv >= a_pos + 16 || (uv < a_pos && a_pos + 16 <= stride);
            const std::uint32_t size = posFloat ? 4 : 2, bytes = 4 * size;
            if (a_pos + bytes > stride || uv + 4 > stride) {
                return false;
            }
            kinds.assign(stride, Kind::kByte);
            for (std::uint32_t k = 0; k < bytes; ++k) {
                kinds[a_pos + k] = k % size == 0 ? (posFloat ? Kind::kFloat : Kind::kHalf) : Kind::kSkip;
            }
            auto halves = [&](std::uint32_t a_at) {
                for (std::uint32_t k = 0; k < 4; ++k) {
                    kinds[a_at + k] = k % 2 == 0 ? Kind::kHalf : Kind::kSkip;
                }
            };
            halves(uv);
            if (a_uv2 >= 0 && static_cast<std::uint32_t>(a_uv2) + 4 <= stride) {
                halves(static_cast<std::uint32_t>(a_uv2));
            }
            return true;
        }

        float Z(const std::uint8_t* a_vertex) const
        {
            if (posFloat) {
                float z = 0.0f;
                std::memcpy(&z, a_vertex + posOffset + 8, sizeof(z));
                return z;
            }
            std::uint16_t h = 0;
            std::memcpy(&h, a_vertex + posOffset + 4, sizeof(h));
            return FromHalf(h);
        }

        void Position(const std::uint8_t* a_vertex, float a_out[3]) const
        {
            for (int i = 0; i < 3; ++i) {
                if (posFloat) {
                    std::memcpy(&a_out[i], a_vertex + posOffset + 4 * i, sizeof(float));
                } else {
                    std::uint16_t h = 0;
                    std::memcpy(&h, a_vertex + posOffset + 2 * i, sizeof(h));
                    a_out[i] = FromHalf(h);
                }
            }
        }

        void Lerp(std::vector<std::uint8_t>& a_vertices, std::uint32_t a_a, std::uint32_t a_b, float a_t) const
        {
            const std::size_t at = a_vertices.size();
            a_vertices.resize(at + stride);
            const std::uint8_t* va = a_vertices.data() + static_cast<std::size_t>(a_a) * stride;
            const std::uint8_t* vb = a_vertices.data() + static_cast<std::size_t>(a_b) * stride;
            std::uint8_t*       o = a_vertices.data() + at;
            for (std::size_t k = 0; k < stride; ++k) {
                switch (kinds[k]) {
                case Kind::kFloat:
                    {
                        float x = 0.0f, y = 0.0f;
                        std::memcpy(&x, va + k, 4);
                        std::memcpy(&y, vb + k, 4);
                        const float r = x + (y - x) * a_t;
                        std::memcpy(o + k, &r, 4);
                        break;
                    }
                case Kind::kHalf:
                    {
                        std::uint16_t x = 0, y = 0;
                        std::memcpy(&x, va + k, 2);
                        std::memcpy(&y, vb + k, 2);
                        const std::uint16_t r = ToHalf(FromHalf(x) + (FromHalf(y) - FromHalf(x)) * a_t);
                        std::memcpy(o + k, &r, 2);
                        break;
                    }
                case Kind::kByte:
                    o[k] = static_cast<std::uint8_t>(std::clamp(std::lround(va[k] + (static_cast<float>(vb[k]) - va[k]) * a_t), 0L, 255L));
                    break;
                default:
                    break;
                }
            }
        }
    };

    struct Cut
    {
        int                                     bands{ 0 };
        float                                   edges[kMaxBands + 1]{};
        float                                   top{ 0.0f };
        float                                   mid[kMaxBands]{};
        std::vector<std::uint8_t>               vertices;
        std::uint32_t                           vertexCount{ 0 };
        std::vector<std::vector<std::uint16_t>> idx;
    };

    inline bool CutMesh(const Layout& a_layout, const std::uint8_t* a_data, std::uint32_t a_vertices, const std::uint16_t* a_idx, std::uint32_t a_triangles,
        Cut& a_out)
    {
        if (!a_data || !a_idx || a_vertices < 3 || a_triangles < 1) {
            return false;
        }
        a_out = Cut{};
        a_out.vertices.assign(a_data, a_data + static_cast<std::size_t>(a_vertices) * a_layout.stride);
        std::vector<float> z(a_vertices);
        float              top = -1e30f;
        for (std::uint32_t v = 0; v < a_vertices; ++v) {
            z[v] = a_layout.Z(a_out.vertices.data() + static_cast<std::size_t>(v) * a_layout.stride);
            if (!std::isfinite(z[v]) || std::abs(z[v]) > 4000.0f) {
                return false;
            }
            top = std::max(top, z[v]);
        }
        if (top < 4.0f) {
            return false;
        }
        const int bands = top > 6.0f * kTallBand ? std::clamp(static_cast<int>(top / kTallBand) + 1, 6, kMaxBands) :
                                                   std::clamp(static_cast<int>(top / kBandHeight) + 1, 3, 6);
        a_out.bands = bands;
        a_out.top = top;
        a_out.edges[0] = -1e30f;
        for (int k = 1; k < bands; ++k) {
            a_out.edges[k] = top * static_cast<float>(k) / static_cast<float>(bands);
        }
        a_out.edges[bands] = 1e30f;
        for (int k = 0; k < bands; ++k) {
            const float lo = k == 0 ? 0.0f : a_out.edges[k], hi = k == bands - 1 ? top : a_out.edges[k + 1];
            a_out.mid[k] = std::clamp((lo + hi) * 0.5f / top, 0.0f, 1.0f);
        }
        a_out.idx.assign(static_cast<std::size_t>(bands), {});

        std::unordered_map<std::uint64_t, std::uint32_t> made;
        auto cutVertex = [&](std::uint32_t a_a, std::uint32_t a_b, int a_edge) -> std::uint32_t {
            const std::uint32_t lo = std::min(a_a, a_b), hi = std::max(a_a, a_b);
            const std::uint64_t key = (static_cast<std::uint64_t>(lo) << 36) | (static_cast<std::uint64_t>(hi) << 8) | static_cast<std::uint64_t>(a_edge);
            if (const auto it = made.find(key); it != made.end()) {
                return it->second;
            }
            const float c = a_out.edges[a_edge];
            const float t = std::clamp((c - z[lo]) / (z[hi] - z[lo]), 0.0f, 1.0f);
            const auto  index = static_cast<std::uint32_t>(z.size());
            a_layout.Lerp(a_out.vertices, lo, hi, t);
            z.push_back(c);
            made.emplace(key, index);
            return index;
        };

        auto clip = [&](const std::vector<std::uint32_t>& a_poly, int a_edge, bool a_above) {
            std::vector<std::uint32_t> out;
            const float                c = a_out.edges[a_edge];
            for (std::size_t i = 0; i < a_poly.size(); ++i) {
                const std::uint32_t a = a_poly[i], b = a_poly[(i + 1) % a_poly.size()];
                const bool          ina = a_above ? z[a] >= c : z[a] <= c;
                const bool          inb = a_above ? z[b] >= c : z[b] <= c;
                if (ina) {
                    out.push_back(a);
                }
                if (ina != inb && z[a] != z[b] && z[a] != c && z[b] != c) {
                    out.push_back(cutVertex(a, b, a_edge));
                }
            }
            return out;
        };
        for (std::uint32_t t = 0; t < a_triangles; ++t) {
            const std::uint32_t tri[3] = { a_idx[t * 3], a_idx[t * 3 + 1], a_idx[t * 3 + 2] };
            if (tri[0] >= a_vertices || tri[1] >= a_vertices || tri[2] >= a_vertices) {
                return false;
            }
            const float zlo = std::min({ z[tri[0]], z[tri[1]], z[tri[2]] }), zhi = std::max({ z[tri[0]], z[tri[1]], z[tri[2]] });
            for (int k = 0; k < bands; ++k) {
                const float lo = a_out.edges[k], hi = a_out.edges[k + 1];

                const bool overlaps = zlo < hi && zhi > lo;
                const bool flatHere = zlo == zhi && zlo >= lo && zlo < hi;
                if (!overlaps && !flatHere) {
                    continue;
                }
                std::vector<std::uint32_t> poly(tri, tri + 3);
                if (k > 0 && zlo < a_out.edges[k]) {
                    poly = clip(poly, k, true);
                }
                if (k < bands - 1 && zhi > a_out.edges[k + 1]) {
                    poly = clip(poly, k + 1, false);
                }
                auto& idx = a_out.idx[static_cast<std::size_t>(k)];
                for (std::size_t i = 1; i + 1 < poly.size(); ++i) {
                    if (poly[0] != poly[i] && poly[i] != poly[i + 1] && poly[0] != poly[i + 1]) {
                        idx.push_back(static_cast<std::uint16_t>(poly[0]));
                        idx.push_back(static_cast<std::uint16_t>(poly[i]));
                        idx.push_back(static_cast<std::uint16_t>(poly[i + 1]));
                    }
                }
            }
            if (z.size() > 60000) {
                return false;
            }
        }
        a_out.vertexCount = static_cast<std::uint32_t>(z.size());
        return true;
    }

    struct BandRow
    {
        float p[3];
        float up[3];
    };

    inline float Reach(float a_tip, float a_n)
    {
        constexpr int kSteps = 32;
        float         sum = 0.0f;
        for (int i = 0; i < kSteps; ++i) {
            const float s = (static_cast<float>(i) + 0.5f) / kSteps;
            sum += std::sin(a_tip * (1.0f - std::pow(1.0f - s, a_n)));
        }
        return sum / kSteps;
    }

    inline constexpr int   kCurveCells = 96;
    inline constexpr float kRightAngle = 1.5707963f;
    inline void            Curve(float a_angle, float& a_tip, float& a_n)
    {
        constexpr int   kCells = kCurveCells;
        constexpr float kTop = kRightAngle;
        struct Table
        {
            float n[kCurveCells + 1];
            Table()
            {
                for (int i = 0; i <= kCurveCells; ++i) {
                    const float angle = kRightAngle * static_cast<float>(i) / kCurveCells;
                    const float tip = std::min(std::max(angle * kTipShare, 1e-4f), kRightAngle);
                    const float want = std::sin(angle);
                    float       lo = 0.3f, hi = 60.0f;
                    for (int it = 0; it < 40; ++it) {
                        const float mid = 0.5f * (lo + hi);
                        (Reach(tip, mid) < want ? lo : hi) = mid;
                    }
                    n[i] = 0.5f * (lo + hi);
                }
            }
        };
        static const Table table;
        const float        angle = std::clamp(a_angle, 0.0f, kTop);
        const float        at = angle / kTop * kCells;
        const int          i = std::min(static_cast<int>(at), kCells - 1);
        const float        f = at - static_cast<float>(i);
        a_tip = std::min(angle * kTipShare, kTop);
        a_n = table.n[i] + (table.n[i + 1] - table.n[i]) * f;
    }

    inline bool BandAxes(const Cut& a_cut, const float a_c0[3], const float a_c1[3], const float a_c2[3], float a_lx, float a_ly, float a_out[kMaxBands][3])
    {
        const float angle = std::sqrt(a_lx * a_lx + a_ly * a_ly);
        if (angle < 1e-4f || a_cut.bands < 1) {
            return false;
        }
        float       dx = (a_lx * a_c0[0] + a_ly * a_c0[1]) / angle;
        float       dy = (a_lx * a_c1[0] + a_ly * a_c1[1]) / angle;
        const float d = std::sqrt(dx * dx + dy * dy);
        if (d < 1e-3f) {
            return false;
        }
        dx /= d;
        dy /= d;
        float tip = 0.0f, n = 2.0f;
        Curve(angle, tip, n);
        for (int k = 0; k < a_cut.bands; ++k) {
            const float s = a_cut.mid[k];
            const float phi = tip * (1.0f - std::pow(1.0f - s, n));
            const float a = std::sin(phi) * dx, b = std::sin(phi) * dy, c = std::cos(phi);
            for (int i = 0; i < 3; ++i) {
                a_out[k][i] = a * a_c0[i] + b * a_c1[i] + c * a_c2[i];
            }
        }
        return true;
    }

    inline bool BendRows(const Cut& a_cut, const float a_row[kRowWords], const float a_base[3], float a_lx, float a_ly, BandRow a_out[kMaxBands])
    {
        const float c0[3] = { a_row[4], a_row[8], a_row[12] };
        const float c1[3] = { a_row[5], a_row[9], a_row[7] };
        const float c2[3] = { a_row[6], a_row[10], a_row[11] };
        const float kz = 1.0f + a_row[13];
        float       up[kMaxBands][3];
        if (!(kz > 0.05f) || !BandAxes(a_cut, c0, c1, c2, a_lx, a_ly, up)) {
            return false;
        }
        float p[3] = { a_base[0], a_base[1], a_base[2] };
        for (int k = 0; k < a_cut.bands; ++k) {
            if (k > 0) {
                const float h = a_cut.edges[k] * kz;
                for (int i = 0; i < 3; ++i) {
                    p[i] += h * (up[k - 1][i] - up[k][i]);
                }
            }
            for (int i = 0; i < 3; ++i) {
                a_out[k].p[i] = p[i];
                a_out[k].up[i] = up[k][i];
            }
        }
        return true;
    }

    inline bool GameRowsAxes(const Cut& a_cut, const std::uint16_t a_row[kRowWords], const float a_base[3], const float a_up[kMaxBands][3],
        const float a_origin[3], std::uint16_t a_out[kMaxBands][kRowWords])
    {
        const float kz = 1.0f + FromHalf(a_row[13]);
        if (!(kz > 0.05f) || a_cut.bands < 1) {
            return false;
        }
        const auto& up = a_up;
        float       p[3], upGame[3];
        for (int k = 0; k < a_cut.bands; ++k) {
            float target[3];
            const float h = k > 0 ? a_cut.edges[k] * kz : 0.0f;
            for (int i = 0; i < 3; ++i) {
                target[i] = k == 0 ? a_base[i] : p[i] + h * (upGame[i] - up[k][i]);
            }
            std::memcpy(a_out[k], a_row, sizeof(std::uint16_t) * kRowWords);
            float axis[3] = { up[k][0], up[k][1], up[k][2] };
            for (int i = 0; i < 3; ++i) {
                a_out[k][i] = ToHalf(target[i] - a_origin[i]);
                const float placed = a_origin[i] + FromHalf(a_out[k][i]);
                if (k > 0) {
                    axis[i] -= (placed - target[i]) / h;
                }
                p[i] = placed;
            }
            const int at[3] = { 6, 10, 11 };
            for (int i = 0; i < 3; ++i) {
                a_out[k][at[i]] = ToHalf(axis[i]);
                upGame[i] = FromHalf(a_out[k][at[i]]);
            }
        }
        return true;
    }

    inline bool GameRows(const Cut& a_cut, const std::uint16_t a_row[kRowWords], const float a_base[3], float a_lx, float a_ly, const float a_origin[3],
        std::uint16_t a_out[kMaxBands][kRowWords])
    {
        float row[kRowWords];
        for (int i = 0; i < kRowWords; ++i) {
            row[i] = FromHalf(a_row[i]);
        }
        const float c0[3] = { row[4], row[8], row[12] };
        const float c1[3] = { row[5], row[9], row[7] };
        const float c2[3] = { row[6], row[10], row[11] };
        float       up[kMaxBands][3];
        if (!BandAxes(a_cut, c0, c1, c2, a_lx, a_ly, up)) {
            return false;
        }
        return GameRowsAxes(a_cut, a_row, a_base, up, a_origin, a_out);
    }

    inline constexpr float kWindPeriod = 2010.6193f;
    inline void Origin(const float a_source[3], const float a_centre[3], float a_out[3])
    {
        const float rx = a_centre[0] - a_source[0], ry = a_centre[1] - a_source[1];
        const float k = std::round((rx + ry) / kWindPeriod);
        const float r = rx + ry - k * kWindPeriod;
        a_out[0] = a_source[0] + rx - r * 0.5f;
        a_out[1] = a_source[1] + ry - r * 0.5f;
        a_out[2] = a_centre[2];
    }

    inline void Place(const float a_row[kRowWords], const float a_base[3], const float a_v[3], float a_out[3])
    {
        const float k = 1.0f + a_row[13];
        const float v[3] = { a_v[0] * k, a_v[1] * k, a_v[2] * k };
        const float r0[3] = { a_row[4], a_row[5], a_row[6] };
        const float r1[3] = { a_row[8], a_row[9], a_row[10] };
        const float r2[3] = { a_row[12], a_row[7], a_row[11] };
        a_out[0] = a_base[0] + r0[0] * v[0] + r0[1] * v[1] + r0[2] * v[2];
        a_out[1] = a_base[1] + r1[0] * v[0] + r1[1] * v[1] + r1[2] * v[2];
        a_out[2] = a_base[2] + r2[0] * v[0] + r2[1] * v[1] + r2[2] * v[2];
    }

    inline constexpr int   kChainSegments = 10;
    inline constexpr float kChainStep = 1.0f / 240.0f;
    inline constexpr float kChainWakeTime = 0.7f;
    inline constexpr float kChainSway = 0.45f;
    inline constexpr float kChainSwayRate = 4.0f;
    inline constexpr float kChainSwayLag = 0.8f;
    inline constexpr float kChainGustSpeed = 260.0f;
    inline constexpr float kChainWakeShare = 0.45f;
    inline constexpr float kChainWakeMost = 0.85f;

    inline constexpr float kChainKinkShare = 0.35f;
    inline constexpr float kChainMostSpeed = 1.5f;

    struct ChainBody
    {
        float a0[3], a1[3];
        float radius;
        float vel[3];
        float wake;
        float gust;
    };

    struct ChainTune
    {
        float up[3]{ 0.0f, 0.0f, 1.0f };
        float length{ 100.0f };
        float rise{ 120.0f };
        float drag{ 3.5f };
        float bend{ 30.0f };
        float phase{ 0.0f };
        float ftl{ 0.9f };
        float kink{ 0.785f };
        int   iterations{ 0 };
        bool  axial{ false };
    };

    struct Chain
    {
        float p[kChainSegments][3]{};
        float v[kChainSegments][3]{};
        float flow[kChainSegments][3]{};
    };

    inline ChainTune ChainTuneFor(const float a_up[3], float a_length, float a_speed, std::uint32_t a_seed)
    {
        ChainTune t;
        const float l = std::sqrt(a_up[0] * a_up[0] + a_up[1] * a_up[1] + a_up[2] * a_up[2]);
        for (int k = 0; k < 3; ++k) {
            t.up[k] = l > 1e-3f ? a_up[k] / l : (k == 2 ? 1.0f : 0.0f);
        }
        t.length = std::clamp(a_length, 8.0f, 4000.0f);
        const float back = 0.9f + 0.002f * t.length;
        t.rise = 1.4f * t.length / back * std::clamp(a_speed, 0.2f, 4.0f);
        t.drag = 3.5f;
        t.bend = 30.0f;
        t.phase = static_cast<float>(a_seed & 255u) * 0.0245437f;
        return t;
    }

    inline void ChainRest(Chain& a_c, const ChainTune& a_t)
    {
        const float seg = a_t.length / kChainSegments;
        for (int i = 0; i < kChainSegments; ++i) {
            for (int k = 0; k < 3; ++k) {
                a_c.p[i][k] = a_t.up[k] * seg * static_cast<float>(i + 1);
                a_c.v[i][k] = 0.0f;
                a_c.flow[i][k] = 0.0f;
            }
        }
    }

    namespace ChainDetail
    {
        inline float Dot(const float a[3], const float b[3]) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

        inline void Closest(const float a_a0[3], const float a_a1[3], const float a_x[3], float a_out[3])
        {
            const float d[3] = { a_a1[0] - a_a0[0], a_a1[1] - a_a0[1], a_a1[2] - a_a0[2] };
            const float r[3] = { a_x[0] - a_a0[0], a_x[1] - a_a0[1], a_x[2] - a_a0[2] };
            const float dd = Dot(d, d);
            const float t = dd > 1e-6f ? std::clamp(Dot(r, d) / dd, 0.0f, 1.0f) : 0.0f;
            for (int k = 0; k < 3; ++k) {
                a_out[k] = a_a0[k] + d[k] * t;
            }
        }

        inline void Project(float a_x[3], const float a_prev[3], float a_seg, const float a_fallback[3])
        {
            float       d[3] = { a_x[0] - a_prev[0], a_x[1] - a_prev[1], a_x[2] - a_prev[2] };
            const float l = std::sqrt(Dot(d, d));
            if (l < 1e-5f) {
                for (int k = 0; k < 3; ++k) {
                    a_x[k] = a_prev[k] + a_fallback[k] * a_seg;
                }
                return;
            }
            for (int k = 0; k < 3; ++k) {
                a_x[k] = a_prev[k] + d[k] * (a_seg / l);
            }
        }

        inline void Unkink(float a_x[][3], int a_i, float a_seg, float a_kink)
        {
            if (a_i < 1) {
                return;
            }
            const float* p0 = a_i >= 2 ? a_x[a_i - 2] : nullptr;
            const float* p1 = a_x[a_i - 1];
            float        b[3] = { p1[0] - (p0 ? p0[0] : 0.0f), p1[1] - (p0 ? p0[1] : 0.0f), p1[2] - (p0 ? p0[2] : 0.0f) };
            float        d[3] = { a_x[a_i][0] - p1[0], a_x[a_i][1] - p1[1], a_x[a_i][2] - p1[2] };
            const float  bl = std::sqrt(Dot(b, b)), dl = std::sqrt(Dot(d, d));
            if (bl < 1e-5f || dl < 1e-5f) {
                return;
            }
            for (int k = 0; k < 3; ++k) {
                b[k] /= bl;
                d[k] /= dl;
            }
            const float c = Dot(b, d);
            if (a_kink >= 3.14f) {
                return;
            }
            const float most = std::cos(a_kink);
            if (c >= most) {
                return;
            }
            float       side[3] = { d[0] - b[0] * c, d[1] - b[1] * c, d[2] - b[2] * c };
            const float sl = std::sqrt(Dot(side, side));
            if (sl < 1e-5f) {
                return;
            }
            const float sn = std::sin(a_kink);
            float to[3];
            for (int k = 0; k < 3; ++k) {
                to[k] = p1[k] + (b[k] * most + side[k] / sl * sn) * a_seg;
                to[k] = a_x[a_i][k] + (to[k] - a_x[a_i][k]) * kChainKinkShare;
            }
            Project(to, p1, a_seg, b);
            std::memcpy(a_x[a_i], to, sizeof(to));
        }
    }

    inline void ChainStep(Chain& a_c, const ChainTune& a_t, const ChainBody* a_bodies, int a_count, float a_dt, float a_clock)
    {
        using namespace ChainDetail;
        constexpr int N = kChainSegments;
        if (!(a_dt > 0.0f)) {
            return;
        }
        const float  seg = a_t.length / N;
        const float* up = a_t.up;
        const float  zero[3] = { 0.0f, 0.0f, 0.0f };

        const float decay = std::exp(-a_dt / kChainWakeTime);
        for (int i = 0; i < N; ++i) {
            float now[3] = { 0.0f, 0.0f, 0.0f };
            float best = 0.0f;
            for (int b = 0; b < a_count; ++b) {
                const auto& body = a_bodies[b];
                const float speed = std::sqrt(Dot(body.vel, body.vel));
                if (speed < 1e-3f || (body.wake <= 0.0f && body.gust <= 0.0f)) {
                    continue;
                }
                float on[3];
                Closest(body.a0, body.a1, a_c.p[i], on);
                const float d[3] = { a_c.p[i][0] - on[0], a_c.p[i][1] - on[1], a_c.p[i][2] - on[2] };
                const float dist = std::sqrt(Dot(d, d));
                float       w = 0.0f, s = 0.0f;
                if (body.gust > 0.0f) {
                    if (dist < body.radius) {
                        w = body.gust * (1.0f - dist / body.radius);
                        s = kChainGustSpeed * w;
                        w = s / speed;
                    }
                } else {
                    w = std::clamp(1.0f - std::max(dist - body.radius, 0.0f) / body.wake, 0.0f, 1.0f);
                    w *= w * kChainWakeShare;
                    s = speed * w;
                }
                if (s > best) {
                    best = s;
                    for (int k = 0; k < 3; ++k) {
                        now[k] = body.vel[k] * w;
                    }
                }
            }
            if (const float most = kChainWakeMost * a_t.rise; best > most) {
                for (int k = 0; k < 3; ++k) {
                    now[k] *= most / best;
                }
            }
            float* f = a_c.flow[i];
            if (Dot(now, now) >= Dot(f, f) * decay * decay) {
                std::memcpy(f, now, sizeof(now));
            } else if (Dot(f, f) * decay * decay < 4.0f) {
                f[0] = f[1] = f[2] = 0.0f;
            } else {
                for (int k = 0; k < 3; ++k) {
                    f[k] *= decay;
                }
            }
        }

        const int   steps = std::clamp(static_cast<int>(std::ceil(a_dt / kChainStep)), 1, 24);
        const float h = a_dt / static_cast<float>(steps);
        const float lift = a_t.rise * a_t.drag;
        const float floor = -0.08f * a_t.length;
        for (int s = 0; s < steps; ++s) {
            const float clock = a_clock + h * static_cast<float>(s);
            float       x[N][3];
            float       below[3] = { up[0], up[1], up[2] };
            for (int i = 0; i < N; ++i) {
                const float* prev = i == 0 ? zero : a_c.p[i - 1];
                if (i > 0) {
                    const float* prev2 = i == 1 ? zero : a_c.p[i - 2];
                    float        d[3] = { prev[0] - prev2[0], prev[1] - prev2[1], prev[2] - prev2[2] };
                    const float  l = std::sqrt(Dot(d, d));
                    if (l > 1e-4f) {
                        for (int k = 0; k < 3; ++k) {
                            below[k] = d[k] / l;
                        }
                    }
                }

                const float* f = a_c.flow[i];
                float        water[3] = { f[0], f[1], f[2] };
                if (const float fl = std::sqrt(Dot(f, f)); fl > 1.0f) {
                    float       side[3] = { up[1] * f[2] - up[2] * f[1], up[2] * f[0] - up[0] * f[2], up[0] * f[1] - up[1] * f[0] };
                    const float sl = std::sqrt(Dot(side, side));
                    if (sl > 1e-3f) {
                        const float sway = kChainSway * fl / sl * std::sin(kChainSwayRate * clock + a_t.phase - kChainSwayLag * static_cast<float>(i));
                        for (int k = 0; k < 3; ++k) {
                            water[k] += side[k] * sway;
                        }
                    }
                }
                for (int k = 0; k < 3; ++k) {
                    const float straight = prev[k] + below[k] * seg;
                    const float acc = up[k] * lift - a_t.drag * (a_c.v[i][k] - water[k]) + a_t.bend * (straight - a_c.p[i][k]);
                    a_c.v[i][k] += acc * h;
                    x[i][k] = a_c.p[i][k] + a_c.v[i][k] * h;
                }
            }

            for (int it = 0; it < a_t.iterations; ++it) {
                for (int i = 0; i < N; ++i) {
                    const float* prev = i == 0 ? zero : x[i - 1];
                    float        d[3] = { x[i][0] - prev[0], x[i][1] - prev[1], x[i][2] - prev[2] };
                    const float  l = std::sqrt(Dot(d, d));
                    if (l < 1e-5f) {
                        continue;
                    }
                    const float err = (l - seg) / l;
                    for (int k = 0; k < 3; ++k) {
                        if (i == 0) {
                            x[i][k] -= d[k] * err;
                        } else {
                            x[i][k] -= d[k] * err * 0.5f;
                            x[i - 1][k] += d[k] * err * 0.5f;
                        }
                    }
                }
            }

            float fix[N][3];
            for (int i = 0; i < N; ++i) {
                const float* prev = i == 0 ? zero : x[i - 1];
                const float  before[3] = { x[i][0], x[i][1], x[i][2] };
                Project(x[i], prev, seg, up);
                for (int k = 0; k < 3; ++k) {
                    fix[i][k] = x[i][k] - before[k];
                }
                Unkink(x, i, seg, a_t.kink);
                for (int pass = 0; pass < 3; ++pass) {
                    bool moved = false;
                    for (int b = 0; b < a_count; ++b) {
                        const auto& body = a_bodies[b];
                        if (body.gust > 0.0f || body.radius <= 0.0f) {
                            continue;
                        }
                        float on[3];
                        Closest(body.a0, body.a1, x[i], on);
                        float       d[3] = { x[i][0] - on[0], x[i][1] - on[1], x[i][2] - on[2] };
                        const float dist = std::sqrt(Dot(d, d));
                        if (dist >= body.radius) {
                            continue;
                        }
                        if (dist < 1e-3f) {
                            const float vl = std::sqrt(body.vel[0] * body.vel[0] + body.vel[1] * body.vel[1]);
                            d[0] = vl > 1e-3f ? body.vel[0] / vl : 1.0f;
                            d[1] = vl > 1e-3f ? body.vel[1] / vl : 0.0f;
                            d[2] = 0.0f;
                        } else {
                            for (int k = 0; k < 3; ++k) {
                                d[k] /= dist;
                            }
                        }
                        if (d[2] < -0.2f) {
                            const float vl = std::sqrt(body.vel[0] * body.vel[0] + body.vel[1] * body.vel[1]);
                            float       sx = vl > 1e-3f ? -body.vel[1] / vl : 0.0f, sy = vl > 1e-3f ? body.vel[0] / vl : 1.0f;
                            const float on2 = d[0] * sx + d[1] * sy;
                            if (on2 < 0.0f || (on2 == 0.0f && std::sin(a_t.phase * 7.0f) < 0.0f)) {
                                sx = -sx, sy = -sy;
                            }
                            const float k = -d[2];
                            d[0] += sx * k, d[1] += sy * k, d[2] *= 0.5f;
                            const float l = std::sqrt(Dot(d, d));
                            for (int j = 0; j < 3; ++j) {
                                d[j] /= l;
                            }
                        }
                        for (int k = 0; k < 3; ++k) {
                            x[i][k] = on[k] + d[k] * body.radius;
                        }
                        moved = true;
                    }
                    if (x[i][2] < floor) {
                        x[i][2] = floor;
                        moved = true;
                    }
                    if (!moved) {
                        break;
                    }
                    Project(x[i], prev, seg, up);
                }
            }
            for (int i = 0; i < N; ++i) {
                for (int k = 0; k < 3; ++k) {
                    const float pull = i + 1 < N ? fix[i + 1][k] * a_t.ftl : 0.0f;
                    float       v = (x[i][k] - a_c.p[i][k] - pull) / h;
                    if (!std::isfinite(v)) {
                        v = 0.0f;
                    }
                    a_c.v[i][k] = std::clamp(v, -3000.0f, 3000.0f);
                    a_c.p[i][k] = x[i][k];
                }

                float       rel[3] = { a_c.v[i][0] - a_c.flow[i][0], a_c.v[i][1] - a_c.flow[i][1], a_c.v[i][2] - a_c.flow[i][2] };
                const float rl = std::sqrt(Dot(rel, rel));
                if (const float most = kChainMostSpeed * a_t.rise; rl > most) {
                    for (int k = 0; k < 3; ++k) {
                        a_c.v[i][k] = a_c.flow[i][k] + rel[k] * (most / rl);
                    }
                }
            }
            if (a_t.axial) {
                for (int i = 0; i < N; ++i) {
                    const float* prev = i == 0 ? zero : a_c.p[i - 1];
                    const float  pv[3] = { i == 0 ? 0.0f : a_c.v[i - 1][0], i == 0 ? 0.0f : a_c.v[i - 1][1], i == 0 ? 0.0f : a_c.v[i - 1][2] };
                    float        d[3] = { a_c.p[i][0] - prev[0], a_c.p[i][1] - prev[1], a_c.p[i][2] - prev[2] };
                    const float  l = std::sqrt(Dot(d, d));
                    if (l < 1e-5f) {
                        continue;
                    }
                    const float rel[3] = { a_c.v[i][0] - pv[0], a_c.v[i][1] - pv[1], a_c.v[i][2] - pv[2] };
                    const float along = Dot(rel, d) / l;
                    for (int k = 0; k < 3; ++k) {
                        a_c.v[i][k] -= d[k] / l * along;
                    }
                }
            }
        }
        for (int i = 0; i < N; ++i) {
            if (!std::isfinite(a_c.p[i][0]) || !std::isfinite(a_c.p[i][1]) || !std::isfinite(a_c.p[i][2])) {
                ChainRest(a_c, a_t);
                return;
            }
        }
    }

    inline bool ChainResting(const Chain& a_c, const ChainTune& a_t)
    {
        const float seg = a_t.length / kChainSegments;
        const float near_ = 0.2f + 0.002f * a_t.length;
        for (int i = 0; i < kChainSegments; ++i) {
            float       off = 0.0f, v = 0.0f, f = 0.0f;
            const float along = a_c.v[i][0] * a_t.up[0] + a_c.v[i][1] * a_t.up[1] + a_c.v[i][2] * a_t.up[2];
            for (int k = 0; k < 3; ++k) {
                const float d = a_c.p[i][k] - a_t.up[k] * seg * static_cast<float>(i + 1);
                off += d * d;
                const float across = a_c.v[i][k] - a_t.up[k] * along;
                v += across * across;
                f += a_c.flow[i][k] * a_c.flow[i][k];
            }
            if (off > near_ * near_ || v > 1.5f * 1.5f || f > 2.0f * 2.0f) {
                return false;
            }
        }
        return true;
    }

    inline void ChainLean(const Chain& a_c, const ChainTune& a_t, float& a_lx, float& a_ly)
    {
        using namespace ChainDetail;
        const float* tip = a_c.p[kChainSegments - 1];
        const float  tl = std::sqrt(Dot(tip, tip));
        a_lx = a_ly = 0.0f;
        if (tl < 1e-3f) {
            return;
        }
        const float along = Dot(tip, a_t.up);
        const float angle = std::acos(std::clamp(along / tl, -1.0f, 1.0f));
        const float hx = tip[0] - a_t.up[0] * along, hy = tip[1] - a_t.up[1] * along;
        const float hl = std::sqrt(hx * hx + hy * hy);
        if (hl > 1e-4f) {
            a_lx = hx / hl * angle;
            a_ly = hy / hl * angle;
        }
    }

    inline bool ChainAxes(const Cut& a_cut, const Chain& a_c, const float a_c2[3], float a_out[kMaxBands][3])
    {
        using namespace ChainDetail;
        constexpr int N = kChainSegments;
        const float   scale = std::sqrt(Dot(a_c2, a_c2));
        if (a_cut.bands < 1 || !(a_cut.top > 0.0f) || !(scale > 0.05f)) {
            return false;
        }
        auto at = [&](float a_s, float a_out3[3]) {
            const float f = std::clamp(a_s, 0.0f, 1.0f) * N;
            const int   i = std::min(static_cast<int>(f), N - 1);
            const float t = f - static_cast<float>(i);
            for (int k = 0; k < 3; ++k) {
                const float lo = i == 0 ? 0.0f : a_c.p[i - 1][k];
                a_out3[k] = lo + (a_c.p[i][k] - lo) * t;
            }
        };
        for (int k = 0; k < a_cut.bands; ++k) {
            const float lo = k == 0 ? 0.0f : a_cut.edges[k] / a_cut.top;
            const float hi = k == a_cut.bands - 1 ? 1.0f : a_cut.edges[k + 1] / a_cut.top;
            float       p0[3], p1[3];
            at(lo, p0);
            at(hi, p1);
            float       d[3] = { p1[0] - p0[0], p1[1] - p0[1], p1[2] - p0[2] };
            const float l = std::sqrt(Dot(d, d));
            if (!(l > 1e-4f) || !std::isfinite(l)) {
                return false;
            }
            for (int i = 0; i < 3; ++i) {
                a_out[k][i] = d[i] / l * scale;
            }
        }
        return true;
    }
}

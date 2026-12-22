// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string_view>
#include <vector>

namespace IFol::Rules
{
    inline constexpr bool IsNirnroot(std::uint32_t base)
    {
        return base == 0x000E1FB2u || base == 0x000B6FB9u;
    }

    inline float IvyReach(bool ivy, bool kick, float scale)
    {
        return ivy && !kick ? 16.0f / scale : 0.0f;
    }

    template <class V>
    V BrushIvy(const V& normal, const V& across, float offset, float depth)
    {
        const float side = offset / std::sqrt(offset * offset + 144.0f);
        return (normal * 0.35f + across * side) * depth;
    }

    inline bool FixedScenery(std::string_view path, float upZ, bool placedAsStatic)
    {
        const auto name = path.substr(path.find_last_of("\\/") + 1);
        if (name.starts_with("dirtcliff") && name.find("grass") != name.npos && !placedAsStatic) {
            return true;
        }
        return (name.starts_with("norvinewall") && std::abs(upZ) <= 0.35f) ||
               (name.starts_with("norvinefloor") && std::abs(upZ) >= 0.94f);
    }

    template <class Node, class Visit>
    void VisitGrass(Node* root, Visit visit)
    {
        for (auto& child : root->GetChildren()) {
            if (!child) {
                continue;
            }
            if (auto* shard = child->AsNode()) {
                if (shard != root) {
                    for (auto& member : shard->GetChildren()) {
                        if (member) {
                            visit(member.get());
                        }
                    }
                }
            } else {
                visit(child.get());
            }
        }
    }

    inline constexpr std::uint32_t kRowWords = 16;
    inline constexpr std::uint32_t kRowBytes = kRowWords * sizeof(std::uint16_t);
    inline constexpr std::uint32_t kMaxGroupRows = 20000;

    inline bool GrassLayout(std::uint32_t words, std::uint32_t count, std::uint32_t bytes)
    {
        return (words == 0 || words == kRowWords) && count > 0 && count <= kMaxGroupRows && bytes == count * kRowBytes;
    }

    inline bool Rotation(const std::uint16_t* row, const float* half)
    {
        const float m[3][3] = {
            { half[row[4]], half[row[5]], half[row[6]] },
            { half[row[8]], half[row[9]], half[row[10]] },
            { half[row[12]], half[row[7]], half[row[11]] },
        };
        for (int i = 0; i < 3; ++i) {
            for (int j = i; j < 3; ++j) {
                const float d = m[i][0] * m[j][0] + m[i][1] * m[j][1] + m[i][2] * m[j][2];
                if (!(std::abs(d - (i == j ? 1.0f : 0.0f)) <= 0.1f)) {
                    return false;
                }
            }
        }
        return true;
    }

    inline bool ReserveFamily(std::uint32_t size, std::uint32_t& remaining)
    {
        if (size == 0 || size > remaining) {
            return false;
        }
        remaining -= size;
        return true;
    }

    inline bool ReserveFamilyFor(bool bodyOnly, std::uint32_t size, std::uint32_t& remaining, std::uint32_t& bodyRemaining)
    {
        if (!ReserveFamily(size, bodyOnly ? bodyRemaining : remaining)) {
            return false;
        }
        if (bodyOnly) {
            remaining -= std::min(remaining, size);
        } else {
            bodyRemaining -= std::min(bodyRemaining, size);
        }
        return true;
    }

    template <class V>
    struct Joint
    {
        V            pos;
        std::int32_t parent{ -1 };
        float        radius{ 0.0f };
        float        length{ 0.0f };
        V            end0{}, end1{};
        bool         shaped{ false };
    };

    template <class V>
    struct BodyCapsule
    {
        V            a0, a1;
        float        radius{ 0.0f };
        std::int32_t j0{ -1 }, j1{ -1 };
    };

    template <class V>
    float Length3(const V& v)
    {
        return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    }

    template <class V>
    void BodyCapsules(const std::vector<Joint<V>>& joints, float fallback, float minRadius, float maxRadius, std::vector<BodyCapsule<V>>& out)
    {
        out.clear();
        auto radiusOf = [&](const Joint<V>& j) { return std::clamp(j.radius > 0.0f ? j.radius : fallback, minRadius, maxRadius); };
        std::vector<std::uint8_t> above(joints.size(), 0);
        for (const auto& j : joints) {
            if (j.parent >= 0 && static_cast<std::size_t>(j.parent) < joints.size()) {
                above[static_cast<std::size_t>(j.parent)] = 1;
            }
        }
        for (std::size_t i = 0; i < joints.size(); ++i) {
            const auto& j = joints[i];
            const auto  self = static_cast<std::int32_t>(i);
            const bool  hasParent = j.parent >= 0 && j.parent < self;
            V           dir{};
            if (hasParent) {
                const auto& p = joints[static_cast<std::size_t>(j.parent)];
                out.push_back({ p.pos, j.pos, radiusOf(p), j.parent, self });
                const V     d = j.pos - p.pos;
                const float l = Length3(d);
                if (l > 1e-3f) {
                    dir = d * (1.0f / l);
                }
            }
            if (!above[i]) {
                const float r = radiusOf(j);

                if (j.shaped && Length3((j.end0 + j.end1) * 0.5f - j.pos) < 0.5f * j.length + r + 10.0f) {
                    out.push_back({ j.end0, j.end1, r, self, self });
                } else {
                    out.push_back({ j.pos, j.pos + dir * (j.length + r), r, self, self });
                }
            }
        }
    }

    template <class V>
    bool JointSpeeds(const std::vector<V>& before, const std::vector<V>& now, float dt, float maxJump, std::vector<V>& out)
    {
        out.assign(now.size(), V{});
        if (before.size() != now.size() || !(dt > 0.0f)) {
            return false;
        }
        for (std::size_t i = 0; i < now.size(); ++i) {
            const V d = now[i] - before[i];
            if (Length3(d) > maxJump) {
                out.assign(now.size(), V{});
                return false;
            }
            out[i] = d * (1.0f / dt);
        }
        return true;
    }

    template <class V>
    bool BodyKick(const V& vel, float minSpeed, float maxSpeed, V& outVel, float& outLimit)
    {
        const float speed = Length3(vel);
        if (!(speed > minSpeed)) {
            return false;
        }
        outVel = vel * std::min(1.0f, maxSpeed / speed);
        outLimit = std::clamp(speed / 500.0f, 0.25f, 1.0f);
        return true;
    }

    struct GrassBodyHit
    {
        float press{ 0.0f }, px{ 0.0f }, py{ 0.0f }, ax{ 0.0f }, ay{ 0.0f };
        float knock{ 0.0f }, kx{ 0.0f }, ky{ 0.0f };
    };

    inline float Smooth01(float t)
    {
        t = std::clamp(t, 0.0f, 1.0f);
        return t * t * (3.0f - 2.0f * t);
    }

    template <class V, class Part>
    void GrassBodyClump(const Part* parts, std::size_t count, const V& p, float reach, float knockReach, float maxLean, float bodyLean, GrassBodyHit& hit)
    {
        for (std::size_t k = 0; k < count; ++k) {
            const auto& c = parts[k];
            const float ex = c.a1.x - c.a0.x, ey = c.a1.y - c.a0.y, ez = c.a1.z - c.a0.z;
            const float len2 = ex * ex + ey * ey + ez * ez;
            float       t = len2 > 1e-6f ? ((p.x - c.a0.x) * ex + (p.y - c.a0.y) * ey + (p.z - c.a0.z) * ez) / len2 : 0.0f;
            t = std::clamp(t, 0.0f, 1.0f);
            const float dx = p.x - (c.a0.x + ex * t), dy = p.y - (c.a0.y + ey * t), dz = p.z - (c.a0.z + ez * t);
            const float d2 = dx * dx + dy * dy + dz * dz;
            const float speed2 = c.vel.x * c.vel.x + c.vel.y * c.vel.y + c.vel.z * c.vel.z;
            const bool  falls = speed2 > 0.0f && knockReach > 0.0f;
            const float outer = c.radius + (falls ? std::max(reach, knockReach) : reach);
            if (!(d2 < outer * outer)) {
                continue;
            }
            const float dist = std::sqrt(d2);
            if (dist < c.radius + reach) {
                const float press = dist >= c.radius ? maxLean * Smooth01((c.radius + reach - dist) / reach)
                                                     : maxLean + (bodyLean - maxLean) * Smooth01(1.0f - dist / c.radius);
                if (press > hit.press) {
                    hit.press = press;
                    hit.px = dx;
                    hit.py = dy;
                    hit.ax = ex;
                    hit.ay = ey;
                }
            }
            if (falls) {
                const float knock = std::clamp(std::sqrt(speed2) / 500.0f, 0.25f, 1.0f) * (1.0f - std::max(dist - c.radius, 0.0f) / knockReach);
                if (knock > hit.knock) {
                    const bool out = dx * dx + dy * dy > 0.25f;
                    hit.knock = knock;
                    hit.kx = out ? dx : c.vel.x;
                    hit.ky = out ? dy : c.vel.y;
                }
            }
        }
    }

    inline void GrassBodyWay(float x, float y, float ax, float ay, float lx, float ly, std::uint32_t index, float& outX, float& outY)
    {
        if (!(x * x + y * y > 0.25f)) {
            if (lx * lx + ly * ly > 1e-6f) {
                x = lx;
                y = ly;
            } else if (ax * ax + ay * ay > 1e-6f) {
                const float side = (index & 1u) ? 1.0f : -1.0f;
                x = -ay * side;
                y = ax * side;
            } else {
                const float a = static_cast<float>(index % 4096u) * 2.3999632f;
                x = std::cos(a);
                y = std::sin(a);
            }
        }
        const float inv = 1.0f / std::sqrt(x * x + y * y);
        outX = x * inv;
        outY = y * inv;
    }
}

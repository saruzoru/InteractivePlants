// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include <cmath>
#include <cstdint>
#include <string_view>

namespace IFol::Rules
{
    // Skyrim.esm uses scripted activators for the two living plants. The glow,
    // the harvested stubs and the loose ingredients are separate base forms.
    inline constexpr bool IsNirnroot(std::uint32_t base)
    {
        return base == 0x000E1FB2u || base == 0x000B6FB9u;
    }

    // Cliff collision can stop the actor short of the leaves. Use the same
    // allowance for waking and pushing, in model units. Keep projectile reach.
    inline float IvyReach(bool ivy, bool kick, float scale)
    {
        return ivy && !kick ? 16.0f / scale : 0.0f;
    }

    // A straight push hides the ivy inside the rock. Sweep it sideways as the
    // actor passes, easing through zero when the actor crosses the centre.
    template <class V>
    V BrushIvy(const V& normal, const V& across, float offset, float depth)
    {
        const float side = offset / std::sqrt(offset * offset + 144.0f);
        return (normal * 0.35f + across * side) * depth;
    }

    // Test the placement before looking in the shared model cache. The long axis
    // of NorVineWall is local Z. Floor pieces lie in the local XY plane.
    inline bool FixedScenery(std::string_view path, float upZ)
    {
        const auto name = path.substr(path.find_last_of("\\/") + 1);
        if (name.starts_with("dirtcliff") && name.find("grass") != name.npos) {
            return true;  // composite terrain, even when its root is a leaf node
        }
        return (name.starts_with("norvinewall") && std::abs(upZ) <= 0.35f) ||
               (name.starts_with("norvinefloor") && std::abs(upZ) >= 0.94f);
    }

    // NGIO may put a layer of shard nodes between the grass root and the shapes.
    // Walk just those two levels. The shape already carries the world transform.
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

    // Cached groups can leave the shape's instanceSize unset. Require an exact
    // buffer length and validate the matrix before trusting that layout.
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
}

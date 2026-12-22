// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#pragma once

#include "Alpha.h"

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace IFol::Analysis
{
    enum class CliffIvy : std::uint8_t { kNone, kLeaves, kVines };

    inline bool HighQualityIvyShape(std::string_view name)
    {
        if (name.size() < 4 || (name[0] != 'i' && name[0] != 'I') || (name[1] != 'v' && name[1] != 'V') ||
            (name[2] != 'y' && name[2] != 'Y')) {
            return false;
        }
        std::size_t i = 3;
        while (i < name.size() && name[i] >= '0' && name[i] <= '9') {
            ++i;
        }
        if (i == 3 || i > 6) {
            return false;
        }
        if (i == name.size()) {
            return true;
        }
        if (name[i] != '.' || name.size() - i < 2 || name.size() - i > 4) {
            return false;
        }
        for (++i; i < name.size(); ++i) {
            if (name[i] < '0' || name[i] > '9') {
                return false;
            }
        }
        return true;
    }

    inline bool IsDirtCliff(std::string_view model)
    {
        const auto name = model.substr(model.find_last_of("\\/") + 1);
        return name.starts_with("dirtcliffs");
    }

    inline std::string_view CliffBase(std::string_view model)
    {
        const auto slash = model.find_last_of("\\/");
        const auto start = slash == std::string_view::npos ? 0 : slash + 1;
        const auto cut = model.find_first_of("_.", start);
        return model.substr(0, cut == std::string_view::npos ? model.size() : cut);
    }

    inline bool GroundCover(std::string_view diffuse)
    {
        return diffuse.find("\\grass\\") != std::string_view::npos;
    }

    inline CliffIvy IvyMaterial(std::string_view diffuse)
    {
        const auto name = diffuse.substr(diffuse.find_last_of("\\/") + 1);
        if (!name.starts_with("ivy")) {
            return CliffIvy::kNone;
        }
        return name.find("vine") != std::string_view::npos ? CliffIvy::kVines : CliffIvy::kLeaves;
    }

    struct V3
    {
        float x{ 0.0f }, y{ 0.0f }, z{ 0.0f };
    };

    struct Source
    {
        std::vector<V3>            pos;
        std::vector<float>         wind;
        std::vector<std::uint16_t> idx;
        bool                       card{ false };
        CliffIvy                   ivy{ CliffIvy::kNone };
        bool                       canSplit{ false };
        std::vector<float>         uv;

        std::function<std::shared_ptr<const AlphaMap>()> alpha;
    };

    struct SplitVertex
    {
        std::uint16_t a{ 0 }, b{ 0 };
        float         t{ 0.0f };
    };

    struct Params
    {
        float weld{ 0.35f };
        float fixedAlpha{ 0.02f };
        float rigidRadius{ 9.0f };
        float rigidShare{ 0.45f };
        float slender{ 14.0f };
        float touch{ 8.0f };
        float minFree{ 14.0f };

        float reach{ 1.0e9f };
        float minChild{ 22.0f };
        float limbRadius{ 5.5f };
        float limbLength{ 420.0f };
        bool  findLimbs{ true };
        bool  solidTubes{ true };
        bool  hinge{ true };
        bool  groundCover{ true };
        bool  nirnroot{ false };
        bool  grown{ true };

        int   subdivide{ 1 };
        std::uint32_t segments{ 3 };

        float boughSegment{ 100.0f };
        float segmentMin{ 26.0f };

        int   strands{ 4 };
        float strandWidth{ 34.0f };
        float strandTear{ 1.5f };

        bool          aquatic{ false };
        float         aquaticSegment{ 24.0f };
        std::uint32_t aquaticFamily{ 48 };
        std::uint32_t maxPieces{ 96 };
        std::uint32_t maxChildren{ 10 };
        std::uint32_t maxSamples{ 20 };
    };

    enum class Kind : std::uint8_t
    {
        kCard = 0,
        kStiff = 1,
        kWood = 2
    };

    struct TurnLimit { V3 outward; float room; };
    struct RockContact { V3 point, normal; float gap; };

    struct Piece
    {
        std::int32_t    parent{ -1 };
        Kind            kind{ Kind::kCard };
        bool            shear{ false };
        bool            chain{ false };
        bool            hinged{ false };
        bool            cliffIvy{ false };
        std::vector<TurnLimit>   limits;
        std::vector<RockContact> rock;
        V3              pivot;
        V3              axis;
        float           length{ 0.0f };
        float           reach{ 0.0f };
        float           anchorRadius{ 0.0f };
        float           thickness{ 0.0f };
        bool            loose{ false };
        V3              boundCenter;
        float           boundRadius{ 0.0f };
        V3              treeBoundCenter;
        float           treeBoundRadius{ 0.0f };
        float           zmin{ 0.0f };
        float           sampleRadius{ 8.0f };
        std::vector<V3> samples;
        std::uint32_t   triCount{ 0 };
        std::int32_t    card{ -1 };
    };

    float IvyTravel(const Piece& piece);
    void LimitIvy(const Piece& piece, V3& turn, V3& velocity);

    struct Result
    {
        std::vector<Piece>                     pieces;
        std::vector<std::vector<std::int16_t>> pieceOfTri;

        std::vector<std::vector<std::uint8_t>> sharedOfTri;

        std::vector<std::vector<SplitVertex>>   addedVerts;
        std::vector<std::vector<std::uint16_t>> newIdx;
        float                                  zmin{ 0.0f }, zmax{ 0.0f };
        bool                                   hanging{ false };

        std::uint32_t triangles{ 0 }, islands{ 0 }, rigidIslands{ 0 }, rigidTris{ 0 }, fixedTris{ 0 }, flatDropped{ 0 },
            highDropped{ 0 }, pieceTris{ 0 }, solidCards{ 0 }, looseLimbs{ 0 }, limbs{ 0 }, segments{ 0 }, hinged{ 0 }, split{ 0 }, groundFlat{ 0 },
            partedCards{ 0 }, partings{ 0 }, unfolded{ 0 }, rehung{ 0 };
        float mergeDist{ 0.0f };
        float millis{ 0.0f };

        float coreRadius{ 0.0f };
    };

    Result Analyse(const std::vector<Source>& a_sources, const Params& a_params);

    inline float SegmentMinFor(std::uint32_t a_segments)
    {
        const float len = 78.0f / static_cast<float>(a_segments > 0 ? a_segments : 1);
        return len < 10.0f ? 10.0f : len > 26.0f ? 26.0f : len;
    }
}

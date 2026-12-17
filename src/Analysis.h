// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
//
// Splits a plant model into movable pieces. Works on plain vertex and index data, so it has no game
// dependencies and also builds into the offline test tool (tools\analysis_test.cpp).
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
    // Lower-case model and diffuse paths. Only the ivy material on a dirt cliff qualifies.
    enum class CliffIvy : std::uint8_t { kNone, kLeaves, kVines };
    // The main High Quality Ivy meshes use these two shape names. Material
    // swaps may replace the diffuse path. Only use this on a static dirt cliff.
    inline bool HighQualityIvyShape(std::string_view name)
    {
        return name.size() == 5 && (name[0] == 'i' || name[0] == 'I') &&
               (name[1] == 'v' || name[1] == 'V') && (name[2] == 'y' || name[2] == 'Y') &&
               name[3] == '0' && (name[4] == '1' || name[4] == '6');
    }

    inline bool IsDirtCliff(std::string_view model)
    {
        const auto name = model.substr(model.find_last_of("\\/") + 1);
        return name.starts_with("dirtcliffs") && name.find("grass") == name.npos;
    }

    inline CliffIvy IvyMaterial(std::string_view diffuse)
    {
        if (diffuse == "textures\\ivy\\ivy.dds" || diffuse == "textures\\ababmer\\ivy_leafset_living_diffuse.dds" ||
            diffuse == "textures\\ababmer\\ivy_leafset_dead_diffuse.dds") {
            return CliffIvy::kLeaves;
        }
        return diffuse == "textures\\ababmer\\ivy_vineset_diffuse.dds" ? CliffIvy::kVines : CliffIvy::kNone;
    }

    struct V3
    {
        float x{ 0.0f }, y{ 0.0f }, z{ 0.0f };
    };

    // One draw unit of the model: a static shape, or one partition of a skinned shape.
    struct Source
    {
        std::vector<V3>            pos;   // one per vertex of that draw unit's vertex buffer, model space, rest pose
        std::vector<float>         wind;  // vertex colour alpha (the game's wind weight); empty when the shape has none
        std::vector<std::uint16_t> idx;   // triangle list
        bool                       card{ false };  // alpha tested geometry: leaf and needle cards, moss, ivy
        CliffIvy                   ivy{ CliffIvy::kNone };
        bool                       canSplit{ false };  // vertices can be added to this unit (see Result::addedVerts)
        std::vector<float>         uv;    // texture coordinates, u v per vertex; empty when not known
        // how opaque its texture is, loaded when the analysis first needs it (may return nothing); empty: not known
        std::function<std::shared_ptr<const AlphaMap>()> alpha;
    };

    // A vertex added on an edge of a big triangle: a + (b - a) * t, every attribute alike. a and b are vertices of the
    // same source that come before it (its own, or ones added earlier).
    struct SplitVertex
    {
        std::uint16_t a{ 0 }, b{ 0 };
        float         t{ 0.0f };
    };

    struct Params
    {
        float weld{ 0.35f };          // vertices closer than this are one vertex
        float fixedAlpha{ 0.02f };    // wind weight at or below this: a vertex the artist fixed
        float rigidRadius{ 9.0f };    // wood thicker than this never moves
        float rigidShare{ 0.45f };    // ... nor wood spanning this share of the model
        float slender{ 14.0f };       // ... nor wood shorter than this many radii
        float touch{ 8.0f };          // an island this close to the rigid core is joined to it
        float minFree{ 14.0f };       // a piece must stick out at least this far from its support
        // Pieces that start higher than this above the model's lowest point are left alone. No limit: a fallen tree
        // and a tree that grows off a rock face have their crown at walking height, far above that point.
        float reach{ 1.0e9f };
        float minChild{ 22.0f };      // a part shorter than this moves with its parent
        float limbRadius{ 5.5f };     // a limb of a welded trunk thicker than this where it starts stays put
        float limbLength{ 420.0f };   // a limb of a welded trunk longer than this is split further or stays put
        bool  findLimbs{ true };      // cut thin limbs off wood that is one mesh with its branches
        bool  solidTubes{ true };     // alpha tested geometry that encloses a volume is wood, not a leaf card
        bool  hinge{ true };          // a piece that comes out of the model's own rock or soil hinges on that surface
        bool  groundCover{ true };    // a card lying flat on the ground shears about the ground instead of swinging
        bool  nirnroot{ false };      // living regular or crimson Nirnroot
        bool  grown{ true };          // a tree or a plant: its boughs enter a trunk and keep turning about a point.
                                      // false for a plain static (cliff, wall, rock with roots or vines on it)
        // 0: off. 1: a flat card that hangs or hinges, too coarse to make segments of, is cut across at the segment
        // borders (hinged pieces, plain statics, models that hang). 2: drooping cards of trees and plants too.
        int   subdivide{ 1 };
        std::uint32_t segments{ 3 };  // a strand that hangs is cut into up to this many segments (1: one piece)
        // A bough of a tree twice this long or longer bends along its length, in up to four segments about this long
        // (0: every bough is one piece). Its cards go whole with the segment their middle is in.
        float boughSegment{ 100.0f };
        float segmentMin{ 26.0f };    // ... none shorter than this
        // A flat card with several roots or vines on it (step 8c) is parted lengthwise into up to this many strands,
        // along the gaps its texture shows between them (1: never). Needs Source::uv and Source::alpha.
        int   strands{ 4 };
        float strandWidth{ 34.0f };   // ... each about this wide or wider
        float strandTear{ 1.5f };     // ... and a parting may run through this much opaque texture (model units)
        std::uint32_t maxPieces{ 96 };    // first-level pieces per model
        std::uint32_t maxChildren{ 10 };  // second-level pieces per first-level piece
        std::uint32_t maxSamples{ 20 };   // contact points per piece
    };

    enum class Kind : std::uint8_t
    {
        kCard = 0,   // free leaf / needle / moss geometry
        kStiff = 1,  // cards the artist fixed against wind (twigs, stems)
        kWood = 2    // slender opaque geometry
    };

    // Ivy shears horizontally. Each nearby rock face bounds one component
    // of the turn. Jointed roots instead need a test on the composed motion.
    struct TurnLimit { V3 outward; float room; };
    struct RockContact { V3 point, normal; float gap; };

    struct Piece
    {
        std::int32_t    parent{ -1 };  // index of the piece this one sits on, -1: on the rigid core or the ground
        Kind            kind{ Kind::kCard };
        bool            shear{ false };  // wide anchor (curtain, bush base): shears instead of rotating
        bool            chain{ false };  // a further segment of the strand its parent is part of
        bool            hinged{ false }; // comes out of the model's own rock or soil and hinges on that surface (its segments too)
        bool            cliffIvy{ false };
        std::vector<TurnLimit>   limits;
        std::vector<RockContact> rock;
        V3              pivot;           // where it joins its support
        V3              axis;            // unit vector from the pivot towards the free end
        float           length{ 0.0f };  // pivot to the farthest own vertex
        float           reach{ 0.0f };   // along the axis, with the segments that follow it
        float           anchorRadius{ 0.0f };
        float           thickness{ 0.0f };  // wood: radius of the limb where it starts (0 = not known)
        bool            loose{ false };     // wood: thickness measured on a limb that is an island of its own
        V3              boundCenter;     // own geometry
        float           boundRadius{ 0.0f };
        V3              treeBoundCenter;  // own geometry and every piece below it
        float           treeBoundRadius{ 0.0f };
        float           zmin{ 0.0f };
        float           sampleRadius{ 8.0f };
        std::vector<V3> samples;  // contact points on own geometry
        std::uint32_t   triCount{ 0 };
        std::int32_t    card{ -1 };  // parted lengthwise (step 8c): a number its card's pieces share, else -1
    };

    float IvyTravel(const Piece& piece);
    void LimitIvy(const Piece& piece, V3& turn, V3& velocity);

    struct Result
    {
        std::vector<Piece>                     pieces;      // parents come before their children
        std::vector<std::vector<std::int16_t>> pieceOfTri;  // per source, per triangle: piece index or -1 (stays put)
        // per source, per triangle: 1 = where a limb joins its trunk, or where a strand is cut into segments. Drawn
        // with the piece and, still, with what it sits on, so no gap opens at the joint. Empty for a source without.
        std::vector<std::vector<std::uint8_t>> sharedOfTri;
        // Per source, where big cards were cut: the vertices added (numbered after the source's own, in this order) and
        // the source's new triangle list, which pieceOfTri and sharedOfTri then refer to. Both empty: nothing changed.
        std::vector<std::vector<SplitVertex>>   addedVerts;
        std::vector<std::vector<std::uint16_t>> newIdx;
        float                                  zmin{ 0.0f }, zmax{ 0.0f };
        bool                                   hanging{ false };
        // statistics for the log
        std::uint32_t triangles{ 0 }, islands{ 0 }, rigidIslands{ 0 }, rigidTris{ 0 }, fixedTris{ 0 }, flatDropped{ 0 },
            highDropped{ 0 }, pieceTris{ 0 }, solidCards{ 0 }, looseLimbs{ 0 }, limbs{ 0 }, segments{ 0 }, hinged{ 0 }, split{ 0 }, groundFlat{ 0 },
            partedCards{ 0 }, partings{ 0 }, unfolded{ 0 }, rehung{ 0 };
        float mergeDist{ 0.0f };
        float millis{ 0.0f };
        // How thick the wood is that stays put (the radius of its thickest island, 0: there is none). A thin trunk
        // shakes as a whole when something pushes through its branches.
        float coreRadius{ 0.0f };
    };

    Result Analyse(const std::vector<Source>& a_sources, const Params& a_params);

    // The shortest segment for a segment count: 26 units up to three segments, shorter for more (a root is 100 to 200
    // units long, so twelve segments of 26 would never fit), never under 10.
    inline float SegmentMinFor(std::uint32_t a_segments)
    {
        const float len = 78.0f / static_cast<float>(a_segments > 0 ? a_segments : 1);
        return len < 10.0f ? 10.0f : len > 26.0f ? 26.0f : len;
    }
}

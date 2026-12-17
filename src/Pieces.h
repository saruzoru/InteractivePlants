// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
//
// Engine side of the piece system. A plant model is read once from its loaded vertex data and split into pieces
// (Analysis). A piece that is being pushed is drawn by a clone of its shape that uses the same vertex buffer and an
// index buffer holding only that piece's triangles; the plant's own shape draws the rest (a limb's joint triangles are
// drawn by both, so no gap opens). No vertex data is rewritten, so motion vectors stay correct.
#pragma once

#include "Analysis.h"

namespace IFol::Pieces
{
    // NiSwitchNode::index. In a build that also covers VR, CommonLibSSE-NG declares NiNode without its child array, so
    // the members NiSwitchNode adds sit at the wrong offsets and `sw->index` reads the child array instead (1.2.0
    // tracked no tree with a LOD switch for that reason). Offsets: SE/AE NiNode ends at 0x128, VR at 0x150; index
    // is 4 past that in both, as in the single-runtime headers.
    inline std::int32_t SwitchIndex(RE::NiSwitchNode* a_switch)
    {
        return REL::RelocateMember<std::int32_t>(a_switch, 0x12C, 0x154);
    }

    using Vec = RE::NiPoint3;

    struct Affine  // x' = a x + b
    {
        RE::NiMatrix3 a;
        Vec           b;
    };

    inline Affine Compose(const Affine& a_outer, const Affine& a_inner)
    {
        return { a_outer.a * a_inner.a, a_outer.a * a_inner.b + a_outer.b };
    }

    // a model-space motion expressed in world space, for a plant whose root has this world transform
    inline Affine ToWorld(const Affine& a_model, const RE::NiTransform& a_root)
    {
        Affine out;
        out.a = a_root.rotate * a_model.a * a_root.rotate.Transpose();
        out.b = a_root.translate + (a_root.rotate * a_model.b) * a_root.scale - out.a * a_root.translate;
        return out;
    }

    inline RE::NiTransform Apply(const Affine& a_motion, const RE::NiTransform& a_world)
    {
        RE::NiTransform out;
        out.rotate = a_motion.a * a_world.rotate;
        out.translate = a_motion.a * a_world.translate + a_motion.b;
        out.scale = a_world.scale;
        return out;
    }

    inline RE::NiTransform Inverse(const RE::NiTransform& a_xf)
    {
        RE::NiTransform out;
        out.rotate = a_xf.rotate.Transpose();
        out.scale = a_xf.scale != 0.0f ? 1.0f / a_xf.scale : 1.0f;
        out.translate = (out.rotate * a_xf.translate) * -out.scale;
        return out;
    }

    struct Unit  // one draw unit of the model: a static shape, or one partition of a skinned shape
    {
        std::uint32_t              shape{ 0 };
        std::uint32_t              partition{ 0 };
        std::uint32_t              vertexCount{ 0 };
        std::vector<std::uint16_t> indices;           // every triangle of the unit
        RE::BSGraphics::TriShape*  data{ nullptr };   // the model's own buffers (pinned for the session)
        // Where the analysis cut big cards: the vertices it added after the unit's own, the unit's vertex data with
        // those appended (built on the worker thread) and the buffer of that (made on first use, main thread).
        // A unit with added vertices draws from this buffer, never from the model's own.
        std::vector<Analysis::SplitVertex> added;
        std::vector<std::uint8_t>          vertices;
        REX::W32::ID3D11Buffer*            vb{ nullptr };
        bool                               vbFailed{ false };
    };

    struct ShapeInfo
    {
        bool          skinned{ false };
        std::uint32_t firstUnit{ 0 };
        std::uint32_t unitCount{ 0 };       // 0: the shape is left alone
        const void*   identity{ nullptr };  // its vertex data: tells two models apart
    };

    struct Buffer  // an index buffer and the record the engine draws from
    {
        std::vector<std::uint16_t> idx;
        REX::W32::ID3D11Buffer*    ib{ nullptr };
        REX::W32::ID3D11Buffer*    vb{ nullptr };  // a reference on the unit's own vertex buffer, when it draws from one
        RE::BSGraphics::TriShape   ts{};

        Buffer() = default;
        Buffer(const Buffer&) = delete;
        Buffer& operator=(const Buffer&) = delete;
        ~Buffer();
        bool Make(Unit& a_unit);
    };

    struct FakePartition  // a NiSkinPartition of our own that lists a subset of the triangles
    {
        alignas(16) std::byte                       header[sizeof(RE::NiSkinPartition)]{};
        std::vector<RE::NiSkinPartition::Partition> parts;

        RE::NiSkinPartition* Get() { return reinterpret_cast<RE::NiSkinPartition*>(header); }
        void                 Finish(RE::NiSkinPartition* a_original);
    };

    struct PieceShape  // the part of one piece that lies in one shape
    {
        std::uint32_t                                                 shape{ 0 };
        std::uint32_t                                                 triangles{ 0 };
        std::vector<std::pair<std::uint32_t, std::unique_ptr<Buffer>>> units;  // unit index, its triangles of the piece
        std::unique_ptr<FakePartition>                                partition;  // skinned shapes, made on first use
    };

    struct Model
    {
        enum class State : std::uint8_t
        {
            kPending,
            kReady,
            kEmpty  // nothing on it can move, or it could not be read
        };

        Model() = default;
        Model(const Model&) = delete;
        Model& operator=(const Model&) = delete;
        ~Model();

        std::atomic<State>                   state{ State::kPending };
        std::string                          path;
        bool                                 grown{ true };  // a tree or a plant, not a plain static
        std::vector<ShapeInfo>               shapes;
        std::vector<Unit>                    units;
        std::vector<Analysis::Source>        sources;  // freed after the analysis
        Analysis::Result                     result;
        std::vector<std::vector<PieceShape>> pieceShapes;  // per piece
        std::vector<std::uint32_t>           topOf;        // per piece: the first-level piece it sits on (itself for one)
        std::vector<std::uint32_t>           familySize;   // per root: number of pieces woken together
        float                                smallPlant{ 0.0f };  // 0..1: how much of a small plant it is (a flower: short pieces)
        float                                thinTrunk{ 0.0f };   // 0..1: a young tree, its trunk as thin as a branch: it shakes as a whole
        Vec                                  boundCenter;  // of everything that can move, model space
        float                                boundRadius{ 0.0f };
        bool                                 loggedFirstUse{ false };
        bool                                 loggedLights{ false };
        std::uint32_t                        lastUsedFrame{ 0 };
        // What keeps the model's vertex data alive while we draw from it: the skin partition of a skinned shape, or
        // for a static shape a bare copy of the shape (no material) that shares its buffers. Released with the model.
        std::vector<RE::NiPointer<RE::NiObject>> keep;
    };

    struct ShapeInst  // one shape of a tracked plant
    {
        RE::NiPointer<RE::BSTriShape>        geom;
        RE::NiPointer<RE::NiNode>            parent;
        bool                                 swapped{ false };  // it draws our rest buffers
        bool                                 hidden{ false };   // nothing of it is left to draw
        bool                                 splitReady{ false };  // UpdateRest succeeded for the current mask
        RE::BSGraphics::TriShape*            origData{ nullptr };
        std::uint16_t                        origTriangles{ 0 };
        std::uint16_t                        origVertices{ 0 };
        RE::NiSkinPartition*                 origPartition{ nullptr };
        std::vector<std::unique_ptr<Buffer>> rest;
        std::unique_ptr<FakePartition>       restPartition;
    };

    struct Clone  // draws one piece's triangles of one shape
    {
        std::uint32_t                 shape{ 0 };
        RE::NiPointer<RE::BSTriShape> geom;
        std::vector<RE::NiTransform>  proxies;  // skinned: stand-ins for the bone transforms
        RE::NiTransform               lastWorld;
        bool                          hasLast{ false };
        std::vector<RE::NiPointer<RE::BSLight>> lights;  // kept alive while they are on the copy's light list
    };

    // The plain BSTriShapes a plant draws right now (follows the active child of switch nodes).
    void CollectShapes(RE::NiAVObject* a_root, std::vector<RE::BSTriShape*>& a_out, RE::NiSwitchNode*& a_switch);

    // The model for these shapes; a new one is read here and analysed on the worker thread. Null: not usable.
    // a_grown: a tree or a plant, not a plain static (see Analysis::Params::grown).
    std::shared_ptr<Model> FindModel(RE::NiAVObject* a_root, const std::vector<RE::BSTriShape*>& a_shapes, const std::string& a_path, bool a_grown);

    bool ShapesCurrent(const Model& a_model, const std::vector<ShapeInst>& a_shapes);
    // Makes the plant's shapes draw everything except the active pieces (restores a shape no active piece uses).
    void UpdateRest(Model& a_model, std::vector<ShapeInst>& a_shapes, const std::vector<std::uint8_t>& a_active);
    void RestoreAll(std::vector<ShapeInst>& a_shapes);

    // Call UpdateRest with the piece marked active first.
    bool MakeClones(Model& a_model, std::vector<ShapeInst>& a_shapes, std::uint32_t a_piece, std::vector<Clone>& a_out);
    // A clone something else still refers to (a light's list) is parked with its model until it is let go; with
    // bDelayedRelease every clone is parked for at least kRetireFrames.
    void ReleaseClones(std::vector<Clone>& a_clones, const std::shared_ptr<Model>& a_model);
    void MoveClone(Clone& a_clone, const ShapeInst& a_shape, const Affine& a_worldMotion);

    void          EndFrame();      // frees buffers retired some frames ago, parked clones and models not used for minutes
    void          DropHeld();      // game load: parked clones nothing else holds go now, not after their delay
    std::uint32_t LiveClones();
    std::uint32_t ParkedClones();
    std::uint32_t ModelCount();
    std::uint32_t PendingModels();
}

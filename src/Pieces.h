// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#pragma once

#include "Analysis.h"
#include "PlantLighting.h"
#include "Refs.h"

namespace IFol::Pieces
{
    inline std::int32_t SwitchIndex(RE::NiSwitchNode* a_switch)
    {
        return REL::RelocateMember<std::int32_t>(a_switch, 0x12C, 0x154);
    }

    using Vec = RE::NiPoint3;

    struct Affine
    {
        RE::NiMatrix3 a;
        Vec           b;
    };

    inline Affine Compose(const Affine& a_outer, const Affine& a_inner)
    {
        return { a_outer.a * a_inner.a, a_outer.a * a_inner.b + a_outer.b };
    }

    inline RE::NiMatrix3 InverseOf(const RE::NiMatrix3& a_m)
    {
        const auto& m = a_m.entry;
        const float c0 = m[1][1] * m[2][2] - m[1][2] * m[2][1];
        const float c1 = m[1][2] * m[2][0] - m[1][0] * m[2][2];
        const float c2 = m[1][0] * m[2][1] - m[1][1] * m[2][0];
        const float det = m[0][0] * c0 + m[0][1] * c1 + m[0][2] * c2;
        if (!(std::fabs(det) > 1e-4f)) {
            return a_m.Transpose();
        }
        const float   k = 1.0f / det;
        RE::NiMatrix3 out;
        out.entry[0][0] = c0 * k;
        out.entry[1][0] = c1 * k;
        out.entry[2][0] = c2 * k;
        out.entry[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) * k;
        out.entry[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * k;
        out.entry[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) * k;
        out.entry[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * k;
        out.entry[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) * k;
        out.entry[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * k;
        return out;
    }

    inline Affine ToWorld(const Affine& a_model, const RE::NiTransform& a_root)
    {
        Affine out;
        out.a = a_root.rotate * a_model.a * InverseOf(a_root.rotate);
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
        out.rotate = InverseOf(a_xf.rotate);
        out.scale = a_xf.scale != 0.0f ? 1.0f / a_xf.scale : 1.0f;
        out.translate = (out.rotate * a_xf.translate) * -out.scale;
        return out;
    }

    struct Unit
    {
        std::uint32_t              shape{ 0 };
        std::uint32_t              partition{ 0 };
        std::uint32_t              vertexCount{ 0 };
        std::vector<std::uint16_t> originalIndices;
        std::vector<std::uint16_t> indices;
        RE::BSGraphics::TriShape*  data{ nullptr };

        std::vector<Analysis::SplitVertex> added;
        std::vector<std::uint8_t>          vertices;
        REX::W32::ID3D11Buffer*            vb{ nullptr };
        bool                               vbFailed{ false };
    };

    struct ShapeInfo
    {
        bool          skinned{ false };
        std::uint32_t firstUnit{ 0 };
        std::uint32_t unitCount{ 0 };
        const void*   identity{ nullptr };
    };

    struct Buffer
    {
        std::vector<std::uint16_t> idx;
        REX::W32::ID3D11Buffer*    ib{ nullptr };
        REX::W32::ID3D11Buffer*    vb{ nullptr };
        RE::BSGraphics::TriShape   ts{};

        std::vector<std::uint16_t> rawIdx;
        std::vector<std::uint8_t>  rawVertices;
        std::uint32_t              rawCount{ 0 };

        Buffer() = default;
        Buffer(const Buffer&) = delete;
        Buffer& operator=(const Buffer&) = delete;
        ~Buffer();
        bool Make(Unit& a_unit, bool a_skinned);
    };

    struct FakePartition
    {
        alignas(16) std::byte                       header[sizeof(RE::NiSkinPartition)]{};
        std::vector<RE::NiSkinPartition::Partition> parts;

        RE::NiSkinPartition* Get() { return reinterpret_cast<RE::NiSkinPartition*>(header); }

        volatile std::uint32_t& Count() { return *reinterpret_cast<volatile std::uint32_t*>(header + 0x08); }
        void                 Finish(RE::NiSkinPartition* a_original);
    };

    struct PieceShape
    {
        std::uint32_t                                                 shape{ 0 };
        std::uint32_t                                                 triangles{ 0 };
        std::vector<std::pair<std::uint32_t, std::unique_ptr<Buffer>>> units;
        std::unique_ptr<FakePartition>                                partition;
    };

    struct Model : std::enable_shared_from_this<Model>
    {
        enum class State : std::uint8_t
        {
            kPending,
            kReady,
            kEmpty
        };

        Model() = default;
        Model(const Model&) = delete;
        Model& operator=(const Model&) = delete;
        ~Model();

        std::atomic<State>                   state{ State::kPending };
        std::string                          path;
        bool                                 nirnroot{ false };
        bool                                 grown{ true };
        bool                                 aquatic{ false };
        std::vector<ShapeInfo>               shapes;
        std::vector<Unit>                    units;
        std::vector<Analysis::Source>        sources;
        Analysis::Result                     result;
        std::vector<std::vector<PieceShape>> pieceShapes;
        std::vector<std::uint32_t>           topOf;
        std::vector<std::uint32_t>           familySize;
        float                                smallPlant{ 0.0f };
        float                                thinTrunk{ 0.0f };
        Vec                                  boundCenter;
        float                                boundRadius{ 0.0f };
        bool                                 loggedFirstUse{ false };
        std::uint32_t                        lastUsedFrame{ 0 };

        std::vector<RE::NiPointer<RE::NiObject>> keep;
    };

    struct ShapeInst
    {
        RE::NiPointer<RE::BSTriShape>        geom;
        RE::NiPointer<RE::NiNode>            parent;
        bool                                 swapped{ false };
        bool                                 hidden{ false };
        bool                                 splitReady{ false };
        RE::BSGraphics::TriShape*            origData{ nullptr };
        std::uint16_t                        origTriangles{ 0 };
        std::uint16_t                        origVertices{ 0 };
        RE::NiSkinPartition*                 origPartition{ nullptr };
        std::vector<std::unique_ptr<Buffer>> rest;
        std::unique_ptr<FakePartition>       restPartition;
        std::shared_ptr<Model>               restModel;
        bool                                 keepLighting{ false };
        bool                                 interior{ false };
        std::unique_ptr<PlantLighting::Mesh> bend;
    };

    struct Clone
    {
        std::uint32_t                 shape{ 0 };
        RE::NiPointer<RE::BSTriShape> geom;
        std::vector<RE::NiTransform>  proxies;
        RE::NiTransform               lastWorld;
        bool                          hasLast{ false };
        RE::BSFadeNode*               ownFade{ nullptr };
    };

    void CollectShapes(RE::NiAVObject* a_root, std::vector<RE::BSTriShape*>& a_out, RE::NiSwitchNode*& a_switch);

    std::shared_ptr<Model> FindModel(RE::NiAVObject* a_root, const std::vector<RE::BSTriShape*>& a_shapes, const std::string& a_path, bool a_grown, bool a_nirnroot,
        bool a_aquatic = false);

    bool ShapesCurrent(const Model& a_model, const std::vector<ShapeInst>& a_shapes);

    void UpdateRest(Model& a_model, std::vector<ShapeInst>& a_shapes, const std::vector<std::uint8_t>& a_active);
    void RestoreAll(std::vector<ShapeInst>& a_shapes);
    void UploadBend(ShapeInst& a_shape);

    bool MakeClones(Model& a_model, std::vector<ShapeInst>& a_shapes, std::uint32_t a_piece, std::vector<Clone>& a_out);

    void ReleaseClones(std::vector<Clone>& a_clones, const std::shared_ptr<Model>& a_model);
    void MoveClone(Clone& a_clone, const ShapeInst& a_shape, const Affine& a_worldMotion);

    void          EndFrame();
    void          DropHeld();
    std::uint32_t LiveClones();
    std::uint32_t ParkedClones();
    std::uint32_t LentOut();
    std::uint32_t ModelCount();
    std::uint32_t PendingModels();
}

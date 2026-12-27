// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "GrassCurve.h"

#include "GrassBend.h"
#include "Refs.h"
#include "Settings.h"

#include <d3d11.h>

#include <cstring>

namespace IFol::GrassCurve
{
    namespace
    {
        using Group = RE::BSMultiStreamInstanceTriShape::InstanceGroup;
        static_assert(sizeof(Group) % 8 == 0);

        constexpr const char*   kCloneName = "IFolGrassCurve";
        using GrassBend::kMaxBands;
        using GrassBend::kRowWords;
        constexpr float         kRecentre = 256.0f;
        constexpr std::uint32_t kMaxSets = 64;
        constexpr std::uint32_t kMaxRows = 16384;
        constexpr std::uint32_t kNewPerFrame = 2;
        constexpr std::uint32_t kRetireFrames = 600;

        struct Band
        {
            RE::NiPointer<RE::BSMultiStreamInstanceTriShape> clone;
            RE::BSGraphics::TriShape                         record{};
            std::vector<std::uint16_t>                       idx;
            ::ID3D11Buffer*                                  ib{ nullptr };
            std::uint64_t                                    group[sizeof(Group) / 8]{};
            RE::BSGraphics::VertexBuffer                     rowsVB{};
            ::ID3D11Buffer*                                  rowBuffer{ nullptr };
            std::uint32_t                                    capacity{ 0 };
            std::vector<std::uint16_t>                       rows;

            Group* G() { return reinterpret_cast<Group*>(group); }
            ~Band()
            {
                if (ib) {
                    ib->Release();
                }
                if (rowBuffer) {
                    rowBuffer->Release();
                }
            }
        };

        struct Staged
        {
            std::uint16_t    row[kRowWords];
            float            base[3];
            float            lx, ly;
            bool             chained;
            GrassBend::Chain chain;
        };

        struct Set
        {
            const void* source{ nullptr };
            const void* sourceData{ nullptr };
            const void* sourceShader{ nullptr };
            std::string name;

            bool                               ready{ false };
            GrassBend::Cut                     cut;
            ::ID3D11Buffer*                    vb{ nullptr };
            std::vector<std::unique_ptr<Band>> band;

            RE::NiPoint3 sourceOrigin;
            RE::NiPoint3 origin;
            bool         originSet{ false };
            std::vector<Staged> staged;
            std::uint32_t lastUsed{ 0 };
            bool          shown{ false };

            ~Set()
            {
                band.clear();
                if (vb) {
                    vb->Release();
                }
            }
        };

        struct Retired
        {
            std::unique_ptr<Set> set;
            std::uint32_t        frame{ 0 };
        };

        using SetMap = std::unordered_map<const void*, std::unique_ptr<Set>>;
        SetMap&                                                g_sets = *new SetMap();
        std::unordered_set<const void*>                        g_failed;
        std::vector<Retired>&                                  g_retired = *new std::vector<Retired>();
        std::uint32_t                                          g_frame = 0;
        std::uint32_t                                          g_newThisFrame = 0;
        bool                                                   g_off = false;

        std::uint32_t g_statBent = 0, g_statMostBent = 0, g_statSetsMade = 0, g_statFailed = 0, g_statUploads = 0, g_statFrames = 0;

        ::ID3D11Device* Device() { return reinterpret_cast<::ID3D11Device*>(RE::BSGraphics::Renderer::GetDevice()); }

        bool CutMesh(Set& a_set, RE::BSMultiStreamInstanceTriShape* a_source)
        {
            auto& grd = a_source->GetGeometryRuntimeData();
            auto* data = grd.rendererData;
            if (!data || !data->rawVertexData || !data->rawIndexData) {
                return false;
            }
            auto&         desc = data->vertexDesc;
            std::uint64_t raw = 0;
            std::memcpy(&raw, &desc, sizeof(raw));
            using V = RE::BSGraphics::Vertex;
            if (!desc.HasFlag(V::VF_VERTEX) || !desc.HasFlag(V::VF_UV) || desc.HasFlag(V::VF_SKINNED)) {
                return false;
            }
            GrassBend::Layout layout;
            const auto        uv2 = desc.HasFlag(V::VF_UV_2) ? static_cast<std::int32_t>(desc.GetAttributeOffset(V::VA_TEXCOORD1)) : -1;
            if (!layout.Make(static_cast<std::uint32_t>(raw & 0xF) * 4, desc.GetAttributeOffset(V::VA_POSITION),
                    static_cast<std::int32_t>(desc.GetAttributeOffset(V::VA_TEXCOORD0)), uv2)) {
                return false;
            }
            const auto& td = a_source->GetTrishapeRuntimeData();
            if (!GrassBend::CutMesh(layout, data->rawVertexData, td.vertexCount, data->rawIndexData, td.triangleCount, a_set.cut)) {
                return false;
            }
            auto* device = Device();
            if (!device) {
                return false;
            }
            D3D11_BUFFER_DESC bd{};
            bd.ByteWidth = static_cast<UINT>(a_set.cut.vertices.size());
            bd.Usage = D3D11_USAGE_IMMUTABLE;
            bd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
            D3D11_SUBRESOURCE_DATA init{};
            init.pSysMem = a_set.cut.vertices.data();
            if (FAILED(device->CreateBuffer(&bd, &init, &a_set.vb)) || !a_set.vb) {
                a_set.vb = nullptr;
                return false;
            }
            a_set.band.clear();
            for (int k = 0; k < a_set.cut.bands; ++k) {
                a_set.band.push_back(std::make_unique<Band>());
                auto& b = *a_set.band.back();
                b.idx = a_set.cut.idx[static_cast<std::size_t>(k)];
                if (b.idx.empty()) {
                    continue;
                }
                D3D11_BUFFER_DESC id{};
                id.ByteWidth = static_cast<UINT>(b.idx.size() * sizeof(std::uint16_t));
                id.Usage = D3D11_USAGE_IMMUTABLE;
                id.BindFlags = D3D11_BIND_INDEX_BUFFER;
                D3D11_SUBRESOURCE_DATA ii{};
                ii.pSysMem = b.idx.data();
                if (FAILED(device->CreateBuffer(&id, &ii, &b.ib)) || !b.ib) {
                    b.ib = nullptr;
                    return false;
                }
                b.record.vertexBuffer = reinterpret_cast<REX::W32::ID3D11Buffer*>(a_set.vb);
                b.record.indexBuffer = reinterpret_cast<REX::W32::ID3D11Buffer*>(b.ib);
                b.record.vertexDesc = desc;
                b.record.refCount = Refs::kOwn;
                b.record.rawVertexData = a_set.cut.vertices.data();
                b.record.rawIndexData = b.idx.data();
            }
            return true;
        }

        bool Grow(Band& a_band, std::uint32_t a_rows)
        {
            if (a_rows <= a_band.capacity && a_band.rowBuffer) {
                return true;
            }
            std::uint32_t cap = std::max<std::uint32_t>(64, a_band.capacity);
            while (cap < a_rows) {
                cap *= 2;
            }
            cap = std::min(cap, kMaxRows);
            if (cap < a_rows) {
                return false;
            }
            auto* device = Device();
            if (!device) {
                return false;
            }
            a_band.rows.resize(static_cast<std::size_t>(cap) * kRowWords);
            D3D11_BUFFER_DESC bd{};
            bd.ByteWidth = cap * kRowWords * sizeof(std::uint16_t);
            bd.Usage = D3D11_USAGE_DEFAULT;
            bd.BindFlags = D3D11_BIND_VERTEX_BUFFER;
            D3D11_SUBRESOURCE_DATA init{};
            init.pSysMem = a_band.rows.data();
            ::ID3D11Buffer* buffer = nullptr;
            if (FAILED(device->CreateBuffer(&bd, &init, &buffer)) || !buffer) {
                return false;
            }
            if (a_band.rowBuffer) {
                a_band.rowBuffer->Release();
            }
            a_band.rowBuffer = buffer;
            a_band.capacity = cap;
            a_band.rowsVB.buffer = reinterpret_cast<REX::W32::ID3D11Buffer*>(buffer);
            a_band.rowsVB.m_data = a_band.rows.data();
            a_band.rowsVB.byteWidth = static_cast<std::size_t>(cap) * kRowWords * sizeof(std::uint16_t);
            if (a_band.clone) {
                a_band.clone->GetMultiStreamTrishapeRuntimeData().maxInstancesPerGroup = cap;
            }
            return true;
        }

        RE::NiNode* Root()
        {
            auto* manager = RE::BGSGrassManager::GetSingleton();
            return manager ? manager->grassNode.get() : nullptr;
        }

        bool MakeClones(Set& a_set, RE::BSMultiStreamInstanceTriShape* a_source, RE::NiNode* a_root, bool a_debug)
        {
            auto&       srd = a_source->GetGeometryRuntimeData();
            auto&       std_ = a_source->GetTrishapeRuntimeData();
            const auto& groups = a_source->GetMultiStreamTrishapeRuntimeData().instanceGroups;
            Group*      model = groups.empty() ? nullptr : groups[0];
            if (!model || !srd.shaderProperty) {
                return false;
            }
            const char* how = "?";
            for (auto& b : a_set.band) {
                if (b->idx.empty()) {
                    continue;
                }
                auto*      savedData = srd.rendererData;
                const auto savedTriangles = std_.triangleCount, savedVertices = std_.vertexCount;
                srd.rendererData = &b->record;
                std_.triangleCount = static_cast<std::uint16_t>(b->idx.size() / 3);
                std_.vertexCount = static_cast<std::uint16_t>(a_set.cut.vertexCount);
                RE::NiPointer<RE::NiObject> object(a_source->Clone());
                srd.rendererData = savedData;
                std_.triangleCount = savedTriangles;
                std_.vertexCount = savedVertices;
                auto* clone = object ? netimmerse_cast<RE::BSMultiStreamInstanceTriShape*>(object.get()) : nullptr;
                if (!clone || clone == a_source) {
                    return false;
                }
                auto& crd = clone->GetGeometryRuntimeData();
                if (crd.rendererData != &b->record) {
                    crd.rendererData = &b->record;
                    Refs::Add(b->record.refCount);
                }
                auto& ctd = clone->GetTrishapeRuntimeData();
                ctd.triangleCount = static_cast<std::uint16_t>(b->idx.size() / 3);
                ctd.vertexCount = static_cast<std::uint16_t>(a_set.cut.vertexCount);

                if (!crd.shaderProperty || crd.shaderProperty.get() == srd.shaderProperty.get()) {
                    RE::NiPointer<RE::NiObject> made(srd.shaderProperty->Clone());
                    auto* prop = made ? netimmerse_cast<RE::BSShaderProperty*>(made.get()) : nullptr;
                    if (!prop || prop == srd.shaderProperty.get()) {
                        return false;
                    }
                    crd.shaderProperty.reset(prop);
                    how = "shader property copied";
                } else {
                    how = "own shader property";
                }

                auto* ours = netimmerse_cast<RE::BSGrassShaderProperty*>(crd.shaderProperty.get());
                auto* theirs = netimmerse_cast<RE::BSGrassShaderProperty*>(srd.shaderProperty.get());
                if (ours && theirs) {
                    ours->wavePeriod = theirs->wavePeriod;
                    ours->windTimer = theirs->windTimer;
                }
                auto& mrd = clone->GetMultiStreamTrishapeRuntimeData();
                if (!mrd.instanceGroups.empty()) {
                    mrd.instanceGroups.clear();
                    return false;
                }
                std::memcpy(b->group, static_cast<const void*>(model), sizeof(Group));
                auto* g = b->G();
                g->vertexBuffer = &b->rowsVB;
                g->instanceCount = 0;
                g->triCount = static_cast<std::uint32_t>(b->idx.size() / 3);
                g->isVisible = false;
                if (!Grow(*b, 64)) {
                    return false;
                }
                mrd.instanceGroups.push_back(g);
                mrd.meshTriCount = static_cast<std::uint32_t>(b->idx.size() / 3);
                mrd.maxInstancesPerGroup = b->capacity;
                mrd.instanceSize = kRowWords;
                mrd.instanceCount = 0;
                mrd.activeGroupCount = 1;
                clone->name = kCloneName;
                clone->SetAppCulled(true);
                a_root->AttachChild(clone, false);
                if (clone->parent != a_root) {
                    mrd.instanceGroups.clear();
                    return false;
                }
                b->clone.reset(clone);
            }
            if (a_debug) {
                std::string sizes;
                for (const auto& b : a_set.band) {
                    sizes += fmt::format("{}{}", sizes.empty() ? "" : "/", b->idx.size() / 3);
                }
                const auto* grass = netimmerse_cast<RE::BSGrassShaderProperty*>(srd.shaderProperty.get());
                SKSE::log::info("Grass curve {}: {} tris -> {} bands of {} tris ({} vertices with the cuts), {:.0f} tall, {}, wave period {:.0f}, draw distance {:.0f}",
                    a_set.name, a_source->GetTrishapeRuntimeData().triangleCount, a_set.cut.bands, sizes, a_set.cut.vertexCount, a_set.cut.top, how,
                    grass ? grass->wavePeriod : -1.0f, a_source->GetMultiStreamTrishapeRuntimeData().renderDistance);
            }
            return true;
        }

        void Retire(std::unique_ptr<Set> a_set)
        {
            if (!a_set) {
                return;
            }
            for (auto& b : a_set->band) {
                if (!b->clone) {
                    continue;
                }
                b->clone->SetAppCulled(true);
                auto& mrd = b->clone->GetMultiStreamTrishapeRuntimeData();
                b->G()->instanceCount = 0;
                mrd.instanceCount = 0;
                if (b->clone->parent) {
                    b->clone->parent->DetachChild(b->clone.get());
                }
            }
            g_retired.push_back({ std::move(a_set), g_frame });
        }

        void DrainRetired(bool a_all)
        {
            std::erase_if(g_retired, [&](Retired& r) {
                if (!a_all && g_frame - r.frame < kRetireFrames) {
                    return false;
                }
                for (auto& b : r.set->band) {
                    if (b->clone && b->clone->GetRefCount() > 1) {
                        return false;
                    }
                    if (Refs::InUse(b->record.refCount, b->clone ? 1u : 0u)) {
                        return false;
                    }
                }
                for (auto& b : r.set->band) {
                    if (b->clone) {
                        b->clone->GetMultiStreamTrishapeRuntimeData().instanceGroups.clear();
                        b->clone.reset();
                    }
                }
                return true;
            });
        }

        float Len2(float a_x, float a_y) { return a_x * a_x + a_y * a_y; }
    }

    bool IsOurs(const RE::NiAVObject* a_object)
    {
        const char* name = a_object ? a_object->name.c_str() : nullptr;
        return name && std::strcmp(name, kCloneName) == 0;
    }

    void BeginFrame()
    {
        ++g_frame;
        g_newThisFrame = 0;
        for (auto& [key, set] : g_sets) {
            set->staged.clear();
        }
    }

    bool Add(RE::BSMultiStreamInstanceTriShape* a_source, const RE::NiPoint3& a_origin, const std::uint16_t* a_row, float a_lx, float a_ly,
        const float* a_half, const GrassBend::Chain* a_chain)
    {
        if (g_off || !a_source || REL::Module::IsVR() || !GetSettings().grassCurve.load(std::memory_order_relaxed)) {
            return false;
        }
        const float angle = std::sqrt(Len2(a_lx, a_ly));
        if (angle < 1e-4f && !a_chain) {
            return false;
        }
        auto&       grd = a_source->GetGeometryRuntimeData();
        const void* data = grd.rendererData;
        const void* shader = grd.shaderProperty.get();
        auto        it = g_sets.find(a_source);
        if (it != g_sets.end() && (it->second->sourceData != data || it->second->sourceShader != shader)) {
            Retire(std::move(it->second));
            g_sets.erase(it);
            it = g_sets.end();
        }
        if (it == g_sets.end()) {
            const auto failKey = reinterpret_cast<const void*>(reinterpret_cast<std::uintptr_t>(a_source) ^ (reinterpret_cast<std::uintptr_t>(data) << 1));
            if (g_failed.contains(failKey) || g_sets.size() >= kMaxSets || g_newThisFrame >= kNewPerFrame) {
                return false;
            }
            ++g_newThisFrame;
            auto* root = Root();
            if (!root) {
                return false;
            }
            const bool debug = GetSettings().debug.load(std::memory_order_relaxed);
            auto       set = std::make_unique<Set>();
            set->source = a_source;
            set->sourceData = data;
            set->sourceShader = shader;
            set->name = a_source->name.c_str() ? a_source->name.c_str() : "";
            if (!CutMesh(*set, a_source) || !MakeClones(*set, a_source, root, debug)) {
                if (debug) {
                    SKSE::log::info("Grass curve {}: not drawn bent (mesh not readable, flat, or the copy failed); it leans straight", set->name);
                }
                if (g_failed.size() > 4096) {
                    g_failed.clear();
                }
                g_failed.insert(failKey);
                ++g_statFailed;
                Retire(std::move(set));
                return false;
            }
            set->ready = true;
            ++g_statSetsMade;
            it = g_sets.emplace(a_source, std::move(set)).first;
        }
        Set& set = *it->second;
        if (set.staged.size() >= kMaxRows) {
            return false;
        }
        set.sourceOrigin = a_origin;
        set.lastUsed = g_frame;

        float row[kRowWords];
        for (int i = 0; i < kRowWords; ++i) {
            row[i] = a_half[a_row[i]];
        }
        Staged& st = set.staged.emplace_back();
        std::memcpy(st.row, a_row, sizeof(st.row));
        st.base[0] = a_origin.x + row[0], st.base[1] = a_origin.y + row[1], st.base[2] = a_origin.z + row[2];
        st.lx = a_lx, st.ly = a_ly;
        st.chained = a_chain != nullptr;
        bool ok = false;
        if (a_chain) {
            st.chain = *a_chain;
            const float c2[3] = { row[6], row[10], row[11] };
            float       axes[kMaxBands][3];
            ok = GrassBend::ChainAxes(set.cut, st.chain, c2, axes);
        } else {
            GrassBend::BandRow check[kMaxBands];
            ok = GrassBend::BendRows(set.cut, row, st.base, a_lx, a_ly, check);
        }
        if (!ok) {
            set.staged.pop_back();
            return false;
        }
        ++g_statBent;
        return true;
    }

    void EndFrame(::ID3D11DeviceContext* a_context)
    {
        std::uint32_t bent = 0;
        for (auto& [key, setPtr] : g_sets) {
            Set& set = *setPtr;
            const std::size_t n = set.staged.size();
            if (n == 0 || !a_context) {
                if (set.shown) {
                    for (auto& b : set.band) {
                        if (b->clone) {
                            b->clone->SetAppCulled(true);
                            b->G()->instanceCount = 0;
                            b->clone->GetMultiStreamTrishapeRuntimeData().instanceCount = 0;
                        }
                    }
                    set.shown = false;
                }
                continue;
            }

            float lo[3] = { 1e30f, 1e30f, 1e30f }, hi[3] = { -1e30f, -1e30f, -1e30f };
            for (const auto& st : set.staged) {
                for (int i = 0; i < 3; ++i) {
                    lo[i] = std::min(lo[i], st.base[i]);
                    hi[i] = std::max(hi[i], st.base[i]);
                }
            }
            const RE::NiPoint3 centre{ (lo[0] + hi[0]) * 0.5f, (lo[1] + hi[1]) * 0.5f, (lo[2] + hi[2]) * 0.5f };
            if (!set.originSet || std::abs(centre.x - set.origin.x) > kRecentre || std::abs(centre.y - set.origin.y) > kRecentre ||
                std::abs(centre.z - set.origin.z) > kRecentre) {
                const float src[3] = { set.sourceOrigin.x, set.sourceOrigin.y, set.sourceOrigin.z };
                const float mid[3] = { centre.x, centre.y, centre.z };
                float       at[3];
                GrassBend::Origin(src, mid, at);
                set.origin = { at[0], at[1], at[2] };
                set.originSet = true;
            }
            const float reach = set.cut.top * 2.0f + 40.0f;
            const RE::NiPoint3 half{ (hi[0] - lo[0]) * 0.5f + reach, (hi[1] - lo[1]) * 0.5f + reach, (hi[2] - lo[2]) * 0.5f + reach };
            const float        radius = std::sqrt(half.x * half.x + half.y * half.y + half.z * half.z);
            const auto  count = static_cast<std::uint32_t>(std::min<std::size_t>(n, kMaxRows));
            bool        rowsOk = true;
            for (auto& b : set.band) {
                rowsOk = rowsOk && (!b->clone || Grow(*b, count));
            }
            const float at[3] = { set.origin.x, set.origin.y, set.origin.z };
            std::uint32_t written = 0;
            for (std::uint32_t r = 0; rowsOk && r < count; ++r) {
                const auto&   st = set.staged[r];
                std::uint16_t rows[kMaxBands][kRowWords];
                bool          ok = false;
                if (st.chained) {
                    const float c2[3] = { GrassBend::FromHalf(st.row[6]), GrassBend::FromHalf(st.row[10]), GrassBend::FromHalf(st.row[11]) };
                    float       axes[kMaxBands][3];
                    ok = GrassBend::ChainAxes(set.cut, st.chain, c2, axes) && GrassBend::GameRowsAxes(set.cut, st.row, st.base, axes, at, rows);
                } else {
                    ok = GrassBend::GameRows(set.cut, st.row, st.base, st.lx, st.ly, at, rows);
                }
                if (!ok) {
                    std::memset(rows, 0, sizeof(rows));
                }
                for (std::size_t k = 0; k < set.band.size(); ++k) {
                    if (set.band[k]->clone) {
                        std::memcpy(set.band[k]->rows.data() + static_cast<std::size_t>(written) * kRowWords, rows[k], sizeof(rows[k]));
                    }
                }
                ++written;
            }
            for (std::size_t k = 0; k < set.band.size(); ++k) {
                auto& b = *set.band[k];
                if (!b.clone) {
                    continue;
                }
                if (written == 0) {
                    b.clone->SetAppCulled(true);
                    b.G()->instanceCount = 0;
                    b.clone->GetMultiStreamTrishapeRuntimeData().instanceCount = 0;
                    continue;
                }
                D3D11_BOX box{ 0, 0, 0, written * kRowWords * static_cast<UINT>(sizeof(std::uint16_t)), 1, 1 };
                a_context->UpdateSubresource(b.rowBuffer, 0, &box, b.rows.data(), 0, 0);
                ++g_statUploads;
                auto* g = b.G();
                g->center = centre;
                g->size = half;
                g->instanceCount = written;
                auto& mrd = b.clone->GetMultiStreamTrishapeRuntimeData();
                mrd.instanceCount = written;
                auto* clone = b.clone.get();
                if (auto* root = Root(); root && clone->parent != root) {
                    if (clone->parent) {
                        clone->parent->DetachChild(clone);
                    }
                    root->AttachChild(clone, false);
                }
                clone->local.rotate = RE::NiMatrix3();
                clone->local.scale = 1.0f;
                clone->local.translate = set.origin;
                clone->world = clone->local;
                clone->previousWorld = clone->world;
                clone->GetModelData().modelBound.center = centre - set.origin;
                clone->GetModelData().modelBound.radius = radius;
                clone->worldBound.center = centre;
                clone->worldBound.radius = radius;
                clone->SetAppCulled(false);
            }
            set.shown = true;
            bent += static_cast<std::uint32_t>(set.staged.size());
        }
        g_statMostBent = std::max(g_statMostBent, bent);
        ++g_statFrames;

        if ((g_frame & 63u) == 0) {
            for (auto it = g_sets.begin(); it != g_sets.end();) {
                if (g_frame - it->second->lastUsed > 1800 && !it->second->shown) {
                    Retire(std::move(it->second));
                    it = g_sets.erase(it);
                } else {
                    ++it;
                }
            }
            DrainRetired(false);
        }
    }

    void Forget()
    {
        for (auto& [key, set] : g_sets) {
            Retire(std::move(set));
        }
        g_sets.clear();
        g_failed.clear();
    }

    void LogStats()
    {
        if (g_statFrames == 0 && g_sets.empty()) {
            return;
        }
        std::uint32_t clones = 0;
        for (const auto& [key, set] : g_sets) {
            for (const auto& b : set->band) {
                clones += b->clone ? 1u : 0u;
            }
        }
        SKSE::log::info("grass 5s curve: shapes drawn bent {} ({} copies, {} set aside), made {}, not possible {}, clump-frames bent {}, most at once {}, row uploads {}{}",
            g_sets.size(), clones, g_retired.size(), g_statSetsMade, g_statFailed, g_statBent, g_statMostBent, g_statUploads,
            g_off ? " (off after a fault)" : "");
        g_statBent = g_statMostBent = g_statSetsMade = g_statFailed = g_statUploads = g_statFrames = 0;
    }
}

// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "Grass.h"

#include "GrassBend.h"
#include "GrassCurve.h"
#include "InteractionRules.h"
#include "Settings.h"

#include <d3d11.h>

#include <cstring>

namespace IFol::Grass
{
    namespace
    {
        using Rules::kRowWords;
        using Rules::kMaxGroupRows;
        constexpr float         kMid = 14.0f;
        constexpr float         kMaxLean = 0.6f;
        constexpr float         kLeanLimit = 1.4f;
        constexpr float         kContactRate = 16.0f;
        constexpr float         kReleaseHz = 2.2f;
        constexpr std::uint32_t kMaxClumps = 3000;
        constexpr std::uint32_t kIndexBudget = 40000;
        constexpr std::size_t   kMaxPushers = 24;
        constexpr std::uint16_t kMaxMisses = 120;

        constexpr float         kWaterReach = 0.5f;
        constexpr float         kBladeMin = 16.0f;
        constexpr float         kBladeMax = 4000.0f;
        constexpr float         kBladeDefault = 100.0f;
        constexpr float         kWakeReach = 70.0f;
        constexpr float         kWakeMinSpeed = 20.0f;

        struct Clump
        {
            std::uint32_t index{ 0 };
            float         lx{ 0.0f }, ly{ 0.0f };
            float         vx{ 0.0f }, vy{ 0.0f };
            float         tx{ 0.0f }, ty{ 0.0f };
            bool          contact{ false };
            float         sx{ 0.0f }, sy{ 0.0f };
            bool          sent{ false };

            bool                 chained{ false };
            GrassBend::ChainTune tune;
            GrassBend::Chain     chain;
        };

        struct BodyHits
        {
            std::vector<BodyPart>            parts;
            float                            reach{ 0.0f }, lean{ 0.0f };
            std::vector<std::uint32_t>       rows;
            std::vector<Rules::GrassBodyHit> hits;
            bool                             used{ false };
        };
        struct BodyRows
        {
            const std::uint16_t*  data{ nullptr };
            std::uint32_t         count{ 0 };
            std::uint64_t         firstRow{ 0 };
            float                 origin[3]{};
            std::vector<BodyHits> bodies;
        };

        struct Group
        {
            const void*          key{ nullptr };
            const void*          vb{ nullptr };
            ::ID3D11Buffer*      buffer{ nullptr };
            const std::uint16_t* data{ nullptr };
            std::uint32_t        count{ 0 };
            std::uint32_t        words{ 0 };
            const void*          owner{ nullptr };
            std::uint64_t        firstRow{ 0 };
            RE::NiPoint3         origin;

            bool          usable{ false };
            bool          water{ false };
            bool          dryOff{ false };
            std::uint16_t misses{ 0 };
            bool          typeLate{ false };
            float         height{ 0.0f };
            float         scaleMax{ 1.0f };
            float         lo[3]{}, hi[3]{};
            std::uint32_t seen{ 0 };
            std::uint32_t queued{ 0 };

            std::vector<std::int32_t>  slot;
            std::vector<Clump>         clumps;
            std::vector<std::uint16_t> scratch;
            bool                       written{ false };
            std::uint32_t              bodyFrame{ 0 };
            std::size_t                sentCount{ 0 };
            BodyRows                   bodyRows;
        };

        std::unordered_map<const void*, Group> g_groups;
        std::vector<Group*>                    g_live;
        std::vector<Group*>                    g_work;
        std::vector<const void*>               g_moving;
        std::uint32_t                          g_frame = 0;
        std::uint32_t                          g_totalClumps = 0;
        float                                  g_reach = 30.0f;
        float                                  g_releaseHz = kReleaseHz;
        float                                  g_releaseDamping = 0.3f;
        bool                                   g_forget = false;
        bool                                   g_waterOnly = false;
        bool                                   g_failed = false;
        ::ID3D11DeviceContext*                 g_context = nullptr;
        std::vector<float>                     g_half;
        Status                                 g_status;

        std::uint32_t g_statUploads = 0, g_statIndexed = 0, g_statRejected = 0, g_statFrames = 0, g_statMost = 0;
        std::uint32_t g_statOdd = 0;
        std::uint32_t g_statCached = 0;
        std::uint32_t g_statQueued = 0;
        float         g_clock = 0.0f;
        double        g_statUs = 0.0, g_statWorstUs = 0.0;
        bool          g_loggedFirst = false;

        std::uint32_t g_vrLooked = 0, g_vrOdd = 0;
        bool          g_vrReported = false;

        struct TypeInfo
        {
            bool  excluded{ false };
            bool  water{ false };
            bool  known{ false };
            bool  asked{ false };
            float height{ 0.0f };
        };
        std::unordered_map<const void*, RE::FormID> g_shapeType;
        std::uint32_t                               g_shapeTypeFrame = 0;
        std::unordered_map<RE::FormID, TypeInfo>    g_typeInfo;
        std::uint32_t                               g_statExcluded = 0;
        std::uint32_t                               g_statWater = 0;
        std::uint32_t                               g_statLateWater = 0;

        void MapShapes(RE::BGSGrassManager* a_manager)
        {
            g_shapeType.clear();
            g_shapeTypeFrame = g_frame;
            RE::BSReadLockGuard lock(a_manager->grassTypeLock);
            for (const auto& entry : a_manager->grassTypeMap) {
                if (entry.second && entry.second->typeShape) {
                    g_shapeType[entry.second->typeShape] = entry.first.formID;
                }
            }
        }

        float HeightOfPath(const std::string& a_path)
        {
            static std::unordered_map<std::string, float> heights;
            static bool                                    built = false;
            if (!built) {
                built = true;
                if (auto* data = RE::TESDataHandler::GetSingleton()) {
                    for (const auto* grass : data->GetFormArray<RE::TESGrass>()) {
                        const char* model = grass ? grass->GetModel() : nullptr;
                        if (!model || !*model) {
                            continue;
                        }
                        std::string key = model;
                        for (auto& c : key) {
                            c = c == '/' ? '\\' : static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                        }
                        auto& h = heights[key];
                        h = std::max(h, static_cast<float>(grass->boundData.boundMax.z));
                    }
                }
            }
            const auto it = heights.find(a_path);
            return it != heights.end() ? it->second : 0.0f;
        }

        float MeshHeight(RE::BSMultiStreamInstanceTriShape* a_shape)
        {
            auto* data = a_shape->GetGeometryRuntimeData().rendererData;
            if (!data || !data->rawVertexData || !data->vertexDesc.HasFlag(RE::BSGraphics::Vertex::VF_VERTEX)) {
                return 0.0f;
            }
            const std::uint32_t stride = data->vertexDesc.GetSize();
            const std::uint32_t count = a_shape->GetTrishapeRuntimeData().vertexCount;
            if (stride < 16 || count < 3) {
                return 0.0f;
            }
            float top = -1e30f, low = 1e30f;
            for (std::uint32_t v = 0; v < count; ++v) {
                float z = 0.0f;
                std::memcpy(&z, data->rawVertexData + static_cast<std::size_t>(v) * stride + 8, sizeof(z));
                if (!std::isfinite(z) || std::abs(z) > kBladeMax) {
                    return 0.0f;
                }
                top = std::max(top, z);
                low = std::min(low, z);
            }
            return top > low ? std::max(top, 0.0f) : 0.0f;
        }

        float BladeOf(const TypeInfo& a_type, RE::BSMultiStreamInstanceTriShape* a_shape)
        {
            float h = a_type.height;
            if (!(h > 0.0f)) {
                h = MeshHeight(a_shape);
            }
            return std::clamp(h > 0.0f ? h : kBladeDefault, kBladeMin, kBladeMax);
        }

        TypeInfo TypeOf(RE::BGSGrassManager* a_manager, const RE::BSMultiStreamInstanceTriShape* a_shape)
        {
            const auto& list = GetSettings().grassExclude;
            if (list.empty() && !GetSettings().underwater.load(std::memory_order_relaxed) && !g_waterOnly) {
                return {};
            }
            if (g_shapeTypeFrame != g_frame) {
                MapShapes(a_manager);
            }
            const auto it = g_shapeType.find(a_shape);
            if (it == g_shapeType.end()) {
                TypeInfo miss;
                miss.asked = true;
                return miss;
            }
            const auto formID = it->second;
            if (const auto known = g_typeInfo.find(formID); known != g_typeInfo.end()) {
                return known->second;
            }
            std::string path;
            TypeInfo    info;
            info.known = true;
            info.asked = true;
            float bounds = 0.0f;
            if (const auto* grass = RE::TESForm::LookupByID<RE::TESGrass>(formID)) {
                if (const char* model = grass->GetModel(); model) {
                    path = model;
                }
                using State = RE::TESGrass::GRASS_WATER_STATE;
                const auto state = grass->data.underwater.get();
                info.water = state == State::kBelowOnlyAtLeast || state == State::kBelowOnlyAtMost;
                bounds = static_cast<float>(grass->boundData.boundMax.z);
            }
            for (auto& c : path) {
                c = c == '/' ? '\\' : static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            }
            info.excluded = !path.empty() && std::ranges::any_of(list, [&](const std::string& e) { return path.find(e) != std::string::npos; });
            if (info.water) {
                info.height = bounds > 0.0f ? bounds : HeightOfPath(path);
            }
            g_typeInfo[formID] = info;
            if (GetSettings().debug.load(std::memory_order_relaxed)) {
                if (info.excluded) {
                    SKSE::log::info("Grass {:08X} {}: never leans (sGrassExcludePaths)", formID, path);
                } else if (info.water) {
                    SKSE::log::info("Grass {:08X} {}: placed under water, blade {:.0f} tall{}, moves as a chain of {} segments", formID, path, info.height,
                        info.height > 0.0f ? (bounds > 0.0f ? " (record bounds)" : " (bounds of a record with the same mesh)") : " (from its mesh, see below)",
                        GrassBend::kChainSegments);
                } else {
                    SKSE::log::info("Grass {:08X} {}: leans", formID, path);
                }
            }
            return info;
        }

        void BuildHalfTable()
        {
            g_half.resize(65536);
            for (std::uint32_t h = 0; h < 65536; ++h) {
                const std::uint32_t sign = (h >> 15) & 1u;
                const std::uint32_t exp = (h >> 10) & 0x1Fu;
                const std::uint32_t man = h & 0x3FFu;
                float               v = 0.0f;
                if (exp == 0) {
                    v = std::ldexp(static_cast<float>(man), -24);
                } else if (exp == 31) {
                    v = 0.0f;
                } else {
                    v = std::ldexp(static_cast<float>(man | 0x400u), static_cast<int>(exp) - 25);
                }
                g_half[h] = sign ? -v : v;
            }
        }

        std::uint16_t ToHalf(float a_value)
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

        bool PlainOffset(const RE::NiTransform& a_world)
        {
            const auto& m = a_world.rotate.entry;
            return std::abs(a_world.scale - 1.0f) < 1e-3f && std::abs(m[0][0] - 1.0f) < 1e-3f && std::abs(m[1][1] - 1.0f) < 1e-3f &&
                   std::abs(m[2][2] - 1.0f) < 1e-3f && std::abs(m[0][1]) < 1e-3f && std::abs(m[0][2]) < 1e-3f && std::abs(m[1][0]) < 1e-3f &&
                   std::abs(m[1][2]) < 1e-3f && std::abs(m[2][0]) < 1e-3f && std::abs(m[2][1]) < 1e-3f;
        }

        bool RowsAreRotations(const std::uint16_t* a_data, std::uint32_t a_count)
        {
            const std::uint32_t n = std::min<std::uint32_t>(a_count, 8);
            const std::uint32_t step = a_count / n;
            for (std::uint32_t k = 0; k < n; ++k) {
                const std::uint16_t* row = a_data + static_cast<std::size_t>(k) * step * kRowWords;
                if (!Rules::Rotation(row, g_half.data())) {
                    return false;
                }
            }
            return true;
        }

        void Upload(Group& a_group, const void* a_rows)
        {
            if (g_context && a_group.buffer) {
                g_context->UpdateSubresource(a_group.buffer, 0, nullptr, a_rows, 0, 0);
                ++g_statUploads;
            }
        }

        void DropClumps(Group& a_group)
        {
            g_totalClumps -= std::min<std::uint32_t>(g_totalClumps, static_cast<std::uint32_t>(a_group.clumps.size()));
            a_group.clumps.clear();
            a_group.slot.clear();
            a_group.slot.shrink_to_fit();
            a_group.scratch.clear();
            a_group.scratch.shrink_to_fit();
            a_group.written = false;
        }

        void Index(Group& a_group, const void* a_vb, ::ID3D11Buffer* a_buffer, const std::uint16_t* a_data, std::uint32_t a_count,
            std::uint64_t a_firstRow, const RE::NiPoint3& a_origin)
        {
            DropClumps(a_group);
            a_group.vb = a_vb;
            a_group.buffer = a_buffer;
            a_group.data = a_data;
            a_group.count = a_count;
            a_group.firstRow = a_firstRow;
            a_group.origin = a_origin;
            a_group.usable = false;

            const bool vr = REL::Module::IsVR();

            if (vr) {
                ++g_vrLooked;
                if (!RowsAreRotations(a_data, a_count)) {
                    ++g_vrOdd;
                    ++g_statOdd;
                    ++g_statRejected;
                    return;
                }
            }
            D3D11_BUFFER_DESC desc{};
            a_buffer->GetDesc(&desc);
            if (!Rules::GrassLayout(a_group.words, a_count, desc.ByteWidth) ||
                desc.Usage != D3D11_USAGE_DEFAULT || !(desc.BindFlags & D3D11_BIND_VERTEX_BUFFER)) {
                ++g_statRejected;
                return;
            }
            const bool rotations = vr || RowsAreRotations(a_data, a_count);
            if (!rotations) {
                ++g_statOdd;
                if (a_group.words == 0) {
                    ++g_statRejected;
                    return;
                }
            }
            float lo[3] = { 1e30f, 1e30f, 1e30f }, hi[3] = { -1e30f, -1e30f, -1e30f };
            float scale = 0.0f;
            for (std::uint32_t i = 0; i < a_count; ++i) {
                const std::uint16_t* row = a_data + static_cast<std::size_t>(i) * kRowWords;
                for (int k = 0; k < 3; ++k) {
                    const float v = g_half[row[k]];
                    lo[k] = std::min(lo[k], v);
                    hi[k] = std::max(hi[k], v);
                }
                scale = std::max(scale, 1.0f + g_half[row[13]]);
            }
            a_group.scaleMax = std::clamp(scale, 0.05f, 20.0f);
            const float origin[3] = { a_origin.x, a_origin.y, a_origin.z };
            for (int k = 0; k < 3; ++k) {
                a_group.lo[k] = lo[k] + origin[k];
                a_group.hi[k] = hi[k] + origin[k];
            }
            a_group.usable = true;
            ++g_statIndexed;
            g_statCached += a_group.words == 0 ? 1u : 0u;
        }

        bool Walk()
        {
            auto* manager = RE::BGSGrassManager::GetSingleton();
            auto* node = manager ? manager->grassNode.get() : nullptr;
            if (!node) {
                return false;
            }
            std::uint32_t budget = kIndexBudget;
            Rules::VisitGrass(node, [&](RE::NiAVObject* child) {
                auto* shape = netimmerse_cast<RE::BSMultiStreamInstanceTriShape*>(child);
                if (!shape || GrassCurve::IsOurs(shape)) {
                    return;
                }
                auto& rd = shape->GetMultiStreamTrishapeRuntimeData();
                if ((rd.instanceSize != 0 && rd.instanceSize != kRowWords) || rd.instanceGroups.size() > 8192 || !PlainOffset(shape->world)) {
                    return;
                }
                const RE::NiPoint3 origin = shape->world.translate;
                bool               typeKnown = false;
                TypeInfo           type;
                for (auto* group : rd.instanceGroups) {
                    auto* vb = group ? group->vertexBuffer : nullptr;
                    if (!vb || !vb->buffer || !vb->m_data) {
                        continue;
                    }
                    const std::uint32_t count = group->instanceCount;
                    if (count == 0 || count > kMaxGroupRows) {
                        continue;
                    }
                    auto*         buffer = reinterpret_cast<::ID3D11Buffer*>(vb->buffer);
                    const auto*   data = static_cast<const std::uint16_t*>(vb->m_data);
                    std::uint64_t firstRow = 0;
                    std::memcpy(&firstRow, data, sizeof(firstRow));

                    auto [it, fresh] = g_groups.try_emplace(group);
                    auto& entry = it->second;
                    entry.key = group;
                    if (!fresh && entry.seen == g_frame) {
                        continue;
                    }
                    if (fresh || entry.owner != shape || entry.words != rd.instanceSize || entry.vb != vb || entry.buffer != buffer || entry.data != data || entry.count != count ||
                        entry.firstRow != firstRow || entry.origin.x != origin.x || entry.origin.y != origin.y || entry.origin.z != origin.z ||
                        (entry.dryOff && !g_waterOnly)) {
                        entry.owner = shape;
                        entry.words = rd.instanceSize;
                        if (!typeKnown) {
                            type = TypeOf(manager, shape);
                            typeKnown = true;
                        }
                        entry.water = type.water;
                        entry.height = type.water ? BladeOf(type, shape) : 0.0f;
                        entry.typeLate = type.asked && !type.known;
                        g_statWater += type.water ? 1u : 0u;
                        if (g_waterOnly && !type.known && !type.excluded && entry.misses < kMaxMisses) {
                            ++entry.misses;
                            DropClumps(entry);
                            entry.usable = false;
                            entry.vb = nullptr;
                            entry.seen = g_frame;
                            continue;
                        }
                        entry.dryOff = !type.excluded && g_waterOnly && !type.water;
                        if (type.excluded || entry.dryOff) {
                            DropClumps(entry);
                            entry.vb = vb;
                            entry.buffer = buffer;
                            entry.data = data;
                            entry.count = count;
                            entry.firstRow = firstRow;
                            entry.origin = origin;
                            entry.usable = false;
                            entry.seen = g_frame;
                            g_statExcluded += type.excluded ? 1u : 0u;
                            continue;
                        }
                        if (budget < count && !fresh) {
                            DropClumps(entry);
                            entry.usable = false;
                            entry.vb = nullptr;
                            continue;
                        }
                        if (budget < count) {
                            g_groups.erase(it);
                            continue;
                        }
                        budget -= count;
                        Index(entry, vb, buffer, data, count, firstRow, origin);
                    } else if (entry.typeLate && entry.usable && entry.misses < kMaxMisses && GetSettings().underwater.load(std::memory_order_relaxed)) {
                        if (!typeKnown) {
                            type = TypeOf(manager, shape);
                            typeKnown = true;
                        }
                        ++entry.misses;
                        if (type.known) {
                            entry.typeLate = false;
                            if (type.water && !type.excluded) {
                                entry.water = true;
                                entry.height = BladeOf(type, shape);
                                ++g_statWater;
                                ++g_statLateWater;
                            }
                        }
                    }
                    entry.seen = g_frame;
                    if (entry.usable) {
                        g_live.push_back(&entry);
                    }
                }
            });
            return true;
        }

        constexpr std::size_t   kMaxBodies = 16;
        constexpr std::uint32_t kMaxBodyClumps = kMaxClumps * 3 / 4;
        constexpr float         kBodyKnockReach = 2.0f;

        struct BodyBox
        {
            float         lo[3]{ 1e30f, 1e30f, 1e30f }, hi[3]{ -1e30f, -1e30f, -1e30f };
            std::uint32_t first{ 0 }, count{ 0 };
            bool          knocks{ false };
        };
        std::vector<BodyPart> g_bodyParts;
        std::vector<BodyBox>  g_bodyBoxes;
        bool                  g_bodiesSet = false;
        std::uint32_t         g_statBodyMost = 0, g_statBodyGroups = 0, g_statBodyWorked = 0, g_statBodyClumps = 0, g_statBodyKnocks = 0, g_statBodyKept = 0;

        void TakeBodies()
        {
            if (!g_bodiesSet) {
                if (!g_bodyBoxes.empty()) {
                    for (auto& entry : g_groups) {
                        entry.second.bodyRows.bodies.clear();
                    }
                }
                g_bodyParts.clear();
                g_bodyBoxes.clear();
            }
            g_bodiesSet = false;
        }

        float BodyMargin(const BodyBox& a_box) { return a_box.knocks ? kBodyKnockReach * g_reach : g_reach; }

        bool BodyReaches(const BodyBox& a_box, const float a_lo[3], const float a_hi[3])
        {
            const float m = BodyMargin(a_box);
            return a_box.hi[0] + m >= a_lo[0] && a_box.lo[0] - m <= a_hi[0] && a_box.hi[1] + m >= a_lo[1] && a_box.lo[1] - m <= a_hi[1] &&
                   a_box.hi[2] + m >= a_lo[2] && a_box.lo[2] - m - kMid <= a_hi[2];
        }

        void QueueBodyGroups()
        {
            if (g_bodyBoxes.empty()) {
                return;
            }
            for (auto* group : g_live) {
                if (group->queued == g_frame || (g_waterOnly && !group->water)) {
                    continue;
                }
                if (std::ranges::any_of(g_bodyBoxes, [&](const BodyBox& b) { return BodyReaches(b, group->lo, group->hi); })) {
                    group->queued = g_frame;
                    g_work.push_back(group);
                }
            }
        }

        bool SamePart(const BodyPart& a_l, const BodyPart& a_r)
        {
            return a_l.a0.x == a_r.a0.x && a_l.a0.y == a_r.a0.y && a_l.a0.z == a_r.a0.z && a_l.a1.x == a_r.a1.x && a_l.a1.y == a_r.a1.y &&
                   a_l.a1.z == a_r.a1.z && a_l.radius == a_r.radius && a_l.vel.x == a_r.vel.x && a_l.vel.y == a_r.vel.y && a_l.vel.z == a_r.vel.z;
        }

        void BodyOnRows(const Group& a_group, const BodyBox& a_box, BodyHits& a_out, float a_maxLean)
        {
            a_out.parts.assign(g_bodyParts.data() + a_box.first, g_bodyParts.data() + a_box.first + a_box.count);
            a_out.reach = g_reach;
            a_out.lean = a_maxLean;
            a_out.rows.clear();
            a_out.hits.clear();

            const float bodyLean = 0.97f * std::min(kLeanLimit, a_maxLean * 1.6f);
            const float knockReach = kBodyKnockReach * g_reach;
            const float m = BodyMargin(a_box);
            const float ox = a_group.origin.x, oy = a_group.origin.y, oz = a_group.origin.z + kMid;
            for (std::uint32_t i = 0; i < a_group.count; ++i) {
                const std::uint16_t* row = a_group.data + static_cast<std::size_t>(i) * kRowWords;
                const float          x = g_half[row[0]] + ox;
                const float          y = g_half[row[1]] + oy;
                if (x < a_box.lo[0] - m || x > a_box.hi[0] + m || y < a_box.lo[1] - m || y > a_box.hi[1] + m) {
                    continue;
                }
                const RE::NiPoint3 p{ x, y, g_half[row[2]] + oz };
                if (p.z < a_box.lo[2] - m || p.z > a_box.hi[2] + m) {
                    continue;
                }
                Rules::GrassBodyHit hit;
                Rules::GrassBodyClump(a_out.parts.data(), a_out.parts.size(), p, g_reach, knockReach, a_maxLean, bodyLean, hit);
                if (hit.press > 0.0f || hit.knock > 0.0f) {
                    a_out.rows.push_back(i);
                    a_out.hits.push_back(hit);
                }
            }
        }

        void ApplyBodyHit(Group& a_group, std::uint32_t a_i, const Rules::GrassBodyHit& a_hit, float a_maxLean, float a_omega)
        {
            std::int32_t s = a_group.slot[a_i];
            if (s < 0) {
                if (g_totalClumps >= kMaxBodyClumps) {
                    return;
                }
                s = static_cast<std::int32_t>(a_group.clumps.size());
                a_group.slot[a_i] = s;
                a_group.clumps.push_back({});
                a_group.clumps.back().index = a_i;
                ++g_totalClumps;
            }
            auto& c = a_group.clumps[static_cast<std::size_t>(s)];
            if (a_hit.knock > 0.0f) {
                float kx = 0.0f, ky = 0.0f;
                Rules::GrassBodyWay(a_hit.kx, a_hit.ky, 0.0f, 0.0f, c.lx, c.ly, a_i, kx, ky);
                const float v0 = a_maxLean * a_omega * 1.5f * a_hit.knock;
                if (v0 * v0 > c.vx * c.vx + c.vy * c.vy) {
                    c.vx = kx * v0;
                    c.vy = ky * v0;
                }
                ++g_statBodyKnocks;
            }
            if (a_hit.press > 0.0f) {
                if (!c.contact || c.tx * c.tx + c.ty * c.ty < a_hit.press * a_hit.press) {
                    float wx = 0.0f, wy = 0.0f;
                    Rules::GrassBodyWay(a_hit.px, a_hit.py, a_hit.ax, a_hit.ay, c.lx, c.ly, a_i, wx, wy);
                    c.tx = wx * a_hit.press;
                    c.ty = wy * a_hit.press;
                    c.contact = true;
                }
                ++g_statBodyClumps;
            }
        }

        void PressBodies(Group& a_group, float a_maxLean, float a_omega)
        {
            if (g_bodyBoxes.empty()) {
                return;
            }
            auto& cache = a_group.bodyRows;
            if (cache.data != a_group.data || cache.count != a_group.count || cache.firstRow != a_group.firstRow || cache.origin[0] != a_group.origin.x ||
                cache.origin[1] != a_group.origin.y || cache.origin[2] != a_group.origin.z) {
                cache.bodies.clear();
                cache.data = a_group.data;
                cache.count = a_group.count;
                cache.firstRow = a_group.firstRow;
                cache.origin[0] = a_group.origin.x, cache.origin[1] = a_group.origin.y, cache.origin[2] = a_group.origin.z;
            }
            for (auto& e : cache.bodies) {
                e.used = false;
            }

            const BodyBox* fresh[kMaxBodies];
            std::size_t    freshCount = 0;
            bool           any = false;
            for (const auto& b : g_bodyBoxes) {
                if (!BodyReaches(b, a_group.lo, a_group.hi)) {
                    continue;
                }
                any = true;
                const BodyPart* parts = g_bodyParts.data() + b.first;
                const auto      it = std::ranges::find_if(cache.bodies, [&](const BodyHits& e) {
                    return !e.used && e.reach == g_reach && e.lean == a_maxLean && std::equal(parts, parts + b.count, e.parts.begin(), e.parts.end(), SamePart);
                });
                if (it != cache.bodies.end()) {
                    it->used = true;
                } else if (freshCount < kMaxBodies) {
                    fresh[freshCount++] = &b;
                }
            }
            if (!any) {
                cache.bodies.clear();
                return;
            }
            a_group.bodyFrame = g_frame;
            ++g_statBodyGroups;
            if (a_group.slot.size() != a_group.count) {
                a_group.slot.assign(a_group.count, -1);
            }
            for (std::size_t k = 0; k < freshCount; ++k) {
                auto it = std::ranges::find_if(cache.bodies, [](const BodyHits& e) { return !e.used; });
                if (it == cache.bodies.end()) {
                    it = cache.bodies.emplace(cache.bodies.end());
                }
                it->used = true;
                BodyOnRows(a_group, *fresh[k], *it, a_maxLean);
                ++g_statBodyWorked;
            }
            std::erase_if(cache.bodies, [](const BodyHits& e) { return !e.used; });

            for (const auto& e : cache.bodies) {
                for (std::size_t n = 0; n < e.rows.size(); ++n) {
                    const std::uint32_t        i = e.rows[n];
                    const Rules::GrassBodyHit& hit = e.hits[n];
                    ApplyBodyHit(a_group, i, hit, a_maxLean, a_omega);
                }
            }
        }

        bool RowsAsSent(Group& a_group)
        {
            if (a_group.bodyFrame != g_frame) {
                a_group.sentCount = 0;
                return false;
            }
            bool same = a_group.written && a_group.sentCount == a_group.clumps.size() + 1;
            for (std::size_t n = 0; same && n < a_group.clumps.size(); ++n) {
                const auto& c = a_group.clumps[n];
                same = c.sent && c.lx == c.sx && c.ly == c.sy;
            }
            if (same) {
                ++g_statBodyKept;
                return true;
            }
            for (auto& c : a_group.clumps) {
                c.sx = c.lx;
                c.sy = c.ly;
                c.sent = true;
            }
            a_group.sentCount = a_group.clumps.size() + 1;
            return false;
        }

        void LogBodyStats()
        {
            if (g_statBodyMost > 0 || g_statBodyClumps > 0) {
                SKSE::log::info("grass 5s dead bodies: capsules (most)={} group-frames={} bodies worked out={} clump-frames pressed={} knocked={} uploads saved={}",
                    g_statBodyMost, g_statBodyGroups, g_statBodyWorked, g_statBodyClumps, g_statBodyKnocks, g_statBodyKept);
            }
            g_statBodyMost = g_statBodyGroups = g_statBodyWorked = g_statBodyClumps = g_statBodyKnocks = g_statBodyKept = 0;
        }

        float      g_nearLean = 1e30f, g_nearLeft = 1e30f;
        RE::FormID g_nearLeanType = 0, g_nearLeftType = 0;

        void NoteNearest(const Pusher& a_body)
        {
            const RE::NiPoint3 e = a_body.a1 - a_body.a0;
            const float        len2 = e.Dot(e);
            for (auto& [key, group] : g_groups) {
                if (group.seen != g_frame || !group.data || group.count == 0 || group.count > kMaxGroupRows) {
                    continue;
                }
                const bool leans = group.usable && !group.dryOff;
                if (!group.usable && !group.dryOff && group.vb == nullptr) {
                    continue;
                }

                const float m = a_body.radius + 400.0f;
                if (leans && (std::max(a_body.a0.x, a_body.a1.x) + m < group.lo[0] || std::min(a_body.a0.x, a_body.a1.x) - m > group.hi[0] ||
                                 std::max(a_body.a0.y, a_body.a1.y) + m < group.lo[1] || std::min(a_body.a0.y, a_body.a1.y) - m > group.hi[1])) {
                    continue;
                }
                float best = 1e30f;
                for (std::uint32_t i = 0; i < group.count; ++i) {
                    const std::uint16_t* row = group.data + static_cast<std::size_t>(i) * kRowWords;
                    const RE::NiPoint3   x(g_half[row[0]] + group.origin.x, g_half[row[1]] + group.origin.y, g_half[row[2]] + group.origin.z + kMid);
                    const float          t = len2 > 1e-6f ? std::clamp((x - a_body.a0).Dot(e) / len2, 0.0f, 1.0f) : 0.0f;
                    best = std::min(best, (x - (a_body.a0 + e * t)).Length() - a_body.radius);
                }
                const auto it = g_shapeType.find(group.owner);
                const auto type = it != g_shapeType.end() ? it->second : 0;
                if (leans && best < g_nearLean) {
                    g_nearLean = best;
                    g_nearLeanType = type;
                } else if (!leans && best < g_nearLeft) {
                    g_nearLeft = best;
                    g_nearLeftType = type;
                }
            }
        }

        void ClosestBetween(const RE::NiPoint3& a0, const RE::NiPoint3& a1, const RE::NiPoint3& b0, const RE::NiPoint3& b1, RE::NiPoint3& a_onA,
            RE::NiPoint3& a_onB, float& a_t)
        {
            const RE::NiPoint3 d1 = a1 - a0, d2 = b1 - b0, r = a0 - b0;
            const float        a = d1.Dot(d1), e = d2.Dot(d2), f = d2.Dot(r);
            float              s = 0.0f, t = 0.0f;
            if (a <= 1e-6f && e <= 1e-6f) {
            } else if (a <= 1e-6f) {
                t = std::clamp(f / e, 0.0f, 1.0f);
            } else {
                const float c = d1.Dot(r);
                if (e <= 1e-6f) {
                    s = std::clamp(-c / a, 0.0f, 1.0f);
                } else {
                    const float b = d1.Dot(d2), den = a * e - b * b;
                    s = den > 1e-9f ? std::clamp((b * f - c * e) / den, 0.0f, 1.0f) : 0.0f;
                    t = (b * s + f) / e;
                    if (t < 0.0f) {
                        t = 0.0f;
                        s = std::clamp(-c / a, 0.0f, 1.0f);
                    } else if (t > 1.0f) {
                        t = 1.0f;
                        s = std::clamp((b - c) / a, 0.0f, 1.0f);
                    }
                }
            }
            a_onA = a0 + d1 * s;
            a_onB = b0 + d2 * t;
            a_t = t;
        }

        bool CurveOn() { return GetSettings().grassCurve.load(std::memory_order_relaxed) && !REL::Module::IsVR(); }

        void LeanRow(Group& a_group, const Clump& a_c)
        {
            const float angle = std::sqrt(a_c.lx * a_c.lx + a_c.ly * a_c.ly);
            if (angle < 1e-4f && !a_c.chained) {
                return;
            }
            const std::uint16_t* in = a_group.data + static_cast<std::size_t>(a_c.index) * kRowWords;
            std::uint16_t*       out = a_group.scratch.data() + static_cast<std::size_t>(a_c.index) * kRowWords;
            if (CurveOn() && GrassCurve::Add(static_cast<RE::BSMultiStreamInstanceTriShape*>(const_cast<void*>(a_group.owner)), a_group.origin, in, a_c.lx,
                                 a_c.ly, g_half.data(), a_c.chained ? &a_c.chain : nullptr)) {
                for (int k = 4; k <= 12; ++k) {
                    out[k] = 0;
                }
                return;
            }
            if (angle < 1e-4f) {
                return;
            }
            const float r2[3] = { g_half[in[12]], g_half[in[7]], g_half[in[11]] };
            const float s = std::sin(angle), co = std::cos(angle);
            const float kx = s * a_c.lx / angle, ky = s * a_c.ly / angle;
            out[4] = ToHalf(g_half[in[4]] + kx * r2[0]);
            out[5] = ToHalf(g_half[in[5]] + kx * r2[1]);
            out[6] = ToHalf(g_half[in[6]] + kx * r2[2]);
            out[8] = ToHalf(g_half[in[8]] + ky * r2[0]);
            out[9] = ToHalf(g_half[in[9]] + ky * r2[1]);
            out[10] = ToHalf(g_half[in[10]] + ky * r2[2]);
            out[12] = ToHalf(co * r2[0]);
            out[7] = ToHalf(co * r2[1]);
            out[11] = ToHalf(co * r2[2]);
        }

        float WaterTop(const Group& a_group)
        {
            return a_group.hi[2] + std::clamp(a_group.height, kBladeMin, kBladeMax) * a_group.scaleMax;
        }

        void WriteRows(Group& a_group)
        {
            if (a_group.clumps.empty()) {
                if (a_group.written) {
                    Upload(a_group, a_group.data);
                }
                DropClumps(a_group);
                return;
            }
            const std::size_t words = static_cast<std::size_t>(a_group.count) * kRowWords;
            a_group.scratch.resize(words);
            std::memcpy(a_group.scratch.data(), a_group.data, words * sizeof(std::uint16_t));
            for (const auto& c : a_group.clumps) {
                LeanRow(a_group, c);
            }
            Upload(a_group, a_group.scratch.data());
            a_group.written = true;
        }

        void SimulateWater(Group& a_group, const Pusher* a_pushers, std::size_t a_count, float a_dt)
        {
            const float blade = std::clamp(a_group.height, kBladeMin, kBladeMax);
            const float top = WaterTop(a_group);
            const float reach = g_reach * kWaterReach;
            const float speed = std::clamp(GetSettings().grassSpeed.load(std::memory_order_relaxed), 0.2f, 4.0f);

            const Pusher* near_[kMaxPushers];
            std::size_t   nearCount = 0;
            float         box[4] = { 1e30f, 1e30f, -1e30f, -1e30f };
            for (std::size_t k = 0; k < a_count && nearCount < kMaxPushers; ++k) {
                const auto& p = a_pushers[k];
                if (p.blast) {
                    continue;
                }
                const float r = p.radius + reach + kWakeReach;
                const float x0 = std::min(p.a0.x, p.a1.x) - r, x1 = std::max(p.a0.x, p.a1.x) + r;
                const float y0 = std::min(p.a0.y, p.a1.y) - r, y1 = std::max(p.a0.y, p.a1.y) + r;
                const float z0 = std::min(p.a0.z, p.a1.z) - r, z1 = std::max(p.a0.z, p.a1.z) + r;
                if (x1 < a_group.lo[0] || x0 > a_group.hi[0] || y1 < a_group.lo[1] || y0 > a_group.hi[1] || z1 < a_group.lo[2] || z0 > top) {
                    continue;
                }
                near_[nearCount++] = &p;
                box[0] = std::min(box[0], x0);
                box[1] = std::min(box[1], y0);
                box[2] = std::max(box[2], x1);
                box[3] = std::max(box[3], y1);
            }
            const float ox = a_group.origin.x, oy = a_group.origin.y, oz = a_group.origin.z;

            if (nearCount > 0) {
                if (a_group.slot.size() != a_group.count) {
                    a_group.slot.assign(a_group.count, -1);
                }
                for (std::uint32_t i = 0; i < a_group.count; ++i) {
                    if (a_group.slot[i] >= 0) {
                        continue;
                    }
                    const std::uint16_t* row = a_group.data + static_cast<std::size_t>(i) * kRowWords;
                    const float          x = g_half[row[0]] + ox;
                    const float          y = g_half[row[1]] + oy;
                    if (x < box[0] || x > box[2] || y < box[1] || y > box[3]) {
                        continue;
                    }
                    const float  length = blade * std::clamp(1.0f + g_half[row[13]], 0.05f, 20.0f);

                    RE::NiPoint3 up(g_half[row[6]], g_half[row[10]], g_half[row[11]]);
                    const float  ul = up.Length();
                    up = ul > 0.5f && ul < 2.0f ? up / ul : RE::NiPoint3(0.0f, 0.0f, 1.0f);
                    const RE::NiPoint3 b0(x, y, g_half[row[2]] + oz);
                    const RE::NiPoint3 b1 = b0 + up * length;
                    bool               reaches = false;
                    for (std::size_t k = 0; k < nearCount && !reaches; ++k) {
                        const auto&  p = *near_[k];
                        RE::NiPoint3 onBody, onBlade;
                        float        t = 0.0f;
                        ClosestBetween(p.a0, p.a1, b0, b1, onBody, onBlade, t);
                        const float dist = onBlade.GetDistance(onBody);
                        const float vs = std::sqrt(p.bodyVel.x * p.bodyVel.x + p.bodyVel.y * p.bodyVel.y + p.bodyVel.z * p.bodyVel.z);
                        reaches = dist < p.radius + reach || (p.gust <= 0.0f && vs > kWakeMinSpeed && dist < p.radius + reach + kWakeReach);
                    }
                    if (!reaches || g_totalClumps >= kMaxClumps) {
                        continue;
                    }
                    a_group.slot[i] = static_cast<std::int32_t>(a_group.clumps.size());
                    auto& c = a_group.clumps.emplace_back();
                    c.index = i;
                    c.chained = true;
                    const float upv[3] = { up.x, up.y, up.z };
                    c.tune = GrassBend::ChainTuneFor(upv, length, speed, i);
                    GrassBend::ChainRest(c.chain, c.tune);
                    ++g_totalClumps;
                }
            }

            GrassBend::ChainBody bodies[kMaxPushers];
            for (std::size_t n = a_group.clumps.size(); n-- > 0;) {
                auto& c = a_group.clumps[n];
                if (!c.chained) {
                    c.lx = c.ly = 0.0f;
                } else {
                    const std::uint16_t* row = a_group.data + static_cast<std::size_t>(c.index) * kRowWords;
                    const RE::NiPoint3   base(g_half[row[0]] + ox, g_half[row[1]] + oy, g_half[row[2]] + oz);
                    const float          span = c.tune.length + reach + kWakeReach;
                    int                  count = 0;
                    for (std::size_t k = 0; k < nearCount; ++k) {
                        const auto& p = *near_[k];
                        RE::NiPoint3 onBody, onBase;
                        float        t = 0.0f;
                        ClosestBetween(p.a0, p.a1, base, base, onBody, onBase, t);
                        if (onBody.GetDistance(base) > span + p.radius) {
                            continue;
                        }
                        auto& b = bodies[count++];
                        b.a0[0] = p.a0.x - base.x, b.a0[1] = p.a0.y - base.y, b.a0[2] = p.a0.z - base.z;
                        b.a1[0] = p.a1.x - base.x, b.a1[1] = p.a1.y - base.y, b.a1[2] = p.a1.z - base.z;
                        b.radius = p.radius + reach;
                        const RE::NiPoint3& v = p.gust > 0.0f ? p.vel : p.bodyVel;
                        b.vel[0] = v.x, b.vel[1] = v.y, b.vel[2] = v.z;
                        b.gust = std::max(p.gust, 0.0f);
                        b.wake = p.gust > 0.0f || v.SqrLength() < kWakeMinSpeed * kWakeMinSpeed ? 0.0f : kWakeReach;
                    }
                    GrassBend::ChainStep(c.chain, c.tune, bodies, count, a_dt, g_clock);
                    GrassBend::ChainLean(c.chain, c.tune, c.lx, c.ly);
                    if (!GrassBend::ChainResting(c.chain, c.tune)) {
                        continue;
                    }
                }

                a_group.slot[c.index] = -1;
                if (n + 1 != a_group.clumps.size()) {
                    c = std::move(a_group.clumps.back());
                    a_group.slot[c.index] = static_cast<std::int32_t>(n);
                }
                a_group.clumps.pop_back();
                --g_totalClumps;
            }
            WriteRows(a_group);
        }

        void Simulate(Group& a_group, const Pusher* a_pushers, std::size_t a_count, float a_dt, float a_maxLean)
        {
            if (a_group.water && GetSettings().underwater.load(std::memory_order_relaxed)) {
                SimulateWater(a_group, a_pushers, a_count, a_dt);
                return;
            }
            for (auto& c : a_group.clumps) {
                c.chained = false;
            }
            const float omega = 6.2831853f * g_releaseHz;
            const float damping = g_releaseDamping;

            const Pusher* near_[kMaxPushers];
            std::size_t   nearCount = 0;
            float         box[4] = { 1e30f, 1e30f, -1e30f, -1e30f };
            for (std::size_t k = 0; k < a_count && nearCount < kMaxPushers; ++k) {
                const auto& p = a_pushers[k];
                const float r = p.radius + g_reach;
                const float x0 = std::min(p.a0.x, p.a1.x) - r, x1 = std::max(p.a0.x, p.a1.x) + r;
                const float y0 = std::min(p.a0.y, p.a1.y) - r, y1 = std::max(p.a0.y, p.a1.y) + r;
                const float z0 = std::min(p.a0.z, p.a1.z) - r - kMid, z1 = std::max(p.a0.z, p.a1.z) + r;
                if (x1 < a_group.lo[0] || x0 > a_group.hi[0] || y1 < a_group.lo[1] || y0 > a_group.hi[1] || z1 < a_group.lo[2] || z0 > a_group.hi[2]) {
                    continue;
                }
                near_[nearCount++] = &p;
                box[0] = std::min(box[0], x0);
                box[1] = std::min(box[1], y0);
                box[2] = std::max(box[2], x1);
                box[3] = std::max(box[3], y1);
            }

            if (nearCount > 0) {
                if (a_group.slot.size() != a_group.count) {
                    a_group.slot.assign(a_group.count, -1);
                }
                const float ox = a_group.origin.x, oy = a_group.origin.y, oz = a_group.origin.z + kMid;
                for (std::uint32_t i = 0; i < a_group.count; ++i) {
                    const std::uint16_t* row = a_group.data + static_cast<std::size_t>(i) * kRowWords;
                    const float          x = g_half[row[0]] + ox;
                    const float          y = g_half[row[1]] + oy;
                    if (x < box[0] || x > box[2] || y < box[1] || y > box[3]) {
                        continue;
                    }
                    const float z = g_half[row[2]] + oz;
                    float       best = 0.0f, bx = 0.0f, by = 0.0f;
                    float       gust = 0.0f, gx = 0.0f, gy = 0.0f;
                    for (std::size_t k = 0; k < nearCount; ++k) {
                        const auto& p = *near_[k];
                        const float ex = p.a1.x - p.a0.x, ey = p.a1.y - p.a0.y, ez = p.a1.z - p.a0.z;
                        const float len2 = ex * ex + ey * ey + ez * ez;
                        float       t = len2 > 1e-6f ? ((x - p.a0.x) * ex + (y - p.a0.y) * ey + (z - p.a0.z) * ez) / len2 : 0.0f;
                        t = std::clamp(t, 0.0f, 1.0f);
                        const float dx = x - (p.a0.x + ex * t), dy = y - (p.a0.y + ey * t), dz = z - (p.a0.z + ez * t);
                        const float d2 = dx * dx + dy * dy + dz * dz;
                        const float limit = p.radius + g_reach;
                        if (d2 >= limit * limit) {
                            continue;
                        }
                        const float dist = std::sqrt(d2);
                        if (p.gust > 0.0f) {
                            const float amount = p.gust * (p.blast ? 1.0f - dist / limit : std::min((limit - dist) / g_reach, 1.0f));
                            const float hx = p.blast ? dx : p.vel.x, hy = p.blast ? dy : p.vel.y;
                            const float hl = std::sqrt(hx * hx + hy * hy);
                            if (hl > 1e-3f && amount > gust) {
                                gust = amount;
                                gx = hx / hl;
                                gy = hy / hl;
                            }
                            continue;
                        }
                        const float depth = std::min((limit - dist) / g_reach, 1.0f);
                        if (depth > best) {
                            best = depth;
                            bx = dx;
                            by = dy;
                        }
                    }
                    if (best <= 0.0f && gust <= 0.0f) {
                        continue;
                    }
                    std::int32_t s = a_group.slot[i];
                    if (s < 0) {
                        if (g_totalClumps >= kMaxClumps) {
                            continue;
                        }
                        s = static_cast<std::int32_t>(a_group.clumps.size());
                        a_group.slot[i] = s;
                        a_group.clumps.push_back({});
                        a_group.clumps.back().index = i;
                        ++g_totalClumps;
                    }
                    auto& c = a_group.clumps[static_cast<std::size_t>(s)];
                    if (gust > 0.0f) {
                        const float v0 = a_maxLean * omega * 1.5f * gust;
                        if (v0 * v0 > c.vx * c.vx + c.vy * c.vy) {
                            c.vx = gx * v0;
                            c.vy = gy * v0;
                        }
                    }
                    if (best <= 0.0f) {
                        continue;
                    }
                    const float angle = a_maxLean * best * best * (3.0f - 2.0f * best);
                    float       h = std::sqrt(bx * bx + by * by);
                    if (h < 0.5f) {
                        bx = c.lx;
                        by = c.ly;
                        h = std::sqrt(bx * bx + by * by);
                    }
                    if (h > 1e-4f) {
                        c.tx = bx / h * angle;
                        c.ty = by / h * angle;
                    } else {
                        c.tx = c.lx;
                        c.ty = c.ly;
                    }
                    c.contact = true;
                }
            }
            PressBodies(a_group, a_maxLean, omega);

            const float follow = 1.0f - std::exp(-a_dt * kContactRate);
            const float leanLimit = std::min(kLeanLimit, std::max(a_maxLean * 1.6f, 0.05f));
            const int   steps = std::clamp(static_cast<int>(std::ceil(a_dt / 0.008f)), 1, 14);
            const float h = a_dt / static_cast<float>(steps);
            for (std::size_t n = a_group.clumps.size(); n-- > 0;) {
                auto& c = a_group.clumps[n];
                if (c.contact) {
                    const float nx = c.lx + (c.tx - c.lx) * follow, ny = c.ly + (c.ty - c.ly) * follow;
                    if (a_dt > 1e-4f) {
                        c.vx = (nx - c.lx) / a_dt * 0.6f;
                        c.vy = (ny - c.ly) / a_dt * 0.6f;
                    }
                    c.lx = nx;
                    c.ly = ny;
                    c.contact = false;
                } else {
                    for (int k = 0; k < steps; ++k) {
                        c.vx += (-omega * omega * c.lx - 2.0f * damping * omega * c.vx) * h;
                        c.vy += (-omega * omega * c.ly - 2.0f * damping * omega * c.vy) * h;
                        c.lx += c.vx * h;
                        c.ly += c.vy * h;
                    }
                    if (c.lx * c.lx + c.ly * c.ly < 0.004f * 0.004f && c.vx * c.vx + c.vy * c.vy < 0.03f * 0.03f) {
                        a_group.slot[c.index] = -1;
                        if (n + 1 != a_group.clumps.size()) {
                            c = a_group.clumps.back();
                            a_group.slot[c.index] = static_cast<std::int32_t>(n);
                        }
                        a_group.clumps.pop_back();
                        --g_totalClumps;
                        continue;
                    }
                }
                const float speed2 = c.vx * c.vx + c.vy * c.vy;
                if (speed2 > 20.0f * 20.0f) {
                    const float f = 20.0f / std::sqrt(speed2);
                    c.vx *= f;
                    c.vy *= f;
                }
                const float lean2 = c.lx * c.lx + c.ly * c.ly;
                if (lean2 > leanLimit * leanLimit) {
                    const float f = leanLimit / std::sqrt(lean2);
                    c.lx *= f;
                    c.ly *= f;
                }
            }

            if (a_group.clumps.empty()) {
                if (a_group.written) {
                    Upload(a_group, a_group.data);
                }
                DropClumps(a_group);
                return;
            }
            if (!CurveOn() && RowsAsSent(a_group)) {
                return;
            }
            const std::size_t words = static_cast<std::size_t>(a_group.count) * kRowWords;
            a_group.scratch.resize(words);
            std::memcpy(a_group.scratch.data(), a_group.data, words * sizeof(std::uint16_t));
            for (const auto& c : a_group.clumps) {
                LeanRow(a_group, c);
            }
            Upload(a_group, a_group.scratch.data());
            a_group.written = true;
        }

        void TickImpl(const Pusher* a_pushers, std::size_t a_count, float a_dt, bool a_on, bool a_waterOnly)
        {
            TakeBodies();
            g_waterOnly = a_on && a_waterOnly;
            if (!a_on && g_moving.empty()) {
                g_forget = false;
                g_status.movingClumps.store(0, std::memory_order_relaxed);
                g_status.movingGroups.store(0, std::memory_order_relaxed);
                return;
            }
            const auto start = std::chrono::steady_clock::now();
            if (g_half.empty()) {
                BuildHalfTable();
            }
            if (!g_context) {
                if (auto* device = reinterpret_cast<::ID3D11Device*>(RE::BSGraphics::Renderer::GetDevice())) {
                    device->GetImmediateContext(&g_context);
                }
                if (!g_context) {
                    return;
                }
            }
            {
                const auto& cfg = GetSettings();
                g_reach = std::clamp(cfg.grassReach.load(std::memory_order_relaxed), 5.0f, 100.0f);
                g_releaseHz = kReleaseHz * std::clamp(cfg.grassSpeed.load(std::memory_order_relaxed), 0.2f, 4.0f);
                g_releaseDamping = std::clamp(cfg.grassDamping.load(std::memory_order_relaxed), 0.05f, 1.5f);
            }
            ++g_frame;
            g_clock += a_dt;
            if (g_clock >= 6.2831853f) {
                g_clock -= 6.2831853f;
            }
            g_live.clear();
            g_work.clear();
            if (!Walk()) {
                return;
            }
            if (!g_vrReported && g_vrLooked > 0) {
                g_vrReported = true;
                SKSE::log::info("Grass (Skyrim VR, untested): {} of the first {} groups hold rows as on SE/AE{}", g_vrLooked - g_vrOdd, g_vrLooked,
                    g_vrOdd ? "; the others are left alone" : "");
            }

            const bool putBack = !a_on || g_forget;
            g_forget = false;
            for (const auto* key : g_moving) {
                auto it = g_groups.find(key);
                if (it == g_groups.end()) {
                    continue;
                }
                auto& group = it->second;
                if (group.seen != g_frame || !group.usable) {
                    DropClumps(group);
                } else if (putBack || (g_waterOnly && !group.water)) {
                    if (group.written) {
                        Upload(group, group.data);
                    }
                    DropClumps(group);
                } else if (!group.clumps.empty()) {
                    group.queued = g_frame;
                    g_work.push_back(&group);
                }
            }
            g_moving.clear();

            if (!putBack) {
                const std::size_t count = std::min(a_count, kMaxPushers);
                const bool        waterOn = GetSettings().underwater.load(std::memory_order_relaxed);
                for (auto* group : g_live) {
                    if (group->queued == g_frame || (g_waterOnly && !group->water)) {
                        continue;
                    }
                    const bool  wet = waterOn && group->water;
                    const float extra = wet ? kWakeReach : 0.0f;
                    const float top = wet ? WaterTop(*group) : 0.0f;
                    for (std::size_t k = 0; k < count; ++k) {
                        const auto& p = a_pushers[k];
                        const float r = p.radius + g_reach + extra;
                        if (std::max(p.a0.x, p.a1.x) + r < group->lo[0] || std::min(p.a0.x, p.a1.x) - r > group->hi[0] ||
                            std::max(p.a0.y, p.a1.y) + r < group->lo[1] || std::min(p.a0.y, p.a1.y) - r > group->hi[1] ||
                            std::max(p.a0.z, p.a1.z) + r < group->lo[2] ||
                            (wet ? std::min(p.a0.z, p.a1.z) - r > top : std::min(p.a0.z, p.a1.z) - r - kMid > group->hi[2])) {
                            continue;
                        }
                        group->queued = g_frame;
                        g_work.push_back(group);
                        break;
                    }
                }
                QueueBodyGroups();
                const float maxLean = std::min(kMaxLean * GetSettings().grassStrength.load(std::memory_order_relaxed), kLeanLimit);
                for (auto* group : g_work) {
                    Simulate(*group, a_pushers, count, a_dt, maxLean);
                    if (!group->clumps.empty()) {
                        g_moving.push_back(group->key);
                    }
                }
                g_statQueued = std::max(g_statQueued, static_cast<std::uint32_t>(g_work.size()));
                if (count > 0 && (g_frame & 7u) == 0 && GetSettings().debug.load(std::memory_order_relaxed)) {
                    NoteNearest(a_pushers[0]);
                }
            }

            if ((g_frame & 127u) == 0) {
                for (auto it = g_groups.begin(); it != g_groups.end();) {
                    if (it->second.seen != g_frame && it->second.clumps.empty()) {
                        it = g_groups.erase(it);
                    } else {
                        ++it;
                    }
                }
            }

            g_status.groups.store(static_cast<std::uint32_t>(g_live.size()), std::memory_order_relaxed);
            g_status.movingClumps.store(g_totalClumps, std::memory_order_relaxed);
            g_status.movingGroups.store(static_cast<std::uint32_t>(g_moving.size()), std::memory_order_relaxed);
            g_statMost = std::max(g_statMost, g_totalClumps);
            const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count();
            g_statUs += us;
            g_statWorstUs = std::max(g_statWorstUs, us);
            ++g_statFrames;
        }

        void ReportFault()
        {
            g_status.stopped.store(true, std::memory_order_relaxed);
            SKSE::log::error("Grass: a read fault while looking at the game's grass. Grass is off until the game is restarted.");
        }
    }

    void Tick(const Pusher* a_pushers, std::size_t a_count, float a_dt, bool a_on, bool a_waterOnly)
    {
        if (g_failed) {
            return;
        }
        __try {
            GrassCurve::BeginFrame();
            TickImpl(a_pushers, a_count, a_dt, a_on, a_waterOnly);
            GrassCurve::EndFrame(g_context);
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            g_failed = true;
        }
        if (g_failed) {
            ReportFault();
        }
    }

    void SetBodies(const BodyPart* a_parts, std::size_t a_count)
    {
        g_bodyParts.clear();
        g_bodyBoxes.clear();
        g_bodiesSet = true;
        for (std::size_t k = 0; a_parts && k < a_count; ++k) {
            const auto& p = a_parts[k];
            const float v[10] = { p.a0.x, p.a0.y, p.a0.z, p.a1.x, p.a1.y, p.a1.z, p.radius, p.vel.x, p.vel.y, p.vel.z };
            if (!std::ranges::all_of(v, [](float f) { return std::isfinite(f); }) || !(p.radius > 0.0f) || p.radius > 1000.0f) {
                continue;
            }
            if (g_bodyBoxes.empty() || g_bodyParts[g_bodyBoxes.back().first].body != p.body) {
                if (g_bodyBoxes.size() >= kMaxBodies) {
                    break;
                }
                g_bodyBoxes.push_back({});
                g_bodyBoxes.back().first = static_cast<std::uint32_t>(g_bodyParts.size());
            }
            auto&       box = g_bodyBoxes.back();
            const float a[3] = { p.a0.x, p.a0.y, p.a0.z }, b[3] = { p.a1.x, p.a1.y, p.a1.z };
            for (int i = 0; i < 3; ++i) {
                box.lo[i] = std::min(box.lo[i], std::min(a[i], b[i]) - p.radius);
                box.hi[i] = std::max(box.hi[i], std::max(a[i], b[i]) + p.radius);
            }
            box.knocks = box.knocks || p.vel.x * p.vel.x + p.vel.y * p.vel.y + p.vel.z * p.vel.z > 0.0f;
            ++box.count;
            g_bodyParts.push_back(p);
        }
        g_statBodyMost = std::max(g_statBodyMost, static_cast<std::uint32_t>(g_bodyParts.size()));
    }

    bool AnyWaterGrass()
    {
        static int known = -1;
        if (known < 0) {
            std::uint32_t count = 0;
            if (auto* data = RE::TESDataHandler::GetSingleton()) {
                using State = RE::TESGrass::GRASS_WATER_STATE;
                for (const auto* grass : data->GetFormArray<RE::TESGrass>()) {
                    const auto state = grass ? grass->data.underwater.get() : State::kAboveOnlyAtLeast;
                    count += state == State::kBelowOnlyAtLeast || state == State::kBelowOnlyAtMost ? 1u : 0u;
                }
            }
            known = count > 0 ? 1 : 0;
            SKSE::log::info("Grass placed only under water: {} record(s){}", count, count ? "" : ", bWaterGrass has nothing to do");
        }
        return known > 0;
    }

    void Forget()
    {
        g_forget = true;
        GrassCurve::Forget();
    }

    Status& GetStatus() { return g_status; }

    void LogStats()
    {
        if (g_statFrames == 0) {
            return;
        }
        if (!g_loggedFirst) {
            g_loggedFirst = true;
            SKSE::log::info("Grass: on, {} groups found", g_live.size());
        }

        auto nearest = [](float a_dist, RE::FormID a_type) {
            if (a_dist > 1e29f) {
                return std::string("none within 400");
            }
            const auto* grass = a_type ? RE::TESForm::LookupByID<RE::TESGrass>(a_type) : nullptr;
            const char* model = grass ? grass->GetModel() : nullptr;
            return fmt::format("{:.0f} ({:08X} {})", a_dist, a_type, model ? model : "?");
        };
        SKSE::log::info("grass 5s: groups={} (indexed {}, unset size accepted {}, rejected {}, no rotation {}, excluded {}, under water {}, of these found late {}) leaning now={} most={} uploads={} most groups reached in a frame={} tick={:.0f}/{:.0f} us (mean/worst){}",
            g_live.size(), g_statIndexed, g_statCached, g_statRejected, g_statOdd, g_statExcluded, g_statWater, g_statLateWater, g_totalClumps, g_statMost, g_statUploads, g_statQueued, g_statUs / g_statFrames,
            g_statWorstUs,
            g_nearLean < 1e29f || g_nearLeft < 1e29f ?
                fmt::format("; nearest clump to the player outside its body: {} may lean, {} left alone", nearest(g_nearLean, g_nearLeanType), nearest(g_nearLeft, g_nearLeftType)) :
                std::string());
        LogBodyStats();
        GrassCurve::LogStats();
        g_statCached = 0;
        g_statUploads = g_statIndexed = g_statRejected = g_statFrames = g_statMost = g_statOdd = g_statExcluded = g_statWater = 0;
        g_statLateWater = g_statQueued = 0;
        g_nearLean = g_nearLeft = 1e30f;
        g_nearLeanType = g_nearLeftType = 0;
        g_statUs = g_statWorstUs = 0.0;
    }
}

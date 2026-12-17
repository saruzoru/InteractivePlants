// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
//
// Grass leans away from actors. Off unless bGrass=1.
//
// The game draws grass in batches: under BGSGrassManager's node are BSMultiStreamInstanceTriShapes, each
// with groups of clumps, and each group owns one vertex buffer with a 32-byte row per clump (16 half floats:
// position, colour, a 3x3 matrix, a scale). The game keeps a copy of the rows in memory (VertexBuffer::m_data) and
// the D3D buffer is a plain default-usage one. Measured on AE 1.6.1170 with a throwaway probe build.
//
// A clump near an actor gets a sheared matrix: its base stays where it is and its top moves away from the actor,
// which is what a grass shader with collision does per vertex. The game's copy of the rows is never changed: each
// frame the rows of a touched group are copied, the leaning ones rewritten, and the copy sent to the buffer. When
// the last clump of a group has swung back, the game's own rows are sent once and the group is left alone.
//
// Grass whose mesh path holds an entry of sGrassExcludePaths (rocks placed as grass, for one) never leans. The game
// functions called for that, both through CommonLibSSE-NG and only while the list is not empty: the read lock of
// BGSGrassManager's map of grass records, and the form lookup of a record. Nothing else here calls the game.
// Everything read from the game is checked before use, and a read fault switches the feature off for the session
// instead of taking the game down.
//
// Skyrim VR: never run. CommonLibSSE-NG gives the VR places of everything read here (the shape's instance data, the
// grass node's children). The rows themselves were only seen on AE, so in VR a group is used only when its rows hold a
// rotation as they do there (RowsAreRotations), checked before its D3D buffer is touched; any other group is left
// alone. On SE/AE cached groups with an unset row size must also pass the rotation check.
#include "Grass.h"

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
        constexpr float         kMid = 14.0f;            // height above a clump's base that is measured against the body
        constexpr float         kMaxLean = 0.6f;         // rad at lean amount 1
        constexpr float         kLeanLimit = 1.4f;       // rad, whatever the setting
        constexpr float         kContactRate = 16.0f;    // 1/s, how fast a touched clump follows the body
        constexpr float         kReleaseHz = 2.2f;       // swing-back frequency at swing speed 1
        constexpr std::uint32_t kMaxClumps = 3000;       // leaning at one time
        constexpr std::uint32_t kIndexBudget = 40000;    // rows looked at per frame when new groups appear
        constexpr std::size_t   kMaxPushers = 24;

        struct Clump
        {
            std::uint32_t index{ 0 };
            float         lx{ 0.0f }, ly{ 0.0f };  // lean: direction in the world, length = angle
            float         vx{ 0.0f }, vy{ 0.0f };
            float         tx{ 0.0f }, ty{ 0.0f };  // where the body pushes it this frame
            bool          contact{ false };
        };

        struct Group
        {
            // what it was when it was indexed; anything else here = a different buffer at the same address
            const void*          key{ nullptr };  // the group's address in the game = its key in g_groups
            const void*          vb{ nullptr };
            ::ID3D11Buffer*      buffer{ nullptr };
            const std::uint16_t* data{ nullptr };
            std::uint32_t        count{ 0 };
            std::uint32_t        words{ 0 };
            const void*          owner{ nullptr };
            std::uint64_t        firstRow{ 0 };
            RE::NiPoint3         origin;  // the shape's world position the box was made with

            bool          usable{ false };
            float         lo[3]{}, hi[3]{};  // world box of the clump bases
            std::uint32_t seen{ 0 };         // frame it was last found in the game's lists
            std::uint32_t queued{ 0 };       // frame it was last put on the work list

            std::vector<std::int32_t>  slot;  // per clump: its place in 'clumps', -1 = at rest
            std::vector<Clump>         clumps;
            std::vector<std::uint16_t> scratch;
            bool                       written{ false };  // the buffer holds leaning rows
        };

        std::unordered_map<const void*, Group> g_groups;
        std::vector<Group*>                    g_live;
        std::vector<Group*>                    g_work;
        std::vector<const void*>               g_moving;  // keys of groups with leaning clumps
        std::uint32_t                          g_frame = 0;
        std::uint32_t                          g_totalClumps = 0;
        float                                  g_reach = 30.0f;          // a clump this far outside an actor's body starts to lean
        float                                  g_releaseHz = kReleaseHz;
        float                                  g_releaseDamping = 0.3f;  // damping ratio while swinging back
        bool                                   g_forget = false;
        bool                                   g_failed = false;
        ::ID3D11DeviceContext*                 g_context = nullptr;
        std::vector<float>                     g_half;  // every half float as a float
        Status                                 g_status;

        // 5 s stats
        std::uint32_t g_statUploads = 0, g_statIndexed = 0, g_statRejected = 0, g_statFrames = 0, g_statMost = 0;
        std::uint32_t g_statOdd = 0;  // groups whose rows hold no rotation
        std::uint32_t g_statCached = 0;  // accepted groups with unset instanceSize
        double        g_statUs = 0.0, g_statWorstUs = 0.0;
        bool          g_loggedFirst = false;

        // Skyrim VR: groups looked at / left alone, for one log line on the first frame with grass
        std::uint32_t g_vrLooked = 0, g_vrOdd = 0;
        bool          g_vrReported = false;

        // ---- grass left alone by mesh path (sGrassExcludePaths) ----
        // Each child of the grass node is the shape of one grass record in one patch: BGSGrassManager::grassTypeMap
        // maps {record, patch} to it (the game's own RemoveCellGrass, AE 15375, detaches GrassType::typeShape from
        // the grass node). The map is filled on other threads, so it is read under its own lock, and only on a frame
        // that reads a new group.
        std::unordered_map<const void*, RE::FormID> g_shapeType;    // shape -> grass record, as of g_shapeTypeFrame
        std::uint32_t                               g_shapeTypeFrame = 0;
        std::unordered_map<RE::FormID, bool>        g_typeExcluded;  // grass record -> on the list (for the session)
        std::uint32_t                               g_statExcluded = 0;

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

        // True: the grass this shape draws has a mesh path on sGrassExcludePaths.
        bool Excluded(RE::BGSGrassManager* a_manager, const RE::BSMultiStreamInstanceTriShape* a_shape)
        {
            const auto& list = GetSettings().grassExclude;
            if (list.empty()) {
                return false;
            }
            if (g_shapeTypeFrame != g_frame) {  // shapes come and go with the cells: never trust an older map
                MapShapes(a_manager);
            }
            const auto it = g_shapeType.find(a_shape);
            if (it == g_shapeType.end()) {
                return false;  // not in the game's map: leaned as before
            }
            const auto formID = it->second;
            if (const auto known = g_typeExcluded.find(formID); known != g_typeExcluded.end()) {
                return known->second;
            }
            std::string path;
            if (const auto* grass = RE::TESForm::LookupByID<RE::TESGrass>(formID)) {
                if (const char* model = grass->GetModel(); model) {
                    path = model;
                }
            }
            for (auto& c : path) {
                c = c == '/' ? '\\' : static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            }
            const bool excluded = !path.empty() && std::ranges::any_of(list, [&](const std::string& e) { return path.find(e) != std::string::npos; });
            g_typeExcluded[formID] = excluded;
            if (excluded && GetSettings().debug.load(std::memory_order_relaxed)) {
                SKSE::log::info("Grass {:08X} {}: never leans (sGrassExcludePaths)", formID, path);
            }
            return excluded;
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
                    v = 0.0f;  // inf / nan: never a clump we can place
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
                return static_cast<std::uint16_t>(sign | 0x7BFFu);  // largest finite
            }
            std::uint32_t half = (static_cast<std::uint32_t>(exp) << 10) | (man >> 13);
            if (man & 0x1000u) {
                ++half;
            }
            return static_cast<std::uint16_t>(sign | half);
        }

        // The shape's own transform must be a plain offset: the rows are then world positions minus that offset.
        bool PlainOffset(const RE::NiTransform& a_world)
        {
            const auto& m = a_world.rotate.entry;
            return std::abs(a_world.scale - 1.0f) < 1e-3f && std::abs(m[0][0] - 1.0f) < 1e-3f && std::abs(m[1][1] - 1.0f) < 1e-3f &&
                   std::abs(m[2][2] - 1.0f) < 1e-3f && std::abs(m[0][1]) < 1e-3f && std::abs(m[0][2]) < 1e-3f && std::abs(m[1][0]) < 1e-3f &&
                   std::abs(m[1][2]) < 1e-3f && std::abs(m[2][0]) < 1e-3f && std::abs(m[2][1]) < 1e-3f;
        }

        // True when the rows hold a rotation where it was measured on AE: the three matrix rows ([4 5 6], [8 9 10],
        // [12 7 11]) of length 1 and at right angles. Looks at up to 8 rows spread over the group.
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

        // Reads a group for the first time (or again after it changed): checks the buffer and boxes its clumps.
        void Index(Group& a_group, const void* a_vb, ::ID3D11Buffer* a_buffer, const std::uint16_t* a_data, std::uint32_t a_count,
            std::uint64_t a_firstRow, const RE::NiPoint3& a_origin)
        {
            DropClumps(a_group);  // whatever was leaning belonged to another buffer
            a_group.vb = a_vb;
            a_group.buffer = a_buffer;
            a_group.data = a_data;
            a_group.count = a_count;
            a_group.firstRow = a_firstRow;
            a_group.origin = a_origin;
            a_group.usable = false;

            const bool vr = REL::Module::IsVR();
            // On VR test the row signature before calling through the unverified D3D pointer.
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
            for (std::uint32_t i = 0; i < a_count; ++i) {
                const std::uint16_t* row = a_data + static_cast<std::size_t>(i) * kRowWords;
                for (int k = 0; k < 3; ++k) {
                    const float v = g_half[row[k]];
                    lo[k] = std::min(lo[k], v);
                    hi[k] = std::max(hi[k], v);
                }
            }
            const float origin[3] = { a_origin.x, a_origin.y, a_origin.z };
            for (int k = 0; k < 3; ++k) {
                a_group.lo[k] = lo[k] + origin[k];
                a_group.hi[k] = hi[k] + origin[k];
            }
            a_group.usable = true;
            ++g_statIndexed;
            g_statCached += a_group.words == 0 ? 1u : 0u;
        }

        // Finds the groups the game holds this frame. False: there is no grass to look at.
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
                if (!shape) {
                    return;
                }
                auto& rd = shape->GetMultiStreamTrishapeRuntimeData();
                if ((rd.instanceSize != 0 && rd.instanceSize != kRowWords) || rd.instanceGroups.size() > 8192 || !PlainOffset(shape->world)) {
                    return;
                }
                const RE::NiPoint3 origin = shape->world.translate;
                int                excluded = -1;  // asked once per shape, and only when one of its groups is new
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
                        entry.firstRow != firstRow || entry.origin.x != origin.x || entry.origin.y != origin.y || entry.origin.z != origin.z) {
                        entry.owner = shape;
                        entry.words = rd.instanceSize;
                        if (excluded < 0) {
                            excluded = Excluded(manager, shape) ? 1 : 0;
                        }
                        if (excluded) {
                            // remembered as it is, so it is not looked at again until it changes
                            DropClumps(entry);
                            entry.vb = vb;
                            entry.buffer = buffer;
                            entry.data = data;
                            entry.count = count;
                            entry.firstRow = firstRow;
                            entry.origin = origin;
                            entry.usable = false;
                            entry.seen = g_frame;
                            ++g_statExcluded;
                            continue;
                        }
                        if (budget < count && !fresh) {
                            DropClumps(entry);  // stale and no time to read it again this frame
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
                    }
                    entry.seen = g_frame;
                    if (entry.usable) {
                        g_live.push_back(&entry);
                    }
                }
            });
            return true;
        }

        void Simulate(Group& a_group, const Pusher* a_pushers, std::size_t a_count, float a_dt, float a_maxLean)
        {
            const float omega = 6.2831853f * g_releaseHz;
            // the bodies that reach this group's box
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
                            // in flight: blows the clump along its way, or outward from where it went off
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
                        const float v0 = a_maxLean * omega * 1.5f * gust;  // swings out to about lean amount x gust
                        if (v0 * v0 > c.vx * c.vx + c.vy * c.vy) {
                            c.vx = gx * v0;
                            c.vy = gy * v0;
                        }
                    }
                    if (best <= 0.0f) {
                        continue;
                    }
                    const float angle = a_maxLean * best * best * (3.0f - 2.0f * best);  // eases in and out across the reach
                    float       h = std::sqrt(bx * bx + by * by);
                    if (h < 0.5f) {  // right on the body's axis: keep leaning the way it leans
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

            // move the leaning clumps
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
                        c.vx += (-omega * omega * c.lx - 2.0f * g_releaseDamping * omega * c.vx) * h;
                        c.vy += (-omega * omega * c.ly - 2.0f * g_releaseDamping * omega * c.vy) * h;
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

            // write the buffer
            if (a_group.clumps.empty()) {
                if (a_group.written) {
                    Upload(a_group, a_group.data);  // the game's own rows again
                }
                DropClumps(a_group);
                return;
            }
            const std::size_t words = static_cast<std::size_t>(a_group.count) * kRowWords;
            a_group.scratch.resize(words);
            std::memcpy(a_group.scratch.data(), a_group.data, words * sizeof(std::uint16_t));
            for (const auto& c : a_group.clumps) {
                const float angle = std::sqrt(c.lx * c.lx + c.ly * c.ly);
                if (angle < 1e-4f) {
                    continue;
                }
                const std::uint16_t* in = a_group.data + static_cast<std::size_t>(c.index) * kRowWords;
                std::uint16_t*       out = a_group.scratch.data() + static_cast<std::size_t>(c.index) * kRowWords;
                // The matrix, row by row: world x = [4 5 6], world y = [8 9 10], world z = [12 7 11].
                const float r2[3] = { g_half[in[12]], g_half[in[7]], g_half[in[11]] };
                const float s = std::sin(angle), co = std::cos(angle);
                const float kx = s * c.lx / angle, ky = s * c.ly / angle;
                // sheared: what is higher moves further, the base stays; the height shrinks so blades keep their length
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
            Upload(a_group, a_group.scratch.data());
            a_group.written = true;
        }

        void TickImpl(const Pusher* a_pushers, std::size_t a_count, float a_dt, bool a_on)
        {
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
                    device->GetImmediateContext(&g_context);  // kept for the session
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

            // groups that were leaning: gone from the game = forget them, never touch their buffer again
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
                } else if (putBack) {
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
                // groups a body reaches
                const std::size_t count = std::min(a_count, kMaxPushers);
                for (auto* group : g_live) {
                    if (group->queued == g_frame) {
                        continue;
                    }
                    for (std::size_t k = 0; k < count; ++k) {
                        const auto& p = a_pushers[k];
                        const float r = p.radius + g_reach;
                        if (std::max(p.a0.x, p.a1.x) + r < group->lo[0] || std::min(p.a0.x, p.a1.x) - r > group->hi[0] ||
                            std::max(p.a0.y, p.a1.y) + r < group->lo[1] || std::min(p.a0.y, p.a1.y) - r > group->hi[1] ||
                            std::max(p.a0.z, p.a1.z) + r < group->lo[2] || std::min(p.a0.z, p.a1.z) - r - kMid > group->hi[2]) {
                            continue;
                        }
                        group->queued = g_frame;
                        g_work.push_back(group);
                        break;
                    }
                }
                const float maxLean = std::min(kMaxLean * GetSettings().grassStrength.load(std::memory_order_relaxed), kLeanLimit);
                for (auto* group : g_work) {
                    Simulate(*group, a_pushers, count, a_dt, maxLean);
                    if (!group->clumps.empty()) {
                        g_moving.push_back(group->key);
                    }
                }
            }

            // forget groups the game no longer has (their clumps were dropped above)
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

    void Tick(const Pusher* a_pushers, std::size_t a_count, float a_dt, bool a_on)
    {
        if (g_failed) {
            return;
        }
        __try {
            TickImpl(a_pushers, a_count, a_dt, a_on);
        } __except (EXCEPTION_EXECUTE_HANDLER) {
            g_failed = true;
        }
        if (g_failed) {
            ReportFault();
        }
    }

    void Forget()
    {
        g_forget = true;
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
        SKSE::log::info("grass 5s: groups={} (indexed {}, unset size accepted {}, rejected {}, no rotation {}, excluded {}) leaning now={} most={} uploads={} tick={:.0f}/{:.0f} us (mean/worst)",
            g_live.size(), g_statIndexed, g_statCached, g_statRejected, g_statOdd, g_statExcluded, g_totalClumps, g_statMost, g_statUploads, g_statUs / g_statFrames, g_statWorstUs);
        g_statCached = 0;
        g_statUploads = g_statIndexed = g_statRejected = g_statFrames = g_statMost = g_statOdd = g_statExcluded = 0;
        g_statUs = g_statWorstUs = 0.0;
    }
}

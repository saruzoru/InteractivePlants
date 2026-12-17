// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
//
// Addresses used: only what CommonLibSSE-NG provides itself - NiObject::Clone, NiSkinInstance::Create (its
// constructor), NiMalloc, BSGraphics::Renderer::GetDevice, NiNode::AttachChild/DetachChild,
// BSResourceNiBinaryStream (reads a texture file through the game's resource system) - and its
// runtime-relocated struct accessors. No RELOCATION_ID of our own.
#include "Pieces.h"

#include "Settings.h"

#include <Windows.h>

#include <cctype>
#include <condition_variable>
#include <deque>
#include <mutex>

namespace IFol::Pieces
{
    namespace
    {
        constexpr std::uint32_t kPinned = 0x40000000u;  // a reference count the engine never brings to zero
        constexpr std::uint32_t kMaxTriangles = 90000;
        constexpr std::uint32_t kRetireFrames = 240;
        constexpr std::uint32_t kModelIdleFrames = 20000;  // a model no plant uses is forgotten after about this long
        constexpr const char*   kCloneName = "IFolPiece";

        struct IdentityHash
        {
            std::size_t operator()(const std::vector<const void*>& a_key) const noexcept
            {
                std::size_t h = 1469598103934665603ull;
                for (const auto* p : a_key) {
                    h = (h ^ reinterpret_cast<std::uintptr_t>(p)) * 1099511628211ull;
                }
                return h;
            }
        };

        // main thread only
        std::unordered_map<std::vector<const void*>, std::shared_ptr<Model>, IdentityHash> g_models;
        std::vector<std::pair<std::uint32_t, std::unique_ptr<Buffer>>>                      g_retiredBuffers;
        std::vector<std::pair<std::uint32_t, std::unique_ptr<FakePartition>>>               g_retiredPartitions;
        std::uint32_t                                                                       g_frame = 0;
        std::uint32_t                                                                       g_liveClones = 0;

        struct Parked
        {
            RE::NiPointer<RE::BSTriShape> geom;
            std::shared_ptr<Model>        model;  // its index buffers and partition
            std::uint32_t                 until{ 0 };  // g_frame before which it is kept even if nothing else holds it
        };
        std::vector<Parked> g_parked;

        // worker
        std::mutex                         g_queueLock;
        std::condition_variable            g_queueSignal;
        std::deque<std::shared_ptr<Model>> g_queue;
        std::atomic<std::uint32_t>         g_pending{ 0 };
        bool                               g_workerStarted = false;


        // ---- vertices added to cut big cards ----
        struct Field
        {
            std::uint32_t offset;
            std::uint8_t  kind;  // 0 float, 1 half float, 2 byte
            std::uint8_t  count;
        };

        // The attributes of a vertex in the order the game stores them. False: a layout we do not add vertices to.
        bool LayoutOf(RE::BSGraphics::VertexDesc a_desc, std::vector<Field>& a_out)
        {
            using RE::BSGraphics::Vertex;
            const auto flags = static_cast<std::uint32_t>(a_desc.GetFlags());
            if (!(flags & Vertex::VF_VERTEX) || (flags & (Vertex::VF_SKINNED | Vertex::VF_LANDDATA | Vertex::VF_INSTANCEDATA))) {
                return false;
            }
            if ((flags & Vertex::VF_TANGENT) && !(flags & Vertex::VF_NORMAL)) {
                return false;
            }
            std::uint32_t off = 0;
            auto          add = [&](std::uint8_t a_kind, std::uint8_t a_count, std::uint32_t a_bytes) {
                a_out.push_back({ off, a_kind, a_count });
                off += a_bytes;
            };
            add(0, 4, 16);  // position, and one component of the bitangent
            if (flags & Vertex::VF_UV) {
                add(1, 2, 4);
            }
            if (flags & Vertex::VF_UV_2) {
                add(1, 2, 4);
            }
            if (flags & Vertex::VF_NORMAL) {
                add(2, 4, 4);
                if (flags & Vertex::VF_TANGENT) {
                    add(2, 4, 4);
                }
            }
            if (flags & Vertex::VF_COLORS) {
                add(2, 4, 4);
            }
            if (flags & Vertex::VF_EYEDATA) {
                add(0, 1, 4);
            }
            return off == a_desc.GetSize();
        }

        float HalfToFloat(std::uint16_t a_half)
        {
            const std::uint32_t sign = (a_half & 0x8000u) << 16;
            std::uint32_t       exp = (a_half >> 10) & 0x1Fu;
            std::uint32_t       man = a_half & 0x3FFu;
            std::uint32_t       bits;
            if (exp == 0) {
                if (man == 0) {
                    bits = sign;
                } else {
                    exp = 113;
                    while (!(man & 0x400u)) {
                        man <<= 1;
                        --exp;
                    }
                    bits = sign | (exp << 23) | ((man & 0x3FFu) << 13);
                }
            } else if (exp == 31) {
                bits = sign | 0x7F800000u | (man << 13);
            } else {
                bits = sign | ((exp + 112) << 23) | (man << 13);
            }
            float out;
            std::memcpy(&out, &bits, sizeof(out));
            return out;
        }

        std::uint16_t FloatToHalf(float a_value)
        {
            std::uint32_t bits;
            std::memcpy(&bits, &a_value, sizeof(bits));
            const auto          sign = static_cast<std::uint16_t>((bits >> 16) & 0x8000u);
            const std::int32_t  exp = static_cast<std::int32_t>((bits >> 23) & 0xFFu) - 112;
            const std::uint32_t man = bits & 0x7FFFFFu;
            if (exp >= 31) {
                return static_cast<std::uint16_t>(sign | 0x7BFFu);  // largest finite
            }
            if (exp <= 0) {
                if (exp < -10) {
                    return sign;
                }
                const std::uint32_t full = man | 0x800000u;
                const std::uint32_t shift = static_cast<std::uint32_t>(14 - exp);
                std::uint32_t       half = full >> shift;
                if ((full >> (shift - 1)) & 1u) {
                    ++half;
                }
                return static_cast<std::uint16_t>(sign | half);
            }
            auto half = static_cast<std::uint16_t>(sign | (static_cast<std::uint32_t>(exp) << 10) | (man >> 13));
            if (man & 0x1000u) {
                ++half;  // a carry into the exponent is the right result
            }
            return half;
        }

        // The unit's vertex data with the vertices the analysis added: each one every attribute of two earlier ones,
        // mixed. That is what the rasteriser does inside a triangle, so a cut card draws as it did before the cut.
        bool BuildVertices(Unit& a_unit)
        {
            std::vector<Field> fields;
            auto               desc = a_unit.data->vertexDesc;
            if (!a_unit.data->rawVertexData || !LayoutOf(desc, fields)) {
                return false;
            }
            const std::size_t stride = desc.GetSize();
            const std::size_t own = a_unit.vertexCount;
            const std::size_t total = own + a_unit.added.size();
            if (total > 65535) {
                return false;
            }
            a_unit.vertices.resize(total * stride);
            std::uint8_t* base = a_unit.vertices.data();
            std::memcpy(base, a_unit.data->rawVertexData, own * stride);
            for (std::size_t k = 0; k < a_unit.added.size(); ++k) {
                const auto& add = a_unit.added[k];
                if (add.a >= own + k || add.b >= own + k) {
                    return false;
                }
                const float         t = std::clamp(add.t, 0.0f, 1.0f);
                const std::uint8_t* pa = base + static_cast<std::size_t>(add.a) * stride;
                const std::uint8_t* pb = base + static_cast<std::size_t>(add.b) * stride;
                std::uint8_t*       out = base + (own + k) * stride;
                for (const auto& f : fields) {
                    for (std::uint32_t c = 0; c < f.count; ++c) {
                        if (f.kind == 0) {
                            float a, b;
                            std::memcpy(&a, pa + f.offset + c * 4, 4);
                            std::memcpy(&b, pb + f.offset + c * 4, 4);
                            const float v = a + (b - a) * t;
                            std::memcpy(out + f.offset + c * 4, &v, 4);
                        } else if (f.kind == 1) {
                            std::uint16_t a, b;
                            std::memcpy(&a, pa + f.offset + c * 2, 2);
                            std::memcpy(&b, pb + f.offset + c * 2, 2);
                            const float         fa = HalfToFloat(a), fb = HalfToFloat(b);
                            const std::uint16_t v = FloatToHalf(fa + (fb - fa) * t);
                            std::memcpy(out + f.offset + c * 2, &v, 2);
                        } else {
                            const float a = pa[f.offset + c], b = pb[f.offset + c];
                            out[f.offset + c] = static_cast<std::uint8_t>(std::clamp(std::lround(a + (b - a) * t), 0l, 255l));
                        }
                    }
                }
            }
            return true;
        }

        bool MakeVertexBuffer(Unit& a_unit)
        {
            if (a_unit.vb) {
                return true;
            }
            if (a_unit.vbFailed || a_unit.vertices.empty()) {
                return false;
            }
            auto* device = RE::BSGraphics::Renderer::GetDevice();
            if (!device) {
                return false;
            }
            REX::W32::D3D11_BUFFER_DESC desc{};
            desc.byteWidth = static_cast<std::uint32_t>(a_unit.vertices.size());
            desc.usage = REX::W32::D3D11_USAGE_IMMUTABLE;
            desc.bindFlags = REX::W32::D3D11_BIND_VERTEX_BUFFER;
            REX::W32::D3D11_SUBRESOURCE_DATA init{};
            init.sysMem = a_unit.vertices.data();
            if (device->CreateBuffer(&desc, &init, &a_unit.vb) < 0 || !a_unit.vb) {
                a_unit.vb = nullptr;
                a_unit.vbFailed = true;
                SKSE::log::warn("could not make a vertex buffer of {} bytes: the cut cards of that shape stay still", a_unit.vertices.size());
                return false;
            }
            return true;
        }

        // ---- how opaque a card's texture is: where its roots or vines are, and the gaps between them ----
        std::mutex                                                                    g_alphaLock;
        std::deque<std::pair<std::string, std::shared_ptr<const Analysis::AlphaMap>>> g_alphaCache;  // the last few textures read

        // "textures\..." in lower case, as the resource system takes it. Empty: none.
        std::string TexturePath(const char* a_path)
        {
            std::string path = a_path ? a_path : "";
            for (auto& c : path) {
                c = c == '/' ? '\\' : static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            }
            if (path.empty()) {
                return path;
            }
            if (const auto at = path.find("textures\\"); at != std::string::npos) {
                path.erase(0, at);
            } else {
                path.insert(0, "textures\\");
            }
            return path;
        }

        // Worker thread. The file comes through the game's resource system (loose file or archive), so it is the
        // texture the game shows, whatever mod it is from. Only a low mip level is read. Null: no such file, or a
        // format whose opacity this code cannot read; the card is then not parted.
        std::shared_ptr<const Analysis::AlphaMap> LoadAlpha(const std::string& a_path)
        {
            {
                std::lock_guard lock(g_alphaLock);
                for (const auto& entry : g_alphaCache) {
                    if (entry.first == a_path) {
                        return entry.second;
                    }
                }
            }
            std::shared_ptr<const Analysis::AlphaMap> map;
            RE::BSResourceNiBinaryStream               stream(a_path);
            if (stream.good()) {
                std::uint8_t       header[Analysis::kDdsHeaderSize] = {};
                Analysis::DdsLevel level;
                if (stream.read(header, static_cast<std::uint32_t>(sizeof(header))) && Analysis::PickDdsLevel(header, sizeof(header), 512, level) &&
                    level.offset >= sizeof(header) && level.offset < 0x7FFFFFFFull && level.size > 0 && level.size <= (96ull << 20)) {
                    stream.seek(static_cast<std::int32_t>(level.offset - sizeof(header)));
                    std::vector<std::uint8_t> data(static_cast<std::size_t>(level.size));
                    if (stream.read(data.data(), static_cast<std::uint32_t>(data.size()))) {
                        auto out = std::make_shared<Analysis::AlphaMap>();
                        if (Analysis::DecodeDdsAlpha(level, data.data(), data.size(), *out)) {
                            map = std::move(out);
                        }
                    }
                }
            }
            if (GetSettings().debug.load(std::memory_order_relaxed)) {
                if (map) {
                    SKSE::log::info("texture {}: opacity read at {} x {}", a_path, map->w, map->h);
                } else {
                    SKSE::log::info("texture {}: no opacity read ({})", a_path, stream.good() ? "format not handled" : "file not found");
                }
            }
            std::lock_guard lock(g_alphaLock);
            g_alphaCache.emplace_back(a_path, map);
            if (g_alphaCache.size() > 8) {
                g_alphaCache.pop_front();
            }
            return map;
        }

        void Analyse(Model& a_model)
        {
            const auto t0 = std::chrono::steady_clock::now();
            Analysis::Params params;
            params.segments = static_cast<std::uint32_t>(std::clamp(GetSettings().segments.load(std::memory_order_relaxed), 1, 12));
            params.segmentMin = Analysis::SegmentMinFor(params.segments);
            params.grown = a_model.grown;
            params.subdivide = GetSettings().cutCards.load(std::memory_order_relaxed) ? 1 : 0;
            params.strands = std::clamp(GetSettings().strands.load(std::memory_order_relaxed), 1, 8);
            a_model.result = Analysis::Analyse(a_model.sources, params);
            a_model.sources.clear();
            a_model.sources.shrink_to_fit();

            // where big cards were cut, the unit gets the new triangle list and its own vertex data
            std::uint32_t addedVertices = 0;
            for (std::uint32_t u = 0; u < a_model.units.size() && u < a_model.result.newIdx.size(); ++u) {
                if (a_model.result.newIdx[u].empty()) {
                    continue;
                }
                auto& unit = a_model.units[u];
                unit.indices = std::move(a_model.result.newIdx[u]);
                unit.added = std::move(a_model.result.addedVerts[u]);
                addedVertices += static_cast<std::uint32_t>(unit.added.size());
                if (!BuildVertices(unit)) {
                    unit.vertices.clear();
                    unit.vbFailed = true;
                    SKSE::log::warn("model {}: the vertices of a cut card could not be made", a_model.path);
                }
            }

            const auto& res = a_model.result;
            // UpdateRest consumes the entire triangle map. Reject a partial split
            // before any shape is hidden or handed to the renderer.
            if (res.pieceOfTri.size() != a_model.units.size()) {
                a_model.state.store(Model::State::kEmpty, std::memory_order_release);
                return;
            }
            for (std::size_t u = 0; u < a_model.units.size(); ++u) {
                const auto& unit = a_model.units[u];
                if (unit.vbFailed || res.pieceOfTri[u].size() * 3 != unit.indices.size() || unit.indices.size() / 3 > 65535 ||
                    std::ranges::any_of(unit.indices, [&](auto i) { return i >= unit.vertexCount + unit.added.size(); })) {
                    SKSE::log::warn("Skipping {}: inconsistent split geometry", a_model.path);
                    a_model.state.store(Model::State::kEmpty, std::memory_order_release);
                    return;
                }
            }
            a_model.pieceShapes.resize(res.pieces.size());
            a_model.topOf.resize(res.pieces.size());
            a_model.familySize.resize(res.pieces.size());
            for (std::uint32_t i = 0; i < res.pieces.size(); ++i) {  // parents come first
                const auto parent = res.pieces[i].parent;
                if (parent >= 0 && static_cast<std::uint32_t>(parent) >= i) {
                    a_model.state.store(Model::State::kEmpty, std::memory_order_release);
                    return;
                }
                a_model.topOf[i] = parent >= 0 ? a_model.topOf[parent] : i;
                ++a_model.familySize[a_model.topOf[i]];
            }
            for (std::uint32_t u = 0; u < a_model.units.size() && u < res.pieceOfTri.size(); ++u) {
                const auto& unit = a_model.units[u];
                const auto& map = res.pieceOfTri[u];
                const auto* shared = u < res.sharedOfTri.size() && !res.sharedOfTri[u].empty() ? &res.sharedOfTri[u] : nullptr;
                auto        add = [&](std::int32_t a_piece, std::size_t t) {
                    auto& list = a_model.pieceShapes[a_piece];
                    auto  ps = std::ranges::find_if(list, [&](const PieceShape& a) { return a.shape == unit.shape; });
                    if (ps == list.end()) {
                        list.emplace_back();
                        ps = list.end() - 1;
                        ps->shape = unit.shape;
                    }
                    auto ub = std::ranges::find_if(ps->units, [&](const auto& a) { return a.first == u; });
                    if (ub == ps->units.end()) {
                        ps->units.emplace_back(u, std::make_unique<Buffer>());
                        ub = ps->units.end() - 1;
                    }
                    ub->second->idx.insert(ub->second->idx.end(), unit.indices.begin() + t * 3, unit.indices.begin() + t * 3 + 3);
                    ++ps->triangles;
                };
                for (std::size_t t = 0; t < map.size() && t * 3 + 2 < unit.indices.size(); ++t) {
                    const auto piece = map[t];
                    if (piece < 0 || static_cast<std::size_t>(piece) >= a_model.pieceShapes.size()) {
                        continue;
                    }
                    add(piece, t);
                    // where a limb joins the limb it grows from, the joint is drawn with both, so no gap opens
                    // (the joint with the trunk stays in what the shape itself draws: see UpdateRest)
                    const auto parent = res.pieces[piece].parent;
                    if (shared && t < shared->size() && (*shared)[t] && parent >= 0 && static_cast<std::size_t>(parent) < a_model.pieceShapes.size()) {
                        add(parent, t);
                    }
                }
            }
            Vec   centre;
            float count = 0.0f;
            for (const auto& p : res.pieces) {
                if (p.parent < 0) {
                    centre += Vec(p.treeBoundCenter.x, p.treeBoundCenter.y, p.treeBoundCenter.z);
                    count += 1.0f;
                }
            }
            if (count > 0.0f) {
                centre /= count;
            }
            float radius = 0.0f;
            for (const auto& p : res.pieces) {
                if (p.parent < 0) {
                    const Vec c(p.treeBoundCenter.x, p.treeBoundCenter.y, p.treeBoundCenter.z);
                    radius = std::max(radius, c.GetDistance(centre) + p.treeBoundRadius);
                }
            }
            a_model.boundCenter = centre;
            a_model.boundRadius = radius;
            // A flower is a handful of short stalks: a body covers all of it, so every stalk is pushed as far as it
            // may go. Plants with long pieces (65 and longer on average) are not counted as small, and neither is
            // anything taller than a low shrub: a young tree or a thicket is made of short pieces too, but a body
            // touches only a few of them.
            if (count > 0.0f) {
                float sum = 0.0f;
                for (const auto& p : res.pieces) {
                    sum += p.parent < 0 ? p.length : 0.0f;
                }
                const float low = std::clamp((130.0f - (res.zmax - res.zmin)) / 30.0f, 0.0f, 1.0f);  // flower 60-100, sapling 120+
                a_model.smallPlant = std::clamp((65.0f - sum / count) / 8.0f, 0.0f, 1.0f) * low;  // flower 38, clover 55, fern 66+
            }
            // A young tree stands on a trunk as thin as a branch (radius 1 to 4; a grown tree 10 and up): pushing through
            // its lower branches shakes all of it, the crown above the body too.
            a_model.thinTrunk = a_model.grown && !res.hanging && res.coreRadius > 0.0f ? std::clamp((7.0f - res.coreRadius) / 4.0f, 0.0f, 1.0f) : 0.0f;

            const float ms = std::chrono::duration<float, std::milli>(std::chrono::steady_clock::now() - t0).count();
            if (GetSettings().debug.load(std::memory_order_relaxed)) {
                std::uint32_t top = 0;
                for (const auto& p : res.pieces) {
                    top += p.parent < 0 ? 1 : 0;
                }
                SKSE::log::info("model {}: {} tris, {} islands, {} rigid tris, {} pieces + {} sub-pieces ({} strand segments, {} hinged on the model's surface, {} cards cut with {} new vertices, {} cards parted along {} gaps between their strands, {} unfolded, {} re-hung, {} lying on the ground), {} tris can move{}{} ({:.1f} ms)",
                    a_model.path, res.triangles, res.islands, res.rigidTris, top, res.pieces.size() - top, res.segments, res.hinged, res.split, addedVertices, res.partedCards, res.partings, res.unfolded, res.rehung, res.groundFlat, res.pieceTris,
                    res.hanging ? ", hanging" : "", (a_model.smallPlant > 0.0f ? fmt::format(", small plant {:.2f}", a_model.smallPlant) : std::string()) +
                        (a_model.thinTrunk > 0.0f ? fmt::format(", thin trunk {:.2f}", a_model.thinTrunk) : std::string()) +
                        (res.looseLimbs > 0 ? fmt::format(", {} loose limb(s) stiffened by their thickness", res.looseLimbs) : std::string()),
                    ms);
            }
            a_model.state.store(res.pieces.empty() ? Model::State::kEmpty : Model::State::kReady, std::memory_order_release);
        }

        void WorkerMain()
        {
            SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
            for (;;) {
                std::shared_ptr<Model> job;
                {
                    std::unique_lock lock(g_queueLock);
                    g_queueSignal.wait(lock, [] { return !g_queue.empty(); });
                    job = std::move(g_queue.front());
                    g_queue.pop_front();
                }
                try {
                    Analyse(*job);
                } catch (...) {
                    job->state.store(Model::State::kEmpty, std::memory_order_release);
                }
                // The main thread forgets a model only minutes after it was last used, long after this.
                job.reset();
                g_pending.fetch_sub(1, std::memory_order_relaxed);
            }
        }

        void Queue(std::shared_ptr<Model> a_model)
        {
            g_pending.fetch_add(1, std::memory_order_relaxed);
            {
                std::lock_guard lock(g_queueLock);
                g_queue.push_back(std::move(a_model));
                if (!g_workerStarted) {
                    g_workerStarted = true;
                    std::thread(WorkerMain).detach();
                }
            }
            g_queueSignal.notify_one();
        }

        const void* IdentityOf(RE::BSTriShape* a_shape)
        {
            auto& rd = a_shape->GetGeometryRuntimeData();
            if (rd.skinInstance) {
                return rd.skinInstance->skinPartition.get();
            }
            return rd.rendererData;
        }

        // Copies one draw unit out of the engine's vertex and index data. False: leave the shape alone.
        bool ReadUnit(Model& a_model, std::uint32_t a_shape, std::uint32_t a_partition, RE::BSGraphics::TriShape* a_data,
            RE::BSGraphics::VertexDesc a_desc, std::uint32_t a_vertexCount, const std::uint16_t* a_indices, std::uint32_t a_triangles,
            const RE::NiTransform& a_toRoot, bool a_card, bool a_wind, const std::string& a_texture)
        {
            const std::uint32_t stride = a_desc.GetSize();
            if (!a_data || !a_data->rawVertexData || !a_data->vertexBuffer || !a_indices || a_triangles == 0 || a_vertexCount == 0 ||
                a_vertexCount > 65535 || stride < 16 || !a_desc.HasFlag(RE::BSGraphics::Vertex::VF_VERTEX)) {
                return false;
            }
            Unit unit;
            unit.shape = a_shape;
            unit.partition = a_partition;
            unit.vertexCount = a_vertexCount;
            unit.data = a_data;
            unit.indices.assign(a_indices, a_indices + static_cast<std::size_t>(a_triangles) * 3);
            for (const auto i : unit.indices) {
                if (i >= a_vertexCount) {
                    return false;
                }
            }
            Analysis::Source src;
            src.card = a_card;
            {
                std::vector<Field> fields;
                src.canSplit = LayoutOf(a_desc, fields);
            }
            src.idx = unit.indices;
            src.pos.resize(a_vertexCount);
            const std::uint8_t* raw = a_data->rawVertexData;
            for (std::uint32_t v = 0; v < a_vertexCount; ++v) {
                float xyz[3];
                std::memcpy(xyz, raw + static_cast<std::size_t>(v) * stride, sizeof(xyz));
                const Vec p = a_toRoot * Vec(xyz[0], xyz[1], xyz[2]);
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
                    return false;
                }
                src.pos[v] = { p.x, p.y, p.z };
            }
            if (a_wind && a_desc.HasFlag(RE::BSGraphics::Vertex::VF_COLORS)) {
                const std::uint32_t off = a_desc.GetAttributeOffset(RE::BSGraphics::Vertex::VA_COLOR);
                if (off + 4 <= stride) {
                    src.wind.resize(a_vertexCount);
                    for (std::uint32_t v = 0; v < a_vertexCount; ++v) {
                        src.wind[v] = static_cast<float>(raw[static_cast<std::size_t>(v) * stride + off + 3]) / 255.0f;
                    }
                }
            }
            // where on its texture every vertex is, and how to read that texture (it is read only if a card of this
            // unit could be parted, on the worker thread)
            if (!a_texture.empty() && a_desc.HasFlag(RE::BSGraphics::Vertex::VF_UV)) {
                const std::uint32_t off = a_desc.GetAttributeOffset(RE::BSGraphics::Vertex::VA_TEXCOORD0);
                if (off + 4 <= stride) {
                    src.uv.resize(static_cast<std::size_t>(a_vertexCount) * 2);
                    for (std::uint32_t v = 0; v < a_vertexCount; ++v) {
                        std::uint16_t half[2];
                        std::memcpy(half, raw + static_cast<std::size_t>(v) * stride + off, sizeof(half));
                        src.uv[static_cast<std::size_t>(v) * 2] = HalfToFloat(half[0]);
                        src.uv[static_cast<std::size_t>(v) * 2 + 1] = HalfToFloat(half[1]);
                    }
                    src.alpha = [path = a_texture] { return LoadAlpha(path); };
                }
            }
            a_model.units.push_back(std::move(unit));
            a_model.sources.push_back(std::move(src));
            return true;
        }

        bool ReadModel(RE::NiAVObject* a_root, const std::vector<RE::BSTriShape*>& a_shapes, Model& a_model)
        {
            const RE::NiTransform invRoot = Inverse(a_root->world);
            std::uint32_t         triangles = 0;
            const bool            strands = GetSettings().strands.load(std::memory_order_relaxed) > 1;
            for (std::uint32_t si = 0; si < a_shapes.size(); ++si) {
                auto* geom = a_shapes[si];
                auto& rd = geom->GetGeometryRuntimeData();
                auto& td = geom->GetTrishapeRuntimeData();
                ShapeInfo info;
                info.firstUnit = static_cast<std::uint32_t>(a_model.units.size());
                info.identity = IdentityOf(geom);
                info.skinned = rd.skinInstance != nullptr;

                auto*      lighting = netimmerse_cast<RE::BSLightingShaderProperty*>(rd.shaderProperty.get());
                const bool wind = lighting && lighting->flags.any(RE::BSShaderProperty::EShaderPropertyFlag::kTreeAnim);
                const bool card = rd.alphaProperty && (rd.alphaProperty->GetAlphaTesting() || rd.alphaProperty->GetAlphaBlending());
                // a card's texture, for parting the card between its roots or vines
                std::string texture;
                if (strands && card && lighting && lighting->material && lighting->material->GetType() == RE::BSShaderMaterial::Type::kLighting) {
                    auto* material = static_cast<RE::BSLightingShaderMaterialBase*>(lighting->material);
                    if (material->textureSet) {
                        texture = TexturePath(material->textureSet->GetTexturePath(RE::BSTextureSet::Texture::kDiffuse));
                    }
                }
                if (lighting && info.identity && geom->parent) {
                    if (info.skinned) {
                        auto* skin = rd.skinInstance.get();
                        auto* part = skin->skinPartition.get();
                        auto* data = skin->skinData.get();
                        auto* rootParent = skin->rootParent ? skin->rootParent : static_cast<RE::NiAVObject*>(geom->parent);
                        if (part && part->partitions.data() && data && rootParent && skin->bones && skin->boneWorldTransforms && part->numPartitions >= 1 &&
                            part->numPartitions <= 8) {
                            const RE::NiTransform toRoot = invRoot * rootParent->world * Inverse(data->rootParentToSkin);
                            bool                  ok = true;
                            for (std::uint32_t p = 0; p < part->numPartitions && ok; ++p) {
                                auto&       pp = part->partitions[p];
                                const auto* indices = pp.buffData && pp.buffData->rawIndexData ? pp.buffData->rawIndexData : pp.triList;
                                if (pp.triangles == 0) {
                                    continue;
                                }
                                ok = ReadUnit(a_model, si, p, pp.buffData, pp.vertexDesc, part->vertexCount, indices, pp.triangles, toRoot,
                                    card, wind, texture);
                                triangles += pp.triangles;
                            }
                            if (!ok) {  // all or nothing for a shape
                                a_model.units.resize(info.firstUnit);
                                a_model.sources.resize(info.firstUnit);
                            }
                        }
                    } else if (rd.rendererData) {
                        const RE::NiTransform toRoot = invRoot * geom->world;
                        ReadUnit(a_model, si, 0, rd.rendererData, rd.rendererData->vertexDesc, td.vertexCount, rd.rendererData->rawIndexData,
                            td.triangleCount, toRoot, card, wind, texture);
                        triangles += td.triangleCount;
                    }
                }
                info.unitCount = static_cast<std::uint32_t>(a_model.units.size()) - info.firstUnit;
                a_model.shapes.push_back(info);
            }
            if (a_model.units.empty() || triangles > kMaxTriangles) {
                return false;
            }
            // The model's buffers are shared by every placed copy. Hold them while the model is remembered, so the
            // buffers our index lists refer to, and the pointers that identify the model, stay valid.
            for (std::uint32_t si = 0; si < a_shapes.size(); ++si) {
                if (a_model.shapes[si].unitCount == 0) {
                    continue;
                }
                auto& rd = a_shapes[si]->GetGeometryRuntimeData();
                if (rd.skinInstance) {
                    a_model.keep.emplace_back(rd.skinInstance->skinPartition.get());
                } else {
                    RE::NiPointer<RE::NiObject> copy(a_shapes[si]->Clone());
                    auto*                       shape = copy ? copy->AsTriShape() : nullptr;
                    if (!shape || shape == a_shapes[si] || shape->GetGeometryRuntimeData().rendererData != rd.rendererData) {
                        a_model.keep.clear();
                        return false;
                    }
                    auto& krd = shape->GetGeometryRuntimeData();
                    krd.alphaProperty.reset();  // no material: it must not hold textures
                    krd.shaderProperty.reset();
                    a_model.keep.push_back(std::move(copy));
                }
            }
            return true;
        }

        void Retire(std::unique_ptr<Buffer>& a_buffer)
        {
            if (a_buffer) {
                g_retiredBuffers.emplace_back(g_frame, std::move(a_buffer));
            }
        }

        void Retire(std::unique_ptr<FakePartition>& a_partition)
        {
            if (a_partition) {
                g_retiredPartitions.emplace_back(g_frame, std::move(a_partition));
            }
        }

        void SetPartition(RE::NiSkinInstance* a_skin, RE::NiSkinPartition* a_partition)
        {
            // raw on purpose: the reference the skin instance holds on its real partition stays where it is
            std::memcpy(static_cast<void*>(&a_skin->skinPartition), &a_partition, sizeof(a_partition));
        }

        void RestoreShape(ShapeInst& a_shape)
        {
            if (!a_shape.geom) {
                return;
            }
            if (a_shape.swapped) {
                auto& rd = a_shape.geom->GetGeometryRuntimeData();
                if (a_shape.origPartition) {
                    if (rd.skinInstance && a_shape.restPartition && rd.skinInstance->skinPartition.get() == a_shape.restPartition->Get()) {
                        SetPartition(rd.skinInstance.get(), a_shape.origPartition);
                    }
                } else if (a_shape.origData) {
                    if (!a_shape.rest.empty() && a_shape.rest[0] && rd.rendererData == &a_shape.rest[0]->ts) {
                        rd.rendererData = a_shape.origData;
                        a_shape.geom->GetTrishapeRuntimeData().triangleCount = a_shape.origTriangles;
                        a_shape.geom->GetTrishapeRuntimeData().vertexCount = a_shape.origVertices;
                    }
                }
                a_shape.swapped = false;
            }
            if (a_shape.hidden) {
                a_shape.geom->SetAppCulled(false);
                a_shape.hidden = false;
            }
            for (auto& b : a_shape.rest) {
                Retire(b);
            }
            a_shape.rest.clear();
            Retire(a_shape.restPartition);
            a_shape.origData = nullptr;
            a_shape.origPartition = nullptr;
        }
    }

    Model::~Model()
    {
        for (auto& unit : units) {
            if (unit.vb) {
                unit.vb->Release();  // buffers still drawing from it hold their own reference
                unit.vb = nullptr;
            }
        }
    }

    Buffer::~Buffer()
    {
        if (ib) {
            ib->Release();
        }
        if (vb) {
            vb->Release();
        }
    }

    bool Buffer::Make(Unit& a_unit)
    {
        if (ib) {
            return true;
        }
        auto* device = RE::BSGraphics::Renderer::GetDevice();
        if (!device || idx.empty() || !a_unit.data) {
            return false;
        }
        // a unit with cut cards draws from its own vertex data: its triangle list refers to the added vertices
        if (!a_unit.added.empty() && !MakeVertexBuffer(a_unit)) {
            return false;
        }
        REX::W32::D3D11_BUFFER_DESC desc{};
        desc.byteWidth = static_cast<std::uint32_t>(idx.size() * sizeof(std::uint16_t));
        desc.usage = REX::W32::D3D11_USAGE_IMMUTABLE;
        desc.bindFlags = REX::W32::D3D11_BIND_INDEX_BUFFER;
        REX::W32::D3D11_SUBRESOURCE_DATA init{};
        init.sysMem = idx.data();
        if (device->CreateBuffer(&desc, &init, &ib) < 0 || !ib) {
            ib = nullptr;
            return false;
        }
        if (a_unit.vb) {
            a_unit.vb->AddRef();
            vb = a_unit.vb;
        }
        ts.vertexBuffer = a_unit.vb ? a_unit.vb : a_unit.data->vertexBuffer;
        ts.indexBuffer = ib;
        ts.vertexDesc = a_unit.data->vertexDesc;
        ts.refCount = kPinned;
        ts.rawVertexData = a_unit.vb ? a_unit.vertices.data() : a_unit.data->rawVertexData;
        ts.rawIndexData = idx.data();
        return true;
    }

    void FakePartition::Finish(RE::NiSkinPartition* a_original)
    {
        static_assert(offsetof(RE::NiSkinPartition, numPartitions) == 0x10);
        static_assert(offsetof(RE::NiSkinPartition, partitions) == 0x18);
        std::memcpy(header, static_cast<const void*>(a_original), sizeof(header));  // vtable, vertex count
        const std::uint32_t refs = kPinned;
        std::memcpy(header + 0x08, &refs, sizeof(refs));
        const auto count = static_cast<std::uint32_t>(parts.size());
        std::memcpy(header + 0x10, &count, sizeof(count));
        const auto* first = parts.data();
        std::memcpy(header + 0x18, &first, sizeof(first));
    }

    void CollectShapes(RE::NiAVObject* a_root, std::vector<RE::BSTriShape*>& a_out, RE::NiSwitchNode*& a_switch)
    {
        if (!a_root || a_root->GetAppCulled()) {
            return;
        }
        if (a_root->AsGeometry()) {
            auto* shape = a_root->AsTriShape();
            if (shape && !a_root->AsDynamicTriShape() && a_root->name != kCloneName) {
                if (const auto* rtti = a_root->GetRTTI(); rtti && rtti->GetName() && std::strcmp(rtti->GetName(), "BSTriShape") == 0) {
                    a_out.push_back(shape);
                }
            }
            return;
        }
        if (auto* node = a_root->AsNode()) {
            auto& children = node->GetChildren();
            if (auto* sw = node->AsSwitchNode()) {
                if (!a_switch) {
                    a_switch = sw;
                }
                const auto index = SwitchIndex(sw);
                const auto active = static_cast<std::uint16_t>(std::clamp(index, 0, 0xFFFF));
                if (index >= 0 && active < children.size() && children[active]) {
                    CollectShapes(children[active].get(), a_out, a_switch);
                }
                return;
            }
            for (auto& child : children) {
                if (child) {
                    CollectShapes(child.get(), a_out, a_switch);
                }
            }
        }
    }

    std::shared_ptr<Model> FindModel(RE::NiAVObject* a_root, const std::vector<RE::BSTriShape*>& a_shapes, const std::string& a_path, bool a_grown)
    {
        if (!a_root || a_shapes.empty() || a_shapes.size() > 64) {
            return nullptr;
        }
        std::vector<const void*> key;
        key.reserve(a_shapes.size());
        for (auto* s : a_shapes) {
            key.push_back(IdentityOf(s));
        }
        if (const auto it = g_models.find(key); it != g_models.end()) {
            it->second->lastUsedFrame = g_frame;
            return it->second;
        }
        auto model = std::make_shared<Model>();
        model->path = a_path;
        model->grown = a_grown;
        model->lastUsedFrame = g_frame;
        if (!ReadModel(a_root, a_shapes, *model)) {
            return nullptr;  // not remembered: its buffers are not kept, so its pointers may be reused
        }
        Queue(model);
        g_models.emplace(std::move(key), model);
        return model;
    }

    // A reference can keep the same root while a child or its buffers are replaced.
    // Never install a cached split on a replacement, or attach to an old parent.
    bool ShapesCurrent(const Model& a_model, const std::vector<ShapeInst>& a_shapes)
    {
        if (a_shapes.size() != a_model.shapes.size()) {
            return false;
        }
        for (std::size_t i = 0; i < a_shapes.size(); ++i) {
            const auto& info = a_model.shapes[i];
            const auto& shape = a_shapes[i];
            if (!info.unitCount) {
                continue;
            }
            if (!shape.geom || !shape.parent || shape.geom->parent != shape.parent.get()) {
                return false;
            }
            const auto& rd = shape.geom->GetGeometryRuntimeData();
            if (info.skinned != (rd.skinInstance != nullptr)) {
                return false;
            }
            const void* expected = info.identity;
            if (shape.swapped) {
                if (info.skinned) {
                    expected = shape.restPartition ? shape.restPartition->Get() : nullptr;
                } else {
                    expected = !shape.rest.empty() && shape.rest[0] ? &shape.rest[0]->ts : nullptr;
                }
            }
            if (!expected || IdentityOf(shape.geom.get()) != expected) {
                return false;
            }
        }
        return true;
    }

    void UpdateRest(Model& a_model, std::vector<ShapeInst>& a_shapes, const std::vector<std::uint8_t>& a_active)
    {
        for (std::uint32_t si = 0; si < a_shapes.size() && si < a_model.shapes.size(); ++si) {
            auto&       shape = a_shapes[si];
            const auto& info = a_model.shapes[si];
            shape.splitReady = false;
            if (info.unitCount == 0 || !shape.geom) {
                continue;
            }
            // what is left for the shape itself to draw
            std::vector<std::unique_ptr<Buffer>> rest(info.unitCount);
            bool                                 anyActive = false;
            std::uint32_t                        restTriangles = 0;
            for (std::uint32_t k = 0; k < info.unitCount; ++k) {
                const auto  u = info.firstUnit + k;
                const auto& unit = a_model.units[u];
                const auto& map = a_model.result.pieceOfTri[u];
                const auto& sharedAll = a_model.result.sharedOfTri;
                const auto* shared = u < sharedAll.size() && !sharedAll[u].empty() ? &sharedAll[u] : nullptr;
                rest[k] = std::make_unique<Buffer>();
                auto& idx = rest[k]->idx;
                idx.reserve(unit.indices.size());
                for (std::size_t t = 0; t < map.size(); ++t) {
                    const auto piece = map[t];
                    const bool active = piece >= 0 && static_cast<std::size_t>(piece) < a_active.size() && a_active[piece];
                    anyActive = anyActive || active;
                    // the joint of a limb with the trunk stays where it is while the limb moves
                    if (!active || (shared && t < shared->size() && (*shared)[t] && a_model.result.pieces[piece].parent < 0)) {
                        idx.insert(idx.end(), unit.indices.begin() + t * 3, unit.indices.begin() + t * 3 + 3);
                    }
                }
                restTriangles += static_cast<std::uint32_t>(idx.size() / 3);
            }
            if (!anyActive) {
                RestoreShape(shape);
                continue;
            }
            auto& rd = shape.geom->GetGeometryRuntimeData();
            auto& td = shape.geom->GetTrishapeRuntimeData();
            bool  ok = true;
            for (std::uint32_t k = 0; k < info.unitCount; ++k) {
                if (!rest[k]->idx.empty()) {
                    ok = ok && rest[k]->Make(a_model.units[info.firstUnit + k]);
                }
            }
            if (!ok) {
                continue;  // keep what it draws now
            }
            const bool hide = restTriangles == 0;
            if (info.skinned) {
                auto* skin = rd.skinInstance.get();
                if (!skin) {
                    continue;
                }
                if (!shape.swapped) {
                    shape.origPartition = skin->skinPartition.get();
                }
                if (hide) {
                    if (shape.swapped) {
                        SetPartition(skin, shape.origPartition);
                        shape.swapped = false;
                    }
                    Retire(shape.restPartition);
                } else {
                    auto fake = std::make_unique<FakePartition>();
                    for (std::uint32_t k = 0; k < info.unitCount; ++k) {
                        if (rest[k]->idx.empty()) {
                            continue;
                        }
                        auto part = shape.origPartition->partitions[a_model.units[info.firstUnit + k].partition];
                        part.triangles = static_cast<std::uint16_t>(rest[k]->idx.size() / 3);
                        part.triList = rest[k]->idx.data();
                        part.buffData = &rest[k]->ts;
                        fake->parts.push_back(part);
                    }
                    fake->Finish(shape.origPartition);
                    SetPartition(skin, fake->Get());
                    shape.swapped = true;
                    Retire(shape.restPartition);
                    shape.restPartition = std::move(fake);
                }
            } else if (hide) {
                if (shape.swapped) {
                    rd.rendererData = shape.origData;
                    td.triangleCount = shape.origTriangles;
                    td.vertexCount = shape.origVertices;
                    shape.swapped = false;
                }
            } else {
                if (!shape.swapped) {
                    shape.origData = rd.rendererData;
                    shape.origTriangles = td.triangleCount;
                    shape.origVertices = td.vertexCount;
                }
                const auto& unit = a_model.units[info.firstUnit];
                rd.rendererData = &rest[0]->ts;
                td.triangleCount = static_cast<std::uint16_t>(restTriangles);
                td.vertexCount = static_cast<std::uint16_t>(unit.vertexCount + unit.added.size());
                shape.swapped = true;
            }
            if (hide != shape.hidden) {
                shape.geom->SetAppCulled(hide);
                shape.hidden = hide;
            }
            for (auto& b : shape.rest) {
                Retire(b);
            }
            shape.rest = std::move(rest);
            shape.splitReady = true;
        }
    }

    void RestoreAll(std::vector<ShapeInst>& a_shapes)
    {
        for (auto& s : a_shapes) {
            RestoreShape(s);
        }
    }

    // A light lights only the shapes that carry it on their own list, and the game fills that list when a
    // reference's 3D is attached, so a copy made later has none (a piece went dark beside a lantern while it bent).
    // The copy's list follows the list of the shape it stands in for. No game function: the lights do not learn of
    // the copy, so it holds a reference on each one, which keeps the pointers in its list alive until the next
    // sync. Not in VR: the list's place there is not known. Returns the number of lights when the list changed.
    static std::uint32_t SyncLights(Clone& a_clone, RE::BSTriShape* a_source)
    {
        if (REL::Module::IsVR() || !a_clone.geom || !a_source) {
            return 0;
        }
        auto* from = netimmerse_cast<RE::BSLightingShaderProperty*>(a_source->GetGeometryRuntimeData().shaderProperty.get());
        auto* to = netimmerse_cast<RE::BSLightingShaderProperty*>(a_clone.geom->GetGeometryRuntimeData().shaderProperty.get());
        if (!from || !to || from == to || !from->lightData || !to->lightData || from->lightData == to->lightData) {
            return 0;
        }
        auto&      src = from->lightData->lights;
        auto&      dst = to->lightData->lights;
        const auto count = src.size();
        if (count > 64) {
            return 0;
        }
        bool same = dst.size() == count && a_clone.lights.size() == count;
        for (std::uint32_t i = 0; same && i < count; ++i) {
            same = src[i] == dst[i];
        }
        if (same) {
            return 0;
        }
        std::vector<RE::NiPointer<RE::BSLight>> held;
        held.reserve(count);
        dst.clear();
        for (std::uint32_t i = 0; i < count; ++i) {
            if (src[i]) {
                held.emplace_back(src[i]);
                dst.push_back(src[i]);
            }
        }
        to->lightData->lightListFence = from->lightData->lightListFence;
        to->lightData->activeLightMask = from->lightData->activeLightMask;
        to->lightData->lightListChanged = true;
        a_clone.lights.swap(held);  // the old references go last
        return static_cast<std::uint32_t>(a_clone.lights.size());
    }

    static void DropLights(Clone& a_clone)
    {
        if (a_clone.lights.empty()) {
            return;
        }
        if (a_clone.geom) {
            auto* to = netimmerse_cast<RE::BSLightingShaderProperty*>(a_clone.geom->GetGeometryRuntimeData().shaderProperty.get());
            if (to && to->lightData) {
                to->lightData->lights.clear();
                to->lightData->lightListChanged = true;
            }
        }
        a_clone.lights.clear();
    }

    bool MakeClones(Model& a_model, std::vector<ShapeInst>& a_shapes, std::uint32_t a_piece, std::vector<Clone>& a_out)
    {
        if (a_piece >= a_model.pieceShapes.size()) {
            return false;
        }
        const bool debug = GetSettings().debug.load(std::memory_order_relaxed);
        for (auto& ps : a_model.pieceShapes[a_piece]) {
            if (ps.shape >= a_shapes.size() || ps.units.empty()) {
                continue;
            }
            auto& shape = a_shapes[ps.shape];
            auto* source = shape.geom.get();
            if (!source || !shape.parent || !shape.splitReady) {
                continue;
            }
            bool ok = true;
            for (auto& [u, buffer] : ps.units) {
                ok = ok && buffer->Make(a_model.units[u]);
            }
            if (!ok) {
                continue;
            }
            const bool skinned = a_model.shapes[ps.shape].skinned;
            auto&      srd = source->GetGeometryRuntimeData();
            if (skinned && (!shape.origPartition || !srd.skinInstance)) {
                continue;  // UpdateRest has to run first
            }

            // A static shape is copied while it points at the piece's record, so the copy takes its reference on
            // our record and never touches the count of the model's own.
            auto&      std_ = source->GetTrishapeRuntimeData();
            auto*      savedData = srd.rendererData;
            const auto savedTriangles = std_.triangleCount;
            const auto savedVertices = std_.vertexCount;
            if (!skinned) {
                const auto& unit = a_model.units[ps.units[0].first];
                srd.rendererData = &ps.units[0].second->ts;
                std_.triangleCount = static_cast<std::uint16_t>(ps.units[0].second->idx.size() / 3);
                std_.vertexCount = static_cast<std::uint16_t>(unit.vertexCount + unit.added.size());
            }
            RE::NiPointer<RE::NiObject> object(source->Clone());
            if (!skinned) {
                srd.rendererData = savedData;
                std_.triangleCount = savedTriangles;
                std_.vertexCount = savedVertices;
            }
            auto* clone = object ? object->AsTriShape() : nullptr;
            if (!clone || clone == source) {
                continue;
            }
            auto& crd = clone->GetGeometryRuntimeData();
            auto& ctd = clone->GetTrishapeRuntimeData();
            Clone out;
            out.shape = ps.shape;
            if (skinned) {
                auto*      srcSkin = srd.skinInstance.get();
                auto*      data = srcSkin->skinData.get();
                const auto bones = data ? data->GetBoneCount() : 0;
                if (!srcSkin->bones || bones == 0 || bones > 1024) {
                    continue;
                }
                // The piece needs a skin instance of its own, whose bone list we can point at our stand-ins.
                auto usable = [&](RE::NiSkinInstance* a) {
                    return a && a != srcSkin && a->bones && a->boneWorldTransforms && a->boneWorldTransforms != srcSkin->boneWorldTransforms;
                };
                auto*       skin = crd.skinInstance.get();
                const char* how = "came with the clone";
                const char* cloned = !skin ? "none" : (skin == srcSkin ? "the plant's" : (usable(skin) ? "own" : "own, incomplete"));
                const char* copied = "not tried";
                if (!usable(skin)) {
                    RE::NiPointer<RE::NiObject> made(srcSkin->Clone());
                    auto*                       copy = made ? netimmerse_cast<RE::NiSkinInstance*>(made.get()) : nullptr;
                    copied = !made ? "none" : (made.get() == srcSkin ? "the plant's" : (!copy ? "another type" : (usable(copy) ? "own" : "own, incomplete")));
                    if (usable(copy)) {
                        how = "copied from the plant's";
                        crd.skinInstance.reset(copy);
                        skin = copy;
                    } else {
                        how = "built";
                        skin = nullptr;
                        if (auto* own = RE::NiSkinInstance::Create()) {
                            own->skinData = srcSkin->skinData;
                            own->rootParent = srcSkin->rootParent;
                            own->bones = RE::NiAlloc<RE::NiAVObject*>(bones);
                            own->boneWorldTransforms = RE::NiAlloc<const RE::NiTransform*>(bones);
                            for (std::uint32_t k = 0; k < bones; ++k) {
                                own->bones[k] = srcSkin->bones[k];
                                own->boneWorldTransforms[k] = srcSkin->boneWorldTransforms ? srcSkin->boneWorldTransforms[k] : nullptr;
                                if (!own->boneWorldTransforms[k]) {
                                    own->boneWorldTransforms[k] = srcSkin->bones[k] ? &srcSkin->bones[k]->world : &source->world;
                                }
                            }
                            crd.skinInstance.reset(own);
                            skin = own;
                        }
                    }
                }
                if (debug && !a_model.loggedFirstUse) {
                    SKSE::log::info("{}: skin instance of a piece: with the shape clone {}, as a copy {} -> {} ({} bones, {} partitions)", a_model.path,
                        cloned, copied, skin ? how : "none", bones, shape.origPartition->numPartitions);
                }
                if (!skin) {
                    continue;
                }
                if (!ps.partition) {
                    auto fake = std::make_unique<FakePartition>();
                    for (auto& [u, buffer] : ps.units) {
                        auto part = shape.origPartition->partitions[a_model.units[u].partition];
                        part.triangles = static_cast<std::uint16_t>(buffer->idx.size() / 3);
                        part.triList = buffer->idx.data();
                        part.buffData = &buffer->ts;
                        fake->parts.push_back(part);
                    }
                    fake->Finish(shape.origPartition);
                    ps.partition = std::move(fake);
                }
                skin->skinPartition.reset(ps.partition->Get());  // counted: the clone gives it back when it goes
                out.proxies.resize(bones);
                for (std::uint32_t k = 0; k < bones; ++k) {
                    out.proxies[k] = skin->boneWorldTransforms[k] ? *skin->boneWorldTransforms[k] : source->world;
                    skin->boneWorldTransforms[k] = &out.proxies[k];
                }
                ctd.triangleCount = static_cast<std::uint16_t>(ps.units[0].second->idx.size() / 3);
            } else {
                auto& record = ps.units[0].second->ts;
                if (crd.rendererData != &record) {  // the copy did not take the record over: give it ours, counted
                    crd.rendererData = &record;
                    InterlockedIncrement(reinterpret_cast<volatile LONG*>(&record.refCount));
                }
                ctd.triangleCount = static_cast<std::uint16_t>(ps.units[0].second->idx.size() / 3);
            }
            clone->name = kCloneName;
            clone->SetAppCulled(false);
            auto& bound = clone->GetModelData().modelBound;
            bound.radius *= 1.4f;  // room to move without being culled early
            // Reuse holes left by sleeping pieces in the 16-bit child array.
            shape.parent->AttachChild(clone, true);
            if (clone->parent != shape.parent.get()) {
                continue;
            }
            clone->local = source->local;
            clone->world = source->world;
            clone->previousWorld = source->world;
            clone->worldBound = source->worldBound;
            clone->worldBound.radius *= 1.4f;

            out.geom.reset(clone);
            const auto lit = SyncLights(out, source);
            if (debug && lit > 0 && !a_model.loggedLights) {
                a_model.loggedLights = true;
                SKSE::log::info("{}: a piece took over {} light(s) of its shape", a_model.path, lit);
            }
            a_out.push_back(std::move(out));  // the two lists keep their storage when the Clone object moves
            ++g_liveClones;
            if (debug && !a_model.loggedFirstUse) {
                a_model.loggedFirstUse = true;
                SKSE::log::info("first piece drawn for {}: shape {} ({}), {} of {} triangles, parent {} '{}'", a_model.path, ps.shape,
                    skinned ? "skinned" : "static", ps.triangles, a_model.units[ps.units[0].first].indices.size() / 3,
                    shape.parent->GetRTTI() ? shape.parent->GetRTTI()->GetName() : "?", shape.parent->name.c_str());
            }
        }
        return !a_out.empty() && a_out.size() == a_model.pieceShapes[a_piece].size();
    }

    void ReleaseClones(std::vector<Clone>& a_clones, const std::shared_ptr<Model>& a_model)
    {
        for (auto& c : a_clones) {
            if (!c.geom) {
                continue;
            }
            if (!c.proxies.empty()) {
                // something else may keep the clone alive for a while: it must not read our stand-ins
                if (auto* skin = c.geom->GetGeometryRuntimeData().skinInstance.get(); skin && skin->bones && skin->boneWorldTransforms) {
                    for (std::uint32_t b = 0; b < c.proxies.size(); ++b) {
                        if (skin->boneWorldTransforms[b] == &c.proxies[b]) {
                            skin->boneWorldTransforms[b] = skin->bones[b] ? &skin->bones[b]->world : &c.geom->world;
                        }
                    }
                }
            }
            DropLights(c);
            if (c.geom->parent) {
                c.geom->parent->DetachChild(c.geom.get());
            }
            // Held a few seconds (bDelayedRelease) or while something else still holds it: game code that kept a
            // pointer to it for a frame or two then finds it alive, not memory the game has handed to something else.
            const bool hold = GetSettings().delayedRelease.load(std::memory_order_relaxed);
            if (a_model && (hold || c.geom->GetRefCount() > 1)) {
                g_parked.push_back({ std::move(c.geom), a_model, g_frame + (hold ? kRetireFrames : 0u) });  // draws from the model's buffers if drawn
            }
            c.geom.reset();
            if (g_liveClones > 0) {
                --g_liveClones;
            }
        }
        a_clones.clear();
    }

    void MoveClone(Clone& a_clone, const ShapeInst& a_shape, const Affine& a_worldMotion)
    {
        auto* clone = a_clone.geom.get();
        auto* source = a_shape.geom.get();
        if (!clone || !source) {
            return;
        }
        if (!a_clone.proxies.empty()) {
            auto* skin = source->GetGeometryRuntimeData().skinInstance.get();
            if (!skin || !skin->bones || !skin->skinData || skin->skinData->GetBoneCount() != a_clone.proxies.size()) {
                return;
            }
            for (std::uint32_t b = 0; b < a_clone.proxies.size(); ++b) {
                const RE::NiTransform* world = skin->boneWorldTransforms ? skin->boneWorldTransforms[b] : nullptr;
                if (!world && skin->bones[b]) {
                    world = &skin->bones[b]->world;
                }
                if (world) {
                    a_clone.proxies[b] = Apply(a_worldMotion, *world);
                }
            }
            clone->local = source->local;
            clone->world = source->world;
            clone->previousWorld = source->previousWorld;
        } else {
            const RE::NiTransform world = Apply(a_worldMotion, source->world);
            clone->previousWorld = a_clone.hasLast ? a_clone.lastWorld : source->world;
            clone->world = world;
            if (a_shape.parent) {
                const auto& pw = a_shape.parent->world;
                const float inv = pw.scale != 0.0f ? 1.0f / pw.scale : 1.0f;
                clone->local.rotate = pw.rotate.Transpose() * world.rotate;
                clone->local.translate = (pw.rotate.Transpose() * (world.translate - pw.translate)) * inv;
                clone->local.scale = world.scale * inv;
            }
            a_clone.lastWorld = world;
            a_clone.hasLast = true;
        }
        clone->worldBound = source->worldBound;
        clone->worldBound.radius *= 1.4f;
        SyncLights(a_clone, source);
    }

    void EndFrame()
    {
        ++g_frame;
        if ((g_frame & 63u) != 0) {
            return;
        }
        std::erase_if(g_retiredBuffers, [](const auto& a) { return g_frame - a.first > kRetireFrames; });
        std::erase_if(g_retiredPartitions, [](const auto& a) { return g_frame - a.first > kRetireFrames; });
        std::erase_if(g_parked, [](const Parked& a) { return a.geom->GetRefCount() <= 1 && static_cast<std::int32_t>(g_frame - a.until) >= 0; });
        if ((g_frame & 1023u) != 0) {
            return;
        }
        for (auto it = g_models.begin(); it != g_models.end();) {
            auto& model = it->second;
            if (model.use_count() > 1 || model->state.load(std::memory_order_acquire) == Model::State::kPending) {
                model->lastUsedFrame = g_frame;
                ++it;
            } else if (g_frame - model->lastUsedFrame > kModelIdleFrames) {
                it = g_models.erase(it);  // lets go of the model's buffers; read again if a plant of it comes near
            } else {
                ++it;
            }
        }
    }

    void DropHeld()
    {
        std::erase_if(g_parked, [](const Parked& a) { return a.geom->GetRefCount() <= 1; });
    }

    std::uint32_t LiveClones() { return g_liveClones; }
    std::uint32_t ParkedClones() { return static_cast<std::uint32_t>(g_parked.size()); }
    std::uint32_t ModelCount() { return static_cast<std::uint32_t>(g_models.size()); }
    std::uint32_t PendingModels() { return g_pending.load(std::memory_order_relaxed); }
}

// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#include "Foliage.h"

#include "Grass.h"
#include "InteractionRules.h"
#include "Jet.h"
#include "Pieces.h"
#include "Projectiles.h"
#include "Settings.h"

namespace IFol::Foliage
{
    namespace
    {
        using Vec = RE::NiPoint3;
        using Pieces::Affine;

        constexpr float kDegToRad = 0.0174532925f;
        constexpr float kTwoPi = 6.2831853f;
        constexpr float kRescanInterval = 0.25f;
        constexpr float kStatInterval = 5.0f;
        constexpr float kContactGain = 9.0f;
        constexpr float kContactHz = 4.5f;
        constexpr float kSkin = 6.0f;
        constexpr float kExtraReach = 16.0f;
        constexpr float kParentShare = 0.5f;
        constexpr float kPlumb = 0.55f;
        constexpr float kChainAngle = 32.0f;
        constexpr int   kMaxUp = 12;
        constexpr float kWoodRadius = 2.5f;
        constexpr float kLimbReach = 9.0f;
        constexpr float kLooseLimb = 0.75f;
        constexpr float kRestSeconds = 0.75f;
        constexpr float kShake = 0.45f;
        constexpr float kShakeRange = 220.0f;
        constexpr float kKickMax = 9.0f;
        constexpr float kStemLength = 80.0f;
        constexpr float kShakeWake = 1.5f;
        constexpr std::size_t kShakeWakesPerTick = 2;
        constexpr float kDebugRange = 700.0f;
        constexpr std::uint32_t kMaxCapsules = 64;
        constexpr float kBodyKickSpeed = 60.0f;
        constexpr float kBodyKickMax = 1500.0f;
        constexpr float kBodyRestSpeed = 4.0f;
        constexpr float kBodyRestSeconds = 1.0f;
        constexpr float kBodyRewalk = 0.25f;
        constexpr float kBodyMaxJump = 150.0f;
        constexpr std::uint32_t kBodyMaxJoints = 96;
        constexpr std::uint32_t kBodyMaxNodes = 4096;
        constexpr std::uint32_t kBodyMaxDepth = 64;

        constexpr float kWaterMargin = 4.0f;
        constexpr float kWaterSlow = 0.60f;
        constexpr float kWaterDamping = 0.70f;
        constexpr float kWaterContactDamping = 1.1f;
        constexpr float kWakeReach = 70.0f;
        constexpr float kWakeTime = 0.9f;
        constexpr float kWakeGain = 0.45f;
        constexpr float kSwayShare = 0.35f;
        constexpr float kSwayHz = 0.45f;
        constexpr float kSwimSurface = 0.6f;

        constexpr float kAquaticDepth = 8.0f;
        constexpr float kAquaticShare = 0.6f;
        constexpr float kAquaticSeen = 150.0f;
        constexpr float kBuoyancy = 0.45f;

        float Dot(const Vec& a, const Vec& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
        Vec   Cross(const Vec& a, const Vec& b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
        float Len(const Vec& a) { return std::sqrt(Dot(a, a)); }
        float HorizDist(const Vec& a, const Vec& b) { return std::hypot(a.x - b.x, a.y - b.y); }
        Vec   V(const Analysis::V3& a) { return { a.x, a.y, a.z }; }
        Vec   Xf(const Affine& m, const Vec& p) { return m.a * p + m.b; }

        RE::NiMatrix3 AxisAngle(const Vec& a_rotVec)
        {
            RE::NiMatrix3 m;
            const float   angle = Len(a_rotVec);
            if (angle < 1e-7f) {
                return m;
            }
            const Vec   k = a_rotVec / angle;
            const float c = std::cos(angle), s = std::sin(angle), t = 1.0f - c;
            m.entry[0][0] = t * k.x * k.x + c;
            m.entry[0][1] = t * k.x * k.y - s * k.z;
            m.entry[0][2] = t * k.x * k.z + s * k.y;
            m.entry[1][0] = t * k.x * k.y + s * k.z;
            m.entry[1][1] = t * k.y * k.y + c;
            m.entry[1][2] = t * k.y * k.z - s * k.x;
            m.entry[2][0] = t * k.x * k.z - s * k.y;
            m.entry[2][1] = t * k.y * k.z + s * k.x;
            m.entry[2][2] = t * k.z * k.z + c;
            return m;
        }

        Affine PieceMotion(const Analysis::Piece& a_piece, const Vec& a_theta, const Vec& a_pivot)
        {
            Affine     m;
            const Vec& pivot = a_pivot;
            if (a_piece.shear) {
                const Vec   axis = V(a_piece.axis);
                const Vec   u = Cross(a_theta, axis);
                const float uu[3] = { u.x, u.y, u.z };
                const float aa[3] = { axis.x, axis.y, axis.z };
                for (int i = 0; i < 3; ++i) {
                    for (int j = 0; j < 3; ++j) {
                        m.a.entry[i][j] = (i == j ? 1.0f : 0.0f) + uu[i] * aa[j];
                    }
                }
            } else {
                m.a = AxisAngle(a_theta);
            }
            m.b = pivot - m.a * pivot;
            return m;
        }

        Vec ClosestOnSegment(const Vec& a, const Vec& b, const Vec& p)
        {
            const Vec   ab = b - a;
            const float e = Dot(ab, ab);
            if (e < 1e-6f) {
                return a;
            }
            return a + ab * std::clamp(Dot(p - a, ab) / e, 0.0f, 1.0f);
        }

        struct ActorInfo
        {
            Vec   a0;
            Vec   a1;
            float radius{ 0.0f };
            Vec   vel;
            bool  kick{ false };
            float blast{ 0.0f };
            float limit{ 1.0f };
            bool  stream{ false };
            bool  press{ false };
            bool  body{ false };
            Vec   bodyVel;
            float surface{ -RE::NI_INFINITY };
        };

        struct Capsule
        {
            Vec   a0, a1;
            float radius{ 0.0f };
            Vec   vel;
            bool  kick{ false };
            float blast{ 0.0f };
            float limit{ 1.0f };
            bool  stream{ false };
            bool  press{ false };
            bool  body{ false };
            Vec   bodyVel;
        };

        struct PieceState
        {
            Vec                        theta;
            Vec                        omega;
            Vec                        deltaOmega;
            Vec                        push;
            Vec                        kick;
            float                      kickLimit{ 1.0f };
            Vec                        jet;
            float                      jetLimit{ 1.0f };
            Vec                        tilt;
            Vec                        pivot;
            float                      pushWeight{ 0.0f };
            float                      restTime{ 0.0f };
            bool                       active{ false };
            bool                       blocked{ false };
            bool                       contact{ false };
            bool                       locked{ false };
            bool                       water{ false };
            Vec                        flow;
            float                      rockScale{ 1.0f };
            Affine                     motion;
            std::vector<Pieces::Clone> clones;
        };

        enum class Category : std::uint8_t
        {
            kTree,
            kPlant,
            kStatic
        };

        struct Plant
        {
            RE::ObjectRefHandle             ref;
            RE::FormID                      formID{ 0 };
            RE::NiPointer<RE::NiAVObject>   root;
            RE::NiPointer<RE::NiSwitchNode> switchNode;
            std::int32_t                    switchIndex{ -1 };
            std::shared_ptr<Pieces::Model>  model;
            std::vector<Pieces::ShapeInst>  shapes;
            std::vector<PieceState>         pieces;
            std::vector<std::uint8_t>       activeMask;
            std::uint32_t                   activeTop{ 0 };
            Category                        category{ Category::kPlant };
            bool                            lightingEligible{ false };
            bool                            nirnroot{ false };
            float                           logCooldown{ 0.0f };
            float                           shakeLogCooldown{ 0.0f };
            float                           refWater{ -RE::NI_INFINITY };
            float                           swimWater{ -RE::NI_INFINITY };
            bool                            waterLogged{ false };
        };

        Status      g_status;
        std::mutex  g_lastPushLock;
        std::string g_lastPushText = "none yet";
        std::string g_lastPushModel;
        std::uint32_t g_blacklistSeen = 0;

        struct Held
        {
            std::vector<RE::NiPointer<RE::NiObject>> objects;
            std::chrono::steady_clock::time_point    until;
        };
        constexpr auto kHoldTime = std::chrono::seconds(4);

        std::vector<Held>&                              g_held = *new std::vector<Held>();
        std::unordered_map<RE::FormID, Plant>&          g_plants = *new std::unordered_map<RE::FormID, Plant>();
        std::unordered_map<RE::FormID, RE::NiAVObject*> g_skip;
        std::unordered_map<RE::FormID, float>           g_wetSurface;
        float                                           g_rescanTimer = 0.0f;
        float                                           g_statTimer = 0.0f;
        float                                           g_time = 0.0f;
        std::uint32_t                                   g_activePieces = 0;
        std::atomic<std::int64_t>                       g_lastPlayerTickNs{ 0 };
        std::atomic<std::int64_t>                       g_lastAnyTickNs{ 0 };
        std::uint64_t                                   g_statPushes = 0;
        std::uint32_t                                   g_statWoken = 0;
        std::uint32_t                                   g_statWokenMost = 0;
        double                                          g_wakeWorstUs = 0.0;
        double                                          g_scanWorstUs = 0.0;
        double                                          g_tickSumUs = 0.0;
        double                                          g_tickWorstUs = 0.0;
        std::uint32_t                                   g_tickCount = 0;

        struct DeadBody
        {
            RE::ActorHandle                      handle;
            RE::FormID                           formID{ 0 };
            std::uintptr_t                       rootKey{ 0 };
            std::vector<Vec>                     joints;
            std::vector<Vec>                     speeds;
            std::vector<Rules::BodyCapsule<Vec>> capsules;
            Vec                                  centre;
            float                                extent{ 0.0f };
            float                                sinceRead{ 0.0f };
            float                                restTime{ 0.0f };
            bool                                 logged{ false };
            bool                                 listed{ true };
        };
        std::vector<DeadBody> g_bodies;
        std::uint32_t         g_statBodyKicks = 0;

        using UpdateFn = void (*)(RE::PlayerCharacter*, float);
        using FreeCamUpdateFn = void (*)(RE::FreeCameraState*, RE::BSTSmartPointer<RE::TESCameraState>&);
        UpdateFn        g_origUpdate = nullptr;
        FreeCamUpdateFn g_origFreeCamUpdate = nullptr;

        std::int64_t NowNs()
        {
            return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
        }

        void SetLastPushText(std::string a_text, const std::string& a_model)
        {
            std::lock_guard lock(g_lastPushLock);
            g_lastPushText = std::move(a_text);
            g_lastPushModel = a_model;
        }

        std::string Lower(const char* a_text)
        {
            std::string out = a_text ? a_text : "";
            std::ranges::transform(out, out.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return out;
        }

        bool HasAny(const std::string& a_text, const std::vector<std::string>& a_list)
        {
            return std::ranges::any_of(a_list, [&](const std::string& s) { return !s.empty() && a_text.find(s) != std::string::npos; });
        }

        struct WaterSheet
        {
            float z{ 0.0f };
            float x0{ 0.0f }, y0{ 0.0f }, x1{ 0.0f }, y1{ 0.0f };
            float shapeZ{ 0.0f };
        };
        constexpr int           kMaxSheets = 64;
        std::vector<WaterSheet> g_sheets;
        bool                    g_sheetsFailed = false;
        std::size_t             g_sheetsLoggedHash = 0;

        int CopySheets(const RE::TESWaterSystem* a_system, WaterSheet* a_out, int a_max)
        {
            __try {
                int        n = 0;
                const auto count = a_system->waterObjects.size();
                if (count > 4096) {
                    return 0;
                }
                for (std::uint32_t i = 0; i < count && n < a_max; ++i) {
                    const RE::TESWaterObject* w = a_system->waterObjects[i].get();
                    if (!w || !(std::abs(w->plane.normal.z) > 0.99f)) {
                        continue;
                    }
                    const float z = w->plane.constant / w->plane.normal.z;
                    if (!(std::abs(z) < 1.0e6f)) {
                        continue;
                    }
                    const RE::BSTriShape* shape = w->shape.get();
                    const float           shapeZ = shape ? shape->world.translate.z : z;
                    bool                  boxed = false;
                    const auto            boxes = w->multiBounds.size();
                    for (std::uint32_t b = 0; b < boxes && b < 256 && n < a_max; ++b) {
                        const RE::BSMultiBoundAABB* box = w->multiBounds[b].get();
                        if (!box || !(box->size.x > 0.0f) || !(box->size.y > 0.0f) || !(box->size.x < 1.0e6f) || !(box->size.y < 1.0e6f)) {
                            continue;
                        }
                        a_out[n++] = { z, box->center.x - box->size.x, box->center.y - box->size.y, box->center.x + box->size.x,
                            box->center.y + box->size.y, shapeZ };
                        boxed = true;
                    }
                    if (!boxed && shape && n < a_max) {
                        const auto& wb = shape->worldBound;
                        if (wb.radius > 0.0f && wb.radius < 1.0e6f) {
                            a_out[n++] = { z, wb.center.x - wb.radius, wb.center.y - wb.radius, wb.center.x + wb.radius, wb.center.y + wb.radius, shapeZ };
                        }
                    }
                }
                return n;
            } __except (EXCEPTION_EXECUTE_HANDLER) {
                return -1;
            }
        }

        void ReadSheets(const RE::PlayerCharacter* a_player, bool a_debug)
        {
            g_sheets.clear();
            const auto* cell = a_player ? a_player->GetParentCell() : nullptr;
            if (g_sheetsFailed || REL::Module::IsVR() || !cell || !cell->IsInteriorCell()) {
                return;
            }
            auto* system = RE::TESWaterSystem::GetSingleton();
            if (!system) {
                return;
            }
            WaterSheet copy[kMaxSheets];
            int        n = 0;
            {
                RE::BSSpinLockGuard lock(system->lock);
                n = CopySheets(system, copy, kMaxSheets);
            }
            if (n < 0) {
                g_sheetsFailed = true;
                SKSE::log::warn("interior water: reading the game's water surfaces failed; plants in interiors count as wet only where a body swims");
                return;
            }
            g_sheets.assign(copy, copy + n);
            if (a_debug) {
                std::size_t hash = static_cast<std::size_t>(n) + cell->GetFormID();
                for (const auto& s : g_sheets) {
                    hash = hash * 31 + static_cast<std::size_t>(std::lround(s.z)) * 7 + static_cast<std::size_t>(std::lround(s.x0 + s.y1));
                }
                if (hash != g_sheetsLoggedHash) {
                    g_sheetsLoggedHash = hash;
                    std::string text;
                    for (const auto& s : g_sheets) {
                        text += fmt::format(" [{:.0f} (mesh {:.0f}) x {:.0f}..{:.0f} y {:.0f}..{:.0f}]", s.z, s.shapeZ, s.x0, s.x1, s.y0, s.y1);
                    }
                    SKSE::log::info("interior water in {:08X} {}: {} surface{}{}", cell->GetFormID(), cell->GetFormEditorID() ? cell->GetFormEditorID() : "",
                        n, n == 1 ? "" : "s", text);
                }
            }
        }

        float InteriorWater(const RE::NiPoint3& a_pos)
        {
            float best = RE::NI_INFINITY;
            for (const auto& s : g_sheets) {
                if (a_pos.x >= s.x0 && a_pos.x <= s.x1 && a_pos.y >= s.y0 && a_pos.y <= s.y1 && s.z > a_pos.z && s.z < best) {
                    best = s.z;
                }
            }
            return best < RE::NI_INFINITY ? best : -RE::NI_INFINITY;
        }

        float WaterLevel(const RE::TESObjectREFR* a_ref)
        {
            float h = a_ref ? a_ref->GetWaterHeight() : -RE::NI_INFINITY;
            if (!(h > -1.0e7f && h < 1.0e7f)) {
                h = -RE::NI_INFINITY;
                if (a_ref && !g_sheets.empty()) {
                    const auto* cell = a_ref->GetParentCell();
                    if (cell && cell->IsInteriorCell()) {
                        h = InteriorWater(a_ref->GetPosition());
                    }
                }
            }
            return h;
        }

        float SurfaceNear(const RE::TESObjectREFR* a_ref, const RE::NiBound& a_bound, const std::vector<ActorInfo>& a_actors)
        {
            float surface = WaterLevel(a_ref);
            for (const auto& a : a_actors) {
                if (a.surface > surface && Len(ClosestOnSegment(a.a0, a.a1, a_bound.center) - a_bound.center) < a_bound.radius + a.radius + kAquaticSeen) {
                    surface = a.surface;
                }
            }
            if (const auto it = g_wetSurface.find(a_ref->GetFormID()); it != g_wetSurface.end()) {
                surface = std::max(surface, it->second);
            }
            return surface;
        }

        bool Submerged(const Pieces::Model& a_model, const RE::NiTransform& a_world, float a_surface)
        {
            if (!(a_surface > -1.0e7f)) {
                return false;
            }
            const float up = a_world.rotate.entry[2][2] * a_world.scale;
            const float z0 = a_world.translate.z + up * a_model.result.zmin, z1 = a_world.translate.z + up * a_model.result.zmax;
            const float low = std::min(z0, z1), high = std::max(z0, z1);
            return a_surface > low + kAquaticDepth && a_surface - low >= kAquaticShare * std::max(high - low, 1.0f);
        }

        void ReleasePlant(Plant& a_plant)
        {
            for (auto& p : a_plant.pieces) {
                if (p.active && g_activePieces > 0) {
                    --g_activePieces;
                }
                Pieces::ReleaseClones(p.clones, a_plant.model);
                p.active = false;
            }
            Pieces::RestoreAll(a_plant.shapes);
            a_plant.activeTop = 0;
            if (GetSettings().delayedRelease.load(std::memory_order_relaxed)) {
                Held held;
                held.until = std::chrono::steady_clock::now() + kHoldTime;
                held.objects.reserve(a_plant.shapes.size() * 2 + 2);
                held.objects.emplace_back(a_plant.root.get());
                held.objects.emplace_back(a_plant.switchNode.get());
                for (const auto& s : a_plant.shapes) {
                    held.objects.emplace_back(s.geom.get());
                    held.objects.emplace_back(s.parent.get());
                }
                std::erase_if(held.objects, [](const RE::NiPointer<RE::NiObject>& o) { return !o; });
                g_held.push_back(std::move(held));
            }
        }

        void DrainHeld(bool a_all)
        {
            if (g_held.empty()) {
                return;
            }
            const auto now = std::chrono::steady_clock::now();
            std::erase_if(g_held, [&](const Held& h) { return a_all || now >= h.until; });
        }

        void ReleaseAll()
        {
            for (auto& [id, plant] : g_plants) {
                ReleasePlant(plant);
            }
            g_plants.clear();
            g_skip.clear();
            g_wetSurface.clear();
            g_sheets.clear();
            g_bodies.clear();
            g_activePieces = 0;
            Grass::Forget();
            Projectiles::Reset();
            g_rescanTimer = 0.0f;
            g_status.actors.store(0, std::memory_order_relaxed);
            g_status.deadBodies.store(0, std::memory_order_relaxed);
            g_status.trees.store(0, std::memory_order_relaxed);
            g_status.plants.store(0, std::memory_order_relaxed);
            g_status.statics.store(0, std::memory_order_relaxed);
            g_status.activePieces.store(0, std::memory_order_relaxed);
            g_status.clones.store(0, std::memory_order_relaxed);
        }

        bool RidingPaused(RE::PlayerCharacter* a_player)
        {
            const bool paused = a_player && GetSettings().pauseRiding.load(std::memory_order_relaxed) && a_player->IsOnMount();
            if (paused != g_status.ridingPause.load(std::memory_order_relaxed)) {
                g_status.ridingPause.store(paused, std::memory_order_relaxed);
                if (GetSettings().debug.load(std::memory_order_relaxed)) {
                    if (paused) {
                        SKSE::log::info("Riding: everything at rest until the player gets off");
                    } else {
                        SKSE::log::info("Riding over: moving again");
                    }
                }
            }
            return paused;
        }

        void BiggestGeometry(RE::NiAVObject* a_object, int a_depth, RE::BSGeometry*& a_best, float& a_bestRadius)
        {
            if (!a_object) {
                return;
            }
            if (auto* geom = a_object->AsGeometry()) {
                const float r = geom->GetModelData().modelBound.radius * geom->world.scale;
                if (r > a_bestRadius) {
                    a_bestRadius = r;
                    a_best = geom;
                }
                return;
            }
            if (auto* node = a_depth > 0 ? a_object->AsNode() : nullptr) {
                for (auto& child : node->GetChildren()) {
                    BiggestGeometry(child.get(), a_depth - 1, a_best, a_bestRadius);
                }
            }
        }

        void AddWeapons(RE::PlayerCharacter* a_player, std::vector<ActorInfo>& a_out)
        {
            static Vec          lastTip[2];
            static std::int64_t lastNs[2]{ 0, 0 };
            static bool         logged[2]{ false, false };
            static bool         loggedNone = false;

            const auto* state = a_player->AsActorState();
            if (!state || !state->IsWeaponDrawn()) {
                return;
            }
            if (!REL::Module::IsVR() && state->GetAttackState() == RE::ATTACK_STATE_ENUM::kNone) {
                return;
            }
            auto* root = a_player->GetCurrent3D();
            if (!root) {
                return;
            }
            static const auto& names = *new std::array<RE::BSFixedString, 2>{ "WEAPON", "SHIELD" };
            const auto                     nowNs = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
            int                            made = 0;
            for (int h = 0; h < 2; ++h) {
                auto*           node = root->GetObjectByName(names[h]);
                RE::BSGeometry* held = nullptr;
                float           radius = 4.0f;
                if (node && node->AsNode()) {
                    for (auto& child : node->AsNode()->GetChildren()) {
                        BiggestGeometry(child.get(), 5, held, radius);
                    }
                }
                if (!held) {
                    continue;
                }

                const Vec   grip = node->world.translate;
                const Vec   centre = held->world * held->GetModelData().modelBound.center;
                const Vec   half = centre - grip;
                const float halfLen = Len(half);
                const float length = halfLen + 0.85f * radius;
                if (!(halfLen > 6.0f) || length < 25.0f || length > 400.0f) {
                    continue;
                }
                const Vec tip = grip + half * (length / halfLen);
                ActorInfo blade{ grip, tip, 8.0f };
                const float dt = static_cast<float>(nowNs - lastNs[h]) * 1e-9f;
                if (dt > 0.0005f && dt < 0.1f && Len(tip - lastTip[h]) < 300.0f) {
                    Vec         vel = (tip - lastTip[h]) / dt;
                    const float speed = Len(vel);
                    if (speed > 60.0f) {
                        blade.vel = vel * (0.6f * std::min(1.0f, 2500.0f / speed));
                        blade.kick = true;
                        a_out.push_back(blade);

                        ActorInfo path{ lastTip[h], tip, 8.0f };
                        path.vel = blade.vel;
                        path.kick = true;
                        a_out.push_back(path);
                    } else {
                        a_out.push_back(blade);
                    }
                } else {
                    a_out.push_back(blade);
                }
                ++made;
                lastTip[h] = tip;
                lastNs[h] = nowNs;
                if (!logged[h]) {
                    logged[h] = true;
                    SKSE::log::info("Weapon collider: {} hand, {:.0f} units from hand to tip", h == 0 ? "right" : "left", length);
                }
            }
            if (made == 0 && !loggedNone) {
                loggedNone = true;
                SKSE::log::info("Weapon collider: attack in progress but no weapon mesh found under the WEAPON or SHIELD node");
            }
        }

        float BodyRadius(RE::Actor* a_actor)
        {
            float scale = a_actor->GetScale();
            if (!(scale > 0.01f)) {
                scale = 1.0f;
            }
            const auto  bmin = a_actor->GetBoundMin();
            const auto  bmax = a_actor->GetBoundMax();
            const float dx = bmax.x - bmin.x;
            const float dy = bmax.y - bmin.y;
            const float width = (dx > 10.0f && dy > 10.0f ? std::min(dx, dy) : std::max(dx, dy)) * scale;
            return std::clamp(std::max(GetSettings().actorRadius.load(std::memory_order_relaxed) * scale, 0.35f * width), 5.0f, 120.0f);
        }

        bool RagdollBody(RE::NiAVObject* a_node, float a_invHavok, Rules::Joint<Vec>& a_joint)
        {
            auto*       collision = a_node->collisionObject.get();
            auto*       wrapper = collision ? collision->AsBhkNiCollisionObject() : nullptr;
            auto*       body = wrapper && wrapper->body ? wrapper->body->AsBhkRigidBody() : nullptr;
            const auto* rigid = body ? static_cast<const RE::hkpRigidBody*>(body->referencedObject.get()) : nullptr;
            if (!rigid) {
                return false;
            }
            const auto* collidable = rigid->GetCollidable();
            const auto  layer = collidable->GetCollisionLayer();
            if (layer != RE::COL_LAYER::kBiped && layer != RE::COL_LAYER::kDeadBip && layer != RE::COL_LAYER::kBipedNoCC) {
                return false;
            }
            const auto& world = a_node->world;
            a_joint = {};
            a_joint.pos = world.translate;
            if (const auto* shape = collidable->GetShape()) {
                if (shape->type == RE::hkpShapeType::kSphere) {
                    a_joint.radius = static_cast<const RE::hkpConvexShape*>(shape)->radius * a_invHavok;
                } else if (shape->type == RE::hkpShapeType::kCapsule) {
                    const auto*       capsule = static_cast<const RE::hkpCapsuleShape*>(shape);
                    alignas(16) float a[4], b[4];
                    _mm_store_ps(a, capsule->vertexA.quad);
                    _mm_store_ps(b, capsule->vertexB.quad);
                    const Vec ea = Vec(a[0], a[1], a[2]) * a_invHavok;
                    const Vec eb = Vec(b[0], b[1], b[2]) * a_invHavok;
                    a_joint.radius = capsule->radius * a_invHavok;
                    a_joint.length = Len(eb - ea);
                    a_joint.end0 = world.rotate * ea + world.translate;
                    a_joint.end1 = world.rotate * eb + world.translate;
                    a_joint.shaped = std::isfinite(a_joint.length) && a_joint.length < 1000.0f;
                }
            }
            return true;
        }

        void ReadJoints(RE::NiAVObject* a_root, float a_invHavok, std::vector<Rules::Joint<Vec>>& a_out)
        {
            struct Item
            {
                RE::NiAVObject* object;
                std::int32_t    joint;
                std::uint32_t   depth;
            };
            static thread_local std::vector<Item> stack;
            a_out.clear();
            stack.clear();
            stack.push_back({ a_root, -1, 0 });
            for (std::uint32_t seen = 0; !stack.empty() && seen < kBodyMaxNodes; ++seen) {
                const Item item = stack.back();
                stack.pop_back();
                auto* node = item.object->AsNode();
                if (!node) {
                    continue;
                }
                std::int32_t      joint = item.joint;
                Rules::Joint<Vec> found;
                if (a_out.size() < kBodyMaxJoints && RagdollBody(node, a_invHavok, found)) {
                    found.parent = item.joint;
                    a_out.push_back(found);
                    joint = static_cast<std::int32_t>(a_out.size() - 1);
                }
                if (item.depth < kBodyMaxDepth) {
                    for (auto& child : node->GetChildren()) {
                        if (child) {
                            stack.push_back({ child.get(), joint, item.depth + 1 });
                        }
                    }
                }
            }
        }

        RE::NiAVObject* BodyRoot(RE::Actor* a_actor)
        {
            if (!a_actor || a_actor->IsDisabled() || a_actor->IsDeleted() || !a_actor->IsDead()) {
                return nullptr;
            }
            const auto stage = a_actor->GetActorRuntimeData().criticalStage.get();
            if (stage == RE::ACTOR_CRITICAL_STAGE::kGooEnd || stage == RE::ACTOR_CRITICAL_STAGE::kDisintegrateEnd) {
                return nullptr;
            }
            auto* root = a_actor->Get3D();
            return root && !root->GetFlags().any(RE::NiAVObject::Flag::kHidden) ? root : nullptr;
        }

        bool UpdateBody(DeadBody& a_body, const Vec& a_playerPos, float a_scanRadius, float a_dt, float a_invHavok)
        {
            const auto held = a_body.handle.get();
            auto*      actor = held.get();
            auto*      root = BodyRoot(actor);
            if (!root || HorizDist(root->world.translate, a_playerPos) > a_scanRadius) {
                return false;
            }
            if (!(a_dt > 0.0f)) {
                return true;
            }
            const auto key = reinterpret_cast<std::uintptr_t>(root);
            a_body.sinceRead += a_dt;
            if (key == a_body.rootKey && a_body.restTime > kBodyRestSeconds && a_body.sinceRead < kBodyRewalk) {
                return true;
            }
            static thread_local std::vector<Rules::Joint<Vec>> joints;
            static thread_local std::vector<Vec>               now;
            ReadJoints(root, a_invHavok, joints);
            now.resize(joints.size());
            for (std::size_t i = 0; i < joints.size(); ++i) {
                now[i] = joints[i].pos;
            }
            float fastest = 0.0f;
            if (key == a_body.rootKey && Rules::JointSpeeds(a_body.joints, now, a_body.sinceRead, kBodyMaxJump, a_body.speeds)) {
                for (const auto& v : a_body.speeds) {
                    fastest = std::max(fastest, Len(v));
                }
                a_body.restTime = fastest < kBodyRestSpeed ? a_body.restTime + a_body.sinceRead : 0.0f;
            } else {
                a_body.speeds.assign(now.size(), Vec());
                a_body.restTime = 0.0f;
            }
            const float bodyRadius = BodyRadius(actor);
            Rules::BodyCapsules(joints, 0.3f * bodyRadius, 1.5f, 1.5f * bodyRadius + 10.0f, a_body.capsules);
            a_body.centre = Vec();
            a_body.extent = 0.0f;
            if (!a_body.capsules.empty()) {
                for (const auto& c : a_body.capsules) {
                    a_body.centre = a_body.centre + (c.a0 + c.a1) * 0.5f;
                }
                a_body.centre = a_body.centre * (1.0f / static_cast<float>(a_body.capsules.size()));
                for (const auto& c : a_body.capsules) {
                    a_body.extent = std::max(a_body.extent, std::max(Len(c.a0 - a_body.centre), Len(c.a1 - a_body.centre)) + c.radius);
                }
            }
            a_body.joints = now;
            a_body.rootKey = key;
            a_body.sinceRead = 0.0f;
            if (joints.empty()) {
                a_body.restTime = kBodyRestSeconds + 1.0f;
            }
            if (!a_body.logged && GetSettings().debug.load(std::memory_order_relaxed)) {
                a_body.logged = true;
                if (joints.empty()) {
                    SKSE::log::info("dead body {:08X}: no ragdoll in its 3D, it does not push", a_body.formID);
                } else {
                    float thin = 1e9f, thick = 0.0f;
                    for (const auto& c : a_body.capsules) {
                        thin = std::min(thin, c.radius);
                        thick = std::max(thick, c.radius);
                    }
                    SKSE::log::info("dead body {:08X}: {} ragdoll joints, {} capsules, radius {:.1f} to {:.1f}", a_body.formID, joints.size(),
                        a_body.capsules.size(), thin, thick);
                }
            }
            return true;
        }

        void ListDeadBodies(std::vector<std::pair<float, RE::Actor*>>& a_found)
        {
            const auto most = static_cast<std::size_t>(std::max(0, GetSettings().maxDeadBodies.load(std::memory_order_relaxed)));
            if (a_found.size() > most) {
                std::ranges::nth_element(a_found, a_found.begin() + static_cast<std::ptrdiff_t>(most), [](const auto& l, const auto& r) { return l.first < r.first; });
                a_found.resize(most);
            }
            for (auto& b : g_bodies) {
                b.listed = false;
            }
            for (const auto& [d, actor] : a_found) {
                const auto handle = actor->GetHandle();
                auto       it = std::ranges::find_if(g_bodies, [&](const DeadBody& b) { return b.handle == handle; });
                if (it == g_bodies.end()) {
                    DeadBody body;
                    body.handle = handle;
                    body.formID = actor->GetFormID();
                    g_bodies.push_back(std::move(body));
                    it = std::prev(g_bodies.end());
                }
                it->listed = true;
            }
            std::erase_if(g_bodies, [](const DeadBody& b) { return !b.listed; });
        }

        void NoteDeadBody(RE::Actor* a_actor)
        {
            const auto most = static_cast<std::size_t>(std::max(0, GetSettings().maxDeadBodies.load(std::memory_order_relaxed)));
            if (g_bodies.size() >= most) {
                return;
            }
            const auto handle = a_actor->GetHandle();
            if (std::ranges::none_of(g_bodies, [&](const DeadBody& b) { return b.handle == handle; })) {
                DeadBody body;
                body.handle = handle;
                body.formID = a_actor->GetFormID();
                g_bodies.push_back(std::move(body));
            }
        }

        void AddBodySpheres(std::vector<ActorInfo>& a_out)
        {
            for (const auto& b : g_bodies) {
                if (!b.capsules.empty()) {
                    ActorInfo info{ b.centre, b.centre, b.extent };
                    info.body = true;
                    a_out.push_back(info);
                }
            }
        }

        void AddDeadBodies(const Vec& a_playerPos, float a_dt, std::vector<ActorInfo>& a_out)
        {
            const auto& s = GetSettings();
            if (!s.deadBodies.load(std::memory_order_relaxed) || s.maxDeadBodies.load(std::memory_order_relaxed) <= 0) {
                g_bodies.clear();
                g_status.deadBodies.store(0, std::memory_order_relaxed);
                return;
            }
            const float invHavok = 1.0f / std::max(RE::bhkWorld::GetWorldScale(), 1e-4f);
            const float scanRadius = s.scanRadius.load(std::memory_order_relaxed);
            std::erase_if(g_bodies, [&](DeadBody& b) { return !UpdateBody(b, a_playerPos, scanRadius, a_dt, invHavok); });
            std::uint32_t pushing = 0;
            for (const auto& b : g_bodies) {
                pushing += b.capsules.empty() ? 0 : 1;
                for (const auto& c : b.capsules) {
                    ActorInfo info{ c.a0, c.a1, c.radius };
                    info.body = true;
                    const auto j0 = static_cast<std::size_t>(c.j0), j1 = static_cast<std::size_t>(c.j1);
                    if (j0 < b.speeds.size() && j1 < b.speeds.size() &&
                        Rules::BodyKick((b.speeds[j0] + b.speeds[j1]) * 0.5f, kBodyKickSpeed, kBodyKickMax, info.vel, info.limit)) {
                        info.kick = true;
                        info.press = true;
                        ++g_statBodyKicks;
                    }
                    a_out.push_back(info);
                }
            }
            g_status.deadBodies.store(pushing, std::memory_order_relaxed);
        }

        void GrassBodies(const std::vector<ActorInfo>& a_dead)
        {
            static std::vector<Grass::BodyPart> parts;
            parts.clear();
            std::size_t k = 0;
            for (std::uint32_t i = 0; i < g_bodies.size(); ++i) {
                for (std::size_t n = g_bodies[i].capsules.size(); n > 0 && k < a_dead.size(); --n, ++k) {
                    const auto& c = a_dead[k];
                    parts.push_back({ c.a0, c.a1, c.radius, c.kick ? c.vel : Vec(), i });
                }
            }
            Grass::SetBodies(parts.data(), parts.size());
        }

        std::vector<ActorInfo> CollectActors(RE::PlayerCharacter* a_player, float a_dt)
        {
            const auto&            s = GetSettings();
            const float            scanRadius = s.scanRadius.load(std::memory_order_relaxed);
            const float            actorRadiusCfg = s.actorRadius.load(std::memory_order_relaxed);
            const auto             maxNpcs = static_cast<std::size_t>(std::max(0, s.maxNpcs.load(std::memory_order_relaxed)));
            std::vector<ActorInfo> out;
            const Vec              ppos = a_player->GetPosition();

            struct Last
            {
                Vec           pos;
                std::uint32_t frame{ 0 };
            };
            static std::unordered_map<RE::FormID, Last> last;
            static std::uint32_t                        frame = 0;
            ++frame;
            const bool water = s.underwater.load(std::memory_order_relaxed);

            auto add = [&](RE::Actor* a) {
                const Vec feet = a->GetPosition();
                float     scale = a->GetScale();
                if (!(scale > 0.01f)) {
                    scale = 1.0f;
                }

                const auto bmin = a->GetBoundMin();
                const auto bmax = a->GetBoundMax();
                float      height = (bmax.z - bmin.z) * scale;
                if (!(height > 10.0f) || height > 5000.0f) {
                    height = 128.0f * scale;
                }
                const float dx = bmax.x - bmin.x;
                const float dy = bmax.y - bmin.y;
                const float width = (dx > 10.0f && dy > 10.0f ? std::min(dx, dy) : std::max(dx, dy)) * scale;
                ActorInfo   info;
                info.radius = std::clamp(std::max(actorRadiusCfg * scale, 0.35f * width), 5.0f, 120.0f);
                info.a0 = feet + Vec(0.0f, 0.0f, info.radius);
                info.a1 = feet + Vec(0.0f, 0.0f, std::max(height - info.radius, info.radius + 1.0f));
                if (water) {
                    auto& seen = last[a->GetFormID()];
                    if (seen.frame + 1 == frame && a_dt > 1e-4f) {
                        const Vec step = feet - seen.pos;
                        if (Len(step) < 1500.0f * a_dt) {
                            info.bodyVel = step / a_dt;
                        }
                    }
                    seen = { feet, frame };
                    const auto* state = a->AsActorState();
                    if (state && state->IsSwimming()) {
                        const float own = WaterLevel(a);
                        info.surface = std::max(own < feet.z + 4000.0f ? own : -RE::NI_INFINITY, feet.z + kSwimSurface * height);
                    }
                }
                out.push_back(info);
            };

            if (a_player->Is3DLoaded()) {
                add(a_player);
                if (s.weapons.load(std::memory_order_relaxed)) {
                    AddWeapons(a_player, out);
                }
            }
            if (s.npcs.load(std::memory_order_relaxed) && maxNpcs > 0) {
                if (auto* lists = RE::ProcessLists::GetSingleton()) {
                    std::vector<std::pair<float, RE::Actor*>> nearby;
                    const bool                                bodies = s.deadBodies.load(std::memory_order_relaxed);
                    lists->ForEachHighActor([&](RE::Actor* a) {
                        if (a && a != a_player && a->Is3DLoaded() && !a->IsDead()) {
                            const float d = HorizDist(a->GetPosition(), ppos);
                            if (d < scanRadius) {
                                nearby.emplace_back(d, a);
                            }
                        } else if (bodies && a && a != a_player && a->Is3DLoaded() && BodyRoot(a) && HorizDist(a->GetPosition(), ppos) < scanRadius) {
                            NoteDeadBody(a);
                        }
                        return RE::BSContainer::ForEachResult::kContinue;
                    });
                    if (nearby.size() > maxNpcs) {
                        std::ranges::nth_element(nearby, nearby.begin() + static_cast<std::ptrdiff_t>(maxNpcs),
                            [](const auto& l, const auto& r) { return l.first < r.first; });
                        nearby.resize(maxNpcs);
                    }
                    for (const auto& [d, a] : nearby) {
                        add(a);
                    }
                }
            }
            if ((frame & 255u) == 0) {
                std::erase_if(last, [](const auto& e) { return frame - e.second.frame > 255u; });
            }
            return out;
        }

        bool NearAnyActor(const RE::NiBound& a_bound, const std::vector<ActorInfo>& a_actors, float a_margin)
        {
            return std::ranges::any_of(a_actors, [&](const ActorInfo& a) {
                if (a.body) {
                    const Vec p = ClosestOnSegment(a.a0, a.a1, a_bound.center);
                    return Len(p - a_bound.center) < a_bound.radius + a.radius + a_margin;
                }
                return HorizDist(a_bound.center, a.a0) < a_bound.radius + a.radius + a_margin && a.a0.z - a.radius < a_bound.center.z + a_bound.radius + a_margin &&
                       a.a1.z + a.radius > a_bound.center.z - a_bound.radius - a_margin;
            });
        }

        bool CategoryEnabled(Category a_cat)
        {
            const auto& s = GetSettings();
            switch (a_cat) {
            case Category::kTree:
                return s.trees.load(std::memory_order_relaxed);
            case Category::kPlant:
                return s.plants.load(std::memory_order_relaxed);
            default:
                return s.statics.load(std::memory_order_relaxed);
            }
        }

        void Rescan(RE::PlayerCharacter* a_player, const std::vector<ActorInfo>& a_actors)
        {
            const auto& s = GetSettings();
            const bool  debug = s.debug.load(std::memory_order_relaxed);
            auto*       tes = RE::TES::GetSingleton();
            if (!tes) {
                return;
            }
            if (g_skip.size() > 8192) {
                g_skip.clear();
            }
            if (s.underwater.load(std::memory_order_relaxed)) {
                ReadSheets(a_player, debug);
            } else {
                g_sheets.clear();
            }
            std::vector<RE::TESObjectREFR*> found;

            const bool                                bodies = s.deadBodies.load(std::memory_order_relaxed) && s.maxDeadBodies.load(std::memory_order_relaxed) > 0;
            std::vector<std::pair<float, RE::Actor*>> dead;
            const Vec                                 playerPos = a_player->GetPosition();
            tes->ForEachReferenceInRange(a_player, s.scanRadius.load(std::memory_order_relaxed), [&](RE::TESObjectREFR* a_ref) {
                if (a_ref && !a_ref->IsDisabled() && !a_ref->IsDeleted()) {
                    if (a_ref->GetFormType() == RE::FormType::ActorCharacter) {
                        auto* actor = static_cast<RE::Actor*>(a_ref);
                        if (bodies && actor != a_player && BodyRoot(actor)) {
                            dead.emplace_back(Len(actor->GetPosition() - playerPos), actor);
                        }
                    } else if (const auto* base = a_ref->GetBaseObject()) {
                        const auto ft = base->GetFormType();
                        if (ft == RE::FormType::Tree || ft == RE::FormType::Flora || ft == RE::FormType::Static ||
                            (ft == RE::FormType::Activator && Rules::IsNirnroot(base->GetFormID()))) {
                            found.push_back(a_ref);
                        }
                    }
                }
                return RE::BSContainer::ForEachResult::kContinue;
            });
            if (bodies) {
                ListDeadBodies(dead);
            }

            const auto scanStart = std::chrono::steady_clock::now();
            for (auto* ref : found) {
                if (std::chrono::steady_clock::now() - scanStart > std::chrono::microseconds(1500)) {
                    break;
                }
                auto*      root = ref->Get3D();
                const auto formID = ref->GetFormID();
                if (!root || g_plants.contains(formID) || !NearAnyActor(root->worldBound, a_actors, 150.0f)) {
                    continue;
                }
                if (const auto it = g_skip.find(formID); it != g_skip.end() && it->second == root) {
                    continue;
                }
                auto*       base = ref->GetBaseObject();
                auto*       modelForm = base ? base->As<RE::TESModel>() : nullptr;
                const char* modelPath = modelForm ? modelForm->GetModel() : nullptr;
                if (!modelPath || !*modelPath) {
                    g_skip[formID] = root;
                    continue;
                }
                const auto path = Lower(modelPath);
                const auto formType = base->GetFormType();

                if (Rules::FixedScenery(path, root->world.rotate.entry[2][2], formType == RE::FormType::Static)) {
                    g_skip[formID] = root;
                    if (debug) {
                        SKSE::log::info("fixed scenery {:08X} {} (up.z {:.3f})", formID, path, root->world.rotate.entry[2][2]);
                    }
                    continue;
                }
                const bool isTree = netimmerse_cast<RE::BSTreeNode*>(root) != nullptr;
                const bool isLeaf = isTree || netimmerse_cast<RE::BSLeafAnimNode*>(root) != nullptr;

                const bool cliff = formType == RE::FormType::Static && Analysis::IsDirtCliff(path);
                const auto category = cliff ? Category::kStatic : isTree ? Category::kTree :
                    (isLeaf || formType != RE::FormType::Static) ? Category::kPlant : Category::kStatic;

                const bool excluded = HasAny(cliff ? std::string(Analysis::CliffBase(path)) : path, s.exclude);
                const bool wanted = !Blacklist::Has(path) && ((isLeaf && !cliff) || (!excluded && (formType != RE::FormType::Static || HasAny(path, s.include))));
                if (!wanted) {
                    g_skip[formID] = root;
                    continue;
                }
                if (!CategoryEnabled(category)) {
                    continue;
                }
                std::vector<RE::BSTriShape*> shapes;
                RE::NiSwitchNode*            switchNode = nullptr;
                Pieces::CollectShapes(root, shapes, switchNode);
                const bool nirnroot = formType == RE::FormType::Activator && Rules::IsNirnroot(base->GetFormID());
                auto model = Pieces::FindModel(root, shapes, path, category != Category::kStatic, nirnroot);
                if (!model || model->state.load(std::memory_order_acquire) == Pieces::Model::State::kEmpty) {
                    g_skip[formID] = root;
                    continue;
                }
                if (model->state.load(std::memory_order_acquire) != Pieces::Model::State::kReady || model->shapes.size() != shapes.size()) {
                    continue;
                }

                if (s.underwater.load(std::memory_order_relaxed) && Submerged(*model, root->world, SurfaceNear(ref, root->worldBound, a_actors))) {
                    auto wet = Pieces::FindModel(root, shapes, path, category != Category::kStatic, nirnroot, true);
                    const auto state = wet ? wet->state.load(std::memory_order_acquire) : Pieces::Model::State::kEmpty;
                    if (state == Pieces::Model::State::kPending) {
                        continue;
                    }
                    if (state == Pieces::Model::State::kReady && wet->shapes.size() == shapes.size()) {
                        model = std::move(wet);
                    }
                }

                Plant plant;
                plant.ref = ref->GetHandle();
                plant.formID = formID;
                plant.root.reset(root);
                plant.switchNode.reset(switchNode);
                plant.switchIndex = switchNode ? Pieces::SwitchIndex(switchNode) : -1;
                plant.model = std::move(model);
                plant.category = category;
                plant.nirnroot = nirnroot;
                plant.shapes.resize(shapes.size());

                plant.lightingEligible = category == Category::kPlant ||
                    (category == Category::kStatic && !cliff &&
                        (path.starts_with("plants\\") || path.starts_with("plants/") ||
                            path.contains("\\plants\\") || path.contains("/plants/")));
                const bool keepLighting = plant.lightingEligible && s.plantLighting.load(std::memory_order_relaxed);
                const auto* cell = keepLighting ? ref->GetParentCell() : nullptr;
                const bool interior = cell && cell->IsInteriorCell();
                for (std::size_t i = 0; i < shapes.size(); ++i) {
                    plant.shapes[i].geom.reset(shapes[i]);
                    plant.shapes[i].parent.reset(shapes[i]->parent);
                    plant.shapes[i].keepLighting = keepLighting;
                    plant.shapes[i].interior = interior;
                }
                plant.pieces.resize(plant.model->result.pieces.size());
                plant.activeMask.assign(plant.pieces.size(), 0);
                plant.refWater = WaterLevel(ref);
                if (debug) {
                    SKSE::log::info("track {:08X} {} ({}, {} pieces{}{})", formID, plant.model->path,
                        category == Category::kTree ? "tree" : (category == Category::kPlant ? "plant" : "static"), plant.pieces.size(),
                        plant.model->aquatic ? ", read for water" : "",
                        plant.refWater > -1.0e7f && plant.refWater > root->worldBound.center.z - root->worldBound.radius ?
                            fmt::format(", water surface {:.0f}, plant {:.0f} to {:.0f}", plant.refWater, root->worldBound.center.z - root->worldBound.radius,
                                root->worldBound.center.z + root->worldBound.radius) :
                            std::string());
                }
                g_plants.emplace(formID, std::move(plant));
            }

            for (auto it = g_plants.begin(); it != g_plants.end();) {
                auto&      plant = it->second;
                const auto ref = plant.ref.get();
                const bool gone = !ref || ref->Get3D() != plant.root.get();
                const bool lodChanged = plant.switchNode && Pieces::SwitchIndex(plant.switchNode.get()) != plant.switchIndex;
                const bool off = !CategoryEnabled(plant.category);
                const bool farAway = plant.activeTop == 0 && !NearAnyActor(plant.root->worldBound, a_actors, 400.0f);
                if (gone || lodChanged || off || farAway || !Pieces::ShapesCurrent(*plant.model, plant.shapes)) {
                    ReleasePlant(plant);
                    if (debug && (gone || lodChanged || off)) {
                        SKSE::log::info("untrack {:08X} {} ({})", plant.formID, plant.model->path,
                            gone ? "3D gone" : (lodChanged ? "detail level changed" : "category off"));
                    }
                    it = g_plants.erase(it);
                } else {
                    plant.refWater = WaterLevel(ref.get());

                    const float surface = std::max(plant.refWater, plant.swimWater);
                    if (!plant.model->aquatic && plant.activeTop == 0 && s.underwater.load(std::memory_order_relaxed) &&
                        Submerged(*plant.model, plant.root->world, surface)) {
                        std::vector<RE::BSTriShape*> shapes;
                        for (const auto& shape : plant.shapes) {
                            shapes.push_back(shape.geom.get());
                        }
                        const auto wet = Pieces::FindModel(plant.root.get(), shapes, plant.model->path, plant.model->grown, plant.nirnroot, true);
                        if (wet && wet->state.load(std::memory_order_acquire) == Pieces::Model::State::kReady) {
                            if (g_wetSurface.size() > 4096) {
                                g_wetSurface.clear();
                            }
                            g_wetSurface[plant.formID] = surface;
                            if (debug) {
                                SKSE::log::info("under water {:08X} {}: read again for water (surface {:.0f})", plant.formID, plant.model->path, surface);
                            }
                            ReleasePlant(plant);
                            it = g_plants.erase(it);
                            continue;
                        }
                    }
                    ++it;
                }
            }
        }

        struct KindParams
        {
            float frequency;
            float maxAngle;
            float damping;
            float yield{ 1.0f };
        };

        KindParams ParamsOf(const Analysis::Piece& a_piece)
        {
            if (a_piece.cliffIvy) {
                const float flex = std::min(1.0f, 100.0f / std::max(a_piece.reach, 1.0f));
                return { 1.7f, 27.0f * flex, 0.9f, flex };
            }
            if (a_piece.kind != Analysis::Kind::kWood && a_piece.axis.z < -0.7f) {
                return { 0.95f, 50.0f, 0.6f };
            }
            switch (a_piece.kind) {
            case Analysis::Kind::kWood:
                {
                    KindParams p{ 1.9f, 22.0f, 0.85f };
                    if (a_piece.thickness > 0.0f) {
                        const float slim = kWoodRadius / a_piece.thickness;
                        const float flex = std::clamp(slim * slim, 0.15f, 1.4f);
                        p.maxAngle *= flex;
                        p.yield = std::min(flex, 1.0f);
                        p.frequency *= std::clamp(std::sqrt(1.0f / slim), 0.8f, 1.7f);
                        if (a_piece.loose) {
                            p.maxAngle *= kLooseLimb;
                            p.yield *= kLooseLimb;
                        }
                    }
                    return p;
                }
            case Analysis::Kind::kStiff:
                {
                    KindParams p{ 3.0f, 30.0f, 1.15f };
                    if (a_piece.parent < 0 && a_piece.axis.z > 0.7f && a_piece.length > kStemLength) {
                        const float f = std::clamp(kStemLength / a_piece.length, 0.25f, 1.0f);
                        p.maxAngle *= f;
                        p.yield *= f;
                    }
                    return p;
                }
            default:
                return { 2.4f, 55.0f, 1.0f };
            }
        }

        bool CeilingHeight(const Plant& a_plant, const Vec& a_from, const Vec& a_to, float& a_height)
        {
            const auto ref = a_plant.ref.get();
            auto*      cell = ref ? ref->GetParentCell() : nullptr;
            auto*      world = cell ? cell->GetbhkWorld() : nullptr;
            if (!world) {
                return false;
            }
            const float havok = RE::bhkWorld::GetWorldScale();
            Vec         from = a_from;
            for (int tries = 0; tries < 3; ++tries) {
                const Vec   span = a_to - from;
                const float length = Len(span);
                if (length < 6.0f) {
                    return false;
                }
                RE::bhkPickData pick;
                pick.rayInput.from = RE::hkVector4(from.x * havok, from.y * havok, from.z * havok, 0.0f);
                pick.rayInput.to = RE::hkVector4(a_to.x * havok, a_to.y * havok, a_to.z * havok, 0.0f);
                pick.rayInput.filterInfo.SetCollisionLayer(RE::COL_LAYER::kLOS);
                {
                    RE::BSReadLockGuard lock(world->worldLock);
                    world->PickObject(pick);
                }
                if (!pick.rayOutput.HasHit()) {
                    return false;
                }
                const Vec   hit = from + span * std::clamp(pick.rayOutput.hitFraction, 0.0f, 1.0f);
                const auto* body = pick.rayOutput.rootCollidable;
                const auto  layer = body->GetCollisionLayer();
                const bool  solid = layer == RE::COL_LAYER::kStatic || layer == RE::COL_LAYER::kAnimStatic || layer == RE::COL_LAYER::kTerrain ||
                                    layer == RE::COL_LAYER::kGround || layer == RE::COL_LAYER::kTrees || layer == RE::COL_LAYER::kTransparent;

                if (solid && RE::TESHavokUtilities::FindCollidableRef(*body) != ref.get()) {
                    a_height = hit.z;
                    return true;
                }
                from = hit + span * (3.0f / length);
            }
            return false;
        }

        void PlacePivots(Plant& a_plant, std::uint32_t a_top)
        {
            auto&                  model = *a_plant.model;
            const auto&            defs = model.result.pieces;
            const RE::NiTransform& rw = a_plant.root->world;
            const float            scale = std::max(rw.scale, 0.01f);
            for (std::uint32_t i = 0; i < defs.size(); ++i) {
                if (model.topOf[i] == a_top) {
                    a_plant.pieces[i].pivot = V(defs[i].pivot);
                    a_plant.pieces[i].locked = false;
                }
            }

            const auto& top = defs[a_top];
            const Vec   topAxis = rw.rotate * V(top.axis);
            if (!model.result.hanging || topAxis.z > -0.5f || top.reach < 12.0f) {
                return;
            }
            const Vec root = rw * V(top.pivot);
            const Vec end = rw * (V(top.pivot) + V(top.axis) * top.reach);
            float     height = 0.0f;
            if (!CeilingHeight(a_plant, end, root, height) || height > root.z - 2.0f) {
                return;
            }

            if ((root.z - height) > 0.7f * (root.z - end.z)) {
                return;
            }
            for (std::uint32_t i = 0; i < defs.size(); ++i) {
                if (model.topOf[i] != a_top) {
                    continue;
                }
                const auto& def = defs[i];
                auto&       st = a_plant.pieces[i];
                const Vec   axis = rw.rotate * V(def.axis);
                const Vec   pivot = rw * V(def.pivot);
                if (axis.z > -0.3f || pivot.z <= height + 1.0f) {
                    continue;
                }
                const float shift = (pivot.z - height) / -axis.z / scale;
                if (shift > 0.85f * std::max(def.length, 1.0f)) {
                    st.locked = true;
                } else {
                    st.pivot = V(def.pivot) + V(def.axis) * shift;
                }
            }
            if (GetSettings().debug.load(std::memory_order_relaxed)) {
                std::uint32_t locked = 0;
                for (std::uint32_t i = 0; i < defs.size(); ++i) {
                    locked += model.topOf[i] == a_top && a_plant.pieces[i].locked ? 1 : 0;
                }
                SKSE::log::info("ceiling {:08X} {}: piece {} comes out {:.0f} below its root ({} of its segments inside)", a_plant.formID, model.path,
                    a_top, root.z - height, locked);
            }
        }

        void Wake(Plant& a_plant, const std::vector<std::uint32_t>& a_tops)
        {
            if (a_tops.empty() || (!a_plant.activeTop && !Pieces::ShapesCurrent(*a_plant.model, a_plant.shapes))) {
                return;
            }
            const auto  start = std::chrono::steady_clock::now();
            auto&       model = *a_plant.model;
            const auto& pieces = model.result.pieces;
            static thread_local std::vector<std::uint8_t> waking;
            waking.assign(pieces.size(), 0);
            for (const auto top : a_tops) {
                waking[top] = 1;
            }
            auto family = [&](std::uint32_t i) { return waking[model.topOf[i]] != 0; };
            for (std::uint32_t i = 0; i < pieces.size(); ++i) {
                if (family(i)) {
                    a_plant.activeMask[i] = 1;
                }
            }
            Pieces::UpdateRest(model, a_plant.shapes, a_plant.activeMask);
            bool          again = false;
            std::uint32_t woken = 0;
            for (std::uint32_t i = 0; i < pieces.size(); ++i) {
                if (!family(i)) {
                    continue;
                }
                auto& st = a_plant.pieces[i];
                st = PieceState{};
                if (waking[model.topOf[i]] == 1 && Pieces::MakeClones(model, a_plant.shapes, i, st.clones)) {
                    st.active = true;
                    ++g_activePieces;
                    ++woken;
                } else {
                    waking[model.topOf[i]] = 2;
                    Pieces::ReleaseClones(st.clones, a_plant.model);
                    a_plant.activeMask[i] = 0;
                    again = true;
                    if (GetSettings().debug.load(std::memory_order_relaxed)) {
                        SKSE::log::warn("{:08X} {}: piece {} could not be drawn on its own", a_plant.formID, model.path, i);
                    }
                }
            }
            for (const auto top : a_tops) {
                if (waking[top] == 1 && a_plant.pieces[top].active) {
                    ++a_plant.activeTop;
                    PlacePivots(a_plant, top);
                    continue;
                }
                a_plant.pieces[top].blocked = true;

                for (std::uint32_t i = 0; i < pieces.size(); ++i) {
                    if (model.topOf[i] == top && a_plant.pieces[i].active) {
                        Pieces::ReleaseClones(a_plant.pieces[i].clones, a_plant.model);
                        a_plant.pieces[i].active = false;
                        a_plant.activeMask[i] = 0;
                        --g_activePieces;
                        --woken;
                        again = true;
                    }
                }
            }
            if (again) {
                Pieces::UpdateRest(model, a_plant.shapes, a_plant.activeMask);
            }
            g_statWoken += woken;
            g_statWokenMost = std::max(g_statWokenMost, woken);
            g_wakeWorstUs = std::max(g_wakeWorstUs, std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count());
        }

        void Sleep(Plant& a_plant, const std::vector<std::uint32_t>& a_tops)
        {
            if (a_tops.empty()) {
                return;
            }
            auto&       model = *a_plant.model;
            const auto& pieces = model.result.pieces;
            static thread_local std::vector<std::uint8_t> resting;
            resting.assign(pieces.size(), 0);
            for (const auto top : a_tops) {
                resting[top] = 1;
                if (a_plant.activeTop > 0) {
                    --a_plant.activeTop;
                }
            }
            for (std::uint32_t i = 0; i < pieces.size(); ++i) {
                if (resting[model.topOf[i]] && a_plant.pieces[i].active) {
                    Pieces::ReleaseClones(a_plant.pieces[i].clones, a_plant.model);
                    a_plant.pieces[i].active = false;
                    a_plant.activeMask[i] = 0;
                    if (g_activePieces > 0) {
                        --g_activePieces;
                    }
                }
            }
            Pieces::UpdateRest(model, a_plant.shapes, a_plant.activeMask);
        }

        void DrawLitPlant(Plant& a_plant)
        {
            const auto& root = a_plant.root->world;
            for (auto& shape : a_plant.shapes) {
                if (!shape.bend) {
                    continue;
                }
                const auto& world = shape.geom->world;
                const auto inverse = Pieces::Inverse(world);
                RE::NiTransform toShape;
                toShape.rotate = inverse.rotate * root.rotate;
                toShape.translate = (inverse.rotate * (root.translate - world.translate)) * inverse.scale;
                toShape.scale = inverse.scale * root.scale;
                for (std::size_t i = 0; i < a_plant.pieces.size(); ++i) {
                    const auto& st = a_plant.pieces[i];
                    if (!st.active || shape.bend->vertices[i].empty()) {
                        continue;
                    }
                    const auto local = Pieces::ToWorld(st.motion, toShape);
                    shape.bend->Move(i, shape.rest.front()->ts.rawVertexData, [&](float& x, float& y, float& z) {
                        const auto p = Xf(local, Vec(x, y, z));
                        x = p.x;
                        y = p.y;
                        z = p.z;
                    });
                }
                Pieces::UploadBend(shape);
            }
        }

        void SimulatePlant(Plant& a_plant, float a_dt, const std::vector<ActorInfo>& a_actors, const Vec& a_playerPos)
        {
            const auto& s = GetSettings();
            const float strength = s.strength.load(std::memory_order_relaxed);
            const float stiffness = s.stiffness.load(std::memory_order_relaxed);
            const float releaseDamping = s.releaseDamping.load(std::memory_order_relaxed);
            const float debugBend = s.debugBend.load(std::memory_order_relaxed);
            const bool  debug = s.debug.load(std::memory_order_relaxed);
            const auto  maxPieces = static_cast<std::uint32_t>(std::max(0, s.maxPieces.load(std::memory_order_relaxed)));

            auto&                  model = *a_plant.model;
            const auto&            defs = model.result.pieces;
            const RE::NiTransform& rw = a_plant.root->world;
            const float            scale = std::max(rw.scale, 0.01f);
            const RE::NiTransform  inv = Pieces::Inverse(rw);
            const Vec              worldCentre = rw * model.boundCenter;
            const float            worldRadius = model.boundRadius * scale;
            const float            skin = (kSkin + std::max(0.0f, strength - 1.0f) * kExtraReach) / scale;

            const float smallMul = 1.0f + (s.smallStrength.load(std::memory_order_relaxed) - 1.0f) * model.smallPlant;
            const float hangMul = s.hangStrength.load(std::memory_order_relaxed);
            const float treeMul = a_plant.category == Category::kTree ? s.treeStrength.load(std::memory_order_relaxed) : 1.0f;
            auto        strengthOf = [&](const Analysis::Piece& a_def) {
                const bool hangs = model.result.hanging ||
                                   (!model.grown && (a_def.hinged || a_def.chain || (a_def.kind != Analysis::Kind::kWood && a_def.axis.z < -0.7f)));
                return strength * (hangs ? hangMul : smallMul * treeMul);
            };

            const bool    waterOn = s.underwater.load(std::memory_order_relaxed);

            const bool    wetBefore = waterOn && std::max(a_plant.refWater, a_plant.swimWater) > worldCentre.z - worldRadius;
            Capsule       caps[kMaxCapsules];
            std::uint32_t capCount = 0;
            for (const auto& a : a_actors) {
                const Vec c = ClosestOnSegment(a.a0, a.a1, worldCentre);
                const bool swims = waterOn && a.surface > -RE::NI_INFINITY;
                if (Len(c - worldCentre) > worldRadius + a.radius + skin * scale + 30.0f + (wetBefore || swims ? kWakeReach : 0.0f) || capCount >= std::size(caps)) {
                    continue;
                }
                if (waterOn && a.surface > a_plant.swimWater) {
                    a_plant.swimWater = a.surface;
                }
                caps[capCount] = { inv * a.a0, inv * a.a1, a.radius / scale };
                caps[capCount].bodyVel = (inv.rotate * a.bodyVel) * inv.scale;
                if (a.kick) {
                    caps[capCount].vel = inv * (a.a0 + a.vel) - caps[capCount].a0;
                    caps[capCount].kick = true;
                    caps[capCount].blast = a.blast / scale;
                    caps[capCount].limit = a.limit;
                    caps[capCount].stream = a.stream;
                    caps[capCount].press = a.press;
                }
                caps[capCount].body = a.body;
                ++capCount;
            }

            auto kickOnly = [&](std::uint32_t c) { return caps[c].kick && !caps[c].press; };

            const float surface = std::max(a_plant.refWater, a_plant.swimWater);
            const bool  wet = waterOn && surface > worldCentre.z - worldRadius;
            const float wakeReach = wet ? kWakeReach : 0.0f;
            const bool  forced = debugBend != 0.0f && HorizDist(worldCentre, a_playerPos) < kDebugRange + worldRadius;
            if (capCount == 0 && a_plant.activeTop == 0 && !forced) {
                return;
            }
            a_plant.logCooldown = std::max(0.0f, a_plant.logCooldown - a_dt);

            static thread_local std::vector<std::uint8_t> reached;
            static thread_local std::vector<std::uint8_t> living;
            reached.assign(defs.size(), 0);
            living.assign(defs.size(), 0);
            bool anyReached = false;

            auto wakeOf = [&](const Capsule& a_cap, bool a_under) {
                if (!a_under || Dot(a_cap.bodyVel, a_cap.bodyVel) * scale * scale <= 400.0f) {
                    return 0.0f;
                }
                const float low = std::min((rw * a_cap.a0).z, (rw * a_cap.a1).z) - a_cap.radius * scale;
                return low < surface ? wakeReach / scale : 0.0f;
            };

            auto familyUnder = [&](const Analysis::Piece& a_def) { return wet && (rw * V(a_def.treeBoundCenter)).z - a_def.treeBoundRadius * scale < surface; };
            auto pieceUnder = [&](const Analysis::Piece& a_def) { return wet && (rw * V(a_def.boundCenter)).z + a_def.boundRadius * scale < surface - kWaterMargin; };

            auto flowReaches = [&](const Analysis::Piece& a_def, const Capsule& a_cap) {
                const Vec mid = V(a_def.pivot) + V(a_def.axis) * (0.6f * std::max(a_def.reach, a_def.length));
                return !a_cap.kick && Len(mid - ClosestOnSegment(a_cap.a0, a_cap.a1, mid)) - a_cap.radius < kWakeReach / scale;
            };
            for (std::uint32_t i = 0; i < defs.size(); ++i) {
                if (defs[i].parent >= 0 || a_plant.pieces[i].active || a_plant.pieces[i].blocked) {
                    continue;
                }
                if (forced) {
                    reached[i] = 2;
                    living[i] = 1;
                    continue;
                }
                const Vec centre = V(defs[i].treeBoundCenter);
                for (std::uint32_t c = 0; c < capCount; ++c) {
                    if (Len(ClosestOnSegment(caps[c].a0, caps[c].a1, centre) - centre) <
                        defs[i].treeBoundRadius + caps[c].radius + skin + (defs[i].thickness > 0.0f ? kLimbReach / scale : 0.0f) +
                            Rules::IvyReach(defs[i].cliffIvy, kickOnly(c), scale) + wakeOf(caps[c], familyUnder(defs[i]))) {
                        reached[i] = 1;
                        anyReached = true;
                        break;
                    }
                }
            }
            if (anyReached) {
                for (std::uint32_t k = 0; k < defs.size(); ++k) {
                    const auto top = model.topOf[k];
                    if (reached[top] == 0 || living[top]) {
                        continue;
                    }
                    if (a_plant.pieces[k].locked) {
                        continue;
                    }
                    const auto& def = defs[k];
                    float       reach = std::min(def.sampleRadius, 14.0f) * 0.6f + skin;
                    if (def.thickness > 0.0f) {
                        const float slim = kWoodRadius / def.thickness;
                        reach += kLimbReach * std::clamp(slim * slim, 0.15f, 1.0f) / scale;
                    }
                    const bool under = pieceUnder(def);
                    for (const auto& sample : def.samples) {
                        const Vec x = V(sample);
                        for (std::uint32_t c = 0; c < capCount; ++c) {
                            if (caps[c].body && reached[top] == 2) {
                                continue;
                            }
                            if (Len(x - ClosestOnSegment(caps[c].a0, caps[c].a1, x)) < caps[c].radius + reach +
                                Rules::IvyReach(def.cliffIvy, kickOnly(c), scale) + wakeOf(caps[c], under && flowReaches(def, caps[c]))) {
                                reached[top] = 2;
                                if (!caps[c].body) {
                                    living[top] = 1;
                                    break;
                                }
                            }
                        }
                        if (living[top]) {
                            break;
                        }
                    }
                }
            }
            static thread_local std::vector<std::uint32_t> tops;
            tops.clear();
            {
                auto       remaining = maxPieces - std::min(g_activePieces, maxPieces);
                const auto bodyShare = maxPieces / 2;
                auto       bodyRemaining = bodyShare - std::min(g_activePieces, bodyShare);
                for (std::uint32_t i = 0; i < defs.size(); ++i) {
                    if (reached[i] == 2 && Rules::ReserveFamilyFor(!living[i], model.familySize[i], remaining, bodyRemaining)) {
                        tops.push_back(i);
                    }
                }
            }
            Wake(a_plant, tops);
            if (a_plant.activeTop == 0) {
                return;
            }

            for (std::uint32_t i = 0; i < defs.size(); ++i) {
                auto& st = a_plant.pieces[i];
                if (!st.active) {
                    continue;
                }
                st.motion = PieceMotion(defs[i], st.theta, st.pivot);
                st.rockScale = 1.0f;
                st.tilt = st.theta;
                if (defs[i].parent >= 0) {
                    st.motion = Pieces::Compose(a_plant.pieces[defs[i].parent].motion, st.motion);
                    st.tilt += a_plant.pieces[defs[i].parent].tilt;
                }
                st.push = Vec();
                st.jet = Vec();
                st.pushWeight = 0.0f;
                st.contact = false;

                st.water = pieceUnder(defs[i]);
            }
            if (wet && debug && !a_plant.waterLogged) {
                std::uint32_t under = 0, awake = 0;
                for (const auto& st : a_plant.pieces) {
                    awake += st.active ? 1 : 0;
                    under += st.active && st.water ? 1 : 0;
                }
                if (under > 0) {
                    a_plant.waterLogged = true;
                    SKSE::log::info("under water {:08X} {}: surface {:.0f} ({}), {} of {} awake pieces below it", a_plant.formID, model.path, surface,
                        a_plant.swimWater > a_plant.refWater ? "a body swims here" : "the game's water for the reference", under, awake);
                }
            }

            float deepest = 0.0f;
            for (std::uint32_t i = 0; i < defs.size() && capCount > 0; ++i) {
                auto& st = a_plant.pieces[i];
                if (!st.active) {
                    continue;
                }
                if (st.locked) {
                    continue;
                }
                const auto& def = defs[i];
                auto*       parentState = def.parent >= 0 ? &a_plant.pieces[def.parent] : nullptr;
                const Vec   pivot = parentState ? Xf(parentState->motion, st.pivot) : st.pivot;
                const Vec   axis = parentState ? parentState->motion.a * V(def.axis) : V(def.axis);
                const float soft = std::max(0.25f * def.length, 6.0f);

                struct Up
                {
                    PieceState* st;
                    Vec         pivot, axis;
                    float       soft, weight;
                    bool        shear;
                };
                Up    ups[kMaxUp];
                int   upCount = 0;
                int   links = 1;
                float weight = 1.0f;
                for (auto child = static_cast<std::int32_t>(i), a = def.parent; a >= 0 && upCount < kMaxUp; child = a, a = defs[a].parent) {
                    weight *= defs[child].chain ? 1.0f : kParentShare;
                    if (weight < 0.1f) {
                        break;
                    }
                    auto& as = a_plant.pieces[a];
                    if (!as.active || as.locked) {
                        continue;
                    }
                    const auto* above = defs[a].parent >= 0 ? &a_plant.pieces[defs[a].parent] : nullptr;
                    ups[upCount++] = { &as, above ? Xf(above->motion, as.pivot) : as.pivot, above ? above->motion.a * V(defs[a].axis) : V(defs[a].axis),
                        std::max(0.25f * defs[a].length, 6.0f), weight, defs[a].shear };
                    links += defs[child].chain ? 1 : 0;
                }
                const float gain = links > 1 ? 1.6f / (static_cast<float>(links) + 0.6f) : 1.0f;
                const float sampleRadius = std::min(def.sampleRadius, 14.0f) * 0.6f;
                float       limbReach = 0.0f;
                if (def.thickness > 0.0f) {
                    const float slim = kWoodRadius / def.thickness;
                    limbReach = kLimbReach * std::clamp(slim * slim, 0.15f, 1.0f) / scale;
                }

                std::uint8_t  close[kMaxCapsules];
                std::uint32_t nearCount = 0;
                if (capCount > 8) {
                    const Vec   centre = Xf(st.motion, V(def.boundCenter));
                    float       norm = 0.0f;
                    for (int row = 0; row < 3; ++row) {
                        for (int col = 0; col < 3; ++col) {
                            norm += st.motion.a.entry[row][col] * st.motion.a.entry[row][col];
                        }
                    }
                    const float spread = def.boundRadius * std::sqrt(norm) + 2.0f / scale;
                    for (std::uint32_t c = 0; c < capCount; ++c) {
                        const float reach = caps[c].radius + sampleRadius + skin + limbReach + Rules::IvyReach(def.cliffIvy, kickOnly(c), scale);
                        if (Len(ClosestOnSegment(caps[c].a0, caps[c].a1, centre) - centre) < reach + spread) {
                            close[nearCount++] = static_cast<std::uint8_t>(c);
                        }
                    }
                } else {
                    for (std::uint32_t c = 0; c < capCount; ++c) {
                        close[nearCount++] = static_cast<std::uint8_t>(c);
                    }
                }
                for (const auto& sample : def.samples) {
                    const Vec x = Xf(st.motion, V(sample));
                    for (std::uint32_t n = 0; n < nearCount; ++n) {
                        const std::uint32_t c = close[n];
                        const Vec   onAxis = ClosestOnSegment(caps[c].a0, caps[c].a1, x);
                        Vec         d = x - onAxis;
                        float       dist = Len(d);
                        const float reach = caps[c].radius + sampleRadius + skin + limbReach + Rules::IvyReach(def.cliffIvy, kickOnly(c), scale);
                        if (dist >= reach) {
                            continue;
                        }
                        if (dist < 1e-3f) {
                            d = Cross(axis, caps[c].a1 - caps[c].a0);
                            dist = Len(d);
                            if (dist < 1e-3f) {
                                continue;
                            }
                            d = d * (1e-3f / dist);
                            dist = 1e-3f;
                        }
                        if (caps[c].kick) {
                            const Vec lv = def.shear ? axis * Dot(x - pivot, axis) : x - pivot;
                            const Vec v = caps[c].blast > 0.0f ? d * (caps[c].blast * (1.0f - dist / reach) / dist) : caps[c].vel;
                            const Vec k = Cross(lv, v) * (gain / (Dot(lv, lv) + soft * soft));
                            if (caps[c].stream) {
                                if (Dot(k, k) > Dot(st.jet, st.jet)) {
                                    st.jet = k;
                                    st.jetLimit = caps[c].limit;
                                    st.contact = true;
                                }
                            } else if (Dot(k, k) > Dot(st.kick, st.kick)) {
                                st.kick = k;
                                st.kickLimit = caps[c].limit;
                            }
                            if (!caps[c].press) {
                                continue;
                            }
                        }
                        const float pen = reach - dist;
                        Vec move = d * (pen / dist);
                        if (def.cliffIvy) {
                            const Vec normal = d / dist;
                            const Vec across = Cross(axis, normal);
                            move = Rules::BrushIvy(normal, across, Dot(V(def.boundCenter) - onAxis, across), pen);
                        }
                        deepest = std::max(deepest, pen);
                        const Vec lever = def.shear ? axis * Dot(x - pivot, axis) : x - pivot;
                        st.push += Cross(lever, move) * (gain * pen / (Dot(lever, lever) + soft * soft));
                        st.pushWeight += pen;
                        st.contact = true;
                        for (int u = 0; u < upCount; ++u) {
                            const auto& up = ups[u];
                            const Vec   pl = up.shear ? up.axis * Dot(x - up.pivot, up.axis) : x - up.pivot;
                            up.st->push += Cross(pl, move) * (gain * up.weight * pen / (Dot(pl, pl) + up.soft * up.soft));
                            up.st->pushWeight += up.weight * pen;
                            up.st->contact = true;
                        }
                    }
                }
            }

            if (wet) {
                const float decay = std::exp(-a_dt / kWakeTime);
                const float wakeModel = kWakeReach / scale;
                for (std::uint32_t i = 0; i < defs.size(); ++i) {
                    auto& st = a_plant.pieces[i];
                    if (!st.active || !st.water) {
                        st.flow = Vec();
                        continue;
                    }
                    const auto& def = defs[i];
                    const Vec   mid = Xf(st.motion, V(def.pivot) + V(def.axis) * (0.6f * std::max(def.reach, def.length)));
                    Vec         now;
                    for (std::uint32_t c = 0; c < capCount; ++c) {
                        if (caps[c].kick) {
                            continue;
                        }
                        const float excess = Len(mid - ClosestOnSegment(caps[c].a0, caps[c].a1, mid)) - caps[c].radius;
                        float       w = std::clamp(1.0f - excess / wakeModel, 0.0f, 1.0f);
                        w *= w;
                        if (const Vec v = caps[c].bodyVel * w; Dot(v, v) > Dot(now, now)) {
                            now = v;
                        }
                    }
                    st.flow = Dot(now, now) >= Dot(st.flow, st.flow) * decay * decay ? now : st.flow * decay;
                }
            }

            static thread_local std::vector<Vec>           shaken;
            static thread_local std::vector<std::uint32_t> pushed;
            shaken.assign(defs.size(), Vec());
            a_plant.shakeLogCooldown = std::max(0.0f, a_plant.shakeLogCooldown - a_dt);
            if (model.thinTrunk > 0.0f && capCount > 0 && !forced) {
                pushed.clear();
                for (std::uint32_t i = 0; i < defs.size(); ++i) {
                    const auto& st = a_plant.pieces[i];
                    if (defs[i].parent < 0 && st.active && st.contact && Len(st.theta) > 0.5f * kDegToRad) {
                        pushed.push_back(i);
                    }
                }
                const float   range = kShakeRange / scale;
                std::uint32_t woken = 0;
                tops.clear();
                const auto shakeLimit = maxPieces - maxPieces / 4;
                auto remaining = shakeLimit - std::min(g_activePieces, shakeLimit);
                for (std::uint32_t k = 0; k < defs.size() && !pushed.empty(); ++k) {
                    auto& st = a_plant.pieces[k];
                    if (defs[k].parent >= 0 || st.blocked || st.locked || (st.active && st.contact)) {
                        continue;
                    }
                    Vec   sum;
                    float total = 0.0f, nearest = 0.0f;
                    for (const auto j : pushed) {
                        const float w = 1.0f - Len(V(defs[k].pivot) - V(defs[j].pivot)) / range;
                        if (w > 0.0f) {
                            sum += a_plant.pieces[j].theta * w;
                            total += w;
                            nearest = std::max(nearest, w);
                        }
                    }
                    if (total <= 0.0f) {
                        continue;
                    }
                    Vec       lean = sum * (model.thinTrunk * kShake * nearest / total);
                    const Vec axis = V(defs[k].axis);
                    lean -= axis * (Dot(lean, axis) * (defs[k].shear ? 1.0f : 0.65f));
                    if (!st.active) {
                        if (Len(lean) < kShakeWake * kDegToRad || tops.size() >= kShakeWakesPerTick ||
                            !Rules::ReserveFamily(model.familySize[k], remaining)) {
                            continue;
                        }
                        tops.push_back(k);
                    }
                    shaken[k] = lean;
                }
                Wake(a_plant, tops);
                for (const auto k : tops) {
                    woken += a_plant.pieces[k].active ? 1 : 0;
                }
                if (woken > 0 && debug && a_plant.shakeLogCooldown <= 0.0f) {
                    a_plant.shakeLogCooldown = 2.0f;
                    SKSE::log::info("shake {:08X} {}: {} branches pushed, {} more woken to sway with them", a_plant.formID, model.path, pushed.size(), woken);
                }
            }

            const int   steps = std::clamp(static_cast<int>(std::ceil(a_dt * 120.0f)), 1, 8);
            const float h = a_dt / static_cast<float>(steps);
            for (std::uint32_t i = 0; i < defs.size(); ++i) {
                auto& st = a_plant.pieces[i];
                if (!st.active) {
                    continue;
                }
                if (st.locked) {
                    continue;
                }
                const auto& def = defs[i];
                const auto  kp = ParamsOf(def);
                const Vec   axis = V(def.axis);
                auto*       parentState = def.parent >= 0 ? &a_plant.pieces[def.parent] : nullptr;

                const float span = std::max({ def.length, def.reach, 20.0f });
                const float w0 = kTwoPi * kp.frequency * stiffness * (def.parent >= 0 ? 1.25f : 1.0f) * std::clamp(std::sqrt(90.0f / span), 0.5f, 1.6f);
                const float mine = strengthOf(def);
                const float maxAngle = std::min((def.chain ? std::min(kp.maxAngle, kChainAngle) : kp.maxAngle) * mine, 80.0f) * kDegToRad;

                const bool plumb = def.chain && parentState && (model.result.hanging || !model.grown || def.hinged || def.axis.z < -0.7f);
                Vec        rest = plumb ? parentState->tilt * -kPlumb : shaken[i];
                if (model.aquatic && st.water && def.chain && parentState) {
                    rest = parentState->tilt * -kBuoyancy;
                }

                Vec  target = st.theta;
                bool contact = st.contact && st.pushWeight > 0.0f;
                if (contact) {
                    Vec want = st.push * (std::min(mine, 1.0f) * kp.yield / st.pushWeight);
                    if (parentState && !defs[def.parent].shear) {
                        want = parentState->motion.a.Transpose() * want;
                    }
                    want -= axis * (Dot(want, axis) * (def.shear ? 1.0f : 0.65f));
                    target = st.theta + want;
                } else if (Dot(st.jet, st.jet) > 0.0f) {
                    Vec turn = st.jet;
                    if (parentState && !defs[def.parent].shear) {
                        turn = parentState->motion.a.Transpose() * turn;
                    }
                    turn -= axis * (Dot(turn, axis) * (def.shear ? 1.0f : 0.65f));
                    const float rate = Len(turn);
                    if (rate > 1e-5f) {
                        const Vec dir = turn / rate;
                        const auto bend = StreamBend(g_time, a_plant.formID, i,
                            std::min(rate * kp.yield, kKickMax * st.jetLimit), maxAngle);
                        target = dir * bend.lean + Cross(axis, dir) * bend.sway;
                        contact = true;
                    }
                }
                if (forced && (def.parent < 0 || (def.chain && parentState->locked))) {
                    Vec side = Cross(axis, Vec(0.0f, 0.0f, 1.0f));
                    if (Len(side) < 0.2f) {
                        side = Vec(1.0f, 0.0f, 0.0f);
                    }
                    side = side / Len(side);
                    target = side * (debugBend * kDegToRad * std::sin(g_time * 2.0f));
                    contact = true;
                }
                if (parentState) {
                    st.omega -= parentState->deltaOmega * 0.6f;
                }
                if (Dot(st.kick, st.kick) > 0.0f) {
                    Vec k = st.kick * kp.yield;
                    st.kick = Vec();
                    if (parentState && !defs[def.parent].shear) {
                        k = parentState->motion.a.Transpose() * k;
                    }
                    k -= axis * (Dot(k, axis) * (def.shear ? 1.0f : 0.65f));
                    const float rate = Len(k);
                    const float most = kKickMax * std::clamp(st.kickLimit, 0.1f, 4.0f);
                    if (rate > most) {
                        k = k * (most / rate);
                    }
                    if (Len(k) > Len(st.omega)) {
                        st.omega = k;
                    }
                }
                const Vec   before = st.omega;
                const float wc = std::min(std::max(w0 * std::sqrt(kContactGain), kTwoPi * kContactHz), 1.5f / h);

                const float spring = st.water ? w0 * kWaterSlow : w0;
                const float w = contact ? std::sqrt(spring * spring + wc * wc) : spring;
                const float z = contact ? (st.water ? kWaterContactDamping : 0.9f) : (st.water ? kWaterDamping : releaseDamping * kp.damping);
                const float drag = 1.0f / (1.0f + 2.0f * z * w * h);
                Vec         carry;
                if (st.water && Dot(st.flow, st.flow) > 1e-4f) {
                    Vec         u = st.flow;
                    const float speed = Len(u);
                    const Vec   lever = st.motion.a * (axis * (0.6f * std::max(def.reach, def.length)));

                    const float phase = static_cast<float>(a_plant.formID & 255u) * 0.0245437f + static_cast<float>((i * 157u) & 255u) * 0.0245437f;
                    u += Cross(lever / std::max(Len(lever), 1e-3f), u / speed) * (speed * kSwayShare * std::sin(3.0f * g_time + phase));
                    const float soft = std::max(0.25f * def.length, 6.0f);
                    carry = Cross(lever, u) * (kWakeGain / (Dot(lever, lever) + soft * soft));
                    if (parentState && !defs[def.parent].shear) {
                        carry = parentState->motion.a.Transpose() * carry;
                    }
                    carry -= axis * (Dot(carry, axis) * (def.shear ? 1.0f : 0.65f));
                    carry *= 2.0f * kWaterDamping * spring;
                }
                for (int k = 0; k < steps; ++k) {
                    Vec acc = (st.theta - rest) * -(spring * spring) + carry;
                    if (contact) {
                        acc += (target - st.theta) * (wc * wc);
                    }
                    st.omega = (st.omega + acc * h) * drag;
                    st.theta += st.omega * h;
                }
                if (def.shear) {
                    st.theta -= axis * Dot(st.theta, axis);
                }
                if (const float len = Len(st.theta); len > maxAngle && len > 1e-6f) {
                    const Vec dir = st.theta / len;
                    st.theta = dir * maxAngle;
                    st.omega -= dir * std::max(0.0f, Dot(st.omega, dir));
                }

                if (def.cliffIvy) {
                    Analysis::V3 turn{ st.theta.x, st.theta.y, 0 }, velocity{ st.omega.x, st.omega.y, 0 };
                    Analysis::LimitIvy(def, turn, velocity);
                    st.theta = V(turn);
                    st.omega = V(velocity);
                }
                st.deltaOmega = st.omega - before;
                st.contact = contact;
            }

            for (std::uint32_t i = 0; i < defs.size(); ++i) {
                auto& st = a_plant.pieces[i];
                if (!st.active) {
                    continue;
                }
                st.motion = PieceMotion(defs[i], st.theta, st.pivot);
                if (defs[i].parent >= 0) {
                    st.motion = Pieces::Compose(a_plant.pieces[defs[i].parent].motion, st.motion);
                }
                if (!defs[i].rock.empty()) {
                    auto& scaleToRock = a_plant.pieces[model.topOf[i]].rockScale;
                    for (const auto& hit : defs[i].rock) {
                        const Vec q = V(hit.point);
                        const float inward = Dot(q - Xf(st.motion, q), V(hit.normal));
                        if (inward > hit.gap) {
                            scaleToRock = std::min(scaleToRock, hit.gap / inward);
                        }
                    }
                }
            }

            for (std::uint32_t i = 0; i < defs.size(); ++i) {
                auto& st = a_plant.pieces[i];
                if (!st.active) {
                    continue;
                }
                const float fraction = a_plant.pieces[model.topOf[i]].rockScale;
                if (fraction < 1.0f) {
                    for (int row = 0; row < 3; ++row) {
                        for (int col = 0; col < 3; ++col) {
                            const float identity = row == col ? 1.0f : 0.0f;
                            auto& elem = st.motion.a.entry[row][col];
                            elem = identity + fraction * (elem - identity);
                        }
                    }
                    st.motion.b = st.motion.b * fraction;
                }
                if (!st.clones.empty()) {
                    const Affine world = Pieces::ToWorld(st.motion, rw);
                    for (auto& clone : st.clones) {
                        Pieces::MoveClone(clone, a_plant.shapes[clone.shape], world);
                    }
                }
            }
            tops.clear();
            for (std::uint32_t i = 0; i < defs.size(); ++i) {
                if (defs[i].parent >= 0 || !a_plant.pieces[i].active) {
                    continue;
                }
                bool  quiet = true;
                bool  touched = false;
                float peak = 0.0f;
                for (std::uint32_t k = 0; k < defs.size(); ++k) {
                    if (model.topOf[k] != i || !a_plant.pieces[k].active) {
                        continue;
                    }
                    const auto& st = a_plant.pieces[k];
                    quiet = quiet && !st.contact && Len(st.theta) < 0.004f && Len(st.omega) < 0.03f && (!st.water || Dot(st.flow, st.flow) < 4.0f);
                    touched = touched || st.contact;
                    peak = std::max(peak, Len(st.theta));
                }
                auto& top = a_plant.pieces[i];
                top.restTime = quiet ? top.restTime + a_dt : 0.0f;
                if (touched && !forced && a_plant.logCooldown <= 0.0f) {
                    a_plant.logCooldown = 1.0f;
                    ++g_statPushes;
                    char text[200];
                    std::snprintf(text, sizeof(text), "%08X %s: piece %u turned %.0f deg", a_plant.formID, model.path.c_str(), i, peak / kDegToRad);
                    SetLastPushText(text, model.path);
                    if (debug) {
                        SKSE::log::info("push {} ({} piece, {:.0f} long{}, {:.1f} deep)", text,
                            defs[i].cliffIvy ? "cliff ivy" : defs[i].kind == Analysis::Kind::kWood ? "wood" : (defs[i].kind == Analysis::Kind::kStiff ? "stiff" : "leaf"),
                            defs[i].length, defs[i].thickness > 0.0f ? fmt::format(", radius {:.1f}{}", defs[i].thickness, defs[i].loose ? " loose" : "") : std::string(), deepest);
                    }
                }
                if (top.restTime > kRestSeconds && !forced) {
                    tops.push_back(i);
                }
            }
            Sleep(a_plant, tops);
            if (a_plant.activeTop && a_plant.lightingEligible) {
                DrawLitPlant(a_plant);
            }
        }

        void Tick(RE::PlayerCharacter* a_player, float a_delta, bool a_fromFreeCam)
        {
            const auto  tickStart = std::chrono::steady_clock::now();
            const auto& s = GetSettings();
            const bool  debug = s.debug.load(std::memory_order_relaxed);
            g_lastAnyTickNs.store(NowNs(), std::memory_order_relaxed);
            g_status.freeCamTick.store(a_fromFreeCam, std::memory_order_relaxed);

            const float dt = std::clamp(a_delta, 0.0f, 0.1f);
            g_time += dt;
            if (g_time >= kTwoPi) {
                g_time -= kTwoPi;
            }
            auto actors = CollectActors(a_player, dt);

            static std::vector<Projectiles::Push> blows;
            blows.clear();
            if (dt > 0.0f) {
                Projectiles::Collect(a_player->GetPosition(), s.scanRadius.load(std::memory_order_relaxed), dt, blows);
            }

            static std::vector<ActorInfo> dead;
            dead.clear();
            AddDeadBodies(a_player->GetPosition(), dt, dead);
            {
                Grass::Pusher pushers[24];
                std::size_t   count = 0;
                const bool    grass = s.grass.load(std::memory_order_relaxed);
                const bool    grassOn = grass || (s.waterGrass.load(std::memory_order_relaxed) && Grass::AnyWaterGrass());
                if (grassOn) {
                    for (const auto& a : actors) {
                        if (count < std::size(pushers)) {
                            pushers[count] = { a.a0, a.a1, a.radius };
                            pushers[count++].bodyVel = a.bodyVel;
                        }
                    }
                    for (const auto& b : blows) {
                        if (count < std::size(pushers)) {
                            pushers[count++] = { b.a0, b.a1, b.radius, b.vel, b.blast > 0.0f, b.power };
                        }
                    }
                }
                if (grassOn && !dead.empty()) {
                    GrassBodies(dead);
                }
                Grass::Tick(pushers, count, dt, grassOn, !grass);
            }
            const std::size_t bodies = actors.size();
            for (const auto& b : blows) {
                ActorInfo info{ b.a0, b.a1, b.radius };
                info.vel = b.vel;
                info.kick = true;
                info.blast = b.blast;
                info.limit = b.limit;
                info.stream = b.stream;
                actors.push_back(info);
            }

            actors.insert(actors.end(), dead.begin(), dead.end());
            static bool previousLighting = s.plantLighting.load(std::memory_order_relaxed);
            const bool lighting = s.plantLighting.load(std::memory_order_relaxed);
            if (previousLighting != lighting) {
                previousLighting = lighting;
                for (auto it = g_plants.begin(); it != g_plants.end();) {
                    if (it->second.lightingEligible) {
                        ReleasePlant(it->second);
                        it = g_plants.erase(it);
                    } else {
                        ++it;
                    }
                }
                g_rescanTimer = 0.0f;
                SKSE::log::info("Keep plant lighting: {}", lighting);
            }
            if (const auto generation = Blacklist::Generation(); generation != g_blacklistSeen) {
                g_blacklistSeen = generation;
                for (auto it = g_plants.begin(); it != g_plants.end();) {
                    if (it->second.model && Blacklist::Has(it->second.model->path)) {
                        ReleasePlant(it->second);
                        it = g_plants.erase(it);
                    } else {
                        ++it;
                    }
                }
                g_skip.clear();
                g_rescanTimer = 0.0f;
            }
            g_rescanTimer -= dt;
            if (g_rescanTimer <= 0.0f) {
                g_rescanTimer = kRescanInterval;
                const auto scanStart = std::chrono::steady_clock::now();
                if (blows.empty() && g_bodies.empty()) {
                    Rescan(a_player, actors);
                } else {
                    std::vector<ActorInfo> scan;
                    scan.reserve(actors.size());
                    for (const auto& a : actors) {
                        if (!a.body) {
                            scan.push_back(a);
                        }
                    }
                    AddBodySpheres(scan);
                    for (const auto& b : blows) {
                        scan.push_back({ b.a1, b.ahead, b.radius });
                    }
                    Rescan(a_player, scan);
                }
                g_scanWorstUs = std::max(g_scanWorstUs, std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - scanStart).count());
            }
            const Vec     playerPos = a_player->GetPosition();
            std::uint32_t trees = 0, plants = 0, statics = 0;
            for (auto it = g_plants.begin(); it != g_plants.end();) {
                auto&      plant = it->second;
                const auto ref = plant.ref.get();
                if (!ref || (plant.nirnroot && (ref->IsDisabled() || ref->IsDeleted())) ||
                    ref->Get3D() != plant.root.get() || (plant.switchNode && Pieces::SwitchIndex(plant.switchNode.get()) != plant.switchIndex) ||
                    (plant.activeTop && !Pieces::ShapesCurrent(*plant.model, plant.shapes))) {
                    ReleasePlant(plant);
                    it = g_plants.erase(it);
                    continue;
                }
                (plant.category == Category::kTree ? trees : (plant.category == Category::kPlant ? plants : statics)) += 1;
                if (dt > 0.0f) {
                    SimulatePlant(plant, dt, actors, playerPos);
                }
                ++it;
            }
            Pieces::EndFrame();
            DrainHeld(false);

            g_status.actors.store(static_cast<std::uint32_t>(bodies), std::memory_order_relaxed);
            g_status.trees.store(trees, std::memory_order_relaxed);
            g_status.plants.store(plants, std::memory_order_relaxed);
            g_status.statics.store(statics, std::memory_order_relaxed);
            g_status.activePieces.store(g_activePieces, std::memory_order_relaxed);
            g_status.clones.store(Pieces::LiveClones(), std::memory_order_relaxed);
            g_status.models.store(Pieces::ModelCount(), std::memory_order_relaxed);
            g_status.pendingModels.store(Pieces::PendingModels(), std::memory_order_relaxed);

            if (debug) {
                static float reloadTimer = 0.0f;
                reloadTimer += dt;
                if (reloadTimer >= 1.0f) {
                    reloadTimer = 0.0f;
                    ReloadDebugKeys();
                }
                g_statTimer += dt;
                if (g_statTimer >= kStatInterval) {
                    g_statTimer = 0.0f;
                    if (trees || plants || statics) {
                        SKSE::log::info("stats 5s: actors={} tracked={}/{}/{} (tree/plant/static) models={} (+{} waiting) awake pieces={} draws={} (+{} parked, {} held by others) pushes={} tick={:.0f}/{:.0f} us (mean/worst) woken={} (most in one go {}, slowest {:.0f} us) scan worst {:.0f} us freeCam={}",
                            bodies, trees, plants, statics, Pieces::ModelCount(), Pieces::PendingModels(), g_activePieces, Pieces::LiveClones(),
                            Pieces::ParkedClones(), Pieces::LentOut(), g_statPushes, g_tickCount ? g_tickSumUs / static_cast<double>(g_tickCount) : 0.0, g_tickWorstUs,
                            g_statWoken, g_statWokenMost, g_wakeWorstUs, g_scanWorstUs, a_fromFreeCam ? 1 : 0);
                    }
                    if (!g_bodies.empty() || g_statBodyKicks > 0) {
                        SKSE::log::info("dead bodies 5s: followed={} pushing={} knocking capsule-frames={}", g_bodies.size(),
                            g_status.deadBodies.load(std::memory_order_relaxed), g_statBodyKicks);
                    }
                    g_statBodyKicks = 0;
                    Grass::LogStats();
                    Projectiles::LogStats();
                    g_statPushes = 0;
                    g_statWoken = 0;
                    g_statWokenMost = 0;
                    g_wakeWorstUs = 0.0;
                    g_scanWorstUs = 0.0;
                    g_tickSumUs = 0.0;
                    g_tickWorstUs = 0.0;
                    g_tickCount = 0;
                }
                const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - tickStart).count();
                g_tickSumUs += us;
                g_tickWorstUs = std::max(g_tickWorstUs, us);
                ++g_tickCount;
            }
        }

        void PlayerUpdateHook(RE::PlayerCharacter* a_this, float a_delta)
        {
            g_origUpdate(a_this, a_delta);
            if (!a_this) {
                return;
            }
            g_lastPlayerTickNs.store(NowNs(), std::memory_order_relaxed);
            if (GetSettings().enabled.load(std::memory_order_relaxed) && !RidingPaused(a_this)) {
                Tick(a_this, a_delta, false);
            } else {
                if (!g_plants.empty()) {
                    ReleaseAll();
                }
                Grass::Tick(nullptr, 0, 0.0f, false, false);
                Pieces::EndFrame();
                DrainHeld(false);
            }
        }

        void FreeCameraUpdateHook(RE::FreeCameraState* a_this, RE::BSTSmartPointer<RE::TESCameraState>& a_nextState)
        {
            g_origFreeCamUpdate(a_this, a_nextState);
            if (!GetSettings().enabled.load(std::memory_order_relaxed) || g_status.ridingPause.load(std::memory_order_relaxed)) {
                return;
            }
            const auto now = NowNs();
            const auto lastPlayer = g_lastPlayerTickNs.load(std::memory_order_relaxed);
            if (lastPlayer != 0 && now - lastPlayer < 30'000'000) {
                return;
            }
            auto* ui = RE::UI::GetSingleton();
            auto* player = RE::PlayerCharacter::GetSingleton();
            if (!player || !ui || ui->GameIsPaused()) {
                return;
            }
            const auto  lastAny = g_lastAnyTickNs.load(std::memory_order_relaxed);
            const float dt = lastAny > 0 ? std::clamp(static_cast<float>(now - lastAny) * 1e-9f, 1.0f / 240.0f, 0.1f) : (1.0f / 60.0f);
            Tick(player, dt, true);
        }
    }

    Status& GetStatus() { return g_status; }

    std::string GetLastPushModel()
    {
        std::lock_guard lock(g_lastPushLock);
        return g_lastPushModel;
    }

    std::string GetLastPushText()
    {
        std::lock_guard lock(g_lastPushLock);
        return g_lastPushText;
    }

    void Install()
    {
        REL::Relocation<std::uintptr_t> playerVtbl{ RE::VTABLE_PlayerCharacter[0] };

        const bool        vr = REL::Module::IsVR();
        const std::size_t updateSlot = vr ? 0xAF : 0xAD;
        const std::size_t cameraSlot = vr ? 0x04 : 0x03;
        g_origUpdate = reinterpret_cast<UpdateFn>(playerVtbl.write_vfunc(updateSlot, &PlayerUpdateHook));

        REL::Relocation<std::uintptr_t> freeCamVtbl{ RE::VTABLE_FreeCameraState[0] };
        g_origFreeCamUpdate = reinterpret_cast<FreeCamUpdateFn>(freeCamVtbl.write_vfunc(cameraSlot, &FreeCameraUpdateHook));

        g_status.hooked.store(true, std::memory_order_relaxed);
        SKSE::log::info("Hooks installed: PlayerCharacter::Update ({:#x}), FreeCameraState::Update ({:#x})", updateSlot, cameraSlot);
    }

    void Reset()
    {
        ReleaseAll();

        DrainHeld(true);
        Pieces::DropHeld();
        g_lastPlayerTickNs.store(0, std::memory_order_relaxed);
        g_lastAnyTickNs.store(0, std::memory_order_relaxed);
        g_status.freeCamTick.store(false, std::memory_order_relaxed);
    }
}

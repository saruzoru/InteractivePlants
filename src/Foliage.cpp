// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
//
// Finds the plants close to actors, pushes their pieces out of the way and lets them swing back.
//
// A plant model is split into pieces once (Analysis, on a worker thread): boughs, twigs, leaf and needle clusters,
// moss strands. A piece that an actor touches is drawn on its own (Pieces) and turned about the point where it grows
// from its support; leaf clusters turn again on their bough, and a hanging strand is a chain of segments. Nothing
// depends on bone names or a data file, so any tree, bush, dead tree or hanging plant of any mod works the same way.
//
// A strand that hangs out of a ceiling turns where it leaves the ceiling, not at its root inside it: a ray along the
// strand finds that point when the strand wakes.
//
// Addresses used: CommonLibSSE-NG vtables (VTABLE_PlayerCharacter slot 0xAD, VTABLE_FreeCameraState slot 0x03), what
// Pieces.cpp lists, and for the ceiling ray CommonLibSSE-NG's own wrappers: TESObjectCELL::GetbhkWorld
// (RELOCATION_ID(18536, 18995)), bhkWorld::GetWorldScale (231896, 188105), bhkWorld::PickObject (virtual, slot 0x33)
// and TESHavokUtilities::FindCollidableRef. No RELOCATION_ID of our own.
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
        constexpr float kContactGain = 9.0f;      // how hard a touching actor wins against the piece's own spring
        constexpr float kContactHz = 4.5f;        // ... and at least this fast, so slow pieces do not lag behind a runner
        constexpr float kSkin = 6.0f;             // pieces start to give way this far from the body
        constexpr float kExtraReach = 16.0f;      // more room per point of bend amount above 1
        constexpr float kParentShare = 0.5f;      // how much of a push on a leaf cluster reaches its bough
        constexpr float kPlumb = 0.55f;           // how much a segment of a hanging strand falls back to plumb when the strand above it tilts
        constexpr float kChainAngle = 32.0f;      // degrees a segment may turn against the one above it
        constexpr int   kMaxUp = 12;              // levels above a touched piece that feel the push
        constexpr float kWoodRadius = 2.5f;       // a limb this thick (radius, about 3.5 cm) bends the full wood angle
        constexpr float kLimbReach = 9.0f;        // a thin limb gives way this much sooner: its own collision stops the body at its bark
        constexpr float kLooseLimb = 0.75f;       // bend and give of a thick limb that is a mesh island of its own, on top of its thickness
        constexpr float kRestSeconds = 0.75f;     // a piece is handed back to the plant after resting this long
        constexpr float kWakeMargin = 16.0f;      // a piece wakes when a body is this close to touching it (a sprinter moves 8 to 10 a frame)
        constexpr float kShake = 0.45f;           // on a thin trunk: how much of a pushed branch's turn the branches next to it take up
        constexpr float kShakeRange = 220.0f;     // ... falling to nothing this far from it (model units at scale 1)
        constexpr float kKickMax = 9.0f;  // rad/s a swung weapon may give a piece
        constexpr float kStemLength = 80.0f;      // an upright stiff stem longer than this bends less, in proportion
        constexpr float kShakeWake = 1.5f;        // ... and a resting branch wakes for it from this many degrees
        constexpr std::size_t kShakeWakesPerTick = 2;  // ... at most this many of them a tick
        constexpr float kDebugRange = 700.0f;

        float Dot(const Vec& a, const Vec& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
        Vec   Cross(const Vec& a, const Vec& b) { return { a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; }
        float Len(const Vec& a) { return std::sqrt(Dot(a, a)); }
        float HorizDist(const Vec& a, const Vec& b) { return std::hypot(a.x - b.x, a.y - b.y); }
        Vec   V(const Analysis::V3& a) { return { a.x, a.y, a.z }; }
        Vec   Xf(const Affine& m, const Vec& p) { return m.a * p + m.b; }

        RE::NiMatrix3 AxisAngle(const Vec& a_rotVec)
        {
            RE::NiMatrix3 m;  // identity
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

        // How a piece stands for a given turn: a rotation about its pivot, or for a piece with a wide base (a bush
        // base, a moss curtain) a shear that leaves the base where it is.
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
            Vec   a0;  // capsule axis bottom / top
            Vec   a1;
            float radius{ 0.0f };
            Vec   vel;            // a swung weapon: how fast it moves ...
            bool  kick{ false };  // ... and that it knocks pieces away instead of holding them aside
            float blast{ 0.0f };  // > 0: a blast at a0; pieces are thrown outward at up to this speed, less further out
            float limit{ 1.0f };  // a kick may set a piece turning this many times kKickMax
            bool  stream{ false };
        };

        struct Capsule  // an actor in a plant's model space
        {
            Vec   a0, a1;
            float radius{ 0.0f };
            Vec   vel;
            bool  kick{ false };
            float blast{ 0.0f };
            float limit{ 1.0f };
            bool  stream{ false };
        };

        struct PieceState
        {
            Vec                        theta;  // turn, as a rotation vector in the frame of what it sits on
            Vec                        omega;
            Vec                        deltaOmega;  // change of omega in the last tick: children lag behind it
            Vec                        push;        // sum of the turns that would free each touching point
            Vec                        kick;        // turn rate a swung weapon gave it in this tick
            float                      kickLimit{ 1.0f };  // ... and how many times kKickMax that may be
            Vec                        jet;         // strongest stream touching this piece this tick
            float                      jetLimit{ 1.0f };
            Vec                        tilt;        // its own turn and those of everything it sits on
            Vec                        pivot;       // model space: the piece's pivot, or lower where it leaves a ceiling
            float                      pushWeight{ 0.0f };
            float                      restTime{ 0.0f };
            bool                       active{ false };
            bool                       blocked{ false };  // could not be drawn on its own: left alone on this plant
            bool                       contact{ false };
            bool                       locked{ false };   // wholly inside the ceiling: does not turn
            float                      rockScale{ 1.0f };
            Affine                     motion;  // model space, with the parent's motion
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
            bool                            nirnroot{ false };
            float                           logCooldown{ 0.0f };
            float                           shakeLogCooldown{ 0.0f };
        };

        Status      g_status;
        std::mutex  g_lastPushLock;
        std::string g_lastPushText = "none yet";
        std::string g_lastPushModel;
        std::uint32_t g_blacklistSeen = 0;  // Blacklist::Generation() the tracked plants were checked against

        // A plant's 3D after we let it go: held a few seconds (bDelayedRelease) so that, when the game has already
        // unloaded it, it is not freed by our last reference in the same frame.
        struct Held
        {
            std::vector<RE::NiPointer<RE::NiObject>> objects;
            std::chrono::steady_clock::time_point    until;
        };
        constexpr auto kHoldTime = std::chrono::seconds(4);

        // main thread only
        std::vector<Held>                               g_held;
        std::unordered_map<RE::FormID, Plant>           g_plants;
        std::unordered_map<RE::FormID, RE::NiAVObject*> g_skip;  // 3D that was looked at and has nothing to move
        float                                           g_rescanTimer = 0.0f;
        float                                           g_statTimer = 0.0f;
        float                                           g_time = 0.0f;
        std::uint32_t                                   g_activePieces = 0;
        std::atomic<std::int64_t>                       g_lastPlayerTickNs{ 0 };
        std::atomic<std::int64_t>                       g_lastAnyTickNs{ 0 };
        std::uint64_t                                   g_statPushes = 0;
        std::uint32_t                                   g_statWoken = 0;      // pieces woken in the stats window
        std::uint32_t                                   g_statWokenMost = 0;  // ... most of them in one go (one plant, one tick)
        double                                          g_wakeWorstUs = 0.0;  // ... and the longest that took
        double                                          g_scanWorstUs = 0.0;  // the longest look for new plants in the window
        double                                          g_tickSumUs = 0.0;  // time spent in Tick, for the debug stats
        double                                          g_tickWorstUs = 0.0;
        std::uint32_t                                   g_tickCount = 0;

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

        // Every caller drops the plant right after this.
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

        // a_all: game load, everything goes now
        void DrainHeld(bool a_all)
        {
            if (g_held.empty()) {
                return;
            }
            const auto now = std::chrono::steady_clock::now();
            std::erase_if(g_held, [&](const Held& h) { return a_all || now >= h.until; });
        }

        // hand every piece back and drop every tracked plant; what was held stays held for its time
        void ReleaseAll()
        {
            for (auto& [id, plant] : g_plants) {
                ReleasePlant(plant);
            }
            g_plants.clear();
            g_skip.clear();
            g_activePieces = 0;
            Grass::Forget();
            Projectiles::Reset();
            g_rescanTimer = 0.0f;
            g_status.actors.store(0, std::memory_order_relaxed);
            g_status.trees.store(0, std::memory_order_relaxed);
            g_status.plants.store(0, std::memory_order_relaxed);
            g_status.statics.store(0, std::memory_order_relaxed);
            g_status.activePieces.store(0, std::memory_order_relaxed);
            g_status.clones.store(0, std::memory_order_relaxed);
        }

        // bPauseWhileRiding: the player is on a horse or a dragon (CommonLib: an Interaction extra, not a mount itself)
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

        // The largest mesh under a node, a few levels down.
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

        // The player's drawn weapons as thin capsules, while an attack is in progress (in VR: whenever drawn, the weapon
        // follows the hand there). Read from the player's 3D in this frame only; nothing of it is kept. A swung weapon
        // knocks what it crosses (ActorInfo::kick) with the speed it has.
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
            static const RE::BSFixedString names[2]{ "WEAPON", "SHIELD" };  // right hand, left hand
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
                // The node sits in the hand; the mesh's bound reaches from about there to the tip, whichever way the mesh points.
                const Vec   grip = node->world.translate;
                const Vec   centre = held->world * held->GetModelData().modelBound.center;
                const Vec   half = centre - grip;
                const float halfLen = Len(half);
                const float length = halfLen + 0.85f * radius;
                if (!(halfLen > 6.0f) || length < 25.0f || length > 400.0f) {
                    continue;  // bows, shields: nothing that sweeps ahead of the hand
                }
                const Vec tip = grip + half * (length / halfLen);
                ActorInfo blade{ grip, tip, 8.0f };
                const float dt = static_cast<float>(nowNs - lastNs[h]) * 1e-9f;
                if (dt > 0.0005f && dt < 0.1f && Len(tip - lastTip[h]) < 300.0f) {
                    Vec         vel = (tip - lastTip[h]) / dt;
                    const float speed = Len(vel);
                    if (speed > 60.0f) {
                        blade.vel = vel * (0.6f * std::min(1.0f, 2500.0f / speed));  // about what the middle of the blade does
                        blade.kick = true;
                        a_out.push_back(blade);
                        // A swing covers more than a blade's width per frame: also the path the tip took since the last frame.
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

        std::vector<ActorInfo> CollectActors(RE::PlayerCharacter* a_player)
        {
            const auto&            s = GetSettings();
            const float            scanRadius = s.scanRadius.load(std::memory_order_relaxed);
            const float            actorRadiusCfg = s.actorRadius.load(std::memory_order_relaxed);
            const auto             maxNpcs = static_cast<std::size_t>(std::max(0, s.maxNpcs.load(std::memory_order_relaxed)));
            std::vector<ActorInfo> out;
            const Vec              ppos = a_player->GetPosition();

            auto add = [&](RE::Actor* a) {
                const Vec feet = a->GetPosition();
                float     scale = a->GetScale();
                if (!(scale > 0.01f)) {
                    scale = 1.0f;
                }
                // Bounds x scale, not Actor::GetHeight(): that one is cached in the high process and misses setscale.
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
                    lists->ForEachHighActor([&](RE::Actor* a) {
                        if (a && a != a_player && a->Is3DLoaded() && !a->IsDead()) {
                            const float d = HorizDist(a->GetPosition(), ppos);
                            if (d < scanRadius) {
                                nearby.emplace_back(d, a);
                            }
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
            return out;
        }

        bool NearAnyActor(const RE::NiBound& a_bound, const std::vector<ActorInfo>& a_actors, float a_margin)
        {
            return std::ranges::any_of(a_actors, [&](const ActorInfo& a) {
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
            std::vector<RE::TESObjectREFR*> found;
            tes->ForEachReferenceInRange(a_player, s.scanRadius.load(std::memory_order_relaxed), [&](RE::TESObjectREFR* a_ref) {
                if (a_ref && !a_ref->IsDisabled() && !a_ref->IsDeleted()) {
                    if (const auto* base = a_ref->GetBaseObject()) {
                        const auto ft = base->GetFormType();
                        if (ft == RE::FormType::Tree || ft == RE::FormType::Flora || ft == RE::FormType::Static ||
                            (ft == RE::FormType::Activator && Rules::IsNirnroot(base->GetFormID()))) {
                            found.push_back(a_ref);
                        }
                    }
                }
                return RE::BSContainer::ForEachResult::kContinue;
            });

            // Reading a new model copies its vertices: spread a crowd of new models over several scans.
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
                // Do this before leaf nodes bypass the general static path filters,
                // and before reading or cloning any part of a composite mesh.
                if (Rules::FixedScenery(path, root->world.rotate.entry[2][2])) {
                    g_skip[formID] = root;
                    if (debug) {
                        SKSE::log::info("fixed scenery {:08X} {} (up.z {:.3f})", formID, path, root->world.rotate.entry[2][2]);
                    }
                    continue;
                }
                const bool isTree = netimmerse_cast<RE::BSTreeNode*>(root) != nullptr;
                const bool isLeaf = isTree || netimmerse_cast<RE::BSLeafAnimNode*>(root) != nullptr;
                const auto formType = base->GetFormType();
                const bool cliff = formType == RE::FormType::Static && Analysis::IsDirtCliff(path);
                const auto category = cliff ? Category::kStatic : isTree ? Category::kTree :
                    (isLeaf || formType != RE::FormType::Static) ? Category::kPlant : Category::kStatic;
                const bool wanted = !Blacklist::Has(path) && ((isLeaf && !cliff) || (!HasAny(path, s.exclude) && (formType != RE::FormType::Static || HasAny(path, s.include))));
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
                    continue;  // still being analysed: next scan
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
                for (std::size_t i = 0; i < shapes.size(); ++i) {
                    plant.shapes[i].geom.reset(shapes[i]);
                    plant.shapes[i].parent.reset(shapes[i]->parent);
                }
                plant.pieces.resize(plant.model->result.pieces.size());
                plant.activeMask.assign(plant.pieces.size(), 0);
                if (debug) {
                    SKSE::log::info("track {:08X} {} ({}, {} pieces)", formID, plant.model->path,
                        category == Category::kTree ? "tree" : (category == Category::kPlant ? "plant" : "static"), plant.pieces.size());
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
                    ++it;
                }
            }
        }

        struct KindParams
        {
            float frequency;     // Hz for a piece about 90 units long
            float maxAngle;      // degrees
            float damping;       // damping ratio while swinging back
            float yield{ 1.0f };  // how much of a push it gives way to
        };

        KindParams ParamsOf(const Analysis::Piece& a_piece)
        {
            if (a_piece.cliffIvy) {
                // The upper edge stays on the rock. Limit the travel of longer, trailing stems.
                const float flex = std::min(1.0f, 100.0f / std::max(a_piece.reach, 1.0f));
                return { 1.7f, 27.0f * flex, 0.9f, flex };
            }
            if (a_piece.kind != Analysis::Kind::kWood && a_piece.axis.z < -0.7f) {
                return { 0.95f, 50.0f, 0.6f };  // hangs down (moss, vines): a slow pendulum that sways for a while
            }
            switch (a_piece.kind) {
            case Analysis::Kind::kWood:
                {
                    // A branch as thick as a thumb bends out of the way, one as thick as an arm barely gives: how far
                    // wood bends under the same push falls with the fourth power of its radius. Half of that is used.
                    KindParams p{ 1.9f, 22.0f, 0.85f };
                    if (a_piece.thickness > 0.0f) {
                        const float slim = kWoodRadius / a_piece.thickness;
                        const float flex = std::clamp(slim * slim, 0.15f, 1.4f);
                        p.maxAngle *= flex;
                        p.yield = std::min(flex, 1.0f);
                        p.frequency *= std::clamp(std::sqrt(1.0f / slim), 0.8f, 1.7f);
                        if (a_piece.loose) {
                            // a thick limb of its own (fallen log, driftwood): the user found 1.4's amount a little
                            // too much
                            p.maxAngle *= kLooseLimb;
                            p.yield *= kLooseLimb;
                        }
                    }
                    return p;
                }
            case Analysis::Kind::kStiff:
                {
                    // The upright stem of a tall shrub (the young pine: 198 long, most of the plant on it) leaned 22
                    // degrees like a flower stalk. From 80 units up, the longer the stem the less it gives.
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

        // Where a hanging piece leaves what it hangs out of (a cave ceiling, a ledge): the world height of the first
        // solid thing on the way from its free end up to its root. Main thread.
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
                // the plant's own collision does not count, nor does clutter or a body in the way: look past it
                if (solid && RE::TESHavokUtilities::FindCollidableRef(*body) != ref.get()) {
                    a_height = hit.z;
                    return true;
                }
                from = hit + span * (3.0f / length);
            }
            return false;
        }

        // Sets where each piece of a family turns. A piece that hangs out of a ceiling turns where it comes out;
        // segments of a strand that lie wholly inside the ceiling do not turn at all.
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
            // Only for a model that hangs as a whole (ceiling vines, hanging moss). A piece on a tree or a cliff sits on
            // its own model: where it comes out of that is known from the mesh (Analysis, step 7b).
            const auto& top = defs[a_top];
            const Vec   topAxis = rw.rotate * V(top.axis);
            if (!model.result.hanging || topAxis.z > -0.5f || top.reach < 12.0f) {
                return;  // does not hang
            }
            const Vec root = rw * V(top.pivot);
            const Vec end = rw * (V(top.pivot) + V(top.axis) * top.reach);
            float     height = 0.0f;
            if (!CeilingHeight(a_plant, end, root, height) || height > root.z - 2.0f) {
                return;
            }
            // most of it inside something: a strand through a floor or a table, not one out of a ceiling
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
                const float shift = (pivot.z - height) / -axis.z / scale;  // model units, along its axis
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

        // Wakes the families of these first-level pieces (each with everything that sits on it). The plant's own
        // shapes are rebuilt once for all of them: that pass goes over every triangle of the plant, and waking ten
        // boughs one by one in a frame cost ten of them.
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
                    waking[model.topOf[i]] = 2;  // restore this entire family, including any partial copies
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
                // A missing parent would leave its children with an invalid transform.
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

        // Hands the families of these first-level pieces back to the plant, again with one rebuild for all.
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
            const float            skin = (kSkin + std::max(0.0f, strength - 1.0f) * kExtraReach) / scale;  // model units
            // Two kinds of piece get their own share of the bend amount: the stalks of a small plant, and what hangs
            // or comes out of rock (vines, roots, moss). On trees and bushes a drooping bough is a bough like the others.
            const float smallMul = 1.0f + (s.smallStrength.load(std::memory_order_relaxed) - 1.0f) * model.smallPlant;
            const float hangMul = s.hangStrength.load(std::memory_order_relaxed);
            const float treeMul = a_plant.category == Category::kTree ? s.treeStrength.load(std::memory_order_relaxed) : 1.0f;
            auto        strengthOf = [&](const Analysis::Piece& a_def) {
                const bool hangs = model.result.hanging ||
                                   (!model.grown && (a_def.hinged || a_def.chain || (a_def.kind != Analysis::Kind::kWood && a_def.axis.z < -0.7f)));
                return strength * (hangs ? hangMul : smallMul * treeMul);
            };

            Capsule       caps[16];
            std::uint32_t capCount = 0;
            for (const auto& a : a_actors) {
                const Vec c = ClosestOnSegment(a.a0, a.a1, worldCentre);
                if (Len(c - worldCentre) > worldRadius + a.radius + skin * scale + 30.0f || capCount >= std::size(caps)) {
                    continue;
                }
                caps[capCount] = { inv * a.a0, inv * a.a1, a.radius / scale };
                if (a.kick) {
                    caps[capCount].vel = inv * (a.a0 + a.vel) - caps[capCount].a0;
                    caps[capCount].kick = true;
                    caps[capCount].blast = a.blast / scale;
                    caps[capCount].limit = a.limit;
                    caps[capCount].stream = a.stream;
                }
                ++capCount;
            }
            const bool forced = debugBend != 0.0f && HorizDist(worldCentre, a_playerPos) < kDebugRange + worldRadius;
            if (capCount == 0 && a_plant.activeTop == 0 && !forced) {
                return;
            }
            a_plant.logCooldown = std::max(0.0f, a_plant.logCooldown - a_dt);

            // Wake the pieces an actor has reached: those whose bounds a body is in, and of these the ones with a
            // contact point a body is about to touch. Bounds alone woke every bough and frond near a body, touched or
            // not, and kept them awake (a resting piece woke again the next frame): inside a dense plant that filled
            // iMaxMovingPieces, and what the body touched next stayed still.
            static thread_local std::vector<std::uint8_t> reached;  // per first-level piece: 1 bounds reached, 2 about to be touched
            reached.assign(defs.size(), 0);
            bool anyReached = false;
            for (std::uint32_t i = 0; i < defs.size(); ++i) {
                if (defs[i].parent >= 0 || a_plant.pieces[i].active || a_plant.pieces[i].blocked) {
                    continue;
                }
                if (forced) {
                    reached[i] = 2;
                    continue;
                }
                const Vec centre = V(defs[i].treeBoundCenter);
                for (std::uint32_t c = 0; c < capCount; ++c) {
                    if (Len(ClosestOnSegment(caps[c].a0, caps[c].a1, centre) - centre) <
                        defs[i].treeBoundRadius + caps[c].radius + skin + (defs[i].thickness > 0.0f ? kLimbReach / scale : 0.0f) +
                            Rules::IvyReach(defs[i].cliffIvy, caps[c].kick, scale)) {
                        reached[i] = 1;
                        anyReached = true;
                        break;
                    }
                }
            }
            if (anyReached) {
                const float margin = kWakeMargin / scale;
                for (std::uint32_t k = 0; k < defs.size(); ++k) {
                    const auto top = model.topOf[k];
                    if (reached[top] != 1) {
                        continue;
                    }
                    const auto& def = defs[k];
                    float       reach = std::min(def.sampleRadius, 14.0f) * 0.6f + skin + margin;  // as in the contact test below
                    if (def.thickness > 0.0f) {
                        const float slim = kWoodRadius / def.thickness;
                        reach += kLimbReach * std::clamp(slim * slim, 0.15f, 1.0f) / scale;
                    }
                    for (const auto& sample : def.samples) {
                        const Vec x = V(sample);  // a sleeping piece is where the model has it
                        for (std::uint32_t c = 0; c < capCount; ++c) {
                            if (Len(x - ClosestOnSegment(caps[c].a0, caps[c].a1, x)) < caps[c].radius + reach +
                                Rules::IvyReach(def.cliffIvy, caps[c].kick, scale)) {
                                reached[top] = 2;
                                break;
                            }
                        }
                        if (reached[top] == 2) {
                            break;
                        }
                    }
                }
            }
            static thread_local std::vector<std::uint32_t> tops;
            tops.clear();
            {
                // A heavily subdivided bush can have many pieces under one root.
                // Reserve the whole family before changing the original geometry.
                auto remaining = maxPieces - std::min(g_activePieces, maxPieces);
                for (std::uint32_t i = 0; i < defs.size(); ++i) {
                    if (reached[i] == 2 && Rules::ReserveFamily(model.familySize[i], remaining)) {
                        tops.push_back(i);
                    }
                }
            }
            Wake(a_plant, tops);
            if (a_plant.activeTop == 0) {
                return;
            }

            // where every awake piece stands now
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
            }

            // contacts: every touching point asks for the turn that would free it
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
                // what it sits on feels the push too: a bough half of what its leaf cluster gets, the segments of a
                // strand all of it. A strand shares one push between its segments, or they would all answer it in full.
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
                for (const auto& sample : def.samples) {
                    const Vec x = Xf(st.motion, V(sample));
                    for (std::uint32_t c = 0; c < capCount; ++c) {
                        const Vec   onAxis = ClosestOnSegment(caps[c].a0, caps[c].a1, x);
                        Vec         d = x - onAxis;
                        float       dist = Len(d);
                        const float reach = caps[c].radius + sampleRadius + skin + limbReach + Rules::IvyReach(def.cliffIvy, caps[c].kick, scale);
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
                            // Keep sustained pressure separate from single impacts, even if both hit this frame.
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
                            continue;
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

            // A young tree shakes as a whole: its trunk is as thin as its branches, so what is not touched (the crown
            // above the body) leans the way the touched branches lean, less the farther from them it grows. The lean is
            // where such a branch rests while the others are held; let go, all of them swing back.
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
                        // Not into the last quarter of the pieces that may move: that is kept for what a body touches.
                        // And only a few a tick: a new piece costs a copy of its shape, and a crown that woke in one
                        // frame was felt as a hitch. The rest follow in the next frames.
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

            // springs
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
                // a segment of a strand swings like everything that hangs below its joint
                const float w0 = kTwoPi * kp.frequency * stiffness * (def.parent >= 0 ? 1.25f : 1.0f) *
                                 std::clamp(std::sqrt(90.0f / std::max({ def.length, def.reach, 20.0f })), 0.5f, 1.6f);
                const float mine = strengthOf(def);
                const float maxAngle = std::min((def.chain ? std::min(kp.maxAngle, kChainAngle) : kp.maxAngle) * mine, 80.0f) * kDegToRad;
                // the strand above it tilted: it falls back towards plumb. A segment of a tree's bough does not: it
                // keeps in line with the one before it.
                const bool plumb = def.chain && parentState && (model.result.hanging || !model.grown || def.hinged || def.axis.z < -0.7f);
                const Vec  rest = plumb ? parentState->tilt * -kPlumb : shaken[i];

                Vec  target = st.theta;
                bool contact = st.contact && st.pushWeight > 0.0f;
                if (contact) {
                    Vec want = st.push * (std::min(mine, 1.0f) * kp.yield / st.pushWeight);
                    if (parentState && !defs[def.parent].shear) {
                        want = parentState->motion.a.Transpose() * want;  // into the frame it turns in
                    }
                    want -= axis * (Dot(want, axis) * (def.shear ? 1.0f : 0.65f));  // little twist
                    target = st.theta + want;
                } else if (Dot(st.jet, st.jet) > 0.0f) {
                    // Reapplying a kick every frame pins the piece against its stop. Let the
                    // contact spring follow the stream instead. A touching body takes priority.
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
                    st.omega -= parentState->deltaOmega * 0.6f;  // follow-through: the cluster lags its bough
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
                const float w = contact ? std::sqrt(w0 * w0 + wc * wc) : w0;
                const float z = contact ? 0.9f : releaseDamping * kp.damping;
                const float drag = 1.0f / (1.0f + 2.0f * z * w * h);  // damping taken implicitly: stable at any frame rate
                for (int k = 0; k < steps; ++k) {
                    Vec acc = (st.theta - rest) * -(w0 * w0);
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
                // Apply the same stop to actor pushes, spells and spring recoil.
                if (def.cliffIvy) {
                    Analysis::V3 turn{ st.theta.x, st.theta.y, 0 }, velocity{ st.omega.x, st.omega.y, 0 };
                    Analysis::LimitIvy(def, turn, velocity);
                    st.theta = V(turn);
                    st.omega = V(velocity);
                }
                st.deltaOmega = st.omega - before;
                st.contact = contact;
            }

            // write the result and hand resting pieces back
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
            // Limit the entire root together so adjacent segments stay joined.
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
                const Affine world = Pieces::ToWorld(st.motion, rw);
                for (auto& clone : st.clones) {
                    Pieces::MoveClone(clone, a_plant.shapes[clone.shape], world);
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
                    quiet = quiet && !st.contact && Len(st.theta) < 0.004f && Len(st.omega) < 0.03f;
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
                g_time -= kTwoPi;  // integer angular frequencies, continuous across the wrap
            }
            auto actors = CollectActors(a_player);
            // what is in flight (arrows, spells, a shout's wave) and where it went off
            static std::vector<Projectiles::Push> blows;
            blows.clear();
            if (dt > 0.0f) {
                Projectiles::Collect(a_player->GetPosition(), s.scanRadius.load(std::memory_order_relaxed), dt, blows);
            }
            {
                Grass::Pusher pushers[24];
                std::size_t   count = 0;
                const bool    grass = s.grass.load(std::memory_order_relaxed);
                if (grass) {
                    for (const auto& a : actors) {
                        if (count < std::size(pushers)) {
                            pushers[count++] = { a.a0, a.a1, a.radius };
                        }
                    }
                    for (const auto& b : blows) {
                        if (count < std::size(pushers)) {
                            pushers[count++] = { b.a0, b.a1, b.radius, b.vel, b.blast > 0.0f, b.power };
                        }
                    }
                }
                Grass::Tick(pushers, count, dt, grass);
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
            if (const auto generation = Blacklist::Generation(); generation != g_blacklistSeen) {
                // the list changed: hand back what is on it now, look again at what was passed over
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
                if (blows.empty()) {
                    Rescan(a_player, actors);
                } else {
                    // plants a fast thing will reach before the next scan are looked at now
                    auto scan = actors;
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
                        SKSE::log::info("stats 5s: actors={} tracked={}/{}/{} (tree/plant/static) models={} (+{} waiting) awake pieces={} draws={} (+{} parked) pushes={} tick={:.0f}/{:.0f} us (mean/worst) woken={} (most in one go {}, slowest {:.0f} us) scan worst {:.0f} us freeCam={}",
                            bodies, trees, plants, statics, Pieces::ModelCount(), Pieces::PendingModels(), g_activePieces, Pieces::LiveClones(),
                            Pieces::ParkedClones(), g_statPushes, g_tickCount ? g_tickSumUs / static_cast<double>(g_tickCount) : 0.0, g_tickWorstUs,
                            g_statWoken, g_statWokenMost, g_wakeWorstUs, g_scanWorstUs, a_fromFreeCam ? 1 : 0);
                    }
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
                Grass::Tick(nullptr, 0, 0.0f, false);  // puts back what still leans, then does nothing
                Pieces::EndFrame();                     // what was let go is still freed on time
                DrainHeld(false);
            }
        }

        // PlayerCharacter::Update does not run in the free camera (tfc); tick from there instead.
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
        // slots as in CommonLibSSE-NG's Actor::Update (0xAD, VR 0xAF) and TESCameraState::Update (0x03, VR 0x04)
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
        // a game load tears the old world down: nothing of it is held past this point
        DrainHeld(true);
        Pieces::DropHeld();
        g_lastPlayerTickNs.store(0, std::memory_order_relaxed);
        g_lastAnyTickNs.store(0, std::memory_order_relaxed);
        g_status.freeCamTick.store(false, std::memory_order_relaxed);
    }
}

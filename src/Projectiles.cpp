// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
//
// What is in flight and blows foliage aside: arrows, spells and shouts, each with its own switch and force.
//
// Read from the game's own list of live projectiles (Projectile::Manager, CommonLibSSE-NG's singleton), once a
// frame: position, speed, and from the base projectile its kind, size and whether it explodes. Nothing is written
// and the weather plugin is resolved once after data load. A shout that throws a wave (Unrelenting Force,
// Fire Breath, Frost Breath) is a cone projectile and is covered here; a shout without a projectile is not.
#include "Projectiles.h"

#include "Settings.h"

namespace IFol::Projectiles
{
    namespace
    {
        using Vec = RE::NiPoint3;
        using Type = RE::BGSProjectileData::Type;

        // Resolve only loaded files. IsFormInMod checks the original form's
        // load index even when a patch overrides its mesh or other fields.
        const RE::TESFile* WeatherFile()
        {
            auto* data = RE::TESDataHandler::GetSingleton();
            if (!data) {
                return nullptr;
            }
            constexpr auto name = "WondersofWeather.esp"sv;
            const auto* file = data->LookupLoadedModByName(name);
            return file ? file : data->LookupLoadedLightModByName(name);
        }

        struct Track
        {
            Vec           first;  // where it was first seen
            Vec           last;
            float         blastRadius{ 0.0f };
            float         age{ 0.0f };
            float         force{ 1.0f };  // its kind's force setting when it was last seen
            std::uint32_t frame{ 0 };
            int           sort{ 0 };
            bool          flew{ false };  // moved fast at some point: its end is an impact, not a fizzle on the ground
            bool          done{ false };  // its blast was given out
        };

        std::unordered_map<std::uint32_t, Track> g_tracks;
        std::vector<RE::ProjectileHandle>        g_handles;
        std::uint32_t                            g_frame = 0;

        // 5 s stats
        std::uint32_t g_statSeen = 0, g_statPushes = 0, g_statBlasts = 0, g_statWeather = 0;
        bool          g_logged[8]{};

        float Len(const Vec& a) { return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z); }

        const char* KindName(int a_kind)
        {
            static const char* names[] = { "arrow", "bolt of a spell", "thrown", "beam", "stream of flames", "wave of a shout", "blast" };
            return names[a_kind];
        }

        void LogFirst(int a_kind, const RE::BGSProjectile* a_base, float a_radius)
        {
            if (!g_logged[a_kind] && GetSettings().debug.load(std::memory_order_relaxed)) {
                g_logged[a_kind] = true;
                SKSE::log::info("Projectiles: first {} seen ({:08X}), reach {:.0f}", KindName(a_kind), a_base ? a_base->GetFormID() : 0u, a_radius);
            }
        }
    }

    void Collect(const Vec& a_centre, float a_range, float a_dt, std::vector<Push>& a_out)
    {
        const auto& cfg = GetSettings();
        const bool  on[3] = { cfg.arrows.load(std::memory_order_relaxed), cfg.spells.load(std::memory_order_relaxed),
            cfg.shouts.load(std::memory_order_relaxed) };
        const float forces[3] = { cfg.arrowForce.load(std::memory_order_relaxed), cfg.spellForce.load(std::memory_order_relaxed),
            cfg.shoutForce.load(std::memory_order_relaxed) };
        auto* manager = (on[0] || on[1] || on[2]) ? RE::Projectile::Manager::GetSingleton() : nullptr;
        if (!manager) {
            g_tracks.clear();
            return;
        }
        // Collect first runs on a player tick after kDataLoaded.
        static const auto* weather = WeatherFile();
        constexpr std::size_t budget = 160;
        // Leave room for rain in the snapshot. Resolve handles outside the
        // manager lock and count only non-weather projectiles toward the budget.
        const auto snapshotLimit = weather ? 1024u : budget;
        bool truncated = false;
        ++g_frame;
        g_handles.clear();
        {
            RE::BSSpinLockGuard lock(manager->projectileLock);
            for (const auto* list : { &manager->unlimited, &manager->limited }) {
                for (const auto& handle : *list) {
                    if (g_handles.size() >= snapshotLimit) {
                        truncated = true;
                        break;
                    }
                    g_handles.push_back(handle);
                }
            }
        }

        std::size_t inspected = 0;
        for (const auto& handle : g_handles) {
            if (inspected == budget) {
                truncated = true;
                break;
            }
            const auto ref = handle.get();
            auto*      projectile = ref.get();
            auto*      base = projectile ? projectile->GetProjectileBase() : nullptr;
            if (!base) {
                continue;
            }
            const auto& data = base->data;
            if (data.types.any(Type::kBarrier)) {
                continue;  // a wall on the ground: nothing in flight
            }
            auto&      rt = projectile->GetProjectileRuntimeData();
            if (weather) {
                // Rain can use a shared projectile. Check the spell, effect and
                // explosion too, before any path, stream or blast is recorded.
                const auto owned = [weatherFile = weather](const RE::TESForm* form) {
                    return form && weatherFile->IsFormInMod(form->GetFormID());
                };
                if (owned(base) || owned(rt.spell) || owned(rt.avEffect) || owned(rt.explosion) || owned(data.explosionType)) {
                    g_tracks.erase(handle.native_handle());
                    ++g_statWeather;
                    continue;
                }
            }
            ++inspected;
            // which of the three it is: an arrow or bolt of a bow; a shout (the spell is a voice power, or it is a
            // cone, which only shouts and breaths use); anything else is a spell
            const auto* spell = rt.spell ? rt.spell->As<RE::SpellItem>() : nullptr;
            const bool  voice = spell && spell->data.spellType == RE::MagicSystem::SpellType::kVoicePower;
            const int   sort = data.types.any(Type::kArrow) ? 0 : ((voice || data.types.any(Type::kCone)) ? 2 : 1);
            if (!on[sort] || !(forces[sort] > 0.01f)) {
                continue;
            }
            const float force = std::clamp(forces[sort], 0.0f, 3.0f);
            const Vec  pos = projectile->GetPosition();
            Vec        vel = rt.linearVelocity;
            float      speed = Len(vel);
            if (speed < 1.0f) {
                vel = rt.velocity;
                speed = Len(vel);
            }
            if (!std::isfinite(pos.x + pos.y + pos.z) || !std::isfinite(speed)) {
                continue;
            }
            ++g_statSeen;

            auto [it, fresh] = g_tracks.try_emplace(handle.native_handle());
            auto& track = it->second;
            if (fresh) {
                track.first = pos;
                track.last = pos;
                const auto* explosion = rt.explosion ? rt.explosion : data.explosionType;
                if (explosion) {
                    track.blastRadius = std::clamp(explosion->data.radius, 60.0f, 900.0f);
                }
            }
            track.frame = g_frame;
            track.sort = sort;
            track.age += a_dt;
            track.force = force;
            const Vec   from = Len(pos - track.last) < 900.0f ? track.last : pos;
            const float travelled = Len(pos - track.first);
            track.last = pos;
            if (speed > 300.0f) {
                track.flew = true;
            }
            if (Len(pos - a_centre) > a_range) {
                continue;
            }
            Vec dir = speed > 1.0f ? vel / speed : Vec();

            Push push;
            int  kind = -1;
            if (data.types.any(Type::kCone)) {
                // a shout's wave: it widens as it travels and throws aside what it passes
                if (speed < 50.0f) {
                    continue;
                }
                const float spread = data.coneSpread > 1.0f ? std::tan(std::min(data.coneSpread, 120.0f) * 0.5f * 0.0174532925f) : 0.3f;
                push.radius = std::clamp(std::max(data.collisionRadius, 20.0f) + travelled * spread, 30.0f, 420.0f);
                push.a0 = from;
                push.a1 = pos;
                push.vel = dir * 1800.0f;
                push.power = 1.4f;
                push.limit = 1.8f;
                kind = 5;
            } else if (data.types.any(Type::kFlamethrower)) {
                // a held stream (flames, frostbite, sparks): it stays at the hand and reaches out along the aim
                if (speed < 1.0f) {
                    const float ax = projectile->GetAngleX(), az = projectile->GetAngleZ();
                    dir = Vec(std::sin(az) * std::cos(ax), std::cos(az) * std::cos(ax), -std::sin(ax));
                }
                const float reach = std::clamp(data.range > 1.0f ? data.range : 500.0f, 100.0f, 900.0f);
                push.a0 = pos + dir * (reach * 0.25f);
                push.a1 = pos + dir * reach;
                push.radius = std::clamp(reach * 0.12f, 20.0f, 70.0f);
                push.vel = dir * 260.0f;
                push.power = 0.6f;
                push.limit = 0.7f;
                push.stream = true;
                kind = 4;
            } else if (data.types.any(Type::kBeam)) {
                // a bolt of lightning: there at once along its whole length, and only its first moment pushes
                if (track.age > 0.12f || speed < 1.0f) {
                    continue;
                }
                const float reach = std::clamp(rt.range > 1.0f ? rt.range : data.range, 100.0f, 2500.0f);
                push.a0 = pos;
                push.a1 = pos + dir * reach;
                push.radius = 16.0f;
                push.vel = dir * 350.0f;
                push.power = 0.5f;
                push.limit = 0.7f;
                kind = 3;
            } else {
                // an arrow, a bolt of a spell, something thrown: the path it took this frame
                if (speed < 120.0f) {
                    continue;  // lying or stuck somewhere
                }
                const bool arrow = data.types.any(Type::kArrow);
                push.a0 = from;
                push.a1 = pos;
                push.radius = arrow ? std::max(data.collisionRadius, 4.0f) + 8.0f : std::max(data.collisionRadius, 8.0f) * 1.5f + 12.0f;
                push.radius = std::min(push.radius, 90.0f);
                push.vel = dir * (arrow ? 180.0f : 600.0f);
                push.power = arrow ? 0.35f : 0.8f;
                push.limit = arrow ? 0.6f : 1.0f;
                kind = arrow ? 0 : (data.types.any(Type::kGrenade) ? 2 : 1);
            }
            push.vel = push.vel * force;
            push.power *= force;
            push.limit *= force;
            push.ahead = pos + dir * std::min(speed * 0.5f, 1500.0f);
            LogFirst(kind, base, push.radius);
            a_out.push_back(push);
            ++g_statPushes;
        }

        // what was flying last frame and is gone now has hit something: its blast, once
        for (auto it = g_tracks.begin(); it != g_tracks.end();) {
            auto& track = it->second;
            if (track.frame == g_frame) {
                ++it;
                continue;
            }
            // A crowded list or a disabled category can also drop a track.
            // Neither is evidence of an impact.
            if (!truncated && on[track.sort] && forces[track.sort] > 0.01f &&
                track.blastRadius > 0.0f && track.flew && !track.done && Len(track.last - a_centre) <= a_range) {
                Push push;
                push.a0 = track.last;
                push.a1 = track.last;
                push.radius = track.blastRadius;
                push.blast = 2200.0f * track.force;
                push.power = 1.5f * track.force;
                push.limit = 1.5f * track.force;
                push.ahead = track.last;
                LogFirst(6, nullptr, push.radius);
                a_out.push_back(push);
                ++g_statBlasts;
            }
            it = g_tracks.erase(it);
        }
    }

    void Reset()
    {
        g_tracks.clear();
    }

    void LogStats()
    {
        if (g_statSeen == 0 && g_statBlasts == 0 && g_statWeather == 0) {
            return;
        }
        SKSE::log::info("projectiles 5s: seen {} (per frame, summed), pushing {}, blasts {}, Wonders of Weather ignored {}",
            g_statSeen, g_statPushes, g_statBlasts, g_statWeather);
        g_statSeen = g_statPushes = g_statBlasts = g_statWeather = 0;
    }
}

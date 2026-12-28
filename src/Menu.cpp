// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "Menu.h"

#include "Foliage.h"
#include "Grass.h"
#include "Settings.h"

#include <Windows.h>

namespace IFol::Menu
{
    namespace
    {
        struct ImVec2
        {
            float x, y;
        };

        struct ImGuiApi
        {
            bool (*checkbox)(const char*, bool*) = nullptr;
            bool (*sliderFloat)(const char*, float*, float, float, const char*, int) = nullptr;
            bool (*button)(const char*, ImVec2) = nullptr;
            void (*text)(const char*, const char*) = nullptr;
            void (*separatorText)(const char*) = nullptr;
            bool (*inputText)(const char*, char*, std::size_t, int, void*, void*) = nullptr;
        } g_ui;

        void Text(const char* a_text) { g_ui.text(a_text, nullptr); }

        void Separator(const char* a_text)
        {
            if (g_ui.separatorText) {
                g_ui.separatorText(a_text);
            } else {
                Text(a_text);
            }
        }

        void Checkbox(const char* a_label, std::atomic<bool>& a_val)
        {
            bool v = a_val.load(std::memory_order_relaxed);
            if (g_ui.checkbox(a_label, &v)) {
                a_val.store(v, std::memory_order_relaxed);
            }
        }

        void Slider(const char* a_label, std::atomic<float>& a_val, float a_min, float a_max, const char* a_fmt)
        {
            float v = a_val.load(std::memory_order_relaxed);
            if (g_ui.sliderFloat(a_label, &v, a_min, a_max, a_fmt, 0)) {
                a_val.store(std::clamp(v, a_min, a_max), std::memory_order_relaxed);
            }
        }

        void SliderInt(const char* a_label, std::atomic<int>& a_val, int a_min, int a_max)
        {
            float v = static_cast<float>(a_val.load(std::memory_order_relaxed));
            if (g_ui.sliderFloat(a_label, &v, static_cast<float>(a_min), static_cast<float>(a_max), "%.0f", 0)) {
                a_val.store(std::clamp(static_cast<int>(std::lround(v)), a_min, a_max), std::memory_order_relaxed);
            }
        }

        void __stdcall DrawPanel()
        {
            auto& cfg = GetSettings();
            auto& st = Foliage::GetStatus();
            char  buf[320];

            Separator("Interactive Foliage");
            Checkbox("Enabled", cfg.enabled);
            Checkbox("Trees", cfg.trees);
            Checkbox("Bushes, ferns, flowers, hanging moss", cfg.plants);
            Checkbox("Keep plant lighting", cfg.plantLighting);
            Checkbox("Dead trees, vines, ivy and roots on cliffs", cfg.statics);
            Checkbox("NPCs and creatures push too", cfg.npcs);
            SliderInt("NPCs counted (nearest)", cfg.maxNpcs, 0, 32);
            Checkbox("Dead bodies push too", cfg.deadBodies);
            SliderInt("Dead bodies counted (nearest)", cfg.maxDeadBodies, 0, 16);
            Checkbox("Player's weapon pushes during attacks", cfg.weapons);
            Checkbox("Nothing moves while riding (horse or dragon)", cfg.pauseRiding);

            Separator("Motion");
            Slider("Bend amount", cfg.strength, 0.0f, 2.5f, "%.2f");
            Slider("Flowers and small plants (x bend amount)", cfg.smallStrength, 0.0f, 2.0f, "%.2f");
            Slider("Hanging vines, roots, moss (x bend amount)", cfg.hangStrength, 0.0f, 4.0f, "%.2f");
            Slider("Tree branches (x bend amount)", cfg.treeStrength, 0.0f, 4.0f, "%.2f");
            Slider("Stiffness", cfg.stiffness, 0.3f, 3.0f, "%.2f");
            Slider("Swing-back damping", cfg.releaseDamping, 0.05f, 1.5f, "%.2f");
            Slider("Body radius", cfg.actorRadius, 5.0f, 80.0f, "%.0f");
            Checkbox("Plants under water bend and float back upright", cfg.underwater);

            Separator("Arrows, spells, shouts");
            Checkbox("Arrows push", cfg.arrows);
            Slider("Arrow force", cfg.arrowForce, 0.0f, 3.0f, "%.2f");
            Checkbox("Spells push (bolts, streams, lightning, explosions)", cfg.spells);
            Slider("Spell force", cfg.spellForce, 0.0f, 3.0f, "%.2f");
            Checkbox("Shouts push (Unrelenting Force, breaths)", cfg.shouts);
            Slider("Shout force", cfg.shoutForce, 0.0f, 3.0f, "%.2f");

            Separator("Grass (experimental)");
            Checkbox("Grass leans away from actors", cfg.grass);
            Checkbox("Algae, kelp and seaweed placed as grass move (also with grass off)", cfg.waterGrass);
            Slider("Grass lean amount", cfg.grassStrength, 0.0f, 2.0f, "%.2f");
            Checkbox("Grass bends instead of tilting", cfg.grassCurve);
            Slider("Grass reach beyond the body", cfg.grassReach, 5.0f, 100.0f, "%.0f");
            Slider("Grass swing-back speed", cfg.grassSpeed, 0.2f, 4.0f, "%.2f");
            Slider("Grass swing-back damping", cfg.grassDamping, 0.05f, 1.5f, "%.2f");
            {
                std::string list;
                for (const auto& e : cfg.grassExclude) {
                    list += (list.empty() ? "" : ", ") + e;
                }
                std::snprintf(buf, sizeof(buf), "Never leans, mesh path contains: %s (sGrassExcludePaths in the INI)", list.empty() ? "-" : list.c_str());
                Text(buf);
            }

            Separator("Performance");
            SliderInt("Moving pieces at once", cfg.maxPieces, 8, 600);
            SliderInt("Segments of a hanging strand", cfg.segments, 1, 12);
            Checkbox("Cut flat root and vine cards into segments", cfg.cutCards);
            SliderInt("Strands a root or vine card is parted into (1 = off)", cfg.strands, 1, 8);
            Text("These three: for plants not seen yet in this session. Restart to apply to all.");
            Slider("Scan radius", cfg.scanRadius, 500.0f, 6000.0f, "%.0f");
            Checkbox("Free released copies 4 s later, not at once", cfg.delayedRelease);

            Separator("Testing");
            Checkbox("Debug log", cfg.debug);
            Slider("Swing all nearby pieces (deg)", cfg.debugBend, -45.0f, 45.0f, "%.1f");
            if (g_ui.button("Stop test swing", ImVec2{ 0.0f, 0.0f })) {
                cfg.debugBend.store(0.0f, std::memory_order_relaxed);
            }
            if (g_ui.button("Save to InteractiveFoliage.ini", ImVec2{ 0.0f, 0.0f })) {
                if (auto* t = SKSE::GetTaskInterface()) {
                    t->AddTask([]() { SaveSettings(); });
                }
            }

            Separator("Blacklist");
            Text("Plants on this list are left alone. An entry is a mesh name or part of a mesh path.");
            if (const auto last = Foliage::GetLastPushModel(); !last.empty() && !Blacklist::Has(last)) {
                std::snprintf(buf, sizeof(buf), "Add the plant pushed last: %s", last.c_str());
                if (g_ui.button(buf, ImVec2{ 0.0f, 0.0f })) {
                    Blacklist::Add(last);
                }
            }
            if (g_ui.button("Add the object selected in the console", ImVec2{ 0.0f, 0.0f })) {
                if (auto* t = SKSE::GetTaskInterface()) {
                    t->AddTask([]() {
                        const auto  ref = RE::Console::GetSelectedRef();
                        auto*       base = ref ? ref->GetBaseObject() : nullptr;
                        auto*       model = base ? base->As<RE::TESModel>() : nullptr;
                        const char* path = model ? model->GetModel() : nullptr;
                        if (path && *path) {
                            Blacklist::Add(path);
                        }
                    });
                }
            }
            if (g_ui.inputText) {
                static char entry[160]{};
                g_ui.inputText("Mesh name or path part", entry, sizeof(entry), 0, nullptr, nullptr);
                if (g_ui.button("Add what is typed", ImVec2{ 0.0f, 0.0f }) && Blacklist::Add(entry)) {
                    entry[0] = 0;
                }
            }
            for (const auto& e : Blacklist::List()) {
                std::snprintf(buf, sizeof(buf), "Remove  %s", e.c_str());
                if (g_ui.button(buf, ImVec2{ 0.0f, 0.0f })) {
                    Blacklist::Remove(e);
                }
            }

            Separator("Status");
            if (!st.hooked.load(std::memory_order_relaxed)) {
                Text("Not active: hooks not installed (see InteractiveFoliage.log).");
                return;
            }
            if (st.ridingPause.load(std::memory_order_relaxed)) {
                Text("Paused: the player is riding.");
            }
            std::snprintf(buf, sizeof(buf), "Actors: %u, dead bodies: %u | Tracked: %u trees, %u plants, %u statics", st.actors.load(std::memory_order_relaxed),
                st.deadBodies.load(std::memory_order_relaxed), st.trees.load(std::memory_order_relaxed), st.plants.load(std::memory_order_relaxed), st.statics.load(std::memory_order_relaxed));
            Text(buf);
            std::snprintf(buf, sizeof(buf), "Models read: %u (%u waiting) | Moving pieces: %u (%u draws)", st.models.load(std::memory_order_relaxed),
                st.pendingModels.load(std::memory_order_relaxed), st.activePieces.load(std::memory_order_relaxed),
                st.clones.load(std::memory_order_relaxed));
            Text(buf);
            if (cfg.grass.load(std::memory_order_relaxed) || cfg.waterGrass.load(std::memory_order_relaxed)) {
                auto& gs = Grass::GetStatus();
                if (gs.stopped.load(std::memory_order_relaxed)) {
                    Text("Grass: stopped after a fault (see InteractiveFoliage.log). Restart the game.");
                } else {
                    std::snprintf(buf, sizeof(buf), "Grass: %u clumps leaning in %u of %u groups", gs.movingClumps.load(std::memory_order_relaxed),
                        gs.movingGroups.load(std::memory_order_relaxed), gs.groups.load(std::memory_order_relaxed));
                    Text(buf);
                }
            }
            std::snprintf(buf, sizeof(buf), "Last push: %s", Foliage::GetLastPushText().c_str());
            Text(buf);
        }

        template <class T>
        bool Resolve(HMODULE a_mod, const char* a_name, T& a_out)
        {
            a_out = reinterpret_cast<T>(GetProcAddress(a_mod, a_name));
            return a_out != nullptr;
        }
    }

    void Install()
    {
        const HMODULE m = GetModuleHandleW(L"SKSEMenuFramework.dll");
        if (!m) {
            SKSE::log::info("SKSE Menu Framework not found: settings only in InteractiveFoliage.ini");
            return;
        }
        using FnAddSectionItem = void (*)(const char*, void(__stdcall*)());
        FnAddSectionItem addSection = nullptr;
        const bool ok = Resolve(m, "AddSectionItem", addSection) && Resolve(m, "igCheckbox", g_ui.checkbox) &&
                        Resolve(m, "igSliderFloat", g_ui.sliderFloat) && Resolve(m, "igButton", g_ui.button) &&
                        Resolve(m, "igTextUnformatted", g_ui.text);
        Resolve(m, "igSeparatorText", g_ui.separatorText);
        Resolve(m, "igInputText", g_ui.inputText);
        if (!ok) {
            SKSE::log::warn("SKSE Menu Framework exports incomplete: settings only in InteractiveFoliage.ini");
            return;
        }
        addSection("Interactive Foliage/Settings", &DrawPanel);
        SKSE::log::info("Settings page registered with SKSE Menu Framework");
    }
}

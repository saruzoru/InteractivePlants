// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "Settings.h"

#include <Windows.h>

namespace IFol
{
    namespace
    {
        Settings g_settings;
        float    g_lastIniDebugBend = 0.0f;

        std::wstring IniPath()
        {
            std::error_code ec;
            auto p = std::filesystem::current_path(ec) / L"Data" / L"SKSE" / L"Plugins" / L"InteractiveFoliage.ini";
            return p.wstring();
        }

        std::wstring ReadStr(const wchar_t* key, const wchar_t* def)
        {
            wchar_t buf[256]{};
            GetPrivateProfileStringW(L"Settings", key, def, buf, static_cast<DWORD>(std::size(buf)), IniPath().c_str());
            return buf;
        }

        bool ReadBool(const wchar_t* key, bool def)
        {
            const auto s = ReadStr(key, def ? L"1" : L"0");
            return !s.empty() && (s[0] == L'1' || s[0] == L't' || s[0] == L'T');
        }

        float ReadFloat(const wchar_t* key, float def, float lo, float hi)
        {
            const auto s = ReadStr(key, std::to_wstring(def).c_str());
            try {
                return std::clamp(std::stof(s), lo, hi);
            } catch (...) {
                return def;
            }
        }

        void WriteBool(const wchar_t* key, bool v)
        {
            WritePrivateProfileStringW(L"Settings", key, v ? L"1" : L"0", IniPath().c_str());
        }

        void WriteFloat(const wchar_t* key, float v, int decimals)
        {
            wchar_t buf[64]{};
            swprintf_s(buf, decimals == 0 ? L"%.0f" : (decimals == 1 ? L"%.1f" : L"%.2f"), v);
            WritePrivateProfileStringW(L"Settings", key, buf, IniPath().c_str());
        }
    }

    Settings& GetSettings() { return g_settings; }

    namespace
    {
        constexpr const wchar_t* kInclude =
            L"trees\\,plants\\,shrub,bush,fern,vine,ivy,moss,branch,flora,driftwood,deadtree,dead_tree,thicket,reed,cattail,sapling,roots,dirtcliff,boxwood,hedge,topiary";
        constexpr const wchar_t* kExclude =
            L"architecture\\,clutter\\,furniture\\,effects\\,lod\\,_lod,rock,mountain,stump,cutlog,woodpile,mushroom,nest,templetree,ninedivine,web,grass";
        constexpr const wchar_t* kGrassExclude = L"rock,stone,pebble,driftwood";

        std::vector<std::string> ReadList(const wchar_t* key, const wchar_t* def)
        {
            wchar_t buf[2048]{};
            GetPrivateProfileStringW(L"Settings", key, def, buf, static_cast<DWORD>(std::size(buf)), IniPath().c_str());
            std::vector<std::string> out;
            std::string              cur;
            for (const wchar_t* c = buf;; ++c) {
                if (*c == L',' || *c == 0) {
                    while (!cur.empty() && cur.back() == ' ') {
                        cur.pop_back();
                    }
                    if (!cur.empty()) {
                        out.push_back(cur);
                    }
                    cur.clear();
                    if (*c == 0) {
                        break;
                    }
                } else if (*c < 128 && !(cur.empty() && *c == L' ')) {
                    cur.push_back(static_cast<char>(std::tolower(static_cast<int>(*c))));
                }
            }
            return out;
        }

        int ReadInt(const wchar_t* key, int def, int lo, int hi)
        {
            return std::clamp(static_cast<int>(GetPrivateProfileIntW(L"Settings", key, def, IniPath().c_str())), lo, hi);
        }
    }

    void LoadSettings()
    {
        auto& s = g_settings;
        s.enabled.store(ReadBool(L"bEnabled", true));
        s.trees.store(ReadBool(L"bTrees", true));
        s.plants.store(ReadBool(L"bPlants", true));
        s.plantLighting.store(ReadBool(L"bKeepPlantLighting", true));
        s.statics.store(ReadBool(L"bStatics", true));
        s.npcs.store(ReadBool(L"bNPCs", true));
        s.deadBodies.store(ReadBool(L"bDeadBodies", false));
        s.maxDeadBodies.store(ReadInt(L"iMaxDeadBodies", 4, 0, 16));
        s.weapons.store(ReadBool(L"bPlayerWeapon", true));
        s.arrows.store(ReadBool(L"bArrows", true));
        s.spells.store(ReadBool(L"bSpells", true));
        s.shouts.store(ReadBool(L"bShouts", true));
        s.arrowForce.store(ReadFloat(L"fArrowForce", 1.0f, 0.0f, 3.0f));
        s.spellForce.store(ReadFloat(L"fSpellForce", 1.0f, 0.0f, 3.0f));
        s.shoutForce.store(ReadFloat(L"fShoutForce", 1.0f, 0.0f, 3.0f));
        s.grass.store(ReadBool(L"bGrass", false));
        s.waterGrass.store(ReadBool(L"bWaterGrass", true));
        s.grassStrength.store(ReadFloat(L"fGrassStrength", 1.0f, 0.0f, 2.0f));
        s.grassCurve.store(ReadBool(L"bGrassCurve", true));
        s.grassReach.store(ReadFloat(L"fGrassReach", 30.0f, 5.0f, 100.0f));
        s.grassSpeed.store(ReadFloat(L"fGrassSwingSpeed", 1.0f, 0.2f, 4.0f));
        s.grassDamping.store(ReadFloat(L"fGrassDamping", 0.3f, 0.05f, 1.5f));
        s.maxNpcs.store(ReadInt(L"iMaxNPCs", 8, 0, 32));
        s.maxPieces.store(ReadInt(L"iMaxMovingPieces", 200, 8, 600));
        s.segments.store(ReadInt(L"iStrandSegments", 12, 1, 12));
        s.cutCards.store(ReadBool(L"bCutFlatCards", true));
        s.strands.store(ReadInt(L"iStrandsPerCard", 4, 1, 8));
        s.strength.store(ReadFloat(L"fStrength", 0.5f, 0.0f, 2.5f));
        s.smallStrength.store(ReadFloat(L"fSmallPlantStrength", 0.5f, 0.0f, 2.0f));
        s.hangStrength.store(ReadFloat(L"fHangingStrength", 1.25f, 0.0f, 4.0f));
        s.treeStrength.store(ReadFloat(L"fTreeBranchStrength", 1.6f, 0.0f, 4.0f));
        s.stiffness.store(ReadFloat(L"fStiffness", 1.0f, 0.3f, 3.0f));
        s.actorRadius.store(ReadFloat(L"fActorRadius", 22.0f, 5.0f, 80.0f));
        s.releaseDamping.store(ReadFloat(L"fReleaseDamping", 0.22f, 0.05f, 1.5f));
        s.underwater.store(ReadBool(L"bUnderwater", true));
        s.scanRadius.store(ReadFloat(L"fScanRadius", 3000.0f, 500.0f, 8000.0f));
        s.delayedRelease.store(ReadBool(L"bDelayedRelease", false));
        s.pauseRiding.store(ReadBool(L"bPauseWhileRiding", false));
        s.debug.store(ReadBool(L"bDebugLog", false));
        s.include = ReadList(L"sIncludePaths", kInclude);
        s.exclude = ReadList(L"sExcludePaths", kExclude);
        s.grassExclude = ReadList(L"sGrassExcludePaths", kGrassExclude);
        for (auto& e : s.grassExclude) {
            std::ranges::replace(e, '/', '\\');
        }
        g_lastIniDebugBend = ReadFloat(L"fDebugBendDegrees", 0.0f, -60.0f, 60.0f);
        s.debugBend.store(g_lastIniDebugBend);
        SKSE::log::info(
            "Settings: enabled={} trees={} plants={} statics={} npcs={} (max {}) deadBodies={} (max {}) maxMovingPieces={} strandSegments={} cutFlatCards={} strandsPerCard={} strength={:.2f} (small plants x{:.2f}, hanging x{:.2f}, tree branches x{:.2f}) stiffness={:.2f} "
            "actorRadius={:.0f} releaseDamping={:.2f} underwater={} waterGrass={} grassCurve={} scanRadius={:.0f} include={} exclude={} grassExclude={} delayedRelease={} pauseWhileRiding={} debug={}",
            s.enabled.load(), s.trees.load(), s.plants.load(), s.statics.load(), s.npcs.load(), s.maxNpcs.load(), s.deadBodies.load(),
            s.maxDeadBodies.load(), s.maxPieces.load(),
            s.segments.load(), s.cutCards.load(), s.strands.load(), s.strength.load(), s.smallStrength.load(), s.hangStrength.load(), s.treeStrength.load(), s.stiffness.load(), s.actorRadius.load(), s.releaseDamping.load(), s.underwater.load(), s.waterGrass.load(), s.grassCurve.load(), s.scanRadius.load(), s.include.size(),
            s.exclude.size(), s.grassExclude.size(), s.delayedRelease.load(), s.pauseRiding.load(), s.debug.load());
        Blacklist::Load();
    }

    void SaveSettings()
    {
        auto& s = g_settings;
        WriteBool(L"bEnabled", s.enabled.load());
        WriteBool(L"bTrees", s.trees.load());
        WriteBool(L"bPlants", s.plants.load());
        WriteBool(L"bKeepPlantLighting", s.plantLighting.load());
        WriteBool(L"bStatics", s.statics.load());
        WriteBool(L"bNPCs", s.npcs.load());
        WriteBool(L"bDeadBodies", s.deadBodies.load());
        WriteFloat(L"iMaxDeadBodies", static_cast<float>(s.maxDeadBodies.load()), 0);
        WriteBool(L"bPlayerWeapon", s.weapons.load());
        WriteBool(L"bArrows", s.arrows.load());
        WriteBool(L"bSpells", s.spells.load());
        WriteBool(L"bShouts", s.shouts.load());
        WriteFloat(L"fArrowForce", s.arrowForce.load(), 2);
        WriteFloat(L"fSpellForce", s.spellForce.load(), 2);
        WriteFloat(L"fShoutForce", s.shoutForce.load(), 2);
        WriteBool(L"bGrass", s.grass.load());
        WriteBool(L"bWaterGrass", s.waterGrass.load());
        WriteFloat(L"fGrassStrength", s.grassStrength.load(), 2);
        WriteBool(L"bGrassCurve", s.grassCurve.load());
        WriteFloat(L"fGrassReach", s.grassReach.load(), 0);
        WriteFloat(L"fGrassSwingSpeed", s.grassSpeed.load(), 2);
        WriteFloat(L"fGrassDamping", s.grassDamping.load(), 2);
        WriteFloat(L"iMaxNPCs", static_cast<float>(s.maxNpcs.load()), 0);
        WriteFloat(L"iMaxMovingPieces", static_cast<float>(s.maxPieces.load()), 0);
        WriteFloat(L"iStrandSegments", static_cast<float>(s.segments.load()), 0);
        WriteBool(L"bCutFlatCards", s.cutCards.load());
        WriteFloat(L"iStrandsPerCard", static_cast<float>(s.strands.load()), 0);
        WriteFloat(L"fStrength", s.strength.load(), 2);
        WriteFloat(L"fSmallPlantStrength", s.smallStrength.load(), 2);
        WriteFloat(L"fHangingStrength", s.hangStrength.load(), 2);
        WriteFloat(L"fTreeBranchStrength", s.treeStrength.load(), 2);
        WriteFloat(L"fStiffness", s.stiffness.load(), 2);
        WriteFloat(L"fActorRadius", s.actorRadius.load(), 0);
        WriteFloat(L"fReleaseDamping", s.releaseDamping.load(), 2);
        WriteBool(L"bUnderwater", s.underwater.load());
        WriteFloat(L"fScanRadius", s.scanRadius.load(), 0);
        WriteBool(L"bDelayedRelease", s.delayedRelease.load());
        WriteBool(L"bPauseWhileRiding", s.pauseRiding.load());
        WriteBool(L"bDebugLog", s.debug.load());
        SKSE::log::info("Settings saved to InteractiveFoliage.ini");
    }

    namespace Blacklist
    {
        namespace
        {
            std::mutex                 g_lock;
            std::vector<std::string>   g_list;
            std::atomic<std::uint32_t> g_generation{ 0 };

            std::filesystem::path FilePath()
            {
                return std::filesystem::path(IniPath()).replace_filename(L"InteractiveFoliage_Blacklist.txt");
            }

            std::string Clean(std::string a_text)
            {
                std::string out;
                for (const char c : a_text) {
                    if (c == '\r' || c == '\n') {
                        break;
                    }
                    out.push_back(c == '/' ? '\\' : static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
                }
                while (!out.empty() && (out.back() == ' ' || out.back() == '\t')) {
                    out.pop_back();
                }
                const auto first = out.find_first_not_of(" \t");
                return first == std::string::npos ? std::string() : out.substr(first);
            }

            void Save()
            {
                std::ofstream out(FilePath(), std::ios::trunc);
                if (!out) {
                    SKSE::log::warn("Blacklist: cannot write InteractiveFoliage_Blacklist.txt");
                    return;
                }
                out << "; Interactive Foliage leaves alone every plant whose mesh path contains one of these lines.\n";
                for (const auto& e : g_list) {
                    out << e << "\n";
                }
            }
        }

        void Load()
        {
            std::lock_guard lock(g_lock);
            g_list.clear();
            std::ifstream in(FilePath());
            std::string   line;
            while (in && std::getline(in, line)) {
                auto e = Clean(line);
                if (!e.empty() && e[0] != ';' && std::ranges::find(g_list, e) == g_list.end()) {
                    g_list.push_back(std::move(e));
                }
            }
            g_generation.fetch_add(1, std::memory_order_relaxed);
            SKSE::log::info("Blacklist: {} entries", g_list.size());
        }

        std::vector<std::string> List()
        {
            std::lock_guard lock(g_lock);
            return g_list;
        }

        bool Has(const std::string& a_lowerPath)
        {
            std::lock_guard lock(g_lock);
            return std::ranges::any_of(g_list, [&](const std::string& e) { return a_lowerPath.find(e) != std::string::npos; });
        }

        bool Add(std::string a_entry)
        {
            auto e = Clean(std::move(a_entry));
            if (e.size() < 3 || e[0] == ';') {
                return false;
            }
            std::lock_guard lock(g_lock);
            if (std::ranges::find(g_list, e) != g_list.end()) {
                return false;
            }
            SKSE::log::info("Blacklist: added {}", e);
            g_list.push_back(std::move(e));
            Save();
            g_generation.fetch_add(1, std::memory_order_relaxed);
            return true;
        }

        void Remove(const std::string& a_entry)
        {
            std::lock_guard lock(g_lock);
            if (std::erase(g_list, a_entry) > 0) {
                SKSE::log::info("Blacklist: removed {}", a_entry);
                Save();
                g_generation.fetch_add(1, std::memory_order_relaxed);
            }
        }

        std::uint32_t Generation() { return g_generation.load(std::memory_order_relaxed); }
    }

    void ReloadDebugKeys()
    {
        const float bend = ReadFloat(L"fDebugBendDegrees", 0.0f, -60.0f, 60.0f);
        if (bend != g_lastIniDebugBend) {
            SKSE::log::info("INI fDebugBendDegrees {:.1f} -> {:.1f}", g_settings.debugBend.load(), bend);
            g_lastIniDebugBend = bend;
            g_settings.debugBend.store(bend);
        }

        static int lastCurve = -1;
        const bool curve = ReadBool(L"bGrassCurve", true);
        if (lastCurve >= 0 && static_cast<int>(curve) != lastCurve) {
            SKSE::log::info("INI bGrassCurve {} -> {}", lastCurve != 0, curve);
            g_settings.grassCurve.store(curve);
        }
        lastCurve = curve ? 1 : 0;
    }
}

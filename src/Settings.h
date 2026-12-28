// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

namespace IFol
{
    struct Settings
    {
        std::atomic<bool>  enabled{ true };
        std::atomic<bool>  trees{ true };
        std::atomic<bool>  plants{ true };
        std::atomic<bool>  plantLighting{ true };
        std::atomic<bool>  statics{ true };
        std::atomic<bool>  npcs{ true };
        std::atomic<bool>  deadBodies{ false };
        std::atomic<bool>  weapons{ true };

        std::atomic<bool>  arrows{ true };
        std::atomic<bool>  spells{ true };
        std::atomic<bool>  shouts{ true };
        std::atomic<float> arrowForce{ 1.0f };
        std::atomic<float> spellForce{ 1.0f };
        std::atomic<float> shoutForce{ 1.0f };
        std::atomic<bool>  grass{ false };
        std::atomic<bool>  waterGrass{ true };
        std::atomic<float> grassStrength{ 1.0f };
        std::atomic<bool>  grassCurve{ true };
        std::atomic<float> grassReach{ 30.0f };
        std::atomic<float> grassSpeed{ 1.0f };
        std::atomic<float> grassDamping{ 0.3f };
        std::atomic<int>   maxNpcs{ 8 };
        std::atomic<int>   maxDeadBodies{ 4 };
        std::atomic<int>   maxPieces{ 200 };
        std::atomic<int>   segments{ 12 };
        std::atomic<int>   strands{ 4 };
        std::atomic<bool>  cutCards{ true };
        std::atomic<float> strength{ 0.5f };
        std::atomic<float> smallStrength{ 0.5f };
        std::atomic<float> hangStrength{ 1.25f };
        std::atomic<float> treeStrength{ 1.6f };
        std::atomic<float> stiffness{ 1.0f };
        std::atomic<float> actorRadius{ 22.0f };
        std::atomic<float> releaseDamping{ 0.22f };

        std::atomic<bool>  underwater{ true };
        std::atomic<float> scanRadius{ 3000.0f };

        std::atomic<bool>  delayedRelease{ false };
        std::atomic<bool>  pauseRiding{ false };
        std::atomic<bool>  debug{ false };
        std::atomic<float> debugBend{ 0.0f };

        std::vector<std::string> include;
        std::vector<std::string> exclude;

        std::vector<std::string> grassExclude;
    };

    Settings& GetSettings();
    void      LoadSettings();
    void      SaveSettings();
    void      ReloadDebugKeys();

    namespace Blacklist
    {
        void                     Load();
        std::vector<std::string> List();
        bool                     Has(const std::string& a_lowerPath);
        bool                     Add(std::string a_entry);
        void                     Remove(const std::string& a_entry);
        std::uint32_t            Generation();
    }
}

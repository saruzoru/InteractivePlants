// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

namespace IFol
{
    // Read at load (Data/SKSE/Plugins/InteractiveFoliage.ini) and editable live from the F1 menu: atomics only,
    // except the two path lists, which are read once at load. Distances in game units.
    struct Settings
    {
        std::atomic<bool>  enabled{ true };
        std::atomic<bool>  trees{ true };     // trees with a trunk and boughs
        std::atomic<bool>  plants{ true };    // bushes, shrubs, ferns, flowers, hanging moss
        std::atomic<bool>  statics{ true };   // dead and fallen trees, driftwood, vines placed as plain statics
        std::atomic<bool>  npcs{ true };      // NPCs and creatures push too, not only the player
        std::atomic<bool>  weapons{ true };   // the player's weapon pushes while attacking
        // What is in flight blows foliage aside, each kind with its own switch and force (1 = as built).
        std::atomic<bool>  arrows{ true };    // arrows and bolts
        std::atomic<bool>  spells{ true };    // spell projectiles, streams, lightning, and where they go off
        std::atomic<bool>  shouts{ true };    // the wave of a shout or a breath
        std::atomic<float> arrowForce{ 1.0f };
        std::atomic<float> spellForce{ 1.0f };
        std::atomic<float> shoutForce{ 1.0f };
        std::atomic<bool>  grass{ false };    // grass leans away from actors (off unless switched on)
        std::atomic<float> grassStrength{ 1.0f };  // scales how far grass leans (1 = about 35 degrees)
        std::atomic<float> grassReach{ 30.0f };    // grass starts to lean this far outside an actor's body
        std::atomic<float> grassSpeed{ 1.0f };     // scales how fast grass swings back
        std::atomic<float> grassDamping{ 0.3f };   // damping ratio while grass swings back (lower = more wobble)
        std::atomic<int>   maxNpcs{ 8 };      // only this many, the ones nearest the player
        std::atomic<int>   maxPieces{ 200 };  // pieces that may be moving at one time
        std::atomic<int>   segments{ 12 };    // a hanging strand bends in up to this many segments (read when a model is first seen)
        std::atomic<int>   strands{ 4 };      // a root or vine card is parted into up to this many strands, 1 = never (same; needs cutCards)
        std::atomic<bool>  cutCards{ true };  // flat root, vine and moss cards are cut across so they bend in segments too (same)
        std::atomic<float> strength{ 0.5f };  // scales how far pieces may turn
        std::atomic<float> smallStrength{ 0.5f };  // ... times this for flowers and other small plants
        std::atomic<float> hangStrength{ 1.25f };   // ... times this for hanging vines, roots and moss
        std::atomic<float> treeStrength{ 1.6f };   // ... times this for the branches of trees
        std::atomic<float> stiffness{ 1.0f }; // scales how fast pieces swing
        std::atomic<float> actorRadius{ 22.0f };     // body radius of a human-sized actor (scaled by actor scale)
        std::atomic<float> releaseDamping{ 0.22f };  // damping ratio while swinging back (lower = more wobble)
        std::atomic<float> scanRadius{ 3000.0f };    // how far around the player plants and NPCs are looked for
        // A copy of a piece that is let go, and a plant whose 3D the game has unloaded, are held a few seconds before
        // our last reference goes, in case game code still points at them for a frame or two.
        std::atomic<bool>  delayedRelease{ false };
        std::atomic<bool>  pauseRiding{ false };  // nothing moves while the player rides (horse or dragon)
        std::atomic<bool>  debug{ false };
        std::atomic<float> debugBend{ 0.0f };  // test aid: swing every piece near the player this many degrees

        // Plain statics count as plants only when their model path contains one of 'include'. A path containing one
        // of 'exclude' is never touched, whatever its type.
        std::vector<std::string> include;
        std::vector<std::string> exclude;
        // Grass whose mesh path contains one of these never leans (rocks placed as grass, for one).
        std::vector<std::string> grassExclude;
    };

    Settings& GetSettings();
    void      LoadSettings();
    void      SaveSettings();
    void      ReloadDebugKeys();  // main thread, about once a second while bDebugLog=1

    // Plants the user wants left alone, whatever their type: lower-case parts of mesh paths, one per line in
    // Data/SKSE/Plugins/InteractiveFoliage_Blacklist.txt (written on every change, not part of the release, so an
    // update of the mod keeps it). Any thread.
    namespace Blacklist
    {
        void                     Load();
        std::vector<std::string> List();
        bool                     Has(const std::string& a_lowerPath);
        bool                     Add(std::string a_entry);  // false: empty or already there
        void                     Remove(const std::string& a_entry);
        std::uint32_t            Generation();  // changes with every Add and Remove
    }
}

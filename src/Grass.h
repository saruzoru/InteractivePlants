// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

namespace IFol::Grass
{
    struct Pusher  // an actor's body (or a weapon) as a capsule, world space
    {
        RE::NiPoint3 a0;
        RE::NiPoint3 a1;
        float        radius{ 0.0f };
        // Something in flight instead of a body: grass is not held aside but blown, once, and swings back.
        RE::NiPoint3 vel;             // the way it blows (not used by a blast)
        bool         blast{ false };  // blows outward from a0
        float        gust{ 0.0f };    // 0 = a body; else how hard it blows (1 = as far as a body pushes)
    };

    struct Status
    {
        std::atomic<std::uint32_t> groups{ 0 };        // grass buffers the game holds right now
        std::atomic<std::uint32_t> movingClumps{ 0 };  // clumps leaning or swinging back
        std::atomic<std::uint32_t> movingGroups{ 0 };  // buffers written this frame
        std::atomic<bool>          stopped{ false };   // switched itself off after a fault
    };

    // Main thread, once a frame. a_on false: puts every clump back and does nothing else.
    void Tick(const Pusher* a_pushers, std::size_t a_count, float a_dt, bool a_on);

    // Game load / new game: the next Tick puts back whatever is still leaning.
    void Forget();

    Status& GetStatus();
    void    LogStats();  // debug log, with the 5 s stats
}

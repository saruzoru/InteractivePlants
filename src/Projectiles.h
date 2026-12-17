// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

namespace IFol::Projectiles
{
    // Something in flight that blows foliage aside: an arrow, a spell bolt, a shout's wave, a stream of flames,
    // or the blast where one of them went off.
    struct Push
    {
        RE::NiPoint3 a0;             // the path it took this frame (a blast: its centre, twice)
        RE::NiPoint3 a1;
        float        radius{ 0.0f };
        RE::NiPoint3 vel;            // the speed foliage in its way takes up (not used by a blast)
        float        blast{ 0.0f };  // > 0: a blast; foliage is thrown outward at up to this speed, less further out
        float        power{ 0.0f };  // how hard grass is blown (1 = as far as a body pushes it)
        float        limit{ 1.0f };  // how fast a piece may be set turning, against what a swung weapon may
        RE::NiPoint3 ahead;          // where it will be shortly: plants there are looked at in time
        bool         stream{ false };  // continuous pressure while the spell is held
    };

    // Main thread, once a frame. Appends what is in flight within a_range of a_centre.
    void Collect(const RE::NiPoint3& a_centre, float a_range, float a_dt, std::vector<Push>& a_out);

    void Reset();     // game load
    void LogStats();  // debug log, with the 5 s stats
}

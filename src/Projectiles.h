// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

namespace IFol::Projectiles
{
    struct Push
    {
        RE::NiPoint3 a0;
        RE::NiPoint3 a1;
        float        radius{ 0.0f };
        RE::NiPoint3 vel;
        float        blast{ 0.0f };
        float        power{ 0.0f };
        float        limit{ 1.0f };
        RE::NiPoint3 ahead;
        bool         stream{ false };
    };

    void Collect(const RE::NiPoint3& a_centre, float a_range, float a_dt, std::vector<Push>& a_out);

    void Reset();
    void LogStats();
}

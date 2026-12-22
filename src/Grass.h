// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

namespace IFol::Grass
{
    struct Pusher
    {
        RE::NiPoint3 a0;
        RE::NiPoint3 a1;
        float        radius{ 0.0f };

        RE::NiPoint3 vel;
        bool         blast{ false };
        float        gust{ 0.0f };
        RE::NiPoint3 bodyVel;
    };

    struct Status
    {
        std::atomic<std::uint32_t> groups{ 0 };
        std::atomic<std::uint32_t> movingClumps{ 0 };
        std::atomic<std::uint32_t> movingGroups{ 0 };
        std::atomic<bool>          stopped{ false };
    };

    void Tick(const Pusher* a_pushers, std::size_t a_count, float a_dt, bool a_on, bool a_waterOnly);

    struct BodyPart
    {
        RE::NiPoint3  a0;
        RE::NiPoint3  a1;
        float         radius{ 0.0f };
        RE::NiPoint3  vel;
        std::uint32_t body{ 0 };
    };

    void SetBodies(const BodyPart* a_parts, std::size_t a_count);

    bool AnyWaterGrass();

    void Forget();

    Status& GetStatus();
    void    LogStats();
}

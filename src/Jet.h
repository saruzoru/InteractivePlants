// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace IFol
{
    struct JetBend
    {
        float lean;
        float sway;
    };

    // Radians about the push axis and the axis across it. The slower gust travels through
    // the whole plant. Individual tips flutter out of phase. Leave room below the bend stop.
    inline JetBend StreamBend(float time, std::uint32_t plant, std::uint32_t piece, float rate, float maxAngle)
    {
        const float phase = static_cast<float>(plant & 255u) * 0.024543693f;
        const float tip = phase + static_cast<float>((piece * 157u) & 255u) * 0.024543693f;
        const float angle = std::min(maxAngle, rate * 0.20f);
        return {
            angle * (0.79f + 0.11f * std::sin(14.0f * time + phase) + 0.06f * std::sin(29.0f * time + tip)),
            angle * (0.15f * std::sin(17.0f * time + phase) + 0.09f * std::sin(31.0f * time + tip))
        };
    }
}

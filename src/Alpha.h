// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace IFol::Analysis
{
    struct AlphaMap
    {
        int                       w{ 0 }, h{ 0 };
        std::vector<std::uint8_t> a;

        float At(float a_u, float a_v) const;
    };

    struct DdsLevel
    {
        std::uint64_t offset{ 0 }, size{ 0 };
        int           w{ 0 }, h{ 0 };
        int           format{ 0 };
        int           step{ 0 };
    };

    constexpr std::size_t kDdsHeaderSize = 148;

    bool PickDdsLevel(const std::uint8_t* a_header, std::size_t a_size, int a_maxSide, DdsLevel& a_out);

    bool DecodeDdsAlpha(const DdsLevel& a_level, const std::uint8_t* a_data, std::size_t a_size, AlphaMap& a_out);
}

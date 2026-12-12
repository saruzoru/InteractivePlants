// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
//
// Reads how opaque a texture is (its alpha channel, at a low resolution) out of a .dds file. No game dependencies:
// also builds into the offline test tool.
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

        // 0 (clear) to 1 (opaque) at a texture coordinate; coordinates wrap
        float At(float a_u, float a_v) const;
    };

    // One mip level of a .dds file.
    struct DdsLevel
    {
        std::uint64_t offset{ 0 }, size{ 0 };  // where its data is in the file
        int           w{ 0 }, h{ 0 };
        int           format{ 0 };
        int           step{ 0 };  // 0: every texel is read. n: one value (the most opaque texel) per n-th block / texel
    };

    constexpr std::size_t kDdsHeaderSize = 148;

    // a_header: the first kDdsHeaderSize bytes of the file (fewer when the file is shorter). Picks the largest mip
    // level no larger than a_maxSide. False: not a texture with an alpha channel this code can read.
    bool PickDdsLevel(const std::uint8_t* a_header, std::size_t a_size, int a_maxSide, DdsLevel& a_out);

    // a_data: the bytes of that level (a_level.size of them)
    bool DecodeDdsAlpha(const DdsLevel& a_level, const std::uint8_t* a_data, std::size_t a_size, AlphaMap& a_out);
}

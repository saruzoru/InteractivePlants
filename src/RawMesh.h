// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace IFol::RawMesh
{
    inline bool Fits(const std::vector<std::uint16_t>& a_idx)
    {
        return a_idx.empty() || *std::max_element(a_idx.begin(), a_idx.end()) < a_idx.size();
    }

    inline bool Compact(const std::vector<std::uint16_t>& a_idx, const std::uint8_t* a_vertices, std::size_t a_count, std::size_t a_stride,
        std::vector<std::uint16_t>& a_outIdx, std::vector<std::uint8_t>& a_outVertices)
    {
        constexpr std::uint16_t                        kNone = 0xFFFF;
        static thread_local std::vector<std::uint16_t> number;
        if (number.size() < a_count) {
            number.resize(a_count, kNone);
        }
        a_outIdx.clear();
        a_outVertices.clear();
        a_outIdx.reserve(a_idx.size());
        std::vector<std::uint16_t> used;
        used.reserve(std::min(a_idx.size(), a_count));
        bool ok = true;
        for (const auto v : a_idx) {
            if (v >= a_count) {
                ok = false;
                break;
            }
            if (number[v] == kNone) {
                number[v] = static_cast<std::uint16_t>(used.size());
                used.push_back(v);
            }
            a_outIdx.push_back(number[v]);
        }
        a_outVertices.resize(used.size() * a_stride);
        for (std::size_t k = 0; k < used.size(); ++k) {
            std::memcpy(a_outVertices.data() + k * a_stride, a_vertices + static_cast<std::size_t>(used[k]) * a_stride, a_stride);
            number[used[k]] = kNone;
        }
        return ok;
    }
}

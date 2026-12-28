// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace IFol::PlantLighting
{
    struct Mesh
    {
        std::vector<std::uint8_t> bytes;
        std::vector<std::vector<std::uint16_t>> vertices;
        std::size_t stride{ 0 };

        bool Init(const std::vector<std::uint16_t>& a_indices, const std::vector<std::int16_t>& a_pieces,
            const std::vector<std::uint8_t>& a_shared, std::size_t a_pieceCount, const std::uint8_t* a_original,
            std::size_t a_count, std::size_t a_stride)
        {
            bytes.clear();
            vertices.clear();
            if (!a_original || !a_count || a_count > 8192 || a_stride < 16 || a_stride > 64 ||
                !a_pieceCount || a_pieceCount > 32768 || a_indices.empty() || a_indices.size() % 3 ||
                a_indices.size() / 3 != a_pieces.size() || (!a_shared.empty() && a_shared.size() != a_pieces.size()) ||
                std::ranges::any_of(a_shared, [](auto s) { return s != 0; })) {
                return false;
            }

            std::vector<std::int16_t> owner(a_count, -2);
            bool moves = false;
            for (std::size_t i = 0; i < a_indices.size(); ++i) {
                const auto v = a_indices[i];
                const auto p = a_pieces[i / 3];
                if (v >= a_count || v >= a_indices.size() || p < -1 || (p >= 0 && static_cast<std::size_t>(p) >= a_pieceCount) ||
                    (owner[v] != -2 && owner[v] != p)) {
                    return false;
                }
                owner[v] = p;
                moves = moves || p >= 0;
            }
            if (!moves) {
                return false;
            }
            vertices.resize(a_pieceCount);
            for (std::size_t v = 0; v < a_count; ++v) {
                if (owner[v] >= 0) {
                    vertices[owner[v]].push_back(static_cast<std::uint16_t>(v));
                }
            }
            stride = a_stride;
            bytes.assign(a_original, a_original + stride * a_count);
            return true;
        }

        bool InitCorners(const std::vector<std::uint16_t>& a_indices, const std::vector<std::int16_t>& a_pieces,
            const std::vector<std::uint8_t>& a_shared, std::size_t a_pieceCount, const std::uint8_t* a_original,
            std::size_t a_count, std::size_t a_stride, std::vector<std::uint16_t>& a_order, std::vector<std::uint8_t>& a_rest)
        {
            if (!a_original || !a_count || a_count > 8192 || a_indices.empty() || a_indices.size() > 8192 ||
                a_stride < 16 || a_stride > 64 || std::ranges::any_of(a_shared, [](auto s) { return s != 0; })) {
                return false;
            }
            a_order.resize(a_indices.size());
            a_rest.resize(a_indices.size() * a_stride);
            for (std::size_t i = 0; i < a_indices.size(); ++i) {
                if (a_indices[i] >= a_count || a_indices[i] >= a_indices.size()) {
                    return false;
                }
                a_order[i] = static_cast<std::uint16_t>(i);
                std::memcpy(a_rest.data() + i * a_stride, a_original + a_indices[i] * a_stride, a_stride);
            }
            return Init(a_order, a_pieces, a_shared, a_pieceCount, a_rest.data(), a_indices.size(), a_stride);
        }

        void Reset(const std::uint8_t* a_original)
        {
            if (a_original && !bytes.empty()) {
                std::memcpy(bytes.data(), a_original, bytes.size());
            }
        }

        template <class Transform>
        void Move(std::size_t a_piece, const std::uint8_t* a_original, Transform a_transform)
        {
            if (!a_original || a_piece >= vertices.size()) {
                return;
            }
            for (const auto v : vertices[a_piece]) {
                const auto offset = static_cast<std::size_t>(v) * stride;
                float xyz[3];
                std::memcpy(xyz, a_original + offset, sizeof(xyz));
                a_transform(xyz[0], xyz[1], xyz[2]);
                std::memcpy(bytes.data() + offset, xyz, sizeof(xyz));
            }
        }
    };
}

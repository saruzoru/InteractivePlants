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

        template <class Parent>
        bool Remap(const std::vector<std::uint16_t>& a_indices, const std::vector<std::int16_t>& a_pieces,
            const std::vector<std::uint8_t>& a_shared, std::size_t a_pieceCount, const std::uint8_t* a_original,
            std::size_t a_count, std::size_t a_stride, std::vector<std::uint16_t>& a_order, std::vector<std::uint8_t>& a_rest,
            Parent a_parent)
        {
            if (!a_original || !a_count || a_count > 8192 || !a_pieceCount || a_pieceCount > 32768 ||
                a_indices.empty() || a_indices.size() > 65535 * 3 || a_indices.size() != a_pieces.size() * 3 ||
                (!a_shared.empty() && a_shared.size() != a_pieces.size()) || a_stride < 16 || a_stride > 64) {
                return false;
            }
            struct Entry
            {
                std::int16_t piece;
                std::int16_t next;
                std::uint16_t source;
            };
            std::vector<std::int16_t> head(a_count, -1);
            std::vector<Entry> entries;
            entries.reserve(a_count);
            a_order.clear();
            a_order.reserve(a_indices.size());
            auto emit = [&](std::size_t t, std::int16_t p) {
                if (a_order.size() >= 65535 * 3) {
                    return false;
                }
                for (std::size_t k = 0; k < 3; ++k) {
                    const auto v = a_indices[3 * t + k];
                    if (v >= a_count) {
                        return false;
                    }
                    auto n = head[v];
                    while (n >= 0 && entries[n].piece != p) {
                        n = entries[n].next;
                    }
                    if (n < 0) {
                        if (entries.size() >= 8192) {
                            return false;
                        }
                        n = static_cast<std::int16_t>(entries.size());
                        entries.push_back({ p, head[v], v });
                        head[v] = n;
                    }
                    a_order.push_back(static_cast<std::uint16_t>(n));
                }
                return true;
            };
            bool moves = false;
            for (std::size_t t = 0; t < a_pieces.size(); ++t) {
                const auto p = a_pieces[t];
                if (p < -1 || (p >= 0 && static_cast<std::size_t>(p) >= a_pieceCount) || !emit(t, p)) {
                    return false;
                }
                moves = moves || p >= 0;
                if (!a_shared.empty() && a_shared[t]) {
                    if (p < 0) {
                        return false;
                    }
                    const auto parent = a_parent(p);
                    if (parent < -1 || parent >= p || !emit(t, static_cast<std::int16_t>(parent))) {
                        return false;
                    }
                }
            }
            if (!moves) {
                return false;
            }
            vertices.clear();
            vertices.resize(a_pieceCount);
            stride = a_stride;
            a_rest.resize(entries.size() * stride);
            for (std::size_t n = 0; n < entries.size(); ++n) {
                const auto& e = entries[n];
                if (e.piece >= 0) {
                    vertices[e.piece].push_back(static_cast<std::uint16_t>(n));
                }
                std::memcpy(a_rest.data() + n * stride, a_original + e.source * stride, stride);
            }
            bytes = a_rest;
            return true;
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

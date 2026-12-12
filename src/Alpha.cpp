// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "Alpha.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace IFol::Analysis
{
    namespace
    {
        enum Format : int
        {
            kBC1 = 1,
            kBC2,
            kBC3,
            kBC7,
            kRGBA8  // 32 bits a texel, alpha in the last byte
        };

        constexpr std::uint32_t FourCC(char a, char b, char c, char d)
        {
            return static_cast<std::uint32_t>(static_cast<std::uint8_t>(a)) | (static_cast<std::uint32_t>(static_cast<std::uint8_t>(b)) << 8) |
                   (static_cast<std::uint32_t>(static_cast<std::uint8_t>(c)) << 16) | (static_cast<std::uint32_t>(static_cast<std::uint8_t>(d)) << 24);
        }

        std::uint64_t LevelSize(int a_format, int a_w, int a_h)
        {
            if (a_format == kRGBA8) {
                return static_cast<std::uint64_t>(a_w) * static_cast<std::uint64_t>(a_h) * 4;
            }
            const std::uint64_t blocks = static_cast<std::uint64_t>(std::max(1, (a_w + 3) / 4)) * static_cast<std::uint64_t>(std::max(1, (a_h + 3) / 4));
            return blocks * (a_format == kBC1 ? 8 : 16);
        }

        void Bc1Alpha(const std::uint8_t* b, std::uint8_t* a_out)
        {
            const std::uint32_t c0 = b[0] | (b[1] << 8), c1 = b[2] | (b[3] << 8);
            std::uint32_t       bits = 0;
            std::memcpy(&bits, b + 4, 4);
            for (int i = 0; i < 16; ++i) {
                a_out[i] = (c0 <= c1 && ((bits >> (2 * i)) & 3) == 3) ? 0 : 255;
            }
        }

        void Bc2Alpha(const std::uint8_t* b, std::uint8_t* a_out)
        {
            for (int i = 0; i < 16; ++i) {
                a_out[i] = static_cast<std::uint8_t>(((b[i / 2] >> (4 * (i & 1))) & 15) * 17);
            }
        }

        void Bc3Alpha(const std::uint8_t* b, std::uint8_t* a_out)
        {
            std::uint32_t pal[8];
            pal[0] = b[0];
            pal[1] = b[1];
            if (pal[0] > pal[1]) {
                for (std::uint32_t i = 1; i < 7; ++i) {
                    pal[i + 1] = ((7 - i) * pal[0] + i * pal[1]) / 7;
                }
            } else {
                for (std::uint32_t i = 1; i < 5; ++i) {
                    pal[i + 1] = ((5 - i) * pal[0] + i * pal[1]) / 5;
                }
                pal[6] = 0;
                pal[7] = 255;
            }
            std::uint64_t bits = 0;
            std::memcpy(&bits, b + 2, 6);
            for (int i = 0; i < 16; ++i) {
                a_out[i] = static_cast<std::uint8_t>(pal[(bits >> (3 * i)) & 7]);
            }
        }

        // BC7: which of two subsets a texel belongs to (bit i of the entry: texel i), and the texel of the second
        // subset whose index is one bit shorter. Both as in the format's definition.
        constexpr std::uint16_t kPartition2[64] = {
            0xCCCC, 0x8888, 0xEEEE, 0xECC8, 0xC880, 0xFEEC, 0xFEC8, 0xEC80,
            0xC800, 0xFFEC, 0xFE80, 0xE800, 0xFFE8, 0xFF00, 0xFFF0, 0xF000,
            0xF710, 0x008E, 0x7100, 0x08CE, 0x008C, 0x7310, 0x3100, 0x8CCE,
            0x088C, 0x3110, 0x6666, 0x366C, 0x17E8, 0x0FF0, 0x718E, 0x399C,
            0xAAAA, 0xF0F0, 0x5A5A, 0x33CC, 0x3C3C, 0x55AA, 0x9696, 0xA55A,
            0x73CE, 0x13C8, 0x324C, 0x3BDC, 0x6996, 0xC33C, 0x9966, 0x0660,
            0x0272, 0x04E4, 0x4E40, 0x2720, 0xC936, 0x936C, 0x39C6, 0x639C,
            0x9336, 0x9CC6, 0x817E, 0xE718, 0xCCF0, 0x0FCC, 0x7744, 0xEE22,
        };
        constexpr std::uint8_t kAnchor2[64] = {
            15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15, 15,
            15, 2, 8, 2, 2, 8, 8, 15, 2, 8, 2, 2, 8, 8, 2, 2,
            15, 15, 6, 8, 2, 8, 15, 15, 2, 8, 2, 2, 2, 15, 15, 6,
            6, 2, 6, 8, 15, 15, 2, 2, 15, 15, 15, 15, 15, 2, 2, 15,
        };
        constexpr std::uint32_t kWeight2[4] = { 0, 21, 43, 64 };
        constexpr std::uint32_t kWeight3[8] = { 0, 9, 18, 27, 37, 46, 55, 64 };
        constexpr std::uint32_t kWeight4[16] = { 0, 4, 9, 13, 17, 21, 26, 30, 34, 38, 43, 47, 51, 55, 60, 64 };

        struct Bits
        {
            const std::uint8_t* p;
            int                 pos;

            std::uint32_t Get(int a_count)
            {
                std::uint32_t v = 0;
                for (int i = 0; i < a_count; ++i, ++pos) {
                    if (pos < 128) {
                        v |= static_cast<std::uint32_t>((p[pos >> 3] >> (pos & 7)) & 1) << i;
                    }
                }
                return v;
            }
        };

        inline std::uint8_t Mix(std::uint32_t a_e0, std::uint32_t a_e1, std::uint32_t a_weight)
        {
            return static_cast<std::uint8_t>(((64 - a_weight) * a_e0 + a_weight * a_e1 + 32) >> 6);
        }

        void Bc7Alpha(const std::uint8_t* b, std::uint8_t* a_out)
        {
            int mode = 0;
            while (mode < 8 && !(b[0] & (1 << mode))) {
                ++mode;
            }
            if (mode < 4) {  // modes without an alpha channel
                std::memset(a_out, 255, 16);
                return;
            }
            if (mode > 7) {  // not a valid block: drawn as nothing
                std::memset(a_out, 0, 16);
                return;
            }
            Bits r{ b, mode + 1 };
            if (mode == 6) {
                r.Get(42);
                const std::uint32_t a0 = r.Get(7), a1 = r.Get(7);
                const std::uint32_t p0 = r.Get(1), p1 = r.Get(1);
                for (int i = 0; i < 16; ++i) {
                    a_out[i] = Mix((a0 << 1) | p0, (a1 << 1) | p1, kWeight4[r.Get(i == 0 ? 3 : 4)]);
                }
                return;
            }
            if (mode == 7) {
                const std::uint32_t part = r.Get(6);
                r.Get(60);
                std::uint32_t e[4];
                for (auto& v : e) {
                    v = r.Get(5);
                }
                for (auto& v : e) {
                    v = (v << 1) | r.Get(1);     // six bits
                    v = (v << 2) | (v >> 4);     // eight
                }
                for (int i = 0; i < 16; ++i) {
                    const int           subset = (kPartition2[part] >> i) & 1;
                    const std::uint32_t idx = r.Get(i == 0 || i == kAnchor2[part] ? 1 : 2);
                    a_out[i] = Mix(e[subset * 2], e[subset * 2 + 1], kWeight2[idx]);
                }
                return;
            }
            // modes 4 and 5: one subset, colour and alpha indexed apart; a rotation may have swapped alpha with a
            // colour channel
            const std::uint32_t rot = r.Get(2);
            const std::uint32_t swap = mode == 4 ? r.Get(1) : 0;
            const int           colourBits = mode == 4 ? 5 : 7, alphaBits = mode == 4 ? 6 : 8;
            std::uint32_t       c[3][2], a[2];
            for (auto& ch : c) {
                for (auto& v : ch) {
                    v = r.Get(colourBits);
                    v = mode == 4 ? (v << 3) | (v >> 2) : (v << 1) | (v >> 6);
                }
            }
            for (auto& v : a) {
                v = r.Get(alphaBits);
                if (mode == 4) {
                    v = (v << 2) | (v >> 4);
                }
            }
            std::uint32_t first[16], second[16];  // the two index sets, in file order
            const int     firstBits = 2, secondBits = mode == 4 ? 3 : 2;
            for (int i = 0; i < 16; ++i) {
                first[i] = r.Get(i == 0 ? firstBits - 1 : firstBits);
            }
            for (int i = 0; i < 16; ++i) {
                second[i] = r.Get(i == 0 ? secondBits - 1 : secondBits);
            }
            for (int i = 0; i < 16; ++i) {
                // mode 4, swap 0: colour takes the two bit set, alpha the three bit set; swap 1: the other way round
                std::uint32_t colourWeight, alphaWeight;
                if (mode == 5) {
                    colourWeight = kWeight2[first[i]];
                    alphaWeight = kWeight2[second[i]];
                } else if (swap == 0) {
                    colourWeight = kWeight2[first[i]];
                    alphaWeight = kWeight3[second[i]];
                } else {
                    colourWeight = kWeight3[second[i]];
                    alphaWeight = kWeight2[first[i]];
                }
                a_out[i] = rot == 0 ? Mix(a[0], a[1], alphaWeight) : Mix(c[rot - 1][0], c[rot - 1][1], colourWeight);
            }
        }
    }

    float AlphaMap::At(float a_u, float a_v) const
    {
        if (w <= 0 || h <= 0 || a.empty()) {
            return 1.0f;
        }
        const float fu = a_u - std::floor(a_u), fv = a_v - std::floor(a_v);
        const int   x = std::clamp(static_cast<int>(fu * static_cast<float>(w)), 0, w - 1);
        const int   y = std::clamp(static_cast<int>(fv * static_cast<float>(h)), 0, h - 1);
        return static_cast<float>(a[static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)]) / 255.0f;
    }

    bool PickDdsLevel(const std::uint8_t* a_header, std::size_t a_size, int a_maxSide, DdsLevel& a_out)
    {
        auto u32 = [&](std::size_t a_at) {
            std::uint32_t v = 0;
            std::memcpy(&v, a_header + a_at, 4);
            return v;
        };
        if (!a_header || a_size < 128 || std::memcmp(a_header, "DDS ", 4) != 0 || u32(4) != 124) {
            return false;
        }
        const std::uint32_t height = u32(12), width = u32(16), mips = std::max<std::uint32_t>(1, u32(28));
        const std::uint32_t pfFlags = u32(80), fourCC = u32(84), bitCount = u32(88), alphaMask = u32(104), caps2 = u32(112);
        if (width == 0 || height == 0 || width > 16384 || height > 16384 || (caps2 & 0x200200)) {  // cube map, volume
            return false;
        }
        std::uint64_t offset = 128;
        int           format = 0;
        if ((pfFlags & 0x4) && fourCC == FourCC('D', 'X', '1', '0')) {
            if (a_size < kDdsHeaderSize) {
                return false;
            }
            offset = kDdsHeaderSize;
            switch (u32(128)) {
            case 70: case 71: case 72: format = kBC1; break;
            case 73: case 74: case 75: format = kBC2; break;
            case 76: case 77: case 78: format = kBC3; break;
            case 97: case 98: case 99: format = kBC7; break;
            case 27: case 28: case 29: case 87: case 90: case 91: format = kRGBA8; break;
            default: return false;
            }
        } else if (pfFlags & 0x4) {
            if (fourCC == FourCC('D', 'X', 'T', '1')) {
                format = kBC1;
            } else if (fourCC == FourCC('D', 'X', 'T', '2') || fourCC == FourCC('D', 'X', 'T', '3')) {
                format = kBC2;
            } else if (fourCC == FourCC('D', 'X', 'T', '4') || fourCC == FourCC('D', 'X', 'T', '5')) {
                format = kBC3;
            } else {
                return false;
            }
        } else if ((pfFlags & 0x40) && (pfFlags & 0x1) && bitCount == 32 && alphaMask == 0xFF000000u) {
            format = kRGBA8;
        } else {
            return false;
        }
        int w = static_cast<int>(width), h = static_cast<int>(height);
        for (std::uint32_t level = 0; level + 1 < mips && std::max(w, h) > a_maxSide; ++level) {
            offset += LevelSize(format, w, h);
            w = std::max(1, w / 2);
            h = std::max(1, h / 2);
        }
        a_out.offset = offset;
        a_out.size = LevelSize(format, w, h);
        a_out.w = w;
        a_out.h = h;
        a_out.format = format;
        a_out.step = 0;
        if (const int side = std::max(w, h); side > std::max(a_maxSide, 4)) {  // no mip level that small: read every n-th
            const int units = format == kRGBA8 ? side : (side + 3) / 4;
            a_out.step = std::max(1, (units + a_maxSide - 1) / a_maxSide);
        }
        return true;
    }

    bool DecodeDdsAlpha(const DdsLevel& a_level, const std::uint8_t* a_data, std::size_t a_size, AlphaMap& a_out)
    {
        const int w = a_level.w, h = a_level.h;
        if (!a_data || w <= 0 || h <= 0 || a_size < a_level.size || a_level.size != LevelSize(a_level.format, w, h)) {
            return false;
        }
        if (a_level.format == kRGBA8) {
            const int step = std::max(1, a_level.step);
            a_out.w = (w + step - 1) / step;
            a_out.h = (h + step - 1) / step;
            a_out.a.assign(static_cast<std::size_t>(a_out.w) * static_cast<std::size_t>(a_out.h), 0);
            for (int y = 0; y < a_out.h; ++y) {
                for (int x = 0; x < a_out.w; ++x) {
                    const std::size_t at = (static_cast<std::size_t>(y) * step * static_cast<std::size_t>(w) + static_cast<std::size_t>(x) * step) * 4 + 3;
                    a_out.a[static_cast<std::size_t>(y) * a_out.w + x] = a_data[at];
                }
            }
            return true;
        }
        const int         bw = std::max(1, (w + 3) / 4), bh = std::max(1, (h + 3) / 4);
        const std::size_t blockBytes = a_level.format == kBC1 ? 8 : 16;
        auto              block = [&](int bx, int by, std::uint8_t* a_alpha) {
            const std::uint8_t* b = a_data + (static_cast<std::size_t>(by) * bw + bx) * blockBytes;
            switch (a_level.format) {
            case kBC1: Bc1Alpha(b, a_alpha); break;
            case kBC2: Bc2Alpha(b, a_alpha); break;
            case kBC3: Bc3Alpha(b, a_alpha); break;
            default: Bc7Alpha(b, a_alpha); break;
            }
        };
        std::uint8_t alpha[16];
        if (a_level.step <= 0) {
            a_out.w = w;
            a_out.h = h;
            a_out.a.assign(static_cast<std::size_t>(w) * static_cast<std::size_t>(h), 0);
            for (int by = 0; by < bh; ++by) {
                for (int bx = 0; bx < bw; ++bx) {
                    block(bx, by, alpha);
                    for (int i = 0; i < 16; ++i) {
                        const int x = bx * 4 + (i & 3), y = by * 4 + (i >> 2);
                        if (x < w && y < h) {
                            a_out.a[static_cast<std::size_t>(y) * w + x] = alpha[i];
                        }
                    }
                }
            }
            return true;
        }
        const int step = a_level.step;
        a_out.w = (bw + step - 1) / step;
        a_out.h = (bh + step - 1) / step;
        a_out.a.assign(static_cast<std::size_t>(a_out.w) * static_cast<std::size_t>(a_out.h), 0);
        for (int y = 0; y < a_out.h; ++y) {
            for (int x = 0; x < a_out.w; ++x) {
                block(x * step, y * step, alpha);
                a_out.a[static_cast<std::size_t>(y) * a_out.w + x] = *std::max_element(alpha, alpha + 16);
            }
        }
        return true;
    }
}

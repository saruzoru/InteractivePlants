// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

#include <cstdint>
#include <intrin.h>

namespace IFol::Refs
{
    constexpr std::uint32_t kOwn = 0x40000000u;

    inline void Add(volatile std::uint32_t& a_count) { _InterlockedIncrement(reinterpret_cast<volatile long*>(&a_count)); }
    inline void Drop(volatile std::uint32_t& a_count) { _InterlockedDecrement(reinterpret_cast<volatile long*>(&a_count)); }

    inline bool InUse(const volatile std::uint32_t& a_count, std::uint32_t a_ours = 0) { return a_count > kOwn + a_ours; }

    template <class T>
    void Lend(T*& a_slot, T* a_ours, volatile std::uint32_t& a_count)
    {
        Add(a_count);
        a_slot = a_ours;
    }

    template <class T>
    bool TakeBack(T*& a_slot, T* a_ours, volatile std::uint32_t& a_count, T* a_back)
    {
        if (a_slot != a_ours) {
            return false;
        }
        a_slot = a_back;
        Drop(a_count);
        return true;
    }
}

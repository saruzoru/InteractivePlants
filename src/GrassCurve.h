// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

struct ID3D11DeviceContext;

namespace IFol::GrassBend
{
    struct Chain;
}

namespace IFol::GrassCurve
{
    bool IsOurs(const RE::NiAVObject* a_object);

    void BeginFrame();

    bool Add(RE::BSMultiStreamInstanceTriShape* a_source, const RE::NiPoint3& a_origin, const std::uint16_t* a_row, float a_lx, float a_ly,
        const float* a_half, const GrassBend::Chain* a_chain = nullptr);

    void EndFrame(::ID3D11DeviceContext* a_context);

    void Forget();

    void LogStats();
}

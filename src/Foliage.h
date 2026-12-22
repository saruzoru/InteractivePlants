// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

namespace IFol::Foliage
{
    struct Status
    {
        std::atomic<bool>          hooked{ false };
        std::atomic<bool>          freeCamTick{ false };
        std::atomic<bool>          ridingPause{ false };
        std::atomic<std::uint32_t> actors{ 0 };
        std::atomic<std::uint32_t> deadBodies{ 0 };
        std::atomic<std::uint32_t> trees{ 0 };
        std::atomic<std::uint32_t> plants{ 0 };
        std::atomic<std::uint32_t> statics{ 0 };
        std::atomic<std::uint32_t> models{ 0 };
        std::atomic<std::uint32_t> pendingModels{ 0 };
        std::atomic<std::uint32_t> activePieces{ 0 };
        std::atomic<std::uint32_t> clones{ 0 };
    };

    void        Install();
    void        Reset();
    Status&     GetStatus();
    std::string GetLastPushText();
    std::string GetLastPushModel();
}

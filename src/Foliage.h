// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#pragma once

namespace IFol::Foliage
{
    struct Status
    {
        std::atomic<bool>          hooked{ false };
        std::atomic<bool>          freeCamTick{ false };
        std::atomic<bool>          ridingPause{ false };  // bPauseWhileRiding and the player is mounted
        std::atomic<std::uint32_t> actors{ 0 };
        std::atomic<std::uint32_t> trees{ 0 };
        std::atomic<std::uint32_t> plants{ 0 };
        std::atomic<std::uint32_t> statics{ 0 };
        std::atomic<std::uint32_t> models{ 0 };
        std::atomic<std::uint32_t> pendingModels{ 0 };
        std::atomic<std::uint32_t> activePieces{ 0 };
        std::atomic<std::uint32_t> clones{ 0 };
    };

    void        Install();  // vtable hooks: PlayerCharacter::Update, FreeCameraState::Update
    void        Reset();    // hand every piece back and drop every tracked plant (game load / new game)
    Status&     GetStatus();
    std::string GetLastPushText();
    std::string GetLastPushModel();  // mesh path of the plant pushed last, empty before the first push
}

// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Saruzoru
#include "Foliage.h"
#include "Menu.h"
#include "Settings.h"

#include <ShlObj.h>
#include <Windows.h>
#include <combaseapi.h>

namespace
{
    std::optional<std::filesystem::path> ResolveLogDirectory()
    {
        PWSTR         buffer = nullptr;
        const HRESULT hr = SHGetKnownFolderPath(FOLDERID_Documents, KF_FLAG_DEFAULT, nullptr, &buffer);
        std::unique_ptr<wchar_t, decltype(&CoTaskMemFree)> knownPath(buffer, CoTaskMemFree);
        if (SUCCEEDED(hr) && knownPath) {
            std::filesystem::path path = knownPath.get();
            path /= "My Games";
            std::error_code ec;
            path /= std::filesystem::exists("steam_api64.dll", ec) ? "Skyrim Special Edition" : "Skyrim Special Edition GOG";
            path /= "SKSE";
            return path;
        }
        return SKSE::log::log_directory();
    }

    void InitLog()
    {
        auto path = ResolveLogDirectory();
        if (!path) {
            return;
        }
        std::error_code ec;
        std::filesystem::create_directories(*path, ec);
        *path /= "InteractiveFoliage.log";
        auto sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(path->string(), true);
        auto logger = std::make_shared<spdlog::logger>("InteractiveFoliage", std::move(sink));
        logger->set_level(spdlog::level::info);
        logger->flush_on(spdlog::level::info);
        logger->set_pattern("[%H:%M:%S.%e] [%l] %v");
        spdlog::set_default_logger(std::move(logger));
    }
}

SKSEPluginInfo(
    .Version = { 1, 1, 0, 0 },
    .Name = "InteractiveFoliage",
    .Author = "Saruzoru",
    .StructCompatibility = SKSE::StructCompatibility::Independent,
    .RuntimeCompatibility = SKSE::VersionIndependence::AddressLibrary
)

extern "C" __declspec(dllexport) bool SKSEPlugin_Load(const SKSE::LoadInterface* a_skse)
{
    if (!a_skse) {
        return false;
    }
    SKSE::Init(a_skse);
    InitLog();
    if (REL::Module::IsVR()) {
        SKSE::log::error("Interactive Foliage: Skyrim VR is not supported.");
        return false;
    }
    SKSE::log::info("InteractiveFoliage 1.1.0 loaded, game {} [{}]", a_skse->RuntimeVersion().string(), REL::Module::IsAE() ? "AE" : "SE");
    // 1.0.0 was InteractivePlants.dll. With both installed every plant would be handled twice.
    if (GetModuleHandleW(L"InteractivePlants.dll")) {
        SKSE::log::error("InteractivePlants.dll (version 1.0.0) is still installed: delete it and InteractivePlants.ini. Not active.");
        return true;
    }
    IFol::LoadSettings();
    if (!IFol::GetSettings().enabled.load(std::memory_order_relaxed)) {
        SKSE::log::info("Disabled in InteractiveFoliage.ini (can be enabled in SKSE Menu Framework)");
    }
    SKSE::GetMessagingInterface()->RegisterListener([](SKSE::MessagingInterface::Message* a_msg) {
        switch (a_msg->type) {
        case SKSE::MessagingInterface::kDataLoaded:
            IFol::Foliage::Install();
            IFol::Menu::Install();
            break;
        case SKSE::MessagingInterface::kPreLoadGame:
        case SKSE::MessagingInterface::kNewGame:
            IFol::Foliage::Reset();
            break;
        default:
            break;
        }
    });
    return true;
}

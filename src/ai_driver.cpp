#include "ai_driver.h"

#include <algorithm>
#include <mod/amlmod.h>
#include <mod/config.h>
#include <mod/logger.h>
#include <plugin-sdk/game_sa/entity/PlayerPed.h>
#include <plugin-sdk/game_sa/entity/Vehicle.h>

namespace {
AIDriver::Settings g_Settings{};
CVehicle *g_LastVehicle = nullptr;
Config *g_Config = nullptr;
ConfigEntry *g_SpeedLimit = nullptr;
ConfigEntry *g_DrivingStyle = nullptr;
ConfigEntry *g_RightLane = nullptr;

bool IsSupportedVehicle(CVehicle *vehicle) {
    return vehicle && IsVehiclePointerValid(vehicle);
}
}

namespace AIDriver {
Settings &GetSettings() { return g_Settings; }

void Initialize() {
    if (g_Config)
        return;

    // AML stores this INI in the mod's configuration directory.
    g_Config = new Config("AI-Driver.ini");
    g_SpeedLimit = g_Config->Bind("SpeedLimitKmh", 80.0f, "Driving");
    g_DrivingStyle = g_Config->Bind("Style", 1, "Driving");
    g_RightLane = g_Config->Bind("PreferRightLane", true, "Driving");

    g_Settings.speedLimitKmh = std::clamp(g_SpeedLimit->GetFloat(), 20.0f, 200.0f);
    g_Settings.style = static_cast<Style>(std::clamp(g_DrivingStyle->GetInt(), 0, 2));
    g_Settings.rightLane = g_RightLane->GetBool();

    // Never resume vehicle control automatically after a game restart.
    g_Settings.enabled = false;
    logger->Info("AI Driver: configuration loaded");
}

void SaveSettings() {
    if (!g_Config || !g_SpeedLimit || !g_DrivingStyle || !g_RightLane)
        return;

    g_Settings.speedLimitKmh = std::clamp(g_Settings.speedLimitKmh, 20.0f, 200.0f);
    const int style = std::clamp(static_cast<int>(g_Settings.style), 0, 2);
    g_SpeedLimit->SetFloat(g_Settings.speedLimitKmh);
    g_DrivingStyle->SetInt(style);
    g_RightLane->SetBool(g_Settings.rightLane);
    g_Config->Save();
}

void Update() {
    if (!g_Settings.enabled)
        return;

    CVehicle *vehicle = FindPlayerVehicle ? FindPlayerVehicle(-1, false) : nullptr;
    if (!IsSupportedVehicle(vehicle)) {
        g_LastVehicle = nullptr;
        return;
    }

    if (vehicle != g_LastVehicle) {
        g_LastVehicle = vehicle;
        logger->Info("AI Driver: player vehicle detected; route/control backend not enabled yet");
    }

    // Safety lock: this milestone does not inject throttle, brake, or steering.
    // Control takeover remains disabled until path navigation and input timing
    // are validated on both supported game builds.
}

void Shutdown() {
    g_Settings.enabled = false;
    g_LastVehicle = nullptr;
    if (g_Config)
        g_Config->Save();
}
}

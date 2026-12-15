#include "ai_driver.h"

#include <mod/amlmod.h>
#include <mod/logger.h>
#include <plugin-sdk/game_sa/entity/PlayerPed.h>
#include <plugin-sdk/game_sa/entity/Vehicle.h>

namespace {
AIDriver::Settings g_Settings{};
CVehicle *g_LastVehicle = nullptr;

bool IsSupportedVehicle(CVehicle *vehicle) {
    return vehicle && IsVehiclePointerValid(vehicle);
}
}

namespace AIDriver {
Settings &GetSettings() { return g_Settings; }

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

    // Safety lock: this prototype does not inject throttle or steering.
    // Input takeover is gated until mobile path-node navigation and control timing
    // are verified on both supported game builds.
}

void Shutdown() {
    g_Settings.enabled = false;
    g_LastVehicle = nullptr;
}
}

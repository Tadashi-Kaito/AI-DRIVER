#include "ai_driver.h"
#include "road_navigation.h"

#include <algorithm>
#include <cmath>
#include <mod/amlmod.h>
#include <mod/config.h>
#include <mod/logger.h>
#include <plugin-sdk/game_sa/engine/Pad.h>
#include <plugin-sdk/game_sa/entity/PlayerPed.h>
#include <plugin-sdk/game_sa/entity/Vehicle.h>

namespace {
AIDriver::Settings g_Settings{};
CVehicle *g_LastVehicle = nullptr;
CNodeAddress g_RouteNode{};
CVector g_RouteTarget{};
bool g_HasRouteTarget = false;
Config *g_Config = nullptr;
ConfigEntry *g_SpeedLimit = nullptr;
ConfigEntry *g_DrivingStyle = nullptr;
ConfigEntry *g_RightLane = nullptr;

constexpr float kBetaSpeedCapKmh = 40.0f;
constexpr float kBrakeAngleRadians = 0.95f;

bool IsSupportedVehicle(CVehicle *vehicle) {
    return vehicle && IsVehiclePointerValid(vehicle);
}

float Clamp(float value, float low, float high) {
    return std::max(low, std::min(value, high));
}

void ApplyRoadFollowControl(CVehicle *vehicle) {
    if (!vehicle || !g_HasRouteTarget)
        return;

    CPlayerPed *player = FindPlayerPed ? FindPlayerPed(-1) : nullptr;
    if (!player || vehicle->m_pDriver != player)
        return;

    CPad *pad = CPad::GetPad(0);
    if (!pad)
        return;

    const CVector position = vehicle->GetPosition();
    const CVector forward = vehicle->GetTopDirection();
    const float dx = g_RouteTarget.x - position.x;
    const float dy = g_RouteTarget.y - position.y;
    const float distance = std::sqrt(dx * dx + dy * dy);
    if (distance < 0.5f)
        return;

    const float forwardLength = std::sqrt(forward.x * forward.x + forward.y * forward.y);
    if (forwardLength < 0.001f)
        return;

    const float fx = forward.x / forwardLength;
    const float fy = forward.y / forwardLength;
    const float tx = dx / distance;
    const float ty = dy / distance;
    const float cross = fx * ty - fy * tx;
    const float dot = Clamp(fx * tx + fy * ty, -1.0f, 1.0f);
    const float angle = std::atan2(cross, dot);

    // CControllerState axes are signed -128..128. Positive X steers right.
    const float steer = Clamp(-angle / 0.75f, -1.0f, 1.0f);
    pad->NewState.LeftStickX = static_cast<i16>(steer * 112.0f);

    const float styleCap = g_Settings.style == AIDriver::Style::Relaxed ? 25.0f :
                           g_Settings.style == AIDriver::Style::Aggressive ? 40.0f : 32.0f;
    const float targetSpeed = std::min({g_Settings.speedLimitKmh, styleCap, kBetaSpeedCapKmh});
    const float speed = vehicle->GetSpeedKmh();

    // Do not deadlock at a sharp initial heading: a stationary car must still creep forward
    // so its steering can align with the selected road node. Brake only once moving quickly.
    const bool overspeed = speed > targetSpeed + 2.0f;
    const bool sharpTurn = std::fabs(angle) > 1.35f;
    const bool shouldBrake = overspeed || (sharpTurn && speed > 12.0f);
    const float throttle = shouldBrake ? 0.0f : (sharpTurn ? 0.45f : 1.0f);
    const float brake = shouldBrake ? 1.0f : 0.0f;

    pad->NewState.ButtonCross = static_cast<i16>(throttle * 255.0f);
    pad->NewState.ButtonSquare = static_cast<i16>(brake * 255.0f);

    // Also feed the vehicle's resolved control fields. On some Android input
    // layouts NewState can be rebuilt by the touch controller between pad
    // update and vehicle physics; these fields provide a second path to the
    // vehicle simulation for this player-driven vehicle only.
    vehicle->m_fGasPedal = throttle;
    vehicle->m_fBreakPedal = brake;
    vehicle->m_fSteerAngle = steer;
}
}

namespace AIDriver {
Settings &GetSettings() { return g_Settings; }

void Initialize() {
    if (g_Config)
        return;

    g_Config = new Config("AI-Driver.ini");
    g_SpeedLimit = g_Config->Bind("SpeedLimitKmh", 80.0f, "Driving");
    g_DrivingStyle = g_Config->Bind("Style", 1, "Driving");
    g_RightLane = g_Config->Bind("PreferRightLane", true, "Driving");

    g_Settings.speedLimitKmh = std::clamp(g_SpeedLimit->GetFloat(), 20.0f, 200.0f);
    g_Settings.style = static_cast<Style>(std::clamp(g_DrivingStyle->GetInt(), 0, 2));
    g_Settings.rightLane = g_RightLane->GetBool();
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
        g_HasRouteTarget = false;
        return;
    }

    if (vehicle != g_LastVehicle) {
        g_LastVehicle = vehicle;
        g_RouteNode.Clear();
        g_HasRouteTarget = false;
        logger->Info("AI Driver: player vehicle detected");
    }

    // Prefer the game's vehicle path graph. If it is not loaded around the
    // player (interiors, unusual maps, streaming transition), use a short
    // forward target so the controller still produces throttle/steering input
    // instead of silently doing nothing.
    const auto setForwardFallback = [&]() {
        const CVector position = vehicle->GetPosition();
        const CVector forward = vehicle->GetTopDirection();
        const float length = std::sqrt(forward.x * forward.x + forward.y * forward.y);
        if (length < 0.001f) {
            g_HasRouteTarget = false;
            return;
        }
        g_RouteTarget.x = position.x + (forward.x / length) * 35.0f;
        g_RouteTarget.y = position.y + (forward.y / length) * 35.0f;
        g_RouteTarget.z = position.z;
        g_HasRouteTarget = true;
    };

    if (!g_HasRouteTarget) {
        if (RoadNavigation::GetNextRoadTarget(vehicle, g_RouteTarget, g_RouteNode)) {
            g_HasRouteTarget = true;
            logger->Info("AI Driver: road target acquired; beta control active");
        } else {
            setForwardFallback();
            logger->Info("AI Driver: road graph unavailable; forward fallback active");
        }
    }

    if (!g_HasRouteTarget)
        return;

    // Reject path nodes that are behind or almost perpendicular to the car.
    // A bad nearest-node result can otherwise command a hard U-turn while
    // the vehicle is stationary, making the first acceleration look broken.
    {
        const CVector position = vehicle->GetPosition();
        const CVector forward = vehicle->GetTopDirection();
        const float dx = g_RouteTarget.x - position.x;
        const float dy = g_RouteTarget.y - position.y;
        const float targetLength = std::sqrt(dx * dx + dy * dy);
        const float forwardLength = std::sqrt(forward.x * forward.x + forward.y * forward.y);
        if (targetLength > 0.5f && forwardLength > 0.001f) {
            const float alignment =
                (forward.x * dx + forward.y * dy) / (forwardLength * targetLength);
            if (alignment < 0.15f) {
                setForwardFallback();
                logger->Info("AI Driver: rejected backward road node; forward drive fallback active");
            }
        }
    }

    const CVector position = vehicle->GetPosition();
    const float dx = g_RouteTarget.x - position.x;
    const float dy = g_RouteTarget.y - position.y;
    const float dz = g_RouteTarget.z - position.z;
    if ((dx * dx + dy * dy + dz * dz) < 64.0f) {
        if (RoadNavigation::GetNextRoadTarget(vehicle, g_RouteTarget, g_RouteNode))
            g_HasRouteTarget = true;
        else
            setForwardFallback();
    }

    ApplyRoadFollowControl(vehicle);
}

void Shutdown() {
    g_Settings.enabled = false;
    g_LastVehicle = nullptr;
    g_RouteNode.Clear();
    g_HasRouteTarget = false;
    if (g_Config)
        g_Config->Save();
}
}

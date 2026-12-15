#include "ai_driver.h"
#include "road_navigation.h"

#include <algorithm>
#include <cmath>
#include <mod/amlmod.h>
#include <mod/config.h>
#include <mod/logger.h>
#include <plugin-sdk/game_sa/engine/Pad.h>
#include <plugin-sdk/game_sa/engine/Radar.h>
#include <plugin-sdk/game_sa/entity/PlayerPed.h>
#include <plugin-sdk/game_sa/entity/Vehicle.h>

namespace {
AIDriver::Settings g_Settings{};
CVehicle *g_LastVehicle = nullptr;
CNodeAddress g_RouteNode{};
CVector g_RouteTarget{};
bool g_HasRouteTarget = false;
bool g_HadWaypoint = false;
bool g_ControlApplied = false;
CVector g_WaypointTarget{};
Config *g_Config = nullptr;
ConfigEntry *g_SpeedLimit = nullptr;
ConfigEntry *g_DrivingStyle = nullptr;
ConfigEntry *g_RightLane = nullptr;

constexpr float kBetaSpeedCapKmh = 40.0f;
constexpr float kArrivalRadius = 10.0f;
constexpr unsigned int kRadarTraceCount = 175; // GTA SA CRadar::ms_RadarTrace capacity

bool IsSupportedVehicle(CVehicle *vehicle) {
    return vehicle && IsVehiclePointerValid(vehicle);
}

// Remove the last AI command when navigation is stopped or the player exits.
// Never overwrite another driver's controls.
void ReleaseVehicleControl() {
    // This must be edge-triggered: repeatedly zeroing the vehicle fields while
    // AI is OFF would suppress the player's normal manual driving input.
    if (g_ControlApplied && IsSupportedVehicle(g_LastVehicle)) {
        CPlayerPed *player = FindPlayerPed ? FindPlayerPed(-1) : nullptr;
        if (!player || !g_LastVehicle->m_pDriver || g_LastVehicle->m_pDriver == player) {
            g_LastVehicle->m_fGasPedal = 0.0f;
            g_LastVehicle->m_fBreakPedal = 0.0f;
            g_LastVehicle->m_fSteerAngle = 0.0f;
            if (player && g_LastVehicle->m_pDriver == player) {
                if (CPad *pad = CPad::GetPad(0)) {
                    pad->NewState.LeftStickX = 0;
                    pad->NewState.ButtonCross = 0;
                    pad->NewState.ButtonSquare = 0;
                }
            }
        }
    }
    g_ControlApplied = false;
    g_HasRouteTarget = false;
}

float Clamp(float value, float low, float high) {
    return std::max(low, std::min(value, high));
}


bool FindMapWaypoint(CVector &position) {
    tRadarTrace *traces = CRadar::ms_RadarTrace;
    if (!traces)
        return false;

    for (unsigned int i = 0; i < kRadarTraceCount; ++i) {
        const tRadarTrace &trace = traces[i];
        if (trace.m_bInUse && trace.m_nBlipType == BLIP_COORD &&
            trace.m_nRadarSprite == RADAR_SPRITE_WAYPOINT) {
            position = trace.m_vecPos;
            return true;
        }
    }
    return false;
}

void ApplyRoadFollowControl(CVehicle *vehicle) {
    if (!vehicle || !g_HasRouteTarget) {
        ReleaseVehicleControl();
        return;
    }

    CPlayerPed *player = FindPlayerPed ? FindPlayerPed(-1) : nullptr;
    if (!player || vehicle->m_pDriver != player) {
        ReleaseVehicleControl();
        return;
    }

    CPad *pad = CPad::GetPad(0);
    if (!pad) {
        ReleaseVehicleControl();
        return;
    }

    const CVector position = vehicle->GetPosition();
    const CVector forward = vehicle->GetAtDirection();
    const float dx = g_RouteTarget.x - position.x;
    const float dy = g_RouteTarget.y - position.y;
    const float distance = std::sqrt(dx * dx + dy * dy);
    if (distance < 0.5f) {
        ReleaseVehicleControl();
        return;
    }

    const float forwardLength = std::sqrt(forward.x * forward.x + forward.y * forward.y);
    if (forwardLength < 0.001f) {
        ReleaseVehicleControl();
        return;
    }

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

    // Proportional low-speed throttle/brake avoids full-throttle/full-brake
    // oscillation around the requested speed. A stationary car still gets
    // enough throttle to begin steering toward the next road node.
    const bool sharpTurn = std::fabs(angle) > 1.35f;
    const float markerDx = g_WaypointTarget.x - position.x;
    const float markerDy = g_WaypointTarget.y - position.y;
    const bool arrivedAtWaypoint = g_HadWaypoint &&
        (markerDx * markerDx + markerDy * markerDy) < (kArrivalRadius * kArrivalRadius);

    float throttle = Clamp(0.22f + (targetSpeed - speed) * 0.075f, 0.0f, 1.0f);
    float brake = Clamp((speed - targetSpeed - 1.5f) * 0.12f, 0.0f, 1.0f);
    if (sharpTurn) {
        throttle *= 0.45f;
        if (speed > 12.0f)
            brake = std::max(brake, 0.30f);
    }
    if (arrivedAtWaypoint) {
        throttle = 0.0f;
        brake = 1.0f;
    } else if (brake > 0.05f) {
        throttle = 0.0f;
    }

    pad->NewState.ButtonCross = static_cast<i16>(throttle * 255.0f);
    pad->NewState.ButtonSquare = static_cast<i16>(brake * 255.0f);

    // Also feed the vehicle's resolved control fields. On some Android input
    // layouts NewState can be rebuilt by the touch controller between pad
    // update and vehicle physics; these fields provide a second path to the
    // vehicle simulation for this player-driven vehicle only.
    vehicle->m_fGasPedal = throttle;
    vehicle->m_fBreakPedal = brake;
    vehicle->m_fSteerAngle = steer;
    g_ControlApplied = true;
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
    if (!g_Settings.enabled) {
        ReleaseVehicleControl();
        return;
    }

    CVehicle *vehicle = FindPlayerVehicle ? FindPlayerVehicle(-1, false) : nullptr;
    if (!IsSupportedVehicle(vehicle)) {
        ReleaseVehicleControl();
        g_LastVehicle = nullptr;
        g_HadWaypoint = false;
        return;
    }

    CPlayerPed *player = FindPlayerPed ? FindPlayerPed(-1) : nullptr;
    if (!player || vehicle->m_pDriver != player) {
        ReleaseVehicleControl();
        return;
    }

    if (vehicle != g_LastVehicle) {
        ReleaseVehicleControl();
        g_LastVehicle = vehicle;
        g_RouteNode.Clear();
        g_HasRouteTarget = false;
        g_HadWaypoint = false;
        logger->Info("AI Driver: player vehicle detected");
    }

    CVector waypoint{};
    const bool hasWaypoint = FindMapWaypoint(waypoint);
    if (hasWaypoint) {
        waypoint.z = vehicle->GetPosition().z;
        const float markerDx = waypoint.x - g_WaypointTarget.x;
        const float markerDy = waypoint.y - g_WaypointTarget.y;
        const bool markerChanged = !g_HadWaypoint ||
            (markerDx * markerDx + markerDy * markerDy) > 100.0f;
        if (markerChanged) {
            g_WaypointTarget = waypoint;
            g_RouteNode.Clear();
            g_HasRouteTarget = false;
            logger->Info("AI Driver: map waypoint detected; calculating road route");
        }
        g_HadWaypoint = true;
    } else if (g_HadWaypoint) {
        g_HadWaypoint = false;
        g_HasRouteTarget = false;
        g_RouteNode.Clear();
        logger->Info("AI Driver: map waypoint cleared");
    }

    // Do not drive blindly when the map waypoint is absent. This also prevents
    // the previous forward-only fallback from moving the car without a goal.
    if (!hasWaypoint) {
        ReleaseVehicleControl();
        return;
    }

    if (hasWaypoint) {
        const CVector position = vehicle->GetPosition();
        const float dx = g_WaypointTarget.x - position.x;
        const float dy = g_WaypointTarget.y - position.y;
        const float markerDistance = std::sqrt(dx * dx + dy * dy);

        if (markerDistance <= kArrivalRadius) {
            g_RouteTarget = g_WaypointTarget;
            g_HasRouteTarget = true;
        } else {
            const float tx = g_RouteTarget.x - position.x;
            const float ty = g_RouteTarget.y - position.y;
            if (!g_HasRouteTarget || (tx * tx + ty * ty) < 100.0f) {
                if (!RoadNavigation::GetNextRoadTarget(vehicle, g_WaypointTarget, g_RouteTarget, g_RouteNode)) {
                    // Direct steering is only a short-range fallback. Never
                    // send the vehicle across the map when road nodes are absent.
                    if (markerDistance > 35.0f) {
                        ReleaseVehicleControl();
                        return;
                    }
                    g_RouteTarget = g_WaypointTarget;
                    logger->Info("AI Driver: no road path; using short-range marker fallback");
                } else {
                    logger->Info("AI Driver: next road node acquired toward marker");
                }
                g_HasRouteTarget = true;
            }
        }
    }

    if (!g_HasRouteTarget)
        return;

    ApplyRoadFollowControl(vehicle);
}

void Shutdown() {
    ReleaseVehicleControl();
    g_Settings.enabled = false;
    g_LastVehicle = nullptr;
    g_RouteNode.Clear();
    g_HasRouteTarget = false;
    g_HadWaypoint = false;
    if (g_Config)
        g_Config->Save();
}
}

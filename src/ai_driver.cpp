#include "ai_driver.h"
#include "road_navigation.h"

#include <algorithm>
#include <cmath>
#include <mod/amlmod.h>
#include <mod/config.h>
#include <mod/logger.h>
#include <plugin-sdk/game_sa/engine/Pad.h>
#include <plugin-sdk/game_sa/engine/Radar.h>
#include <plugin-sdk/game_sa/engine/TrafficLights.h>
#include <plugin-sdk/game_sa/engine/World.h>
#include <plugin-sdk/game_sa/base/Timer.h>
#include <plugin-sdk/game_sa/entity/Entity.h>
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
bool g_PathAreasRequested = false;
bool g_ProgressInitialized = false;
CVector g_LastProgressPosition{};
u32 g_LastProgressTime = 0;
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

void ReleasePathAreas() {
    if (g_PathAreasRequested) {
        ThePaths.ReleaseRequestedNodes();
        g_PathAreasRequested = false;
    }
}

void RequestPathAreas(const CVector &start, const CVector &destination) {
    ReleasePathAreas();

    // GTA streams road-path sectors separately from world geometry. Request
    // the corridor once when the waypoint changes so DoPathSearch can see
    // intermediate sectors instead of only the area around the player.
    constexpr float kPathMargin = 180.0f;
    const float minX = Clamp(std::min(start.x, destination.x) - kPathMargin, -3000.0f, 3000.0f);
    const float maxX = Clamp(std::max(start.x, destination.x) + kPathMargin, -3000.0f, 3000.0f);
    const float minY = Clamp(std::min(start.y, destination.y) - kPathMargin, -3000.0f, 3000.0f);
    const float maxY = Clamp(std::max(start.y, destination.y) + kPathMargin, -3000.0f, 3000.0f);
    ThePaths.MakeRequestForNodesToBeLoaded(minX, maxX, minY, maxY);
    g_PathAreasRequested = true;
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

bool FindObstacleAhead(CVehicle *vehicle, float &nearestAhead) {
    if (!vehicle)
        return false;

    CEntity *nearby[32]{};
    i16 count = 0;
    const CVector position = vehicle->GetPosition();
    CWorld::FindObjectsInRange(position, 22.0f, true, &count, 32, nearby,
                               false, true, true, true, false);

    const CVector forward = vehicle->GetAtDirection();
    const float forwardLength = std::sqrt(forward.x * forward.x + forward.y * forward.y);
    if (forwardLength < 0.001f)
        return false;

    const float fx = forward.x / forwardLength;
    const float fy = forward.y / forwardLength;
    nearestAhead = 22.0f;
    bool found = false;

    for (i16 i = 0; i < count; ++i) {
        CEntity *entity = nearby[i];
        if (!entity || entity == vehicle)
            continue;

        const CVector obstacle = entity->GetPosition();
        if (std::fabs(obstacle.z - position.z) > 2.5f)
            continue;

        const float dx = obstacle.x - position.x;
        const float dy = obstacle.y - position.y;
        const float ahead = dx * fx + dy * fy;
        const float lateral = std::fabs(dx * fy - dy * fx);

        // Ignore objects beside/behind the vehicle. The corridor is wider
        // than the car itself to account for pedestrians and vehicle bodies.
        if (ahead <= 1.0f || ahead > 22.0f || lateral > 3.0f)
            continue;

        if (ahead < nearestAhead) {
            nearestAhead = ahead;
            found = true;
        }
    }
    return found;
}

bool FindTrafficLightAhead(CVehicle *vehicle, float &nearestAhead, int &lightState) {
    if (!vehicle)
        return false;

    CEntity *nearby[64]{};
    i16 count = 0;
    const CVector position = vehicle->GetPosition();
    CWorld::FindObjectsInRange(position, 35.0f, true, &count, 64, nearby,
                               true, false, false, true, false);

    const CVector forward = vehicle->GetAtDirection();
    const float forwardLength = std::sqrt(forward.x * forward.x + forward.y * forward.y);
    if (forwardLength < 0.001f)
        return false;

    const float fx = forward.x / forwardLength;
    const float fy = forward.y / forwardLength;
    const int vehicleAxis = std::fabs(fx) > std::fabs(fy) ? 2 : 1; // 2=E/W, 1=N/S
    nearestAhead = 35.0f;
    bool found = false;

    for (i16 i = 0; i < count; ++i) {
        CEntity *entity = nearby[i];
        if (!entity || !CTrafficLights::IsMITrafficLight(entity->m_nModelIndex))
            continue;

        if (std::fabs(entity->GetPosition().z - position.z) > 8.0f)
            continue;
        if (CTrafficLights::FindTrafficLightType(entity) != vehicleAxis)
            continue;

        const CVector lightPosition = entity->GetPosition();
        const float dx = lightPosition.x - position.x;
        const float dy = lightPosition.y - position.y;
        const float ahead = dx * fx + dy * fy;
        const float lateral = std::fabs(dx * fy - dy * fx);
        if (ahead <= 1.0f || ahead > 35.0f || lateral > 12.0f)
            continue;

        if (ahead < nearestAhead) {
            nearestAhead = ahead;
            lightState = vehicleAxis == 1
                ? static_cast<int>(CTrafficLights::LightForCars1())
                : static_cast<int>(CTrafficLights::LightForCars2());
            found = true;
        }
    }
    return found;
}

void ApplyRoadFollowControl(CVehicle *vehicle) {
    if (!vehicle || !g_HasRouteTarget) {
        ReleaseVehicleControl();
        return;
    }

    CPlayerPed *player = FindPlayerPed ? FindPlayerPed(-1) : nullptr;
    if (!player || vehicle->m_pDriver != player) {
        ReleaseVehicleControl();
        ReleasePathAreas();
        g_HadWaypoint = false;
        g_RouteNode.Clear();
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
    const bool isBike = vehicle->IsBike() || vehicle->IsBMX();
    const float speed = vehicle->GetSpeedKmh();
    const float tx = dx / distance;
    const float ty = dy / distance;
    const float cross = fx * ty - fy * tx;
    const float dot = Clamp(fx * tx + fy * ty, -1.0f, 1.0f);
    const float angle = std::atan2(cross, dot);

    // Bikes need a gentler steering response and a lower beta speed cap.
    // CControllerState axes are signed -128..128. Positive X steers right.
    const float steerGain = isBike ? 1.0f : 0.75f;
    const float steer = Clamp(-angle / steerGain, -1.0f, 1.0f);
    pad->NewState.LeftStickX = static_cast<i16>(steer * 112.0f);

    const float styleCap = g_Settings.style == AIDriver::Style::Relaxed ? 25.0f :
                           g_Settings.style == AIDriver::Style::Aggressive ? 40.0f : 32.0f;
    const float vehicleCap = isBike ? 32.0f : kBetaSpeedCapKmh;
    const float targetSpeed = std::min({g_Settings.speedLimitKmh, styleCap, kBetaSpeedCapKmh, vehicleCap});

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
        throttle *= isBike ? 0.35f : 0.45f;
        if (speed > (isBike ? 9.0f : 12.0f))
            brake = std::max(brake, isBike ? 0.35f : 0.30f);
    }
    if (arrivedAtWaypoint) {
        throttle = 0.0f;
        brake = 1.0f;
    } else if (brake > 0.05f) {
        throttle = 0.0f;
    }

    const u32 now = CTimer::GetTimeInMS();
    if (!g_ProgressInitialized) {
        g_LastProgressPosition = position;
        g_LastProgressTime = now;
        g_ProgressInitialized = true;
    } else {
        const float progressDx = position.x - g_LastProgressPosition.x;
        const float progressDy = position.y - g_LastProgressPosition.y;
        if (speed > 2.0f || (progressDx * progressDx + progressDy * progressDy) > 2.25f) {
            g_LastProgressPosition = position;
            g_LastProgressTime = now;
        }
    }

    const float speedMps = speed / 3.6f;
    const float stoppingDistance = (speedMps * speedMps) / (2.0f * 4.5f) + 4.0f;

    // Basic collision protection: stop behind vehicles, pedestrians and
    // world objects in the projected driving corridor. The AI resumes once
    // the corridor clears; it does not attempt unsafe overtaking.
    float obstacleDistance = 0.0f;
    const bool obstacleAhead = FindObstacleAhead(vehicle, obstacleDistance);
    if (obstacleAhead) {
        if (obstacleDistance < 4.5f) {
            throttle = 0.0f;
            brake = 1.0f;
        } else if (obstacleDistance < stoppingDistance) {
            const float urgency = (stoppingDistance - obstacleDistance) / 8.0f;
            throttle = 0.0f;
            brake = std::max(brake, Clamp(0.35f + urgency * 0.65f, 0.35f, 1.0f));
        } else if (obstacleDistance < stoppingDistance + 8.0f) {
            throttle = std::min(throttle, 0.25f);
        }
    }

    // Use GTA's own traffic-light model and phase functions. Stop at red;
    // stop at yellow only when there is enough distance to do so safely.
    float lightDistance = 0.0f;
    int lightState = LIGHT_OFF;
    bool stopForTrafficLight = false;
    if (FindTrafficLightAhead(vehicle, lightDistance, lightState)) {
        const float distanceToStopLine = std::max(0.0f, lightDistance - 6.0f);
        stopForTrafficLight = lightState == LIGHT_RED ||
            (lightState == LIGHT_YELLOW && distanceToStopLine > stoppingDistance + 2.0f);
        if (stopForTrafficLight) {
            throttle = 0.0f;
            if (distanceToStopLine < stoppingDistance) {
                const float urgency = (stoppingDistance - distanceToStopLine) / 8.0f;
                brake = std::max(brake, Clamp(0.35f + urgency * 0.65f, 0.35f, 1.0f));
            } else {
                brake = std::max(brake, 0.25f);
            }
        }
    }

    // If the car is commanded to move but makes no progress and is not
    // blocked by an obstacle or signal, discard the stale node and re-route.
    // This is a low-risk recovery; it does not perform a blind reverse.
    if (!arrivedAtWaypoint && !obstacleAhead && !stopForTrafficLight &&
        throttle > 0.20f && brake < 0.1f && speed < 1.5f &&
        static_cast<u32>(now - g_LastProgressTime) > 6000u) {
        logger->Info("AI Driver: no progress for 6 seconds; recalculating road route");
        g_RouteNode.Clear();
        g_HasRouteTarget = false;
        g_ProgressInitialized = false;
        ReleaseVehicleControl();
        return;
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
        ReleasePathAreas();
        g_HadWaypoint = false;
        g_RouteNode.Clear();
        g_ProgressInitialized = false;
        return;
    }

    CVehicle *vehicle = FindPlayerVehicle ? FindPlayerVehicle(-1, false) : nullptr;
    if (!IsSupportedVehicle(vehicle)) {
        ReleaseVehicleControl();
        ReleasePathAreas();
        g_LastVehicle = nullptr;
        g_HadWaypoint = false;
        g_RouteNode.Clear();
        g_ProgressInitialized = false;
        return;
    }

    CPlayerPed *player = FindPlayerPed ? FindPlayerPed(-1) : nullptr;
    if (!player || vehicle->m_pDriver != player) {
        ReleaseVehicleControl();
        ReleasePathAreas();
        g_HadWaypoint = false;
        g_RouteNode.Clear();
        g_ProgressInitialized = false;
        return;
    }

    if (vehicle != g_LastVehicle) {
        ReleaseVehicleControl();
        g_LastVehicle = vehicle;
        g_RouteNode.Clear();
        g_HasRouteTarget = false;
        g_HadWaypoint = false;
        g_ProgressInitialized = false;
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
            ReleaseVehicleControl();
            g_WaypointTarget = waypoint;
            g_RouteNode.Clear();
            g_HasRouteTarget = false;
            g_ProgressInitialized = false;
            RequestPathAreas(vehicle->GetPosition(), waypoint);
            logger->Info("AI Driver: map waypoint detected; requesting road-path sectors");
        }
        g_HadWaypoint = true;
    } else if (g_HadWaypoint) {
        g_HadWaypoint = false;
        ReleaseVehicleControl();
        ReleasePathAreas();
        g_RouteNode.Clear();
        g_ProgressInitialized = false;
        logger->Info("AI Driver: map waypoint cleared");
    }

    // Do not drive blindly when the map waypoint is absent. This also prevents
    // the previous forward-only fallback from moving the car without a goal.
    if (!hasWaypoint) {
        ReleaseVehicleControl();
        ReleasePathAreas();
        g_ProgressInitialized = false;
        return;
    }

    // Do not steer against a partial path graph while requested sectors are
    // still streaming in. This is checked cheaply each frame.
    if (g_PathAreasRequested && !ThePaths.HaveRequestedNodesBeenLoaded()) {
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
                if (!RoadNavigation::GetNextRoadTarget(vehicle, g_WaypointTarget, g_RouteTarget, g_RouteNode, g_Settings.rightLane)) {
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
    ReleasePathAreas();
    g_Settings.enabled = false;
    g_LastVehicle = nullptr;
    g_RouteNode.Clear();
    g_HasRouteTarget = false;
    g_HadWaypoint = false;
    g_ProgressInitialized = false;
    if (g_Config)
        g_Config->Save();
}
}

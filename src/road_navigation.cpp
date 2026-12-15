#include "road_navigation.h"

#include <algorithm>
#include <cmath>
#include <plugin-sdk/game_sa/engine/PathFind.h>
#include <plugin-sdk/game_sa/entity/Vehicle.h>

namespace {
constexpr unsigned char kVehicleGraph = 0;
constexpr float kNodeSearchRadius = 100.0f;
constexpr unsigned int kPathAreaCount = NUM_PATH_MAP_AREAS + NUM_PATH_INTERIOR_AREAS;
constexpr int kMaxRouteNodes = 128;

bool IsLoadedVehicleNode(CPathFind &paths, const CNodeAddress &address) {
    if (address.IsEmpty() || address.m_nAreaId >= kPathAreaCount)
        return false;

    const unsigned int area = address.m_nAreaId;
    if (!paths.m_pPathNodes[area] || address.m_nNodeId >= paths.m_dwNumVehicleNodes[area])
        return false;

    return true;
}

float Distance2D(const CVector &a, const CVector &b) {
    const float dx = a.x - b.x;
    const float dy = a.y - b.y;
    return std::sqrt(dx * dx + dy * dy);
}
}

namespace RoadNavigation {
bool GetNextRoadTarget(CVehicle *vehicle, const CVector &destination, CVector &target,
                       CNodeAddress &currentNode, bool preferRightLane) {
    if (!vehicle)
        return false;

    CPathFind &paths = ThePaths;
    const CVector position = vehicle->GetPosition();

    if (!IsLoadedVehicleNode(paths, currentNode)) {
        currentNode = paths.FindNodeClosestToCoors(
            position, kVehicleGraph, kNodeSearchRadius,
            true, true, false, false, true);
    }
    if (!IsLoadedVehicleNode(paths, currentNode))
        return false;

    CNodeAddress route[kMaxRouteNodes];
    i16 routeCount = 0;
    float routeDistance = 0.0f;
    CNodeAddress noTargetNode;
    noTargetNode.Clear();

    // Ask GTA's own pathfinder for a road route to the map marker.
    paths.DoPathSearch(kVehicleGraph, position, currentNode, destination,
                       route, &routeCount, kMaxRouteNodes, &routeDistance,
                       80.0f, nullptr, 10000.0f, true, noTargetNode, false, false);

    if (routeCount <= 0)
        return false;

    const CVector forward = vehicle->GetAtDirection();
    const float forwardLength = std::sqrt(forward.x * forward.x + forward.y * forward.y);
    if (forwardLength < 0.001f)
        return false;

    // The route list can include the node under the vehicle. Skip very close
    // nodes and reject nodes clearly behind the vehicle to avoid a dead start.
    for (int i = 0; i < routeCount && i < kMaxRouteNodes; ++i) {
        if (!IsLoadedVehicleNode(paths, route[i]))
            continue;

        CPathNode *node = paths.GetPathNode(route[i]);
        if (!node)
            continue;

        CVector candidate = node->GetNodeCoors();
        if (Distance2D(candidate, position) < 7.0f)
            continue;

        if (preferRightLane) {
            CVector previous = position;
            const CNodeAddress previousAddress = i > 0 ? route[i - 1] : currentNode;
            if (IsLoadedVehicleNode(paths, previousAddress)) {
                if (CPathNode *previousNode = paths.GetPathNode(previousAddress))
                    previous = previousNode->GetNodeCoors();
            }

            const float dx = candidate.x - previous.x;
            const float dy = candidate.y - previous.y;
            const float length = std::sqrt(dx * dx + dy * dy);
            if (length > 0.001f) {
                // Vehicle path nodes are road-centre targets. Bias the target
                // a small distance to the right of the path direction; scale
                // with the node's encoded road width and cap the offset so
                // narrow streets do not push the car off the pavement.
                const float roadWidth = static_cast<float>(node->m_nPathWidth) / 16.0f;
                const float laneOffset = std::max(1.0f, std::min(2.5f, roadWidth * 0.25f));
                candidate.x += (dy / length) * laneOffset;
                candidate.y -= (dx / length) * laneOffset;
            }
        }

        target = candidate;
        currentNode = route[i];
        return true;
    }

    return false;
}
}

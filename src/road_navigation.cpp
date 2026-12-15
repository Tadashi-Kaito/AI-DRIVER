#include "road_navigation.h"

#include <plugin-sdk/game_sa/engine/PathFind.h>
#include <plugin-sdk/game_sa/entity/Vehicle.h>

namespace {
constexpr unsigned char kVehicleGraph = 0;
constexpr float kNodeSearchRadius = 80.0f;
constexpr unsigned int kPathAreaCount = NUM_PATH_MAP_AREAS + NUM_PATH_INTERIOR_AREAS;

bool IsLoadedVehicleNode(CPathFind &paths, const CNodeAddress &address) {
    if (address.IsEmpty() || address.m_nAreaId >= kPathAreaCount)
        return false;

    const unsigned int area = address.m_nAreaId;
    if (!paths.m_pPathNodes[area] || address.m_nNodeId >= paths.m_dwNumVehicleNodes[area])
        return false;

    return true;
}
}

namespace RoadNavigation {
bool GetNextRoadTarget(CVehicle *vehicle, CVector &target, CNodeAddress &currentNode) {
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

    CNodeAddress nextNode;
    unsigned char directionFound = 0;
    paths.FindNextNodeWandering(
        kVehicleGraph, position, &currentNode, &nextNode, 0, &directionFound);

    if (!IsLoadedVehicleNode(paths, nextNode))
        return false;

    CPathNode *node = paths.GetPathNode(nextNode);
    if (!node)
        return false;

    target = node->GetNodeCoors();
    currentNode = nextNode;
    return true;
}
}

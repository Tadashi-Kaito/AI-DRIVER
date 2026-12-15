#pragma once

// The AML PSDK requires plugin.h before game and gta_base headers so its
// platform types and declaration macros are available.
#include <math.h>
#include <plugin-sdk/game_sa/plugin.h>
#include <plugin-sdk/game_sa/engine/PathFind.h>

class CVehicle;

namespace RoadNavigation {
bool GetNextRoadTarget(CVehicle *vehicle, const CVector &destination, CVector &target,
                       CNodeAddress &currentNode, bool preferRightLane);
}

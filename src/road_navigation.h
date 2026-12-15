#pragma once

#include <stdint.h>

#include <plugin-sdk/gta_base/Vector.h>
#include <plugin-sdk/game_sa/base/Lists.h>

class CVehicle;

namespace RoadNavigation {
// Finds the closest loaded vehicle-road node and a legal wandering successor.
// This module only reads route data; it never changes vehicle controls.
bool GetNextRoadTarget(CVehicle *vehicle, CVector &target, CNodeAddress &currentNode);
}

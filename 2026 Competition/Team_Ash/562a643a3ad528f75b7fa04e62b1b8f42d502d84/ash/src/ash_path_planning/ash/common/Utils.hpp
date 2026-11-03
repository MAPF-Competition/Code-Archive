#pragma once
#include "AshError.hpp"
#include "Types.hpp"

namespace ash {
size_t calculateEdgeIndex(TraversableCellIndex location, Orientation orientation);
Orientation getOppositeOrientation(Orientation orientation);
Orientation rotateRight(Orientation orientation);
Orientation rotateLeft(Orientation orientation);
Orientation getActionOrientation(Action action);
int getNumberOfTurns(Orientation orientation1, Orientation orientation2);
}

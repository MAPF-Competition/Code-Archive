#pragma once
#include <ostream>

#include "ash/common/Types.hpp"

namespace ash {

struct AgentPosition
{
    TraversableCellIndex locationIndex;
    Orientation orientation;

    static AgentPosition fromFlatIndex(PositionIndex flatIndex);
    PositionIndex toFlatIndex() const;
};

std::ostream& operator<<(std::ostream& os, const AgentPosition& pos);

}

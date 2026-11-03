#include "AgentPosition.hpp"

namespace ash {

AgentPosition AgentPosition::fromFlatIndex(PositionIndex flatIndex)
{
    return {flatIndex / N_ORIENTATIONS, static_cast<Orientation>(flatIndex % N_ORIENTATIONS)};
}

PositionIndex AgentPosition::toFlatIndex() const
{
    return locationIndex * N_ORIENTATIONS + static_cast<PositionIndex>(orientation);
}

std::ostream& operator<<(std::ostream& os, const AgentPosition& pos)
{
    os << "{" << pos.locationIndex << ", " << pos.orientation << "}";
    return os;
}

}

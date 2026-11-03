#pragma once

#include <ash/common/Map.hpp>

namespace ash {
class ConnectedComponentsSearch
{
public:
    static constexpr unsigned INVALID_LABEL = ~0U;

    ConnectedComponentsSearch(const Map& map);
    unsigned getLabel(TraversableCellIndex locationIdx) const;
    unsigned getCapacity(unsigned label) const;
    size_t getNumberOfConnectedComponents() const;

private:
    std::vector<unsigned> _zoneLabels;
    std::vector<unsigned> _zoneCapacities;
};
}

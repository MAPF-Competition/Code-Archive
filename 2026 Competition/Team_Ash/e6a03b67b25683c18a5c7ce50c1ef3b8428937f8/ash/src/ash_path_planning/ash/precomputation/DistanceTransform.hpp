#pragma once
#include <limits>

#include <ash/common/Roadmap.hpp>

#include "ash/common/AgentPosition.hpp"
#include "ash/common/Map.hpp"
#include "ash/neighbor_generators/INeighborGenerator.hpp"

namespace ash {
class DistanceTransform
{
public:
    constexpr static Cost UNREACHABLE = std::numeric_limits<unsigned short>::max();

    DistanceTransform();
    DistanceTransform(const Map& map,
                      const std::vector<TraversableCellIndex>& sinkRegion,
                      const Roadmap* roadmap = nullptr);
    void initialize(const Map& map,
                    const std::vector<TraversableCellIndex>& sinkRegion,
                    const Roadmap* roadmap = nullptr);
    Cost operator[](TraversableCellIndex index) const;
    size_t getMemoryUsage() const;

private:
    std::vector<unsigned short> _distanceTable;
};
}

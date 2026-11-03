#pragma once
#include "ash/common/AgentPosition.hpp"
#include "ash/common/Map.hpp"

namespace ash {

class TrafficMonitor
{
public:
    TrafficMonitor(const Map& map);
    void reset();
    void decreaseCost(TraversableCellIndex cell);
    void increaseCost(TraversableCellIndex cell);
    void increaseCost(const std::vector<AgentPosition>& trajectory, size_t offset = 0);
    Cost getCost(TraversableCellIndex cell) const;
    Cost getMaxTraffic() const;

private:
    std::vector<Cost> _traffic;
    Cost _maxTraffic;
};

}

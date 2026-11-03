#pragma once
#include <unordered_map>
#include <unordered_set>

#include "ash/common/Edge.hpp"
#include "ash/precomputation/BottleneckFinder.hpp"

namespace ash {

class BridgeReservationTable
{
public:
    using AgentIdSet = std::unordered_set<AgentId>;

    BridgeReservationTable(const Map& map);
    bool tryReserveBridge(TraversableCellIndex cell, Orientation direction, AgentId agentId);
    void clearCancellations();
    void releaseBridge(TraversableCellIndex cell, Orientation direction, AgentId agentId);
    void reset();
    bool oppositeDirectionHasPriority(TraversableCellIndex cell, Orientation direction) const;
    const AgentIdSet& getCancelledReservations() const;

private:
    bool isReservedByOtherAgents(TraversableCellIndex cell,
                                 Orientation direction,
                                 AgentId id) const;
    void cancelReservations(TraversableCellIndex cell,
                            Orientation direction,
                            AgentId causingAgentId);

    const Map& _map;
    BottleneckFinder _bottlenecks;
    std::unordered_map<Edge, std::vector<AgentId>> _reservationTable;
    AgentIdSet _cancelledReservations;
};

}

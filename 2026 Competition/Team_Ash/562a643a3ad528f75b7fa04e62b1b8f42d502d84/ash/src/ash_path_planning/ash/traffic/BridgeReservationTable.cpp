#include "BridgeReservationTable.hpp"

#include "ash/common/Utils.hpp"

namespace ash {

BridgeReservationTable::BridgeReservationTable(const Map& map) : _map(map), _bottlenecks(map) {}

bool BridgeReservationTable::tryReserveBridge(TraversableCellIndex cell,
                                              Orientation direction,
                                              AgentId agentId)
{
    auto bridge = _bottlenecks.getBridge(cell, direction);
    if (!bridge)
    {
        return false;
    }

    TraversableCellIndex nextCell = _map.getForwardLocation(cell, direction);
    Orientation opDir = getOppositeOrientation(direction);
    if (bridge->capacityBefore < bridge->capacityAfter)
    {
        cancelReservations(nextCell, opDir, agentId);
    }
    else if (isReservedByOtherAgents(nextCell, opDir, agentId))
    {
        _cancelledReservations.insert(agentId);
        return false;
    }
    _reservationTable[{cell, direction}].push_back(agentId);
    return true;
}

void BridgeReservationTable::clearCancellations()
{
    _cancelledReservations.clear();
}

void BridgeReservationTable::releaseBridge(TraversableCellIndex cell,
                                           Orientation direction,
                                           AgentId agentId)
{
    auto bridge = _bottlenecks.getBridge(cell, direction);
    if (!bridge)
    {
        return;
    }
    auto itReservationTable = _reservationTable.find({cell, direction});
    if (itReservationTable == _reservationTable.end())
    {
        return;
    }
    auto& agents = itReservationTable->second;
    auto itAgent = std::find(agents.begin(), agents.end(), agentId);
    if (itAgent != agents.end())
    {
        agents.erase(itAgent);
    }
}

void BridgeReservationTable::reset()
{
    _reservationTable.clear();
    _cancelledReservations.clear();
}

bool BridgeReservationTable::oppositeDirectionHasPriority(TraversableCellIndex cell,
                                                          Orientation direction) const
{
    auto bridge = _bottlenecks.getBridge(cell, direction);
    if (!bridge)
    {
        return false;
    }
    if (bridge->capacityBefore < bridge->capacityAfter)
    {
        return false;
    }
    return true;
}

const BridgeReservationTable::AgentIdSet& BridgeReservationTable::getCancelledReservations() const
{
    return _cancelledReservations;
}

bool BridgeReservationTable::isReservedByOtherAgents(TraversableCellIndex cell,
                                                     Orientation direction,
                                                     AgentId id) const
{
    auto it = _reservationTable.find({cell, direction});
    if (it == _reservationTable.end())
    {
        return false;
    }
    const auto& agents = it->second;
    return agents.size() > 1 || (agents.size() == 1 && agents.front() != id);
}

void BridgeReservationTable::cancelReservations(TraversableCellIndex cell,
                                                Orientation direction,
                                                AgentId causingAgentId)
{
    auto it = _reservationTable.find({cell, direction});
    if (it == _reservationTable.end())
    {
        return;
    }
    bool reservedToCausingAgent = false;
    auto& agents = it->second;
    for (auto id : agents)
    {
        if (id == causingAgentId)
        {
            reservedToCausingAgent = true;
        }
        else
        {
            _cancelledReservations.insert(id);
        }
    }
    agents.clear();
    if (reservedToCausingAgent)
    {
        agents.push_back(causingAgentId);
    }
}
}

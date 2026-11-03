#pragma once
#include <ash/neighbor_generators/INeighborGenerator.hpp>

#include "AgentPosition.hpp"
#include "Map.hpp"
#include "Types.hpp"

namespace ash {

Action nextLowLevelAction(const AgentPosition& agentPosition, Action highLevelAction);

void convertSingleActionToRotationalActionModel(const AgentPosition& currentPosition,
                                                Action action,
                                                
                                                Plan& convertedPlan,
                                                bool addPadding = false);
Plan convertToRotationalActionModel(const INeighborGenerator& neighborGenerator,
                                    const AgentPosition& initialPosition,
                                    const Plan& plan,
                                    bool addPadding = false);
std::vector<AgentPosition> computeTrajectory(const INeighborGenerator& neighborGenerator,
                                             const AgentPosition& initialPosition,
                                             const Plan& plan);
}

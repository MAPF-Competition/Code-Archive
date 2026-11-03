#pragma once

#include <unordered_map>
#include <vector>

#include "map_adapter.h"
#include "types.h"

namespace sillm {

struct PendingMove {
    bool active = false;
    CardinalAction direction = CardinalAction::Wait;
    int source = -1;
    int target = -1;
};

class ActionConverter {
public:
    Action convertOne(const MapAdapter& map, const AgentLocalState& agent, CardinalAction selected_action);
    std::vector<Action> convertBatch(const MapAdapter& map,
                                     const std::vector<AgentLocalState>& agents,
                                     const std::vector<CardinalAction>& selected_actions);

    const PendingMove& pendingFor(int agent_id) const;
    void resetAgent(int agent_id);
    void resetAll();

private:
    Action actionForPending(const AgentLocalState& agent, PendingMove& pending);
    Action rotationToward(int current_orientation, CardinalAction desired) const;

    std::unordered_map<int, PendingMove> pending_;
    PendingMove empty_pending_;
};

} // namespace sillm

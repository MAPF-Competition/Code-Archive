#pragma once

#include <array>
#include <vector>

#include "guidance.h"
#include "policy.h"
#include "types.h"

namespace sillm {

struct LearnablePIBTOptions {
    int max_recursion_depth = 32;
    bool sanitize_conflicts = true;
};

struct LearnablePIBTResult {
    std::vector<CardinalAction> actions;
    std::vector<int> next_locations;
    bool used_wait_fallback = false;
    bool bounded_recursion_triggered = false;
};

class LearnablePIBT {
public:
    explicit LearnablePIBT(LearnablePIBTOptions options = {});

    LearnablePIBTResult plan(const MapAdapter& map,
                             const std::vector<AgentLocalState>& agents,
                             const PolicyOutput& policy,
                             const std::vector<GuidanceField>& guidance_fields,
                             const std::vector<double>& priorities = {}) const;

private:
    bool assignAgent(int agent,
                     int depth,
                     const MapAdapter& map,
                     const std::vector<AgentLocalState>& agents,
                     const std::vector<std::vector<CardinalAction>>& rankings,
                     std::vector<CardinalAction>& actions,
                     std::vector<int>& next_locations,
                     std::vector<int>& owner_of_next,
                     std::vector<char>& assigned,
                     std::vector<char>& visiting,
                     bool& bounded_recursion_triggered) const;

    int nextLocationFor(const MapAdapter& map, const AgentLocalState& agent, CardinalAction action) const;
    bool hasEdgeSwap(int agent,
                     int candidate_loc,
                     const std::vector<AgentLocalState>& agents,
                     const std::vector<int>& next_locations) const;
    void sanitize(const std::vector<AgentLocalState>& agents,
                  const std::vector<int>& order_rank,
                  std::vector<CardinalAction>& actions,
                  std::vector<int>& next_locations,
                  bool& used_wait_fallback) const;

    LearnablePIBTOptions options_;
};

} // namespace sillm

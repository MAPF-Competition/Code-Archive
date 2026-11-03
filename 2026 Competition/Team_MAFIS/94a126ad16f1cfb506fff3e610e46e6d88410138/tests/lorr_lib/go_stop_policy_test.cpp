#include <cassert>
#include <iostream>
#include <unordered_set>
#include "lorr_lib/AgentExecState.h"
#include "lorr_lib/GoStopPolicy.h"

int main() {
    lorr::GoStopPolicy::Config cfg;
    cfg.tau = 0.5f;
    cfg.lookahead = 5;
    cfg.drift_threshold = 3;
    cfg.bottleneck_weight = 0.6f;

    lorr::GoStopPolicy policy(cfg);

    // Scenario 1: stale agent (drift + mismatched cells) -> W
    lorr::AgentExecState s1;
    s1.agent_id = 0;
    s1.predicted_cell = 10;
    s1.actual_cell = 12;
    s1.drift_ticks = 5;
    std::unordered_set<int> occupied = {};
    auto d1 = policy.decide(s1, /*next_action_target_cell=*/11, 0.0f, 0, occupied);
    assert(d1 == lorr::GoStopPolicy::Decision::WAIT_STALE);

    // Scenario 2: non-stale, target cell empty, high p_safe -> GO
    lorr::AgentExecState s2;
    s2.agent_id = 1;
    s2.predicted_cell = 20;
    s2.actual_cell = 20;
    s2.drift_ticks = 0;
    auto d2 = policy.decide(s2, /*next_target=*/21, 0.0f, 0, occupied);
    assert(d2 == lorr::GoStopPolicy::Decision::GO);

    // Scenario 3: target cell occupied -> STOP
    std::unordered_set<int> occ3 = {21};
    auto d3 = policy.decide(s2, 21, 0.0f, 0, occ3);
    assert(d3 == lorr::GoStopPolicy::Decision::STOP_BLOCKED);

    // Scenario 4: non-stale, low p_safe (high pDelay) -> STOP
    auto d4 = policy.decide(s2, 21, /*pDelay_eff=*/0.5f, 0, occupied);
    assert(d4 == lorr::GoStopPolicy::Decision::STOP_UNSAFE);

    std::cout << "go_stop_policy_test ok\n";
    return 0;
}

// Unit tests for guide-path rebuild ordering under a hard deadline.
//
// Iron logs show route-supply starvation: many agents require a guide rebuild,
// but only a subset fit before the guide-path deadline. The rebuild queue must
// not be raw agent-id order; it should spend scarce A* budget on active agents
// that currently lack a usable guide first.
#include <cassert>
#include <vector>

#include "../src/dp_fork/guide_order.h"

static void test_required_agents_only() {
    std::vector<DPFork::GuideOrder::Agent> agents = {
        {false, true, false, 100.0},
        {true, true, false, 1.0},
        {false, true, false, 200.0},
    };
    const auto order = DPFork::GuideOrder::rank_agents(agents);
    assert((order == std::vector<int>{1}));
}

static void test_real_tasks_before_idle_dummy_goals() {
    std::vector<DPFork::GuideOrder::Agent> agents = {
        {true, false, false, 1000.0},
        {true, true, true, 1.0},
    };
    const auto order = DPFork::GuideOrder::rank_agents(agents);
    assert((order == std::vector<int>{1, 0}));
}

static void test_missing_guides_before_stale_guides() {
    std::vector<DPFork::GuideOrder::Agent> agents = {
        {true, true, true, 100.0},
        {true, true, false, 1.0},
        {true, true, true, 200.0},
    };
    const auto order = DPFork::GuideOrder::rank_agents(agents);
    assert((order == std::vector<int>{1, 2, 0}));
}

static void test_priority_then_agent_id_tiebreak() {
    std::vector<DPFork::GuideOrder::Agent> agents = {
        {true, true, false, 5.0},
        {true, true, false, 9.0},
        {true, true, false, 9.0},
        {true, true, false, 1.0},
    };
    const auto order = DPFork::GuideOrder::rank_agents(agents);
    assert((order == std::vector<int>{1, 2, 0, 3}));
}

int main() {
    test_required_agents_only();
    test_real_tasks_before_idle_dummy_goals();
    test_missing_guides_before_stale_guides();
    test_priority_then_agent_id_tiebreak();
    return 0;
}

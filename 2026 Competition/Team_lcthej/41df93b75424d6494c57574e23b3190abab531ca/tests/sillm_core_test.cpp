#include <cassert>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "action_converter.h"
#include "guidance.h"
#include "learnable_pibt.h"
#include "observation.h"
#include "policy.h"
#include "runtime.h"

using namespace sillm;

namespace {

#define EXPECT_TRUE(cond) do { if (!(cond)) throw std::runtime_error(std::string("EXPECT_TRUE failed: ") + #cond + " at line " + std::to_string(__LINE__)); } while (0)
#define EXPECT_EQ(a,b) do { auto va=(a); auto vb=(b); if (!(va == vb)) throw std::runtime_error(std::string("EXPECT_EQ failed at line ") + std::to_string(__LINE__)); } while (0)
#define EXPECT_NE(a,b) do { auto va=(a); auto vb=(b); if (!(va != vb)) throw std::runtime_error(std::string("EXPECT_NE failed at line ") + std::to_string(__LINE__)); } while (0)
#define EXPECT_FINITE(v) EXPECT_TRUE(std::isfinite(v))
#define EXPECT_INF(v) EXPECT_TRUE(!std::isfinite(v))

MapAdapter openMap(int rows, int cols)
{
    return MapAdapter(rows, cols, std::vector<int>(rows * cols, 0), "toy");
}

PolicyOutput policyFor(std::vector<CardinalAction> preferred)
{
    ObservationBatch obs;
    obs.batch = static_cast<int>(preferred.size());
    MockNeuralPolicy mock(std::move(preferred));
    PolicyOutput out = mock.infer(obs);
    std::string err;
    EXPECT_TRUE(out.validate(&err));
    return out;
}

std::vector<GuidanceField> flatGuidance(const MapAdapter& map, int n)
{
    std::vector<GuidanceField> fields(n);
    for (int i = 0; i < n; ++i)
    {
        fields[i].requested_mode = GuidanceMode::BackwardDijkstra;
        fields[i].effective_mode = GuidanceMode::BackwardDijkstra;
        fields[i].available = true;
        fields[i].distance.assign(map.size(), 0.0);
    }
    return fields;
}

void test_bd_distances_obstacles_unreachable()
{
    // 3x3 map with a solid middle row: top and bottom components are disconnected.
    std::vector<int> map = {
        0,0,0,
        1,1,1,
        0,0,0,
    };
    MapAdapter adapter(3, 3, map, "split");
    BackwardDijkstraGuidance bd(adapter, 2);
    GuidanceField field = bd.getGuidance(0);
    EXPECT_TRUE(field.available);
    EXPECT_EQ(field.effective_mode, GuidanceMode::BackwardDijkstra);
    EXPECT_EQ(field.at(0), 0.0);
    EXPECT_EQ(field.at(2), 2.0);
    EXPECT_INF(field.at(4)); // obstacle.
    EXPECT_INF(field.at(8)); // unreachable component.
}

void test_guidance_modes_fallback_and_budget()
{
    MapAdapter map = openMap(1, 3);
    auto bd = std::make_shared<BackwardDijkstraGuidance>(map, 4);

    StaticGuidanceProvider sg_missing(map, bd, 2);
    GuidanceField sg_fallback = sg_missing.getGuidance(2);
    EXPECT_TRUE(sg_fallback.available);
    EXPECT_TRUE(sg_fallback.fallback);
    EXPECT_EQ(sg_fallback.requested_mode, GuidanceMode::Static);
    EXPECT_EQ(sg_fallback.effective_mode, GuidanceMode::BackwardDijkstra);

    StaticGuidanceProvider sg(map, bd, 2);
    EXPECT_TRUE(sg.setCellWeights({1.0, 10.0, 1.0}));
    GuidanceField weighted = sg.getGuidance(2);
    EXPECT_TRUE(weighted.available);
    EXPECT_EQ(weighted.requested_mode, GuidanceMode::Static);
    EXPECT_EQ(weighted.effective_mode, GuidanceMode::Static);
    EXPECT_TRUE(weighted.at(0) > bd->getGuidance(2).at(0));

    auto sg_for_dynamic = std::make_shared<StaticGuidanceProvider>(map, bd, 2);
    EXPECT_TRUE(sg_for_dynamic->setCellWeights({1.0, 10.0, 1.0}));
    DynamicGuidanceProvider dg(map, sg_for_dynamic, 2);
    GuidanceField dg_missing = dg.getGuidance(2);
    EXPECT_TRUE(dg_missing.fallback);
    EXPECT_EQ(dg_missing.requested_mode, GuidanceMode::Dynamic);

    std::vector<double> traffic(map.size(), 0.0);
    traffic[1] = 5.0;
    dg.updateTraffic(traffic);
    GuidanceField dg_budget = dg.getGuidance(2, nullptr, 1);
    EXPECT_TRUE(dg_budget.fallback);
    EXPECT_NE(dg_budget.effective_mode, GuidanceMode::Dynamic);
    GuidanceField dg_ok = dg.getGuidance(2, nullptr, 100);
    EXPECT_TRUE(dg_ok.available);
    EXPECT_EQ(dg_ok.effective_mode, GuidanceMode::Dynamic);
    EXPECT_TRUE(dg_ok.at(0) > bd->getGuidance(2).at(0));
}

void test_guidance_cache_hit_eviction()
{
    MapAdapter map = openMap(1, 3);
    BackwardDijkstraGuidance bd(map, 1);
    bd.getGuidance(0);
    bd.getGuidance(0);
    GuidanceCacheStats after_hit = bd.cacheStats();
    EXPECT_EQ(after_hit.hits, static_cast<std::size_t>(1));
    EXPECT_EQ(after_hit.misses, static_cast<std::size_t>(1));
    bd.getGuidance(2);
    GuidanceCacheStats after_evict = bd.cacheStats();
    EXPECT_EQ(after_evict.evictions, static_cast<std::size_t>(1));
    bd.getGuidance(0);
    GuidanceCacheStats final_stats = bd.cacheStats();
    EXPECT_EQ(final_stats.misses, static_cast<std::size_t>(3));
    EXPECT_EQ(final_stats.size, static_cast<std::size_t>(1));
}

void test_observation_shapes_and_channels()
{
    MapAdapter map = openMap(3, 3);
    BackwardDijkstraGuidance bd(map, 4);
    std::vector<AgentLocalState> agents = {
        {0, 4, 0, 8, 1, 4, false, 0, 5},
        {1, 0, 2, 8, 0, 4, true, 3, -1},
    };
    std::vector<GuidanceField> fields = {bd.getGuidance(8), bd.getGuidance(8)};

    ObservationBuilder v1(ObservationBuilder::paperV1Spec(1));
    ObservationBatch b1 = v1.build(map, agents, fields);
    std::string err;
    EXPECT_TRUE(b1.validate(&err));
    EXPECT_EQ(b1.batch, 2);
    EXPECT_EQ(b1.channels, 4);
    EXPECT_EQ(b1.height, 3);
    EXPECT_EQ(b1.spec.channel_names[0], std::string("obstacle"));
    EXPECT_EQ(b1.spec.channel_names[3], std::string("guidance"));
    EXPECT_EQ(b1.at(0, 2, 2, 2), 1.0f); // agent 0 target is one row/col down-right.

    ObservationBuilder v2(ObservationBuilder::lorrV2Spec(1));
    ObservationBatch b2 = v2.build(map, agents, fields);
    EXPECT_TRUE(b2.validate(&err));
    EXPECT_EQ(b2.channels, 12);
    EXPECT_EQ(b2.spec.channel_names[4], std::string("orientation_east"));
    EXPECT_EQ(b2.at(0, 4, 1, 1), 1.0f);
    EXPECT_EQ(b2.at(1, 9, 1, 1), 1.0f);
    EXPECT_EQ(b2.at(0, 11, 1, 2), 1.0f); // reservation at map loc 5 is east of loc 4.
}

void test_mock_policy_and_ranking()
{
    MapAdapter map = openMap(3, 3);
    AgentLocalState agent{0, 4, 0, 8};
    PolicyOutput out = policyFor({CardinalAction::North});
    auto ranking = rankedActionsForAgent(map, agent, out.logits[0], nullptr);
    EXPECT_EQ(ranking.front(), CardinalAction::North);

    std::array<double, 5> tied = {0.0, 0.0, 0.0, 0.0, -1.0};
    BackwardDijkstraGuidance bd(map, 2);
    GuidanceField g = bd.getGuidance(5); // east neighbor.
    auto guided = rankedActionsForAgent(map, agent, tied, &g);
    EXPECT_EQ(guided.front(), CardinalAction::East);
}

void test_pibt_vertex_conflict()
{
    MapAdapter map = openMap(1, 3);
    std::vector<AgentLocalState> agents = {{0, 0, 0, 1}, {1, 2, 2, 1}};
    LearnablePIBT pibt;
    auto result = pibt.plan(map, agents, policyFor({CardinalAction::East, CardinalAction::West}), flatGuidance(map, 2), {10, 1});
    EXPECT_NE(result.next_locations[0], result.next_locations[1]);
}

void test_pibt_edge_swap()
{
    MapAdapter map = openMap(1, 2);
    std::vector<AgentLocalState> agents = {{0, 0, 0, 1}, {1, 1, 2, 0}};
    LearnablePIBT pibt;
    auto result = pibt.plan(map, agents, policyFor({CardinalAction::East, CardinalAction::West}), flatGuidance(map, 2), {10, 1});
    EXPECT_TRUE(!(result.next_locations[0] == 1 && result.next_locations[1] == 0));
}

void test_pibt_priority_inheritance_and_stationary_occupancy()
{
    MapAdapter map = openMap(1, 3);
    std::vector<AgentLocalState> chain = {{0, 0, 0, 2}, {1, 1, 0, 2}};
    LearnablePIBT pibt;
    auto moved = pibt.plan(map, chain, policyFor({CardinalAction::East, CardinalAction::East}), flatGuidance(map, 2), {10, 1});
    EXPECT_EQ(moved.next_locations[0], 1);
    EXPECT_EQ(moved.next_locations[1], 2);

    std::vector<AgentLocalState> blocked = {{0, 0, 0, 1}, {1, 1, 0, 1}};
    auto stayed = pibt.plan(openMap(1, 2), blocked, policyFor({CardinalAction::East, CardinalAction::Wait}), flatGuidance(openMap(1, 2), 2), {10, 1});
    EXPECT_EQ(stayed.next_locations[0], 0);
    EXPECT_EQ(stayed.next_locations[1], 1);
}

void test_pibt_bounded_recursion_fallback()
{
    MapAdapter map = openMap(1, 3);
    std::vector<AgentLocalState> agents = {{0, 0, 0, 2}, {1, 1, 0, 2}};
    LearnablePIBT pibt({0, true});
    auto result = pibt.plan(map, agents, policyFor({CardinalAction::East, CardinalAction::East}), flatGuidance(map, 2), {10, 1});
    EXPECT_TRUE(result.bounded_recursion_triggered);
    EXPECT_EQ(result.next_locations[0], 0);
}

void test_action_converter_orientation_matrix()
{
    MapAdapter map = openMap(3, 3);
    const std::vector<CardinalAction> dirs = {CardinalAction::East, CardinalAction::South, CardinalAction::West, CardinalAction::North};
    for (int ori = 0; ori < 4; ++ori)
    {
        for (CardinalAction d : dirs)
        {
            ActionConverter converter;
            AgentLocalState agent{0, 4, ori, 8};
            Action act = converter.convertOne(map, agent, d);
            const int desired = cardinalToOrientation(d);
            const int cw = (desired - ori + 4) % 4;
            const int ccw = (ori - desired + 4) % 4;
            if (cw == 0) EXPECT_EQ(act, Action::FW);
            else if (cw < ccw) EXPECT_EQ(act, Action::CR);
            else if (ccw < cw) EXPECT_EQ(act, Action::CCR);
            else EXPECT_EQ(act, Action::CR);
        }
    }
    ActionConverter converter;
    EXPECT_EQ(converter.convertOne(map, AgentLocalState{0, 4, 0, 8}, CardinalAction::Wait), Action::W);
}

void test_action_converter_pending_move_no_thrash()
{
    MapAdapter map = openMap(3, 3);
    ActionConverter converter;
    AgentLocalState north{0, 4, 3, 8};
    EXPECT_EQ(converter.convertOne(map, north, CardinalAction::East), Action::CR);
    EXPECT_TRUE(converter.pendingFor(0).active);

    AgentLocalState now_east{0, 4, 0, 8};
    EXPECT_EQ(converter.convertOne(map, now_east, CardinalAction::West), Action::FW);
    EXPECT_TRUE(converter.pendingFor(0).active);

    AgentLocalState arrived{0, 5, 0, 8};
    EXPECT_EQ(converter.convertOne(map, arrived, CardinalAction::West), Action::CR);
    EXPECT_TRUE(converter.pendingFor(0).active);
}

void test_runtime_fallbacks()
{
    MapAdapter map = openMap(3, 3);
    RuntimeInput input;
    input.map = map;
    input.agents = {{0, 4, 0, 8}, {1, 0, 0, 8}};
    RuntimeOptions options;
    options.observation_radius = 1;

    SillmRuntime missing_policy(std::make_shared<BackwardDijkstraGuidance>(map, 4), nullptr, options);
    RuntimeOutput out = missing_policy.plan(input);
    EXPECT_TRUE(out.status.used_policy_fallback);
    EXPECT_EQ(out.lorr_actions.size(), input.agents.size());

    SillmRuntime missing_guidance(nullptr, std::make_shared<MockNeuralPolicy>(std::vector<CardinalAction>{CardinalAction::East}), options);
    RuntimeOutput out2 = missing_guidance.plan(input);
    EXPECT_TRUE(out2.status.used_guidance_fallback);
    EXPECT_EQ(out2.lorr_actions.size(), input.agents.size());

    RuntimeInput bad_guidance;
    bad_guidance.map = openMap(1, 2);
    bad_guidance.agents = {{0, 0, 0, -1}};
    SillmRuntime invalid_target(nullptr, std::make_shared<MockNeuralPolicy>(std::vector<CardinalAction>{CardinalAction::East}), options);
    RuntimeOutput out_bad = invalid_target.plan(bad_guidance);
    EXPECT_TRUE(out_bad.status.used_guidance_fallback);
    EXPECT_EQ(out_bad.lorr_actions[0], Action::W);

    input.deadline = std::chrono::steady_clock::now();
    RuntimeOutput out3 = missing_policy.plan(input);
    EXPECT_TRUE(out3.status.used_timeout_fallback);
    for (Action a : out3.lorr_actions) EXPECT_EQ(a, Action::W);
}

void run(const std::string& name, void (*fn)())
{
    std::cout << "[RUN ] " << name << std::endl;
    fn();
    std::cout << "[PASS] " << name << std::endl;
}

} // namespace

int main()
{
    run("bd_distances_obstacles_unreachable", test_bd_distances_obstacles_unreachable);
    run("guidance_modes_fallback_and_budget", test_guidance_modes_fallback_and_budget);
    run("guidance_cache_hit_eviction", test_guidance_cache_hit_eviction);
    run("observation_shapes_and_channels", test_observation_shapes_and_channels);
    run("mock_policy_and_ranking", test_mock_policy_and_ranking);
    run("pibt_vertex_conflict", test_pibt_vertex_conflict);
    run("pibt_edge_swap", test_pibt_edge_swap);
    run("pibt_priority_inheritance_and_stationary_occupancy", test_pibt_priority_inheritance_and_stationary_occupancy);
    run("pibt_bounded_recursion_fallback", test_pibt_bounded_recursion_fallback);
    run("action_converter_orientation_matrix", test_action_converter_orientation_matrix);
    run("action_converter_pending_move_no_thrash", test_action_converter_pending_move_no_thrash);
    run("runtime_fallbacks", test_runtime_fallbacks);
    std::cout << "sillm_core_test passed" << std::endl;
    return 0;
}

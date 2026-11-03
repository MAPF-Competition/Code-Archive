#include <cassert>
#include <cstdlib>
#include <deque>
#include <vector>

#include "../core/episode_config.h"
#include "../core/fleet_state.h"
#include "../exec/window_reserve.h"
#include "../mid/demand_shaper.h"
#include "../mid/flow_decomposition.h"
#include "../mid/kstar_controller.h"
#include "../mid/supply_ledger.h"
#include "../slow/capacity_estimator.h"
#include "../slow/compass.h"
#include "../slow/field_phi.h"
#include "../slow/slow_loop.h"
#include "../static/map_signature.h"
#include "../static/landmark_oracle.h"
#include "../static/open_map_partition.h"
#include "../static/region_graph.h"
#include "../static/region_graph_builder.h"
#include "../static/static_data.h"

using namespace rovnou;

static void test_episode_config_is_frozen() {
    setenv("LORR_ROVNOU", "on", 1);
    setenv("LORR_ROVNOU_MODE", "shadow", 1);
    setenv("LORR_ROVNOU_FAST", "on", 1);
    setenv("LORR_ROVNOU_KSTAR_INIT", "7", 1);
    setenv("LORR_ROVNOU_TRACE_AGENTS", "2,4,5", 1);
    setenv("LORR_ROVNOU_TRACE_TICKS", "10:20", 1);

    EpisodeConfigInput input;
    input.map_sig = MapSignature{0x1234};
    input.num_agents = 12;
    input.plan_budget_ms = 1000;
    const EpisodeConfig config = EpisodeConfig::resolve(input);

    setenv("LORR_ROVNOU_MODE", "live", 1);
    setenv("LORR_ROVNOU_KSTAR_INIT", "3", 1);

    assert(config.enabled);
    assert(config.mode == EpisodeMode::kShadow);
    assert(config.enable_fast);
    assert(config.kstar_init == 7);
    assert(config.trace.agents.mode == AgentSet::Mode::kCsv);
    assert((config.trace.agents.ids == std::vector<AgentId>{2, 4, 5}));
    assert(config.trace.ticks.start == 10);
    assert(config.trace.ticks.end == 20);
    assert(config.num_agents == 12);

    unsetenv("LORR_ROVNOU");
    unsetenv("LORR_ROVNOU_MODE");
    unsetenv("LORR_ROVNOU_FAST");
    unsetenv("LORR_ROVNOU_KSTAR_INIT");
    unsetenv("LORR_ROVNOU_TRACE_AGENTS");
    unsetenv("LORR_ROVNOU_TRACE_TICKS");
}

static void test_kstar_controller_caps_lowest_producers_immutably() {
    // Peak-seeking cap: with a target below active, the controller parks the
    // LOWEST-productivity active agents (not by index) and leaves the input
    // fleet untouched.
    FleetState fleet = FleetState::from_positions({0, 1, 2, 3, 4, 5});
    const std::vector<float> prod = {5.0F, 4.0F, 3.0F, 2.0F, 1.0F, 0.0F};

    KStarState state;
    state.target_active = 4;  // cap 6 -> 4
    const KStarDecision decision =
        KStarController::apply(state, fleet, prod, SupplyLedger{});

    assert(fleet.active_count() == 6);  // input immutable
    assert(decision.fleet.active_count() == 4);
    assert(decision.ledger.evicted == 2);
    // the two lowest producers (agents 4 and 5) are parked
    assert(decision.fleet.admit_state[5] == AdmitState::kParked);
    assert(decision.fleet.admit_state[4] == AdmitState::kParked);
    assert(decision.fleet.admit_state[0] == AdmitState::kActive);
    assert(decision.fleet.park_cell.size() == fleet.park_cell.size());
}

static void test_demand_shaper_prefers_capacity_spare() {
    RegionGraph regions;
    regions.cell2region = {0, 0, 1, 1, 2, 2};
    regions.static_capacity = {2.0F, 12.0F, 4.0F};
    regions.realized_capacity = {1.0F, 10.0F, 2.0F};

    std::vector<TaskChain> tasks = {
        TaskChain{{0, 2}},  // low spare destination region 1
        TaskChain{{1, 4}},  // medium spare destination region 2
        TaskChain{{2, 3}},  // high spare destination region 1
        TaskChain{{4, 0}},  // low spare destination region 0
    };

    const DemandShape shaped =
        DemandShaper::shape(regions, tasks, /*max_tasks=*/3);

    assert(shaped.selected.size() == 3);
    assert(shaped.selected[0].frontier.back() == 2 ||
           shaped.selected[0].frontier.back() == 3);
    assert(shaped.region_quota.size() == 3);
    assert(shaped.region_quota[1] > shaped.region_quota[0]);
}

static void test_flow_decomposition_respects_destination_capacity() {
    RegionGraph regions;
    regions.cell2region = {0, 0, 1, 1, 2, 2};
    regions.static_capacity = {10.0F, 1.0F, 5.0F};
    regions.realized_capacity = {10.0F, 1.0F, 5.0F};

    FleetState fleet = FleetState::from_positions({0, 1, 2, 4});
    fleet.goal_cell = {2, 3, 5, 0};

    const FlowDecomposition flow =
        FlowDecomposer::decompose(regions, fleet);

    assert(flow.total_demand() == 4);
    assert(flow.total_admitted() == 3);
    bool found_capped_arc = false;
    for (const FlowArc& arc : flow.arcs) {
        if (arc.to_region == 1) {
            found_capped_arc = true;
            assert(arc.demand == 2);
            assert(arc.admitted == 1);
            assert(arc.capacity == 1.0F);
        }
    }
    assert(found_capped_arc);
}

static void test_capacity_field_and_window_contracts() {
    RegionGraph regions;
    regions.cell2region = {0, 0, 1, 1};
    regions.static_capacity = {2.0F, 6.0F};
    regions.realized_capacity = {2.0F, 6.0F};

    const CapacitySample sample{{4.0F, 3.0F}};
    const RegionGraph updated =
        CapacityEstimator::apply(regions, sample, /*alpha=*/0.5F);

    assert(regions.realized_capacity[0] == 2.0F);
    assert(updated.realized_capacity[0] == 3.0F);
    assert(updated.realized_capacity[1] == 4.5F);

    const FieldPhi field = FieldPhi::from_region_pressure(updated);
    assert(field.bias_for_cell(0) < field.bias_for_cell(2));
    assert(field.generation() == 0);

    ReservationTable table;
    const ReservationResult a =
        table.reserve(ReservationWindow{AgentId{0}, Cell{1}, Tick{5}, Tick{8}, 1});
    assert(a.accepted);
    const ReservationResult b =
        a.table.reserve(ReservationWindow{AgentId{1}, Cell{1}, Tick{7}, Tick{9}, 0});
    assert(!b.accepted);
    const ReservationResult c =
        a.table.reserve(ReservationWindow{AgentId{1}, Cell{1}, Tick{9}, Tick{11}, 0});
    assert(c.accepted);
}

static void test_slow_loop_publishes_versioned_field() {
    SlowLoopState state;
    state.regions.cell2region = {0, 0, 1, 1};
    state.regions.static_capacity = {2.0F, 6.0F};
    state.regions.realized_capacity = {2.0F, 6.0F};
    state.field = FieldPhi::from_region_pressure(state.regions);

    SlowLoopInput input;
    input.sample = CapacitySample{{4.0F, 2.0F}};
    input.alpha = 0.5F;
    input.epoch = 9;

    const SlowLoopResult result = SlowLoop::update(state, input);

    assert(state.generation == 0);
    assert(result.state.generation == 1);
    assert(result.state.field.generation() == 1);
    assert(result.state.field.built_from_epoch() == 9);
    assert(result.state.regions.realized_capacity[0] == 3.0F);
    assert(result.capacity_error == 1.5F);
}

static void test_map_signature_is_deterministic() {
    const std::string map =
        "type o\nheight 2\nwidth 3\nmap\n"
        ".@.\n"
        "...\n";
    Grid grid;
    assert(Grid::parse(map, grid));

    const MapSignature from_grid = MapSignatureBuilder::from_grid(grid);
    const MapSignature from_text = MapSignatureBuilder::from_movingai_text(map);
    const MapPinDefaults pins =
        MapSignatureBuilder::safe_defaults(from_grid, /*num_agents=*/17);

    assert(from_grid.value != 0);
    assert(from_grid.value == from_text.value);
    assert(pins.kstar_init == 17);
    assert(pins.push_bound == 4000);
}

static void test_open_map_partition_builds_capacity_graph() {
    Grid grid;
    assert(Grid::parse("type o\nheight 4\nwidth 4\nmap\n"
                       "....\n"
                       "....\n"
                       "....\n"
                       "....\n",
                       grid));

    const RegionGraph graph = OpenMapPartition::build_tiles(grid, 2);

    assert(graph.R == 4);
    assert(graph.is_open_partition);
    assert(graph.region_of(grid.at(0, 0)) == 0);
    assert(graph.region_of(grid.at(0, 3)) == 1);
    assert(graph.region_of(grid.at(3, 0)) == 2);
    assert(graph.static_capacity == std::vector<float>({4.0F, 4.0F, 4.0F, 4.0F}));
    assert(graph.realized_capacity == graph.static_capacity);
    assert(graph.adj_offsets.size() == 5);
    assert(graph.adj_offsets[4] == static_cast<int>(graph.adj.size()));
    assert(!graph.adj.empty());
    assert(graph.adj.size() == graph.portal_width.size());
}

static void test_region_graph_builder_splits_components() {
    Grid grid;
    assert(Grid::parse("type o\nheight 3\nwidth 5\nmap\n"
                       "..@..\n"
                       "..@..\n"
                       "..@..\n",
                       grid));

    const RegionGraph graph = RegionGraphBuilder::connected_components(grid);

    assert(graph.R == 2);
    assert(graph.region_of(grid.at(0, 0)) == graph.region_of(grid.at(2, 1)));
    assert(graph.region_of(grid.at(0, 3)) == graph.region_of(grid.at(2, 4)));
    assert(graph.region_of(grid.at(0, 0)) != graph.region_of(grid.at(0, 3)));
    assert(graph.static_capacity == std::vector<float>({6.0F, 6.0F}));
}

static void test_static_data_bundles_preprocess_artifacts() {
    Grid grid;
    assert(Grid::parse("type o\nheight 3\nwidth 3\nmap\n"
                       "...\n"
                       ".@.\n"
                       "...\n",
                       grid));

    PreprocessOptions options;
    options.exact_all_pairs = true;
    options.oracle_threads = 1;
    options.open_tile_side = 2;
    const StaticData data = StaticData::build(grid, options);

    assert(data.signature().value == MapSignatureBuilder::from_grid(grid).value);
    assert(data.oracle().tier() == TieredOracle::Tier::kExactAllPairs);
    assert(data.oracle().dist(grid.at(0, 0), grid.at(2, 2)) == 4);
    assert(data.regions().is_open_partition);
    assert(data.regions().R == 4);
}

static void test_landmark_oracle_lower_bound_is_admissible() {
    Grid grid;
    assert(Grid::parse("type o\nheight 3\nwidth 5\nmap\n"
                       ".....\n"
                       ".@@@.\n"
                       ".....\n",
                       grid));
    const LandmarkOracle landmarks =
        LandmarkOracle::build(grid, LandmarkOracle::corner_landmarks(grid));
    const TieredOracle exact = TieredOracle::exact_all_pairs(grid, 1);

    assert(landmarks.landmark_count() == 4);
    const Cell from = grid.at(0, 2);
    const Cell to = grid.at(2, 2);
    const int lower = landmarks.lower_bound(from, to);
    const int dist = exact.dist(from, to);
    assert(lower > 0);
    assert(lower <= dist);
    assert(landmarks.lower_bound(kNoCell, to) == -1);
}

static void test_completion_compass_and_between_k_gate() {
    const CompletionCompass compass = CompletionCompass{}
                                          .with_window(0, 10)
                                          .with_window(1, 14)
                                          .with_window(2, 13);
    assert(compass.latest_done() == 13);
    assert(compass.cumulative_done() == 37);

    const BetweenKCalibration good = CompassCalibration::evaluate({
        BetweenKPoint{800, -4.0F, -5.0F},
        BetweenKPoint{1200, 0.0F, 0.0F},
        BetweenKPoint{1800, 8.0F, 7.0F},
        BetweenKPoint{2500, 12.0F, 11.0F},
    });
    assert(good.sign_matches == 4);
    assert(good.sign_match_rate == 1.0F);
    assert(good.spearman_rho > 0.99F);
    assert(good.pass);

    const BetweenKCalibration bad = CompassCalibration::evaluate({
        BetweenKPoint{800, -4.0F, 9.0F},
        BetweenKPoint{1200, 2.0F, -3.0F},
        BetweenKPoint{1800, 8.0F, -7.0F},
    });
    assert(!bad.pass);
}

int main() {
    test_episode_config_is_frozen();
    test_kstar_controller_caps_lowest_producers_immutably();
    test_demand_shaper_prefers_capacity_spare();
    test_flow_decomposition_respects_destination_capacity();
    test_capacity_field_and_window_contracts();
    test_slow_loop_publishes_versioned_field();
    test_map_signature_is_deterministic();
    test_open_map_partition_builds_capacity_graph();
    test_region_graph_builder_splits_components();
    test_static_data_bundles_preprocess_artifacts();
    test_landmark_oracle_lower_bound_is_admissible();
    test_completion_compass_and_between_k_gate();
    return 0;
}

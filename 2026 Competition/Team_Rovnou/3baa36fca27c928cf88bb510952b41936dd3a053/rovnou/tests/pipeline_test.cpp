#include <cassert>
#include <cmath>
#include <string>
#include <vector>

#include "../core/deadline.h"
#include "../core/fleet_state.h"
#include "../core/grid.h"
#include "../core/predict.h"
#include "../core/rng.h"
#include "../exec/delay_estimator.h"
#include "../exec/go_stop.h"
#include "../fast/commit_assembler.h"
#include "../fast/guide_follow.h"
#include "../fast/push_bound.h"
#include "../mid/commit_pipeline.h"
#include "../mid/guide_path_pool.h"
#include "../mid/guide_supply.h"
#include "../slow/field_phi.h"
#include "../static/region_graph.h"
#include "../telemetry/trace.h"

using namespace rovnou;

static void test_core_deterministic_utilities() {
    assert(SplitMix64::seed_for_agent(42, 7) ==
           SplitMix64::seed_for_agent(42, 7));
    assert(SplitMix64::seed_for_agent(42, 7) !=
           SplitMix64::seed_for_agent(42, 8));

    WorkBudget budget(2);
    assert(budget.consume());
    assert(budget.consume());
    assert(!budget.consume());
    assert(budget.exhausted());

    const PredictedState current{Cell{1}, Orientation::kEast,
                                 ActionKind::kWait};
    const PredictedState predicted = predict_after(current, {2, 3, 4}, Tick{2});
    assert(predicted.loc == 3);
    assert(predicted.action == ActionKind::kForward);
}

static void test_guide_supply_and_pipeline_are_value_style() {
    FleetState fleet = FleetState::from_positions({0, 1, 2});
    fleet.goal_cell = {5, 6, 7};
    const GuidePathPool pool = GuidePathPool::make(3);
    const SupplyLedger ledger;

    const GuideSupplyResult supplied =
        GuideSupply::assign_direct(fleet, pool, ledger);

    assert(pool.epoch == 0);
    assert(supplied.pool.epoch == 1);
    assert(supplied.ledger.required == 3);
    assert(supplied.ledger.processed == 3);
    assert(supplied.pool.slab[0].current_target() == 0);
    assert(supplied.pool.slab[1].cells.back() == 6);

    const CommitPipeline pipe{10, 4, CommitPipelineMetrics{}};
    const CommitPipeline observed =
        pipe.with_observation(/*staged_depth=*/3.0F,
                              /*admission_per_tick=*/2.0F,
                              /*queue_empty=*/true);
    assert(pipe.metrics.empty_queue_ticks == 0);
    assert(observed.metrics.commit_cadence_ticks == 10.0F);
    assert(observed.metrics.empty_queue_ticks == 1);
}

static void test_fast_and_exec_helpers() {
    PushBound bound(1);
    assert(bound.try_push());
    assert(!bound.try_push());

    Grid grid;
    assert(Grid::parse("type o\nheight 1\nwidth 4\nmap\n....\n", grid));
    RegionGraph regions;
    regions.cell2region = {0, 0, 0, 0};
    regions.realized_capacity = {10.0F};
    const FieldPhi field = FieldPhi::from_region_pressure(regions);
    assert(GuideFollow::choose_next(grid, field, 0, 3) == 1);

    const GoStopMask mask =
        GoStopArbiter::arbitrate({0, 1, 2}, {1, kNoCell, 3}, {0, 0, 2});
    assert(!mask.go[0] && mask.reason[0] == StopReason::kSafety);
    assert(!mask.go[1] && mask.reason[1] == StopReason::kQueueEmpty);
    assert(!mask.go[2] && mask.reason[2] == StopReason::kDelay);

    assert(DelayEstimator::tick_down(DelayEstimate{2}).ticks_left == 1);
    assert(DelayEstimator::tick_down(DelayEstimate{0}).ticks_left == 0);

    DelayStats stats = OnlineDelayEstimator::observe_exposure(DelayStats{}, 100);
    stats = OnlineDelayEstimator::observe_start(stats);
    stats = OnlineDelayEstimator::observe_completion(stats, 5);
    stats = OnlineDelayEstimator::observe_start(stats);
    stats = OnlineDelayEstimator::observe_completion(stats, 15);
    assert(stats.events == 2);
    assert(stats.completed == 2);
    assert(stats.mean_duration == 10.0F);
    assert(std::fabs(stats.event_rate() - 0.02F) < 0.0001F);
    assert(std::fabs(stats.expected_hold() - 0.2F) < 0.0001F);

    const std::string trace =
        TraceEvent{Tick{5}, AgentId{2}, Cell{9}, "step"}.to_json_line();
    assert(trace.find("[ROVNOU:TRACE]") == 0);
    assert(trace.find("\"agent\":2") != std::string::npos);
}

static void test_exec_arbiter_resolves_vertex_and_swap_conflicts() {
    const GoStopMask same_target =
        GoStopArbiter::arbitrate({0, 2}, {1, 1}, {0, 0});
    assert(same_target.go[0]);
    assert(!same_target.go[1]);
    assert(same_target.reason[1] == StopReason::kOrder);

    const GoStopMask swap =
        GoStopArbiter::arbitrate({0, 1}, {1, 0}, {0, 0});
    assert(swap.go[0]);
    assert(!swap.go[1]);
    assert(swap.reason[1] == StopReason::kSafety);
}

static void test_commit_assembler_advances_cursors_without_epoch_bump() {
    FleetState fleet = FleetState::from_positions({0, 10});
    GuidePathPool pool = GuidePathPool::make(2);
    pool = pool.with_path(AgentId{0}, {0, 1, 2, 3});
    pool = pool.with_path(AgentId{1}, {10, 11});
    const std::uint32_t epoch = pool.epoch;

    CommitPipeline pipeline;
    pipeline.cadence_ticks = 5;
    pipeline.staged_depth_max = 2;

    const CommitAssembly assembly =
        CommitAssembler::assemble(fleet, pool, pipeline);

    assert(pool.slab[0].cursor == 0);
    assert(assembly.pool.epoch == epoch);
    assert(assembly.pool.slab[0].cursor == 2);
    assert(assembly.pool.slab[1].cursor == 1);
    assert(assembly.queues.per_agent[0].cells == std::vector<Cell>({1, 2}));
    assert(assembly.queues.per_agent[1].cells == std::vector<Cell>({11}));
    assert(assembly.admitted_actions == 3);
    assert(assembly.pipeline.metrics.admission_per_tick == 0.6F);
    assert(assembly.pipeline.metrics.empty_queue_ticks == 0);
}

int main() {
    test_core_deterministic_utilities();
    test_guide_supply_and_pipeline_are_value_style();
    test_fast_and_exec_helpers();
    test_exec_arbiter_resolves_vertex_and_swap_conflicts();
    test_commit_assembler_advances_cursors_without_epoch_bump();
    return 0;
}

#include "rovnou_entry.h"

#include "../fast/commit_assembler.h"
#include "../mid/commit_pipeline.h"
#include "../mid/guide_supply.h"

#include <algorithm>
#include <utility>

namespace rovnou {
namespace {
// The framework's full per-call planning budget. Anything less is a tightened
// call (framework backpressure), which we record but do not treat as a firing.
constexpr int kFullPlanBudgetMs = 1000;
}  // namespace

RovnouRuntime::RovnouRuntime(EpisodeConfig config)
    : config_(std::move(config)) {}

bool RovnouRuntime::live_enabled() const {
    return config_.enabled && config_.mode == EpisodeMode::kLive;
}

RovnouPlanOutput RovnouRuntime::shadow_plan(const FleetState& fleet) const {
    const GuidePathPool pool = GuidePathPool::make(fleet.loc.size());
    const GuideSupplyResult supplied =
        GuideSupply::assign_direct(fleet, pool, SupplyLedger{});
    CounterRegistry counters;
    counters = counters.increment("supply_required", supplied.ledger.required);
    counters =
        counters.increment("supply_processed", supplied.ledger.processed);

    RovnouPlanOutput output;
    output.next_cells = fleet.loc;
    output.ledger = supplied.ledger;
    output.counters = counters;
    return output;
}

RovnouPlanOutput RovnouRuntime::shadow_plan_with_static(
    const StaticData& data, const FleetState& fleet) const {
    const GuidePathPool pool = GuidePathPool::make(fleet.loc.size());
    const GuideSupplyResult supplied = GuideSupply::assign_paths(
        data.oracle(), fleet, pool, SupplyLedger{}, config_.burst_threads);

    CommitPipeline pipeline;
    pipeline.cadence_ticks = config_.ticks_per_plan;
    pipeline.staged_depth_max = config_.staged_depth_max;
    const CommitAssembly assembly =
        CommitAssembler::assemble(fleet, supplied.pool, pipeline);

    CounterRegistry counters;
    counters = counters.increment("supply_required", supplied.ledger.required);
    counters =
        counters.increment("supply_processed", supplied.ledger.processed);
    counters =
        counters.increment("admitted_actions", assembly.admitted_actions);
    counters = counters.increment("empty_agents", assembly.empty_agents);

    RovnouPlanOutput output;
    output.next_cells = fleet.loc;
    for (size_t agent = 0; agent < assembly.queues.per_agent.size(); ++agent) {
        const StagedQueue& queue = assembly.queues.per_agent[agent];
        if (!queue.cells.empty()) {
            output.next_cells[agent] = queue.cells.front();
        }
    }
    output.ledger = supplied.ledger;
    output.counters = counters;
    return output;
}

RovnouLiveOutput RovnouRuntime::live_plan(const Grid& grid, GoalHeuristic& heur,
                                          const FleetState& fleet,
                                          int min_steps,
                                          const std::vector<Cell>* waypoint,
                                          WorkMeter* meter) const {
    const int n = static_cast<int>(fleet.loc.size());
    std::vector<char> active(static_cast<size_t>(n), 1);
    for (int a = 0; a < n; ++a) {
        active[static_cast<size_t>(a)] =
            fleet.admit_state[static_cast<size_t>(a)] == AdmitState::kActive
                ? static_cast<char>(1)
                : static_cast<char>(0);
    }
    // Bound total PIBT work generously so a large fleet is not mass-parked by a
    // small default; still capped to keep the worst case bounded.
    const long long base_work_limit = pibt_reserve(config_, n);
    // X-1b: PIBT's bound is RESERVED, never cut. The plan budget is spent on
    // the goal-field phase, and when it runs out a goal loses its congestion
    // price (lanes-only routing), or its orientation, instead of the fleet
    // losing its plan.
    //
    // Cutting PIBT instead -- the X-1a skeleton -- could not fire at all. Its
    // scaled limit was max(32n, base*ms/1000) against a base of max(4000, 32n),
    // so for any fleet of 125 agents or more the floor equalled the base and
    // `cut()` was identically false, whatever the budget. (The framework does
    // hand us short budgets -- warehouse measures 488-948 ms -- so the counter
    // was not merely dormant, it was unreachable.)
    //
    // A caller that already spent field units this call (setup_flow_cycle)
    // hands its meter down, so the budget covers the whole plan call.
    WorkMeter owned = make_work_meter(config_, n);
    WorkMeter& budget = meter != nullptr ? *meter : owned;
    if (config_.enable_deadline) heur.set_work_meter(&budget);

    GoalHeuristic::PrewarmStats flow_prewarm;
    if (config_.flow_threads > 1 && heur.congestion_active()) {
        std::vector<Cell> targets(static_cast<std::size_t>(n), kNoCell);
        for (int a = 0; a < n; ++a) {
            const std::size_t ai = static_cast<std::size_t>(a);
            const Cell guide_target =
                waypoint != nullptr && ai < waypoint->size()
                    ? (*waypoint)[ai]
                    : kNoCell;
            targets[ai] = guide_target != kNoCell ? guide_target
                                                  : fleet.goal_cell[ai];
        }
        flow_prewarm = heur.prewarm_targets(
            targets, active, config_.flow_threads, config_.enable_ori_h);
    }

    // Congestion pricing (mechanism-2) is set up by the caller: it puts `heur`
    // into congestion mode (begin_cycle) with a persistent flow field it
    // recomputes on its own cadence, and restores base mode (end_cycle) after.
    // Here we just route on whatever distance the heuristic serves.
    const LivePibt::Plan plan =
        LivePibt::plan(grid, heur, fleet.loc, fleet.ori, fleet.goal_cell, active,
                       std::max(1, min_steps), base_work_limit, waypoint,
                       config_.exec_compatible, config_.rot_commit,
                       config_.head_only, config_.turn_cost,
                       config_.enable_ori_h);
    if (config_.enable_deadline) heur.clear_work_meter();

    RovnouLiveOutput out;
    out.actions = plan.actions;
    out.moved = plan.moved;
    out.planned_moves = plan.planned_moves;
    out.frozen_agents = plan.frozen_agents;
    out.rotate_oscillation = plan.rotate_oscillation;
    out.step0_movers = plan.step0_movers;
    out.step0_head_movers = plan.step0_head_movers;
    out.step0_pibt_wants = plan.step0_pibt_wants;
    out.step0_movers_pre = plan.step0_movers_pre;
    out.step0_demoted = plan.step0_demoted;
    out.step0_demoted_mask = plan.step0_demoted_mask;
    out.failed_roots = plan.failed_roots;
    out.work = plan.work;
    // `cut` records that the framework handed us less than a full budget (so a
    // replay can tell a tightened call from a full one); `fires` records that
    // the field budget actually changed what the planner saw.
    out.deadline_cut = config_.enable_deadline &&
                               config_.plan_budget_ms < kFullPlanBudgetMs
                           ? 1
                           : 0;
    out.deadline_fires = budget.fired() ? 1 : 0;
    out.deadline_base_work = base_work_limit;
    out.deadline_work_limit = base_work_limit;
    out.deadline_budget_ms = config_.plan_budget_ms;
    out.deadline_field_budget = budget.field_budget();
    out.deadline_field_units = budget.field_units();
    out.deadline_field_builds = budget.field_builds();
    out.deadline_degraded_goals = budget.degraded_goals();
    out.ori_degraded = plan.ori_degraded;
    out.flow_prewarm_requested = flow_prewarm.requested;
    out.flow_prewarm_unique = flow_prewarm.unique;
    out.flow_prewarm_cached = flow_prewarm.cached;
    out.flow_prewarm_built = flow_prewarm.built;
    out.flow_prewarm_degraded = flow_prewarm.degraded;
    out.flow_prewarm_threads = flow_prewarm.threads;
    out.price_changed_action = plan.price_changed_action;
    out.price_changed_to_wait = plan.price_changed_to_wait;
    out.price_decisions = plan.price_decisions;
    for (int a = 0; a < n; ++a) out.active += active[static_cast<size_t>(a)];
    return out;
}

}  // namespace rovnou

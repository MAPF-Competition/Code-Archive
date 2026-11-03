#pragma once
#include <algorithm>
#include <string>
#include <vector>

#include "../core/episode_config.h"
#include "../core/deadline.h"
#include "../core/fleet_state.h"
#include "../core/grid.h"
#include "../fast/goal_heuristic.h"
#include "../fast/live_pibt.h"
#include "../mid/guide_path_pool.h"
#include "../mid/supply_ledger.h"
#include "../static/static_data.h"
#include "../telemetry/counters.h"
#include "../telemetry/knobs_banner.h"

namespace rovnou {

struct RovnouPlanOutput {
    std::vector<Cell> next_cells;
    SupplyLedger ledger;
    CounterRegistry counters;
};

// Result of the live route: a full LoRR action commit window per agent plus
// the counters the [ROVNOU] banner and kill criterion read.
struct RovnouLiveOutput {
    std::vector<std::vector<ActionKind>> actions;  // [agent][step]
    int active = 0;        // agents planned (ACTIVE)
    // Forward actions on the EXECUTED step. The horizon-wide count is
    // `planned_moves` -- reading that as motion hid the maze livelock.
    int moved = 0;
    int planned_moves = 0;
    int frozen_agents = 0;       // active agents whose whole horizon is W
    int rotate_oscillation = 0;  // active agents that rotate and undo it
    int step0_movers = 0;
    int step0_head_movers = 0;  // movers whose target cell is empty NOW
    int step0_pibt_wants = 0;
    int step0_movers_pre = 0;
    int step0_demoted = 0;
    std::vector<char> step0_demoted_mask;
    int failed_roots = 0;  // PIBT roots forced to stay (work-bounded)
    long long work = 0;    // PIBT candidate evaluations consumed
    int deadline_cut = 0;    // framework handed us less than a full budget
    int deadline_fires = 0;  // >=1 goal lost its congestion price (degraded)
    long long deadline_base_work = 0;
    long long deadline_work_limit = 0;
    int deadline_budget_ms = 0;
    long long deadline_field_budget = 0;   // meter units for the field phase
    long long deadline_field_units = 0;    // units actually charged
    long long deadline_field_builds = 0;   // distance fields materialised
    long long deadline_degraded_goals = 0; // priced builds refused
    int ori_degraded = 0;  // agents that fell back to the legacy score
    int flow_prewarm_requested = 0;
    int flow_prewarm_unique = 0;
    int flow_prewarm_cached = 0;
    int flow_prewarm_built = 0;
    int flow_prewarm_degraded = 0;
    int flow_prewarm_threads = 1;
    // Congestion-price diagnostics: separate REROUTE from BRAKE.
    int price_changed_action = 0;
    int price_changed_to_wait = 0;
    int price_decisions = 0;
};

class RovnouRuntime {
  public:
    explicit RovnouRuntime(EpisodeConfig config);

    const EpisodeConfig& config() const { return config_; }
    std::string banner() const { return KnobsBanner::render(config_); }
    bool live_enabled() const;

    RovnouPlanOutput shadow_plan(const FleetState& fleet) const;
    RovnouPlanOutput shadow_plan_with_static(const StaticData& data,
                                             const FleetState& fleet) const;

    // Live route: collision-free windowed PIBT over the current fleet. `heur`
    // is the episode-persistent goal-distance cache (owned by the caller so it
    // amortises across plan calls); `grid` must match the map `heur` was built
    // on. `min_steps` is the planner's multi-tick commit depth.
    // `waypoint` (optional, per agent; kNoCell = route on the raw goal) lets a
    // supplied guide path drive PIBT. nullptr is byte-identical to guideless.
    // PIBT's reserved work bound: a short plan budget must not shrink it.
    static long long pibt_reserve(const EpisodeConfig& config, int agents) {
        return std::max<long long>(config.pibt_work_limit, 32LL * agents);
    }

    // The plan call's field-phase budget. Callers that build distance fields
    // BEFORE live_plan (setup_flow_cycle prewarms and tallies on base fields)
    // must own the meter for the whole call and pass it in, or that work falls
    // outside the currency -- which is the exact defect X-1b exists to fix.
    static WorkMeter make_work_meter(const EpisodeConfig& config, int agents) {
        if (!config.enable_deadline) return WorkMeter(0);  // 0 == unlimited
        return WorkMeter(WorkMeter::field_budget_from_ms(
            config.plan_budget_ms, config.deadline_units_per_ms,
            pibt_reserve(config, agents)));
    }

    // `meter` may be null: live_plan then owns a fresh one for its own phase.
    RovnouLiveOutput live_plan(const Grid& grid, GoalHeuristic& heur,
                               const FleetState& fleet, int min_steps,
                               const std::vector<Cell>* waypoint = nullptr,
                               WorkMeter* meter = nullptr) const;

  private:
    EpisodeConfig config_;
};

}  // namespace rovnou

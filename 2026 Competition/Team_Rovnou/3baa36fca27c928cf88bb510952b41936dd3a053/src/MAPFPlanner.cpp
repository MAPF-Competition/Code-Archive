#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <memory>
#include <random>
#include <utility>
#include <vector>
#include <Entry.h>

// Atlas controller bridge (owner wiring). LORR_CONTROLLER=atlas selects the Atlas
// arm; unset/anything-else keeps the dp_fork arm below untouched. Included after
// Entry.h so the framework value types are already visible to the bridge header.
#include "integration/framework_bridge_entry.h"

//default planner includes
#include "planner.h"
#include "const.h"

// Combined-track fork of the default planner (delay-aware development line).
// Defaults ON; LORR_PLANNER=default reverts to the organizer baseline for
// A/B comparisons. In the scheduler/executor tracks this file is replaced by
// the organizers, so the fork automatically deactivates there.
#include "dp_fork/planner.h"
#include "../rovnou/adapters/env_snapshot.h"
#include "../rovnou/adapters/rovnou_entry.h"
#include "../rovnou/mid/flow_pricing.h"
#include "../rovnou/mid/guide_cursor.h"
#include "../rovnou/mid/guide_supply.h"
#include "../rovnou/mid/kstar_controller.h"
#include "../rovnou/mid/portal_load.h"
#include "../rovnou/telemetry/heat.h"
#include "../rovnou/mid/supply_ledger.h"
#include "../rovnou/static/lane_field.h"
#include "../rovnou/static/portal_graph.h"
#include "../rovnou/static/open_map_partition.h"
#include "../rovnou/fast/portal_heuristic.h"
#include "../rovnou/static/map_profiles.h"
#include "../rovnou/static/ship_pin.h"
#include "../rovnou/static/map_signature.h"
#include "../rovnou/static/static_data.h"
#include "../rovnou/telemetry/capacity_audit.h"

namespace {
bool use_fork_planner() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_PLANNER");
        return !(p != nullptr && std::strcmp(p, "default") == 0);
    }();
    return v;
}

struct RovnouRootCache {
    bool config_ready = false;
    bool data_ready = false;
    rovnou::MapSignature signature;
    int num_agents = -1;
    int oracle_threads = -1;
    rovnou::EpisodeConfig config;
    rovnou::StaticData data;
    // Persistent grid + goal-distance heuristic for the live route. The
    // heuristic caches one backward BFS per distinct goal for the whole
    // episode, so it MUST outlive individual plan calls (it points at `grid`).
    rovnou::Grid grid;
    rovnou::LaneField lanes;      // directed one-way field (empty unless enabled)
    bool lanes_on = false;        // whether `heur` was built lane-aware
    // Hierarchical portal kernel (default OFF). Declared BEFORE `heur` so it
    // outlives the backend pointer `heur` holds into it.
    bool portal_on = false;
    int portal_tile = 0;
    rovnou::RegionGraph portal_regions;
    std::unique_ptr<rovnou::PortalGraph> portals;
    std::unique_ptr<rovnou::PortalHeuristic> portal_heur;
    rovnou::PortalLoad portal_load;  // per-portal occupancy EWMA -> price
    rovnou::HeatMap heat;
    bool heat_ready = false;
    std::vector<rovnou::Cell> heat_prev_loc;
    long portal_price_calls = 0;
    std::unique_ptr<rovnou::GoalHeuristic> heur;

    // Peak-seeking K* cap controller state, carried across plan calls (mid
    // layer). admit_persist is the single source of truth for who is parked;
    // prev_goal detects errand completions (goal changes) for the compass.
    bool kstar_ready = false;
    int kstar_n = -1;
    rovnou::KStarState kstar_state;
    std::vector<rovnou::AdmitState> admit_persist;
    std::vector<rovnou::Cell> prev_goal;
    int completions_accum = 0;
    int control_calls = 0;

    // M0.5 Capacity Audit (diagnostic; behaviour unchanged).
    rovnou::CapacityAudit audit;
    bool audit_ready = false;
    std::vector<rovnou::Cell> audit_prev_loc;
    int audit_calls = 0;

    // Persistent congestion (op_flow) field, recomputed every flow_period calls
    // so it amortises across cycles on large maps.
    rovnou::FlowField flow_field;
    int flow_recompute_calls = 0;
    bool flow_rebuilt_last = false;
    int flow_period_last = 1;
    rovnou::GoalHeuristic::PrewarmStats flow_base_prewarm;

    // Guide-path supply (mid layer). Measurement only for now: the pool is
    // versioned every call but the live route does not consume it, so enabling
    // the supply cannot change an action -- only reveal the binding constraint.
    rovnou::GuidePathPool guide_pool;
    rovnou::SupplyLedger guide_ledger;
    int guide_reused = 0;
    long long guide_expansions = 0;
    bool guide_ready = false;
    rovnou::GuideTargets::Stats guide_stats;

    // Coarse-region congestion price (large-open fast-field). The region graph
    // is built once; each plan call folds the fleet into its occupancy/flow
    // EWMAs and the heuristic adds the region congestion excess.
    rovnou::RegionPrice region_price;
    bool region_ready = false;
    std::vector<rovnou::Cell> region_prev_loc;
    int region_calls = 0;
};

bool same_signature(rovnou::MapSignature a, rovnou::MapSignature b) {
    return a.value == b.value;
}

RovnouRootCache& rovnou_cache() {
    static RovnouRootCache cache;
    return cache;
}

rovnou::EpisodeConfig resolve_rovnou_config_once(
    const rovnou::EnvSnapshot& snapshot,
    int plan_budget_ms,
    int ticks_per_plan,
    const SharedEnvironment* env) {
    RovnouRootCache& cache = rovnou_cache();
    const rovnou::MapSignature signature =
        rovnou::MapSignatureBuilder::from_grid(snapshot.grid);
    const int num_agents = env == nullptr ? 0 : env->num_of_agents;
    if (cache.config_ready && same_signature(cache.signature, signature) &&
        cache.num_agents == num_agents) {
        rovnou::EpisodeConfig config = cache.config;
        config.plan_budget_ms = plan_budget_ms;
        config.ticks_per_plan = ticks_per_plan;
        return config;
    }

    rovnou::EpisodeConfigInput input;
    input.map_sig = signature;
    input.num_agents = num_agents;
    input.plan_budget_ms = plan_budget_ms;
    input.ticks_per_plan = ticks_per_plan;
    input.action_dmax = env == nullptr ? 1 : std::max(1, env->max_counter);
    input.base_seed = static_cast<std::uint64_t>(
        env == nullptr ? 1 : std::max(1, env->system_timestep + 1));
    cache.config = rovnou::EpisodeConfig::resolve(input);
    // Three-layer per-map resolution (LATER WINS): structural dispatch
    // (generalises to unseen maps) -> per-map pin table (known maps) -> env
    // override (DEV A/B). The env value is already in cache.config from
    // resolve(); we only replace a knob the env did NOT explicitly set.
    //
    // SHIP-1: the same order decides whether rovnou runs at all. The evaluation
    // server sets no environment, so `run:` in maps.yaml is the only way a
    // mechanism ever reaches a submission. An explicitly-set LORR_ROVNOU still
    // wins in both directions, or a shipped map could never be A/B'd again.
    {
        const rovnou::ResolvedMapProfile ship =
            rovnou::lookup_map_profile(snapshot.grid.rows, snapshot.grid.cols);
        cache.config.enabled =
            rovnou::pin_enabled(cache.config.env_set_enabled,
                                cache.config.enabled, ship.matched, ship.run);
    }
    if (cache.config.enabled) {
        const int rows = snapshot.grid.rows;
        const int cols = snapshot.grid.cols;
        const bool env_flow = std::getenv("LORR_ROVNOU_FLOW") != nullptr;
        const bool env_lanes = std::getenv("LORR_ROVNOU_LANES") != nullptr;
        const bool env_region = std::getenv("LORR_ROVNOU_REGION") != nullptr;
        const char* d_env = std::getenv("LORR_ROVNOU_DISPATCH");
        const bool use_dispatch =
            d_env != nullptr ? cache.config.enable_dispatch
                             : rovnou::default_dispatch();
        const rovnou::ResolvedMapProfile prof =
            rovnou::lookup_map_profile(rows, cols);

        const char* src_flow = env_flow ? "env" : "default";
        const char* src_lanes = env_lanes ? "env" : "default";
        const char* src_region = env_region ? "env" : "default";
        if (!env_flow && prof.matched) {
            cache.config.enable_flow = prof.flow;
            cache.config.flow_lambda = prof.flow_lambda;
            src_flow = "pin";
        }
        if (!env_lanes && prof.matched) {
            cache.config.enable_lanes = prof.lanes;
            cache.config.lanes_penalty = prof.lanes_penalty;
            src_lanes = "pin";
        }
        if (use_dispatch && !prof.matched) {
            const rovnou::CapacityAudit::MapProfile p =
                rovnou::CapacityAudit::classify(snapshot.grid);
            if (!env_flow) {
                cache.config.enable_flow = p.small_open;
                src_flow = "dispatch";
            }
            if (!env_lanes) {
                cache.config.enable_lanes = p.dense;
                src_lanes = "dispatch";
            }
            // NOT dispatched: the coarse-region price is REFUTED on large-open
            // funnel geometry (orz900d, N=2000, 800 ticks): tasks fall
            // monotonically with lambda (312 -> 277 -> 181 -> 129 for
            // lambda_region 0 -> 0.2 -> 1.0 -> 6.0) and tasks/moved stays
            // constant, i.e. the price SUPPRESSES motion rather than rerouting
            // it. Congestion pricing needs an alternative route to steer
            // traffic toward; orz funnels through global topology and has none.
            // Left reachable only via an explicit LORR_ROVNOU_REGION pin.
            (void)env_region;
        }
        std::cerr << "[ROVNOU:CONFIG] map=" << rows << "x" << cols
                  << " pin=" << (prof.matched ? prof.name : "-")
                  << " flow=" << (cache.config.enable_flow
                                      ? cache.config.flow_lambda
                                      : 0)
                  << "(" << src_flow << ")"
                  << " lanes=" << (cache.config.enable_lanes
                                       ? cache.config.lanes_penalty
                                       : 0)
                  << "(" << src_lanes << ")"
                  << " region=" << (cache.config.enable_region ? 1 : 0)
                  << "(" << src_region << ")"
                  << " ori_h=" << (cache.config.enable_ori_h ? 1 : 0)
                  << " deadline=" << (cache.config.enable_deadline ? 1 : 0)
                  << " flow_threads=" << cache.config.flow_threads
                  << std::endl;
    }
    cache.config_ready = true;
    cache.data_ready = false;
    cache.signature = signature;
    cache.num_agents = num_agents;
    cache.oracle_threads = cache.config.oracle_threads;
    return cache.config;
}

const rovnou::StaticData& static_data_for(
    const rovnou::EnvSnapshot& snapshot,
    const rovnou::EpisodeConfig& config) {
    RovnouRootCache& cache = rovnou_cache();
    const rovnou::MapSignature signature =
        rovnou::MapSignatureBuilder::from_grid(snapshot.grid);
    if (!cache.data_ready || !same_signature(cache.signature, signature) ||
        cache.num_agents != config.num_agents ||
        cache.oracle_threads != config.oracle_threads ||
        cache.lanes_on != config.enable_lanes ||
        cache.portal_on != config.enable_portal ||
        cache.portal_tile != config.portal_tile) {
        rovnou::PreprocessOptions options;
        options.oracle_threads = config.oracle_threads;
        options.exact_all_pairs = false;
        cache.data = rovnou::StaticData::build(snapshot.grid, options);
        cache.grid = snapshot.grid;
        // Directed lane field (corridor maps only; inert on open maps). When
        // enabled the goal heuristic becomes lane-weighted so whole routes
        // follow one-way corridors -- the dp_fork mechanism that dominates the
        // dense-map gap (project_rovnou_gap_rootcause).
        int lane_biased = 0;
        cache.lanes_on = config.enable_lanes;
        if (config.enable_lanes) {
            lane_biased = cache.lanes.build(cache.grid, config.lanes_penalty);
            cache.heur = std::make_unique<rovnou::GoalHeuristic>(cache.grid,
                                                                 &cache.lanes);
        } else {
            cache.heur = std::make_unique<rovnou::GoalHeuristic>(cache.grid);
        }
        // Hierarchical portal backend: serves `distance()` when no fine-field
        // mode is active, replacing the per-goal FULL-MAP field (3.73 MiB/goal
        // on orz900d = the 20 GB eval OOM) with an O(portals) one. Lane-weighted
        // and congestion-field modes still use the fine field, so it is only
        // attached when lanes are off.
        cache.portal_on = config.enable_portal;
        cache.portal_tile = config.portal_tile;
        cache.portals.reset();
        cache.portal_heur.reset();
        if (config.enable_portal && !config.enable_lanes) {
            cache.portal_regions = rovnou::PortalGraph::tile_partition(
                cache.grid, config.portal_tile);
            cache.portals = std::make_unique<rovnou::PortalGraph>();
            cache.portals->build(cache.grid, cache.portal_regions);
            cache.portal_heur = std::make_unique<rovnou::PortalHeuristic>(
                cache.grid, *cache.portals);
            cache.portal_load.build(*cache.portals);
            cache.portal_price_calls = 0;
            cache.portal_heur->begin_cycle(nullptr);
            cache.heur->set_portal_backend(cache.portal_heur.get());
            std::cerr << "[ROVNOU] portal tile=" << config.portal_tile
                      << " regions=" << cache.portal_regions.R
                      << " portals=" << cache.portals->portal_count()
                      << " static_kib=" << (cache.portals->bytes() / 1024)
                      << std::endl;
        }
        // Bound the per-goal distance-field cache (3.73 MiB/goal on orz900d).
        cache.heur->set_cache_budget_bytes(
            static_cast<std::size_t>(std::max(0, config.goal_cache_mb)) * 1024u *
            1024u);
        cache.signature = signature;
        cache.num_agents = config.num_agents;
        cache.oracle_threads = config.oracle_threads;
        cache.data_ready = true;
        std::cerr << "[ROVNOU] static ready cells=" << snapshot.grid.cells()
                  << " agents=" << config.num_agents
                  << " lanes=" << (config.enable_lanes ? 1 : 0)
                  << " lane_biased=" << lane_biased
                  << " lane_pen=" << config.lanes_penalty << std::endl;
    }
    return cache.data;
}

Action to_action(rovnou::ActionKind kind) {
    switch (kind) {
        case rovnou::ActionKind::kForward: return Action::FW;
        case rovnou::ActionKind::kRotateClockwise: return Action::CR;
        case rovnou::ActionKind::kRotateCounterClockwise: return Action::CCR;
        case rovnou::ActionKind::kWait: return Action::W;
    }
    return Action::W;
}

std::vector<std::vector<Action>> rovnou_actions_from_live(
    const SharedEnvironment* env,
    const rovnou::RovnouLiveOutput& live,
    int num_steps) {
    const int agents = env == nullptr ? 0 : env->num_of_agents;
    const int steps = std::max(1, num_steps);
    std::vector<std::vector<Action>> actions(static_cast<size_t>(agents));
    for (int agent = 0; agent < agents; ++agent) {
        std::vector<Action> row(static_cast<size_t>(steps), Action::W);
        if (agent < static_cast<int>(live.actions.size())) {
            const std::vector<rovnou::ActionKind>& a =
                live.actions[static_cast<size_t>(agent)];
            for (int s = 0; s < steps && s < static_cast<int>(a.size()); ++s) {
                row[static_cast<size_t>(s)] = to_action(a[static_cast<size_t>(s)]);
            }
        }
        actions[static_cast<size_t>(agent)] = row;
    }
    return actions;
}

// Peak-seeking K* cap controller (mid layer). Overlays the persisted admit mask
// onto the fresh snapshot fleet, accumulates the errand-completion signal, and
// every kstar_period plan calls hill-climbs the active-count cap toward the
// throughput peak, parking the lowest-productivity (farthest-from-goal) agents.
// Returns the fleet with the current cap applied (parked agents wait in place).
rovnou::FleetState apply_kstar_controller(RovnouRootCache& cache,
                                          const rovnou::EpisodeConfig& config,
                                          rovnou::FleetState fleet) {
    const int n = static_cast<int>(fleet.loc.size());
    if (n <= 0) return fleet;
    if (!cache.kstar_ready || cache.kstar_n != n) {
        cache.kstar_state = rovnou::KStarState{};
        cache.kstar_state.target_active = n;  // start with everyone active
        cache.admit_persist.assign(static_cast<size_t>(n),
                                   rovnou::AdmitState::kActive);
        cache.prev_goal = fleet.goal_cell;
        cache.completions_accum = 0;
        cache.control_calls = 0;
        cache.kstar_ready = true;
        cache.kstar_n = n;
    }
    // Overlay the persisted admit mask (the fresh snapshot is all-active).
    for (int a = 0; a < n; ++a) {
        fleet.admit_state[static_cast<size_t>(a)] =
            cache.admit_persist[static_cast<size_t>(a)];
    }
    // Errand completions: an active agent whose goal changed since last call
    // finished (or was reassigned off) its previous errand.
    for (int a = 0; a < n; ++a) {
        const size_t ai = static_cast<size_t>(a);
        if (fleet.admit_state[ai] == rovnou::AdmitState::kActive &&
            a < static_cast<int>(cache.prev_goal.size()) &&
            fleet.goal_cell[ai] != cache.prev_goal[ai]) {
            ++cache.completions_accum;
        }
    }
    cache.prev_goal = fleet.goal_cell;

    if (++cache.control_calls < config.kstar_period) {
        return fleet;  // hold the current cap between control decisions
    }

    rovnou::KStarTuning tuning;
    tuning.step =
        config.kstar_step > 0 ? config.kstar_step : std::max(1, n / 20);
    tuning.dead_band = static_cast<float>(config.kstar_deadband);
    tuning.k_total = n;
    tuning.k_min = config.kstar_min > 0 ? config.kstar_min : std::max(1, n / 4);
    const float rate = static_cast<float>(cache.completions_accum);
    cache.kstar_state =
        rovnou::KStarController::decide(cache.kstar_state, rate, tuning);

    std::vector<float> prod(static_cast<size_t>(n), 0.0F);
    for (int a = 0; a < n; ++a) {
        const size_t ai = static_cast<size_t>(a);
        prod[ai] = -static_cast<float>(cache.heur->distance(
            fleet.loc[ai], fleet.goal_cell[ai]));
    }
    const rovnou::KStarDecision decision = rovnou::KStarController::apply(
        cache.kstar_state, fleet, prod, rovnou::SupplyLedger{});
    fleet.admit_state = decision.fleet.admit_state;
    cache.admit_persist = decision.fleet.admit_state;
    cache.completions_accum = 0;
    cache.control_calls = 0;
    return fleet;
}

// M0.5 Capacity Audit: sample the fleet each call, emit the ledger periodically.
// Diagnostic only -- reads the fleet, never changes actions.
void run_capacity_audit(RovnouRootCache& cache, const rovnou::FleetState& fleet) {
    const int n = static_cast<int>(fleet.loc.size());
    if (n <= 0) return;
    if (!cache.audit_ready) {
        cache.audit.build_chokes(cache.grid);
        cache.audit_prev_loc = fleet.loc;
        cache.audit_ready = true;
        cache.audit_calls = 0;
    }
    std::vector<char> active(static_cast<size_t>(n), 1);
    for (int a = 0; a < n; ++a) {
        active[static_cast<size_t>(a)] =
            fleet.admit_state[static_cast<size_t>(a)] ==
                    rovnou::AdmitState::kActive
                ? static_cast<char>(1)
                : static_cast<char>(0);
    }
    cache.audit.observe(cache.grid, cache.audit_prev_loc, fleet.loc,
                        fleet.goal_cell, active);
    cache.audit_prev_loc = fleet.loc;
    ++cache.audit_calls;
    if (cache.audit_calls % 25 == 0 || cache.audit_calls == 8) {
        std::cerr << cache.audit.summary_line() << std::endl;
    }
}

// Put the heuristic into congestion (op_flow) mode for this plan cycle. The
// field is recomputed every flow_period calls (amortised on large maps where a
// per-call full recompute times out); between rebuilds the cached congestion
// fields are reused, so only newly-appeared goals pay a Dijkstra.
void setup_flow_cycle(RovnouRootCache& cache,
                      const rovnou::EpisodeConfig& config,
                      const rovnou::FleetState& fleet) {
    const int n = static_cast<int>(fleet.loc.size());
    std::vector<char> active(static_cast<size_t>(n), 1);
    for (int a = 0; a < n; ++a) {
        active[static_cast<size_t>(a)] =
            fleet.admit_state[static_cast<size_t>(a)] ==
                    rovnou::AdmitState::kActive
                ? static_cast<char>(1)
                : static_cast<char>(0);
    }
    const int period = std::max(1, config.flow_period);
    const bool rebuild = (cache.flow_recompute_calls % period == 0);
    cache.flow_rebuilt_last = rebuild;
    cache.flow_period_last = period;
    cache.heur->end_cycle();  // base (lane) distance for building the flow
    if (rebuild) {
        // The tally reads a base distance per neighbour. A goal seen for the
        // first time would otherwise pay a full Dijkstra inline, single
        // threaded, inside the agent loop -- one of the two ways warehouse ran
        // out of budget. Build them up front, in the fork-join burst.
        cache.flow_base_prewarm = rovnou::GoalHeuristic::PrewarmStats{};
        if (config.flow_threads > 1) {
            cache.flow_base_prewarm = cache.heur->prewarm_targets(
                fleet.goal_cell, active, config.flow_threads,
                /*oriented=*/false);
        }
        cache.flow_field = rovnou::FlowPricer::build_batched(
            cache.grid, *cache.heur, fleet.loc, fleet.goal_cell, active,
            config.flow_lambda, config.flow_batch);
    }
    cache.heur->begin_cycle(&cache.flow_field, config.flow_lambda, rebuild);
    ++cache.flow_recompute_calls;
}

// Put the heuristic into coarse-region congestion mode for this plan cycle. The
// tile region graph is built once; each call folds the fleet's motion
// (prev->cur) into region occupancy + directed-flow EWMAs, then the heuristic
// adds the region congestion EXCESS to the fine base distance. Cheap per call
// (region-graph Dijkstra), so it stays in budget on the large open maps where
// the full-field flow Dijkstra times out.
void setup_region_cycle(RovnouRootCache& cache,
                        const rovnou::EpisodeConfig& config,
                        const rovnou::FleetState& fleet) {
    const int n = static_cast<int>(fleet.loc.size());
    if (!cache.region_ready) {
        cache.region_price.build(cache.grid, config.region_tile);
        cache.region_prev_loc = fleet.loc;
        cache.region_ready = true;
        cache.region_calls = 0;
    }
    std::vector<char> active(static_cast<size_t>(n), 1);
    for (int a = 0; a < n; ++a) {
        active[static_cast<size_t>(a)] =
            fleet.admit_state[static_cast<size_t>(a)] ==
                    rovnou::AdmitState::kActive
                ? static_cast<char>(1)
                : static_cast<char>(0);
    }
    cache.region_price.observe(cache.region_prev_loc, fleet.loc, active,
                               config.region_alpha);
    cache.region_prev_loc = fleet.loc;
    cache.region_price.begin_cycle();  // clear the per-cycle potential cache
    cache.heur->set_region_price(&cache.region_price, config.region_lambda,
                                 config.region_contra);
    ++cache.region_calls;
}

// Fold this cycle's fleet positions into the per-portal occupancy EWMA and, every
// `period` calls, requantise the crossing surcharge. The price enters the portal
// graph as an EDGE COST, so `h` stays the exact distance of a real graph:
// raising a portal's price moves the argmin route (REROUTE) and can never create
// a local minimum (BRAKE). Rebuilding the per-goal Dijkstra is the whole cost of
// pricing, so the cache is only dropped when the price vector actually changed.
void setup_portal_price_cycle(RovnouRootCache& cache,
                              const rovnou::EpisodeConfig& config,
                              const rovnou::FleetState& fleet) {
    rovnou::PortalPriceConfig pc;
    pc.enabled = true;
    pc.lambda = config.portal_price_lambda;
    pc.price_max = config.portal_price_max;
    pc.period = config.portal_price_period;
    pc.alpha_pct = config.portal_price_alpha;

    cache.portal_load.observe(fleet.loc);
    const int period = std::max(1, config.portal_price_period);
    if (cache.portal_price_calls % period == 0) {
        if (cache.portal_load.recompute_price(pc)) {
            cache.portal_heur->begin_cycle(&cache.portal_load.price());
        }
    }
    ++cache.portal_price_calls;
}

// Mid layer supply burst. `required` = active agents (the demand); `processed`
// = those whose guide search finished inside its node budget. Their ratio is
// the plan's binding-constraint KPI: M2 must reach >=90% at N=2500 where the
// incumbent measures 8-55%. An unbounded search would report 1.0 and measure
// nothing, so the budget is the instrument.
void run_guide_supply(RovnouRootCache& cache,
                      const rovnou::EpisodeConfig& config,
                      const rovnou::FleetState& fleet) {
    if (!cache.guide_ready) {
        cache.guide_pool = rovnou::GuidePathPool::make(fleet.loc.size());
        cache.guide_ready = true;
    }
    const long long budget =
        config.guide_budget > 0 ? config.guide_budget : (1LL << 60);
    const rovnou::GuideSupplyResult supplied = rovnou::GuideSupply::assign_bounded(
        cache.grid, fleet, cache.guide_pool, cache.guide_ledger,
        config.burst_threads, budget);
    cache.guide_pool = supplied.pool;
    cache.guide_ledger = supplied.ledger;
    cache.guide_expansions += supplied.expansions;
}

// Guide supply WITH COMMITMENT. Ask the cursor who still rides a usable guide,
// and search only for the rest. Everyone else keeps the route they are already
// following, which is the whole point: an unweighted BFS has many equal-cost
// shortest paths, so re-searching every call re-picks a different one and the
// routes smear (measured: required=399 processed=399 on every call, with
// fb_stale=0 deviation=0 -- the staleness machinery could never fire).
void run_guide_supply_committed(RovnouRootCache& cache,
                                const rovnou::EpisodeConfig& config,
                                const rovnou::FleetState& fleet) {
    if (!cache.guide_ready) {
        cache.guide_pool = rovnou::GuidePathPool::make(fleet.loc.size());
        cache.guide_ready = true;
    }
    // Cursor MAINTENANCE first: advance every agent along the guide it already
    // follows and classify who lost theirs. This chooses no routing target, so
    // with `guide_follow` off the plan stays byte-identical.
    const rovnou::GuideObservation obs = rovnou::GuideCursor::observe(
        cache.grid, fleet, cache.guide_pool, config.guide_window);
    cache.guide_pool = obs.pool;

    const long long budget =
        config.guide_budget > 0 ? config.guide_budget : (1LL << 60);
    const rovnou::GuideSupplyResult supplied = rovnou::GuideSupply::assign_bounded(
        cache.grid, fleet, cache.guide_pool, cache.guide_ledger,
        config.burst_threads, budget, &obs.needs);
    cache.guide_pool = supplied.pool;
    cache.guide_ledger = supplied.ledger;
    cache.guide_expansions += supplied.expansions;
    cache.guide_reused = obs.reasons.reused;

    // The reasons PARTITION the demand: reused + missing + stale + deviation
    // == active. Without the breakdown, the next time commitment silently stops
    // working we would be guessing again (it already did: `run_guide_supply`
    // re-searched all 399 agents every call and reset the cursor, so
    // fb_stale and deviation were structurally pinned at 0).
    std::cerr << "[ROVNOU:GUIDE_COMMIT] active=" << obs.reasons.active
              << " reused=" << obs.reasons.reused
              << " required=" << obs.reasons.needs()
              << " processed=" << supplied.ledger.processed
              << " resupply_missing=" << obs.reasons.missing
              << " resupply_stale=" << obs.reasons.stale
              << " resupply_deviation=" << obs.reasons.deviation
              << " cursor_advanced=" << obs.reasons.cursor_advanced
              << " expansions=" << supplied.expansions << std::endl;
}

bool run_rovnou_branch(int limit,
                       Plan& plan,
                       SharedEnvironment* env,
                       int min_plan_steps) {
    if (env == nullptr || env->num_of_agents <= 0) return false;
    const rovnou::EnvSnapshot snapshot =
        rovnou::EnvSnapshot::from_env_like(*env);
    const rovnou::EpisodeConfig config =
        resolve_rovnou_config_once(snapshot, limit, min_plan_steps, env);
    if (!config.enabled || config.mode == rovnou::EpisodeMode::kNull) {
        return false;
    }

    // Build/refresh the persistent static bundle (oracle) + grid + goal
    // heuristic for this map signature.
    static_data_for(snapshot, config);
    RovnouRootCache& cache = rovnou_cache();
    const rovnou::RovnouRuntime runtime(config);

    if (config.mode == rovnou::EpisodeMode::kLive) {
        rovnou::FleetState fleet = snapshot.fleet;
        // X-1b: ONE meter for the whole plan call. It must be installed before
        // the flow tally, whose base-field builds are real work; metering only
        // the PIBT phase is how the budget went blind in the first place.
        rovnou::WorkMeter meter = rovnou::RovnouRuntime::make_work_meter(
            config, env->num_of_agents);
        if (config.enable_deadline) cache.heur->set_work_meter(&meter);
        if (config.enable_audit) {
            run_capacity_audit(cache, fleet);  // diagnostic, pre-control
        }
        if (config.enable_mid) {
            fleet = apply_kstar_controller(cache, config, std::move(fleet));
        }
        // Mid layer: budgeted guide-path supply, run as an agent fork-join
        // burst. MEASUREMENT ONLY -- the live route never reads the pool, so
        // this cannot change an action; it only exposes the plan's binding
        // constraint (supply_processed / supply_required).
        if (config.enable_guide && !config.guide_commit)
            run_guide_supply(cache, config, fleet);
        else if (config.enable_guide)
            run_guide_supply_committed(cache, config, fleet);
        const bool flow_on = config.enable_flow && config.flow_lambda > 0;
        if (flow_on) setup_flow_cycle(cache, config, fleet);
        const bool region_on = config.enable_region;
        if (region_on) setup_region_cycle(cache, config, fleet);
        const bool portal_price_on = config.enable_portal &&
                                     config.portal_price &&
                                     cache.portal_heur != nullptr;
        if (portal_price_on) setup_portal_price_cycle(cache, config, fleet);
        // Guide CONSUMPTION: turn each supplied guide into the near waypoint
        // PIBT chases. Missing / stale / deviated guides fall back to the raw
        // goal, so an unsupplied agent routes exactly as it does today.
        std::vector<rovnou::Cell> waypoint;
        const bool follow_on = config.enable_guide && config.guide_follow;
        if (follow_on) {
            rovnou::GuideTargets targets = rovnou::GuideCursor::resolve(
                cache.grid, fleet, cache.guide_pool, config.guide_lookahead,
                config.guide_window);
            cache.guide_pool = targets.pool;  // cursors advanced
            cache.guide_stats = targets.stats;
            waypoint = std::move(targets.waypoint);
        }
        const rovnou::RovnouLiveOutput live = runtime.live_plan(
            cache.grid, *cache.heur, fleet, min_plan_steps,
            follow_on ? &waypoint : nullptr, &meter);
        if (flow_on) cache.heur->end_cycle();
        if (flow_on) {
            const rovnou::GoalHeuristic::CacheStats flow_gc =
                cache.heur->cache_stats();
            std::cerr << "[ROVNOU:FLOW] lambda=" << config.flow_lambda
                      << " period=" << cache.flow_period_last
                      << " batch=" << config.flow_batch
                      << " rebuild=" << (cache.flow_rebuilt_last ? 1 : 0)
                      << " threads=" << config.flow_threads
                      << " base_prewarm_built="
                      << cache.flow_base_prewarm.built
                      << " base_prewarm_cached="
                      << cache.flow_base_prewarm.cached
                      << " prewarm_requested="
                      << live.flow_prewarm_requested
                      << " prewarm_unique=" << live.flow_prewarm_unique
                      << " prewarm_built=" << live.flow_prewarm_built
                      << " prewarm_cached=" << live.flow_prewarm_cached
                      << " cache_entries=" << flow_gc.entries
                      << std::endl;
        }
        if (region_on) {
            cache.heur->clear_region_price();
            const rovnou::RegionPrice::Stats rs = cache.region_price.stats();
            std::cerr << "[ROVNOU:REGION] regions=" << rs.regions
                      << " live=" << rs.live_regions
                      << " hot=" << rs.hot_regions
                      << " max_occ=" << rs.max_occ
                      << " max_density=" << rs.max_density
                      << " total_flow=" << rs.total_flow
                      << " decisions=" << live.price_decisions
                      << " changed=" << live.price_changed_action
                      << " to_wait=" << live.price_changed_to_wait
                      << " calls=" << cache.region_calls << std::endl;
        }
        if (portal_price_on) {
            std::cerr << "[ROVNOU:PPRICE] lambda=" << config.portal_price_lambda
                      << " max=" << config.portal_price_max
                      << " period=" << config.portal_price_period
                      << " nonzero=" << cache.portal_load.nonzero_count()
                      << " of=" << cache.portal_load.portal_count()
                      << " price_p50=" << cache.portal_load.price_percentile(50)
                      << " price_p95=" << cache.portal_load.price_percentile(95)
                      << " occ_p95_pm=" << cache.portal_load.occupancy_p95_permille()
                      << " goal_builds=" << cache.portal_heur->goal_builds()
                      << " dijkstra_us_p50="
                      << cache.portal_heur->build_us_percentile(50)
                      << " dijkstra_us_p95="
                      << cache.portal_heur->build_us_percentile(95)
                      << " calls=" << cache.portal_price_calls << std::endl;
        }
        if (config.enable_heat) {
            if (!cache.heat_ready) {
                cache.heat.build(cache.grid);
                cache.heat_prev_loc = fleet.loc;
                cache.heat_ready = true;
            }
            std::vector<char> heat_active(fleet.loc.size(), 1);
            for (std::size_t a = 0; a < fleet.loc.size(); ++a)
                heat_active[a] = fleet.admit_state[a] ==
                                         rovnou::AdmitState::kActive
                                     ? 1
                                     : 0;
            cache.heat.observe(cache.heat_prev_loc, fleet.loc, heat_active,
                               &live.actions, &live.step0_demoted_mask);
            cache.heat_prev_loc = fleet.loc;
            const rovnou::HeatStats hs = cache.heat.stats(5);
            std::cerr << "[ROVNOU:HEAT] region=" << cache.heat.region().r0 << ","
                      << cache.heat.region().c0 << ".."
                      << cache.heat.region().r1 << "," << cache.heat.region().c1
                      << " free=" << hs.free_cells
                      << " occ=" << hs.occupancy
                      << " density=" << hs.density
                      << " inflow=" << hs.inflow << " outflow=" << hs.outflow
                      << " in_tot=" << hs.inflow_total
                      << " out_tot=" << hs.outflow_total
                      << " frozen_in=" << hs.frozen_inside
                      << " fwd_in=" << hs.forward_inside
                      << " demoted_in=" << hs.demoted_inside;
            std::cerr << " hot=";
            for (std::size_t i = 0; i < hs.top_cells.size(); ++i) {
                if (i) std::cerr << ";";
                std::cerr << (hs.top_cells[i].first / cache.grid.cols) << ","
                          << (hs.top_cells[i].first % cache.grid.cols) << ":"
                          << hs.top_cells[i].second;
            }
            std::cerr << std::endl;
        }
        const rovnou::GoalHeuristic::CacheStats gc = cache.heur->cache_stats();
        if (config.enable_deadline) {
            std::cerr << "[ROVNOU:DEADLINE] budget_ms="
                      << live.deadline_budget_ms
                      << " units_per_ms=" << config.deadline_units_per_ms
                      << " pibt_reserve=" << live.deadline_base_work
                      << " pibt_used=" << live.work
                      << " field_budget=" << live.deadline_field_budget
                      << " field_units=" << live.deadline_field_units
                      << " field_builds=" << live.deadline_field_builds
                      << " degraded_goals=" << live.deadline_degraded_goals
                      << " ori_degraded=" << live.ori_degraded
                      << " prewarm_degraded=" << live.flow_prewarm_degraded
                      << " deadline_cut=" << live.deadline_cut
                      << " deadline_fires=" << live.deadline_fires
                      << " failed_roots=" << live.failed_roots
                      << " active=" << live.active << std::endl;
        }
        std::cerr << "[ROVNOU] mode=live active=" << live.active
                  << " target=" << cache.kstar_state.target_active
                  << " moved=" << live.moved
                  << " planned=" << live.planned_moves
                  << " frozen=" << live.frozen_agents
                  << " rot_osc=" << live.rotate_oscillation
                  << " movers=" << live.step0_movers
                  << " head_movers=" << live.step0_head_movers
                  << " pibt_wants=" << live.step0_pibt_wants
                  << " movers_pre=" << live.step0_movers_pre
                  << " demoted=" << live.step0_demoted
                  << " failed_roots=" << live.failed_roots
                  << " work=" << live.work
                  << " deadline_cut=" << live.deadline_cut
                  << " deadline_fires=" << live.deadline_fires
                  << " goals=" << cache.heur->cached_goals()
                  << " ori_goals=" << cache.heur->cached_oriented_goals()
                  << " ori_degraded=" << live.ori_degraded
                  << " gcache_mb=" << (gc.bytes >> 20)
                  << " gcache_evict=" << gc.evict
                  << " mid=" << (config.enable_mid ? 1 : 0)
                  << " ori_h=" << (config.enable_ori_h ? 1 : 0)
                  << " deadline=" << (config.enable_deadline ? 1 : 0)
                  << " steps=" << std::max(1, min_plan_steps) << std::endl;
        // Structured, parseable per-window counters (telemetry T-1). Canonical
        // names; layers not yet wired report 0 until they populate them.
        const int parked = env->num_of_agents - live.active;
        const rovnou::CounterRegistry ctr =
            rovnou::CounterRegistry{}
                .increment("active", live.active)
                .increment("parked", parked > 0 ? parked : 0)
                .increment("moved", live.moved)
                .increment("pibt_failed_roots", live.failed_roots)
                .increment("pibt_work", live.work)
                .increment("ori_h", config.enable_ori_h ? 1 : 0)
                .increment("deadline_on", config.enable_deadline ? 1 : 0)
                .increment("deadline_cut", live.deadline_cut)
                .increment("deadline_fires", live.deadline_fires)
                .increment("deadline_work_limit", live.deadline_work_limit)
                .increment("deadline_base_work", live.deadline_base_work)
                .increment("deadline_field_budget", live.deadline_field_budget)
                .increment("deadline_field_units", live.deadline_field_units)
                .increment("deadline_field_builds", live.deadline_field_builds)
                .increment("deadline_degraded_goals",
                           live.deadline_degraded_goals)
                .increment("ori_degraded", live.ori_degraded)
                .increment("flow_on", flow_on ? 1 : 0)
                .increment("flow_rebuild",
                           flow_on && cache.flow_rebuilt_last ? 1 : 0)
                .increment("flow_threads", flow_on ? config.flow_threads : 0)
                .increment("flow_batch", flow_on ? config.flow_batch : 0)
                .increment("flow_base_prewarm_built",
                           flow_on ? cache.flow_base_prewarm.built : 0)
                .increment("flow_prewarm_built", live.flow_prewarm_built)
                .increment("flow_prewarm_unique", live.flow_prewarm_unique)
                .increment("portal_on", config.enable_portal ? 1 : 0)
                .increment("portal_price_on", portal_price_on ? 1 : 0)
                .increment("portal_price_nonzero",
                           portal_price_on ? cache.portal_load.nonzero_count()
                                           : 0)
                .increment("portal_occ_p95_pm",
                           portal_price_on
                               ? cache.portal_load.occupancy_p95_permille()
                               : 0)
                .increment("kstar_target", cache.kstar_state.target_active)
                .increment("kstar_completions", cache.completions_accum)
                .increment("supply_required",
                           static_cast<std::int64_t>(cache.guide_ledger.required))
                .increment("supply_processed",
                           static_cast<std::int64_t>(cache.guide_ledger.processed))
                .increment("empty_queue",
                           static_cast<std::int64_t>(cache.guide_ledger.required -
                                                     cache.guide_ledger.processed))
                .increment("guide_consumed",
                           static_cast<std::int64_t>(cache.guide_stats.consumed))
                .increment("guide_fallback_missing",
                           static_cast<std::int64_t>(cache.guide_stats.fallback_missing))
                .increment("guide_fallback_stale",
                           static_cast<std::int64_t>(cache.guide_stats.fallback_stale))
                .increment("guide_deviation",
                           static_cast<std::int64_t>(cache.guide_stats.deviation))
                .increment("guide_cursor_advanced",
                           static_cast<std::int64_t>(cache.guide_stats.cursor_advanced))
                .increment("goal_cache_mb",
                           static_cast<std::int64_t>(gc.bytes >> 20))
                .increment("goal_cache_hit",
                           static_cast<std::int64_t>(gc.hit))
                .increment("goal_cache_miss",
                           static_cast<std::int64_t>(gc.miss))
                .increment("goal_cache_evict",
                           static_cast<std::int64_t>(gc.evict))
                .increment("region_on", region_on ? 1 : 0)
                .increment("region_hot",
                           region_on ? cache.region_price.stats().hot_regions : 0)
                .increment("goals_cached",
                           static_cast<std::int64_t>(cache.heur->cached_goals()));
        if (follow_on) {
            const rovnou::GuideTargets::Stats& gs = cache.guide_stats;
            const int denom = gs.consumed + gs.fallback_missing +
                              gs.fallback_stale + gs.deviation;
            std::cerr << "[ROVNOU:FOLLOW] supplied=" << gs.supplied
                      << " consumed=" << gs.consumed
                      << " fb_missing=" << gs.fallback_missing
                      << " fb_stale=" << gs.fallback_stale
                      << " deviation=" << gs.deviation
                      << " cursor_advanced=" << gs.cursor_advanced
                      << " raw_goal_fallback_rate="
                      << (denom > 0 ? static_cast<double>(denom - gs.consumed) /
                                          static_cast<double>(denom)
                                    : 0.0)
                      << " waypoint_dist_mean="
                      << (gs.consumed > 0
                              ? static_cast<double>(gs.waypoint_dist_sum) /
                                    static_cast<double>(gs.consumed)
                              : 0.0)
                      << " lookahead=" << config.guide_lookahead << std::endl;
        }
        if (config.enable_guide) {
            const rovnou::SupplyLedger& sl = cache.guide_ledger;
            std::cerr << "[ROVNOU:SUPPLY] required=" << sl.required
                      << " processed=" << sl.processed
                      << " ratio=" << sl.supply_ratio()
                      << " empty_queue=" << (sl.required - sl.processed)
                      << " expansions=" << cache.guide_expansions
                      << " threads=" << config.burst_threads
                      << " budget=" << config.guide_budget
                      << " reused=" << cache.guide_reused
                      << " commit=" << (config.guide_commit ? 1 : 0)
                      << std::endl;
        }
        std::cerr << ctr.to_json_line("[ROVNOU:CTR]") << std::endl;
        plan.actions = rovnou_actions_from_live(env, live, min_plan_steps);
        if (std::getenv("LORR_ROVNOU_DEBUG_STEP0") != nullptr) {
            int f = 0, w = 0, r = 0, c = 0;
            for (const std::vector<Action>& row : plan.actions) {
                if (row.empty()) continue;
                switch (row[0]) {
                    case Action::FW: ++f; break;
                    case Action::CR: ++r; break;
                    case Action::CCR: ++c; break;
                    default: ++w; break;
                }
            }
            std::cerr << "[STEP0] F=" << f << " W=" << w << " CR=" << r
                      << " CCR=" << c << " steps=" << min_plan_steps
                      << " rows=" << plan.actions.size() << std::endl;
        }
        return true;
    }

    // shadow / other diagnostic modes: compute + log, but let the incumbent
    // produce the committed actions (byte-identical output path).
    const rovnou::RovnouPlanOutput output =
        runtime.shadow_plan_with_static(cache.data, snapshot.fleet);
    std::cerr << "[ROVNOU] mode=shadow required=" << output.ledger.required
              << " processed=" << output.ledger.processed
              << " admitted=" << output.counters.value("admitted_actions")
              << std::endl;
    return false;
}
}  // namespace

void MAPFPlanner::initialize(int preprocess_time_limit)
{
    if (atlas::integration::controller_is_atlas()) {
        atlas::integration::controller_initialize(env, preprocess_time_limit);
        return;
    }
    int limit = preprocess_time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    if (use_fork_planner()) {
        DPFork::initialize(limit, env);
    } else {
        DefaultPlanner::initialize(limit, env);
    }
    return;
}

void MAPFPlanner::plan(int time_limit, Plan & plan)
{
    if (atlas::integration::controller_is_atlas()) {
        atlas::integration::controller_plan(env, time_limit, plan);
        return;
    }
    int limit = time_limit - std::chrono::duration_cast<milliseconds>(std::chrono::steady_clock::now() - env->plan_start_time).count() - DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;

    int min_plan_steps = (int)(env->min_planner_communication_time/(env->action_time*env->max_counter)) + 1;
    // Emit-depth override (LORR_NUM_STEPS, diagnostic, default = the formula).
    // The formula commits ~4 steps, leaving agents idle the tail of each ~10-tick
    // plan cycle (empty-queue plan-supply starvation, measured 17.2% of agent-ticks
    // on rand-A). Deeper commits buffer the executor; whether that HELPS is
    // REGIME-dependent -- deep plans go stale on DENSE maps (iron/warehouse), but
    // rand-A congestion is only ~6% so the world changes slowly. This knob MEASURES
    // the empty-queue lever per-map instead of extrapolating a dense-map result.
    // Unset => byte-identical to the shipped formula.
    if (const char* p = std::getenv("LORR_NUM_STEPS")) {
        int v = std::atoi(p);
        if (v > 0) min_plan_steps = v;
    }
    // Same instrument on the incumbent lane, so "does dp_fork avoid the centre?"
    // is answerable instead of assumed. Positions only -- no plan internals.
    if (std::getenv("LORR_ROVNOU_HEAT") != nullptr &&
        std::getenv("LORR_ROVNOU") == nullptr) {
        static rovnou::HeatMap dp_heat;
        static std::vector<rovnou::Cell> dp_prev;
        static rovnou::Grid dp_grid;
        static bool dp_ready = false;
        std::vector<rovnou::Cell> loc(static_cast<std::size_t>(env->num_of_agents));
        for (int a = 0; a < env->num_of_agents; ++a)
            loc[static_cast<std::size_t>(a)] = env->curr_states[a].location;
        if (!dp_ready) {
            dp_grid = rovnou::EnvSnapshot::from_env_like(*env).grid;
            dp_heat.build(dp_grid);
            dp_prev = loc;
            dp_ready = true;
        }
        const std::vector<char> act(loc.size(), 1);
        dp_heat.observe(dp_prev, loc, act, nullptr, nullptr);
        dp_prev = loc;
        const rovnou::HeatStats hs = dp_heat.stats(0);
        std::cerr << "[DPFORK:HEAT] free=" << hs.free_cells
                  << " occ=" << hs.occupancy << " density=" << hs.density
                  << " inflow=" << hs.inflow << " outflow=" << hs.outflow
                  << " in_tot=" << hs.inflow_total
                  << " out_tot=" << hs.outflow_total << std::endl;
    }
    if (run_rovnou_branch(limit, plan, env, min_plan_steps)) {
        return;
    }
    if (use_fork_planner()) {
        DPFork::plan(limit, plan.actions, env, min_plan_steps);
    } else {
        DefaultPlanner::plan(limit, plan.actions, env, min_plan_steps);
    }
    return;
}

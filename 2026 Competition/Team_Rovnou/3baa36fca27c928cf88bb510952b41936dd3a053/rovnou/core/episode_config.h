#pragma once
// Frozen episode config. This is the only rovnou production header allowed to
// read environment variables; all hot paths receive an already-resolved value.
#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <string>

#include "types.h"

namespace rovnou {

enum class EpisodeMode : std::int8_t {
    kNull,
    kShadow,
    kLive,
};

struct TraceConfig {
    AgentSet agents;
    TickRange ticks;
    std::string out_path;
    int max_mb = 1024;
};

struct EpisodeConfigInput {
    MapSignature map_sig;
    int num_agents = 0;
    int plan_budget_ms = 1000;
    int ticks_per_plan = 1;
    int action_dmax = 3;
    std::uint64_t base_seed = 1;
};

struct EpisodeConfig {
    MapSignature map_sig;
    int num_agents = 0;
    std::uint64_t base_seed = 1;

    int plan_budget_ms = 1000;
    int ticks_per_plan = 1;
    int action_dmax = 3;

    int kstar_init = 0;
    int push_bound = 4000;
    int staged_depth_max = 3;
    float admit_step_max = 0.10F;
    float evict_trigger = 0.50F;
    bool enable_window_layer = false;
    bool use_open_map_partition = false;
    int burst_threads = 1;

    bool enabled = false;
    // Whether LORR_ROVNOU was explicitly present. Without this the caller
    // cannot tell "the env said off" from "the env said nothing", and the
    // per-map ship pin (static/ship_pin.h) could not be overridden in both
    // directions.
    bool env_set_enabled = false;
    bool enable_slow = false;
    bool enable_mid = false;
    bool enable_fast = false;
    bool enable_exec = false;
    EpisodeMode mode = EpisodeMode::kLive;
    TraceConfig trace;
    std::string record_path;

    long long pibt_work_limit = 4000;
    int oracle_threads = 4;

    // Peak-seeking K* cap controller (mid layer, gated by enable_mid). 0 defaults
    // are resolved against num_agents by the caller (step = K/20, min = K/4).
    int kstar_step = 0;       // agents admitted/evicted per control decision
    int kstar_period = 6;     // plan calls between control decisions
    int kstar_deadband = 2;   // completions delta below which the controller holds
    int kstar_min = 0;        // floor on active count

    // Directed one-way lane field (corridor maps; inert on open maps).
    // Hierarchical portal routing kernel (fast/portal_heuristic.h). Replaces the
    // per-goal FULL-MAP distance field (3.73 MiB/goal on orz900d = the 20 GB eval
    // OOM) with an O(portals) per-goal field. h stays a real graph distance, so it
    // strictly descends and pricing can only reroute, never brake. Default OFF.
    bool enable_portal = false;  // LORR_ROVNOU_PORTAL
    // Tile side. h is EXACT at every tile (one gate per crossing cell), so this
    // trades memory/time only: orz900d per-goal 0.178 MiB @8 (46.5k gates) vs
    // 0.026 MiB @64 (5.5k gates), and the @8 gate-Dijkstra costs ~1% throughput.
    int portal_tile = 64;  // LORR_ROVNOU_PORTAL_TILE
    // Per-portal congestion price. Enters the portal graph as the CROSSING EDGE
    // COST, so h remains a real distance: pricing reroutes, it cannot brake.
    // Requires enable_portal. Default OFF.
    bool portal_price = false;    // LORR_ROVNOU_PORTAL_PRICE
    int portal_price_lambda = 4;  // LORR_ROVNOU_PORTAL_PRICE_LAMBDA
    int portal_price_max = 8;     // LORR_ROVNOU_PORTAL_PRICE_MAX
    int portal_price_period = 8;  // LORR_ROVNOU_PORTAL_PRICE_PERIOD (cycles)
    int portal_price_alpha = 30;  // LORR_ROVNOU_PORTAL_PRICE_ALPHA (pct)
    bool enable_lanes = false;   // LORR_ROVNOU_LANES
    int lanes_penalty = 10;      // against-lane edge cost (2-255)

    // Live op_flow congestion pricing (mechanism-2; open + dense congestion).
    bool enable_flow = false;    // LORR_ROVNOU_FLOW
    int flow_lambda = 4;         // congestion edge cost per counter-flow agent
    int flow_iters = 1;          // Frank-Wolfe re-tally iterations (1 = one pass)
    int flow_period = 1;         // recompute the congestion field every N calls
                                 // (>1 amortises it on large maps)

    // Coarse-region congestion price (the large-open fast-field method: prices
    // congestion on a TILE region graph so it stays in budget where the
    // full-field flow Dijkstra times out). Adds a region-Dijkstra congestion
    // EXCESS potential to the fine base distance.
    bool enable_region = false;   // LORR_ROVNOU_REGION
    int region_tile = 16;         // tile edge in cells
    float region_lambda = 6.0F;   // occupancy price per region-occupancy EWMA
    float region_contra = 8.0F;   // contra-flow price per reverse-flow EWMA
    float region_alpha = 0.3F;    // observation EWMA weight (per plan call)

    // Byte ceiling on GoalHeuristic's per-goal distance-field cache (one field
    // costs grid.cells()*4 B = 3.73 MiB on orz900d, one per DISTINCT goal).
    // 0 == unlimited, and that is the DEFAULT: a cap does not help orz. Its
    // working set really is ~20 GB (measured gcache 20,976 MB at 800 ticks), so
    // a 4096 MB cap evicted 57,625 times and every miss rebuilt a 978,096-cell
    // BFS -- blowing the plan budget and collapsing the run from 314 tasks to 0.
    // Eviction is the wrong axis here; the per-goal FIELD has to go (landmark /
    // tiered oracle, or bounded A*). Kept opt-in for maps where it binds
    // harmlessly and for diagnosis via goal_cache_evict.
    int goal_cache_mb = 0;    // LORR_ROVNOU_GOAL_CACHE_MB

    // Guide-path supply (mid layer). Runs a BUDGETED guide search per active
    // agent as a fork-join burst and reports supply_processed/supply_required --
    // the plan's binding-constraint KPI (M2 gates on >=90% at N=2500; the
    // incumbent measures 8-55% on orz). Measurement only: the live route does
    // not consume the pool yet, so enabling this cannot change a single action.
    bool enable_guide = false;      // LORR_ROVNOU_GUIDE
    long long guide_budget = 20000; // node expansions per agent, 0 = unbounded
    // CONSUMPTION: route PIBT on the guide's near waypoint instead of the
    // distant goal. Requires enable_guide. This is the first knob that lets a
    // guide change an action; OFF is byte-identical to the guideless route.
    // Emit only the moves the framework's SEQUENTIAL executor can actually
    // start. Its TPG begins a chain at a head entering an EMPTY cell and
    // deletes every staged action it cannot execute, so a simultaneous-move
    // cycle (legal in PIBT) is thrown away wholesale. Default OFF.
    bool exec_compatible = true;  // LORR_ROVNOU_EXEC_COMPAT (opt-out)
    // Commit a started turn to its target ORIENTATION until reached. The
    // target cell is otherwise re-sampled every horizon step, so a 3-tick turn
    // is abandoned before it completes and the agent idles. Measured effect is
    // freeze reduction, not oscillation removal (maze idle windows -77%, tasks
    // 147 -> 160). Default OFF pending paired multi-seed.
    // Executor-compatible HORIZON: at each step only a mover whose target cell
    // is EMPTY may go, so a chain advances head-first exactly as the executor's
    // window simulation will run it. Default OFF.
    // A quarter-turn and a forward both cost agentCounter ticks, but `h` priced
    // the turn at a quarter of a cell, so PIBT aimed agents at cells behind
    // them and 22.9% of its decisions died in the facing filter. Default OFF.
    bool turn_cost = false;  // LORR_ROVNOU_TURN_COST
    bool head_only = false;  // LORR_ROVNOU_HEAD_ONLY
    bool rot_commit = false;  // LORR_ROVNOU_ROT_COMMIT
    // Region heat instrument (diagnostic only, no planner state derives from
    // it). planviz shows the fleet funnelled into the middle of random-64-64;
    // exec_compatible refuses unexecutable moves but never reroutes.
    bool enable_heat = false;  // LORR_ROVNOU_HEAT
    // COMMITMENT: supply a guide only to agents that lack one, whose guide was
    // built for a different errand, or that were pushed off it. Without this
    // every active agent is re-searched every call and the cursor resets, so
    // the agent chases a path invented this instant. Default OFF.
    bool guide_commit = false;      // LORR_ROVNOU_GUIDE_COMMIT
    bool guide_follow = false;      // LORR_ROVNOU_GUIDE_FOLLOW
    int guide_lookahead = 8;        // cells ahead of the cursor to chase
    int guide_window = 16;          // how far ahead we re-locate an agent
    bool enable_ori_h = false;      // LORR_ROVNOU_ORI_H
    bool enable_deadline = false;   // LORR_ROVNOU_DEADLINE
    // Conversion rate between the framework's wall-clock plan budget and the
    // planner's work currency (one unit == one distance-field state relaxed).
    // A calibration constant, not a tuning dial: 20k units/ms == 20M
    // relaxations per second, the order of magnitude a binary-heap Dijkstra
    // sustains. It decides which maps the deadline can bind on -- random
    // (3.6k walkable x ~400 goals = 1.4M) never fires; warehouse (70k x ~600 =
    // 42M) does. Overriding it is how the field budget is swept.
    int deadline_units_per_ms = 20000;  // LORR_ROVNOU_DEADLINE_UNITS_PER_MS
    int flow_threads = 1;           // LORR_ROVNOU_FLOW_THREADS
    // Gauss-Seidel batch width for the counter-flow tally (C-1b). 0 == one
    // batch == the historical Jacobi sweep (byte-identical). Small batches let
    // later agents see the congestion earlier ones intend to create, which is
    // what stops a corridor fleet from rerouting onto the same alternative in
    // lockstep.
    int flow_batch = 0;             // LORR_ROVNOU_FLOW_BATCH

    // M0.5 Capacity Audit (diagnostic instrument, behaviour unchanged).
    bool enable_audit = false;   // LORR_ROVNOU_AUDIT

    // Structural dispatch: auto-select flow/lanes from the map's choke density
    // (open->flow, dense->lanes). Explicit LORR_ROVNOU_FLOW/_LANES still win.
    bool enable_dispatch = false;  // LORR_ROVNOU_DISPATCH

    static EpisodeConfig resolve(const EpisodeConfigInput& input) {
        EpisodeConfig config;
        config.map_sig = input.map_sig;
        config.num_agents = input.num_agents;
        config.base_seed = input.base_seed;
        config.plan_budget_ms = input.plan_budget_ms;
        config.ticks_per_plan = input.ticks_per_plan;
        config.action_dmax = input.action_dmax;
        config.kstar_init = input.num_agents;

        const char* rovnou_env = env("LORR_ROVNOU");
        config.env_set_enabled = rovnou_env != nullptr && *rovnou_env != '\0';
        config.enabled = env_bool("LORR_ROVNOU", false);
        config.enable_slow = env_bool("LORR_ROVNOU_SLOW", false);
        config.enable_mid = env_bool("LORR_ROVNOU_MID", false);
        config.enable_fast = env_bool("LORR_ROVNOU_FAST", false);
        config.enable_exec = env_bool("LORR_ROVNOU_EXEC", false);
        config.enable_window_layer = env_bool("LORR_ROVNOU_WINDOW", false);
        config.mode = parse_mode(env("LORR_ROVNOU_MODE"), config.mode);
        config.kstar_init = clamp_int(
            env_ll("LORR_ROVNOU_KSTAR_INIT", config.kstar_init), 0,
            std::max(0, input.num_agents));
        config.push_bound = clamp_int(
            env_ll("LORR_ROVNOU_PUSH_BOUND", config.push_bound), 0, 1 << 30);
        config.staged_depth_max = clamp_int(
            env_ll("LORR_ROVNOU_STAGED_DEPTH", config.staged_depth_max), 1,
            1 << 20);
        config.burst_threads = clamp_int(
            env_ll("LORR_ROVNOU_BURST_THREADS", config.burst_threads), 1, 32);
        config.pibt_work_limit =
            std::max(0LL, env_ll("ROVNOU_PIBT_WORK", config.pibt_work_limit));
        config.oracle_threads = clamp_int(
            env_ll("ROVNOU_ORACLE_THREADS", config.oracle_threads), 1, 256);
        config.kstar_step =
            clamp_int(env_ll("LORR_ROVNOU_KSTAR_STEP", 0), 0, 1 << 20);
        config.kstar_period =
            clamp_int(env_ll("LORR_ROVNOU_KSTAR_PERIOD", 6), 1, 1 << 16);
        config.kstar_deadband =
            clamp_int(env_ll("LORR_ROVNOU_KSTAR_DEADBAND", 2), 0, 1 << 20);
        config.kstar_min =
            clamp_int(env_ll("LORR_ROVNOU_KSTAR_MIN", 0), 0, 1 << 20);
        config.enable_portal = env_bool("LORR_ROVNOU_PORTAL", false);
        config.portal_tile = clamp_int(
            env_ll("LORR_ROVNOU_PORTAL_TILE", config.portal_tile), 2, 128);
        config.portal_price = env_bool("LORR_ROVNOU_PORTAL_PRICE", false);
        config.portal_price_lambda = clamp_int(
            env_ll("LORR_ROVNOU_PORTAL_PRICE_LAMBDA",
                   config.portal_price_lambda), 0, 1000);
        config.portal_price_max = clamp_int(
            env_ll("LORR_ROVNOU_PORTAL_PRICE_MAX", config.portal_price_max), 0,
            1000);
        config.portal_price_period = clamp_int(
            env_ll("LORR_ROVNOU_PORTAL_PRICE_PERIOD",
                   config.portal_price_period), 1, 1000);
        config.portal_price_alpha = clamp_int(
            env_ll("LORR_ROVNOU_PORTAL_PRICE_ALPHA", config.portal_price_alpha),
            1, 100);
        config.enable_lanes = env_bool("LORR_ROVNOU_LANES", false);
        config.lanes_penalty =
            clamp_int(env_ll("LORR_ROVNOU_LANES_PENALTY", 10), 2, 255);
        config.enable_flow = env_bool("LORR_ROVNOU_FLOW", false);
        config.flow_lambda =
            clamp_int(env_ll("LORR_ROVNOU_FLOW_LAMBDA", 4), 0, 1 << 16);
        config.flow_iters =
            clamp_int(env_ll("LORR_ROVNOU_FLOW_ITERS", 1), 1, 8);
        config.flow_period =
            clamp_int(env_ll("LORR_ROVNOU_FLOW_PERIOD", 1), 1, 1 << 16);
        config.enable_region = env_bool("LORR_ROVNOU_REGION", false);
        config.region_tile =
            clamp_int(env_ll("LORR_ROVNOU_REGION_TILE", 16), 2, 1 << 12);
        config.region_lambda =
            env_f("LORR_ROVNOU_REGION_LAMBDA", config.region_lambda);
        config.region_contra =
            env_f("LORR_ROVNOU_REGION_CONTRA", config.region_contra);
        config.region_alpha =
            env_f("LORR_ROVNOU_REGION_ALPHA", config.region_alpha);
        config.goal_cache_mb = clamp_int(
            env_ll("LORR_ROVNOU_GOAL_CACHE_MB", config.goal_cache_mb), 0,
            1 << 20);
        config.enable_guide = env_bool("LORR_ROVNOU_GUIDE", false);
        config.exec_compatible = env_bool("LORR_ROVNOU_EXEC_COMPAT", true);
        config.rot_commit = env_bool("LORR_ROVNOU_ROT_COMMIT", false);
        config.head_only = env_bool("LORR_ROVNOU_HEAD_ONLY", false);
        config.turn_cost = env_bool("LORR_ROVNOU_TURN_COST", false);
        config.enable_heat = env_bool("LORR_ROVNOU_HEAT", false);
        config.guide_commit = env_bool("LORR_ROVNOU_GUIDE_COMMIT", false);
        config.guide_follow = env_bool("LORR_ROVNOU_GUIDE_FOLLOW", false);
        config.guide_lookahead = clamp_int(
            env_ll("LORR_ROVNOU_GUIDE_LOOKAHEAD", config.guide_lookahead), 1, 512);
        config.guide_window = clamp_int(
            env_ll("LORR_ROVNOU_GUIDE_WINDOW", config.guide_window), 1, 512);
        config.enable_ori_h = env_bool("LORR_ROVNOU_ORI_H", false);
        config.enable_deadline = env_bool("LORR_ROVNOU_DEADLINE", false);
        config.deadline_units_per_ms = clamp_int(
            env_ll("LORR_ROVNOU_DEADLINE_UNITS_PER_MS",
                   config.deadline_units_per_ms), 1, 1 << 24);
        config.flow_threads = clamp_int(
            env_ll("LORR_ROVNOU_FLOW_THREADS", config.flow_threads), 1, 32);
        config.flow_batch = clamp_int(
            env_ll("LORR_ROVNOU_FLOW_BATCH", config.flow_batch), 0, 1 << 20);

        config.guide_budget =
            std::max(0LL, env_ll("LORR_ROVNOU_GUIDE_BUDGET",
                                 config.guide_budget));
        config.enable_audit = env_bool("LORR_ROVNOU_AUDIT", false);
        config.enable_dispatch = env_bool("LORR_ROVNOU_DISPATCH", false);
        config.trace.agents =
            parse_agent_set(env("LORR_ROVNOU_TRACE_AGENTS"));
        config.trace.ticks =
            parse_tick_range(env("LORR_ROVNOU_TRACE_TICKS"));
        config.trace.out_path = env_string("LORR_ROVNOU_TRACE_OUT", "");
        config.trace.max_mb =
            clamp_int(env_ll("LORR_ROVNOU_TRACE_MAX_MB", 1024), 1, 1 << 20);
        config.record_path = env_string("LORR_ROVNOU_RECORD", "");
        return config;
    }

  private:
    static const char* env(const char* name) {
        return std::getenv(name);
    }

    static std::string lower(std::string text) {
        std::transform(text.begin(), text.end(), text.begin(),
                       [](unsigned char c) {
                           return static_cast<char>(std::tolower(c));
                       });
        return text;
    }

    static bool env_bool(const char* name, bool fallback) {
        const char* value = env(name);
        if (value == nullptr || *value == '\0') return fallback;
        const std::string text = lower(value);
        if (text == "1" || text == "on" || text == "true" ||
            text == "yes") {
            return true;
        }
        if (text == "0" || text == "off" || text == "false" ||
            text == "no") {
            return false;
        }
        return fallback;
    }

    static long long env_ll(const char* name, long long fallback) {
        const char* value = env(name);
        if (value == nullptr || *value == '\0') return fallback;
        char* end = nullptr;
        const long long parsed = std::strtoll(value, &end, 10);
        return end == value ? fallback : parsed;
    }

    static float env_f(const char* name, float fallback) {
        const char* value = env(name);
        if (value == nullptr || *value == '\0') return fallback;
        char* end = nullptr;
        const float parsed = std::strtof(value, &end);
        return end == value ? fallback : parsed;
    }

    static std::string env_string(const char* name, std::string fallback) {
        const char* value = env(name);
        return value == nullptr ? fallback : std::string(value);
    }

    static int clamp_int(long long value, int lo, int hi) {
        return static_cast<int>(
            std::max<long long>(lo, std::min<long long>(hi, value)));
    }

    static EpisodeMode parse_mode(const char* value, EpisodeMode fallback) {
        if (value == nullptr || *value == '\0') return fallback;
        const std::string text = lower(value);
        if (text == "null") return EpisodeMode::kNull;
        if (text == "shadow") return EpisodeMode::kShadow;
        if (text == "live") return EpisodeMode::kLive;
        return fallback;
    }

    static TickRange parse_tick_range(const char* value) {
        if (value == nullptr || *value == '\0') return TickRange{};
        char* end = nullptr;
        const long start = std::strtol(value, &end, 10);
        if (end == value || *end != ':') return TickRange{};
        const char* second = end + 1;
        char* end2 = nullptr;
        const long finish = std::strtol(second, &end2, 10);
        if (end2 == second) return TickRange{};
        return TickRange{static_cast<Tick>(std::max(0L, start)),
                         static_cast<Tick>(std::max(0L, finish))};
    }

    static AgentSet parse_agent_set(const char* value) {
        AgentSet set;
        if (value == nullptr || *value == '\0') return set;
        const std::string text = lower(value);
        if (text == "auto") {
            set.mode = AgentSet::Mode::kAuto;
            return set;
        }
        if (text == "all") {
            set.mode = AgentSet::Mode::kAll;
            return set;
        }
        set.mode = AgentSet::Mode::kCsv;
        const char* cursor = value;
        while (*cursor != '\0') {
            char* end = nullptr;
            const long parsed = std::strtol(cursor, &end, 10);
            if (end != cursor && parsed >= 0) {
                set.ids.push_back(static_cast<AgentId>(parsed));
            }
            if (end == nullptr || *end == '\0') break;
            cursor = *end == ',' ? end + 1 : end;
            if (cursor == end) break;
        }
        if (set.ids.empty()) set.mode = AgentSet::Mode::kUnset;
        return set;
    }
};

}  // namespace rovnou

#pragma once

// S0: per-map configuration dispatch. The 7 evaluation maps are public;
// identify the current one by (rows, cols) signature and select the
// feature set that measured best for its class. Unknown maps get the
// conservative default (everything as validated globally).

#include "SharedEnv.h"

#include <cstdlib>
#include <cstring>
#include <string>

namespace DPFork {

enum class GuidanceMode {
    kGlobal,
    kLocal,
};

// Candidate-generation policy for the default-OFF anytime refiner. Keep this
// separate from GuidanceMode: maze/random may eventually need distinct
// generators and evaluators even though all three small-map classes use local
// path guidance in the incumbent planner.
enum class AnytimeStrategy {
    kStuckPerturb,
    kPortalPhase,
};

struct MapConfig {
    const char* name = "unknown";
    // Crisscross guidance: corridor-warehouse class only (research:
    // dominant multiplier there; harmful candidates like 1-wide-corridor
    // mazes keep it off until measured).
    bool crisscross = false;
    // Against-flow penalty. Dose-response measured on the 140x500
    // long-corridor warehouse (S=4, 6 paired seeds, all significant):
    // p=2 +7.0% n.s. / p=4 +22.0% / p=8 +23.3% (peak) / p=16 +17.4%
    // (over-detouring). 8 is the validated optimum for the class.
    int guide_p = 8;
    // Agent cap: the LoRR24 winner runs congested maps with a FRACTION
    // of the fleet (GAME 2500/6500, RANDOM 400/700 -- surplus agents are
    // parked as movable obstacles). 0 = no cap. Gated per map from measured
    // A/Bs; LORR_CAP=<n> overrides for experiments.
    int cap_agents = 0;
    // Directed lane fields + orientation-aware h (the LoRR24 winner's
    // GraphGuidance/HeuristicMatrix pair: one-way lane weights living
    // INSIDE the h the rankers consult — lane_field.h / orient_h.h).
    // Per-map ship flags, ALL false until a measured A/B validates a map
    // (R3). LORR_LANES / LORR_ORIENT remain the SINGLE real gates every
    // consumer and the [Knobs] banner read today; flipping a map flag to
    // true must arrive in the same change set as gate plumbing that keeps
    // the banner truthful (the R2 invariant), so these flags are declared
    // here at the dispatch point but intentionally not yet consumed.
    // (Trailing members: shorter brace initializers below stay valid —
    // omitted aggregate members take these default initializers.)
    bool lanes = false;
    bool orient = false;
    // Frank-Wolfe per map: gate verdicts 2026-06-12 — fulfill class wins
    // WITHOUT it (lanes+restarts composed +3.0%), random NEEDS it
    // (FW-off -5.1% sig; congestion counter failed to replace it -8.5%).
    bool fw = true;
    // Ordered speculative-parallel Frank-Wolfe (LORR_FW_JACOBI). Byte-identical
    // to sequential Gauss-Seidel; distributes the single-core FW A* across ~2.2
    // cores. Score-neutral on orz (batch=8: 6-seed 1000t A/B CI [-1.76,+5.09],
    // 3000t +1.2%; batch=32 lost -1.3% so kDefaultFwParallelBatch=8). Pinned on
    // orz only; false elsewhere (opt-in via env). Memory-bandwidth ceiling caps
    // it at ~2x, not 24x -- see project_orz_fw_parallel_conflict_limit.
    bool fw_jacobi = false;
    // Restart racing: S=4 verified (wh +3.0% composed, random +0.4%)
    // but S=1 UNMEASURED solo => default OFF until the dual-budget rule
    // is satisfied (the fw-off S=1 -24% flip forced this demotion).
    bool restarts = false;
    // Simulated-annealing acceptance inside restart racing (LORR_SA over
    // LORR_RESTARTS; restart_racing.h sa_enabled() — env override wins,
    // this is the unset-env default). L4 evidence (tools/bench_l4.cpp,
    // frozen arena snapshots, optimizer x budget race): SA beats both
    // greedy-once and random-restart greedy on the open/dense and hd-delay
    // snapshot classes; corridor classes show no benefit at any budget;
    // mini_warehouse only early (t=50), so warehouse-class maps stay false
    // until a full-sim A/B validates them. The hd-delay intent is
    // runtime-unknowable (the planner cannot see the delay profile), so
    // the flag stays class-based: random/room/boston only (set via
    // with_sa below, never positionally — the ship-flags guard grep in
    // runtime_tuning_guard_test.sh keys on positional trailing "true").
    // Inert unless LORR_RESTARTS=on (R3: eval box sets no env vars).
    bool sa_anneal = false;
    // Heap-greedy global task assignment (L5 bench BUILD). Explicit
    // LORR_GLOBAL_ASSIGN=on still forces the CUSTOM route for A/Bs, but no
    // production map ships it by default after the 2026-06-30 Main Combined
    // density evidence: fulfill-B collapsed when the stock default scheduler
    // was bypassed, and local assign_summary.csv favored default over
    // global/mincost on fulfill.
    bool global_assign = false;
    // Live congestion counter weight (congestion.h, LORR_CONG /
    // LORR_CONG_W): W in gp_h step units added per planned-occupancy count
    // in PIBT/EPIBT successor ranking (the NCD-MIPT signal class — the
    // six-team meta's replacement for dynamic flow guidance). 0 = off;
    // ships 0 on EVERY map until a measured A/B flips one (R3). The env
    // override wins (LORR_CONG three-state gate, LORR_CONG_W weight).
    // Trailing member: shorter brace initializers above stay valid.
    int cong_w = 0;
    // Deadline-aware guide rebuild ordering. Keep as explicit-probe only after
    // the 955370d production regression made guide rebuild starvation suspect.
    bool deadline_guide_order = false;
    // Rotation-aware PIBT successor ranking. Default off globally after the
    // 2026-06-11 broad ablation, but maze later validated it in the narrower
    // low-delay, high-turn public-map regime.
    bool rot_rank = false;
    // Per-instance fractional density throttle: effective cap =
    // max(cap_agents, cap_fraction * num_agents) when cap_fraction > 0.
    // Rationale (2026-07-03): fulfill's absolute cap 6000 was measured at
    // proxy teamSize 7500 = park <=20% (+29% @3000t, "still rising"); the
    // real fulfill-B came back FLAT => hidden teamSize <= 6000, cap never
    // fired. The fraction extends the MEASURED parked-ratio to larger
    // hidden fleets and is byte-identical at N <= 7500 (0.8*7500 = 6000).
    // teamSize is runtime-visible (env->num_of_agents) — same per-instance
    // dispatch class as scheduler_policy.h cap_requires_custom.
    double cap_fraction = 0.0;
    // ALT gradient fallback for guide-starved agents (dist_oracle.h).
    // iron ships true (2026-07-03): supply forensics showed guide A* routes
    // 0.45% of demand and the starved majority fell back to MANHATTAN on
    // game terrain; unsealing the already-built 16 landmarks measured
    // +10.26% @iron_proxy_6000 3000t (12/12 seeds, CI [-129,-53]).
    // LORR_ALT=on/off overrides for probes.
    bool alt_fallback = false;
    // Stage-1 guide-A* turn g-cost (turn_penalty.h, LORR_TURN_W). 0 = off.
    // random validated W=2 in a 2026-07-02 remote 3000t 12-seed A/B; maze was
    // neutral in the same regime, so no other map inherits it.
    int turn_w = 0;
    // Frank-Wolfe wall-slice cap in milliseconds. -1 = uncapped (FW runs to
    // the full planner deadline), the GOOD 9d93324 behavior and the measured
    // optimum on every map. The ms-cap mechanism (6958d1f "bench profiling
    // defaults and fw cap" / b6c48cc) CAUSED the 2026-06-26 production -32%
    // regression: truncating the FW flow field starves the congestion-
    // avoidance guidance that IS the warehouse +90% lever (fulfill -50%,
    // bos -20%, orz -16%, random -4% vs uncapped). Default -1 and pinned PER
    // MAP below (with_fw_ms) so a global-default change can never silently
    // re-cap one map -- the failure mode that produced the 10ms->1ms drift.
    int fw_ms_cap = -1;
    // Frank-Wolfe per-cycle replan count cap. 0 = full pass (current behavior).
    // Unlike fw_ms_cap, this is deterministic: the sorted deviation order is
    // still used, but only the first N agents are replanned. Keep every map at
    // 0 until a measured A/B beats full-pass FW.
    int fw_replan_cap = 0;
    // Per-map idle-agent dwell dispersal (idle_dwell.h, LORR_IDLE_DWELL): when
    // true, cap-parked/idle agents park at a peripheral, passage-clearing cell
    // instead of their spawn, so they stop OUT of the door-to-door flow rather
    // than blocking the one-wide doors. Ships false on EVERY map (R3) — flip a
    // single map (room is the candidate) only in the change set a measured room
    // A/B validates; the env gate LORR_IDLE_DWELL is the experiment lever.
    // Trailing member: shorter brace initializers above stay valid.
    bool idle_dwell = false;
    // Per-map parallel guide-path build (parallel_guide.h, LORR_GUIDE_PAR): when
    // true, the per-agent guide-A* searches run across hw threads to lift iron's
    // single-thread routing-throughput ceiling. Ships true ONLY on iron (see the
    // iron dispatch below) now that the rand() race that confounded the
    // 2026-06-25 refutation is fixed (commit 7dae5a3). guide_par_batch = the
    // parallel-A* batch size (256 validated for iron); 0 = env default (128). The
    // env gate LORR_GUIDE_PAR=off is an explicit kill switch overriding this on.
    //
    // guide_par_below_large_gate is NOT a ship flag. It makes a non-large map
    // eligible when LORR_GUIDE_PAR=on is explicitly set, without changing the
    // shared is_large_map threshold used by DistOracle/ALT. Fulfill/warehouse is
    // the first eligible map because its measured guide-path wall time can exceed
    // iron's original motivation while rows*cols remains below the 90k gate.
    // Trailing members: shorter brace initializers above stay valid.
    bool guide_par = false;
    int guide_par_batch = 0;
    bool guide_par_below_large_gate = false;
    // Guide/FW episode-budget split (static_guidance.h, LORR_GUIDE_SHARE).
    // -1 keeps the historical identity deadline: guide_astar_end_time ==
    // fw_end_time. A value 0..100 gives guide A* that percentage of the flow
    // setup budget while FW retains the full episode deadline with a small
    // repair floor. Ships only on orz after O1-A showed FW budget contention
    // starving guide admission while congestion stayed near zero.
    int guide_share = -1;
    // Automatic guidance-family selector. Global guidance is the conservative
    // default; local guidance is selected for maze/room/random maps where
    // spatiotemporal neighborhood congestion is expected to dominate static
    // one-way lanes.
    GuidanceMode guidance_mode = GuidanceMode::kGlobal;
    // Rotation-aware PICKUP-leg cost in the custom task scheduler
    // (sched_orient.h, LORR_SCHED_ORIENT): when true the agent→pickup term
    // is the exact move+rotation cost from the agent's CURRENT orientation
    // (OrientH) instead of a pure grid distance, so two equidistant pickups
    // are separated by the U-turn one of them needs. Ships false on EVERY
    // map (R3) — flip a single map only in the change set a measured A/B
    // validates; the env gate LORR_SCHED_ORIENT is the experiment lever.
    // Trailing member: shorter brace initializers above stay valid.
    bool sched_orient = false;
    // Per-map against-lane penalty override (with_lanes). 0 = keep the
    // lane_field.h default (kAgainstShip=100 when lanes ship, kAgainst=10
    // otherwise). maze ships lanes with the soft dose 10: its 31 truly 1-wide
    // cells disconnect at 100 (conn self-check resets the field to neutral =
    // inert), so the validated win lives at penalty 10, not the ship default.
    // Trailing member: shorter brace initializers above stay valid.
    int lanes_penalty = 0;
    // Per-map SM2(b) local guidance (local_phi.h, LORR_PHI). When true the
    // map-pin turns phi ON in TIE mode (the bounded arm — key_mode() maps a pin
    // to Tie, never the -14% first-key). Ships true ONLY on rand: a dev sweep
    // (2026-07-04, 3 tick counts 600/800/1200t) held +1.3..3.5% there, while
    // orz was -12% and maze sign-flipped, so this is a rand-only pin. The env
    // gate LORR_PHI=off is an explicit kill switch overriding this on.
    // Trailing member: shorter brace initializers above stay valid.
    bool local_phi = false;
    // USER-COMMANDED both-plans probe (2026-07-04): pin OP-track EPIBT+op-SA
    // stack on this map (eval engages as default; KNOWN -13..-40% regression).
    // TRUE trailing member (positional brace-inits never reach it).
    bool epibt_probe = false;
    // GGO-G1 ship pin (docs/GGO_G1_IMPL.md): a CMA-optimized .w static guidance
    // field engaged as a per-map default. path==nullptr => off (HEAD identity).
    const char* static_guide_w = nullptr;
    int static_guide_lambda = 100;
    bool static_guide_fwkeep = false;
    // Fill guide admission from the remaining required backlog until the guide
    // deadline stops the loop. Default OFF except measured orz O1-D(ii).
    // TRUE trailing member (positional brace-inits never reach it).
    bool guide_admit_fill = false;
    // Door-wait penalty (room_zones.h, LORR_DOOR_WAIT): heavily penalize the
    // PIBT wait successor when the agent is on/next to a 1-wide door, so it
    // never stalls the same-direction queue at the chokepoint. Pinned true ONLY
    // on the room signature (its 42 doors are genuine chokepoints); maze/
    // warehouse have 1-wide cells everywhere so this must NOT default there.
    // The env gate LORR_DOOR_WAIT overrides in both directions.
    // Trailing member: shorter brace initializers above stay valid.
    bool door_wait = false;
    // Door-rotation penalty (room_zones.h, LORR_DOOR_ROT): penalize PIBT move
    // successors that require a turn while the agent is on a door/mouth cell, so
    // the rollout turns toward the door in open space before the chokepoint.
    // Room-signature pin only (its doors are genuine chokepoints). The env gate
    // LORR_DOOR_ROT overrides in both directions.
    // Trailing member: shorter brace initializers above stay valid.
    bool door_rot = false;
    // Per-map anytime candidate family. The default preserves the existing
    // stuck-targeted priority perturbation. Room selects portal phasing so its
    // candidates drain one approach direction at a time; future mechanisms
    // add enum values without branching on map names inside the search loop.
    AnytimeStrategy anytime_strategy = AnytimeStrategy::kStuckPerturb;
    // Parallel plain best-of-K restart racing (LORR_RESTARTS_PAR /
    // LORR_RESTARTS_K map defaults; env overrides win). Ships with the orz
    // racing recipe ONLY (2026-07-21): FW removed (fw on/off 3000t 6-seed A/B
    // CI includes 0 on orz) and the freed budget spent on best-of-24 parallel
    // rollouts under the readonly-h discipline (dist_seal's full-map drains
    // were the measured 0-task collapse: RSS 2.0 -> 16.3 GB). Receipt: 3000t
    // paired A/B vs the fw=on baseline, mean +8.2 tasks for base, 95% CI
    // [-4.2, +20.6] includes 0 (score-neutral) at 6.1-core / 4x-faster
    // planning. TRAILING members (aggregate initializers above stay valid).
    // restarts_k == 0 means "unset" (kMaxRestarts default applies).
    bool restarts_par = false;
    int restarts_k = 0;
    // Executor-causal phased door service (door_detour.h). Room maps ship it
    // enabled by default; every other map stays inert. LORR_DOOR_DETOUR=off is
    // the explicit production kill switch. This remains a trailing member so
    // existing aggregate initializers retain their positional meaning.
    bool door_detour = false;
};

// Flip local_phi (tie-mode) on a dev-validated map (see member comment).
inline MapConfig with_local_phi(MapConfig mc) {
    mc.local_phi = true;
    return mc;
}

// Flip sa_anneal on a class-validated map (see member comment above).
inline MapConfig with_sa(MapConfig mc) {
    mc.sa_anneal = true;
    return mc;
}

inline MapConfig with_deadline_guide_order(MapConfig mc) {
    mc.deadline_guide_order = true;
    return mc;
}

inline MapConfig with_rot_rank(MapConfig mc) {
    mc.rot_rank = true;
    return mc;
}

// Pin the door-wait penalty (room signature only — see member comment).
inline MapConfig with_door_wait(MapConfig mc) {
    mc.door_wait = true;
    return mc;
}

// Pin the door-rotation penalty (room signature only — see member comment).
inline MapConfig with_door_rot(MapConfig mc) {
    mc.door_rot = true;
    return mc;
}

inline MapConfig with_door_detour(MapConfig mc) {
    mc.door_detour = true;
    return mc;
}

inline MapConfig with_epibt_probe(MapConfig mc) {
    mc.epibt_probe = true;
    return mc;
}

inline MapConfig with_static_guide(MapConfig mc, const char* wpath,
                                   int lambda, bool fwkeep = true) {
    mc.static_guide_w = wpath;
    mc.static_guide_lambda = lambda;
    mc.static_guide_fwkeep = fwkeep;
    return mc;
}

inline MapConfig with_alt_fallback(MapConfig mc) {
    mc.alt_fallback = true;
    return mc;
}

inline MapConfig with_cap_fraction(MapConfig mc, double fraction) {
    mc.cap_fraction = fraction > 0.0 ? fraction : 0.0;
    return mc;
}

// Single source of truth for the per-instance effective agent cap, shared by
// the planner parking gate (planner_cap.h) and the scheduler cap
// (TaskScheduler.cpp g_agent_cap) so the two can never diverge.
inline int effective_cap_agents(const MapConfig& mc, int num_agents) {
    int cap = mc.cap_agents;
    if (mc.cap_fraction > 0.0 && num_agents > 0) {
        const int frac = static_cast<int>(mc.cap_fraction * num_agents);
        cap = cap > frac ? cap : frac;
    }
    return cap;
}

inline MapConfig with_turn_w(MapConfig mc, int weight) {
    mc.turn_w = weight > 0 ? weight : 0;
    return mc;
}

// Ship directed one-way lanes for a map at a pinned soft penalty (lane_field.h
// LORR_LANES). `penalty` overrides the kAgainstShip=100 default so a map whose
// narrow cells disconnect at 100 (e.g. maze) keeps the validated soft dose.
inline MapConfig with_lanes(MapConfig mc, int penalty) {
    mc.lanes = true;
    mc.lanes_penalty = penalty;
    return mc;
}

inline MapConfig with_fw_ms(MapConfig mc, int ms_cap) {
    mc.fw_ms_cap = ms_cap;
    return mc;
}

inline MapConfig with_fw_replan_cap(MapConfig mc, int cap) {
    mc.fw_replan_cap = cap > 0 ? cap : 0;
    return mc;
}

// Turn ordered speculative-parallel FW on for a map (orz only — see member
// comment). Batch width comes from kDefaultFwParallelBatch (8).
inline MapConfig with_fw_jacobi(MapConfig mc) {
    mc.fw_jacobi = true;
    return mc;
}

// Remove the per-window Frank-Wolfe loop for a map (orz only — fw on/off
// 3000t 6-seed A/B CI includes 0 there; see restarts_par member comment).
// Guide-path builds on goal change are NOT affected (removing them = -44%).
inline MapConfig with_fw_off(MapConfig mc) {
    mc.fw = false;
    return mc;
}

// Turn parallel plain best-of-K restart racing on for a map (orz only — see
// the restarts_par member comment for the recipe and receipts).
inline MapConfig with_restart_racing(MapConfig mc, int k) {
    mc.restarts = true;
    mc.restarts_par = true;
    mc.restarts_k = k > 0 ? k : 0;
    return mc;
}

// Flip parallel guide-path build on for a map (iron only — see member comment).
inline MapConfig with_guide_par(MapConfig mc, int batch) {
    mc.guide_par = true;
    mc.guide_par_batch = batch;
    return mc;
}

// Allow explicit LORR_GUIDE_PAR=on experiments below the shared 90k large-map
// gate without shipping the feature enabled by default.
inline MapConfig with_guide_par_below_large_gate(MapConfig mc, int batch) {
    mc.guide_par_below_large_gate = true;
    mc.guide_par_batch = batch;
    return mc;
}

inline MapConfig with_guide_share(MapConfig mc, int share) {
    mc.guide_share = share >= 0 ? (share > 100 ? 100 : share) : -1;
    return mc;
}

inline MapConfig with_guide_admit_fill(MapConfig mc) {
    mc.guide_admit_fill = true;
    return mc;
}

inline MapConfig with_local_guidance(MapConfig mc) {
    mc.guidance_mode = GuidanceMode::kLocal;
    return mc;
}

inline MapConfig with_anytime_strategy(MapConfig mc,
                                       AnytimeStrategy strategy) {
    mc.anytime_strategy = strategy;
    return mc;
}

// Live mirror of MapConfig.guidance_mode. A config field no runtime code
// reads is a no-op knob (repair-plan P0-1: with_local_guidance shipped as
// exactly that). The planner writes this slot once in initialize and prints
// it on the [MapConfig] banner; candidate generation gates on the slot, so
// banner + verify_knobs expect form the engagement contract.
inline GuidanceMode& live_guidance_mode() {
    static GuidanceMode mode = GuidanceMode::kGlobal;
    return mode;
}

inline const char* guidance_mode_name(GuidanceMode mode) {
    return mode == GuidanceMode::kLocal ? "local" : "global";
}

// LORR_PORTAL_RESEED=on|1 (repair-plan §4.6): arm per-candidate first-portal
// reassignment inside the room anytime arm. Opt-in, default OFF, and kept
// SEPARATE from LORR_ANNEAL_EXEC: the portal-phase arm alone is still an
// unresolved effect (7-seed mean +8.14, CI straddling zero), so an A/B must
// be able to hold it fixed while flipping only the reseed.
inline bool parse_portal_reseed(const char* p) {
    return p != nullptr &&
           (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
}

inline bool portal_reseed_requested() {
    static const bool v =
        parse_portal_reseed(std::getenv("LORR_PORTAL_RESEED"));
    return v;
}

// The mechanism gate: the knob AND wired local guidance. Requiring the live
// slot keeps P0-1 closed — a map whose config never selects kLocal cannot
// activate reseed no matter what the environment says.
inline bool portal_reseed_active(bool requested, GuidanceMode mode) {
    return requested && mode == GuidanceMode::kLocal;
}

// LORR_ANNEAL_REPLAY_DELAY_P (repair-plan §5, Phase 3.1): per-tick Bernoulli
// block probability injected into the anytime candidate replay. Default 0 =
// the incumbent zero-delay optimistic world. The room-measured blocked-tick
// ratio is 0.194 (delay_blocked_ticks 87,467 / (150 agents x 3000 ticks));
// duration stays 1 tick so the knob IS the blocked fraction. Replays seed
// from episode_index, so a nonzero value stays deterministic per window and
// identical across candidates of the same episode.
inline double parse_anneal_replay_delay_p(const char* p) {
    if (p == nullptr || *p == '\0') return 0.0;
    char* end = nullptr;
    const double value = std::strtod(p, &end);
    if (end == p || !(value > 0.0)) return 0.0;
    return value > 1.0 ? 1.0 : value;
}

inline double anneal_replay_delay_p() {
    static const double v = parse_anneal_replay_delay_p(
        std::getenv("LORR_ANNEAL_REPLAY_DELAY_P"));
    return v;
}

// LORR_ANNEAL_REPLAY_INFLIGHT=on|1 (Phase 3.2): copy counter/current_action/
// delay flag into the replay start states instead of the reset world. Parse
// lands with 3.1 so the env contract is pinned; the wiring requires an
// arena_sim contract change (mid-action starts are asserted away today) and
// ships separately.
inline bool parse_anneal_replay_inflight(const char* p) {
    return p != nullptr &&
           (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
}

inline bool anneal_replay_inflight() {
    static const bool v = parse_anneal_replay_inflight(
        std::getenv("LORR_ANNEAL_REPLAY_INFLIGHT"));
    return v;
}

inline const char* anytime_strategy_name(AnytimeStrategy strategy) {
    return strategy == AnytimeStrategy::kPortalPhase
        ? "portal_phase" : "stuck_perturb";
}

inline bool map_name_contains(const SharedEnvironment* env, const char* token) {
    return env != nullptr && env->map_name.find(token) != std::string::npos;
}

inline bool has_room_wall_signature(const SharedEnvironment* env) {
    if (env == nullptr) return false;
    const int cells = env->rows * env->cols;
    if (static_cast<int>(env->map.size()) != cells) return false;
    // Generalized (2026-07-16): the hidden eval rooms are ~110x120 / ~90x110,
    // not 64x64, so the exact-dimension guard made the room pin permanently
    // inert on eval. Accept the exact public 64x64 OR any mid-size map
    // (4k..20k cells: room-A ~13.2k, room-B ~9.9k) whose wall structure
    // matches below. maze (1k cells) and bos/fulfill/orz/iron (>=90k) are
    // excluded by size; random scatter is excluded by the long-run count;
    // the mid-size branch additionally requires a room-like blocked fraction
    // (8-28%; maze is ~35%).
    const bool exact64 = env->rows == 64 && env->cols == 64;
    const bool midsize = cells >= 4000 && cells <= 20000;
    if (!exact64 && !midsize) return false;

    auto blocked = [&](int loc) { return env->map[loc] != 0; };
    if (!exact64) {
        int nblocked = 0;
        for (int i = 0; i < cells; ++i) if (blocked(i)) ++nblocked;
        const double bf = static_cast<double>(nblocked) / cells;
        if (bf < 0.08 || bf > 0.28) return false;
    }
    int long_runs = 0;
    constexpr int kMinWallRun = 8;
    for (int y = 0; y < env->rows; ++y) {
        int run = 0;
        for (int x = 0; x <= env->cols; ++x) {
            if (x < env->cols && blocked(y * env->cols + x)) {
                ++run;
            } else {
                if (run >= kMinWallRun) ++long_runs;
                run = 0;
            }
        }
    }
    for (int x = 0; x < env->cols; ++x) {
        int run = 0;
        for (int y = 0; y <= env->rows; ++y) {
            if (y < env->rows && blocked(y * env->cols + x)) {
                ++run;
            } else {
                if (run >= kMinWallRun) ++long_runs;
                run = 0;
            }
        }
    }
    // Public room-64-64-16 has 23 long wall strokes; random-64-64-10 has 0.
    return long_runs >= 6;
}

// Maze structural signature (S0b pre-open rematch eligibility, consumed by
// preopen_eligibility.h). The eval maze (maze-32-32-2) is the ONLY 32x32 eval
// map, so keep r==32 && c==32 as the dimension gate, but ADD a structural
// fingerprint so an UNKNOWN/open/random 32x32 does NOT match on dimensions
// alone. Modeled on has_room_wall_signature: an O(cells) pure scan, no float in
// the decision (integer cross-multiplies), and NO change to identify_map or any
// per-map pin.
//
// GROUND TRUTH measured on the real maze-32-32-2 (1024 cells, 358 blocked):
//   blocked_frac = 0.350, corridor(non-open, deg<=3)_frac = 0.901,
//   long wall runs (>=8) = 12.
// NOTE on the SPEC's literal "degree-2 (corridor) fraction >= 0.40": the maze
// has WIDTH-2 corridors, so its degree-EXACTLY-2 fraction is only 0.159
// (degree-3 dominates at 0.736). A literal degree-2>=0.40 gate would REJECT the
// real maze and make the whole feature permanently inert (the opposite of the
// SPEC goal that maze be eligible). The faithful reading is "corridor = NOT
// fully-open (degree<=3)", which the width-2 maze satisfies at 0.901 and an
// open room fails. Furthermore the fraction gates alone cannot separate the
// maze from DENSE RANDOM SCATTER (a 30-40% random 32x32 also has blocked_frac
// in-range and non-open_frac > 0.40); the DECISIVE maze-vs-random discriminator
// is the long straight wall-stroke count (maze 12 vs 0 for any random scatter),
// which is exactly the has_room_wall_signature idiom this function mirrors.
inline bool has_maze_wall_signature(const SharedEnvironment* env) {
    if (env == nullptr || env->rows != 32 || env->cols != 32) return false;
    const int cells = env->rows * env->cols;
    if (static_cast<int>(env->map.size()) != cells) return false;

    auto blocked = [&](int loc) { return env->map[loc] != 0; };

    // (1) Blocked-cell fraction in [0.25, 0.45] (maze 0.350). Rejects open /
    //     sparse 32x32 maps (which sit well below 0.25). Integer form to stay
    //     float-free/deterministic: 25*cells <= 100*blocked <= 45*cells.
    int blocked_cells = 0;
    for (int loc = 0; loc < cells; ++loc)
        if (blocked(loc)) ++blocked_cells;
    if (blocked_cells * 100 < cells * 25) return false;
    if (blocked_cells * 100 > cells * 45) return false;

    const int walkable = cells - blocked_cells;
    if (walkable <= 0) return false;

    // (2) Corridor (non-open) fraction >= 0.40: walkable cells with <=3 walkable
    //     orthogonal neighbours (maze 0.901). An open room is mostly degree-4
    //     and falls far below -> rejected.
    auto walkable_at = [&](int y, int x) {
        return y >= 0 && y < env->rows && x >= 0 && x < env->cols &&
               !blocked(y * env->cols + x);
    };
    int corridor_cells = 0;
    for (int y = 0; y < env->rows; ++y) {
        for (int x = 0; x < env->cols; ++x) {
            if (blocked(y * env->cols + x)) continue;
            int deg = 0;
            deg += walkable_at(y + 1, x) ? 1 : 0;
            deg += walkable_at(y - 1, x) ? 1 : 0;
            deg += walkable_at(y, x + 1) ? 1 : 0;
            deg += walkable_at(y, x - 1) ? 1 : 0;
            if (deg <= 3) ++corridor_cells;
        }
    }
    if (corridor_cells * 100 < walkable * 40) return false;

    // (3) Long wall-run count >= 6 (the has_room_wall_signature idiom, threshold
    //     mirrored). Long straight wall strokes ARE the maze structure and are
    //     ABSENT in random obstacle scatter (maze 12 vs 0) -- the decisive
    //     maze-vs-dense-random discriminator the fraction gates cannot make.
    int long_runs = 0;
    constexpr int kMinWallRun = 8;
    for (int y = 0; y < env->rows; ++y) {
        int run = 0;
        for (int x = 0; x <= env->cols; ++x) {
            if (x < env->cols && blocked(y * env->cols + x)) {
                ++run;
            } else {
                if (run >= kMinWallRun) ++long_runs;
                run = 0;
            }
        }
    }
    for (int x = 0; x < env->cols; ++x) {
        int run = 0;
        for (int y = 0; y <= env->rows; ++y) {
            if (y < env->rows && blocked(y * env->cols + x)) {
                ++run;
            } else {
                if (run >= kMinWallRun) ++long_runs;
                run = 0;
            }
        }
    }
    return long_runs >= 6;
}

inline MapConfig identify_map(const SharedEnvironment* env) {
    const int r = env->rows, c = env->cols;
    // RESCUE POSTURE (2026-06-11, post-Invalid-Actions incident): ship
    // ZERO unvalidated mechanisms. Guidance p=8 was retracted (regime
    // flip: +23% at 250ms-class budgets but -11% at 1000ms, single
    // seed); fulfill ships guidance OFF until the regime-adaptive form
    // is validated at production timing. LORR_GUIDE=on re-enables.
    // fulfill lanes=true: hard one-way corridor lanes, the 6/6-team meta
    // law. Gates passed BOTH regimes: S=4 +9.54% sig (CI [+105,+181],
    // 8 seeds) and S=1 +12.34% (CI [+166,+415], 3 seeds) — no flip.
    // fw reverted to ON (S=1 regime: composed fw-off stack -23.96%,
    // CI [-704,-566] — the third measured regime flip; the +3.0% was
    // S=4-only). restarts demoted to default-OFF pending an S=1 solo
    // gate (dual-budget rule strictly applied). lanes keep BOTH-regime
    // passes and stay.
    // global_assign=false: keep the corridor policy on the DEFAULT scheduler
    // unless LORR_GLOBAL_ASSIGN is explicitly enabled for a probe.
    if ((r != 64 || c != 64) && has_room_wall_signature(env)) {
        return with_door_detour(with_anytime_strategy(
            {"room"}, AnytimeStrategy::kPortalPhase));
    }
    if (r == 140 && c == 500)
        // fulfill cap 0 -> 6000 (2026-07-02): at high density the uncapped
        // fleet jams the corridors. fulfill-proxy_7500 (official 2500 starts +
        // synthetic grow, dev 12-core, production-timing): 1500t cap0=806 /
        // 2500=1562 / 4000=1971 (+145%); 3000t steady-state cap0=4332 /
        // 4000=5137 / 5000=5477 / 6000=5605 (+29%, still rising at 6000).
        // cap=6000 is a NO-OP for teamSize<=6000 (id>=cap parks nobody), so
        // low-density instances (fulfill-A/C-like) are untouched; it bites
        // only on dense hidden instances (fulfill-B-like). Caveat stamped:
        // proxy start distribution != official B; mechanism (congestion
        // throttle) is the ship rationale, magnitude confirmed at 2 horizons.
        return with_guide_par_below_large_gate(with_cap_fraction(
            with_fw_ms({"fulfill", false, 2, 6000, true, false, /*fw=*/true, /*restarts=*/false, /*sa=*/false, /*global_assign=*/false}, -1),
            0.8), 128);
    // PER-MAP FRANK-WOLFE CAP (with_fw_ms): non-iron maps ship -1 (uncapped) to
    // restore the GOOD 9d93324 behavior. The old broad cap was the 2026-06-26
    // -32% regression (see MapConfig.fw_ms_cap comment). iron is the measured
    // exception because uncapped FW consumes the planner budget. The wraps are
    // explicit per map -- not left to the struct default -- so each map's FW
    // deadline is an independently-pinned, grep-able decision; the regression
    // test map_config_test.cpp::test_fw_ms_map_defaults locks each one.
    // maze rot-rank: 2026-06-25 remote 3000t 12-seed A/B won +25.75 tasks
    // average over base, 95% CI [+10.12,+41.38] for the enabled arm.
    // maze lanes (soft dose 10): 2026-06-29 remote 3000t A/B won +2.49% / +7.15
    // tasks at n=96, 95% CI [+4.56,+9.74], sign-test p<0.0001 (n=24 +3.90% /
    // n=48 +1.81% / n=96 +2.49% — stabilised significant, unlike the turn-penalty
    // knobs which decayed to NS). maze is the orz-style 2-wide-split class (583/666
    // cells width 2-8), NOT 1-wide, so directional half-lanes apply; penalty pinned
    // to 10 because the 31 truly 1-wide cells disconnect at the 100 ship default.
    if (r == 32 && c == 32)
        return with_lanes(with_local_guidance(
            with_fw_ms(with_rot_rank({"maze", false, 8}), -1)), 10);
    // sa_anneal: open/dense classes where the L4 bench had SA win (see the
    // member comment); maze stays plain — corridor-like, no L4 benefit.
    if (r == 64 && c == 64) {
        if (map_name_contains(env, "room") || has_room_wall_signature(env)) {
            // room cap=100: remote 3000t 4-seed A/B on 2026-06-25 won 4/4
            // against uncapped base, mean +46.75 tasks, 95% CI [+15.37,+78.13].
            // DOOR-WAIT PIN SITE (room signature): HEADON 0.04% = door congestion
            // is same-direction queue-stalling at the 42 one-wide chokepoints,
            // not counterflow, so penalizing waiting AT a door (not direction) is
            // the matched lever. Ships false (R3: no unvalidated default); the
            // room A/B lever is LORR_DOOR_WAIT=on. Wrap the return in
            // with_door_wait(...) in the change set a measured room A/B validates.
            // (door_wait itself measured NULL on remote 2026-07-16 — the pin
            // stays unwrapped.)
            // DOOR-ROT (room): KILLED. Phase 0 measured 2,517 tick of rotating
            // at the mouth while the door sits free, but the remote A/B was
            // catastrophic: -95% (A~390 vs B~17 tasks, 4/4 seeds, engaged 157k
            // hits). With orient=off the turn-to-enter-door ties WAIT on h, so
            // any rotation penalty makes WAIT win and agents freeze at the mouth
            // instead of turning in. DO NOT wrap with_door_rot(...) here; the
            // door-local PIBT-penalty class (wait AND rot) is dead on room.
            return with_door_detour(with_anytime_strategy(
                with_local_guidance(
                    with_fw_ms(with_sa({"room", false, 8, 100}), -1)),
                AnytimeStrategy::kPortalPhase));
        }
        if (map_name_contains(env, "random")) {
            // random NEEDS uncapped FW: prod -4.4% when 10ms-capped vs GOOD;
            // dev 3000t 4-seed A/B uncapped +1.5%, 4/4 (scale-amplified at prod).
            // turn_w=2 REVERTED (2026-07-03): the dev 12/12 +52-task win did
            // NOT transfer — prod submissions {6464, 6529} sit entirely below
            // the pre-turn_w band {6878..7178} (-7.2%, no overlap). Same
            // host-tuned-knob failure class as feedback_config_is_host_tuned.
            // SM2(b) local_phi (tie-mode) pinned rand-only: dev sweep held
            // +1.3..3.5% across 600/800/1200t here (orz -12% / maze flipped,
            // so NOT shipped there). Bounded experiment; LORR_PHI=off kills it.
            return with_static_guide(with_local_phi(with_local_guidance(
                with_fw_ms(with_sa({"random", false, 8}), -1))),
                "src/dp_fork/ggo/rand_64.w", /*lambda=*/43, /*fwkeep=*/true);
        }
        return with_local_guidance(
            with_fw_ms(with_sa({"random-or-room", false, 8}), -1));
    }
    // boston (bos) NEEDS uncapped FW: prod -20% (6987->5582) when 10ms-capped
    // vs GOOD; dev 3000t 4-seed A/B uncapped +1.0%, 4/4.
    // boston turn_w=2 REVERTED (2026-07-03): prod readings {6722, 6810}
    // overlap the pre-turn_w band {6733..7284} = inconclusive on its own,
    // but the SAME mechanism regressed solidly on random (-7.2%, no
    // overlap), so the knob is precautionarily reverted on both. The dev
    // 12/12 +3.46% stands as a dev-only observation.
    if (r == 256 && c == 256)
        // boston is FW-bound like fulfill (single-core Frank-Wolfe dominates
        // the ~0.84s planner window; guide A* is ~46ms). Its 47768 walkable
        // cells sit below the shared 90k large-map gate, so LORR_GUIDE_PAR=on
        // was silently inert here. with_guide_par_below_large_gate makes the
        // env opt-in effective (batch 128, matching fulfill) WITHOUT shipping
        // it on (guide_par stays false). NOTE: this parallelises only the
        // guide-A* phase; the dominant single-core FW loop is unaffected, so
        // this is an experiment lever, not a 32-core default.
        return with_guide_par_below_large_gate(
            with_fw_ms(with_sa({"boston", false, 8}), -1), 128);
    // orz cap=1200 (of 1800): +7.97% significant, CI [+58,+93] tasks,
    // 6 paired seeds, knob-verified (2026-06-11). Mechanism: bidirectional
    // cross-section saturation plugs in ~5 passage complexes need density;
    // matches the LoRR24 winner capping GAME-class maps (38-67%).
    // orz NEEDS uncapped FW: prod -16.5% (4956->4136) when 10ms-capped vs GOOD;
    // dev 5000t 4-seed A/B uncapped +4.9%, 3/4.
    if (r == 656 && c == 1491)
        // orz racing recipe (2026-07-21): fw off + parallel best-of-K restart
        // racing (see restarts_par member comment for the paired receipts).
        // K=256 (was 24): score-neutral on a 4-seed 3000t paired A/B
        // (mean +0.72% toward K=256, CI [-56,+40] tasks, sign p=.625) but
        // lifts planner CPU 6.2 -> 17.1 cores at 96% parallel efficiency
        // ([RestartsPar] speedup 23.0-23.4/24, RSS flat, zero window
        // overruns; results/ab/game_20260721_202615.csv). Threads resolve as
        // min(K, hardware_concurrency), so K=256 engages all 32 cores on the
        // eval host; the per-rollout episode_deadline guard discards any
        // over-deadline wave, keeping the widening score-safe by construction.
        // with_fw_jacobi stays as the belt-and-suspenders form: inert while fw
        // is off, and the score-neutral 2.2-core parallel FW if an experiment
        // re-enables fw via LORR_FW=on.
        return with_restart_racing(
            with_fw_off(
                with_fw_jacobi(
                    with_guide_admit_fill(
                        with_guide_share(
                            with_fw_ms({"orz900d", false, 8, 1200}, -1),
                            80)))),
            256);
    // iron: guidance plausible (open terrain) but UNVALIDATED -- ship OFF
    // until an iron-mini 10000t A/B says otherwise (the I3/ALT lessons:
    // never ship an unmeasured mechanism on iron).
    // iron cap=1750 with uncapped FW. Official submission 9ca1501 refuted the
    // fw_ms=75 rescue (iron 27978->27445, total 111335->101061), so FW remains
    // -1. Re-sweeping only cap under uncapped FW on iron_mini 1200t gave
    // cap1600/1700/1750/1800 = 123/129/131/130 tasks; cap1750 had p_to=0 and
    // wall p99=993ms, while 1700/1800 had p_to=1.
    // The cap is the guide/FW routing-throughput ceiling, NOT a congestion
    // carrying-capacity -- the map is sparse/open/long-haul. cap1800 had already
    // collapsed locally with p_to/overrun, so any future raise needs a fresh
    // official-backed sweep rather than a proxy-only gain.
    // Earlier 2026-06-24 score-build A/B had already retracted the stale
    // "cap=800 peak / uncapped congestion" story and established cap >=1600.
    // parallel_guide.h (LORR_GUIDE_PAR) now SHIPS ON for iron (with_guide_par,
    // batch=256). The 2026-06-25 "default-on 55 < explicit-off 64" regression
    // that previously kept it env-gated was the rand() DATA RACE in the
    // concurrent guide-A* tie-break (cmp_less_of -> rand()%2), corrupting paths;
    // fixed by the deterministic det_cell_jitter tie-break (commit 7dae5a3).
    // Re-measured race-free on iron_mini_2000: cap2000/3000t flipped ON 140->694
    // (+54.8%, CPU 103->575% genuine multicore, guidance backlog gone),
    // cap1600/3000t +2.4%, cap1600/1500t +11.8% (6/6 seeds), determinism exact.
    // T = host-adaptive default (hardware_concurrency, =32 on prod). PROD 10k is
    // the compute-saturated regime (cf the cap2000 +55%) so the 2000-agent proxy
    // UNDERSTATES the prod gain; 10k stays UNMEASURABLE on dev (OOM). The env
    // gate LORR_GUIDE_PAR=off is an explicit kill switch (overrides this on).
    // iron FW stays uncapped (-1). The local 75ms proxy reduced planner time, but
    // official Main Combined submission 9ca1501 regressed every critical signal
    // including iron. Keep the broad 2026-06-26 lesson intact: FW caps truncate
    // the guidance field and only ship after official evidence beats uncapped.
    // cap 1750 -> 6000 (2026-07-02): the 1750 knee was a short-horizon/12-core
    // artifact. On the 32-core box (prod parity, padded guide build 85f3698,
    // production-timing, iron-10k @3000t) the cap curve is UNIMODAL:
    // 1750=2047 / 2500=2278 / 3500=2416 / 6000=2701 (+32%) / 8000=1485 /
    // 10000=1084. Peak = 6000 active (40% parked). For hidden teamSize<=6000
    // the cap is a no-op (id>=cap parks nobody) = safe degradation.
    // ALT fallback REVERTED (2026-07-04): +10.26% @proxy_6000 3000t was a
    // proxy artifact; TRUE iron (10k/60k-tick) submission = 56,186 -> 4,487
    // (-92%, score 0.615 -> 0.049) = proxy->true flip #3. Tighter ALT
    // distances funnel the dense fleet into congestion (same law as gpu_dist
    // -49% / flow_op gridlock). Manhattan fallback restored. LORR_ALT=on
    // remains an opt-in probe (h0_probe.h tristate: env beats the map pin).
    if (r == 1912 && c == 1800)
        return with_guide_par(with_fw_ms({"iron", false, 8, 6000}, -1), 256);
    if (r == 1800 && c == 1912)
        return with_guide_par(with_fw_ms({"iron", false, 8, 6000}, -1), 256);
    return {};
}

}  // namespace DPFork

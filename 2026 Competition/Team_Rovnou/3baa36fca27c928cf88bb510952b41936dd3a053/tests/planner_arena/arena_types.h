#pragma once
// ============================================================================
// arena_types.h -- FROZEN CONTRACT for the Track D planner micro-benchmark
// arena. Every other arena file (sim engine, task generator, metrics,
// reference planners, harness) codes against THIS header and nothing else.
//
// House rules (binding for all arena files):
//   * C++17, standard library ONLY. No boost, no framework headers
//     (inc/, src/ of the LoRR repo must never be included here).
//   * Deterministic: ALL randomness flows from std::mt19937 instances
//     seeded explicitly from SimConfig::seed via split_seed() below.
//     No std::random_device, no time-based seeds, no unordered iteration
//     order dependence in any normative computation.
//   * Time is measured with std::chrono::steady_clock, in MICROSECONDS.
//   * English comments, files <= ~600 lines.
//
// The arena reproduces EXACT LoRR kinematics (evidence: file:line refs to
// the real framework appear throughout; see the NORMATIVE SEMANTICS block
// at the bottom for the complete rule set every implementer must honor).
// ============================================================================

#include <cstdint>
#include <vector>

namespace arena {

// ----------------------------------------------------------------------------
// Actions
// ----------------------------------------------------------------------------
// Numeric values intentionally match the framework enum
// `enum Action : int {FW, CR, CCR, W, NA}` (inc/common.h:48) so traces can be
// compared byte-for-byte against framework dumps.
//
//   FW  : move one cell forward along current orientation
//   CR  : rotate clockwise        (ori -> (ori+1) % 4)   [ActionModel.cpp:488]
//   CCR : rotate counterclockwise (ori -> (ori+3) % 4)   [ActionModel.cpp:501-503]
//   W   : wait
//   NA  : NOT a commitable op. It is the framework's "no action in progress"
//         marker (States.h:50, ActionModel.cpp:461-470). In the arena it is
//         only valid in AgentState::current_action. A planner that emits NA
//         in PlannerOutput gets it clamped to W by the harness (normative).
enum Action : int { FW = 0, CR = 1, CCR = 2, W = 3, NA = 4 };

// Orientation encoding (States.h:11 "0:east, 1:south, 2:west, 3:north") and
// the matching location deltas (ActionModel.h:16-19):
//   ori 0 = E -> +1,  ori 1 = S -> +cols,  ori 2 = W -> -1,  ori 3 = N -> -cols
inline int move_delta(int ori, int cols) {
    switch (ori & 3) {
        case 0: return 1;
        case 1: return cols;
        case 2: return -1;
        default: return -cols;
    }
}

// ----------------------------------------------------------------------------
// Grid
// ----------------------------------------------------------------------------
// NOTE ON CONVENTION: the framework map uses map[loc] != 0 for OBSTACLE
// (ActionModel.cpp:223 `grid.map[loc] != 1` skips non-obstacles,
// default_executor.cpp:87 `env->map[ploc] != 0` means not walkable).
// The arena deliberately INVERTS this to walk[loc] == 1 for WALKABLE, because
// the double negation has caused real bugs. Loaders must flip the bit.
struct Grid {
    int rows = 0;
    int cols = 0;
    std::vector<std::uint8_t> walk;  // size rows*cols, 1 = walkable, 0 = wall

    int size() const { return rows * cols; }
    bool in_bounds(int loc) const { return loc >= 0 && loc < rows * cols; }
    bool walkable(int loc) const { return in_bounds(loc) && walk[static_cast<size_t>(loc)] != 0; }
    int row_of(int loc) const { return loc / cols; }
    int col_of(int loc) const { return loc % cols; }
    int index(int r, int c) const { return r * cols + c; }

    // Cell reached by one FW from (loc, ori); -1 if it would leave the grid
    // row/col-wise or land on a wall. Horizontal moves must not wrap rows.
    int neighbor(int loc, int ori) const {
        if (!in_bounds(loc)) return -1;
        const int o = ori & 3;
        if (o == 0 && col_of(loc) == cols - 1) return -1;  // east edge
        if (o == 2 && col_of(loc) == 0) return -1;         // west edge
        const int nxt = loc + move_delta(o, cols);
        return walkable(nxt) ? nxt : -1;
    }
};

// ----------------------------------------------------------------------------
// Agent state
// ----------------------------------------------------------------------------
// Mirrors framework State {location, orientation, counter, current_action,
// delay} (States.h:7-56) with the arena-relevant subset.
//
// Kinematics (Counter.h:9-22, ActionModel.cpp:454-518):
//   * A committed FW/CR/CCR occupies the agent for exactly max_counter ticks.
//     counter counts progress ticks already spent, in [0, max_counter).
//     The loc/ori effect is applied on the tick counter reaches max_counter,
//     which also resets counter to 0 and current_action to NA.
//   * `loc` is the SOURCE cell for the whole duration of an in-progress FW;
//     it changes only on the completing tick (ActionModel.cpp:472-483).
//   * Once counter > 0, the action is IRREVERSIBLE: a W (forced or vetoed
//     tick) pauses it, any other command continues it; it can never be
//     cancelled or replaced (ActionModel.cpp:461-470).
//   * While delayed the counter is FROZEN: the simulator forces W
//     (Simulator.cpp:174-178) and result_state returns unchanged without
//     ticking the counter (ActionModel.cpp:461-468).
struct AgentState {
    int loc = -1;        // grid cell index = row * cols + col
    int ori = 0;         // 0=E, 1=S, 2=W, 3=N
    int counter = 0;     // progress ticks on current_action, in [0, max_counter)
    Action current_action = NA;  // in-progress committed action; NA at boundary
    int delay_remaining = 0;     // sim ground truth, ticks of forced W left

    bool is_delayed() const { return delay_remaining > 0; }
    bool mid_action() const { return counter > 0 && current_action != NA; }

    // OBSERVATION RULE (fidelity): the real framework exposes only WHETHER an
    // agent is delayed, never the remaining duration (DelayClock.h:13-17,
    // Delay.h:8 `bool inDelay`). The harness MUST pass planners states run
    // through observed() so plug-ins cannot exploit oracle knowledge.
    AgentState observed() const {
        AgentState o = *this;
        o.delay_remaining = (delay_remaining > 0) ? 1 : 0;
        return o;
    }
};

// ----------------------------------------------------------------------------
// Tasks / errands
// ----------------------------------------------------------------------------
// Mirrors framework Task (Tasks.h:4-63): an ordered chain of errand cells.
// The agent must reach errands[next_idx] (grid location equality) to advance.
// Lifelong: when a task finishes, the task generator immediately supplies the
// agent's next task (deterministically from the task rng stream).
//
// SCOPE DECISION: the arena fixes assignment = "agent i always works its own
// pre-generated task chain". There is no scheduler and no task stealing; the
// framework's scheduler-validation layer (TaskManager.cpp:14-68) is out of
// scope for Track D, which races PATH planners only.
struct Task {
    int task_id = -1;
    std::vector<int> errands;  // cells to visit in order (Tasks.h `locations`)
    int next_idx = 0;          // first unvisited errand (Tasks.h `idx_next_loc`)

    bool finished() const { return next_idx >= static_cast<int>(errands.size()); }
    int next_errand() const { return finished() ? -1 : errands[static_cast<size_t>(next_idx)]; }
};

// ----------------------------------------------------------------------------
// Simulation configuration
// ----------------------------------------------------------------------------
struct SimConfig {
    int max_counter = 10;      // sim ticks per committed step (SharedEnv.h:51)
    double delay_p = 0.0;      // per-tick Bernoulli delay-event probability per
                               // NON-delayed agent (DelayGenerator.cpp:95-105)
    int delay_dur_lo = 1;      // uniform-int delay duration draw, inclusive
    int delay_dur_hi = 1;      //   (DelayGenerator.cpp:69-73); lo >= 1
    int episode_ticks = 0;     // sim ticks per planning episode (mirrors
                               // min_comm_time / simulator_time_limit cadence,
                               // CompetitionSystem.cpp:181-237)
    int commit_len = 1;        // max committed ops per agent per episode.
                               // Framework analogue: window_size =
                               // min_comm/(action_time*max_counter)+1
                               // (default_executor.cpp:64). Sensible default:
                               // ceil(episode_ticks/max_counter)+1.
    std::int64_t budget_us = 0;   // HARD per-episode planning budget, microsec,
                                  // measured with steady_clock around plan()
    std::uint64_t seed = 0;       // master seed; all rng streams derive from it
    std::int64_t total_ticks = 0; // run length in sim ticks (needed to
                                  // terminate; additive to the frozen field
                                  // list, harness-only)
};

// ----------------------------------------------------------------------------
// Deterministic seed/stream derivation (normative, shared by ALL arena files)
// ----------------------------------------------------------------------------
// splitmix64 finalizer. Stream ids (frozen):
//   0 = delay events/durations, 1 = task generation, 2 = start states,
//   1000 + e = planner seed for episode e (passed as PlannerInput::rng_seed).
inline std::uint64_t split_seed(std::uint64_t master, std::uint64_t stream) {
    std::uint64_t z = master + 0x9E3779B97F4A7C15ull * (stream + 1);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

// Cross-stdlib determinism: std::bernoulli_distribution and
// std::uniform_int_distribution are implementation-defined. The arena
// therefore consumes raw mt19937 output through these two helpers ONLY.
// (The framework itself uses std distributions -- DelayGenerator.cpp:71,97 --
// so exact streams differ from the framework anyway; distribution SHAPE is
// what we preserve.)
template <typename Rng>
inline bool delay_event_draw(Rng& rng, double p) {
    // P(event) = p with 2^-32 granularity; deterministic across stdlibs.
    const double scaled = p * 4294967296.0;  // p * 2^32
    const std::uint64_t threshold =
        scaled >= 4294967296.0 ? 4294967296ull
                               : static_cast<std::uint64_t>(scaled);
    return static_cast<std::uint64_t>(rng() & 0xFFFFFFFFull) < threshold;
}

template <typename Rng>
inline int delay_duration_draw(Rng& rng, int lo, int hi) {
    if (hi <= lo) return lo;
    const std::uint64_t span = static_cast<std::uint64_t>(hi - lo) + 1;
    // Modulo bias <= span/2^32: negligible for delay spans (<= ~200).
    return lo + static_cast<int>((rng() & 0xFFFFFFFFull) % span);
}

// ----------------------------------------------------------------------------
// Planner plug-in I/O
// ----------------------------------------------------------------------------
struct PlannerInput {
    // Non-owning, non-null for the duration of plan(). Pointers (not
    // references) so the struct stays default-constructible / reassignable
    // in tests.
    const Grid* grid = nullptr;
    const std::vector<AgentState>* states = nullptr;  // harness passes
                                                      // observed() states ONLY
    const std::vector<int>* goals = nullptr;  // goals[i] = agent i's CURRENT
                                              // errand cell, -1 if idle
    std::int64_t budget_us = 0;        // == SimConfig::budget_us
    int episode_commit_len = 1;        // == SimConfig::commit_len
    std::uint64_t rng_seed = 0;        // the ONLY entropy a planner may use
                                       // (seed an std::mt19937 from it)
};

// Per-agent committed op sequences for the upcoming episode.
//
// Contract: ops.size() == num_agents; each ops[i] has length 1..commit_len
// and contains only FW/CR/CCR/W. Normative harness clamping (never a crash):
//   * missing row / empty row        -> treated as {W}
//   * longer than episode_commit_len -> truncated
//   * NA entries                     -> replaced by W
//
// Commit REPLACES: any unexecuted (not-yet-started) ops from the previous
// episode are discarded at the commit point and counted as churn (see
// Metrics::churn_frac). An op mid-execution (counter > 0) can NOT be
// discarded -- it is irreversible (ActionModel.cpp:461-470) and the new
// episode begins with it still running; its agent starts consuming new
// committed ops only after it completes. (Framework analogue: staged_actions
// persist across plans and new plans append/replace the tail --
// Simulator.cpp:47-86, default_executor.cpp:108-167.)
struct PlannerOutput {
    std::vector<std::vector<Action>> ops;
};

// Planner plug-in type.
//
// DESIGN CHOICE -- virtual struct, not std::function. Justification:
//  (1) Real contenders are STATEFUL across episodes (distance oracles, BFS
//      tables, reservation/regret caches). A std::function would smuggle that
//      state into opaque captures with no uniform reset point; the virtual
//      interface gives an explicit lifecycle: init() runs ONCE, OUTSIDE the
//      per-episode budget (mirrors the framework's separately-budgeted
//      initialize(), CompetitionSystem.cpp:88-111); plan() runs INSIDE it.
//  (2) The harness needs a stable identity (name()) for metrics tables.
//  (3) Virtual dispatch costs nanoseconds against a budget measured in
//      thousands of microseconds -- irrelevant.
struct Planner {
    virtual ~Planner() = default;
    virtual const char* name() const = 0;
    // Called once before the run. Unbudgeted (but keep it seconds, not
    // minutes). num_agents is fixed for the whole run.
    virtual void init(const Grid& grid, int num_agents, const SimConfig& cfg) {
        (void)grid; (void)num_agents; (void)cfg;
    }
    // Called once per episode. Wall time measured with steady_clock; staying
    // within in.budget_us is the planner's responsibility (overruns are
    // penalized, see NORMATIVE SEMANTICS sec. 6).
    virtual PlannerOutput plan(const PlannerInput& in) = 0;
};

// ----------------------------------------------------------------------------
// Metrics (one struct per run; produced by the metrics module)
// ----------------------------------------------------------------------------
// An "errand segment" runs from the tick an errand becomes the agent's
// current target (task spawn or previous errand completion) to the tick it
// completes. Lower bound for a segment: rotation-aware BFS over (cell, ori)
// states from the agent's (loc, ori) at segment start to the errand cell
// (minimum over arrival orientations); edges FW (to walkable neighbor), CR,
// CCR each cost 1 STEP; lb_ticks = lb_steps * max_counter. No delays, no
// other agents in the bound.
struct Metrics {
    // Completed errands per agent per 1000 sim ticks:
    //   total_errands_done / num_agents / (total_ticks / 1000.0)
    double throughput = 0.0;

    // Percentiles (nearest-rank) of per-segment actual_ticks / lb_ticks over
    // all COMPLETED segments. Segments with lb_steps == 0 (already standing
    // on the errand cell) are excluded.
    double stretch_p50 = 0.0;
    double stretch_p90 = 0.0;

    // Agent-ticks with an active goal (goals[i] != -1) and ZERO progress
    // (counter, loc and ori all unchanged this tick -- vetoed, delayed,
    // committed-W-completion-free or idle), divided by agent-ticks with an
    // active goal. Note: a tick that advances the counter of a committed W
    // counts as progress here; W steps are an intentional tool.
    double wait_frac = 0.0;

    // Fraction of agents whose LONGEST streak of consecutive ticks with an
    // active goal and unchanged `loc` reaches >= 30 * max_counter ticks
    // (i.e. 30 planner steps) at least once during the run.
    double stuck30_frac = 0.0;

    // Committed ops discarded at commit points before starting execution,
    // divided by total ops committed over the run (see PlannerOutput).
    double churn_frac = 0.0;

    // Completed CR+CCR steps divided by max(1, completed FW steps).
    double rot_per_cell = 0.0;

    // Episodes whose measured plan() wall time exceeded budget_us.
    int overrun_count = 0;

    // Sum of measured plan() wall microseconds across all episodes
    // (steady_clock; excludes init()).
    std::int64_t compute_us_total = 0;
};

// ============================================================================
// NORMATIVE SEMANTICS -- the rules every arena implementer must honor.
// All file:line references are to the real framework in this repo.
// ============================================================================
//
// 0. GEOMETRY -- integer box model.
//    agentSize is 1.0 in production (driver.cpp:153 default). Every agent is
//    a 1x1 closed box. Only an in-progress FW displaces the box: by
//    counter/max_counter cells along ori (ActionModel.cpp:534-546 -- "Only a
//    forward action in progress produces translational offset; rotations
//    stay in-cell"). All offsets are integer multiples of 1/max_counter, so
//    implement ALL collision tests in integer units of 1/max_counter -- no
//    floats, no epsilon tuning. "Collision" = OPEN-interval overlap on both
//    axes; mere touching is legal (framework epsilon semantics:
//    ActionModel.cpp:160-186 open intervals, 654-658 overlap eps).
//
// 1. TICK PIPELINE (one sim tick, in this exact order):
//    a) If at an episode boundary (tick % episode_ticks == 0): snapshot
//       observed states + goals, call plan() under steady_clock timing,
//       apply overrun penalty (sec. 6), replace per-agent op queues
//       (churn accounting per PlannerOutput contract).
//    b) Delay update (BEFORE actions -- Simulator.cpp:141 calls
//       simulate_delay() before the action loop):
//         (1) decrement every positive delay_remaining, agent index order
//             (DelayGenerator.cpp:125-131);
//         (2) for each agent with delay_remaining == 0, in index order, draw
//             delay_event_draw(delay_rng, delay_p); on hit, immediately draw
//             delay_duration_draw(delay_rng, lo, hi) and set delay_remaining
//             (DelayGenerator.cpp:95-105,133-144). Already-delayed agents are
//             NOT re-drawn (DelayGenerator.cpp:48-60). A duration d yields
//             exactly d forced-W ticks.
//    c) Candidate selection per agent: delayed -> forced W; else mid_action()
//       -> continue current_action; else front of op queue (FW/CR/CCR start,
//       or W step); else W (idle).
//    d) Conflict resolution (sec. 2) decides per agent: proceed or veto.
//    e) Apply: proceeding FW/CR/CCR ticks counter++; on reaching max_counter
//       the loc/ori effect lands, counter -> 0, current_action -> NA, and the
//       op is popped (framework consumes a staged op only when loc/ori
//       actually changed -- Simulator.cpp:214-218). Vetoed/delayed ticks
//       change NOTHING and do NOT consume the op (retried next tick).
//    f) Errand check AFTER movement (CompetitionSystem.cpp:235,
//       TaskManager.cpp:131-160): if loc == current errand cell, advance at
//       most ONE errand per agent per tick (duplicate consecutive errand
//       cells therefore cost one tick each). Finished task -> next task's
//       first errand becomes the goal.
//
// 2. CONFLICT RESOLUTION (mirrors ActionModelWithRotate::step,
//    ActionModel.cpp:670-794):
//    * DETERMINISTIC AGENT-INDEX ORDER: resolve agents 0..n-1
//      (ActionModel.cpp:769-770); no randomness anywhere; ties break by index.
//    * Each agent has a REQUESTED motion (candidate from 1c, one tick of
//      progress) and a STAY box (current box, unmoved).
//    * DIRECTIONAL DEPENDENCY DFS: agent i depends on undecided agent j iff
//      i's requested swept box strictly overlaps j's STAY box
//      (ActionModel.cpp:343-345 -- "i depends on j only if j staying blocks
//      i", which keeps 'j leaves, i follows' chains out of fake cycles).
//      Resolve j first, then re-check i against all DECIDED motions
//      (ActionModel.cpp:325-341). A dependency CYCLE vetoes the requester
//      (ActionModel.cpp:345-359). Veto -> the agent takes a W tick (counter
//      frozen, op retained); the fallback always commits the stay state
//      (ActionModel.cpp:412-420), so resolution can never fail.
//    * Consequences implementers MUST reproduce exactly:
//      (V1) VERTEX BLOCK: FW cannot start into a cell that is some agent's
//           `loc` (unless that occupant is mid-FW out and the creep rule V3
//           admits it) nor into a cell holding any foreign intrusion.
//           Perpendicular contest for an empty cell: the lower-index agent
//           enters on the first tick, the other is vetoed (index order).
//      (V2) SWAP: i in A ->B while j in B -> A is a mutual stay-block cycle;
//           BOTH are vetoed from the first tick, forever.
//      (V3) FOLLOWING: same-tick train movement is legal when the leader
//           moves. Against a delayed/paused leader mid-FW out of cell c, a
//           follower may CREEP: its post-tick intrusion into c (in counter
//           units) may not EXCEED the leader's exit progress; equality
//           (touching) is legal.
//      (V4) CONTESTED EMPTY CELL, OPPOSITE SIDES -- the both-veto wedge:
//           both agents legally begin FW into the same empty cell (their
//           early swept boxes do not overlap) and advance until their
//           intrusions sum to max_counter; from then on EVERY tick vetoes
//           BOTH (the DFS finds the mutual stay-block cycle). The wedge is
//           PERMANENT: there is no back-out action -- once counter > 0 only
//           W pauses an action, any other command continues it
//           (ActionModel.cpp:461-470). Deterministic detail: the lower-index
//           agent ends exactly one counter unit deeper. The arena must
//           reproduce the wedge, never "repair" it; avoiding it is the
//           planner's job (the framework's TPG executor prevents it by
//           per-cell visit ordering -- default_executor.cpp:221-239,360-412 --
//           the arena deliberately has NO such guardian layer).
//      (V5) ROTATION-VETO: a CR/CCR (or W) tick is vetoed when any DECIDED
//           swept box strictly overlaps the rotator's cell box -- rotations
//           are in-cell, so their motion box equals their stay box
//           (ActionModel.cpp:534-535), and the generic collision check
//           applies to them like any motion (ActionModel.cpp:322-341).
//           With size-1.0 agents this fires only from wedge-adjacent
//           geometries (an intruded cell), but the check is NORMATIVE: a
//           vetoed rotation makes no counter progress. Note the executor
//           never gates rotations (default_executor.cpp:347-351 "you can go
//           because it's just rotation") -- gating happens here, in the
//           kinematic layer, not in any scheduler layer.
//      (V6) DELAYED AGENTS BLOCK: a delayed agent is forced to W
//           (Simulator.cpp:174-178), its counter is frozen
//           (ActionModel.cpp:461-468), its `loc` cell stays blocked (location
//           changes only on an FW completion tick, ActionModel.cpp:472-483),
//           and if paused mid-FW its partial intrusion into the target cell
//           persists and blocks/limits entrants per V1/V3.
//
// 3. COMMITTED W (arena decision, documented deviation):
//    The real framework STRIPS W from staged plans (Simulator.cpp:9-21
//    normalize_plan_actions; default_executor.cpp:162-165) -- waits there are
//    emergent, tick-granular STOP outcomes. Track D instead makes W a
//    first-class committed op consuming max_counter ticks (one full planner
//    step), keeping the per-step plan timeline uniform (the framework plans
//    in max_counter-tick steps too: window_size at default_executor.cpp:64).
//    A committed W's counter advances even while the agent is delayed
//    (delay forces W, which is what the op wants; framework analogue: a
//    staged W is consumed by ANY waiting tick, Simulator.cpp:200-207).
//
// 4. OBSERVATION: planners receive observed() states (delay_remaining
//    clamped to 0/1) -- the framework never reveals remaining delay duration
//    (DelayClock.h:13-17). Planners may keep their own streak statistics,
//    exactly like DelayClock does on the real side.
//
// 5. TASKS: lifelong per-agent errand chains, generated deterministically
//    from split_seed(seed, 1). goals[i] is the single current errand cell
//    (PlannerInput exposes no look-ahead; matches the L1-only modifiable
//    surface). Errand completion = grid-location equality at the post-move
//    check, max one advance per tick (TaskManager.cpp:135-158).
//
// 6. BUDGET: plan() wall time is measured with steady_clock in microseconds.
//    elapsed > budget_us increments Metrics::overrun_count AND applies the
//    framework's overrun rule (Simulator.cpp:113-119: one all-agents forced-W
//    tick per exceeded per-tick budget chunk):
//        penalty_ticks = ceil((elapsed_us - budget_us) / tick_us),
//        tick_us       = budget_us / episode_ticks.
//    Penalty ticks are ordinary ticks (delays advance, errands check) in
//    which every agent's candidate is forced W. The new plan is adopted
//    after the penalty (late adoption, CompetitionSystem.cpp:181-237).
//
// 7. EPISODES: episode e covers ticks [e*episode_ticks, (e+1)*episode_ticks).
//    At most floor(episode_ticks / max_counter) ops can complete per agent
//    per episode; commit_len beyond that pads against delays at the price of
//    churn -- that trade-off is part of what the arena measures.
// ============================================================================

}  // namespace arena

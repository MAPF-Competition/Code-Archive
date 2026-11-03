#pragma once
// ============================================================================
// arena_sim.h -- the arena tick loop: delays, counters, episode commits with
// budget enforcement, and the contract's deterministic conflict semantics
// (arena_types.h NORMATIVE SEMANTICS secs. 0-7, rules V1-V6).
//
// Geometry is the contract's integer box model: every quantity below is an
// integer in units of 1/max_counter of a cell ("counter units"); collision
// tests additionally scale by 4 so quarter-tick samples stay integral. No
// floats anywhere in normative code (contract sec. 0).
//
// Collision predicate (derivation, kept here because implementers must be
// able to audit it): boxes move at most 1 counter unit per tick along one
// axis, so the strict-overlap time window of any pair is a single interval
// whose endpoints are multiples of 1/2 tick (relative axis speed <= 2 units).
// Therefore a strict overlap exists somewhere in (0, 1] iff it exists at one
// of t = 1/4, 1/2, 3/4, 1. Sampling those four instants with x4-scaled
// integer coordinates is an EXACT continuous-time test: same-direction
// trains keep a constant gap and pass (V3), approaching pairs are caught at
// t = 1 at the latest, and exact touching at a single instant is legal
// (open intervals, contract sec. 0).
// ============================================================================

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <random>
#include <vector>

#include "arena_types.h"

namespace arena {

// ----------------------------------------------------------------------------
// Trace -- everything arena_metrics.h needs, nothing more
// ----------------------------------------------------------------------------
struct SegmentRecord {
    int agent = -1;
    std::int64_t start_tick = 0;  // tick the errand became the current target
    std::int64_t end_tick = 0;    // tick its completion was detected (stage f)
    int start_loc = -1;           // agent pose at segment start (for the
    int start_ori = 0;            //   rotation-aware lower bound)
    int goal = -1;                // errand cell
};

struct RunTrace {
    // config echo (so metrics needs no SimConfig)
    int num_agents = 0;
    int max_counter = 1;
    std::int64_t total_ticks = 0;
    // task outcomes
    std::int64_t errands_done = 0;
    std::vector<SegmentRecord> segments;  // COMPLETED segments only
    // progress accounting (contract Metrics definitions)
    std::int64_t goal_ticks = 0;         // agent-ticks with an active goal
    std::int64_t no_progress_ticks = 0;  // ... and (loc, ori, counter) unchanged
    std::vector<std::int64_t> max_stuck_streak;  // per agent, ticks, loc-based
    // commit/churn
    std::int64_t ops_committed = 0;
    std::int64_t ops_discarded = 0;
    // action completions
    std::int64_t fw_done = 0;
    std::int64_t rot_done = 0;  // CR + CCR
    // planner accounting
    int overrun_count = 0;
    std::int64_t compute_us_total = 0;
    std::int64_t plan_calls = 0;
    // Ground-truth cell after every executor tick, including the initial
    // cell at index 0. Candidate evaluators use this instead of treating the
    // pre-execution action list as if every action had been realized.
    std::vector<std::vector<int>> location_paths;
    // One flag per executor tick. This distinguishes a true delay/conflict/W
    // hold from the unchanged cell of an in-progress FW or rotation.
    std::vector<std::vector<unsigned char>> waiting_ticks;
    // final ground-truth states (tests / debugging; not used by Metrics)
    std::vector<AgentState> final_states;
};

namespace detail {

// Axis-aligned 1x1 box in counter units, optionally translating one unit
// over the tick. (r_lo, c_lo) is the top-left corner; extent is M units.
struct MovingBox {
    int r_lo = 0, c_lo = 0;
    int vr = 0, vc = 0;  // counter units per tick, in {-1, 0, +1}
};

// Current box of an agent: its cell, displaced by `counter` units along ori
// while an FW is in progress (contract sec. 0; rotations stay in-cell).
inline MovingBox agent_box(const AgentState& s, int cols, int M) {
    MovingBox b;
    b.r_lo = (s.loc / cols) * M;
    b.c_lo = (s.loc % cols) * M;
    if (s.current_action == FW && s.counter > 0) {
        switch (s.ori & 3) {
            case 0: b.c_lo += s.counter; break;  // E
            case 1: b.r_lo += s.counter; break;  // S
            case 2: b.c_lo -= s.counter; break;  // W
            default: b.r_lo -= s.counter; break; // N
        }
    }
    return b;
}

inline void unit_velocity(int ori, int& vr, int& vc) {
    switch (ori & 3) {
        case 0: vr = 0; vc = 1; break;
        case 1: vr = 1; vc = 0; break;
        case 2: vr = 0; vc = -1; break;
        default: vr = -1; vc = 0; break;
    }
}

// Exact continuous-time strict-overlap test over the tick (see file header).
inline bool motions_collide(const MovingBox& a, const MovingBox& b, int M) {
    const int ext = 4 * M;
    for (int s = 1; s <= 4; ++s) {  // t = s/4
        const int a_rlo = 4 * a.r_lo + a.vr * s, a_rhi = a_rlo + ext;
        const int a_clo = 4 * a.c_lo + a.vc * s, a_chi = a_clo + ext;
        const int b_rlo = 4 * b.r_lo + b.vr * s, b_rhi = b_rlo + ext;
        const int b_clo = 4 * b.c_lo + b.vc * s, b_chi = b_clo + ext;
        if (a_rlo < b_rhi && b_rlo < a_rhi && a_clo < b_chi && b_clo < a_chi) {
            return true;
        }
    }
    return false;
}

// Dependency predicate (contract sec. 2): requester's swept ENVELOPE
// (union of its box over t in [0,1]) strictly overlaps the other's STAY box.
inline bool envelope_hits_stay(const MovingBox& m, const MovingBox& stay, int M) {
    const int ext = 4 * M;
    const int e_rlo = 4 * m.r_lo + std::min(0, 4 * m.vr);
    const int e_rhi = 4 * m.r_lo + ext + std::max(0, 4 * m.vr);
    const int e_clo = 4 * m.c_lo + std::min(0, 4 * m.vc);
    const int e_chi = 4 * m.c_lo + ext + std::max(0, 4 * m.vc);
    const int s_rlo = 4 * stay.r_lo, s_rhi = s_rlo + ext;
    const int s_clo = 4 * stay.c_lo, s_chi = s_clo + ext;
    return e_rlo < s_rhi && s_rlo < e_rhi && e_clo < s_chi && s_clo < e_chi;
}

// Agent-index-ordered, direction-dependent DFS (contract sec. 2):
//   * i depends on undecided j iff i's envelope strictly overlaps j's stay
//     box ("only j STAYING blocks i" keeps leave-and-follow chains acyclic).
//   * dependency cycle (j already on the DFS stack) vetoes the requester.
//   * once dependencies are decided, i is checked against ALL decided
//     motions (proceeders move, vetoed agents stay); any collision vetoes i.
//   * stays (W / rotation / delayed / idle) have envelope == own box which
//     never strictly overlaps another stay (tick-start invariant), so they
//     skip the dependency scan but still take the final check (V5 normative).
struct ConflictResolver {
    enum Status : std::uint8_t { UNDECIDED = 0, ONSTACK = 1, PROCEED = 2, VETO = 3 };
    int n = 0;
    int M = 1;
    std::vector<MovingBox> stay;    // velocity always 0
    std::vector<MovingBox> motion;  // requested motion (== stay if not moving)
    std::vector<std::uint8_t> moving;
    std::vector<std::uint8_t> status;

    void resolve(int i) {
        if (status[static_cast<size_t>(i)] >= PROCEED) return;
        status[static_cast<size_t>(i)] = ONSTACK;
        if (moving[static_cast<size_t>(i)] != 0) {
            for (int j = 0; j < n; ++j) {  // index order: deterministic
                if (j == i) continue;
                const std::uint8_t sj = status[static_cast<size_t>(j)];
                if (sj == UNDECIDED) {
                    if (envelope_hits_stay(motion[static_cast<size_t>(i)],
                                           stay[static_cast<size_t>(j)], M)) {
                        resolve(j);
                    }
                } else if (sj == ONSTACK) {
                    if (envelope_hits_stay(motion[static_cast<size_t>(i)],
                                           stay[static_cast<size_t>(j)], M)) {
                        status[static_cast<size_t>(i)] = VETO;  // cycle: veto requester
                        return;
                    }
                }
            }
        }
        // Final check against every DECIDED motion.
        const MovingBox& mine = motion[static_cast<size_t>(i)];
        for (int j = 0; j < n; ++j) {
            if (j == i) continue;
            const std::uint8_t sj = status[static_cast<size_t>(j)];
            if (sj == PROCEED) {
                if (motions_collide(mine, motion[static_cast<size_t>(j)], M)) {
                    status[static_cast<size_t>(i)] = VETO;
                    return;
                }
            } else if (sj == VETO) {
                if (motions_collide(mine, stay[static_cast<size_t>(j)], M)) {
                    status[static_cast<size_t>(i)] = VETO;
                    return;
                }
            }
        }
        status[static_cast<size_t>(i)] = PROCEED;
    }
};

inline std::int64_t ceil_div(std::int64_t a, std::int64_t b) {
    return (a + b - 1) / b;
}

}  // namespace detail

// ----------------------------------------------------------------------------
// run_sim -- one full deterministic run of one planner on one instance.
// ----------------------------------------------------------------------------
// TaskSourceT must provide `Task next_task(int agent)` (e.g. arena_maps.h
// TaskStream; a template keeps the sim decoupled from the map module).
// `start` comes from make_start_states() or a hand-built test scenario.
template <typename TaskSourceT>
RunTrace run_sim(const Grid& grid, const SimConfig& cfg,
                 std::vector<AgentState> states, TaskSourceT& tasks,
                 Planner& planner) {
    using Clock = std::chrono::steady_clock;
    const int n = static_cast<int>(states.size());
    const int M = cfg.max_counter;
    assert(n > 0);
    assert(M > 0);
    assert(cfg.episode_ticks > 0);
    assert(cfg.commit_len >= 1);
    assert(cfg.budget_us > 0 && "use a huge budget for 'unbudgeted' runs");
    assert(cfg.delay_dur_lo >= 1 && cfg.delay_dur_lo <= cfg.delay_dur_hi);
    for (const AgentState& s : states) {
        // Mid-action starts (Phase 3.2 in-flight fidelity): the executor
        // hands the planner states mid-op, so a start may resume an
        // irreversible action exactly like a mid-run continuation. A
        // counter of 0 must still carry NA — a stale current_action would
        // resurrect an already-completed op.
        assert(grid.walkable(s.loc));
        assert(s.counter == 0 ? s.current_action == NA
                              : (s.counter < M && s.current_action != NA));
    }

    planner.init(grid, n, cfg);  // unbudgeted by contract

    // mt19937 seeding uses the seed value mod 2^32 (standard); mask explicitly.
    std::mt19937 delay_rng(
        static_cast<std::uint32_t>(split_seed(cfg.seed, 0)));  // stream 0

    // Per-agent op queues. Invariant: counter > 0  =>  head < q.size() and
    // q[head] == current_action (the in-flight, irreversible op stays at the
    // queue front and is popped only on its completion tick -- contract 1e).
    // Mid-action starts seed their in-flight op at the queue front so plan
    // adoption and candidate selection see the same invariant a mid-run
    // agent upholds.
    std::vector<std::vector<Action>> q(static_cast<size_t>(n));
    std::vector<size_t> head(static_cast<size_t>(n), 0);
    for (int i = 0; i < n; ++i) {
        if (states[static_cast<size_t>(i)].counter > 0) {
            q[static_cast<size_t>(i)].push_back(
                states[static_cast<size_t>(i)].current_action);
        }
    }

    // Tasks / goals (lifelong; goal == -1 never happens but is kept legal).
    std::vector<Task> cur_task;
    std::vector<int> goal(static_cast<size_t>(n), -1);
    cur_task.reserve(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
        cur_task.push_back(tasks.next_task(i));
        goal[static_cast<size_t>(i)] = cur_task[static_cast<size_t>(i)].next_errand();
    }

    RunTrace tr;
    tr.num_agents = n;
    tr.max_counter = M;
    tr.total_ticks = cfg.total_ticks;
    tr.max_stuck_streak.assign(static_cast<size_t>(n), 0);
    tr.location_paths.resize(static_cast<size_t>(n));
    tr.waiting_ticks.resize(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
        std::vector<int>& path = tr.location_paths[static_cast<size_t>(i)];
        path.reserve(static_cast<size_t>(cfg.total_ticks + 1));
        path.push_back(states[static_cast<size_t>(i)].loc);
        tr.waiting_ticks[static_cast<size_t>(i)].reserve(
            static_cast<size_t>(cfg.total_ticks));
    }

    std::vector<SegmentRecord> open_seg(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
        SegmentRecord& sg = open_seg[static_cast<size_t>(i)];
        sg.agent = i;
        // Fencepost: for mid-run segments start_tick is the PREVIOUS errand's
        // completion tick, i.e. the tick BEFORE the first acting tick, so
        // end_tick - start_tick counts acting ticks. Spawn segments act on
        // tick 0 already, so they start at -1 -- otherwise their span
        // undercounts by one tick and stretch ratios < 1.0 appear, violating
        // the contract's true-lower-bound guarantee (arena_types.h:280-284).
        sg.start_tick = -1;
        sg.start_loc = states[static_cast<size_t>(i)].loc;
        sg.start_ori = states[static_cast<size_t>(i)].ori;
        sg.goal = goal[static_cast<size_t>(i)];
    }
    std::vector<std::int64_t> streak(static_cast<size_t>(n), 0);

    // Deferred plan adoption (overrun penalty, contract sec. 6).
    std::vector<std::vector<Action>> pending(static_cast<size_t>(n));
    bool pending_valid = false;
    std::int64_t forced_until = 0;  // ticks < forced_until are all-forced-W

    std::vector<AgentState> obs(static_cast<size_t>(n));
    std::vector<int> goals_snap(static_cast<size_t>(n));

    for (std::int64_t tick = 0; tick < cfg.total_ticks; ++tick) {
        // ---- (a) episode boundary: plan under the budget --------------------
        if (tick % cfg.episode_ticks == 0) {
            const std::int64_t episode = tick / cfg.episode_ticks;
            for (int i = 0; i < n; ++i) {
                obs[static_cast<size_t>(i)] = states[static_cast<size_t>(i)].observed();
                goals_snap[static_cast<size_t>(i)] = goal[static_cast<size_t>(i)];
            }
            PlannerInput in;
            in.grid = &grid;
            in.states = &obs;
            in.goals = &goals_snap;
            in.budget_us = cfg.budget_us;
            in.episode_commit_len = cfg.commit_len;
            in.rng_seed = split_seed(cfg.seed, 1000 + static_cast<std::uint64_t>(episode));

            const Clock::time_point t0 = Clock::now();
            PlannerOutput out = planner.plan(in);
            const std::int64_t elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
                                             Clock::now() - t0)
                                             .count();
            tr.compute_us_total += elapsed;
            ++tr.plan_calls;

            // A pending plan that was never adopted (penalty spanned a whole
            // episode) is wholly discarded: all its ops count as churn.
            if (pending_valid) {
                for (int i = 0; i < n; ++i) {
                    tr.ops_discarded +=
                        static_cast<std::int64_t>(pending[static_cast<size_t>(i)].size());
                }
            }
            // Normative clamping (PlannerOutput contract): missing/empty row
            // -> {W}; truncate to commit_len; NA -> W. Never a crash.
            for (int i = 0; i < n; ++i) {
                std::vector<Action>& row = pending[static_cast<size_t>(i)];
                row.clear();
                if (static_cast<size_t>(i) < out.ops.size()) {
                    const std::vector<Action>& src = out.ops[static_cast<size_t>(i)];
                    const size_t len =
                        std::min(src.size(), static_cast<size_t>(cfg.commit_len));
                    for (size_t k = 0; k < len; ++k) {
                        const Action a = src[k];
                        row.push_back((a == FW || a == CR || a == CCR) ? a : W);
                    }
                }
                if (row.empty()) row.push_back(W);
                tr.ops_committed += static_cast<std::int64_t>(row.size());
            }
            pending_valid = true;

            std::int64_t penalty = 0;
            if (elapsed > cfg.budget_us) {
                ++tr.overrun_count;
                const std::int64_t tick_us =
                    std::max<std::int64_t>(1, cfg.budget_us / cfg.episode_ticks);
                penalty = detail::ceil_div(elapsed - cfg.budget_us, tick_us);
            }
            forced_until = tick + penalty;
        }

        // ---- late adoption (immediately at the boundary when penalty == 0) --
        if (pending_valid && tick >= forced_until) {
            for (int i = 0; i < n; ++i) {
                std::vector<Action>& qi = q[static_cast<size_t>(i)];
                const size_t h = head[static_cast<size_t>(i)];
                const bool started = states[static_cast<size_t>(i)].counter > 0;
                const std::int64_t unstarted = static_cast<std::int64_t>(qi.size() - h) -
                                               (started ? 1 : 0);
                tr.ops_discarded += unstarted;  // churn: replaced before starting
                std::vector<Action> fresh;
                fresh.reserve((started ? 1u : 0u) + pending[static_cast<size_t>(i)].size());
                if (started) fresh.push_back(qi[h]);  // irreversible in-flight op
                for (Action a : pending[static_cast<size_t>(i)]) fresh.push_back(a);
                qi = std::move(fresh);
                head[static_cast<size_t>(i)] = 0;
            }
            pending_valid = false;
        }
        const bool global_forced_w = pending_valid;  // overrun penalty tick

        // ---- (b) delay update: decrement pass, then draw pass ---------------
        for (int i = 0; i < n; ++i) {
            AgentState& s = states[static_cast<size_t>(i)];
            if (s.delay_remaining > 0) --s.delay_remaining;
        }
        for (int i = 0; i < n; ++i) {
            AgentState& s = states[static_cast<size_t>(i)];
            if (s.delay_remaining == 0 &&
                delay_event_draw(delay_rng, cfg.delay_p)) {
                s.delay_remaining =
                    delay_duration_draw(delay_rng, cfg.delay_dur_lo, cfg.delay_dur_hi);
            }
        }

        // ---- (c) candidate selection ----------------------------------------
        detail::ConflictResolver cr;
        cr.n = n;
        cr.M = M;
        cr.stay.resize(static_cast<size_t>(n));
        cr.motion.resize(static_cast<size_t>(n));
        cr.moving.assign(static_cast<size_t>(n), 0);
        cr.status.assign(static_cast<size_t>(n), detail::ConflictResolver::UNDECIDED);
        std::vector<Action> cand(static_cast<size_t>(n), W);
        std::vector<std::uint8_t> forced(static_cast<size_t>(n), 0);
        std::vector<std::uint8_t> from_queue(static_cast<size_t>(n), 0);

        for (int i = 0; i < n; ++i) {
            const AgentState& s = states[static_cast<size_t>(i)];
            cr.stay[static_cast<size_t>(i)] = detail::agent_box(s, grid.cols, M);
            cr.motion[static_cast<size_t>(i)] = cr.stay[static_cast<size_t>(i)];
            Action a = W;
            if (global_forced_w || s.is_delayed()) {
                forced[static_cast<size_t>(i)] = 1;  // forced W (delay / penalty)
            } else if (s.counter > 0) {
                a = s.current_action;  // irreversible continuation
                from_queue[static_cast<size_t>(i)] = 1;
            } else if (head[static_cast<size_t>(i)] < q[static_cast<size_t>(i)].size()) {
                a = q[static_cast<size_t>(i)][head[static_cast<size_t>(i)]];
                from_queue[static_cast<size_t>(i)] = 1;
            }  // else: idle wait
            cand[static_cast<size_t>(i)] = a;
            if (forced[static_cast<size_t>(i)] == 0 && a == FW) {
                if (grid.neighbor(s.loc, s.ori) < 0) {
                    // FW into a wall / off-grid: contract is silent; the arena
                    // vetoes it every tick (op retained -- the planner pays
                    // until the next commit replaces it). It never starts, so
                    // it stays replaceable.
                    cr.status[static_cast<size_t>(i)] = detail::ConflictResolver::VETO;
                } else {
                    cr.moving[static_cast<size_t>(i)] = 1;
                    detail::unit_velocity(s.ori, cr.motion[static_cast<size_t>(i)].vr,
                                          cr.motion[static_cast<size_t>(i)].vc);
                }
            }
        }

        // ---- (d) conflict resolution ----------------------------------------
        for (int i = 0; i < n; ++i) cr.resolve(i);

        // ---- (e) apply --------------------------------------------------------
        std::vector<int> prev_loc(static_cast<size_t>(n));
        std::vector<unsigned char> waiting_this_tick(
            static_cast<size_t>(n), 0);
        for (int i = 0; i < n; ++i) {
            AgentState& s = states[static_cast<size_t>(i)];
            prev_loc[static_cast<size_t>(i)] = s.loc;
            const int prev_ori = s.ori;
            const int prev_counter = s.counter;

            const bool vetoed = cr.status[static_cast<size_t>(i)] ==
                                detail::ConflictResolver::VETO;
            const bool waiting_tick = forced[static_cast<size_t>(i)] != 0 || vetoed ||
                                      (cand[static_cast<size_t>(i)] == W &&
                                       from_queue[static_cast<size_t>(i)] == 0);
            waiting_this_tick[static_cast<size_t>(i)] =
                static_cast<unsigned char>(waiting_tick);
            bool advance = false;
            Action act = NA;
            if (!waiting_tick) {
                act = cand[static_cast<size_t>(i)];
                advance = from_queue[static_cast<size_t>(i)] != 0;
            } else {
                // Contract sec. 3: a committed W is consumed by ANY waiting
                // tick (delay, veto, overrun penalty) -- its counter advances
                // even while delay_remaining > 0. FW/CR/CCR stay frozen.
                const size_t h = head[static_cast<size_t>(i)];
                if (h < q[static_cast<size_t>(i)].size() &&
                    q[static_cast<size_t>(i)][h] == W &&
                    (s.counter > 0 ? s.current_action == W : true)) {
                    act = W;
                    advance = true;
                }
            }
            if (advance) {
                ++s.counter;
                s.current_action = act;
                if (s.counter == M) {  // completion tick: effect lands, op pops
                    if (act == FW) {
                        const int nxt = grid.neighbor(s.loc, s.ori);
                        assert(nxt >= 0);
                        s.loc = nxt;
                        ++tr.fw_done;
                    } else if (act == CR) {
                        s.ori = (s.ori + 1) & 3;
                        ++tr.rot_done;
                    } else if (act == CCR) {
                        s.ori = (s.ori + 3) & 3;
                        ++tr.rot_done;
                    }  // W: no state effect
                    s.counter = 0;
                    s.current_action = NA;
                    ++head[static_cast<size_t>(i)];
                }
            }

            // ---- per-tick metrics accounting (contract Metrics fields) ------
            const bool goal_active = goal[static_cast<size_t>(i)] >= 0;
            if (goal_active) {
                ++tr.goal_ticks;
                const bool progressed = s.loc != prev_loc[static_cast<size_t>(i)] ||
                                        s.ori != prev_ori || s.counter != prev_counter;
                if (!progressed) ++tr.no_progress_ticks;
            }
            if (goal_active && s.loc == prev_loc[static_cast<size_t>(i)]) {
                std::int64_t& st = streak[static_cast<size_t>(i)];
                ++st;
                tr.max_stuck_streak[static_cast<size_t>(i)] =
                    std::max(tr.max_stuck_streak[static_cast<size_t>(i)], st);
            } else {
                streak[static_cast<size_t>(i)] = 0;
            }
        }

        // ---- (f) errand check: at most ONE advance per agent per tick --------
        for (int i = 0; i < n; ++i) {
            if (goal[static_cast<size_t>(i)] < 0) continue;
            if (states[static_cast<size_t>(i)].loc != goal[static_cast<size_t>(i)]) continue;
            ++tr.errands_done;
            SegmentRecord done = open_seg[static_cast<size_t>(i)];
            done.end_tick = tick;
            tr.segments.push_back(done);
            Task& tk = cur_task[static_cast<size_t>(i)];
            ++tk.next_idx;
            if (tk.finished()) tk = tasks.next_task(i);  // lifelong refill
            goal[static_cast<size_t>(i)] = tk.next_errand();
            SegmentRecord& sg = open_seg[static_cast<size_t>(i)];
            sg.agent = i;
            sg.start_tick = tick;
            sg.start_loc = states[static_cast<size_t>(i)].loc;
            sg.start_ori = states[static_cast<size_t>(i)].ori;
            sg.goal = goal[static_cast<size_t>(i)];
        }
        for (int i = 0; i < n; ++i) {
            tr.location_paths[static_cast<size_t>(i)].push_back(
                states[static_cast<size_t>(i)].loc);
            tr.waiting_ticks[static_cast<size_t>(i)].push_back(
                waiting_this_tick[static_cast<size_t>(i)]);
        }
    }

    tr.final_states = std::move(states);
    return tr;
}

}  // namespace arena

#pragma once
// Windowed, orientation-aware PIBT that turns the proven cell-space kernel into
// collision-free LoRR action sequences.
//
// The cell kernel (core/pibt.h, validated end-to-end by the microsim: 20/20
// tasks, zero vertex/swap violations) decides each agent's next CELL from a
// distance-to-goal heuristic and a priority order. Production adds the twist
// the microsim lacks: agents carry an orientation and a move costs a rotation
// unless the agent already faces the target cell. Each planned cell is
// DECOMPOSED into one action for this tick:
//   * facing the target cell -> FW  (occupies the target this tick)
//   * not facing it          -> CR/CCR toward it (stays this tick)
//   * target == current cell -> W
//
// A rotation keeps the agent in place, which alone would break the kernel's
// vertex/swap guarantee: a train link the kernel expected to VACATE its cell
// instead rotates and STAYS, so a follower moving in would collide. The
// train-resolution pass demotes any mover whose target cell is still held by a
// non-mover, cascading to a fixpoint. The result is that the actually-emitted
// FW moves are vertex- and swap-disjoint by construction.
//
// The single-tick step is forward-simulated `steps` times to fill the planner's
// multi-tick commit window (framework runs plan-while-execute and executes the
// committed actions until the next plan lands, CompetitionSystem
// "move from previous plans").
//
// Determinism: priority order is a stable sort on (distance desc, id); the
// kernel is deterministic; train resolution scans agents in id order. No RNG,
// no wall-clock, single-threaded -> byte-identical regardless of thread count.
#include <algorithm>
#include <cassert>
#include <cstdint>
#include <vector>

#include "../core/grid.h"
#include "../core/pibt.h"
#include "../core/types.h"
#include "goal_heuristic.h"

namespace rovnou {

class LivePibt {
  public:
    // The framework replans every ~10 ticks and each non-wait action costs
    // `agentCounter` (3) ticks, so only the head of the horizon is ever
    // executed. Counting forwards over the whole horizon reported a moving
    // fleet while the executor received nothing: maze read `moved=42` for 300
    // straight plan calls with ZERO forward actions reaching it (run total
    // 15,996 vs 3,617 actually emitted). Report the executed step separately,
    // and surface the two livelock signatures as first-class counters.
    struct Counters {
        int committed_moves = 0;     // forwards at step 0 (guaranteed executed)
        int planned_moves = 0;       // forwards over the horizon (aspirational)
        int frozen_agents = 0;       // active agents whose horizon is all W
        int rotate_oscillation = 0;  // active agents that rotate and undo it
    };

    // Pure: derives every counter from the emitted actions. Parked agents are
    // excluded -- a parked agent waiting is policy, not a livelock.
    static Counters summarize(const std::vector<std::vector<ActionKind>>& acts,
                              const std::vector<char>& active) {
        Counters c;
        for (std::size_t a = 0; a < acts.size(); ++a) {
            if (a < active.size() && active[a] == 0) continue;
            const std::vector<ActionKind>& row = acts[a];
            if (row.empty()) continue;
            if (row[0] == ActionKind::kForward) ++c.committed_moves;
            // A turn is undone only when the opposite turn follows it with NO
            // forward step in between. Turning right, walking, then turning
            // left is ordinary navigation, not the 3-tick-per-turn waste that
            // froze maze (`C 3, R 3, W 4`, orientation unchanged 400 ticks on).
            bool all_wait = true, undo = false;
            ActionKind last_turn = ActionKind::kWait;
            for (ActionKind k : row) {
                if (k == ActionKind::kForward) {
                    ++c.planned_moves;
                    last_turn = ActionKind::kWait;  // progress resets the turn
                }
                if (k != ActionKind::kWait) all_wait = false;
                const bool cw = k == ActionKind::kRotateClockwise;
                const bool ccw = k == ActionKind::kRotateCounterClockwise;
                if (cw || ccw) {
                    if ((cw && last_turn == ActionKind::kRotateCounterClockwise) ||
                        (ccw && last_turn == ActionKind::kRotateClockwise)) {
                        undo = true;
                    }
                    last_turn = k;
                }
            }
            if (all_wait) ++c.frozen_agents;
            if (undo) ++c.rotate_oscillation;
        }
        return c;
    }

    struct Plan {
        std::vector<std::vector<ActionKind>> actions;  // [agent][step]
        long long work = 0;
        int failed_roots = 0;  // summed over the window
        // `moved` is retained as the EXECUTED measure (== committed_moves).
        int moved = 0;
        int committed_moves = 0;
        int planned_moves = 0;
        int frozen_agents = 0;
        int rotate_oscillation = 0;
        // Step-0 executability against a SEQUENTIAL executor: a TPG can only
        // start a chain whose head moves into a currently EMPTY cell. Movers
        // that form a cycle (every target held by another mover) are legal in
        // simultaneous-move PIBT and IMPOSSIBLE for the executor, which deletes
        // the whole staged tail (default_executor.cpp: resize(action_index)).
        int step0_movers = 0;
        int step0_head_movers = 0;  // target cell currently unoccupied
        // PIBT solves in CELL space; an agent that is not already facing the
        // cell PIBT gave it cannot move -- it rotates (3 ticks) and its
        // followers are demoted behind it. `pibt_wants` counts PIBT's decision,
        // `movers_pre` counts what survives the facing filter.
        int step0_pibt_wants = 0;
        int step0_movers_pre = 0;   // before the executor-compatible filter
        int step0_demoted = 0;      // movers the filter refused
        std::vector<char> step0_demoted_mask;  // per agent, for region telemetry
        // Congestion-price diagnostics (only counted when a region price is
        // installed). They separate REROUTE from BRAKE: a price that reroutes
        // swaps one progressing cell for another, while a price that brakes
        // turns a progressing cell into a wait. `failed_roots` alone cannot
        // tell these apart -- it falls either way.
        int price_changed_action = 0;   // priced argmin != unpriced argmin
        int price_changed_to_wait = 0;  // unpriced progressed, priced stays put
        int price_decisions = 0;        // active-agent decisions examined
        // Active agents whose oriented field the field budget refused; they
        // scored on the legacy cell-distance heuristic for this whole call.
        int ori_degraded = 0;
    };

    // pos/ori/goal indexed by agent. active[a]==0 -> agent parks (emits W and
    // acts as a static obstacle for everyone else). `steps` >= 1.
    //
    // `waypoint` (optional) is the guide-supplied cell each agent should CHASE
    // instead of its distant goal; kNoCell for an agent means "route on the raw
    // goal". Only the routing objective moves -- PIBT's PRIORITY still ranks by
    // true remaining distance to the goal, because that is the agent's actual
    // remaining work and every agent's waypoint is deliberately near. Passing
    // nullptr is byte-identical to the guideless route.
    static Plan plan(const Grid& grid, GoalHeuristic& heur,
                     const std::vector<Cell>& pos,
                     const std::vector<std::int8_t>& ori,
                     const std::vector<Cell>& goal,
                     const std::vector<char>& active, int steps,
                     long long work_limit,
                     const std::vector<Cell>* waypoint = nullptr,
                     bool exec_compatible = false, bool rot_commit = false,
                     bool head_only = false, bool turn_cost = false,
                     bool ori_h = false) {
        const int n = static_cast<int>(pos.size());
        // Caller contract: the four per-agent arrays are all sized n.
        assert(ori.size() == pos.size() && goal.size() == pos.size() &&
               active.size() == pos.size());
        assert(waypoint == nullptr || waypoint->size() == pos.size());
        // Routing target: the waypoint when one was supplied, else the goal.
        std::vector<Cell> target = goal;
        if (waypoint != nullptr) {
            for (int i = 0; i < n; ++i) {
                const Cell wp = (*waypoint)[static_cast<size_t>(i)];
                if (wp != kNoCell) target[static_cast<size_t>(i)] = wp;
            }
        }
        const int horizon = std::max(1, steps);
        Plan out;
        out.actions.assign(
            static_cast<size_t>(n),
            std::vector<ActionKind>(static_cast<size_t>(horizon),
                                    ActionKind::kWait));
        out.step0_demoted_mask.assign(static_cast<size_t>(n), 0);

        // Which agents may use h(cell,ori)? Decided ONCE per call, in agent-id
        // order, before any scoring: asking materialises the field and charges
        // the plan's field budget, so the answer must not depend on the order
        // PIBT happens to evaluate candidates in. The budget only shrinks, so
        // an agent refused here stays refused for the whole call -- its score
        // never switches units mid-plan.
        // Scoring reads the TARGET field and priority reads the GOAL field, so
        // an agent is oriented only when both exist (they are the same cell
        // unless a guide waypoint is in play).
        std::vector<char> ori_ready(static_cast<size_t>(n), 0);
        if (ori_h) {
            for (int i = 0; i < n; ++i) {
                const size_t ai = static_cast<size_t>(i);
                if (!active[ai]) continue;
                const bool ok = heur.oriented_available(target[ai]) &&
                                (target[ai] == goal[ai] ||
                                 heur.oriented_available(goal[ai]));
                ori_ready[ai] = ok ? 1 : 0;
                if (!ok) ++out.ori_degraded;
            }
        }

        std::vector<Cell> cur = pos;
        std::vector<std::int8_t> cori = ori;
        // -1 = not turning. Otherwise the orientation the agent committed to
        // reach; it keeps turning that way until it faces it.
        std::vector<std::int8_t> rot_goal(static_cast<size_t>(n), -1);
        for (int s = 0; s < horizon; ++s) {
            step_once(grid, heur, cur, cori, goal, target, active,
                      work_limit, out, s, exec_compatible, rot_commit,
                      rot_goal, head_only, turn_cost, ori_ready);
        }
        const Counters counters = summarize(out.actions, active);
        out.committed_moves = counters.committed_moves;
        out.planned_moves = counters.planned_moves;
        out.frozen_agents = counters.frozen_agents;
        out.rotate_oscillation = counters.rotate_oscillation;
        out.moved = counters.committed_moves;
        return out;
    }

  private:
    static int dir_between(const Grid& g, Cell from, Cell to) {
        // Decode via (row,col) deltas, not the raw index delta: on a 1-column
        // grid a vertical step has |index delta| == 1, aliasing E/W, which
        // would misclassify the move and emit an FW into a wall. Row/col
        // deltas are unambiguous for any grid shape.
        const int dr = to / g.cols - from / g.cols;
        const int dc = to % g.cols - from % g.cols;
        if (dr == 0 && dc == 1) return 0;   // E
        if (dr == 1 && dc == 0) return 1;   // S
        if (dr == 0 && dc == -1) return 2;  // W
        if (dr == -1 && dc == 0) return 3;  // N
        return -1;                          // not 4-adjacent
    }

    static ActionKind rotate_toward(int cur_ori, int target_dir) {
        const int diff = ((target_dir - cur_ori) % 4 + 4) % 4;
        if (diff == 0) return ActionKind::kWait;
        if (diff == 3) return ActionKind::kRotateCounterClockwise;
        return ActionKind::kRotateClockwise;  // diff 1 (one step) or 2 (take CR)
    }

    static int turn_count(int cur_ori, int target_dir) {
        const int diff = ((target_dir - cur_ori) % 4 + 4) % 4;
        if (diff == 3) return 1;
        return diff;
    }

    // `goal` ranks priority (true remaining work); `target` is what each agent
    // routes toward (its guide waypoint, or the goal when unguided).
    static void step_once(const Grid& g, GoalHeuristic& heur,
                          std::vector<Cell>& cur,
                          std::vector<std::int8_t>& cori,
                          const std::vector<Cell>& goal,
                          const std::vector<Cell>& target,
                          const std::vector<char>& active, long long work_limit,
                          Plan& out, int step, bool exec_compatible,
                          bool rot_commit, std::vector<std::int8_t>& rot_goal,
                          bool head_only, bool turn_cost,
                          const std::vector<char>& ori_ready) {
        const int n = static_cast<int>(cur.size());

        // Priority ranks by remaining work toward the GOAL. An agent whose
        // oriented field was refused ranks by cell distance -- its own unit,
        // consistently -- which is only a within-fleet ordering anyway.
        std::vector<std::int32_t> hgoal(static_cast<size_t>(n));
        for (int i = 0; i < n; ++i) {
            const size_t ii = static_cast<size_t>(i);
            if (!active[ii]) {
                hgoal[ii] = 0;
                continue;
            }
            hgoal[ii] = ori_ready[ii]
                            ? heur.distance_oriented(cur[ii], cori[ii],
                                                     goal[ii])
                            : heur.distance(cur[ii], goal[ii]);
        }
        std::vector<AgentId> order(static_cast<size_t>(n));
        for (int i = 0; i < n; ++i) order[static_cast<size_t>(i)] = i;
        std::stable_sort(order.begin(), order.end(), [&](AgentId a, AgentId b) {
            const std::int32_t ha = hgoal[static_cast<size_t>(a)];
            const std::int32_t hb = hgoal[static_cast<size_t>(b)];
            if (ha != hb) return ha > hb;
            return a < b;
        });

        auto neighbors = [&](Cell c, Cell nb[4]) { return g.neighbors(c, nb); };
        // Orientation-aware heuristic: distance-to-goal dominates (weight
        // kDistW) so a strictly-closer cell always wins, and the immediate
        // rotation cost (0/1/2 quarter-turns to face the candidate) breaks ties
        // and gently prefers continuing in the current heading. This matches
        // the LoRR tick model (a turn costs a tick just like a move) and cuts
        // the wasted rotations a pure cell-distance heuristic leaves on the
        // table.
        constexpr int kDistW = 4;
        // A wait is one action, in the same unit h_ori counts (a quarter-turn
        // and a forward each cost one). Only the oriented score is in that
        // unit; the legacy score weights cells by kDistW and has its own
        // strict descent (a closer cell always scores lower).
        constexpr int kWaitCost = 1;
        // A quarter-turn and a forward both cost `agentCounter` (3) ticks, so a
        // turn must be priced like a CELL, not like a tie-break. With the legacy
        // weight of 1 the turn was worth a quarter of a cell and PIBT routinely
        // aimed an agent at the cell behind it: 22.9% of its decisions then died
        // in the facing filter (pibt_wants 361 -> movers_pre 278 on random).
        const int rot_w = turn_cost ? kDistW : 1;
        auto h = [&](AgentId a, Cell c) -> int {
            const size_t ai = static_cast<size_t>(a);
            if (!active[ai]) {
                // Parked: strongly prefer staying so the kernel treats it as a
                // static obstacle rather than shuffling it around.
                return c == cur[ai] ? 0 : (1 << 28);
            }
            if (ori_ready[ai]) {
                // Candidate score = total actions still owed if the agent goes
                // to `c`: the turns to face it, the step itself, and h_ori from
                // where it lands. STAY is scored the same way -- it is an
                // action, it burns a tick, and it buys nothing:
                //     stay = kWaitCost + h_ori(u, o)
                // Without that tick the two are identical, because h_ori's own
                // Bellman equation says h_ori(u,o) == min over c of the move
                // score. Ties then go to the lower cell id and the fleet stops
                // (measured: 400 frozen, 7 tasks / 1000 ticks on random). With
                // it, the best move wins by exactly one -- and an agent facing
                // the wrong way cannot dodge the rotation it owes, because that
                // rotation is inside h_ori(u,o) too.
                if (c == cur[ai]) {
                    const std::int32_t stay =
                        heur.distance_oriented(cur[ai], cori[ai], target[ai]);
                    if (stay >= GoalHeuristic::kUnreach) {
                        return GoalHeuristic::kUnreach;
                    }
                    return static_cast<int>(stay) + kWaitCost;
                }
                const int d = dir_between(g, cur[ai], c);
                if (d < 0) return GoalHeuristic::kUnreach;
                const std::int32_t edge = heur.step_cost(cur[ai], c);
                const std::int32_t tail = heur.distance_oriented(c, d, target[ai]);
                if (edge >= GoalHeuristic::kUnreach ||
                    tail >= GoalHeuristic::kUnreach) {
                    return GoalHeuristic::kUnreach;
                }
                return turn_count(cori[ai], d) + static_cast<int>(edge + tail);
            }
            const std::int32_t base = heur.distance(c, target[ai]);
            // Unreachable returns the sentinel unweighted (early-out also keeps
            // base*kDistW from ever seeing a value near kUnreach where it could
            // overflow int; real BFS distances are tiny).
            if (base >= GoalHeuristic::kUnreach) return static_cast<int>(base);
            int rot = 0;
            if (c != cur[ai]) {
                const int d = dir_between(g, cur[ai], c);
                if (d >= 0) {
                    const int diff = ((d - cori[ai]) % 4 + 4) % 4;
                    rot = diff == 3 ? 1 : diff;  // 0, 1, or 2 quarter-turns
                }
            }
            return static_cast<int>(base) * kDistW + rot * rot_w;
        };

        // Before PIBT runs, ask of each agent in isolation: does the price
        // change which cell it wants, and if so, does it change it to a WAIT?
        // Collision resolution is deliberately excluded so the objective
        // injection is measured on its own.
        if (heur.region_price_active()) {
            // The unpriced score must differ from the priced one ONLY by the
            // price: same kDistW weighting, same rotation tie-break. Scoring it
            // as a raw distance instead made this counter measure the rotation
            // term, which a lambda=0 parity run exposed (it reported thousands
            // of "price changed the action" when the price was identically 0).
            auto hb = [&](AgentId a, Cell c) -> int {  // same weights as `h`
                const size_t ai = static_cast<size_t>(a);
                if (ori_ready[ai]) {
                    if (c == cur[ai]) {
                        const std::int32_t stay = heur.distance_oriented_base(
                            cur[ai], cori[ai], target[ai]);
                        if (stay >= GoalHeuristic::kUnreach) {
                            return GoalHeuristic::kUnreach;
                        }
                        return static_cast<int>(stay) + kWaitCost;
                    }
                    const int d = dir_between(g, cur[ai], c);
                    if (d < 0) return GoalHeuristic::kUnreach;
                    const std::int32_t edge = heur.step_cost_base(cur[ai], c);
                    const std::int32_t tail =
                        heur.distance_oriented_base(c, d, target[ai]);
                    if (edge >= GoalHeuristic::kUnreach ||
                        tail >= GoalHeuristic::kUnreach) {
                        return GoalHeuristic::kUnreach;
                    }
                    return turn_count(cori[ai], d) +
                           static_cast<int>(edge + tail);
                }
                const std::int32_t base = heur.distance_base(c, target[ai]);
                if (base >= GoalHeuristic::kUnreach) return static_cast<int>(base);
                int rot = 0;
                if (c != cur[ai]) {
                    const int d = dir_between(g, cur[ai], c);
                    if (d >= 0) {
                        const int diff = ((d - cori[ai]) % 4 + 4) % 4;
                        rot = diff == 3 ? 1 : diff;
                    }
                }
                return static_cast<int>(base) * kDistW + rot;
            };
            Cell cand[4];
            for (int a = 0; a < n; ++a) {
                const size_t ai = static_cast<size_t>(a);
                if (!active[ai]) continue;
                ++out.price_decisions;
                const Cell c0 = cur[ai];
                Cell best_p = c0, best_b = c0;
                int hp_best = h(a, c0), hb_best = hb(a, c0);
                const int k = g.neighbors(c0, cand);
                for (int j = 0; j < k; ++j) {
                    const int hp = h(a, cand[j]);
                    if (hp < hp_best) { hp_best = hp; best_p = cand[j]; }
                    const int hbv = hb(a, cand[j]);
                    if (hbv < hb_best) { hb_best = hbv; best_b = cand[j]; }
                }
                if (best_p != best_b) ++out.price_changed_action;
                // BRAKE: unpriced wanted to advance, priced wants to sit still.
                if (best_b != c0 && best_p == c0) ++out.price_changed_to_wait;
            }
        }

        const Pibt::Result r =
            Pibt::step(g.cells(), neighbors, cur, order, h, work_limit);
        out.work += r.work;
        out.failed_roots += r.failed_roots;

        // Which agents can actually take a FORWARD move this tick (face target)?
        std::vector<char> mover(static_cast<size_t>(n), 0);
        std::vector<char> faces(static_cast<size_t>(n), 0);
        for (int a = 0; a < n; ++a) {
            const size_t ai = static_cast<size_t>(a);
            if (!active[ai]) continue;
            const Cell want = r.next[ai];
            if (want == cur[ai]) continue;  // staying
            if (step == 0) ++out.step0_pibt_wants;
            const int d = dir_between(g, cur[ai], want);
            if (d >= 0 && d == cori[ai]) {
                faces[ai] = 1;
                mover[ai] = 1;
            }
        }

        // Occupancy now, to resolve trains: a mover may only enter a cell that
        // its current occupant is also vacating this tick.
        std::vector<AgentId> occ(static_cast<size_t>(g.cells()), kNoAgent);
        for (int a = 0; a < n; ++a)
            occ[static_cast<size_t>(cur[static_cast<size_t>(a)])] = a;
        bool changed = true;
        while (changed) {
            changed = false;
            for (int a = 0; a < n; ++a) {
                const size_t ai = static_cast<size_t>(a);
                if (!mover[ai]) continue;
                const AgentId b = occ[static_cast<size_t>(r.next[ai])];
                if (b != kNoAgent && b != a &&
                    !mover[static_cast<size_t>(b)]) {
                    mover[ai] = 0;
                    changed = true;
                }
            }
        }

        // EXECUTOR-COMPATIBLE HORIZON (PR-I). The executor's window simulation
        // advances one ACTION step at a time and a chain moves head-first: a
        // follower cannot enter a cell until its occupant has vacated it.
        // rovnou's simultaneous model walks the whole chain every step, so
        // steps 1..3 assume positions the executor can never reach and their
        // forwards are deleted wholesale -- 15,514 forwards lost to BLOCKING on
        // random-64-64-10 against dp_fork's 8,073, with window-exhaustion
        // losses equal (5,920 vs 6,940). Only a mover whose target is EMPTY
        // this step may go; the follower takes it on the next step, exactly as
        // the executor will. Subsumes the step-0 cycle refusal below.
        if (head_only) {
            for (int a = 0; a < n; ++a) {
                const size_t ai = static_cast<size_t>(a);
                if (!mover[ai]) continue;
                const AgentId b = occ[static_cast<size_t>(r.next[ai])];
                if (b != kNoAgent && b != a) {
                    mover[ai] = 0;
                    if (step == 0) {
                        ++out.step0_demoted;
                        out.step0_demoted_mask[ai] = 1;
                    }
                }
            }
        }

        // EXECUTOR-COMPATIBLE STEP FILTER (PR-F3). The train cascade above only
        // removes movers blocked by a NON-mover. What survives is a forest of
        // chains plus, possibly, CYCLES: every agent in a ring steps into a
        // cell another ring member is vacating. That is legal here (all moves
        // are simultaneous) and impossible for the executor, whose TPG starts a
        // chain only at a head entering an EMPTY cell -- it deletes the whole
        // staged tail instead (default_executor.cpp `resize(action_index)`),
        // the agent STOPs on an empty queue, and the next plan proposes the
        // same ring. Measured on maze: FW_deleted=42/42, forever.
        //
        // So keep only movers that reach an empty cell by following the chain.
        // A cycle has no such cell, and neither does any chain feeding one.
        if (step == 0) {
            for (int a = 0; a < n; ++a)
                if (mover[static_cast<size_t>(a)]) ++out.step0_movers_pre;
        }
        // STEP 0 ONLY. The executor's window simulation starts from the true
        // state and serialises the rest itself: a chain that cannot start at
        // tick 0 may well start at tick 3 once its head has moved. Filtering
        // the later horizon steps is therefore stricter than the executor and
        // measurably harmful (maze+guide_follow: 214 -> 54 tasks, FW_kept
        // 22,217 -> 6,050). Only the executed step must be startable.
        if (exec_compatible && step == 0) {
            std::vector<char> reaches_empty(static_cast<size_t>(n), 0);
            bool grew = true;
            while (grew) {
                grew = false;
                for (int a = 0; a < n; ++a) {
                    const size_t ai = static_cast<size_t>(a);
                    if (!mover[ai] || reaches_empty[ai]) continue;
                    const AgentId b = occ[static_cast<size_t>(r.next[ai])];
                    const bool head = (b == kNoAgent || b == a);
                    const bool follows_good =
                        b != kNoAgent && b != a &&
                        mover[static_cast<size_t>(b)] &&
                        reaches_empty[static_cast<size_t>(b)];
                    if (head || follows_good) {
                        reaches_empty[ai] = 1;
                        grew = true;
                    }
                }
            }
            for (int a = 0; a < n; ++a) {
                const size_t ai = static_cast<size_t>(a);
                if (mover[ai] && !reaches_empty[ai]) {
                    mover[ai] = 0;
                    if (step == 0) {
                        ++out.step0_demoted;
                        out.step0_demoted_mask[ai] = 1;
                    }
                }
            }
        }

        if (step == 0) {
            for (int a = 0; a < n; ++a) {
                const size_t ai = static_cast<size_t>(a);
                if (!mover[ai]) continue;
                ++out.step0_movers;
                if (occ[static_cast<size_t>(r.next[ai])] == kNoAgent)
                    ++out.step0_head_movers;
            }
        }

        // Emit one action per agent and advance the simulated window state.
        for (int a = 0; a < n; ++a) {
            const size_t ai = static_cast<size_t>(a);
            ActionKind act = ActionKind::kWait;
            if (active[ai] && mover[ai]) {
                act = ActionKind::kForward;
                rot_goal[ai] = -1;  // arrived at the heading it wanted
            } else if (active[ai]) {
                // ROTATION INTENT COMMIT (PR-F4). The target cell is otherwise
                // re-sampled every horizon step, so a turn started toward one
                // cell can be abandoned for another before it completes -- and
                // a turn costs 3 ticks. Committing the target ORIENTATION until
                // it is reached lets the turn finish and the agent walk.
                //
                // MEASURED, and NOT what was predicted: this does not reduce
                // rotate/undo (maze rot_osc 129 -> 217, rot_ticks/F_ticks
                // 0.333 -> 0.422). What it removes is FREEZE -- idle 100-tick
                // windows 422 -> 97 (-77%), windows containing a forward
                // 766 -> 1063. The oscillation was a symptom of never
                // completing a turn, not the cost itself.
                int d = -1;
                if (rot_commit && rot_goal[ai] >= 0) {
                    d = rot_goal[ai];  // finish the turn we started
                } else {
                    const Cell want = r.next[ai];
                    if (want != cur[ai] && !faces[ai])
                        d = dir_between(g, cur[ai], want);
                }
                if (d >= 0 && d != cori[ai]) {
                    act = rotate_toward(cori[ai], d);
                    if (rot_commit) rot_goal[ai] = static_cast<std::int8_t>(d);
                } else if (rot_commit) {
                    rot_goal[ai] = -1;  // facing it, or nowhere to go
                }
                // else: at goal, pushed-to-stay, or facing-but-blocked -> W.
            }
            out.actions[ai][static_cast<size_t>(step)] = act;

            if (act == ActionKind::kForward) {
                cur[ai] = r.next[ai];
            } else if (act == ActionKind::kRotateClockwise) {
                cori[ai] = static_cast<std::int8_t>((cori[ai] + 1) % 4);
            } else if (act == ActionKind::kRotateCounterClockwise) {
                cori[ai] = static_cast<std::int8_t>((cori[ai] + 3) % 4);
            }
        }
    }
};

}  // namespace rovnou

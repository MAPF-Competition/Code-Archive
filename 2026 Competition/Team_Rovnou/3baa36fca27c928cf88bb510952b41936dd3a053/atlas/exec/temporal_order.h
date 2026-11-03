#pragma once
// atlas::TemporalOrder -- the execution-time ORDERING structure (a TPG).
// Framework-FREE: standard library + atlas headers only.
//
// WHY. atlas could only ever stage TWO actions per robot per window. A 10-tick window
// with 3-tick actions has room for ~3.3, and the framework's own formula -- and both
// reference planners -- commit 4. At depth 3 or 4 atlas COLLAPSED, and the executor
// DESTROYED more staged motions than it ran (277,578 superseded against 134,509
// completed at depth 4). The deeper plans were not wrong; they were UNENFORCEABLE.
//
// A joint plan is a sentence about TIME: "B enters this cell at slot 0; A, which waits
// first, enters it at slot 1." The per-tick certificate is a SAFETY check with no memory
// of that sentence -- it asks only "is this legal right now?". So when a delay reorders
// the fleet, A finds the cell empty, entering it is perfectly legal, and A takes it. Now
// B cannot pass, B stalls, the stall-release drops its queue, and the deeper the queue
// the more work dies.
//
// THE STRUCTURE IS THE REFERENCE EXECUTOR'S (its tpg/mcp), and three details of it are
// load-bearing. Each was got WRONG first, and each was caught by review, not by me:
//
//   1. THE ORDER IS DECLARED FROM THE PLAN, WITH ITS WAITS STILL IN IT. The reference
//      walks plan[i][t] -- the FULL schedule -- and pushes each FW's target cell at the
//      slot the waits put it at. It strips W only when APPENDING TO THE QUEUE
//      (default_executor.cpp:90). Derive the order from the motion-only queue instead,
//      and a robot that planned to YIELD first is ordered as if it MOVED first: the exact
//      opposite of the solved plan. The error grows with every planned wait -- which is
//      what a crowded fleet is made of.
//   2. THE ORDER IS NOT REBUILT FROM SCRATCH. It carries across windows. The residual's
//      claims were declared when the residual was planned; re-deriving them from a motion
//      queue and robot ids invents a fresh order for work already in flight. The
//      reference pushes the NEW plan onto the EXISTING tpg.
//   3. IT IS SPARSE. A dense per-cell array is a map-sized allocation per window: on iron
//      (3.4M cells) that took the fleet from 164 tasks to 52 on the evaluation host --
//      while passing locally. Only cells the fleet plans to cross exist here.
//
// The window is then SIMULATED against that order, from the PHYSICAL state, over the
// MOTION-ONLY queue, and each queue is cut to what the order will actually permit. That
// is the same information the stall-release used to extract 24 ticks later by destroying
// it.
//
// SAFETY IS NOT THIS CLASS'S JOB. The exact swept-box certificate remains the sole
// authority on what is legal; the order only ever ADDS a STOP, so nothing it does can
// make an unsafe action safe. Geometry is likewise not its job: an FW into a wall is
// CONSUMED here, never truncated, because two checkers disagreeing is how a plan quietly
// loses actions nobody can account for.
#include <algorithm>
#include <cstddef>
#include <deque>
#include <unordered_map>
#include <vector>

#include "core/action.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "geom/box_motion.h"  // GridView

namespace atlas {

// M0-cut v2. THE CAUSAL LEDGER OF ONE WINDOW'S ORDER, and it closes in MOTIONS or it is nothing.
//
// The v1 ledger counted cut ROBOT-WINDOWS while `order_cut` counted cut MOTIONS. Closure was 52-74%:
// a third to a half of every cut went unattributed, every share was a share of the wrong
// denominator, and I refused P1 with it. A decomposition that does not close cannot refuse a node.
//
// It also booked a chain at its DIRECT blocker, so a robot stuck behind a robot stuck behind an
// EMPTY one never reached the supply bucket -- the supply loss disappeared into CHAINED, and the
// recoverable share came out low by exactly the amplification a chain provides.
//
// AND IT ANSWERED ONLY HALF THE QUESTION. Why a motion was CUT and whether it could have been KEPT
// are different questions, and P1 lives entirely in the second: it does not push through mutual
// exclusion, it RETAINS A LEGAL SUFFIX so a contended robot's route survives instead of being
// re-searched. That saving is real whether or not the motion ran this window. So there are two axes
// here, and `retainable_motions` is the one v1 never counted.
struct OrderSimulation {
    std::vector<int> executable;     // motions each robot may run, AFTER the committed floor

    // AXIS 1 -- WHAT WAS LOST, in motions, summing EXACTLY to cut_motions. Zero residue.
    long long cut_motions = 0;
    long long cut_oversupply = 0;    // nothing blocked it: its queue was longer than the window
    long long cut_contended = 0;     // the ROOT of its chain MOVED. The corridor working.
    long long cut_no_supply = 0;     // the ROOT had NOTHING staged: no route at all
    long long cut_turning_root = 0;  // the ROOT's queue is all rotations: it has a route, and it is
                                     // spending the window turning in the cell we want
    long long cut_held_root = 0;     // the ROOT had forward motions and still did not move
    long long cut_unknown = 0;       // MUST be 0. The bucket that lets a ledger close while
                                     // explaining nothing.

    // AXIS 2 -- WHAT COULD HAVE BEEN KEPT. Of the motions cut, how many are still a legal walk from
    // where the robot actually ends the window? That is precisely what a persistent route store
    // would carry forward instead of re-searching, and it is orthogonal to WHY they were cut.
    long long retainable_motions = 0;

    std::vector<int> root;           // per robot: the ROOT of its block chain (-1 = not blocked)
    int chain_root(int r) const {
        return (r >= 0 && static_cast<std::size_t>(r) < root.size()) ? root[static_cast<std::size_t>(r)] : -1;
    }
    bool closes() const {
        return cut_oversupply + cut_contended + cut_no_supply + cut_turning_root + cut_held_root +
                   cut_unknown ==
               cut_motions;
    }
};

class TemporalOrder {
public:
    TemporalOrder(int cells, int robot_count)
        : cells_(cells < 0 ? 0 : cells),
          n_(robot_count < 0 ? 0 : robot_count),
          prev_cell_(static_cast<std::size_t>(n_), -1) {}

    // The invariant this class rests on: the robot standing in a cell is the head of that
    // cell's order. Established once, then maintained by observe() and simulate().
    void ensure_seeded(const std::vector<RobotState>& physical) {
        if (seeded_) return;
        const int m = std::min(n_, static_cast<int>(physical.size()));
        for (int r = 0; r < m; ++r) {
            const int c = physical[static_cast<std::size_t>(r)].cell();
            if (in_grid(c)) queue_[c].push_back(r);
            prev_cell_[static_cast<std::size_t>(r)] = c;
        }
        seeded_ = true;
    }

    // DECLARE the fresh plan's cell claims, at their TRUE temporal slots, on top of the
    // order already in flight. `schedules[r]` is the planner's action sequence WITH its
    // waits; `from` is the state the robot reaches once its residual queue has drained
    // (which is exactly where the planner planned from). `accepted[r] == 0` means that
    // robot's fresh prefix was REJECTED at adoption and will not be staged -- so it must
    // claim NOTHING, or it would STOP other robots on behalf of motions that never run.
    void append_plan(const std::vector<RobotState>& from,
                     const std::vector<std::vector<Act>>& schedules,
                     const std::vector<char>& accepted, int window_size,
                     const GridView& grid) {
        const int m = std::min(n_, static_cast<int>(from.size()));
        std::vector<int> cell(static_cast<std::size_t>(m));
        std::vector<int> ori(static_cast<std::size_t>(m));
        for (int r = 0; r < m; ++r) {
            cell[static_cast<std::size_t>(r)] = from[static_cast<std::size_t>(r)].cell();
            ori[static_cast<std::size_t>(r)] =
                from[static_cast<std::size_t>(r)].orientation();
        }
        for (int t = 0; t < window_size; ++t) {
            for (int r = 0; r < m; ++r) {
                const std::size_t ri = static_cast<std::size_t>(r);
                if (ri < accepted.size() && accepted[ri] == 0) continue;
                if (ri >= schedules.size()) continue;
                if (t >= static_cast<int>(schedules[ri].size())) continue;
                const Act a = schedules[ri][static_cast<std::size_t>(t)];
                if (a == Act::CR) {
                    ori[ri] = (ori[ri] + 1) % 4;
                } else if (a == Act::CCR) {
                    ori[ri] = (ori[ri] + 3) % 4;
                } else if (a == Act::FW) {
                    if (!forward_legal(cell[ri], ori[ri], grid.rows, grid.cols)) continue;
                    const int nc = cell[ri] + forward_delta(ori[ri], grid.cols);
                    if (!in_grid(nc) ||
                        (*grid.map)[static_cast<std::size_t>(nc)] == 1) {
                        continue;
                    }
                    queue_[nc].push_back(r);
                    cell[ri] = nc;
                }
                // A planned W (or NA) costs this robot the SLOT and moves it nowhere --
                // which is precisely what pushes its later claims to their true places,
                // BEHIND the robots it planned to yield to.
            }
        }
    }

    // RUN the window against the order, from the PHYSICAL state, over the MOTION-ONLY
    // staged queues (a wait is never staged; the framework normalises it away). Returns,
    // per robot, how many of its staged motions the order will actually let it run -- the
    // queue is cut to that. Rebuilds the frontier for the next window.
    // The old entry point: what each robot may run. Kept so nothing outside has to change at once.
    std::vector<int> simulate(const std::vector<RobotState>& physical,
                              const std::vector<std::vector<Act>>& motions,
                              int window_size, const GridView& grid) {
        return simulate_window(physical, motions, window_size, grid).executable;
    }

    // M0-cut v2. Run the window AND account for every motion the order takes away.
    //
    // THE FLOOR IS INSIDE THIS FUNCTION, not applied to its output. A committed robot's front motion
    // is never cut -- the tube model carries it to completion whatever the order decides -- and v1
    // classified BEFORE that floor was applied, so motions the floor RETAINS were counted as lost,
    // inflating the very number the ledger existed to measure.
    OrderSimulation simulate_window(const std::vector<RobotState>& physical,
                                    const std::vector<std::vector<Act>>& motions,
                                    int window_size, const GridView& grid) {
        std::vector<int> ran(static_cast<std::size_t>(n_), 0);
        const int m = std::min(n_, static_cast<int>(physical.size()));

        Order next;
        next.reserve(queue_.size() + static_cast<std::size_t>(m));
        std::vector<int> cell(static_cast<std::size_t>(m));
        std::vector<int> ori(static_cast<std::size_t>(m));
        for (int r = 0; r < m; ++r) {
            cell[static_cast<std::size_t>(r)] =
                physical[static_cast<std::size_t>(r)].cell();
            ori[static_cast<std::size_t>(r)] =
                physical[static_cast<std::size_t>(r)].orientation();
        }
        std::vector<int> pre(static_cast<std::size_t>(m));

        // WHY EACH ROBOT STOPPED, and it is the gate on the next node.
        //
        // order_cut is 19-41% of every motion published, and 97-99% of every rejection -- and it is
        // NOT all recoverable. A robot held because another robot is genuinely ahead of it in a
        // corridor has not lost anything: that is the corridor working. A robot held behind a robot
        // that is not moving BECAUSE IT HAS NO ROUTE has lost everything, and a persistent route
        // store would give it back. Treating the whole of order_cut as headroom would be pushing
        // legitimate mutual exclusion through a mechanism that cannot fix it.
        std::vector<int> blocker(static_cast<std::size_t>(m), -1);
        std::vector<char> moved(static_cast<std::size_t>(m), 0);
        std::vector<char> had_supply(static_cast<std::size_t>(m), 0);
        for (int r = 0; r < m; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            if (ri < motions.size() && !motions[ri].empty()) had_supply[ri] = 1;
        }

        for (int t = 0; t < window_size; ++t) {
            pre = cell;
            for (int r = 0; r < m; ++r) {
                const std::size_t ri = static_cast<std::size_t>(r);
                if (ri >= motions.size()) continue;
                const int idx = ran[ri];
                if (idx >= static_cast<int>(motions[ri].size())) continue;
                const Act a = motions[ri][static_cast<std::size_t>(idx)];
                if (a == Act::CR) {
                    ori[ri] = (ori[ri] + 1) % 4;
                    ++ran[ri];
                } else if (a == Act::CCR) {
                    ori[ri] = (ori[ri] + 3) % 4;
                    ++ran[ri];
                } else if (a == Act::FW) {
                    const bool legal =
                        forward_legal(cell[ri], ori[ri], grid.rows, grid.cols);
                    const int nc =
                        legal ? cell[ri] + forward_delta(ori[ri], grid.cols) : -1;
                    if (!legal || !in_grid(nc) ||
                        (*grid.map)[static_cast<std::size_t>(nc)] == 1) {
                        ++ran[ri];  // consumed; the certificate is what refuses it
                        continue;
                    }
                    // THE RULE. Enter only at the head of the target's order -- even when
                    // the cell is EMPTY. That is the sentence a per-tick safety check
                    // cannot express, and it is what keeps the plan feasible under delay.
                    const auto it = queue_.find(nc);
                    if (it != queue_.end() && !it->second.empty() &&
                        it->second.front() != r) {
                        blocker[ri] = it->second.front();   // WHO is ahead of us, and why we stop
                        continue;  // not our turn: HOLD (the action is NOT consumed)
                    }
                    cell[ri] = nc;
                    ++ran[ri];
                } else {
                    ++ran[ri];  // W/NA is never staged, but never wedge the cursor on one
                }
            }
            for (int r = 0; r < m; ++r) {
                const std::size_t ri = static_cast<std::size_t>(r);
                if (t == 0 && in_grid(pre[ri])) next[pre[ri]].push_back(r);
                if (pre[ri] != cell[ri]) {
                    moved[ri] = 1;
                    if (in_grid(pre[ri])) {
                        const auto it = queue_.find(pre[ri]);
                        if (it != queue_.end() && !it->second.empty() &&
                            it->second.front() == r) {
                            it->second.pop_front();
                        }
                    }
                    if (in_grid(cell[ri])) next[cell[ri]].push_back(r);
                }
            }
        }

        // ---------------------------------------------------------------- THE CAUSAL LEDGER --
        OrderSimulation out;
        out.executable.assign(static_cast<std::size_t>(n_), 0);
        out.root.assign(static_cast<std::size_t>(n_), -1);

        // (a) THE SUPPLY CLASS OF EVERY ROBOT. `had_supply` in v1 was true if a robot held ONE
        //     motion OF ANY KIND -- so a robot with no errand and a robot merely rotating in place
        //     were the same thing to it, and a route mechanism would have been sent after a robot
        //     that already has a route.
        enum Supply : std::uint8_t { kNone = 0, kOnlyRotations = 1, kHasForward = 2 };
        std::vector<std::uint8_t> supply(static_cast<std::size_t>(m), kNone);
        for (int r = 0; r < m; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            if (ri >= motions.size() || motions[ri].empty()) continue;
            supply[ri] = kOnlyRotations;
            for (const Act a : motions[ri]) {
                if (a == Act::FW) { supply[ri] = kHasForward; break; }
            }
        }

        // (b) THE ROOT OF EVERY BLOCK CHAIN. A -> B -> C(empty): A's loss is C's fault, not B's.
        //     Booking A at its DIRECT blocker is how a supply failure disappears from the supply
        //     bucket -- and it is exactly the underestimate with which v1 refused P1. A cycle has no
        //     root; it is held, not starved, and it says so.
        std::vector<char> seen(static_cast<std::size_t>(m), 0);
        for (int r = 0; r < m; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            if (blocker[ri] < 0) continue;
            std::fill(seen.begin(), seen.end(), 0);
            int cur = r;
            seen[static_cast<std::size_t>(cur)] = 1;
            while (true) {
                const int b = blocker[static_cast<std::size_t>(cur)];
                if (b < 0 || b >= m) break;              // cur is the root: nothing blocks IT
                if (seen[static_cast<std::size_t>(b)]) { cur = b; break; }   // a cycle: held
                seen[static_cast<std::size_t>(b)] = 1;
                cur = b;
            }
            out.root[ri] = cur;
        }

        // (c) THE MOTIONS. The floor first, then the cut, then the cause -- in that order, because
        //     the floor RETAINS motions and counting them as lost inflates the ledger.
        for (int r = 0; r < m; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            const int have = ri < motions.size() ? static_cast<int>(motions[ri].size()) : 0;
            // THE COMMITTED FLOOR, INSIDE THE LEDGER. A started motion is carried to completion by
            // the tube model whatever the order says, so its front always survives.
            const int floor = (ri < physical.size() && physical[ri].is_committed()) ? 1 : 0;
            const int keep = std::max(ran[ri], floor);
            out.executable[ri] = std::min(keep, have);
            const int lost = have - out.executable[ri];
            if (lost <= 0) continue;
            out.cut_motions += lost;

            const int root = out.root[ri];
            if (root < 0) {
                // Nothing ever blocked it. Its queue simply held more motions than a window can run.
                out.cut_oversupply += lost;
            } else if (moved[static_cast<std::size_t>(root)]) {
                out.cut_contended += lost;          // the root MOVED: the corridor working
            } else if (supply[static_cast<std::size_t>(root)] == kNone) {
                out.cut_no_supply += lost;          // the root has NO ROUTE AT ALL
            } else if (supply[static_cast<std::size_t>(root)] == kOnlyRotations) {
                out.cut_turning_root += lost;       // it HAS a route; it is turning in our cell
            } else {
                out.cut_held_root += lost;          // it had forward motions and still did not move
            }

            // (d) AXIS 2 -- WHAT COULD HAVE BEEN KEPT. Of the motions cut, how many are still a
            //     LEGAL WALK from where this robot actually ends the window? Those are precisely
            //     what a persistent route store would carry into the next window instead of
            //     re-searching them, and it is orthogonal to WHY they were cut. v1 called CONTENDED
            //     unrecoverable, which mistook mutual exclusion (which P1 cannot fix) for re-search
            //     (which is all P1 was ever about).
            int c = cell[ri];
            int o2 = ori[ri];
            for (int k = out.executable[ri]; k < have; ++k) {
                const Act a = motions[ri][static_cast<std::size_t>(k)];
                if (a == Act::CR) { o2 = (o2 + 1) % 4; ++out.retainable_motions; continue; }
                if (a == Act::CCR) { o2 = (o2 + 3) % 4; ++out.retainable_motions; continue; }
                if (a != Act::FW) break;
                if (!forward_legal(c, o2, grid.rows, grid.cols)) break;   // the suffix has died here
                const int nc = c + forward_delta(o2, grid.cols);
                if (!in_grid(nc) || (*grid.map)[static_cast<std::size_t>(nc)] == 1) break;
                c = nc;
                ++out.retainable_motions;
            }
        }

        queue_ = std::move(next);
        for (int r = 0; r < m; ++r) {
            prev_cell_[static_cast<std::size_t>(r)] =
                physical[static_cast<std::size_t>(r)].cell();
        }
        seeded_ = true;
        return out;
    }

    // Per tick, BEFORE gating: a robot that actually moved leaves the cell it held.
    void observe(const std::vector<RobotState>& states) {
        for (int r = 0; r < n_ && r < static_cast<int>(states.size()); ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            const int now = states[ri].cell();
            const int was = prev_cell_[ri];
            if (now == was) continue;
            if (in_grid(was)) {
                const auto it = queue_.find(was);
                if (it != queue_.end() && !it->second.empty() &&
                    it->second.front() == r) {
                    it->second.pop_front();
                }
            }
            prev_cell_[ri] = now;
        }
    }

    // The per-tick gate. An UNCLAIMED cell blocks nobody: a robot whose plan ran out must
    // not be frozen by an order nobody wrote for it.
    bool may_enter(int robot, int cell) const {
        if (!in_grid(cell)) return false;
        const auto it = queue_.find(cell);
        if (it == queue_.end() || it->second.empty()) return true;
        return it->second.front() == robot;
    }

    // How many robots have claimed `cell` in the current order (0 == unclaimed).
    std::size_t claims_on(int cell) const {
        const auto it = queue_.find(cell);
        return it == queue_.end() ? 0u : it->second.size();
    }
    long long ordered_cells() const { return static_cast<long long>(queue_.size()); }
    // NO LEDGER STATE LIVES HERE. simulate_window() returns the whole decomposition as an
    // immutable OrderSimulation and the RUNTIME accumulates it. v1 kept four counters on this
    // class and incremented them from inside the simulation -- so the ledger could not be
    // computed without advancing the order, and no test could pin one window's causes without
    // also mutating the frontier the next window would be judged against.

private:
    bool in_grid(int c) const { return c >= 0 && c < cells_; }

    using Order = std::unordered_map<int, std::deque<int>>;

    int cells_;
    int n_;
    bool seeded_ = false;
    Order queue_;                 // ONLY the cells the fleet plans to cross
    std::vector<int> prev_cell_;  // robot -> the cell it was last seen holding
};

}  // namespace atlas

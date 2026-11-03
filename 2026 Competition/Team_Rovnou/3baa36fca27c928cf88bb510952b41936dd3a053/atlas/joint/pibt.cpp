// atlas::pibt implementation -- see pibt.h for WHY (the measured throughput gap).
// Framework-FREE: standard library + atlas headers only.
//
// THE STRUCTURE IS THE START-KIT REFERENCE PLANNER'S (its causalPIBT), because the
// first attempt got it wrong in a way worth recording. That attempt ranked ACTIONS
// (FW/CR/CCR/W) by an ORIENTED cost-to-go. For a DIAGONAL goal two facings score
// identically, so a robot whose forward cell was occupied flipped east/north/east/north
// forever: MEASURED over a full episode, 19.3% of all agent-ticks were rotations
// against 3.8% forward moves -- 193 rotations per 37 forward moves -- and the fleet
// stopped completing tasks after ~750 ticks while never once reading as "all-wait".
// Charging the wait less than the rotation then froze it solid instead (98% W).
//
// The reference does not rank actions at all. It ranks CELLS:
//   1. the candidates are the four neighbouring cells plus the robot's own cell;
//   2. each is scored by the CELL distance from it to the errand -- orientation is not
//      in the score;
//   3. the winner is CLAIMED (this is the "causal" part: the robot reserves the cell it
//      intends to enter even on the turn where it only rotates toward it);
//   4. the ACTION is then DERIVED: the claimed cell is the one ahead -> FW; it is the
//      robot's own -> W; otherwise -> the single rotation that turns toward it.
// A rotation is therefore never a tie-break artefact -- it is always a committed step
// toward a cell the robot has already reserved.
//
// A second pass (moveCheck) then demotes an FW whose target's occupant is NOT itself
// moving forward, which is what keeps a claimed-but-not-yet-vacated cell safe.
#include "joint/pibt.h"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "core/orientation.h"
#include "exec/certificate.h"
#include "exec/resolution_kernel.h"
#include "geom/action_tube.h"
#include "joint/goal_distance.h"
#include "joint/pibt_preference.h"
#include "joint/route_guide.h"

namespace atlas {

namespace {

// "this robot has no neighbour at all" in the hold diagnosis. Above every real
// distance, including GoalDistance::kUnreachable.
constexpr long long kNoNeighbour = 1LL << 40;

// The cell a FW from (cell, orientation) enters, or -1 when it would leave the map,
// wrap a row, or enter a wall.
int forward_cell(int cell, int orientation, const GridView& grid) {
    const int rows = grid.rows;
    const int cols = grid.cols;
    const int row = cell / cols;
    const int col = cell % cols;
    int nrow = row;
    int ncol = col;
    switch (orientation) {
        case kEast: ncol = col + 1; break;
        case kSouth: nrow = row + 1; break;
        case kWest: ncol = col - 1; break;
        case kNorth: nrow = row - 1; break;
        default: return -1;
    }
    if (nrow < 0 || nrow >= rows || ncol < 0 || ncol >= cols) return -1;
    const int ncell = nrow * cols + ncol;
    if ((*grid.map)[static_cast<std::size_t>(ncell)] == 1) return -1;
    return ncell;
}

// Could this robot possibly CLAIM `c` -- its own cell, or one sharing an EDGE with it?
// Row/column arithmetic, never index arithmetic: `own - 1` from column 0 is the LAST column of
// the row ABOVE, and a forced claim that walked across the map like that would be honoured by
// any check that merely subtracts. Validates a forced claim; the ranking builds its own list.
bool claimable_neighbour(int own, int c, const GridView& grid) {
    if (c == own) return true;
    const int row = own / grid.cols;
    const int col = own % grid.cols;
    if (c == own + 1) return col + 1 < grid.cols;
    if (c == own - 1) return col - 1 >= 0;
    if (c == own + grid.cols) return row + 1 < grid.rows;
    if (c == own - grid.cols) return row - 1 >= 0;
    return false;
}

// The orientation a robot must face to step from `from` into the ADJACENT cell `to`.
int direction_to(int from, int to, int cols) {
    const int diff = to - from;
    if (diff == 1) return kEast;
    if (diff == -1) return kWest;
    if (diff == cols) return kSouth;
    if (diff == -cols) return kNorth;
    return -1;
}

// THE ACTION IS DERIVED FROM THE CLAIMED CELL (reference getAction). Claiming its own
// cell means hold; claiming the cell ahead means go; claiming any other neighbour means
// turn toward it -- one rotation now, the FW next window, with the cell reserved in the
// meantime. A 180-degree claim turns clockwise by convention (deterministic).
Act action_for(const RobotState& s, int claimed, const GridView& grid) {
    if (claimed < 0 || claimed == s.cell()) return Act::W;
    const int want = direction_to(s.cell(), claimed, grid.cols);
    if (want < 0) return Act::W;  // not adjacent: defensive, never produced below
    const int cur = s.orientation();
    if (want == cur) return Act::FW;
    if (want == (cur + 1) % 4) return Act::CR;
    if (want == (cur + 3) % 4) return Act::CCR;
    return Act::CR;  // 180 degrees: turn clockwise (the reference's convention)
}

// The admissible cell bound used when the exact oracle cannot answer (a large map, or
// the window's expansion budget spent). Walls only lengthen a path, so it never
// over-estimates.
long long manhattan(int cell, int goal, int cols) {
    const int drow = (goal / cols) - (cell / cols);
    const int dcol = (goal % cols) - (cell % cols);
    return static_cast<long long>(drow < 0 ? -drow : drow) +
           static_cast<long long>(dcol < 0 ? -dcol : dcol);
}

// One full ACTION (d ticks) of the tube model: next_state advances ONE tick and the
// committed-action rule carries the motion to completion.
TubeState advance_action(const TubeState& s, Act a, int cols, int d) {
    TubeState out = s;
    for (int i = 0; i < d; ++i) out = next_state(out, a, cols);
    return out;
}

// causalPIBT for ONE step (the reference's structure, atlas types).
struct StepSolver {
    std::vector<PlanDisposition>* disposition = nullptr;  // M0, step 0 only
    const std::vector<RobotState>& states;
    const std::vector<PibtRobot>& robots;
    const GridView& grid;
    const PibtCaps& caps;
    PibtTelemetry& tel;
    GoalDistance& dist;
    RouteGuide* guide;
    bool guide_everywhere = false;
    const LaneField* lanes = nullptr;
    // The LLLG views (pibt_views.h). Both null on every shipped call path.
    const GuidedPreferenceView* guided_view = nullptr;
    ClaimWitness* witness = nullptr;
    int step_id;

    int n;
    int cells;
    std::vector<int> occupied_now;   // cell -> robot standing there NOW (-1 none)
    std::vector<int> decision;       // cell -> robot that CLAIMED it (-1 none)
    std::vector<char> blocked;       // cell -> a chain root's origin: never claimable
    std::vector<int> claimed;        // robot -> the cell it claimed (-1 undecided)

    // W0 (behaviour-free): the counterfactual owner of ONE contended hold. Robot `self` at `own`
    // gave way because `wanted` (the cell that closed its distance) was taken. Name the taker and
    // classify: is this a head-on/opposing edge a different assignment could dissolve, a shared
    // destination, a following queue, or a stuck/idle blocker? Reads only sealed step state.
    ContendFacts make_contend_facts(int self, int own, int my_goal, int wanted) const {
        ContendFacts f;
        if (wanted < 0) return f;  // no nameable wanted cell -> kUnknown (closure alarm)
        int b = decision[static_cast<std::size_t>(wanted)];        // who CLAIMED it this window
        if (b < 0) b = occupied_now[static_cast<std::size_t>(wanted)];  // else who SITS there
        if (b < 0 || b == self) return f;                          // unexplained -> kUnknown
        f.blocker_identified = true;
        const int b_goal = robots[static_cast<std::size_t>(b)].goal_cell;
        const int b_cell = states[static_cast<std::size_t>(b)].cell();
        const int b_claimed = claimed[static_cast<std::size_t>(b)];
        f.blocker_has_errand = b_goal >= 0;
        f.blocker_is_moving = b_claimed >= 0 && b_claimed != b_cell;
        f.blocker_wants_my_cell = b_claimed == own;                // it wants my cell: a swap
        f.blocker_same_goal = my_goal >= 0 && b_goal == my_goal;
        if (f.blocker_is_moving) {
            const int a_delta = wanted - own;                      // my step, +-1 or +-cols
            const int b_delta = b_claimed - b_cell;                // its step
            if (a_delta == -b_delta) f.edge_relation = EdgeRelation::kOpposing;
            else if (a_delta == b_delta) f.edge_relation = EdgeRelation::kSameDir;
            else f.edge_relation = EdgeRelation::kCrossing;
        } else {
            f.edge_relation = EdgeRelation::kStationary;
        }
        return f;
    }

    bool solve(int i, int higher, int depth) {
        ++tel.nodes;
        if (depth > tel.max_depth) tel.max_depth = depth;
        if (tel.nodes > caps.node_budget || depth > caps.max_push_depth) {
            tel.budget_hit = tel.budget_hit || tel.nodes > caps.node_budget;
            const int own = states[static_cast<std::size_t>(i)].cell();
            claimed[static_cast<std::size_t>(i)] = own;
            decision[static_cast<std::size_t>(own)] = i;
            return false;
        }

        const RobotState& s = states[static_cast<std::size_t>(i)];
        const int own = s.cell();
        const int goal = robots[static_cast<std::size_t>(i)].goal_cell;

        // THE GUIDANCE CELL, read ONCE (pibt_views.h). -1 or no view == this robot ranks exactly as
        // it does today. It enters the sort as the top key and touches NOTHING else, so an
        // infeasible cell never matches a candidate and the ranking falls through to Atlas's order:
        // guidance cannot bypass feasibility, inheritance, move_check, a committed claim, or certify.
        int preferred = -1;
        if (guided_view != nullptr && guided_view->preferred_cell != nullptr &&
            static_cast<std::size_t>(i) < guided_view->preferred_cell->size()) {
            preferred = (*guided_view->preferred_cell)[static_cast<std::size_t>(i)];
        }

        // The chain ROOT forbids its own cell to everyone below it. That is what stops
        // a rotation CYCLE (each robot stepping into the next one's cell), which the
        // exact swept-box resolver vetoes anyway -- so proposing one would just waste
        // the window on a joint action that gets demoted to all-wait.
        if (higher == -1) blocked[static_cast<std::size_t>(own)] = 1;

        // ---- candidates: the four neighbouring CELLS plus this robot's own ------
        Cand cand[5];
        int nc = 0;
        const int cols = grid.cols;
        const int row = own / cols;
        const int col = own % cols;
        int nb[4];
        int nn = 0;
        if (col + 1 < cols) nb[nn++] = own + 1;
        if (row + 1 < grid.rows) nb[nn++] = own + cols;
        if (col - 1 >= 0) nb[nn++] = own - 1;
        if (row - 1 >= 0) nb[nn++] = own - cols;
        const int ahead = forward_cell(own, s.orientation(), grid);
        // An IDLE robot (no errand) has no distance to shrink. The reference planner
        // never sees one -- every agent there always holds a task -- but atlas can, and
        // ranking its candidates by a distance that is 0 everywhere would send it
        // WANDERING off (measured: every unassigned robot marched forward). Its
        // preference is explicit instead: HOLD the cell. It stays fully pushable --
        // when a pusher claims its cell, staying is simply unavailable and it must move,
        // which is exactly what stops an idle robot from jamming a working one.
        // The exact CELL distance, with a COHERENT fallback. On a large map (or once the
        // window's expansion budget is gone) the oracle answers kUnknown; the robot then
        // ranks EVERY one of its five candidates by the Manhattan bound instead. Mixing
        // a true distance for one candidate with a bound for another inside a single
        // ranking would compare two different scales and pick nonsense, so the fallback
        // is decided ONCE per robot, for all of its candidates.
        // THE DISTANCE SOURCE, decided ONCE for this robot so all five candidates are
        // measured on the same scale. The per-errand field when it exists; otherwise the
        // robot's OWN ROUTE (a wall-aware path atlas already computed) -- which is the
        // only thing that works above the large-map switch, where the Manhattan bound
        // was trapping 60% of orz's robot-steps against walls.
        // F1: prefer the robot's OWN ROUTE whenever we have one. Descending a goal field
        // greedily means that every time congestion pushes a robot aside it re-descends
        // from wherever it landed, and it wanders: measured 3.3x-4.3x the shortest distance
        // on every map. Ranking against the route pulls it back onto the path its A* chose.
        const bool use_guide = guide != nullptr && guide->has_path(i) &&
                               (guide_everywhere || !dist.exact());
        if (use_guide) ++tel.guide_rankings;
        const auto h_of = [&](int c) -> int {
            return use_guide ? guide->distance(i, c) : dist.distance(goal, c);
        };
        int cells_c[5];
        long long h_c[5];
        int cc = 0;
        bool fallback = false;
        for (int k = 0; k < nn; ++k) {
            const int c = nb[k];
            if ((*grid.map)[static_cast<std::size_t>(c)] == 1) continue;  // wall
            cells_c[cc] = c;
            const int dcell = h_of(c);
            if (dcell == GoalDistance::kUnknown) fallback = true;
            h_c[cc] = static_cast<long long>(dcell);
            ++cc;
        }
        cells_c[cc] = own;
        {
            const int down = h_of(own);
            if (down == GoalDistance::kUnknown) fallback = true;
            h_c[cc] = static_cast<long long>(down);
            ++cc;
        }
        for (int k = 0; k < cc; ++k) {
            const int c = cells_c[k];
            long long h;
            if (goal < 0) {
                h = (c == own) ? 0 : 1;  // idle: hold, but stay pushable
            } else if (fallback) {
                h = manhattan(c, goal, cols);
            } else {
                h = h_c[k];
            }
            // F2: charge the sidestep. Going to a cell the robot is not facing means a
            // ROTATION -- three ticks, no movement -- before the three-tick move. Ranking
            // cells cannot see that; this puts the cost where the decision is made.
            const int is_ahead = (c == ahead) ? 0 : 1;
            // THE EXEMPTION THAT BROKE THE KNOB. `own` -- standing still -- used to pay NO turn
            // cost, while every cell the robot is not facing paid the full one. That makes WAITING
            // cheaper than TURNING TOWARD THE GOAL, and the arithmetic is not close:
            //
            //   a side cell that improves the distance is h(own) - 1, and waiting is h(own).
            //   Charge the side cell +1 and it TIES with standing still. Charge it +2 and standing
            //   still WINS OUTRIGHT, so the robot never turns again as long as it lives.
            //
            // Measured, and it matches that arithmetic exactly: turn_cost=1 put fulfill at 338
            // tasks against 2972 (the tie is broken by a hash, so it is a coin flip between moving
            // and not), and turn_cost=2 or 3 collapsed the whole portfolio to 1-6 tasks -- a fleet
            // frozen solid, because a robot that must turn to make progress prefers to stand there.
            //
            // Waiting produces NOTHING. It must never tie with a step that closes the distance.
            // So the exemption belongs to the cell AHEAD -- the one that needs no rotation -- and
            // to nothing else. Then a goal-improving turn beats standing still by 1, always, and
            // the knob finally means what its comment says: prefer straight unless the side is
            // enough better to pay for the rotation.
            const long long turn =
                static_cast<long long>(caps.turn_cost) * static_cast<long long>(is_ahead);
            // N5b: the LANE BIAS. On fulfill the biggest single loss class is CONTENDED --
            // 18.8% of every actionable agent-tick is a robot that could not move because
            // another wanted the same cell. In a one-wide aisle carrying traffic BOTH WAYS
            // that is not congestion, it is a head-on, and no amount of local pushing fixes
            // it: PIBT can push a blocker forward, but it cannot push a robot coming AT it.
            // Charging the wrong-way step makes the aisles one-way, so two robots in the same
            // aisle are never opposed and the push chain always has somewhere to go.
            long long lane = 0;
            if (lanes != nullptr && caps.lane_penalty > 0 && c != own) {
                const int step_dir = direction_to(own, c, cols);
                if (step_dir >= 0) {
                    lane = lanes->cost(own, step_dir, caps.lane_penalty);
                }
            }
            const int guide_miss = (preferred >= 0 && c != preferred) ? 1 : 0;
            cand[nc++] = Cand{guide_miss, h + turn + lane, is_ahead, tie_break(i, step_id, c), c};
        }

        // The HOLD DIAGNOSIS (telemetry only -- it changes no decision). Taken BEFORE
        // the sort, while a candidate's identity is still known: how far the robot is
        // now, and how far the BEST neighbour would leave it if nobody else wanted that
        // cell. Together with what it ends up claiming, this separates "held because a
        // rival took the only good cell" (congestion) from "held because no neighbour is
        // any closer at all" (a routing dead end the ranking cannot see out of).
        if (fallback) {
            ++tel.fallback_rankings;
            // WHY. `use_guide` false means there was no route to rank against at all; true means
            // there WAS one and the guide still answered kUnknown -- which it only does when the
            // window's shared d2p expansion budget is gone. Charged once per ranking, to the one
            // cause that actually produced the bound this robot is about to use.
            if (use_guide) {
                ++tel.fb_budget;
            } else {
                ++tel.fb_no_route;
            }
        }
        long long h_own_v = 0;
        long long best_nb_h = kNoNeighbour;
        long long h_ahead_v = kNoNeighbour;   // kNoNeighbour == the cell ahead is not a cell
        for (int k = 0; k < nc; ++k) {
            if (cand[k].cell == own) {
                h_own_v = cand[k].h;
            } else if (cand[k].h < best_nb_h) {
                best_nb_h = cand[k].h;
            }
            if (cand[k].cell == ahead && ahead != own) h_ahead_v = cand[k].h;
        }
        const auto record_outcome = [&](int claimed_cell) {
            // M0: the joint layer's verdict on THIS robot. kNoRoute is the honest label for
            // "it has an errand and the ranking cannot see a way forward" -- on an exact
            // distance that means walled in, and under a bound it means the bound is lying.
            // Either way the ROUTE, not the joint layer, is what failed it.
            if (disposition != nullptr && static_cast<std::size_t>(i) < disposition->size()) {
                PlanDisposition d;
                if (goal < 0) {
                    d = PlanDisposition::kNoErrand;
                } else if (claimed_cell != own) {
                    d = PlanDisposition::kPlanned;
                } else if (h_own_v == 0) {
                    // Standing ON its errand: not a loss -- and now the ledger agrees. This
                    // returned kPlanned, so an empty queue booked the robot STARVED, whose owner
                    // M0 names as PUBLICATION. The comment said "not a loss" while the code fed
                    // the largest loss class in the ledger.
                    d = PlanDisposition::kAtErrand;
                } else if (best_nb_h >= h_own_v) {
                    d = PlanDisposition::kNoRoute;   // nothing is closer: the ranking is blind
                } else {
                    d = PlanDisposition::kHeld;      // a better cell existed, and it lost it
                }
                (*disposition)[static_cast<std::size_t>(i)] = d;
            }
            // WHERE THE ROTATIONS COME FROM. Atlas rotates once every 3 forward moves; the
            // reference planner once every 12, and that 4x is the second of the two factors
            // whose product is the whole throughput gap (1.73 x 1.68 = 2.91). A rotation is
            // three ticks that move the robot nowhere, so it is pure loss -- but "atlas turns
            // too much" is not actionable, because a turn has three different causes with
            // three different owners, and the fleet-level rate cannot tell them apart:
            //
            //   * GEOMETRY  -- the cell ahead is a wall. The path genuinely turns. Nobody's
            //                  fault, and no lever here.
            //   * SHAPE     -- the cell ahead is open but strictly farther from the errand.
            //                  The path genuinely turns, and the owner is the ROUTE: a field
            //                  descended greedily staircases where an A* line would not.
            //   * CONTENTION -- the cell ahead was at least as good, and the robot did not
            //                  get it. This is a DETOUR around traffic, and the owner is the
            //                  joint layer, not the route. Fixing the route would not move it.
            //
            // Ranked BEFORE the claim, so `h_ahead_v` is the cell's true price, not a
            // rationalisation of what the robot ended up with.
            if (claimed_cell != own && claimed_cell != ahead && goal >= 0) {
                if (h_ahead_v == kNoNeighbour) {
                    ++tel.rot_geometry;
                } else if (h_ahead_v > best_nb_h) {
                    ++tel.rot_shape;        // a strictly better neighbour existed elsewhere
                } else {
                    ++tel.rot_contention;   // ahead was AS GOOD as the best, and it lost it
                }
            }
            if (claimed_cell != own) {
                ++tel.moved;
            } else if (goal < 0) {
                ++tel.held_no_errand;
            } else if (h_own_v == 0) {
                ++tel.held_at_errand;
            } else if (best_nb_h < h_own_v) {
                ++tel.held_contended;
                // W0: name the counterfactual owner of THIS hold. `wanted` is the closest cell the
                // robot ranked (h == best_nb_h) that it did not get; classify who took it.
                int wanted = -1;
                for (int k = 0; k < nc; ++k) {
                    if (cand[k].cell != own && cand[k].h == best_nb_h) {
                        wanted = cand[k].cell;
                        break;
                    }
                }
                tel.contend.note(
                    classify_contended(make_contend_facts(i, own, goal, wanted)));
            } else {
                ++tel.held_no_better_cell;
            }
        };

        // GUIDANCE ATTRIBUTION, taken while the un-guided ranking is still knowable.
        //   guided_ranked_first  -- the guidance cell was AMONG the candidates. An infeasible one
        //     never matches and is never counted, so a guided arm that did nothing reads ZERO.
        //   guided_changed_order -- and Atlas would have preferred a DIFFERENT cell, so the key
        //     really moved one above its better. Guidance that merely agrees changed no decision.
        if (witness != nullptr && preferred >= 0 && nc > 0) {
            bool has_preferred = false;
            int unguided_best = 0;
            for (int k = 0; k < nc; ++k) {
                if (cand[k].cell == preferred) has_preferred = true;
                if (k > 0 && ranks_before_unguided(cand[k], cand[unguided_best])) unguided_best = k;
            }
            const bool moved = has_preferred && cand[unguided_best].cell != preferred;
            if (has_preferred) ++witness->guided_ranked_first;
            if (moved) ++witness->guided_changed_order;
        }

        // preference_less (joint/pibt_preference.h): the guidance key first, then the existing Atlas
        // order; its full rationale -- why congestion is NOT a key -- lives with the comparator there.
        std::sort(cand, cand + nc, preference_less);

        // WHAT THIS ROBOT CONSIDERED, in the order it considered it -- recorded AFTER the sort,
        // BEFORE the claim attempt. A tree builds its next sibling from the alternatives the
        // ranking WEIGHED, not from the one that survived contention, and a witness reporting only
        // the winner would make the tree re-derive this list: a second ranking rule, free to drift.
        if (witness != nullptr && static_cast<std::size_t>(i) < witness->candidates.size()) {
            std::vector<int>& ranked = witness->candidates[static_cast<std::size_t>(i)];
            ranked.clear();
            ranked.reserve(static_cast<std::size_t>(nc));
            for (int k = 0; k < nc; ++k) ranked.push_back(cand[k].cell);
        }

        for (int k = 0; k < nc; ++k) {
            const int c = cand[k].cell;
            if (blocked[static_cast<std::size_t>(c)] &&
                !(higher == -1 && c == own)) {
                continue;  // a chain root's origin (cycle veto); the root may still hold
            }
            if (decision[static_cast<std::size_t>(c)] != -1) continue;  // already claimed
            if (higher != -1 &&
                occupied_now[static_cast<std::size_t>(c)] == higher) {
                continue;  // swap through the pusher
            }

            claimed[static_cast<std::size_t>(i)] = c;
            decision[static_cast<std::size_t>(c)] = i;

            const int j = occupied_now[static_cast<std::size_t>(c)];
            if (j != -1 && j != i && claimed[static_cast<std::size_t>(j)] == -1) {
                // PRIORITY INHERITANCE: the occupant inherits this robot's urgency and
                // is asked to vacate. On failure it claims its own cell (overwriting our
                // claim on it), so we simply move to the next candidate -- exactly the
                // reference's control flow, no undo required or correct.
                if (!solve(j, i, depth + 1)) {
                    ++tel.push_failures;
                    claimed[static_cast<std::size_t>(i)] = -1;
                    continue;
                }
                ++tel.pushes;
            }
            record_outcome(c);
            return true;
        }

        claimed[static_cast<std::size_t>(i)] = own;
        decision[static_cast<std::size_t>(own)] = i;
        record_outcome(own);
        return false;
    }
};

// The reference's moveCheck: an FW may only proceed when the robot standing in its
// target cell is ALSO going forward (recursively). A robot that merely CLAIMED a cell
// while rotating has not vacated its own, so anyone driving into it must hold.
bool move_check(int id, std::vector<char>& checked, std::vector<Act>& actions,
                const std::vector<int>& claimed,
                const std::vector<int>& occupied_now) {
    const std::size_t i = static_cast<std::size_t>(id);
    if (checked[i] != 0 && actions[i] == Act::FW) return true;
    checked[i] = 1;
    if (actions[i] != Act::FW) return false;
    const int target = claimed[i];
    if (target < 0) return true;
    const int occupant = occupied_now[static_cast<std::size_t>(target)];
    if (occupant == -1) return true;                       // the cell is already empty
    if (occupant == id) return true;                       // defensive
    if (move_check(occupant, checked, actions, claimed, occupied_now)) return true;
    actions[i] = Act::W;                                   // the chain does not vacate
    return false;
}

}  // namespace

std::vector<Act> pibt_step(const std::vector<RobotState>& states,
                           const std::vector<PibtRobot>& robots,
                           const std::vector<int>& priority_order,
                           const GridView& grid, AgentSize agent_size,
                           const PibtCaps& caps, PibtTelemetry& telemetry,
                           GoalDistance& dist, int step_id, RouteGuide* guide,
                           std::vector<PlanDisposition>* disposition,
                           bool guide_everywhere, const LaneField* lanes,
                           const Deadline* deadline, std::vector<RobotClaim>* claims,
                           const GuidedPreferenceView* guided,
                           const ForcedClaimView* forced, ClaimWitness* witness) {
    const int n = static_cast<int>(states.size());
    const int cells = grid.rows * grid.cols;

    StepSolver s{disposition,
                 states,
                 robots,
                 grid,
                 caps,
                 telemetry,
                 dist,
                 guide,
                 guide_everywhere,
                 lanes,
                 guided,
                 witness,
                 step_id,
                 n,
                 cells,
                 std::vector<int>(static_cast<std::size_t>(cells), -1),
                 std::vector<int>(static_cast<std::size_t>(cells), -1),
                 std::vector<char>(static_cast<std::size_t>(cells), 0),
                 std::vector<int>(static_cast<std::size_t>(n), -1)};

    // Sized ONCE, before anything can write into it. Every robot gets a row -- including the ones
    // that never rank (committed, constrained, deadline-cut), whose candidate list stays EMPTY:
    // "this robot did not choose" is what the tree needs, and a missing row cannot say it. The
    // COUNTERS are NOT reset -- a caller stepping several times into one witness accumulates.
    if (witness != nullptr) {
        witness->claimed.assign(static_cast<std::size_t>(n), -1);
        witness->candidates.assign(static_cast<std::size_t>(n), std::vector<int>{});
    }

    for (int i = 0; i < n; ++i) {
        const int c = states[static_cast<std::size_t>(i)].cell();
        if (c >= 0 && c < cells) s.occupied_now[static_cast<std::size_t>(c)] = i;
    }

    // COMMITTED robots are not re-decidable: the tube model carries a started action to
    // completion whatever we ask. They claim their destination up front so everyone
    // else plans around a fact rather than a hope.
    std::vector<Act> actions(static_cast<std::size_t>(n), Act::W);
    std::vector<char> committed(static_cast<std::size_t>(n), 0);
    for (int i = 0; i < n; ++i) {
        const RobotState& st = states[static_cast<std::size_t>(i)];
        if (!st.is_committed()) continue;
        committed[static_cast<std::size_t>(i)] = 1;
        const Act a = st.current_action();
        actions[static_cast<std::size_t>(i)] = a;
        int dest = st.cell();
        if (a == Act::FW) {
            const int f = forward_cell(st.cell(), st.orientation(), grid);
            if (f >= 0) dest = f;
        }
        s.claimed[static_cast<std::size_t>(i)] = dest;
        s.decision[static_cast<std::size_t>(dest)] = i;
    }

    // THE LOW-LEVEL CONSTRAINT (LaCAM). A forced robot is PRE-CLAIMED here, exactly the way a
    // COMMITTED robot is one loop above, and the solve loop below then SKIPS it -- so the fleet
    // plans AROUND the constraint with full priority inheritance, and no push can move a
    // constrained robot (the push branch only recurses into a robot whose claim is still -1).
    // Validated in ROBOT-INDEX order, not priority order: two constraints on one cell must resolve
    // the same way whatever the priority happened to be, or one search node expands two ways.
    // EVERY REJECTION IS COUNTED AND THE ROBOT IS THEN PLANNED NORMALLY -- never parked on its own
    // cell. A W the search believes was a forced move is a lie it would build a whole subtree on.
    // A COMMITTED robot's pre-claim always wins: the tube model carries its action to completion
    // whatever anyone claims, so a constraint against it is not a constraint but a false prediction.
    if (forced != nullptr && forced->forced_cell != nullptr) {
        const std::vector<int>& want = *forced->forced_cell;
        const int m = std::min(n, static_cast<int>(want.size()));
        for (int i = 0; i < m; ++i) {
            const std::size_t ri = static_cast<std::size_t>(i);
            const int c = want[ri];
            if (c == -1) continue;  // unconstrained: causalPIBT decides, exactly as today
            const bool valid =
                c >= 0 && c < cells && committed[ri] == 0 &&
                (*grid.map)[static_cast<std::size_t>(c)] != 1 &&
                claimable_neighbour(states[ri].cell(), c, grid) &&
                s.decision[static_cast<std::size_t>(c)] == -1;
            if (!valid) {
                if (witness != nullptr) ++witness->forced_rejected;
                continue;
            }
            s.claimed[ri] = c;
            s.decision[static_cast<std::size_t>(c)] = i;
            if (witness != nullptr) ++witness->forced_honoured;
        }
    }

    // P4c: SEED THE CARRIED CLAIMS. A robot that claimed a cell on an earlier rollout step and has
    // not yet reached it KEEPS that cell: the reservation is re-asserted here so nobody else may
    // take it, and the solve loop below SKIPS the robot (it already has a claim) exactly as it skips
    // a committed one. The push branch (`claimed[j] == -1`) therefore cannot move it either.
    //
    // This is the whole mechanism. Without it the solver is rebuilt from nothing every step, so a
    // robot that must ROTATE to enter the cell it just won LOSES that cell while it is turning --
    // and a robot that turned for nothing has produced a W, which is never staged.
    if (caps.multistep_claim && claims != nullptr && static_cast<int>(claims->size()) == n) {
        for (int i = 0; i < n; ++i) {
            const std::size_t ri = static_cast<std::size_t>(i);
            const RobotClaim& c = (*claims)[ri];
            if (c.arrived || c.cell < 0 || c.cell >= cells) continue;
            if (s.claimed[ri] != -1) continue;   // committed: already decided, and it outranks us
            if (s.decision[static_cast<std::size_t>(c.cell)] != -1) continue;  // a committed robot
                                                                               // holds it; yield
            s.claimed[ri] = c.cell;
            s.decision[static_cast<std::size_t>(c.cell)] = i;
        }
    }

    // THE STEP IS INTERRUPTIBLE. Checking the clock BETWEEN steps bounds when a step BEGINS; it
    // does nothing about when it ENDS, and one step over 2,500 robots is worth hundreds of
    // milliseconds. A robot the clock cuts falls through to the fallback below and claims its OWN
    // cell -- it WAITS. That is a shorter plan, never an unsafe one: the certificate still validates
    // it, and the next window re-plans from the physical state.
    //
    // The poll is every 64 robots, not every robot: `expired()` reads a steady_clock, and 2,500 of
    // those on the hot path is a cost of its own.
    int since_poll = 0;
    for (const int i : priority_order) {
        if (i < 0 || i >= n) continue;
        if (++since_poll >= 64) {
            since_poll = 0;
            if (deadline != nullptr && deadline->expired()) {
                telemetry.deadline_hit = true;
                break;
            }
        }
        if (s.claimed[static_cast<std::size_t>(i)] != -1) continue;
        s.solve(i, /*higher=*/-1, /*depth=*/0);
    }
    for (int i = 0; i < n; ++i) {
        if (s.claimed[static_cast<std::size_t>(i)] == -1) {
            const int own = states[static_cast<std::size_t>(i)].cell();
            s.claimed[static_cast<std::size_t>(i)] = own;
        }
    }

    // WHAT PIBT CLAIMED -- taken before move_check and before the certificate, and rewritten by
    // neither. A motion demoted to W has still RESERVED its cell; a search reading the surviving
    // ACTION would conclude the cell was never wanted, and would branch on that fiction.
    if (witness != nullptr) witness->claimed = s.claimed;

    // P4c: LATCH. Every robot's decision becomes its claim for the NEXT rollout step, and it is
    // un-arrived until the robot is physically standing in it. A robot that WAITED latches its own
    // cell, and next step's arrival check flips it to arrived immediately -- so a waiter re-decides
    // every step and is never frozen by its own claim.
    //
    // The moveCheck pass below may demote the ACTION to W. It must NOT clear the claim: a robot
    // held behind an occupant that has not vacated yet keeps its reservation on the cell ahead and
    // takes it the instant the occupant leaves. That is the difference between waiting FOR
    // something and waiting for NOTHING.
    if (caps.multistep_claim && claims != nullptr && static_cast<int>(claims->size()) == n) {
        for (int i = 0; i < n; ++i) {
            const std::size_t ri = static_cast<std::size_t>(i);
            (*claims)[ri] = RobotClaim{s.claimed[ri], /*arrived=*/false};
        }
    }

    // ---- derive the actions from the claims, then the moveCheck pass -------------
    for (int i = 0; i < n; ++i) {
        if (committed[static_cast<std::size_t>(i)]) continue;
        actions[static_cast<std::size_t>(i)] =
            action_for(states[static_cast<std::size_t>(i)],
                       s.claimed[static_cast<std::size_t>(i)], grid);
    }
    std::vector<char> checked(static_cast<std::size_t>(n), 0);
    for (int i = 0; i < n; ++i) {
        if (committed[static_cast<std::size_t>(i)]) continue;
        move_check(i, checked, actions, s.claimed, s.occupied_now);
    }

    // ---- the SAFETY AUTHORITY is unchanged --------------------------------------
    // PIBT reasons over cells; the simulator resolves CONTINUOUS swept boxes with an
    // agent-ID-ordered DFS. Only the certified vector escapes; any demotion is counted,
    // never hidden.
    std::vector<AgentState> prev;
    prev.reserve(static_cast<std::size_t>(n));
    for (const RobotState& st : states) prev.push_back(st.to_tube_state());
    const Certificate cert = certify(grid, prev, actions, agent_size);
    for (int i = 0; i < n; ++i) {
        const Act want = actions[static_cast<std::size_t>(i)];
        const Act got = cert.certified[static_cast<std::size_t>(i)];
        if (is_motion(want) && !is_motion(got)) ++telemetry.demoted_by_certificate;
        if (is_motion(got)) ++telemetry.certified_motions;
    }
    return cert.certified;
}

PibtPlan pibt_rollout(const std::vector<RobotState>& states,
                      const std::vector<PibtRobot>& robots,
                      const std::vector<int>& priority_order, const GridView& grid,
                      AgentSize agent_size, int steps, GoalDistance& dist,
                      const PibtCaps& caps, const Deadline* deadline,
                      RouteGuide* guide, bool guide_everywhere, const LaneField* lanes) {
    const int n = static_cast<int>(states.size());
    PibtPlan plan;
    plan.actions.assign(static_cast<std::size_t>(n), std::vector<Act>{});
    plan.predicted = states;
    plan.disposition.assign(static_cast<std::size_t>(n), PlanDisposition::kNoErrand);
    const int k = steps > 0 ? steps : 1;

    std::vector<RobotState> cur = states;

    // P4c: THE CARRIED CLAIMS. Owned HERE, for exactly the length of this rollout, and destroyed
    // with it. The incumbent does the same (planner.cpp:2016 resets `decided` at the top of every
    // episode, :2704 restores it) and for the same reason: a claim that survived a plan() call would
    // be a reservation held by a robot the NEXT window has already re-planned somewhere else -- a
    // ghost. Its executor-side cousin cost this fleet 80% of its throughput when it was tried, and
    // the lesson recorded then was that a claim's rank, age and identity ARE the commitment. This
    // one commits nothing beyond the rollout that made it.
    std::vector<RobotClaim> claims(static_cast<std::size_t>(n));

    for (int step = 0; step < k; ++step) {
        // A rollout step is a WORK UNIT: it must not BEGIN past the deadline. Every
        // step already produced was certified, so cutting here yields a shorter plan,
        // never an unsafe one.
        if (deadline != nullptr && deadline->expired()) {
            plan.telemetry.deadline_hit = true;
            break;
        }

        // ARRIVAL. A claim is live only until the robot is standing in the cell it claimed; from
        // that moment the robot is free to decide again. A robot still on its way -- rotating
        // toward the cell, or held behind an occupant that has not vacated -- keeps it.
        if (caps.multistep_claim) {
            for (int i = 0; i < n; ++i) {
                const std::size_t ri = static_cast<std::size_t>(i);
                if (claims[ri].cell < 0) {
                    claims[ri] = RobotClaim{cur[ri].cell(), /*arrived=*/true};
                } else if (cur[ri].cell() == claims[ri].cell) {
                    claims[ri].arrived = true;
                }
            }
        }

        const std::vector<Act> certified =
            pibt_step(cur, robots, priority_order, grid, agent_size, caps,
                      plan.telemetry, dist, step, guide,
                      step == 0 ? &plan.disposition : nullptr, guide_everywhere, lanes,
                      deadline, caps.multistep_claim ? &claims : nullptr);
        for (int i = 0; i < n; ++i) {
            plan.actions[static_cast<std::size_t>(i)].push_back(
                certified[static_cast<std::size_t>(i)]);
        }
        ++plan.telemetry.steps;

        std::vector<RobotState> next;
        next.reserve(static_cast<std::size_t>(n));
        for (int i = 0; i < n; ++i) {
            const RobotState& st = cur[static_cast<std::size_t>(i)];
            const TubeState after =
                advance_action(st.to_tube_state(),
                               certified[static_cast<std::size_t>(i)], grid.cols,
                               st.counter_max());
            next.push_back(
                RobotState::from_tube_state(after, st.robot_id(), 0, 0, false));
        }
        cur = std::move(next);
    }
    plan.predicted = std::move(cur);
    return plan;
}

}  // namespace atlas

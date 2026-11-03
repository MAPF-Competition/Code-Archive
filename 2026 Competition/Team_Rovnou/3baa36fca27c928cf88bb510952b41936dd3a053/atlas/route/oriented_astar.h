#pragma once
// atlas::OrientedAStar -- deterministic single-agent oriented A* over an immutable
// OrientedTopology (A2; PLANNER_FOUNDATION 6.1). It answers ONE question, exactly:
// from a robot's correct 2026 planning-start state, what legal FW/CR/CCR sequence
// reaches its next ordered errand cell while preserving any committed action?
//
// It is NOT a joint/safety layer. Independent routes from two robots may collide;
// making them jointly executable is J1's job (PLANNER_FOUNDATION 12). This search
// checks only single-robot legality against the topology.
//
// The pipeline (PLANNER_FOUNDATION 6.1):
//   1. validate the request and derive the POST-COMMIT boundary state (a committed
//      FW starts the search at the forward destination; a committed rotation at the
//      completed orientation; a non-committed robot at its own boundary);
//   2. return AlreadyAtGoal (empty route) when the discrete state already satisfies
//      the errand AND there is no committed action;
//   3. search with exact action-tick g (every FW/CR/CCR costs d) and an ADMISSIBLE
//      oriented lower bound: Manhattan cell distance * d PLUS one required initial
//      turn when no shortest first move matches the current orientation. The bound
//      only prunes; it never selects a fleet action by itself;
//   4. check every forward edge against the topology (row-wrap safe);
//   5. stop at ANY orientation of the target cell;
//   6. reconstruct an Act suffix and prepend committed metadata, not a duplicate;
//   7. REPLAY the suffix (and any committed head) through geom next_state and assert
//      it reaches the goal cell;
//   8. return an explicit deterministic status.
//
// Determinism: the open set is ordered by the strict total key (f, g, state_id),
// successors are generated in a fixed order, and relaxation is strict-improvement,
// so repeated runs are byte-identical. The deterministic effort budget is an
// explicit expansion cap (max_expansions); a wall clock is never read here.
//
// WHY HEADER-INLINE. The atlas framework-free unit suite compiles each test as a
// SINGLE translation unit and links no library object (atlas/Makefile `unit` rule
// is `$(CXX) $(UNIT_FLAGS) $< -o $@`). An out-of-line definition in
// oriented_astar.cpp would leave oriented_astar_test with undefined symbols and
// break `make -C atlas unit`. Defining the search `inline` here keeps it visible
// to that single-TU test while remaining ODR-safe if the unit rule is later taught
// to link atlas/**/*.cpp (the durable fix). This mirrors map/oriented_topology.h
// and exec/staged_queue.h; see oriented_astar.cpp and the R1 open-risk note.
#include <algorithm>
#include <climits>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <vector>

#include "core/action.h"
#include "route/edge_price.h"   // EdgePriceSnapshot, SelfFlow (the priced route)
#include "route/lane_field.h"   // LaneField (N5b one-way bias, baked into the route)
#include "core/orientation.h"
#include "geom/action_tube.h"       // TubeState, next_state (replay postcondition)
#include "map/oriented_topology.h"
#include "route/route.h"
#include "route/route_request.h"
#include "runtime/deadline.h"        // Deadline (optional wall-clock budget)

namespace atlas {

// The four terminal outcomes of a route query (PLANNER_FOUNDATION 6.1.9).
//   Found         -- a legal suffix reaching the errand cell (>=0 new actions with,
//                    possibly, a committed head).
//   AlreadyAtGoal -- the discrete state already satisfies the errand and there is
//                    no committed action; the route is empty.
//   Unreachable   -- no oriented path exists (goal in another component / a wall).
//   Deadline      -- the deterministic expansion cap was hit before the goal.
enum class RouteStatus { Found, AlreadyAtGoal, Unreachable, Deadline };

inline const char* name(RouteStatus s) {
    switch (s) {
        case RouteStatus::Found: return "Found";
        case RouteStatus::AlreadyAtGoal: return "AlreadyAtGoal";
        case RouteStatus::Unreachable: return "Unreachable";
        case RouteStatus::Deadline: return "Deadline";
    }
    return "?";
}

// Bounded search diagnostics (PLANNER_FOUNDATION 11). Counts only; no score claim.
struct RouteSearchStats {
    long long expansions = 0;   // states popped and expanded (non-stale, non-goal)
    long long generated = 0;    // relaxations that improved a state's g
    long long peak_open = 0;    // high-water open-set size
    long long lane_charged = 0; // forward relaxations a one-way lane actually surcharged
};

// The value returned by a query. `route` is present for Found and AlreadyAtGoal
// (the latter an empty route); absent for Unreachable and Deadline. A2 does not
// yet return a persistent suffix on Deadline (a later node does).
struct RouteResult {
    RouteStatus status;
    std::optional<Route> route;
    RouteSearchStats stats;
};

class OrientedAStar {
public:
    // The topology is an immutable artifact that must outlive the searcher.
    //
    // SCRATCH OWNERSHIP (P3 big-map scaling; the measured 0-tasks root cause). The
    // searcher OWNS its search arrays and reuses them across calls, clearing them in
    // O(states touched) via a generation stamp. It used to value-initialise three
    // full-map arrays (dist/parent/parent_action, each sized state_count = 4 x free
    // cells) on EVERY call:
    //     orz  656x1491 : 48.4 MB per call -- a 6-cell route took 1,735 us / 44 exp
    //     iron 1912x1800: 170.5 MB per call -- a 6-cell route took 5,812 us / 6 exp
    // Six expansions costing 5.8 ms is the whole story: the search was free, the
    // allocation was fatal, and a 1000 ms window fitted ~172 searches for 2000
    // robots -- so almost no robot ever received a route and atlas completed ZERO
    // tasks on every big map.
    //
    // THREADING: the scratch makes find_route() non-reentrant on ONE instance. That
    // is the contract this class already had in practice -- GreedyScheduler owns the
    // only instance (planner_) alongside its already-mutable RouteCache, and the
    // Atlas planner drives it from a single thread. A second thread needs a second
    // OrientedAStar (they share only the immutable topology).
    explicit OrientedAStar(const OrientedTopology& topology) : topology_(topology) {}

    // Run one query. `max_expansions <= 0` means unlimited; a positive cap makes a
    // deterministic Deadline reachable for tests and budget guards. `wall` is an
    // optional wall-clock budget (recovery §2.5/finding 5): when non-null it is polled
    // during expansion and the search returns Deadline once it expires, so a single A*
    // can never run past the planning window.
    //
    // `avoid_cells` (recovery §4.8 D5 global-reroute) is an optional set of map cells
    // the search must NOT route THROUGH: a forward edge whose destination cell is
    // listed is pruned as if it were a wall, so a robot persistently blocked on its
    // straight-line head is routed around the jam if any alternate path exists. Only
    // FORWARD edges are pruned (rotations never change cell, so the start cell -- which
    // must stay reachable -- is never forbidden); a target reachable ONLY through an
    // avoided cell becomes Unreachable (best-effort reroute -- the robot then waits).
    // The set is expected to be tiny (typically the single blocked forward cell); a
    // null pointer or empty vector is exactly the pre-reroute search. Throws
    // std::invalid_argument on a corrupt request (start off a free cell, goal out
    // of range, d < 1, a committed non-motion action).
    // THE PRICE THIS SEARCH PAYS, and the robot it excludes.
    //
    // This is the reference planner's actual mechanism, ported to atlas's (cell, orientation) state
    // space. The reference searches over CELLS and prices every step by the flow field
    // (default_planner/search.cpp:110-121); its comparator and its RELAXATION rule both use
    // op_flow + all_vertex_flow + f (search_node.h:106, :116), so the price decides the PATH, not
    // merely the pop order -- it is A* over a priced edge cost, and nothing less.
    //
    // In an oriented state space the mapping is exact and lossless: a FORWARD edge (u,o) -> (v,o)
    // travels direction `o`, so it is priced with the flow on (u,o); CR and CCR do not change cell,
    // deposit no flow, and pay NOTHING. The reference's flow is keyed by the CELL DELTA
    // (default_planner/utils.cpp:7-11), never by robot orientation, so the index transfers directly.
    //
    // `self` is the searching robot's OWN current route, and its traffic is subtracted before the
    // price is formed. The reference gets this by mutating the field (remove_traj -> astar ->
    // add_traj); atlas cannot, because its snapshot is immutable so that many searches may read it
    // at once -- so the subtraction rides along here. Without it a robot pays for its own traffic
    // TWICE on exactly the edges it has already chosen, which is measured in edge_price_test.
    //
    // lambda scales the price against the step. A step costs `d` TICKS here and 1 in the reference,
    // so a price unit is multiplied by `d` to carry the reference's own weight of 1-per-move.
    // lambda == 0 reduces the search EXACTLY to the unpriced shortest path -- byte for byte, which
    // is the property that makes the A/B one number.
    struct RoutePrice {
        const EdgePriceSnapshot* snapshot = nullptr;
        const SelfFlow* self = nullptr;   // the SEARCHER's own route: subtracted, never charged
        // THE GAUSS-SEIDEL FLOW. When set, this is read INSTEAD of the snapshot, and the caller has
        // already REMOVED the searcher's own path from it (the reference's remove_traj/add_traj,
        // flow.cpp:117-132) -- so out_flow() is everyone else and no SelfFlow is needed. Agent i+1
        // then searches against a world that already contains agent i's NEW route, which is what
        // makes an equilibrium instead of a stampede. The immutable snapshot cannot do this, and
        // MEASURED it does not: pricing routes off a shared snapshot made the fleet MORE
        // concentrated (busiest 1%: 10.87% -> 12.60%), because it told every robot the same lie at
        // the same time.
        const LiveFlow* live = nullptr;
        PriceMode mode = PriceMode::kHeadOnAndCrowd;
        int pmax = 0;                     // the clamp, for the live flow (the snapshot carries its own)
        int lambda = 0;
        // THE STATIC ONE-WAY LANE BIAS (LORR_ATLAS_ROUTE_LANES). Independent of the congestion
        // price above: a wrong-way FORWARD step costs an extra lane_penalty per move, so the route
        // the fleet follows is lane-consistent with the lane-weighted d2p PIBT ranks against. It is
        // a SEPARATE addend (never folded into the congestion term's lambda gate) so a lane-only
        // route -- lambda 0, no snapshot -- still charges lanes. lanes==nullptr / penalty<=0 is
        // byte-identical to the unpriced search.
        const LaneField* lanes = nullptr;
        int lane_penalty = 0;
    };

    RouteResult find_route(const RouteRequest& request, int max_expansions = 0,
                           const Deadline* wall = nullptr,
                           const std::vector<int>* avoid_cells = nullptr,
                           const RoutePrice* price = nullptr) const;

    // How many times the owned scratch was (re)sized. It must be 1 for the whole life
    // of an instance on a fixed map -- the observable that pins the scaling contract.
    long long scratch_allocations() const { return scratch_allocations_; }

private:
    const OrientedTopology& topology_;

    // ---- owned, reused search scratch (see the class comment) ---------------
    // A state's entry is LIVE iff stamp_[s] == generation_; a stale entry reads as
    // "unvisited" (dist = LLONG_MAX, parent = kNoState). So a new search costs one
    // ++generation_ instead of three full-map fills. `mutable` because the search is
    // logically const (it returns a value and mutates no observable state), exactly
    // like GreedyScheduler's mutable RouteCache.
    struct PqNode { long long f; long long g; int state; };
    struct PqWorse {
        // Orders the heap so the POPPED node is the smallest (f, g, state): a strict
        // total order, so pops -- and therefore the reconstructed route -- are
        // byte-identical across runs and across hosts.
        bool operator()(const PqNode& a, const PqNode& b) const {
            if (a.f != b.f) return a.f > b.f;
            if (a.g != b.g) return a.g > b.g;
            return a.state > b.state;
        }
    };
    mutable std::vector<long long> dist_;
    mutable std::vector<int> parent_;
    mutable std::vector<Act> parent_action_;
    mutable std::vector<std::uint32_t> stamp_;
    mutable std::vector<PqNode> open_;      // heap storage, capacity reused
    mutable std::uint32_t generation_ = 0;  // 0 == "no live entry" (stamp_ starts 0)
    mutable long long scratch_allocations_ = 0;

    // Start a fresh search: bump the generation (allocating the scratch on the first
    // call) so every previously written entry reads as unvisited. On the (practically
    // unreachable) 2^32 wrap the stamps are refilled once and the generation restarts
    // at 1 -- the ONLY O(state_count) path left, and it is exact, not per call.
    void begin_search() const {
        const std::size_t sc = static_cast<std::size_t>(topology_.state_count());
        if (stamp_.size() != sc) {
            dist_.assign(sc, LLONG_MAX);
            parent_.assign(sc, OrientedTopology::kInvalidState);
            parent_action_.assign(sc, Act::NA);
            stamp_.assign(sc, 0u);
            generation_ = 0;
            ++scratch_allocations_;
        }
        if (++generation_ == 0u) {          // wrap: retire every stale stamp exactly once
            std::fill(stamp_.begin(), stamp_.end(), 0u);
            generation_ = 1u;
        }
        open_.clear();                      // keeps capacity: no per-call heap growth
    }
    bool visited(int s) const {
        return stamp_[static_cast<std::size_t>(s)] == generation_;
    }
    long long dist_of(int s) const {
        return visited(s) ? dist_[static_cast<std::size_t>(s)] : LLONG_MAX;
    }
    void relax(int s, long long g, int parent, Act action) const {
        const std::size_t i = static_cast<std::size_t>(s);
        stamp_[i] = generation_;
        dist_[i] = g;
        parent_[i] = parent;
        parent_action_[i] = action;
    }

    // ---- admissible oriented lower bound (in action ticks) ------------------
    // Manhattan cell distance * d, PLUS one initial turn * d when Manhattan > 0 and
    // the state's orientation is not a productive direction toward the goal. Walls
    // only lengthen a path, so ignoring them keeps the bound admissible.
    long long heuristic(int cell, int orientation, int goal_cell, int d) const {
        const int cols = topology_.cols();
        const int drow = (goal_cell / cols) - (cell / cols);
        const int dcol = (goal_cell % cols) - (cell % cols);
        const long long manhattan =
            static_cast<long long>(std::abs(drow)) + std::abs(dcol);
        if (manhattan == 0) return 0;  // already the goal cell
        // Productive directions decrease |drow| or |dcol|.
        bool productive = false;
        if (dcol > 0 && orientation == kEast) productive = true;
        if (dcol < 0 && orientation == kWest) productive = true;
        if (drow > 0 && orientation == kSouth) productive = true;
        if (drow < 0 && orientation == kNorth) productive = true;
        const long long initial_turn = productive ? 0 : 1;
        return (manhattan + initial_turn) * static_cast<long long>(d);
    }

    // Replay the committed head (if any) then the suffix through geom next_state
    // from the ACTUAL robot state, and report whether the robot ends on goal_cell.
    // The postcondition (step 7): a returned Found/AlreadyAtGoal route must pass.
    bool replay_reaches_goal(const RouteRequest& request, const Route& route) const {
        const int cols = topology_.cols();
        const int d = request.start().counter_max();
        TubeState s = request.start().to_tube_state();
        // Drive a committed motion to completion (next_state ignores `requested`
        // while a counter is nonzero, so it advances the committed action).
        if (request.start().is_committed()) {
            const Act committed = request.start().current_action();
            const int remaining =
                request.start().counter_max() - request.start().counter_count();
            for (int i = 0; i < remaining; ++i) s = next_state(s, committed, cols);
        }
        // Run each new suffix action to completion (d successful ticks each).
        for (const RouteAction& ra : route.actions()) {
            const Act a = ra.action();
            for (int i = 0; i < d; ++i) s = next_state(s, a, cols);
        }
        return s.location == request.goal_cell();
    }
};

// --------------------------------------------------------------------------- //
// find_route
// --------------------------------------------------------------------------- //
inline RouteResult OrientedAStar::find_route(const RouteRequest& request,
                                             int max_expansions,
                                             const Deadline* wall,
                                             const std::vector<int>* avoid_cells,
                                             const RoutePrice* price) const {
    // THE PRICE OF A FORWARD STEP, in TICKS, with the searcher's own traffic subtracted.
    // Zero unless a price is supplied AND lambda > 0 -- so an unpriced search is byte-identical to
    // the one that shipped, which is what makes the A/B one number rather than two planners.
    const int price_cols = topology_.cols();
    const auto step_price = [price, price_cols](int from_cell, int to_cell,
                                                long long d) -> long long {
        if (price == nullptr || price->lambda <= 0) return 0;
        if (price->snapshot == nullptr && price->live == nullptr) return 0;
        const int diff = to_cell - from_cell;
        int dir = -1;
        if (diff == 1) dir = 0;                 // east   -- the reference's get_d, exactly
        else if (diff == price_cols) dir = 1;   // south
        else if (diff == -1) dir = 2;           // west
        else if (diff == -price_cols) dir = 3;  // north
        if (dir < 0) return 0;                  // not 4-adjacent: the flow field never counted it
        const long long p =
            price->live != nullptr
                ? price->live->price(from_cell, to_cell, dir, price->pmax, price->mode)
                : price->snapshot->price(from_cell, to_cell, dir, price->self);
        // A price unit is worth ONE MOVE, which is `d` ticks here and 1 in the reference. Scaling
        // by d carries the reference's own weight of 1 across the change of unit; lambda then tunes
        // it. The heuristic is untouched and every priced edge costs at least `d`, so h still never
        // overestimates: the search stays ADMISSIBLE, and a re-expansion stays impossible.
        return p * static_cast<long long>(price->lambda) * d;
    };
    // THE STATIC LANE SURCHARGE, in TICKS. A SEPARATE addend from step_price: it has no lambda and
    // no snapshot/live gate, so a lane-only route (lambda 0) still pays it. A wrong-way forward step
    // costs lane_penalty per move -- times `d` to carry that per-move weight into tick units, exactly
    // as step_price scales its own unit -- so a wrong-way step ties a `penalty`-cell detour. It is
    // non-negative, so h (untouched) is never an over-estimate and the search stays admissible.
    const auto step_lane = [price, price_cols](int from_cell, int to_cell, long long d) -> long long {
        if (price == nullptr || price->lanes == nullptr || price->lane_penalty <= 0) return 0;
        const int diff = to_cell - from_cell;
        int dir = -1;
        if (diff == 1) dir = 0;
        else if (diff == price_cols) dir = 1;
        else if (diff == -1) dir = 2;
        else if (diff == -price_cols) dir = 3;
        if (dir < 0) return 0;
        return price->lanes->cost(from_cell, dir, price->lane_penalty) * d;
    };
    // Cell-avoidance membership (recovery §4.8 D5 reroute). The set is tiny (typically
    // one cell), so a linear scan is cheaper than allocating a per-cell mask each call;
    // an empty/absent set makes this always false (the pre-reroute search).
    const auto is_avoided = [avoid_cells](int cell) -> bool {
        if (avoid_cells == nullptr) return false;
        for (int c : *avoid_cells) {
            if (c == cell) return true;
        }
        return false;
    };
    const RobotState& start = request.start();
    const int rows = topology_.rows();
    const int cols = topology_.cols();
    const int cells = rows * cols;
    const int goal_cell = request.goal_cell();
    const int d = start.counter_max();
    constexpr int kNoState = OrientedTopology::kInvalidState;

    // ---- validation: a corrupt request is a caller bug, not a route outcome --
    if (d < 1) {
        throw std::invalid_argument("OrientedAStar: counter_max (d) must be >= 1");
    }
    if (goal_cell < 0 || goal_cell >= cells) {
        throw std::invalid_argument("OrientedAStar: goal cell out of map range");
    }
    if (start.cell() < 0 || start.cell() >= cells ||
        !topology_.is_free(start.cell())) {
        throw std::invalid_argument("OrientedAStar: start is not on a free cell");
    }
    if (!is_orientation(start.orientation())) {
        throw std::invalid_argument("OrientedAStar: start orientation out of range");
    }
    if (start.is_committed() && !is_motion(start.current_action())) {
        throw std::invalid_argument(
            "OrientedAStar: a committed action must be a motion (FW/CR/CCR)");
    }

    // R2 (owner 2nd review finding 3): a search must not BEGIN past the deadline.
    // Fail-closed BEFORE the full-map dist/parent arrays are allocated and before
    // any expansion -- an already-expired wall returns Deadline with zero work.
    if (wall != nullptr && wall->expired()) {
        return RouteResult{RouteStatus::Deadline, std::nullopt, RouteSearchStats{}};
    }

    // A wall goal (in range but not free) can never be reached.
    const int goal_fi = topology_.free_index_of(goal_cell);
    if (goal_fi == OrientedTopology::kInvalidIndex) {
        return RouteResult{RouteStatus::Unreachable, std::nullopt, RouteSearchStats{}};
    }

    // ---- derive the POST-COMMIT boundary the suffix departs from ------------
    // committed is nullopt for a robot at an action boundary; otherwise it is the
    // exact committed motion (metadata prepended to the Route, never re-issued).
    std::optional<FrozenPrefix> committed = start.frozen_prefix();
    int post_cell = start.cell();
    int post_ori = start.orientation();
    if (committed.has_value()) {
        const Act a = committed->action();
        if (a == Act::FW) {
            if (!forward_legal(post_cell, post_ori, rows, cols)) {
                throw std::invalid_argument(
                    "OrientedAStar: committed FW is an illegal move");
            }
            post_cell = post_cell + forward_delta(post_ori, cols);
            if (!topology_.is_free(post_cell)) {
                throw std::invalid_argument(
                    "OrientedAStar: committed FW enters a wall");
            }
        } else if (a == Act::CR) {
            post_ori = turn_cw(post_ori);
        } else {  // Act::CCR
            post_ori = turn_ccw(post_ori);
        }
    } else if (start.cell() == goal_cell) {
        // ---- AlreadyAtGoal: uncommitted and already on the errand cell ------
        Route route(start.cell(), start.orientation(), goal_cell, 0, std::nullopt,
                    std::vector<RouteAction>{});
        return RouteResult{RouteStatus::AlreadyAtGoal, std::move(route),
                           RouteSearchStats{}};
    }

    const int start_state = topology_.state_of_cell(post_cell, post_ori);
    // post_cell was validated free above, so start_state is a real state.

    // ---- deterministic oriented A* over the OWNED, REUSED scratch -----------
    // begin_search() bumps the generation stamp: every entry written by a previous
    // search reads as unvisited, so this costs O(1) instead of three full-map fills
    // (the big-map 0-tasks root cause). The heap storage keeps its capacity, so a
    // steady-state search allocates nothing at all. Pop order, relaxation order and
    // the reconstructed route are UNCHANGED -- pinned by the route-digest golden in
    // tests/unit/route_scaling_test.cpp.
    begin_search();
    const PqWorse worse{};

    RouteSearchStats stats;
    relax(start_state, 0, kNoState, Act::NA);
    open_.push_back(
        PqNode{heuristic(post_cell, post_ori, goal_cell, d), 0, start_state});
    std::push_heap(open_.begin(), open_.end(), worse);
    stats.peak_open = 1;

    int goal_state = kNoState;
    while (!open_.empty()) {
        std::pop_heap(open_.begin(), open_.end(), worse);
        const PqNode node = open_.back();
        open_.pop_back();
        if (node.g > dist_of(node.state)) continue;  // stale duplicate

        // Goal test on POP (with re-opening below) guarantees an optimal cost for
        // an admissible heuristic; stop at ANY orientation of the target cell.
        if (topology_.state_free_index(node.state) == goal_fi) {
            goal_state = node.state;
            break;
        }
        ++stats.expansions;
        if (max_expansions > 0 && stats.expansions > max_expansions) {
            return RouteResult{RouteStatus::Deadline, std::nullopt, stats};
        }
        // Wall-clock budget (finding 5): a single A* must not run past the planning
        // window. Poll every 256 expansions to keep the clock read off the hot path.
        if (wall != nullptr && (stats.expansions & 0xFF) == 0 && wall->expired()) {
            return RouteResult{RouteStatus::Deadline, std::nullopt, stats};
        }

        const int s = node.state;
        const int succ[3] = {topology_.forward_successor(s),
                             topology_.cr_successor(s), topology_.ccr_successor(s)};
        const Act acts[3] = {Act::FW, Act::CR, Act::CCR};
        for (int k = 0; k < 3; ++k) {
            const int ns = succ[k];
            if (ns == kNoState) continue;             // no such edge / row wrap / wall
            // FORWARD (k == 0) is the only cell-changing edge; prune it when its
            // destination cell is avoided (recovery §4.8 D5 reroute), so the search
            // routes around a persistently blocked cell instead of re-proposing it.
            if (k == 0 && is_avoided(topology_.state_cell(ns))) continue;
            // Only FORWARD changes cell, so only FORWARD deposits flow and only FORWARD pays.
            // CR/CCR rotate in place: the reference does not model them at all, and charging them
            // congestion would price a robot for turning inside its own square.
            const long long lane_edge =
                (k == 0) ? step_lane(topology_.state_cell(s), topology_.state_cell(ns), d) : 0;
            const long long ng = node.g + d +
                                 (k == 0 ? step_price(topology_.state_cell(s),
                                                      topology_.state_cell(ns), d)
                                         : 0) +
                                 lane_edge;
            if (ng < dist_of(ns)) {                   // strict improvement re-opens
                if (lane_edge > 0) ++stats.lane_charged;
                relax(ns, ng, s, acts[k]);
                ++stats.generated;
                open_.push_back(PqNode{
                    ng + heuristic(topology_.state_cell(ns),
                                   topology_.state_orientation(ns), goal_cell, d),
                    ng, ns});
                std::push_heap(open_.begin(), open_.end(), worse);
                if (static_cast<long long>(open_.size()) > stats.peak_open) {
                    stats.peak_open = static_cast<long long>(open_.size());
                }
            }
        }
    }

    if (goal_state == kNoState) {
        return RouteResult{RouteStatus::Unreachable, std::nullopt, stats};
    }

    // Wall-clock budget at the RECONSTRUCTION boundary (finding 5 / recovery §4.5):
    // the goal was found, but rebuilding + replaying the suffix is another work unit.
    // A tier/work unit must not BEGIN past the deadline, so if the wall expired while
    // the expansion loop ran, stop here and return Deadline rather than spending the
    // reconstruction/replay time. The caller treats Deadline as "no route this cycle"
    // (the robot waits) -- a valid partial result, never busy work after the deadline.
    if (wall != nullptr && wall->expired()) {
        return RouteResult{RouteStatus::Deadline, std::nullopt, stats};
    }

    // ---- reconstruct the Act suffix (goal back to the post-commit start) ----
    // An empty suffix is valid: the committed head alone reaches the goal.
    std::vector<RouteAction> actions;
    for (int s = goal_state; s != start_state; s = parent_[static_cast<std::size_t>(s)]) {
        actions.push_back(
            RouteAction::motion(parent_action_[static_cast<std::size_t>(s)]));
    }
    std::reverse(actions.begin(), actions.end());

    const long long cost = dist_[static_cast<std::size_t>(goal_state)];  // actions * d
    Route route(post_cell, post_ori, goal_cell, cost, committed, std::move(actions));

    // ---- replay postcondition (step 7): the route must reach the goal cell --
    if (!replay_reaches_goal(request, route)) {
        throw std::logic_error(
            "OrientedAStar: route replay did not reach the goal cell");
    }
    return RouteResult{RouteStatus::Found, std::move(route), stats};
}

}  // namespace atlas

#pragma once
// atlas::EdgePriceSnapshot -- an IMMUTABLE congestion price over cells, and the priced
// path search that consumes it.
// Framework-FREE: standard library + atlas headers only.
//
// WHY. Ranking PIBT's candidates against the robot's own route LOSES to greedy descent of a
// goal field -- measured three times, on random: 944 -> 564 (stale route), -> 794 (fresh
// route, but an oriented A* per window eats the deadline), -> 844 (free, fresh, straightened
// route). The third failure is the informative one: the route is now cheap, current and
// straight, and following it is STILL worse. Because a SHORTEST path over the raw map drives
// straight into congestion, while greedy descent -- for all its zig-zagging -- FLOWS AROUND
// a jam, since it re-decides from wherever it lands.
//
// The reference planner's trajectory is not a shortest path. It is an A* over a FLOW field:
// the cheapest path GIVEN THE TRAFFIC. That is the entire difference, and it is why
// route-following is not a lever on its own -- it is the CONSUMER of a price.
//
// THE STRUCTURE IS DELIBERATELY NOT A PORT OF TrajLNS. That class is a mutable monolith and
// copying it would import its serial shape wholesale. Here the price is an IMMUTABLE
// SNAPSHOT: it is built once, by a deterministic reduction over the routes currently in
// flight, and every route search then reads it without writing to it. Nothing in the search
// mutates shared state, so the searches are independent by construction -- which is what
// makes them parallelisable later WITHOUT changing a single answer. A Jacobi sweep where
// every worker reads the same stale price is a different algorithm from the Gauss-Seidel one
// that was measured, so the snapshot is refreshed on a CADENCE and the search never sees a
// half-updated one.
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <queue>
#include <unordered_map>
#include <vector>

#include "core/orientation.h"
#include "geom/box_motion.h"  // GridView

namespace atlas {

// THE PRICE IS DIRECTIONAL, AND THAT IS THE WHOLE MECHANISM. A first version priced a cell
// by how many routes crossed it -- "avoid anything busy" -- and it COLLAPSED the fleet
// (random 486 -> 173): robots scattered onto long detours to avoid lanes that were perfectly
// fine to use. A busy ONE-WAY lane is not a problem. A contested TWO-WAY corridor is.
//
// So the price is what the reference planner's is: for each cell, how many routes LEAVE it
// in each of the four directions. The cost of a step is then a HEAD-ON ESTIMATE --
//
//     contra(cur -> next, d) = (flow[cur].d[d] + 1) * flow[next].d[opposite(d)]
//
// -- which is how many robots are coming AT me down the cell I want to enter. It is ZERO on
// a one-way lane no matter how busy, and it is large exactly where two streams meet.
//
// Nothing writes to the snapshot after build(), so any number of searches may read it at
// once and all of them get the same answer. That property, not the speed, is what the
// parallel node buys.
// THE PRICE IS A SMALL NON-NEGATIVE INTEGER, AND THAT IS NOT A DETAIL.
//
// It is going into the GOAL-DISTANCE FIELD, not into a route search -- because atlas's PIBT ranks
// CELLS by that field, route-following lost to field-descent in six variants, and the field is
// the price's only way into a decision here. It is also the lesson the lanes taught twice: a
// local cost that does not live in the global objective does not work (fulfill -85% as a one-step
// PIBT surcharge; +151% baked into the field).
//
// The field is a DIAL: its ring is (1 + max edge cost) buckets wide, which is what makes a
// weighted field as cheap as the BFS it replaces. So every term of that edge cost must be a small
// bounded non-negative integer. The reference's op_flow is a PRODUCT of two flows and is
// unbounded; used raw it would blow the ring out to the size of the map and hand back the O(n^2)
// frontier the dial was built to remove. So the price is QUANTIZED and CLAMPED to Pmax, and that
// is an invariant of the type, not a tuning knob.
//
// ACCUMULATE -> SEAL -> READ. Nothing writes to a sealed snapshot, so any number of field builds
// may read it at once and all get the same answer. That property, not speed, is what makes the
// parallel prewarm safe, and it is why the epoch is a SNAPSHOT rather than a live counter.
//
// AND IT IS FED FROM WHAT THE EXECUTOR ACTUALLY HOLDS -- the staged suffix and the persistent
// temporal claims -- never from what the planner merely proposed. On fulfill 28.6% of everything
// published is cut by the order before it runs; charging for that intent is charging for traffic
// that never happens.
// THE PRICE HAS TWO SHAPES, AND THEY MUST BE SEPARATE ARMS.
//
//   kHeadOn         -- how many robots are coming AT me down the cell I want to enter. ZERO on a
//                      one-way lane however busy: a queue I can join is not a jam.
//   kHeadOnAndCrowd -- that, PLUS how busy the cell is in total. This charges VOLUME, which is the
//                      only thing that can say anything on an OPEN map (where there are no
//                      corridors to have a head-on in) -- and which is also the exact thing this
//                      repo once measured as a fleet collapse (random 486 -> 173).
//
// The reference carries both and beats us. But bundling them into ONE arm means that if it wins we
// do not know which half won, and if it loses we do not know which half lost -- and one of the two
// halves is already under a refutation. So they are modes of the same gate, separated BEFORE the
// measurement, not after it.
enum class PriceMode : std::uint8_t {
    kHeadOn = 0,
    kHeadOnAndCrowd = 1,
};

// THE SNAPSHOT IS IMMUTABLE, AND THE TYPE SAYS SO.
//
// It has no reset(), no add_path(), and no seal() -- there is nothing on it that can change it.
// The previous version had all three and merely SET A FLAG called `sealed`, which is a comment,
// not an invariant: any caller could still reset a snapshot the goal fields were reading. That is
// not a theoretical hazard. The fields hold a pointer to the price they were BUILT with, and if
// that price can be overwritten under them, a robot's five candidate cells get scored in two
// different worlds and the ranking is a ranking of nothing.
//
// So: the BUILDER accumulates, and hands over a snapshot it can no longer touch. The snapshot is
// owned by shared_ptr, so it outlives its builder and lives exactly as long as the last field that
// was built against it. Nothing writes to it, ever -- which is what makes it safe to read from any
// number of field builds at once.
// ONE ROBOT'S OWN CONTRIBUTION TO THE FLOW, so a per-robot search can subtract itself.
//
// The reference achieves self-exclusion by MUTATING the field: remove the robot's trajectory, run
// its A*, put it back (flow.cpp:24-53). Atlas's snapshot is immutable by design -- the goal fields
// hold a pointer to the price they were built with, and a price that can change under them scores a
// robot's five candidate cells in two different worlds. So the subtraction is carried on the SIDE:
// a small map of just this robot's own (cell, dir) departures, which the search subtracts as it
// prices each edge. Same arithmetic, no mutation, and two robots can be searched at once.
//
// It is built from the robot's route in exactly the way EdgePriceBuilder::add_path built the field,
// so the two agree edge for edge. If they ever disagree, the subtraction goes negative and price()
// clamps rather than inventing a discount.
class SelfFlow {
public:
    SelfFlow() = default;
    SelfFlow(const std::vector<int>& cells, int cols) { assign(cells, cols); }

    void assign(const std::vector<int>& cells, int cols) {
        edges_.clear();
        vertex_.clear();
        for (std::size_t i = 0; i + 1 < cells.size(); ++i) {
            const int a = cells[i];
            const int b = cells[i + 1];
            const int diff = b - a;
            int dir = -1;
            if (diff == 1) dir = 0;
            else if (diff == cols) dir = 1;
            else if (diff == -1) dir = 2;
            else if (diff == -cols) dir = 3;
            if (dir < 0) continue;               // not 4-adjacent: the field did not count it either
            ++edges_[key(a, dir)];
            ++vertex_[a];
        }
    }

    void clear() {
        edges_.clear();
        vertex_.clear();
    }
    bool empty() const { return edges_.empty(); }

    // How many times THIS robot's own route departs `cell` heading `dir`.
    int count(int cell, int dir) const {
        const auto it = edges_.find(key(cell, dir));
        return it == edges_.end() ? 0 : it->second;
    }
    // How many times it departs `cell` in ANY direction (the crowd term's own share).
    int vertex(int cell) const {
        const auto it = vertex_.find(cell);
        return it == vertex_.end() ? 0 : it->second;
    }

private:
    static long long key(int cell, int dir) {
        return static_cast<long long>(cell) * 4 + dir;
    }
    std::unordered_map<long long, int> edges_;
    std::unordered_map<int, int> vertex_;
};

// A MUTABLE flow, for the reference's GAUSS-SEIDEL sweep — and it is a different object from the
// snapshot ON PURPOSE.
//
// MEASURED, and it is why this exists: every robot's route search reads ONE IMMUTABLE SNAPSHOT, so
// every robot sees the same congested corridor and every robot flees into the same empty one. That is
// a JACOBI OSCILLATION, and the numbers show it happening -- pricing the routes made the fleet MORE
// concentrated, not less (busiest 1% of cells: 10.87% unpriced -> 12.60% priced, against dp_fork's
// 4.61%). The price told the whole fleet the same lie at the same time.
//
// The reference does not do that. remove_traj(a) -> astar(a) -> add_traj(a), agent by agent
// (default_planner/flow.cpp:117-132): agent i+1 searches against a world that ALREADY CONTAINS
// agent i's new trajectory. Each robot best-responds to the decisions already made, which is what
// produces an equilibrium instead of a stampede. This repository already knew it -- "Jacobi-FW is
// worse than Gauss-Seidel in quality, 4 of 4" -- and then shipped Jacobi anyway, because the
// immutable snapshot is what makes the FIELD builds safe to share.
//
// So the two prices are split by CONSUMER, not by taste:
//   * the FIELD price MUST stay an immutable snapshot -- a goal field holds a pointer to the price
//     it was built with, and a price that changes underneath scores a robot's five candidate cells
//     in two different worlds.
//   * the ROUTE price is read by ONE per-robot search and immediately consumed. Nothing retains it.
//     It can be mutable, and to reproduce the reference's algorithm it must be.
//
// Self-exclusion here is the reference's, not SelfFlow's: the robot's own path is REMOVED before its
// own search, so out_flow() is everyone else and the `+1` puts the searcher back exactly once.
class LiveFlow {
public:
    LiveFlow() = default;
    explicit LiveFlow(int cells)
        : n_(cells < 0 ? 0 : cells), d_(static_cast<std::size_t>(cells < 0 ? 0 : cells) * 4, 0) {}

    void reset() { std::fill(d_.begin(), d_.end(), 0); }

    void add_path(const std::vector<int>& cells, int cols) { walk(cells, cols, +1); }
    void remove_path(const std::vector<int>& cells, int cols) { walk(cells, cols, -1); }

    int out_flow(int cell, int dir) const {
        if (cell < 0 || cell >= n_ || dir < 0 || dir > 3) return 0;
        return d_[static_cast<std::size_t>(cell) * 4 + static_cast<std::size_t>(dir)];
    }
    int vertex_flow(int cell) const {
        if (cell < 0 || cell >= n_) return 0;
        const std::size_t b = static_cast<std::size_t>(cell) * 4;
        return d_[b] + d_[b + 1] + d_[b + 2] + d_[b + 3];
    }

    // The reference's edge cost, with the searcher already removed from the field by the caller.
    int price(int u, int v, int dir, int pmax, PriceMode mode) const {
        if (pmax <= 0) return 0;
        const long long head_on =
            static_cast<long long>(out_flow(u, dir) + 1) * out_flow(v, (dir + 2) % 4);
        long long raw = head_on;
        if (mode == PriceMode::kHeadOnAndCrowd) raw += vertex_flow(v) / 2;
        return raw >= pmax ? pmax : static_cast<int>(raw);
    }

private:
    void walk(const std::vector<int>& cells, int cols, int delta) {
        for (std::size_t i = 0; i + 1 < cells.size(); ++i) {
            const int a = cells[i];
            const int b = cells[i + 1];
            if (a < 0 || a >= n_ || b < 0 || b >= n_) continue;
            const int diff = b - a;
            int dir = -1;
            if (diff == 1) dir = 0;
            else if (diff == cols) dir = 1;
            else if (diff == -1) dir = 2;
            else if (diff == -cols) dir = 3;
            if (dir < 0) continue;
            int& c = d_[static_cast<std::size_t>(a) * 4 + static_cast<std::size_t>(dir)];
            c += delta;
            if (c < 0) c = 0;   // a remove without a matching add is a caller bug, not a discount
        }
    }
    int n_ = 0;
    std::vector<int> d_;
};

class EdgePriceSnapshot {
public:
    // THE PRICE OF STEPPING FROM `u` INTO `v` HEADING `dir`, quantized and clamped to [0, pmax].
    //
    // `self`, when given, is the querying ROBOT'S OWN current route, and its traffic is SUBTRACTED
    // before the price is formed. This is not an optimisation -- it is the invariant that makes the
    // `+1` below mean what it says.
    //
    // The reference removes a robot's trajectory from the flow field before running that robot's
    // own search and adds it back afterwards (default_planner/planner.cpp:175, flow.cpp:125), so
    // `out_flow(u,dir)` is EVERYONE ELSE and the `+1` puts the searcher back exactly once. Atlas's
    // snapshot is an immutable reduction over the WHOLE fleet -- the searcher included -- and until
    // now `price()` applied the `+1` on top of that. A robot was therefore charged for its own
    // traffic TWICE, on precisely the edges it already intended to use: the price pushed it off its
    // own route. On a fleet where most of the flow near a robot IS that robot, that is not a small
    // distortion, and it is the leading candidate for the measured -21.0% on `random`.
    //
    // A shared per-goal FIELD cannot do this -- one field answers every robot heading to that goal
    // (goal_distance.h:207), so there is no "the robot that is asking". Only a PER-ROBOT search can,
    // which is why the reference prices a per-robot ROUTE and lets PIBT descend the route, and why
    // this overload exists for that search and not for the field.
    int price(int u, int v, int dir, const SelfFlow* self = nullptr) const {
        if (pmax_ <= 0) return 0;
        const int mine_u = self != nullptr ? self->count(u, dir) : 0;
        const int mine_v = self != nullptr ? self->count(v, (dir + 2) % 4) : 0;
        const int others_u = out_flow(u, dir) - mine_u;
        const int others_v = out_flow(v, (dir + 2) % 4) - mine_v;
        // A subtraction that goes negative means the SelfFlow does not belong to this snapshot --
        // a robot's route from a different epoch, say. Clamp rather than sign-flip the price, and
        // never trust the caller to have got the pairing right.
        const long long head_on = static_cast<long long>((others_u < 0 ? 0 : others_u) + 1) *
                                  (others_v < 0 ? 0 : others_v);
        long long raw = head_on;
        if (mode_ == PriceMode::kHeadOnAndCrowd) {
            const int mine_vertex = self != nullptr ? self->vertex(v) : 0;
            const int others_vertex = vertex_flow(v) - mine_vertex;
            raw += (others_vertex < 0 ? 0 : others_vertex) / 2;
            return raw >= pmax_ ? pmax_ : static_cast<int>(raw);
        }
        return raw >= pmax_ ? pmax_ : static_cast<int>(raw);
    }

    // The UNEXCLUDED price -- what the FIELD must use, because a field shared by every robot
    // heading to one goal has no "self" to exclude. Kept as its own name so that a caller who has
    // a robot in hand and passes no SelfFlow is making a CHOICE, not an omission.
    int price_unexcluded(int u, int v, int dir) const {
        if (pmax_ <= 0) return 0;
        const long long head_on =
            static_cast<long long>(out_flow(u, dir) + 1) * out_flow(v, (dir + 2) % 4);
        long long raw = head_on;
        if (mode_ == PriceMode::kHeadOnAndCrowd) {
            // The CROWD term. `d_` counts DEPARTURES only, so vertex_flow(v) is how many staged
            // motions LEAVE v -- one per visit, not two. The halving is therefore a deliberate
            // WEAKENING of the volume term relative to the head-on, not a de-duplication; an
            // earlier comment here claimed it cancelled a double count, and there is no double
            // count to cancel. It is halved because volume is the term under a refutation and the
            // head-on is the term that must dominate.
            raw += vertex_flow(v) / 2;
        }
        return raw >= pmax_ ? pmax_ : static_cast<int>(raw);
    }

    int out_flow(int cell, int dir) const {
        if (cell < 0 || cell >= n_ || dir < 0 || dir > 3) return 0;
        return d_[static_cast<std::size_t>(cell) * 4 + static_cast<std::size_t>(dir)];
    }
    int vertex_flow(int cell) const {
        if (cell < 0 || cell >= n_) return 0;
        int s = 0;
        for (int d = 0; d < 4; ++d) {
            s += d_[static_cast<std::size_t>(cell) * 4 + static_cast<std::size_t>(d)];
        }
        return s;
    }

    int pmax() const { return pmax_; }
    PriceMode mode() const { return mode_; }
    long long total() const { return total_; }
    bool empty() const { return total_ == 0; }

private:
    friend class EdgePriceBuilder;
    EdgePriceSnapshot(std::vector<int> d, long long total, int cells, int pmax, PriceMode mode)
        : n_(cells), d_(std::move(d)), total_(total),
          pmax_(pmax < 0 ? 0 : pmax), mode_(mode) {}

    int n_;
    const std::vector<int> d_;   // cell*4 + dir -> STAGED motions LEAVING cell in that direction
    long long total_;
    int pmax_;
    PriceMode mode_;
};

// THE BUILDER. Accumulates the traffic that reached the EXECUTOR -- never what the planner merely
// proposed, because on fulfill 28.6% of everything published is cut by the order before it runs,
// and charging for that intent charges every robot for traffic that never happens.
//
// Addition is commutative, so the order the fleet is reduced in cannot change a single price. A
// price that moved when nothing moved would poison every paired measurement downstream.
class EdgePriceBuilder {
public:
    explicit EdgePriceBuilder(int cells)
        : n_(cells < 0 ? 0 : cells),
          d_(static_cast<std::size_t>(n_) * 4, 0) {}

    void reset() {
        std::fill(d_.begin(), d_.end(), 0);
        total_ = 0;
    }

    // ONE robot's STAGED path: the cells its ADOPTED motions will actually carry it through.
    void add_path(const std::vector<int>& cells, int cols) {
        for (std::size_t i = 0; i + 1 < cells.size(); ++i) {
            const int a = cells[i];
            const int b = cells[i + 1];
            if (a < 0 || a >= n_ || b < 0 || b >= n_) continue;
            const int diff = b - a;
            int dir = -1;
            if (diff == 1) dir = 0;              // east
            else if (diff == cols) dir = 1;      // south
            else if (diff == -1) dir = 2;        // west
            else if (diff == -cols) dir = 3;     // north
            if (dir < 0) continue;
            ++d_[static_cast<std::size_t>(a) * 4 + static_cast<std::size_t>(dir)];
            ++total_;
        }
    }

    long long total() const { return total_; }

    // HAND OVER. The snapshot gets a COPY of the counts and the builder can go on accumulating the
    // NEXT epoch without touching a number anybody is reading. The shared_ptr is the point: the
    // snapshot outlives this builder and lives exactly as long as the last field built against it.
    std::shared_ptr<const EdgePriceSnapshot> seal(int pmax, PriceMode mode) const {
        return std::shared_ptr<const EdgePriceSnapshot>(
            new EdgePriceSnapshot(d_, total_, n_, pmax, mode));
    }

private:
    int n_;
    std::vector<int> d_;
    long long total_ = 0;
};

// THE PRICED ROUTE SEARCH IS GONE, AND ITS ABSENCE IS THE POINT.
//
// P3's first form was `priced_path()`: an A* whose step cost was 1 + lambda * contra. It measured
// null, and it was written up as though the reference planner forbade pricing distance. It does
// not -- its OPEN heap sorts on op_flow + all_vertex_flow + f, so it prices distance and beats
// us. The refutation was therefore about ONE lambda in ONE search, not about the idea.
//
// But the idea does not come back as a priced ROUTE, because atlas's PIBT does not follow routes:
// it ranks CELLS by the goal-distance field, and route-following lost to field-descent in six
// separate variants. A priced route nobody reads is a price that never reaches a decision. So the
// price now goes where the LANES went, for the same reason the lanes had to go there:
//
//     lane cost as a one-step PIBT surcharge (local)   fulfill  -85%
//     lane cost baked into the global distance field           +2.6%
//     ... and once its construction was right                 +151%
//
// A LOCAL COST MUST LIVE IN THE GLOBAL OBJECTIVE. See GoalDistance.
}  // namespace atlas

#pragma once
// atlas::RouteGuide -- the CELL ranking a robot uses when no goal field can exist.
// Framework-FREE: standard library + atlas headers only.
//
// WHY. PIBT ranks a robot's five candidate cells by how far each leaves it from its
// errand. A backward field per errand answers that exactly, but it cannot exist on a
// big map: orz is 978k cells and iron 3.4M, with one distinct errand per robot, so the
// fields are both a memory cliff and a deadline cliff. Those maps therefore fell back
// to the MANHATTAN bound -- and a bound has local minima a true distance does not. On
// the far side of a wall every neighbour scores no better than standing still, so the
// robot holds, forever. MEASURED on orz: 99% of PIBT rankings used the bound and 60%
// of all robot-steps HELD with "no neighbour is any closer". The fleet was walking into
// walls and calling it a decision.
//
// THE ANSWER THE REFERENCE PLANNER USES, and the one here: rank against the robot's OWN
// ROUTE instead of against its errand. The route is a wall-aware cell path that atlas
// already computes. Seed a BFS from EVERY cell of that path at once, each carrying how
// far along the path it still has to go, and then
//
//     h(cell) = (steps from cell to the nearest path cell) + (that cell's remaining path)
//
// A robot standing ON its route settles instantly with h = its remaining path length --
// the common case, and it costs a hash lookup. A robot PUSHED off its route pays only
// for the few cells between it and the path, and the field guides it back. There is no
// per-errand field, no map-sized memory, and no local minimum: every cell's score is
// backed by a real path to the goal.
//
// The structure is per ROBOT, not per errand, and is rebuilt only when that robot's
// route changes -- so a fleet holding steady routes pays nothing per window.
//
// LANE-AWARE d2p (LORR_ATLAS_ROUTE_LANES). When lanes are installed with a positive
// penalty, a step that runs against a one-way aisle weighs 1 + penalty instead of 1 --
// so a path cell's REMAINING distance (its seed `togo`) is the lane-weighted cost of the
// rest of its route, and a pushed-off robot's few steps back are charged the same way.
// This is what stops the freeze that ranking a robot against a lane-BLIND route causes:
// PIBT scores h + turn + lane, so a lane-blind d2p lets a wrong-way forward cell score
// h(own)-1 while PIBT adds +penalty, and (h(own)-1)+2 > h(own): WAITING wins,
// held_no_better_cell (measured 1,097,726 on fulfill). With the wrong-way edge weighing
// 1+penalty the forward cell scores h(own)-(1+penalty), so (h(own)-3)+2 = h(own)-1 <
// h(own): the field PRE-PAYS the +2 and the move wins by 1, tying a with-flow move.
//
// The weight lives ONLY in the seed `togo` and the step accumulation -- the frontier is
// the SAME cheap deque BFS, answered at DISCOVERY, so an on-route robot is still a hash
// lookup and never pays to settle the whole field (a Dial that settled every cheaper cell
// first blew the shared window budget -- fb_budget went to 49% and the fleet fell back to
// the Manhattan bound, MEASURED fulfill 523 -> 247 tasks). penalty<=0 or no lanes makes
// edge_w == 1 everywhere, so the seeds and steps are byte-identical to the original build.
#include <cstddef>
#include <deque>
#include <unordered_map>
#include <vector>

#include "geom/box_motion.h"   // GridView
#include "joint/goal_distance.h"  // kUnknown / kUnreachable -- ONE sentinel vocabulary
#include "route/lane_field.h"     // LaneField (N5b one-way bias, baked into the d2p)

namespace atlas {

class RouteGuide {
public:
    RouteGuide(GridView grid, int robot_count)
        : grid_(grid),
          cells_(static_cast<std::size_t>(grid.rows) * grid.cols),
          fields_(static_cast<std::size_t>(robot_count < 0 ? 0 : robot_count)) {}

    // Install the one-way lane bias baked into the d2p. Must be called BEFORE any set_path
    // (it is resolved once at controller construction). penalty<=0 or lanes==nullptr leaves
    // edge_w == 1, so the guide is byte-identical to the pre-lane build.
    void set_lanes(const LaneField* lanes, int penalty) {
        lanes_ = lanes;
        lane_penalty_ = penalty > 0 ? penalty : 0;
    }

    // Install robot r's route as the CELL path it intends to walk, errand LAST. An
    // identical path is a no-op, so a robot whose route is unchanged keeps its settled
    // field across windows (that is where the amortisation lives).
    void set_path(int r, const std::vector<int>& cells) {
        if (!in_range(r)) return;
        Field& f = fields_[static_cast<std::size_t>(r)];
        if (f.path == cells) return;  // unchanged: keep the settled field
        f.path = cells;
        f.d2p.clear();
        f.open.clear();
        f.exhausted = false;
        const int n = static_cast<int>(cells.size());
        // The lane-weighted REMAINING cost of each path cell, as a suffix sum of edge weights
        // toward the errand. With no lanes edge_w == 1, so togo[i] == n-1-i (byte-identical).
        std::vector<int> togo(static_cast<std::size_t>(n <= 0 ? 0 : n), 0);
        for (int i = n - 2; i >= 0; --i) {
            togo[static_cast<std::size_t>(i)] =
                togo[static_cast<std::size_t>(i + 1)] +
                static_cast<int>(edge_w(cells[static_cast<std::size_t>(i)],
                                        cells[static_cast<std::size_t>(i + 1)]));
        }
        // Seeded from the END of the path so that when a cell repeats, the SMALLEST
        // remaining-distance wins: revisiting a cell must never be scored as further.
        for (int i = n - 1; i >= 0; --i) {
            const int c = cells[static_cast<std::size_t>(i)];
            if (c < 0 || static_cast<std::size_t>(c) >= cells_ || !free_cell(c)) continue;
            if (f.d2p.find(c) != f.d2p.end()) continue;  // already seeded, closer to goal
            f.d2p.emplace(c, Entry{0, togo[static_cast<std::size_t>(i)]});
            f.open.push_back(c);
        }
        if (f.open.empty()) f.exhausted = true;
    }

    void clear_path(int r) {
        if (!in_range(r)) return;
        Field& f = fields_[static_cast<std::size_t>(r)];
        f.path.clear();
        f.d2p.clear();
        f.open.clear();
        f.exhausted = false;
    }

    bool has_path(int r) const {
        return in_range(r) && !fields_[static_cast<std::size_t>(r)].path.empty();
    }

    // The cell the installed path ENDS at, or -1. A path whose end is no longer the
    // robot's errand is STALE: ranking against it would score the robot 0 at the old
    // errand and hold it there forever.
    int path_goal(int r) const {
        if (!has_path(r)) return -1;
        return fields_[static_cast<std::size_t>(r)].path.back();
    }

    // The installed route's LENGTH in cells. This is what the robot's own A* said the trip
    // costs, and on a map too big for a distance field it is the only honest denominator
    // for "how far should this leg have been". Without it, orz and iron report legs=0 and
    // the detour -- the dominant term in the whole 2x gap -- goes UNMEASURED on exactly the
    // maps where the gap is worst.
    int path_length(int r) const {
        if (!has_path(r)) return -1;
        return static_cast<int>(fields_[static_cast<std::size_t>(r)].path.size()) - 1;
    }

    // The window's expansion ceiling, shared across robots. A route guide is cheap
    // precisely because robots sit on their routes, but a fleet knocked far off its
    // routes must not be allowed to spend the planning window finding its way back.
    void begin_window(long long budget) { budget_ = budget; }
    long long budget_left() const { return budget_; }
    long long cells_expanded() const { return cells_expanded_; }
    // Engagement receipt: wrong-way edges the lane weighting actually charged (edge_w > 1).
    // Zero without lanes; positive only when lanes reached and re-shaped a d2p descent.
    long long lane_charged_edges() const { return lane_charged_edges_; }

    // h for robot r standing at `cell`. GoalDistance::kUnknown when there is no route
    // or the budget is gone (the caller must then rank ALL of this robot's candidates
    // with its own bound); GoalDistance::kUnreachable when the route cannot be reached.
    int distance(int r, int cell) {
        if (!in_range(r)) return GoalDistance::kUnknown;
        if (cell < 0 || static_cast<std::size_t>(cell) >= cells_) {
            return GoalDistance::kUnreachable;
        }
        Field& f = fields_[static_cast<std::size_t>(r)];
        if (f.path.empty()) return GoalDistance::kUnknown;
        const auto it = f.d2p.find(cell);
        if (it != f.d2p.end()) return it->second.cost + it->second.togo;
        if (f.exhausted) return GoalDistance::kUnreachable;
        if (budget_ <= 0) return GoalDistance::kUnknown;
        return expand_until(f, cell);
    }

private:
    struct Entry {
        int cost;  // lane-weighted steps from this cell to the nearest path cell
        int togo;  // that path cell's lane-weighted remaining distance along the path
    };
    struct Field {
        std::vector<int> path;
        std::unordered_map<int, Entry> d2p;
        std::deque<int> open;
        bool exhausted = false;
    };

    bool in_range(int r) const {
        return r >= 0 && static_cast<std::size_t>(r) < fields_.size();
    }
    bool free_cell(int c) const {
        return (*grid_.map)[static_cast<std::size_t>(c)] != 1;
    }
    // The direction (E=0,S=1,W=2,N=3, LaneField's convention) of the step from -> to, or -1.
    int dir_of(int from, int to) const {
        const int diff = to - from;
        if (diff == 1) return 0;
        if (diff == grid_.cols) return 1;
        if (diff == -1) return 2;
        if (diff == -grid_.cols) return 3;
        return -1;
    }
    // What a robot pays to LEAVE `from` stepping to the adjacent cell `to`: one, plus the
    // lane penalty when that step runs against the flow. 1 exactly when no lanes are set.
    long long edge_w(int from, int to) const {
        if (lanes_ == nullptr || lane_penalty_ <= 0) return 1;
        const int dir = dir_of(from, to);
        if (dir < 0) return 1;
        return 1 + lanes_->cost(from, dir, lane_penalty_);
    }
    // The 4-neighbourhood in a FIXED order, row-wrap safe.
    void neighbours(int c, int* out, int& n) const {
        const int cols = grid_.cols;
        const int row = c / cols;
        const int col = c % cols;
        n = 0;
        if (col + 1 < cols) out[n++] = c + 1;
        if (row + 1 < grid_.rows) out[n++] = c + cols;
        if (col - 1 >= 0) out[n++] = c - 1;
        if (row - 1 >= 0) out[n++] = c - cols;
    }

    // A deque BFS grown outward from the seeds, answered at DISCOVERY. The step cost is the
    // lane weight (1 with the flow, 1+penalty against it), so a pushed-off robot pays the
    // lane cost of getting back -- but the frontier order and the answer-at-discovery are the
    // ORIGINAL cheap BFS, so nothing here settles the whole field. The robot travels nc -> c,
    // so it pays edge_w(nc, c) to leave nc toward the path.
    int expand_until(Field& f, int target) {
        int nb[4];
        int n = 0;
        while (!f.open.empty()) {
            if (budget_ <= 0) return GoalDistance::kUnknown;
            const int c = f.open.front();
            f.open.pop_front();
            const Entry e = f.d2p[c];
            ++cells_expanded_;
            --budget_;
            neighbours(c, nb, n);
            for (int k = 0; k < n; ++k) {
                const int nc = nb[k];
                if (!free_cell(nc)) continue;
                if (f.d2p.find(nc) != f.d2p.end()) continue;
                const long long ew = edge_w(nc, c);
                if (ew > 1) ++lane_charged_edges_;
                f.d2p.emplace(nc, Entry{e.cost + static_cast<int>(ew), e.togo});
                f.open.push_back(nc);
            }
            const auto hit = f.d2p.find(target);
            if (hit != f.d2p.end()) return hit->second.cost + hit->second.togo;
        }
        f.exhausted = true;
        const auto hit = f.d2p.find(target);
        if (hit != f.d2p.end()) return hit->second.cost + hit->second.togo;
        return GoalDistance::kUnreachable;
    }

    GridView grid_;
    std::size_t cells_;
    std::vector<Field> fields_;
    long long budget_ = 0;
    long long cells_expanded_ = 0;
    long long lane_charged_edges_ = 0;
    const LaneField* lanes_ = nullptr;
    int lane_penalty_ = 0;
};

}  // namespace atlas

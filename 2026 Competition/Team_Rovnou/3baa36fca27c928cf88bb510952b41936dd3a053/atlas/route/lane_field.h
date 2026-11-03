#pragma once
// atlas::LaneField -- one-way corridor lanes, derived from the map's CONNECTIVITY and then
// PROVED traversable before anyone is charged for using them.
// Framework-FREE: standard library + atlas headers only.
//
// WHY. CONTENDED is the largest single loss class on fulfill: 18.8% of every actionable
// agent-tick is a robot with an errand and a route that the joint layer could not move,
// because another robot wanted the same cell. In a one-wide aisle carrying traffic BOTH WAYS
// that is not congestion -- it is a HEAD-ON, and PIBT structurally cannot fix it. It can push
// a blocker forward; it cannot push a robot coming AT it. One-way aisles remove the
// opposition entirely.
//
// THE FIRST VERSION ASSIGNED DIRECTIONS BY ROW PARITY, AND IT MADE THE WHOLE WAREHOUSE
// ONE-WAY WEST. Look at the map and it is obvious: every horizontal aisle in
// warehouse_long_corridor_large sits on an ODD row (the even rows are the wall/shelf bands).
// So `row % 2 == 0 ? east : west` gave EVERY aisle the same direction, and a robot that
// needed to travel east had no legal way to do it anywhere on the map. fulfill fell from 470
// tasks to 71 and contention got WORSE. The parity of a row is not a property of the
// corridor system; it is a coincidence of where the walls happen to be.
//
// SO THE DIRECTION IS DERIVED FROM THE CORRIDOR SYSTEM ITSELF:
//
//   1. A RUN is a maximal chain of one-wide cells between two junctions. Junctions (three or
//      more exits) and dead ends carry no lane -- forbidding a turn at a junction is how you
//      cut a graph in half, and a dead end must be enterable and leavable.
//   2. Runs are grouped by AXIS and alternated by their ORDER within that axis, so
//      neighbouring aisles carry opposite traffic and a robot that overshoots can come back
//      through the next one. Order, not parity: it is the aisles that alternate, not the
//      rows.
//   3. AND THEN IT IS PROVED. The directed graph -- lane cells passable ONLY along their
//      lane, everything else passable in all directions -- must be STRONGLY CONNECTED, so
//      that every robot can reach every reachable cell WITHOUT EVER GOING THE WRONG WAY. If
//      it is not, the lanes are DROPPED ENTIRELY rather than shipped as a trap. A lane that
//      strands a robot is a wall with better manners.
//
// The penalty is a bias, not a ban: a robot whose only route is against the flow may still
// take it, at a price. The strong-connectivity proof means it should never have to.
#include <algorithm>
#include <cstddef>
#include <vector>

#include "geom/box_motion.h"  // GridView

namespace atlas {

class LaneField {
public:
    static constexpr int kNone = -1;

    LaneField() = default;

    void build(const GridView& grid) {
        rows_ = grid.rows;
        cols_ = grid.cols;
        const int n = rows_ * cols_;
        map_ = grid.map;
        dir_.assign(static_cast<std::size_t>(n), kNone);
        corridor_cells_ = 0;
        runs_ = 0;
        run_cells_ = 0;
        connected_ = false;
        if (n <= 0 || map_ == nullptr) return;

        // (1) Every one-wide cell, and which axis it runs along.
        //     -1 none, 0 horizontal, 1 vertical.
        std::vector<signed char> axis(static_cast<std::size_t>(n), -1);
        for (int c = 0; c < n; ++c) {
            if (wall(c)) continue;
            const bool e = has_e(c), w = has_w(c), s = has_s(c), nn = has_n(c);
            const int exits = (e ? 1 : 0) + (w ? 1 : 0) + (s ? 1 : 0) + (nn ? 1 : 0);
            if (exits != 2) continue;                 // junction or dead end: no lane
            if ((e || w) && !s && !nn) axis[static_cast<std::size_t>(c)] = 0;
            else if ((s || nn) && !e && !w) axis[static_cast<std::size_t>(c)] = 1;
            // an elbow (one horizontal and one vertical exit) is a corner, not a lane
        }

        // (2) CONTRACT the map into a corridor GRAPH. Every free cell that is NOT a
        //     one-wide run cell -- junctions, dead ends, open floor -- is a NODE (adjacent
        //     ones merge into a single node, because a robot moves freely inside them). Every
        //     maximal run of one-wide cells is an EDGE between two nodes.
        std::vector<int> node(static_cast<std::size_t>(n), -1);
        int nodes = 0;
        {
            std::vector<int> stack;
            for (int c = 0; c < n; ++c) {
                if (wall(c) || axis[static_cast<std::size_t>(c)] >= 0) continue;
                if (node[static_cast<std::size_t>(c)] >= 0) continue;
                const int id = nodes++;
                stack.push_back(c);
                node[static_cast<std::size_t>(c)] = id;
                while (!stack.empty()) {
                    const int x = stack.back();
                    stack.pop_back();
                    const int nb[4] = {x + 1, x + cols_, x - 1, x - cols_};
                    const bool ok[4] = {has_e(x), has_s(x), has_w(x), has_n(x)};
                    for (int k = 0; k < 4; ++k) {
                        if (!ok[k]) continue;
                        const int y = nb[k];
                        if (axis[static_cast<std::size_t>(y)] >= 0) continue;  // a run cell
                        if (node[static_cast<std::size_t>(y)] >= 0) continue;
                        node[static_cast<std::size_t>(y)] = id;
                        stack.push_back(y);
                    }
                }
            }
        }

        // Trace each maximal run and find the NODE at either end.
        struct Run {
            std::vector<int> cells;
            int a = 0;   // 0 horizontal, 1 vertical
            int u = -1;  // node at the `cells.front()` end
            int v = -1;  // node at the `cells.back()` end
        };
        std::vector<Run> runs;
        std::vector<char> seen(static_cast<std::size_t>(n), 0);
        for (int c = 0; c < n; ++c) {
            if (axis[static_cast<std::size_t>(c)] < 0) continue;
            if (seen[static_cast<std::size_t>(c)]) continue;
            const int a = axis[static_cast<std::size_t>(c)];
            int head = c;
            while (true) {
                const int prev = step(head, a, -1);
                if (prev < 0 || axis[static_cast<std::size_t>(prev)] != a) break;
                if (prev == c) break;                    // a ring: stop where we started
                head = prev;
            }
            Run run;
            run.a = a;
            for (int x = head; x >= 0 && axis[static_cast<std::size_t>(x)] == a;
                 x = step(x, a, +1)) {
                if (seen[static_cast<std::size_t>(x)]) break;
                seen[static_cast<std::size_t>(x)] = 1;
                run.cells.push_back(x);
            }
            if (run.cells.empty()) continue;
            const int before = step(run.cells.front(), a, -1);
            const int after = step(run.cells.back(), a, +1);
            run.u = (before >= 0) ? node[static_cast<std::size_t>(before)] : -1;
            run.v = (after >= 0) ? node[static_cast<std::size_t>(after)] : -1;
            runs.push_back(std::move(run));
        }
        runs_ = static_cast<long long>(runs.size());
        run_cells_ = 0;
        for (const Run& r : runs) run_cells_ += static_cast<long long>(r.cells.size());

        // (3) ORIENT IT SO THAT IT IS STRONGLY CONNECTED BY CONSTRUCTION (Robbins).
        //
        //     A run that is a BRIDGE -- removing it disconnects the graph -- can never be
        //     made one-way: whatever is behind it could only be entered, never left. Those
        //     stay bidirectional. That is exactly what the first attempt got wrong: the stub
        //     between an aisle's outermost junction and its dead end is a bridge, and laning
        //     it built a room with a door that only opens inward.
        //
        //     Everything else lies on a cycle, and orienting the DFS tree edges AWAY from the
        //     root and the back edges TOWARD it yields a strongly connected digraph. That is
        //     a theorem, not a hope -- and the proof in (4) checks it anyway, because a
        //     theorem I implemented is not a theorem.
        {
            std::vector<std::vector<std::pair<int, int>>> adj(
                static_cast<std::size_t>(nodes));   // node -> (other, run index)
            for (std::size_t i = 0; i < runs.size(); ++i) {
                const Run& r = runs[i];
                if (r.u < 0 || r.v < 0) continue;   // hangs off the map: never laned
                adj[static_cast<std::size_t>(r.u)].push_back({r.v, static_cast<int>(i)});
                adj[static_cast<std::size_t>(r.v)].push_back({r.u, static_cast<int>(i)});
            }

            std::vector<int> disc(static_cast<std::size_t>(nodes), -1);
            std::vector<int> low(static_cast<std::size_t>(nodes), 0);
            std::vector<int> parent_edge(static_cast<std::size_t>(nodes), -1);
            // orient[i] = +1  the run is one-way from u to v
            //             -1  one-way from v to u
            //              0  bidirectional (a bridge, or never reached)
            std::vector<signed char> orient(runs.size(), 0);
            int timer = 0;

            // Iterative DFS: a recursive one would blow the stack on orz (978k cells).
            struct Frame {
                int node;
                std::size_t next;
            };
            for (int root = 0; root < nodes; ++root) {
                if (disc[static_cast<std::size_t>(root)] >= 0) continue;
                std::vector<Frame> st;
                disc[static_cast<std::size_t>(root)] = low[static_cast<std::size_t>(root)] =
                    timer++;
                st.push_back(Frame{root, 0});
                while (!st.empty()) {
                    Frame& f = st.back();
                    const std::size_t fi = static_cast<std::size_t>(f.node);
                    if (f.next < adj[fi].size()) {
                        const auto [to, ei] = adj[fi][f.next++];
                        const std::size_t ti = static_cast<std::size_t>(to);
                        const std::size_t eu = static_cast<std::size_t>(ei);
                        if (ei == parent_edge[fi]) continue;      // the edge we came in on
                        if (disc[ti] < 0) {
                            // TREE EDGE: orient it AWAY from the root.
                            orient[eu] = (runs[eu].u == f.node) ? +1 : -1;
                            parent_edge[ti] = ei;
                            disc[ti] = low[ti] = timer++;
                            st.push_back(Frame{to, 0});
                        } else if (disc[ti] < disc[fi]) {
                            // BACK EDGE: orient it TOWARD the root.
                            if (orient[eu] == 0) {
                                orient[eu] = (runs[eu].u == f.node) ? +1 : -1;
                            }
                            low[fi] = std::min(low[fi], disc[ti]);
                        }
                    } else {
                        st.pop_back();
                        if (!st.empty()) {
                            const std::size_t pi = static_cast<std::size_t>(st.back().node);
                            low[pi] = std::min(low[pi], low[fi]);
                            // A BRIDGE: nothing below it can climb back past its parent, so
                            // one-waying it would seal whatever is behind it in.
                            if (low[fi] > disc[pi]) {
                                orient[static_cast<std::size_t>(parent_edge[fi])] = 0;
                            }
                        }
                    }
                }
            }

            // (3b) ROBBINS GIVES STRONG CONNECTIVITY, NOT SHORT RETURNS. Orienting the DFS
            //      tree away from its root and the back edges toward it is strongly connected
            //      -- and it can send a robot around an enormous loop to get back one aisle.
            //      MEASURED on fulfill: contention fell exactly as intended (0.188 -> 0.133)
            //      and tasks fell with it (470 -> 186), because every return trip became a
            //      tour of the DFS cycle.
            //
            //      What a warehouse actually wants is ALTERNATING aisles: go out along one,
            //      come back along the NEXT. The return is then one aisle long, not one cycle
            //      long. So the alternation is tried on the non-bridge runs only -- a bridge
            //      can never be one-way -- and it is kept ONLY if it proves strongly connected.
            //
            //      AND IF IT DOES NOT PROVE, THE LANES ARE DROPPED. There is no fallback to the
            //      DFS orientation, and there must not be: that orientation is the one measured
            //      at fulfill 470 -> 186, a 60% LOSS. It is strongly connected -- Robbins
            //      guarantees that -- and it is still catastrophic, so "strongly connected" is
            //      not the property that makes a lane system safe to ship. Falling back to it on
            //      a map whose alternation happens not to prove would silently hand a HIDDEN map
            //      the arm we already know loses. A mechanism with no proof is OFF, not
            //      degraded: the fleet keeps the bidirectional map it had, which is the arm we
            //      measured as the baseline and therefore the only thing we can honestly ship
            //      when the proof fails.
            std::vector<signed char> alt(runs.size(), 0);
            {
                std::vector<int> h_idx;
                std::vector<int> v_idx;
                for (std::size_t i = 0; i < runs.size(); ++i) {
                    if (orient[i] == 0) continue;   // a bridge: never laned
                    (runs[i].a == 0 ? h_idx : v_idx).push_back(static_cast<int>(i));
                }
                auto line_of = [&](int i) {
                    const Run& r = runs[static_cast<std::size_t>(i)];
                    return r.a == 0 ? r.cells.front() / cols_ : r.cells.front() % cols_;
                };
                auto by_line = [&](int a, int b) {
                    if (line_of(a) != line_of(b)) return line_of(a) < line_of(b);
                    return runs[static_cast<std::size_t>(a)].cells.front() <
                           runs[static_cast<std::size_t>(b)].cells.front();
                };
                std::sort(h_idx.begin(), h_idx.end(), by_line);
                std::sort(v_idx.begin(), v_idx.end(), by_line);
                auto alternate = [&](const std::vector<int>& idx) {
                    int band = -1;
                    int last_line = -1;
                    for (const int i : idx) {
                        const int line = line_of(i);
                        if (line != last_line) {
                            ++band;
                            last_line = line;
                        }
                        // Every run in the same aisle agrees; consecutive aisles oppose.
                        alt[static_cast<std::size_t>(i)] = (band % 2 == 0) ? +1 : -1;
                    }
                };
                alternate(h_idx);
                alternate(v_idx);
            }

            auto paint = [&](const std::vector<signed char>& o) {
                std::fill(dir_.begin(), dir_.end(), kNone);
                corridor_cells_ = 0;
                for (std::size_t i = 0; i < runs.size(); ++i) {
                    if (o[i] == 0) continue;
                    const Run& r = runs[i];
                    // +1 means travel from the `front` end toward the `back` end.
                    const int d = (r.a == 0) ? (o[i] > 0 ? kEastDir : kWestDir)
                                             : (o[i] > 0 ? kSouthDir : kNorthDir);
                    for (const int c : r.cells) {
                        dir_[static_cast<std::size_t>(c)] = d;
                        ++corridor_cells_;
                    }
                }
            };

            paint(alt);
            alternating_ = strongly_connected();
            if (!alternating_) {
                // NO FALLBACK. See above: the DFS orientation is strongly connected AND
                // measured at -60%. Unproved alternation means no lanes at all.
                std::fill(dir_.begin(), dir_.end(), kNone);
                corridor_cells_ = 0;
            }
        }

        // (3) PROVE IT, or throw it away. Following lanes ONLY, can every free cell still
        //     reach every other? If not, these lanes are a trap: a robot that ends up on the
        //     wrong side of one can only get home by paying the penalty for every step of the
        //     way, and that is precisely the detour that made the first version catastrophic.
        connected_ = strongly_connected();
        if (!connected_) {
            std::fill(dir_.begin(), dir_.end(), kNone);
            corridor_cells_ = 0;
        }
    }

    bool empty() const { return corridor_cells_ == 0; }
    bool connected() const { return connected_; }
    long long corridor_cells() const { return corridor_cells_; }
    // CELLS THAT LIE IN A ONE-WIDE RUN, whether or not they ended up LANED.
    //
    // corridor_cells() counts what got an ARROW, and that is a different question. maze is a TREE:
    // every corridor in it is a bridge, a bridge may never be one-way, so maze ends with ZERO laned
    // cells -- and a predicate that asks corridor_cells() therefore calls the most corridor-like
    // map in the portfolio "not a corridor map". That is not a threshold problem, it is the wrong
    // measurement: whether a map is made of corridors and whether its corridors can be oriented are
    // two different facts about it.
    long long run_cells() const { return run_cells_; }
    long long runs() const { return runs_; }
    // True when the SHORT-RETURN alternating orientation PROVED traversable. False means the
    // lanes were DROPPED -- there is no degraded mode. The only other orientation that is
    // strongly connected (Robbins' DFS) was measured at fulfill 470 -> 186, so "connected" is
    // not the property that makes lanes safe; "connected AND short-return" is.
    bool alternating() const { return alternating_; }
    long long cells() const { return static_cast<long long>(dir_.size()); }

    int lane_of(int cell) const {
        if (cell < 0 || static_cast<std::size_t>(cell) >= dir_.size()) return kNone;
        return dir_[static_cast<std::size_t>(cell)];
    }

    // What it costs to LEAVE `cell` heading `step_dir`. Zero with the flow and zero where
    // there is no lane; `penalty` against it. Never infinite -- a bias, not a ban.
    long long cost(int cell, int step_dir, int penalty) const {
        const int lane = lane_of(cell);
        if (lane == kNone || penalty <= 0) return 0;
        return (step_dir == opposite(lane)) ? penalty : 0;
    }

private:
    static constexpr int kEastDir = 0;
    static constexpr int kSouthDir = 1;
    static constexpr int kWestDir = 2;
    static constexpr int kNorthDir = 3;
    static int opposite(int d) { return (d + 2) % 4; }

    bool wall(int c) const { return (*map_)[static_cast<std::size_t>(c)] == 1; }
    bool has_e(int c) const { return (c % cols_) + 1 < cols_ && !wall(c + 1); }
    bool has_w(int c) const { return (c % cols_) - 1 >= 0 && !wall(c - 1); }
    bool has_s(int c) const { return (c / cols_) + 1 < rows_ && !wall(c + cols_); }
    bool has_n(int c) const { return (c / cols_) - 1 >= 0 && !wall(c - cols_); }

    // One step along `axis` (0 horizontal, 1 vertical) in direction `sign`.
    int step(int c, int a, int sign) const {
        const int col = c % cols_;
        const int row = c / cols_;
        if (a == 0) {
            const int nc = col + sign;
            if (nc < 0 || nc >= cols_) return -1;
            const int x = c + sign;
            return wall(x) ? -1 : x;
        }
        const int nr = row + sign;
        if (nr < 0 || nr >= rows_) return -1;
        const int x = c + sign * cols_;
        return wall(x) ? -1 : x;
    }

    // The successors a robot may take WITHOUT going against a lane.
    void lane_successors(int c, int* out, int& n) const {
        n = 0;
        const int lane = lane_of(c);
        const int d[4] = {c + 1, c + cols_, c - 1, c - cols_};
        const bool ok[4] = {has_e(c), has_s(c), has_w(c), has_n(c)};
        for (int k = 0; k < 4; ++k) {
            if (!ok[k]) continue;
            if (lane != kNone && k == opposite(lane)) continue;  // wrong way
            out[n++] = d[k];
        }
    }

    // Strong connectivity of the LANE-RESPECTING directed graph, over the free cells that
    // form the fleet's own component. Two reachability sweeps: forward from a seed, and
    // backward from the same seed. If both reach every free cell, no robot ever has to go
    // the wrong way to get anywhere.
    // PROVED PER COMPONENT, and the distinction is not pedantry.
    //
    // This used to seed ONE sweep from the FIRST free cell and demand it reach EVERY free cell
    // on the grid. That conflates two different questions -- "is the lane system strongly
    // connected?" and "is the map connected?" -- and answers NO to the first whenever the second
    // is no. A single walled-off pocket, a cell no robot can ever occupy, was therefore enough to
    // throw away every lane on the map. iron-mini has 47 components (2,109,360 cells in the main
    // one, 108,399 stranded in pockets) and was losing its lanes for a reason that has nothing to
    // do with lanes.
    //
    // The danger is entirely in the maps we have NOT seen. Today's warehouse is one clean
    // component, so the bug is invisible on it -- and a hidden warehouse with one bricked-up
    // corner would forfeit the whole +63.6%, with nothing in the log but lane_ok=0 to say why.
    //
    // The question a robot actually asks is per REGION: from where I am, following lanes only,
    // can I still get everywhere I could have got without them? So every undirected component is
    // proved on its own, and a component nobody can reach cannot veto one they can.
    bool strongly_connected() const {
        const int n = rows_ * cols_;
        std::vector<char> seen(static_cast<std::size_t>(n), 0);
        std::vector<char> fwd(static_cast<std::size_t>(n), 0);
        std::vector<char> bwd(static_cast<std::size_t>(n), 0);
        std::vector<int> comp;
        std::vector<int> stack;
        int nb[4];
        int cnt = 0;

        for (int seed = 0; seed < n; ++seed) {
            if (wall(seed) || seen[static_cast<std::size_t>(seed)]) continue;

            // (1) The component, over the UNDIRECTED free graph: where a robot could get with no
            //     lanes at all. That is the set the lanes must not shrink.
            comp.clear();
            stack.push_back(seed);
            seen[static_cast<std::size_t>(seed)] = 1;
            while (!stack.empty()) {
                const int c = stack.back();
                stack.pop_back();
                comp.push_back(c);
                const int adj[4] = {c - 1, c - cols_, c + 1, c + cols_};
                const bool ok[4] = {has_w(c), has_n(c), has_e(c), has_s(c)};
                for (int k = 0; k < 4; ++k) {
                    if (!ok[k] || seen[static_cast<std::size_t>(adj[k])]) continue;
                    seen[static_cast<std::size_t>(adj[k])] = 1;
                    stack.push_back(adj[k]);
                }
            }

            // (2) Forward over the LANE digraph, from this component's seed.
            for (const int c : comp) {
                fwd[static_cast<std::size_t>(c)] = 0;
                bwd[static_cast<std::size_t>(c)] = 0;
            }
            stack.push_back(seed);
            fwd[static_cast<std::size_t>(seed)] = 1;
            while (!stack.empty()) {
                const int c = stack.back();
                stack.pop_back();
                lane_successors(c, nb, cnt);
                for (int k = 0; k < cnt; ++k) {
                    if (!fwd[static_cast<std::size_t>(nb[k])]) {
                        fwd[static_cast<std::size_t>(nb[k])] = 1;
                        stack.push_back(nb[k]);
                    }
                }
            }

            // (3) Backward: `p -> c` exists iff c is a lane-successor of p.
            stack.push_back(seed);
            bwd[static_cast<std::size_t>(seed)] = 1;
            while (!stack.empty()) {
                const int c = stack.back();
                stack.pop_back();
                const int p[4] = {c - 1, c - cols_, c + 1, c + cols_};
                const bool ok[4] = {has_w(c), has_n(c), has_e(c), has_s(c)};
                for (int k = 0; k < 4; ++k) {
                    if (!ok[k]) continue;
                    if (bwd[static_cast<std::size_t>(p[k])]) continue;
                    lane_successors(p[k], nb, cnt);
                    bool reaches = false;
                    for (int j = 0; j < cnt; ++j) {
                        if (nb[j] == c) {
                            reaches = true;
                            break;
                        }
                    }
                    if (!reaches) continue;
                    bwd[static_cast<std::size_t>(p[k])] = 1;
                    stack.push_back(p[k]);
                }
            }

            // (4) Every cell a robot could have reached without lanes, it must still reach WITH
            //     them -- and still be able to come back. One cell short anywhere and the lanes
            //     have built a room whose door only opens inward.
            for (const int c : comp) {
                if (!fwd[static_cast<std::size_t>(c)] || !bwd[static_cast<std::size_t>(c)]) {
                    return false;
                }
            }
        }
        return true;
    }

    int rows_ = 0;
    int cols_ = 0;
    const std::vector<int>* map_ = nullptr;
    std::vector<int> dir_;
    long long corridor_cells_ = 0;
    long long run_cells_ = 0;
    long long runs_ = 0;
    bool connected_ = false;
    bool alternating_ = false;
};

}  // namespace atlas

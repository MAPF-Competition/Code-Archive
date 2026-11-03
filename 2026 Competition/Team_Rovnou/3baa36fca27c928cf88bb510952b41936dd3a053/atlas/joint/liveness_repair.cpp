// atlas::repair_seed and the R5 joint liveness repair layer (recovery §4.8, defect D5,
// §7-R5). See liveness_repair.h for the contract; this file owns the nontrivial procedure
// (IMPLEMENTATION_PLAN rule 6). Framework-FREE: stdlib + atlas core/geom/exec/runtime.
#include "joint/liveness_repair.h"

#include <algorithm>
#include <cstdint>
#include <deque>
#include <limits>
#include <map>
#include <set>
#include <stdexcept>
#include <unordered_map>
#include <vector>

#include "core/orientation.h"        // forward_legal (row-wrap-safe adjacency)
#include "exec/certificate.h"        // certify (verified fixed point)
#include "exec/resolution_kernel.h"  // resolve, AgentState
#include "geom/action_tube.h"        // next_state, tick_motion

namespace atlas {

namespace {

constexpr int kInf = 1 << 28;  // unreachable BFS distance / "no demand" potential floor

// The swept box for a robot executing `a` this tick -- the EXACT action-tube geometry the
// resolver uses (geom/action_tube.h). Collision is never reinvented here.
BoxMotion tube_box(const RobotState& s, Act a, int cols, AgentSize sz) {
    return tick_motion(s.to_tube_state(), a, cols, sz);
}

// Whether robots i and j interact over the proposed one-tick horizon: a direct swept-box
// collision, or a mover-vs-stationary dependency (a mover box hits the other's WAIT box).
bool robots_interact(const RobotState& si, Act ai, const RobotState& sj, Act aj, int cols,
                     AgentSize sz) {
    const BoxMotion mi = tube_box(si, ai, cols, sz);
    const BoxMotion mj = tube_box(sj, aj, cols, sz);
    if (moving_boxes_collide(mi, mj)) return true;
    const BoxMotion wi = tube_box(si, Act::W, cols, sz);
    const BoxMotion wj = tube_box(sj, Act::W, cols, sz);
    if (moving_boxes_collide(mi, wj)) return true;
    if (moving_boxes_collide(wi, mj)) return true;
    return false;
}

// Deterministic union-find; unite always attaches the LARGER root under the smaller, so
// component roots (and hence ids ordered by smallest member) are stable run to run.
struct UnionFind {
    std::vector<int> parent;
    explicit UnionFind(int n) : parent(static_cast<std::size_t>(n)) {
        for (int i = 0; i < n; ++i) parent[static_cast<std::size_t>(i)] = i;
    }
    int find(int x) {
        while (parent[static_cast<std::size_t>(x)] != x) {
            parent[static_cast<std::size_t>(x)] =
                parent[static_cast<std::size_t>(parent[static_cast<std::size_t>(x)])];
            x = parent[static_cast<std::size_t>(x)];
        }
        return x;
    }
    void unite(int a, int b) {
        const int ra = find(a), rb = find(b);
        if (ra == rb) return;
        parent[static_cast<std::size_t>(std::max(ra, rb))] = std::min(ra, rb);
    }
};

// The integer grid cells a robot's grown swept rect covers (query window == the resolver's
// collect_neighbors window: swept rect grown by the neighbor margin 1 + size).
void covered_cells(const BoxMotion& motion, const GridView& grid, float margin,
                   std::vector<int>& out) {
    out.clear();
    Rect q = make_swept_rect(motion);
    q.min_x -= margin;
    q.min_y -= margin;
    q.max_x += margin;
    q.max_y += margin;
    const int c0 = std::max(0, static_cast<int>(std::floor(q.min_x)));
    const int r0 = std::max(0, static_cast<int>(std::floor(q.min_y)));
    const int c1 = std::min(grid.cols - 1, static_cast<int>(std::ceil(q.max_x) - 1));
    const int r1 = std::min(grid.rows - 1, static_cast<int>(std::ceil(q.max_y) - 1));
    for (int r = r0; r <= r1; ++r)
        for (int c = c0; c <= c1; ++c) out.push_back(r * grid.cols + c);
}

// Free-cell 4-connected BFS distance field from `goal`, row-wrap-safe (east/west never
// cross a row). map[loc] != 1 is FREE (byte-mirror of src/Grid.cpp). Distances are kInf
// for unreachable cells. Ignores robots -- it is a static topology potential.
// R2 (owner 2nd review finding 3): the field is a FULL-MAP work unit, so the injected
// deadline is polled every 256 dequeues; on expiry the function returns an EMPTY
// vector (the fail-closed cut sentinel -- a partial field would silently misrank the
// potential, so the caller must drop the whole repair, never use a truncated field).
std::vector<int> bfs_distance(const GridView& grid, int goal,
                              const Deadline* deadline) {
    const int cells = grid.rows * grid.cols;
    std::vector<int> dist(static_cast<std::size_t>(cells), kInf);
    if (goal < 0 || goal >= cells || (*grid.map)[static_cast<std::size_t>(goal)] == 1) {
        return dist;
    }
    std::deque<int> q;
    dist[static_cast<std::size_t>(goal)] = 0;
    q.push_back(goal);
    long long dequeues = 0;
    while (!q.empty()) {
        const int c = q.front();
        q.pop_front();
        if ((++dequeues & 0xFFll) == 0 && deadline != nullptr &&
            deadline->expired()) {
            return std::vector<int>{};  // cut sentinel: never a truncated field
        }
        const int row = c / grid.cols, col = c % grid.cols;
        const int base = dist[static_cast<std::size_t>(c)] + 1;
        const int nb[4] = {col + 1 < grid.cols ? c + 1 : -1,
                           col - 1 >= 0 ? c - 1 : -1,
                           row + 1 < grid.rows ? c + grid.cols : -1,
                           row - 1 >= 0 ? c - grid.cols : -1};
        for (int nc : nb) {
            if (nc < 0) continue;
            if ((*grid.map)[static_cast<std::size_t>(nc)] == 1) continue;
            if (base < dist[static_cast<std::size_t>(nc)]) {
                dist[static_cast<std::size_t>(nc)] = base;
                q.push_back(nc);
            }
        }
    }
    return dist;
}

// A robot's candidate per-tick REQUESTS for the exact search. A committed robot must
// CONTINUE its committed action (next_state ignores a request while a motion is in progress
// unless it is W, which would PAUSE it), so its only candidate is that action. A robot at
// its goal waits. Otherwise: W plus a wall-legal FW and the two in-place rotations (<= 4),
// so the search can turn a robot to evade or advance it.
std::vector<Act> candidate_requests(const TubeState& s, bool committed, int goal,
                                    const GridView& grid) {
    if (committed) return {s.current_action};
    if (goal >= 0 && s.location == goal) return {Act::W};
    std::vector<Act> out;
    out.push_back(Act::W);
    if (forward_legal(s.location, s.orientation, grid.rows, grid.cols)) {
        const int fwd = s.location + forward_delta(s.orientation, grid.cols);
        if (fwd >= 0 && fwd < grid.rows * grid.cols &&
            (*grid.map)[static_cast<std::size_t>(fwd)] != 1) {
            out.push_back(Act::FW);
        }
    }
    out.push_back(Act::CR);
    out.push_back(Act::CCR);
    return out;
}

int cell_dist(const std::vector<int>& field, int cell) {
    if (cell < 0 || cell >= static_cast<int>(field.size())) return kInf;
    return field[static_cast<std::size_t>(cell)];
}

// The result of the bounded exact search over ONE small component.
struct ExactResult {
    bool improved = false;             // the priority-lex potential strictly dropped
    std::vector<Act> first_action;     // the certified tick-1 joint action (local-indexed)
    std::vector<char> moved_first;     // 1 where the robot took a motion this tick
    std::vector<char> improved_robot;  // 1 where the robot's own potential dropped at end
    long long nodes = 0;
};

// A joint state signature (exact, collision-free comparison for the visited set).
std::vector<int> signature(const std::vector<AgentState>& st) {
    std::vector<int> sig;
    sig.reserve(st.size() * 4);
    for (const AgentState& s : st) {
        sig.push_back(s.location);
        sig.push_back(s.orientation);
        sig.push_back(s.counter_count);
        sig.push_back(to_int(s.current_action));
    }
    return sig;
}

// The priority-ordered potential vector: dist-to-goal for each demanding robot (goal != -1)
// in HIGHEST-priority-first order. Lexicographically smaller == better (the top-priority
// blocked robot advances first). Robots with no goal do not appear (no demand).
std::vector<long long> potential_vector(const std::vector<AgentState>& st,
                                        const std::vector<int>& order_local,
                                        const std::vector<int>& goal_local,
                                        const std::vector<std::vector<int>>& fields,
                                        const std::vector<int>& field_of) {
    std::vector<long long> phi;
    for (int k : order_local) {
        if (goal_local[static_cast<std::size_t>(k)] < 0) continue;
        const int f = field_of[static_cast<std::size_t>(k)];
        phi.push_back(cell_dist(fields[static_cast<std::size_t>(f)],
                                st[static_cast<std::size_t>(k)].location));
    }
    return phi;
}

// Bounded best-of-BFS exact repair over a small component (recovery §4.8 steps 3-4). It
// explores certified joint transitions to depth `exact_depth`, deduplicating joint states
// and capping expansions at `exact_node_budget` (this cap + the depth bound + the visited
// set are the BOUNDED BACKTRACKING). It returns the tick-1 certified joint action of the
// path whose terminal minimizes the priority-lex potential, iff that beats standing still.
ExactResult exact_repair(const std::vector<AgentState>& start,
                         const std::vector<char>& committed,
                         const std::vector<int>& goal_local,
                         const std::vector<int>& order_local, const GridView& grid,
                         AgentSize sz, const RepairCaps& caps,
                         const Deadline* deadline) {
    const int m = static_cast<int>(start.size());
    ExactResult res;
    res.first_action.assign(static_cast<std::size_t>(m), Act::W);
    res.moved_first.assign(static_cast<std::size_t>(m), 0);
    res.improved_robot.assign(static_cast<std::size_t>(m), 0);

    // R2 (owner 2nd review finding 3): the exact tier must not START past the
    // deadline. The caller's gate read may be one window stale; re-check here
    // BEFORE the per-goal FULL-MAP BFS fields -- the expensive pre-work that used
    // to run unpolled -- and again before EACH field. A cut anywhere returns the
    // safe all-W result (the caller reports the component unresolved).
    if (deadline != nullptr && deadline->expired()) return res;

    // Distinct BFS fields, one per distinct goal cell present in the component.
    std::vector<std::vector<int>> fields;
    std::vector<int> field_of(static_cast<std::size_t>(m), -1);
    std::map<int, int> goal_to_field;
    for (int k = 0; k < m; ++k) {
        const int g = goal_local[static_cast<std::size_t>(k)];
        if (g < 0) continue;
        auto it = goal_to_field.find(g);
        if (it == goal_to_field.end()) {
            if (deadline != nullptr && deadline->expired()) return res;
            std::vector<int> field = bfs_distance(grid, g, deadline);
            if (field.empty()) return res;  // mid-BFS cut: fail-closed, no partial field
            const int idx = static_cast<int>(fields.size());
            fields.push_back(std::move(field));
            goal_to_field[g] = idx;
            field_of[static_cast<std::size_t>(k)] = idx;
        } else {
            field_of[static_cast<std::size_t>(k)] = it->second;
        }
    }

    const std::vector<long long> start_phi =
        potential_vector(start, order_local, goal_local, fields, field_of);
    if (start_phi.empty()) return res;  // no demand -> nothing to improve

    // Per-robot candidate request lists (static over the search from each state; recomputed
    // per state below because forward-legality depends on the robot's live cell/orientation).
    // BFS frontier carries the state, its depth, and the tick-1 action that launched its
    // path plus the tick-1 moved flags (propagated so the returned action is the FIRST tick).
    struct Node {
        std::vector<AgentState> st;
        int depth;
        std::vector<Act> first_action;
        std::vector<char> moved_first;
    };
    std::deque<Node> frontier;
    std::set<std::vector<int>> visited;

    std::vector<Act> root_first(static_cast<std::size_t>(m), Act::W);
    std::vector<char> root_moved(static_cast<std::size_t>(m), 0);
    frontier.push_back(Node{start, 0, root_first, root_moved});
    visited.insert(signature(start));

    std::vector<long long> best_phi = start_phi;
    std::vector<AgentState> best_state = start;
    std::vector<Act> best_first = root_first;
    std::vector<char> best_moved = root_moved;
    bool found = false;

    // DEADLINE + RESOLVE budget (recovery §4.8 step 5). `resolves` counts every resolve()
    // call -- the true cost -- so a branchy component (work ~ nodes * 4^m) stops at
    // exact_resolve_budget instead of running to node exhaustion; the injected Deadline is
    // polled every 256 resolves so a generous node budget never overruns the planner. On
    // either limit the search stops and returns the best-so-far certified tick-1 action.
    long long resolves = 0;
    bool stop = false;

    while (!frontier.empty() && res.nodes < caps.exact_node_budget && !stop) {
        const Node node = frontier.front();
        frontier.pop_front();
        ++res.nodes;
        if (node.depth >= caps.exact_depth) continue;

        // Per-robot candidate requests from THIS state.
        std::vector<std::vector<Act>> cand(static_cast<std::size_t>(m));
        long long combos = 1;
        for (int k = 0; k < m; ++k) {
            cand[static_cast<std::size_t>(k)] = candidate_requests(
                node.st[static_cast<std::size_t>(k)],
                committed[static_cast<std::size_t>(k)] != 0,
                goal_local[static_cast<std::size_t>(k)], grid);
            combos *= static_cast<long long>(cand[static_cast<std::size_t>(k)].size());
        }

        // Odometer over the cartesian product of candidate requests.
        std::vector<int> idx(static_cast<std::size_t>(m), 0);
        for (long long c = 0; c < combos; ++c) {
            std::vector<Act> req(static_cast<std::size_t>(m));
            for (int k = 0; k < m; ++k) {
                req[static_cast<std::size_t>(k)] =
                    cand[static_cast<std::size_t>(k)][static_cast<std::size_t>(
                        idx[static_cast<std::size_t>(k)])];
            }
            // Resolve to a certified joint action, then advance.
            const KernelResult kr = resolve(grid, node.st, req, sz);
            ++resolves;
            if (resolves >= caps.exact_resolve_budget ||
                ((resolves & 0xFFll) == 0 && deadline != nullptr &&
                 deadline->expired())) {
                stop = true;
                break;  // budget/deadline hit -> stop the odometer; while (!stop) exits
            }
            std::vector<AgentState> nxt(static_cast<std::size_t>(m));
            for (int k = 0; k < m; ++k) {
                nxt[static_cast<std::size_t>(k)] =
                    next_state(node.st[static_cast<std::size_t>(k)],
                               kr.decided[static_cast<std::size_t>(k)], grid.cols);
            }
            const std::vector<int> sig = signature(nxt);
            if (visited.find(sig) == visited.end()) {
                visited.insert(sig);
                std::vector<Act> fa = node.first_action;
                std::vector<char> fm = node.moved_first;
                if (node.depth == 0) {  // this transition IS the tick-1 action
                    fa = kr.decided;
                    for (int k = 0; k < m; ++k) {
                        fm[static_cast<std::size_t>(k)] =
                            is_motion(kr.decided[static_cast<std::size_t>(k)]) ? 1 : 0;
                    }
                }
                const std::vector<long long> phi =
                    potential_vector(nxt, order_local, goal_local, fields, field_of);
                if (phi < best_phi) {
                    best_phi = phi;
                    best_state = nxt;
                    best_first = fa;
                    best_moved = fm;
                    found = true;
                }
                if (res.nodes + static_cast<long long>(frontier.size()) <
                    caps.exact_node_budget) {
                    frontier.push_back(Node{nxt, node.depth + 1, fa, fm});
                }
            }
            // advance the odometer
            for (int k = m - 1; k >= 0; --k) {
                if (++idx[static_cast<std::size_t>(k)] <
                    static_cast<int>(cand[static_cast<std::size_t>(k)].size())) {
                    break;
                }
                idx[static_cast<std::size_t>(k)] = 0;
            }
        }
    }

    if (found && best_phi < start_phi) {
        res.improved = true;
        res.first_action = best_first;
        res.moved_first = best_moved;
        // A robot improved iff its own potential strictly dropped at the terminal.
        for (int k = 0; k < m; ++k) {
            if (goal_local[static_cast<std::size_t>(k)] < 0) continue;
            const int f = field_of[static_cast<std::size_t>(k)];
            const long long d0 =
                cell_dist(fields[static_cast<std::size_t>(f)], start[static_cast<std::size_t>(k)].location);
            const long long d1 =
                cell_dist(fields[static_cast<std::size_t>(f)], best_state[static_cast<std::size_t>(k)].location);
            res.improved_robot[static_cast<std::size_t>(k)] = (d1 < d0) ? 1 : 0;
        }
    }
    return res;
}

// Priority-greedy admission over a component (recovery §4.8 step 3). Admits robots in
// HIGHEST-priority-first order, each iff it can move without knocking any already-admitted
// higher-priority mover to W. This REVERSES D5: the winner of a contested resource is the
// highest-PRIORITY robot, not the lowest id. Returns the per-local decided action and marks
// whether the top demanding robot is still stuck (a candidate for exact repair).
struct GreedyResult {
    std::vector<Act> decided;   // per local index
    bool top_demander_stuck;    // the highest-priority demanding robot did not get to move
    int top_demander = -1;      // local index of that robot (-1 if none demands)
};

GreedyResult greedy_admit(const std::vector<AgentState>& prev,
                          const std::vector<Act>& desired,
                          const std::vector<char>& committed,
                          const std::vector<int>& goal_local,
                          const std::vector<int>& order_local, const GridView& grid,
                          AgentSize sz, const RepairCaps& caps) {
    const int m = static_cast<int>(prev.size());
    GreedyResult gr;
    gr.decided.assign(static_cast<std::size_t>(m), Act::W);
    gr.top_demander_stuck = false;

    std::vector<char> admitted(static_cast<std::size_t>(m), 0);
    for (int k = 0; k < m; ++k) {
        if (committed[static_cast<std::size_t>(k)]) admitted[static_cast<std::size_t>(k)] = 1;
    }

    auto build_request = [&](int extra) {
        std::vector<Act> req(static_cast<std::size_t>(m), Act::W);
        for (int k = 0; k < m; ++k) {
            if (admitted[static_cast<std::size_t>(k)] || k == extra) {
                req[static_cast<std::size_t>(k)] = desired[static_cast<std::size_t>(k)];
            }
        }
        return req;
    };

    for (int k : order_local) {
        if (committed[static_cast<std::size_t>(k)]) continue;
        if (!is_motion(desired[static_cast<std::size_t>(k)])) continue;
        const std::vector<Act> req = build_request(k);
        const Certificate cert = certify(grid, prev, req, sz, caps.certify_max_rounds);
        bool ok = cert.certified[static_cast<std::size_t>(k)] ==
                  desired[static_cast<std::size_t>(k)];
        if (ok) {
            for (int j = 0; j < m; ++j) {
                if (admitted[static_cast<std::size_t>(j)] &&
                    !committed[static_cast<std::size_t>(j)] &&
                    is_motion(desired[static_cast<std::size_t>(j)]) &&
                    cert.certified[static_cast<std::size_t>(j)] !=
                        desired[static_cast<std::size_t>(j)]) {
                    ok = false;
                    break;
                }
            }
        }
        if (ok) admitted[static_cast<std::size_t>(k)] = 1;
    }

    for (int k = 0; k < m; ++k) {
        if (committed[static_cast<std::size_t>(k)]) {
            gr.decided[static_cast<std::size_t>(k)] =
                prev[static_cast<std::size_t>(k)].current_action;  // continue committed
        } else if (admitted[static_cast<std::size_t>(k)]) {
            gr.decided[static_cast<std::size_t>(k)] = desired[static_cast<std::size_t>(k)];
        } else {
            gr.decided[static_cast<std::size_t>(k)] = Act::W;
        }
    }

    // The top demanding robot = highest priority with a goal AND a motion desire.
    for (int k : order_local) {
        if (goal_local[static_cast<std::size_t>(k)] < 0) continue;
        if (committed[static_cast<std::size_t>(k)]) continue;
        if (!is_motion(desired[static_cast<std::size_t>(k)])) continue;
        gr.top_demander = k;
        gr.top_demander_stuck = !admitted[static_cast<std::size_t>(k)];
        break;
    }
    (void)caps;
    return gr;
}

}  // namespace

ComponentGraph build_interaction_components(const std::vector<RobotState>& states,
                                            const std::vector<Act>& proposed,
                                            const GridView& grid, AgentSize agent_size) {
    const int n = static_cast<int>(states.size());
    if (static_cast<int>(proposed.size()) != n) {
        throw std::invalid_argument(
            "build_interaction_components: states/proposed length mismatch");
    }
    const float margin = 1.0f + agent_size.value();
    UnionFind uf(n);
    std::unordered_map<int, std::vector<int>> bins;
    std::vector<int> cells;
    for (int i = 0; i < n; ++i) {
        const BoxMotion mi =
            tube_box(states[static_cast<std::size_t>(i)], proposed[static_cast<std::size_t>(i)],
                     grid.cols, agent_size);
        covered_cells(mi, grid, margin, cells);
        // Test i against every earlier robot sharing a covered cell (dedup by union-find).
        std::set<int> candidates;
        for (int c : cells) {
            auto it = bins.find(c);
            if (it == bins.end()) continue;
            for (int j : it->second) candidates.insert(j);
        }
        for (int j : candidates) {
            if (uf.find(i) == uf.find(j)) continue;
            if (robots_interact(states[static_cast<std::size_t>(i)],
                                proposed[static_cast<std::size_t>(i)],
                                states[static_cast<std::size_t>(j)],
                                proposed[static_cast<std::size_t>(j)], grid.cols,
                                agent_size)) {
                uf.unite(i, j);
            }
        }
        for (int c : cells) bins[c].push_back(i);
    }

    // Group by root, order components by smallest member for deterministic indices.
    std::map<int, std::vector<int>> by_root;
    for (int i = 0; i < n; ++i) by_root[uf.find(i)].push_back(i);
    ComponentGraph g;
    g.component_of.assign(static_cast<std::size_t>(n), -1);
    for (auto& kv : by_root) {
        std::vector<int>& members = kv.second;
        std::sort(members.begin(), members.end());
        const int idx = static_cast<int>(g.components.size());
        for (int m : members) g.component_of[static_cast<std::size_t>(m)] = idx;
        if (members.size() == 1) {
            ++g.singleton_count;
        } else {
            ++g.conflicted_count;
        }
        g.components.push_back(std::move(members));
    }
    return g;
}

RepairResult repair_seed(const std::vector<RobotState>& states,
                         const std::vector<Act>& proposed,
                         const std::vector<int>& goal_cells,
                         const std::vector<int>& priority_order, const GridView& grid,
                         AgentSize agent_size, const RepairCaps& caps,
                         const Deadline* deadline) {
    const int n = static_cast<int>(states.size());
    if (static_cast<int>(proposed.size()) != n ||
        static_cast<int>(goal_cells.size()) != n) {
        throw std::invalid_argument("repair_seed: states/proposed/goal length mismatch");
    }
    if (!priority_order.empty() && static_cast<int>(priority_order.size()) != n) {
        throw std::invalid_argument("repair_seed: priority_order length mismatch");
    }

    // Per-global priority RANK (position in priority_order; lower rank == higher priority).
    // A missing order defaults to id order (rank == position), which is the D5 baseline;
    // callers pass a real ranking so priority (not id) decides.
    std::vector<int> rank(static_cast<std::size_t>(n), 0);
    if (priority_order.empty()) {
        for (int i = 0; i < n; ++i) rank[static_cast<std::size_t>(i)] = i;
    } else {
        for (int p = 0; p < n; ++p) {
            const int pos = priority_order[static_cast<std::size_t>(p)];
            if (pos < 0 || pos >= n) {
                throw std::invalid_argument("repair_seed: priority_order out of range");
            }
            rank[static_cast<std::size_t>(pos)] = p;
        }
    }

    RepairResult out;
    out.proposed = proposed;  // start from the seed request; overwrite per component
    RepairTelemetry& tel = out.telemetry;

    const ComponentGraph cg =
        build_interaction_components(states, proposed, grid, agent_size);
    tel.components_total = static_cast<long long>(cg.components.size());
    tel.components_singleton = cg.singleton_count;
    tel.components_conflicted = cg.conflicted_count;

    const bool exact_allowed =
        caps.exact_max_component > 0 &&
        (deadline == nullptr || deadline->may_start(Tier::Repair));

    for (const std::vector<int>& comp : cg.components) {
        const int m = static_cast<int>(comp.size());
        if (m == 1) {
            // Step 1: a conflict-free prefix is accepted verbatim (in parallel).
            continue;  // out.proposed already carries the seed request for this robot
        }

        // Local sub-problem indexed 0..m-1 -> global comp[k].
        std::vector<AgentState> prev(static_cast<std::size_t>(m));
        std::vector<Act> desired(static_cast<std::size_t>(m), Act::W);
        std::vector<char> committed(static_cast<std::size_t>(m), 0);
        std::vector<int> goal_local(static_cast<std::size_t>(m), -1);
        std::vector<int> order_local;
        {
            // order_local: comp indices sorted by global priority rank (high first).
            std::vector<int> tmp(static_cast<std::size_t>(m));
            for (int k = 0; k < m; ++k) tmp[static_cast<std::size_t>(k)] = k;
            std::sort(tmp.begin(), tmp.end(), [&](int a, int b) {
                const int ga = comp[static_cast<std::size_t>(a)];
                const int gb = comp[static_cast<std::size_t>(b)];
                if (rank[static_cast<std::size_t>(ga)] != rank[static_cast<std::size_t>(gb)]) {
                    return rank[static_cast<std::size_t>(ga)] <
                           rank[static_cast<std::size_t>(gb)];
                }
                return ga < gb;  // final deterministic tie-break on fleet position
            });
            order_local = std::move(tmp);
        }
        for (int k = 0; k < m; ++k) {
            const int g = comp[static_cast<std::size_t>(k)];
            prev[static_cast<std::size_t>(k)] = states[static_cast<std::size_t>(g)].to_tube_state();
            desired[static_cast<std::size_t>(k)] = proposed[static_cast<std::size_t>(g)];
            committed[static_cast<std::size_t>(k)] =
                states[static_cast<std::size_t>(g)].is_committed() ? 1 : 0;
            goal_local[static_cast<std::size_t>(k)] = goal_cells[static_cast<std::size_t>(g)];
        }

        std::vector<Act> decided;
        bool stuck = false;
        int top_demander = -1;

        if (m > caps.greedy_max_component) {
            // Fast fallback for a pathologically large component: single resolve + demote
            // vetoed non-committed movers (the pre-R5 behaviour), bounded and safe.
            const KernelResult kr = resolve(grid, prev, desired, agent_size);
            decided.assign(static_cast<std::size_t>(m), Act::W);
            for (int k = 0; k < m; ++k) {
                if (committed[static_cast<std::size_t>(k)]) {
                    decided[static_cast<std::size_t>(k)] =
                        prev[static_cast<std::size_t>(k)].current_action;
                } else if (kr.decided[static_cast<std::size_t>(k)] ==
                           desired[static_cast<std::size_t>(k)]) {
                    decided[static_cast<std::size_t>(k)] = desired[static_cast<std::size_t>(k)];
                }
            }
        } else {
            const GreedyResult gr = greedy_admit(prev, desired, committed, goal_local,
                                                 order_local, grid, agent_size, caps);
            decided = gr.decided;
            stuck = gr.top_demander_stuck;
            top_demander = gr.top_demander;
            ++tel.components_greedy;
        }

        // Step 4: bounded EXACT repair for a small pathological component the greedy order
        // deadlocked. If it improves the priority-lex potential, adopt its tick-1 action;
        // otherwise the component is UNRESOLVED (reported, not silent W).
        bool repaired_here = false;
        if (stuck && m <= caps.exact_max_component && exact_allowed &&
            (deadline == nullptr || !deadline->expired())) {
            ++tel.exact_invocations;
            const ExactResult er = exact_repair(prev, committed, goal_local, order_local,
                                                grid, agent_size, caps, deadline);
            tel.exact_nodes_expanded += er.nodes;
            if (er.improved) {
                decided = er.first_action;
                repaired_here = true;
                ++tel.components_repaired_exact;
                // A blocker inherited priority: it moved this tick but its OWN potential did
                // not drop (it moved to clear a higher-priority robot), recovery §4.8.
                for (int k = 0; k < m; ++k) {
                    if (er.moved_first[static_cast<std::size_t>(k)] &&
                        !er.improved_robot[static_cast<std::size_t>(k)]) {
                        ++tel.inheritance_events;
                    }
                }
            }
        }

        if (stuck && !repaired_here) {
            // Deliverable 5: report the unrepaired component EXPLICITLY. Its robots still
            // emit safe certified actions (the greedy decision -- W where blocked).
            ++tel.components_unresolved;
            tel.unresolved.push_back(comp);
        }

        // Write the component decision back to the global proposal.
        for (int k = 0; k < m; ++k) {
            out.proposed[static_cast<std::size_t>(comp[static_cast<std::size_t>(k)])] =
                decided[static_cast<std::size_t>(k)];
        }
        (void)top_demander;
    }

    // SAFETY BACKSTOP (do not weaken the certificate): re-certify the assembled proposal
    // over the WHOLE fleet. Independent components are already fixed points, so this changes
    // nothing there; if the component graph ever under-connected two robots, certify demotes
    // the loser to a safe W. The returned proposal is therefore always a resolver fixed
    // point -- never an uncertified move.
    std::vector<AgentState> all_prev(static_cast<std::size_t>(n));
    for (int i = 0; i < n; ++i) {
        all_prev[static_cast<std::size_t>(i)] = states[static_cast<std::size_t>(i)].to_tube_state();
    }
    const Certificate cert =
        certify(grid, all_prev, out.proposed, agent_size, caps.certify_max_rounds);
    out.proposed = cert.certified;
    return out;
}

}  // namespace atlas

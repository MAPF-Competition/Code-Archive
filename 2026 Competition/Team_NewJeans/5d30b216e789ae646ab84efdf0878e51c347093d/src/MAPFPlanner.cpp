#include "MAPFPlanner.h"
#include <climits>
#include <cassert>
#include <iostream>
#include <cmath>

constexpr int MAPFPlanner::DR[4];
constexpr int MAPFPlanner::DC[4];

int MAPFPlanner::dsu_find(int x) {
    while (mst_dsu_[x] != x) {
        mst_dsu_[x] = mst_dsu_[mst_dsu_[x]];
        x = mst_dsu_[x];
    }
    return x;
}

void MAPFPlanner::dsu_union(int x, int y) {
    x = dsu_find(x); y = dsu_find(y);
    if (x != y) mst_dsu_[x] = y;
}

void MAPFPlanner::initialize(int preprocess_time_limit) {
    rows_       = env->rows;
    cols_       = env->cols;
    num_agents_ = env->num_of_agents;
    step_count_ = 0;
    W_          = 6;
    mst_built_  = false;
    scc_built_  = false;

    passable_.resize(rows_ * cols_, true);
    for (int loc = 0; loc < rows_ * cols_; ++loc)
        if (env->map[loc] == 1) passable_[loc] = false;

    next_loc_.resize(num_agents_, -1);
    next_orient_.resize(num_agents_, -1);
    occupied_.resize(rows_ * cols_, -1);
    visited_.resize(num_agents_, false);
    priority_order_.resize(num_agents_);

    last_loc_.resize(num_agents_, -1);
    for (int a = 0; a < num_agents_; ++a)
        last_loc_[a] = env->curr_states[a].location;

    int N = rows_ * cols_;
    gg_.resize(N, {0.0f, 0.0f, 0, 0.0f});
    gg_dir_.resize(N);
    for (auto& arr : gg_dir_) arr.fill(1.0f);

    fenwick_row_ = FenwickTree(rows_);
    fenwick_col_ = FenwickTree(cols_);
    seg_density_ = SegTree(N);

    flow_graph_.resize(N + 2);
    flow_level_.resize(N + 2);
    flow_iter_.resize(N + 2);

    best_plan_.resize(num_agents_);
    for (int a = 0; a < num_agents_; ++a) {
        best_plan_[a].agent_id = a;
        best_plan_[a].valid    = false;
    }

    timer_.reset(static_cast<double>(preprocess_time_limit) - 1.0);

    for (int a = 0; a < num_agents_ && !timer_.tight(200.0); ++a) {
        int g = agent_goal(a);
        if (g >= 0) {
            get_dist_map(g);
            get_turn_dist_map(g);
        }
    }

    if (!timer_.tight(500.0)) build_mst();
    if (!timer_.tight(300.0)) build_scc();

    std::cerr << "[MAPFPlanner] Init done: "
              << rows_ << "x" << cols_ << ", " << num_agents_ << " agents\n";
}

void MAPFPlanner::plan(int time_limit, std::vector<Action>& actions) {
    actions.assign(num_agents_, Action::W);
    ++step_count_;

    timer_.reset(static_cast<double>(time_limit) - 0.06);

    if (!timer_.tight(400.0))
        update_fenwick_density();

    if (!timer_.tight(300.0))
        update_guidance_graph_online();

    adapt_horizon();

    if (timer_.tight(200.0)) {
        run_pibt_with_gg(actions);
        for (int a = 0; a < num_agents_; ++a)
            last_loc_[a] = env->curr_states[a].location;
        return;
    }

    build_occupied();
    std::fill(visited_.begin(), visited_.end(), false);
    reservations_.clear();
    std::vector<bool> use_gg(num_agents_, false);
    for (int a = 0; a < num_agents_; ++a) {
        int loc = env->curr_states[a].location;
        use_gg[a] = is_crowded_near(loc, 4);
    }
    compute_priorities(use_gg);
    for (int a : priority_order_)
        if (!visited_[a]) pibt(a, -1);

    for (int a = 0; a < num_agents_; ++a) {
        best_plan_[a].valid = true;
        best_plan_[a].acts.clear();
        int cur_loc    = env->curr_states[a].location;
        int cur_orient = env->curr_states[a].orientation;
        Action act = Action::W;
        if (next_loc_[a] >= 0 && next_loc_[a] != cur_loc) {
            act = Action::FW;
        } else if (next_loc_[a] == cur_loc && next_orient_[a] != cur_orient) {
            int diff = (next_orient_[a] - cur_orient + 4) % 4;
            act = (diff == 1) ? Action::CR : Action::CCR;
        }
        best_plan_[a].acts.push_back(act);
        if (best_plan_[a].locs.empty()) best_plan_[a].locs.push_back(next_loc_[a] >= 0 ? next_loc_[a] : cur_loc);
        best_plan_[a].cost = (act == Action::W) ? 1 : 0;
    }

    if (!timer_.tight(150.0)) {
        int neighbourhood_size = std::max(5, std::min(30, num_agents_ / 8));
        lns_iter_ = 0;

        while (!timer_.tight(80.0)) {
            ++lns_iter_;

            std::vector<int> neighbourhood;
            int strategy = lns_iter_ % 3;
            if (strategy == 0)
                neighbourhood = lns_destroy_crowded(neighbourhood_size);
            else if (strategy == 1)
                neighbourhood = lns_destroy_guidance(neighbourhood_size);
            else
                neighbourhood = lns_destroy_random(neighbourhood_size);

            if (neighbourhood.empty()) break;

            ConstraintTable ct;
            int map_size = rows_ * cols_;
            for (int a = 0; a < num_agents_; ++a) {
                if (std::find(neighbourhood.begin(), neighbourhood.end(), a) != neighbourhood.end())
                    continue;
                ct[ct_key(0, env->curr_states[a].location, map_size)] = a;
            }

            double time_for_repair = std::min(timer_.remaining_ms() - 80.0, 120.0);
            if (time_for_repair < 10.0) break;
            lns_repair_parallel(neighbourhood, ct, W_);
        }
    }

    for (int a = 0; a < num_agents_; ++a) {
        if (best_plan_[a].valid && !best_plan_[a].acts.empty()) {
            actions[a] = best_plan_[a].acts[0];
        } else {
            int cur_loc    = env->curr_states[a].location;
            int cur_orient = env->curr_states[a].orientation;
            if (next_loc_[a] < 0 || next_loc_[a] == cur_loc) {
                actions[a] = Action::W;
            } else {
                if (next_orient_[a] != cur_orient) {
                    int diff = (next_orient_[a] - cur_orient + 4) % 4;
                    actions[a] = (diff == 1) ? Action::CR : Action::CCR;
                } else {
                    actions[a] = Action::FW;
                }
            }
        }
    }

    for (int a = 0; a < num_agents_; ++a)
        last_loc_[a] = env->curr_states[a].location;
}

void MAPFPlanner::run_pibt_with_gg(std::vector<Action>& actions) {
    build_occupied();
    std::fill(visited_.begin(), visited_.end(), false);
    reservations_.clear();
    std::vector<bool> use_gg(num_agents_, true);
    compute_priorities(use_gg);
    for (int a : priority_order_)
        if (!visited_[a]) pibt(a, -1);

    for (int a = 0; a < num_agents_; ++a) {
        int cur_loc    = env->curr_states[a].location;
        int cur_orient = env->curr_states[a].orientation;
        if (next_loc_[a] < 0 || next_loc_[a] == cur_loc) {
            actions[a] = Action::W;
        } else if (next_orient_[a] != cur_orient) {
            int diff = (next_orient_[a] - cur_orient + 4) % 4;
            actions[a] = (diff == 1) ? Action::CR : Action::CCR;
        } else {
            actions[a] = Action::FW;
        }
    }
}

void MAPFPlanner::update_guidance_graph_online() {
    for (auto& node : gg_) {
        node.flow_score  = node.flow_score * 0.8f + node.congestion_ma * 0.2f;
        node.stuck_bonus *= 0.88f;
        node.visits       = 0;
    }

    fenwick_row_.reset();
    fenwick_col_.reset();

    for (int a = 0; a < num_agents_; ++a) {
        int loc = env->curr_states[a].location;
        if (loc < 0 || loc >= (int)gg_.size()) continue;
        gg_[loc].visits++;
        int r = loc / cols_, c = loc % cols_;
        fenwick_row_.update(r, 1);
        fenwick_col_.update(c, 1);
    }

    float max_v = 1.0f;
    for (auto& n : gg_) max_v = std::max(max_v, (float)n.visits);
    for (auto& n : gg_) {
        float new_flow = (float)n.visits / max_v;
        n.congestion_ma = n.congestion_ma * 0.7f + new_flow * 0.3f;
        n.flow_score    = std::max(n.flow_score, new_flow);
    }

    for (int a = 0; a < num_agents_; ++a) {
        int loc  = env->curr_states[a].location;
        int goal = agent_goal(a);
        if (goal < 0 || loc < 0) continue;

        bool crowded = is_crowded_near(loc, 4);
        bool moved   = (loc != last_loc_[a]);

        if (crowded && !moved) {
            int r = loc / cols_, c = loc % cols_;
            int gr = goal / cols_, gc = goal % cols_;
            int dr = (gr > r) ? 1 : (gr < r ? -1 : 0);
            int dc = (gc > c) ? 1 : (gc < c ? -1 : 0);
            for (int d = 0; d < 4; ++d) {
                if (DR[d] == dr && DC[d] == dc) {
                    gg_dir_[loc][d] = std::min(4.0f, gg_dir_[loc][d] + 0.4f);
                }
            }
            gg_[goal].stuck_bonus = std::min(2.5f, gg_[goal].stuck_bonus + 0.25f);

            seg_density_.update(loc, gg_[loc].visits + 1);
        }
    }

    if (!mst_built_ && !timer_.tight(400.0)) build_mst();
    if (!scc_built_ && !timer_.tight(200.0)) build_scc();
}

void MAPFPlanner::update_fenwick_density() {
    fenwick_row_.reset();
    fenwick_col_.reset();
    for (int a = 0; a < num_agents_; ++a) {
        int loc = env->curr_states[a].location;
        if (loc < 0 || loc >= rows_ * cols_) continue;
        int r = loc / cols_, c = loc % cols_;
        fenwick_row_.update(r, 1);
        fenwick_col_.update(c, 1);
    }
}

int MAPFPlanner::query_row_density(int r1, int r2) const {
    if (r1 > r2) return 0;
    return fenwick_row_.query(r1, r2);
}

int MAPFPlanner::query_col_density(int c1, int c2) const {
    if (c1 > c2) return 0;
    return fenwick_col_.query(c1, c2);
}

int MAPFPlanner::query_rect_density(int r, int c, int radius) const {
    int r1 = std::max(0, r - radius), r2 = std::min(rows_ - 1, r + radius);
    int c1 = std::max(0, c - radius), c2 = std::min(cols_ - 1, c + radius);
    return std::min(query_row_density(r1, r2), query_col_density(c1, c2));
}

bool MAPFPlanner::is_crowded_near(int loc, int radius) const {
    int r = loc / cols_, c = loc % cols_;
    return query_rect_density(r, c, radius) >= 3;
}

int MAPFPlanner::count_neighbors_within(int loc, int radius) const {
    int r = loc / cols_, c = loc % cols_;
    return query_rect_density(r, c, radius);
}

void MAPFPlanner::build_mst() {
    int N = rows_ * cols_;
    mst_parent_.assign(N, -1);
    mst_depth_.assign(N, 0);
    mst_dsu_.resize(N);
    std::iota(mst_dsu_.begin(), mst_dsu_.end(), 0);

    std::vector<MSTEdge> edges;
    edges.reserve(N * 2);
    for (int loc = 0; loc < N; ++loc) {
        if (!passable_[loc]) continue;
        int r = loc / cols_, c = loc % cols_;
        for (int d = 0; d < 4; ++d) {
            int nr = r + DR[d], nc = c + DC[d];
            if (!in_bounds(nr, nc)) continue;
            int nb = nr * cols_ + nc;
            if (!passable_[nb]) continue;
            int w = 1 + (int)(gg_[nb].flow_score * 3.0f);
            edges.push_back({loc, nb, w});
        }
    }
    std::sort(edges.begin(), edges.end(), [](const MSTEdge& a, const MSTEdge& b){ return a.w < b.w; });

    std::vector<std::vector<std::pair<int,int>>> adj(N);
    mst_edges_.clear();
    for (auto& e : edges) {
        if (dsu_find(e.u) != dsu_find(e.v)) {
            dsu_union(e.u, e.v);
            mst_edges_.push_back(e);
            adj[e.u].push_back({e.v, e.w});
            adj[e.v].push_back({e.u, e.w});
        }
    }

    int root = -1;
    for (int i = 0; i < N; ++i) if (passable_[i]) { root = i; break; }
    if (root < 0) { mst_built_ = true; return; }

    euler_tour_.clear();
    euler_first_.assign(N, -1);
    euler_depth_.clear();

    std::vector<bool> vis(N, false);
    std::stack<std::pair<int,int>> stk;
    stk.push({root, -1});
    mst_depth_[root] = 0;
    while (!stk.empty()) {
        auto [u, par] = stk.top(); stk.pop();
        if (vis[u]) { euler_tour_.push_back(par); euler_depth_.push_back(mst_depth_[par]); continue; }
        vis[u] = true;
        if (euler_first_[u] < 0) euler_first_[u] = (int)euler_tour_.size();
        euler_tour_.push_back(u);
        euler_depth_.push_back(mst_depth_[u]);
        for (auto& [v, w] : adj[u]) {
            if (!vis[v]) {
                mst_parent_[v] = u;
                mst_depth_[v]  = mst_depth_[u] + w;
                stk.push({u, u});
                stk.push({v, u});
            }
        }
    }

    std::vector<int> depth_copy(euler_depth_.begin(), euler_depth_.end());
    lca_rmq_.build(depth_copy);
    mst_built_ = true;
}

int MAPFPlanner::lca_query(int u, int v) {
    if (!mst_built_) return -1;
    if (euler_first_[u] < 0 || euler_first_[v] < 0) return -1;
    int l = euler_first_[u], r = euler_first_[v];
    if (l > r) std::swap(l, r);
    return lca_rmq_.query(l, r);
}

int MAPFPlanner::dist_via_mst(int u, int v) {
    if (!mst_built_) return abs(u/cols_ - v/cols_) + abs(u%cols_ - v%cols_);
    int lca_depth = lca_query(u, v);
    if (lca_depth < 0) return abs(u/cols_ - v/cols_) + abs(u%cols_ - v%cols_);
    return mst_depth_[u] + mst_depth_[v] - 2 * lca_depth;
}

void MAPFPlanner::build_scc() {
    int N = rows_ * cols_;
    std::vector<std::vector<int>> adj(N), radj(N);
    for (int loc = 0; loc < N; ++loc) {
        if (!passable_[loc]) continue;
        int r = loc / cols_, c = loc % cols_;
        for (int d = 0; d < 4; ++d) {
            int nr = r + DR[d], nc = c + DC[d];
            if (!in_bounds(nr, nc)) continue;
            int nb = nr * cols_ + nc;
            if (!passable_[nb]) continue;
            adj[loc].push_back(nb);
            radj[nb].push_back(loc);
        }
    }

    std::vector<int> order;
    std::vector<bool> vis(N, false);
    std::function<void(int)> dfs1 = [&](int u) {
        vis[u] = true;
        for (int v : adj[u]) if (!vis[v]) dfs1(v);
        order.push_back(u);
    };
    for (int i = 0; i < N; ++i) if (passable_[i] && !vis[i]) dfs1(i);

    node_scc_.assign(N, -1);
    int comp = 0;
    scc_comp_.clear();
    std::vector<bool> vis2(N, false);
    std::function<void(int, int)> dfs2 = [&](int u, int c) {
        vis2[u] = true;
        node_scc_[u] = c;
        scc_comp_[c].push_back(u);
        for (int v : radj[u]) if (!vis2[v]) dfs2(v, c);
    };
    for (int i = (int)order.size() - 1; i >= 0; --i) {
        int u = order[i];
        if (!vis2[u]) {
            scc_comp_.push_back({});
            dfs2(u, comp++);
        }
    }
    scc_built_ = true;
}

void MAPFPlanner::build_flow_graph(const std::vector<int>& sources,
                                   const std::vector<int>& sinks,
                                   int capacity) {
    int N = rows_ * cols_;
    for (auto& v : flow_graph_) v.clear();
    flow_graph_.resize(N + 2);

    int S = N, T = N + 1;

    auto add_edge = [&](int u, int v, int cap) {
        flow_graph_[u].push_back({v, cap, (int)flow_graph_[v].size()});
        flow_graph_[v].push_back({u, 0,   (int)flow_graph_[u].size() - 1});
    };

    for (int s : sources) add_edge(S, s, capacity);
    for (int t : sinks)   add_edge(t, T, capacity);

    for (int loc = 0; loc < N; ++loc) {
        if (!passable_[loc]) continue;
        int r = loc / cols_, c = loc % cols_;
        for (int d = 0; d < 2; ++d) {
            int nr = r + DR[d], nc = c + DC[d];
            if (!in_bounds(nr, nc)) continue;
            int nb = nr * cols_ + nc;
            if (!passable_[nb]) continue;
            int cap = std::max(1, 4 - (int)(gg_[nb].flow_score * 3.0f));
            add_edge(loc, nb, cap);
            add_edge(nb, loc, cap);
        }
    }
}

int MAPFPlanner::max_flow_bfs(int s, int t) {
    int N = (int)flow_graph_.size();
    flow_level_.assign(N, -1);
    flow_level_[s] = 0;
    std::queue<int> q;
    q.push(s);
    while (!q.empty()) {
        int v = q.front(); q.pop();
        for (auto& e : flow_graph_[v]) {
            if (e.cap > 0 && flow_level_[e.to] < 0) {
                flow_level_[e.to] = flow_level_[v] + 1;
                q.push(e.to);
            }
        }
    }
    return flow_level_[t] >= 0;
}

int MAPFPlanner::max_flow_dfs(int v, int t, int f) {
    if (v == t) return f;
    for (int& i = flow_iter_[v]; i < (int)flow_graph_[v].size(); ++i) {
        MaxFlowEdge& e = flow_graph_[v][i];
        if (e.cap > 0 && flow_level_[v] < flow_level_[e.to]) {
            int d = max_flow_dfs(e.to, t, std::min(f, e.cap));
            if (d > 0) {
                e.cap -= d;
                flow_graph_[e.to][e.rev].cap += d;
                return d;
            }
        }
    }
    return 0;
}

int MAPFPlanner::run_max_flow(int s, int t) {
    int flow = 0;
    while (max_flow_bfs(s, t)) {
        flow_iter_.assign((int)flow_graph_.size(), 0);
        int d;
        while ((d = max_flow_dfs(s, t, INT_MAX)) > 0) flow += d;
    }
    return flow;
}

const std::vector<int>& MAPFPlanner::get_dist_map(int goal) {
    {
        std::lock_guard<std::mutex> lk(dist_cache_mutex_);
        auto it = dist_cache_.find(goal);
        if (it != dist_cache_.end()) return it->second;
    }
    int N = rows_ * cols_;
    std::vector<int> dist(N, INT_MAX);
    BucketQueue bq;
    dist[goal] = 0;
    bq.push(0, goal);
    while (!bq.empty()) {
        auto [d, u] = bq.top_bucket(); bq.pop();
        if (d > dist[u]) continue;
        int r = u / cols_, c = u % cols_;
        for (int dir = 0; dir < 4; ++dir) {
            int nr = r + DR[dir], nc = c + DC[dir];
            if (!in_bounds(nr, nc)) continue;
            int nb = nr * cols_ + nc;
            if (!passable_[nb]) continue;
            if (dist[u] + 1 < dist[nb]) {
                dist[nb] = dist[u] + 1;
                bq.push(dist[nb], nb);
            }
        }
    }
    std::lock_guard<std::mutex> lk(dist_cache_mutex_);
    dist_cache_[goal] = std::move(dist);
    return dist_cache_[goal];
}

const std::vector<int>& MAPFPlanner::get_turn_dist_map(int goal) {
    {
        std::lock_guard<std::mutex> lk(dist_cache_mutex_);
        auto it = turn_dist_cache_.find(goal);
        if (it != turn_dist_cache_.end()) return it->second;
    }
    int N = rows_ * cols_;
    std::vector<int> dist(N * 4, INT_MAX);
    BucketQueue bq;
    for (int o = 0; o < 4; ++o) { dist[goal * 4 + o] = 0; bq.push(0, goal * 4 + o); }

    while (!bq.empty()) {
        auto [d, key] = bq.top_bucket(); bq.pop();
        if (d > dist[key]) continue;
        int u = key / 4, orient = key % 4;
        int r = u / cols_, c = u % cols_;

        int fw_r = r + DR[orient], fw_c = c + DC[orient];
        if (in_bounds(fw_r, fw_c)) {
            int nb = fw_r * cols_ + fw_c;
            if (passable_[nb]) {
                int nd = dist[key] + 1;
                int nk = nb * 4 + orient;
                if (nd < dist[nk]) { dist[nk] = nd; bq.push(nd, nk); }
            }
        }
        for (int rot : {1, -1}) {
            int no = (orient + rot + 4) % 4;
            int nk = u * 4 + no;
            int nd = dist[key] + 1;
            if (nd < dist[nk]) { dist[nk] = nd; bq.push(nd, nk); }
        }
    }
    std::lock_guard<std::mutex> lk(dist_cache_mutex_);
    turn_dist_cache_[goal] = std::move(dist);
    return turn_dist_cache_[goal];
}

int MAPFPlanner::h_bfs(int loc, int goal) {
    if (loc == goal) return 0;
    auto& d = get_dist_map(goal);
    return (d[loc] == INT_MAX) ? 9999 : d[loc];
}

int MAPFPlanner::h_turn(int loc, int orient, int goal) {
    if (loc == goal) return 0;
    auto& d = get_turn_dist_map(goal);
    int v = d[loc * 4 + orient];
    return (v == INT_MAX) ? 9999 : v;
}

std::vector<MAPFPlanner::Move> MAPFPlanner::get_neighbors(int loc, int orient) const {
    std::vector<Move> result;
    result.reserve(4);
    result.push_back({loc, orient, Action::W});
    int fw_r = loc / cols_ + DR[orient], fw_c = loc % cols_ + DC[orient];
    if (in_bounds(fw_r, fw_c)) {
        int nb = fw_r * cols_ + fw_c;
        if (passable_[nb]) result.push_back({nb, orient, Action::FW});
    }
    result.push_back({loc, (orient + 1) % 4, Action::CR});
    result.push_back({loc, (orient + 3) % 4, Action::CCR});
    return result;
}

bool MAPFPlanner::pibt(int a, int parent) {
    visited_[a] = true;
    int loc    = env->curr_states[a].location;
    int orient = env->curr_states[a].orientation;
    int goal   = agent_goal(a);

    auto moves = get_neighbors(loc, orient);

    auto score = [&](const Move& m) -> float {
        float base = (goal >= 0) ? (float)h_turn(m.loc, m.orient, goal) : 0.0f;
        float gg_pen = 0.0f;
        if (m.loc != loc && m.loc >= 0 && m.loc < (int)gg_.size()) {
            int dir = orient;
            gg_pen = gg_score(m.loc, dir, a);
        }
        return base + gg_pen * 1.5f;
    };

    std::sort(moves.begin(), moves.end(), [&](const Move& x, const Move& y) {
        return score(x) < score(y);
    });

    for (auto& mv : moves) {
        if (occupied_[mv.loc] >= 0 && occupied_[mv.loc] != a) {
            int blocker = occupied_[mv.loc];
            if (blocker == parent) continue;
            if (!visited_[blocker]) {
                occupied_[mv.loc] = a;
                bool ok = pibt(blocker, a);
                if (!ok) { occupied_[mv.loc] = blocker; continue; }
            } else {
                continue;
            }
        }
        if (reservations_.count(mv.loc) && reservations_[mv.loc] != a) continue;

        int old = occupied_[loc];
        occupied_[loc] = -1;
        occupied_[mv.loc] = a;
        reservations_[mv.loc] = a;
        next_loc_[a]    = mv.loc;
        next_orient_[a] = mv.orient;
        return true;
    }

    next_loc_[a]    = loc;
    next_orient_[a] = orient;
    return false;
}

void MAPFPlanner::build_occupied() {
    std::fill(occupied_.begin(), occupied_.end(), -1);
    for (int a = 0; a < num_agents_; ++a) {
        int loc = env->curr_states[a].location;
        if (loc >= 0 && loc < (int)occupied_.size())
            occupied_[loc] = a;
    }
}

void MAPFPlanner::compute_priorities(const std::vector<bool>& use_gg) {
    std::iota(priority_order_.begin(), priority_order_.end(), 0);
    std::stable_sort(priority_order_.begin(), priority_order_.end(),
        [&](int a, int b) {
            bool ag = !env->goal_locations.empty()
                      && a < (int)env->goal_locations.size()
                      && !env->goal_locations[a].empty();
            bool bg = !env->goal_locations.empty()
                      && b < (int)env->goal_locations.size()
                      && !env->goal_locations[b].empty();
            if (ag != bg) return ag > bg;
            if (!ag) return false;
            int ga = env->goal_locations[a].front().first;
            int gb = env->goal_locations[b].front().first;
            int ha = h_turn(env->curr_states[a].location, env->curr_states[a].orientation, ga);
            int hb = h_turn(env->curr_states[b].location, env->curr_states[b].orientation, gb);
            if (use_gg[a] != use_gg[b]) return use_gg[a] > use_gg[b];
            return ha < hb;
        });
}

std::vector<int> MAPFPlanner::lns_destroy_crowded(int k) {
    int N = rows_ * cols_;
    int best_loc = -1, best_count = 0;
    std::uniform_int_distribution<int> dist(0, N - 1);
    for (int i = 0; i < 80; ++i) {
        int loc = dist(rng_);
        if (!passable_[loc]) continue;
        int cnt = count_neighbors_within(loc, 5);
        if (cnt > best_count) { best_count = cnt; best_loc = loc; }
    }
    if (best_loc < 0) return lns_destroy_random(k);

    int br = best_loc / cols_, bc = best_loc % cols_;
    std::vector<std::pair<int,int>> dists;
    for (int a = 0; a < num_agents_; ++a) {
        int loc = env->curr_states[a].location;
        int r = loc / cols_, c = loc % cols_;
        int d = std::abs(r - br) + std::abs(c - bc);
        if (d <= 10) dists.push_back({d, a});
    }
    std::sort(dists.begin(), dists.end());
    std::vector<int> result;
    for (auto& p : dists) {
        result.push_back(p.second);
        if ((int)result.size() >= k) break;
    }
    return result;
}

std::vector<int> MAPFPlanner::lns_destroy_guidance(int k) {
    std::vector<std::pair<float, int>> scored;
    for (int a = 0; a < num_agents_; ++a) {
        int loc  = env->curr_states[a].location;
        int goal = agent_goal(a);
        float score = gg_[loc].flow_score * 2.0f;
        if (goal >= 0) {
            int d = h_bfs(loc, goal);
            score += (d == 9999) ? 5.0f : (float)d * 0.1f;
        }
        bool moved = (loc != last_loc_[a]);
        if (!moved) score += 2.0f;
        scored.push_back({score, a});
    }
    std::sort(scored.begin(), scored.end(), [](auto& a, auto& b){ return a.first > b.first; });
    std::vector<int> result;
    for (int i = 0; i < std::min(k, (int)scored.size()); ++i)
        result.push_back(scored[i].second);
    return result;
}

std::vector<int> MAPFPlanner::lns_destroy_random(int k) {
    std::vector<int> all(num_agents_);
    std::iota(all.begin(), all.end(), 0);
    std::shuffle(all.begin(), all.end(), rng_);
    all.resize(std::min(k, num_agents_));
    return all;
}

void MAPFPlanner::lns_repair_parallel(const std::vector<int>& neighbourhood,
                                      ConstraintTable& ct, int horizon) {
    int n = (int)neighbourhood.size();
    if (n == 0) return;

    double time_per_agent = (timer_.remaining_ms() - 80.0) / std::max(1, n);
    time_per_agent = std::max(5.0, std::min(35.0, time_per_agent));

    int chunk = std::max(1, n / NUM_THREADS);
    std::vector<std::future<std::vector<AgentPlan>>> futures;

    for (int t = 0; t < NUM_THREADS && t * chunk < n; ++t) {
        int start = t * chunk;
        int end   = std::min(n, start + chunk);
        std::vector<int> sub(neighbourhood.begin() + start,
                             neighbourhood.begin() + end);
        futures.push_back(std::async(std::launch::async,
            [this, sub, &ct, horizon, time_per_agent]() -> std::vector<AgentPlan> {
                std::vector<AgentPlan> results;
                for (int a : sub) {
                    if (timer_.expired()) break;
                    AgentPlan p = plan_agent_spacetimeastar(a, horizon, ct, time_per_agent);
                    results.push_back(std::move(p));
                }
                return results;
            }));
    }

    std::mutex best_mutex;
    for (auto& f : futures) {
        auto plans = f.get();
        for (auto& p : plans) {
            if (p.valid) {
                std::lock_guard<std::mutex> lk(best_mutex);
                if (!best_plan_[p.agent_id].valid ||
                    p.cost < best_plan_[p.agent_id].cost) {
                    best_plan_[p.agent_id] = p;
                }
            }
        }
    }
}

AgentPlan MAPFPlanner::plan_agent_spacetimeastar(
    int agent, int horizon, const ConstraintTable& ct, double time_budget_ms)
{
    AgentPlan result;
    result.agent_id = agent;
    result.valid    = false;

    int start_loc    = env->curr_states[agent].location;
    int start_orient = env->curr_states[agent].orientation;
    int goal         = agent_goal(agent);
    int map_size     = rows_ * cols_;

    if (goal < 0) {
        result.valid = true;
        result.acts  = {Action::W};
        result.locs  = {start_loc};
        result.cost  = 0;
        return result;
    }

    struct State {
        int loc, orient, t;
        int g, f;
        int parent_loc, parent_orient, parent_t;
        Action act;
        bool operator>(const State& o) const { return f > o.f; }
    };

    auto heur = [&](int loc, int orient) -> int {
        return h_turn(loc, orient, goal);
    };

    using PQ = std::priority_queue<State, std::vector<State>, std::greater<State>>;
    PQ open;

    std::unordered_map<int, int> closed_g;
    std::unordered_map<int, State> came_from;

    auto state_key = [&](int loc, int orient, int t) {
        return (loc * 4 + orient) * (horizon + 2) + t;
    };

    State init;
    init.loc = start_loc; init.orient = start_orient; init.t = 0;
    init.g = 0; init.f = heur(start_loc, start_orient);
    init.parent_loc = -1; init.parent_orient = -1; init.parent_t = -1;
    init.act = Action::W;
    open.push(init);

    auto start_time = std::chrono::steady_clock::now();
    State goal_state; goal_state.loc = -1;

    while (!open.empty()) {
        double elapsed = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - start_time).count();
        if (elapsed > time_budget_ms || timer_.expired()) break;

        State cur = open.top(); open.pop();
        int key = state_key(cur.loc, cur.orient, cur.t);
        if (closed_g.count(key) && closed_g[key] <= cur.g) continue;
        closed_g[key] = cur.g;
        came_from[key] = cur;

        if (cur.loc == goal) { goal_state = cur; break; }
        if (cur.t >= horizon) continue;

        auto moves = get_neighbors(cur.loc, cur.orient);
        for (auto& mv : moves) {
            if (!passable_[mv.loc]) continue;
            int nt = cur.t + 1;
            int ctk = ct_key(nt, mv.loc, map_size);
            if (ct.count(ctk)) continue;

            float gg_pen = 0.0f;
            if (mv.loc != cur.loc)
                gg_pen = gg_score(mv.loc, cur.orient, agent) * 2.0f;

            int ng = cur.g + 1;
            int nf = ng + heur(mv.loc, mv.orient) + (int)gg_pen;
            int nk = state_key(mv.loc, mv.orient, nt);
            if (closed_g.count(nk) && closed_g[nk] <= ng) continue;

            State ns;
            ns.loc = mv.loc; ns.orient = mv.orient; ns.t = nt;
            ns.g = ng; ns.f = nf;
            ns.parent_loc = cur.loc; ns.parent_orient = cur.orient; ns.parent_t = cur.t;
            ns.act = mv.action;
            open.push(ns);
        }
    }

    if (goal_state.loc < 0) {
        result.valid = true;
        result.acts  = {best_plan_[agent].acts.empty() ? Action::W : best_plan_[agent].acts[0]};
        result.cost  = INT_MAX / 2;
        return result;
    }

    result.valid = true;
    result.cost  = goal_state.g;
    State cur = goal_state;
    while (cur.parent_t >= 0) {
        result.acts.push_back(cur.act);
        result.locs.push_back(cur.loc);
        result.orients.push_back(cur.orient);
        int pk = state_key(cur.parent_loc, cur.parent_orient, cur.parent_t);
        cur = came_from[pk];
    }
    std::reverse(result.acts.begin(), result.acts.end());
    std::reverse(result.locs.begin(), result.locs.end());
    std::reverse(result.orients.begin(), result.orients.end());
    return result;
}

void MAPFPlanner::adapt_horizon() {
    double density = static_cast<double>(num_agents_) / (rows_ * cols_);
    double rem     = timer_.remaining_ms();
    if      (density > 0.3  || rem < 300.0) W_ = 5;
    else if (density > 0.15 || rem < 500.0) W_ = 6;
    else if (density > 0.05 || rem < 700.0) W_ = 7;
    else                                     W_ = 8;
}

float MAPFPlanner::gg_score(int loc, int dir, int) const {
    if (loc < 0 || loc >= (int)gg_.size()) return 0.0f;
    float cong     = gg_[loc].flow_score;
    float bonus    = gg_[loc].stuck_bonus;
    float dir_pref = (dir >= 0 && dir < 4) ? gg_dir_[loc][dir] : 1.0f;
    return std::max(0.0f, cong - bonus * 0.5f) / std::max(0.1f, dir_pref);
}

int MAPFPlanner::evaluate_solution() const {
    int total = 0;
    for (int a = 0; a < num_agents_; ++a) {
        if (best_plan_[a].valid) total += best_plan_[a].cost;
        else total += 9999;
    }
    return total;
}

int MAPFPlanner::forward_loc(int loc, int orient) const {
    int r = loc / cols_ + DR[orient], c = loc % cols_ + DC[orient];
    if (!in_bounds(r, c)) return -1;
    return r * cols_ + c;
}

int MAPFPlanner::agent_goal(int a) const {
    if (env->goal_locations.empty()) return -1;
    if (a >= (int)env->goal_locations.size()) return -1;
    if (env->goal_locations[a].empty()) return -1;
    return env->goal_locations[a].front().first;
}

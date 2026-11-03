#pragma once
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <queue>
#include <random>
#include <atomic>
#include <mutex>
#include <thread>
#include <future>
#include <chrono>
#include <functional>
#include <array>
#include <numeric>
#include <algorithm>
#include <cmath>
#include "SharedEnvironment.h"

struct TimeBudgetManager {
    using Clock = std::chrono::steady_clock;
    Clock::time_point deadline;
    void reset(double seconds_from_now) {
        deadline = Clock::now() +
                   std::chrono::duration_cast<Clock::duration>(
                       std::chrono::duration<double>(seconds_from_now));
    }
    double remaining_ms() const {
        auto now = Clock::now();
        if (now >= deadline) return 0.0;
        return std::chrono::duration<double, std::milli>(deadline - now).count();
    }
    bool expired() const { return Clock::now() >= deadline; }
    bool tight(double threshold_ms = 50.0) const { return remaining_ms() < threshold_ms; }
};

struct BucketQueue {
    static constexpr int MAX_BUCKET = 1 << 16;
    std::vector<std::vector<int>> buckets;
    int min_bucket;
    int size_;
    BucketQueue() : buckets(MAX_BUCKET), min_bucket(0), size_(0) {}
    void clear() {
        for (auto& b : buckets) b.clear();
        min_bucket = 0;
        size_ = 0;
    }
    void push(int key, int val) {
        int b = key & (MAX_BUCKET - 1);
        buckets[b].push_back(val);
        if (b < min_bucket) min_bucket = b;
        ++size_;
    }
    std::pair<int,int> top_bucket() {
        while (min_bucket < MAX_BUCKET && buckets[min_bucket].empty()) ++min_bucket;
        return {min_bucket, buckets[min_bucket].back()};
    }
    void pop() {
        while (min_bucket < MAX_BUCKET && buckets[min_bucket].empty()) ++min_bucket;
        if (min_bucket < MAX_BUCKET) { buckets[min_bucket].pop_back(); --size_; }
    }
    bool empty() const { return size_ == 0; }
    int size() const { return size_; }
};

struct SparseTableRMQ {
    std::vector<std::vector<int>> tbl;
    std::vector<int> log2_;
    int n;
    void build(const std::vector<int>& arr) {
        n = (int)arr.size();
        if (n == 0) return;
        int LOG = 1;
        while ((1 << LOG) <= n) ++LOG;
        tbl.assign(LOG, std::vector<int>(n));
        log2_.resize(n + 1, 0);
        for (int i = 2; i <= n; ++i) log2_[i] = log2_[i / 2] + 1;
        tbl[0] = arr;
        for (int j = 1; j < LOG; ++j)
            for (int i = 0; i + (1 << j) <= n; ++i)
                tbl[j][i] = std::min(tbl[j-1][i], tbl[j-1][i + (1 << (j-1))]);
    }
    int query(int l, int r) const {
        if (l > r) return INT_MAX;
        int k = log2_[r - l + 1];
        return std::min(tbl[k][l], tbl[k][r - (1 << k) + 1]);
    }
};

struct FenwickTree {
    std::vector<int> tree;
    int n;
    FenwickTree() : n(0) {}
    explicit FenwickTree(int n) : n(n), tree(n + 1, 0) {}
    void update(int i, int delta) {
        for (++i; i <= n; i += i & (-i)) tree[i] += delta;
    }
    int query(int i) const {
        int s = 0;
        for (++i; i > 0; i -= i & (-i)) s += tree[i];
        return s;
    }
    int query(int l, int r) const { return query(r) - (l > 0 ? query(l - 1) : 0); }
    void reset() { std::fill(tree.begin(), tree.end(), 0); }
};

struct SegTree {
    int n;
    std::vector<int> tree;
    SegTree() : n(0) {}
    explicit SegTree(int n) : n(n), tree(4 * n, 0) {}
    void update(int node, int start, int end, int idx, int val) {
        if (start == end) { tree[node] = val; return; }
        int mid = (start + end) / 2;
        if (idx <= mid) update(2*node, start, mid, idx, val);
        else            update(2*node+1, mid+1, end, idx, val);
        tree[node] = std::max(tree[2*node], tree[2*node+1]);
    }
    void update(int idx, int val) { if (n > 0) update(1, 0, n-1, idx, val); }
    int query(int node, int start, int end, int l, int r) const {
        if (r < start || end < l) return 0;
        if (l <= start && end <= r) return tree[node];
        int mid = (start + end) / 2;
        return std::max(query(2*node, start, mid, l, r),
                        query(2*node+1, mid+1, end, l, r));
    }
    int query(int l, int r) const { return (n > 0) ? query(1, 0, n-1, l, r) : 0; }
};

struct GGNode {
    float flow_score;
    float stuck_bonus;
    int   visits;
    float congestion_ma;
};

struct AgentPlan {
    int agent_id;
    std::vector<int>    locs;
    std::vector<int>    orients;
    std::vector<Action> acts;
    int cost;
    bool valid;
};

class MAPFPlanner {
public:
    SharedEnvironment* env;
    explicit MAPFPlanner(SharedEnvironment* env) : env(env), rng_(42) {}
    void initialize(int preprocess_time_limit);
    void plan(int time_limit, std::vector<Action>& actions);

private:
    int rows_, cols_, num_agents_;
    std::vector<bool> passable_;

    std::unordered_map<int, std::vector<int>> dist_cache_;
    std::mutex                                dist_cache_mutex_;
    std::unordered_map<int, std::vector<int>> turn_dist_cache_;

    std::vector<int>    next_loc_;
    std::vector<int>    next_orient_;
    std::unordered_map<int, int> reservations_;
    std::vector<int>    occupied_;
    std::vector<bool>   visited_;
    std::vector<int>    priority_order_;

    int W_;
    int step_count_;

    std::vector<AgentPlan> best_plan_;
    int lns_iter_;
    static constexpr int NUM_THREADS = 4;

    std::vector<int>  last_loc_;

    std::vector<GGNode> gg_;
    std::vector<std::array<float, 4>> gg_dir_;

    struct MSTEdge { int u, v, w; };
    std::vector<MSTEdge> mst_edges_;
    std::vector<int>     mst_parent_;
    std::vector<int>     mst_depth_;
    std::vector<int>     euler_tour_;
    std::vector<int>     euler_first_;
    std::vector<int>     euler_depth_;
    SparseTableRMQ       lca_rmq_;
    bool                 mst_built_;

    std::vector<std::vector<int>> scc_comp_;
    std::vector<int>              node_scc_;
    bool                          scc_built_;

    struct MaxFlowEdge { int to, cap, rev; };
    std::vector<std::vector<MaxFlowEdge>> flow_graph_;
    std::vector<int>                      flow_level_;
    std::vector<int>                      flow_iter_;
    void build_flow_graph(const std::vector<int>& sources,
                          const std::vector<int>& sinks,
                          int capacity);
    int  max_flow_bfs(int s, int t);
    int  max_flow_dfs(int v, int t, int f);
    int  run_max_flow(int s, int t);

    FenwickTree fenwick_row_;
    FenwickTree fenwick_col_;
    SegTree     seg_density_;

    struct Constraint { int loc; int time; };
    using ConstraintTable = std::unordered_map<int, int>;

    TimeBudgetManager timer_;

    const std::vector<int>& get_dist_map(int goal);
    const std::vector<int>& get_turn_dist_map(int goal);
    int h_bfs(int loc, int goal);
    int h_turn(int loc, int orient, int goal);

    struct Move { int loc; int orient; Action action; };
    std::vector<Move> get_neighbors(int loc, int orient) const;
    bool pibt(int a, int parent);
    void build_occupied();
    void compute_priorities(const std::vector<bool>& use_gg);

    void run_pibt_with_gg(std::vector<Action>& actions);

    AgentPlan plan_agent_spacetimeastar(
        int agent, int horizon,
        const ConstraintTable& ct,
        double time_budget_ms);

    std::vector<int> lns_destroy_random(int k);
    std::vector<int> lns_destroy_crowded(int k);
    std::vector<int> lns_destroy_guidance(int k);

    void lns_repair_parallel(const std::vector<int>& neighbourhood,
                             ConstraintTable& ct,
                             int horizon);

    int evaluate_solution() const;

    void build_mst();
    int  lca_query(int u, int v);
    int  dist_via_mst(int u, int v);

    void build_scc();

    void update_guidance_graph_online();
    float gg_score(int loc, int dir, int agent) const;

    void update_fenwick_density();
    int  query_row_density(int r1, int r2) const;
    int  query_col_density(int c1, int c2) const;
    int  query_rect_density(int r, int c, int radius) const;

    void adapt_horizon();

    static constexpr int DR[4] = {0,  1,  0, -1};
    static constexpr int DC[4] = {1,  0, -1,  0};
    int forward_loc(int loc, int orient) const;
    bool in_bounds(int r, int c) const { return r>=0&&r<rows_&&c>=0&&c<cols_; }

    std::mt19937 rng_;

    int agent_goal(int a) const;
    static int ct_key(int t, int loc, int size) { return t * size + loc; }

    std::vector<int> mst_dsu_;
    int dsu_find(int x);
    void dsu_union(int x, int y);

    bool is_crowded_near(int loc, int radius) const;
    int  count_neighbors_within(int loc, int radius) const;
};

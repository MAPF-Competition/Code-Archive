// Offline study + unit test: do the four path-objective SHAPES predict TRUE
// throughput (completion_count), and do we GENERATE diverse candidates?
//
// This answers the two NMS-engine prerequisite questions the architecture
// survey (project_objective_pathgen_survey) surfaced, with ZERO framework and
// ZERO remote:
//   (1) "can we SELECT clearly-better paths" -> Spearman rank-correlation of
//       each objective shape against the true completion_count, over a set of
//       candidate joint plans on a frozen, congested scenario.
//   (2) "do we GENERATE more diverse paths" -> a pairwise-Hamming /
//       distinct-final-position diversity metric over the candidate set.
//
// Framework-free on purpose (like restart_racing.h): a test-side BFS cost-to-go
// and a tiny seeded priority-PIBT rollout stand in for the framework planner,
// so every objective + the true completion are computed on a COMMON candidate
// (per-agent window paths). The FOUR objective SHAPES (each cited to its HEAD
// source) are:
//   O5 block_score          Sum_i (h0-h1) + 1000*[reached]   restart_racing.h:256 (CALLED, pinned)
//   O6 weighted_progress     Sum_i power_i*(h0-h1)            epibt_core.h:305  (formula restated)
//   O8 sum_of_loss           Sum_i Sum_t h(path_i[t])         winner_lns.h:388  (formula restated)
//   Ws window_score          Sum_i (h1 - 1e-3*depth_i + 1e-6*g_i)  lacam_search.h:336 (formula restated)
// TRUE throughput proxy: completion_count = # agents reaching their goal within
// the window (a completing agent is the one that frees a robot for its next
// task -- the queued-next-task fixture is modelled by next_goal, used only to
// confirm completion is a robot-freeing event, per the critique).
//
// Per session ground truth (block_score / sum-of-cost != throughput, CAUSAL),
// we EXPECT the distance-shaped proxies to correlate WEAKLY and the goal/
// depth-rewarding shapes to correlate more -- but the test asserts only the
// machinery (diversity arithmetic, block_score pin, finite Spearman); the
// correlation VALUES are the empirical finding it prints.
//
// Build (standalone, no framework / no boost):
//   g++ -std=c++17 -O2 -I src tests/objective_correlation_test.cpp -o /tmp/objcorr && /tmp/objcorr
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <numeric>
#include <queue>
#include <random>
#include <set>
#include <vector>

#include "../src/dp_fork/op_objective.h"
#include "../src/dp_fork/restart_racing.h"  // O5 block_score (pinned)

namespace Obj = DPFork::OpObjective;
namespace RR = DPFork::Restarts;

// ----------------------------------------------------------------------------
// Frozen scenario: a small grid with a central chokepoint so that PRIORITY
// order decides who passes -> completion_count VARIES across candidates (the
// variance a correlation study needs).
// ----------------------------------------------------------------------------
struct Grid {
    int W = 0, H = 0;
    std::vector<unsigned char> blocked;  // 1 = obstacle
    bool free(int x, int y) const {
        return x >= 0 && x < W && y >= 0 && y < H &&
               !blocked[static_cast<std::size_t>(y) * W + x];
    }
    int id(int x, int y) const { return y * W + x; }
};

// 4-neighbour BFS cost-to-go to `goal`. Unreachable -> large finite sentinel.
static std::vector<int> bfs_h(const Grid& g, int goal) {
    const int kInf = 1 << 20;
    std::vector<int> dist(static_cast<std::size_t>(g.W) * g.H, kInf);
    std::queue<int> q;
    dist[goal] = 0;
    q.push(goal);
    const int dx[4] = {1, -1, 0, 0}, dy[4] = {0, 0, 1, -1};
    while (!q.empty()) {
        const int c = q.front();
        q.pop();
        const int cx = c % g.W, cy = c / g.W;
        for (int d = 0; d < 4; d++) {
            const int nx = cx + dx[d], ny = cy + dy[d];
            if (!g.free(nx, ny)) continue;
            const int nc = g.id(nx, ny);
            if (dist[nc] > dist[c] + 1) {
                dist[nc] = dist[c] + 1;
                q.push(nc);
            }
        }
    }
    return dist;
}

struct Agent {
    int start;
    int goal;
    int next_goal;  // mock task-queue head (critique: completion frees a robot)
};

struct Scenario {
    Grid grid;
    std::vector<Agent> agents;
    std::vector<std::vector<int>> h;  // h[agent] = bfs_h to agents[a].goal
    int window = 0;
};

static void finalize(Scenario& s) {
    for (const auto& a : s.agents) s.h.push_back(bfs_h(s.grid, a.goal));
}
static void add_agent(Scenario& s, int sx, int sy, int gx, int gy) {
    s.agents.push_back({s.grid.id(sx, sy), s.grid.id(gx, gy), s.grid.id(sx, sy)});
}

// SCENARIO 1 -- single-DOOR funnel (SPT structure): 6 agents in a left room
// pass through ONE door cell (one per step) to goals at VARYING distances in a
// right room. Priority decides door order; with a tight window an agent
// completes iff door-exit-step + remaining-distance <= window -> completion
// VARIES with priority, and cost-min need NOT equal completion.
static Scenario make_door_funnel() {
    Scenario s;
    Grid& g = s.grid;
    g.W = 11; g.H = 5;
    g.blocked.assign(static_cast<std::size_t>(g.W) * g.H, 0);
    for (int y = 0; y < g.H; y++)
        if (y != 2) g.blocked[g.id(4, y)] = 1;  // wall col 4 except door (4,2)
    add_agent(s, 0, 0, 5, 2);
    add_agent(s, 0, 1, 7, 2);
    add_agent(s, 0, 2, 6, 2);
    add_agent(s, 0, 3, 9, 2);
    add_agent(s, 0, 4, 8, 2);
    add_agent(s, 1, 2, 10, 2);
    s.window = 13;
    finalize(s);
    return s;
}

// SCENARIO 2 -- crossing streams with VARYING distances (open grid): 3 right-
// movers and 3 down-movers whose straight paths cross on the diagonal at the
// same step; the loser of each crossing waits a step, and with a tight window
// the FAR-goal losers miss -> completion varies with who-wins-the-crossing
// (priority) interacting with distance. A different congestion TYPE than S1.
static Scenario make_crossing_varying() {
    Scenario s;
    Grid& g = s.grid;
    g.W = 8; g.H = 8;
    g.blocked.assign(static_cast<std::size_t>(g.W) * g.H, 0);  // open
    // Each diagonal crossing (r,r) pits a LONG right-mover (dist 7, needs every
    // step) against a SHORT down-mover (completes even after waiting). window=7:
    // the long mover completes iff it WINS its crossing, else misses -> a long
    // mover loses one completion whenever priority favours the short crosser.
    add_agent(s, 0, 1, 7, 1);  // R row1, dist 7 (long)
    add_agent(s, 0, 3, 7, 3);  // R row3, dist 7 (long)
    add_agent(s, 0, 5, 7, 5);  // R row5, dist 7 (long)
    add_agent(s, 1, 0, 1, 2);  // D col1 -> (1,1) crossing, dist 2 (short)
    add_agent(s, 3, 0, 3, 3);  // D col3 -> (3,3) crossing, dist 3 (short)
    add_agent(s, 5, 0, 5, 5);  // D col5 -> (5,5) crossing, dist 5 (short)
    s.window = 7;
    finalize(s);
    return s;
}

// SCENARIO 3 -- 4-way JUNCTION (plus-corridor): agents on the left and top arms
// must all pass through the single centre cell (4,4) to reach goals on the far
// arms; heavy 1/step contention + varying arm distances -> the order through
// the junction (priority) sets how many clear within the window. A third
// congestion TYPE (mutual cross-traffic bottleneck, not a one-sided door).
static Scenario make_junction() {
    Scenario s;
    Grid& g = s.grid;
    g.W = 9; g.H = 9;
    g.blocked.assign(static_cast<std::size_t>(g.W) * g.H, 1);
    for (int i = 0; i < 9; i++) { g.blocked[g.id(4, i)] = 0; g.blocked[g.id(i, 4)] = 0; }
    add_agent(s, 0, 4, 7, 4);  // left arm -> right, dist 7
    add_agent(s, 1, 4, 8, 4);  // left arm -> right, dist 7
    add_agent(s, 2, 4, 6, 4);  // left arm -> right, dist 4
    add_agent(s, 4, 0, 4, 7);  // top arm  -> down,  dist 7
    add_agent(s, 4, 1, 4, 8);  // top arm  -> down,  dist 7
    add_agent(s, 4, 2, 4, 6);  // top arm  -> down,  dist 4
    s.window = 12;
    finalize(s);
    return s;
}

static std::vector<std::pair<const char*, Scenario>> make_scenarios() {
    return {{"door_funnel", make_door_funnel()},
            {"crossing_varying", make_crossing_varying()},
            {"junction", make_junction()}};
}

// ----------------------------------------------------------------------------
// Candidate = per-agent path of length window+1 (path[0] = start). Generated by
// a tiny priority-PIBT rollout: in priority order each agent steps to the free
// neighbour minimising its cost-to-go (vertex-collision aware; wait if blocked).
// Different priority orders (jittered via restart_racing.h) -> diverse, quality-
// varying candidates -- the same generator the survey named as the one that
// yields non-identical candidates.
// ----------------------------------------------------------------------------
struct Candidate {
    std::vector<std::vector<int>> path;  // path[agent][t]
};

static Candidate rollout(const Scenario& s, const std::vector<int>& prio_order) {
    const Grid& g = s.grid;
    const int N = static_cast<int>(s.agents.size());
    Candidate c;
    c.path.assign(N, std::vector<int>(s.window + 1));
    std::vector<int> cur(N);
    for (int i = 0; i < N; i++) c.path[i][0] = cur[i] = s.agents[i].start;
    const int dx[4] = {1, -1, 0, 0}, dy[4] = {0, 0, 1, -1};
    for (int t = 1; t <= s.window; t++) {
        // PIBT-lite, priority order: each agent claims the free h-reducing
        // neighbour with the lowest cost-to-go, else WAITS. Vertex collisions
        // (one agent per next-cell) AND edge swaps (no two agents exchange
        // cells) are forbidden -- so a contested cell forces the lower-priority
        // agent to wait, and who-waits is decided by priority.
        std::vector<int> nxt(N, -1);
        std::set<int> dest;  // next-cells already reserved this step
        for (int i : prio_order) {
            const int cx = cur[i] % g.W, cy = cur[i] / g.W;
            int best = cur[i], best_h = s.h[i][cur[i]];  // fallback: wait
            for (int d = 0; d < 4; d++) {
                const int nx = cx + dx[d], ny = cy + dy[d];
                if (!g.free(nx, ny)) continue;
                const int nc = g.id(nx, ny);
                if (s.h[i][nc] >= best_h) continue;        // only h-reducing
                if (dest.count(nc)) continue;              // vertex collision
                bool swap = false;                          // edge collision
                for (int j = 0; j < N; j++)
                    if (nxt[j] != -1 && cur[j] == nc && nxt[j] == cur[i]) { swap = true; break; }
                if (swap) continue;
                best_h = s.h[i][nc];
                best = nc;
            }
            nxt[i] = best;
            dest.insert(best);  // reserve (a waiting agent reserves its own cell)
        }
        for (int i = 0; i < N; i++) c.path[i][t] = cur[i] = nxt[i];
    }
    return c;
}

// ----------------------------------------------------------------------------
// The FOUR objective shapes + the TRUE completion, all on a Candidate.
// ----------------------------------------------------------------------------
static int h_at(const Scenario& s, int agent, int cell) {
    return (cell == s.agents[agent].goal) ? 0 : s.h[agent][cell];
}

// TRUE throughput proxy: # agents that reach their goal within the window.
static int completion_count(const Scenario& s, const Candidate& c) {
    int done = 0;
    for (std::size_t i = 0; i < s.agents.size(); i++) {
        for (int t = 0; t <= s.window; t++)
            if (c.path[i][t] == s.agents[i].goal) { done++; break; }
    }
    return done;
}

// O5 block_score (restart_racing.h:256) -- CALLED, not restated.
static long long obj_block(const Scenario& s, const Candidate& c) {
    const int N = static_cast<int>(s.agents.size());
    std::vector<int> h0(N), h1(N);
    std::vector<unsigned char> reached(N);
    for (int i = 0; i < N; i++) {
        h0[i] = h_at(s, i, c.path[i][0]);
        h1[i] = h_at(s, i, c.path[i][s.window]);
        reached[i] = 0;
        for (int t = 0; t <= s.window; t++)
            if (c.path[i][t] == s.agents[i].goal) { reached[i] = 1; break; }
    }
    return RR::block_score(h0, h1, reached);
}

// block_score DECOMPOSED: the +1000 goal-completion term ALONE, and the
// distance-progress term Sum(h0-h1) ALONE. Probes WHICH half of the selection
// objective carries the throughput signal and which adds noise.
static long long obj_block_goal(const Scenario& s, const Candidate& c) {
    long long g = 0;
    for (std::size_t i = 0; i < s.agents.size(); i++)
        for (int t = 0; t <= s.window; t++)
            if (c.path[i][t] == s.agents[i].goal) { g += RR::kGoalBonus; break; }
    return g;
}
static long long obj_block_dist(const Scenario& s, const Candidate& c) {
    long long d = 0;
    for (std::size_t i = 0; i < s.agents.size(); i++)
        d += h_at(s, static_cast<int>(i), c.path[i][0]) -
             h_at(s, static_cast<int>(i), c.path[i][s.window]);
    return d;
}

// O6 weighted_progress_score (epibt_core.h:305): Sum_i power_i*(h0-h1),
// power_i = N - priority_rank. Here power by start-distance rank (farther =
// higher power), matching "high-contention agents weigh more".
static long long obj_progress(const Scenario& s, const Candidate& c) {
    const int N = static_cast<int>(s.agents.size());
    std::vector<int> order(N);
    for (int i = 0; i < N; i++) order[i] = i;
    std::sort(order.begin(), order.end(),
              [&](int a, int b) { return s.h[a][s.agents[a].start] >
                                         s.h[b][s.agents[b].start]; });
    std::vector<int> power(N);
    for (int r = 0; r < N; r++) power[order[r]] = N - r;
    long long sc = 0;
    for (int i = 0; i < N; i++)
        sc += static_cast<long long>(power[i]) *
              (h_at(s, i, c.path[i][0]) - h_at(s, i, c.path[i][s.window]));
    return sc;
}

// O8 WLNS sum_of_loss (winner_lns.h:388): Sum_i Sum_{t=1..W} h(path[t]).
// LOWER is better (cost). 0 at goal rewards early arrival.
static long long obj_sumloss(const Scenario& s, const Candidate& c) {
    long long sc = 0;
    for (std::size_t i = 0; i < s.agents.size(); i++)
        for (int t = 1; t <= s.window; t++)
            sc += h_at(s, static_cast<int>(i), c.path[i][t]);
    return sc;
}

// Ws window_score (lacam_search.h:336): h - 1e-3*depth + 1e-6*g, aggregated.
// depth = committed steps actually advanced (the depth-REWARD ~ real progress
// the critique flagged); g = path length cost. LOWER is better.
static double obj_window(const Scenario& s, const Candidate& c) {
    double sc = 0.0;
    for (std::size_t i = 0; i < s.agents.size(); i++) {
        const int a = static_cast<int>(i);
        int depth = 0, g = 0;
        for (int t = 1; t <= s.window; t++) {
            if (c.path[i][t] != c.path[i][t - 1]) { depth++; g++; }
        }
        sc += static_cast<double>(h_at(s, a, c.path[i][s.window])) -
              1e-3 * depth + 1e-6 * g;
    }
    return sc;
}

// Cmb combined power*progress + goal bonus = the NMS shape that FUSES O6's
// power weighting (epibt_core.h) with O5's +1000 goal-completion term
// (restart_racing.h): Sum_i power_i*(h0-h1) + 1000*[reached]. Tests whether
// power-weighting ADDS over the plain goal-bonus shape. HIGHER is better.
static long long obj_combined(const Scenario& s, const Candidate& c) {
    const int N = static_cast<int>(s.agents.size());
    std::vector<int> order(N);
    for (int i = 0; i < N; i++) order[i] = i;
    std::sort(order.begin(), order.end(),
              [&](int a, int b) { return s.h[a][s.agents[a].start] >
                                         s.h[b][s.agents[b].start]; });
    std::vector<int> power(N);
    for (int r = 0; r < N; r++) power[order[r]] = N - r;
    long long sc = 0;
    for (int i = 0; i < N; i++) {
        sc += static_cast<long long>(power[i]) *
              (h_at(s, i, c.path[i][0]) - h_at(s, i, c.path[i][s.window]));
        for (int t = 0; t <= s.window; t++)
            if (c.path[i][t] == s.agents[i].goal) { sc += RR::kGoalBonus; break; }
    }
    return sc;
}

// ----------------------------------------------------------------------------
// Diversity metric: mean pairwise Hamming over per-agent action sequences +
// count of distinct final-position tuples. The missing instrument.
// ----------------------------------------------------------------------------
static long long pair_hamming(const Candidate& a, const Candidate& b) {
    long long d = 0;
    for (std::size_t i = 0; i < a.path.size(); i++)
        for (std::size_t t = 0; t < a.path[i].size(); t++)
            if (a.path[i][t] != b.path[i][t]) d++;
    return d;
}
static double mean_pairwise_hamming(const std::vector<Candidate>& cs) {
    if (cs.size() < 2) return 0.0;
    long long sum = 0;
    long long pairs = 0;
    for (std::size_t i = 0; i < cs.size(); i++)
        for (std::size_t j = i + 1; j < cs.size(); j++) {
            sum += pair_hamming(cs[i], cs[j]);
            pairs++;
        }
    return static_cast<double>(sum) / static_cast<double>(pairs);
}
static int distinct_final_positions(const Scenario& s,
                                    const std::vector<Candidate>& cs) {
    std::set<std::vector<int>> uniq;
    for (const auto& c : cs) {
        std::vector<int> fp(s.agents.size());
        for (std::size_t i = 0; i < s.agents.size(); i++) fp[i] = c.path[i][s.window];
        uniq.insert(fp);
    }
    return static_cast<int>(uniq.size());
}

// ----------------------------------------------------------------------------
// Spearman rank correlation. `lower_is_better` flips an objective so a positive
// rho always means "better objective value -> more completions".
// ----------------------------------------------------------------------------
static std::vector<double> ranks(const std::vector<double>& v) {
    const std::size_t n = v.size();
    std::vector<std::size_t> idx(n);
    for (std::size_t i = 0; i < n; i++) idx[i] = i;
    std::sort(idx.begin(), idx.end(),
              [&](std::size_t a, std::size_t b) { return v[a] < v[b]; });
    std::vector<double> r(n);
    for (std::size_t k = 0; k < n;) {  // average ranks for ties
        std::size_t j = k;
        while (j < n && v[idx[j]] == v[idx[k]]) j++;
        const double avg = (static_cast<double>(k) + static_cast<double>(j - 1)) / 2.0 + 1.0;
        for (std::size_t m = k; m < j; m++) r[idx[m]] = avg;
        k = j;
    }
    return r;
}
static double pearson(const std::vector<double>& x, const std::vector<double>& y) {
    const std::size_t n = x.size();
    double mx = 0, my = 0;
    for (std::size_t i = 0; i < n; i++) { mx += x[i]; my += y[i]; }
    mx /= n; my /= n;
    double sxy = 0, sxx = 0, syy = 0;
    for (std::size_t i = 0; i < n; i++) {
        const double dx = x[i] - mx, dy = y[i] - my;
        sxy += dx * dy; sxx += dx * dx; syy += dy * dy;
    }
    if (sxx <= 0 || syy <= 0) return 0.0;
    return sxy / std::sqrt(sxx * syy);
}
static double spearman(const std::vector<double>& obj,
                       const std::vector<double>& completion,
                       bool lower_is_better) {
    std::vector<double> o = obj;
    if (lower_is_better) for (double& v : o) v = -v;
    return pearson(ranks(o), ranks(completion));
}

// ----------------------------------------------------------------------------
// UNIT TESTS (pin the arithmetic) + the STUDY (print correlations).
// ----------------------------------------------------------------------------
static void test_diversity_metric() {
    Scenario s = make_door_funnel();
    Candidate a = rollout(s, {0, 1, 2, 3, 4, 5});
    // identical set -> 0 diversity
    std::vector<Candidate> same{a, a, a};
    assert(mean_pairwise_hamming(same) == 0.0);
    assert(distinct_final_positions(s, same) == 1);
    // two hand-different blocks -> exact Hamming
    Candidate b = a;
    b.path[0][1] = b.path[0][0];  // flip one cell
    assert(pair_hamming(a, b) == 1);
    std::vector<Candidate> two{a, b};
    assert(mean_pairwise_hamming(two) == 1.0);
}

static void test_block_score_pin() {
    // block_score is Sum(h0-h1)+1000*reached; pin via a trivial vector.
    std::vector<int> h0{5, 3}, h1{0, 3};
    std::vector<unsigned char> reached{1, 0};
    assert(RR::block_score(h0, h1, reached) == (5 - 0) + 1000 + (3 - 3));
}

static void test_throughput_objective_pin() {
    const long long one_current =
        Obj::throughput_aligned_score(1, 0, 0);
    const long long max_secondary_without_current =
        Obj::throughput_aligned_score(0, 999999,
                                      Obj::kDistanceTieBreakClamp);
    assert(one_current > max_secondary_without_current);

    const long long with_future =
        Obj::throughput_aligned_score(1, 1,
                                      -Obj::kDistanceTieBreakClamp);
    const long long distance_only_tie =
        Obj::throughput_aligned_score(1, 0,
                                      Obj::kDistanceTieBreakClamp);
    assert(with_future > distance_only_tie);
    assert(Obj::clamp_distance_progress(Obj::kDistanceTieBreakClamp + 1) ==
           Obj::kDistanceTieBreakClamp);
    assert(Obj::clamp_distance_progress(-Obj::kDistanceTieBreakClamp - 1) ==
           -Obj::kDistanceTieBreakClamp);
}

// THE K-SATURATION PROBE -- the user's question: why does best-of-K stop
// helping as K grows even though candidates get MORE diverse? For each K, the
// best-of-K candidate BY block_score is picked; its TRUE completion is compared
// to the ORACLE best-of-K completion. REGRET = oracle - selected. If regret
// GROWS with K, block_score is a NOISY proxy and maximising it over more
// candidates increasingly picks proxy-OUTLIERS, not the throughput-best -- the
// optimizer's curse, which is exactly "more candidates, no more throughput".
// Averaged over random K-subsets of the pool for a stable estimate.
static void k_saturation(const char* name, const std::vector<double>& block,
                         const std::vector<double>& comp) {
    const int N = static_cast<int>(block.size());
    std::mt19937 rng(20260626u);
    const int Ks[] = {2, 4, 8, 16, 32, 64, 128};
    std::printf("[KSAT] %s -- best-of-K BY block_score: selected / oracle / regret (1000 subsets)\n", name);
    for (int K : Ks) {
        if (K > N) break;
        double sum_sel = 0, sum_ora = 0;
        const int trials = 1000;
        std::vector<int> idx(N);
        for (int t = 0; t < trials; t++) {
            std::iota(idx.begin(), idx.end(), 0);
            std::shuffle(idx.begin(), idx.end(), rng);
            int argb = idx[0];
            double maxb = block[idx[0]], ora = comp[idx[0]];
            for (int j = 1; j < K; j++) {
                const int i = idx[j];
                if (block[i] > maxb) { maxb = block[i]; argb = i; }
                if (comp[i] > ora) ora = comp[i];
            }
            sum_sel += comp[argb];
            sum_ora += ora;
        }
        std::printf("   K=%3d  selected=%.3f  oracle=%.3f  regret=%.3f\n",
                    K, sum_sel / trials, sum_ora / trials, (sum_ora - sum_sel) / trials);
    }
}

static void study(const char* name, const Scenario& s) {
    const int K = 256;  // larger pool so the best-of-K saturation curve is visible
    std::vector<Candidate> cands;
    std::vector<double> comp, b, p, sl, w, cm, bg, bd;
    for (int k = 0; k < K; k++) {
        // jittered priority order via restart_racing.h's generator (the one
        // non-identical candidate generator the survey named). apply_perm only
        // re-orders WITHIN an integer class (floor(base)); put all agents in ONE
        // class (base=0) so the jitter fully permutes -> a wide candidate spread.
        std::vector<double> base(s.agents.size(), 0.0);
        std::vector<double> jit = RR::jittered_priorities(base, RR::seed_for(0, k));
        std::vector<int> order(base.size());
        for (std::size_t i = 0; i < order.size(); i++) order[i] = static_cast<int>(i);
        std::sort(order.begin(), order.end(),
                  [&](int x, int y) { return jit[x] < jit[y]; });
        Candidate c = rollout(s, order);
        cands.push_back(c);
        comp.push_back(completion_count(s, c));
        b.push_back(static_cast<double>(obj_block(s, c)));
        p.push_back(static_cast<double>(obj_progress(s, c)));
        sl.push_back(static_cast<double>(obj_sumloss(s, c)));
        w.push_back(obj_window(s, c));
        cm.push_back(static_cast<double>(obj_combined(s, c)));
        bg.push_back(static_cast<double>(obj_block_goal(s, c)));
        bd.push_back(static_cast<double>(obj_block_dist(s, c)));
    }
    const double ham = mean_pairwise_hamming(cands);
    const int dfp = distinct_final_positions(s, cands);
    double cmin = comp[0], cmax = comp[0];
    for (double v : comp) { cmin = std::min(cmin, v); cmax = std::max(cmax, v); }

    std::printf("[OBJCORR] scenario=%-16s K=%d completion[min=%.0f max=%.0f] diversity[hamming=%.1f distinct_final=%d]\n",
                name, K, cmin, cmax, ham, dfp);
    assert(ham > 0.0);  // the generator must produce DIVERSE candidates (always)
    if (cmax <= cmin) {  // honest: no completion variance -> correlation undefined
        std::printf("           (degenerate: completion constant -> correlation undefined, skipped)\n");
        return;
    }
    // block/progress/combined: higher better; sum_of_loss/window: lower better.
    const double rb = spearman(b, comp, false);
    const double rp = spearman(p, comp, false);
    const double rsl = spearman(sl, comp, true);
    const double rw = spearman(w, comp, true);
    const double rcm = spearman(cm, comp, false);
    std::printf("           rho(O5 block goal-bonus)=%+.3f  rho(Cmb power+goal NMS)=%+.3f\n", rb, rcm);
    std::printf("           rho(O6 power)=%+.3f  rho(O8 sum_of_loss cost)=%+.3f  rho(Ws window depth)=%+.3f\n",
                rp, rsl, rw);
    // DECOMPOSE block_score: which half predicts true completion, which is noise?
    const double rbg = spearman(bg, comp, false);
    const double rbd = spearman(bd, comp, false);
    std::printf("           block DECOMP: rho(+1000 goal-term)=%+.3f  rho(distance Sum(h0-h1) term)=%+.3f\n",
                rbg, rbd);
    // The K-saturation probe: does maximising block_score over MORE candidates
    // keep tracking the true best, or does regret grow (optimizer's curse)?
    k_saturation(name, b, comp);
    assert(std::isfinite(rb) && std::isfinite(rp) && std::isfinite(rsl) &&
           std::isfinite(rw) && std::isfinite(rcm) && std::isfinite(rbg) && std::isfinite(rbd));
}

// ----------------------------------------------------------------------------
// MULTI-WINDOW lifelong probe. The single-window study shows the SELECT is
// perfect (regret 0, completion rises with K). So if real-map throughput
// saturates in K, the cause must be MULTI-WINDOW: maximising THIS window's
// committed progress (block_score) does not compound to MORE cumulative tasks.
// Here we run a lifelong loop -- each window: generate K candidates, pick best
// by block_score, COMMIT the block, re-assign a fresh random goal to every
// agent that arrived -- and report cumulative completions vs K.
// ----------------------------------------------------------------------------
static int random_free_cell(const Grid& g, std::mt19937& rng) {
    std::uniform_int_distribution<int> dx(0, g.W - 1), dy(0, g.H - 1);
    for (int tries = 0; tries < 2000; tries++) {
        const int x = dx(rng), y = dy(rng);
        if (g.free(x, y)) return g.id(x, y);
    }
    return 0;
}
// A cheap MULTI-WINDOW selection objective: THIS window's block_score PLUS a
// 1-window greedy lookahead from the candidate's END config (how well the
// not-yet-arrived agents would progress NEXT window). It penalises a candidate
// that maximises this-window arrivals by stranding everyone else -- directly
// attacking the per-window myopia the multi-window probe exposed.
static long long two_window_score(const Scenario& s, const Candidate& c) {
    const long long base = obj_block(s, c);
    Scenario nxt = s;  // same goals; advance starts to the candidate's end config
    for (std::size_t i = 0; i < s.agents.size(); i++)
        nxt.agents[i].start = c.path[i][s.window];
    std::vector<int> order(s.agents.size());
    std::iota(order.begin(), order.end(), 0);
    Candidate c2 = rollout(nxt, order);  // greedy next window
    return base + obj_block(nxt, c2);
}

static int compounding_completion_count(const Scenario& s,
                                        const Candidate& c) {
    int done = 0;
    for (std::size_t i = 0; i < s.agents.size(); i++) {
        bool completed_now = false;
        for (int t = 0; t <= s.window; t++)
            if (c.path[i][t] == s.agents[i].goal) {
                completed_now = true;
                break;
            }
        if (completed_now) continue;
        const int endpoint = c.path[i][s.window];
        if (h_at(s, static_cast<int>(i), endpoint) <= s.window) done++;
    }
    return done;
}

static long long throughput_score(const Scenario& s, const Candidate& c) {
    return Obj::throughput_aligned_score(
        completion_count(s, c),
        compounding_completion_count(s, c),
        obj_block_dist(s, c));
}

// sel_mode: 0 = block_score (per-window baseline that saturates in K),
//           1 = distance-only (block_score minus the +1000 goal bonus),
//           2 = two_window_score (1-window lookahead -- the multi-window probe),
//           3 = throughput-aligned (completion primary, compounding secondary).
static int multi_window_sim(Scenario s, int K, int windows, std::uint32_t seed,
                            int sel_mode) {
    int total = 0;
    std::mt19937 rng(seed);
    for (int win = 0; win < windows; win++) {
        Candidate best;
        long long best_score = 0;
        bool have = false;
        for (int k = 0; k < K; k++) {
            std::vector<double> base(s.agents.size(), 0.0);
            std::vector<double> jit = RR::jittered_priorities(base, RR::seed_for(win, k));
            std::vector<int> order(base.size());
            std::iota(order.begin(), order.end(), 0);
            std::sort(order.begin(), order.end(),
                      [&](int x, int y) { return jit[x] < jit[y]; });
            Candidate c = rollout(s, order);
            long long sc;
            if (sel_mode == 1) sc = obj_block_dist(s, c);          // goal-bonus removed
            else if (sel_mode == 2) sc = two_window_score(s, c);   // 1-window lookahead
            else if (sel_mode == 3) sc = throughput_score(s, c);   // throughput-aligned
            else sc = obj_block(s, c);                             // per-window baseline
            if (!have || sc > best_score) { best_score = sc; best = c; have = true; }
        }
        for (std::size_t i = 0; i < s.agents.size(); i++) {
            bool arrived = false;
            for (int t = 0; t <= s.window; t++)
                if (best.path[i][t] == s.agents[i].goal) { arrived = true; break; }
            s.agents[i].start = best.path[i][s.window];  // commit the block
            if (arrived) { total++; s.agents[i].goal = random_free_cell(s.grid, rng); }
        }
        s.h.clear();
        for (const auto& a : s.agents) s.h.push_back(bfs_h(s.grid, a.goal));
    }
    return total;
}

int main() {
    test_diversity_metric();
    test_block_score_pin();
    test_throughput_objective_pin();
    for (const auto& ns : make_scenarios()) study(ns.first, ns.second);

    // MULTI-WINDOW: does best-of-K per-window selection raise CUMULATIVE
    // (lifelong) throughput as K grows, or saturate? And does a multi-window
    // objective (two-window lookahead) break the saturation? This is the
    // small unit-test-first probe for the REAL lever (a throughput-aligned obj).
    const char* sel_names[4] = {"block_score (per-window baseline)",
                                "distance-only (no goal bonus)",
                                "two-window lookahead (multi-window)",
                                "throughput-aligned completion"};
    // Machine-readable tags for scripts/opgen_corr.py (OP1 non-circular gate):
    // the compounding cumulative MARGIN over the block baseline is the gate,
    // since rho(throughput_aligned, realized) is circular by construction.
    const char* obj_short[4] = {"block", "distance", "twowin", "tput"};
    struct SimCase { const char* nm; Scenario (*mk)(); };
    const SimCase sims[] = {{"door_funnel", make_door_funnel},
                            {"junction", make_junction}};
    for (const auto& sim : sims) {
        std::printf("[MULTIWIN] %s -- cumulative over 60 windows (4-seed avg) by selection objective:\n", sim.nm);
        for (int mode = 0; mode < 4; mode++) {
            std::printf("   --- %s ---\n", sel_names[mode]);
            for (int K : {1, 8, 32}) {
                double tot = 0;
                const int seeds = 4;
                for (int sd = 0; sd < seeds; sd++)
                    tot += multi_window_sim(sim.mk(), K, 60, 100u + sd, mode);
                std::printf("      K=%2d  cumulative=%.1f\n", K, tot / seeds);
                std::printf("[OPGEN_MW] scenario=%s obj=%s K=%d cumulative=%.3f\n",
                            sim.nm, obj_short[mode], K, tot / seeds);
            }
        }
        for (int K : {8, 32}) {
            double baseline = 0;
            double throughput = 0;
            const int seeds = 4;
            for (int sd = 0; sd < seeds; sd++) {
                baseline += multi_window_sim(sim.mk(), K, 60, 100u + sd, 0);
                throughput += multi_window_sim(sim.mk(), K, 60, 100u + sd, 3);
            }
            std::printf("[OPGEN_MW_GATE] scenario=%s K=%d baseline=%.3f "
                        "compounding=%.3f margin=%.3f\n",
                        sim.nm, K, baseline / seeds, throughput / seeds,
                        (throughput - baseline) / seeds);
            assert(throughput >= baseline);
        }
    }
    std::printf("objective_correlation_test: PASS\n");
    return 0;
}

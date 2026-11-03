#include "warehouse/scheduler.hpp"
#include "scheduler.h"

#include <chrono>
#include <vector>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <climits>
#include <algorithm>
#include <tuple>
#include <utility>

namespace warehouse {
namespace {

using Clock = std::chrono::steady_clock;

static std::vector<unsigned char> g_incore;
static long                       g_core_free = 0;
static bool                       g_geom_ready = false;

static double cpu_scale() {
    static double cached = -1.0;
    if (cached < 0.0) {
        const char* ev = std::getenv("LORR_CPU_SCALE");
        double v = 1.0;
        if (ev) { double p = std::atof(ev); if (p > 0.0 && p <= 10.0) v = p; }
        cached = v;
    }
    return cached;
}
static int scale_time(int ms) {
    long scaled = (long)((double)ms * cpu_scale());
    if (scaled < 1) scaled = 1;
    if (scaled > 1000000) scaled = 1000000;
    return (int)scaled;
}
static bool cp_enabled() {
    static int cached = -1;
    if (cached < 0) { const char* ev = std::getenv("WAREHOUSE_CPGREEDY");
                      cached = (ev && std::strcmp(ev, "0") == 0) ? 0 : 1; }
    return cached != 0;
}
static bool cp_seed_enabled() {
    static int cached = -1;
    if (cached < 0) { const char* ev = std::getenv("WAREHOUSE_CP_SEED");
                      cached = (ev && std::strcmp(ev, "0") == 0) ? 0 : 1; }
    return cached != 0;
}
static double cp_alpha() {
    static double cached = -2.0;
    if (cached < -1.0) {
        const char* ev = std::getenv("WAREHOUSE_CP_ALPHA");
        double v = 3.0;
        if (ev) { double p = std::atof(ev); if (p >= 0.0 && p <= 1e6) v = p; }
        cached = v;
    }
    return cached;
}
static int cp_radius() {
    static int cached = -1;
    if (cached < 0) {
        const char* ev = std::getenv("WAREHOUSE_CP_RADIUS");
        int v = 2;
        if (ev) { int p = std::atoi(ev); if (p >= 0 && p <= 5) v = p; }
        cached = v;
    }
    return cached;
}
static bool cag_enabled() {

    static int cached = -1;
    if (cached < 0) { const char* ev = std::getenv("WAREHOUSE_CAG");
                      cached = ((ev && std::strcmp(ev, "0") == 0) || std::getenv("WAREHOUSE_CAG_OFF")) ? 0 : 1; }
    return cached != 0;
}
static bool ggo_enabled() {

    static int cached = -1;
    if (cached < 0) { const char* ev = std::getenv("WAREHOUSE_GGO");
                      cached = ((ev && std::strcmp(ev, "0") == 0) || std::getenv("WAREHOUSE_GGO_OFF")) ? 0 : 1; }
    return cached != 0;
}

static bool match_enabled() {
    static int cached = -1;
    if (cached < 0) { const char* ev = std::getenv("WAREHOUSE_MATCH");
                      cached = (ev && std::strcmp(ev, "0") == 0) ? 0 : 1; }
    return cached != 0;
}

static int sched_fast_mode() {
    static int cached = -2;
    if (cached == -2) {
        const char* ev = std::getenv("WAREHOUSE_SCHED_FAST");
        if (std::getenv("WAREHOUSE_SCHED_FAST_OFF")) cached = 0;
        else if (!ev)                                cached = -1;
        else                                         cached = (std::strcmp(ev, "0") == 0) ? 0 : 1;
    }
    return cached;
}

static bool g_use_bfs = false;
static inline int sched_h(SharedEnvironment* env, int a, int b) {
    const int mode = sched_fast_mode();
    bool bfs;
    if (mode == 0)       bfs = true;
    else if (mode == 1)  bfs = false;
    else                 bfs = g_use_bfs;
    if (!bfs) {
        const int ac = a % env->cols, ar = a / env->cols, bc = b % env->cols, br = b / env->cols;
        return std::abs(ar - br) + std::abs(ac - bc);
    }
    return DefaultPlanner::get_h(env, a, b);
}

static double ggo_w(const char* key, double def) {
    const char* ev = std::getenv(key);
    if (!ev) return def;
    const double v = std::atof(ev);
    return (v >= 0.0 && v <= 1e6) ? v : def;
}

static std::vector<unsigned char> g_permit;
static int                        g_K = 0;

static long g_aisle_free = 0;

static std::vector<int> g_sched_aisle_dir;
static std::vector<int> g_aisle_rank_of_col;
static std::vector<int> g_aisle_len_col;

static void cag_init_geometry(SharedEnvironment* env) {
    if (g_geom_ready) return;
    const int rows = env->rows, cols = env->cols;
    g_incore.assign((size_t)rows * cols, 0);
    g_core_free = 0;
    g_aisle_free = 0;

    auto wall = [&](int r, int c) -> bool {
        return r >= 0 && c >= 0 && r < rows && c < cols && env->map[(size_t)r * cols + c] != 0;
    };
    for (int r = 0; r < rows; ++r)
        for (int c = 0; c < cols; ++c) {
            const size_t id = (size_t)r * cols + c;
            if (env->map[id] != 0) continue;
            const bool aisle = wall(r, c - 1) && wall(r, c + 1);
            const bool pinched = wall(r - 1, c) || wall(r + 1, c) || aisle;
            if (pinched) { g_incore[id] = 1; ++g_core_free; }
            if (aisle) ++g_aisle_free;
        }

    double base = 1.40, slope = 0.0;
    const char* eb = std::getenv("WAREHOUSE_RHO_BASE");  if (eb) { double v = std::atof(eb); if (v > 0.0) base = v; }
    const char* es = std::getenv("WAREHOUSE_RHO_SLOPE"); if (es) { double v = std::atof(es); if (v >= -1.0 && v <= 2.0) slope = v; }
    double rho = base - slope * (double)(std::max(3, env->max_counter) - 3);
    if (rho < 0.30) rho = 0.30;
    const char* er = std::getenv("WAREHOUSE_CAG_RHO");
    if (er) { double v = std::atof(er); if (v > 0.0 && v < 2.0) rho = v; }
    g_K = (int)std::llround(rho * (double)g_aisle_free);
    const char* ek = std::getenv("WAREHOUSE_CAG_KFRAC");
    if (ek) { double v = std::atof(ek);
              if (v > 0.0 && v <= 2.0) g_K = (int)std::llround(v * (double)env->num_of_agents); }
    const char* ka = std::getenv("WAREHOUSE_CAG_KABS");
    if (ka) { int v = std::atoi(ka); if (v > 0) g_K = v; }
    if (g_K < 1) g_K = 1;

    if (ggo_enabled()) {
        g_sched_aisle_dir.assign((size_t)rows * cols, -1);
        g_aisle_len_col.assign(cols, 0);
        std::vector<int> aisle_cols;
        for (int c = 1; c + 1 < cols; ++c) {
            int len = 0;
            for (int r = 0; r < rows; ++r) {
                const size_t id = (size_t)r * cols + c;
                if (env->map[id] == 0 && wall(r, c - 1) && wall(r, c + 1)) ++len;
            }
            g_aisle_len_col[c] = len;
            if (len > 0) aisle_cols.push_back(c);
        }
        for (size_t k = 0; k < aisle_cols.size(); ++k) {
            const int c = aisle_cols[k];
            const int dir = (k % 2 == 0) ? 3 : 1;
            for (int r = 0; r < rows; ++r) {
                const size_t id = (size_t)r * cols + c;
                if (env->map[id] == 0 && wall(r, c - 1) && wall(r, c + 1)) g_sched_aisle_dir[id] = dir;
            }
        }
        g_aisle_rank_of_col.assign(cols, -1);
        for (int c = 0; c < cols && !aisle_cols.empty(); ++c) {
            int best = 0, bestd = INT_MAX;
            for (size_t k = 0; k < aisle_cols.size(); ++k) {
                int dd = aisle_cols[k] - c; if (dd < 0) dd = -dd;
                if (dd < bestd) { bestd = dd; best = (int)k; }
            }
            g_aisle_rank_of_col[c] = best;
        }
    }

    g_geom_ready = true;
    if (std::getenv("WAREHOUSE_CAG_DEBUG"))
        std::fprintf(stderr, "[CAG] core_free=%ld aisle_free=%ld K=%d (rho=%.2f) N=%d\n",
                     g_core_free, g_aisle_free, g_K, rho, env->num_of_agents);
}

static inline bool in_core(int loc) {
    return loc >= 0 && loc < (int)g_incore.size() && g_incore[loc] != 0;
}

static int cag_update_permits(SharedEnvironment* env) {
    const int N = env->num_of_agents;
    if ((int)g_permit.size() != N) g_permit.assign(N, 0);
    int n_permit = 0;
    for (int a = 0; a < N; ++a) {
        const int tid = (a < (int)env->curr_task_schedule.size()) ? env->curr_task_schedule[a] : -1;
        const int loc = (a < (int)env->curr_states.size()) ? env->curr_states[a].location : -1;
        if (tid != -1) g_permit[a] = 1;
        else if (!in_core(loc)) g_permit[a] = 0;

        if (g_permit[a]) ++n_permit;
    }
    return n_permit;
}

static inline void splat(const SharedEnvironment* env, std::vector<float>& demand,
                         int center, double w, int R) {
    if (center < 0) return;
    const int cols = env->cols, rows = env->rows;
    const int r0 = center / cols, c0 = center % cols;
    const double denom = (double)(R + 1);
    for (int dr = -R; dr <= R; ++dr) {
        const int rr = r0 + dr;
        if (rr < 0 || rr >= rows) continue;
        const int adr = (dr < 0 ? -dr : dr);
        const int rem = R - adr;
        const int base = rr * cols;
        for (int dc = -rem; dc <= rem; ++dc) {
            const int cc = c0 + dc;
            if (cc < 0 || cc >= cols) continue;
            const int d = adr + (dc < 0 ? -dc : dc);
            demand[(size_t)(base + cc)] += (float)(w * (double)(R + 1 - d) / denom);
        }
    }
}

}

void schedule_initialize(int time_limit_ms, SharedEnvironment* env) {
    DefaultPlanner::schedule_initialize(time_limit_ms, env);
}

void schedule_plan(int time_limit_ms, std::vector<int>& proposed_schedule, SharedEnvironment* env) {
    if (!cp_enabled() || env == nullptr) {
        DefaultPlanner::schedule_plan(time_limit_ms, proposed_schedule, env);
        return;
    }

    const auto t_start = Clock::now();
    const int tl = scale_time(time_limit_ms);
    int margin = tl / 16; if (margin < 3) margin = 3;
    int eff = tl - margin; if (eff < 1) eff = 1;
    const auto deadline = t_start + std::chrono::milliseconds(eff);

    g_use_bfs = false;
    if (sched_fast_mode() == -1) {
        static int warm_pct = -1;
        if (warm_pct < 0) { const char* e = std::getenv("WAREHOUSE_SCHED_WARM_PCT"); warm_pct = e ? std::atoi(e) : 80; }
        int warm = 0, total = 0;
        for (const auto& kv : env->task_pool) {
            const Task& tk = kv.second;
            if (tk.agent_assigned != -1) continue;
            const int idx = tk.idx_next_loc;
            if (idx < 0 || idx >= (int)tk.locations.size()) continue;
            ++total;
            auto it = DefaultPlanner::global_heuristictable.find(tk.locations[idx]);
            if (it != DefaultPlanner::global_heuristictable.end() && !it->second.empty()) ++warm;
            if (total >= 800) break;
        }
        g_use_bfs = (total > 0 && warm * 100 >= warm_pct * total);
    }

    try {
        const int N = env->num_of_agents;
        const long ncells = (long)env->rows * (long)env->cols;
        if (N <= 0 || ncells <= 0 ||
            (int)env->curr_task_schedule.size() < N ||
            (int)env->curr_states.size() < N) {
            DefaultPlanner::schedule_plan(time_limit_ms, proposed_schedule, env);
            return;
        }
        if ((int)proposed_schedule.size() < N) proposed_schedule.resize(N, -1);

        const bool cag = cag_enabled();
        const bool ggo = ggo_enabled();
        if (cag || ggo) cag_init_geometry(env);

        int admit_budget = INT_MAX;
        if (cag) {
            const int n_permit = cag_update_permits(env);
            admit_budget = g_K - n_permit;
            if (admit_budget < 0) admit_budget = 0;
            if (std::getenv("WAREHOUSE_CAG_DEBUG")) {
                static int dbgc = 0;
                if ((dbgc++ % 40) == 0) {
                    int occ = 0; for (int a = 0; a < N; ++a) if (in_core(env->curr_states[a].location)) ++occ;
                    std::fprintf(stderr, "[CAG t=%d] N_permit=%d K=%d budget=%d core_occ=%d\n",
                                 env->curr_timestep, n_permit, g_K, admit_budget, occ);
                }
            }
        }

        double w_against = 0, w_cross = 0, w_overcap = 0, w_local = 0, w_align = 0, zone_rho = 0.60;

        double w_vert = 0, w_rowchg = 0;
        std::vector<int> col_occ;
        if (ggo) {

            w_vert    = ggo_w("WAREHOUSE_GGO_W_VERT",    20.0);
            w_rowchg  = ggo_w("WAREHOUSE_GGO_W_ROWCHG",  0.0);
            w_against = ggo_w("WAREHOUSE_GGO_W_AGAINST", 70.0);

            w_cross   = ggo_w("WAREHOUSE_GGO_W_CROSS",   100.0);
            w_overcap = ggo_w("WAREHOUSE_GGO_W_OVERCAP", 20.0);
            w_local   = ggo_w("WAREHOUSE_GGO_W_LOCAL",   110.0);
            w_align   = ggo_w("WAREHOUSE_GGO_W_ALIGN",   70.0);
            zone_rho  = ggo_w("WAREHOUSE_GGO_ZONE_RHO",  0.60);
            col_occ.assign(env->cols, 0);
            for (int a = 0; a < N; ++a) {
                const int loc = env->curr_states[a].location;
                if (loc >= 0 && loc < (int)g_sched_aisle_dir.size() && g_sched_aisle_dir[loc] >= 0)
                    col_occ[(size_t)(loc % env->cols)]++;
            }
        }

        std::vector<int> fagents;
        fagents.reserve(N);
        for (int a = 0; a < N; ++a)
            if (env->curr_task_schedule[a] == -1) fagents.push_back(a);
        if (fagents.empty()) return;

        if (cag) {
            std::stable_partition(fagents.begin(), fagents.end(),
                                  [&](int a) { return a < (int)g_permit.size() && g_permit[a] != 0; });
        }

        std::vector<int> ftask, fe0;
        std::vector<long long> ftail;
        std::vector<char> freach;
        std::vector<std::vector<int>> ferr;
        ftask.reserve(env->task_pool.size());
        for (const auto& kv : env->task_pool) {
            const Task& tk = kv.second;
            if (tk.agent_assigned != -1) continue;
            if (tk.idx_next_loc != 0) continue;
            const int idx = tk.idx_next_loc;
            if (idx < 0 || idx >= (int)tk.locations.size()) continue;
            std::vector<int> errs;
            errs.reserve(tk.locations.size() - idx);
            for (int i = idx; i < (int)tk.locations.size(); ++i) errs.push_back(tk.locations[i]);
            long long tail = 0; bool reach = true;
            for (size_t i = 1; i < errs.size(); ++i) {
                int d = sched_h(env, errs[i - 1], errs[i]);
                if (d >= MAX_TIMESTEP) { reach = false; break; }
                tail += d;
            }
            ftask.push_back(kv.first);
            fe0.push_back(errs[0]);
            ftail.push_back(tail);
            freach.push_back(reach ? 1 : 0);
            ferr.push_back(std::move(errs));
            if ((ftask.size() & 255u) == 0 && Clock::now() >= deadline) break;
        }
        const int T = (int)ftask.size();
        if (T == 0) {
            for (int a : fagents) proposed_schedule[a] = -1;
            return;
        }

        std::vector<int>  tcol, trow, tadir, trank;
        std::vector<char> tover;
        if (ggo) {
            tcol.assign(T, 0); trow.assign(T, 0); tadir.assign(T, -1); trank.assign(T, -1); tover.assign(T, 0);
            for (int t = 0; t < T; ++t) {
                const int cell = fe0[t];
                const int cc = cell % env->cols, rr = cell / env->cols;
                tcol[t] = cc; trow[t] = rr;
                if (cell >= 0 && cell < (int)g_sched_aisle_dir.size()) tadir[t] = g_sched_aisle_dir[cell];
                if (cc < (int)g_aisle_rank_of_col.size())             trank[t] = g_aisle_rank_of_col[cc];
                if (cc < (int)g_aisle_len_col.size()) {
                    const int cap = (int)(zone_rho * (double)g_aisle_len_col[cc]);
                    if (cap > 0 && cc < (int)col_occ.size() && col_occ[cc] >= cap) tover[t] = 1;
                }
            }
        }

        const int R = cp_radius();
        const double alpha = cp_alpha();
        static std::vector<float> demand;
        if ((long)demand.size() != ncells) demand.assign((size_t)ncells, 0.0f);
        else                                std::fill(demand.begin(), demand.end(), 0.0f);

        if (cp_seed_enabled() && alpha > 0.0) {
            for (int a = 0; a < N; ++a) {
                const int tid = env->curr_task_schedule[a];
                if (tid < 0) continue;
                auto it = env->task_pool.find(tid);
                if (it == env->task_pool.end()) continue;
                const Task& tk = it->second;
                for (int i = tk.idx_next_loc; i >= 0 && i < (int)tk.locations.size(); ++i)
                    splat(env, demand, tk.locations[i], 1.0, R);
                if ((a & 1023) == 0 && Clock::now() >= deadline) break;
            }
        }

        std::vector<int> choice(fagents.size(), -1);
        std::vector<char> taken(T, 0);
        auto mcost = [&](int loc, int acol, int arow, int aori, int arank, int t) -> double {
            const int d0 = sched_h(env, loc, fe0[t]);
            if (d0 >= MAX_TIMESTEP) return 1e300;
            double pen = 0.0;
            if (alpha > 0.0) {
                const std::vector<int>& errs = ferr[t];
                for (size_t k = 0; k < errs.size(); ++k) {
                    const int c = errs[k];
                    if (c >= 0 && (long)c < ncells) pen += (double)demand[(size_t)c];
                }
            }
            double cost = (double)((long long)d0 + ftail[t]) + alpha * pen;
            if (ggo) {
                double gd = 0.0;
                const int adir = tadir[t];
                if      (adir == 1 && arow > trow[t]) gd += w_against;
                else if (adir == 3 && arow < trow[t]) gd += w_against;
                int dcc = tcol[t] - acol; if (dcc < 0) dcc = -dcc;
                if (dcc > env->cols / 2) gd += w_cross;
                if (tover[t])            gd += w_overcap;
                if (arank >= 0 && trank[t] >= 0 && std::abs(arank - trank[t]) <= 1) gd -= w_local;
                const int dr = trow[t] - arow, dc2 = tcol[t] - acol;
                int ddir;
                if (std::abs(dc2) >= std::abs(dr)) ddir = (dc2 > 0) ? 0 : ((dc2 < 0) ? 2 : -1);
                else                              ddir = (dr  > 0) ? 1 : 3;
                if (ddir == aori) gd -= w_align;
                if (w_vert > 0.0) gd += w_vert * (double)std::abs(trow[t] - arow);
                if (w_rowchg > 0.0) {
                    int rowchg = 0, prev_r = arow;
                    for (int c : ferr[t]) { const int r = c / env->cols; if (r != prev_r) ++rowchg; prev_r = r; }
                    gd += w_rowchg * (double)rowchg;
                }
                cost += gd;
            }
            return cost;
        };
        bool matched = false;
        if (match_enabled()) {
            const int Kc = 24;
            std::vector<std::tuple<double,int,int>> cand;
            cand.reserve(fagents.size() * (size_t)8);
            bool mstop = false; long long mcnt = 0;
            for (size_t ai = 0; ai < fagents.size() && !mstop; ++ai) {
                const int a = fagents[ai];
                const int loc = env->curr_states[a].location;
                int acol = 0, arow = 0, aori = 0, arank = -1;
                if (ggo) { acol = loc % env->cols; arow = loc / env->cols;
                           if (a < (int)env->curr_states.size()) aori = env->curr_states[a].orientation;
                           if (acol < (int)g_aisle_rank_of_col.size()) arank = g_aisle_rank_of_col[acol]; }
                std::vector<std::pair<double,int>> lb;
                for (int t = 0; t < T; ++t) {
                    if (!freach[t]) continue;
                    double cost = mcost(loc, acol, arow, aori, arank, t);
                    if (cost >= 1e299) continue;
                    lb.push_back(std::make_pair(cost, t));
                    if (((++mcnt) & 63) == 0 && Clock::now() >= deadline) { mstop = true; break; }
                }
                if ((int)lb.size() > Kc) { std::nth_element(lb.begin(), lb.begin() + Kc, lb.end()); lb.resize(Kc); }
                for (auto& pr : lb) cand.push_back(std::make_tuple(pr.first, (int)ai, pr.second));
            }
            std::sort(cand.begin(), cand.end());
            std::vector<char> atk(fagents.size(), 0);
            for (auto& cc : cand) {
                const int ai = std::get<1>(cc), t = std::get<2>(cc);
                if (atk[ai] || taken[t]) continue;
                choice[ai] = ftask[t]; taken[t] = 1; atk[ai] = 1;
            }
            matched = true;
        }
        const double BIG = 1e300;
        long long checkcnt = 0;
        bool stop = false;
        int admitted_new = 0;
        for (size_t ai = 0; !matched && ai < fagents.size() && !stop; ++ai) {
            const int a = fagents[ai];

            const bool chainer = cag && a < (int)g_permit.size() && g_permit[a] != 0;
            if (cag && !chainer && admitted_new >= admit_budget) break;
            const int loc = env->curr_states[a].location;

            int acol = 0, arow = 0, aori = 0, arank = -1;
            if (ggo) {
                acol = loc % env->cols; arow = loc / env->cols;
                if (a < (int)env->curr_states.size()) aori = env->curr_states[a].orientation;
                if (acol < (int)g_aisle_rank_of_col.size()) arank = g_aisle_rank_of_col[acol];
            }
            int best = -1; double best_cost = BIG;
            for (int t = 0; t < T; ++t) {
                if (taken[t] || !freach[t]) continue;
                const int d0 = sched_h(env, loc, fe0[t]);
                if (d0 >= MAX_TIMESTEP) continue;
                double pen = 0.0;
                if (alpha > 0.0) {
                    const std::vector<int>& errs = ferr[t];
                    for (size_t k = 0; k < errs.size(); ++k) {
                        const int c = errs[k];
                        if (c >= 0 && (long)c < ncells) pen += (double)demand[(size_t)c];
                    }
                }
                double cost = (double)((long long)d0 + ftail[t]) + alpha * pen;
                if (ggo) {
                    double gd = 0.0;
                    const int adir = tadir[t];
                    if      (adir == 1 && arow > trow[t]) gd += w_against;
                    else if (adir == 3 && arow < trow[t]) gd += w_against;
                    int dcc = tcol[t] - acol; if (dcc < 0) dcc = -dcc;
                    if (dcc > env->cols / 2) gd += w_cross;
                    if (tover[t])            gd += w_overcap;
                    if (arank >= 0 && trank[t] >= 0 && std::abs(arank - trank[t]) <= 1)
                        gd -= w_local;
                    const int dr = trow[t] - arow, dc2 = tcol[t] - acol;
                    int ddir;
                    if (std::abs(dc2) >= std::abs(dr)) ddir = (dc2 > 0) ? 0 : ((dc2 < 0) ? 2 : -1);
                    else                              ddir = (dr  > 0) ? 1 : 3;
                    if (ddir == aori) gd -= w_align;

                    if (w_vert > 0.0) gd += w_vert * (double)std::abs(trow[t] - arow);
                    if (w_rowchg > 0.0) {
                        int rowchg = 0, prev_r = arow;
                        for (int c : ferr[t]) { const int r = c / env->cols; if (r != prev_r) ++rowchg; prev_r = r; }
                        gd += w_rowchg * (double)rowchg;
                    }
                    cost += gd;
                }
                if (cost < best_cost) { best_cost = cost; best = t; }
                if (((++checkcnt) & 63) == 0 && Clock::now() >= deadline) { stop = true; break; }
            }
            if (best >= 0) {
                choice[ai] = ftask[best];
                taken[best] = 1;
                if (cag && !chainer && a < (int)g_permit.size()) { g_permit[a] = 1; ++admitted_new; }
                if (alpha > 0.0) {
                    const std::vector<int>& errs = ferr[best];
                    for (size_t k = 0; k < errs.size(); ++k) splat(env, demand, errs[k], 1.0, R);
                }
            }
        }

        for (size_t ai = 0; ai < fagents.size(); ++ai)
            proposed_schedule[fagents[ai]] = choice[ai];
    } catch (...) {
        DefaultPlanner::schedule_plan(time_limit_ms, proposed_schedule, env);
    }
}

}

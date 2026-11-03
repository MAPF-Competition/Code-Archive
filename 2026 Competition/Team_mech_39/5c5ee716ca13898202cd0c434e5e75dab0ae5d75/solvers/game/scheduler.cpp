#include "game/scheduler.hpp"
#include "game/planner.hpp"
#include "Tasks.h"
#include <vector>
#include <unordered_map>
#include <algorithm>
#include <cstdlib>
#include <chrono>
#include <utility>
#include <tuple>

namespace game {

static double env_d(const char* k, double def) { const char* v = getenv(k); return v ? atof(v) : def; }

static int ROWS = 0, COLS = 0;

static std::unordered_map<int, char> g_freeA;
static std::unordered_map<int, char> g_freeT;

static std::vector<double> g_heat;

static long              g_adapt_tick = 0;
static long              g_adapt_last = 0;
static std::vector<int>  g_adapt_prevloc;
static double            g_adapt_mul = 1.0;
static long long         g_adapt_mov = 0;
static long long         g_adapt_act = 0;

static void adapt_reset() {
    g_adapt_tick = 0;
    g_adapt_last = 0;
    g_adapt_prevloc.clear();
    g_adapt_mul = 1.0;
    g_adapt_mov = 0;
    g_adapt_act = 0;
}

static void adapt_observe(SharedEnvironment* env) {
    int N = env->num_of_agents;
    if (N <= 0) return;
    if ((int)g_adapt_prevloc.size() != N) {
        g_adapt_prevloc.assign(N, -1);
        for (int i = 0; i < N && i < (int)env->curr_states.size(); ++i)
            g_adapt_prevloc[i] = env->curr_states[i].location;
        g_adapt_tick = 0;
        g_adapt_last = 0;
        g_adapt_mov = 0;
        g_adapt_act = 0;
        return;
    }
    long long movers = 0, active = 0;
    for (int i = 0; i < N && i < (int)env->curr_states.size(); ++i) {
        int loc = env->curr_states[i].location;
        bool assigned = (i < (int)env->curr_task_schedule.size() && env->curr_task_schedule[i] >= 0);
        if (assigned) {
            ++active;
            if (loc != g_adapt_prevloc[i]) ++movers;
        }
        g_adapt_prevloc[i] = loc;
    }
    g_adapt_mov += movers;
    g_adapt_act += active;
    ++g_adapt_tick;

    long P = (long)env_d("GAME_ADAPT_P", 8);
    if (P < 1) P = 1;
    if (g_adapt_tick - g_adapt_last < P) return;

    long long windowticks = g_adapt_tick - g_adapt_last;
    double mf  = (g_adapt_act > 0) ? (double)g_adapt_mov / (double)g_adapt_act : 1.0;
    double occ = (double)g_adapt_act / ((double)N * (double)windowticks);

    long WARM = (long)env_d("GAME_ADAPT_WARM", 4);
    if (WARM < 0) WARM = 0;
    if (g_adapt_tick > WARM) {
        double HI = env_d("GAME_ADAPT_HI", 0.95);
        double LO = env_d("GAME_ADAPT_LO", 0.45);
        double UP = env_d("GAME_ADAPT_UP", 0.03);
        double DN = env_d("GAME_ADAPT_DN", 0.12);
        double MX = env_d("GAME_ADAPT_MAX", 1.10);
        double MN = env_d("GAME_ADAPT_MIN", 1.0);
        double DEM = env_d("GAME_ADAPT_DEMAND", 0.5);
        bool demand = (occ < DEM);
        if (mf >= HI && demand) g_adapt_mul += UP;
        else if (mf <= LO)      g_adapt_mul -= DN;
        if (g_adapt_mul > MX) g_adapt_mul = MX;
        if (g_adapt_mul < MN) g_adapt_mul = MN;
    }

    g_adapt_mov = 0;
    g_adapt_act = 0;
    g_adapt_last = g_adapt_tick;
}

void schedule_initialize(int time_limit_ms, SharedEnvironment* env) {
    ROWS = env->rows; COLS = env->cols;
    oracle::build_once(time_limit_ms, env);
    g_freeA.clear();
    g_freeT.clear();
    g_heat.clear();
    adapt_reset();
}

void schedule_plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env) {
    std::chrono::steady_clock::time_point endtime =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(1, (int)(time_limit * 0.9)));
    if (ROWS == 0) { ROWS = env->rows; COLS = env->cols; }

    const bool adapt_on = (getenv("GAME_ADAPT_OFF") == nullptr);
    if (adapt_on) adapt_observe(env);

    for (int a : env->new_freeagents) g_freeA[a] = 1;
    for (int t : env->new_tasks)      g_freeT[t] = 1;
    for (auto it = g_freeT.begin(); it != g_freeT.end(); ) {
        if (env->task_pool.find(it->first) == env->task_pool.end()) it = g_freeT.erase(it);
        else ++it;
    }
    for (auto it = g_freeA.begin(); it != g_freeA.end(); ) {
        int a = it->first;
        if (a < 0 || a >= (int)proposed_schedule.size()) { it = g_freeA.erase(it); continue; }
        if (a < (int)env->curr_task_schedule.size() && env->curr_task_schedule[a] >= 0) { it = g_freeA.erase(it); continue; }
        proposed_schedule[a] = -1;
        ++it;
    }
    if (g_freeA.empty() || g_freeT.empty()) return;

    int G = (int)env_d("GAME_GRID", 32); if (G < 1) G = 1;
    int GR = (ROWS + G - 1) / G, GC = (COLS + G - 1) / G;
    std::vector<int> ftask, ffirst, fcomp;
    ftask.reserve(g_freeT.size());
    std::vector<std::vector<int>> bucket((size_t)GR * (size_t)GC);
    for (auto& kv : g_freeT) {
        int t = kv.first;
        auto pit = env->task_pool.find(t);
        if (pit == env->task_pool.end()) continue;
        const std::vector<int>& L = pit->second.locations;
        int idx = pit->second.idx_next_loc;
        if (idx < 0 || idx >= (int)L.size()) continue;
        int c = L[idx];
        int comp = oracle::component(c);
        if (comp < 0) continue;
        int gi = (c / COLS) / G, gj = (c % COLS) / G;
        if (gi < 0 || gi >= GR || gj < 0 || gj >= GC) continue;
        int id = (int)ftask.size();
        ftask.push_back(t); ffirst.push_back(c); fcomp.push_back(comp);
        bucket[(size_t)gi * GC + gj].push_back(id);
    }
    if (ftask.empty()) return;
    std::vector<char> avail(ftask.size(), 1);

    int CAND_CAP = (int)env_d("GAME_CAND", 64); if (CAND_CAP < 1) CAND_CAP = 1;
    int MAX_RING = (int)env_d("GAME_RINGS", -1);
    if (MAX_RING < 0) MAX_RING = std::max(GR, GC);

    const bool use_virtual = (getenv("GAME_SCHED_OLD") == nullptr);
    const long long VETA = (long long)env_d("GAME_SCHED_VETA", 500);
    std::vector<long long> reserved(ftask.size(), oracle::INF);
    if (use_virtual) {
        const int N = env->num_of_agents;
        int vproc = 0;
        for (int i = 0; i < N; ++i) {
            if ((++vproc & 63) == 0 && std::chrono::steady_clock::now() > endtime) break;
            if (i >= (int)env->curr_task_schedule.size()) break;
            int t_id = env->curr_task_schedule[i];
            if (t_id < 0) continue;
            auto pit = env->task_pool.find(t_id);
            if (pit == env->task_pool.end()) continue;
            const std::vector<int>& L = pit->second.locations;
            if (pit->second.idx_next_loc >= (int)L.size()) continue;
            if (i >= (int)env->curr_states.size()) continue;
            int cloc = env->curr_states[i].location;
            int cori = env->curr_states[i].orientation; if (cori < 0) cori = 0;
            long long veta = oracle::chain_eta(cloc, cori, t_id, env);
            if (veta >= oracle::INF || veta > VETA) continue;
            int finish = L.back();
            int fcv = oracle::component(finish);
            if (fcv < 0) continue;
            int fgi = (finish / COLS) / G, fgj = (finish % COLS) / G;
            if (fgi < 0 || fgi >= GR || fgj < 0 || fgj >= GC) continue;
            int got = 0;
            for (int r = 0; r <= MAX_RING && got < CAND_CAP; ++r) {
                int lo_i = fgi - r, hi_i = fgi + r, lo_j = fgj - r, hi_j = fgj + r;
                for (int gi = lo_i; gi <= hi_i; ++gi) {
                    if (gi < 0 || gi >= GR) continue;
                    bool edge_row = (gi == lo_i || gi == hi_i);
                    for (int gj = lo_j; gj <= hi_j; ++gj) {
                        if (gj < 0 || gj >= GC) continue;
                        if (!edge_row && gj != lo_j && gj != hi_j) continue;
                        for (int idx : bucket[(size_t)gi * GC + gj]) {
                            if (fcomp[idx] != fcv) continue;
                            long long vc = oracle::chain_eta(finish, 0, ftask[idx], env);
                            if (vc >= oracle::INF) continue;
                            vc += veta;
                            if (vc < reserved[idx]) reserved[idx] = vc;
                            if (++got >= CAND_CAP) break;
                        }
                        if (got >= CAND_CAP) break;
                    }
                    if (got >= CAND_CAP) break;
                }
            }
        }
    }

    const bool cong_on = (getenv("GAME_CONG_OFF") == nullptr);
    std::vector<long long> pen;
    if (cong_on) {
        int CG = (int)env_d("GAME_CONG_GRID", 32); if (CG < 1) CG = 1;
        int CGR = (ROWS + CG - 1) / CG, CGC = (COLS + CG - 1) / CG;
        std::vector<int> occ((size_t)CGR * (size_t)CGC, 0);
        std::vector<int> inbound((size_t)CGR * (size_t)CGC, 0);
        const int N = env->num_of_agents;
        for (int i = 0; i < N && i < (int)env->curr_states.size(); ++i) {
            int loc = env->curr_states[i].location;
            if (loc < 0 || loc >= ROWS * COLS) continue;
            int ri = (loc / COLS) / CG, rj = (loc % COLS) / CG;
            if (ri < 0 || ri >= CGR || rj < 0 || rj >= CGC) continue;
            occ[(size_t)ri * CGC + rj] += 1;
        }
        if (N >= 1000) {
            for (int i = 0; i < N && i < (int)env->curr_states.size() &&
                                i < (int)env->curr_task_schedule.size(); ++i) {
                int t = env->curr_task_schedule[i];
                if (t < 0) continue;
                auto pit = env->task_pool.find(t);
                if (pit == env->task_pool.end()) continue;
                int idx = pit->second.idx_next_loc;
                const std::vector<int>& L = pit->second.locations;
                if (idx < 0 || idx >= (int)L.size()) continue;
                int src = env->curr_states[i].location, dst = L[idx];
                if (src < 0 || src >= ROWS * COLS || dst < 0 || dst >= ROWS * COLS) continue;
                int sri = (src / COLS) / CG, srj = (src % COLS) / CG;
                int dri = (dst / COLS) / CG, drj = (dst % COLS) / CG;
                if (dri < 0 || dri >= CGR || drj < 0 || drj >= CGC) continue;
                if (sri == dri && srj == drj) continue;
                inbound[(size_t)dri * CGC + drj] += 1;
            }
        }
        double INBOUND = env_d("GAME_CONG_INBOUND", 0.30);
        if (INBOUND < 0.0) INBOUND = 0.0;
        if (INBOUND > 1.0) INBOUND = 1.0;
        double DECAY = env_d("GAME_CONG_DECAY", 0.6);
        if (DECAY < 0.0)  DECAY = 0.0;
        if (DECAY > 0.95) DECAY = 0.95;
        if (g_heat.size() != occ.size()) g_heat.assign(occ.size(), 0.0);
        for (size_t r = 0; r < occ.size(); ++r)
            g_heat[r] = DECAY * g_heat[r] +
                        (1.0 - DECAY) * ((double)occ[r] + INBOUND * (double)inbound[r]);

        const double PEN    = env_d("GAME_CONG_PEN", 8.0);
        const double THRESH = env_d("GAME_CONG_THRESH", 2.5);
        const double CAP    = env_d("GAME_CONG_CAP", 70.0);
        const double AGE_T  = env_d("GAME_CONG_AGE", 300.0);
        const int    now    = env->curr_timestep;
        pen.assign(ftask.size(), 0);
        for (size_t idx = 0; idx < ftask.size(); ++idx) {
            int c = ffirst[idx];
            int ri = (c / COLS) / CG, rj = (c % COLS) / CG;
            if (ri < 0 || ri >= CGR || rj < 0 || rj >= CGC) continue;
            double excess = g_heat[(size_t)ri * CGC + rj] - THRESH;
            if (excess <= 0.0) continue;
            double p = PEN * excess;
            if (p > CAP) p = CAP;
            if (AGE_T > 0.0) {
                auto pit = env->task_pool.find(ftask[idx]);
                if (pit != env->task_pool.end() && pit->second.t_revealed >= 0) {
                    int waited = now - pit->second.t_revealed;
                    if (waited > 0) {
                        double agef = 1.0 - (double)waited / AGE_T;
                        if (agef <= 0.0) continue;
                        p *= agef;
                    }
                }
            }
            pen[idx] = (long long)(p + 0.5);
        }
    }

    auto gather = [&](int a, std::vector<int>& out) -> bool {
        out.clear();
        if (a < 0 || a >= (int)env->curr_states.size()) return false;
        int aloc = env->curr_states[a].location;
        int acomp = oracle::component(aloc);
        if (acomp < 0) return false;
        int agi = (aloc / COLS) / G, agj = (aloc % COLS) / G;
        for (int r = 0; r <= MAX_RING && (int)out.size() < CAND_CAP; ++r) {
            int lo_i = agi - r, hi_i = agi + r, lo_j = agj - r, hi_j = agj + r;
            for (int gi = lo_i; gi <= hi_i; ++gi) {
                if (gi < 0 || gi >= GR) continue;
                bool edge_row = (gi == lo_i || gi == hi_i);
                for (int gj = lo_j; gj <= hi_j; ++gj) {
                    if (gj < 0 || gj >= GC) continue;
                    if (!edge_row && gj != lo_j && gj != hi_j) continue;
                    for (int idx : bucket[(size_t)gi * GC + gj]) {
                        if (!avail[idx] || fcomp[idx] != acomp) continue;
                        out.push_back(idx);
                        if ((int)out.size() >= CAND_CAP * 2) break;
                    }
                }
            }
        }
        return true;
    };

    std::vector<int> A; A.reserve(g_freeA.size());
    for (auto& kv : g_freeA) A.push_back(kv.first);
    std::sort(A.begin(), A.end());

    double active_ratio = env_d("GAME_ACTIVE_RATIO", 0.80);
    if (getenv("GAME_ROI_OFF") == nullptr) {
        double base = env_d("GAME_ROI_BASE", 0.85);
        double slope = env_d("GAME_ROI_SLOPE", 0.00005);
        double lo = env_d("GAME_ROI_LO", 0.45);
        double ar = base - slope * (double)env->num_of_agents;
        if (ar < lo) ar = lo;
        if (ar > 0.85) ar = 0.85;
        active_ratio = ar;
    }
    if (active_ratio > 1.0) active_ratio = 1.0;
    if (active_ratio <= 0.0) active_ratio = 1.0;
    const bool cap_active = (active_ratio < 1.0);
    int remaining_slots = (int)A.size();
    if (cap_active) {
        const int N = env->num_of_agents;
        int n_assigned_already = 0;
        for (int i = 0; i < N && i < (int)env->curr_task_schedule.size(); ++i)
            if (env->curr_task_schedule[i] >= 0) ++n_assigned_already;
        int n_active_cap = (int)(active_ratio * (double)N);
        double amax_def = 1200.0;
        if (0.6 * (double)N > amax_def) amax_def = 0.6 * (double)N;
        double amax = env_d("GAME_ACTIVE_MAX", amax_def);
        if (amax > 0.0) {
            double ctrk = env_d("GAME_CTRK", 10.0);
            int csc = env->max_counter; if (csc < 3) csc = 3;
            double mul = (ctrk > 0.0) ? std::min(1.0, ctrk / (double)csc) : 1.0;
            int amax_i = (int)(amax * mul + 0.5);
            if (n_active_cap > amax_i) n_active_cap = amax_i;
        }
        if (adapt_on) {
            n_active_cap = (int)((double)n_active_cap * g_adapt_mul + 0.5);
            if (n_active_cap > N) n_active_cap = N;
        }
        remaining_slots = n_active_cap - n_assigned_already;
        if (remaining_slots < 0) remaining_slots = 0;
    }

    std::vector<int> cand; cand.reserve(CAND_CAP * 2);

    if (cap_active && getenv("GAME_MATCH_OFF") != nullptr) {
        std::vector<std::pair<long long, int>> rank; rank.reserve(A.size());
        size_t ri = 0;
        for (; ri < A.size(); ++ri) {
            int a = A[ri];
            if ((ri & 63) == 63 && std::chrono::steady_clock::now() > endtime) break;
            long long bestAny = oracle::INF;
            if (gather(a, cand) && !cand.empty()) {
                int aloc = env->curr_states[a].location;
                int aori = env->curr_states[a].orientation; if (aori < 0) aori = 0;
                for (int idx : cand) {
                    long long eta = oracle::chain_eta(aloc, aori, ftask[idx], env);
                    if (eta < bestAny) bestAny = eta;
                }
            }
            rank.push_back(std::make_pair(bestAny, a));
        }
        for (; ri < A.size(); ++ri) rank.push_back(std::make_pair((long long)oracle::INF, A[ri]));
        std::stable_sort(rank.begin(), rank.end());
        A.clear();
        for (auto& pr : rank) A.push_back(pr.second);
    }

    const bool defer_on      = (getenv("GAME_DEFER_OFF") == nullptr);
    const bool defer_park    = defer_on && (env_d("GAME_DEFER_PARK", 1.0) != 0.0);
    const int  defer_minwork = (int)env_d("GAME_DEFER_MINWORK", 1.0);
    long long defer_tau = oracle::INF;
    std::vector<char> young;
    std::unordered_map<int,int> comp_cnt;
    if (defer_on) {

        int counter = (int)env_d("GAME_COUNTER", 0);
        if (counter <= 0) counter = env->max_counter;
        if (counter <= 0) counter = 6;
        double tau_base = env_d("GAME_DEFER_TAU", 1000.0);
        double tau_ref  = env_d("GAME_DEFER_REF", 6.0);
        if (tau_ref < 1.0) tau_ref = 1.0;
        double tau = tau_base * (tau_ref / (double)counter);
        double tau_lo = env_d("GAME_DEFER_TAU_MIN", 300.0);
        double tau_hi = env_d("GAME_DEFER_TAU_MAX", 4000.0);
        if (tau_hi < tau_lo) tau_hi = tau_lo;
        if (tau < tau_lo) tau = tau_lo;
        if (tau > tau_hi) tau = tau_hi;
        defer_tau = (long long)(tau + 0.5);

        const double AGE = env_d("GAME_DEFER_AGE", 400.0);
        const int now = env->curr_timestep;
        young.assign(ftask.size(), 0);
        for (size_t idx = 0; idx < ftask.size(); ++idx) {
            auto pit = env->task_pool.find(ftask[idx]);
            if (pit == env->task_pool.end()) continue;
            int tr = pit->second.t_revealed;
            if (tr < 0) continue;
            long long waited = (long long)now - (long long)tr;
            if (waited < (long long)AGE) young[idx] = 1;
        }
        comp_cnt.reserve(fcomp.size() * 2 + 1);
        for (size_t idx = 0; idx < fcomp.size(); ++idx) ++comp_cnt[fcomp[idx]];
    }

    if (getenv("GAME_MATCH_OFF") == nullptr) {
        std::vector<std::tuple<long long,int,int>> pairs;
        pairs.reserve(A.size() * 8 + 1);
        int mproc = 0;
        for (int a : A) {
            if ((++mproc & 63) == 0 && std::chrono::steady_clock::now() > endtime) break;
            if (!gather(a, cand) || cand.empty()) continue;
            int aloc = env->curr_states[a].location;
            int aori = env->curr_states[a].orientation; if (aori < 0) aori = 0;
            for (int idx : cand) {
                long long eta = oracle::chain_eta(aloc, aori, ftask[idx], env);
                if (eta >= oracle::INF) continue;
                if (use_virtual && eta > reserved[idx]) continue;
                if (defer_on && (eta > defer_tau) && (idx < (int)young.size()) && (young[idx] != 0)) continue;
                long long score = pen.empty() ? eta : eta + pen[idx];
                pairs.push_back(std::make_tuple(score, a, idx));
            }
        }
        std::sort(pairs.begin(), pairs.end());
        int mac = 0;
        for (auto& pr : pairs) {
            if (cap_active && mac >= remaining_slots) break;
            int a = std::get<1>(pr), idx = std::get<2>(pr);
            if (!avail[idx]) continue;
            if (g_freeA.find(a) == g_freeA.end()) continue;
            int t = ftask[idx];
            proposed_schedule[a] = t;
            avail[idx] = 0;
            g_freeT.erase(t);
            g_freeA.erase(a);
            ++mac;
        }
        return;
    }

    int processed = 0;
    int assigned_count = 0;
    for (int a : A) {
        if ((++processed & 63) == 0 && std::chrono::steady_clock::now() > endtime) break;
        if (cap_active && assigned_count >= remaining_slots) break;
        if (!gather(a, cand)) continue;
        if (cand.empty()) continue;
        int aloc = env->curr_states[a].location;
        int aori = env->curr_states[a].orientation; if (aori < 0) aori = 0;

        long long best = oracle::INF; int besti = -1;
        long long bestAny = oracle::INF; int bestiAny = -1;

        long long bestND = oracle::INF; int bestiND = -1;
        long long bestAnyND = oracle::INF; int bestiAnyND = -1;
        for (int idx : cand) {
            long long eta = oracle::chain_eta(aloc, aori, ftask[idx], env);
            if (eta >= oracle::INF) continue;
            if (eta < bestAny) { bestAny = eta; bestiAny = idx; }
            const bool reserved_skip = (use_virtual && eta > reserved[idx]);
            long long score = pen.empty() ? eta : eta + pen[idx];
            if (!reserved_skip && score < best) { best = score; besti = idx; }

            if (defer_on) {
                const bool deferred = (eta > defer_tau) && (idx < (int)young.size()) && (young[idx] != 0);
                if (!deferred) {
                    if (eta < bestAnyND) { bestAnyND = eta; bestiAnyND = idx; }
                    if (!reserved_skip && score < bestND) { bestND = score; bestiND = idx; }
                }
            }
        }
        if (besti < 0) { besti = bestiAny; best = bestAny; }
        if (besti < 0 || best >= oracle::INF) continue;

        if (defer_on) {
            if (bestiND < 0) bestiND = bestiAnyND;
            if (bestiND >= 0) {
                besti = bestiND;
            } else if (defer_park) {
                int acomp = (aloc >= 0) ? oracle::component(aloc) : -1;
                int cwork = 0;
                if (acomp >= 0) { auto cit = comp_cnt.find(acomp); if (cit != comp_cnt.end()) cwork = cit->second; }
                if (cwork > defer_minwork) continue;

            }
        }

        int t = ftask[besti];
        proposed_schedule[a] = t;
        avail[besti] = 0;
        g_freeT.erase(t);
        g_freeA.erase(a);
        ++assigned_count;
    }
}

}

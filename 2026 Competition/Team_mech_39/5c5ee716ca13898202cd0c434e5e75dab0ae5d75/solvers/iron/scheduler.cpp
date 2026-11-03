#include "iron/scheduler.hpp"
#include "iron/planner.hpp"
#include "Tasks.h"
#include <vector>
#include <unordered_map>
#include <algorithm>
#include <cstdlib>
#include <chrono>
#include <tuple>

namespace iron {

static double env_d(const char* k, double def) { const char* v = getenv(k); return v ? atof(v) : def; }

static int ROWS = 0, COLS = 0;

static std::unordered_map<int, char> g_freeA;
static std::unordered_map<int, char> g_freeT;

void schedule_initialize(int time_limit_ms, SharedEnvironment* env) {
    ROWS = env->rows; COLS = env->cols;
    oracle::build_once(time_limit_ms, env);
    g_freeA.clear();
    g_freeT.clear();
}

void schedule_plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env) {
    std::chrono::steady_clock::time_point endtime =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(std::max(1, (int)(time_limit * 0.9)));
    if (ROWS == 0) { ROWS = env->rows; COLS = env->cols; }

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

    int G = (int)env_d("IRON_GRID", 32); if (G < 1) G = 1;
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

    const int HEAT_G = 8;
    const int HEAT_GC = (COLS + HEAT_G - 1) / HEAT_G;
    const int HEAT_GR = (ROWS + HEAT_G - 1) / HEAT_G;
    std::vector<int> occupancy((size_t)HEAT_GR * (size_t)HEAT_GC, 0);
    for (const State& s : env->curr_states) {
        int c = s.location;
        if (c < 0 || c >= ROWS * COLS) continue;
        int hi = (c / COLS) / HEAT_G, hj = (c % COLS) / HEAT_G;
        ++occupancy[(size_t)hi * HEAT_GC + hj];
    }

    int CAND_CAP = (int)env_d("IRON_CAND", 64); if (CAND_CAP < 1) CAND_CAP = 1;

    int MAX_RING = (int)env_d("IRON_RINGS", -1);
    if (MAX_RING < 0) MAX_RING = std::max(GR, GC);

    const bool use_virtual = (getenv("IRON_SCHED_OLD") == nullptr);
    const long long VETA = (long long)env_d("IRON_SCHED_VETA", 500);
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

    std::vector<int> A; A.reserve(g_freeA.size());
    for (auto& kv : g_freeA) A.push_back(kv.first);
    std::sort(A.begin(), A.end());

    const bool gmatch = (getenv("IRON_MATCH_OFF") == nullptr);
    const int PAIR_K = (int)env_d("IRON_MATCH_K", 16);
    std::vector<std::tuple<long long,int,int>> pairs;
    if (gmatch) pairs.reserve(A.size() * (size_t)PAIR_K);
    std::vector<std::pair<long long,int>> ptop;

    std::vector<int> cand; cand.reserve(CAND_CAP * 2);
    int processed = 0;
    for (int a : A) {
        if ((++processed & 63) == 0 && std::chrono::steady_clock::now() > endtime) break;
        if (a >= (int)env->curr_states.size()) continue;
        int aloc = env->curr_states[a].location;
        int aori = env->curr_states[a].orientation; if (aori < 0) aori = 0;
        int acomp = oracle::component(aloc);
        if (acomp < 0) continue;
        int agi = (aloc / COLS) / G, agj = (aloc % COLS) / G;

        cand.clear();
        for (int r = 0; r <= MAX_RING && (int)cand.size() < CAND_CAP; ++r) {
            int lo_i = agi - r, hi_i = agi + r, lo_j = agj - r, hi_j = agj + r;
            for (int gi = lo_i; gi <= hi_i; ++gi) {
                if (gi < 0 || gi >= GR) continue;
                bool edge_row = (gi == lo_i || gi == hi_i);
                for (int gj = lo_j; gj <= hi_j; ++gj) {
                    if (gj < 0 || gj >= GC) continue;
                    if (!edge_row && gj != lo_j && gj != hi_j) continue;
                    for (int idx : bucket[(size_t)gi * GC + gj]) {
                        if (!avail[idx] || fcomp[idx] != acomp) continue;
                        cand.push_back(idx);
                        if ((int)cand.size() >= CAND_CAP * 2) break;
                    }
                }
            }
        }
        if (cand.empty()) continue;

        if (gmatch) {
            ptop.clear();
            for (int idx : cand) {
                long long eta = oracle::chain_eta(aloc, aori, ftask[idx], env);
                if (eta >= oracle::INF) continue;
                int c = ffirst[idx];
                int hi = (c / COLS) / HEAT_G, hj = (c % COLS) / HEAT_G;
                int occ = occupancy[(size_t)hi * HEAT_GC + hj];
                int congestion = 0;
                if (occ > 8) congestion = std::min(6, (occ - 8 + 2) / 3);
                long long score = eta + congestion;
                if (use_virtual && eta > reserved[idx]) score += 1000000000LL;
                ptop.push_back(std::make_pair(score, idx));
            }
            if ((int)ptop.size() > PAIR_K) {
                std::partial_sort(ptop.begin(), ptop.begin() + PAIR_K, ptop.end());
                ptop.resize(PAIR_K);
            }
            for (auto& pr : ptop) pairs.push_back(std::make_tuple(pr.first, a, pr.second));
            continue;
        }

        long long best = oracle::INF; int besti = -1;
        long long bestScore = oracle::INF;
        long long bestAny = oracle::INF; int bestiAny = -1;
        long long bestAnyScore = oracle::INF;
        for (int idx : cand) {
            long long eta = oracle::chain_eta(aloc, aori, ftask[idx], env);
            if (eta >= oracle::INF) continue;
            int c = ffirst[idx];
            int hi = (c / COLS) / HEAT_G, hj = (c % COLS) / HEAT_G;
            int occ = occupancy[(size_t)hi * HEAT_GC + hj];
            int congestion = 0;
            if (occ > 8) congestion = std::min(6, (occ - 8 + 2) / 3);
            long long score = eta + congestion;
            if (score < bestAnyScore) {
                bestAnyScore = score; bestAny = eta; bestiAny = idx;
            }
            if (use_virtual && eta > reserved[idx]) continue;
            if (score < bestScore) {
                bestScore = score; best = eta; besti = idx;
            }
        }
        if (besti < 0) { besti = bestiAny; best = bestAny; }
        if (besti < 0 || best >= oracle::INF) continue;

        int t = ftask[besti];
        proposed_schedule[a] = t;
        avail[besti] = 0;
        g_freeT.erase(t);
        g_freeA.erase(a);
    }
    if (gmatch && !pairs.empty()) {
        std::sort(pairs.begin(), pairs.end());
        for (auto& pt : pairs) {
            const int a = std::get<1>(pt), idx = std::get<2>(pt);
            if (!avail[idx]) continue;
            if (g_freeA.find(a) == g_freeA.end()) continue;
            proposed_schedule[a] = ftask[idx];
            avail[idx] = 0;
            g_freeT.erase(ftask[idx]);
            g_freeA.erase(a);
        }
    }
}

}

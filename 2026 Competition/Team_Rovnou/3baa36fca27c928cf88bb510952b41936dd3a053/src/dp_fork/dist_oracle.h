#pragma once

// DistanceOracle: exact distances for LARGE maps, killing the Manhattan
// fallback (P0a of the large-map plan).
//
// Measured motivation (2026-06-11 anatomy): is_large_map (>90k cells) makes
// every heuristic Manhattan. On orz900d (9.9% walkable maze) Manhattan
// detour is mean 2.0x / p90 3.4x and flow A* expands 31-85% of ALL walkable
// cells per search (~20ms), capping guide-path replans near demand; on iron
// (3.44M cells) worst searches expand 591k nodes (278x path length), eat the
// whole episode budget, and leave >=90% of 10,000 agents wall-blind.
//
// Design (memory/preprocess arithmetic in the plan):
//  - cell -> walkable-index remap (int32 map-sized) built once.
//  - Per-goal flat uint16 tables over walkable cells only (orz 193KB/goal,
//    iron 4.4MB/goal), built on demand by plain BFS (orz ~0.3ms, iron ~7ms)
//    and held in an LRU bounded by LORR_DIST_MB (default 3072MB; the eval
//    box has 128GiB and a 30-minute preprocess window).
//  - ALT landmarks (default 16, farthest-point selection, uint16 tables)
//    give a goal-free lower bound max_l |d_l(a)-d_l(b)| for queries whose
//    goal table is not cached (admissible, >= Manhattan in mazes).
//  - dist() = exact when the goal table is (or becomes) cached, else
//    max(ALT, Manhattan). Single-threaded use only (scheduler + planner
//    share the worker thread; the executor never calls this).
//
// Gated by LORR_ORACLE=off (unset => ON). Solver-owned file: legal in
// combined track via dp_fork and in scheduler track via TaskScheduler.cpp.

#include <chrono>
#include <algorithm>
#include <climits>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <list>
#include <mutex>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <string>

#include <iostream>

#include "SharedEnv.h"
#include "alt_subset.h"
#include "goal_lock_registry.h"
#include "gpu_dist.h"  // GPU/CPU-twin multi-source BFS distance backbone
#include "allpairs_oracle.h"  // exact all-pairs tier (LORR_ALLPAIRS, P0)
#include "h0_probe.h"
#include "map_config.h"  // GPU/CPU-twin multi-source BFS distance backbone

namespace DPFork {
namespace DistOracle {

constexpr uint16_t kUnreach = 0xFFFF;
constexpr size_t kGoalBfsDefaultLruTables = 512;

// ============================================================================
// DIAGNOSTIC SCAFFOLD (LORR_GPU_DIST_DEBUG, default OFF). Zero behavioural
// change: only reads counters and prints to stderr. Used to root-cause the
// iron GPU-on throughput collapse (hyp A wrong-distances / B budget-starve /
// C exact-harmful). Remove or keep gated; never alters distances or control
// flow. See investigation notes.
// ============================================================================
inline bool debug_on() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_GPU_DIST_DEBUG");
        return p != nullptr && p[0] != '0' && p[0] != '\0';
    }();
    return v;
}

struct DebugCounters {
    long long tier_active_queries = 0;   // goal_table calls hitting iron tier
    long long fields_built = 0;          // build_field_batch sources built
    long long batch_calls = 0;           // build_field_batch invocations
    long long cache_hits = 0;            // goal_table hash hit
    long long cache_misses = 0;          // goal_table hash miss (iron tier)
    long long manhattan_fallbacks = 0;   // goal_table -> nullptr (knob off)
    long long build_budget_cut = 0;      // batch truncated by clock
    long long ground_truth_checks = 0;   // query-vs-BFS samples taken
    long long ground_truth_mismatch = 0; // samples that disagreed
    double total_build_ms = 0.0;         // wall spent inside build_field_batch
    // STEP1 sample log: first few (goal, from, oracle_val, bfs_val).
    int samples_logged = 0;
};
inline DebugCounters& dbg() { static DebugCounters c; return c; }

inline void dbg_dump(const char* tag) {
    if (!debug_on()) return;
    DebugCounters& c = dbg();
    std::cerr << "[GPUDIST_DBG " << tag << "] tier_q=" << c.tier_active_queries
              << " batch_calls=" << c.batch_calls
              << " fields_built=" << c.fields_built
              << " cache_hits=" << c.cache_hits
              << " cache_miss=" << c.cache_misses
              << " manh_fallback=" << c.manhattan_fallbacks
              << " budget_cut=" << c.build_budget_cut
              << " build_ms=" << c.total_build_ms
              << " gt_checks=" << c.ground_truth_checks
              << " gt_mismatch=" << c.ground_truth_mismatch << std::endl;
}

// Above this walkable-cell count a per-goal table build (full BFS) costs as
// much as the search it accelerates (iron: 2.2M cells ~50-70ms vs ~40ms
// Manhattan A*), and task goals are ~unique so builds never amortize.
// A* then uses the ALT bound per node instead (O(landmarks), zero build);
// exact tables are still served when already cached (repeat goals).
constexpr int kExactTableWalkableLimit = 300000;

// Effective limit. Normally the constexpr above; a test hook can lower it so
// a small synthetic map exercises the iron-scale (>limit) code paths without
// allocating a 2.2M-cell map. Production never sets this (stays at default).
inline int& exact_table_limit() {
    static int v = kExactTableWalkableLimit;
    return v;
}

struct AltQStats {
    long long queries = 0;
    long long subset_selects = 0;
    long long plateau_samples = 0;
    long long plateau_hits = 0;
};

struct State {
    int rows = 0, cols = 0, cells = 0, walkable = 0;
    std::vector<int32_t> widx;            // cell -> walkable index, -1 = wall
    std::vector<int32_t> wcell;           // walkable index -> cell
    std::vector<std::vector<uint16_t>> lm;  // landmark tables [k][walkable]
    std::unordered_map<int, std::vector<uint16_t>> goal_tables;
    std::list<int> lru;                   // goal cells, most-recent front
    std::unordered_map<int, std::list<int>::iterator> lru_pos;
    size_t budget_tables = 0;             // max cached goal tables
    size_t max_budget_tables = 0;         // admission ceiling; keeps base cap
    bool ready = false;
    // O1C v3 background prefetch (goal_bfs_prefetch.h): guards goal_tables/
    // lru/lru_pos/pinned/prefetch_unread against concurrent worker-thread
    // mutation. Held only for SHORT critical sections (LRU touch, evict+
    // insert); the BFS build itself always runs outside this lock. A no-op
    // (never even attempted) when goal_bfs_prefetch_enabled() is false, so
    // the single-threaded contract is unchanged when the feature is off.
    std::mutex cache_mu;
    // Goals a background worker inserted that the planner has not yet read
    // via goal_table() -- protected from LRU eviction (see evict_for) until
    // consumed. Bounded to 50% of budget_tables (pin cap) to avoid starving
    // ordinary cache turnover; entries beyond the cap are cached but NOT
    // pinned (still tracked in prefetch_unread for the evicted_before_use
    // metric only).
    std::unordered_set<int> pinned;
    std::unordered_set<int> prefetch_unread;
    long long prefetch_evicted_before_use = 0;
    // Shipped all-pairs artifact (S1): mmap'd read-only, O(1) exact lookups.
    const uint16_t* ap = nullptr;         // walkable x walkable, [goal][from]
    size_t ap_len = 0;                    // mapped bytes (for munmap)
    // Iron-scale GPU/CPU-twin field tier (T-iron). `pending` holds goal cells
    // that recently MISSED the cache (queued by warm_goals()) so ONE
    // GpuDist::build_distance_fields call can amortize the GPU launch / CPU
    // level-sync sweep across a BATCH of sources. Built fields land in
    // goal_tables (walkable-indexed) so EVERY downstream consumer (search.cpp
    // row/table_lookup, epibt_core, dist()) is served unchanged — they keep
    // calling ap_row/goal_table exactly as today. Empty until a producer calls
    // warm_goals(); a build with an empty queue degrades to a batch of one
    // (the must_have goal), which is still exact, just unamortized.
    std::vector<int> pending;             // goal cells queued for batch build
    int gpu_batch = 0;                    // batch size (env LORR_GPU_BATCH)
    // Per-step field-build budget (T-iron). Reset once per planning step via
    // begin_step(); goal_table stops triggering NEW exact-field builds once the
    // cumulative wall time spent building fields THIS step exceeds the cap, and
    // serves Manhattan for the rest (== gpu_dist=off behaviour). Caps the time
    // a step can steal from the planner. 0 cap (env <=0) disables the gate.
    double step_build_ms = 0.0;           // ms spent in builds this step
    long long step_build_cap_ms = 0;      // per-step cap (LORR_GPU_DIST_STEP_MS)
    AltSubset::AgentGoalCache alt_subset_cache;
    AltQStats altq;
    long long last_init_ms = 0;
};

inline State& st() { static State s; return s; }
// Measured on iron-mini 10,000 ticks: ALT-per-node A* scored 294 vs 1,910
// stock Manhattan (6.5x WORSE). Iron's Manhattan detour median is 1.02 —
// h QUALITY was never its problem — while alt_h costs 16 random reads
// across 16 separate 4.4MB tables per node (cache disaster), so search
// throughput and guide-path coverage collapsed. Above the limit ALL
// query paths therefore stay on stock Manhattan until a cheap exact
// source exists (GPU-built tables). Within the limit (orz: 96.6k
// walkable), exact tables + ALT measured +10.4% at 3,000 ticks.
// Per-map ALT unseal (set from planner init off map_config.alt_fallback).
inline bool& map_alt_fallback_ref() {
    static bool v = false;
    return v;
}

inline bool alt_queries_enabled() {
    // Priority: LORR_H0 (probe) > LORR_ALT on/off (A/B kill switch) >
    // map_config alt_fallback pin > exact-table tier (orz-class default).
    // iron ships the pin: +10.26% @proxy 3000t 12/12 (2026-07-03).
    if (DPFork::H0Probe::h0_enabled()) return true;
    const int env = DPFork::H0Probe::alt_env_tristate();
    if (env == 1) return true;
    if (env == 0) return false;
    if (map_alt_fallback_ref()) return true;
    return st().walkable <= exact_table_limit();
}

// T-iron tier gate: exact GPU/CPU-twin distance FIELDS engage ONLY above the
// exact-table limit (iron scale) AND only when the LORR_GPU_DIST knob is on
// (GpuDist::enabled()). Below the limit the orz/small-map lazy tables already
// win (+10.4%) and stay UNCHANGED; with the knob off iron behaves exactly as
// today (returns nullptr -> Manhattan). GpuDist::build_distance_fields itself
// dispatches GPU when a device is present, else the CPU twin (so this is an
// exact CPU batched-BFS field builder on no-GPU boxes, fast GPU fields on the
// eval A10G).
inline bool gpu_field_tier_active() {
    return st().walkable > exact_table_limit() && GpuDist::enabled();
}

// Per-call wall-clock cap for a CPU-twin field build (the GPU path is fast and
// effectively unbounded by this). Clock-gates the build like the existing lazy
// path so a slow CPU batch never blows the episode budget: when exceeded mid-
// batch we stop and serve Manhattan for the un-built goals this call. Override
// via LORR_GPU_DIST_BUILD_MS (default 8ms — one iron CPU-twin field is ~7ms;
// the GPU path ignores this since it finishes in well under a ms).
inline long long build_budget_ms() {
    static const long long v = [] {
        const char* p = std::getenv("LORR_GPU_DIST_BUILD_MS");
        return p != nullptr ? std::atoll(p) : 8LL;
    }();
    return v;
}

// Per-step cumulative build budget (ms). One iron GPU field is ~394ms on a
// 2060 (level-sync BFS over a high-diameter maze), so a handful of fields can
// blow a ~1s plan step (measured collapse: 334 -> 2 tasks @2000t). Default
// 50ms: serve at most ~one exact field per step, fall back to Manhattan after
// that. <=0 disables the gate (unbounded, the pre-fix behaviour). Independent
// of build_budget_ms (which gates a single batch and is dead while
// warm_goals has no producer).
inline long long step_build_cap_ms() {
    static const long long v = [] {
        const char* p = std::getenv("LORR_GPU_DIST_STEP_MS");
        return p != nullptr ? std::atoll(p) : 50LL;
    }();
    return v;
}

// Reset the per-step build budget. Call once at the top of each planning step
// (planner.cpp plan()). Cheap; safe to call when the tier is inactive.
inline void begin_step() {
    State& s = st();
    s.step_build_ms = 0.0;
    s.step_build_cap_ms = step_build_cap_ms();
}

inline bool enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_ORACLE");
        return !(p != nullptr && (std::strcmp(p, "off") == 0 ||
                                  std::strcmp(p, "0") == 0));
    }();
    return v;
}

inline bool goal_bfs_enabled() {
    const char* p = std::getenv("LORR_GOAL_BFS");
    return p != nullptr && (std::strcmp(p, "on") == 0 ||
                            std::strcmp(p, "1") == 0);
}

// LORR_GOAL_BFS_PREFETCH gate (O1C v3, docs/O1C_V3_BG_PREFETCH_PLAN.md). The
// ONE gate for the whole feature: true only when the raw env requests it AND
// the LORR_GOAL_BFS prerequisite is on (prefetch feeds exactly the exact-table
// tier that knob controls). goal_table()'s hot lookup path consults this SAME
// function to decide whether to pay for any locking at all, and
// goal_bfs_prefetch.h's own enabled() delegates here too -- so the worker-pool
// lifecycle and the lookup-side locking can never disagree (a duplicated
// reimplementation here is exactly the class of bug the codebase's other REAL
// gate comments warn about). Deliberately UNCACHED (mirrors goal_bfs_enabled()
// just above, not the cached alt_k()-style gates): tests toggle this env var
// across sequential test functions within one process, which a cached static
// would freeze at its first-seen value.
inline bool goal_bfs_prefetch_enabled() {
    const char* p = std::getenv("LORR_GOAL_BFS_PREFETCH");
    const bool requested = p != nullptr && (std::strcmp(p, "on") == 0 ||
                                            std::strcmp(p, "1") == 0);
    if (requested && !goal_bfs_enabled()) {
        static bool warned = false;
        if (!warned) {
            warned = true;
            std::cerr << "[DistOracle] LORR_GOAL_BFS_PREFETCH=on requires "
                         "LORR_GOAL_BFS=on; ignoring (no-op)." << std::endl;
        }
        return false;
    }
    return requested;
}

inline size_t goal_bfs_lru_target_tables(const SharedEnvironment* env) {
    int active_agents = 0;
    if (env != nullptr && env->num_of_agents > 0) {
        active_agents = env->num_of_agents;
        const int cap = effective_cap_agents(identify_map(env),
                                             env->num_of_agents);
        if (cap > 0) active_agents = std::min(active_agents, cap);
    }
    const size_t active = static_cast<size_t>(std::max(0, active_agents));
    const size_t scaled = (active * 3 + 1) / 2;  // ceil(active * 1.5)
    return std::max(kGoalBfsDefaultLruTables, scaled);
}

// Full init used by BOTH entry points (TaskScheduler initializes FIRST —
// Entry.cpp:13 — so a planner-only wiring is dead code behind the !ready
// guard; that exact class of break made LORR_ALT_K configure 64 while 16
// were built, and left the shipped iron ALT pin unset. 2026-07-03.)
inline void init_full(const SharedEnvironment* env);

inline int alt_k() {
    static const int v = [] {
        const char* p = std::getenv("LORR_ALT_K");
        int k = p != nullptr ? std::atoi(p) : 16;
        if (k <= 0) k = 16;
        return std::max(1, std::min(k, 128));
    }();
    return v;
}

inline const char* alt_selection_name() {
    static const char* v = [] {
        const char* p = std::getenv("LORR_ALT_SEL");
        return p != nullptr && std::strcmp(p, "mix") == 0 ? "mix" : "fp";
    }();
    return v;
}

inline bool alt_selection_mix() {
    return std::strcmp(alt_selection_name(), "mix") == 0;
}

inline bool altq_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_PROG_LOG");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

// Candidate rollouts execute the same heuristic code as the live planner but
// must not write the process-global ALTQ diagnostics. Keeping this switch
// thread-local preserves live/main-thread accounting while making speculative
// workers read-only with respect to DistOracle::State.
inline bool& altq_recording_ref() {
    static thread_local bool enabled = true;
    return enabled;
}

inline bool altq_recording_enabled() {
    return altq_recording_ref();
}

class ScopedAltQRecording {
public:
    explicit ScopedAltQRecording(bool enabled)
        : previous_(altq_recording_ref()) {
        altq_recording_ref() = enabled;
    }

    ~ScopedAltQRecording() {
        altq_recording_ref() = previous_;
    }

    ScopedAltQRecording(const ScopedAltQRecording&) = delete;
    ScopedAltQRecording& operator=(const ScopedAltQRecording&) = delete;

private:
    bool previous_;
};

inline void reset_altq_episode() {
    st().altq = AltQStats{};
}

inline void record_alt_query(bool selected_subset) {
    if (!altq_recording_enabled()) return;
    State& s = st();
    ++s.altq.queries;
    if (selected_subset) ++s.altq.subset_selects;
}

inline void record_alt_plateau(bool plateau) {
    if (!altq_recording_enabled()) return;
    State& s = st();
    ++s.altq.plateau_samples;
    if (plateau) ++s.altq.plateau_hits;
}

inline void emit_altq_log(std::ostream& out, int tick) {
    const State& s = st();
    out << "[ALTQ]"
        << " tick=" << tick
        << " queries=" << s.altq.queries
        << " subset_selects=" << s.altq.subset_selects
        << " plateau_samples=" << s.altq.plateau_samples
        << " plateau_hits=" << s.altq.plateau_hits
        << " init_ms=" << s.last_init_ms
        << '\n';
}

inline int manhattan(const SharedEnvironment* env, int a, int b) {
    int r1 = a / env->cols, c1 = a % env->cols;
    int r2 = b / env->cols, c2 = b % env->cols;
    return std::abs(r1 - r2) + std::abs(c1 - c2);
}

// Plain BFS from src over walkable cells into a flat uint16 table.
inline void bfs_into(const SharedEnvironment* env, int src,
                     std::vector<uint16_t>& out) {
    State& s = st();
    out.assign(s.walkable, kUnreach);
    if (src < 0 || src >= s.cells || s.widx[src] < 0) return;
    std::deque<int> q;  // stores cell ids
    out[s.widx[src]] = 0;
    q.push_back(src);
    const int cols = s.cols;
    const int moves[4] = {1, -1, cols, -cols};
    while (!q.empty()) {
        const int cur = q.front();
        q.pop_front();
        const uint16_t dc = out[s.widx[cur]];
        const int col = cur % cols;
        for (int m = 0; m < 4; ++m) {
            if (m == 0 && col == cols - 1) continue;
            if (m == 1 && col == 0) continue;
            const int nxt = cur + moves[m];
            if (nxt < 0 || nxt >= s.cells) continue;
            const int32_t wi = s.widx[nxt];
            if (wi < 0 || out[wi] != kUnreach) continue;
            out[wi] = static_cast<uint16_t>(dc + 1);
            q.push_back(nxt);
        }
    }
}

inline int walkable_degree(const SharedEnvironment* env, int cell) {
    State& s = st();
    const int cols = s.cols;
    const int col = cell % cols;
    const int moves[4] = {1, -1, cols, -cols};
    int degree = 0;
    for (int m = 0; m < 4; ++m) {
        if (m == 0 && col == cols - 1) continue;
        if (m == 1 && col == 0) continue;
        const int next = cell + moves[m];
        if (next < 0 || next >= s.cells) continue;
        if (env->map[next] == 0) ++degree;
    }
    return degree;
}

inline int choose_next_landmark_seed(const SharedEnvironment* env,
                                     const std::vector<uint16_t>& mindist,
                                     bool mix_tiebreak) {
    State& s = st();
    int far_i = 0;
    uint16_t far_d = 0;
    int far_degree = -1;
    for (int i = 0; i < s.walkable; ++i) {
        const uint16_t d = mindist[static_cast<std::size_t>(i)];
        if (d == kUnreach) continue;
        const int degree = mix_tiebreak
            ? walkable_degree(env, s.wcell[static_cast<std::size_t>(i)])
            : -1;
        if (d > far_d ||
            (mix_tiebreak && d == far_d && degree > far_degree)) {
            far_d = d;
            far_i = i;
            far_degree = degree;
        }
    }
    return s.wcell[static_cast<std::size_t>(far_i)];
}

// Try to mmap a shipped all-pairs artifact from file_storage_path
// (format written by tools/build_dist_artifact.cpp). Returns true on
// success. Wrong-map or absent files are ignored silently — runtime
// behavior then falls back to lazily built tables / Manhattan.
inline bool load_artifact(const SharedEnvironment* env) {
    State& s = st();
    if (s.ap != nullptr) { munmap(const_cast<uint16_t*>(s.ap) - 0, s.ap_len); s.ap = nullptr; }
    if (env->file_storage_path.empty()) return false;
    std::string path = env->file_storage_path + "/dist_ap_" +
                       std::to_string(env->rows) + "x" +
                       std::to_string(env->cols) + "_" +
                       std::to_string(s.walkable) + ".bin";
    int fd = open(path.c_str(), O_RDONLY);
    if (fd < 0) return false;
    struct stat sb;
    const size_t expect = 24 + 4ULL * s.walkable +
                          2ULL * s.walkable * s.walkable;
    if (fstat(fd, &sb) != 0 || static_cast<size_t>(sb.st_size) != expect) {
        close(fd);
        std::cerr << "[DistOracle] artifact size mismatch, ignoring: " << path
                  << std::endl;
        return false;
    }
    void* base = mmap(nullptr, expect, PROT_READ, MAP_PRIVATE, fd, 0);
    close(fd);
    if (base == MAP_FAILED) return false;
    const char* bytes = static_cast<const char*>(base);
    if (std::memcmp(bytes, "LORRDST1", 8) != 0) { munmap(base, expect); return false; }
    uint32_t hdr[4];
    std::memcpy(hdr, bytes + 8, 16);
    if (hdr[0] != static_cast<uint32_t>(env->rows) ||
        hdr[1] != static_cast<uint32_t>(env->cols) ||
        hdr[2] != static_cast<uint32_t>(s.walkable) || hdr[3] != 1) {
        munmap(base, expect);
        return false;
    }
    s.ap = reinterpret_cast<const uint16_t*>(bytes + 24 + 4ULL * s.walkable);
    s.ap_len = expect;
    std::cerr << "[DistOracle] all-pairs artifact mapped: " << path << std::endl;
    return true;
}

// Build remap + landmark tables. Cheap (orz ~16ms, iron ~16x50ms) — call
// from initialize(); safe to call again (rebuilds).
inline void init(const SharedEnvironment* env, int num_landmarks,
                 long long budget_mb_default) {
    const auto init_start = std::chrono::steady_clock::now();
    State& s = st();
    s.rows = env->rows; s.cols = env->cols; s.cells = env->rows * env->cols;
    s.widx.assign(s.cells, -1);
    s.wcell.clear();
    for (int c = 0; c < s.cells; ++c) {
        if (env->map[c] == 0) {
            s.widx[c] = static_cast<int32_t>(s.wcell.size());
            s.wcell.push_back(c);
        }
    }
    s.walkable = static_cast<int>(s.wcell.size());
    // P0 exact all-pairs build (LORR_ALLPAIRS, default OFF). Runs inside the
    // preprocess window: W BFS sweeps striped over hw threads (orz ~96.6k
    // sources, ~9.3 GB uint16 triangle). Synchronous by design — the eval
    // grants 30 min preprocess and queries must not race the build.
    if (AllPairs::enabled() && !AllPairs::state().ready) {
        const unsigned hw = std::thread::hardware_concurrency();
        AllPairs::build(AllPairs::state(), s.rows, s.cols,
                        [&](int c) { return env->map[c] != 0; },
                        hw > 2 ? static_cast<int>(hw) - 1 : 1);
        std::cerr << "[AllPairs] built W=" << AllPairs::state().W
                  << " tri_bytes="
                  << AllPairs::state().tri.size() * sizeof(std::uint16_t)
                  << std::endl;
    }
    s.goal_tables.clear(); s.lru.clear(); s.lru_pos.clear();
    s.pending.clear();
    s.pinned.clear(); s.prefetch_unread.clear();
    s.prefetch_evicted_before_use = 0;
    s.alt_subset_cache.clear();

    // T-iron batch size: how many sources one build_distance_fields call
    // processes. Larger amortizes the GPU launch / CPU level-sync sweep over
    // more goals but raises latency + transient peak memory per build. Default
    // 32 (iron: 32 x 4.4MB = 141MB transient, well within LORR_DIST_MB).
    s.gpu_batch = 32;
    if (const char* p = std::getenv("LORR_GPU_BATCH")) {
        const int b = std::atoi(p);
        if (b > 0) s.gpu_batch = b;
    }

    long long budget_mb = budget_mb_default;
    if (const char* p = std::getenv("LORR_DIST_MB")) budget_mb = std::atoll(p);
    const long long per_table = std::max<long long>(1, 2LL * s.walkable);
    const size_t memory_budget_tables = static_cast<size_t>(
        std::max<long long>(1, (budget_mb * 1024 * 1024) / per_table));
    s.budget_tables = memory_budget_tables;
    if (goal_bfs_enabled()) {
        s.budget_tables = goal_bfs_lru_target_tables(env);
    }
    s.max_budget_tables = std::max(memory_budget_tables, s.budget_tables);

    // Farthest-point landmark selection seeded at the first walkable cell.
    s.lm.clear();
    if (s.walkable == 0 || num_landmarks <= 0) {
        s.ready = true;
        s.last_init_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - init_start).count();
        return;
    }
    std::vector<uint16_t> mindist(s.walkable, kUnreach);
    int seed = s.wcell[0];
    const int mix_start = std::max(1, num_landmarks / 2);
    for (int k = 0; k < num_landmarks; ++k) {
        s.lm.emplace_back();
        bfs_into(env, seed, s.lm.back());
        const std::vector<uint16_t>& t = s.lm.back();
        for (int i = 0; i < s.walkable; ++i) {
            const uint16_t d = t[i];
            if (d != kUnreach && d < mindist[i]) mindist[i] = d;
        }
        seed = choose_next_landmark_seed(
            env, mindist, alt_selection_mix() && k + 1 >= mix_start);
    }
    s.ready = true;
    load_artifact(env);
    s.last_init_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - init_start).count();
}

inline void init_full_impl(const SharedEnvironment* env);

inline void resize_alt_subset_cache(int agents) {
    st().alt_subset_cache.resize(agents);
}

// ALT lower bound (admissible): max over landmarks of |d_l(a) - d_l(b)|,
// floored at Manhattan.
inline int alt_h(const SharedEnvironment* env, int a, int b) {
    // Exact all-pairs tier (allpairs_oracle.h, LORR_ALLPAIRS, default OFF):
    // O(1) single read replaces the 16-landmark lower bound with the TRUE
    // walkable distance — the P0 oracle-starvation experiment. OFF or not
    // ready -> the incumbent ALT path below, byte-identical.
    if (AllPairs::enabled()) {
        const int d = AllPairs::query(AllPairs::state(), a, b);
        if (d >= 0) return d;
    }
    State& s = st();
    int best = manhattan(env, a, b);
    if (!s.ready || a < 0 || b < 0 || a >= s.cells || b >= s.cells) return best;
    const int32_t wa = s.widx[a], wb = s.widx[b];
    if (wa < 0 || wb < 0) return best;
    record_alt_query(false);
    for (const auto& t : s.lm) {
        const uint16_t da = t[wa], db = t[wb];
        if (da == kUnreach || db == kUnreach) continue;
        const int diff = da > db ? da - db : db - da;
        if (diff > best) best = diff;
    }
    return best;
}

inline int alt_h_agent(const SharedEnvironment* env, int agent, int a, int b) {
    if (!AltSubset::enabled() || agent < 0) return alt_h(env, a, b);
    State& s = st();
    int best = manhattan(env, a, b);
    if (!s.ready || a < 0 || b < 0 || a >= s.cells || b >= s.cells) return best;
    const int32_t wa = s.widx[a], wb = s.widx[b];
    if (wa < 0 || wb < 0) return best;
    const int before = s.alt_subset_cache.selection_count(agent);
    const AltSubset::Subset& subset =
        s.alt_subset_cache.ensure_from_tables(
            agent, a, b, s.lm, wa, wb, AltSubset::kMaxSubset);
    record_alt_query(s.alt_subset_cache.selection_count(agent) > before);
    return std::max(
        best,
        AltSubset::bound_from_tables(s.lm, wa, wb, subset));
}

// O(1) exact lookup against the shipped artifact; -1 when unavailable.
inline int ap_dist(int from, int to) {
    State& s = st();
    if (s.ap == nullptr) return -1;
    const int32_t wf = (from >= 0 && from < s.cells) ? s.widx[from] : -1;
    const int32_t wt = (to >= 0 && to < s.cells) ? s.widx[to] : -1;
    if (wf < 0 || wt < 0) return -1;
    const uint16_t d = s.ap[static_cast<size_t>(wt) * s.walkable + wf];
    return d == kUnreach ? -1 : static_cast<int>(d);
}

// Row pointer into the artifact for per-search O(1) lookups (same shape
// as a lazily built goal table).
inline const uint16_t* ap_row(int goal) {
    State& s = st();
    if (s.ap == nullptr) return nullptr;
    const int32_t wg = (goal >= 0 && goal < s.cells) ? s.widx[goal] : -1;
    if (wg < 0) return nullptr;
    return s.ap + static_cast<size_t>(wg) * s.walkable;
}

// Evict LRU victims until there is room for `incoming` new tables. Skips
// pinned goals (background-prefetched, not yet consumed by the planner's
// first read -- see prefetch_insert/goal_table) so a table can never be
// evicted before it was ever used; when every remaining table is pinned,
// stops rather than evicting one (a starvation escape hatch that should not
// trigger in practice since the pin cap is bounded to 50% of budget_tables).
// Reduces to the original back()-pop loop when s.pinned is empty (always true
// when the prefetch feature is off), so eviction order/behavior is unchanged
// there.
inline void evict_for(State& s, size_t incoming) {
    while (s.goal_tables.size() + incoming > s.budget_tables &&
           !s.lru.empty()) {
        auto victim_it = s.lru.end();
        for (auto it = s.lru.rbegin(); it != s.lru.rend(); ++it) {
            if (s.pinned.find(*it) == s.pinned.end()) {
                victim_it = std::next(it).base();
                break;
            }
        }
        if (victim_it == s.lru.end()) break;  // everything left is pinned
        const int victim = *victim_it;
        s.lru.erase(victim_it);
        s.lru_pos.erase(victim);
        s.goal_tables.erase(victim);
        s.pinned.erase(victim);
        if (s.prefetch_unread.erase(victim) > 0) {
            ++s.prefetch_evicted_before_use;
        }
    }
}

// Insert a freshly built walkable-indexed table into the LRU cache (front).
inline std::vector<uint16_t>& cache_table(State& s, int goal,
                                          std::vector<uint16_t>&& tab) {
    std::vector<uint16_t>& slot = s.goal_tables[goal];
    slot = std::move(tab);
    s.lru.push_front(goal);
    s.lru_pos[goal] = s.lru.begin();
    return slot;
}

// O1C v3 background-worker publish path (goal_bfs_prefetch.h). Distinct from
// goal_table() (the synchronous lookup+build path called from the planner
// thread): a worker computes `table` OFF any lock (BFS is embarrassingly
// parallel across independent goals), then calls this to publish it under a
// SHORT critical section. No-op (returns false) if `goal` is already cached --
// the planner or another worker won the race, so two producers targeting the
// same goal always dedupe to ONE cached table. Newly inserted tables are
// PINNED (protected from eviction, see evict_for) until the planner's first
// goal_table() read consumes the pin, unless the pin cap (50% of
// budget_tables) is already saturated -- a starvation guard, not a
// correctness requirement.
inline bool prefetch_insert(int goal, std::vector<uint16_t>&& table) {
    State& s = st();
    if (!s.ready || goal < 0 || goal >= s.cells || s.widx[goal] < 0)
        return false;
    std::lock_guard<std::mutex> lock(s.cache_mu);
    if (s.goal_tables.count(goal)) return false;
    evict_for(s, 1);
    cache_table(s, goal, std::move(table));
    s.prefetch_unread.insert(goal);
    if (s.pinned.size() < s.budget_tables / 2) s.pinned.insert(goal);
    return true;
}

// Read-only peek used by prefetch workers to skip a goal someone else already
// cached, without paying for the per-goal build lock. An optimization only --
// prefetch_insert() re-checks under its own lock regardless, so a check-then-
// build-then-insert race here can at worst waste a redundant BFS, never
// corrupt the cache.
inline bool goal_table_cached(int goal) {
    State& s = st();
    std::lock_guard<std::mutex> lock(s.cache_mu);
    return s.goal_tables.count(goal) != 0;
}

struct CacheSnapshot {
    size_t size = 0;
    size_t capacity = 0;
    size_t max_capacity = 0;
};

inline CacheSnapshot goal_table_cache_snapshot() {
    State& s = st();
    std::lock_guard<std::mutex> lock(s.cache_mu);
    return CacheSnapshot{s.goal_tables.size(), s.budget_tables,
                         s.max_budget_tables};
}

// Expand the active-agent-linked LRU target to cover a scheduler working set,
// but never beyond the larger of its existing target and the memory-derived
// LORR_DIST_MB ceiling. This changes only the eviction threshold; it allocates
// no table memory by itself.
inline bool admit_goal_table_working_set(size_t target_tables) {
    State& s = st();
    std::lock_guard<std::mutex> lock(s.cache_mu);
    if (target_tables > s.max_budget_tables) return false;
    s.budget_tables = std::max(s.budget_tables, target_tables);
    return true;
}

// Scheduler-only cached lookup. A miss never calls bfs_into(), and the scalar
// distance is copied while cache_mu is held so no pointer into an evictable
// goal_tables entry escapes the critical section.
inline bool try_cached_distance(const SharedEnvironment* env, int from, int to,
                                int& distance) {
    distance = -1;
    State& s = st();
    if (env == nullptr || !s.ready || from < 0 || from >= s.cells || to < 0 ||
        to >= s.cells) {
        return false;
    }
    const int32_t from_index = s.widx[static_cast<std::size_t>(from)];
    if (from_index < 0 || s.widx[static_cast<std::size_t>(to)] < 0) return false;

    std::lock_guard<std::mutex> lock(s.cache_mu);
    const auto table_it = s.goal_tables.find(to);
    if (table_it == s.goal_tables.end()) return false;
    const uint16_t value =
        table_it->second[static_cast<std::size_t>(from_index)];
    if (value == kUnreach) return false;

    const auto lru_it = s.lru_pos.find(to);
    if (lru_it != s.lru_pos.end()) {
        s.lru.splice(s.lru.begin(), s.lru, lru_it->second);
    }
    s.pinned.erase(to);
    s.prefetch_unread.erase(to);
    distance = static_cast<int>(value);
    return true;
}

// Scheduler-only exact lookup. The all-pairs matrix is immutable after its
// preprocess build, so this path serves the default scan without populating
// or touching the mutable per-goal LRU. When all-pairs is unavailable, retain
// the registered background-prefetch consumer behavior.
inline bool try_ready_exact_distance(const SharedEnvironment* env, int from,
                                     int to, int& distance) {
    distance = -1;
    if (AllPairs::enabled()) {
        const int allpairs_distance =
            AllPairs::query(AllPairs::state(), from, to);
        if (allpairs_distance >= 0) {
            distance = allpairs_distance;
            return true;
        }
    }
    return try_cached_distance(env, from, to, distance);
}

inline bool ready_exact_goal(int goal) {
    if (AllPairs::enabled() &&
        AllPairs::query(AllPairs::state(), goal, goal) == 0) {
        return true;
    }
    return goal_table_cached(goal);
}

// Diagnostic accessor for goal_bfs_prefetch.h's [PREFETCH] log rail.
inline long long prefetch_evicted_before_use() {
    return st().prefetch_evicted_before_use;
}

// T-iron producer: queue goal cells a caller expects to need soon so the next
// on-demand field build can amortize one GpuDist launch over a whole batch.
// No-op below the iron limit / when the tier is off (the orz/small-map lazy
// path builds singly and is already fast). De-dups against the live cache and
// keeps the queue bounded by gpu_batch so it can never grow unboundedly. Safe
// to call with garbage (walls / out-of-range goals are dropped).
inline void warm_goals(const std::vector<int>& goals) {
    State& s = st();
    if (!gpu_field_tier_active()) return;  // dormant unless iron + knob on
    for (const int g : goals) {
        if (static_cast<int>(s.pending.size()) >= s.gpu_batch) break;
        if (g < 0 || g >= s.cells || s.widx[g] < 0) continue;
        if (s.goal_tables.count(g)) continue;     // already exact-cached
        s.pending.push_back(g);
    }
}

// T-iron: build exact distance FIELDS for a batch of goals via the GPU kernel
// (or the CPU twin when no GPU) and cache each as a walkable-indexed table.
// `must_have` is the goal the caller needs THIS call; it is always first in the
// batch so it is built even if the clock budget cuts the batch short. Returns a
// pointer to must_have's cached table, or nullptr if (and only if) the build of
// must_have itself was skipped (out of time) — caller then serves Manhattan.
//
// Field layout bridge: GpuDist returns full-grid (rows*cols) fields; we project
// each to the size-`walkable` uint16 layout produced by bfs_into so EVERY
// downstream lookup (row/table_lookup, dist) is byte-identical to a plain BFS
// table. A grid BFS field is the unique shortest-path metric, so this projected
// table == the bfs_into table cell-for-cell.
inline const std::vector<uint16_t>* build_field_batch(
    const SharedEnvironment* env, int must_have) {
    State& s = st();

    // Assemble the source batch: must_have first, then drain `pending` (goals
    // that missed recently) up to gpu_batch, skipping any already cached.
    std::vector<int> batch;
    batch.reserve(static_cast<size_t>(std::max(1, s.gpu_batch)));
    batch.push_back(must_have);
    while (!s.pending.empty() &&
           static_cast<int>(batch.size()) < s.gpu_batch) {
        const int g = s.pending.back();
        s.pending.pop_back();
        if (g == must_have || s.goal_tables.count(g) ||
            g < 0 || g >= s.cells || s.widx[g] < 0)
            continue;
        batch.push_back(g);
    }

    // Walkable mask in GpuDist's contract (nonzero => walkable), built from the
    // SAME env->map this oracle was init'd from.
    std::vector<uint8_t> walk(static_cast<size_t>(s.cells), 0);
    for (int c = 0; c < s.cells; ++c) walk[c] = (s.widx[c] >= 0) ? 1 : 0;

    // The GPU path is fast (sub-ms); only the CPU twin needs clock-gating, and
    // we gate per-source by building one source per dispatch call so the
    // deadline is honoured mid-batch. (GpuDist has no partial-batch contract;
    // one source per call keeps the fallback safe and the GPU path still
    // collapses each call to a single fast launch.)
    const auto t0 = std::chrono::steady_clock::now();
    const auto deadline =
        t0 + std::chrono::milliseconds(build_budget_ms());
    const std::vector<uint16_t>* requested = nullptr;
    std::vector<std::vector<uint16_t>> fields;
    std::vector<int> one(1);
    if (debug_on()) ++dbg().batch_calls;
    for (size_t b = 0; b < batch.size(); ++b) {
        // must_have (b==0) is always built; later sources honour the clock.
        if (b > 0 && std::chrono::steady_clock::now() >= deadline) {
            if (debug_on()) ++dbg().build_budget_cut;
            break;
        }
        one[0] = batch[b];
        GpuDist::build_distance_fields(s.rows, s.cols, walk, one, fields);
        // Project the full-grid field to the walkable-indexed table layout.
        std::vector<uint16_t> tab(static_cast<size_t>(s.walkable), kUnreach);
        const std::vector<uint16_t>& fld = fields[0];
        for (int wi = 0; wi < s.walkable; ++wi) tab[wi] = fld[s.wcell[wi]];
        if (debug_on()) ++dbg().fields_built;
        // STEP1 GROUND-TRUTH CHECK (hyp A): for the first few sources built,
        // independently recompute a plain BFS field from this same goal and
        // compare a spread of walkable cells against the projected table the
        // planner will actually read. Any mismatch localizes a projection /
        // indexing bug. Off unless LORR_GPU_DIST_DEBUG; bounded so it cannot
        // distort the very budget we are diagnosing (only first 3 builds).
        if (debug_on() && dbg().samples_logged < 3) {
            std::vector<uint16_t> ref;
            bfs_into(env, batch[b], ref);  // independent plain BFS, walkable-idx
            long long checked = 0, mism = 0;
            const int step = std::max(1, s.walkable / 64);  // ~64 probes
            for (int wi = 0; wi < s.walkable; wi += step) {
                ++checked;
                if (tab[wi] != ref[wi]) {
                    ++mism;
                    if (mism <= 5) {
                        std::cerr << "[GPUDIST_DBG MISMATCH] goal=" << batch[b]
                                  << " from_cell=" << s.wcell[wi]
                                  << " oracle=" << tab[wi]
                                  << " bfs=" << ref[wi] << std::endl;
                    }
                }
            }
            dbg().ground_truth_checks += checked;
            dbg().ground_truth_mismatch += mism;
            ++dbg().samples_logged;
            std::cerr << "[GPUDIST_DBG GT] goal=" << batch[b]
                      << " probes=" << checked << " mismatch=" << mism
                      << (mism == 0 ? " OK" : " *** WRONG ***") << std::endl;
        }
        evict_for(s, 1);
        std::vector<uint16_t>& slot = cache_table(s, batch[b], std::move(tab));
        if (batch[b] == must_have) requested = &slot;
    }
    if (debug_on()) {
        const auto t1 = std::chrono::steady_clock::now();
        dbg().total_build_ms +=
            std::chrono::duration<double, std::milli>(t1 - t0).count();
    }
    return requested;
}

inline const std::vector<uint16_t>* goal_table(const SharedEnvironment* env,
                                               int goal) {
    State& s = st();
    if (!s.ready || goal < 0 || goal >= s.cells || s.widx[goal] < 0)
        return nullptr;
    // O1C v3: only pay for any locking when the background prefetch pool can
    // actually be running (see goal_bfs_prefetch_enabled()'s comment) -- when
    // it is off, `locking` is false, the deferred locks below never engage,
    // and s.pinned/s.prefetch_unread stay permanently empty, so this function
    // is byte-identical to the pre-v3 single-threaded implementation.
    const bool locking = goal_bfs_prefetch_enabled();

    // Fast hit path: a short critical section only for the LRU touch + pin-
    // consume (the goal's table already exists; nothing to build).
    {
        std::unique_lock<std::mutex> cache_lock(s.cache_mu, std::defer_lock);
        if (locking) cache_lock.lock();
        auto it = s.goal_tables.find(goal);
        if (it != s.goal_tables.end()) {
            if (debug_on()) ++dbg().cache_hits;
            s.lru.splice(s.lru.begin(), s.lru, s.lru_pos[goal]);
            if (locking) {
                s.pinned.erase(goal);
                s.prefetch_unread.erase(goal);
            }
            return &it->second;
        }
    }
    // Iron-scale: by default never build on demand (see kExactTableWalkable
    // limit) -> nullptr -> Manhattan. But when the GPU/CPU-twin field tier is
    // armed (LORR_GPU_DIST=on), build an exact distance field (batched) instead
    // of leaving the search wall-blind. Default OFF => unchanged. (The GPU
    // tier and goal_bfs_prefetch never co-occur: guide_par_dist_oracle_safe
    // already treats them as mutually-exclusive regimes, and prefetch only
    // ever targets the exact-table tier below, so this branch stays unlocked.)
    if (s.walkable > exact_table_limit()) {
        if (!gpu_field_tier_active()) {
            if (debug_on()) ++dbg().manhattan_fallbacks;
            return nullptr;
        }
        // Per-step budget: once this step has spent its field-build allowance,
        // stop building and serve Manhattan (== gpu_dist=off) so the planner
        // keeps its time budget. cap<=0 disables the gate (unbounded).
        if (s.step_build_cap_ms > 0 &&
            s.step_build_ms >= static_cast<double>(s.step_build_cap_ms)) {
            if (debug_on()) ++dbg().manhattan_fallbacks;
            return nullptr;
        }
        if (debug_on()) { ++dbg().tier_active_queries; ++dbg().cache_misses; }
        const auto t0 = std::chrono::steady_clock::now();
        const std::vector<uint16_t>* r = build_field_batch(env, goal);
        s.step_build_ms += std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - t0).count();
        return r;
    }

    // Exact-table (orz-scale) miss. When a background prefetch worker could
    // be racing on the SAME goal, take the shared per-goal hashed mutex
    // (goal_lock_registry.h, reused from parallel_guide.h) for the WHOLE
    // build+insert so the two producers dedupe to exactly one BFS -- never a
    // redundant build, never a corrupted cache. Re-checks the cache after
    // acquiring the per-goal lock (a worker may have just finished this exact
    // goal while we waited for it).
    if (locking) {
        std::lock_guard<std::mutex> goal_lock(
            detail::goal_locks()[static_cast<std::size_t>(goal) & 1023u]);
        {
            std::lock_guard<std::mutex> cache_lock(s.cache_mu);
            auto it2 = s.goal_tables.find(goal);
            if (it2 != s.goal_tables.end()) {
                if (debug_on()) ++dbg().cache_hits;
                s.lru.splice(s.lru.begin(), s.lru, s.lru_pos[goal]);
                s.pinned.erase(goal);
                s.prefetch_unread.erase(goal);
                return &it2->second;
            }
        }
        std::vector<uint16_t> t;
        bfs_into(env, goal, t);  // OFF any lock -- the expensive part
        std::lock_guard<std::mutex> cache_lock(s.cache_mu);
        evict_for(s, 1);
        std::vector<uint16_t>& slot = cache_table(s, goal, std::move(t));
        return &slot;
    }
    evict_for(s, 1);
    std::vector<uint16_t>& t = s.goal_tables[goal];
    bfs_into(env, goal, t);
    s.lru.push_front(goal);
    s.lru_pos[goal] = s.lru.begin();
    return &t;
}

// Indexed lookup into an artifact row (same contract as table_lookup).
inline int row_lookup(const uint16_t* row, int cell) {
    State& s = st();
    if (row == nullptr || cell < 0 || cell >= s.cells) return -1;
    const int32_t wi = s.widx[cell];
    if (wi < 0) return -1;
    const uint16_t d = row[wi];
    return d == kUnreach ? -1 : static_cast<int>(d);
}

// Direct indexed lookup into a goal table fetched once per A* search
// (avoids per-expansion hash+LRU costs). Returns -1 when unavailable.
inline int table_lookup(const std::vector<uint16_t>* t, int cell) {
    State& s = st();
    if (t == nullptr || cell < 0 || cell >= s.cells) return -1;
    const int32_t wi = s.widx[cell];
    if (wi < 0) return -1;
    const uint16_t d = (*t)[wi];
    return d == kUnreach ? -1 : static_cast<int>(d);
}

// Exact distance from `from` to `to` (builds/uses the table rooted at `to`).
// Falls back to max(ALT, Manhattan) on walls/unreachable.
inline int dist(const SharedEnvironment* env, int from, int to) {
    State& s = st();
    if (!s.ready || from < 0 || to < 0 || from >= s.cells || to >= s.cells ||
        s.widx[from] < 0 || s.widx[to] < 0) {
        return manhattan(env, from, to);
    }
    const int ad = ap_dist(from, to);
    if (ad >= 0) return ad;
    const std::vector<uint16_t>* t = goal_table(env, to);
    if (t == nullptr) return alt_h(env, from, to);
    const uint16_t d = (*t)[s.widx[from]];
    if (d == kUnreach) return alt_h(env, from, to);
    return d;
}

// The ONE correct oracle bring-up: landmark count from alt_k() (env), the
// iron ALT-pin flag from map_config, and the subset cache sized. Both entry
// points (TaskScheduler first per Entry.cpp, planner as fallback) call this;
// whichever runs first builds it right. Banner prints BUILT values so a
// configure-vs-build divergence can never hide again.
inline void init_full(const SharedEnvironment* env) {
    if (env == nullptr || !enabled() || st().ready) return;
    map_alt_fallback_ref() = DPFork::identify_map(env).alt_fallback;
    init(env, alt_k(), 3072);
    resize_alt_subset_cache(env->num_of_agents);
    std::cerr << "[Scheduler] DistOracle alt: built_k=" << alt_k()
              << " pin=" << (map_alt_fallback_ref() ? 1 : 0)
              << " unsealed=" << (alt_queries_enabled() ? 1 : 0) << std::endl;
}

}  // namespace DistOracle
}  // namespace DPFork

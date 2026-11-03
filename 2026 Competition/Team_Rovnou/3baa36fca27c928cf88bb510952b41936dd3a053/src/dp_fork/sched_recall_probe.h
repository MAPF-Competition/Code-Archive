#pragma once
// ============================================================================
// SCHED RECALL PROBE (LORR_SCHED_RECALL, default OFF) -- the bos candidate-recall
// diagnostic. MEASUREMENT ONLY: it changes no assignment, ever.
//
// THE HYPOTHESIS UNDER TEST. On bos the scheduler pre-ranks ALL free tasks by
// RAW MANHATTAN and partial_sorts TOP_K=16 (src/TaskScheduler.cpp:93, :1464
// batch / :1547 normal), then exact-scores only those 16 with
//   apply_task_age(pickup_dist + task_internal_cost + pickup_bias_cost).
// scheduler_policy.h:5-10 documents this exact failure mode: "a Manhattan TOP-K
// pre-filter misses optimal tasks behind shelving walls, where many tasks tie at
// similar Manhattan distance and the true BFS distance diverges sharply".
// Boston_0_256 is 65,536 cells, so is_large_map (>90,000) is FALSE and the FINAL
// pickup distance is already EXACT lazy BFS -- the suspect is the PREFILTER, not
// the final distance.
//
// THE OWNER RULING: do NOT widen TOP_K yet. Measure first, at zero production
// risk. If recall@16 is already high the hypothesis is KILLED and no wiring is
// written. This header answers, against the FULL exact-scored candidate set:
//   * recall@K   -- how often the Manhattan top-K contains the true best task
//   * regret@K   -- exact cost of the CHOSEN task minus exact cost of the best
//   * would-change -- fraction of assignments a wider K would actually alter
//   * p95 cost   -- the scheduler-side price of the wider K (nanos, caller-fed)
//
// WHY would-change IS NOT 1-recall (the number that decides the campaign):
// recall@48==0 does NOT mean "48 buys nothing" -- the true best may lie outside
// both windows while 48 still finds a strictly cheaper task than 16 did. And a
// recall@16 MISS whose regret is 1 tick is not worth a wider scan. The KILL
// reads would-change and regret, not recall alone.
//
// L("a knob may be a ceiling, not a value"): the probe asserts the QUANTITY
// MOVED (would-change: assignments that differ), never that the env arrived.
// L(block_score != throughput): a better internal objective has measured
// ANTI-correlated with tasks 3x, so even a proven recall deficit is NOT a
// license to ship TOP_K=48 -- it only licenses a measured remote ABBA.
//
// Gate discipline (three-state, modeled EXACTLY on op5_gate.h:56-78):
//   LORR_SCHED_RECALL  on/1 forces ON, off/0 forces OFF, unset -> map default 0.
// The env is read ONCE per process (static cache); no per-call getenv. OFF is
// one cached branch: no allocation, no I/O, no evaluator call. NB Trace::enabled()
// re-parses env EVERY call -- this header never uses it; the cached global_config()
// idiom is what the probe follows.
//
// COST (why this is default-OFF forever): the probe exact-scores EVERY free task
// for EVERY agent -- O(free_agents * free_tasks) exact distances, versus
// production's O(free_agents * 16). On bos that is the whole point (it is the
// ground truth the prefilter is judged against) and also why it must never ship ON.
//
// Determinism: the core is integer-only and mirrors production's argmin EXACTLY
// (scan the Manhattan-ranked prefix, strict `<`, so the FIRST minimum wins --
// TaskScheduler.cpp:1487/:1574). The percentages are DIAGNOSTIC outputs, never
// ordering keys, so their double arithmetic violates no ordering rule. p95 uses
// integer nearest-rank -- 0.95*n in floating point rounds 19.0 up to 20 and
// silently reports the wrong percentile.
//
// Header-only, framework-free: no SharedEnvironment, so the pure core is unit
// tested with a fabricated evaluator (tests/sched_recall_probe_test.cpp).
// ============================================================================

// Includes are EXPLICIT (eval builds tests ON with GCC 11.4, which does not
// forgive a header clang pulls in transitively). <cstddef> for std::size_t.
#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ostream>
#include <string>
#include <vector>

namespace DPFork {
namespace SchedRecall {

// --- gate (the op5_gate.h idiom) --------------------------------------------

// Per-map default. 0 = OFF everywhere: this is a diagnostic and must never
// default on in eval -- its full-scan cost would steal the scheduler budget.
inline int& map_default() {
    static int v = 0;
    return v;
}

// PURE, UNCACHED tri-state parse:
//   nullptr/empty/garbage -> 0 (unset -> map default)
//   "on" / "1"            -> +1 (force ON)
//   "off" / "0"           -> -1 (force OFF)
inline int parse_tristate(const char* p) {
    if (p == nullptr || *p == '\0') return 0;
    if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return 1;
    if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return -1;
    return 0;
}

// PURE resolution: env override wins, else the per-map default.
inline bool resolve(int env_tri, int map_def) {
    return env_tri != 0 ? (env_tri > 0) : map_def > 0;
}

// LORR_SCHED_RECALL three-state override, read ONCE (static): no hot-path getenv.
inline int env_override() {
    static const int v = parse_tristate(std::getenv("LORR_SCHED_RECALL"));
    return v;
}

// THE single gate. OFF => one cached branch at the call site.
inline bool enabled() { return resolve(env_override(), map_default()); }

// Banner token for the [Knobs] line; shape matches verify_knobs regex \w+=\S+ .
inline const char* banner_token() {
    return enabled() ? "sched_recall=on" : "sched_recall=off";
}

// --- pure core --------------------------------------------------------------

// Cap on the per-decision nanos reservoir: a 5000-tick bos run makes millions of
// decisions; the p95 must not grow memory without bound.
constexpr int kMaxNanoSamples = 4096;

// Cap on per-decision JSONL records (the fleet summary is always emitted).
constexpr int kMaxRecords = 2000;

// One K arm's outcome for a single agent decision.
struct KOutcome {
    int k = 0;                    // the requested K (before pool clamping)
    int chosen = -1;              // Manhattan-rank production would pick, or -1
    long long chosen_cost = 0;    // exact cost of `chosen`
    bool hit = false;             // recall: chosen IS the true best
    long long regret = 0;         // chosen_cost - best_cost (>= 0)
    int evals = 0;                // exact evaluations this K performs
    bool changed_vs_base = false;  // differs from the BASELINE arm (per_k[0])
};

// One agent's decision, scored against the FULL candidate set.
struct DecisionResult {
    int n_cands = 0;         // free tasks offered to this agent
    int best_pos = -1;       // Manhattan-rank of the true best, or -1 if none
    long long best_cost = 0;  // exact cost of the true best
    int probe_evals = 0;     // the probe's OWN cost: one eval per candidate
    std::vector<KOutcome> per_k;
};

// First-minimum scan over ranked positions [0, upto) -- production's exact rule
// (strict `<`, so ties go to the nearer Manhattan candidate). -1 if upto <= 0.
inline int first_argmin(const std::vector<long long>& costs, int upto) {
    int best = -1;
    long long best_cost = 0;
    for (int i = 0; i < upto; ++i) {
        if (best < 0 || costs[i] < best_cost) {
            best = i;
            best_cost = costs[i];
        }
    }
    return best;
}

// THE PURE CORE. Given a candidate list ALREADY ranked by Manhattan (rank 0 =
// nearest, i.e. the order partial_sort leaves) and an exact-cost evaluator over
// ranks, compute recall/regret/would-change for each K.
//
// `ks` MUST be ascending with the production baseline first (e.g. {16, 48}):
// per_k[0] is the BASELINE and changed_vs_base is measured against it.
// `exact_cost(rank) -> long long` is the caller's exact scorer; in production
// that is apply_task_age(pickup_dist + task_internal_cost + pickup_bias_cost),
// and in tests it is a fabricated table -- no SharedEnvironment either way.
//
// EVALUATOR CONTRACT (load-bearing, asserted by t_eval_called_once_ascending):
// exact_cost is called EXACTLY ONCE per rank, in ASCENDING rank order 0..n-1.
// The wiring depends on this to price the wider K: elapsed time at rank K-1 IS
// the cost of the K-prefix scan, with cold-BFS first-touch landing in the same
// order production would touch it. Reordering or memoizing this loop silently
// falsifies the p95 the owner asked for.
template <typename Eval>
DecisionResult evaluate_decision(int n_cands, const std::vector<int>& ks,
                                 Eval exact_cost) {
    DecisionResult r;
    r.n_cands = n_cands;
    r.per_k.resize(ks.size());
    for (std::size_t i = 0; i < ks.size(); ++i) r.per_k[i].k = ks[i];
    if (n_cands <= 0) return r;  // empty pool: no best, no chosen, no evals

    // Score the FULL set once -- this is the ground truth the prefilter is
    // judged against, and the probe's whole cost.
    std::vector<long long> costs(static_cast<std::size_t>(n_cands));
    for (int i = 0; i < n_cands; ++i) costs[i] = exact_cost(i);
    r.probe_evals = n_cands;

    r.best_pos = first_argmin(costs, n_cands);
    r.best_cost = costs[r.best_pos];

    for (std::size_t i = 0; i < ks.size(); ++i) {
        KOutcome& ko = r.per_k[i];
        ko.evals = std::min(ko.k, n_cands);  // production's std::min(TOP_K, size)
        ko.chosen = first_argmin(costs, ko.evals);
        ko.chosen_cost = ko.chosen >= 0 ? costs[ko.chosen] : 0;
        ko.hit = (ko.chosen == r.best_pos);
        ko.regret = ko.chosen_cost - r.best_cost;
        ko.changed_vs_base = (i > 0) && (ko.chosen != r.per_k[0].chosen);
    }
    return r;
}

// --- fleet accumulator ------------------------------------------------------

struct Accumulator {
    std::vector<int> ks;
    long long decisions = 0;
    std::vector<long long> hits;        // per K: recall count
    std::vector<long long> regret_sum;  // per K: summed regret
    std::vector<long long> changed;     // per K: would-change count
    long long probe_evals = 0;          // total exact evals the probe spent
    std::vector<long long> nanos_samples;  // capped reservoir for p95
    long long nanos_seen = 0;              // samples offered (may exceed cap)
};

inline void acc_init(Accumulator& a, const std::vector<int>& ks) {
    a.ks = ks;
    a.decisions = 0;
    a.hits.assign(ks.size(), 0);
    a.regret_sum.assign(ks.size(), 0);
    a.changed.assign(ks.size(), 0);
    a.probe_evals = 0;
    a.nanos_samples.clear();
    a.nanos_seen = 0;
}

inline void acc_add(Accumulator& a, const DecisionResult& r) {
    ++a.decisions;
    a.probe_evals += r.probe_evals;
    const std::size_t n = std::min(a.ks.size(), r.per_k.size());
    for (std::size_t i = 0; i < n; ++i) {
        if (r.per_k[i].hit) ++a.hits[i];
        a.regret_sum[i] += r.per_k[i].regret;
        if (r.per_k[i].changed_vs_base) ++a.changed[i];
    }
}

// Keep the FIRST kMaxNanoSamples: a bounded prefix, not a reservoir sample --
// the p95 then describes the run's early steady state, which is what the
// scheduler budget question is about. nanos_seen surfaces the truncation.
inline void acc_add_nanos(Accumulator& a, long long ns) {
    ++a.nanos_seen;
    if (static_cast<int>(a.nanos_samples.size()) < kMaxNanoSamples)
        a.nanos_samples.push_back(ns);
}

inline double recall_pct(const Accumulator& a, std::size_t ki) {
    if (a.decisions == 0 || ki >= a.hits.size()) return 0.0;
    return 100.0 * static_cast<double>(a.hits[ki]) /
           static_cast<double>(a.decisions);
}

inline double mean_regret(const Accumulator& a, std::size_t ki) {
    if (a.decisions == 0 || ki >= a.regret_sum.size()) return 0.0;
    return static_cast<double>(a.regret_sum[ki]) /
           static_cast<double>(a.decisions);
}

inline double changed_pct(const Accumulator& a, std::size_t ki) {
    if (a.decisions == 0 || ki >= a.changed.size()) return 0.0;
    return 100.0 * static_cast<double>(a.changed[ki]) /
           static_cast<double>(a.decisions);
}

// Nearest-rank p95, by value (sorts a copy). INTEGER rank arithmetic on purpose:
// ceil(0.95*20) in double is 20, not 19, because 0.95 is inexact in binary.
inline long long p95(std::vector<long long> samples) {
    if (samples.empty()) return 0;
    std::sort(samples.begin(), samples.end());
    const int n = static_cast<int>(samples.size());
    int idx = (n * 95 + 99) / 100 - 1;  // ceil(n*0.95) - 1
    if (idx < 0) idx = 0;
    if (idx >= n) idx = n - 1;
    return samples[static_cast<std::size_t>(idx)];
}

// --- emit (JSONL, capped, OFF-silent) ---------------------------------------

namespace detail {

inline std::string fmt2(double v) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.2f", v);
    return std::string(buf);
}

}  // namespace detail

// One fleet-level JSONL summary record. PURE (built from the accumulator only),
// so its shape is unit-tested without a run.
inline std::string summary_json(const Accumulator& a) {
    std::string s = "{\"probe\":\"sched_recall\",\"decisions\":" +
                    std::to_string(a.decisions) + ",\"probe_evals\":" +
                    std::to_string(a.probe_evals) + ",\"p95_ns\":" +
                    std::to_string(p95(a.nanos_samples)) + ",\"ns_seen\":" +
                    std::to_string(a.nanos_seen) + ",\"ns_capped\":" +
                    std::to_string(a.nanos_seen >
                                   static_cast<long long>(kMaxNanoSamples)
                                       ? 1 : 0) +
                    ",\"arms\":[";
    for (std::size_t i = 0; i < a.ks.size(); ++i) {
        if (i > 0) s += ",";
        s += "{\"k\":" + std::to_string(a.ks[i]) + ",\"recall_pct\":" +
             detail::fmt2(recall_pct(a, i)) + ",\"mean_regret\":" +
             detail::fmt2(mean_regret(a, i)) + ",\"changed_pct\":" +
             detail::fmt2(changed_pct(a, i)) + "}";
    }
    s += "]}";
    return s;
}

// Per-decision JSONL record (the drill-down behind the summary).
inline std::string decision_json(int tick, int agent, const DecisionResult& r) {
    std::string s = "{\"probe\":\"sched_recall\",\"tick\":" +
                    std::to_string(tick) + ",\"agent\":" +
                    std::to_string(agent) + ",\"n_cands\":" +
                    std::to_string(r.n_cands) + ",\"best_pos\":" +
                    std::to_string(r.best_pos) + ",\"best_cost\":" +
                    std::to_string(r.best_cost) + ",\"arms\":[";
    for (std::size_t i = 0; i < r.per_k.size(); ++i) {
        if (i > 0) s += ",";
        const KOutcome& ko = r.per_k[i];
        s += "{\"k\":" + std::to_string(ko.k) + ",\"chosen\":" +
             std::to_string(ko.chosen) + ",\"hit\":" +
             std::to_string(ko.hit ? 1 : 0) + ",\"regret\":" +
             std::to_string(ko.regret) + ",\"changed\":" +
             std::to_string(ko.changed_vs_base ? 1 : 0) + "}";
    }
    s += "]}";
    return s;
}

// --- process-global sink (integration path) ---------------------------------
// Every entry point returns BEFORE touching a global when the gate is OFF, so a
// probe-disabled run does no I/O and no allocation.
//
// THREADING: these globals are UNSYNCHRONIZED and are for the SCHEDULER
// (main-thread TaskScheduler::plan) call site ONLY. The planner thread must not
// call them -- this repo already carries a command-plane planner/main data race,
// and a diagnostic must not add a second one. The cap counter and accumulator
// are plain (non-atomic) because the scheduler is single-threaded.

inline Accumulator& global_acc() {
    static Accumulator a;
    return a;
}

// The K arms the probe compares: production TOP_K first (the BASELINE), then the
// candidate widening the owner declined to ship unmeasured.
inline const std::vector<int>& default_ks() {
    static const std::vector<int> ks = {16, 48};
    return ks;
}

inline void record_decision(std::ostream& out, int tick, int agent,
                            const DecisionResult& r, long long nanos) {
    if (!enabled()) return;
    Accumulator& a = global_acc();
    if (a.ks.empty()) acc_init(a, default_ks());
    acc_add(a, r);
    acc_add_nanos(a, nanos);
    static int records = 0;
    if (records < kMaxRecords) {
        ++records;
        out << decision_json(tick, agent, r) << "\n";
    }
}

inline void emit_summary(std::ostream& out) {
    if (!enabled()) return;
    out << summary_json(global_acc()) << "\n";
}

}  // namespace SchedRecall
}  // namespace DPFork

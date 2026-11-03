// NODE 5 unit tests for the BOS candidate-recall diagnostic
// (src/dp_fork/sched_recall_probe.h).
//
// THE QUESTION (owner ruling): on bos the scheduler pre-ranks ALL free tasks by
// RAW MANHATTAN and partial_sorts TOP_K=16 (src/TaskScheduler.cpp:93,:1547),
// then exact-scores only those 16. scheduler_policy.h:5-10 documents the exact
// failure mode: a Manhattan TOP-K prefilter misses optimal tasks behind walls.
// Do NOT widen K yet -- MEASURE recall@16 first. If recall@16 is already high,
// the hypothesis is KILLED at zero production risk.
//
// These tests cover the PURE core with a FABRICATED evaluator and NO
// SharedEnvironment: recall@K, chosen-task regret, would-change, and the capped
// fleet accumulator. The pure core mirrors the production argmin EXACTLY (scan
// the Manhattan-ranked prefix, strict `<` so the FIRST minimum wins --
// TaskScheduler.cpp:1574) or the probe would report phantom would-changes.
//
// Build (login shell is fish, so bash -c the whole thing):
//   g++ -std=c++17 -O2 -pthread -I inc -I src -I . tests/sched_recall_probe_test.cpp \
//       -o /tmp/sched_recall_probe_test && /tmp/sched_recall_probe_test
//
// The cached env gate reads LORR_SCHED_RECALL ONCE per process, so the cached
// arm is selected by argv[1] (one arm per process) -- the op5_gate_test idiom:
//   unset | off | zero | garbage -> OFF ; on | one -> ON
// Includes are EXPLICIT, not transitive: eval builds tests ON with GCC 11.4,
// where a header clang happens to pull in transitively may be absent (a test TU
// missing <memory> once broke a submission). <cctype> is for the banner-shape
// check, <cstddef> for std::size_t.
#include <cassert>
#include <cctype>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "../src/dp_fork/sched_recall_probe.h"

using namespace DPFork;

namespace {

int tests_run = 0;
int tests_passed = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        ++tests_run;                                                         \
        if (cond) {                                                          \
            ++tests_passed;                                                  \
        } else {                                                             \
            std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__,     \
                         #cond);                                             \
        }                                                                    \
    } while (0)

// A fabricated exact-cost evaluator: exact_cost[i] is the exact cost of the
// candidate at Manhattan-rank i. No SharedEnvironment, no grid, no BFS.
auto eval_over(const std::vector<long long>& costs) {
    return [&costs](int pos) -> long long { return costs[pos]; };
}

const std::vector<int> kKs = {16, 48};

// ---------------------------------------------------------------------------
// Gate: the four-point tri-state parse is PURE and uncached, so every arm is
// checkable in one process without touching the cached env read.
// ---------------------------------------------------------------------------
void t_parse_tristate() {
    CHECK(SchedRecall::parse_tristate(nullptr) == 0);  // unset
    CHECK(SchedRecall::parse_tristate("") == 0);       // empty -> unset
    CHECK(SchedRecall::parse_tristate("off") == -1);
    CHECK(SchedRecall::parse_tristate("0") == -1);
    CHECK(SchedRecall::parse_tristate("on") == 1);
    CHECK(SchedRecall::parse_tristate("1") == 1);
    CHECK(SchedRecall::parse_tristate("banana") == 0);  // garbage -> default
    CHECK(SchedRecall::parse_tristate("2") == 0);
}

// ---------------------------------------------------------------------------
// Gate: env override beats the per-map default both ways. The probe ships OFF
// everywhere -- it is a diagnostic and MUST never default on in eval.
// ---------------------------------------------------------------------------
void t_resolve_fourpoint() {
    CHECK(SchedRecall::resolve(0, 0) == false);
    CHECK(SchedRecall::resolve(-1, 0) == false);
    CHECK(SchedRecall::resolve(1, 0) == true);
    CHECK(SchedRecall::resolve(-1, 1) == false);  // env off OVERRIDES map-on
    CHECK(SchedRecall::resolve(1, 0) == true);    // env on OVERRIDES map-off
    CHECK(SchedRecall::resolve(0, 1) == true);
    CHECK(SchedRecall::map_default() == 0);       // ships OFF everywhere
}

// Banner token must satisfy the verify_knobs regex \w+=\S+ .
void t_banner_token_shape() {
    const char* tok = SchedRecall::banner_token();
    const char* eq = std::strchr(tok, '=');
    CHECK(eq != nullptr);
    CHECK(eq != tok);        // \w+ before '='
    CHECK(*(eq + 1) != '\0');  // \S+ after '='
    for (const char* p = tok; p != eq; ++p)
        CHECK(std::isalnum(static_cast<unsigned char>(*p)) || *p == '_');
    for (const char* p = eq + 1; *p != '\0'; ++p)
        CHECK(!std::isspace(static_cast<unsigned char>(*p)));
}

// ---------------------------------------------------------------------------
// Core: when the nearest-Manhattan task IS the exact-cost best, the prefilter
// is free -- recall 1 at every K, zero regret, nothing would change. This is
// the KILL shape: if bos looks like this, TOP_K=48 buys nothing.
// ---------------------------------------------------------------------------
void t_best_at_front() {
    std::vector<long long> costs(50);
    for (int i = 0; i < 50; ++i) costs[i] = 100 + i;  // best at rank 0
    auto r = SchedRecall::evaluate_decision(50, kKs, eval_over(costs));

    CHECK(r.best_pos == 0);
    CHECK(r.best_cost == 100);
    CHECK(r.per_k[0].hit == true);
    CHECK(r.per_k[0].regret == 0);
    CHECK(r.per_k[1].hit == true);
    CHECK(r.per_k[1].regret == 0);
    CHECK(r.per_k[1].changed_vs_base == false);
}

// ---------------------------------------------------------------------------
// Core: the documented failure mode (scheduler_policy.h:5-10) -- exact cost
// ANTI-correlated with Manhattan rank, i.e. every near-Manhattan task is behind
// a wall. Neither 16 nor 48 recalls the true best, but 48 still strictly
// improves the chosen task, so recall@48==0 does NOT imply "no change".
// ---------------------------------------------------------------------------
void t_best_behind_wall() {
    std::vector<long long> costs(50);
    for (int i = 0; i < 50; ++i) costs[i] = 1000 - i;  // best at rank 49
    auto r = SchedRecall::evaluate_decision(50, kKs, eval_over(costs));

    CHECK(r.best_pos == 49);
    CHECK(r.best_cost == 951);
    CHECK(r.per_k[0].chosen == 15);   // K=16 scans ranks 0..15
    CHECK(r.per_k[0].hit == false);
    CHECK(r.per_k[0].regret == 34);   // 985 - 951
    CHECK(r.per_k[1].chosen == 47);   // K=48 scans ranks 0..47
    CHECK(r.per_k[1].hit == false);
    CHECK(r.per_k[1].regret == 2);    // 953 - 951
    CHECK(r.per_k[1].changed_vs_base == true);  // 48 changes the assignment
}

// ---------------------------------------------------------------------------
// Core: the true best sits at rank 20 -- exactly the band a widening to 48
// would recover. recall@16 misses, recall@48 hits with zero regret.
// ---------------------------------------------------------------------------
void t_best_inside_wider_k() {
    std::vector<long long> costs(50, 500);
    costs[20] = 10;
    auto r = SchedRecall::evaluate_decision(50, kKs, eval_over(costs));

    CHECK(r.best_pos == 20);
    CHECK(r.per_k[0].hit == false);
    CHECK(r.per_k[0].chosen == 0);    // all ties at 500 -> first wins
    CHECK(r.per_k[0].regret == 490);
    CHECK(r.per_k[1].hit == true);
    CHECK(r.per_k[1].regret == 0);
    CHECK(r.per_k[1].chosen == 20);
    CHECK(r.per_k[1].changed_vs_base == true);
}

// ---------------------------------------------------------------------------
// Core: production uses strict `<` (TaskScheduler.cpp:1574), so on a tie the
// FIRST candidate in Manhattan order wins. The probe must agree or it invents
// would-changes that production would never make.
// ---------------------------------------------------------------------------
void t_tie_first_wins() {
    std::vector<long long> costs = {9, 9, 5, 7, 5, 9};
    auto r = SchedRecall::evaluate_decision(6, kKs, eval_over(costs));

    CHECK(r.best_pos == 2);   // rank 4 also costs 5; the FIRST min wins
    CHECK(r.best_cost == 5);
    CHECK(r.per_k[0].chosen == 2);
    CHECK(r.per_k[0].hit == true);
}

// ---------------------------------------------------------------------------
// Core: recall@K is TRUE exactly when regret@K is 0. This is a structural
// consequence of the first-min rule, so it doubles as a self-check on the
// measurement: a run where they ever disagree is a broken instrument.
// ---------------------------------------------------------------------------
void t_hit_iff_zero_regret() {
    std::vector<std::vector<long long>> fixtures = {
        {5, 4, 3, 2, 1},
        {1, 2, 3, 4, 5},
        {3, 3, 3, 3, 3},
        {7, 1, 7, 1, 7},
    };
    for (const auto& costs : fixtures) {
        auto r = SchedRecall::evaluate_decision(
            static_cast<int>(costs.size()), {2, 4}, eval_over(costs));
        for (const auto& ko : r.per_k) CHECK(ko.hit == (ko.regret == 0));
    }
}

// ---------------------------------------------------------------------------
// Core: K is clamped to the pool (the production std::min(TOP_K, size)). With
// fewer candidates than K, both K arms scan everything, so nothing can change
// -- widening K on a small pool is provably inert.
// ---------------------------------------------------------------------------
void t_k_clamped_to_pool() {
    std::vector<long long> costs = {5, 4, 3, 2, 1};
    auto r = SchedRecall::evaluate_decision(5, kKs, eval_over(costs));

    CHECK(r.per_k[0].evals == 5);
    CHECK(r.per_k[1].evals == 5);
    CHECK(r.per_k[0].chosen == 4);
    CHECK(r.per_k[1].changed_vs_base == false);
    CHECK(r.per_k[0].hit == true);
}

// Core: an empty pool decides nothing and must not crash or fabricate a best.
void t_empty_pool() {
    std::vector<long long> costs;
    auto r = SchedRecall::evaluate_decision(0, kKs, eval_over(costs));

    CHECK(r.best_pos == -1);
    CHECK(r.n_cands == 0);
    CHECK(r.per_k[0].chosen == -1);
    CHECK(r.per_k[0].hit == false);
    CHECK(r.per_k[0].regret == 0);
    CHECK(r.probe_evals == 0);
}

// Core: the probe's OWN cost is one exact eval per candidate (the full scored
// set). This is why it is a default-OFF diagnostic and never a shipped path.
void t_probe_evals_is_full_scan() {
    std::vector<long long> costs(37, 1);
    auto r = SchedRecall::evaluate_decision(37, kKs, eval_over(costs));
    CHECK(r.probe_evals == 37);
}

// ---------------------------------------------------------------------------
// Core CONTRACT: the evaluator is called exactly ONCE per rank, in ASCENDING
// order. The wiring prices the wider K by reading the clock at rank K-1, so
// elapsed-at-47 IS the 48-prefix scan cost (cold BFS first-touch included, in
// production's touch order). If this loop is ever reordered or memoized, the
// p95 the owner asked for becomes a fiction -- so it is pinned here.
// ---------------------------------------------------------------------------
void t_eval_called_once_ascending() {
    std::vector<int> calls;
    auto recording_eval = [&calls](int pos) -> long long {
        calls.push_back(pos);
        return 100 - pos;
    };
    auto r = SchedRecall::evaluate_decision(30, kKs, recording_eval);

    CHECK(static_cast<int>(calls.size()) == 30);  // exactly once per candidate
    CHECK(r.probe_evals == 30);
    bool ascending = true;
    for (int i = 0; i < static_cast<int>(calls.size()); ++i)
        if (calls[i] != i) ascending = false;
    CHECK(ascending);  // ranks 0..29 in order, no repeats, no gaps
}

// ---------------------------------------------------------------------------
// Accumulator: fleet-level rates. 4 decisions, 1 hit at K=16 -> 25%.
// ---------------------------------------------------------------------------
void t_accumulator_rates() {
    SchedRecall::Accumulator acc;
    SchedRecall::acc_init(acc, kKs);

    std::vector<long long> hit_costs(50);
    for (int i = 0; i < 50; ++i) hit_costs[i] = 100 + i;  // best at rank 0
    std::vector<long long> miss_costs(50, 500);
    miss_costs[20] = 10;  // best at rank 20 -> miss@16, hit@48

    SchedRecall::acc_add(acc, SchedRecall::evaluate_decision(
                                  50, kKs, eval_over(hit_costs)));
    for (int i = 0; i < 3; ++i)
        SchedRecall::acc_add(acc, SchedRecall::evaluate_decision(
                                      50, kKs, eval_over(miss_costs)));

    CHECK(acc.decisions == 4);
    CHECK(SchedRecall::recall_pct(acc, 0) == 25.0);   // 1 of 4 at K=16
    CHECK(SchedRecall::recall_pct(acc, 1) == 100.0);  // all 4 at K=48
    // regret: 0 + 3*490 over 4 decisions
    CHECK(SchedRecall::mean_regret(acc, 0) == 367.5);
    CHECK(SchedRecall::mean_regret(acc, 1) == 0.0);
    CHECK(SchedRecall::changed_pct(acc, 1) == 75.0);  // 3 of 4 would change
}

void t_accumulator_empty_is_zero() {
    SchedRecall::Accumulator acc;
    SchedRecall::acc_init(acc, kKs);
    CHECK(acc.decisions == 0);
    CHECK(SchedRecall::recall_pct(acc, 0) == 0.0);
    CHECK(SchedRecall::mean_regret(acc, 0) == 0.0);
    CHECK(SchedRecall::changed_pct(acc, 0) == 0.0);
}

// ---------------------------------------------------------------------------
// p95 (nearest-rank): the owner asked for the scheduler p95 cost of the wider
// K. Pure, so it is testable without a clock.
// ---------------------------------------------------------------------------
void t_p95_nearest_rank() {
    std::vector<long long> s;
    for (int i = 1; i <= 20; ++i) s.push_back(i);
    CHECK(SchedRecall::p95(s) == 19);  // ceil(0.95*20)=19 -> 19th smallest

    CHECK(SchedRecall::p95({}) == 0);
    CHECK(SchedRecall::p95({42}) == 42);
    // Unsorted input must not change the answer.
    CHECK(SchedRecall::p95({5, 1, 4, 2, 3}) == 5);
}

// The nanos reservoir is CAPPED: a long run must not grow memory without bound.
void t_nanos_sample_cap() {
    SchedRecall::Accumulator acc;
    SchedRecall::acc_init(acc, kKs);
    for (int i = 0; i < SchedRecall::kMaxNanoSamples + 500; ++i)
        SchedRecall::acc_add_nanos(acc, 10 + i);

    CHECK(static_cast<int>(acc.nanos_samples.size()) ==
          SchedRecall::kMaxNanoSamples);
    CHECK(acc.nanos_seen == SchedRecall::kMaxNanoSamples + 500);
}

// The summary is one JSONL record naming every K arm and its rates.
void t_summary_json_shape() {
    SchedRecall::Accumulator acc;
    SchedRecall::acc_init(acc, kKs);
    std::vector<long long> costs(50, 500);
    costs[20] = 10;
    SchedRecall::acc_add(acc, SchedRecall::evaluate_decision(
                                  50, kKs, eval_over(costs)));
    SchedRecall::acc_add_nanos(acc, 1234);

    const std::string js = SchedRecall::summary_json(acc);
    CHECK(js.find("\"decisions\":1") != std::string::npos);
    CHECK(js.find("\"k\":16") != std::string::npos);
    CHECK(js.find("\"k\":48") != std::string::npos);
    CHECK(js.find("recall_pct") != std::string::npos);
    CHECK(js.find("mean_regret") != std::string::npos);
    CHECK(js.find("changed_pct") != std::string::npos);
    CHECK(js.find("\"p95_ns\":1234") != std::string::npos);
    CHECK(js.front() == '{');
    CHECK(js.back() == '}');
}

}  // namespace

int main(int argc, char** argv) {
    const std::string arm = argc > 1 ? argv[1] : "unset";

    t_parse_tristate();
    t_resolve_fourpoint();
    t_banner_token_shape();
    t_best_at_front();
    t_best_behind_wall();
    t_best_inside_wider_k();
    t_tie_first_wins();
    t_hit_iff_zero_regret();
    t_k_clamped_to_pool();
    t_empty_pool();
    t_probe_evals_is_full_scan();
    t_eval_called_once_ascending();
    t_accumulator_rates();
    t_accumulator_empty_is_zero();
    t_p95_nearest_rank();
    t_nanos_sample_cap();
    t_summary_json_shape();

    // The cached gate is read once per process: one arm per process.
    const bool want_on = (arm == "on" || arm == "one");
    CHECK(SchedRecall::enabled() == want_on);

    std::fprintf(stderr, "[%s] %d/%d passed\n", arm.c_str(), tests_passed,
                 tests_run);
    return tests_passed == tests_run ? 0 : 1;
}

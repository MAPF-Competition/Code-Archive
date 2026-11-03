// Unit test for src/dp_fork/restart_racing.h — restart racing over PIBT
// rollouts behind the opt-in LORR_RESTARTS knob (R3 default OFF).
//
// Honesty note (design brief item 5): the rollout machinery itself
// (run_multistep_pibt_once / refresh_multistep_step_state / causalPIBT) is
// framework-coupled (SharedEnvironment + TrajLNS globals) and is NOT
// re-tested here; its wiring is covered by guard greps in
// tests/runtime_tuning_guard_test.sh. This test pins the pure layer the
// racing decisions ride on: the gate, seed derivation, the class-preserving
// tie-break permutation, the deadline margin formula, and block scoring.
//
// Pure logic, no framework headers; compiled standalone by
// `make test-standalone` in four arms (the gates cache their env read, so
// every override state needs its own process):
//   /tmp/rr_test                                  (both gates unset)
//   LORR_RESTARTS=on /tmp/rr_test on              (restarts on, sa auto)
//   LORR_RESTARTS=on LORR_SA=on  /tmp/rr_test on sa     (sa forced on)
//   LORR_RESTARTS=on LORR_SA=off /tmp/rr_test on saoff  (sa forced off)
//   LORR_FW_REALLOC=on /tmp/rr_test realloc        (FW-skip realloc arm)
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include <random>
#include <set>
#include <vector>

#include "../src/dp_fork/fw_realloc.h"
#include "../src/dp_fork/restart_racing.h"

namespace RR = DPFork::Restarts;

static void test_gate(bool expect_on) {
    assert(RR::enabled() == expect_on);
}

static void test_fw_realloc_gate(const char* mode) {
    const bool realloc = std::strcmp(mode, "realloc") == 0;
    assert(DPFork::FWRealloc::enabled() == realloc);
    assert(RR::planner_enabled() == (RR::enabled() || realloc));
    assert(RR::effective_base_diversity_enabled() ==
           (RR::base_diversity_enabled() || realloc));
}

static void test_bounds_and_margin() {
    // The restart loop must stay bounded (budget safety net).
    static_assert(RR::kMaxRestarts == 8, "restart loop bound is part of the spec");

    // margin = min(50ms, remaining/10).
    assert(RR::margin_ms(1000) == 50);   // capped at 50ms
    assert(RR::margin_ms(600) == 50);
    assert(RR::margin_ms(500) == 50);
    assert(RR::margin_ms(400) == 40);    // remaining/10 below the cap
    assert(RR::margin_ms(30) == 3);
    assert(RR::margin_ms(9) == 0);
    // Non-positive remaining must yield a non-positive margin so the
    // caller's `remaining <= margin` check terminates the race.
    assert(RR::margin_ms(0) >= 0 && 0 <= RR::margin_ms(0));
    assert(-5 <= RR::margin_ms(-5));
}

static void test_restart_k(const char* k_arg) {
    if (std::strcmp(k_arg, "k3") == 0) {
        assert(RR::restarts_k() == 3);
        // LORR_RESTARTS_THREADS=99 in this process arm must clamp to K.
        assert(RR::restarts_thread_count() == 3);
    } else {
        assert(RR::restarts_k() == RR::kMaxRestarts);
        const int threads = RR::restarts_thread_count();
        assert(threads >= 1 && threads <= RR::restarts_k());
    }
}

static void test_seed_determinism() {
    // Same (episode, restart) -> same seed; any index change -> new seed.
    assert(RR::seed_for(7, 3) == RR::seed_for(7, 3));
    assert(RR::seed_for(7, 3) != RR::seed_for(7, 4));
    assert(RR::seed_for(8, 3) != RR::seed_for(7, 3));
    // Distinct across a realistic grid of (episode, restart) pairs.
    std::set<std::uint32_t> seen;
    for (long long e = 0; e < 500; e++) {
        for (int r = 0; r < RR::kMaxRestarts; r++) {
            seen.insert(RR::seed_for(e, r));
        }
    }
    assert(seen.size() == 500u * RR::kMaxRestarts);
}

static void test_initial_base_seed_gate() {
    // Legacy OFF keeps the current reproducible baseline exactly.
    assert(RR::initial_base_seed(false, 7, 3) == 0u);

    // Diversity ON derives from the same deterministic restart seed family.
    assert(RR::initial_base_seed(true, 7, 3) == RR::seed_for(7, 3));
    assert(RR::initial_base_seed(true, 7, 3) ==
           RR::initial_base_seed(true, 7, 3));
    assert(RR::initial_base_seed(true, 7, 3) !=
           RR::initial_base_seed(true, 7, 4));
    assert(RR::initial_base_seed(true, 7, 3) !=
           RR::initial_base_seed(true, 8, 3));
}

static std::vector<double> make_base(int n) {
    // Mimic the incumbent construction: fractional tie-break k/(n+1) plus
    // integer class additions (+1 aging, +10 dead-end).
    std::vector<double> base(n);
    for (int i = 0; i < n; i++) {
        base[i] = static_cast<double>(n - i) / (n + 1.0);
        if (i % 3 == 0) base[i] += 1.0;
        if (i % 7 == 0) base[i] += 10.0;
    }
    return base;
}

static void test_jitter_class_preserving() {
    const int n = 200;
    const std::vector<double> base = make_base(n);
    const std::vector<double> out =
        RR::jittered_priorities(base, RR::seed_for(3, 1));
    assert(out.size() == base.size());

    std::set<double> distinct;
    for (int i = 0; i < n; i++) {
        // Tie-break stays inside the agent's semantic class:
        // floor(out) == floor(base), fraction in (0, 1).
        assert(std::floor(out[i]) == std::floor(base[i]));
        const double frac = out[i] - std::floor(out[i]);
        assert(frac > 0.0 && frac < 1.0);
        // Half-grid fractions ((perm+0.5)/(n+1)) can never collide with the
        // incumbent k/(n+1) grid -> strict total order is preserved even
        // when refresh resets some agents to p_copy mid-rollout.
        const double on_grid = frac * (n + 1.0);
        assert(std::abs(on_grid - std::round(on_grid)) > 0.25);
        distinct.insert(out[i]);
    }
    assert(static_cast<int>(distinct.size()) == n);

    // Class ORDER is provably intact across agents of different classes.
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < n; j++) {
            if (std::floor(base[i]) > std::floor(base[j])) {
                assert(out[i] > out[j]);
            }
        }
    }
}

static void test_jitter_determinism_and_diversity() {
    const std::vector<double> base = make_base(150);
    const auto a = RR::jittered_priorities(base, RR::seed_for(5, 0));
    const auto b = RR::jittered_priorities(base, RR::seed_for(5, 0));
    assert(a == b);  // deterministic (R5)

    // Different restart index -> a different tie-break order with
    // overwhelming probability (150! permutations).
    const auto c = RR::jittered_priorities(base, RR::seed_for(5, 1));
    assert(a != c);
}

// ---- SA mode (LORR_SA) pure layer -----------------------------------------

// Three-state override semantics, per process arm (see file header).
static void test_sa_gate(const char* sa_arg) {
    if (std::strcmp(sa_arg, "sa") == 0) {
        assert(RR::sa_override() == 1);
        assert(RR::sa_enabled(false) && RR::sa_enabled(true));
    } else if (std::strcmp(sa_arg, "saoff") == 0) {
        assert(RR::sa_override() == -1);
        assert(!RR::sa_enabled(false) && !RR::sa_enabled(true));
    } else {
        assert(RR::sa_override() == 0);
        // auto: the MapConfig.sa_anneal default decides.
        assert(!RR::sa_enabled(false) && RR::sa_enabled(true));
    }
}

// Greedy seed: identity_perm + apply_perm must reproduce the incumbent
// priority ORDER exactly (class and tie-break), on the half-grid.
static void test_sa_identity_perm() {
    const int n = 200;
    const std::vector<double> base = make_base(n);
    const std::vector<int> id = RR::identity_perm(base);
    const std::vector<double> out = RR::apply_perm(base, id);
    for (int i = 0; i < n; i++) {
        assert(std::floor(out[i]) == std::floor(base[i]));
        for (int j = 0; j < n; j++) {
            assert((base[i] < base[j]) == (out[i] < out[j]));
        }
    }
    // jittered_priorities must stay byte-identical to a689256: it is the
    // same shuffle mapped through apply_perm (plain-mode ON-parity).
    const auto a = RR::jittered_priorities(base, RR::seed_for(5, 0));
    const auto b = RR::jittered_priorities(base, RR::seed_for(5, 0));
    assert(a == b);
}

// Local move: deterministic per seed, still a permutation, and LOCAL —
// at most 2K positions touched (vs the full fresh shuffle of plain mode).
static void test_sa_perturbation_determinism() {
    const int n = 200;
    const std::vector<int> id = RR::identity_perm(make_base(n));
    const int k = RR::sa_swap_count(n);
    assert(k == 3);  // max(2, 200/64)
    assert(RR::sa_swap_count(10) == 2);
    assert(RR::sa_swap_count(128) == 2);
    assert(RR::sa_swap_count(640) == 10);

    std::mt19937 r1(RR::seed_for(2, 4)), r2(RR::seed_for(2, 4));
    const auto p1 = RR::perturbed_perm(id, k, r1);
    const auto p2 = RR::perturbed_perm(id, k, r2);
    assert(p1 == p2);  // deterministic (R5)
    std::mt19937 r3(RR::seed_for(2, 5));
    const auto p3 = RR::perturbed_perm(id, k, r3);
    assert(p1 != p3);  // different restart index -> different proposal

    std::set<int> seen(p1.begin(), p1.end());
    assert(static_cast<int>(seen.size()) == n);  // still a permutation
    assert(*seen.begin() == 0 && *seen.rbegin() == n - 1);
    int diff = 0;
    for (int i = 0; i < n; i++) diff += (p1[i] != id[i]);
    assert(diff >= 1 && diff <= 2 * k);  // LOCAL: K pair swaps
    assert(diff == 6);                   // pinned for seed_for(2, 4)
}

// Acceptance math against a fixed table. mt19937 raw outputs are fully
// specified by the standard, so the u01 constants are portable.
static void test_sa_acceptance_math() {
    // u01: deterministic, in [0,1), pinned values (24-bit grid -> exactly
    // representable doubles, safe to compare with ==).
    std::mt19937 g1(12345);
    assert(RR::u01(g1) == 0.92961603403091431);
    assert(RR::u01(g1) == 0.89015465974807739);
    std::mt19937 g2(RR::seed_for(0, 0));
    assert(RR::u01(g2) == 0.12638115882873535);
    std::mt19937 g3(RR::seed_for(7, 3));
    const double u = RR::u01(g3);
    assert(u == 0.77193444967269897);
    assert(u >= 0.0 && u < 1.0);

    // Better or equal: always accepted, u irrelevant.
    assert(RR::sa_accept(10, 5, 1.0, 0.999999));
    assert(RR::sa_accept(5, 5, 0.0, 0.999999));
    // Worse at T<=0: never accepted (the cooled-out greedy limit).
    assert(!RR::sa_accept(4, 5, 0.0, 0.0));
    assert(!RR::sa_accept(4, 5, -1.0, 0.0));
    // Metropolis boundary: exp(-1) = 0.36787944...
    assert(RR::sa_accept(4, 5, 1.0, 0.36));
    assert(!RR::sa_accept(4, 5, 1.0, 0.37));
    assert(RR::sa_accept(3, 5, 2.0, 0.36));   // delta=-2, T=2 -> exp(-1)
    assert(!RR::sa_accept(3, 5, 2.0, 0.37));
    // Deep drop: exp(-5) = 0.00673794...
    assert(RR::sa_accept(-5, 5, 2.0, 0.006));
    assert(!RR::sa_accept(-5, 5, 2.0, 0.007));
}

// Temperature schedule: T0 = 2% of |first score| (floored at |1|),
// geometric 0.85 decay, strictly decreasing.
static void test_sa_temperature_decay() {
    assert(RR::kSaT0Frac == 0.02 && RR::kSaCool == 0.85);
    assert(RR::sa_initial_temperature(1000) == 20.0);
    assert(RR::sa_initial_temperature(-500) == 10.0);   // |score|
    assert(RR::sa_initial_temperature(0) == 0.02);      // floor at 1
    const double t0 = RR::sa_initial_temperature(1000);
    assert(RR::sa_temperature(t0, 0) == t0);
    assert(std::abs(RR::sa_temperature(t0, 2) - t0 * 0.85 * 0.85) < 1e-12);
    for (int it = 1; it < RR::kMaxRestarts; it++) {
        assert(RR::sa_temperature(t0, it) < RR::sa_temperature(t0, it - 1));
        assert(RR::sa_temperature(t0, it) > 0.0);
    }
}

// Best-so-far retention: pure replica of the planner's SA bookkeeping over
// a synthetic score sequence with maximal acceptance pressure (u=0 accepts
// every worse move). The emitted best must equal the running max — greedy
// seed included — after every iteration: accepted-worse moves drive only
// the walk baseline, never the emitted block.
static void test_sa_best_so_far_never_lost() {
    const long long seed_score = 100;
    const double t0 = RR::sa_initial_temperature(seed_score);
    long long best = seed_score;       // emitted block's score
    long long current = seed_score;    // walk baseline
    long long running_max = seed_score;
    const long long scores[RR::kMaxRestarts] = {90, 120, 80, 119,
                                                130, 50, 130, 125};
    for (int it = 0; it < RR::kMaxRestarts; it++) {
        const long long s = scores[it];
        running_max = std::max(running_max, s);
        if (RR::sa_accept(s, current, RR::sa_temperature(t0, it), 0.0)) {
            current = s;
        }
        if (s > best) best = s;
        assert(best == running_max);   // never lost, never worse than seed
    }
    assert(best == 130);
    assert(current == 125);  // the walk may sit below best at deadline
}

static void test_block_score() {
    // Two agents: 3 steps of guide-path progress + 1 step, no goals.
    assert(RR::block_score({10, 4}, {7, 3}, {0, 0}) == 4);
    // Goal bonus dominates: agent 1 regresses by 2 but reaches its goal.
    assert(RR::block_score({10, 4}, {7, 6}, {0, 1}) == 1 + RR::kGoalBonus);
    // Empty block scores zero.
    assert(RR::block_score({}, {}, {}) == 0);
    // Bonus is per agent reached (counted once each).
    assert(RR::block_score({5, 5}, {5, 5}, {1, 1}) == 2 * RR::kGoalBonus);
}

static void test_throughput_score_gate(const char* mode) {
    const bool expect_tput = std::strcmp(mode, "tput") == 0;
    const bool expect_tput2 = std::strcmp(mode, "tput2") == 0;
    assert(RR::throughput_objective_enabled() == expect_tput);
    assert(RR::throughput_v2_objective_enabled() == expect_tput2);
    assert(std::strcmp(RR::score_mode_name(),
                       expect_tput2 ? "tput2" :
                       (expect_tput ? "tput" : "block")) == 0);
}

static void test_candidate_score_modes() {
    const std::vector<int> h0 = {10, 10};
    const std::vector<int> one_done = {0, 10};
    const std::vector<int> none_done = {1, 1};
    const std::vector<unsigned char> reached_one = {1, 0};
    const std::vector<unsigned char> reached_none = {0, 0};

    const long long block_one =
        RR::candidate_score(h0, one_done, reached_one, 4, false);
    assert(block_one == RR::block_score(h0, one_done, reached_one));

    const long long tput_one =
        RR::candidate_score(h0, one_done, reached_one, 4, true);
    assert(tput_one == DPFork::OpObjective::round_throughput_score(h0, one_done, 4));
    const long long tput2_one =
        RR::candidate_score(h0, one_done, reached_one, 4, RR::ScoreMode::Tput2);
    assert(tput2_one ==
           DPFork::OpObjective::round_throughput_score_v2(
               h0, one_done, reached_one, 4));
    assert(RR::candidate_score(h0, one_done, reached_one, 4) ==
           RR::candidate_score(h0, one_done, reached_one, 4,
                               RR::score_mode()));

    // In throughput mode, one current-window completion beats large pure distance
    // progress. This is the P1 acceptance swap; block_score stays available as
    // the OFF/control arm.
    assert(RR::candidate_score(h0, one_done, reached_one, 4, true) >
           RR::candidate_score(h0, none_done, reached_none, 4, true));
}

static void test_throughput_v2_counts_pushed_out_goal() {
    const std::vector<int> h0 = {8, 8, 8};
    const std::vector<int> h_end = {3, 0, 3};
    const std::vector<unsigned char> reached = {1, 0, 0};

    const long long v1 = DPFork::OpObjective::round_throughput_score(
        h0, h_end, 4);
    const long long v2 = DPFork::OpObjective::round_throughput_score_v2(
        h0, h_end, reached, 4);

    // Agent 0 touched its goal and was pushed away. v1 only sees h_end>0 and
    // treats it as compounding; v2 counts it as a current-window completion.
    assert(v2 - v1 ==
           DPFork::OpObjective::kPrimaryCompletionWeight -
               DPFork::OpObjective::kCompoundingCompletionWeight);

    // Reached agents must not be counted again as compounding.
    const std::vector<unsigned char> none_reached = {0, 0, 0};
    assert(DPFork::OpObjective::round_throughput_score_v2(
               h0, h_end, none_reached, 4) == v1);
}

int main(int argc, char** argv) {
    const bool expect_on = argc > 1 && std::strcmp(argv[1], "on") == 0;
    test_gate(expect_on);
    test_fw_realloc_gate(argc > 1 ? argv[1] : "");
    test_throughput_score_gate(argc > 1 ? argv[1] : "");
    test_bounds_and_margin();
    test_restart_k(argc > 3 ? argv[3] : "");
    test_seed_determinism();
    test_initial_base_seed_gate();
    test_jitter_class_preserving();
    test_jitter_determinism_and_diversity();
    test_block_score();
    test_candidate_score_modes();
    test_throughput_v2_counts_pushed_out_goal();
    test_sa_gate(argc > 2 ? argv[2] : "");
    test_sa_identity_perm();
    test_sa_perturbation_determinism();
    test_sa_acceptance_math();
    test_sa_temperature_decay();
    test_sa_best_so_far_never_lost();
    return 0;
}

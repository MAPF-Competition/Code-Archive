// RED-first unit test for the ORZ CHAIN-TAIL COUNTERFACTUAL probe
// (src/dp_fork/chain_tail_probe.h). Framework-independent asserts, mirroring
// the self-contained errand_lookthrough_test / door_detour_test convention.
//
// WHAT THIS PINS. The scheduler prices the errand CHAIN TAIL in Manhattan
// whenever g_precomputed == false -- which on the big maps is the WHOLE run,
// because the BFS warm-up needs walkable^2*48B and is skipped
// (scheduler_policy.h warmup_covers_all, 2048MB budget). Hidden orz is 5.4
// errands/task at a route/Manhattan ratio of 4.4x.
//
// THE DISCRIMINATOR. A wrong currency only matters if it is DIFFERENTIALLY
// wrong across the candidate set. A tail error that is uniform -- even a 4.4x
// one -- shifts every candidate's cost by the same amount and the argmin is
// unchanged (t3). So the 4.4x ratio is NOT by itself evidence for the kernel:
// this probe exists to measure argmin CHANGES, which is what an assignment
// can actually feel. If argmin rarely changes, the distance kernel is dead.
//
// AND THE READING MUST BE EARNED. This node issues a KILL, so the tests below
// spend as much effort on "when may this verdict be read at all" (t12, t15-t18)
// as on the counterfactual arithmetic. A probe that observed nothing must be
// UNREADABLE, never a convenient zero.
//
// Build: g++ -std=c++17 -O2 -pthread -I inc -I src -I . tests/chain_tail_probe_test.cpp -o /tmp/x && /tmp/x
#include <cassert>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "../src/dp_fork/chain_tail_probe.h"

namespace CT = DPFork::ChainTail;

// ---------------------------------------------------------------------------
// Shared fixtures. Task ids are distinct so that a cheap-arm pick is
// identifiable by id (which is what observe() checks against the engine).
static std::vector<CT::CandidateCost> unchanged_pair() {
    // Uniform 4.4x tail error: cheap picks id 1, oracle agrees.
    return {{/*task_id=*/1, /*invariant=*/0, /*tail_cheap=*/10, /*tail_oracle=*/44, /*discount=*/0},
            {/*task_id=*/2, /*invariant=*/0, /*tail_cheap=*/20, /*tail_oracle=*/88, /*discount=*/0}};
}
static std::vector<CT::CandidateCost> changed_pair() {
    // Differential tail error: cheap picks id 1, oracle prefers id 2.
    return {{1, 0, 10, 400, 0}, {2, 0, 20, 25, 0}};
}

// Drive a Summary the way a correctly wired scheduler would: the engine reports
// each decision it makes, and the probe observes that same decision, agreeing
// with the shipped pick. Used by tests that need a summary that is legitimately
// READABLE so they can then break exactly one property.
static void drive_healthy(CT::Summary& s, long long n, CT::Site site) {
    const std::vector<CT::CandidateCost> c = unchanged_pair();
    const CT::Verdict v = CT::evaluate(c.data(), c.size());
    for (long long i = 0; i < n; ++i) {
        s.note_site_decision(site);                  // engine-side denominator
        s.observe(v, site, /*shipped_task_id=*/1);   // probe agrees with ship
    }
}

// ---------------------------------------------------------------------------
// t1 (gate): PURE tri-state parse -- every arm in one process (uncached).
static void test_parse_tristate() {
    assert(CT::parse_tristate(nullptr) == 0);
    assert(CT::parse_tristate("") == 0);
    assert(CT::parse_tristate("garbage") == 0);
    assert(CT::parse_tristate("on") == 1);
    assert(CT::parse_tristate("1") == 1);
    assert(CT::parse_tristate("off") == -1);
    assert(CT::parse_tristate("0") == -1);
    std::cout << "[ok] parse_tristate\n";
}

// t2 (gate): env override wins over the per-map default; default ships OFF.
static void test_resolve_precedence() {
    assert(CT::resolve(0, 0) == false);   // unset + map off  -> OFF (ship state)
    assert(CT::resolve(0, 1) == true);    // unset + map on   -> ON
    assert(CT::resolve(1, 0) == true);    // env on  beats map off
    assert(CT::resolve(-1, 1) == false);  // env off beats map on
    assert(CT::map_default() == 0);       // DEFAULT-OFF everywhere
    // Token shape must satisfy the verify_knobs regex \w+=\S+ .
    const std::string tok = CT::banner_token();
    const size_t eq = tok.find('=');
    assert(eq != std::string::npos && eq > 0 && eq + 1 < tok.size());
    std::cout << "[ok] resolve_precedence\n";
}

// ---------------------------------------------------------------------------
// t3 (THE DISCRIMINATOR): a UNIFORM tail error -- even 4.4x -- must NOT change
// the argmin. Manhattan being wrong by a constant factor is not, on its own, a
// reason for the kernel to exist. If this test ever goes green by "changed",
// the probe is measuring noise.
static void test_uniform_tail_error_does_not_change_argmin() {
    // Two candidates. Cheap tails 10 and 20; the oracle says both are 4.4x
    // longer (44 and 88). Ordering is preserved -> same pick.
    std::vector<CT::CandidateCost> c = {
        {/*task_id=*/7, /*invariant=*/100, /*tail_cheap=*/10, /*tail_oracle=*/44, /*discount=*/0},
        {/*task_id=*/9, /*invariant=*/100, /*tail_cheap=*/20, /*tail_oracle=*/88, /*discount=*/0},
    };
    const CT::Verdict v = CT::evaluate(c.data(), c.size());
    assert(v.n_candidates == 2);
    assert(v.cheap_pick == 0);
    assert(v.oracle_pick == 0);
    assert(v.argmin_changed == false);
    assert(v.regret == 0);  // nothing lost by pricing in the wrong currency
    std::cout << "[ok] uniform_tail_error_does_not_change_argmin\n";
}

// t4: a DIFFERENTIAL tail error DOES change the argmin. Candidate 0 looks
// cheaper under Manhattan but its chain is walled off (oracle 400); candidate 1
// is the true best. This is the only shape that can justify the kernel.
static void test_differential_tail_error_changes_argmin() {
    std::vector<CT::CandidateCost> c = {
        {7, /*invariant=*/100, /*tail_cheap=*/10, /*tail_oracle=*/400, 0},
        {9, /*invariant=*/100, /*tail_cheap=*/20, /*tail_oracle=*/25, 0},
    };
    const CT::Verdict v = CT::evaluate(c.data(), c.size());
    assert(v.cheap_pick == 0);    // Manhattan prefers the walled chain
    assert(v.oracle_pick == 1);   // truth prefers the open one
    assert(v.argmin_changed == true);
    // The picks must also be reported as TASK IDs: observe() checks the cheap
    // id against the id the scheduler assigned, so a Verdict that only knew
    // array indices could not be engagement-checked at all.
    assert(v.cheap_pick_task_id == 7);
    assert(v.oracle_pick_task_id == 9);
    // Regret is paid in the TRUE currency: 500 (what we took) - 125 (best).
    assert(v.regret == 375);
    std::cout << "[ok] differential_tail_error_changes_argmin\n";
}

// t5: regret is measured in the ORACLE currency and is never negative -- the
// cheap pick can never beat the oracle pick under the oracle's own ranking.
static void test_regret_is_nonnegative_and_zero_when_unchanged() {
    std::vector<CT::CandidateCost> c = {
        {1, 0, 5, 5, 0}, {2, 0, 6, 6, 0}, {3, 0, 7, 7, 0},
    };
    const CT::Verdict v = CT::evaluate(c.data(), c.size());
    assert(v.argmin_changed == false);
    assert(v.regret == 0);
    std::cout << "[ok] regret_nonnegative_and_zero_when_unchanged\n";
}

// t6 (FIDELITY TRAP): the production argmin is strict '<' scanning candidates
// in order, so the FIRST minimum wins. If the probe used '<=' it would report
// phantom argmin changes on ties and fabricate the case for the kernel.
static void test_ties_go_to_first_in_scan_order() {
    std::vector<CT::CandidateCost> c = {
        {1, 100, 10, 10, 0},
        {2, 100, 10, 10, 0},  // exact tie under both currencies
    };
    const CT::Verdict v = CT::evaluate(c.data(), c.size());
    assert(v.cheap_pick == 0);
    assert(v.oracle_pick == 0);
    assert(v.argmin_changed == false);
    std::cout << "[ok] ties_go_to_first_in_scan_order\n";
}

// t7: priced() mirrors SchedExtras::apply_task_age -- subtract the age
// discount, then CLAMP AT ZERO.
static void test_priced_mirrors_apply_task_age_clamp() {
    assert(CT::priced(/*invariant=*/100, /*tail=*/20, /*discount=*/0) == 120);
    assert(CT::priced(100, 20, 50) == 70);
    assert(CT::priced(100, 20, 120) == 0);    // exactly zero
    assert(CT::priced(100, 20, 10000) == 0);  // clamped, not negative
    std::cout << "[ok] priced_mirrors_apply_task_age_clamp\n";
}

// t8 (THE MASK): a large task-age discount clamps BOTH candidates to 0, which
// erases the tail delta entirely and hands the pick to scan order. Chain-tail
// regret is invisible wherever the age discount saturates -- the probe must
// report the same argmin the production code would actually take, not the one
// an unclamped model would.
static void test_age_clamp_masks_tail_regret() {
    std::vector<CT::CandidateCost> c = {
        {1, 100, 10, 400, /*discount=*/10000},
        {2, 100, 20, 25, /*discount=*/10000},
    };
    const CT::Verdict v = CT::evaluate(c.data(), c.size());
    assert(v.cheap_pick == 0);
    assert(v.oracle_pick == 0);      // both clamp to 0 -> tie -> first wins
    assert(v.argmin_changed == false);
    assert(v.regret == 0);
    std::cout << "[ok] age_clamp_masks_tail_regret\n";
}

// ---------------------------------------------------------------------------
// t9: the chain-tail summer mirrors the production loop shape
// (for w=1..n-1: cost += leg(locs[w-1], locs[w])) under two fabricated
// currencies -- no SharedEnvironment anywhere.
static void test_chain_tail_costs_two_currencies() {
    // A 4-waypoint chain. locs[0] is the first WAYPOINT, not the agent: the
    // pickup leg is agent_loc -> locs[0] and is priced separately with
    // fast_dist in BOTH arms, so it never appears in this array.
    // Cheap = |a-b|; oracle = 3x that (a fabricated detour).
    const std::vector<int> locs = {0, 10, 30, 35};
    auto cheap_leg = [](int a, int b) { return std::abs(a - b); };
    auto oracle_leg = [](int a, int b) { return 3 * std::abs(a - b); };

    long long tail_cheap = -1, tail_oracle = -1;
    CT::chain_tail_costs(locs.data(), locs.size(), cheap_leg, oracle_leg,
                         tail_cheap, tail_oracle);
    // Production sums w = 1..n-1 of leg(locs[w-1], locs[w]), i.e. the leg OUT
    // of locs[0] is part of the tail: 0->10=10, 10->30=20, 30->35=5.
    assert(tail_cheap == 35);
    assert(tail_oracle == 105);
    std::cout << "[ok] chain_tail_costs_two_currencies\n";
}

// t10: a single-waypoint task has NO tail -- there is nothing for the kernel to
// reprice. (An orz task averages 5.4 errands; a 1-errand map is immune.)
static void test_single_waypoint_chain_has_zero_tail() {
    const std::vector<int> locs = {42};
    auto cheap_leg = [](int, int) { return 999; };
    auto oracle_leg = [](int, int) { return 999; };
    long long tc = -1, to = -1;
    CT::chain_tail_costs(locs.data(), locs.size(), cheap_leg, oracle_leg, tc, to);
    assert(tc == 0 && to == 0);

    // Empty chain must not read out of bounds either.
    CT::chain_tail_costs(nullptr, 0, cheap_leg, oracle_leg, tc, to);
    assert(tc == 0 && to == 0);
    std::cout << "[ok] single_waypoint_chain_has_zero_tail\n";
}

// t11: degenerate candidate sets. A single candidate can never change the
// argmin (the whole mechanism needs something to switch TO).
static void test_degenerate_candidate_sets() {
    const CT::Verdict empty = CT::evaluate(nullptr, 0);
    assert(empty.n_candidates == 0);
    assert(empty.cheap_pick == -1 && empty.oracle_pick == -1);
    assert(empty.argmin_changed == false && empty.regret == 0);

    std::vector<CT::CandidateCost> one = {{5, 100, 10, 400, 0}};
    const CT::Verdict v = CT::evaluate(one.data(), one.size());
    assert(v.cheap_pick == 0 && v.oracle_pick == 0);
    assert(v.argmin_changed == false);
    assert(v.regret == 0);
    std::cout << "[ok] degenerate_candidate_sets\n";
}

// ---------------------------------------------------------------------------
// t12 (THE VERDICT): the summary accumulates decisions/changes/regret and
// reports a change RATE -- the number this node lives or dies by.
//
// NOTE: an earlier revision of this test asserted change_rate_pct(fresh) == 0.0
// and stopped there, which PINNED the false-KILL reading as correct: a probe
// that never ran read out as "argmin never moves". A rate is only a rate once
// something was counted. Readability is now asserted alongside every rate, and
// the never-ran case is t15's whole subject.
static void test_summary_accumulates_change_rate() {
    CT::Summary s;
    assert(s.decisions == 0 && s.changed == 0);

    const std::vector<CT::CandidateCost> unchanged = unchanged_pair();
    const std::vector<CT::CandidateCost> changed = changed_pair();
    const CT::Verdict v_unchanged = CT::evaluate(unchanged.data(), unchanged.size());
    const CT::Verdict v_changed = CT::evaluate(changed.data(), changed.size());
    for (int i = 0; i < 3; ++i) {
        s.note_site_decision(CT::Site::kBatch);
        s.observe(v_unchanged, CT::Site::kBatch, /*shipped_task_id=*/1);
    }
    s.note_site_decision(CT::Site::kBatch);
    s.observe(v_changed, CT::Site::kBatch, /*shipped_task_id=*/1);

    assert(s.decisions == 4);
    assert(s.changed == 1);
    assert(s.regret_sum == 375);
    assert(s.regret_max == 375);

    // The rate is READABLE (something was counted) and arithmetically 25%.
    const std::optional<double> rate = CT::change_rate_pct(s);
    assert(rate.has_value());
    assert(*rate > 24.9 && *rate < 25.1);
    assert(CT::mean_regret(s).has_value());

    // ...but 4 decisions is NOT a verdict. Arithmetic being defined is not the
    // same as the reading being earned: the sample floor still voids it. This
    // pairing is the point -- a rate must never be reported as trustworthy
    // just because it divided cleanly.
    assert(s.decisions < CT::kMinDecisions);
    assert(CT::verdict_trustworthy(s) == false);
    assert(std::strstr(CT::verdict_void_reason(s), "under-sampled") != nullptr);
    std::cout << "[ok] summary_accumulates_change_rate\n";
}

// t13: the emit is CAPPED and silent while the gate is OFF, so an accidental
// ship cannot spam the eval log or cost anything on the hot path.
//
// The gate is OFF for this whole process: LORR_CHAIN_TAIL is unset and
// env_override() caches on first read, so emit_summary() can be asserted silent
// here for real rather than by inspection.
static void test_emit_is_capped_and_off_is_silent() {
    CT::Summary s;
    const std::vector<CT::CandidateCost> c = changed_pair();
    s.note_site_decision(CT::Site::kBatch);
    s.observe(CT::evaluate(c.data(), c.size()), CT::Site::kBatch, 1);

    // OFF -> not one byte, and the emit budget is not even consumed.
    assert(CT::enabled() == false);
    std::stringstream buf;
    std::streambuf* old = std::cerr.rdbuf(buf.rdbuf());
    CT::emit_summary(s, "gate-off");
    std::cerr.rdbuf(old);
    assert(buf.str().empty());

    int emitted = 0;
    for (int i = 0; i < CT::kMaxEmits + 5; ++i) {
        if (s.should_emit()) emitted++;
    }
    assert(emitted == CT::kMaxEmits);
    std::cout << "[ok] emit_is_capped_and_off_is_silent\n";
}

// ---------------------------------------------------------------------------
// t14 (ENGAGEMENT, and why it is NOT an assert): the probe's cheap arm must
// reproduce what the scheduler ACTUALLY ASSIGNED, or the probe is not modelling
// production and the verdict is void. The receipt is the shipped task_id -- an
// engine-side, downstream observable -- not a counter the probe increments
// about its own arithmetic.
//
// This MUST be a live counter, not assert(): production TUs compile -DNDEBUG
// (CMakeLists.txt defaults CMAKE_BUILD_TYPE=RELEASE; the Makefile passes
// Release), which is exactly why every test target carries an explicit -UNDEBUG.
// An assert() in src/TaskScheduler.cpp is STRIPPED and would silently prove
// nothing.
//
// Non-zero engage_mismatch is also the g_precomputed PREMISE CHECK: if the BFS
// warm-up ever covers the map, production prices the tail with fast_dist, the
// cheap arm diverges from the shipped pick, and the whole mispricing this node
// exists to measure is absent. Report it; never abort a run over it.
static void test_engagement_counter_survives_ndebug() {
    const std::vector<CT::CandidateCost> c = unchanged_pair();
    const CT::Verdict v = CT::evaluate(c.data(), c.size());
    assert(v.cheap_pick_task_id == 1);  // the probe predicts the scheduler took task 1

    CT::Summary s;
    assert(s.engage_mismatch == 0);

    // The scheduler really did assign task 1 -> the probe models production.
    s.note_site_decision(CT::Site::kBatch);
    s.observe(v, CT::Site::kBatch, /*shipped_task_id=*/1);
    assert(s.engage_mismatch == 0);
    assert(s.engage_checks == 1);

    // The scheduler assigned task 2 while the probe's cheap arm said task 1 ->
    // counted, not aborted. The verdict is VOID, which is NOT a KILL.
    s.note_site_decision(CT::Site::kBatch);
    s.observe(v, CT::Site::kBatch, /*shipped_task_id=*/2);
    assert(s.engage_mismatch == 1);
    assert(s.engage_checks == 2);
    assert(CT::verdict_trustworthy(s) == false);

    // Even at full sample size and full site coverage, a single mismatch keeps
    // the verdict void: the probe is broken, so its low change rate is not
    // evidence that the kernel is dead.
    drive_healthy(s, CT::kMinDecisions, CT::Site::kBatch);
    assert(s.decisions > CT::kMinDecisions);
    assert(CT::site_coverage_complete(s) == true);
    assert(CT::verdict_trustworthy(s) == false);
    assert(std::strstr(CT::verdict_void_reason(s), "engage-mismatch") != nullptr);
    std::cout << "[ok] engagement_counter_survives_ndebug\n";
}

// ---------------------------------------------------------------------------
// t15 (D1 -- THE FALSE KILL): a Summary that observed NOTHING must be
// UNREADABLE. This is the exact failure this node exists to not commit: with
// change_rate_pct returning 0.0 and trustworthy checking only engage_mismatch,
// a probe that never ran printed "change_rate=0% trustworthy=yes" -- which
// reads as "the exact tail never moves an argmin" and KILLS the portal kernel
// on the strength of no measurement at all. Silence is not a pass.
static void test_never_ran_summary_is_unreadable() {
    CT::Summary fresh;
    assert(fresh.decisions == 0);
    assert(fresh.engage_mismatch == 0);  // trivially clean -- proves nothing

    // The verdict number must be ABSENT, not zero. A 0.0 here is
    // indistinguishable from a real "argmin never moved" finding.
    assert(CT::change_rate_pct(fresh).has_value() == false);
    assert(CT::mean_regret(fresh).has_value() == false);

    // And the verdict must refuse to be read, naming why.
    assert(CT::verdict_trustworthy(fresh) == false);
    assert(std::strstr(CT::verdict_void_reason(fresh), "never-ran") != nullptr);

    // The emitted line must say so out loud: no reader should have to know that
    // decisions=0 invalidates the rate printed next to it.
    assert(CT::coverage_share_pct(fresh, CT::Site::kBatch).has_value() == false);
    assert(CT::coverage_share_pct(fresh, CT::Site::kNormal).has_value() == false);
    std::cout << "[ok] never_ran_summary_is_unreadable\n";
}

// t16 (D2 -- AN UNCHECKED CHECK IS NOT A PASS): engage_mismatch == 0 must not
// be readable as "all matched" unless the check actually ran on every decision.
// The old note_engagement() was a separate call nothing forced you to make, so
// 1000 observations with no engagement check at all reported
// "decisions=1000 engage_mismatch=0 trustworthy=yes".
static void test_engagement_is_coupled_to_observation() {
    // STRUCTURAL: the check lives inside observe(), so a decision cannot be
    // recorded without it. Every decision drives engage_checks in lockstep.
    CT::Summary s;
    drive_healthy(s, CT::kMinDecisions, CT::Site::kBatch);
    assert(s.decisions == CT::kMinDecisions);
    assert(s.engage_checks == s.decisions);  // no way to observe without checking
    assert(CT::verdict_trustworthy(s) == true);

    // ENFORCED: if the counters ever diverge (a future uncoupled path), the
    // verdict is void rather than silently readable -- engage_mismatch == 0
    // would then cover decisions nobody checked.
    CT::Summary uncoupled;
    drive_healthy(uncoupled, CT::kMinDecisions, CT::Site::kBatch);
    uncoupled.engage_checks -= 1;  // one decision went unchecked
    assert(uncoupled.engage_mismatch == 0);  // still "clean" -- and meaningless
    assert(CT::verdict_trustworthy(uncoupled) == false);
    assert(std::strstr(CT::verdict_void_reason(uncoupled), "engagement-uncoupled") != nullptr);
    std::cout << "[ok] engagement_is_coupled_to_observation\n";
}

// t17 (D3 -- A VERDICT THAT CANNOT NAME ITS SITE IS NOT A VERDICT): the two
// scheduler sites are mutually exclusive and selected by fleet size. orz
// (teamSize 1800-6500, all free at t=0) assigns through the BATCH path, which
// RETURNS before the NORMAL path is reached. A probe wired only to NORMAL would
// measure zero on its own target map -- so coverage is per-site, and the ENGINE
// owns the denominator.
static void test_site_coverage_is_engine_side_and_per_site() {
    // A probe wired only to NORMAL, on a run whose decisions went through
    // BATCH. It has a full sample and a clean engagement check -- and it is
    // still not a verdict, because the site it measured is not the site the
    // fleet used.
    CT::Summary partial;
    drive_healthy(partial, CT::kMinDecisions, CT::Site::kNormal);
    for (int i = 0; i < 50000; ++i) partial.note_site_decision(CT::Site::kBatch);

    assert(partial.decisions == CT::kMinDecisions);
    assert(partial.engage_mismatch == 0);
    assert(CT::change_rate_pct(partial).has_value());  // arithmetically defined
    assert(CT::site_coverage_complete(partial) == false);
    assert(CT::verdict_trustworthy(partial) == false);
    assert(std::strstr(CT::verdict_void_reason(partial), "site-coverage-incomplete") != nullptr);

    // Coverage is reported per site, so the verdict can state its share: the
    // batch site was 0% observed, the normal site 100%.
    const std::optional<double> batch_share = CT::coverage_share_pct(partial, CT::Site::kBatch);
    const std::optional<double> normal_share = CT::coverage_share_pct(partial, CT::Site::kNormal);
    assert(batch_share.has_value() && *batch_share == 0.0);
    assert(normal_share.has_value() && *normal_share == 100.0);

    // "0 of 0" IS NOT COVERAGE, IT IS NO INFORMATION. The predicate must carry
    // this standalone rather than leaning on verdict_void_reason() happening to
    // check `decisions` first: an empty Summary trivially satisfies
    // observed==made at every site, so without the made_total clause a probe
    // that never ran reports FULL coverage. That is the same false-KILL shape
    // as D1, one predicate deeper -- and a mutation run caught it live: the
    // clause survived deletion GREEN until this assert existed.
    CT::Summary nothing;
    assert(CT::site_coverage_complete(nothing) == false);

    // Wire the batch site too and the verdict becomes readable.
    CT::Summary full;
    drive_healthy(full, CT::kMinDecisions, CT::Site::kNormal);
    drive_healthy(full, CT::kMinDecisions, CT::Site::kBatch);
    assert(CT::site_coverage_complete(full) == true);
    assert(CT::verdict_trustworthy(full) == true);

    // observe() must NEVER author its own denominator: a numerator that writes
    // `made` cannot witness its own absence. Observing without the engine
    // having reported the decision shows up as over-coverage, not as a pass.
    CT::Summary self_certified;
    const std::vector<CT::CandidateCost> c = unchanged_pair();
    const CT::Verdict v = CT::evaluate(c.data(), c.size());
    self_certified.observe(v, CT::Site::kBatch, 1);
    assert(self_certified.made_at[0] == 0);   // observe() did not write it
    assert(self_certified.observed_at[0] == 1);
    assert(CT::site_coverage_complete(self_certified) == false);
    std::cout << "[ok] site_coverage_is_engine_side_and_per_site\n";
}

// t18 (THE SAMPLE FLOOR IS NAMED): a handful of decisions is not a rate. The
// floor is a named constant, is cleared by orz's first batch tick (~1800
// decisions at teamSize 1800), and is the last gate between "the probe barely
// engaged" and a KILL.
static void test_named_sample_floor_gates_the_verdict() {
    assert(CT::kMinDecisions > 0);

    CT::Summary just_under;
    drive_healthy(just_under, CT::kMinDecisions - 1, CT::Site::kBatch);
    assert(CT::change_rate_pct(just_under).has_value());  // readable arithmetic
    assert(CT::verdict_trustworthy(just_under) == false);  // unreadable verdict
    assert(std::strstr(CT::verdict_void_reason(just_under), "under-sampled") != nullptr);

    CT::Summary at_floor;
    drive_healthy(at_floor, CT::kMinDecisions, CT::Site::kBatch);
    assert(CT::verdict_trustworthy(at_floor) == true);
    assert(std::strcmp(CT::verdict_void_reason(at_floor), "") == 0);
    std::cout << "[ok] named_sample_floor_gates_the_verdict\n";
}

// t20 (THE ORACLE MUST BE AN ORACLE): if the second arm never disagrees with
// the first, the probe compared Manhattan to itself and 0% change is an
// arithmetic identity, not a measurement.
//
// This is a live wiring hazard, not a hypothetical. The natural oracle leg is
// fast_dist(), which returns the ALT bound only when DistOracle::enabled() &&
// alt_queries_enabled() and otherwise falls through to get_h() -- and on a
// large map get_h() IS Manhattan. So wiring the obvious thing with ALT off
// yields a probe that is fully engaged (the cheap arm still reproduces every
// shipped pick), fully covered, above the sample floor, and reports a
// trustworthy 0% KILL on the kernel. Every other guard in this header passes.
static void test_degenerate_oracle_voids_the_verdict() {
    // Both arms identical -- exactly what fast_dist() gives back when ALT is
    // off on a large map.
    const std::vector<CT::CandidateCost> same = {{1, 0, 10, 10, 0}, {2, 0, 20, 20, 0}};
    const CT::Verdict v = CT::evaluate(same.data(), same.size());
    assert(v.argmin_changed == false);          // guaranteed, not observed
    assert(v.tail_delta_at_cheap_pick == 0);    // the tell

    CT::Summary s;
    for (long long i = 0; i < CT::kMinDecisions; ++i) {
        s.note_site_decision(CT::Site::kBatch);
        s.observe(v, CT::Site::kBatch, /*shipped_task_id=*/1);
    }
    // Every OTHER guard is satisfied -- this is what makes it dangerous.
    assert(s.decisions >= CT::kMinDecisions);
    assert(s.engage_checks == s.decisions);
    assert(s.engage_mismatch == 0);
    assert(CT::site_coverage_complete(s) == true);
    const std::optional<double> rate = CT::change_rate_pct(s);
    assert(rate.has_value() && *rate == 0.0);   // the KILL, off a null comparison

    // ...and it is still not a verdict.
    assert(s.oracle_differed == 0);
    assert(CT::verdict_trustworthy(s) == false);
    assert(std::strstr(CT::verdict_void_reason(s), "degenerate-oracle") != nullptr);

    // A real oracle disagrees somewhere; orz is 4.4x, so it disagrees loudly.
    CT::Summary real;
    drive_healthy(real, CT::kMinDecisions, CT::Site::kBatch);
    assert(real.oracle_differed == CT::kMinDecisions);
    assert(CT::verdict_trustworthy(real) == true);
    std::cout << "[ok] degenerate_oracle_voids_the_verdict\n";
}

// t19 (THE EMITTED LINE IS THE ARTEFACT): everything above is only true if the
// line a human reads carries it. The never-ran emit must print n/a and VOID
// with a reason -- never a bare 0% next to trustworthy=yes.
static void test_emit_prints_unreadable_as_na_and_void() {
    // format_summary() rather than emit_summary(): the gate caches its env read
    // on first call (t2 already tripped it), so the ON arm is unreachable in
    // this process. t13 covers the OFF arm of the gate against the real
    // emitter; this test covers the CONTENT, which is what a KILL gets argued
    // from and must never be gate-shaped in the first place.
    // The two lines are captured SEPARATELY and asserted separately. They are
    // not interchangeable: "change_rate=0%" is a legitimate, load-bearing
    // reading on the healthy line (1000 decisions, argmin never moved -- a real
    // KILL) and is exactly the forgery on the never-ran line. The whole defect
    // was that those two produced the same text, so a test that greps the
    // concatenation cannot tell them apart either.
    std::stringstream void_buf;
    CT::Summary fresh;
    CT::format_summary(void_buf, fresh, "never-ran");
    const std::string void_line = void_buf.str();

    std::stringstream ok_buf;
    CT::Summary healthy;
    drive_healthy(healthy, CT::kMinDecisions, CT::Site::kBatch);
    CT::format_summary(ok_buf, healthy, "healthy");
    const std::string ok_line = ok_buf.str();

    // THE NEVER-RAN LINE: no number a reader could act on, and a named reason.
    assert(void_line.find("change_rate=n/a") != std::string::npos);
    assert(void_line.find("regret_mean=n/a") != std::string::npos);
    assert(void_line.find("verdict=VOID") != std::string::npos);
    assert(void_line.find("never-ran") != std::string::npos);
    // It must NOT be able to print the KILL. This is the false-KILL forgery:
    // a rate of 0% and a clean bill of health, off zero measurements.
    assert(void_line.find("change_rate=0%") == std::string::npos);
    assert(void_line.find("verdict=READABLE") == std::string::npos);
    assert(void_line.find("trustworthy=yes") == std::string::npos);  // old format
    // Coverage must read as "nothing", not as a satisfied 0/0.
    assert(void_line.find("batch=0/0(n/a)") != std::string::npos);
    assert(void_line.find("normal=0/0(n/a)") != std::string::npos);

    // THE HEALTHY LINE: the SAME 0% rate, and here it IS the verdict -- earned
    // by 1000 engaged, engine-confirmed, fully covered decisions.
    assert(ok_line.find("change_rate=0%") != std::string::npos);
    assert(ok_line.find("verdict=READABLE") != std::string::npos);
    assert(ok_line.find("void_reason") == std::string::npos);
    // ...and it names the site it speaks for, which is what makes it a verdict.
    assert(ok_line.find("batch=1000/1000(100)") != std::string::npos);
    assert(ok_line.find("normal=0/0(n/a)") != std::string::npos);
    assert(ok_line.find("engage_checks=1000") != std::string::npos);
    std::cout << "[ok] emit_prints_unreadable_as_na_and_void\n";
}

int main() {
    test_parse_tristate();
    test_resolve_precedence();
    test_uniform_tail_error_does_not_change_argmin();
    test_differential_tail_error_changes_argmin();
    test_regret_is_nonnegative_and_zero_when_unchanged();
    test_ties_go_to_first_in_scan_order();
    test_priced_mirrors_apply_task_age_clamp();
    test_age_clamp_masks_tail_regret();
    test_chain_tail_costs_two_currencies();
    test_single_waypoint_chain_has_zero_tail();
    test_degenerate_candidate_sets();
    test_summary_accumulates_change_rate();
    test_emit_is_capped_and_off_is_silent();
    test_engagement_counter_survives_ndebug();
    test_never_ran_summary_is_unreadable();
    test_engagement_is_coupled_to_observation();
    test_site_coverage_is_engine_side_and_per_site();
    test_named_sample_floor_gates_the_verdict();
    test_degenerate_oracle_voids_the_verdict();
    test_emit_prints_unreadable_as_na_and_void();
    std::cout << "chain_tail_probe: ALL GREEN\n";
    return 0;
}

// AE-1 RED-first tests (docs/ANNEAL_EXEC_PLAN.md §2 AE-1): pure seams of the
// realized-domain annealing layer. The chain driver (run_anneal_exec) lives
// in planner.cpp and is integration-covered; everything decision-bearing
// below it -- the gate, the stuck-agent destroy selector, the targeted
// perturbation, the Metropolis math it delegates to, and the framework-free
// replay glue -- is unit-tested here. Build with -UNDEBUG so asserts stay
// live in release configs.
//
//   anneal_exec_test off   (default env: gate must be OFF)
//   anneal_exec_test on    (LORR_ANNEAL_EXEC=on: gate must be ON)
#include <cassert>
#include <cstring>
#include <random>
#include <vector>

#include "../src/dp_fork/anneal_exec.h"
#include "../src/dp_fork/restart_racing.h"

using namespace DPFork;

// t1: gate -- default OFF (eval box sets no env vars => byte-identical
// planner); LORR_ANNEAL_EXEC=on flips it. Mode chosen by argv, env pinned
// per-ctest-entry (h0_probe_test pattern).
static void test_gate(bool expect_on) {
    assert(AnnealExec::enabled() == expect_on);
    assert(AnnealExec::max_iters() >= 1);  // sane default without env
}

// t2: stuck_ranking -- destroy targets are the agents the incumbent's OWN
// replay showed stuck (RunTrace.max_stuck_streak), longest streak first,
// ties by lower agent id, zero-streak agents excluded (nothing to destroy).
static void test_stuck_ranking() {
    std::vector<long long> streaks = {0, 9, 3, 9};
    std::vector<int> r = AnnealExec::stuck_ranking(streaks);
    assert(r.size() == 3);
    assert(r[0] == 1);  // streak 9, lower id first on tie
    assert(r[1] == 3);  // streak 9
    assert(r[2] == 2);  // streak 3
    assert(AnnealExec::stuck_ranking({}).empty());
    assert(AnnealExec::stuck_ranking({0, 0}).empty());
}

// t3: targeted_perturb -- local move off the incumbent permutation whose
// swap PAIRS are anchored on the destroy ranking (stuck agents), not
// uniform-random (§1.1: destroy is microscope-guided). Must stay a valid
// permutation, be deterministic under a fixed seed, and fall back to plain
// random pairs when nothing is stuck.
static void test_targeted_perturb() {
    const std::vector<int> id = {0, 1, 2, 3, 4, 5};
    const std::vector<int> ranking = {4, 2};
    std::mt19937 rng(42);
    std::vector<int> out = AnnealExec::targeted_perturb(id, ranking, 2, rng);
    assert(out.size() == id.size());
    std::vector<int> sorted = out;
    std::sort(sorted.begin(), sorted.end());
    for (int i = 0; i < 6; i++) assert(sorted[i] == i);  // still a permutation
    assert(out != id);                                   // moved off incumbent
    std::mt19937 rng2(42);
    assert(AnnealExec::targeted_perturb(id, ranking, 2, rng2) == out);  // det.
    // empty ranking: plain-random fallback still yields a valid permutation.
    std::mt19937 rng3(7);
    std::vector<int> fb = AnnealExec::targeted_perturb(id, {}, 2, rng3);
    std::sort(fb.begin(), fb.end());
    for (int i = 0; i < 6; i++) assert(fb[i] == i);
}

// t4: acceptance monotonicity (plan RED t4): an improving-or-equal E is
// ALWAYS accepted regardless of temperature/draw; a worse E is rejected at
// T=0 and accepted under an arbitrarily permissive draw at high T. AE-1
// delegates to Restarts::sa_accept -- pin the contract here so a future
// objective flip (cost vs score) cannot silently invert the chain.
static void test_acceptance_monotone() {
    assert(Restarts::sa_accept(10, 5, 0.0, 0.999));   // better: always
    assert(Restarts::sa_accept(5, 5, 0.0, 0.999));    // equal: always
    assert(!Restarts::sa_accept(4, 5, 0.0, 0.0));     // worse at T=0: never
    assert(Restarts::sa_accept(4, 5, 1e9, 0.0));      // worse, huge T, u=0
}

// t5: walk_from_map -- framework map convention (map[loc] != 0 == obstacle,
// arena_types.h:59-63 evidence block) inverted into arena walkability.
static void test_walk_from_map() {
    const std::vector<int> map = {0, 1, 0, 2};
    const std::vector<std::uint8_t> walk = AnnealExec::walk_from_map(map);
    assert(walk.size() == 4);
    assert(walk[0] == 1 && walk[1] == 0 && walk[2] == 1 && walk[3] == 0);
}

// t6: to_arena_action -- framework enum values match the arena's by design
// (arena_types.h) except NA, which is not a commitable op and clamps to W.
static void test_to_arena_action() {
    assert(AnnealExec::to_arena_action(0) == arena::Action::FW);
    assert(AnnealExec::to_arena_action(1) == arena::Action::CR);
    assert(AnnealExec::to_arena_action(2) == arena::Action::CCR);
    assert(AnnealExec::to_arena_action(3) == arena::Action::W);
    assert(AnnealExec::to_arena_action(4) == arena::Action::W);  // NA -> W
}

// t7: replay_completions -- E through the real multi-tick engine: an 8x8
// open grid, one agent two FW steps from its goal, block {FW, FW},
// max_counter=3 => exactly one completion; the stuck vector comes back
// per-agent for the next destroy selection.
static void test_replay_completions() {
    arena::Grid g;
    g.rows = 8;
    g.cols = 8;
    g.walk = AnnealExec::walk_from_map(std::vector<int>(64, 0));
    std::vector<arena::AgentState> starts(1);
    starts[0].loc = 0;
    starts[0].ori = 0;  // east
    std::vector<std::vector<arena::Action>> block = {
        {arena::Action::FW, arena::Action::FW}};
    std::vector<int> goals = {2};
    std::vector<long long> stuck;
    const long long e = AnnealExec::replay_completions(
        g, starts, block, goals, /*max_counter=*/3, /*window_ticks=*/6,
        /*seed=*/1, &stuck);
    assert(e == 1);
    assert(stuck.size() == 1);
    // determinism: same inputs -> same E.
    assert(AnnealExec::replay_completions(g, starts, block, goals, 3, 6, 1,
                                          nullptr) == 1);
    // truncated window: the 2nd FW cannot land -> zero completions.
    assert(AnnealExec::replay_completions(g, starts, block, goals, 3, 4, 1,
                                          nullptr) == 0);
}

// t8: task-chain replay -- deeper search must price completion of the whole
// current task, not merely arrival at its front errand. A three-step eastbound
// chain completes three errands but exactly one task; truncating before the
// final errand must report progress without a task completion.
static void test_replay_task_chains() {
    arena::Grid g;
    g.rows = 1;
    g.cols = 4;
    g.walk = AnnealExec::walk_from_map(std::vector<int>(4, 0));
    std::vector<arena::AgentState> starts(1);
    starts[0].loc = 0;
    starts[0].ori = 0;
    const std::vector<std::vector<arena::Action>> block = {{
        arena::Action::FW, arena::Action::FW, arena::Action::FW}};
    const std::vector<std::vector<int>> chains = {{1, 2, 3}};

    std::vector<long long> stuck;
    const AnnealExec::TaskChainValue full = AnnealExec::replay_task_chains(
        g, starts, block, chains, /*max_counter=*/1, /*window_ticks=*/3,
        /*seed=*/7, &stuck);
    assert(full.errands_done == 3);
    assert(full.tasks_done == 1);
    assert(stuck.size() == 1);

    const AnnealExec::TaskChainReplaySummary summary =
        AnnealExec::replay_task_chain_summary(
            g, starts, block, chains, /*max_counter=*/1,
            /*window_ticks=*/3, /*seed=*/7, nullptr);
    assert(summary.value.tasks_done == 1);
    assert(summary.completed_by_agent == std::vector<int>({3}));
    assert(summary.final_states.size() == 1);
    assert(summary.final_states[0].loc == 3);

    const AnnealExec::TaskChainValue truncated =
        AnnealExec::replay_task_chains(
            g, starts, block, chains, /*max_counter=*/1,
            /*window_ticks=*/2, /*seed=*/7, nullptr);
    assert(truncated.errands_done == 2);
    assert(truncated.tasks_done == 0);
}

static void test_checkpoint_progress_is_attributed_per_agent() {
    arena::Grid grid;
    grid.rows = 1;
    grid.cols = 5;
    grid.walk.assign(5, 1);
    std::vector<arena::AgentState> starts(1);
    starts[0].loc = 0;
    starts[0].ori = 0;
    const std::vector<std::vector<arena::Action>> block = {{
        arena::Action::FW, arena::Action::FW,
        arena::Action::FW, arena::Action::FW}};
    const std::vector<std::vector<int>> chains = {{1, 2, 3, 4}};
    const arena::RunTrace trace = ae::replay_candidate_chains(
        grid, starts, block, chains, /*max_counter=*/1,
        /*window_ticks=*/4, /*seed=*/7);

    assert(AnnealExec::completed_errands_by_agent_at(
               trace, chains, /*checkpoint_ticks=*/2) ==
           std::vector<int>({2}));
    assert(AnnealExec::completed_errands_by_agent_at(
               trace, chains, /*checkpoint_ticks=*/3) ==
           std::vector<int>({3}));
}

// t8b: one full replay yields the cumulative task/errand curve at commit,
// p90, and final checkpoints. Completion area rewards earlier real milestone
// events without introducing a distance potential.
static void test_completion_curve_value() {
    arena::Grid grid;
    grid.rows = 1;
    grid.cols = 5;
    grid.walk.assign(5, 1);
    std::vector<arena::AgentState> starts(1);
    starts[0].loc = 0;
    starts[0].ori = 0;
    const std::vector<std::vector<arena::Action>> block = {{
        arena::Action::FW, arena::Action::FW,
        arena::Action::FW, arena::Action::FW}};
    const std::vector<std::vector<int>> chains = {{1, 2, 3, 4}};
    const arena::RunTrace trace = ae::replay_candidate_chains(
        grid, starts, block, chains, /*max_counter=*/1,
        /*window_ticks=*/4, /*seed=*/11);

    const AnnealExec::AnytimeValue complete =
        AnnealExec::completion_curve_value(
            trace, chains, /*evaluated_ticks=*/4,
            /*commit_ticks=*/1, /*p90_ticks=*/3, /*final_ticks=*/4);
    assert(complete.committed.tasks_done == 0);
    assert(complete.committed.errands_done == 1);
    assert(complete.p90.tasks_done == 0);
    assert(complete.p90.errands_done == 3);
    assert(complete.horizon.tasks_done == 1);
    assert(complete.horizon.errands_done == 4);
    assert(complete.task_area_p90 == 0);
    assert(complete.errand_area_p90 == 6);
    assert(complete.p90_complete);
    assert(complete.final_complete);
    assert(complete.near_commit.tasks_done == 0);
    assert(complete.near_commit.errands_done == 2);
    assert(complete.errand_area_near_commit == 3);
    assert(complete.near_commit_complete);

    const AnnealExec::AnytimeValue incomplete =
        AnnealExec::completion_curve_value(
            trace, chains, /*evaluated_ticks=*/2,
            /*commit_ticks=*/1, /*p90_ticks=*/3, /*final_ticks=*/4);
    assert(!incomplete.p90_complete);
    assert(!incomplete.final_complete);
    assert(incomplete.near_commit_complete);
}

// t8c (Phase 3.1 pin): delay injection engages and is deterministic per
// seed. delay_p=1 forces W every tick, so the delayed replay completes
// nothing while the clean replay walks the corridor; two same-seed delayed
// replays agree exactly (episode-index seeding keeps candidates comparable).
static void test_replay_delay_injection_engages_and_is_deterministic() {
    arena::Grid grid;
    grid.rows = 1;
    grid.cols = 5;
    grid.walk.assign(5, 1);
    std::vector<arena::AgentState> starts(1);
    starts[0].loc = 0;
    starts[0].ori = 0;
    const std::vector<std::vector<arena::Action>> block = {{
        arena::Action::FW, arena::Action::FW,
        arena::Action::FW, arena::Action::FW}};
    const std::vector<std::vector<int>> chains = {{1, 2, 3, 4}};

    const arena::RunTrace clean = ae::replay_candidate_chains(
        grid, starts, block, chains, /*max_counter=*/1,
        /*window_ticks=*/4, /*seed=*/11);
    const arena::RunTrace delayed = ae::replay_candidate_chains(
        grid, starts, block, chains, /*max_counter=*/1,
        /*window_ticks=*/4, /*seed=*/11, /*delay_p=*/1.0);
    const arena::RunTrace delayed_again = ae::replay_candidate_chains(
        grid, starts, block, chains, /*max_counter=*/1,
        /*window_ticks=*/4, /*seed=*/11, /*delay_p=*/1.0);

    const AnnealExec::AnytimeValue clean_value =
        AnnealExec::completion_curve_value(clean, chains, 4, 1, 3, 4);
    const AnnealExec::AnytimeValue delayed_value =
        AnnealExec::completion_curve_value(delayed, chains, 4, 1, 3, 4);
    const AnnealExec::AnytimeValue delayed_again_value =
        AnnealExec::completion_curve_value(delayed_again, chains, 4, 1, 3, 4);
    assert(clean_value.horizon.errands_done == 4);
    assert(delayed_value.horizon.errands_done == 0);
    assert(delayed_again_value.horizon.errands_done ==
           delayed_value.horizon.errands_done);
    assert(delayed_again_value.errand_area_p90 ==
           delayed_value.errand_area_p90);
}

// Door-capacity admission must consume the executor-model result, not the
// pre-execution action list. A fully delayed replay therefore exposes a
// realized cell stream that remains at the source for every tick.
static void test_replay_exposes_realized_location_paths() {
    arena::Grid grid;
    grid.rows = 1;
    grid.cols = 3;
    grid.walk.assign(3, 1);
    std::vector<arena::AgentState> starts(1);
    starts[0].loc = 0;
    starts[0].ori = 0;
    const std::vector<std::vector<arena::Action>> block = {{
        arena::Action::FW, arena::Action::FW}};
    const std::vector<std::vector<int>> chains = {{1, 2}};

    const arena::RunTrace delayed = ae::replay_candidate_chains(
        grid, starts, block, chains, /*max_counter=*/1,
        /*window_ticks=*/2, /*seed=*/13, /*delay_p=*/1.0);
    assert(delayed.location_paths.size() == 1);
    assert((delayed.location_paths[0] == std::vector<int>{0, 0, 0}));
    assert(delayed.waiting_ticks.size() == 1);
    assert((delayed.waiting_ticks[0] ==
            std::vector<unsigned char>{1, 1}));
}

// t8d (Phase 3.2 pin): a mid-action start (counter>0, current_action=FW)
// finishes the in-flight tick first and only then consumes the committed
// block, so it outruns the reset world the incumbent replay evaluates.
// max_counter=2: reset needs ticks 1-2 for the first cell; the in-flight
// agent arrives at tick 1 and banks a second errand by tick 3.
static void test_replay_in_flight_start_outruns_reset_world() {
    arena::Grid grid;
    grid.rows = 1;
    grid.cols = 5;
    grid.walk.assign(5, 1);
    const std::vector<std::vector<arena::Action>> block = {{
        arena::Action::FW, arena::Action::FW}};
    const std::vector<std::vector<int>> chains = {{1, 2}};

    std::vector<arena::AgentState> reset(1);
    reset[0].loc = 0;
    reset[0].ori = 0;
    const arena::RunTrace reset_trace = ae::replay_candidate_chains(
        grid, reset, block, chains, /*max_counter=*/2,
        /*window_ticks=*/3, /*seed=*/7);

    std::vector<arena::AgentState> mid_action(1);
    mid_action[0].loc = 0;
    mid_action[0].ori = 0;
    mid_action[0].counter = 1;
    mid_action[0].current_action = arena::Action::FW;
    const arena::RunTrace mid_trace = ae::replay_candidate_chains(
        grid, mid_action, block, chains, /*max_counter=*/2,
        /*window_ticks=*/3, /*seed=*/7);

    const AnnealExec::AnytimeValue reset_value =
        AnnealExec::completion_curve_value(reset_trace, chains, 3, 2, 3, 3);
    const AnnealExec::AnytimeValue mid_value =
        AnnealExec::completion_curve_value(mid_trace, chains, 3, 2, 3, 3);
    assert(reset_value.horizon.errands_done == 1);
    assert(mid_value.horizon.errands_done == 2);
}

// t9: the scalar accepted by the existing Metropolis machinery is a lossless
// lexicographic encoding for one episode: any extra task completion dominates
// every possible difference in intermediate errand progress.
static void test_task_chain_score_dominance() {
    const long long total_remaining_errands = 5;
    const AnnealExec::TaskChainValue one_task{/*tasks_done=*/1,
                                              /*errands_done=*/1};
    const AnnealExec::TaskChainValue errands_only{/*tasks_done=*/0,
                                                  /*errands_done=*/5};
    assert(AnnealExec::encode_task_chain_value(
               one_task, total_remaining_errands) >
           AnnealExec::encode_task_chain_value(
               errands_only, total_remaining_errands));
}

// t10: production snapshots task_pool.locations from idx_next_loc onward.
// Invalid/stale cursors fail closed instead of pricing a fabricated task.
static void test_remaining_task_chain() {
    const std::vector<int> errands = {4, 8, 12};
    assert(AnnealExec::remaining_task_chain(errands, 0) == errands);
    assert(AnnealExec::remaining_task_chain(errands, 1) ==
           std::vector<int>({8, 12}));
    assert(AnnealExec::remaining_task_chain(errands, -1).empty());
    assert(AnnealExec::remaining_task_chain(errands, 3).empty());
    assert(AnnealExec::remaining_task_chain({}, 0).empty());
}

// t11: an anytime candidate must improve the actual p90 completion curve and
// remain no-worse at both the committed and final checkpoints. Neither a
// committed errand regression nor a catastrophic p90/final loss can buy an
// adoption, and an incomplete H32 fallback is never an adoptable result.
static void test_anytime_ordering() {
    const AnnealExec::AnytimeValue incumbent{
        /*committed=*/{1, 2}, /*p90=*/{5, 8}, /*horizon=*/{8, 12},
        /*task_area_p90=*/20, /*errand_area_p90=*/40,
        /*p90_complete=*/true, /*final_complete=*/true};
    const AnnealExec::AnytimeValue four_step_bait{
        {1, 3}, {4, 20}, {3, 30}, 30, 70, true, true};
    const AnnealExec::AnytimeValue committed_regression{
        {1, 1}, {5, 9}, {8, 12}, 24, 45, true, true};
    const AnnealExec::AnytimeValue p90_improver{
        {1, 2}, {5, 9}, {8, 12}, 24, 45, true, true};
    const AnnealExec::AnytimeValue final_collapse{
        {1, 2}, {6, 9}, {7, 100}, 30, 50, true, true};
    const AnnealExec::AnytimeValue incomplete{
        {1, 3}, {6, 10}, {9, 20}, 40, 60, false, false};

    assert(!AnnealExec::anytime_admissible(four_step_bait, incumbent));
    assert(!AnnealExec::anytime_admissible(
        committed_regression, incumbent));
    assert(AnnealExec::anytime_admissible(p90_improver, incumbent));
    assert(!AnnealExec::anytime_admissible(final_collapse, incumbent));
    assert(!AnnealExec::anytime_admissible(incomplete, incumbent));
}

// t11b: the committed-prefix contract is lexicographic in (tasks, errands).
// An errands-only regression is forbidden, an equal committed prefix may buy
// a strict p90 gain, and a task gain dominates a lower errand count.
static void test_anytime_admission_contract() {
    const AnnealExec::AnytimeValue incumbent{
        /*committed=*/{0, 13}, /*p90=*/{0, 13}, /*horizon=*/{0, 13},
        /*task_area_p90=*/0, /*errand_area_p90=*/13,
        /*p90_complete=*/true, /*final_complete=*/true};
    const AnnealExec::AnytimeValue committed_errand_regression{
        {0, 11}, {0, 14}, {0, 14}, 0, 14, true, true};
    const AnnealExec::AnytimeValue equal_commit_p90_gain{
        {0, 13}, {0, 14}, {0, 14}, 0, 14, true, true};
    const AnnealExec::AnytimeValue committed_task_gain{
        {1, 0}, {1, 0}, {1, 0}, 1, 0, true, true};

    assert(!AnnealExec::anytime_admissible(
        committed_errand_regression, incumbent));
    assert(AnnealExec::anytime_admissible(
        equal_commit_p90_gain, incumbent));
    assert(AnnealExec::anytime_admissible(
        committed_task_gain, incumbent));
}

// t12: reduction is deterministic and ranks direct p90 task throughput before
// completion timing, errands, and the final tie-break. Every candidate remains
// subject to the unchanged incumbent's safety rails.
static void test_anytime_best_index() {
    const AnnealExec::AnytimeValue incumbent{
        {1, 2}, {5, 8}, {8, 12}, 20, 40, true, true};
    const AnnealExec::AnytimeValue incomplete{
        {1, 3}, {9, 20}, {12, 30}, 90, 100, false, false};
    const AnnealExec::AnytimeValue errand_gain{
        {1, 2}, {5, 9}, {8, 12}, 21, 44, true, true};
    const AnnealExec::AnytimeValue task_gain{
        {1, 2}, {6, 8}, {8, 12}, 18, 38, true, true};
    const AnnealExec::AnytimeValue same_task_earlier{
        {1, 2}, {6, 8}, {8, 12}, 25, 38, true, true};

    assert(AnnealExec::anytime_best_index(
               incumbent, {incomplete, incumbent}) == -1);
    assert(AnnealExec::anytime_best_index(
               incumbent,
               {errand_gain, task_gain, same_task_earlier}) == 2);
}

// Door pressure is a safety rail, never a substitute for throughput. A route
// candidate whose p90 task-chain is merely tied must remain inadmissible even
// when every door component improves. Once p90 throughput strictly improves,
// the same component-wise door rail allows the candidate.
static void test_door_capacity_tie_break() {
    AnnealExec::AnytimeValue incumbent{
        {1, 2}, {5, 8}, {8, 12}, 20, 40, true, true};
    incumbent.door_overload_area = 90;
    incumbent.door_opposing_area = 20;
    incumbent.door_demand_square = 60;

    AnnealExec::AnytimeValue lower_capacity = incumbent;
    lower_capacity.door_overload_area = 40;
    lower_capacity.door_opposing_area = 10;
    lower_capacity.door_demand_square = 36;
    assert(!AnnealExec::anytime_admissible(lower_capacity, incumbent));
    assert(AnnealExec::anytime_rank_better(lower_capacity, incumbent));
    assert(AnnealExec::anytime_best_index(
               incumbent, {incumbent, lower_capacity}) == -1);

    AnnealExec::AnytimeValue throughput_gain = lower_capacity;
    throughput_gain.p90.errands_done += 1;
    assert(AnnealExec::anytime_admissible(throughput_gain, incumbent));
    assert(AnnealExec::anytime_best_index(
               incumbent, {lower_capacity, throughput_gain}) == 1);

    AnnealExec::AnytimeValue throughput_regression = lower_capacity;
    throughput_regression.p90.errands_done = 7;
    assert(!AnnealExec::anytime_admissible(
        throughput_regression, incumbent));

    AnnealExec::AnytimeValue timing_regression = lower_capacity;
    timing_regression.errand_area_p90 = incumbent.errand_area_p90 - 1;
    assert(!AnnealExec::anytime_admissible(timing_regression, incumbent));

    AnnealExec::AnytimeValue capacity_tradeoff = incumbent;
    capacity_tradeoff.door_overload_area = 40;
    capacity_tradeoff.door_opposing_area = 21;
    assert(!AnnealExec::anytime_admissible(capacity_tradeoff, incumbent));

    AnnealExec::AnytimeValue throughput_gain_with_tradeoff = capacity_tradeoff;
    throughput_gain_with_tradeoff.p90.tasks_done += 1;
    assert(!AnnealExec::anytime_admissible(
        throughput_gain_with_tradeoff, incumbent));

    AnnealExec::AnytimeValue delayed_to_flatten_arrivals = lower_capacity;
    delayed_to_flatten_arrivals.door_queue_hold_area = 1;
    assert(!AnnealExec::anytime_admissible(
        delayed_to_flatten_arrivals, incumbent));

    AnnealExec::AnytimeValue higher_door_exposure = lower_capacity;
    higher_door_exposure.door_occupancy_area = 1;
    assert(!AnnealExec::anytime_admissible(
        higher_door_exposure, incumbent));

    AnnealExec::AnytimeValue higher_door_wait = lower_capacity;
    higher_door_wait.door_wait_area = 1;
    assert(!AnnealExec::anytime_admissible(
        higher_door_wait, incumbent));
}

// Repair-plan Phase 2.3: the alternative rank arm promotes realized task area
// at 2x the committed block before falling back to the existing p90 order.
// Admission safety remains unchanged; this test varies ranking only.
static void test_admission_rank_mode(const char* expected_env_mode) {
    using AnnealExec::AdmissionRankMode;
    assert(AnnealExec::parse_admission_rank_mode(nullptr) ==
           AdmissionRankMode::kP90);
    assert(AnnealExec::parse_admission_rank_mode("p90") ==
           AdmissionRankMode::kP90);
    assert(AnnealExec::parse_admission_rank_mode("near_commit") ==
           AdmissionRankMode::kNearCommit);
    assert(AnnealExec::parse_admission_rank_mode("chain_eta") ==
           AdmissionRankMode::kChainEta);
    assert(AnnealExec::parse_admission_rank_mode("invalid") ==
           AdmissionRankMode::kP90);
    assert(std::strcmp(AnnealExec::admission_rank_mode_name(
               AnnealExec::admission_rank_mode()), expected_env_mode) == 0);

    AnnealExec::AnytimeValue p90_winner{
        {1, 2}, {6, 8}, {8, 12}, 30, 40, true, true};
    AnnealExec::AnytimeValue near_winner{
        {1, 2}, {6, 8}, {8, 12}, 20, 40, true, true};
    p90_winner.task_area_near_commit = 2;
    near_winner.task_area_near_commit = 9;
    p90_winner.near_commit_complete = true;
    near_winner.near_commit_complete = true;
    assert(AnnealExec::anytime_rank_better(
        p90_winner, near_winner, AdmissionRankMode::kP90));
    assert(AnnealExec::anytime_rank_better(
        near_winner, p90_winner, AdmissionRankMode::kNearCommit));
}

// t13: the prefix depth mirrors the executor formula and its diagnostic
// override, then clamps to the planner block actually available.
static void test_resolve_commit_depth() {
    assert(AnnealExec::resolve_commit_depth(
               /*plan_depth=*/8, /*min_comm_ms=*/1000,
               /*action_ms=*/100, /*max_counter=*/3,
               /*override_depth=*/0) == 4);
    assert(AnnealExec::resolve_commit_depth(8, 1000, 100, 3, 6) == 6);
    assert(AnnealExec::resolve_commit_depth(4, 1000, 100, 3, 8) == 4);
    assert(AnnealExec::resolve_commit_depth(0, 1000, 100, 3, 0) == 0);
}

// Repair-plan Phase 2.2: evaluation keeps the full horizon by default. The
// two experiment arms may move only the final safety checkpoint to p90 or to
// twice the committed block; proposal/search depth remains unchanged.
static void test_eval_horizon_mode(const char* expected_env_mode) {
    using AnnealExec::EvalHorizonMode;
    assert(AnnealExec::parse_eval_horizon_mode(nullptr) ==
           EvalHorizonMode::kFull);
    assert(AnnealExec::parse_eval_horizon_mode("full") ==
           EvalHorizonMode::kFull);
    assert(AnnealExec::parse_eval_horizon_mode("p90") ==
           EvalHorizonMode::kP90);
    assert(AnnealExec::parse_eval_horizon_mode("commit_mult") ==
           EvalHorizonMode::kCommitMultiple);
    assert(AnnealExec::parse_eval_horizon_mode("invalid") ==
           EvalHorizonMode::kFull);
    assert(std::strcmp(AnnealExec::eval_horizon_mode_name(
               EvalHorizonMode::kCommitMultiple), "commit_mult") == 0);
    assert(std::strcmp(AnnealExec::eval_horizon_mode_name(
               AnnealExec::eval_horizon_mode()), expected_env_mode) == 0);
    assert(AnnealExec::resolve_eval_horizon_steps(
               EvalHorizonMode::kFull, 4, 18, 36) == 36);
    assert(AnnealExec::resolve_eval_horizon_steps(
               EvalHorizonMode::kP90, 4, 18, 36) == 18);
    assert(AnnealExec::resolve_eval_horizon_steps(
               EvalHorizonMode::kCommitMultiple, 4, 18, 36) == 8);
    assert(AnnealExec::resolve_eval_horizon_steps(
               EvalHorizonMode::kCommitMultiple, 4, 18, 6) == 6);
}

// t14: candidate identity telemetry must distinguish both action content and
// row boundaries, while remaining deterministic for an identical block.
static void test_candidate_block_hash() {
    const std::vector<std::vector<arena::Action>> first = {{
        arena::Action::FW, arena::Action::W}, {arena::Action::CR}};
    const std::vector<std::vector<arena::Action>> same = first;
    const std::vector<std::vector<arena::Action>> different_action = {{
        arena::Action::FW, arena::Action::CR}, {arena::Action::CR}};
    const std::vector<std::vector<arena::Action>> different_rows = {{
        arena::Action::FW}, {arena::Action::W, arena::Action::CR}};

    const std::uint64_t first_hash =
        AnnealExec::candidate_block_hash(first);
    assert(first_hash == AnnealExec::candidate_block_hash(same));
    assert(first_hash != AnnealExec::candidate_block_hash(different_action));
    assert(first_hash != AnnealExec::candidate_block_hash(different_rows));
    assert(AnnealExec::unique_hash_count(
               {first_hash, first_hash,
                AnnealExec::candidate_block_hash(different_action)}) == 2);
}

// t14b: objective diversity includes every completion-curve checkpoint and
// timing area, separately from action diversity.
static void test_anytime_value_hash() {
    const AnnealExec::AnytimeValue base{
        {1, 2}, {2, 3}, {3, 4}, 10, 20, true, true};
    AnnealExec::AnytimeValue p90_change = base;
    p90_change.p90.errands_done = 4;
    AnnealExec::AnytimeValue area_change = base;
    area_change.task_area_p90 = 11;
    AnnealExec::AnytimeValue near_change = base;
    near_change.task_area_near_commit = 1;
    AnnealExec::AnytimeValue door_change = base;
    door_change.door_overload_area = 1;
    assert(AnnealExec::anytime_value_hash(base) ==
           AnnealExec::anytime_value_hash(base));
    assert(AnnealExec::anytime_value_hash(base) !=
           AnnealExec::anytime_value_hash(p90_change));
    assert(AnnealExec::anytime_value_hash(base) !=
           AnnealExec::anytime_value_hash(area_change));
    assert(AnnealExec::anytime_value_hash(base) !=
           AnnealExec::anytime_value_hash(near_change));
    assert(AnnealExec::anytime_value_hash(base) !=
           AnnealExec::anytime_value_hash(door_change));
}

// t15: deterministic strided sharding assigns every candidate exactly once,
// clamps excess threads, and preserves candidate indices independently of
// worker scheduling.
static void test_parallel_shards() {
    const auto shards = AnnealExec::strided_shards(10, 3);
    assert(shards.size() == 3);
    assert(shards[0] == std::vector<int>({0, 3, 6, 9}));
    assert(shards[1] == std::vector<int>({1, 4, 7}));
    assert(shards[2] == std::vector<int>({2, 5, 8}));

    const auto clamped = AnnealExec::strided_shards(2, 32);
    assert(clamped.size() == 2);
    assert(clamped[0] == std::vector<int>({0}));
    assert(clamped[1] == std::vector<int>({1}));
    assert(AnnealExec::strided_shards(0, 32).empty());
}

// t16: worker timing reduction exposes actual busy-width and distribution,
// not merely the number of spawned threads.
static void test_parallel_time_summary() {
    const AnnealExec::ParallelTimeSummary summary =
        AnnealExec::summarize_parallel_times(
            /*worker_us=*/{100, 200, 300, 400}, /*wall_us=*/250);
    assert(summary.worker_total_us == 1000);
    assert(summary.worker_min_us == 100);
    assert(summary.worker_p50_us == 200);
    assert(summary.worker_p95_us == 400);
    assert(summary.worker_max_us == 400);
    assert(summary.effective_cores == 4.0);

    const AnnealExec::ParallelTimeSummary empty =
        AnnealExec::summarize_parallel_times({}, 0);
    assert(empty.worker_total_us == 0);
    assert(empty.effective_cores == 0.0);
}

// t17: the adaptive horizon starts at assigned-agent p90, not its mean and not
// a shallower percentile. The second/third stages add x1.5/x2 slack for turns,
// doors, and joint interference while preserving an explicit 90% coverage
// interpretation at the first checkpoint.
static void test_progressive_horizons_from_p90() {
    // The framework commit block is only four actions. It must not become the
    // search cap: a route candidate has to reach the first door before the
    // existing replay objective can distinguish it.
    assert(AnnealExec::deep_search_horizon_cap(/*commit_steps=*/4) == 128);
    const std::vector<std::vector<int>> committed =
        AnnealExec::committed_prefix(
            std::vector<std::vector<int>>{{1, 2, 3}, {4, 5, 6}},
            /*commit_steps=*/2);
    assert(committed ==
           std::vector<std::vector<int>>({{1, 2}, {4, 5}}));
    const std::vector<std::vector<int>> deep_candidate = {
        {1, 2, 3, 4, 5, 6}, {7, 8, 9, 10, 11, 12}};
    const std::vector<std::vector<int>> short_incumbent = {
        {9, 9, 9, 9}, {8, 8, 8, 8}};
    const std::vector<std::vector<int>> admitted =
        AnnealExec::executor_admitted_block(
            deep_candidate, short_incumbent, /*preview_steps=*/4);
    assert(admitted ==
           std::vector<std::vector<int>>({{1, 2, 3, 4}, {7, 8, 9, 10}}));

    const AnnealExec::ProgressiveHorizons horizons =
        AnnealExec::p90_progressive_horizons(
            /*distances=*/{2, 4, 6, 8, 10, 12, 14, 16, 18, 20},
            /*configured_cap=*/128);
    assert(horizons.p90_distance == 18);
    assert(horizons.steps == std::vector<int>({18, 27, 36}));
    assert(AnnealExec::incumbent_rollout_steps(
               /*baseline_steps=*/4, horizons) == 4);
    // A fleet p90 distance is not a completion certificate for the changed
    // agent.  Deferred admission inspects the whole available service window
    // and later requires a paired next-errand completion inside it.
    assert(AnnealExec::executor_service_eval_steps(
               /*commit_steps=*/4, /*service_window_steps=*/36,
               /*available_steps=*/36) == 36);
    assert(AnnealExec::executor_service_eval_steps(
               /*commit_steps=*/4, /*service_window_steps=*/80,
               /*available_steps=*/48) == 48);

    // p90 ignores the single maximum outlier: nearest-rank p90 is 9, not 100.
    const AnnealExec::ProgressiveHorizons robust =
        AnnealExec::p90_progressive_horizons(
            {1, 2, 3, 4, 5, 6, 7, 8, 9, 100}, 128);
    assert(robust.p90_distance == 9);
    assert(robust.steps == std::vector<int>({16, 18}));
    assert(robust.steps.back() == 18);

    // The configured LORR_NUM_STEPS value remains a hard experiment cap, and
    // duplicate clamped stages collapse deterministically.
    const AnnealExec::ProgressiveHorizons capped =
        AnnealExec::p90_progressive_horizons({20, 40, 60, 80}, 32);
    assert(capped.steps == std::vector<int>({32}));
    assert(AnnealExec::p90_progressive_horizons({}, 48).steps ==
           std::vector<int>({16}));
    assert(AnnealExec::p90_progressive_horizons({5}, 8).steps ==
           std::vector<int>({8}));
}

// t18: a progressive wave owns stable global candidate ids across stages and
// waves. Seeds derive from these ids, never from worker or scheduling order.
static void test_progressive_candidate_ids() {
    assert(AnnealExec::bounded_candidate_budget(-1, 24) == 24);
    assert(AnnealExec::bounded_candidate_budget(0, 24) == 24);
    assert(AnnealExec::bounded_candidate_budget(4096, 24) == 4096);
    assert(AnnealExec::bounded_candidate_budget(50000, 24) == 16384);
    assert(!AnnealExec::progressive_requested(256));
    assert(AnnealExec::progressive_requested(257));
    assert(AnnealExec::portal_route_only_candidate(0));
    assert(!AnnealExec::portal_route_only_candidate(1));
    assert(AnnealExec::portal_route_only_candidate(2));
    assert(AnnealExec::candidate_ids(/*first_id=*/0, /*count=*/4) ==
           std::vector<int>({0, 1, 2, 3}));
    assert(AnnealExec::candidate_ids(/*first_id=*/4, /*count=*/4) ==
           std::vector<int>({4, 5, 6, 7}));
    assert(AnnealExec::candidate_ids(12, 0).empty());
}

// t19: deadline admission reserves framework headroom and uses the measured
// previous stage as a conservative x1.25 predictor. No clock is hidden in the
// decision, so the policy itself is directly testable.
static void test_progressive_deadline_admission() {
    assert(AnnealExec::should_start_progressive_stage(
        /*remaining_us=*/900000, /*previous_stage_us=*/0,
        /*reserve_us=*/100000));
    assert(AnnealExec::should_start_progressive_stage(
        500000, 300000, 100000));  // need 475000
    assert(!AnnealExec::should_start_progressive_stage(
        474999, 300000, 100000));
    assert(!AnnealExec::should_start_progressive_stage(
        100000, 0, 100000));
}

// t20: the simulator grants a longer initialization call, but this room
// experiment is explicitly spending the normal 1000ms planning window. The
// progressive refiner therefore cannot silently turn a 2000ms first call into
// a one-off deeper search.
static void test_progressive_window_budget() {
    assert(AnnealExec::progressive_window_budget_us(-1) == 0);
    assert(AnnealExec::progressive_window_budget_us(0) == 0);
    assert(AnnealExec::progressive_window_budget_us(500) == 500000);
    assert(AnnealExec::progressive_window_budget_us(1000) == 1000000);
    assert(AnnealExec::progressive_window_budget_us(2000) == 1000000);
}

// t21: before p90, an equal committed prefix survives when its optimistic p90
// value can strictly improve and its final upper bound can preserve the base.
// Neither an equal p90 bound nor a final task collapse is admissible.
static void test_optimistic_task_chain_bound() {
    arena::Grid grid;
    grid.rows = 1;
    grid.cols = 8;
    grid.walk.assign(8, 1);

    AnnealExec::TaskChainReplaySummary partial;
    partial.value = {/*tasks_done=*/0, /*errands_done=*/1};
    partial.completed_by_agent = {1};
    partial.final_states.resize(1);
    partial.final_states[0].loc = 1;
    const std::vector<std::vector<int>> chains = {{1, 3, 7}};

    const AnnealExec::TaskChainValue short_upper =
        AnnealExec::optimistic_horizon_upper_bound(
            grid, partial, chains, /*remaining_action_steps=*/2);
    assert(short_upper.tasks_done == 0);
    assert(short_upper.errands_done == 2);

    const AnnealExec::TaskChainValue long_upper =
        AnnealExec::optimistic_horizon_upper_bound(
            grid, partial, chains, /*remaining_action_steps=*/6);
    assert(long_upper.tasks_done == 1);
    assert(long_upper.errands_done == 3);

    const AnnealExec::AnytimeValue incumbent{
        {1, 2}, {0, 2}, {1, 3}, 0, 0, true, true};
    const AnnealExec::AnytimeValue partial_value{
        {1, 2}, partial.value, partial.value, 0, 0, false, false};
    const AnnealExec::AnytimeValue committed_regression{
        {1, 1}, partial.value, partial.value, 0, 0, false, false};
    const AnnealExec::AnytimeUpperBound viable{
        /*p90=*/{0, 3}, /*horizon=*/{1, 3}};
    const AnnealExec::AnytimeUpperBound equal_p90{
        /*p90=*/{0, 2}, /*horizon=*/{1, 3}};
    const AnnealExec::AnytimeUpperBound final_collapse{
        /*p90=*/{1, 3}, /*horizon=*/{0, 9}};
    assert(AnnealExec::anytime_branch_can_beat(
        incumbent, partial_value, viable));
    assert(!AnnealExec::anytime_branch_can_beat(
        incumbent, committed_regression, viable));
    assert(!AnnealExec::anytime_branch_can_beat(
        incumbent, partial_value, equal_p90));
    AnnealExec::AnytimeValue door_incumbent = incumbent;
    door_incumbent.door_overload_area = 80;
    AnnealExec::AnytimeValue door_partial = partial_value;
    door_partial.door_overload_area = 30;
    assert(!AnnealExec::anytime_branch_can_beat(
        door_incumbent, door_partial, equal_p90));
    AnnealExec::AnytimeUpperBound better_p90 = equal_p90;
    better_p90.p90.errands_done += 1;
    assert(AnnealExec::anytime_branch_can_beat(
        door_incumbent, door_partial, better_p90));
    AnnealExec::AnytimeValue door_tradeoff = door_partial;
    door_tradeoff.door_opposing_area =
        door_incumbent.door_opposing_area + 1;
    assert(!AnnealExec::anytime_branch_can_beat(
        door_incumbent, door_tradeoff, equal_p90));
    assert(!AnnealExec::anytime_branch_can_beat(
        incumbent, partial_value, final_collapse));
}

// t22: survivor reduction retains both distinct continuations with viable p90
// and final bounds; it does not collapse equal-valued candidates by score.
static void test_safe_progressive_survivors() {
    const AnnealExec::AnytimeValue incumbent{
        {0, 0}, {0, 2}, {1, 3}, 0, 0, true, true};
    const AnnealExec::AnytimeValue value{
        {0, 0}, {0, 1}, {0, 1}, 0, 0, false, false};
    const std::vector<AnnealExec::AnytimeValue> partial = {
        value, value, value};
    const std::vector<AnnealExec::AnytimeUpperBound> upper = {
        {{0, 3}, {1, 3}}, {{0, 3}, {1, 3}}, {{0, 2}, {1, 3}}};
    assert(AnnealExec::safe_progressive_survivors(
               incumbent, partial, upper) ==
           std::vector<int>({0, 1}));
}

// t23: every adaptive ladder starts with the measured H32/K256 rail. Later
// checkpoints are targets, while per-stage work is incremental. Consequently
// p90=84 and p90=85 both execute exactly H=128 steps per survivor instead of
// the old 338-vs-213 t0 replay discontinuity.
static void test_progressive_incumbent_and_incremental_work() {
    AnnealExec::ProgressiveHorizons p90_84;
    p90_84.p90_distance = 84;
    p90_84.steps = {84, 126, 128};
    const std::vector<int> stages_84 =
        AnnealExec::progressive_stage_steps(p90_84);
    assert(stages_84 == std::vector<int>({32, 84, 126, 128}));
    assert(AnnealExec::progressive_stage_deltas(stages_84) ==
           std::vector<int>({32, 52, 42, 2}));

    AnnealExec::ProgressiveHorizons p90_85;
    p90_85.p90_distance = 85;
    p90_85.steps = {85, 128};
    const std::vector<int> stages_85 =
        AnnealExec::progressive_stage_steps(p90_85);
    assert(stages_85 == std::vector<int>({32, 85, 128}));
    assert(AnnealExec::progressive_stage_deltas(stages_85) ==
           std::vector<int>({32, 53, 43}));
    assert(AnnealExec::progressive_total_work(stages_84) == 128);
    assert(AnnealExec::progressive_total_work(stages_85) == 128);
}

// t24: worker timing must never change candidate identity. A one-stage
// executor-reachable search evaluates the complete K256 rail. If a future
// causal evaluator restores multiple stages, the work contract is the fixed
// 256 -> 64 -> 32 ladder, independent of elapsed wall time.
static void test_progressive_fixed_work_schedule() {
    assert(AnnealExec::progressive_candidate_limit(
               /*stage_index=*/0, /*stage_count=*/1,
               /*available=*/4096) == 256);
    assert(AnnealExec::progressive_candidate_limit(0, 4, 4096) == 256);
    assert(AnnealExec::progressive_candidate_limit(1, 4, 256) == 64);
    assert(AnnealExec::progressive_candidate_limit(2, 4, 64) == 64);
    assert(AnnealExec::progressive_candidate_limit(3, 4, 64) == 32);
    assert(AnnealExec::progressive_candidate_limit(3, 4, 17) == 17);
    assert(AnnealExec::progressive_candidate_limit(-1, 4, 256) == 0);
    assert(AnnealExec::progressive_candidate_limit(4, 4, 256) == 0);

    assert(AnnealExec::progressive_batch_complete(256, 256));
    assert(AnnealExec::progressive_batch_complete(32, 32));
    assert(!AnnealExec::progressive_batch_complete(256, 255));
    assert(!AnnealExec::progressive_batch_complete(64, 63));
    assert(!AnnealExec::progressive_batch_complete(0, 0));
}

// t25: H32 and p90 are never writeback fallbacks. Only candidates that reached
// the final validation checkpoint can enter the adoption reduction.
static void test_progressive_stage_publication() {
    assert(!AnnealExec::should_publish_anytime_candidates(
        /*stage_steps=*/32, /*final_steps=*/128,
        /*complete_candidates=*/256));
    assert(!AnnealExec::should_publish_anytime_candidates(84, 128, 64));
    assert(AnnealExec::should_publish_anytime_candidates(128, 128, 64));
    assert(!AnnealExec::should_publish_anytime_candidates(128, 128, 0));
}

// t26: portal guidance is derived from the first door on each guide path.
// It records both approach direction and distance, while paths that never
// cross a door stay outside the portal cohort.
static void test_portal_approach_extraction() {
    const std::vector<std::vector<int>> paths = {
        {0, 1, 2, 3, 4, 5, 6},
        {8, 7, 6, 5, 4, 3, 2},
        {1, 2, 3},
        {2, 3, 4, 5},
    };
    std::vector<unsigned char> doors(9, 0);
    doors[4] = 1;
    const std::vector<int> zones = {0, 0, 0, 0, 0, 1, 1, 1, 1};

    const std::vector<AnnealExec::PortalApproach> approaches =
        AnnealExec::first_portal_approaches(paths, doors, zones);
    assert(approaches.size() == 3);
    assert(approaches[0].agent == 0);
    assert(approaches[0].portal == 4);
    assert(approaches[0].from_zone == 0);
    assert(approaches[0].to_zone == 1);
    assert(approaches[0].distance == 4);
    assert(approaches[1].agent == 1);
    assert(approaches[1].from_zone == 1);
    assert(approaches[1].to_zone == 0);
    assert(approaches[2].agent == 3);
    assert(approaches[2].distance == 2);
}

// t27: adjacent candidate seeds flip the portal green direction. Within the
// selected direction, the nearest agent drains first. Ranks outside the portal
// cohort are unchanged and every result remains a valid permutation.
static void test_portal_phase_permutation() {
    const std::vector<int> base = {0, 1, 2, 3};
    const std::vector<AnnealExec::PortalApproach> approaches = {
        {0, 4, 0, 1, 4},
        {1, 4, 1, 0, 4},
        {3, 4, 0, 1, 2},
    };
    const std::vector<int> even =
        AnnealExec::portal_phase_perm(base, approaches, 0);
    const std::vector<int> odd =
        AnnealExec::portal_phase_perm(base, approaches, 1);
    assert(AnnealExec::is_valid_permutation(even));
    assert(AnnealExec::is_valid_permutation(odd));
    assert(even[2] == base[2]);
    assert(odd[2] == base[2]);
    assert((even[0] > even[1]) != (odd[0] > odd[1]));
    const std::vector<int>& forward_first =
        even[0] > even[1] ? even : odd;
    assert(forward_first[3] > forward_first[0]);
}

// t28: a map/candidate with no portal evidence is an exact no-op. The generic
// stuck-perturb generator therefore remains the per-map fallback.
static void test_portal_phase_no_portal_fallback() {
    const std::vector<int> base = {3, 0, 2, 1};
    assert(AnnealExec::portal_phase_perm(base, {}, 99) == base);
}

// t29: portal_assignment_l1 is the L1 distance between sparse one-hot
// (agent, portal) assignments. Moving one agent contributes two; losing one
// assignment contributes one. Portal cell ids are labels, not distances.
// Logged as portal_drift_l1: rank permutation alone moves it by 2-7
// (measured 2026-07-18 with LORR_PORTAL_RESEED=off), so it is DRIFT
// telemetry — reseed engagement evidence is portal_routes=/portal_sel=.
static void test_portal_assignment_l1() {
    const std::vector<AnnealExec::PortalApproach> base = {
        {0, 4, 0, 1, 2},
        {1, 4, 1, 0, 3},
        {2, 8, 0, 2, 5},
    };
    const std::vector<AnnealExec::PortalApproach> changed = {
        {0, 8, 0, 2, 4},
        {1, 4, 1, 0, 3},
    };

    assert(AnnealExec::portal_assignment_l1(base, base) == 0);
    assert(AnnealExec::portal_assignment_l1(base, changed) == 3);
    assert(AnnealExec::portal_assignment_l1({}, changed) == 2);
}

int main(int argc, char** argv) {
    const bool expect_on =
        argc >= 2 && std::strcmp(argv[1], "on") == 0;
    const char* expected_eval_mode = argc >= 3 ? argv[2] : "full";
    const char* expected_admission_mode = argc >= 4 ? argv[3] : "p90";
    test_gate(expect_on);
    test_stuck_ranking();
    test_targeted_perturb();
    test_acceptance_monotone();
    test_walk_from_map();
    test_to_arena_action();
    test_replay_completions();
    test_replay_task_chains();
    test_checkpoint_progress_is_attributed_per_agent();
    test_completion_curve_value();
    test_replay_delay_injection_engages_and_is_deterministic();
    test_replay_exposes_realized_location_paths();
    test_replay_in_flight_start_outruns_reset_world();
    test_task_chain_score_dominance();
    test_remaining_task_chain();
    test_anytime_ordering();
    test_anytime_admission_contract();
    test_anytime_best_index();
    test_door_capacity_tie_break();
    test_admission_rank_mode(expected_admission_mode);
    test_resolve_commit_depth();
    test_eval_horizon_mode(expected_eval_mode);
    test_candidate_block_hash();
    test_anytime_value_hash();
    test_parallel_shards();
    test_parallel_time_summary();
    test_progressive_horizons_from_p90();
    test_progressive_candidate_ids();
    test_progressive_deadline_admission();
    test_progressive_window_budget();
    test_optimistic_task_chain_bound();
    test_safe_progressive_survivors();
    test_progressive_incumbent_and_incremental_work();
    test_progressive_fixed_work_schedule();
    test_progressive_stage_publication();
    test_portal_approach_extraction();
    test_portal_phase_permutation();
    test_portal_phase_no_portal_fallback();
    test_portal_assignment_l1();
    return 0;
}

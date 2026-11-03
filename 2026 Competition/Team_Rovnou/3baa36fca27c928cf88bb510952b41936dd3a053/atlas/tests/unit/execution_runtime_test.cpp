// R3 unit test -- the SINGLE Atlas owner of execution-side state
// (A4_A5_CORRECTNESS_RECOVERY defect D3, recovery 4.2/4.3/6.4/7-R3). Framework-FREE:
// compiles with -I<atlas> only. No ../inc, no boost, no ../src -- Atlas-owned
// RobotState/PlanGeneration/StagedQueue fixtures throughout.
//
// It pins the ExecutionRuntime contract the production bridge must delegate to:
//   * an immutable PlanGeneration is adopted exactly once, keyed by generation id;
//   * a SECOND adopt of the SAME id is a true no-op (no state change, no re-count);
//   * a STALE (older) generation is rejected and the staged state is UNCHANGED;
//   * a DIGEST mismatch (certified OR public-plan) is rejected, staged UNCHANGED;
//   * R3 TRANSACTIONAL COMPOSE: when a generation claims source identity and the
//     source-residual digest MATCHES the current residual, old ++ fresh suffix is
//     APPENDED as one transaction (the depth-cap fix that replaces keep-old-reject);
//   * R3 TRANSACTIONAL REJECT: when the source-residual digest does NOT match, the
//     whole generation is rejected with the queue UNCHANGED (no partial stage);
//   * a mid-action committed action and its counter are PRESERVED while only the
//     not-yet-started suffix is trimmed (sentinel fallback);
//   * a completed prefix action is reconciled EXACTLY ONCE;
//   * FAIL-CLOSED reconcile: a non-front-suffix protected queue degrades the robot
//     so next_command STOPs it (a safe stall);
//   * the runtime owns the residual queues + cursor as the single writer and emits
//     GO/STOP by reusing ExecutorCore (it does NOT duplicate the certificate);
//   * INDEPENDENT PROOF: published() equals the independently counted published
//     visits, so the conservation ledger closing is not a self-derivation.
//
// Standard library + atlas headers only. Linked against execution_runtime.cpp and
// the header-inline route/exec/geom translation units by the atlas `unit` rule.
#include <cstdio>
#include <memory>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/orientation.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "exec/execution_runtime.h"
#include "exec/staged_queue.h"
#include "geom/box_motion.h"
#include "runtime/plan_mailbox.h"

namespace {

using atlas::Act;
using atlas::AdoptStatus;
using atlas::AgentSize;
using atlas::CommandInputs;
using atlas::ExecutionLedger;
using atlas::ExecutionRuntime;
using atlas::GridView;
using atlas::PlanGeneration;
using atlas::PlanMailbox;
using atlas::RobotState;
using atlas::StagedQueue;
using atlas::TickCommand;

int g_checks = 0;
int g_fail = 0;

// B3. THE PLANNER'S WRITE, AS IT NOW IS. `set_assignment_generation(robot, gen)` is gone: it wrote
// a live vector from the planning thread while the executor read it inside its fleet loop, and the
// fall-through of that load is `out[ri] = STOP` -- a published command. The accepted assignment
// generations now travel as a WHOLE-FLEET VALUE inside an immutable CommandInputs snapshot,
// published once and acquired once per tick.
//
// This helper is not a test convenience standing in for production: it is what
// framework_bridge_entry.cpp does at the end of every planning window. The fleet vector is built
// complete and published in one release, which is exactly the property that makes a per-robot
// mixture unobservable.
void publish_accepted(ExecutionRuntime& rt, int robots, int robot, long long generation) {
    auto in = std::make_shared<CommandInputs>();
    in->robot_count = robots;
    in->accepted_asg_gen.assign(static_cast<std::size_t>(robots), 0);
    if (robot >= 0 && robot < robots) {
        in->accepted_asg_gen[static_cast<std::size_t>(robot)] = generation;
    }
    rt.publish_command_inputs(std::move(in));
}

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "execution_runtime: FAIL: %s\n", what);
    }
}

// ---- fixtures ----------------------------------------------------------------
// A 1x6 open corridor, cells 0..5. d = 3. Robot 0 faces east from cell 0, so a
// single FW moves it 0 -> 1 with no obstacle and no conflict (a certifiable GO).
constexpr int kRows = 1;
constexpr int kCols = 6;
constexpr int kD = 3;

std::vector<int> corridor() { return std::vector<int>(kRows * kCols, 0); }

// A boundary robot (counter 0, current_action NA): free to be routed.
RobotState boundary(int id, int cell, int ori) {
    return RobotState(id, cell, ori, Act::NA, 0, kD, 0, 0, false, 0);
}

// A robot mid-way through a committed motion (counter in (0, max)): its spatial
// action is committed and may not be replaced by the planner.
RobotState committed(int id, int cell, int ori, Act a, int count) {
    return RobotState(id, cell, ori, a, count, kD, 0, 0, false, 0);
}

// Build an immutable PlanGeneration carrying one certified action per robot (NO
// source-identity claim: the sentinel path). When `corrupt` is set the stored digest
// is deliberately inconsistent with the actions so the adoption digest check rejects.
std::shared_ptr<const PlanGeneration> make_gen(long long id,
                                               std::vector<Act> actions,
                                               const std::vector<RobotState>& states,
                                               bool corrupt = false) {
    std::vector<Act> proposed = actions;
    std::vector<Act> certified = actions;
    std::vector<RobotState> predicted = states;  // carried, not required valid here
    std::uint64_t d = atlas::plan_digest(id, certified);
    if (corrupt) d ^= 0x9E3779B97F4A7C15ull;  // any value != the honest digest
    return std::make_shared<const PlanGeneration>(id, std::move(proposed),
                                                  std::move(certified),
                                                  std::move(predicted), d);
}

// Build a generation that CLAIMS source identity: it carries `source_residual_digest`
// (the residual the planner assumed drains before this fresh suffix). Adoption takes
// the R3 transactional compose/reject path.
std::shared_ptr<const PlanGeneration> make_identity_gen(
    long long id, std::vector<Act> actions, const std::vector<RobotState>& states,
    std::uint64_t source_residual_digest) {
    std::vector<Act> proposed = actions;
    std::vector<Act> certified = actions;
    std::vector<RobotState> predicted = states;
    const std::uint64_t d = atlas::plan_digest(id, certified);
    const std::uint64_t pub =
        atlas::plan_public_digest(id, atlas::public_rows_of(certified));
    return std::make_shared<const PlanGeneration>(
        id, std::move(proposed), std::move(certified), std::move(predicted), d,
        /*source_tick=*/static_cast<long long>(id), /*source_assignment=*/id,
        /*public_plan_digest=*/pub, source_residual_digest);
}

int motions_in(const StagedQueue& q) {
    int c = 0;
    for (const atlas::StagedEntry& e : q.entries()) {
        if (e.is_motion()) ++c;
    }
    return c;
}

// The published() ledger total must always equal the INDEPENDENTLY counted published
// visits -- an external witness that the ledger is not a self-derivation.
void check_independent_published(const ExecutionRuntime& rt, const ExecutionLedger& led,
                                 const char* where) {
    check(led.published() == rt.published_visits(), where);
}

// ---- adopt a matching generation exactly once --------------------------------
void adopt_once() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast)};
    const auto gen = make_gen(1, {Act::FW}, states);

    const atlas::AdoptOutcome out = rt.adopt(gen, states);
    check(out.accepted(), "adopt-once: matching generation accepted");
    check(out.status == AdoptStatus::Accepted, "adopt-once: status Accepted");
    check(rt.last_adopted_generation() == 1, "adopt-once: generation id recorded");
    check(rt.staged_queues().size() == 1, "adopt-once: one residual queue");
    check(motions_in(rt.staged_queues()[0]) == 1, "adopt-once: FW staged");
    check(rt.staged_queues()[0].front().action() == Act::FW,
          "adopt-once: staged front is FW");

    const ExecutionLedger led = rt.conservation_ledger(states);
    check(led.newly_staged == 1, "adopt-once: ledger newly_staged == 1");
    check(led.in_queue == 1, "adopt-once: ledger in_queue == 1");
    check(led.completed == 0 && led.superseded_unstarted == 0,
          "adopt-once: nothing completed or superseded yet");
    check(led.closes(), "adopt-once: conservation ledger closes");
    check_independent_published(rt, led, "adopt-once: published == independent count");
}

// ---- a second adopt of the SAME id is a no-op --------------------------------
void second_adopt_same_id_is_noop() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast)};
    const auto gen = make_gen(7, {Act::FW}, states);

    const atlas::AdoptOutcome first = rt.adopt(gen, states);
    check(first.accepted(), "noop: first adopt accepted");
    const ExecutionLedger before = rt.conservation_ledger(states);
    const long long pub_before = rt.published_visits();

    const atlas::AdoptOutcome again = rt.adopt(gen, states);
    check(!again.accepted(), "noop: second adopt of same id not accepted");
    check(again.status == AdoptStatus::AlreadyAdopted, "noop: status AlreadyAdopted");
    check(again.newly_staged == 0 && again.superseded == 0 && again.rejected == 0,
          "noop: second adopt disposes nothing");

    const ExecutionLedger after = rt.conservation_ledger(states);
    check(after.newly_staged == before.newly_staged,
          "noop: newly_staged not re-counted");
    check(after.in_queue == before.in_queue, "noop: staged queue unchanged");
    check(rt.published_visits() == pub_before,
          "noop: a re-adopt publishes nothing (no independent re-count)");
    check(after.closes(), "noop: ledger still closes");
    check_independent_published(rt, after, "noop: published == independent count");
}

// ---- a stale (older) generation is rejected; staged state unchanged ----------
void stale_generation_rejected_unchanged() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast)};
    check(rt.adopt(make_gen(5, {Act::FW}, states), states).accepted(),
          "stale: newer generation 5 adopted first");
    const std::vector<Act> staged_before = rt.staged_queues()[0].normalized();

    const atlas::AdoptOutcome out = rt.adopt(make_gen(3, {Act::CR}, states), states);
    check(!out.accepted(), "stale: older generation 3 not accepted");
    check(out.status == AdoptStatus::Stale, "stale: status Stale");
    check(rt.last_adopted_generation() == 5, "stale: last adopted still 5");
    check(rt.staged_queues()[0].normalized() == staged_before,
          "stale: staged state byte-identical (unchanged)");
    check(out.rejected == 1, "stale: the rejected motion is attributed");

    const ExecutionLedger led = rt.conservation_ledger(states);
    check(led.rejected_at_adoption == 1, "stale: ledger records the rejection");
    check(led.closes(), "stale: conservation ledger closes");
    check_independent_published(rt, led, "stale: published == independent count");
}

// ---- a digest mismatch is rejected; staged state unchanged -------------------
void digest_mismatch_rejected_unchanged() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast)};
    const auto bad = make_gen(1, {Act::FW}, states, /*corrupt=*/true);

    const atlas::AdoptOutcome out = rt.adopt(bad, states);
    check(!out.accepted(), "digest: corrupt-digest generation not accepted");
    check(out.status == AdoptStatus::DigestMismatch, "digest: status DigestMismatch");
    check(rt.staged_queues()[0].empty(),
          "digest: staged state unchanged (still empty)");
    check(!rt.has_adopted(), "digest: no generation adopted");

    const ExecutionLedger led = rt.conservation_ledger(states);
    check(led.newly_staged == 0, "digest: nothing staged");
    check(led.rejected_at_adoption == 1, "digest: the rejected motion is attributed");
    check(led.closes(), "digest: conservation ledger closes");
    check_independent_published(rt, led, "digest: published == independent count");
}

// ---- a wrong PUBLIC-PLAN digest is rejected; staged state unchanged -----------
// The generation's certified-vector digest is honest, but its public_plan_digest
// (the fingerprint of the framework Plan actually published) disagrees. This is a
// handoff where the published Plan and the certified actions diverged -- reject.
void public_plan_digest_mismatch_rejected() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast)};
    const std::vector<Act> actions = {Act::FW};
    const std::uint64_t honest = atlas::plan_digest(1, actions);
    const std::uint64_t wrong_pub =
        atlas::plan_public_digest(1, atlas::public_rows_of(actions)) ^ 0x1234ull;
    const auto gen = std::make_shared<const PlanGeneration>(
        1, actions, actions, states, honest, /*source_tick=*/1,
        /*source_assignment=*/1, /*public_plan_digest=*/wrong_pub,
        /*source_residual_digest=*/PlanGeneration::kNoResidualDigest);

    const atlas::AdoptOutcome out = rt.adopt(gen, states);
    check(!out.accepted(), "public-digest: wrong public-plan digest not accepted");
    check(out.status == AdoptStatus::DigestMismatch,
          "public-digest: status DigestMismatch");
    check(rt.staged_queues()[0].empty(),
          "public-digest: staged state unchanged (still empty)");
    check(out.rejected == 1, "public-digest: the rejected motion is attributed");

    const ExecutionLedger led = rt.conservation_ledger(states);
    check(led.closes(), "public-digest: conservation ledger closes");
    check_independent_published(rt, led,
                                "public-digest: published == independent count");
}

// ---- the public claim binds the generation to the RECEIVED Plan rows ----------
// (owner 2nd review finding 4). The claim is a digest over the EXACT per-robot
// motion rows of the framework Plan; adoption must verify it against the rows the
// caller ACTUALLY received. The old motion-only flatten collided row boundaries
// ([[FW],[]] aliased [[],[FW]]) and adoption never looked at the received Plan.
void public_claim_binds_to_received_rows() {
    // Digest level: row boundaries are load-bearing.
    check(atlas::plan_public_digest(1, {{Act::FW}, {}}) !=
              atlas::plan_public_digest(1, {{}, {Act::FW}}),
          "rows-digest: [[FW],[]] must not alias [[],[FW]]");

    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast),
                                      boundary(1, 3, atlas::kEast)};
    const std::vector<Act> actions = {Act::FW, Act::W};
    const std::uint64_t honest = atlas::plan_digest(1, actions);
    const std::vector<std::vector<Act>> true_rows = atlas::public_rows_of(actions);
    const std::uint64_t claim = atlas::plan_public_digest(1, true_rows);

    // MATCHING received rows: adopted.
    {
        ExecutionRuntime rt(grid, AgentSize{1.0f}, 2);
        const auto gen = std::make_shared<const PlanGeneration>(
            1, actions, actions, states, honest, /*source_tick=*/1,
            /*source_assignment=*/1, /*public_plan_digest=*/claim,
            atlas::residual_digest(rt.staged_queues()));
        const atlas::AdoptOutcome ok = rt.adopt(gen, states, &true_rows);
        check(ok.accepted(), "rows: matching received rows are adopted");
    }

    // SWAPPED received rows (the framework Plan does not carry what the claim
    // fingerprints): rejected, staged state untouched.
    {
        ExecutionRuntime rt(grid, AgentSize{1.0f}, 2);
        const auto gen = std::make_shared<const PlanGeneration>(
            1, actions, actions, states, honest, /*source_tick=*/1,
            /*source_assignment=*/1, /*public_plan_digest=*/claim,
            atlas::residual_digest(rt.staged_queues()));
        const std::vector<std::vector<Act>> swapped = {{}, {Act::FW}};
        const atlas::AdoptOutcome bad = rt.adopt(gen, states, &swapped);
        check(!bad.accepted(),
              "rows: swapped received rows are NOT adopted (forged handoff)");
        check(bad.status == AdoptStatus::DigestMismatch,
              "rows: swapped received rows reject as DigestMismatch");
        check(rt.staged_queues()[0].empty() && rt.staged_queues()[1].empty(),
              "rows: staged state untouched on the rows mismatch");

        const ExecutionLedger led = rt.conservation_ledger(states);
        check(led.closes(), "rows: conservation ledger closes on the reject");
        check_independent_published(rt, led,
                                    "rows: published == independent count");
    }
}

// ---- R3 TRANSACTIONAL COMPOSE: identity match appends old ++ fresh -----------
// The KNOWN FACT is that the old keep-old-and-reject branch REJECTED the planner's
// fresh continuation and CAPPED queue depth at 1. When the generation claims source
// identity and it MATCHES the current residual, the fresh suffix is APPENDED, so the
// queue grows past depth 1 -- the depth-cap fix.
void identity_match_appends_fresh_suffix() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    // The robot stays at its boundary (it has not executed) across both cycles, so
    // the residual the planner assumed IS the live residual -- identity holds.
    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast)};

    // Cycle 1: residual empty. The planner planned FW from the (empty-residual) state.
    const auto g1 = make_identity_gen(
        1, {Act::FW}, states, atlas::residual_digest(rt.staged_queues()));
    const atlas::AdoptOutcome o1 = rt.adopt(g1, states);
    check(o1.accepted(), "identity: cycle1 composed onto the empty residual");
    check(o1.newly_staged == 1 && o1.rejected == 0, "identity: cycle1 FW appended");
    check(motions_in(rt.staged_queues()[0]) == 1, "identity: cycle1 depth 1");

    // Cycle 2: residual == [FW]. The planner planned CR FROM the predicted post-FW
    // state, stamping the CURRENT residual digest as its source. Identity holds, so
    // CR is APPENDED behind FW -- depth grows to 2 instead of being rejected.
    const auto g2 = make_identity_gen(
        2, {Act::CR}, states, atlas::residual_digest(rt.staged_queues()));
    const atlas::AdoptOutcome o2 = rt.adopt(g2, states);
    check(o2.accepted(), "identity: cycle2 fresh continuation accepted");
    check(o2.status == AdoptStatus::Accepted, "identity: cycle2 status Accepted");
    check(o2.newly_staged == 1, "identity: cycle2 CR newly staged (appended)");
    check(o2.rejected == 0,
          "identity: cycle2 NOT rejected (the depth-cap bug is gone)");
    check(motions_in(rt.staged_queues()[0]) == 2, "identity: queue depth grew to 2");
    check(rt.staged_queues()[0].front().action() == Act::FW,
          "identity: FW stays at front");
    check(rt.staged_queues()[0].entries().back().action() == Act::CR,
          "identity: CR appended behind FW");

    const ExecutionLedger led = rt.conservation_ledger(states);
    check(led.newly_staged == 2 && led.in_queue == 2, "identity: ledger counts depth 2");
    check(led.rejected_at_adoption == 0, "identity: nothing rejected");
    check(led.closes(), "identity: conservation ledger closes");
    check_independent_published(rt, led, "identity: published == independent count");
}

// ---- R3 TRANSACTIONAL REJECT: identity mismatch leaves the queue UNCHANGED ----
void identity_mismatch_rejects_unchanged() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast)};
    const auto g1 = make_identity_gen(
        1, {Act::FW}, states, atlas::residual_digest(rt.staged_queues()));
    check(rt.adopt(g1, states).accepted(), "identity-reject: cycle1 FW staged");
    const std::vector<Act> before = rt.staged_queues()[0].normalized();

    // g2 claims the residual was EMPTY, but the live residual is [FW]. The planner's
    // fresh CR was planned from a stale assumption, so the whole generation is
    // rejected and the queue is left UNCHANGED (a true transaction, no partial stage).
    const std::vector<StagedQueue> empty_residual(1);
    const std::uint64_t stale_src = atlas::residual_digest(empty_residual);
    const auto g2 = make_identity_gen(2, {Act::CR}, states, stale_src);
    const atlas::AdoptOutcome o2 = rt.adopt(g2, states);
    check(!o2.accepted(), "identity-reject: mismatched-source generation not accepted");
    check(o2.status == AdoptStatus::ResidualMismatch,
          "identity-reject: status ResidualMismatch");
    check(o2.newly_staged == 0 && o2.superseded == 0,
          "identity-reject: no partial stage");
    check(o2.rejected == 1, "identity-reject: the rejected motion is attributed");
    check(rt.staged_queues()[0].normalized() == before,
          "identity-reject: queue byte-identical (UNCHANGED)");
    check(rt.last_adopted_generation() == 1,
          "identity-reject: still on the earlier generation");

    const ExecutionLedger led = rt.conservation_ledger(states);
    check(led.rejected_at_adoption == 1, "identity-reject: ledger records the reject");
    check(led.closes(), "identity-reject: conservation ledger closes");
    check_independent_published(rt, led,
                                "identity-reject: published == independent count");
}

// ---- a committed action + counter is preserved; only the unstarted suffix trims
void committed_preserved_suffix_trimmed() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    // Cycle 1: boundary robot, adopt FW -> residual [FW].
    std::vector<RobotState> s1 = {boundary(0, 0, atlas::kEast)};
    check(rt.adopt(make_gen(1, {Act::FW}, s1), s1).accepted(), "commit: gen1 adopted");
    check(rt.staged_queues()[0].front().action() == Act::FW, "commit: FW staged");

    // The robot STARTS the FW (counter 0 -> 1, still at cell 0): now committed
    // mid-FW. The runtime does not own the counter; it lives in the RobotState.
    std::vector<RobotState> s2 = {committed(0, 0, atlas::kEast, Act::FW, 1)};

    // Cycle 2: still mid-FW, adopt a NEXT action CR behind the committed front.
    // The committed FW is kept and CR is appended -> [FW, CR].
    const atlas::AdoptOutcome a2 = rt.adopt(make_gen(2, {Act::CR}, s2), s2);
    check(a2.accepted(), "commit: gen2 adopted while committed");
    check(rt.staged_queues()[0].front().action() == Act::FW,
          "commit: committed FW still at front");
    check(motions_in(rt.staged_queues()[0]) == 2, "commit: [FW, CR] staged");
    check(a2.newly_staged == 1, "commit: CR newly staged behind FW");

    // Cycle 3: still mid-FW (counter 2/3). The planner now wants CCR instead of the
    // unstarted CR. The committed FW is PRESERVED; only the unstarted CR is trimmed.
    std::vector<RobotState> s3 = {committed(0, 0, atlas::kEast, Act::FW, 2)};
    const atlas::AdoptOutcome a3 = rt.adopt(make_gen(3, {Act::CCR}, s3), s3);
    check(a3.accepted(), "commit: gen3 adopted while committed");
    check(rt.staged_queues()[0].front().action() == Act::FW,
          "commit: committed FW preserved after suffix change");
    check(motions_in(rt.staged_queues()[0]) == 1,
          "commit: unstarted CR suffix trimmed (only FW remains)");
    check(a3.superseded == 1, "commit: the trimmed CR is attributed as superseded");
    check(a3.rejected == 1,
          "commit: the dropped fresh CCR is attributed as rejected (no leak)");
    check(s3[0].counter_count() == 2 && s3[0].current_action() == Act::FW,
          "commit: the committed action and its counter are untouched by the runtime");

    const ExecutionLedger led3 = rt.conservation_ledger(s3);
    check(led3.newly_staged == 2, "commit: FW + CR were the only appends");
    check(led3.superseded_unstarted == 1, "commit: CR superseded");
    check(led3.in_queue == 1, "commit: only FW remains in the queue");
    check(led3.committed_front == 1, "commit: the FW front is the committed action");
    check(led3.retained_suffix == 0, "commit: no unstarted suffix remains");
    check(led3.closes(), "commit: conservation ledger closes after the trim");
    check_independent_published(rt, led3, "commit: published == independent count");

    // Cycle 4: still mid-FW, re-affirm CCR. With the divergent CR gone, CCR now
    // stages cleanly behind the committed FW -> [FW, CCR] (the trim deferred, not
    // dropped, the fresh action).
    std::vector<RobotState> s4 = {committed(0, 0, atlas::kEast, Act::FW, 2)};
    const atlas::AdoptOutcome a4 = rt.adopt(make_gen(4, {Act::CCR}, s4), s4);
    check(a4.accepted(), "commit: gen4 adopted");
    check(rt.staged_queues()[0].front().action() == Act::FW,
          "commit: committed FW still at front in cycle 4");
    check(motions_in(rt.staged_queues()[0]) == 2, "commit: [FW, CCR] now staged");
    const ExecutionLedger led4 = rt.conservation_ledger(s4);
    check(led4.closes(), "commit: ledger closes in cycle 4");
    check_independent_published(rt, led4, "commit: cycle4 published == independent");
}

// ---- a completed prefix action is reconciled exactly once --------------------
void completed_prefix_reconciled_once() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    std::vector<RobotState> s = {boundary(0, 0, atlas::kEast)};
    check(rt.adopt(make_gen(1, {Act::FW}, s), s).accepted(), "complete: FW staged");

    // Ticks 1 and 2: FW in progress, cell unchanged -> the front is NOT consumed.
    for (int tick = 0; tick < 2; ++tick) {
        std::vector<RobotState> before = {boundary(0, 0, atlas::kEast)};
        std::vector<RobotState> after = {boundary(0, 0, atlas::kEast)};
        rt.observe_transition(before, after, {Act::FW});
    }
    check(motions_in(rt.staged_queues()[0]) == 1, "complete: FW still staged mid-move");
    check(rt.conservation_ledger(s).completed == 0,
          "complete: nothing completed while the FW is still mid-move");

    // Tick 3: FW completes (cell 0 -> 1). The front is consumed exactly once.
    std::vector<RobotState> before = {boundary(0, 0, atlas::kEast)};
    std::vector<RobotState> after = {boundary(0, 1, atlas::kEast)};
    rt.observe_transition(before, after, {Act::FW});
    check(rt.staged_queues()[0].empty(), "complete: queue drained after completion");
    const ExecutionLedger a = rt.conservation_ledger(after);
    check(a.completed == 1, "complete: exactly one completion reconciled");
    check(a.in_queue == 0, "complete: nothing left in the queue");
    check(a.closes(), "complete: conservation ledger closes after completion");
    check_independent_published(rt, a, "complete: published == independent count");

    // A repeated observation of the already-drained front must NOT double-count.
    std::vector<RobotState> b2 = {boundary(0, 1, atlas::kEast)};
    std::vector<RobotState> a2 = {boundary(0, 1, atlas::kEast)};
    rt.observe_transition(b2, a2, {Act::W});
    const ExecutionLedger a3 = rt.conservation_ledger(a2);
    check(a3.completed == 1, "complete: no double-count on a drained queue");
    check(a3.closes(), "complete: ledger still closes");
}

// ---- GO/STOP path reuses ExecutorCore ----------------------------------------
void go_stop_path_reuses_executor() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast)};

    // Empty residual -> STOP.
    std::vector<TickCommand> empty_cmd = rt.next_command(states);
    check(empty_cmd.size() == 1, "gostop: one command per robot (empty)");
    check(empty_cmd[0] == TickCommand::STOP, "gostop: empty queue yields STOP");

    // Staged FW at a boundary on a clear corridor -> a certified GO.
    check(rt.adopt(make_gen(1, {Act::FW}, states), states).accepted(),
          "gostop: FW adopted");
    std::vector<TickCommand> go_cmd = rt.next_command(states);
    check(go_cmd.size() == 1, "gostop: one command per robot (staged)");
    check(go_cmd[0] == TickCommand::GO, "gostop: staged certifiable FW yields GO");

    // The emergency tier is unconditionally all-STOP.
    std::vector<TickCommand> emerg = rt.emergency_all_stop();
    check(emerg.size() == 1 && emerg[0] == TickCommand::STOP,
          "gostop: emergency tier is all-STOP");
}

// ---- the immutable mailbox hands a generation across publish/adopt -----------
void mailbox_handoff() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast)};

    // No pending generation -> adopt_pending is a NoPending no-op.
    const atlas::AdoptOutcome none = rt.adopt_pending(states);
    check(none.status == AdoptStatus::NoPending, "mailbox: NoPending before publish");
    check(rt.staged_queues()[0].empty(), "mailbox: nothing staged before publish");

    // Publish then adopt the latest.
    rt.publish(make_gen(1, {Act::FW}, states));
    const atlas::AdoptOutcome got = rt.adopt_pending(states);
    check(got.accepted() && got.generation_id == 1, "mailbox: latest generation adopted");
    check(motions_in(rt.staged_queues()[0]) == 1, "mailbox: FW staged from mailbox");

    // The slot still holds generation 1 -> a second adopt_pending is a no-op.
    const atlas::AdoptOutcome again = rt.adopt_pending(states);
    check(again.status == AdoptStatus::AlreadyAdopted, "mailbox: re-adopt is a no-op");

    // A stand-alone mailbox keeps only the latest immutable handle (single slot).
    PlanMailbox box;
    check(box.empty(), "mailbox: empty on construction");
    const auto g1 = make_gen(1, {Act::FW}, states);
    const auto g2 = make_gen(2, {Act::CR}, states);
    box.publish(g1);
    box.publish(g2);
    check(!box.empty(), "mailbox: non-empty after publish");
    check(box.latest()->generation_id() == 2, "mailbox: latest handle is the newest");
    check(box.latest()->generation_id() == g2->generation_id(),
          "mailbox: handle identity preserved (immutable, not copied wrong)");
}

// ============================================ S0e: THE REASSIGNMENT INGRESS BARRIER ==========
//
// THE HAZARD, and it is not hypothetical -- it is in the protected framework's own call order.
//
// The framework applies an accepted schedule and THEN attempts plan ingress. Those are two
// adjacent boundaries, not one atomic callback (SCHEDULER.md 6.4.2). So there is a window in which
// a robot's ACCEPTED ASSIGNMENT has already changed -- the task was taken from it and given to
// someone else -- while its STAGED PLAN is still the one that was generated FOR THE TASK IT NO
// LONGER HAS. Every unstarted action in that queue is spatial work toward a destination that now
// belongs to another robot. If it executes, the reassignment has not moved a task; it has produced
// two robots walking to the same errand.
//
// The barrier: a robot whose accepted assignment generation is NEWER than its staged plan
// generation must STOP at the first UNSTARTED boundary. It may finish a committed action -- an
// in-progress FW/CR/CCR is committed and safety requires it complete -- but it may not begin
// another. Only ingress of the MATCHING PlanGeneration releases it.
//
// AND AN INGRESS TIMEOUT DOES NOT RELEASE IT. If the planner never delivers, the queue is retained
// PHYSICALLY (the framework's staged_actions are not rewritten from under it) but the released
// task's unstarted suffix still may not run. A timeout is not permission.
void test_s0e_barrier_stops_a_robot_whose_task_was_taken() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    // The robot is at an action boundary with an unstarted FW queued -- work generated for the
    // task it held when the plan was made.
    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast)};
    rt.publish(make_gen(1, {Act::FW}, states));
    (void)rt.adopt_pending(states, nullptr);

    std::vector<TickCommand> cmd(1);
    rt.next_command(states, cmd);
    check(cmd[0] == TickCommand::GO, "before the reassignment it may go");

    // NOW THE SCHEDULER MOVES ITS TASK. The accepted assignment generation advances; the staged
    // plan is still generation 1, made for a task this robot no longer owns.
    publish_accepted(rt, /*robots=*/1, /*robot=*/0, /*generation=*/2);

    rt.next_command(states, cmd);
    check(cmd[0] == TickCommand::STOP,
          "THE BARRIER HOLDS. Its accepted assignment is newer than its staged plan, so every "
          "unstarted action in that queue is spatial work toward an errand that now belongs to "
          "another robot. Executing it would not move the task -- it would send two robots to the "
          "same place");
    check(rt.reassign_barrier_stops() == 1, "and the stop is counted as the barrier's");

    // AN INGRESS TIMEOUT IS NOT PERMISSION. Ticks pass, no plan arrives, and the barrier holds.
    for (int t = 0; t < 20; ++t) rt.next_command(states, cmd);
    check(cmd[0] == TickCommand::STOP,
          "and a plan that never arrives does not release it: a timeout retains the queue "
          "physically, but it is not permission to run the released task's suffix");

    // AND A PLAN FOR THE WRONG GENERATION DOES NOT RELEASE IT EITHER. Ingress is not the event;
    // ingress of the MATCHING plan is. A plan that was itself built against the OLD assignment is
    // exactly as stale as the queue it would replace.
    rt.publish(make_gen(2, {Act::FW}, states));
    (void)rt.adopt_pending(states, nullptr);
    rt.set_staged_plan_generation(0, /*planned_against=*/1);   // built against the OLD assignment
    rt.next_command(states, cmd);
    check(cmd[0] == TickCommand::STOP,
          "a plan built against the OLD assignment generation does not release the barrier: it is "
          "as stale as the queue it replaces, and ingress alone is not the event");

    // ONLY THE MATCHING PLAN GENERATION RELEASES IT.
    rt.set_staged_plan_generation(0, /*planned_against=*/2);
    rt.next_command(states, cmd);
    check(cmd[0] == TickCommand::GO,
          "and ingress of the MATCHING generation -- the plan made for the task the robot actually "
          "has now -- is the only thing that releases the barrier");
}

// A COMMITTED ACTION IS NEVER TAKEN AWAY. Safety owns an action already in progress: the tube model
// carries it to completion whatever the scheduler decides, and 6.4.2 says so outright. The barrier
// stops the robot at the first UNSTARTED boundary -- not in the middle of a motion.
void test_s0e_barrier_does_not_abort_a_committed_action() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast)};
    rt.publish(make_gen(1, {Act::FW}, states));
    (void)rt.adopt_pending(states, nullptr);

    // The robot is now MID-MOTION: counter 1 of 3 on a committed FW.
    states = {committed(0, 0, atlas::kEast, Act::FW, 1)};
    publish_accepted(rt, /*robots=*/1, /*robot=*/0, /*generation=*/2);

    std::vector<TickCommand> cmd(1);
    rt.next_command(states, cmd);
    check(cmd[0] == TickCommand::GO,
          "A COMMITTED ACTION COMPLETES. The barrier stops a robot at the first UNSTARTED boundary, "
          "and this robot is not at one -- it is half way through a motion the tube model carries "
          "to completion whatever anyone decides. Stopping here would not be caution, it would be "
          "an unsafe abort");
}

}  // namespace

// ---- reconcile_executed: framework-truth sync counts completions once --------
// The integration bridge calls reconcile_executed at each execution entry so the
// single-owner residual tracks what the protected simulator physically consumed.
void reconcile_executed_counts_completions() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);
    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast)};

    // Adopt a generation staging one FW; it is resident, nothing completed yet.
    rt.adopt(make_gen(1, {Act::FW}, states), states);
    check(motions_in(rt.staged_queues()[0]) == 1, "reconcile: FW staged");
    check(rt.conservation_ledger(states).completed == 0, "reconcile: none done yet");

    // The simulator executed and CONSUMED the FW front: the protected truth is now
    // an empty queue. reconcile counts the consumed front as completed exactly once
    // and resets the residual to the truth.
    std::vector<StagedQueue> executed_empty(1);  // one empty protected queue
    rt.reconcile_executed(executed_empty);
    check(motions_in(rt.staged_queues()[0]) == 0,
          "reconcile: residual reset to the protected truth (empty)");
    const ExecutionLedger led = rt.conservation_ledger(states);
    check(led.completed == 1, "reconcile: consumed front counted as completed");
    check(led.in_queue == 0, "reconcile: nothing resident after consumption");
    check(led.closes(), "reconcile: conservation ledger closes after execution");
    check(rt.reconcile_mismatches() == 0, "reconcile: clean suffix, no anomaly");
    check(rt.degraded_count() == 0, "reconcile: no robot degraded on a clean suffix");

    // Reconciling again with the same (empty) truth must not double-count.
    rt.reconcile_executed(executed_empty);
    const ExecutionLedger led2 = rt.conservation_ledger(states);
    check(led2.completed == 1, "reconcile: idempotent -- no double count");
    check(led2.closes(), "reconcile: ledger still closes after a repeat call");
}

// ---- the integration bridge's usage pattern keeps the ledger closed ----------
// Mirrors controller_process_new_plan/next_command over several cycles: publish a
// generation, reconcile the residual to the protected truth the simulator advanced,
// adopt, then (next cycle) reconcile the consumed front. The conservation ledger
// must close at every step -- this is the production-path proof for D3 (§7-R3).
void bridge_usage_pattern_ledger_closes() {
    std::vector<int> map = corridor();  // 1x6 open
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    // Cycle 1: publish + reconcile(empty truth) + adopt -> one FW staged.
    std::vector<RobotState> s0 = {boundary(0, 0, atlas::kEast)};
    std::vector<StagedQueue> empty(1);
    rt.publish(make_gen(1, {Act::FW}, s0));
    rt.reconcile_executed(empty);
    rt.adopt_pending(s0);
    check(motions_in(rt.staged_queues()[0]) == 1, "bridge: cycle1 FW staged");
    check(rt.conservation_ledger(s0).closes(), "bridge: cycle1 ledger closes");

    // The simulator executed the FW: the robot advanced and the protected queue
    // drained. Cycle 2 reconciles the consumed front, then stages the next FW.
    std::vector<RobotState> s1 = {boundary(0, 1, atlas::kEast)};
    rt.reconcile_executed(empty);
    check(rt.conservation_ledger(s1).completed == 1, "bridge: cycle1 FW completed once");
    rt.publish(make_gen(2, {Act::FW}, s1));
    rt.adopt_pending(s1);
    check(motions_in(rt.staged_queues()[0]) == 1, "bridge: cycle2 FW staged");
    const ExecutionLedger led = rt.conservation_ledger(s1);
    check(led.completed == 1 && led.in_queue == 1, "bridge: cycle2 ledger counts");
    check(led.closes(), "bridge: cycle2 ledger closes (production usage pattern)");
    check(led.published() == rt.published_visits(),
          "bridge: published == independent count");
}

// Finding 3 (sentinel fallback): with NO source-identity claim adopt PRESERVES a
// valid unstarted residual when the fresh generation diverges from it (Tier 0),
// instead of trimming it to empty and thrashing. (The identity path APPENDS instead;
// see identity_match_appends_fresh_suffix.)
void adopt_preserves_divergent_unstarted_residual() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);
    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast)};

    rt.adopt(make_gen(1, {Act::FW}, states), states);  // residual = [FW]
    check(motions_in(rt.staged_queues()[0]) == 1 &&
              rt.staged_queues()[0].front().action() == Act::FW,
          "finding3: FW staged");
    const ExecutionLedger before = rt.conservation_ledger(states);

    // A fresh (sentinel) generation whose prefix DIVERGES (CR) from the unstarted FW.
    // The robot has not moved or committed, so the FW is still valid: adopt must KEEP
    // it, not trim it away (which lost work and thrashed FW<->CR forever).
    rt.adopt(make_gen(2, {Act::CR}, states), states);
    check(motions_in(rt.staged_queues()[0]) == 1 &&
              rt.staged_queues()[0].front().action() == Act::FW,
          "finding3: divergent generation does NOT trim the valid unstarted FW");
    const ExecutionLedger after = rt.conservation_ledger(states);
    check(after.superseded_unstarted == before.superseded_unstarted,
          "finding3: the unstarted FW was NOT superseded (no work lost)");
    check(after.closes(), "finding3: ledger still closes after preserving old");
    check(after.published() == rt.published_visits(),
          "finding3: published == independent count (the divergent CR is rejected)");
}

// Finding 4/5: reconcile flags a protected queue that is NOT a front-suffix of the
// residual (an action divergence) AND fails closed -- the robot is degraded so
// next_command STOPs it even though its (reset) queue would otherwise certify a GO.
void reconcile_detects_non_front_suffix_and_fails_closed() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);
    std::vector<RobotState> states = {boundary(0, 0, atlas::kEast)};

    rt.adopt(make_gen(1, {Act::FW}, states), states);  // residual = [FW]
    check(rt.reconcile_mismatches() == 0, "finding4: no mismatch yet");
    check(!rt.is_degraded(0), "finding5: not degraded yet");

    // Protected = [CR]: same length as [FW] but a DIFFERENT action -> not a
    // front-suffix -> a reconciliation anomaly, not a silent completion-of-nothing.
    std::vector<StagedQueue> protected_cr(1);
    protected_cr[0] = StagedQueue(
        std::vector<atlas::StagedEntry>{atlas::StagedEntry::motion(Act::CR)});
    rt.reconcile_executed(protected_cr);
    check(rt.reconcile_mismatches() == 1,
          "finding4: [FW]->[CR] flagged as a non-front-suffix mismatch");
    check(rt.is_degraded(0), "finding5: the anomalous robot is degraded");
    check(rt.degraded_count() == 1, "finding5: exactly one robot degraded");

    // The residual was reset to the protected truth [CR]. A CONTROL runtime with the
    // same [CR] staged and NO anomaly certifies a GO (CR rotates in place, no
    // conflict). The degraded runtime instead emits STOP -- proof the STOP is the
    // fail-closed latch, not the queue contents.
    ExecutionRuntime control(grid, AgentSize{1.0f}, 1);
    control.adopt(make_gen(1, {Act::CR}, states), states);  // control residual = [CR]
    const std::vector<TickCommand> control_cmd = control.next_command(states);
    check(control_cmd[0] == TickCommand::GO,
          "finding5 control: a non-degraded [CR] certifies a GO");

    const std::vector<TickCommand> degraded_cmd = rt.next_command(states);
    check(degraded_cmd[0] == TickCommand::STOP,
          "finding5: a degraded robot is STOPped (fail closed) despite a GO-able queue");
}

// Finding 6: the INDEPENDENT published count catches a disposition leak. A committed
// robot whose fresh action is dropped (committed-diverge trim) must still count that
// dropped offered visit; published() then equals the independently counted visits.
void independent_published_covers_committed_diverge() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);

    std::vector<RobotState> s1 = {boundary(0, 0, atlas::kEast)};
    rt.adopt(make_gen(1, {Act::FW}, s1), s1);          // FW offered + staged
    std::vector<RobotState> s2 = {committed(0, 0, atlas::kEast, Act::FW, 1)};
    rt.adopt(make_gen(2, {Act::CR}, s2), s2);           // CR offered + staged -> [FW,CR]
    std::vector<RobotState> s3 = {committed(0, 0, atlas::kEast, Act::FW, 2)};
    rt.adopt(make_gen(3, {Act::CCR}, s3), s3);          // CCR offered but DROPPED (trim)

    // Three motions were OFFERED (FW, CR, CCR). Independently: published_visits == 3.
    check(rt.published_visits() == 3, "finding6: three visits published independently");
    const ExecutionLedger led = rt.conservation_ledger(s3);
    // Ledger self-derivation: rejected(CCR=1) + newly_staged(FW,CR=2) == 3.
    check(led.published() == 3, "finding6: ledger published() == 3");
    check(led.published() == rt.published_visits(),
          "finding6: ledger published() equals the INDEPENDENT count (no leak)");
    check(led.closes(), "finding6: conservation ledger closes");
}

int main() {
    adopt_once();
    reconcile_executed_counts_completions();
    bridge_usage_pattern_ledger_closes();
    adopt_preserves_divergent_unstarted_residual();
    reconcile_detects_non_front_suffix_and_fails_closed();
    second_adopt_same_id_is_noop();
    stale_generation_rejected_unchanged();
    digest_mismatch_rejected_unchanged();
    public_plan_digest_mismatch_rejected();
    public_claim_binds_to_received_rows();
    identity_match_appends_fresh_suffix();
    identity_mismatch_rejects_unchanged();
    committed_preserved_suffix_trimmed();
    completed_prefix_reconciled_once();
    go_stop_path_reuses_executor();
    mailbox_handoff();
    independent_published_covers_committed_diverge();

    test_s0e_barrier_stops_a_robot_whose_task_was_taken();
    test_s0e_barrier_does_not_abort_a_committed_action();

    if (g_fail != 0) {
        std::fprintf(stderr, "execution_runtime: FAILED (%d of %d checks failed)\n",
                     g_fail, g_checks);
        return 1;
    }
    std::printf("execution_runtime: OK (%d checks)\n", g_checks);
    return 0;
}

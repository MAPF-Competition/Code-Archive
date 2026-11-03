// P6 RED -- THE ROBOT THAT YIELDS ONCE MUST NOT LOSE THE WHOLE WINDOW.
// Framework-FREE: stdlib + atlas headers only.
//
// THE DEFECT THIS PINS (measured, fulfill-2500, the committed p5_remote evidence).
// The staging rule stopped at the first planned W:
//
//     for (Act a : rollout) { if (!is_motion(a)) break; prefix.push_back(a); }
//
// It read as harmless -- "a planned W is a hold, and an empty queue makes the executor
// STOP, which IS the hold". It is not. An empty queue does not hold for ONE action; it
// holds until the next plan arrives, i.e. the whole 10-tick planning window. PIBT
// yields constantly (that is what makes it work), so in a crowded fleet most robots
// planned a W somewhere in their rollout, and every one of them was staged NOTHING.
//
// The fleet-level fingerprint, from the committed fulfill telemetry:
//     horizon_robots = 865 of 2500   (only 35% of robots got ANY motion in a window)
//     staged / robot / window = 0.65 (417,384 motions / 256 cycles / 2500 robots)
//     a 10-tick window with 3-tick actions can execute ~3.3
//     stall_releases = 5,542         (the executor's own stall breaker, 22x per window)
// and the arithmetic closes exactly: 865 robots x cap 2 / 2500 = 0.69.
//
// Dropping the W instead of stopping at it is geometrically IDENTICAL: W changes
// neither location nor orientation, so the motion subsequence executed from the same
// start visits the same cells in the same order, and the rollout's predicted end state
// is unchanged. The yield still happens -- the executor re-certifies every queue-front
// on every tick and STOPs a robot whose next motion is unsafe. The wait is produced by
// the certificate at execution time; it never needed room in the queue.
//
// Properties pinned here:
//   1. YIELD-THEN-GO: [W, FW, FW] stages [FW, FW]. The OLD rule staged [] -- this is
//      the assertion that fails on the pre-fix code.
//   2. INTERLEAVED: waits anywhere in the rollout are skipped, never truncating.
//   3. IDLE: an all-W rollout still stages nothing (a robot with no errand holds).
//   4. CAP: no more than max_motions are staged (the window has a finite drain).
//   5. GEOMETRY: the staged motions are the rollout's motions, in order -- the path is
//      not altered, only the waits are dropped.
#include <cstdio>
#include <vector>

#include "core/action.h"
#include "exec/stage_prefix.h"

namespace {

int failures = 0;

void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

std::vector<atlas::Act> motions_of(const std::vector<atlas::Act>& v) {
    std::vector<atlas::Act> m;
    for (const atlas::Act a : v) {
        if (atlas::is_motion(a)) m.push_back(a);
    }
    return m;
}

// 1 + 5: the robot yields at step 0 and moves after. It must still be given the moves.
void test_yield_then_go() {
    using atlas::Act;
    const std::vector<Act> rollout = {Act::W, Act::FW, Act::FW};
    const std::vector<Act> staged = atlas::staged_motion_prefix(rollout, 0);
    check(staged.size() == 2, "a robot that yields once is staged its 2 later motions");
    check(staged == motions_of(rollout), "the staged motions ARE the rollout's motions");
}

// 2: a wait in the middle is skipped, not a truncation point.
void test_interleaved_waits() {
    using atlas::Act;
    const std::vector<Act> rollout = {Act::CR, Act::W, Act::FW, Act::W, Act::CCR};
    const std::vector<Act> staged = atlas::staged_motion_prefix(rollout, 0);
    const std::vector<Act> want = {Act::CR, Act::FW, Act::CCR};
    check(staged == want, "interleaved waits are skipped, order preserved");
}

// 3: no errand -> nothing staged. An empty queue IS the right answer here.
void test_idle_stages_nothing() {
    using atlas::Act;
    const std::vector<Act> rollout = {Act::W, Act::W, Act::W, Act::W};
    check(atlas::staged_motion_prefix(rollout, 0).empty(),
          "an all-wait rollout stages nothing");
    check(atlas::staged_motion_prefix({}, 0).empty(), "an empty rollout stages nothing");
}

// 4: the window drains a finite number of actions; never stage more than it can run.
void test_cap() {
    using atlas::Act;
    const std::vector<Act> rollout = {Act::W,  Act::FW, Act::FW, Act::W,
                                      Act::FW, Act::FW, Act::FW};
    const std::vector<Act> staged = atlas::staged_motion_prefix(rollout, 4);
    check(staged.size() == 4, "max_motions caps the staged prefix");
    const std::vector<Act> want = {Act::FW, Act::FW, Act::FW, Act::FW};
    check(staged == want, "the cap keeps the FIRST motions, in order");
    check(atlas::staged_motion_prefix(rollout, 1).size() == 1, "a cap of 1 stages 1");
}

// NA is not a motion either, and must not truncate.
void test_na_is_skipped() {
    using atlas::Act;
    const std::vector<Act> rollout = {Act::NA, Act::FW};
    const std::vector<Act> staged = atlas::staged_motion_prefix(rollout, 0);
    check(staged.size() == 1 && staged[0] == Act::FW, "NA is skipped, not a truncation");
}

// P10c: normalize(schedule) == prefix. The public Plan carries the planner's SCHEDULE
// (waits included, at their true slots) and the staged queue carries its MOTIONS. The two
// artefacts must be the same plan seen two ways -- if they can disagree, the executor's
// order and the executor's queue are describing different futures.
void test_normalize_schedule_equals_prefix() {
    using atlas::Act;
    const std::vector<std::vector<Act>> schedules = {
        {Act::W, Act::FW, Act::W, Act::CR, Act::FW},
        {Act::FW, Act::FW},
        {Act::W, Act::W, Act::W},   // an all-wait schedule stages nothing
        {},
    };
    for (const std::vector<Act>& sched : schedules) {
        const std::vector<Act> prefix = atlas::staged_motion_prefix(sched, 0);
        std::vector<Act> normalized;   // exactly what the framework's normalize does
        for (const Act a : sched) {
            if (a != Act::W && a != Act::NA) normalized.push_back(a);
        }
        check(prefix == normalized,
              "normalize(schedule) == the staged prefix -- one plan, two artefacts");
    }
}

}  // namespace

int main() {
    test_normalize_schedule_equals_prefix();
    test_yield_then_go();
    test_interleaved_waits();
    test_idle_stages_nothing();
    test_cap();
    test_na_is_skipped();

    if (failures != 0) {
        std::printf("stage_prefix_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("stage_prefix_test: OK\n");
    return 0;
}

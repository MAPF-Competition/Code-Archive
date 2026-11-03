// P8 RED -- THE GATE THAT WOULD HAVE CAUGHT THE FROZEN FLEET.
// Framework-FREE: stdlib + atlas headers only.
//
// THE DEFECT THIS PINS. R7's named liveness gate was all_wait_streak_max <= 2. It PASSED
// on every map and every seed -- while fulfill's fleet stood still for ~80% of every
// agent-tick and completed 428 tasks against the reference planner's 5,184. The gate was
// not lying. It was measuring the wrong thing: a streak counts CONSECUTIVE windows in
// which NOT ONE robot in the entire fleet moved. A fleet where a handful of robots
// trickle forward while the rest stand with an empty queue never trips it. "Not
// completely dead" was being reported as "live".
//
// A gate a stopped fleet can pass is not a gate. This one measures utilisation, and it
// separates the two reasons a robot stands still, because they have different owners:
//   BLOCKED -- errand, staged work, certificate said no. CONGESTION. Legitimate; the
//              reference planner's own fleet is blocked ~22% of its agent-ticks.
//   STARVED -- errand, and an EMPTY QUEUE. Nothing in the way; the planner gave it
//              nothing to do. There is no innocent reading of this.
//
// Properties pinned here:
//   1. THE FROZEN FLEET FAILS. A fleet with errands, empty queues and no motion -- the
//      exact fulfill state -- must FAIL the starvation gate. (The old streak gate passes
//      it; that is the whole point.)
//   2. CONGESTION PASSES. A fleet that is blocked (work staged, certificate stopping it)
//      is NOT starved: it is a traffic problem, and the gate must not cry planner.
//   3. THE HEALTHY FLEET PASSES.
//   4. NO ERRAND IS NOT STARVATION. An unassigned robot is the scheduler's account and
//      must not be charged to the planner's supply.
//   5. EXOGENOUS DELAY IS NOBODY'S FAULT and is excluded from every share.
//   6. THE STUCK TAIL IS CAUGHT. A fleet busy in the MEAN while a minority is welded to
//      the floor fails the no-progress gate.
#include <cstdio>
#include <vector>

#include "exec/fleet_utilization.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

constexpr int kRobots = 100;
constexpr int kTicks = 600;

atlas::FleetUtilization with_errands(int n) {
    atlas::FleetUtilization u(n);
    u.set_errands(std::vector<char>(static_cast<std::size_t>(n), 1));
    return u;
}

// 1: THE FULFILL STATE. Everyone has somewhere to be; nobody has anything staged.
void test_frozen_fleet_fails() {
    const atlas::FleetGateBars bars;
    atlas::FleetUtilization u = with_errands(kRobots);
    for (int t = 0; t < kTicks; ++t) {
        for (int r = 0; r < kRobots; ++r) {
            u.tick(r, /*queue_empty=*/true, /*moving=*/false, /*delayed=*/false);
        }
        if (t % 10 == 0) u.sample_no_progress(bars);
    }
    check(u.starved_share() > 0.99, "a fleet with empty queues is measured as STARVED");
    check(!u.starvation_gate_passes(bars), "THE FROZEN FLEET FAILS the starvation gate");
    check(!u.no_progress_gate_passes(bars), "the frozen fleet also fails no-progress");
    check(!u.passes(bars), "and fails overall -- what all_wait_streak_max could not see");
}

// 2: blocked is CONGESTION, not starvation. The planner must not be blamed for traffic.
void test_congestion_is_not_starvation() {
    const atlas::FleetGateBars bars;
    atlas::FleetUtilization u = with_errands(kRobots);
    for (int t = 0; t < kTicks; ++t) {
        for (int r = 0; r < kRobots; ++r) {
            // Work IS staged; the certificate is holding them. Half creep forward.
            const bool moving = (r % 2 == 0) && (t % 3 == 0);
            u.tick(r, /*queue_empty=*/false, moving, /*delayed=*/false);
        }
        if (t % 10 == 0) u.sample_no_progress(bars);
    }
    check(u.starved_share() == 0.0, "work staged => starved_share is ZERO");
    check(u.blocked_ticks() > 0, "the blocked ticks are counted, and named congestion");
    check(u.starvation_gate_passes(bars), "CONGESTION PASSES the starvation gate");
}

// 3: a fleet that is actually working.
void test_healthy_fleet_passes() {
    const atlas::FleetGateBars bars;
    atlas::FleetUtilization u = with_errands(kRobots);
    for (int t = 0; t < kTicks; ++t) {
        for (int r = 0; r < kRobots; ++r) {
            u.tick(r, /*queue_empty=*/false, /*moving=*/true, /*delayed=*/false);
        }
        if (t % 10 == 0) u.sample_no_progress(bars);
    }
    check(u.moving_share() > 0.99, "a moving fleet reads as moving");
    check(u.passes(bars), "the healthy fleet PASSES both gates");
}

// 4: an UNASSIGNED robot is the scheduler's account, never the planner's supply.
void test_no_errand_is_not_starvation() {
    const atlas::FleetGateBars bars;
    atlas::FleetUtilization u(kRobots);
    u.set_errands(std::vector<char>(kRobots, 0));  // nobody has an errand
    for (int t = 0; t < kTicks; ++t) {
        for (int r = 0; r < kRobots; ++r) {
            u.tick(r, /*queue_empty=*/true, /*moving=*/false, /*delayed=*/false);
        }
    }
    check(u.errand_ticks() == 0, "no errand => no errand-ticks");
    check(u.starved_ticks() == 0, "an unassigned robot is NOT starved by the planner");
    check(u.idle_ticks() > 0, "it is counted, separately, as idle");
    check(u.starvation_gate_passes(bars), "and the planner's gate still passes");
}

// 5: exogenous delay is excluded from every share.
void test_delay_is_excluded() {
    atlas::FleetUtilization u = with_errands(kRobots);
    for (int t = 0; t < kTicks; ++t) {
        for (int r = 0; r < kRobots; ++r) {
            u.tick(r, /*queue_empty=*/true, /*moving=*/false, /*delayed=*/true);
        }
    }
    check(u.errand_ticks() == 0, "a delayed tick is not charged to the errand budget");
    check(u.starved_ticks() == 0, "a delayed robot is never counted as starved");
    check(u.delayed_ticks() == static_cast<long long>(kRobots) * kTicks,
          "the delay is counted, and named");
}

// 6: a fleet BUSY IN THE MEAN with a welded tail must still fail.
void test_stuck_tail_is_caught() {
    const atlas::FleetGateBars bars;
    atlas::FleetUtilization u = with_errands(kRobots);
    for (int t = 0; t < kTicks; ++t) {
        for (int r = 0; r < kRobots; ++r) {
            const bool stuck = r < 20;  // 20% welded to the floor, work staged
            u.tick(r, /*queue_empty=*/false, /*moving=*/!stuck, /*delayed=*/false);
        }
        if (t % 10 == 0) u.sample_no_progress(bars);
    }
    check(u.starvation_gate_passes(bars), "the mean looks fine -- 80% of it IS moving");
    check(u.no_progress_share_max() >= 0.20, "the welded 20% is measured");
    check(!u.no_progress_gate_passes(bars), "THE STUCK TAIL FAILS the no-progress gate");
    check(!u.passes(bars), "so the fleet fails overall");
}

}  // namespace

int main() {
    test_frozen_fleet_fails();
    test_congestion_is_not_starvation();
    test_healthy_fleet_passes();
    test_no_errand_is_not_starvation();
    test_delay_is_excluded();
    test_stuck_tail_is_caught();

    if (failures != 0) {
        std::printf("fleet_utilization_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("fleet_utilization_test: OK\n");
    return 0;
}

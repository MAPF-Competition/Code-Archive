// S0e RED -- THE POLICY. What may be proposed, and what may not.
// Framework-FREE: stdlib + atlas headers only.
//
// The transaction can move a tentative task safely. That says nothing about whether it SHOULD, and
// the difference is where reassignment mechanisms die: churn is free to propose and expensive to
// execute. Every move throws away the route work already done for the old owner, and the released
// robot must be replanned from scratch. A mechanism that reassigns whenever it can will spend the
// planner's window moving tasks back and forth between two robots that are equally good.
//
// So the policy is BOUNDED and it is a contract, not a magic number (SCHEDULER.md 6.4.3):
//
//   HYSTERESIS  a move must improve the completion estimate by a REGISTERED margin. Not "by any
//               amount" -- an estimate is a guess, and moving on noise is how a fleet thrashes.
//   COOLDOWN    a task that has just moved may not move again for a registered number of windows.
//               Without it, two robots of near-equal cost pass a task between them forever, and
//               every pass costs a replan.
//   BOUNDED     only a registered number of the WORST-lagging tentative owners are even considered.
//               "Reoptimize every unopened task every window" is a different mechanism with a
//               different gate, and it may not be smuggled in as a larger candidate cap.
//   UNOPENED    idx_next_loc == 0, always. An opened task is the robot's, and the framework says so.
#include <cstdio>
#include <vector>

#include "core/task.h"
#include "schedule/reassignment_policy.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

atlas::TaskSnapshot task(int id, int owner, bool opened) {
    return atlas::TaskSnapshot(id, 0, owner, opened ? 1 : 0, {10 + id});
}

// A cost oracle over (robot, task): what it would cost that robot to complete that task.
struct Costs {
    // costs[robot][task]; a negative entry means unreachable.
    std::vector<std::vector<long long>> c;
    atlas::LegEstimate operator()(int robot, int task) const {
        const long long v = c[static_cast<std::size_t>(robot)][static_cast<std::size_t>(task)];
        return v < 0 ? atlas::LegEstimate{false, 0} : atlas::LegEstimate{true, v};
    }
};

// ------------------------------------------------------------------- 1. HYSTERESIS IS A BAR --
void test_a_move_must_clear_the_hysteresis() {
    // Robot 0 tentatively owns task 0 at a cost of 100. Robot 1 is free and could do it for 95 --
    // a 5% improvement. The registered bar is 20%.
    const std::vector<int> accepted = {0, -1};
    const std::vector<atlas::TaskSnapshot> tasks = {task(0, 0, false)};
    const Costs costs{{{100}, {95}}};

    atlas::ReassignPolicy policy;
    policy.min_improvement_pct = 20;
    policy.cooldown_windows = 4;
    policy.max_candidates = 8;

    const std::vector<atlas::ReassignProposal> p = atlas::propose_reassignments(
        policy, /*window=*/10, accepted, tasks, /*free_robots=*/{1},
        [&costs](int r, int t) { return costs(r, t); });

    check(p.empty(),
          "A 5% IMPROVEMENT IS NOT A REASON TO MOVE A TASK. An estimate is a guess; moving on the "
          "difference between two guesses is how a fleet thrashes, and every move throws away the "
          "route work already done for the old owner");

    // Now make robot 1 genuinely better: 100 -> 50.
    const Costs better{{{100}, {50}}};
    const std::vector<atlas::ReassignProposal> q = atlas::propose_reassignments(
        policy, 10, accepted, tasks, {1}, [&better](int r, int t) { return better(r, t); });
    check(q.size() == 1 && q[0].task == 0 && q[0].from_robot == 0 && q[0].to_robot == 1,
          "and a 50% improvement IS: the bar is a bar, not a ban");
}

// ---------------------------------------------------------------------- 2. COOLDOWN STOPS THE PASS --
void test_a_task_that_just_moved_may_not_move_again() {
    // Two robots of near-equal cost. Without a cooldown, task 0 is passed between them for ever,
    // and every pass costs the planner a full replan of the released robot.
    const std::vector<int> accepted = {0, -1};
    const std::vector<atlas::TaskSnapshot> tasks = {task(0, 0, false)};
    const Costs costs{{{100}, {40}}};   // a big improvement, so hysteresis is not what stops it

    atlas::ReassignPolicy policy;
    policy.min_improvement_pct = 20;
    policy.cooldown_windows = 4;
    policy.max_candidates = 8;

    atlas::ReassignCooldown cd;
    cd.record_move(/*task=*/0, /*window=*/10);

    const std::vector<atlas::ReassignProposal> p = atlas::propose_reassignments(
        policy, /*window=*/12, accepted, tasks, {1},
        [&costs](int r, int t) { return costs(r, t); }, &cd);
    check(p.empty(),
          "TASK 0 MOVED TWO WINDOWS AGO AND THE COOLDOWN IS FOUR. Two robots of near-equal cost "
          "will pass a task between them for ever, and every pass is a replan the fleet paid for "
          "and threw away");

    const std::vector<atlas::ReassignProposal> q = atlas::propose_reassignments(
        policy, /*window=*/15, accepted, tasks, {1},
        [&costs](int r, int t) { return costs(r, t); }, &cd);
    check(q.size() == 1, "and once the cooldown has expired it may move again");
}

// ------------------------------------------------------- 3. ONLY UNOPENED, AND ONLY SO MANY --
void test_an_opened_task_is_never_proposed() {
    const std::vector<int> accepted = {0, -1};
    const std::vector<atlas::TaskSnapshot> tasks = {task(0, 0, /*opened=*/true)};
    const Costs costs{{{100}, {10}}};   // robot 1 is ten times better, and it does not matter

    atlas::ReassignPolicy policy;
    policy.min_improvement_pct = 20;

    const std::vector<atlas::ReassignProposal> p = atlas::propose_reassignments(
        policy, 10, accepted, tasks, {1}, [&costs](int r, int t) { return costs(r, t); });
    check(p.empty(),
          "AN OPENED TASK IS THE ROBOT'S. It has taken the first step of its errand, the framework "
          "says the task is its, and no improvement however large may move it");
}

void test_the_candidate_set_is_bounded() {
    // Six laggards, all movable, all far better off elsewhere. The registered cap is 2. Considering
    // every unopened task every window is a DIFFERENT mechanism with a different gate; it may not
    // arrive by way of a larger cap.
    std::vector<int> accepted = {0, 1, 2, 3, 4, 5, -1};
    std::vector<atlas::TaskSnapshot> tasks;
    std::vector<std::vector<long long>> c(7, std::vector<long long>(6, 1000));
    for (int t = 0; t < 6; ++t) {
        tasks.push_back(task(t, t, false));
        c[static_cast<std::size_t>(t)][static_cast<std::size_t>(t)] = 100 + t * 10;  // owner's cost
        c[6][static_cast<std::size_t>(t)] = 10;   // the free robot is far better at all of them
    }
    const Costs costs{c};

    atlas::ReassignPolicy policy;
    policy.min_improvement_pct = 20;
    policy.max_candidates = 2;

    const std::vector<atlas::ReassignProposal> p = atlas::propose_reassignments(
        policy, 10, accepted, tasks, {6}, [&costs](int r, int t) { return costs(r, t); });

    check(static_cast<int>(p.size()) <= 2,
          "ONLY THE REGISTERED NUMBER OF WORST LAGGARDS IS CONSIDERED. Reoptimising every unopened "
          "task every window is a different mechanism with a different gate, and it may not be "
          "smuggled in as a larger candidate cap");
    check(!p.empty(), "and the cap is a cap, not a ban");
    // And it must be the WORST ones -- the cap is a triage, not a prefix of the task ids.
    for (const atlas::ReassignProposal& x : p) {
        check(x.task >= 4,
              "and it takes the WORST laggards, not the first ones it happened to walk past");
    }
}

// ------------------------------------------------------------ 4. ONE DESTINATION, ONE TASK --
void test_no_robot_is_given_two_tasks_and_no_task_two_robots() {
    // Two laggards, ONE free robot that is better at both. It can only have one.
    const std::vector<int> accepted = {0, 1, -1};
    const std::vector<atlas::TaskSnapshot> tasks = {task(0, 0, false), task(1, 1, false)};
    const Costs costs{{{100, 1000}, {1000, 100}, {10, 10}}};

    atlas::ReassignPolicy policy;
    policy.min_improvement_pct = 20;
    policy.max_candidates = 8;

    const std::vector<atlas::ReassignProposal> p = atlas::propose_reassignments(
        policy, 10, accepted, tasks, {2}, [&costs](int r, int t) { return costs(r, t); });

    check(p.size() == 1,
          "ONE ROBOT, ONE TASK. The free robot is better at both, and it can only do one -- a "
          "proposal that gives it both is a duplicate the transaction would reject anyway, and a "
          "proposal the transaction rejects is planner work spent on nothing");
}

}  // namespace

int main() {
    test_a_move_must_clear_the_hysteresis();
    test_a_task_that_just_moved_may_not_move_again();
    test_an_opened_task_is_never_proposed();
    test_the_candidate_set_is_bounded();
    test_no_robot_is_given_two_tasks_and_no_task_two_robots();

    if (failures != 0) {
        std::printf("reassignment_policy_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("reassignment_policy_test: OK\n");
    return 0;
}

#pragma once
// atlas::propose_reassignments -- S0e's POLICY. What may be proposed, and what may not.
// Framework-FREE: standard library + atlas headers only.
//
// The transaction can move a tentative task SAFELY. That says nothing about whether it SHOULD, and
// the difference is where reassignment mechanisms die. Churn is free to propose and expensive to
// execute: every move throws away the route work already done for the old owner, and the released
// robot must be replanned from scratch. A mechanism that reassigns whenever it legally can will
// spend the planner's window passing a task back and forth between two robots that are equally good.
//
// So the policy is BOUNDED, and every bound is a REGISTERED contract rather than a magic number
// (SCHEDULER.md 6.4.3):
//
//   HYSTERESIS  a move must improve the completion estimate by a registered margin. Not "by any
//               amount": an estimate is a guess, and moving on the difference between two guesses
//               is how a fleet thrashes.
//   COOLDOWN    a task that has just moved may not move again for a registered number of windows.
//   BOUNDED     only a registered number of the WORST-lagging tentative owners is considered at
//               all. "Reoptimise every unopened task every window" is a DIFFERENT mechanism with a
//               different gate; it may not be smuggled in as a larger candidate cap.
//   UNOPENED    idx_next_loc == 0, always. An opened task is the robot's and the framework says so.
//
// This is a pure function of its inputs. It proposes; it does not publish. The transaction decides
// whether the proposal is still true at publication time, and the framework decides whether the
// transaction is legal. Three gates, and this is the loosest of them on purpose.
#include <algorithm>
#include <cstddef>
#include <functional>
#include <unordered_map>
#include <vector>

#include "core/task.h"
#include "schedule/greedy_scheduler.h"   // LegEstimate: the same cost type the scheduler already uses

namespace atlas {

struct ReassignPolicy {
    // The bar, in PERCENT of the current owner's estimate. A move must beat it, not merely tie it.
    int min_improvement_pct = 25;
    // How many windows a task must rest after moving. Two robots of near-equal cost will otherwise
    // pass it between them for ever, and every pass is a replan the fleet paid for and threw away.
    int cooldown_windows = 8;
    // How many of the WORST laggards are even looked at. A triage, not a prefix.
    int max_candidates = 4;
};

// ONE MOVE. When `swap_task` is >= 0 this is a PAIR EXCHANGE: `task` goes from `from_robot` to
// `to_robot`, and `swap_task` (which `to_robot` currently holds) comes back the other way.
//
// THE EXCHANGE IS NOT AN EXTRA; ON THESE MAPS IT IS THE ONLY MECHANISM THERE IS. The fleet is
// SATURATED -- every robot already holds a task -- so there is never an unassigned destination to
// move a task TO. A reassignment that requires a free robot has no candidates at all, proposes
// nothing, and measures NULL for a reason that has nothing to do with reassignment. That is exactly
// what the first version did: it filtered destinations down to the genuinely unassigned and its
// proposal count went to zero on both maze keys.
//
// And the exchange is precisely what the TRANSACTION exists for. It is the case a per-slot patch
// provably cannot express, because every ordering of it passes through one task in two robots'
// hands -- which the protected validator records as a schedule error.
struct ReassignProposal {
    int task = -1;
    int from_robot = -1;
    int to_robot = -1;
    int swap_task = -1;      // >= 0: the task coming back the other way
    long long old_cost = 0;
    long long new_cost = 0;
};

// Remembers when each task last changed hands. Owned by the caller across windows.
class ReassignCooldown {
public:
    void record_move(int task, long long window) { last_move_[task] = window; }
    bool resting(int task, long long window, int cooldown_windows) const {
        const auto it = last_move_.find(task);
        if (it == last_move_.end()) return false;
        return window - it->second < static_cast<long long>(cooldown_windows);
    }
    void clear() { last_move_.clear(); }

private:
    std::unordered_map<int, long long> last_move_;
};

// `cost(robot, task)` is what it would cost THAT robot to complete THAT task. `free_robots` are the
// robots with no Locked (opened) task -- the only ones that may receive one.
//
// Deterministic: candidates are sorted by (improvement, task id), so the same inputs always yield
// the same proposals. A proposal set that moved when nothing moved would poison every paired
// measurement downstream.
inline std::vector<ReassignProposal> propose_reassignments(
    const ReassignPolicy& policy, long long window, const std::vector<int>& accepted,
    const std::vector<TaskSnapshot>& tasks, const std::vector<int>& free_robots,
    const std::function<LegEstimate(int, int)>& cost,
    const ReassignCooldown* cooldown = nullptr) {
    std::vector<ReassignProposal> best;

    // (1) THE TENTATIVE POOL: assigned, UNOPENED, not resting. An opened task is the robot's; the
    //     framework says so, and no improvement however large may move it.
    struct Own { int task; int robot; long long cost; };
    std::vector<Own> pool;
    std::vector<int> unassigned;

    for (const TaskSnapshot& t : tasks) {
        if (t.next_errand_index() != 0) continue;            // OPENED: never eligible
        const int owner = t.assigned_robot();
        if (owner < 0 || owner >= static_cast<int>(accepted.size())) continue;
        if (accepted[static_cast<std::size_t>(owner)] != t.task_id()) continue;  // not tentative
        if (cooldown != nullptr &&
            cooldown->resting(t.task_id(), window, policy.cooldown_windows)) {
            continue;
        }
        const LegEstimate own = cost(owner, t.task_id());
        if (!own.reachable) continue;   // an unreachable owner is a routing problem, not this one
        pool.push_back(Own{t.task_id(), owner, own.cost});
    }
    for (const int r : free_robots) {
        if (r < static_cast<int>(accepted.size()) && accepted[static_cast<std::size_t>(r)] == -1) {
            unassigned.push_back(r);
        }
    }

    struct Cand {
        int task;
        int owner;
        int to_robot;
        int swap_task;      // -1 for a plain move
        long long owner_cost;
        long long best_cost;
        long long gain;
    };
    std::vector<Cand> cands;

    // (2a) A PLAIN MOVE, to a genuinely UNASSIGNED robot. Rare on a saturated fleet, and free when
    //      it is available.
    for (const Own& o : pool) {
        long long best = o.cost;
        int best_robot = -1;
        for (const int r : unassigned) {
            if (r == o.robot) continue;
            const LegEstimate e = cost(r, o.task);
            if (!e.reachable) continue;
            if (e.cost < best) { best = e.cost; best_robot = r; }
        }
        if (best_robot < 0) continue;
        const long long gain = o.cost - best;
        if (gain <= o.cost * static_cast<long long>(policy.min_improvement_pct) / 100) continue;
        cands.push_back(Cand{o.task, o.robot, best_robot, -1, o.cost, best, gain});
    }

    // (2b) THE PAIR EXCHANGE, which on a saturated fleet is the whole mechanism. Two tentative
    //      owners are better off with each other's task. The bar is on the PAIR's total, not on
    //      either half: half of an exchange always looks like a loss.
    for (std::size_t i = 0; i < pool.size(); ++i) {
        for (std::size_t j = i + 1; j < pool.size(); ++j) {
            const Own& a = pool[i];
            const Own& b = pool[j];
            if (a.robot == b.robot) continue;
            const LegEstimate ab = cost(a.robot, b.task);
            const LegEstimate ba = cost(b.robot, a.task);
            if (!ab.reachable || !ba.reachable) continue;
            const long long now = a.cost + b.cost;
            const long long after = ab.cost + ba.cost;
            if (after >= now) continue;
            const long long gain = now - after;
            if (gain <= now * static_cast<long long>(policy.min_improvement_pct) / 100) continue;
            cands.push_back(Cand{a.task, a.robot, b.robot, b.task, now, after, gain});
        }
    }

    // (3) TRIAGE, THEN CAP. The cap takes the WORST laggards -- the biggest savings -- not the
    //     first tasks it happened to walk past. Ties break on task id so the set is deterministic:
    //     a proposal that moved when nothing moved would poison every paired measurement.
    std::sort(cands.begin(), cands.end(), [](const Cand& a, const Cand& b) {
        if (a.gain != b.gain) return a.gain > b.gain;
        return a.task < b.task;
    });

    // (4) ONE ROBOT, ONE TASK, AND ONE TASK, ONE ROBOT. A proposal that gives a robot two tasks is
    //     a duplicate the transaction would reject anyway -- and a proposal the transaction rejects
    //     is planner work spent on nothing.
    std::vector<int> taken_robots;
    std::vector<int> taken_tasks;
    for (const Cand& c : cands) {
        if (policy.max_candidates > 0 &&
            static_cast<int>(best.size()) >= policy.max_candidates) {
            break;
        }
        // ONE ROBOT, ONE TASK -- on BOTH sides of an exchange. A robot that appears twice, or a
        // task that does, is a duplicate the transaction would reject anyway, and a proposal the
        // transaction rejects is planner work spent on nothing.
        const auto used_r = [&](int r) {
            return std::find(taken_robots.begin(), taken_robots.end(), r) != taken_robots.end();
        };
        const auto used_t = [&](int t) {
            return t >= 0 &&
                   std::find(taken_tasks.begin(), taken_tasks.end(), t) != taken_tasks.end();
        };
        if (used_r(c.to_robot) || used_r(c.owner)) continue;
        if (used_t(c.task) || used_t(c.swap_task)) continue;
        taken_robots.push_back(c.to_robot);
        taken_robots.push_back(c.owner);
        taken_tasks.push_back(c.task);
        if (c.swap_task >= 0) taken_tasks.push_back(c.swap_task);
        best.push_back(ReassignProposal{c.task, c.owner, c.to_robot, c.swap_task, c.owner_cost,
                                        c.best_cost});
    }
    return best;
}

}  // namespace atlas

#pragma once
// atlas::UnopenedReassignmentTransaction -- S0e. Moving a tentative task, as ONE publication.
// Framework-FREE: standard library + atlas headers only.
//
// THE GAP. SchedulePatch writes a slot only when the accepted entry is -1: a robot that was FREE
// and UNASSIGNED. It can therefore never MOVE a tentative task from one robot to another, and Atlas
// has no publication path for reassignment at all. The ownership ledger already understands
// tentative (assigned-but-unopened) ownership and the greedy scheduler already proposes over it --
// the ledger knows, and the patch cannot say it. This is the sentence, not a new opinion.
//
// AND IT IS A TRANSACTION, NOT TWO PATCHES. The reason is in the protected framework, not in taste.
// TaskManager rejects a schedule in which one task is held by two agents, or in which an OPENED
// task changes hands, and it records a schedule error when it sees one -- and a schedule error
// invalidates every number the run produces. A SWAP has no legal per-slot ordering: write the first
// robot's slot and the second robot's task is in two slots; write the second's first and the
// first's is. The planner reads the vector BETWEEN those two writes. A final vector that would have
// been legal does not make an illegal path to it legal, because the path is what escapes.
//
// So: ONE immutable transaction, validated against ONE fresh snapshot, applied to a whole-fleet
// vector, all or nothing. A stale generation, a task that opened while the scheduler was thinking,
// a slot that moved, a duplicate, or a suffix identity that has changed rejects the ENTIRE
// transaction and leaves the accepted generation exactly as it was -- including the entries that
// were, on their own, perfectly sound. Publishing the legal half is a PARTIAL publication, and the
// contract forbids it (SCHEDULER.md 6.4.1): the transaction is the unit, not the entry.
//
// WHAT THIS TYPE IS NOT. It does not choose the destination -- the scheduler does, before this
// exists. It does not reroute -- the planner replaces the released suffix under one new generation,
// or the transaction is ineligible. And it never touches an action already in progress: an
// already-started FW/CR/CCR is committed, and only the UNSTARTED task-specific suffix after it may
// be superseded (6.4.2). The executor may retime that suffix with GO/STOP; it may not pick a
// different task, and it never becomes a planner.
#include <cstdint>
#include <vector>

#include "core/task.h"

namespace atlas {

// WHY A TRANSACTION WAS REFUSED. Every one of these is fail-closed: it rejects the whole
// transaction and preserves the entire previous accepted generation.
enum class ReassignReject : std::uint8_t {
    None = 0,
    StaleGeneration,   // the accepted assignment generation moved under the transaction
    TaskOpened,        // a moved task is no longer at idx_next_loc == 0. It is the robot's now.
    SlotMismatch,      // a source or destination slot no longer equals its expected value
    Duplicate,         // the resulting vector would put one task in two robots' hands
    OwnershipInvalid,  // the whole resulting vector fails ownership validation
    SuffixMismatch,    // an affected robot's residual or plan generation moved: no proof left
    Malformed,         // the transaction is not self-consistent (a scheduler bug)
};

// A release: robot `robot` gives up `task`, and its accepted slot is expected to hold
// `expected_current` right now.
struct ReassignRelease {
    int robot = -1;
    int task = -1;
    int expected_current = -1;
};

// A claim: robot `robot` takes `task`, and its accepted slot is expected to hold
// `expected_current` (which may be -1, or may be a task it is simultaneously releasing).
struct ReassignClaim {
    int robot = -1;
    int task = -1;
    int expected_current = -1;
};

// What the transaction believes about a task it is moving. `next_errand_index` MUST be 0 -- an
// opened task is not eligible -- and this is re-checked against the fresh snapshot at publication,
// because the framework opens tasks on its own thread while the scheduler is computing.
struct ReassignTaskExpectation {
    int task = -1;
    int next_errand_index = 0;
    int assigned_robot = -1;
};

// The identity of a robot's UNSTARTED suffix: the residual it is holding and the plan generation
// that produced it. If either has moved, the suffix this transaction intends to replace is not the
// suffix the robot has, and there is no longer any proof that replacing it is safe (6.4.2).
struct RobotSuffixIdentity {
    int robot = -1;
    std::uint64_t residual_digest = 0;
    long long plan_generation = 0;
};

struct ReassignResult {
    ReassignReject reject = ReassignReject::None;
    bool applied = false;
    int moved = 0;   // tasks that actually changed hands
};

class UnopenedReassignmentTransaction {
public:
    static UnopenedReassignmentTransaction build(
        long long generation, std::vector<ReassignRelease> releases,
        std::vector<ReassignClaim> claims,
        std::vector<ReassignTaskExpectation> expected_tasks,
        std::vector<RobotSuffixIdentity> suffixes) {
        UnopenedReassignmentTransaction tx;
        tx.generation_ = generation;
        tx.releases_ = std::move(releases);
        tx.claims_ = std::move(claims);
        tx.expected_tasks_ = std::move(expected_tasks);
        tx.suffixes_ = std::move(suffixes);
        return tx;
    }

    // VALIDATE AND PUBLISH, ALL OR NOTHING.
    //
    // Every check below is made against the FRESH snapshot, not the one the transaction was built
    // from -- that is the point of the expected values. The candidate vector is built to one side;
    // `live` is only touched if every clause of the transaction is still true. A rejection leaves it
    // byte for byte as it was.
    ReassignResult apply(std::vector<int>& live, long long fresh_generation,
                         const std::vector<TaskSnapshot>& fresh_tasks,
                         const std::vector<int>& fresh_accepted,
                         const std::vector<RobotSuffixIdentity>& fresh_suffixes) const {
        ReassignResult out;

        // (0) STALE. A transaction built against one accepted generation may not publish onto
        //     another: everything it expects was true THEN.
        if (fresh_generation != generation_) {
            out.reject = ReassignReject::StaleGeneration;
            return out;
        }
        if (live.size() != fresh_accepted.size()) {
            out.reject = ReassignReject::Malformed;
            return out;
        }

        // (1) EVERY MOVED TASK IS STILL UNOPENED. The framework opens tasks on its own thread while
        //     the scheduler computes; a task that took the first step of its errand belongs to its
        //     robot, and the protected validator says so. One opened task rejects the WHOLE
        //     transaction -- not merely its own entry.
        for (const ReassignTaskExpectation& e : expected_tasks_) {
            if (e.next_errand_index != 0) {         // the transaction itself proposes an open task
                out.reject = ReassignReject::TaskOpened;
                return out;
            }
            const TaskSnapshot* t = find_task(fresh_tasks, e.task);
            if (t == nullptr) {
                out.reject = ReassignReject::SlotMismatch;   // it finished, or was never revealed
                return out;
            }
            if (t->next_errand_index() != 0) {      // it opened while we were thinking
                out.reject = ReassignReject::TaskOpened;
                return out;
            }
        }

        // (2) EVERY SUFFIX IS STILL THE ONE WE REASONED ABOUT. If a robot's residual or plan
        //     generation has moved, the unstarted suffix this transaction means to replace is not
        //     the suffix it is holding, and the replacement cannot be proven. 6.4.2: if it cannot
        //     be proven for EVERY affected robot, reassignment is ineligible for this window.
        for (const RobotSuffixIdentity& want : suffixes_) {
            const RobotSuffixIdentity* have = find_suffix(fresh_suffixes, want.robot);
            if (have == nullptr || have->residual_digest != want.residual_digest ||
                have->plan_generation != want.plan_generation) {
                out.reject = ReassignReject::SuffixMismatch;
                return out;
            }
        }

        // (3) EVERY SLOT IS STILL WHAT WE EXPECT. The main thread completes tasks under us; a robot
        //     whose slot went to -1 no longer holds the task we are releasing.
        std::vector<int> candidate = fresh_accepted;
        for (const ReassignRelease& r : releases_) {
            if (!in_range(r.robot, candidate) ||
                fresh_accepted[static_cast<std::size_t>(r.robot)] != r.expected_current) {
                out.reject = ReassignReject::SlotMismatch;
                return out;
            }
        }
        for (const ReassignClaim& c : claims_) {
            if (!in_range(c.robot, candidate) ||
                fresh_accepted[static_cast<std::size_t>(c.robot)] != c.expected_current) {
                out.reject = ReassignReject::SlotMismatch;
                return out;
            }
        }

        // (4) BUILD THE WHOLE VECTOR TO ONE SIDE. Releases first, then claims -- so a SWAP is
        //     expressible: both slots are vacated before either is filled, which is precisely the
        //     intermediate state that no sequence of per-slot writes can avoid publishing.
        for (const ReassignRelease& r : releases_) {
            candidate[static_cast<std::size_t>(r.robot)] = -1;
        }
        for (const ReassignClaim& c : claims_) {
            candidate[static_cast<std::size_t>(c.robot)] = c.task;
        }

        // (5) AND THE VECTOR ITSELF MUST BE LEGAL. Each entry can look sound while the vector they
        //     produce is one the framework would reject outright: two robots holding one task. The
        //     framework validates the VECTOR, so the vector is what we validate.
        for (std::size_t i = 0; i < candidate.size(); ++i) {
            if (candidate[i] < 0) continue;
            for (std::size_t j = i + 1; j < candidate.size(); ++j) {
                if (candidate[i] == candidate[j]) {
                    out.reject = ReassignReject::Duplicate;
                    return out;
                }
            }
        }

        // (6) NO OPENED OWNERSHIP MAY CHANGE, anywhere in the vector -- not just among the tasks we
        //     are moving. A robot that holds an OPENED task must still hold exactly that task.
        for (const TaskSnapshot& t : fresh_tasks) {
            if (t.next_errand_index() == 0) continue;
            const int owner = t.assigned_robot();
            if (owner < 0 || !in_range(owner, candidate)) continue;
            if (candidate[static_cast<std::size_t>(owner)] != t.task_id()) {
                out.reject = ReassignReject::OwnershipInvalid;
                return out;
            }
        }

        // ONLY NOW. The accepted generation is replaced by a vector that has been validated whole.
        live = std::move(candidate);
        out.applied = true;
        out.moved = static_cast<int>(claims_.size());
        return out;
    }

    long long generation() const { return generation_; }
    const std::vector<ReassignRelease>& releases() const { return releases_; }
    const std::vector<ReassignClaim>& claims() const { return claims_; }
    const std::vector<RobotSuffixIdentity>& suffixes() const { return suffixes_; }
    bool empty() const { return claims_.empty() && releases_.empty(); }

private:
    UnopenedReassignmentTransaction() = default;

    static bool in_range(int i, const std::vector<int>& v) {
        return i >= 0 && static_cast<std::size_t>(i) < v.size();
    }
    static const TaskSnapshot* find_task(const std::vector<TaskSnapshot>& tasks, int id) {
        for (const TaskSnapshot& t : tasks) {
            if (t.task_id() == id) return &t;
        }
        return nullptr;
    }
    static const RobotSuffixIdentity* find_suffix(const std::vector<RobotSuffixIdentity>& s,
                                                  int robot) {
        for (const RobotSuffixIdentity& x : s) {
            if (x.robot == robot) return &x;
        }
        return nullptr;
    }

    long long generation_ = 0;
    std::vector<ReassignRelease> releases_;
    std::vector<ReassignClaim> claims_;
    std::vector<ReassignTaskExpectation> expected_tasks_;
    std::vector<RobotSuffixIdentity> suffixes_;
};

}  // namespace atlas

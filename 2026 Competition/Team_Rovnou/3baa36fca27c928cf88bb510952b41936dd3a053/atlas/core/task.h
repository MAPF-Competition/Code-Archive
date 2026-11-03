#pragma once
// atlas::TaskSnapshot -- the immutable, framework-free value the scheduler reasons
// over (SCHEDULER.md 3.1; A0 slice node S1). It is a DEEP COPY of one revealed
// task: task id, the tick it was revealed, the robot it is currently assigned to
// (or -1), the index of the next ordered errand to visit, and the ordered errand
// cells. The integration adapter (I1) copies these fields out of the protected
// SharedEnvironment; core scheduler code NEVER stores a framework `Task*` or an
// iterator into `task_pool`, so a snapshot survives the next environment
// generation unchanged.
//
// A task is an ORDERED chain of errands. `next_errand_index` is the protected
// manager's `idx_next_loc`:
//   * 0                       -> unopened; the task may still be reassigned;
//   * 0 < i < errand_count    -> opened; the task is bound to its robot until done;
//   * i == errand_count       -> finished; every errand has been visited.
// `opened()` mirrors the 2026 lock rule (idx_next_loc > 0); it is the single
// predicate the ownership ledger keys locking on.
//
// It is immutable by interface: accessors only, no setters, private data written
// once at construction (the RobotState convention). Structural nonsense (an empty
// chain, a negative index, or an index past the chain) is a corrupt value and is
// rejected at construction; SEMANTIC inconsistency between tasks and the accepted
// schedule (duplicate/missing ownership) is the ownership ledger's job, not this
// value type's.
#include <stdexcept>
#include <utility>
#include <vector>

namespace atlas {

class TaskSnapshot {
public:
    // `assigned_robot` is -1 when the task is unassigned. `next_errand_index` is in
    // [0, ordered_locations.size()]: 0 unopened, size finished. Throws
    // std::invalid_argument on an empty chain or an index outside that range.
    TaskSnapshot(int task_id, int reveal_tick, int assigned_robot,
                 int next_errand_index, std::vector<int> ordered_locations)
        : task_id_(task_id),
          reveal_tick_(reveal_tick),
          assigned_robot_(assigned_robot),
          next_errand_index_(next_errand_index),
          ordered_locations_(std::move(ordered_locations)) {
        if (ordered_locations_.empty()) {
            throw std::invalid_argument(
                "TaskSnapshot: a task needs at least one errand location");
        }
        if (next_errand_index_ < 0 ||
            next_errand_index_ > static_cast<int>(ordered_locations_.size())) {
            throw std::invalid_argument(
                "TaskSnapshot: next_errand_index outside [0, errand_count]");
        }
    }

    int task_id() const { return task_id_; }
    int reveal_tick() const { return reveal_tick_; }
    int assigned_robot() const { return assigned_robot_; }
    int next_errand_index() const { return next_errand_index_; }
    const std::vector<int>& ordered_locations() const { return ordered_locations_; }
    int errand_count() const { return static_cast<int>(ordered_locations_.size()); }

    // The 2026 lock predicate: a task with idx_next_loc > 0 has opened and is bound
    // to its owning robot until completion.
    bool opened() const { return next_errand_index_ > 0; }

    // Every errand has been visited; the task is no longer schedulable.
    bool is_finished() const {
        return next_errand_index_ >= static_cast<int>(ordered_locations_.size());
    }

    // There is still a current errand to route toward.
    bool has_next_errand() const { return !is_finished(); }

    // The cell of the CURRENT ordered errand (ordered_locations[next_errand_index]).
    // The scheduler's first route leg targets THIS cell, never a later errand.
    // Precondition: has_next_errand(); throws otherwise.
    int next_errand_cell() const {
        if (is_finished()) {
            throw std::logic_error(
                "TaskSnapshot::next_errand_cell on a finished task");
        }
        return ordered_locations_[next_errand_index_];
    }

    bool operator==(const TaskSnapshot& o) const {
        return task_id_ == o.task_id_ && reveal_tick_ == o.reveal_tick_ &&
               assigned_robot_ == o.assigned_robot_ &&
               next_errand_index_ == o.next_errand_index_ &&
               ordered_locations_ == o.ordered_locations_;
    }
    bool operator!=(const TaskSnapshot& o) const { return !(*this == o); }

private:
    int task_id_;
    int reveal_tick_;
    int assigned_robot_;
    int next_errand_index_;
    std::vector<int> ordered_locations_;
};

}  // namespace atlas

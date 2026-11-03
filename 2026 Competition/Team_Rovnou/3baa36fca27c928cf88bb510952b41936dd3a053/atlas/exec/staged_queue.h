#pragma once
// atlas::StagedQueue -- the executor's immutable, per-robot staged spatial queue
// and the protected staged-prefix contract (EXECUTOR.md 2.2/2.3, A0 slice node
// E1). Framework-FREE: standard library plus atlas core headers only.
//
// The 2026 rules keep three "wait-capable" intents apart (see core/action.h): a
// planner route step (RouteAction), an executor queue entry (StagedEntry), and a
// per-tick command (TickCommand). The staged queue is a sequence of StagedEntry.
// Its ONE hard contract is the protected validator in src/Simulator.cpp
// (validate_staged_actions_prefix): after normalizing W/NA away, the returned
// staged sequence must be a PREFIX of normalize(old_staged) ++ normalize(new_plan).
// This header owns the framework-free mirror of that contract and the queue
// mechanics (build, observed-completion advance, mid-action front invariant).
//
// Scope note (vertical slice): PlanGeneration digest reconciliation and the order
// frontier (nodes I1/J1) are NOT built here. This module normalizes and stages an
// already-normalized spatial action sequence and nothing more.
//
// Why the definitions are header-inline rather than in staged_queue.cpp:
// the atlas framework-free unit suite compiles each test as a SINGLE translation
// unit and links no library object (atlas/Makefile `unit` rule is
// `$(CXX) $(UNIT_FLAGS) $< -o $@`; the `contract` rule adds only ../src/Grid.cpp).
// An out-of-line StagedQueue::build (etc.) in a separate .cpp would leave
// staged_queue_test / executor_core_contract_test with undefined symbols and break
// `make -C atlas unit`/`contract`. Defining them `inline` keeps them visible to
// those single-TU tests while remaining ODR-safe if the unit/contract rule is
// later taught to also link atlas/**/*.cpp (an inline definition may appear in
// every TU that includes this header). This mirrors map/oriented_topology.h; see
// staged_queue.cpp and the E1 open-risk note for the durable Makefile-side fix.
#include <cassert>
#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

#include "../core/action.h"
#include "../core/robot_state.h"

namespace atlas {

// normalize: strip the temporal W/NA entries to the pure spatial motion sequence.
// This is the byte-mirror of src/Simulator.cpp normalize_plan_actions, which
// keeps exactly the actions that are neither W nor NA. Neither StagedEntry nor
// RouteAction can carry NA, so "keep is_motion()" is the same predicate here.
inline std::vector<Act> normalize(const std::vector<StagedEntry>& queue) {
    std::vector<Act> out;
    out.reserve(queue.size());
    for (const StagedEntry& e : queue) {
        if (e.is_motion()) out.push_back(e.action());
    }
    return out;
}

inline std::vector<Act> normalize(const std::vector<RouteAction>& plan) {
    std::vector<Act> out;
    out.reserve(plan.size());
    for (const RouteAction& r : plan) {
        if (r.is_motion()) out.push_back(r.action());
    }
    return out;
}

// The protected validator's per-robot predicate (src/Simulator.cpp
// validate_staged_actions_prefix), mirrored exactly: normalize(candidate) must be
// a PREFIX of normalize(old_residual) ++ normalize(new_plan). It rejects a
// candidate that is longer than the combined expected sequence, that skips a
// residual motion to stage a newer one, or that reorders the residual.
inline bool is_normalized_prefix(const std::vector<StagedEntry>& old_residual,
                                 const std::vector<RouteAction>& new_plan,
                                 const std::vector<StagedEntry>& candidate) {
    // expected = normalize(old_residual) ++ normalize(new_plan); actual must be a
    // prefix of it. This mirrors validate_staged_actions_prefix for one robot.
    std::vector<Act> expected = normalize(old_residual);
    const std::vector<Act> tail = normalize(new_plan);
    expected.insert(expected.end(), tail.begin(), tail.end());

    const std::vector<Act> actual = normalize(candidate);
    if (actual.size() > expected.size()) return false;
    for (std::size_t i = 0; i < actual.size(); ++i) {
        if (actual[i] != expected[i]) return false;
    }
    return true;
}

// An immutable-per-update per-robot queue of StagedEntry. Every mutation returns a
// NEW queue; there are no setters. It publishes only const views.
class StagedQueue {
public:
    StagedQueue() = default;  // an empty queue
    explicit StagedQueue(std::vector<StagedEntry> entries);

    // Build the residual+new queue: the longest legal prefix of
    // normalize(old_residual) ++ normalize(new_plan). The residual entries are
    // preserved IN ORDER (a residual motion is never skipped to stage a newer
    // spatial action), new-plan motions are appended, and planner W hints are
    // dropped (they are order metadata, not spatial edges). `coverage_cap` bounds
    // the number of staged MOTIONS -- reaching it truncates the tail; a value <= 0
    // means unbounded. The result is asserted to satisfy is_normalized_prefix, the
    // same predicate the protected simulator enforces.
    static StagedQueue build(const std::vector<StagedEntry>& old_residual,
                             const std::vector<RouteAction>& new_plan,
                             int coverage_cap);

    bool empty() const { return entries_.empty(); }
    std::size_t size() const { return entries_.size(); }
    const std::vector<StagedEntry>& entries() const { return entries_; }
    // Precondition: !empty(). Throws std::out_of_range otherwise.
    const StagedEntry& front() const;

    // The pure spatial sequence of this queue (W entries stripped).
    std::vector<Act> normalized() const { return normalize(entries_); }

    // Advance the front IFF the observation shows the front action completed,
    // mirroring src/Simulator.cpp move() queue consumption exactly:
    //   * a staged W is consumed by exactly one actual wait tick (actual == W);
    //   * a motion is consumed only when the observed location OR orientation
    //     changed between before and after.
    // A forward that merely BEGAN (counter 0 -> 1, same cell) does NOT advance,
    // and neither does issuing GO by itself. Returns a NEW immutable queue.
    StagedQueue advance_on_completion(int before_cell, int before_orientation,
                                      int after_cell, int after_orientation,
                                      Act actual_action) const;

    // Mid-action invariant (EXECUTOR.md 5.2 step 2): a committed robot's queue
    // front must equal its committed current_action. Returns true when the robot
    // is not committed, or the front is a motion whose action equals the committed
    // action. A committed robot with an empty queue or a mismatched front is false.
    bool front_matches_commit(const RobotState& state) const;

private:
    std::vector<StagedEntry> entries_;
};

// ---- definitions (inline; see the file header for why they live here) --------

inline StagedQueue::StagedQueue(std::vector<StagedEntry> entries)
    : entries_(std::move(entries)) {}

inline const StagedEntry& StagedQueue::front() const {
    if (entries_.empty()) {
        throw std::out_of_range("StagedQueue::front on an empty queue");
    }
    return entries_.front();
}

inline StagedQueue StagedQueue::build(
    const std::vector<StagedEntry>& old_residual,
    const std::vector<RouteAction>& new_plan, int coverage_cap) {
    std::vector<StagedEntry> out;
    out.reserve(old_residual.size() + new_plan.size());

    const bool bounded = coverage_cap > 0;
    int motions = 0;
    bool cap_hit = false;

    // Preserve the residual queue in order. A residual MOTION is never skipped to
    // stage a newer spatial action, so the residual is copied verbatim (staged W
    // entries included) until the coverage cap is reached on a motion.
    for (const StagedEntry& e : old_residual) {
        if (e.is_motion()) {
            if (bounded && motions >= coverage_cap) {
                cap_hit = true;
                break;  // tail trim: stop before staging a motion past the cap
            }
            out.push_back(e);
            ++motions;
        } else {
            out.push_back(e);  // a staged W does not count toward spatial coverage
        }
    }

    // Append the new plan's motions. Planner W hints are dropped: they are order
    // metadata, not spatial route edges (EXECUTOR.md 2.2).
    if (!cap_hit) {
        for (const RouteAction& r : new_plan) {
            if (!r.is_motion()) continue;
            if (bounded && motions >= coverage_cap) break;
            out.push_back(StagedEntry::motion(r.action()));
            ++motions;
        }
    }

    StagedQueue q(std::move(out));
    // Self-check: the constructed queue passes the SAME prefix predicate the
    // protected src/Simulator.cpp validate_staged_actions_prefix enforces.
    assert(is_normalized_prefix(old_residual, new_plan, q.entries_) &&
           "StagedQueue::build must return a normalized prefix of old ++ new");
    return q;
}

inline StagedQueue StagedQueue::advance_on_completion(
    int before_cell, int before_orientation, int after_cell,
    int after_orientation, Act actual_action) const {
    if (entries_.empty()) return *this;

    const StagedEntry& f = entries_.front();
    bool consume = false;
    if (f.is_wait()) {
        // A staged W is consumed by exactly one actual wait tick.
        consume = (actual_action == Act::W);
    } else {
        // A motion is consumed only when the observed location or orientation
        // changed (action completed). A forward that merely began does not.
        consume = (before_cell != after_cell) ||
                  (before_orientation != after_orientation);
    }
    if (!consume) return *this;

    return StagedQueue(
        std::vector<StagedEntry>(entries_.begin() + 1, entries_.end()));
}

inline bool StagedQueue::front_matches_commit(const RobotState& state) const {
    if (!state.is_committed()) return true;  // nothing to match at a boundary
    if (entries_.empty()) return false;      // a committed robot must have a front
    const StagedEntry& f = entries_.front();
    return f.is_motion() && f.action() == state.current_action();
}

}  // namespace atlas

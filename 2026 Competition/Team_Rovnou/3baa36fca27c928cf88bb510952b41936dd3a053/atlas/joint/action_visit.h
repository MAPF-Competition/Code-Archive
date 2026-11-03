#pragma once
// atlas::ActionVisit -- the stable identity of ONE adopted spatial action
// (PLANNER_JOINT_SEARCH 2.1; A0_VERTICAL_SLICE 7.1; IMPLEMENTATION_PLAN 8). The
// two conservation ledgers key every spatial visit by the triple
// `(generation, robot, route_action_index)`, so this header owns that triple as a
// compact, immutable value type with a deterministic total order.
//
// Why a value type and not a bare struct-of-ints scattered at every call site:
// the ledgers compare cohorts across module boundaries (route -> candidate ->
// adopted -> staged -> completed). A single definition of the visit id means a
// route visit and the executor's view of "that same visit" cannot silently drift
// in field order or width. It is framework-FREE: <cstddef>/<cstdint> only.
//
// The three components are:
//   * generation           the planner generation that adopted the action; it
//                          separates two visits of the same robot/index across
//                          replans, so a stale generation's visit never aliases a
//                          new one.
//   * robot                the fleet-position id the resolver orders by.
//   * route_action_index   0-based position of the action inside the robot's
//                          route suffix. The A3 one-action slice always uses 0
//                          (one adopted action per robot); A5+ uses 0..k-1.
//
// Immutable after construction: accessors only, data written once (the RobotState
// convention). Ordering is lexicographic on (generation, robot, index) so a set
// of visits has a single deterministic iteration order for byte-stable telemetry.
#include <cstddef>  // std::size_t (the hash functor return type)
#include <cstdint>

namespace atlas {

class ActionVisit {
public:
    ActionVisit(long long generation, int robot, int route_action_index)
        : generation_(generation),
          robot_(robot),
          route_action_index_(route_action_index) {}

    long long generation() const { return generation_; }
    int robot() const { return robot_; }
    int route_action_index() const { return route_action_index_; }

    bool operator==(const ActionVisit& o) const {
        return generation_ == o.generation_ && robot_ == o.robot_ &&
               route_action_index_ == o.route_action_index_;
    }
    bool operator!=(const ActionVisit& o) const { return !(*this == o); }

    // Lexicographic (generation, robot, route_action_index): a strict total order,
    // so a container of visits iterates in one deterministic order regardless of
    // insertion order. This is what keeps serialized ledger output byte-stable.
    bool operator<(const ActionVisit& o) const {
        if (generation_ != o.generation_) return generation_ < o.generation_;
        if (robot_ != o.robot_) return robot_ < o.robot_;
        return route_action_index_ < o.route_action_index_;
    }

private:
    long long generation_;
    int robot_;
    int route_action_index_;
};

// A stable hash so ActionVisit can key an unordered_map/set in the ledgers. Mixing
// with a 64-bit odd constant keeps distinct triples well separated; it is a
// convenience for hashed containers, not a cryptographic digest.
struct ActionVisitHash {
    std::size_t operator()(const ActionVisit& v) const {
        std::uint64_t h = static_cast<std::uint64_t>(v.generation());
        h = h * 1099511628211ull + static_cast<std::uint64_t>(v.robot());
        h = h * 1099511628211ull +
            static_cast<std::uint64_t>(v.route_action_index());
        return static_cast<std::size_t>(h);
    }
};

}  // namespace atlas

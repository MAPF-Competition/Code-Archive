#pragma once
// atlas::RouteCache -- a persistent single-agent route cache (defect D2 recovery;
// A4_A5_CORRECTNESS_RECOVERY §4.6 "Bounded route supply"). It exists because the
// scheduler used to EXACT-ROUTE every free-robot * available-task pair on every
// call, with no persistent memory and no explicit invalidation, so identical
// queries were recomputed from scratch tick after tick. This cache gives the
// scheduler a bounded, deterministic route supply: compute a route once, reuse it
// until it is EXPLICITLY invalidated.
//
// KEY -- a RouteKey is the identity of one oriented single-agent query against a
// FIXED topology. It is the robot's full route-relevant state plus the goal cell:
//   * (start_cell, start_orientation)  the oriented boundary the query departs from;
//   * (committed_action, committed_residual)  the mid-action commitment, if any --
//     a committed robot's route embeds a FrozenPrefix (its committed head and the
//     remaining ticks), so it is a DIFFERENT answer from a boundary robot at the same
//     cell/orientation. Omitting the commitment would let a mid-action robot reuse a
//     boundary route (a wrong suffix and a wrong frozen head) -- the R2 "safe key"
//     requirement. A boundary robot uses kNoCommit / residual 0;
//   * goal_cell  the errand target the suffix arrives at.
// Two queries agreeing on all five fields have the same answer against a fixed
// topology and share one slot; a query differing in any field is a distinct slot.
// committed_action/committed_residual carry DEFAULTS (boundary), so an existing
// three-field aggregate `RouteKey{cell, ori, goal}` is a valid boundary key.
//
// VALUE -- a full atlas::Route (route/route.h). A Route stores its ACTION suffix,
// never a pointer into a distance table, so a cached Route survives unchanged even
// if the underlying search structures are rebuilt (route.h, PLANNER_FOUNDATION
// 5.3). The cache stores routes verbatim; it does NOT validate or recompute them.
//
// OWNERSHIP -- the cache is a plain in-process value type. It does NOT own the
// map, the topology, or the search; those are passed to the CALLER, which supplies
// a computed Route on a miss (see get_or_compute). The cache only remembers.
//
// EXPLICIT INVALIDATION -- there is NO time-based or capacity-based eviction in the
// tested logic, because that would make the hit/miss stream non-deterministic. The
// only way an entry leaves the cache is an explicit invalidate() / invalidate_goal()
// / invalidate_all() call. The invalidation counter records the number of cached
// routes actually dropped, so telemetry sees exactly how much supply was discarded.
//
// DETERMINISM -- for a fixed query/invalidation sequence the hit, miss, and
// invalidation counts and every returned route cost are identical across runs.
// Internal bucket/iteration ORDER of the unordered_map is deliberately NOT part of
// the contract and is never exposed: only counts and per-key values are.
//
// COUNTERS reuse telemetry::Counter64 (telemetry/counters.h): a monotone, up-only,
// overflow-guarded accumulator. Making the counters that type means "a route-cache
// counter can only ever count up" is enforced by the counting primitive, not by a
// comment (MEMORY: a type you merely declare enforces nothing -- so the counting
// discipline is delegated to the type that already owns it).
//
// Framework-free: C++ standard library and atlas/ headers only. The non-template
// method bodies live in route_cache.cpp (IMPLEMENTATION_PLAN 3.2); the compute-
// through template must be visible to every translation unit, so it stays inline.
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <utility>

#include "core/action.h"        // Act, to_int (committed-action encoding)
#include "core/robot_state.h"   // RobotState (from_state factory)
#include "route/route.h"
#include "telemetry/counters.h"  // telemetry::Counter64 (framework-free)

namespace atlas {

// The immutable cache key: a robot's oriented boundary + mid-action commitment plus
// the goal cell. A value type with equality; it is never mutated after construction.
struct RouteKey {
    // The committed-action sentinel for a robot at an action boundary (no commitment).
    // -1 is disjoint from every Act code (0..4), so a boundary key can never collide
    // with a committed one.
    static constexpr int kNoCommit = -1;

    int start_cell;
    int start_orientation;
    int goal_cell;
    int committed_action = kNoCommit;    // Act code of a mid-action commitment, or kNoCommit
    int committed_residual = 0;          // committed ticks still remaining (0 at a boundary)

    // A boundary robot's key (no committed action).
    static RouteKey boundary(int cell, int orientation, int goal) {
        return RouteKey{cell, orientation, goal, kNoCommit, 0};
    }
    // The full route-identity key for a robot state routing to `goal`. A committed
    // robot contributes its committed action code and the remaining residual ticks;
    // a boundary robot degenerates to boundary().
    static RouteKey from_state(const RobotState& r, int goal) {
        if (r.is_committed()) {
            return RouteKey{r.cell(), r.orientation(), goal,
                            to_int(r.current_action()),
                            r.counter_max() - r.counter_count()};
        }
        return boundary(r.cell(), r.orientation(), goal);
    }

    friend bool operator==(const RouteKey& a, const RouteKey& b) {
        return a.start_cell == b.start_cell &&
               a.start_orientation == b.start_orientation &&
               a.goal_cell == b.goal_cell &&
               a.committed_action == b.committed_action &&
               a.committed_residual == b.committed_residual;
    }
    friend bool operator!=(const RouteKey& a, const RouteKey& b) {
        return !(a == b);
    }
};

// A fixed FNV-1a mix over every key field. It depends only on the field values,
// never on insertion order, so bucketing is reproducible across runs.
struct RouteKeyHash {
    std::size_t operator()(const RouteKey& k) const noexcept {
        std::uint64_t h = 1469598103934665603ULL;  // FNV-1a offset basis
        auto mix = [&h](std::uint64_t v) {
            h ^= v;
            h *= 1099511628211ULL;  // FNV-1a prime
        };
        mix(static_cast<std::uint32_t>(k.start_cell));
        mix(static_cast<std::uint32_t>(k.start_orientation));
        mix(static_cast<std::uint32_t>(k.goal_cell));
        mix(static_cast<std::uint32_t>(k.committed_action));
        mix(static_cast<std::uint32_t>(k.committed_residual));
        return static_cast<std::size_t>(h);
    }
};

class RouteCache {
public:
    RouteCache() = default;

    // ---- counted lookup -----------------------------------------------------
    // Return the cached route for `key`, or nullptr if absent. A present key bumps
    // the HIT counter; an absent key bumps the MISS counter. The pointer is valid
    // until the next mutating call (insert / invalidate*); read it before mutating.
    const Route* find(const RouteKey& key);

    // Store (or overwrite) the route for `key`. Does NOT bump hit/miss: storing a
    // freshly computed route is the caller's response to a miss, not a lookup.
    void insert(const RouteKey& key, Route route);

    // Compute-through convenience: return the cached route on a HIT; on a MISS run
    // `compute()` (which must return a Route) EXACTLY ONCE, store it, and return it.
    // compute-call count therefore equals the miss count, which equals the number
    // of true recomputations. The returned reference is valid until the next
    // mutating call. Template so it can accept any callable without type erasure;
    // inline so it is visible in every single-TU unit test.
    template <class ComputeFn>
    const Route& get_or_compute(const RouteKey& key, ComputeFn&& compute) {
        if (const Route* hit = find(key)) {  // find() bumped the hit counter
            return *hit;
        }
        // find() already bumped the miss counter; compute and store exactly once.
        insert(key, std::forward<ComputeFn>(compute)());
        const Route* stored = peek(key);  // fresh pointer after a possible rehash
        return *stored;
    }

    // ---- explicit invalidation (bumps the invalidation counter by entries removed)
    // Remove one key. Returns true iff it was present; only a real removal counts.
    bool invalidate(const RouteKey& key);
    // Remove every entry whose goal cell equals `goal_cell`. Returns the count
    // removed. Cheap: a single linear pass over the entries.
    std::size_t invalidate_goal(int goal_cell);
    // Remove every entry. Returns the count removed.
    std::size_t invalidate_all();

    // ---- inspection (NO counter side effects) -------------------------------
    bool contains(const RouteKey& key) const;
    // Look up without touching the hit/miss counters (for telemetry / tests).
    const Route* peek(const RouteKey& key) const;
    std::size_t size() const;
    bool empty() const;

    // ---- telemetry counters (exact, monotone, up-only) ----------------------
    long long hit_count() const;
    long long miss_count() const;
    long long invalidation_count() const;

private:
    std::unordered_map<RouteKey, Route, RouteKeyHash> entries_;
    telemetry::Counter64 hits_;
    telemetry::Counter64 misses_;
    telemetry::Counter64 invalidations_;
};

}  // namespace atlas

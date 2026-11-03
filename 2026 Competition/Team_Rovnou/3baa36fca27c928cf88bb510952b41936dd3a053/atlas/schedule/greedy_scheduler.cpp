// atlas::GreedyScheduler -- the A4 minimal legal greedy scheduler (SCHEDULER.md
// 5). Framework-free: standard library plus atlas headers only.
#include "schedule/greedy_scheduler.h"

#include <algorithm>
#include <climits>
#include <cstdlib>
#include <exception>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "core/action.h"
#include "core/orientation.h"
#include "route/route.h"
#include "route/route_cells.h"
#include "route/route_prefix.h"
#include "route/route_request.h"

namespace atlas {

GreedyScheduler::GreedyScheduler(const OrientedTopology& topology,
                                 SchedulerParams params)
    : topology_(topology), planner_(topology), params_(params) {}

long long GreedyScheduler::manhattan(int cell_a, int cell_b) const {
    const int cols = topology_.cols();
    if (cols <= 0) return 0;
    const long long dr = std::abs(cell_a / cols - cell_b / cols);
    const long long dc = std::abs(cell_a % cols - cell_b % cols);
    return dr + dc;
}

const Route* GreedyScheduler::cached_route(const RobotState& robot, int errand_cell,
                                           const Deadline* deadline,
                                           const OrientedAStar::RoutePrice* price) const {
    const int cells = topology_.rows() * topology_.cols();
    // Guard every OrientedAStar precondition so a corrupt candidate becomes
    // "unreachable" (nullptr, and is skipped) rather than an exception: an
    // out-of-range or walled target, an off-map/walled start, a bad orientation, or a
    // committed non-motion action all mean "no legal first leg here".
    if (errand_cell < 0 || errand_cell >= cells || !topology_.is_free(errand_cell)) {
        return nullptr;
    }
    if (robot.cell() < 0 || robot.cell() >= cells || !topology_.is_free(robot.cell())) {
        return nullptr;
    }
    if (!is_orientation(robot.orientation())) return nullptr;
    if (robot.is_committed() && !is_motion(robot.current_action())) return nullptr;
    // Fast reachability filter: a target in another connected component has no route.
    if (topology_.component_of_cell(robot.cell()) !=
        topology_.component_of_cell(errand_cell)) {
        return nullptr;
    }

    // Persistent route supply (recovery §4.6): serve a cached route on a HIT; on a
    // MISS (find() already bumped the miss counter) run exactly one oriented search
    // and cache it only when it Found/AlreadyAtGoal a route. A Deadline/Unreachable
    // outcome is transient and is NOT cached (caching it would poison later cycles).
    // A PRICED ROUTE IS NOT CACHEABLE BY POSE. Its answer depends on the price EPOCH too, so a hit
    // on (robot pose, errand) would serve a route computed against traffic that has since moved --
    // and a route that thinks the jam is still where it was is worse than no route at all. So a
    // priced search skips the cache in BOTH directions: it neither reads nor writes it, which also
    // keeps the unpriced cache uncontaminated for the arms that use it.
    const bool priced = price != nullptr && price->lambda > 0 &&
                        (price->snapshot != nullptr || price->live != nullptr);
    // A LANE-priced route is a SECOND FLAVOR under the same lane-agnostic pose key, so it must
    // NOT share the plain cache: the RouteKey does not record whether lanes were applied, so a
    // plain hit would serve a lane-blind route to a lane-aware caller (and vice versa). Lanes are
    // static, but that only rules out temporal staleness -- the failure here is flavor-mixing
    // across call sites. So a lane route, like a congestion-priced one, skips the cache in BOTH
    // directions and lives in priced_scratch_; the plain cache stays uniformly lane-free.
    const bool has_lane = price != nullptr && price->lanes != nullptr && price->lane_penalty > 0;
    const bool skip_cache = priced || has_lane;
    const RouteKey key = RouteKey::from_state(robot, errand_cell);
    if (!skip_cache) {
        if (const Route* hit = route_cache_.find(key)) {
            return hit;
        }
    }
    try {
        const RouteRequest request(robot, errand_cell);
        const RouteResult result = planner_.find_route(request, params_.max_expansions, deadline,
                                                       nullptr, skip_cache ? price : nullptr);
        astar_expansions_ += result.stats.expansions;
        route_lane_charged_ += result.stats.lane_charged;
        if ((result.status == RouteStatus::Found ||
             result.status == RouteStatus::AlreadyAtGoal) &&
            result.route.has_value()) {
            if (skip_cache) {
                priced_scratch_ = *result.route;   // owned here; never enters the pose-keyed cache
                return &*priced_scratch_;
            }
            route_cache_.insert(key, *result.route);
            return route_cache_.peek(key);  // stable pointer after a possible rehash
        }
        return nullptr;  // Unreachable or Deadline -- not cached
    } catch (const std::exception&) {
        return nullptr;
    }
}

LegEstimate GreedyScheduler::first_leg_cost(const RobotState& robot,
                                            int errand_cell,
                                            const Deadline* deadline) const {
    if (cheap_candidate_price_) {
        // A LOOKUP, NOT A SEARCH. This is called once per candidate pair, and there are
        // thousands of them: on iron the A* version got through 91 robots of 2000 before
        // the deadline cut it, leaving 86% of the fleet with no task at all.
        //
        // The exact field when we have one, Manhattan when we do not -- which is precisely
        // the reference planner's get_h, including its large-map switch. It is a LOWER BOUND
        // on the true cost, so a candidate is never priced ABOVE what it will really take;
        // for a greedy nearest-first assignment that is the property that matters.
        long long cells = -1;
        if (distance_oracle_ != nullptr && distance_oracle_->exact()) {
            const int d = distance_oracle_->distance(errand_cell, robot.cell());
            if (d >= GoalDistance::kUnreachable) return LegEstimate{false, 0};
            if (d != GoalDistance::kUnknown) cells = d;
        }
        if (cells < 0) cells = manhattan(robot.cell(), errand_cell);
        return LegEstimate{true, cells * static_cast<long long>(robot.counter_max())};
    }
    const Route* r = cached_route(robot, errand_cell, deadline);
    if (r == nullptr) return LegEstimate{false, 0};
    return LegEstimate{true, r->action_tick_cost()};
}

std::optional<Act> GreedyScheduler::first_leg_head(const RobotState& robot,
                                                   int errand_cell,
                                                   const Deadline* deadline) const {
    const Route* r = cached_route(robot, errand_cell, deadline);
    if (r == nullptr || r->actions().empty()) return std::nullopt;
    return r->actions().front().action();
}

std::vector<Act> GreedyScheduler::first_leg_prefix(const RobotState& robot,
                                                   int errand_cell, int max_actions,
                                                   const Deadline* deadline) const {
    const Route* r = cached_route(robot, errand_cell, deadline);
    if (r == nullptr) return {};  // unreachable / at-goal / deadline: no fabricated W
    return route_prefix_motions(*r, max_actions);
}

std::vector<int> GreedyScheduler::first_leg_cells(const RobotState& robot,
                                                  int errand_cell,
                                                  const Deadline* deadline,
                                                  const OrientedAStar::RoutePrice* price) const {
    const Route* r = cached_route(robot, errand_cell, deadline, price);
    if (r == nullptr) return {};
    return route_cells(*r, topology_.rows(), topology_.cols());
}

std::vector<Act> GreedyScheduler::first_leg_prefix_avoiding(
    const RobotState& robot, int errand_cell, int avoid_cell, int max_actions,
    const Deadline* deadline) const {
    const int cells = topology_.rows() * topology_.cols();
    // The SAME reachability guards as cached_route: a corrupt candidate is "no route
    // here" (empty), never an exception.
    if (errand_cell < 0 || errand_cell >= cells || !topology_.is_free(errand_cell)) {
        return {};
    }
    if (robot.cell() < 0 || robot.cell() >= cells || !topology_.is_free(robot.cell())) {
        return {};
    }
    if (!is_orientation(robot.orientation())) return {};
    if (robot.is_committed() && !is_motion(robot.current_action())) return {};
    if (topology_.component_of_cell(robot.cell()) !=
        topology_.component_of_cell(errand_cell)) {
        return {};
    }

    // Drop the stale (blocked) cached route so it is never re-served for this robot
    // (recovery §4.8 D5: "invalidate the RouteCache entry for the rerouted robot").
    // invalidate() bumps the invalidation counter iff a route was actually present.
    route_cache_.invalidate(RouteKey::from_state(robot, errand_cell));

    // A FRESH, UNCACHED oriented search that avoids the blocked cell. It is not cached:
    // the avoided cell reflects transient occupancy, so caching the detour would poison
    // later cycles once the jam clears.
    std::vector<int> avoid;
    if (avoid_cell >= 0 && avoid_cell < cells) avoid.push_back(avoid_cell);
    try {
        const RouteRequest request(robot, errand_cell);
        const RouteResult result = planner_.find_route(
            request, params_.max_expansions, deadline, avoid.empty() ? nullptr : &avoid);
        astar_expansions_ += result.stats.expansions;
        if ((result.status == RouteStatus::Found ||
             result.status == RouteStatus::AlreadyAtGoal) &&
            result.route.has_value()) {
            return route_prefix_motions(*result.route, max_actions);
        }
        return {};  // Unreachable while avoiding / Deadline -- best-effort, the robot waits
    } catch (const std::exception&) {
        return {};
    }
}

LegEstimate GreedyScheduler::chain_eta(const RobotState& robot,
                                       const TaskSnapshot& task,
                                       const Deadline* deadline) const {
    if (!task.has_next_errand()) return LegEstimate{false, 0};
    const LegEstimate first =
        first_leg_cost(robot, task.next_errand_cell(), deadline);
    if (!first.reachable) return LegEstimate{false, 0};

    // Remaining ordered legs as Manhattan * d lower bounds, in errand order.
    const int d = robot.counter_max();
    long long total = first.cost;
    const std::vector<int>& locs = task.ordered_locations();
    for (int i = task.next_errand_index();
         i + 1 < static_cast<int>(locs.size()); ++i) {
        total += manhattan(locs[i], locs[i + 1]) * static_cast<long long>(d);
    }
    return LegEstimate{true, total};
}

bool GreedyScheduler::validate_schedule(const std::vector<int>& assignment,
                                        const std::vector<TaskSnapshot>& tasks,
                                        const OwnershipLedger& ledger) const {
    const int n = ledger.robot_count();
    if (static_cast<int>(assignment.size()) != n) return false;  // one entry / robot

    std::unordered_map<int, int> id_to_index;
    id_to_index.reserve(tasks.size() * 2 + 1);
    for (int i = 0; i < static_cast<int>(tasks.size()); ++i) {
        id_to_index[tasks[i].task_id()] = i;
    }

    // Each non -1 entry: a revealed, unfinished task, appearing at most once.
    std::unordered_set<int> seen;
    seen.reserve(assignment.size() * 2 + 1);
    for (int r = 0; r < n; ++r) {
        const int a = assignment[r];
        if (a == -1) continue;
        const auto it = id_to_index.find(a);
        if (it == id_to_index.end()) return false;         // missing task
        if (tasks[it->second].is_finished()) return false;  // finished task
        if (!seen.insert(a).second) return false;           // duplicate task
    }

    // Every Locked opened task stays with its owner and nobody else. Because ids are
    // unique above, requiring assignment[owner] == task id also proves no other
    // robot holds it.
    const std::vector<TaskStatus>& status = ledger.task_status();
    const std::vector<int>& owner = ledger.locked_owner();
    for (int i = 0; i < static_cast<int>(tasks.size()); ++i) {
        if (status[i] != TaskStatus::Locked) continue;
        const int own = owner[i];
        if (own < 0 || own >= n) return false;
        if (assignment[own] != tasks[i].task_id()) return false;  // moved/dropped
    }
    return true;
}

std::vector<int> GreedyScheduler::assign(
    const std::vector<RobotState>& robots,
    const std::vector<int>& current_assignment,
    const std::vector<TaskSnapshot>& tasks) const {
    return assign(robots, current_assignment, tasks, Deadline::unlimited());
}

std::vector<int> GreedyScheduler::assign(
    const std::vector<RobotState>& robots,
    const std::vector<int>& current_assignment,
    const std::vector<TaskSnapshot>& tasks, const Deadline& deadline) const {
    const int n = static_cast<int>(robots.size());
    const OwnershipLedger ledger =
        OwnershipLedger::reconstruct(n, current_assignment, tasks);

    // 1. preserve every locked opened assignment.
    std::vector<int> result(n, -1);
    const std::vector<int>& locked = ledger.robot_locked_task();
    for (int r = 0; r < n; ++r) {
        if (locked[r] != -1) result[r] = locked[r];
    }

    // An inconsistent snapshot yields the conservative locks-only schedule.
    if (ledger.consistent()) {
        // 2. THE CANDIDATE SET. The default arm optimises over every unlocked robot and every
        // unlocked task -- both strictly WIDER than what SchedulePatch can publish, which is why
        // a 3000-tick maze run dropped 93% of its free robot-windows at the build boundary with
        // no dead end, no inconsistent observation, and no rejection from the protected
        // validator. The fill-only arm is handed the publisher's own two sets instead, which
        // makes those drops structurally impossible and leaves every tentative owner alone.
        const std::vector<int>& available = params_.fill_only
                                                ? ledger.publishable_task_indices()
                                                : ledger.available_task_indices();
        const std::vector<int>& free = params_.fill_only
                                           ? ledger.unassigned_free_robots()
                                           : ledger.free_robots();
        const int fc = static_cast<int>(free.size());
        std::vector<char> claimed(tasks.size(), 0);

        if (fc > 0) {
            // 3. rotating stable order over the free robots (deterministic offset).
            int start = fc > 0 ? params_.rotation_offset % fc : 0;
            if (start < 0) start += fc;
            const int cap =
                params_.candidate_cap > 0 ? params_.candidate_cap : INT_MAX;

            for (int step = 0; step < fc; ++step) {
                // (a) ALLOCATION boundary (recovery §4.5): stop before building the
                // next free robot's candidate vector once the deadline expires. Locks
                // and already-assigned free robots are kept; the vector stays legal.
                if (deadline.expired()) break;
                const int r = free[(start + step) % fc];
                const RobotState& rs = robots[r];
                const long long d = rs.counter_max();
                const int rcomp = topology_.component_of_cell(rs.cell());

                // COMPONENT-AWARE candidate set (recovery §4.6 / finding 5): a task
                // whose current errand is in ANOTHER connected component has no
                // oriented route, so it must not consume the bounded candidate budget.
                // Filtering here (rather than discovering unreachability only after an
                // exact route) is what stops a nearer-by-Manhattan but walled-off task
                // from crowding out a reachable one under a tight cap.
                std::vector<std::pair<long long, int>> cand;
                cand.reserve(available.size());
                // R2 (owner 2nd review finding 3): the scan over ALL available
                // tasks is itself deadline-bounded -- poll every 1024 candidates so
                // a huge task pool (iron: tens of thousands) cannot run past the
                // deadline building a vector the selection guard would discard.
                // A cut robot fail-closes to -1; the vector stays legal.
                bool scan_cut = false;
                for (const int ti : available) {
                    ++candidates_scanned_;
                    if ((candidates_scanned_ & 0x3FFll) == 0 && deadline.expired()) {
                        scan_cut = true;
                        break;
                    }
                    if (claimed[ti]) continue;
                    const TaskSnapshot& q = tasks[ti];
                    if (!q.has_next_errand()) continue;
                    const int ecell = q.next_errand_cell();
                    if (rcomp < 0 || topology_.component_of_cell(ecell) != rcomp) {
                        continue;
                    }
                    const long long lb = manhattan(rs.cell(), ecell) * d;
                    cand.emplace_back(lb, ti);
                }
                if (scan_cut) break;  // deadline hit mid-scan: stop assigning entirely

                // BOUNDED top-K by the oriented lower bound, task id breaking ties into
                // a strict total order. std::nth_element partitions the K nearest
                // WITHOUT a full sort of every task (the D2 fix: the previous
                // std::sort over ALL available tasks per free robot was unbounded at
                // scale); only those K are ordered, for a deterministic route sequence.
                const auto cmp = [&](const std::pair<long long, int>& x,
                                     const std::pair<long long, int>& y) {
                    if (x.first != y.first) return x.first < y.first;
                    return tasks[x.second].task_id() < tasks[y.second].task_id();
                };
                const int total = static_cast<int>(cand.size());
                const int k = (cap >= total) ? total : cap;
                if (k < total) {
                    std::nth_element(cand.begin(), cand.begin() + k, cand.end(), cmp);
                    cand.resize(static_cast<std::size_t>(k));
                }
                std::sort(cand.begin(), cand.end(), cmp);  // bounded: <= K elements

                // (b) SELECTION boundary: exact-route the bounded candidate set and
                // claim the lowest completion estimate that is reachable (tie-broken by
                // task id). Poll the deadline before each exact route so the search
                // loop is interruptible, never busy work after the deadline.
                long long best_eta = LLONG_MAX;
                long long best_tid = LLONG_MAX;
                int best_ti = -1;
                for (const std::pair<long long, int>& c : cand) {
                    if (deadline.expired()) break;
                    ++candidates_evaluated_;
                    const LegEstimate e = chain_eta(rs, tasks[c.second], &deadline);
                    if (!e.reachable) continue;
                    const long long tid = tasks[c.second].task_id();
                    if (e.cost < best_eta ||
                        (e.cost == best_eta && tid < best_tid)) {
                        best_eta = e.cost;
                        best_tid = tid;
                        best_ti = c.second;
                    }
                }
                if (best_ti != -1) {
                    claimed[best_ti] = 1;
                    result[r] = tasks[best_ti].task_id();
                }
            }
        }
    }

    // 6. validate before returning. Atlas checks legality itself; it never relies on
    // the protected manager to repair an invalid vector (SCHEDULER.md 2).
    if (validate_schedule(result, tasks, ledger)) {
        return result;
    }

    // Self-check failed (a defensive path that must never trigger on the greedy
    // output). Fall back to the conservative locks-only schedule: preserve every
    // provable opened assignment and -1 elsewhere (SCHEDULER.md 3.2). Re-validate
    // it, because a corrupt ledger's locks can themselves be unsatisfiable.
    std::vector<int> safe(n, -1);
    for (int r = 0; r < n; ++r) {
        if (locked[r] != -1) safe[r] = locked[r];
    }
    if (validate_schedule(safe, tasks, ledger)) {
        return safe;
    }

    // Even the locks-only schedule fails the self-check: the ledger's provable locks
    // are mutually unsatisfiable (reachable only on corrupt input -- e.g. a duplicate
    // task id in the pool; ids are unique keys in a real SharedEnvironment). The
    // terminal conservative choice is the all- -1 no-assignment vector: it invents no
    // assignment and can never carry a duplicate task id.
    return std::vector<int>(n, -1);
}

}  // namespace atlas

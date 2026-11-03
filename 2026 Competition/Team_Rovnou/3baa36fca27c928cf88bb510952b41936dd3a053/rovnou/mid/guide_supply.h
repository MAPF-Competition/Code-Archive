#pragma once
#include <cstdint>
#include <deque>
#include <vector>

#include "../core/fleet_state.h"
#include "../core/fork_join.h"
#include "../core/grid.h"
#include "../static/tiered_oracle.h"
#include "guide_path_pool.h"
#include "supply_ledger.h"

namespace rovnou {

struct GuideSupplyResult {
    GuidePathPool pool;
    SupplyLedger ledger;
    // Expansions actually spent across the burst (deterministic: the sum is
    // reduced in item order). The supply cost, in the unit the budget bounds.
    long long expansions = 0;
};

// Per-worker A* scratch. Allocated ONCE per worker per burst and reused across
// that worker's agents: the previous supply path allocated a grid.cells() parent
// array per agent per call (3.73 MB on orz900d, per agent, per plan call). The
// visit stamp makes a reset O(1) instead of O(cells).
//
// Cache-line aligned: workers write their own scratch concurrently and the plan
// records false-sharing ping-pong as a measured incumbent regression.
struct alignas(64) GuideScratch {
    std::vector<Cell> parent;
    std::vector<std::uint32_t> stamp;
    std::uint32_t epoch = 0;
    std::deque<Cell> queue;

    void ensure(int cells) {
        if (parent.size() != static_cast<size_t>(cells)) {
            parent.assign(static_cast<size_t>(cells), kNoCell);
            stamp.assign(static_cast<size_t>(cells), 0);
            epoch = 0;
        }
    }
    bool seen(Cell c) const {
        return stamp[static_cast<size_t>(c)] == epoch;
    }
    void mark(Cell c, Cell from) {
        stamp[static_cast<size_t>(c)] = epoch;
        parent[static_cast<size_t>(c)] = from;
    }
};

// One agent's guide search, bounded by `budget` node EXPANSIONS. Returns the
// cell path (start..goal) or {} when the budget is exhausted first -- an
// unsupplied agent. That refusal is the whole point: it is what makes
// supply_processed/supply_required a measurement instead of the constant 1.0.
struct BoundedGuideSearch {
    static std::vector<Cell> run(const Grid& grid, Cell start, Cell goal,
                                 long long budget, GuideScratch& s,
                                 long long* expansions) {
        if (start < 0 || goal < 0 || !grid.walkable(start) ||
            !grid.walkable(goal)) {
            return {};
        }
        if (start == goal) return {start};
        s.ensure(grid.cells());
        ++s.epoch;
        s.queue.clear();
        s.mark(start, start);
        s.queue.push_back(start);
        long long spent = 0;
        Cell nb[4];
        while (!s.queue.empty()) {
            if (spent >= budget) {
                if (expansions != nullptr) *expansions += spent;
                return {};
            }
            const Cell cur = s.queue.front();
            s.queue.pop_front();
            ++spent;
            const int count = grid.neighbors(cur, nb);
            for (int i = 0; i < count; ++i) {
                if (s.seen(nb[i])) continue;
                s.mark(nb[i], cur);
                if (nb[i] == goal) {
                    if (expansions != nullptr) *expansions += spent;
                    return reconstruct(s, start, goal);
                }
                s.queue.push_back(nb[i]);
            }
        }
        if (expansions != nullptr) *expansions += spent;
        return {};
    }

  private:
    static std::vector<Cell> reconstruct(const GuideScratch& s, Cell start,
                                         Cell goal) {
        std::vector<Cell> reversed;
        for (Cell c = goal; c != start; c = s.parent[static_cast<size_t>(c)]) {
            reversed.push_back(c);
        }
        reversed.push_back(start);
        return std::vector<Cell>(reversed.rbegin(), reversed.rend());
    }
};

struct GuideSupply {
    static GuideSupplyResult assign_direct(const FleetState& fleet,
                                           const GuidePathPool& pool,
                                           const SupplyLedger& ledger) {
        GuideSupplyResult result{pool, ledger};
        result.ledger = result.ledger.with_required(
            static_cast<std::uint32_t>(fleet.active_count()));
        std::vector<GuidePathUpdate> updates;
        updates.reserve(static_cast<size_t>(fleet.active_count()));
        for (AgentId agent = 0;
             agent < static_cast<AgentId>(fleet.loc.size()); ++agent) {
            if (fleet.admit_state[static_cast<size_t>(agent)] !=
                AdmitState::kActive) {
                continue;
            }
            updates.push_back(GuidePathUpdate{
                agent,
                {fleet.loc[static_cast<size_t>(agent)],
                 fleet.goal_cell[static_cast<size_t>(agent)]}});
        }
        result.pool = result.pool.with_paths(updates);
        result.ledger = result.ledger.with_processed(
            result.ledger.processed + static_cast<std::uint32_t>(updates.size()));
        return result;
    }

    // The live-path supply: one BUDGETED guide search per ACTIVE agent, run as
    // an agent-indexed fork-join burst with one reused scratch per worker.
    // `required` counts active agents (the demand); `processed` counts the ones
    // that got a path within budget. Their ratio is the plan's binding-constraint
    // KPI. Deterministic: results are indexed by agent, the reduce is in agent
    // order, and the search itself has no RNG -- T=1 and T=24 are byte-identical.
    // `needs` (optional) restricts the search to the agents that actually lack a
    // usable guide. Without it every active agent is re-searched EVERY call and
    // `GuidePathPool::with_paths` resets the cursor, so a committed route cannot
    // exist: measured `required=399 processed=399`, `fb_stale=0 deviation=0` on
    // every plan call of random-64-64-10. The agent then chases eight cells
    // along a path invented this instant, and an unweighted BFS re-picks a
    // different equal-cost shortest path whenever it shifts one cell.
    static GuideSupplyResult assign_bounded(const Grid& grid,
                                            const FleetState& fleet,
                                            const GuidePathPool& pool,
                                            const SupplyLedger& ledger,
                                            int burst_threads,
                                            long long node_budget,
                                            const std::vector<char>* needs =
                                                nullptr) {
        // DEMAND = active agents that actually have somewhere to go. An agent
        // standing on its goal has no errand: the scheduler parks capped agents
        // on dummy goals equal to their own cell, and such an agent is
        // trivially "supplied" (start == goal). Counting it would let capping
        // inflate the ratio -- on orz at cap=1200 the 800 dummies lifted a true
        // 0.424 to a reported 0.6545. A supply KPI that improves when you park
        // agents is not measuring supply.
        //
        // An agent whose guide is still FRESH is already supplied and is not
        // researched. The pool is a versioned store, not a per-call recompute:
        // rebuilding every call pinned every cursor at 0 and handed each agent a
        // brand-new waypoint cell every call, which missed the portal
        // heuristic's per-goal cache on every lookup (RSS 0.64 -> 0.93 GB, wall
        // 4x) until plan calls overran their budget and the framework began
        // truncating them.
        std::vector<AgentId> active;   // demand
        std::vector<AgentId> to_build; // demand whose guide is missing/stale/off
        active.reserve(fleet.loc.size());
        to_build.reserve(fleet.loc.size());
        for (AgentId agent = 0;
             agent < static_cast<AgentId>(fleet.loc.size()); ++agent) {
            const size_t i = static_cast<size_t>(agent);
            if (fleet.admit_state[i] != AdmitState::kActive) continue;
            if (fleet.goal_cell[i] == fleet.loc[i]) continue;  // no errand
            if (needs != nullptr && (i >= needs->size() || (*needs)[i] == 0))
                continue;  // already committed to a usable guide
            active.push_back(agent);
            const GuidePath* held =
                i < pool.slab.size() ? &pool.slab[i] : nullptr;
            if (!is_fresh(held, fleet.loc[i], fleet.goal_cell[i])) {
                to_build.push_back(agent);
            }
        }

        const int items = static_cast<int>(to_build.size());
        const int workers = DeterministicForkJoin::workers_for(items,
                                                               burst_threads);
        std::vector<GuideScratch> scratch(
            static_cast<size_t>(std::max(1, workers)));
        std::vector<long long> spent(static_cast<size_t>(std::max(1, workers)),
                                     0);

        int used = 0;
        const std::vector<std::vector<Cell>> paths =
            DeterministicForkJoin::map_worker<std::vector<Cell>>(
                items, burst_threads, &used, [&](int worker, int index) {
                    const AgentId agent = to_build[static_cast<size_t>(index)];
                    return BoundedGuideSearch::run(
                        grid, fleet.loc[static_cast<size_t>(agent)],
                        fleet.goal_cell[static_cast<size_t>(agent)], node_budget,
                        scratch[static_cast<size_t>(worker)],
                        &spent[static_cast<size_t>(worker)]);
                });

        GuideSupplyResult result{pool, ledger, 0};
        for (long long s : spent) result.expansions += s;  // fixed-order reduce
        result.ledger = result.ledger.with_required(
            static_cast<std::uint32_t>(active.size()));
        std::vector<GuidePathUpdate> updates;
        updates.reserve(to_build.size());
        std::uint32_t rebuilt = 0;
        for (size_t i = 0; i < to_build.size(); ++i) {
            if (paths[i].empty()) continue;  // budget exhausted: unsupplied
            updates.push_back(GuidePathUpdate{to_build[i], paths[i]});
            ++rebuilt;
        }
        result.pool = result.pool.with_paths(updates);
        // Supplied = agents holding a usable guide: the ones we just built plus
        // the ones whose guide was already fresh.
        const std::uint32_t reused =
            static_cast<std::uint32_t>(active.size() - to_build.size());
        result.ledger = result.ledger.with_processed(reused + rebuilt);
        return result;
    }

  private:
    // A guide is FRESH when it still ends at the agent's current goal AND the
    // agent still stands on it at or after its cursor. Anything else -- missing,
    // reassigned errand (stale), pushed off the path (deviated) -- is rebuilt.
    static bool is_fresh(const GuidePath* path, Cell loc, Cell goal) {
        if (path == nullptr || path->cells.empty()) return false;
        if (path->cells.back() != goal) return false;
        for (size_t i = path->cursor; i < path->cells.size(); ++i) {
            if (path->cells[i] == loc) return true;
        }
        return false;
    }

  public:
    static GuideSupplyResult assign_paths(const TieredOracle& oracle,
                                          const FleetState& fleet,
                                          const GuidePathPool& pool,
                                          const SupplyLedger& ledger,
                                          int burst_threads) {
        std::vector<AgentId> active;
        active.reserve(fleet.loc.size());
        for (AgentId agent = 0;
             agent < static_cast<AgentId>(fleet.loc.size()); ++agent) {
            if (fleet.admit_state[static_cast<size_t>(agent)] ==
                AdmitState::kActive) {
                active.push_back(agent);
            }
        }

        const std::vector<std::vector<Cell>> paths =
            DeterministicForkJoin::map<std::vector<Cell>>(
                static_cast<int>(active.size()), burst_threads, [&](int index) {
                    const AgentId agent = active[static_cast<size_t>(index)];
                    return oracle.shortest_path(
                        fleet.loc[static_cast<size_t>(agent)],
                        fleet.goal_cell[static_cast<size_t>(agent)]);
                });

        GuideSupplyResult result{pool, ledger};
        result.ledger = result.ledger.with_required(
            static_cast<std::uint32_t>(active.size()));
        std::vector<GuidePathUpdate> updates;
        updates.reserve(active.size());
        for (size_t i = 0; i < active.size(); ++i) {
            if (paths[i].empty()) continue;
            updates.push_back(GuidePathUpdate{active[i], paths[i]});
        }
        result.pool = result.pool.with_paths(updates);
        result.ledger = result.ledger.with_processed(
            result.ledger.processed + static_cast<std::uint32_t>(updates.size()));
        return result;
    }
};

}  // namespace rovnou

// rovnou mid-layer test: BOUNDED guide supply -- the instrument M2 is gated on.
//
// WHY: `supply_processed / supply_required` is the plan's binding-constraint
// KPI (incumbent measures 8-55% on orz at K=1200..1800; M2 must reach >=90% at
// N=2500). The existing GuideSupply::assign_paths cannot produce that number:
// it runs an UNBOUNDED BFS per agent, so every agent always gets a path and the
// ratio is identically 1.0. It also allocates a parent array of grid.cells()
// per agent per call (3.73 MB on orz900d) and forks fresh threads each call --
// both forbidden by the plan (per-thread pools, no hot-path thread churn).
//
// A supply attempt must therefore be BUDGETED: an agent whose search exceeds
// its node budget yields no path and is NOT counted as processed. That is what
// makes the ratio a real supply measurement.
//
// Determinism is the other invariant: T=1 and T=24 must produce byte-identical
// pools and ledgers (plan gate PAR-2, `rovnou.det.threads` sibling).
#include <cassert>
#include <string>
#include <vector>

#include "../core/fleet_state.h"
#include "../core/grid.h"
#include "../mid/guide_supply.h"

using namespace rovnou;

namespace {

Grid open_grid(int rows, int cols) {
    std::string text = "type octile\nheight " + std::to_string(rows) +
                       "\nwidth " + std::to_string(cols) + "\nmap\n";
    for (int r = 0; r < rows; ++r) text += std::string(static_cast<size_t>(cols), '.') + "\n";
    Grid g;
    assert(Grid::parse(text, g));
    return g;
}

FleetState fleet_of(const Grid& g, const std::vector<Cell>& loc,
                    const std::vector<Cell>& goal) {
    FleetState f;
    f.loc = loc;
    f.goal_cell = goal;
    f.ori.assign(loc.size(), 0);
    f.admit_state.assign(loc.size(), AdmitState::kActive);
    (void)g;
    return f;
}

// A generous budget must supply every active agent: ratio == 1.0.
void generous_budget_supplies_everyone() {
    const Grid g = open_grid(8, 8);
    const FleetState f = fleet_of(g, {g.at(0, 0), g.at(7, 0)},
                                  {g.at(7, 7), g.at(0, 7)});
    const GuideSupplyResult r = GuideSupply::assign_bounded(
        g, f, GuidePathPool::make(f.loc.size()), SupplyLedger{},
        /*burst_threads=*/1, /*node_budget=*/10000);
    assert(r.ledger.required == 2);
    assert(r.ledger.processed == 2);
    assert(r.ledger.supply_ratio() == 1.0F);
    // Paths are real: they start at loc and end at goal.
    for (AgentId a = 0; a < 2; ++a) {
        const GuidePath& p = r.pool.slab[static_cast<size_t>(a)];
        assert(!p.cells.empty());
        assert(p.cells.front() == f.loc[static_cast<size_t>(a)]);
        assert(p.cells.back() == f.goal_cell[static_cast<size_t>(a)]);
    }
}

// THE instrument: a starved budget must leave agents UNSUPPLIED, so the ratio
// drops below 1. Without this, supply_ratio is a constant and M2 has no gate.
void starved_budget_drops_the_supply_ratio() {
    const Grid g = open_grid(16, 16);
    const FleetState f = fleet_of(g, {g.at(0, 0), g.at(0, 1)},
                                  {g.at(15, 15), g.at(15, 14)});
    const GuideSupplyResult r = GuideSupply::assign_bounded(
        g, f, GuidePathPool::make(f.loc.size()), SupplyLedger{},
        /*burst_threads=*/1, /*node_budget=*/8);  // far too few expansions
    assert(r.ledger.required == 2);
    assert(r.ledger.processed == 0);
    assert(r.ledger.supply_ratio() == 0.0F);
}

// An agent already standing on its goal has NO task -- the scheduler parks
// capped agents on dummy goals equal to their own cell. Such an agent must not
// count as demand: on orz at cap=1200 the 800 dummy agents were trivially
// "supplied" (start == goal), inflating the ratio from 0.424 to 0.6545. A KPI
// that improves when you park agents is not a supply measurement.
void agents_on_their_goal_are_not_demand() {
    const Grid g = open_grid(8, 8);
    // agent 0 has a real errand; agent 1 sits on its own (dummy) goal.
    const FleetState f = fleet_of(g, {g.at(0, 0), g.at(4, 4)},
                                  {g.at(7, 7), g.at(4, 4)});
    const GuideSupplyResult r = GuideSupply::assign_bounded(
        g, f, GuidePathPool::make(f.loc.size()), SupplyLedger{}, 1, 10000);
    assert(r.ledger.required == 1);
    assert(r.ledger.processed == 1);
    assert(r.ledger.supply_ratio() == 1.0F);
    assert(r.pool.slab[1].cells.empty());  // no guide for a no-task agent
}

// Corollary: capping must not be able to game the ratio. With one real errand
// starved of budget, adding dummy agents cannot lift the ratio off 0.
void dummy_agents_cannot_inflate_a_starved_ratio() {
    const Grid g = open_grid(16, 16);
    std::vector<Cell> loc = {g.at(0, 0)}, goal = {g.at(15, 15)};
    for (int i = 1; i < 9; ++i) {  // 8 dummies, each parked on its own goal
        loc.push_back(g.at(8, i));
        goal.push_back(g.at(8, i));
    }
    const FleetState f = fleet_of(g, loc, goal);
    const GuideSupplyResult r = GuideSupply::assign_bounded(
        g, f, GuidePathPool::make(f.loc.size()), SupplyLedger{}, 1,
        /*node_budget=*/8);
    assert(r.ledger.required == 1);
    assert(r.ledger.processed == 0);
    assert(r.ledger.supply_ratio() == 0.0F);
}

// Parked agents are neither required nor processed.
void parked_agents_are_not_demand() {
    const Grid g = open_grid(8, 8);
    FleetState f = fleet_of(g, {g.at(0, 0), g.at(1, 0)}, {g.at(7, 7), g.at(6, 7)});
    f.admit_state[1] = AdmitState::kParked;
    const GuideSupplyResult r = GuideSupply::assign_bounded(
        g, f, GuidePathPool::make(f.loc.size()), SupplyLedger{}, 1, 10000);
    assert(r.ledger.required == 1);
    assert(r.ledger.processed == 1);
    assert(r.pool.slab[1].cells.empty());
}

// A guide that still ends at the agent's goal is REUSED, not rebuilt. Supply is
// a versioned pool, not a per-call recompute. Rebuilding every call kept every
// cursor pinned at 0 and made each agent's waypoint a brand-new cell every
// call, which thrashed the portal heuristic's per-goal cache (RSS 0.64 -> 0.93
// GB, wall 4x) until plan calls overran their budget.
void a_fresh_guide_is_not_researched() {
    const Grid g = open_grid(16, 16);
    const FleetState f = fleet_of(g, {g.at(0, 0)}, {g.at(15, 15)});
    const GuideSupplyResult first = GuideSupply::assign_bounded(
        g, f, GuidePathPool::make(1), SupplyLedger{}, 1, 100000);
    assert(first.expansions > 0);
    assert(first.ledger.processed == 1);
    const std::uint32_t gen = first.pool.slab[0].gen;

    // Same agent, same goal, guide still valid -> zero search, same path.
    const GuideSupplyResult second = GuideSupply::assign_bounded(
        g, f, first.pool, first.ledger, 1, 100000);
    assert(second.expansions == 0);          // reused, not rebuilt
    assert(second.ledger.processed == 1);    // still supplied
    assert(second.pool.slab[0].gen == gen);  // path untouched
    assert(second.pool.slab[0].cells == first.pool.slab[0].cells);
}

// A guide whose endpoint is no longer the goal (errand reassigned) IS rebuilt.
void a_stale_guide_is_rebuilt() {
    const Grid g = open_grid(16, 16);
    const FleetState a = fleet_of(g, {g.at(0, 0)}, {g.at(15, 15)});
    const GuideSupplyResult first = GuideSupply::assign_bounded(
        g, a, GuidePathPool::make(1), SupplyLedger{}, 1, 100000);
    const FleetState b = fleet_of(g, {g.at(0, 0)}, {g.at(15, 0)});  // new errand
    const GuideSupplyResult second = GuideSupply::assign_bounded(
        g, b, first.pool, first.ledger, 1, 100000);
    assert(second.expansions > 0);
    assert(second.pool.slab[0].cells.back() == g.at(15, 0));
    assert(second.pool.slab[0].gen == first.pool.slab[0].gen + 1);
}

// An agent that has walked off its own guide must be re-supplied, not left
// chasing a path it is no longer on.
void a_deviated_agent_is_resupplied() {
    const Grid g = open_grid(16, 16);
    const FleetState start = fleet_of(g, {g.at(0, 0)}, {g.at(0, 15)});
    const GuideSupplyResult first = GuideSupply::assign_bounded(
        g, start, GuidePathPool::make(1), SupplyLedger{}, 1, 100000);
    // Same goal, but the agent is now far off the row-0 path.
    const FleetState pushed = fleet_of(g, {g.at(9, 0)}, {g.at(0, 15)});
    const GuideSupplyResult second = GuideSupply::assign_bounded(
        g, pushed, first.pool, first.ledger, 1, 100000);
    assert(second.expansions > 0);
    assert(second.pool.slab[0].cells.front() == g.at(9, 0));
}

// PAR-2 gate: thread count must not change a single byte of the result.
void thread_count_is_byte_identical() {
    const Grid g = open_grid(24, 24);
    std::vector<Cell> loc, goal;
    for (int i = 0; i < 24; ++i) {
        loc.push_back(g.at(i, 0));
        goal.push_back(g.at(23 - i, 23));
    }
    const FleetState f = fleet_of(g, loc, goal);
    const GuidePathPool empty = GuidePathPool::make(f.loc.size());
    const GuideSupplyResult one =
        GuideSupply::assign_bounded(g, f, empty, SupplyLedger{}, 1, 100000);
    const GuideSupplyResult many =
        GuideSupply::assign_bounded(g, f, empty, SupplyLedger{}, 24, 100000);
    assert(one.ledger.required == many.ledger.required);
    assert(one.ledger.processed == many.ledger.processed);
    assert(one.pool.slab.size() == many.pool.slab.size());
    for (size_t a = 0; a < one.pool.slab.size(); ++a) {
        assert(one.pool.slab[a].cells == many.pool.slab[a].cells);
        assert(one.pool.slab[a].gen == many.pool.slab[a].gen);
    }
}

// The scratch must be reused, not reallocated per agent: a supply call over N
// agents must not depend on grid size for its per-agent cost. We assert the
// observable proxy -- repeated calls stay correct and the budget is counted in
// EXPANSIONS, not in cells touched by a clear.
void repeated_calls_reuse_scratch() {
    const Grid g = open_grid(32, 32);
    const FleetState f = fleet_of(g, {g.at(0, 0)}, {g.at(31, 31)});
    GuidePathPool pool = GuidePathPool::make(1);
    SupplyLedger ledger;
    long long later_expansions = 0;
    for (int call = 0; call < 5; ++call) {
        const GuideSupplyResult r =
            GuideSupply::assign_bounded(g, f, pool, ledger, 4, 100000);
        pool = r.pool;
        ledger = r.ledger;
        assert(r.ledger.processed == 1);  // supplied on every call
        assert(pool.slab[0].cells.back() == g.at(31, 31));
        if (call > 0) later_expansions += r.expansions;
    }
    // The pool is a versioned STORE, not a per-call recompute: the guide is
    // built once and then reused, so later calls spend no expansions and the
    // path's generation never advances. (Rebuilding every call is what pinned
    // the cursor at 0 and thrashed the portal per-goal cache.)
    assert(later_expansions == 0);
    assert(pool.slab[0].gen == 1);
}

}  // namespace

int main() {
    generous_budget_supplies_everyone();
    agents_on_their_goal_are_not_demand();
    dummy_agents_cannot_inflate_a_starved_ratio();
    starved_budget_drops_the_supply_ratio();
    parked_agents_are_not_demand();
    a_fresh_guide_is_not_researched();
    a_stale_guide_is_rebuilt();
    a_deviated_agent_is_resupplied();
    thread_count_is_byte_identical();
    repeated_calls_reuse_scratch();
    return 0;
}

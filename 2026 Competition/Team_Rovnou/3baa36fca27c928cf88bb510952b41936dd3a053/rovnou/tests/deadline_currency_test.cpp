// rovnou unit test (X-1b): the plan deadline's CURRENCY must include the
// goal-field build phase, and running out of it must DEGRADE the heuristic
// rather than starve the fleet.
//
// The skeleton deadline (X-1a) only scaled PIBT's work bound, so on warehouse
// the run collapsed to tasks=0 with deadline_fires=0: the budget was burned by
// per-cycle congestion Dijkstras that the currency could not see. Here we pin
// the contract:
//   1. a field build is charged to the meter,
//   2. when the field budget is gone, a congestion field is NOT built --
//      the goal falls back to its unpriced (lanes-only) field,
//   3. every agent still receives a full action row, and
//   4. the whole thing is byte-identical across repeated runs and thread counts
//      (the build decision is taken from a deterministic static cost model, not
//      from measured expansions, which would race under the fork-join prewarm).
#include <cassert>
#include <vector>

#include "../core/deadline.h"
#include "../core/grid.h"
#include "../core/types.h"
#include "../fast/goal_heuristic.h"
#include "../fast/live_pibt.h"
#include "../mid/flow_field.h"

using namespace rovnou;

namespace {

Grid open_grid(int rows, int cols) {
    std::string text = "type octile\nheight " + std::to_string(rows) +
                       "\nwidth " + std::to_string(cols) + "\nmap\n";
    for (int r = 0; r < rows; ++r) text += std::string(cols, '.') + "\n";
    Grid g;
    assert(Grid::parse(text, g));
    return g;
}

// A flow field with at least one counter-flow agent, so congestion mode is on
// and the priced field differs from the base field somewhere.
FlowField busy_flow(const Grid& g) {
    FlowField f;
    f.out.assign(static_cast<std::size_t>(g.cells()) * 4, 0);
    for (int r = 0; r < g.rows; ++r) {
        // Everyone in the middle column heads WEST (dir 2).
        const Cell c = g.at(r, g.cols / 2);
        f.out[(static_cast<std::size_t>(c) << 2) | 2u] = 3;
    }
    return f;
}

void meter_accounting() {
    WorkMeter unlimited(0);
    unlimited.charge_field_build(1'000'000);
    assert(!unlimited.field_exhausted());
    assert(!unlimited.fired());
    assert(unlimited.field_builds() == 1);

    WorkMeter meter(100);
    assert(!meter.field_exhausted());
    meter.charge_field_build(99);
    assert(!meter.field_exhausted());
    meter.charge_field_build(1);
    assert(meter.field_exhausted());
    assert(meter.field_units() == 100);
    assert(meter.field_builds() == 2);
    assert(!meter.fired());  // exhausted, but nothing has been degraded yet
    meter.note_degraded_goal();
    assert(meter.fired());
    assert(meter.degraded_goals() == 1);

    // budget = units_per_ms * ms, minus what PIBT is guaranteed to keep.
    assert(WorkMeter::field_budget_from_ms(1000, 20000, 4000) == 19'996'000);
    // Never zero: 0 is the unlimited sentinel, so a starved budget must clamp
    // to 1 (everything degrades) rather than silently become unlimited.
    assert(WorkMeter::field_budget_from_ms(1, 1, 4000) == 1);
}

// A congestion field is refused once the budget is gone; the goal is served by
// its unpriced field instead, which is exactly the "lanes-only" degradation.
void degrades_to_base_field() {
    const Grid g = open_grid(20, 20);
    const FlowField flow = busy_flow(g);
    const std::int64_t cost = 400;  // walkable cells, unoriented

    GoalHeuristic heur(g);
    WorkMeter meter(cost);  // room for exactly one build
    heur.set_work_meter(&meter);
    heur.begin_cycle(&flow, /*lambda=*/8, /*rebuild=*/true);

    const Cell g1 = g.at(0, 0);
    const Cell g2 = g.at(19, 19);
    const Cell from = g.at(10, 0);

    const std::int32_t priced = heur.distance(from, g1);
    assert(priced < GoalHeuristic::kUnreach);
    assert(meter.field_builds() == 1);
    assert(meter.field_units() == cost);
    assert(meter.field_exhausted());
    assert(!meter.fired());

    // g2 has no congestion field and no budget to build one: it degrades.
    const std::int32_t degraded = heur.distance(from, g2);
    assert(degraded < GoalHeuristic::kUnreach);  // never starved to kUnreach
    assert(meter.fired());
    assert(meter.degraded_goals() == 1);
    assert(degraded == heur.distance_base(from, g2));

    // The already-built goal keeps its price: degradation is per goal, and it
    // is stable for the rest of the cycle (the meter only ever grows).
    assert(heur.distance(from, g1) == priced);
    assert(heur.distance(from, g2) == degraded);

    assert(heur.distance_base(from, g1) == 10);
    heur.end_cycle();
    heur.clear_work_meter();

    // Sanity on the price itself, with budget to spare: the middle column is
    // full of west-bound agents, so an EASTWARD crossing meets them head-on and
    // is dearer than its hop distance. (counter(to,d) counts agents sitting at
    // `to` facing back along d, so a westward trip is never charged.)
    GoalHeuristic rich(g);
    rich.begin_cycle(&flow, 8, true);
    const Cell east = g.at(10, 19);
    assert(rich.distance_base(g.at(10, 0), east) == 19);
    assert(rich.distance(g.at(10, 0), east) > 19);
    assert(rich.distance(g.at(10, 19), g1) == rich.distance_base(g.at(10, 19), g1));
    rich.end_cycle();
}

void degrades_oriented_field() {
    const Grid g = open_grid(16, 16);
    const FlowField flow = busy_flow(g);
    const std::int64_t cost = 4 * 256;  // oriented states

    GoalHeuristic heur(g);
    WorkMeter meter(cost);
    heur.set_work_meter(&meter);
    heur.begin_cycle(&flow, 8, true);

    const Cell g1 = g.at(0, 0);
    const Cell g2 = g.at(15, 15);
    const Cell from = g.at(8, 0);

    assert(heur.distance_oriented(from, 0, g1) < GoalHeuristic::kUnreach);
    assert(meter.field_exhausted());
    const std::int32_t degraded = heur.distance_oriented(from, 0, g2);
    assert(degraded < GoalHeuristic::kUnreach);
    assert(degraded == heur.distance_oriented_base(from, 0, g2));
    assert(meter.fired());

    heur.end_cycle();
    heur.clear_work_meter();
}

// The whole point: a starved budget must not starve the fleet. Every agent
// gets a full action row, and two identical runs emit identical actions.
void pibt_completes_under_a_starved_budget() {
    const Grid g = open_grid(24, 24);
    const FlowField flow = busy_flow(g);
    const int n = 40;
    const int horizon = 4;

    std::vector<Cell> pos(static_cast<std::size_t>(n));
    std::vector<std::int8_t> ori(static_cast<std::size_t>(n), 0);
    std::vector<Cell> goal(static_cast<std::size_t>(n));
    std::vector<char> active(static_cast<std::size_t>(n), 1);
    for (int a = 0; a < n; ++a) {
        pos[static_cast<std::size_t>(a)] = g.at(a % 20, a / 20);
        goal[static_cast<std::size_t>(a)] = g.at(23 - a % 20, 23 - a / 20);
    }

    const auto run = [&](std::int64_t budget) {
        GoalHeuristic heur(g);
        WorkMeter meter(budget);
        heur.set_work_meter(&meter);
        heur.begin_cycle(&flow, 8, true);
        const LivePibt::Plan plan =
            LivePibt::plan(g, heur, pos, ori, goal, active, horizon,
                           /*work_limit=*/1 << 20);
        heur.end_cycle();
        return std::make_pair(plan.actions, meter.degraded_goals());
    };

    const auto starved = run(1);
    assert(starved.second > 0);  // it really did fire
    assert(starved.first.size() == static_cast<std::size_t>(n));
    for (const std::vector<ActionKind>& row : starved.first)
        assert(row.size() == static_cast<std::size_t>(horizon));

    const auto again = run(1);
    assert(again.first == starved.first);  // deterministic under degradation
    assert(again.second == starved.second);

    // An unlimited budget prices every goal, so it must NOT degrade.
    const auto rich = run(0);
    assert(rich.second == 0);
}

// The build/skip decision must not depend on how many threads the prewarm ran
// with: it is taken from a static per-field cost, charged before the fork.
void prewarm_is_thread_invariant() {
    const Grid g = open_grid(20, 20);
    const FlowField flow = busy_flow(g);

    std::vector<Cell> targets;
    for (int i = 0; i < 8; ++i) targets.push_back(g.at(i * 2, i));
    const std::vector<char> active(targets.size(), 1);

    const auto run = [&](int threads) {
        GoalHeuristic heur(g);
        WorkMeter meter(3 * 400);  // room for three fields, eight are wanted
        heur.set_work_meter(&meter);
        heur.begin_cycle(&flow, 8, true);
        const GoalHeuristic::PrewarmStats stats =
            heur.prewarm_targets(targets, active, threads, /*oriented=*/false);
        std::vector<std::int32_t> d;
        for (Cell t : targets) d.push_back(heur.distance(g.at(0, 0), t));
        heur.end_cycle();
        return std::make_tuple(stats.built, meter.degraded_goals(), d);
    };

    const auto one = run(1);
    const auto many = run(8);
    assert(std::get<0>(one) == 3);       // three built, five refused
    assert(std::get<1>(one) >= 5);
    assert(std::get<0>(one) == std::get<0>(many));
    assert(std::get<1>(one) == std::get<1>(many));
    assert(std::get<2>(one) == std::get<2>(many));
}

}  // namespace

int main() {
    meter_accounting();
    degrades_to_base_field();
    degrades_oriented_field();
    pibt_completes_under_a_starved_budget();
    prewarm_is_thread_invariant();
    return 0;
}

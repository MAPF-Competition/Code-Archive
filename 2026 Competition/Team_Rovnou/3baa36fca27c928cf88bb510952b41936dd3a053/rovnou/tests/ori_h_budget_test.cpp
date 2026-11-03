// rovnou test (X-1b x O-1a): the field budget must be able to refuse an
// ORIENTED field, and an agent whose goal was refused must still be planned.
//
// Measured on warehouse (140x500, 2500 agents, ORI_H=1, deadline off): the
// oriented field has four states per cell, so the warm-up call built 2.67 GB of
// fields instead of 667 MB and took 4x as long. The fleet itself was healthy --
// facing loss 5% against 8% for the unoriented arm -- but the framework's
// planner thread never landed a plan: 383 timeout lines, 62 plan calls against
// 93, and 5 tasks against 473. The heuristic was right and arrived too late.
//
// So `base_oriented_` builds are refusable too. What a refused goal falls back
// to is NOT the unoriented field read through the oriented score -- mixing the
// units makes a one-quarter-turn move tie with standing still, which is the
// TURN_COST freeze again. It falls back to the legacy score for that agent
// alone: h = cells*kDistW + turns. Per agent, per goal, stable for the call.
#include <cassert>
#include <string>
#include <vector>

#include "../core/deadline.h"
#include "../core/grid.h"
#include "../core/types.h"
#include "../fast/goal_heuristic.h"
#include "../fast/live_pibt.h"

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

// oriented_available() materialises the field when the budget allows and
// refuses -- once and for all -- when it does not.
void oriented_field_is_refusable() {
    const Grid g = open_grid(10, 10);
    const std::int64_t oriented_cost = 4 * 100;

    GoalHeuristic heur(g);
    WorkMeter meter(oriented_cost);  // room for exactly one oriented field
    heur.set_work_meter(&meter);

    assert(heur.oriented_available(g.at(0, 0)));
    assert(meter.field_builds() == 1);
    assert(meter.field_units() == oriented_cost);

    assert(!heur.oriented_available(g.at(9, 9)));  // budget gone
    assert(meter.fired());
    assert(meter.degraded_goals() == 1);
    // Cached goals stay available; the refusal is not sticky for them.
    assert(heur.oriented_available(g.at(0, 0)));
    assert(meter.field_builds() == 1);  // no rebuild

    // A wall or out-of-range goal has no field and is never "available".
    assert(!heur.oriented_available(-1));

    // Unlimited budget refuses nothing.
    GoalHeuristic rich(g);
    assert(rich.oriented_available(g.at(9, 9)));

    heur.clear_work_meter();
}

// Two agents, one oriented field of budget: agent 0 gets h_ori, agent 1 gets
// the legacy score. Both are planned, neither freezes, and the plan reports how
// many agents were degraded.
void degraded_agent_still_plans_and_moves() {
    const Grid g = open_grid(1, 12);
    const int horizon = 4;

    const std::vector<Cell> pos = {g.at(0, 0), g.at(0, 11)};
    const std::vector<std::int8_t> ori = {0, 2};  // both already facing along
    const std::vector<Cell> goal = {g.at(0, 5), g.at(0, 6)};
    const std::vector<char> active = {1, 1};

    GoalHeuristic heur(g);
    WorkMeter meter(4 * 12);  // one oriented field
    heur.set_work_meter(&meter);
    const LivePibt::Plan plan =
        LivePibt::plan(g, heur, pos, ori, goal, active, horizon,
                       /*work_limit=*/4096, nullptr, false, false, false, false,
                       /*ori_h=*/true);
    heur.clear_work_meter();

    assert(meter.fired());
    assert(plan.ori_degraded == 1);   // one agent fell back to the legacy score
    assert(plan.frozen_agents == 0);  // and neither of them stood still
    for (const std::vector<ActionKind>& row : plan.actions)
        assert(row.size() == static_cast<std::size_t>(horizon));
    for (int s = 0; s < horizon; ++s) {
        assert(plan.actions[0][static_cast<std::size_t>(s)] ==
               ActionKind::kForward);
        assert(plan.actions[1][static_cast<std::size_t>(s)] ==
               ActionKind::kForward);
    }

    // Deterministic under degradation.
    GoalHeuristic h2(g);
    WorkMeter m2(4 * 12);
    h2.set_work_meter(&m2);
    const LivePibt::Plan again =
        LivePibt::plan(g, h2, pos, ori, goal, active, horizon, 4096, nullptr,
                       false, false, false, false, true);
    assert(again.actions == plan.actions);
    assert(again.ori_degraded == plan.ori_degraded);
}

// With no meter (deadline off) nothing is ever degraded: the incumbent path.
void no_meter_never_degrades() {
    const Grid g = open_grid(8, 8);
    const std::vector<Cell> pos = {g.at(0, 0), g.at(7, 7)};
    const std::vector<std::int8_t> ori = {0, 0};
    const std::vector<Cell> goal = {g.at(7, 7), g.at(0, 0)};
    const std::vector<char> active = {1, 1};

    GoalHeuristic heur(g);
    const LivePibt::Plan plan =
        LivePibt::plan(g, heur, pos, ori, goal, active, 3, 4096, nullptr, false,
                       false, false, false, /*ori_h=*/true);
    assert(plan.ori_degraded == 0);
}

}  // namespace

int main() {
    oriented_field_is_refusable();
    degraded_agent_still_plans_and_moves();
    no_meter_never_degrades();
    return 0;
}

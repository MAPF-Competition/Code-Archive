// rovnou fast-layer test (O-1a): the oriented heuristic must make PIBT MOVE.
//
// h_ori(u,o) is, by construction, the minimum action count from (u,o) to the
// goal, so its own Bellman equation says
//
//     h_ori(u,o) == min over neighbours c of [ turns(o,d) + w(u,c) + h_ori(c,d) ]
//
// Scoring a candidate as `turns + w + h_ori(c,d)` and STAY as `h_ori(u,o)` --
// the formula the O-1 design specified -- therefore makes staying tie exactly
// with the best move. PIBT breaks ties by cell id, so on random-64-64 the whole
// fleet stood still: 400 frozen agents, 7 tasks in 1000 ticks.
//
// Staying is an action too. It costs one tick and buys no progress, so its
// score is 1 + h_ori(u,o), and the best move beats it by exactly one. That is
// the entire fix, and these tests pin it from both directions: an agent that
// faces its goal must step, and an agent that does not must TURN rather than
// wait -- the rotation it owes is inside h_ori, so it cannot dodge the bill.
#include <cassert>
#include <vector>

#include <string>

#include "../core/grid.h"
#include "../core/types.h"
#include "../fast/goal_heuristic.h"
#include "../fast/live_pibt.h"

using namespace rovnou;

namespace {

Grid corridor(int cols) {
    Grid g;
    assert(Grid::parse("type octile\nheight 1\nwidth " + std::to_string(cols) +
                           "\nmap\n" + std::string(static_cast<size_t>(cols), '.') +
                           "\n",
                       g));
    return g;
}

LivePibt::Plan plan_one(const Grid& g, GoalHeuristic& heur, Cell at, int ori,
                        Cell goal, int steps) {
    return LivePibt::plan(g, heur, {at}, {static_cast<std::int8_t>(ori)},
                          {goal}, {1}, steps, /*work_limit=*/4096,
                          /*waypoint=*/nullptr, /*exec_compatible=*/false,
                          /*rot_commit=*/false, /*head_only=*/false,
                          /*turn_cost=*/false, /*ori_h=*/true);
}

// Facing the goal down a clear corridor: every step is a forward.
void facing_agent_walks() {
    const Grid g = corridor(5);
    GoalHeuristic heur(g);
    const LivePibt::Plan plan =
        plan_one(g, heur, g.at(0, 0), /*ori=*/0 /*E*/, g.at(0, 4), 4);
    for (int s = 0; s < 4; ++s)
        assert(plan.actions[0][static_cast<size_t>(s)] == ActionKind::kForward);
    assert(plan.moved == 1);         // step 0 reached the executor
    assert(plan.planned_moves == 4);
    assert(plan.frozen_agents == 0);
}

// Facing away: it must spend ticks turning, then walk. Never freeze.
void misfacing_agent_turns_then_walks() {
    const Grid g = corridor(5);
    GoalHeuristic heur(g);
    const LivePibt::Plan plan =
        plan_one(g, heur, g.at(0, 0), /*ori=*/2 /*W*/, g.at(0, 4), 5);
    assert(plan.frozen_agents == 0);
    int turns = 0, forwards = 0;
    for (int s = 0; s < 5; ++s) {
        const ActionKind a = plan.actions[0][static_cast<size_t>(s)];
        assert(a != ActionKind::kWait);  // no idling while work remains
        if (a == ActionKind::kForward) ++forwards;
        else ++turns;
    }
    assert(turns == 2);     // 180 degrees, one quarter-turn per tick
    assert(forwards == 3);
}

// At the goal, staying is right: every move costs more than the wait.
void agent_at_goal_waits() {
    const Grid g = corridor(5);
    GoalHeuristic heur(g);
    const LivePibt::Plan plan = plan_one(g, heur, g.at(0, 2), 0, g.at(0, 2), 3);
    for (int s = 0; s < 3; ++s)
        assert(plan.actions[0][static_cast<size_t>(s)] == ActionKind::kWait);
}

// A fleet on an open map must not stand still. This is the regression the
// screening run found: 400 active agents, zero PIBT move decisions.
void a_fleet_does_not_freeze() {
    Grid g;
    assert(Grid::parse("type octile\nheight 8\nwidth 8\nmap\n"
                       "........\n........\n........\n........\n"
                       "........\n........\n........\n........\n",
                       g));
    GoalHeuristic heur(g);
    std::vector<Cell> loc;
    std::vector<std::int8_t> ori;
    std::vector<Cell> goal;
    for (int r = 0; r < 4; ++r) {
        loc.push_back(g.at(r, 0));
        ori.push_back(static_cast<std::int8_t>(2));  // all facing West, away
        goal.push_back(g.at(r, 7));
    }
    const std::vector<char> active(loc.size(), 1);
    const LivePibt::Plan plan =
        LivePibt::plan(g, heur, loc, ori, goal, active, /*steps=*/6, 8192,
                       nullptr, false, false, false, false, /*ori_h=*/true);
    assert(plan.frozen_agents == 0);
    assert(plan.planned_moves > 0);
}

}  // namespace

int main() {
    facing_agent_walks();
    misfacing_agent_turns_then_walks();
    agent_at_goal_waits();
    a_fleet_does_not_freeze();
    return 0;
}

#pragma once

// T3 counterfactual replayer (docs/MICROSCOPE_PLAN.md §5), capability A atom: a
// deterministic action->pose forward model = the executor's kinematics, plus a
// single-agent replay and intervention. Pure and dev-only. The nondeterminism
// that blocks re-running the PLANNER (wall-clock deadlines) does not apply here:
// we replay the recorded action stream through a deterministic executor model,
// so replay is byte-identical by construction. Multi-agent collision/TPG replay
// (capabilities B/C in full) builds on this atom.

#include <vector>

namespace DPFork::Replay {

struct Pose {
    int loc = -1;
    int ori = 0;  // 0=E, 1=S, 2=W, 3=N
};

enum class Act { FW, CR, CCR, W };

// One deterministic action. FW advances one cell along the heading with
// grid-bounds guarding (off-grid holds); CR/CCR rotate in place; W holds. `walls`
// (optional, 1 = blocked cell) makes FW into an obstacle hold too -- required for
// arbitrary interventions (capability B), which unlike recorded planner candidates
// are not guaranteed wall-legal. Other agents are the multi-agent layer.
inline Pose step(const Pose& p, Act a, int cols, int rows,
                 const std::vector<char>* walls = nullptr) {
    Pose n = p;
    switch (a) {
        case Act::CR:  n.ori = (p.ori + 1) & 3; break;
        case Act::CCR: n.ori = (p.ori + 3) & 3; break;
        case Act::W:   break;
        case Act::FW: {
            const int col = p.loc % cols;
            const int row = p.loc / cols;
            int to = p.loc;
            switch (p.ori) {
                case 0: if (col < cols - 1) to = p.loc + 1;    break;  // E
                case 1: if (row < rows - 1) to = p.loc + cols; break;  // S
                case 2: if (col > 0)        to = p.loc - 1;    break;  // W
                case 3: if (row > 0)        to = p.loc - cols; break;  // N
            }
            const bool wall = walls && to >= 0 &&
                              to < static_cast<int>(walls->size()) && (*walls)[to];
            n.loc = wall ? p.loc : to;  // an obstacle holds, like the grid edge
            break;
        }
    }
    return n;
}

// Replay a recorded action sequence: start pose + one pose per action.
inline std::vector<Pose> replay_agent(const Pose& start,
                                      const std::vector<Act>& acts,
                                      int cols, int rows,
                                      const std::vector<char>* walls = nullptr) {
    std::vector<Pose> traj;
    traj.reserve(acts.size() + 1);
    traj.push_back(start);
    Pose cur = start;
    for (Act a : acts) {
        cur = step(cur, a, cols, rows, walls);
        traj.push_back(cur);
    }
    return traj;
}

// Intervention (capability B atom): replace the action at index t with
// override_act, replay forward, return the counterfactual trajectory. The prefix
// [0..t) is unchanged; everything from t reflects the new action -- the "what if
// agent i chose differently at tick t" experiment for one agent.
inline std::vector<Pose> intervene(const Pose& start,
                                   const std::vector<Act>& acts, int t,
                                   Act override_act, int cols, int rows,
                                   const std::vector<char>* walls = nullptr) {
    std::vector<Act> mod = acts;
    if (t >= 0 && t < static_cast<int>(mod.size())) mod[t] = override_act;
    return replay_agent(start, mod, cols, rows, walls);
}

// --- multi-agent capability (A full / B) ------------------------------------
// The single-agent atom cannot answer "if agent i moved, is agent j freed?" --
// that needs the fleet. This is a deterministic simultaneous-move MAPF executor
// model: FW attempts one cell, resolved in a fixed priority order, holding on a
// vertex conflict or an illegal swap. It is an ABSTRACTION of the framework
// executor (which has multi-tick actions, delays, and TPG), chosen so replay is
// deterministic and the intervention's relative effect (a freed blocker letting
// a follower advance) is faithful. Replaying recorded per-tick actions through
// it is byte-identical run to run.

inline int fw_target(const Pose& p, int cols, int rows,
                     const std::vector<char>* walls = nullptr) {
    return step(p, Act::FW, cols, rows, walls).loc;
}

// Advance the fleet one tick. `order` is the priority order (front = highest);
// a blocked FW holds. Rotations/waits never conflict (no cell change). `walls`
// (optional) makes FW into an obstacle hold, so interventions stay wall-legal.
inline std::vector<Pose> step_fleet(const std::vector<Pose>& poses,
                                    const std::vector<Act>& actions,
                                    const std::vector<int>& order,
                                    int cols, int rows,
                                    const std::vector<char>* walls = nullptr) {
    const int n = static_cast<int>(poses.size());
    const int ncells = cols * rows;
    std::vector<Pose> next = poses;
    std::vector<int> occ(ncells, -1);  // cell -> agent that will occupy it

    // Non-FW agents rotate/wait in place and claim their current cell.
    for (int i = 0; i < n; ++i) {
        if (actions[i] != Act::FW) {
            next[i] = step(poses[i], actions[i], cols, rows);
            if (poses[i].loc >= 0 && poses[i].loc < ncells) occ[poses[i].loc] = i;
        }
    }
    // FW agents, in priority order.
    for (int i : order) {
        if (i < 0 || i >= n || actions[i] != Act::FW) continue;
        const int from = poses[i].loc;
        const int to = fw_target(poses[i], cols, rows, walls);
        if (to == from) {  // grid edge or a wall -> hold
            if (from >= 0 && from < ncells) occ[from] = i;
            continue;
        }
        bool blocked = (to >= 0 && to < ncells && occ[to] != -1);  // vertex conflict
        if (!blocked) {  // illegal swap: the agent at `to` is FW-moving into `from`
            for (int j = 0; j < n; ++j) {
                if (j != i && poses[j].loc == to && actions[j] == Act::FW &&
                    fw_target(poses[j], cols, rows, walls) == from) {
                    blocked = true;
                    break;
                }
            }
        }
        if (blocked) {
            next[i] = poses[i];
            if (from >= 0 && from < ncells) occ[from] = i;
        } else {
            next[i].loc = to;  // FW keeps the heading
            if (to >= 0 && to < ncells) occ[to] = i;
        }
    }
    return next;
}

// Replay the whole fleet: fleet state history (start + one per tick).
inline std::vector<std::vector<Pose>> replay_fleet(
        const std::vector<Pose>& start,
        const std::vector<std::vector<Act>>& per_tick,
        const std::vector<int>& order, int cols, int rows,
        const std::vector<char>* walls = nullptr) {
    std::vector<std::vector<Pose>> hist;
    hist.reserve(per_tick.size() + 1);
    hist.push_back(start);
    std::vector<Pose> cur = start;
    for (const auto& actions : per_tick) {
        cur = step_fleet(cur, actions, order, cols, rows, walls);
        hist.push_back(cur);
    }
    return hist;
}

// Fleet intervention (capability B): override one agent's action at one tick and
// replay the whole fleet forward -- the causal "what if agent i chose X at tick t"
// experiment that lets the downstream (a follower behind a freed blocker) advance.
inline std::vector<std::vector<Pose>> intervene_fleet(
        const std::vector<Pose>& start,
        const std::vector<std::vector<Act>>& per_tick, int agent, int tick,
        Act override_act, const std::vector<int>& order, int cols, int rows,
        const std::vector<char>* walls = nullptr) {
    std::vector<std::vector<Act>> mod = per_tick;
    if (tick >= 0 && tick < static_cast<int>(mod.size()) && agent >= 0 &&
        agent < static_cast<int>(mod[tick].size())) {
        mod[tick][agent] = override_act;
    }
    return replay_fleet(start, mod, order, cols, rows, walls);
}

// --- capability C: realized-task evaluation -----------------------------------
// The realized-domain evaluator (MICROSCOPE_PLAN §5 capability C, = rewrite S2a's
// [OPGEN_SCORE] evaluator): replay a candidate plan and count how many agents
// actually reach their goal. This is the ground truth a candidate SCORE (block /
// throughput_aligned) must correlate with -- comparing candidates by their
// replayed realized_tasks is the corr measurement T4 needs.
inline int realized_tasks(const std::vector<std::vector<Pose>>& hist,
                          const std::vector<int>& goals) {
    int done = 0;
    for (std::size_t a = 0; a < goals.size(); ++a) {
        if (goals[a] < 0) continue;
        for (const auto& state : hist) {
            if (a < state.size() && state[a].loc == goals[a]) {
                ++done;
                break;  // count each agent's goal once
            }
        }
    }
    return done;
}

// Replay a set of candidate plans and return each one's realized tasks -- the
// per-candidate ground truth for the corr(candidate score, realized) gate.
inline std::vector<int> evaluate_candidates(
        const std::vector<Pose>& start,
        const std::vector<std::vector<std::vector<Act>>>& candidates,
        const std::vector<int>& goals, const std::vector<int>& order,
        int cols, int rows) {
    std::vector<int> out;
    out.reserve(candidates.size());
    for (const auto& plan : candidates)
        out.push_back(realized_tasks(replay_fleet(start, plan, order, cols, rows),
                                     goals));
    return out;
}

}  // namespace DPFork::Replay

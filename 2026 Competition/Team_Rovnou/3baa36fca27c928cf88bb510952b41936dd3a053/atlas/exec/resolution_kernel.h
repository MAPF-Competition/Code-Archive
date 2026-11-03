#pragma once
// atlas::resolve -- a framework-free, bit-faithful reimplementation of the
// official simulator's per-tick conflict resolver
// (src/ActionModel.cpp: resolve_agent_recursive / try_commit_candidate / step).
//
// ATLAS's bet is that planner and executor can predict, off the simulator's hot
// path, exactly which requested commands the protected ActionModelWithRotate
// will accept. That prediction is only worth anything if it is byte-identical to
// the real resolver, so this header copies its control flow move for move:
//   * the outer loop runs agents in ASCENDING id order,
//   * each agent tries its REQUESTED motion first, then the WAIT motion,
//   * the dependency edge is DIRECTIONAL: i depends on j only if i's requested
//     motion collides with j's WAIT motion (this is what keeps "j is leaving, i
//     follows" a linear chain instead of a fake cycle),
//   * a VISITING back-edge vetoes i's requested motion (cycle),
//   * after a dependency is decided, i is re-tested against its DECIDED motion,
//   * already-decided neighbours are collision-checked directly,
//   * an unresolved agent falls back to W.
//
// Geometry and state physics both come from atlas/geom/action_tube.h (which
// owns Act, TubeState, real_position, next_state) over box_motion.h's
// BoxMotion. One definition of the committed-action rule; resolution_parity_test
// fuzzes the whole kernel against the simulator.
#include <string>
#include <unordered_map>
#include <vector>

#include "../core/agent_size.h"
#include "../geom/action_tube.h"

namespace atlas {


// The resolver reads exactly the state the tube physics writes. One
// definition: `Act`, `TubeState`, `real_position` and `next_state` all live in
// action_tube.h, so the committed-action rule cannot drift between the two.
using AgentState = TubeState;


// The stationary current-box the simulator bins at tick start: the agent's real
// position with zero sweep. Exposed so tests can reject overlapping placements
// against the very geometry the resolver uses. `agent_size` is a required
// validated AgentSize (no silent 1.0 default); its raw float feeds BoxMotion.size.
inline BoxMotion current_box(const AgentState& s, int cols,
                             AgentSize agent_size) {
    const RealPos p = real_position(s, cols);
    return BoxMotion{p.x, p.y, p.x, p.y, agent_size.value()};
}

struct KernelResult {
    std::vector<Act> decided;              // what the resolver permitted
    std::vector<AgentState> decided_states;  // resulting states
    std::vector<char> waited;              // 1 where a non-W request became W
    int cycle_vetoes = 0;        // requested motions killed by a VISITING back-edge
    int dependency_blocks = 0;   // requested motions killed by a neighbour collision
    int decided_by_wait = 0;     // agents that fell to their wait candidate
    int requested_accepted = 0;  // agents that kept their requested command
};

namespace kernel_detail {

enum ResolveStatus : char { UNSEEN = 0, VISITING = 1, DONE = 2 };

// Move-for-move mirror of the simulator's StepResolveContext + the two mutually
// recursive resolvers. State lives in one struct so the recursion reads exactly
// the fields the official DFS reads, in the same order.
struct Solver {
    const GridView& grid;
    int n;
    float neighbor_margin;  // 1 + agent_size, as in ActionModel::step
    const std::vector<AgentState>& prev;
    const std::vector<Act>& requested;

    std::vector<AgentState> requested_states;
    std::vector<AgentState> wait_states;
    std::vector<BoxMotion> requested_motions;
    std::vector<BoxMotion> wait_motions;
    std::vector<char> requested_valid;
    std::vector<char> wait_valid;
    std::unordered_map<int, std::vector<int>> bins;  // current-box spatial hash

    std::vector<char> status;
    std::vector<char> has_decision;
    std::vector<char> chose_requested;
    std::vector<Act> decided_actions;
    std::vector<AgentState> decided_states;
    std::vector<BoxMotion> decided_motions;
    std::vector<int> seen_agents;
    int seen_token = 0;

    KernelResult* out = nullptr;

    // Mirror of add_current_box_to_bins: the stationary box occupies every cell
    // its footprint touches (a mid-forward box spans two).
    void bin_current_box(int agent, const BoxMotion& box) {
        const int c0 = std::max(0, static_cast<int>(std::floor(box.x0)));
        const int r0 = std::max(0, static_cast<int>(std::floor(box.y0)));
        const int c1 = std::min(grid.cols - 1,
                                static_cast<int>(std::ceil(box.x0 + box.size) - 1));
        const int r1 = std::min(grid.rows - 1,
                                static_cast<int>(std::ceil(box.y0 + box.size) - 1));
        for (int rr = r0; rr <= r1; ++rr)
            for (int cc = c0; cc <= c1; ++cc)
                bins[rr * grid.cols + cc].push_back(agent);
    }

    // Mirror of collect_neighbor_agents: the query rect is the motion's swept box
    // grown by the margin; neighbours come out in cell-row-major, then id order,
    // deduplicated by a monotone token. Reproducing this order (not merely the
    // set) is what keeps the DFS byte-identical to the binned simulator.
    void collect_neighbors(int agent, const BoxMotion& motion,
                           std::vector<int>& result) {
        result.clear();
        Rect q = make_swept_rect(motion);
        q.min_x -= neighbor_margin;
        q.min_y -= neighbor_margin;
        q.max_x += neighbor_margin;
        q.max_y += neighbor_margin;
        const int c0 = std::max(0, static_cast<int>(std::floor(q.min_x)));
        const int r0 = std::max(0, static_cast<int>(std::floor(q.min_y)));
        const int c1 = std::min(grid.cols - 1,
                                static_cast<int>(std::ceil(q.max_x) - 1));
        const int r1 = std::min(grid.rows - 1,
                                static_cast<int>(std::ceil(q.max_y) - 1));
        ++seen_token;
        for (int r = r0; r <= r1; ++r) {
            for (int c = c0; c <= c1; ++c) {
                auto it = bins.find(r * grid.cols + c);
                if (it == bins.end()) continue;
                for (int j : it->second) {
                    if (j == agent) continue;
                    if (seen_agents[j] == seen_token) continue;
                    seen_agents[j] = seen_token;
                    result.push_back(j);
                }
            }
        }
    }

    bool resolve_agent(int agent);

    // Mirror of try_commit_candidate.
    bool try_commit(int agent, bool use_requested, std::vector<int>& neighbors) {
        const std::vector<char>& validity =
            use_requested ? requested_valid : wait_valid;
        if (!validity[agent]) return false;

        const BoxMotion& motion_i =
            use_requested ? requested_motions[agent] : wait_motions[agent];
        collect_neighbors(agent, motion_i, neighbors);

        for (int j : neighbors) {
            if (has_decision[j]) {
                if (moving_boxes_collide(motion_i, decided_motions[j])) {
                    if (use_requested) ++out->dependency_blocks;
                    return false;
                }
                continue;
            }
            // Directional edge: i depends on j only if j STAYING blocks i's
            // requested motion. The wait candidate never spawns dependencies.
            if (!(use_requested && wait_valid[j] &&
                  moving_boxes_collide(motion_i, wait_motions[j])))
                continue;

            if (status[j] == VISITING) {
                if (use_requested) ++out->cycle_vetoes;
                return false;
            }
            resolve_agent(j);
            if (!has_decision[j]) {
                if (use_requested) ++out->dependency_blocks;
                return false;
            }
            if (moving_boxes_collide(motion_i, decided_motions[j])) {
                if (use_requested) ++out->dependency_blocks;
                return false;
            }
        }

        has_decision[agent] = 1;
        chose_requested[agent] = use_requested ? 1 : 0;
        decided_actions[agent] = use_requested ? requested[agent] : Act::W;
        decided_states[agent] =
            use_requested ? requested_states[agent] : wait_states[agent];
        decided_motions[agent] = motion_i;
        return true;
    }
};

// Mirror of resolve_agent_recursive.
inline bool Solver::resolve_agent(int agent) {
    if (has_decision[agent]) return chose_requested[agent] != 0;
    if (status[agent] == VISITING) return false;

    status[agent] = VISITING;
    std::vector<int> neighbors;
    neighbors.reserve(16);

    if (!try_commit(agent, true, neighbors)) try_commit(agent, false, neighbors);

    if (!has_decision[agent]) {  // fallback: never leave an agent unresolved
        has_decision[agent] = 1;
        chose_requested[agent] = 0;
        decided_actions[agent] = Act::W;
        decided_states[agent] = wait_states[agent];
        decided_motions[agent] = wait_motions[agent];
    }
    status[agent] = DONE;
    return chose_requested[agent] != 0;
}

}  // namespace kernel_detail

// Run the exact resolver over `requested` commands on `prev` states.
// `agent_size` is a required validated AgentSize; there is no silent 1.0 default,
// so a caller can never leave the box side unspecified.
inline KernelResult resolve(const GridView& grid,
                            const std::vector<AgentState>& prev,
                            const std::vector<Act>& requested,
                            AgentSize agent_size) {
    using namespace kernel_detail;
    const float size = agent_size.value();
    const int n = static_cast<int>(prev.size());
    KernelResult out;
    out.decided = requested;                     // overwritten per agent
    out.decided_states = prev;                   // overwritten per agent
    out.waited.assign(n, 0);
    if (n == 0) return out;

    Solver s{grid,
             n,
             1.0f + size,
             prev,
             requested,
             std::vector<AgentState>(n),
             std::vector<AgentState>(n),
             std::vector<BoxMotion>(n),
             std::vector<BoxMotion>(n),
             std::vector<char>(n, 1),
             std::vector<char>(n, 1),
             {},
             std::vector<char>(n, UNSEEN),
             std::vector<char>(n, 0),
             std::vector<char>(n, 0),
             requested,                          // decided_actions seed
             std::vector<AgentState>(n),
             std::vector<BoxMotion>(n),
             std::vector<int>(n, -1),
             0,
             &out};

    for (int i = 0; i < n; ++i) {
        s.requested_states[i] = next_state(prev[i], requested[i], grid.cols);
        s.wait_states[i] = next_state(prev[i], Act::W, grid.cols);

        const RealPos p0 = real_position(prev[i], grid.cols);
        const RealPos pr = real_position(s.requested_states[i], grid.cols);
        const RealPos pw = real_position(s.wait_states[i], grid.cols);
        const BoxMotion cur{p0.x, p0.y, p0.x, p0.y, size};
        s.requested_motions[i] = BoxMotion{p0.x, p0.y, pr.x, pr.y, size};
        s.wait_motions[i] = BoxMotion{p0.x, p0.y, pw.x, pw.y, size};

        const int cells = grid.rows * grid.cols;
        if (s.requested_states[i].location < 0 ||
            s.requested_states[i].location >= cells)
            s.requested_valid[i] = 0;
        if (s.wait_states[i].location < 0 || s.wait_states[i].location >= cells)
            s.wait_valid[i] = 0;
        if (s.requested_valid[i] &&
            (!motion_swept_bounds_valid(s.requested_motions[i], grid.rows, grid.cols) ||
             motion_hits_hard_obstacle(s.requested_motions[i], grid)))
            s.requested_valid[i] = 0;
        if (s.wait_valid[i] &&
            (!motion_swept_bounds_valid(s.wait_motions[i], grid.rows, grid.cols) ||
             motion_hits_hard_obstacle(s.wait_motions[i], grid)))
            s.wait_valid[i] = 0;

        s.bin_current_box(i, cur);
    }

    for (int i = 0; i < n; ++i) s.resolve_agent(i);

    out.decided = s.decided_actions;
    out.decided_states = s.decided_states;
    for (int i = 0; i < n; ++i) {
        if (s.chose_requested[i])
            ++out.requested_accepted;
        else
            ++out.decided_by_wait;
        if (s.decided_actions[i] == Act::W && requested[i] != Act::W)
            out.waited[i] = 1;
    }
    return out;
}

}  // namespace atlas

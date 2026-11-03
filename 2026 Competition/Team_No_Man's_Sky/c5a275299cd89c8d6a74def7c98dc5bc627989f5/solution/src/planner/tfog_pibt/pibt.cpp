#include <planner/tfog_pibt/pibt.hpp>

#include <planner/tfog_pibt/grid.hpp>
#include <planner/tfog_pibt/target_distance.hpp>
#include <utils/assert.hpp>

#include <algorithm>


namespace straple {

namespace tfog_pibt {

int compute_guide_heuristic(PibtContext &ctx, int agent, int location) {
    PathDistanceTable &table = (*ctx.path_dists)[static_cast<size_t>(agent)];
    if (!table.empty()) {
        const int total = table.total_to_goal(*ctx.adjacency, location);
        if (total < kInfDistance) {
            return total;
        }
    }
    const int target = (*ctx.tasks)[static_cast<size_t>(agent)];
    return hm_distance(location, target);
}

namespace {

void enumerate_candidates(PibtContext &ctx, int agent_id,
                          int prev_loc, int forward_neighbor,
                          std::vector<PibtCandidate> &candidates) {
    candidates.clear();
    const std::vector<int> &neighbors = (*ctx.adjacency)[static_cast<size_t>(prev_loc)];
    for (int neighbor: neighbors) {
        const int h_value = compute_guide_heuristic(ctx, agent_id, neighbor);
        candidates.push_back({neighbor, h_value, (*ctx.rng)()});
    }
    const int wait_h = compute_guide_heuristic(ctx, agent_id, prev_loc);
    candidates.push_back({prev_loc, wait_h, (*ctx.rng)()});

    std::sort(candidates.begin(), candidates.end(),
              [forward_neighbor](const PibtCandidate &a, const PibtCandidate &b) {
                  if (a.heuristic != b.heuristic) {
                      return a.heuristic < b.heuristic;
                  }
                  const bool a_forward = (a.location == forward_neighbor);
                  const bool b_forward = (b.location == forward_neighbor);
                  if (a_forward != b_forward) {
                      return a_forward;
                  }
                  return a.random_key < b.random_key;
              });
}

[[nodiscard]] int forward_neighbor_for(int prev_loc, int prev_orientation, int cols) {
    if (prev_orientation < 0 || prev_orientation > 3) {
        return -1;
    }
    const int offsets[4] = {1, cols, -1, -cols};
    return prev_loc + offsets[prev_orientation];
}

}// namespace

bool run_causal_pibt(PibtContext &ctx, int agent_id, int higher_id, int depth) {
    const State &previous_state = (*ctx.prev_states)[static_cast<size_t>(agent_id)];
    const int prev_loc = previous_state.location;
    const int prev_orientation = previous_state.orientation;
    ASSERT(prev_loc >= 0 && prev_loc < static_cast<int>(ctx.env->map.size()),
           310, "tfog_pibt: prev_loc out of range in causal PIBT");

    // Защита от глубины рекурсии (worst-case swap-цепь). Возвращаем false
    // — outer-агент попробует следующий successor или сядет в wait.
    if (depth >= kPibtMaxRecursionDepth) {
        (*ctx.next_states)[static_cast<size_t>(agent_id)] = State(prev_loc, -1, -1);
        (*ctx.decision)[static_cast<size_t>(prev_loc)] = agent_id;
        return false;
    }

    if (higher_id == -1) {
        (*ctx.occupied)[static_cast<size_t>(prev_loc)] = true;
    }

    const int forward_neighbor = forward_neighbor_for(prev_loc, prev_orientation, ctx.env->cols);

    std::vector<PibtCandidate> candidates;
    enumerate_candidates(ctx, agent_id, prev_loc, forward_neighbor, candidates);

    for (const PibtCandidate &candidate: candidates) {
        const int loc = candidate.location;
        const bool wait_for_self = (higher_id == -1 && loc == prev_loc);
        if ((*ctx.occupied)[static_cast<size_t>(loc)] && !wait_for_self) {
            continue;
        }
        if ((*ctx.decision)[static_cast<size_t>(loc)] != -1) {
            continue;
        }
        if (higher_id != -1 && (*ctx.prev_decision)[static_cast<size_t>(loc)] == higher_id) {
            continue;
        }

        (*ctx.next_states)[static_cast<size_t>(agent_id)] = State(loc, -1, -1);
        (*ctx.decision)[static_cast<size_t>(loc)] = agent_id;

        const int squatter = (*ctx.prev_decision)[static_cast<size_t>(loc)];
        if (squatter != -1 && squatter != agent_id &&
            (*ctx.next_states)[static_cast<size_t>(squatter)].location == -1) {
            if (!run_causal_pibt(ctx, squatter, agent_id, depth + 1)) {
                continue;
            }
        }
        return true;
    }

    (*ctx.next_states)[static_cast<size_t>(agent_id)] = State(prev_loc, -1, -1);
    (*ctx.decision)[static_cast<size_t>(prev_loc)] = agent_id;
    return false;
}

ActionType derive_action(const State &previous, int next_location, int cols) {
    if (previous.location == next_location) {
        return ActionType::WAIT;
    }
    if (previous.orientation < 0) {
        return ActionType::WAIT;
    }
    const int direction = direction_of(previous.location, next_location, cols);
    if (direction < 0) {
        return ActionType::WAIT;
    }
    if (direction == previous.orientation) {
        return ActionType::FORWARD;
    }
    if (direction == (previous.orientation + 1) % 4) {
        return ActionType::ROTATE;
    }
    if (direction == (previous.orientation + 3) % 4) {
        return ActionType::COUNTER_ROTATE;
    }
    return ActionType::ROTATE;
}

bool propagate_forward_check(int agent_id, std::vector<bool> &checked,
                             std::vector<CommittedMove> &committed,
                             std::vector<ActionType> &actions,
                             const std::vector<int> &prev_decision) {
    if (checked[static_cast<size_t>(agent_id)] && actions[static_cast<size_t>(agent_id)] == ActionType::FORWARD) {
        return true;
    }
    checked[static_cast<size_t>(agent_id)] = true;
    if (actions[static_cast<size_t>(agent_id)] != ActionType::FORWARD) {
        return false;
    }
    const int target_loc = committed[static_cast<size_t>(agent_id)].location;
    const int sitting_agent = prev_decision[static_cast<size_t>(target_loc)];
    if (sitting_agent == -1) {
        return true;
    }
    if (propagate_forward_check(sitting_agent, checked, committed, actions, prev_decision)) {
        return true;
    }
    actions[static_cast<size_t>(agent_id)] = ActionType::WAIT;
    return false;
}

}// namespace tfog_pibt

}// namespace straple

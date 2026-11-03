
#include "pibt.h"

#include <cstdint>
#include <unordered_map>
#include <algorithm>
#include <cmath>

namespace DefaultPlanner{

// ── Persistent conflict history for CS-PIBT ──
// Tracks how many times each pair of agents has conflicted.
static std::unordered_map<uint64_t, int> g_conflict_history;
static const int CONFLICT_THRESHOLD = 3;  // after 3 conflicts, force lower-priority to wait

static uint64_t pair_key(int a, int b) {
    return ((uint64_t)std::min(a, b) << 32) | (uint64_t)std::max(a, b);
}

int get_gp_h(TrajLNS& lns, int ai, int target){
    int min_heuristic;

	if (is_large_map(lns.env)){
		if (!lns.traj_dists.empty() && !lns.traj_dists[ai].empty())
		{
			min_heuristic = get_dist_2_path(lns.traj_dists[ai], lns.env, target, &(lns.neighbors)); 
		}
		else
		{
			min_heuristic = manhattanDistance(target,lns.tasks.at(ai),lns.env);
		}
		return min_heuristic;
	}
	else{
		if (!lns.traj_dists.empty() && !lns.traj_dists[ai].empty())
		{
			min_heuristic = get_dist_2_path(lns.traj_dists[ai], lns.env, target, &(lns.neighbors)); 
		}
		else if (!lns.heuristics[lns.tasks.at(ai)].empty())
		{
			min_heuristic = get_heuristic(lns.heuristics[lns.tasks.at(ai)], lns.env, target, &(lns.neighbors));
		}
		else
		{
			min_heuristic = manhattanDistance(target,lns.tasks.at(ai),lns.env);
		}
		return min_heuristic;
	}
}

bool causalPIBT(int curr_id, int higher_id,std::vector<State>& prev_states,
	  std::vector<State>& next_states,
      std::vector<int>& prev_decision, std::vector<int>& decision, 
	  std::vector<bool>& occupied, TrajLNS& lns
	  ){
	
	assert(next_states[curr_id].location == -1);
    int prev_loc = prev_states[curr_id].location;
	int prev_orientation = prev_states[curr_id].orientation;
	int next[4] = { prev_loc + 1,prev_loc + lns.env->cols, prev_loc - 1, prev_loc - lns.env->cols};
	int orien_next_v = next[prev_orientation];

	assert(prev_loc >= 0 && prev_loc < lns.env->map.size());

	int target = lns.tasks.at(curr_id);

	if (higher_id == -1){
		occupied[prev_loc] = true;
	}

	std::vector<int> neighbors;
	std::vector<PIBT_C> successors;
	getNeighborLocs(&(lns.neighbors),neighbors,prev_loc);
	for (auto& neighbor: neighbors){
		assert(validateMove(prev_loc, neighbor, lns.env));
		int min_heuristic = get_gp_h(lns, curr_id, neighbor);
		successors.emplace_back(neighbor,min_heuristic,-1,rand());
	}

	int wait_heuristic = get_gp_h(lns, curr_id, prev_loc);
	successors.emplace_back(prev_loc, wait_heuristic,-1,rand());

	std::sort(successors.begin(), successors.end(), 
		[&](PIBT_C& a, PIBT_C& b)
		{
			int diff[4] = {1,lns.env->cols,-1,-lns.env->cols};
			if (a.heuristic == b.heuristic){
					if (a.location==orien_next_v && b.location!=orien_next_v)
						return true;
					if (a.location!=orien_next_v && b.location==orien_next_v)
						return false;
					return a.tie_breaker < b.tie_breaker;
			}
			return a.heuristic < b.heuristic; 
		});

    for (auto& next: successors){
		if(occupied[next.location] && !(higher_id == -1 && prev_loc == next.location))
			continue;
		assert(validateMove(prev_loc, next.location, lns.env));
		
		if (next.location == -1)
			continue;
		if (decision[next.location] != -1){
			continue;
		}
		if (higher_id != -1 && prev_decision[next.location] == higher_id){
			continue;
		}
		next_states.at(curr_id) = State(next.location, -1, -1);
		decision.at(next.location) = curr_id;

        if (prev_decision.at(next.location) != -1 && 
			next_states.at(prev_decision.at(next.location)).location == -1){
            int lower_id = prev_decision.at(next.location);
            if (!causalPIBT(lower_id,curr_id,prev_states,next_states, prev_decision,decision, occupied,lns)){
				continue;
            }
        }

        return true;
    }

    next_states.at(curr_id) = State(prev_loc,-1 ,-1);;
    decision.at(prev_loc) = curr_id;     
    return false;
}

Action getAction(State& prev, State& next){
	if (prev.location == next.location && prev.orientation == next.orientation){
		return Action::W;
	}
	if (prev.location != next.location && prev.orientation == next.orientation){
		return Action::FW;
	}
	if (next.orientation  == (prev.orientation+1)%4){
		return Action::CR;
	}
	if (next.orientation  == (prev.orientation+3)%4){
		return Action::CCR;
	}
	assert(false);
	return Action::W;
}

Action getAction(State& prev, int next_loc, SharedEnvironment* env){
	if (prev.location == next_loc){
		return Action::W;
	}
	int diff = next_loc -prev.location;
	int orientation;
	if (diff == 1){
		orientation = 0;
	}
	if (diff == -1){
		orientation = 2;
	}
	if (diff == env->cols){
		orientation = 1;
	}
	if (diff == -env->cols){
		orientation = 3;
	}
	if (orientation == prev.orientation){
		return Action::FW;
	}
	if (orientation  == (prev.orientation+1)%4){
		return Action::CR;
	}
	if (orientation  == (prev.orientation+3)%4){
		return Action::CCR;
	}
	if (orientation  == (prev.orientation+2)%4){
		return Action::CR;
	}
	assert(false);
}

bool moveCheck(int id, std::vector<bool>& checked,
		std::vector<DCR>& decided, std::vector<Action>& actions, std::vector<int>& prev_decision){
	if (checked.at(id) && actions.at(id) == Action::FW)
		return true;
	checked.at(id) = true;

	if (actions.at(id) != Action::FW)
		return false;

	//move forward
	int target = decided.at(id).loc;
	assert(target != -1);

	int na = prev_decision[target];
	if (na == -1)
		return true;

	if (moveCheck(na,checked,decided,actions,prev_decision))
		return true;
	actions.at(id) = Action::W;
	return false;
}

// ─────────────────────────────────────────────────────
// CS-PIBT: Collision Shield
// ─────────────────────────────────────────────────────
void cs_pibt_resolve_conflicts(
    SharedEnvironment* env,
    std::vector<Action>& actions,
    std::vector<DCR>& decided,
    std::vector<int>& prev_decision,
    const std::vector<double>& priorities)
{
    int N = env->num_of_agents;
    int cols = env->cols;

    // Step 1: Compute intended next locations for FW actions
    std::vector<int> intended_loc(N, -1);
    for (int i = 0; i < N; i++) {
        if (actions[i] == Action::FW) {
            int loc = env->curr_states[i].location;
            int ori = env->curr_states[i].orientation;
            int delta[4] = {1, cols, -1, -cols};
            intended_loc[i] = loc + delta[ori];
        } else {
            intended_loc[i] = env->curr_states[i].location;
        }
    }

    // Step 2: Detect vertex conflicts and edge (swap) conflicts
    // Vertex: two agents intend the same location
    // Edge: agent A intends B's current location AND agent B intends A's current location
    std::vector<bool> must_wait(N, false);

    for (int i = 0; i < N; i++) {
        if (actions[i] != Action::FW) continue;
        int dest = intended_loc[i];

        // Check vertex conflict with other FW agents
        for (int j = i + 1; j < N; j++) {
            if (actions[j] != Action::FW) continue;

            // Vertex: same destination
            if (dest == intended_loc[j]) {
                auto key = pair_key(i, j);
                g_conflict_history[key]++;

                // Lower priority agent waits
                if (priorities[i] < priorities[j]) {
                    must_wait[i] = true;
                } else {
                    must_wait[j] = true;
                }
            }

            // Edge conflict: A→B's spot and B→A's spot (swap)
            int loc_i = env->curr_states[i].location;
            int loc_j = env->curr_states[j].location;
            if (dest == loc_j && intended_loc[j] == loc_i) {
                auto key = pair_key(i, j);
                // Lower priority agent waits; if conflict recurring, force resolve
                if (g_conflict_history[key] > CONFLICT_THRESHOLD) {
                    if (priorities[i] < priorities[j]) must_wait[i] = true;
                    else must_wait[j] = true;
                } else {
                    // First swap: let higher priority proceed
                    if (priorities[i] < priorities[j]) must_wait[i] = true;
                    else must_wait[j] = true;
                }
            }
        }
    }

    // Step 3: Apply forced waits
    for (int i = 0; i < N; i++) {
        if (must_wait[i]) {
            actions[i] = Action::W;
        }
    }
}

// ─────────────────────────────────────────────────────
// Lightweight SSC: local congestion awareness
// ─────────────────────────────────────────────────────
void ssc_compute_congestion(
    SharedEnvironment* env,
    std::vector<double>& congestion_scores,
    int comm_radius)
{
    int N = env->num_of_agents;
    int cols = env->cols;
    congestion_scores.assign(N, 0.0);

    // Count nearby agents within communication radius for each agent
    for (int i = 0; i < N; i++) {
        int loc_i = env->curr_states[i].location;
        int ri = loc_i / cols;
        int ci = loc_i % cols;

        double count = 0.0;
        for (int j = 0; j < N; j++) {
            if (i == j) continue;
            int loc_j = env->curr_states[j].location;
            int rj = loc_j / cols;
            int cj = loc_j % cols;
            int dr = std::abs(ri - rj);
            int dc = std::abs(ci - cj);
            if (dr <= comm_radius && dc <= comm_radius) {
                count += 1.0;
            }
        }
        congestion_scores[i] = count;
    }
}

}

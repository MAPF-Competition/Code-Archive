


#include "pibt.h"

#include <cstdint>
#include <cstdlib>

// per docs/lorr/05_audit_register.md item A9 (receipt-aware MAPFPlanner;
// audit verdict 2026-04-27 — "the receipt exists, but the planner barely
// consumes it"). The cross-component singleton holds the
// OpochPlannerCtx* installed by Agent A's bias-wiring commit inside
// src/TaskScheduler::initialize(); the FFI header exposes the
// pipeline-lookup symbols against that ctx. When the singleton returns
// NULL (Agent A not landed, or warehouse-only init failed) PIBT silently
// falls back to its unmodified scoring.
#include "opoch_singleton.h"
#include "opoch_planner.h"

namespace {
// Receipt-bias weight applied to PIBT's neighbor heuristic, expressed
// as numerator/denominator so we stay in integer arithmetic (PIBT_C::
// heuristic is int — see default_planner/Types.h line 47).
//
// Effective weight = numerator / denominator = 1/10 = 0.10 (10%). The
// per-neighbor bonus is the L1-distance reduction toward the assigned
// pipeline pickup cell; subtracting (bonus * num) / denom from a
// distance-style heuristic rewards neighbors that move us closer.
//
// CAP: per the planner-A9 brief the bias must NEVER dominate task-
// completion routing. PIPELINE_BIAS_NUM/DEN must satisfy
// num/den ≤ 0.20. The receipt is a hint, not a hard override; the
// existing distance-to-task heuristic must remain the primary signal.
constexpr int PIPELINE_BIAS_NUM = 1;
constexpr int PIPELINE_BIAS_DEN = 10;
static_assert(PIPELINE_BIAS_NUM * 5 <= PIPELINE_BIAS_DEN,
              "PIPELINE_BIAS weight must be <= 0.20 (planner-A9 cap)");

// Manhattan distance between two flat cell ids on a grid with `cols`
// columns. Inlined here because we cannot pull in the start-kit's
// helper without dragging the SharedEnvironment dependency into a hot
// path that already has cols available via lns.env->cols.
inline int pibt_manhattan_cells(int a, int b, int cols) {
    int ar = a / cols, ac = a % cols;
    int br = b / cols, bc = b % cols;
    return std::abs(ar - br) + std::abs(ac - bc);
}
} // namespace





namespace DefaultPlanner{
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
	// The PIBT works like a causal PIBT when using MAPF-T model. But a normal PIBT when using MAPF model.
	
	assert(next_states[curr_id].location == -1);
    int prev_loc = prev_states[curr_id].location;
	int prev_orientation = prev_states[curr_id].orientation;
	int next[4] = { prev_loc + 1,prev_loc + lns.env->cols, prev_loc - 1, prev_loc - lns.env->cols};
	int orien_next_v = next[prev_orientation];

	assert(prev_loc >= 0 && prev_loc < lns.env->map.size());

	int target = lns.tasks.at(curr_id);

	if (higher_id == -1){
		//fist agent in the chain, disallow cyclic movments by preventing other agents moving to first agent's previous location
		occupied[prev_loc] = true;
	}

	// per audit A9 (receipt-aware MAPFPlanner): consult the OPOCH planner
	// ctx via the cross-component singleton. If a ctx is installed and
	// this robot is bound to a pipeline, we know the pickup cell — bias
	// each neighbor's heuristic by how much it reduces L1 distance to
	// that pickup. Falls back gracefully when ctx is NULL OR pipeline
	// lookup returns -1 (no suitable pipeline) — `pickup_cell` stays -1
	// and the bias contribution below is 0.
	OpochPlannerCtx* opoch_ctx = opoch_singleton::get_global_ctx();
	int pickup_cell = -1;
	if (opoch_ctx != nullptr) {
		int pipeline_id = opoch_planner_get_pipeline_for_robot(opoch_ctx, curr_id, prev_loc);
		if (pipeline_id >= 0) {
			pickup_cell = opoch_planner_get_pipeline_pickup(opoch_ctx, pipeline_id);
		}
	}
	const int cols_for_bias = lns.env->cols;
	const int current_to_pickup = (pickup_cell >= 0)
		? pibt_manhattan_cells(prev_loc, pickup_cell, cols_for_bias)
		: 0;

	// for each neighbor of (prev_loc,prev_direction), and a wait copy of current location, generate a successor
	std::vector<int> neighbors;
	std::vector<PIBT_C> successors;
	getNeighborLocs(&(lns.neighbors),neighbors,prev_loc);
	for (auto& neighbor: neighbors){

		assert(validateMove(prev_loc, neighbor, lns.env));

		int min_heuristic = get_gp_h(lns, curr_id, neighbor);

		// Receipt-bias: nudge `min_heuristic` down for neighbors that
		// move us toward the pipeline pickup, up for neighbors that
		// move us away. Magnitude capped at 10% of typical distance
		// (PIPELINE_BIAS_NUM/DEN — see file-top constants). When
		// pickup_cell == -1 the bonus is 0 and PIBT runs unmodified.
		if (pickup_cell >= 0) {
			int neighbor_to_pickup = pibt_manhattan_cells(neighbor, pickup_cell, cols_for_bias);
			int bonus = current_to_pickup - neighbor_to_pickup;  // +ve if closer
			min_heuristic -= (bonus * PIPELINE_BIAS_NUM) / PIPELINE_BIAS_DEN;
		}

		successors.emplace_back(neighbor,min_heuristic,-1,rand());
	}

	int wait_heuristic = get_gp_h(lns, curr_id, prev_loc);
	// Wait neighbor also gets the bias treatment (bonus = 0 because
	// staying put neither closes nor widens distance to the pickup),
	// so it remains a pure baseline reference for sorting.

	successors.emplace_back(prev_loc, wait_heuristic,-1,rand());


	std::sort(successors.begin(), successors.end(), 
		[&](PIBT_C& a, PIBT_C& b)
		{
			int diff[4] = {1,lns.env->cols,-1,-lns.env->cols};
			if (a.heuristic == b.heuristic){
					//tie break on prefer moving forward
					if (a.location==orien_next_v && b.location!=orien_next_v)
						return true;
					if (a.location!=orien_next_v && b.location==orien_next_v)
						return false;
					// random tie break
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

}
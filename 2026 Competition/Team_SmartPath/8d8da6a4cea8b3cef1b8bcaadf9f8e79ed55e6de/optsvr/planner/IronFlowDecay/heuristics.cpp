

#include "heuristics.h"
#include "RuntimeConfig.h"
#include "HeuristicMatrix.h"
#include "IronOpenGridConstraints.h"
#include "iron_highway.h"
#include <queue>


namespace IronFlowDecayPlan{

// std::vector<HeuristicTable> global_heuristictable; //TODO: Change this to unordered_map
std::unordered_map<int, HeuristicTable> global_heuristictable;
bool global_heuristics_initialized = false;
Neighbors global_neighbors;

void init_neighbor(SharedEnvironment* env){
	global_neighbors.resize(env->rows * env->cols);
	for (int row=0; row<env->rows; row++){
		for (int col=0; col<env->cols; col++){
			int loc = row*env->cols+col;
			if (env->map[loc]==0){
				if (row>0 && env->map[loc-env->cols]==0){
					global_neighbors[loc].push_back(loc-env->cols);
				}
				if (row<env->rows-1 && env->map[loc+env->cols]==0){
					global_neighbors[loc].push_back(loc+env->cols);
				}
				if (col>0 && env->map[loc-1]==0){
					global_neighbors[loc].push_back(loc-1);
				}
				if (col<env->cols-1 && env->map[loc+1]==0){
					global_neighbors[loc].push_back(loc+1);
				}
			}
		}
	}
};

void init_heuristics(SharedEnvironment* env){
	if (!global_heuristics_initialized){
		// global_heuristictable.resize(env->map.size());
		global_heuristics_initialized=true;
		init_neighbor(env);
	}
}

void init_heuristic(HeuristicTable& ht, SharedEnvironment* env, int goal_location){
	// initialize my_heuristic, but have error on malloc: Region cookie corrupted for region
	ht.htable.clear();
	ht.open.clear();
	// generate a open that can save nodes (and a open_handle)
	HNode root(goal_location,0, 0);
	ht.htable.insert_or_assign(goal_location, 0);
	ht.open.push_back(root);  // add root to open
}


int get_heuristic(HeuristicTable& ht, SharedEnvironment* env, int source, Neighbors* ns){
		auto it = ht.htable.find(source);
		if (it != ht.htable.end() && it->second < MAX_TIMESTEP) return it->second;

		std::vector<int> neighbors;
		int cost, diff;
		while (!ht.open.empty())
		{
			HNode curr = ht.open.front();
			ht.open.pop_front();

			
			getNeighborLocs(ns,neighbors,curr.location);

			
			for (int next : neighbors)
			{
				cost = curr.value + 1;
				diff = curr.location - next;
				
				assert(next >= 0 && next < env->map.size());
				//set current cost for reversed direction

				auto it = ht.htable.find(next);
				if (it != ht.htable.end() && it->second <= cost) // if 'next' is not found in htable, that means it's MAX_TIMESTEP
					continue;

				ht.open.emplace_back(next,0, cost);
				ht.htable.insert_or_assign(next, cost);
				
			}

			if (source == curr.location)
				return curr.value;
		}


		return MAX_TIMESTEP;
}

int get_h(SharedEnvironment* env, int source, int target){
	// 优先走 location-only 预计算矩阵
	auto& hm = optsvr::heuristic_matrix();
	if (hm.is_ready() && !hm.is_turn_aware()) {
		uint16_t d = hm.get(source, target);
		if (d != optsvr::DIST_UNREACHABLE) return static_cast<int>(d);
	}
	// turn_aware 矩阵或矩阵未就绪：回退到原始逻辑
	if (is_large_map(env))
		return manhattanDistance(source, target, env);
	else{
		// if (global_heuristictable.empty()){
		if (!global_heuristics_initialized){
			init_heuristics(env);
		}

		// if (global_heuristictable.at(target).empty()){
		if (global_heuristictable.find(target) == global_heuristictable.end() || global_heuristictable[target].empty()){
			global_heuristictable.insert_or_assign(target, HeuristicTable());
			init_heuristic(global_heuristictable[target],env,target);
		}

		return get_heuristic(global_heuristictable[target], env, source, &global_neighbors);
	}
}



void init_dist_2_path(Dist2Path& dp, SharedEnvironment* env, Traj& path){
	dp.open.clear();
	dp.label++;

    int togo = 0;
    for(int i = path.size()-1; i>=0; i--){
		int loc = path[i];

        // If this location has already been visited in this label, skip it
        auto it = dp.dist2path.find(loc);
        if (it != dp.dist2path.end() && it->second.label == dp.label) {
            assert(it->second.cost == MAX_TIMESTEP);
        }

        d2p entry(dp.label, loc, 0, togo);
        dp.open.emplace_back(entry);
        dp.dist2path.insert_or_assign(loc, entry);

        togo++;
    }

}

bool dist2path_predecessor_allowed(const SharedEnvironment* env,
                                   int predecessor, int current)
{
	if (env == nullptr) return false;
	const int direction = get_d(current - predecessor, env);
	const uint8_t manual_forbid = IronHighway::get_forbid_mask(predecessor);
	if (optsvr::iron_forbid_mask_blocks_direction(manual_forbid, direction))
		return false;
	if (optsvr::cfg().iron_open_grid_hard_enabled) {
		const uint8_t grid_forbid =
			optsvr::iron_open_grid_forbid_mask(env, predecessor);
		if (optsvr::iron_forbid_mask_blocks_direction(grid_forbid, direction))
			return false;
	}
	return true;
}

std::pair<int,int> get_source_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns)
{
	auto it_source = dp.dist2path.find(source);
    if (it_source != dp.dist2path.end() && it_source->second.label == dp.label && it_source->second.cost < MAX_TIMESTEP) 
        return std::make_pair(it_source->second.cost, it_source->second.togo);
	
	std::vector<int> neighbors;
	int cost;

	while (!dp.open.empty())
	{
		d2p curr = dp.open.front();
		dp.open.pop_front();
		getNeighborLocs(ns,neighbors,curr.id);
		for (int next_location : neighbors)
		{
			// Reverse BFS: next_location is a predecessor of curr.id.  Filter
			// using the forward edge next_location -> curr.id.
			if (optsvr::cfg().iron_dist2path_hard_direction_enabled) {
				if (!dist2path_predecessor_allowed(env, next_location, curr.id))
					continue;
			}
			cost = curr.cost + 1;
			auto it_next = dp.dist2path.find(next_location);
            if (it_next != dp.dist2path.end() && it_next->second.label == dp.label && cost >= it_next->second.cost)
                continue;
			dp.open.emplace_back(dp.label,next_location,cost,curr.togo);
			dp.dist2path.insert_or_assign(next_location, d2p(dp.label,next_location,cost,curr.togo));
		}
		if (source == curr.id){
			return std::make_pair(curr.cost, curr.togo);
		}
	}
	return std::make_pair(MAX_TIMESTEP,0);
}

int get_dist_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns)
{

	std::pair<int, int> dists = get_source_2_path(dp,env, source, ns);

	return dists.first + dists.second;
}


}

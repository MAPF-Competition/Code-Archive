
#include "heuristics.h"
#include <queue>
#include <unordered_set>
#include <iostream>
#include <array>

namespace DefaultPlanner{

std::unordered_map<int, HeuristicTable> global_heuristictable;
bool global_heuristics_initialized = false;
Neighbors global_neighbors;
static std::vector<Int4> global_guidance_penalties;
static std::vector<int> global_cell_degree;
static RuntimeProfile global_runtime_profile;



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

void init_guidance(SharedEnvironment* env){
	if (env == nullptr)
		return;

	global_runtime_profile = get_runtime_profile(env);
	global_guidance_penalties.assign(env->map.size(), Int4({0,0,0,0}));
	global_cell_degree.assign(env->map.size(), 0);

	if (!global_runtime_profile.enable_guidance){
		for (int loc = 0; loc < (int)global_neighbors.size(); loc++){
			global_cell_degree[loc] = (int)global_neighbors[loc].size();
		}
		return;
	}

	for (int loc = 0; loc < (int)global_neighbors.size(); loc++){
		if (env->map[loc] != 0)
			continue;

		const auto& nbrs = global_neighbors[loc];
		global_cell_degree[loc] = (int)nbrs.size();
		if (nbrs.empty())
			continue;

		const int row = loc / env->cols;
		const int col = loc % env->cols;
		const int weight = global_runtime_profile.guidance_weight;
		auto& penalties = global_guidance_penalties[loc];

		if (nbrs.size() == 2){
			int diff0 = nbrs[0] - loc;
			int diff1 = nbrs[1] - loc;
			if (diff0 == -diff1){
				if (abs(diff0) == 1){
					int preferred = (row % 2 == 0) ? 0 : 2;
					penalties.d[(preferred + 2) % 4] += weight * 2;
				}
				else if (abs(diff0) == env->cols){
					int preferred = (col % 2 == 0) ? 1 : 3;
					penalties.d[(preferred + 2) % 4] += weight * 2;
				}
				continue;
			}
		}

		if (nbrs.size() >= 3){
			if (row % 2 == 0)
				penalties.d[2] += weight;
			else
				penalties.d[0] += weight;

			if (col % 2 == 0)
				penalties.d[3] += weight;
			else
				penalties.d[1] += weight;
		}
	}
}

void init_heuristics(SharedEnvironment* env){
	if (!global_heuristics_initialized){
		global_heuristics_initialized = true;
		init_neighbor(env);
		init_guidance(env);
	}
}

void init_heuristic(HeuristicTable& ht, SharedEnvironment* env, int goal_location){
	ht.htable.clear();
	ht.open.clear();
	HNode root(goal_location,0, 0);
	ht.htable[goal_location] = 0;
	ht.open.push_back(root);
}


int get_heuristic(HeuristicTable& ht, SharedEnvironment* env, int source, Neighbors* ns){
		// Fast path: dense vector lookup (O(1) after precomputation)
		if (ht.is_dense){
			return (source >= 0 && source < (int)ht.dense.size()) ? ht.dense[source] : MAX_TIMESTEP;
		}
		{
			auto it = ht.htable.find(source);
			if (it != ht.htable.end()) return it->second;
		}

		std::vector<int> neighbors;
		int cost;
		while (!ht.open.empty())
		{
			HNode curr = ht.open.front();
			ht.open.pop_front();

			getNeighborLocs(ns,neighbors,curr.location);

			for (int next : neighbors)
			{
				cost = curr.value + 1;
				assert(next >= 0 && next < (int)env->map.size());

				auto it = ht.htable.find(next);
				if (it != ht.htable.end() && cost >= it->second)
					continue;

				ht.open.emplace_back(next,0, cost);
				ht.htable[next] = cost;
			}

			if (source == curr.location)
				return curr.value;
		}

		return MAX_TIMESTEP;
}

int get_h(SharedEnvironment* env, int source, int target){
	if (!global_heuristics_initialized){
		init_heuristics(env);
	}

	if (target < 0 || source < 0 || source >= (int)env->map.size())
		return MAX_TIMESTEP;

	auto& ht = global_heuristictable[target];
	if (ht.empty()){
		init_heuristic(ht, env, target);
	}

	// Fast path: dense vector lookup (O(1) for precomputed tables)
	if (ht.is_dense){
		return (source >= 0 && source < (int)ht.dense.size()) ? ht.dense[source] : MAX_TIMESTEP;
	}

	{
		auto it = ht.htable.find(source);
		if (it != ht.htable.end())
			return it->second;
	}

	// Adaptive budget: larger maps get more time to avoid Manhattan fallback
	const int budget_ms = is_large_map(env) ? 3 : 1;
	const int max_expansions = is_large_map(env) ? 16384 : 4096;
	const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(budget_ms);
	(void)complete_heuristic_budgeted(ht, env, &global_neighbors, deadline, max_expansions);

	{
		auto it = ht.htable.find(source);
		if (it != ht.htable.end())
			return it->second;
	}

	return manhattanDistance(source, target, env);
}

int get_guidance_edge_penalty(int from, int to, const SharedEnvironment* env){
	if (env == nullptr || from < 0 || to < 0)
		return 0;
	if (from >= (int)global_guidance_penalties.size())
		return 0;
	if (!global_runtime_profile.enable_guidance)
		return 0;
	if (!validateMove(from, to, env))
		return 0;

	int diff = to - from;
	int d = get_d(diff, env);
	return global_guidance_penalties[from].d[d];
}

int get_cell_degree(int location){
	if (location < 0 || location >= (int)global_cell_degree.size())
		return 0;
	return global_cell_degree[location];
}

int choose_checkpoint_goal(SharedEnvironment* env, int source, int target, int horizon){
	if (env == nullptr || source < 0 || target < 0 || horizon <= 0)
		return target;
	if (target >= (int)global_heuristictable.size())
		return target;

	auto& ht = global_heuristictable[target];
	if (ht.empty())
		return target;

	int current_h = get_heuristic(ht, env, source, &global_neighbors);
	if (current_h == MAX_TIMESTEP || current_h <= horizon)
		return target;

	int current = source;
	std::vector<int> neighbors;

	for (int step = 0; step < horizon; step++){
		getNeighborLocs(&global_neighbors, neighbors, current);
		int best_next = current;
		int best_h = current_h;
		int best_penalty = INT_MAX;

		for (int next : neighbors){
			int next_h = get_heuristic(ht, env, next, &global_neighbors);
			if (next_h >= best_h)
				continue;

			int guidance_penalty = get_guidance_edge_penalty(current, next, env);
			if (next_h < best_h || (next_h == best_h && guidance_penalty < best_penalty)){
				best_next = next;
				best_h = next_h;
				best_penalty = guidance_penalty;
			}
		}

		if (best_next == current)
			break;

		current = best_next;
		current_h = best_h;

		if (current_h <= horizon / 2)
			break;
	}

	if (current == source)
		return target;
	return current;
}

void complete_heuristic(HeuristicTable& ht, SharedEnvironment* env, Neighbors* ns){
	// Fully expand BFS from goal to all reachable cells
	std::vector<int> neighbors;
	int cost;
	while (!ht.open.empty())
	{
		HNode curr = ht.open.front();
		ht.open.pop_front();

		getNeighborLocs(ns, neighbors, curr.location);

		for (int next : neighbors)
		{
			cost = curr.value + 1;
			auto it = ht.htable.find(next);
			if (it != ht.htable.end() && cost >= it->second)
				continue;
			ht.open.emplace_back(next, 0, cost);
			ht.htable[next] = cost;
		}
	}
}

bool complete_heuristic_budgeted(HeuristicTable& ht, SharedEnvironment* env, Neighbors* ns,
								 TimePoint deadline, int max_expansions){
	if (max_expansions <= 0)
		return ht.open.empty();

	std::vector<int> neighbors;
	int cost;
	int expansions = 0;
	while (!ht.open.empty())
	{
		if (std::chrono::steady_clock::now() >= deadline)
			break;
		if (expansions >= max_expansions)
			break;

		HNode curr = ht.open.front();
		ht.open.pop_front();
		expansions++;

		getNeighborLocs(ns, neighbors, curr.location);

		for (int next : neighbors)
		{
			cost = curr.value + 1;
			auto it = ht.htable.find(next);
			if (it != ht.htable.end() && cost >= it->second)
				continue;
			ht.open.emplace_back(next, 0, cost);
			ht.htable[next] = cost;
		}
	}
	return ht.open.empty();
}

bool is_heuristic_complete(const HeuristicTable& ht){
	return !ht.htable.empty() && ht.open.empty();
}

void precompute_heuristics(SharedEnvironment* env, int time_limit_ms){
	// Collect goal locations with frequency counts for priority ordering
	std::unordered_map<int, int> goal_freq;

	// Add agent start locations (useful as fallback goals)
	for (int i = 0; i < env->num_of_agents; i++){
		if (i < (int)env->curr_states.size() && env->curr_states[i].location >= 0){
			goal_freq[env->curr_states[i].location]++;
		}
	}

	// Add goal locations if already populated
	for (int i = 0; i < env->num_of_agents; i++){
		if (i < (int)env->goal_locations.size()){
			for (auto& gl : env->goal_locations[i]){
				goal_freq[gl.first]++;
			}
		}
	}

	// Add task pool locations with frequency tracking
	for (auto& kv : env->task_pool){
		for (int loc : kv.second.locations){
			if (loc >= 0 && loc < (int)env->map.size())
				goal_freq[loc]++;
		}
	}

	if (goal_freq.empty()){
		std::cout << "[Precompute] Skip: no goal/task candidates available at init" << std::endl;
		return;
	}

	// Sort by frequency (most common goals first) for maximum impact
	std::vector<std::pair<int,int>> sorted_goals(goal_freq.begin(), goal_freq.end());
	std::sort(sorted_goals.begin(), sorted_goals.end(),
		[](const std::pair<int,int>& a, const std::pair<int,int>& b){
			return a.second > b.second;
		});

	auto start_time = std::chrono::steady_clock::now();
	// Safety margin: 10% or 500ms min, whichever is smaller, so short budgets still work
	int safety_margin = std::min(500, std::max(50, time_limit_ms / 10));
	auto deadline = start_time + std::chrono::milliseconds(std::max(0, time_limit_ms - safety_margin));

	int count = 0;
	int map_size = (int)env->map.size();
	for (auto& [goal_loc, freq] : sorted_goals){
		if (std::chrono::steady_clock::now() > deadline)
			break;
		if (goal_loc < 0 || goal_loc >= map_size)
			continue;
		auto& ht = global_heuristictable[goal_loc];
		if (ht.empty()){
			init_heuristic(ht, env, goal_loc);
		}
		complete_heuristic(ht, env, &global_neighbors);

		// Compact fully-computed tables to dense vectors for O(1) lookup
		if (is_heuristic_complete(ht) && !ht.is_dense){
			ht.compact(map_size);
		}
		count++;
	}

	auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
		std::chrono::steady_clock::now() - start_time).count();
	std::cout << "[Precompute] Completed " << count << "/" << sorted_goals.size()
			  << " heuristic tables in " << elapsed << "ms" << std::endl;
}



void init_dist_2_path(Dist2Path& dp, SharedEnvironment* env, Traj& path){
	dp.open.clear();
	dp.label++;

    int togo = 0;
    for(int i = path.size()-1; i>=0; i--){
        auto p = path[i];
		dp.open.emplace_back(dp.label,p,0,togo);
		dp.dist2path[p] = d2p(dp.label,p,0,togo);
		togo++;
    }
}

std::pair<int,int> get_source_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns)
{
	{
		auto it = dp.dist2path.find(source);
		if (it != dp.dist2path.end() && it->second.label == dp.label && it->second.cost < MAX_TIMESTEP){
			return std::make_pair(it->second.cost, it->second.togo);
		}
	}

	
	std::vector<int> neighbors;
	int cost;

	while (!dp.open.empty())
	{
		d2p curr = dp.open.front();
		dp.open.pop_front();



		getNeighborLocs(ns,neighbors,curr.id);

		for (int next_location : neighbors)
		{

			cost = curr.cost + 1;

			auto it = dp.dist2path.find(next_location);
			if (it != dp.dist2path.end() && it->second.label == dp.label && cost >= it->second.cost)
				continue;
			dp.open.emplace_back(dp.label,next_location,cost,curr.togo);
			dp.dist2path[next_location] = d2p(dp.label,next_location,cost,curr.togo);
			
		}
		if (source == curr.id){
			// std::cout<<curr.second.first<<" "<<curr.second.second<<std::endl;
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

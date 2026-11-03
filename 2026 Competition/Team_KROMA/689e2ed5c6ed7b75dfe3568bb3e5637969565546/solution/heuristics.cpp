
#include "heuristics.h"
#include "dh_table.h"
#include "guardrail.h"
#include "const.h"
#include <queue>
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstdint>
#include <deque>
#include <iostream>
#include <string>
#include <unordered_map>

namespace DefaultPlanner{

std::unordered_map<int, HeuristicTable> global_heuristictable;
bool global_heuristics_initialized = false;
Neighbors global_neighbors;
Neighbors global_reverse_neighbors;

namespace {

struct D2PSettings {
	bool loaded = false;
	bool strict_deadline = true;
	int reserve_ms = 5;
	bool diag = false;
	int diag_every = 100;
	std::string cache_policy = "ttl";
	int global_period = 128;
	int ttl = 64;
	int stagger_buckets = 32;
	std::size_t agent_cap = 0;
};

struct D2PRuntime {
	TimePoint episode_deadline = TimePoint::max();
	TimePoint deadline = TimePoint::max();
	bool exhausted = false;
	int timestep = -1;
	std::uint64_t calls = 0;
	std::uint64_t fallbacks = 0;
	std::uint64_t cap_fallbacks = 0;
	std::uint64_t pops = 0;
	std::uint64_t edges = 0;
	std::uint64_t cache_resets = 0;
};

D2PSettings d2p_settings;
D2PRuntime d2p_runtime;
int d2p_episode_counter = 0;

bool env_enabled(const char* name, bool default_value)
{
	const char* value = std::getenv(name);
	if (value == nullptr) return default_value;
	std::string text(value);
	if (text == "0" || text == "false" || text == "FALSE" || text == "off" || text == "OFF")
		return false;
	return true;
}

int env_int(const char* name, int default_value)
{
	const char* value = std::getenv(name);
	if (value == nullptr) return default_value;
	try {
		return std::stoi(value);
	}
	catch (...) {
		return default_value;
	}
}

std::size_t env_size(const char* name, std::size_t default_value)
{
	const char* value = std::getenv(name);
	if (value == nullptr) return default_value;
	try {
		long long parsed = std::stoll(value);
		if (parsed <= 0) return 0;
		return static_cast<std::size_t>(parsed);
	}
	catch (...) {
		return default_value;
	}
}

void load_d2p_settings()
{
	if (d2p_settings.loaded) return;
	d2p_settings.loaded = true;
	d2p_settings.strict_deadline = env_enabled("LORR_D2P_STRICT", true);
	d2p_settings.reserve_ms = std::max(0, env_int("LORR_D2P_RESERVE_MS", 5));
	d2p_settings.diag = env_enabled("LORR_D2P_DIAG", false);
	d2p_settings.diag_every = std::max(1, env_int("LORR_D2P_DIAG_EVERY", 100));
	const char* policy = std::getenv("LORR_D2P_CACHE_POLICY");
	if (policy != nullptr) d2p_settings.cache_policy = policy;
	d2p_settings.global_period = std::max(1, env_int("LORR_D2P_GLOBAL_PERIOD", 128));
	d2p_settings.ttl = std::max(1, env_int("LORR_D2P_TTL", 64));
	d2p_settings.stagger_buckets = std::max(1, env_int("LORR_D2P_STAGGER_BUCKETS", 32));
	d2p_settings.agent_cap = env_size("LORR_D2P_AGENT_CAP", 0);
}

bool policy_is(const std::string& value)
{
	load_d2p_settings();
	return d2p_settings.cache_policy == value;
}

bool policy_uses_ttl()
{
	return policy_is("ttl") || policy_is("ttl_cap");
}

bool policy_uses_cap()
{
	return policy_is("cap") || policy_is("ttl_cap");
}

bool dist2path_budget_available()
{
	load_d2p_settings();
	if (!d2p_settings.strict_deadline) return true;
	if (d2p_runtime.exhausted) return false;
	if (std::chrono::steady_clock::now() < d2p_runtime.deadline) return true;
	d2p_runtime.exhausted = true;
	d2p_runtime.fallbacks++;
	return false;
}

void drop_dist2path_storage(Dist2Path& dp)
{
	std::unordered_map<int, d2p>().swap(dp.dist2path);
	std::deque<d2p>().swap(dp.open);
}

void seed_dist2path_window(Dist2Path& dp, const Traj& path, int start_index)
{
	if (path.empty()) return;

	const int path_size = (int)path.size();
	const int seed_start = std::max(0, std::min(start_index, path_size - 1));
	const int seed_end = std::min(path_size, seed_start + GUIDE_PATH_HEADER_LEN);
	for (int i = seed_start; i < seed_end; i++){
		int loc = path[i];
		int togo = path_size - 1 - i;
		d2p entry(dp.label, loc, 0, togo);
		dp.open.emplace_back(entry);
		dp.dist2path.insert_or_assign(loc, entry);
	}
}

std::size_t dist2path_cache_size(const TrajLNS& lns)
{
	std::size_t total = 0;
	for (const Dist2Path& dp : lns.traj_dists) {
		total += dp.dist2path.size();
	}
	return total;
}

} // namespace



void init_neighbor(SharedEnvironment* env){
	global_neighbors.clear();
	global_neighbors.resize(env->rows * env->cols);
	global_reverse_neighbors.clear();
	global_reverse_neighbors.resize(env->rows * env->cols);
	for (int row=0; row<env->rows; row++){
		for (int col=0; col<env->cols; col++){
			int loc = row*env->cols+col;
			if (env->map[loc]==0){
				if (row>0 && env->map[loc-env->cols]==0 &&
					!Guardrail::instance().blocks_direction(loc, 3)){
					global_neighbors[loc].push_back(loc-env->cols);
				}
				if (row<env->rows-1 && env->map[loc+env->cols]==0 &&
					!Guardrail::instance().blocks_direction(loc, 1)){
					global_neighbors[loc].push_back(loc+env->cols);
				}
				if (col>0 && env->map[loc-1]==0 &&
					!Guardrail::instance().blocks_direction(loc, 2)){
					global_neighbors[loc].push_back(loc-1);
				}
				if (col<env->cols-1 && env->map[loc+1]==0 &&
					!Guardrail::instance().blocks_direction(loc, 0)){
					global_neighbors[loc].push_back(loc+1);
				}
			}
		}
	}

	for (int loc = 0; loc < (int)global_neighbors.size(); loc++){
		for (int next : global_neighbors[loc]){
			global_reverse_neighbors[next].push_back(loc);
		}
	}
};

void getReverseNeighborLocs(SharedEnvironment* env, const Neighbors* ns, std::vector<int>& neighbors, int location)
{
	neighbors.clear();
	if (ns == &global_neighbors && location >= 0 && location < (int)global_reverse_neighbors.size()){
		neighbors = global_reverse_neighbors[location];
		return;
	}

	int row = location / env->cols;
	int col = location % env->cols;
	int candidates[4] = {
		(col > 0) ? location - 1 : -1,
		(row > 0) ? location - env->cols : -1,
		(col < env->cols - 1) ? location + 1 : -1,
		(row < env->rows - 1) ? location + env->cols : -1,
	};
	for (int pred : candidates){
		if (pred >= 0 && validateMove(pred, location, env)){
			neighbors.push_back(pred);
		}
	}
}

void init_heuristics(SharedEnvironment* env){
	if (!global_heuristics_initialized){
		global_heuristics_initialized = true;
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
		auto it_src = ht.htable.find(source);
		if (it_src != ht.htable.end() && it_src->second < MAX_TIMESTEP) return it_src->second;

		std::vector<int> neighbors;
		int cost, diff;
		while (!ht.open.empty())
		{
			HNode curr = ht.open.front();
			ht.open.pop_front();


			getReverseNeighborLocs(env, ns, neighbors, curr.location);


			for (int next : neighbors)
			{
				cost = curr.value + 1;
				diff = curr.location - next;

				assert(next >= 0 && next < env->map.size());
				//set current cost for reversed direction

				auto it_next = ht.htable.find(next);
				if (it_next != ht.htable.end() && it_next->second <= cost)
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
	int m  = manhattanDistance(source, target, env);
	int dh = DHTable::instance().h(source, target);
	return m > dh ? m : dh;
}

void begin_dist2path_episode(SharedEnvironment* env, TimePoint episode_deadline)
{
	load_d2p_settings();
	d2p_runtime = D2PRuntime();
	d2p_runtime.timestep = d2p_episode_counter++;
	if (d2p_settings.strict_deadline) {
		d2p_runtime.episode_deadline =
			episode_deadline - std::chrono::milliseconds(d2p_settings.reserve_ms);
		d2p_runtime.deadline = d2p_runtime.episode_deadline;
	}
	else {
		d2p_runtime.episode_deadline = TimePoint::max();
		d2p_runtime.deadline = TimePoint::max();
	}
}

TimePoint get_dist2path_deadline()
{
	load_d2p_settings();
	return d2p_runtime.episode_deadline;
}

void set_dist2path_deadline(TimePoint deadline)
{
	load_d2p_settings();
	d2p_runtime.deadline = d2p_settings.strict_deadline ? deadline : TimePoint::max();
}

void finish_dist2path_episode(SharedEnvironment* env, TrajLNS& lns)
{
	load_d2p_settings();
	if (!d2p_settings.diag) return;
	if (d2p_runtime.timestep % d2p_settings.diag_every != 0 &&
		d2p_runtime.cache_resets == 0 &&
		!d2p_runtime.exhausted) {
		return;
	}
	std::cerr << "[D2P] episode=" << d2p_runtime.timestep
			  << " policy=" << d2p_settings.cache_policy
			  << " strict=" << (d2p_settings.strict_deadline ? 1 : 0)
			  << " exhausted=" << (d2p_runtime.exhausted ? 1 : 0)
			  << " calls=" << d2p_runtime.calls
			  << " fallbacks=" << d2p_runtime.fallbacks
			  << " cap_fallbacks=" << d2p_runtime.cap_fallbacks
			  << " pops=" << d2p_runtime.pops
			  << " edges=" << d2p_runtime.edges
			  << " resets=" << d2p_runtime.cache_resets
			  << " cache_entries=" << dist2path_cache_size(lns)
			  << "\n";
}



void init_dist_2_path(Dist2Path& dp, SharedEnvironment* env, Traj& path){
	drop_dist2path_storage(dp);
	dp.label++;
	dp.path_ptr = &path;
	dp.progress = 0;
	dp.last_reset_timestep = d2p_runtime.timestep;

	if (path.empty()){
		return;
	}

	// Seed only a short header window near the start of the path.
	// The window shifts forward as the agent advances (see try_shift_progress).
	seed_dist2path_window(dp, path, 0);
}

void reset_dist_2_path_cache(Dist2Path& dp, SharedEnvironment* env, Traj& path)
{
	const int preserved_progress = dp.progress;
	drop_dist2path_storage(dp);
	dp.label++;
	dp.path_ptr = &path;
	dp.progress = path.empty() ? 0 :
		std::max(0, std::min(preserved_progress, (int)path.size() - 1));
	dp.last_reset_timestep = d2p_runtime.timestep;
	seed_dist2path_window(dp, path, dp.progress);
	d2p_runtime.cache_resets++;
}

void apply_dist2path_cache_policy(TrajLNS& lns)
{
	load_d2p_settings();
	const std::string& policy = d2p_settings.cache_policy;
	if (policy == "none" || lns.env == nullptr) return;

	const int t = d2p_runtime.timestep;
	const bool do_global = policy == "global" && t > 0 && (t % d2p_settings.global_period == 0);
	for (int i = 0; i < lns.env->num_of_agents; i++) {
		if (lns.trajs[i].empty() || lns.traj_dists[i].empty()) continue;

		bool reset = do_global;
		if (!reset && policy_uses_ttl()) {
			const int last = lns.traj_dists[i].last_reset_timestep;
			if (last >= 0 &&
				t - last >= d2p_settings.ttl &&
				((t + i) % d2p_settings.stagger_buckets == 0)) {
				reset = true;
			}
		}
		if (!reset && policy_uses_cap() &&
			d2p_settings.agent_cap > 0 &&
			lns.traj_dists[i].dist2path.size() > d2p_settings.agent_cap) {
			reset = true;
		}

		if (reset) {
			reset_dist_2_path_cache(lns.traj_dists[i], lns.env, lns.trajs[i]);
		}
	}
}

void try_shift_progress(Dist2Path& dp, SharedEnvironment* env, int togo_returned){
	if (dp.path_ptr == nullptr) return;

	const int path_size = (int)dp.path_ptr->size();
	// entry_idx: index in path that the returned (cost,togo) hit refers to.
	int entry_idx = path_size - 1 - togo_returned;
	if (entry_idx <= dp.progress) return;

	int new_progress = entry_idx;
	int old_end = dp.progress + GUIDE_PATH_HEADER_LEN;
	int new_end = std::min(path_size, new_progress + GUIDE_PATH_HEADER_LEN);
	if (old_end < 0) old_end = 0;

	// Seed new header cells as zero-cost sources. Existing entries are NOT
	// invalidated; the BFS wave naturally prefers the new zero-cost seeds.
	Traj& path = *dp.path_ptr;
	for (int i = old_end; i < new_end; i++){
		int loc = path[i];
		int togo = path_size - 1 - i;
		d2p entry(dp.label, loc, 0, togo);
		dp.open.emplace_back(entry);
		dp.dist2path.insert_or_assign(loc, entry);
	}

	dp.progress = new_progress;
}

bool try_get_source_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns,
						   std::pair<int,int>& result)
{
	load_d2p_settings();
	d2p_runtime.calls++;
	if (!dist2path_budget_available()) {
		return false;
	}

	auto it_source = dp.dist2path.find(source);
	if (it_source != dp.dist2path.end() && it_source->second.label == dp.label && it_source->second.cost < MAX_TIMESTEP){
		int hit_togo = it_source->second.togo;
		try_shift_progress(dp, env, hit_togo);
		result = std::make_pair(it_source->second.cost, hit_togo);
		return true;
	}


	std::vector<int> neighbors;
	int cost;

	while (!dp.open.empty())
	{
		if (!dist2path_budget_available()) {
			return false;
		}
		if (policy_uses_cap() &&
			d2p_settings.agent_cap > 0 &&
			dp.dist2path.size() >= d2p_settings.agent_cap &&
			dp.path_ptr != nullptr) {
			reset_dist_2_path_cache(dp, env, *dp.path_ptr);
			d2p_runtime.cap_fallbacks++;
			return false;
		}
		d2p curr = dp.open.front();
		dp.open.pop_front();
		d2p_runtime.pops++;



		getReverseNeighborLocs(env, ns, neighbors, curr.id);

		for (int next_location : neighbors)
		{
			d2p_runtime.edges++;

			cost = curr.cost + 1;

			auto it_next = dp.dist2path.find(next_location);
			if (it_next != dp.dist2path.end() && it_next->second.label == dp.label && cost >= it_next->second.cost)
				continue;
			dp.open.emplace_back(dp.label,next_location,cost,curr.togo);
			dp.dist2path.insert_or_assign(next_location, d2p(dp.label,next_location,cost,curr.togo));

		}
		if (source == curr.id){
			try_shift_progress(dp, env, curr.togo);
			result = std::make_pair(curr.cost, curr.togo);
			return true;
		}
	}

	result = std::make_pair(MAX_TIMESTEP,0);
	return true;
}

bool try_get_dist_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns,
						 int& result)
{
	std::pair<int, int> dists;
	if (!try_get_source_2_path(dp, env, source, ns, dists)) {
		return false;
	}
	result = dists.first + dists.second;
	return true;
}

std::pair<int,int> get_source_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns)
{
	std::pair<int, int> result;
	if (!try_get_source_2_path(dp, env, source, ns, result)) {
		return std::make_pair(MAX_TIMESTEP, 0);
	}
	return result;
}

int get_dist_2_path(Dist2Path& dp, SharedEnvironment* env, int source, Neighbors* ns)
{

	int result;
	if (!try_get_dist_2_path(dp, env, source, ns, result)) {
		return MAX_TIMESTEP;
	}

	return result;
}



}

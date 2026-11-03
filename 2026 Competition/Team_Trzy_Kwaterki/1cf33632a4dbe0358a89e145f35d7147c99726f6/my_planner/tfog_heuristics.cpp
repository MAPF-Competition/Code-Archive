// FORK of default_planner/heuristics.cpp (utils/fork_tfog.py) — namespace TFOG, ours to modify.

#include "tfog_heuristics.h"
#include "lever_config.h"
#include <queue>
#include <map>
#include <unordered_set>
#include <cstdio>
#include <cstdlib>
#include <string>


namespace TFOG{

// std::vector<HeuristicTable> global_heuristictable; //TODO: Change this to unordered_map
std::unordered_map<int, HeuristicTable> global_heuristictable;
bool global_heuristics_initialized = false;
Neighbors global_neighbors;       // UNDIRECTED — heuristic/guide distances (admissible)
Neighbors global_neighbors_fwd;   // DIRECTIONAL move graph — one-way wrong-side edges deleted

// ---- UNIFIED ONE-WAY ANNOTATION --------------------------------------------
// Forbidden directed cell-moves, keyed u*MAP+v (the move u->v is a wall). This is
// the TFOG-path twin of the iron GeoPIBT/BlockOracle one-way (block_oracle.cpp):
// a one-way gap is DELETED from the move graph, so PIBT can neither move nor PUSH
// an agent through it the wrong way, and the (undirected, admissible) heuristic
// still routes A* to the correct gap. Two ways to populate the SAME set:
//
//   1. LORR_ONEWAY_FILE=<path>  (PRIMARY, any map) — explicit "from to" forbidden
//      directed moves. This is the IDENTICAL sidecar format the iron path reads,
//      so a single file + this one flag drives BOTH planner paths. Cells are
//      row*cols+col on THIS map's width.
//   2. LORR_ONEWAY  (no file, room-scale only) — auto-derive: split the map into a
//      4x4 room grid, and for each room-pair joined by >=2 gaps make each gap
//      one-way in opposite directions (single-gap pairs stay bidirectional).
//      LORR_ONEWAY_BITS = per-double-gap-pair orientation bitmask (searchable);
//      LORR_ONEWAY_PERM permutes the default in/out assignment.
//
// Unset/empty => empty set => global_neighbors_fwd == global_neighbors (exact no-op).
static std::unordered_set<long long> g_oneway_forbidden;

static void load_oneway_file(SharedEnvironment* env, const char* path){
	const long long MAP = (long long)env->map.size();
	std::FILE* fp = std::fopen(path, "r");
	if (!fp){ std::fprintf(stderr, "[oneway] LORR_ONEWAY_FILE=%s not found -> no-op\n", path); return; }
	int from, to, n = 0, bad = 0;
	while (std::fscanf(fp, "%d %d", &from, &to) == 2){
		if (from < 0 || from >= MAP || to < 0 || to >= MAP){ bad++; continue; }
		const int d = to - from;                              // only real orthogonal moves
		if (d == 1 || d == -1 || d == env->cols || d == -env->cols)
			g_oneway_forbidden.insert((long long)from * MAP + to), n++;
		else
			bad++;
	}
	std::fclose(fp);
	std::fprintf(stderr, "[oneway] TFOG loaded %d forbidden directed moves from %s (skipped %d non-adjacent)\n",
	             n, path, bad);
}

static void build_oneway_annotation(SharedEnvironment* env){
	g_oneway_forbidden.clear();
	// PRIMARY: explicit file from config — works on ANY map, same sidecar the iron path uses.
	std::string owf = lever_config::get_str("LORR_ONEWAY_FILE");
	if (!owf.empty()){ load_oneway_file(env, owf.c_str()); return; }
	// FALLBACK: auto-derive from room topology (room-scale maps only).
	if (!lever_config::get_int("LORR_ONEWAY")) return;
	const int H = env->rows, W = env->cols, GD = 4;
	const long long MAP = (long long)env->map.size();
	if (MAP > 5000) return;                       // room-scale maps only
	auto room  = [&](int loc){ int r=loc/W, c=loc%W; return (r*GD/H)*GD + (c*GD/W); };
	auto freec = [&](int loc){ return loc>=0 && loc<MAP && env->map[loc]==0; };
	std::map<std::pair<int,int>, std::vector<std::pair<int,int>>> pairs;
	for (int loc=0; loc<MAP; loc++){
		if (!freec(loc)) continue;
		int r=loc/W, c=loc%W;
		int nb[2] = { (c+1<W)?loc+1:-1, (r+1<H)?loc+W:-1 };
		for (int k=0;k<2;k++){ int m=nb[k]; if(m<0||!freec(m)) continue;
			int ra=room(loc), rb=room(m); if(ra==rb) continue;
			int x=std::min(ra,rb), y=std::max(ra,rb);
			int cellX=(ra==x)?loc:m, cellY=(ra==x)?m:loc;
			pairs[{x,y}].push_back({cellX,cellY}); }
	}
	static long long owbits = []{ const char* v=getenv("LORR_ONEWAY_BITS"); return v?strtoll(v,nullptr,0):(long long)-1; }();
	static int perm = []{ const char* v=getenv("LORR_ONEWAY_PERM"); return v?atoi(v):0; }();
	int dgp_idx = 0;
	for (auto& kv : pairs){
		auto& sps = kv.second;
		int ns=(int)sps.size();
		std::vector<int> comp(ns,-1); int ngaps=0;
		for (int i=0;i<ns;i++){
			if (comp[i]>=0) continue; comp[i]=ngaps; std::vector<int> stk{i};
			while(!stk.empty()){ int a=stk.back(); stk.pop_back();
				for (int b=0;b<ns;b++){ if(comp[b]>=0) continue;
					int dx=std::abs(sps[a].first - sps[b].first);
					if (dx==1 || dx==W){ comp[b]=ngaps; stk.push_back(b); } } }
			ngaps++;
		}
		if (ngaps < 2) continue;                  // single-gap pair: leave bidirectional
		int px=kv.first.first, py=kv.first.second;
		int pairhash = (perm>>1) ? ((px*31+py)*(perm>>1)) : 0;
		int pairbit = (owbits>=0) ? (int)((owbits>>dgp_idx)&1) : ((perm&1) + pairhash);
		for (int i=0;i<ns;i++){
			int cellX=sps[i].first, cellY=sps[i].second;
			bool allow_x_to_y = (((comp[i] + pairbit) & 1) == 0);
			if (allow_x_to_y) g_oneway_forbidden.insert((long long)cellY*MAP+cellX); // forbid y->x
			else              g_oneway_forbidden.insert((long long)cellX*MAP+cellY); // forbid x->y
		}
		dgp_idx++;
	}
	std::fprintf(stderr,"[oneway] TFOG auto-derive: pairs=%zu double_gap_pairs=%d forbidden_edges=%zu bits=%lld\n",
		pairs.size(), dgp_idx, g_oneway_forbidden.size(), owbits);
}

void init_neighbor(SharedEnvironment* env){
	build_oneway_annotation(env);
	const long long MAP = (long long)env->map.size();
	auto forbidden = [&](int u,int v){
		return !g_oneway_forbidden.empty()
		       && g_oneway_forbidden.count((long long)u*MAP+v) != 0;
	};
	// Same N,S,W,E push order as before, so when no one-way is active the directional
	// graph is byte-identical to the undirected one (PIBT tie-break RNG sequence
	// unchanged) — a hard no-op guarantee when the flags are off.
	global_neighbors.assign(env->rows * env->cols, std::vector<int>());
	global_neighbors_fwd.assign(env->rows * env->cols, std::vector<int>());
	for (int row=0; row<env->rows; row++){
		for (int col=0; col<env->cols; col++){
			int loc = row*env->cols+col;
			if (env->map[loc]!=0) continue;
			const int cand[4] = {
				row>0            ? loc-env->cols : -1,
				row<env->rows-1  ? loc+env->cols : -1,
				col>0            ? loc-1         : -1,
				col<env->cols-1  ? loc+1         : -1 };
			for (int k=0;k<4;k++){ int m=cand[k];
				if (m<0 || env->map[m]!=0) continue;
				global_neighbors[loc].push_back(m);                        // undirected (heuristic)
				if (!forbidden(loc,m)) global_neighbors_fwd[loc].push_back(m);  // directional (moves/guide)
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

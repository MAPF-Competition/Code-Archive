// FORK of default_planner/pibt.h (utils/fork_tfog.py) — namespace TFOG, ours to modify.

#ifndef TFOG_pibt_hpp
#define TFOG_pibt_hpp

#include <vector>
#include <list>
#include <unordered_set>
#include <tuple>
#include <cstdint>
#include "tfog_Types.h"
#include "tfog_utils.h"
#include "tfog_heuristics.h"
#include "tfog_TrajLNS.h"
#include "tfog_utils.h"





namespace TFOG{
// Global counters for heuristic calls within PIBT (defined in pibt.cpp)
extern std::uint64_t PIBT_CNT_get_dist_2_path;
extern std::uint64_t PIBT_CNT_get_heuristic;
extern std::uint64_t PIBT_CNT_manhattan;
int get_gp_h(TrajLNS& lns, int ai, int target);


bool causalPIBT(int curr_id, int higher_id,std::vector<State>& prev_states,
	 std::vector<State>& next_states,
      std::vector<int>& prev_decision, std::vector<int>& decision, 
	  std::vector<bool>& occupied,TrajLNS& lns
	  );


Action getAction(State& prev, State& next);

Action getAction(State& prev, int next_loc, SharedEnvironment* env);

bool moveCheck(int id, std::vector<bool>& checked,
		std::vector<DCR>& decided, std::vector<Action>& actions, std::vector<int>& prev_decision);
}
#endif

#ifndef OPTPLAN_BOS_HIGHWAY_V1_pibt_hpp
#define OPTPLAN_BOS_HIGHWAY_V1_pibt_hpp

#include <vector>
#include <list>
#include <unordered_set>
#include <tuple>
#include <cstdint>
#include <array>
#include "Types.h"
#include "utils.h"
#include "heuristics.h"
#include "TrajLNS.h"
#include "utils.h"





namespace OptPlanBosHighwayV1{
// Global counters for heuristic calls within PIBT (defined in pibt.cpp)
extern std::uint64_t PIBT_CNT_get_dist_2_path;
extern std::uint64_t PIBT_CNT_get_heuristic;
extern std::uint64_t PIBT_CNT_manhattan;
extern std::uint64_t PIBT_CNT_calls;
extern std::uint64_t PIBT_CNT_recursive_calls;
extern std::uint64_t PIBT_CNT_success;
extern std::uint64_t PIBT_CNT_fail;
extern std::uint64_t PIBT_CNT_successors;
int get_gp_h(TrajLNS& lns, int ai, int target);


bool causalPIBT(int curr_id, int higher_id,std::vector<State>& prev_states,
	 std::vector<State>& next_states,
      std::vector<int>& prev_decision, std::vector<int>& decision, 
	  std::vector<bool>& occupied,TrajLNS& lns,
      const std::vector<std::array<unsigned char, 4>>* forbidden_dirs = nullptr,
      const std::vector<int>* wait_penalties = nullptr
	  );


Action getAction(State& prev, State& next);

Action getAction(State& prev, int next_loc, SharedEnvironment* env);

bool moveCheck(int id, std::vector<bool>& checked,
		std::vector<DCR>& decided, std::vector<Action>& actions, std::vector<int>& prev_decision);
}
#endif

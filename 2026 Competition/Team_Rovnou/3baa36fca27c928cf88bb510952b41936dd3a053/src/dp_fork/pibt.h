
#ifndef DP_FORK_pibt_hpp
#define DP_FORK_pibt_hpp

#include <vector>
#include <list>
#include <unordered_set>
#include <tuple>
#include <cstdint>
#include "Types.h"
#include "utils.h"
#include "heuristics.h"
#include "TrajLNS.h"
#include "utils.h"
#include "tiebreak_rng.h"
#include "portal_route_guidance.h"





#include "dp_common.h"

namespace DPFork{
// Global counters for heuristic calls within PIBT (defined in pibt.cpp)
extern std::uint64_t PIBT_CNT_get_dist_2_path;
extern std::uint64_t PIBT_CNT_get_heuristic;
extern std::uint64_t PIBT_CNT_manhattan;
int get_gp_h(TrajLNS& lns, int ai, int target);


// ERRAND LOOK-THROUGH (errand_lookthrough.h, LORR_ERRAND_LOOKTHROUGH): the
// optional per-rollout `task_override` steers an agent that reached its front
// goal mid-rollout toward its next errand. nullptr (the OFF default) takes the
// exact incumbent code path = byte-identical. override[curr_id] >= 0 swaps the
// steering target and forces the dist_seal-safe fallback heuristic (no per-goal
// table churn / lazy BFS).
bool causalPIBT(int curr_id, int higher_id,std::vector<State>& prev_states,
	 std::vector<State>& next_states,
      std::vector<int>& prev_decision, std::vector<int>& decision,
	  std::vector<bool>& occupied,TrajLNS& lns, TiebreakSource& tb,
	  const std::vector<int>* task_override = nullptr,
	  const PortalRoutes::Catalog* portal_catalog = nullptr,
	  const std::vector<int>* portal_selection = nullptr,
	  const std::vector<int>* portal_cursor = nullptr,
	  int depth = 0
	  );


Action getAction(State& prev, State& next);

Action getAction(State& prev, int next_loc, SharedEnvironment* env);

bool moveCheck(int id, std::vector<bool>& checked,
		std::vector<DCR>& decided, std::vector<Action>& actions, std::vector<int>& prev_decision);
}
#endif

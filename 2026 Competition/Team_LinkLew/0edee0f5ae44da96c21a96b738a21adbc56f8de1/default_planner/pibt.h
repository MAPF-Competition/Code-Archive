

#ifndef pibt_hpp
#define pibt_hpp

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

namespace DefaultPlanner{
extern std::uint64_t PIBT_CNT_get_dist_2_path;
extern std::uint64_t PIBT_CNT_get_heuristic;
extern std::uint64_t PIBT_CNT_manhattan;
int get_gp_h(TrajLNS& lns, int ai, int target);

bool causalPIBT(int curr_id, int higher_id,std::vector<State>& prev_states,
	 std::vector<State>& next_states,
      std::vector<int>& prev_decision, std::vector<int>& decision, 
	  std::vector<bool>& occupied, TrajLNS& lns);

Action getAction(State& prev, State& next);
Action getAction(State& prev, int next_loc, SharedEnvironment* env);
bool moveCheck(int id, std::vector<bool>& checked,
		std::vector<DCR>& decided, std::vector<Action>& actions, std::vector<int>& prev_decision);

// ── CS-PIBT: Collision Shield additions ──
// Detects edge conflicts (swap) and vertex conflicts between planned actions,
// resolves them using priority-based waiting.
void cs_pibt_resolve_conflicts(
    SharedEnvironment* env,
    std::vector<Action>& actions,
    std::vector<DCR>& decided,
    std::vector<int>& prev_decision,
    const std::vector<double>& priorities);

// ── Lightweight SSC: local communication / congestion awareness ──
// Computes per-agent local congestion score (number of nearby agents
// within a communication radius). The planner can use this to adjust
// priorities or guide path selection.
void ssc_compute_congestion(
    SharedEnvironment* env,
    std::vector<double>& congestion_scores,
    int comm_radius = 3);

}

#endif

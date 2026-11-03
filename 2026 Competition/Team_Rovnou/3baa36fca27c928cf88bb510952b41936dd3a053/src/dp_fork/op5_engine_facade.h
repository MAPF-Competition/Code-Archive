#pragma once
// F5 --- the FRAMEWORK FACADE declaration for the op5 engine. planner.cpp
// includes THIS header (never op5_engine.h directly) so the framework `::Action`
// symbol used by the swap-point signature never collides with a
// `using namespace DPFork::Op5` in the framework-free unit tests.
//
// The production refiner calls plan_candidate() after the incumbent rollout.
// It builds fleet nodes from env (current cell/ori/goal), ranks with get_gp_h,
// and returns an equal-length candidate block without claiming executor reach.
// planner.cpp keeps the incumbent unless replay proves a feasible strict
// improvement, then emits the accepted candidate's [OP5] receipt. env is never
// mutated.

#include <chrono>
#include <vector>

#include "op5_engine.h"  // the framework-free core (run/EngineConfig/EngineResult)

// Forward declarations only -- no framework header is pulled in here. `enum
// Action : int;` is an OPAQUE enum declaration (a complete type of known size),
// so std::vector<::Action> is instantiable without inc/common.h.
class SharedEnvironment;
namespace DefaultPlanner {
class TrajLNS;
}
enum Action : int;  // ::Action (inc/common.h): FW=0, CR=1, CCR=2, W=3

namespace DPFork {
namespace Op5 {

// Build one complete OP5 candidate without publishing an executor-reach
// receipt. The caller owns incumbent comparison and may emit `funnel` only
// after the candidate is actually adopted.
bool plan_candidate(
    std::vector<std::vector<::Action>>& candidate, Op5Funnel& funnel,
    SharedEnvironment* env, int num_steps,
    const std::vector<int>& dummy_goals,
    DefaultPlanner::TrajLNS* trajLNS,
    const std::chrono::steady_clock::time_point& episode_deadline);

// Legacy standalone facade retained for framework callers outside the random
// refiner. COMPLETE-OR-REFUSE; env read-only; emits only its published result.
void plan(std::vector<std::vector<::Action>>& actions, SharedEnvironment* env,
          int num_steps, const std::vector<int>& dummy_goals,
          DefaultPlanner::TrajLNS* trajLNS,
          const std::chrono::steady_clock::time_point& episode_deadline);

}  // namespace Op5
}  // namespace DPFork

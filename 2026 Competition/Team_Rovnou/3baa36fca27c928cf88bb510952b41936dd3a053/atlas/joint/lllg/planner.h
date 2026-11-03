#pragma once
// THE END-TO-END, DEFAULT-OFF ENTRY to the windowed LaCAM + Local Guidance port
// (plan section P7). Framework-FREE: stdlib + atlas headers only.
//
// WHAT IT DOES, IN ONE SENTENCE. It reconciles the previously accepted plan into
// per-robot warm-start seeds, runs the bounded windowed LaCAM search over the ONE
// Atlas causalPIBT, and -- only when that search returns a COMPLETE certified
// prefix -- hands the controller a PibtPlan to publish and the accepted seed for
// the next window.
//
// WHY THE RESULT CARRIES BOTH A PLAN AND A LEDGER. A plan the fleet runs and a
// plan nobody adopts are different facts, and this campaign has repeatedly read
// one as the other. So complete==true is the ONLY signal that the plan is a
// publication; on every other path the plan is empty (steps==0) and the
// controller's own publication gate refuses it by construction, the outcome NAMES
// the bound that produced it, and NO seed is minted -- a plan nobody published is
// not evidence about the fleet.
//
// WHY CONTINUITY IS NOT ENGAGEMENT. When the search certifies no complete edge the
// controller runs the EXISTING pibt_rollout, and that window is booked kContinuity
// with ZERO action slots. A mechanism credited with the plan its fallback produced
// is a mechanism that can never be killed, so record_continuity() adds no slots.
#include <cstdint>
#include <string>
#include <vector>

#include "../../core/action.h"       // Act
#include "../../core/agent_size.h"   // AgentSize
#include "../../core/robot_state.h"  // RobotState
#include "../../geom/box_motion.h"   // GridView
#include "../../runtime/deadline.h"  // Deadline
#include "../goal_distance.h"        // GoalDistance
#include "../pibt.h"                 // PibtPlan, PibtCaps, PibtTelemetry
#include "telemetry.h"               // LllgTelemetry
#include "types.h"                   // SmallLllgProfile, LllgOutcome
#include "warm_start.h"              // AcceptedLllgSeed

namespace atlas {

// The immutable planning request for ONE window. Every per-robot vector covers the
// fleet exactly; a ragged request is a caller bug the warm start and the search
// refuse with std::invalid_argument, never a silent partial plan.
struct SmallLllgRequest {
    long long generation_id = -1;
    std::vector<RobotState> states;
    std::vector<int> goal_cell;
    std::vector<std::uint64_t> residual_digest;
    std::vector<int> priority_order;
};

// The controller consumes exactly these. `complete` is the whole point: only a
// complete result is a publication, and only a publication mints `next_seed`.
struct SmallLllgResult {
    PibtPlan plan;
    bool complete = false;
    LllgTelemetry tel;
    LllgOutcome outcome = LllgOutcome::kDisabled;
    AcceptedLllgSeed next_seed;
};

// Reconcile `seed`, run the bounded search, and reconstruct a publishable PibtPlan.
// The CALLER owns dist.begin_window (LLLG spends the planner's budget, it does not
// grant itself one): this never calls begin_window. On an expired Tier::Improve the
// first thing it does is refuse -- empty plan, outcome kDeadline, invalid seed.
SmallLllgResult small_lllg_plan(const SmallLllgRequest& req, const AcceptedLllgSeed& seed,
                                const GridView& grid, AgentSize agent_size,
                                const SmallLllgProfile& profile, const PibtCaps& caps,
                                GoalDistance& dist, const Deadline& deadline);

// Book a continuity window: kContinuity + continuity_uses, ZERO action slots, still
// closes(). The fallback's plan is not LLLG's plan.
void record_continuity(LllgTelemetry& tel);

// The initialization/eligibility receipt (plan section 8). A REQUEST is not
// engagement: `requested` and `active` are printed independently precisely so a run
// cannot be claimed for a mechanism whose map resolved it off.
std::string small_lllg_banner(bool requested, bool active, const char* reason,
                              const char* profile);

}  // namespace atlas

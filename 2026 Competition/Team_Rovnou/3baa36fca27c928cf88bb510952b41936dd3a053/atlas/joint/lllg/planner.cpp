#include "planner.h"

#include <utility>

#include "../../geom/action_tube.h"  // TubeState, next_state
#include "lacam_search.h"            // LacamSearch, LllgSearchInput/Result
#include "local_guidance.h"          // GuidanceSeed

namespace atlas {
namespace {

// ONE FULL ACTION SLOT of the tube model -- counter_max applications of the one-tick
// transition, exactly as pibt.cpp advance_action and the executor advance a robot. The
// hold ledger below classifies the state BEFORE each action, so the replay must land on
// the same boundaries the joint layer decided from.
TubeState advance_slot(const TubeState& s, Act a, int cols) {
    TubeState out = s;
    for (int i = 0; i < s.counter_max; ++i) out = next_state(out, a, cols);
    return out;
}

// Does a strictly closer FREE neighbour of `own` exist, given the goal field? This is the
// only query in the hold ledger, and it distinguishes the joint layer's problem
// (held_contended: a better cell existed and the robot did not get it) from the route's
// (held_no_better_cell: the distance bound sees no way forward). Neighbours are the fixed
// 4-neighbourhood the field itself uses; a wall or an out-of-window answer is simply not
// closer.
bool closer_neighbour_exists(const GridView& grid, GoalDistance& dist, int goal, int own,
                             int h_own) {
    const int rows = grid.rows;
    const int cols = grid.cols;
    const int r = own / cols;
    const int c = own % cols;
    const int dr[4] = {0, 1, 0, -1};
    const int dc[4] = {1, 0, -1, 0};
    for (int k = 0; k < 4; ++k) {
        const int nr = r + dr[k];
        const int nc = c + dc[k];
        if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
        const int nb = nr * cols + nc;
        if ((*grid.map)[static_cast<std::size_t>(nb)] == 1) continue;  // a wall is not a way out
        const int nd = dist.distance(goal, nb);
        if (nd >= GoalDistance::kUnreachable) continue;  // kUnreachable / kUnknown: not closer
        if (nd < h_own) return true;
    }
    return false;
}

// RE-DERIVE the hold ledger from the SELECTED plan, so the [ATLAS:HOLD] conservation law
// closes on an LLLG window exactly as it does on a pibt_rollout window: moved + the four
// held_* buckets == steps * robots. The search already ran pibt_step per edge, but its
// per-edge PibtTelemetry omits the robots a low-level constraint pre-claimed (the solve
// loop skips them), so summing edges would not cover the fleet. This instead classifies
// every robot-slot of the ACTUAL published plan -- a truthful post-hoc account of the plan
// the fleet will run, never a second solve -- so the equality holds whatever the search
// branched into. The classification mirrors pibt.cpp record_outcome for the published
// action: a motion is a move; a wait is bucketed by the robot's real goal situation.
// The ledger is marked derived=true: its held_contended is FIELD-based ("a strictly
// closer free neighbour existed"), which is NOT the solver's in-decision definition,
// and the [ATLAS:HOLD] hold_src token keeps the two apart (N0d).
//
// N0a (S3b GAP1): the SAME slot-0 classification, per robot, is the joint layer's M0
// verdict -- kPlanned for a first-slot motion, else the bucket's disposition twin.
// Without this the controller's pre-seeded kNoRoute survived every LLLG window and the
// M0 no_route share was a constant artifact, not a measurement.
PibtTelemetry derive_hold_ledger(const std::vector<std::vector<Act>>& actions,
                                 const std::vector<RobotState>& states,
                                 const std::vector<int>& goal_cell, GoalDistance& dist,
                                 const GridView& grid, int depth,
                                 std::vector<PlanDisposition>& disposition) {
    PibtTelemetry pt;
    pt.derived = true;  // N0d: this ledger is re-derived from the plan, not solver-recorded
    pt.steps = depth;
    const std::size_t n = states.size();
    disposition.assign(n, PlanDisposition::kNoErrand);
    for (std::size_t i = 0; i < n; ++i) {
        TubeState s = states[i].to_tube_state();
        const int goal = goal_cell[i];
        for (int slot = 0; slot < depth; ++slot) {
            const Act a = actions[i][static_cast<std::size_t>(slot)];
            const int own = s.location;
            if (is_motion(a)) {
                ++pt.moved;
                if (slot == 0) disposition[i] = PlanDisposition::kPlanned;
            } else if (goal < 0) {
                ++pt.held_no_errand;
                if (slot == 0) disposition[i] = PlanDisposition::kNoErrand;
            } else {
                const int h_own = dist.distance(goal, own);
                if (h_own == 0) {
                    ++pt.held_at_errand;
                    if (slot == 0) disposition[i] = PlanDisposition::kAtErrand;
                } else if (h_own < GoalDistance::kUnreachable &&
                           closer_neighbour_exists(grid, dist, goal, own, h_own)) {
                    ++pt.held_contended;
                    // A better cell existed and the robot did not get it: the joint
                    // layer's hold, in M0 terms.
                    if (slot == 0) disposition[i] = PlanDisposition::kHeld;
                } else {
                    ++pt.held_no_better_cell;
                    // Nothing is closer: the honest M0 label is the ROUTE's bucket.
                    if (slot == 0) disposition[i] = PlanDisposition::kNoRoute;
                }
            }
            s = advance_slot(s, a, grid.cols);
        }
    }
    return pt;
}

// The refusal shape shared by the deadline and the no-complete-path exits: an EMPTY plan
// (steps==0) so the controller's publication gate refuses it, and NO seed.
SmallLllgResult refuse(std::size_t fleet, LllgOutcome outcome, LllgTelemetry tel) {
    SmallLllgResult out;
    out.complete = false;
    out.outcome = outcome;
    out.tel = std::move(tel);
    out.plan.actions.assign(fleet, std::vector<Act>{});
    out.plan.telemetry.steps = 0;  // the publication gate refuses it by construction
    return out;                    // next_seed stays invalid (generation_id == -1)
}

}  // namespace

void record_continuity(LllgTelemetry& tel) {
    // ZERO action slots: the fallback's plan is not LLLG's plan, and a mechanism credited
    // with what its fallback produced can never be killed. The ledger still closes because
    // nothing is added to any conservation ladder.
    tel.record(LllgOutcome::kContinuity);
    tel.continuity_uses += 1;
}

std::string small_lllg_banner(bool requested, bool active, const char* reason,
                              const char* profile) {
    std::string out = "atlas_small_lllg=";
    out += requested ? "on" : "off";
    out += " atlas_small_lllg_active=";
    out += active ? "1" : "0";
    out += " atlas_small_lllg_reason=";
    out += (reason != nullptr ? reason : "disabled");
    out += " atlas_small_lllg_profile=";
    // The fallback DERIVES the registered default's name instead of hardcoding it, so a
    // profile rename (S3b: h5_phi8_m1 -> h5_phi8_m1_mg) can never leave a stale label here.
    out += (profile != nullptr ? profile : SmallLllgProfile{}.name());
    return out;
}

SmallLllgResult small_lllg_plan(const SmallLllgRequest& req, const AcceptedLllgSeed& seed,
                                const GridView& grid, AgentSize agent_size,
                                const SmallLllgProfile& profile, const PibtCaps& caps,
                                GoalDistance& dist, const Deadline& deadline) {
    const std::size_t fleet = req.states.size();

    // THE DEADLINE IS THE FIRST GATE (plan 6.5). LLLG holds Tier::Improve and nothing above
    // it: if that tier can no longer start there is no budget to plan in, and the previously
    // accepted generation must stay untouched. Refuse before any work.
    if (!deadline.may_start(Tier::Improve)) {
        LllgTelemetry tel;
        tel.record(LllgOutcome::kDeadline);
        ++tel.deadline_cuts[static_cast<std::size_t>(LllgStage::kHighLevel)];
        return refuse(fleet, LllgOutcome::kDeadline, std::move(tel));
    }

    // 1. WARM START (plan 5.6): reconcile the accepted seed against the fleet as it stands
    // now, then turn each reusable per-robot suffix into a GuidanceSeed the root guidance
    // roots on. Only the ROOT seeds from the previous plan; every deeper node seeds from its
    // parent, inside the search.
    const WarmStartResult ws =
        warm_start(seed, req.states, req.goal_cell, req.residual_digest, profile, grid);
    std::vector<GuidanceSeed> root_seeds;
    for (std::size_t r = 0; r < fleet; ++r) {
        if (ws.seed[r].empty()) continue;  // no reusable suffix: this robot plans from scratch
        GuidanceSeed gs;
        gs.robot = static_cast<int>(r);
        gs.goal_cell = req.goal_cell[r];
        gs.root = BoundaryState(req.states[r].cell(), req.states[r].orientation());
        gs.actions = ws.seed[r];
        root_seeds.push_back(std::move(gs));
    }

    // 2. THE BOUNDED WINDOWED LaCAM SEARCH. It certifies every edge; the caller owns the
    // GoalDistance budget, so run() never calls begin_window.
    LllgSearchInput input;
    input.states = req.states;
    input.goal_cell = req.goal_cell;
    input.priority_order = req.priority_order;
    input.root_seeds = std::move(root_seeds);

    LacamSearch search(grid, agent_size, profile, caps);
    const LllgSearchResult r = search.run(input, dist, deadline);

    // 3. NO COMPLETE CERTIFIED PREFIX. depth 0 means nothing was certified: the plan is empty
    // and continuity is the only path. The outcome NAMES the bound that left it empty.
    if (r.depth == 0) {
        const LllgOutcome outcome =
            r.cuts.deadline ? LllgOutcome::kDeadline : LllgOutcome::kNoCompletePath;
        return refuse(fleet, outcome, r.telemetry);
    }

    // 4. A COMPLETE, CERTIFIED PREFIX. Reconstruct the PibtPlan the controller publishes and
    // mint the accepted seed for the next window.
    SmallLllgResult out;
    out.complete = true;
    out.outcome = LllgOutcome::kSelected;
    out.tel = r.telemetry;
    // A publication publishes exactly what the high level selected. The search set
    // selected_slots; this books the publication so selected == published >= accepted.
    out.tel.published_slots = out.tel.selected_slots;

    out.plan.actions = r.actions;
    out.plan.predicted = r.predicted;
    out.plan.telemetry = derive_hold_ledger(r.actions, req.states, req.goal_cell, dist, grid,
                                            r.depth, out.plan.disposition);
    // N0b (S3b GAP2): surface the IN-SEARCH PIBT counters. successor_generator.cpp
    // already merged them into LllgTelemetry; without this copy the [ATLAS:PIBT] line
    // read all-zero on exactly the windows under investigation. rot_* stay zero on
    // purpose: they are not collected in-search, and a zero that means "not measured"
    // must never impersonate a measurement.
    out.plan.telemetry.nodes = out.tel.pibt_nodes;
    out.plan.telemetry.pushes = out.tel.pibt_pushes;
    out.plan.telemetry.demoted_by_certificate = out.tel.certificate_demotions;

    out.next_seed.generation_id = req.generation_id;
    out.next_seed.profile_hash = profile.hash();
    out.next_seed.schedule = r.actions;
    out.next_seed.root = req.states;
    out.next_seed.goal_cell = req.goal_cell;
    out.next_seed.residual_digest = req.residual_digest;
    return out;
}

}  // namespace atlas

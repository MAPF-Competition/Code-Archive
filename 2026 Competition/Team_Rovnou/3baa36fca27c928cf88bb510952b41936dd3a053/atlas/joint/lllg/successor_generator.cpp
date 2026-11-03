#include "successor_generator.h"

#include <stdexcept>

#include "../../exec/certificate.h"  // certify -- the ONLY safety authority
#include "../../geom/action_tube.h"  // next_state: ONE tick of the tube model

namespace atlas {
namespace {

// ONE FULL ACTION SLOT. The executor advances an action over counter_max ticks and the
// planner's own rollout does exactly this (pibt.cpp advance_action); a search that advanced a
// single TICK would branch on states the fleet is never at a boundary in, and every
// certificate below it would be about a configuration that does not exist.
TubeState advance_slot(const TubeState& s, Act a, int cols, int d) {
    TubeState out = s;
    for (int i = 0; i < d; ++i) out = next_state(out, a, cols);
    return out;
}

void require(bool ok, const char* what) {
    if (!ok) throw std::invalid_argument(what);
}

}  // namespace

void SuccessorTelemetry::merge_into(LllgTelemetry& out) const {
    out.successors_requested += requested;
    out.successors_certified += certified;
    out.low_level_constraints_rejected += refused_invalid_constraint;
    out.deadline_cuts[static_cast<std::size_t>(LllgStage::kSuccessor)] += refused_deadline;
    out.guided_first_choices_requested += guided_first_choices_requested;
    out.guided_first_choices_certified += guided_first_choices_certified;
    out.rankings_changed_by_guidance += rankings_changed_by_guidance;
    out.certificate_demotions += certificate_demotions;
    out.pibt_calls += pibt_calls;
    out.pibt_nodes += pibt_nodes;
    out.pibt_pushes += pibt_pushes;
}

SuccessorGenerator::SuccessorGenerator(GridView grid, AgentSize agent_size, PibtCaps caps,
                                       bool motion_only_guidance)
    : grid_(grid),
      agent_size_(agent_size),
      caps_(caps),
      motion_only_guidance_(motion_only_guidance) {}

Successor SuccessorGenerator::refuse_(SuccessorRefusal why, SuccessorTelemetry& tel) const {
    switch (why) {
        case SuccessorRefusal::kInvalidConstraint: ++tel.refused_invalid_constraint; break;
        case SuccessorRefusal::kDeadline: ++tel.refused_deadline; break;
        case SuccessorRefusal::kUncertified: ++tel.refused_uncertified; break;
        case SuccessorRefusal::kNone: break;
    }
    Successor s;
    s.produced = false;
    s.refusal = why;
    return s;  // every vector stays EMPTY: a refusal never leaves a half-fleet behind
}

void SuccessorGenerator::validate_(const std::vector<RobotState>& states,
                                   const std::vector<char>& arrived,
                                   const std::vector<int>& goal_cell,
                                   const std::vector<int>& priority_order,
                                   const std::vector<GuidancePath>& guidance,
                                   const std::vector<int>& forced_cell) const {
    const std::size_t n = states.size();
    require(arrived.size() == n, "SuccessorGenerator: arrived does not cover the fleet");
    require(goal_cell.size() == n, "SuccessorGenerator: goal_cell does not cover the fleet");
    require(priority_order.size() == n, "SuccessorGenerator: priority_order is not a permutation");
    require(guidance.empty() || guidance.size() == n,
            "SuccessorGenerator: guidance neither absent nor fleet-sized");
    require(forced_cell.empty() || forced_cell.size() == n,
            "SuccessorGenerator: forced_cell neither absent nor fleet-sized");
    for (const RobotState& s : states) {
        require(s.counter_max() > 0, "SuccessorGenerator: an action of zero ticks cannot advance");
    }
}

// The tree validated this node against the configuration it was BUILT for; a node reached by
// another path may pin a claim THIS fleet cannot execute. An impossible node is dropped whole --
// never partially honoured, and never relaxed to a wait, because a wait the search believes was
// a forced move is a lie it will build a subtree on and prune forever.
bool SuccessorGenerator::constraint_is_executable_(const std::vector<RobotState>& states,
                                                   const std::vector<int>& forced_cell) const {
    for (std::size_t i = 0; i < forced_cell.size(); ++i) {
        const int c = forced_cell[i];
        if (c < 0) continue;
        if (!valid_forced_claim(grid_, states, static_cast<int>(i), c)) return false;
    }
    return true;
}

void SuccessorGenerator::build_guided_view_(const std::vector<GuidancePath>& guidance,
                                            std::vector<int>& preferred,
                                            std::vector<int>& guided_action,
                                            SuccessorTelemetry& tel) const {
    if (guidance.empty()) return;  // absent, and therefore not allocated: the default-OFF shape
    const std::size_t n = guidance.size();
    preferred.assign(n, -1);
    guided_action.assign(n, to_int(Act::NA));
    for (std::size_t i = 0; i < n; ++i) {
        const GuidancePath& g = guidance[i];
        if (g.steps.empty()) continue;
        const int claimed = g.first_claimed_cell();
        // N1 (S3b, the proven X2 arm): a stay never becomes a claim. Only Act::W ever claims
        // the robot's own cell (guidance_search.cpp), so requiring a REAL cell that DIFFERS
        // from the path root silences exactly wait/terminal-hold advice while keeping FW and
        // rotation advice. The guard reads the CLAIM, not the action label: a claim on the
        // own cell is a stay whatever it is called. Silence, not a claim -- an own-cell
        // preference would let the guide_miss-over-h sort execute "stay" over every strictly
        // closer neighbour, collapse the push/follow chains, and ratchet the fleet into
        // jammed corridors (measured: ON motion share 0.487 -> 0.947 with this guard).
        if (motion_only_guidance_ && (claimed < 0 || claimed == g.root.cell())) continue;
        preferred[i] = claimed;
        guided_action[i] = to_int(g.steps[0].requested_action);
        // Only a claim PIBT can be told about was requested of it. A rotation with no cell to
        // turn toward reports -1, and counting that as a request would inflate the engagement
        // counter with asks nobody ever made.
        if (preferred[i] >= 0) ++tel.guided_first_choices_requested;
    }
}

void SuccessorGenerator::advance_fleet_(const std::vector<RobotState>& states,
                                        const std::vector<char>& arrived,
                                        const std::vector<int>& goal_cell,
                                        const std::vector<int>& preferred,
                                        const std::vector<int>& guided_action, Successor& out,
                                        SuccessorTelemetry& tel) const {
    const std::size_t n = states.size();
    out.arrived = arrived;
    out.child.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        const RobotState& s = states[i];
        const Act a = out.actions[i];
        const TubeState after = advance_slot(s.to_tube_state(), a, grid_.cols, s.counter_max());
        out.child.push_back(
            RobotState::from_tube_state(after, s.robot_id(), s.delay_min(), s.delay_max(),
                                        s.in_delay()));

        if (is_motion(a)) ++out.receipt.motions;
        if (a == Act::W) ++out.waits;
        if (a == Act::CR || a == Act::CCR) ++out.rotations;

        // Section 5.3: reaching the CURRENT errand marks the robot arrived for the rest of the
        // search, and it STAYS arrived even if a later node pushes it off. The errand itself
        // never changes here -- this search has no interface through which a future task could
        // arrive, and inventing one is a STOP condition.
        if (goal_cell[i] >= 0 && out.child[i].cell() == goal_cell[i]) out.arrived[i] = 1;
        if (out.arrived[i] != 0) ++out.arrived_count;

        // A guided first choice is CERTIFIED when the action guidance ASKED FOR is the action
        // that survived. Scoring the surviving CLAIM instead would count a robot whose motion the
        // certificate demoted, which is the opposite of what the counter is for.
        if (!guided_action.empty() && preferred[i] >= 0 && guided_action[i] == to_int(a)) {
            ++tel.guided_first_choices_certified;
        }
    }
}

bool SuccessorGenerator::certify_edge_(const std::vector<RobotState>& states,
                                       const std::vector<Act>& certified,
                                       CertificateReceipt& receipt) const {
    std::vector<AgentState> prev;
    prev.reserve(states.size());
    for (const RobotState& s : states) prev.push_back(s.to_tube_state());

    const Certificate cert = certify(grid_, prev, certified, agent_size_);
    if (!cert.fixed_point_verified || cert.certified != certified || cert.dropped != 0) {
        return false;
    }
    receipt.verified = true;
    receipt.rounds = cert.rounds;
    receipt.dropped = cert.dropped;
    return true;
}

Successor SuccessorGenerator::generate(const std::vector<RobotState>& states,
                                       const std::vector<char>& arrived,
                                       const std::vector<int>& goal_cell,
                                       const std::vector<int>& priority_order,
                                       const std::vector<GuidancePath>& guidance,
                                       const std::vector<int>& forced_cell, GoalDistance& dist,
                                       const Deadline& deadline, int step_id,
                                       SuccessorTelemetry& tel) {
    validate_(states, arrived, goal_cell, priority_order, guidance, forced_cell);
    const std::size_t n = states.size();
    ++tel.requested;

    // THE ONE BUDGET (plan 6.5). LLLG holds Tier::Improve and nothing above it: it may not
    // consume the publication margin, so the poll happens BEFORE the work, not after.
    if (!deadline.may_start(Tier::Improve)) return refuse_(SuccessorRefusal::kDeadline, tel);
    if (!constraint_is_executable_(states, forced_cell)) {
        return refuse_(SuccessorRefusal::kInvalidConstraint, tel);
    }

    std::vector<int> preferred;
    std::vector<int> guided_action;
    build_guided_view_(guidance, preferred, guided_action, tel);
    const GuidedPreferenceView guided_view{preferred.empty() ? nullptr : &preferred};
    const ForcedClaimView forced_view{forced_cell.empty() ? nullptr : &forced_cell};

    Successor out;
    PibtTelemetry pt;  // FRESH: pibt_step's deadline/budget flags are sticky, and this call's
                       // verdict may not inherit an earlier call's.
    std::vector<PibtRobot> demands(n);
    for (std::size_t i = 0; i < n; ++i) demands[i].goal_cell = goal_cell[i];

    const std::vector<Act> certified = pibt_step(
        states, demands, priority_order, grid_, agent_size_, caps_, pt, dist, step_id,
        /*guide=*/nullptr, /*disposition=*/nullptr, /*guide_everywhere=*/false, /*lanes=*/nullptr,
        &deadline, /*claims=*/nullptr, preferred.empty() ? nullptr : &guided_view,
        forced_cell.empty() ? nullptr : &forced_view, &out.witness);

    tel.pibt_calls += 1;
    tel.pibt_nodes += pt.nodes;
    tel.pibt_pushes += pt.pushes;

    // A CUT STEP IS NOT A JOINT DECISION. The robots the clock never reached are holding because
    // nobody looked at them, not because a search chose it -- so the vector is complete-LOOKING
    // and nobody planned it. It is discarded, not stored.
    if (pt.deadline_hit) return refuse_(SuccessorRefusal::kDeadline, tel);

    if (!certify_edge_(states, certified, out.receipt)) {
        return refuse_(SuccessorRefusal::kUncertified, tel);
    }
    out.receipt.demotions = pt.demoted_by_certificate;
    tel.certificate_demotions += pt.demoted_by_certificate;
    tel.forced_honoured += out.witness.forced_honoured;
    tel.forced_rejected += out.witness.forced_rejected;
    tel.rankings_changed_by_guidance += out.witness.guided_changed_order;

    out.actions = certified;
    advance_fleet_(states, arrived, goal_cell, preferred, guided_action, out, tel);

    out.produced = true;
    ++tel.certified;
    return out;
}

}  // namespace atlas

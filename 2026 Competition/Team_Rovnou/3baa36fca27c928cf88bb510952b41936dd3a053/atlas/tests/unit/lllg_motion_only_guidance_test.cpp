// N1 (S3b): THE MOTION-ONLY GUIDED VIEW -- the shipped form of the proven X2 arm.
// Framework-FREE: stdlib + atlas headers only.
//
// THE DEFECT THIS PINS. LLLG guidance mass-produces wait-advice; a first-slot W claims
// the robot's OWN cell; the guide_miss-above-h sort in PIBT then executes "stay" over
// every strictly closer neighbour; push/follow chains collapse and the fleet ratchets
// into jammed corridors (measured: ON motion share 0.487, goals 101 of OFF 185).
// Silencing exactly the stay-advice channel (arm X2) removed the ratchet: motion share
// 0.947, goals 173.
//
// THE CONTRACT. With profile.motion_only_guidance (default ON), the guided view hands
// PIBT a preference ONLY when the guidance first step claims a REAL cell (>= 0) that
// DIFFERS from the path root cell. Only Act::W ever claims the robot's own cell
// (guidance_search.cpp), so this silences exactly wait/terminal-hold advice while
// keeping FW and rotation advice -- both claim a neighbour. Stay-advice becomes
// SILENCE, never a claim: the engagement counter gfc_req therefore counts only asks
// that were actually made, which is what the K3 band check reads.
//
// The old, un-silenced view stays reachable (motion_only_guidance=false) for
// diagnostics only, and it must reproduce the pre-N1 behaviour exactly -- including
// the harm: a W-advised robot standing next to its goal HOLDS under the old view.
#include <cstdio>
#include <string>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "geom/box_motion.h"
#include "joint/goal_distance.h"
#include "joint/lllg/successor_generator.h"
#include "joint/lllg/types.h"
#include "runtime/deadline.h"

namespace {

using atlas::Act;
using atlas::AgentSize;
using atlas::BoundaryState;
using atlas::Deadline;
using atlas::GoalDistance;
using atlas::GridView;
using atlas::GuidancePath;
using atlas::GuidanceStep;
using atlas::PibtCaps;
using atlas::RobotState;
using atlas::SmallLllgProfile;
using atlas::Successor;
using atlas::SuccessorGenerator;
using atlas::SuccessorTelemetry;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "lllg_motion_only_guidance: FAIL: %s\n", what);
    }
}

// The Pocket fixture of lllg_lacam_search_test.cpp -- proven geometry. 4x5, all wall
// except the corridor 6-7-8 and the alcove 12 south of 7:
//
//   row0  #  #  #  #  #
//   row1  #  6  7  8  #
//   row2  #  # 12  #  #
//   row3  #  #  #  #  #
struct Pocket {
    std::vector<int> walls;
    GridView grid;
    Pocket() : walls(4 * 5, 1) {
        for (const int c : {6, 7, 8, 12}) walls[static_cast<std::size_t>(c)] = 0;
        grid.rows = 4;
        grid.cols = 5;
        grid.map = &walls;
    }
};

RobotState boundary(int id, int cell, int ori, int d = 3) {
    return RobotState(id, cell, ori, Act::NA, 0, d, 0, 0, false, 0);
}

GuidancePath advice(int robot, int root_cell, int root_ori, Act a, int claimed, int resulting,
                    int resulting_ori) {
    GuidancePath g;
    g.robot = robot;
    g.root = BoundaryState(root_cell, root_ori);
    g.steps.push_back(GuidanceStep{0, a, claimed, resulting, resulting_ori});
    return g;
}

Successor run_one(SuccessorGenerator& gen, const std::vector<RobotState>& states,
                  const std::vector<int>& goals, const std::vector<GuidancePath>& guidance,
                  const Pocket& f, SuccessorTelemetry& tel) {
    GoalDistance dist(f.grid);
    dist.begin_window(1 << 20);
    std::vector<char> arrived(states.size(), 0);
    std::vector<int> order;
    for (std::size_t i = 0; i < states.size(); ++i) order.push_back(static_cast<int>(i));
    return gen.generate(states, arrived, goals, order, guidance, {}, dist,
                        Deadline::unlimited(), /*step_id=*/0, tel);
}

// ---- 0. the premise: unguided, the robot walks onto its goal ------------------------

void premise_the_unguided_robot_moves_to_its_goal() {
    const Pocket f;
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;
    const Successor s = run_one(gen, {boundary(0, 7, atlas::kEast)}, {8}, {}, f, tel);
    check(s.produced && s.actions[0] == Act::FW && s.child[0].cell() == 8,
          "PREMISE: unguided, the robot at 7 walks FW onto its goal 8");
}

// ---- 1. stay-advice is SILENCE, never a claim ---------------------------------------

void w_first_guidance_yields_no_preference() {
    const Pocket f;
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;
    // The harm shape itself: a first-slot W claiming the robot's OWN cell 7, one step
    // from the goal. Under the old view this preference outranks the strictly closer 8.
    const std::vector<GuidancePath> g = {
        advice(0, 7, atlas::kEast, Act::W, /*claimed=*/7, /*resulting=*/7, atlas::kEast)};
    const Successor s = run_one(gen, {boundary(0, 7, atlas::kEast)}, {8}, g, f, tel);

    check(tel.guided_first_choices_requested == 0,
          "W-FIRST: no preference is handed to PIBT -- gfc_req stays 0");
    check(s.produced && s.actions[0] == Act::FW && s.child[0].cell() == 8,
          "W-FIRST: the robot still walks onto its goal -- stay-advice did not ratchet it");
    check(s.witness.guided_ranked_first == 0 && tel.rankings_changed_by_guidance == 0,
          "W-FIRST: silence moved nothing -- no ranking was changed by guidance");
    check(tel.guided_first_choices_certified == 0, "W-FIRST: nothing asked, nothing certified");
    check(tel.closes(), "W-FIRST: the successor ledger closes");
}

void a_claim_below_zero_yields_no_preference() {
    const Pocket f;
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;
    // A rotation toward a wall reports claimed_cell = -1 (guidance_search): no cell
    // expresses that turn to PIBT, so it is not a request and may not be counted as one.
    const std::vector<GuidancePath> g = {
        advice(0, 7, atlas::kEast, Act::CCR, /*claimed=*/-1, /*resulting=*/7, atlas::kNorth)};
    const Successor s = run_one(gen, {boundary(0, 7, atlas::kEast)}, {8}, g, f, tel);

    check(tel.guided_first_choices_requested == 0, "CLAIM<0: gfc_req stays 0");
    check(s.produced && s.actions[0] == Act::FW && s.child[0].cell() == 8,
          "CLAIM<0: greedy still walks onto the goal");
    check(tel.closes(), "CLAIM<0: the ledger closes");
}

void a_claim_equal_to_the_root_cell_yields_no_preference_whatever_the_action_label() {
    const Pocket f;
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;
    // A corrupt path whose first step SAYS motion but CLAIMS the root cell. The guard is
    // claim-based, not label-based: a claim on the own cell is a stay whatever it is
    // called, and it is silenced.
    const std::vector<GuidancePath> g = {
        advice(0, 7, atlas::kEast, Act::FW, /*claimed=*/7, /*resulting=*/7, atlas::kEast)};
    const Successor s = run_one(gen, {boundary(0, 7, atlas::kEast)}, {8}, g, f, tel);

    check(tel.guided_first_choices_requested == 0,
          "CLAIM==ROOT: silenced even under a motion label -- the guard reads the claim");
    check(s.produced && s.actions[0] == Act::FW && s.child[0].cell() == 8,
          "CLAIM==ROOT: greedy still walks onto the goal");
    check(tel.closes(), "CLAIM==ROOT: the ledger closes");
}

// ---- 2. motion advice is PRESERVED --------------------------------------------------

void fw_advice_is_preserved() {
    const Pocket f;
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;
    // FW claims the cell ahead -- a real cell that differs from the root. Kept.
    const std::vector<GuidancePath> g = {
        advice(0, 6, atlas::kEast, Act::FW, /*claimed=*/7, /*resulting=*/7, atlas::kEast)};
    const Successor s = run_one(gen, {boundary(0, 6, atlas::kEast)}, {8}, g, f, tel);

    check(tel.guided_first_choices_requested == 1, "FW: the ask is made -- gfc_req == 1");
    check(s.produced && s.actions[0] == Act::FW && s.child[0].cell() == 7,
          "FW: the advised motion survives");
    check(tel.guided_first_choices_certified == 1, "FW: and is scored certified");
    check(tel.closes(), "FW: the ledger closes");
}

void rotation_advice_that_claims_a_neighbour_is_preserved_and_still_moves_the_ranking() {
    const Pocket f;
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;
    // The lacam_search fixture's own proof, re-run under the guard: guidance asks for the
    // alcove 12 (a CW rotation from EAST). Unguided, greedy ranks the errand cell 8 first,
    // so this advice genuinely CHANGES the order -- rotation advice must keep doing that.
    const std::vector<GuidancePath> g = {
        advice(0, 7, atlas::kEast, Act::CR, /*claimed=*/12, /*resulting=*/7, atlas::kSouth)};
    const Successor s = run_one(gen, {boundary(0, 7, atlas::kEast)}, {8}, g, f, tel);

    check(tel.guided_first_choices_requested == 1, "ROTATION: the ask is made -- gfc_req == 1");
    check(s.produced && s.actions[0] == Act::CR, "ROTATION: the advised rotation survives");
    check(s.child[0].cell() == 7 && s.child[0].orientation() == atlas::kSouth,
          "ROTATION: it keeps the cell and changes the facing");
    check(tel.guided_first_choices_certified == 1, "ROTATION: and is scored certified");
    check(tel.rankings_changed_by_guidance == 1, "ROTATION: guidance still moves the ranking");
    check(tel.closes(), "ROTATION: the ledger closes");
}

void the_guard_is_per_robot_not_per_fleet() {
    const Pocket f;
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    SuccessorTelemetry tel;
    // r0's FW advice is kept; r1's W advice is silenced. Exactly ONE ask reaches PIBT.
    const std::vector<GuidancePath> g = {
        advice(0, 6, atlas::kEast, Act::FW, /*claimed=*/7, /*resulting=*/7, atlas::kEast),
        advice(1, 12, atlas::kNorth, Act::W, /*claimed=*/12, /*resulting=*/12, atlas::kNorth)};
    const Successor s = run_one(gen, {boundary(0, 6, atlas::kEast), boundary(1, 12, atlas::kNorth)},
                                {8, 12}, g, f, tel);

    check(tel.guided_first_choices_requested == 1,
          "MIXED FLEET: exactly the one motion ask is requested");
    check(s.produced && s.actions[0] == Act::FW,
          "MIXED FLEET: the advised robot moves");
    check(tel.closes(), "MIXED FLEET: the ledger closes");
}

// ---- 3. the OLD view stays reachable, byte-for-byte, for diagnostics ----------------

void motion_only_false_reproduces_the_old_view_including_the_harm() {
    const Pocket f;
    // The diagnostic shape: profile.motion_only_guidance = false.
    SuccessorGenerator gen_old(f.grid, AgentSize{1.0f}, PibtCaps{},
                               /*motion_only_guidance=*/false);
    SuccessorTelemetry tel;
    const std::vector<GuidancePath> g = {
        advice(0, 7, atlas::kEast, Act::W, /*claimed=*/7, /*resulting=*/7, atlas::kEast)};
    const Successor s = run_one(gen_old, {boundary(0, 7, atlas::kEast)}, {8}, g, f, tel);

    // The pre-N1 bytes, pinned literally: the own-cell claim outranks the strictly closer
    // goal cell and the robot HOLDS one step from its errand. This IS the measured harm,
    // kept reachable on purpose so the mechanism can always be re-demonstrated.
    check(tel.guided_first_choices_requested == 1,
          "OLD VIEW: the stay-advice IS a request under the old shape");
    check(s.produced && s.actions[0] == Act::W,
          "OLD VIEW: stay defeats the strictly closer neighbour -- the ratchet reproduces");
    check(s.child[0].cell() == 7 && s.child[0].orientation() == atlas::kEast,
          "OLD VIEW: the robot stands still");
    check(tel.guided_first_choices_certified == 1,
          "OLD VIEW: W was asked and W survived, so it scores certified");
    check(s.waits == 1 && s.rotations == 0 && s.receipt.motions == 0,
          "OLD VIEW: one wait, zero rotations, zero motions on this edge");
    check(tel.closes(), "OLD VIEW: the ledger closes");
}

void where_the_old_view_made_no_claim_both_shapes_are_byte_identical() {
    const Pocket f;
    SuccessorGenerator gen_new(f.grid, AgentSize{1.0f}, PibtCaps{},
                               /*motion_only_guidance=*/true);
    SuccessorGenerator gen_old(f.grid, AgentSize{1.0f}, PibtCaps{},
                               /*motion_only_guidance=*/false);
    // claimed_cell = -1 was already silent under the old view; the guard must not perturb
    // it. Both generators must produce the SAME successor, field for field.
    const std::vector<GuidancePath> g = {
        advice(0, 7, atlas::kEast, Act::CCR, /*claimed=*/-1, /*resulting=*/7, atlas::kNorth)};
    SuccessorTelemetry ta;
    SuccessorTelemetry tb;
    const Successor a = run_one(gen_new, {boundary(0, 7, atlas::kEast)}, {8}, g, f, ta);
    const Successor b = run_one(gen_old, {boundary(0, 7, atlas::kEast)}, {8}, g, f, tb);

    check(a.produced && b.produced, "BOTH SHAPES: both produce");
    check(a.actions == b.actions, "BOTH SHAPES: identical action bytes");
    check(a.child.size() == b.child.size() && a.child[0].cell() == b.child[0].cell() &&
              a.child[0].orientation() == b.child[0].orientation(),
          "BOTH SHAPES: identical child configuration");
    check(a.waits == b.waits && a.rotations == b.rotations &&
              a.receipt.motions == b.receipt.motions,
          "BOTH SHAPES: identical edge accounting");
    check(ta.guided_first_choices_requested == tb.guided_first_choices_requested &&
              ta.guided_first_choices_certified == tb.guided_first_choices_certified,
          "BOTH SHAPES: identical guidance counters");
}

// ---- 4. determinism ------------------------------------------------------------------

void ten_identical_calls_are_deterministic() {
    const Pocket f;
    SuccessorGenerator gen(f.grid, AgentSize{1.0f}, PibtCaps{});
    const std::vector<GuidancePath> g = {
        advice(0, 7, atlas::kEast, Act::CR, /*claimed=*/12, /*resulting=*/7, atlas::kSouth)};

    SuccessorTelemetry t0;
    const Successor first = run_one(gen, {boundary(0, 7, atlas::kEast)}, {8}, g, f, t0);
    check(first.produced, "DETERMINISM: the reference call produces");

    bool same = true;
    for (int i = 0; i < 9; ++i) {
        SuccessorTelemetry ti;
        const Successor s = run_one(gen, {boundary(0, 7, atlas::kEast)}, {8}, g, f, ti);
        if (!s.produced || s.actions != first.actions ||
            s.child[0].cell() != first.child[0].cell() ||
            s.child[0].orientation() != first.child[0].orientation() ||
            s.waits != first.waits || s.rotations != first.rotations ||
            ti.guided_first_choices_requested != t0.guided_first_choices_requested ||
            ti.guided_first_choices_certified != t0.guided_first_choices_certified ||
            ti.rankings_changed_by_guidance != t0.rankings_changed_by_guidance) {
            same = false;
        }
    }
    check(same, "DETERMINISM: ten identical calls return identical successors and counters");
}

// ---- 5. the profile carries the mechanism's identity ---------------------------------

void the_profile_identity_names_the_guard() {
    const SmallLllgProfile def;
    check(def.motion_only_guidance, "PROFILE: motion-only guidance is the registered default");
    // N3 (K2 gate PASSED): m=2 is the registered default -- the second refinement pass
    // closed the whole last-20 residual on the diag proxy (m1_mg 53/61 -> m2_mg 61/61).
    check(def.refinement_rounds == 2, "PROFILE: m=2 refinement is the registered default");
    check(std::string(def.name()) == "h5_phi8_m2_mg",
          "PROFILE: the registered default is named h5_phi8_m2_mg");

    SmallLllgProfile old_shape = def;
    old_shape.motion_only_guidance = false;
    old_shape.refinement_rounds = 1;
    check(std::string(old_shape.name()) == "h5_phi8_m1",
          "PROFILE: the un-silenced m1 diagnostic shape is plain h5_phi8_m1");
    check(old_shape.hash() != def.hash(),
          "PROFILE: the guard is part of the identity -- a different hash");

    SmallLllgProfile m1 = def;
    m1.refinement_rounds = 1;
    check(std::string(m1.name()) == "h5_phi8_m1_mg",
          "PROFILE: the pre-N3 shape still derives h5_phi8_m1_mg");
    check(m1.hash() != def.hash(),
          "PROFILE: the refinement count is part of the identity -- a different hash");

    SmallLllgProfile drift = def;
    drift.collision_penalty = 3;
    check(std::string(drift.name()) == "custom",
          "PROFILE: any other field drift has no registered name to wear");
}

}  // namespace

int main() {
    premise_the_unguided_robot_moves_to_its_goal();
    w_first_guidance_yields_no_preference();
    a_claim_below_zero_yields_no_preference();
    a_claim_equal_to_the_root_cell_yields_no_preference_whatever_the_action_label();
    fw_advice_is_preserved();
    rotation_advice_that_claims_a_neighbour_is_preserved_and_still_moves_the_ranking();
    the_guard_is_per_robot_not_per_fleet();
    motion_only_false_reproduces_the_old_view_including_the_harm();
    where_the_old_view_made_no_claim_both_shapes_are_byte_identical();
    ten_identical_calls_are_deterministic();
    the_profile_identity_names_the_guard();

    if (g_fail != 0) {
        std::fprintf(stderr, "lllg_motion_only_guidance: FAILED (%d of %d checks)\n", g_fail,
                     g_checks);
        return 1;
    }
    std::printf("lllg_motion_only_guidance: OK (%d checks)\n", g_checks);
    return 0;
}

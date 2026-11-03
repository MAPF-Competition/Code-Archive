// P3 RED -- the GUIDED / FORCED causalPIBT successor: the three optional views
// (GuidedPreferenceView, ForcedClaimView, ClaimWitness) through which a LaCAM low-level
// constraint tree drives the EXISTING atlas::pibt_step.
// Framework-FREE: stdlib + atlas headers only.
//
// WHY THIS TEST EXISTS AT ALL. The previous port attempt grew a SECOND PIBT and its
// corridor behaviour diverged from the shipped one. So the search does not get its own
// successor generator: it gets three narrow inputs to the one already in production --
// which means the highest-risk property in this whole port is that the LIVE planner,
// with the views absent, still emits the SAME BYTES. That is not a hope and it is not an
// argument; the four golden vectors below were printed by the PRE-CHANGE binary and are
// asserted element-wise.
//
// The three semantics pinned here, in the order they must compose:
//   1. FORCED CLAIM is a hard low-level constraint: pre-claimed before the solve loop,
//      exactly as a COMMITTED robot already is, so the loop skips it and everyone else
//      plans around it. An INVALID one (committed / wall / non-adjacent / already taken /
//      out of range) is REJECTED and COUNTED -- never silently turned into a W, because a
//      wait that the search believes was a forced move is how a search learns a lie.
//   2. GUIDANCE is a RANK KEY, not a constraint: the top lexicographic term of the
//      existing candidate sort. An infeasible guidance cell simply never matches, so the
//      ranking falls through to today's Atlas order. Guidance can therefore never bypass
//      feasibility, priority inheritance, move_check, a committed claim, or the
//      certificate.
//   3. atlas::certify remains the ONLY safety authority. A forced pair of claims CAN
//      propose a physically illegal swap (test H does exactly that) and the certificate
//      -- not PIBT, not the views -- is what kills it.
#include <cstdio>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "exec/resolution_kernel.h"
#include "geom/box_motion.h"
#include "joint/goal_distance.h"
#include "joint/pibt.h"
#include "joint/pibt_views.h"
#include "runtime/deadline.h"

namespace {

using atlas::Act;
using atlas::AgentSize;
using atlas::AgentState;
using atlas::ClaimWitness;
using atlas::ClockFn;
using atlas::Deadline;
using atlas::ForcedClaimView;
using atlas::GoalDistance;
using atlas::GridView;
using atlas::GuidedPreferenceView;
using atlas::PibtCaps;
using atlas::PibtRobot;
using atlas::PibtTelemetry;
using atlas::RobotState;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "lllg_pibt: FAIL: %s\n", what);
    }
}

RobotState rb(int id, int cell, int ori, int d = 1) {
    return RobotState(id, cell, ori, Act::NA, 0, d, 0, 0, false, 0);
}

// A robot MID-ACTION: the tube model carries it to completion whatever anyone asks, so
// neither a forced claim nor guidance may re-decide it.
RobotState rb_committed(int id, int cell, int ori, Act a) {
    return RobotState(id, cell, ori, a, /*counter_count=*/1, /*counter_max=*/3, 0, 0,
                      false, 0);
}

void assert_certified(const std::vector<RobotState>& states,
                      const std::vector<Act>& acts, const GridView& grid,
                      const char* where) {
    std::vector<AgentState> prev;
    for (const RobotState& s : states) prev.push_back(s.to_tube_state());
    const atlas::KernelResult r = atlas::resolve(grid, prev, acts, AgentSize{1.0f});
    bool same = true;
    for (std::size_t i = 0; i < acts.size(); ++i) {
        if (r.decided[i] != acts[i]) same = false;
    }
    check(same, where);
}

bool same_bytes(const std::vector<Act>& a, const std::vector<int>& golden) {
    if (a.size() != golden.size()) return false;
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (atlas::to_int(a[i]) != golden[i]) return false;
    }
    return true;
}

// ---- the four PRE-CHANGE fixtures, and the bytes they produced ------------------
// Printed by the pristine joint/pibt.cpp before a single line of P3 was written.
// Act codes: FW=0, CR=1, CCR=2, W=3.
const std::vector<int> kGoldenPush = {0, 0};
const std::vector<int> kGoldenChain = {0, 0, 0};
const std::vector<int> kGoldenPocket = {3, 1};
const std::vector<int> kGoldenCrowd = {0, 0, 0, 2, 1, 1, 1, 0, 0, 2,
                                       0, 2, 1, 1, 1, 1, 1, 0, 1, 1};

struct Fixture {
    std::vector<int> map;
    int rows = 0;
    int cols = 0;
    std::vector<RobotState> states;
    std::vector<PibtRobot> robots;
    std::vector<int> order;

    GridView grid() const { return GridView{rows, cols, &map}; }
};

// 1x5 corridor: robot 0 wants the far end, an IDLE robot 1 is in the way.
Fixture push_fixture() {
    Fixture f;
    f.map.assign(5, 0);
    f.rows = 1;
    f.cols = 5;
    f.states = {rb(0, 1, atlas::kEast), rb(1, 2, atlas::kEast)};
    f.robots.resize(2);
    f.robots[0].goal_cell = 4;
    f.order = {0, 1};
    return f;
}

// 1x6: a column of two idle blockers only a RECURSIVE push can clear.
Fixture chain_fixture() {
    Fixture f;
    f.map.assign(6, 0);
    f.rows = 1;
    f.cols = 6;
    f.states = {rb(0, 1, atlas::kEast), rb(1, 2, atlas::kEast), rb(2, 3, atlas::kEast)};
    f.robots.resize(3);
    f.robots[0].goal_cell = 5;
    f.order = {0, 1, 2};
    return f;
}

// 3x3 with a wall east of the centre: robot 0 claims the centre, robot 1 can only
// ROTATE out of it, so move_check demotes robot 0's FW to W -- while its CLAIM stands.
Fixture pocket_fixture() {
    Fixture f;
    f.map = {0, 0, 0,
             0, 0, 1,
             0, 0, 0};
    f.rows = 3;
    f.cols = 3;
    f.states = {rb(0, 3, atlas::kEast), rb(1, 4, atlas::kEast)};
    f.robots.resize(2);
    f.robots[0].goal_cell = 2;
    f.order = {0, 1};
    return f;
}

// 9x9, 20 robots: the crowded ranking, where every tie-break and push branch is live.
Fixture crowd_fixture() {
    Fixture f;
    f.map.assign(81, 0);
    f.rows = 9;
    f.cols = 9;
    for (int i = 0; i < 20; ++i) {
        const int cell = (i * 7 + 3) % 81;
        f.states.push_back(rb(i, cell, i % 4));
        PibtRobot pr;
        pr.goal_cell = (cell * 13 + 5) % 81;
        f.robots.push_back(pr);
        f.order.push_back(i);
    }
    return f;
}

std::vector<Act> step(const Fixture& f, GoalDistance& gd, PibtTelemetry& tel,
                      const GuidedPreferenceView* guided, const ForcedClaimView* forced,
                      ClaimWitness* witness) {
    return atlas::pibt_step(f.states, f.robots, f.order, f.grid(), AgentSize{1.0f},
                            PibtCaps{}, tel, gd, /*step_id=*/0, /*guide=*/nullptr,
                            /*disposition=*/nullptr, /*guide_everywhere=*/false,
                            /*lanes=*/nullptr, /*deadline=*/nullptr, /*claims=*/nullptr,
                            guided, forced, witness);
}

// ---- A. THE OFF-PATH CONTRACT: null views are BYTE-IDENTICAL --------------------
void null_views_reproduce_the_pre_change_bytes() {
    struct Case {
        Fixture f;
        const std::vector<int>* golden;
        const char* what;
        const char* what_default;
    };
    std::vector<Case> cases = {
        {push_fixture(), &kGoldenPush, "OFF: push fixture bytes are unchanged",
         "OFF: push fixture bytes are unchanged through the OLD call"},
        {chain_fixture(), &kGoldenChain, "OFF: chain fixture bytes are unchanged",
         "OFF: chain fixture bytes are unchanged through the OLD call"},
        {pocket_fixture(), &kGoldenPocket, "OFF: pocket fixture bytes are unchanged",
         "OFF: pocket fixture bytes are unchanged through the OLD call"},
        {crowd_fixture(), &kGoldenCrowd, "OFF: crowd fixture bytes are unchanged",
         "OFF: crowd fixture bytes are unchanged through the OLD call"},
    };
    for (Case& c : cases) {
        GoalDistance gd(c.f.grid());
        PibtTelemetry t1;
        const std::vector<Act> explicit_null = step(c.f, gd, t1, nullptr, nullptr, nullptr);
        check(same_bytes(explicit_null, *c.golden), c.what);

        // The SAME call an existing caller makes today -- the new parameters must default
        // to absent, or every old call site silently changes behaviour.
        PibtTelemetry t2;
        const std::vector<Act> defaulted =
            atlas::pibt_step(c.f.states, c.f.robots, c.f.order, c.f.grid(),
                             AgentSize{1.0f}, PibtCaps{}, t2, gd);
        check(same_bytes(defaulted, *c.golden), c.what_default);
        assert_certified(c.f.states, explicit_null, c.f.grid(),
                         "OFF: the null-view vector is a certified fixed point");
    }
}

// An ATTACHED but EMPTY view must be as inert as an absent one: this is the state every
// robot the LLLG has no opinion about is in, on every window it runs.
void an_all_unset_guided_view_changes_nothing() {
    const Fixture f = crowd_fixture();
    GoalDistance gd(f.grid());
    const std::vector<int> none(f.states.size(), -1);
    const GuidedPreferenceView guided{&none};
    const ForcedClaimView forced{&none};
    PibtTelemetry tel;
    ClaimWitness w;
    const std::vector<Act> acts = step(f, gd, tel, &guided, &forced, &w);
    check(same_bytes(acts, kGoldenCrowd),
          "EMPTY VIEWS: an all -1 guidance/forced view produces the pre-change bytes");
    check(w.forced_honoured == 0 && w.forced_rejected == 0,
          "EMPTY VIEWS: no forced claim is honoured or rejected");
    check(w.guided_ranked_first == 0 && w.guided_changed_order == 0,
          "EMPTY VIEWS: no ranking is attributed to guidance");
}

// ---- B. GUIDANCE is a rank key -------------------------------------------------
void a_valid_guidance_cell_is_ranked_first_and_claimed() {
    Fixture f;
    f.map.assign(9, 0);
    f.rows = 3;
    f.cols = 3;
    f.states = {rb(0, 4, atlas::kEast)};  // centre, facing EAST
    f.robots.resize(1);
    f.robots[0].goal_cell = 5;  // due east: unguided, this robot goes FW
    f.order = {0};
    GoalDistance gd(f.grid());

    PibtTelemetry base_tel;
    const std::vector<Act> base = step(f, gd, base_tel, nullptr, nullptr, nullptr);
    check(base[0] == Act::FW, "GUIDE: unguided, the robot drives straight at its errand");

    const std::vector<int> pref = {1};  // NORTH of the centre -- strictly worse for the errand
    const GuidedPreferenceView guided{&pref};
    PibtTelemetry tel;
    ClaimWitness w;
    const std::vector<Act> acts = step(f, gd, tel, &guided, nullptr, &w);
    check(w.candidates.size() == 1 && !w.candidates[0].empty() &&
              w.candidates[0][0] == 1,
          "GUIDE: the guidance cell is ranked FIRST among the candidates");
    check(w.claimed[0] == 1, "GUIDE: the robot claims the guidance cell");
    check(acts[0] == Act::CCR,
          "GUIDE: the action is DERIVED from the claim (north of an east-facing robot = CCR)");
    check(w.guided_ranked_first == 1, "GUIDE: the guided ranking is counted");
    check(w.guided_changed_order == 1,
          "GUIDE: the key is counted as having MOVED a candidate above its better");
    assert_certified(f.states, acts, f.grid(), "GUIDE: the guided vector is certified");
}

void an_infeasible_guidance_cell_falls_through_to_the_atlas_ranking() {
    // A wall to the NORTH, and a guidance cell that is that wall.
    Fixture f;
    f.map = {0, 1, 0,
             0, 0, 0,
             0, 0, 0};
    f.rows = 3;
    f.cols = 3;
    f.states = {rb(0, 4, atlas::kEast)};
    f.robots.resize(1);
    f.robots[0].goal_cell = 5;
    f.order = {0};
    GoalDistance gd(f.grid());

    PibtTelemetry base_tel;
    const std::vector<Act> base = step(f, gd, base_tel, nullptr, nullptr, nullptr);

    struct Bad {
        int cell;
        const char* what;
    };
    const Bad bad[] = {
        {1, "INFEASIBLE GUIDE: a WALL cell changes nothing"},
        {8, "INFEASIBLE GUIDE: a NON-ADJACENT cell changes nothing"},
        {99, "INFEASIBLE GUIDE: an OUT-OF-RANGE cell changes nothing"},
    };
    for (const Bad& b : bad) {
        const std::vector<int> pref = {b.cell};
        const GuidedPreferenceView guided{&pref};
        PibtTelemetry tel;
        ClaimWitness w;
        const std::vector<Act> acts = step(f, gd, tel, &guided, nullptr, &w);
        check(acts == base, b.what);
        check(w.guided_ranked_first == 0,
              "INFEASIBLE GUIDE: nothing is counted as guided");
    }

    // THE WRAP. cell 3 is (row 1, col 0); cell 2 is (row 0, col 2). Their INDICES differ
    // by one, and an adjacency test that only subtracts would call them neighbours -- the
    // robot would be guided across the map's left edge.
    Fixture g;
    g.map.assign(9, 0);
    g.rows = 3;
    g.cols = 3;
    g.states = {rb(0, 3, atlas::kEast)};
    g.robots.resize(1);
    g.robots[0].goal_cell = 5;
    g.order = {0};
    GoalDistance gd2(g.grid());
    PibtTelemetry wrap_base_tel;
    const std::vector<Act> wrap_base = step(g, gd2, wrap_base_tel, nullptr, nullptr, nullptr);
    const std::vector<int> wrap_pref = {2};
    const GuidedPreferenceView wrap_guided{&wrap_pref};
    PibtTelemetry wrap_tel;
    ClaimWitness wrap_w;
    const std::vector<Act> wrap_acts = step(g, gd2, wrap_tel, &wrap_guided, nullptr, &wrap_w);
    check(wrap_acts == wrap_base,
          "INFEASIBLE GUIDE: a cell one INDEX away but across a row wrap is not adjacent");
    check(wrap_w.guided_ranked_first == 0,
          "INFEASIBLE GUIDE: the wrapped cell is not counted as guided");
}

void guidance_still_pushes_a_blocker_through_priority_inheritance() {
    // 1x5. Robot 0 at cell 2 faces WEST with its errand at cell 0 -- unguided it just
    // drives forward. Guidance sends it EAST instead, into the cell an IDLE robot 1
    // occupies. The push must still happen: guidance chooses the CANDIDATE, causalPIBT
    // still has to make it feasible, and it does so by asking the blocker to vacate.
    Fixture f;
    f.map.assign(5, 0);
    f.rows = 1;
    f.cols = 5;
    f.states = {rb(0, 2, atlas::kWest), rb(1, 3, atlas::kEast)};
    f.robots.resize(2);
    f.robots[0].goal_cell = 0;
    f.robots[1].goal_cell = -1;  // idle
    f.order = {0, 1};
    GoalDistance gd(f.grid());

    const std::vector<int> pref = {3, -1};
    const GuidedPreferenceView guided{&pref};
    PibtTelemetry tel;
    ClaimWitness w;
    const std::vector<Act> acts = step(f, gd, tel, &guided, nullptr, &w);
    check(w.claimed[0] == 3, "GUIDED PUSH: the guided robot claims the occupied cell");
    check(w.claimed[1] == 4, "GUIDED PUSH: the idle blocker is pushed out of it");
    check(tel.pushes >= 1, "GUIDED PUSH: a priority-inheritance push is recorded");
    check(acts[0] == Act::CR && acts[1] == Act::FW,
          "GUIDED PUSH: the actions are derived from the claims (180 = CR, blocker FW)");
    assert_certified(f.states, acts, f.grid(), "GUIDED PUSH: the vector is certified");
}

// ---- C. FORCED CLAIM is the low-level constraint --------------------------------
void a_valid_forced_claim_is_honoured_and_its_action_is_derived() {
    struct Case {
        int cell;
        int ori;
        int forced;
        Act want;
        const char* what;
    };
    // 3x3 open, robot alone at the centre facing EAST.
    const Case cases[] = {
        {4, atlas::kEast, 5, Act::FW, "FORCE: the cell AHEAD derives FW"},
        {4, atlas::kEast, 4, Act::W, "FORCE: the robot's OWN cell derives W"},
        {4, atlas::kEast, 1, Act::CCR, "FORCE: the cell NORTH derives one CCR"},
        {4, atlas::kEast, 7, Act::CR, "FORCE: the cell SOUTH derives one CR"},
        {4, atlas::kEast, 3, Act::CR, "FORCE: a 180-degree claim derives CR by convention"},
    };
    for (const Case& c : cases) {
        Fixture f;
        f.map.assign(9, 0);
        f.rows = 3;
        f.cols = 3;
        f.states = {rb(0, c.cell, c.ori)};
        f.robots.resize(1);
        f.robots[0].goal_cell = 5;
        f.order = {0};
        GoalDistance gd(f.grid());
        const std::vector<int> forced_cells = {c.forced};
        const ForcedClaimView forced{&forced_cells};
        PibtTelemetry tel;
        ClaimWitness w;
        const std::vector<Act> acts = step(f, gd, tel, nullptr, &forced, &w);
        check(acts[0] == c.want, c.what);
        check(w.claimed[0] == c.forced, "FORCE: the witness reports the forced claim");
        check(w.forced_honoured == 1 && w.forced_rejected == 0,
              "FORCE: the honoured claim is counted, and nothing is rejected");
        assert_certified(f.states, acts, f.grid(), "FORCE: the forced vector is certified");
    }
}

void an_invalid_forced_claim_is_rejected_counted_and_the_robot_plans_normally() {
    // 3x3 with a wall EAST of the centre. Robot 0 sits at the centre facing EAST with its
    // errand due WEST, so its normal plan is a rotation -- NOT a wait. Every rejection
    // below must reproduce that plan exactly: a rejected constraint leaves the robot
    // where causalPIBT would have put it anyway.
    Fixture f;
    f.map = {0, 0, 0,
             0, 0, 1,
             0, 0, 0};
    f.rows = 3;
    f.cols = 3;
    f.states = {rb(0, 4, atlas::kEast)};
    f.robots.resize(1);
    f.robots[0].goal_cell = 3;
    f.order = {0};
    GoalDistance gd(f.grid());

    PibtTelemetry base_tel;
    const std::vector<Act> base = step(f, gd, base_tel, nullptr, nullptr, nullptr);
    check(atlas::is_motion(base[0]) || base[0] == Act::CR || base[0] == Act::CCR,
          "REJECT: the fixture's normal plan is a MOVE, so a silent W would be visible");

    struct Bad {
        int cell;
        const char* what;
    };
    const Bad bad[] = {
        {5, "REJECT: a WALL forced claim is refused"},
        {0, "REJECT: a NON-ADJACENT forced claim is refused"},
        {999, "REJECT: an OUT-OF-RANGE forced claim is refused"},
        {-7, "REJECT: a negative-but-not--1 forced claim is refused"},
    };
    for (const Bad& b : bad) {
        const std::vector<int> forced_cells = {b.cell};
        const ForcedClaimView forced{&forced_cells};
        PibtTelemetry tel;
        ClaimWitness w;
        const std::vector<Act> acts = step(f, gd, tel, nullptr, &forced, &w);
        check(acts == base, b.what);
        check(w.forced_rejected == 1 && w.forced_honoured == 0,
              "REJECT: the refusal is COUNTED (never a silent wait)");
        check(!w.candidates[0].empty(),
              "REJECT: the rejected robot was planned by causalPIBT, so it ranked candidates");
    }

    // THE WRAP again, on the constraint side. Robot at (row 1, col 0); the cell one INDEX
    // below it is on the previous row.
    Fixture g;
    g.map.assign(9, 0);
    g.rows = 3;
    g.cols = 3;
    g.states = {rb(0, 3, atlas::kEast)};
    g.robots.resize(1);
    g.robots[0].goal_cell = 5;
    g.order = {0};
    GoalDistance gd2(g.grid());
    PibtTelemetry wrap_base_tel;
    const std::vector<Act> wrap_base = step(g, gd2, wrap_base_tel, nullptr, nullptr, nullptr);
    const std::vector<int> wrap_forced = {2};
    const ForcedClaimView wrap_view{&wrap_forced};
    PibtTelemetry wrap_tel;
    ClaimWitness wrap_w;
    const std::vector<Act> wrap_acts = step(g, gd2, wrap_tel, nullptr, &wrap_view, &wrap_w);
    check(wrap_acts == wrap_base && wrap_w.forced_rejected == 1,
          "REJECT: a forced claim across a row wrap is refused, not honoured");
}

void a_forced_claim_may_never_override_a_committed_action() {
    // Robot 0 is MID-ACTION (FW, counter 1 of 3) at cell 1 facing east: the tube model
    // will put it in cell 2 whatever anyone claims. A constraint that says otherwise is a
    // lie about physics, and the step must refuse it rather than corrupt the prediction.
    Fixture f;
    f.map.assign(5, 0);
    f.rows = 1;
    f.cols = 5;
    f.states = {rb_committed(0, 1, atlas::kEast, Act::FW)};
    f.robots.resize(1);
    f.robots[0].goal_cell = 4;
    f.order = {0};
    GoalDistance gd(f.grid());

    const std::vector<int> forced_cells = {0};  // "go back west" -- impossible
    const ForcedClaimView forced{&forced_cells};
    PibtTelemetry tel;
    ClaimWitness w;
    const std::vector<Act> acts = step(f, gd, tel, nullptr, &forced, &w);
    check(acts[0] == Act::FW, "COMMITTED: the committed action survives the constraint");
    check(w.claimed[0] == 2, "COMMITTED: the committed DESTINATION is what the witness reports");
    check(w.forced_rejected == 1 && w.forced_honoured == 0,
          "COMMITTED: the attempt to override it is counted as a rejection");
    assert_certified(f.states, acts, f.grid(), "COMMITTED: the vector is certified");
}

void a_forced_claim_on_a_cell_a_committed_robot_owns_is_rejected() {
    // Robot 1 is committed FW at cell 3 facing WEST: it OWNS cell 2 as of this step.
    // Forcing robot 0 into cell 2 would put two robots in one cell.
    Fixture f;
    f.map.assign(5, 0);
    f.rows = 1;
    f.cols = 5;
    f.states = {rb(0, 1, atlas::kEast), rb_committed(1, 3, atlas::kWest, Act::FW)};
    f.robots.resize(2);
    f.robots[0].goal_cell = 4;
    f.robots[1].goal_cell = 0;
    f.order = {0, 1};
    GoalDistance gd(f.grid());

    PibtTelemetry base_tel;
    const std::vector<Act> base = step(f, gd, base_tel, nullptr, nullptr, nullptr);

    const std::vector<int> forced_cells = {2, -1};
    const ForcedClaimView forced{&forced_cells};
    PibtTelemetry tel;
    ClaimWitness w;
    const std::vector<Act> acts = step(f, gd, tel, nullptr, &forced, &w);
    check(w.forced_rejected == 1 && w.forced_honoured == 0,
          "TAKEN CELL: a claim on a committed robot's destination is refused");
    check(w.claimed[0] != 2, "TAKEN CELL: the rejected robot does not get the cell");
    check(acts == base, "TAKEN CELL: the rejected robot is planned exactly as it would be");
    assert_certified(f.states, acts, f.grid(), "TAKEN CELL: the vector is certified");
}

void two_forced_claims_on_one_cell_reject_the_second() {
    // 1x5. Robots 0 (at 1, east) and 1 (at 3, west) are BOTH forced into cell 2. One of
    // them has to lose, and the loser must be planned normally -- not parked.
    Fixture f;
    f.map.assign(5, 0);
    f.rows = 1;
    f.cols = 5;
    f.states = {rb(0, 1, atlas::kEast), rb(1, 3, atlas::kWest)};
    f.robots.resize(2);
    f.robots[0].goal_cell = 4;
    f.robots[1].goal_cell = 0;
    f.order = {0, 1};
    GoalDistance gd(f.grid());

    const std::vector<int> forced_cells = {2, 2};
    const ForcedClaimView forced{&forced_cells};
    PibtTelemetry tel;
    ClaimWitness w;
    const std::vector<Act> acts = step(f, gd, tel, nullptr, &forced, &w);
    check(w.forced_honoured == 1 && w.forced_rejected == 1,
          "DUPLICATE: exactly one of two claims on the same cell is honoured");
    check(w.claimed[0] == 2, "DUPLICATE: the lower robot index wins the cell");
    check(w.claimed[1] != 2, "DUPLICATE: the loser does not also get it");
    check(!w.candidates[1].empty(),
          "DUPLICATE: the loser was planned by causalPIBT (it ranked candidates)");
    assert_certified(f.states, acts, f.grid(), "DUPLICATE: the vector is certified");
}

// ---- D. THE CERTIFICATE IS STILL THE ONLY SAFETY AUTHORITY ----------------------
void a_forced_swap_is_vetoed_by_the_certificate_and_the_witness_still_names_the_claims() {
    // 1x2. Two robots facing each other, FORCED through each other. PIBT's own cycle veto
    // does not see this -- the claims were installed before the solve loop -- and
    // move_check permits it (each robot's blocker is itself going forward). The exact
    // swept-box certificate is what refuses it. That is the whole point of the
    // architecture: the views choose CANDIDATES; certify() decides what is SAFE.
    Fixture f;
    f.map.assign(2, 0);
    f.rows = 1;
    f.cols = 2;
    f.states = {rb(0, 0, atlas::kEast), rb(1, 1, atlas::kWest)};
    f.robots.resize(2);
    f.robots[0].goal_cell = 1;
    f.robots[1].goal_cell = 0;
    f.order = {0, 1};
    GoalDistance gd(f.grid());

    const std::vector<int> forced_cells = {1, 0};
    const ForcedClaimView forced{&forced_cells};
    PibtTelemetry tel;
    ClaimWitness w;
    const std::vector<Act> acts = step(f, gd, tel, nullptr, &forced, &w);
    check(w.forced_honoured == 2, "SWAP: both forced claims are structurally valid");
    check(w.claimed[0] == 1 && w.claimed[1] == 0,
          "SWAP: the witness names what PIBT CLAIMED, not what survived");
    check(!atlas::is_motion(acts[0]) || !atlas::is_motion(acts[1]),
          "SWAP: the certificate refuses to let two robots pass through each other");
    check(tel.demoted_by_certificate >= 1,
          "SWAP: the demotion is COUNTED, not hidden");
    assert_certified(f.states, acts, f.grid(), "SWAP: the surviving vector is certified");
}

void a_demoted_motion_is_visible_while_the_witness_keeps_the_claim() {
    // The pocket fixture: robot 0 claims the centre, robot 1 can only ROTATE out of it,
    // so move_check demotes robot 0's FW to a W. The ACTION is a wait; the CLAIM is not.
    // A search that read the action would conclude the cell was never wanted.
    const Fixture f = pocket_fixture();
    GoalDistance gd(f.grid());
    PibtTelemetry tel;
    ClaimWitness w;
    const std::vector<Act> acts = step(f, gd, tel, nullptr, nullptr, &w);
    check(same_bytes(acts, kGoldenPocket), "DEMOTION: the pocket bytes are unchanged");
    check(acts[0] == Act::W, "DEMOTION: the blocked robot's motion is demoted to W");
    check(w.claimed[0] == 4,
          "DEMOTION: the witness still reports the cell PIBT claimed for it");
    check(!w.candidates[0].empty() && w.candidates[0][0] == 4,
          "DEMOTION: the ranked list still names that cell first");
}

// ---- E. THE WITNESS ------------------------------------------------------------
void the_witness_reports_a_ranked_list_that_contains_the_claim() {
    const Fixture f = crowd_fixture();
    GoalDistance gd(f.grid());
    PibtTelemetry tel;
    ClaimWitness w;
    const std::vector<Act> acts = step(f, gd, tel, nullptr, nullptr, &w);
    check(w.claimed.size() == f.states.size() && w.candidates.size() == f.states.size(),
          "WITNESS: one entry per robot");
    bool all_claimed = true;
    bool claim_is_a_candidate = true;
    bool ranked = true;
    for (std::size_t i = 0; i < f.states.size(); ++i) {
        if (w.claimed[i] < 0) all_claimed = false;
        if (w.candidates[i].empty()) ranked = false;
        bool found = false;
        for (const int c : w.candidates[i]) {
            if (c == w.claimed[i]) found = true;
        }
        if (!found) claim_is_a_candidate = false;
    }
    check(all_claimed, "WITNESS: every robot ends the step with a claim");
    check(ranked, "WITNESS: every unconstrained robot reports the list it ranked");
    check(claim_is_a_candidate,
          "WITNESS: the claim is always one of the cells the robot ranked -- the tree may "
          "build its siblings from that list alone");
    check(same_bytes(acts, kGoldenCrowd),
          "WITNESS: attaching a witness does not change a single action");
}

void the_witness_is_deterministic_across_ten_identical_calls() {
    const Fixture f = crowd_fixture();
    GoalDistance gd(f.grid());
    std::vector<int> pref(f.states.size(), -1);
    for (std::size_t i = 0; i < f.states.size(); i += 2) {
        pref[i] = f.states[i].cell();  // guide half the fleet to HOLD; the rest run free
    }
    const GuidedPreferenceView guided{&pref};

    std::vector<Act> first_acts;
    ClaimWitness first;
    for (int rep = 0; rep < 10; ++rep) {
        PibtTelemetry tel;
        ClaimWitness w;
        const std::vector<Act> acts = step(f, gd, tel, &guided, nullptr, &w);
        if (rep == 0) {
            first_acts = acts;
            first = w;
            continue;
        }
        check(acts == first_acts, "DETERMINISM: the same fleet produces the same actions");
        check(w.claimed == first.claimed,
              "DETERMINISM: the same fleet produces the same claims");
        check(w.candidates == first.candidates,
              "DETERMINISM: the same fleet produces the same RANKED candidate lists");
        check(w.guided_ranked_first == first.guided_ranked_first,
              "DETERMINISM: the guidance counters are stable");
    }
    check(first.guided_ranked_first > 0,
          "DETERMINISM: the guided arm was actually engaged (a null arm proves nothing)");
    assert_certified(f.states, first_acts, f.grid(),
                     "DETERMINISM: the guided crowd vector is certified");
}

// ---- F. THE DEADLINE still returns a complete, certified vector ------------------
void a_deadline_cut_still_returns_every_robot_a_certified_action() {
    // 100 robots: enough to cross the 64-robot poll, so the cut actually fires. Every
    // robot the clock cuts must still come back with a claim and a certified action --
    // a SHORTER plan is fine, a MISSING one is not.
    Fixture f;
    f.map.assign(15 * 15, 0);
    f.rows = 15;
    f.cols = 15;
    for (int i = 0; i < 100; ++i) {
        const int cell = (i * 11 + 2) % 225;
        f.states.push_back(rb(i, cell, i % 4));
        PibtRobot pr;
        pr.goal_cell = (cell * 7 + 13) % 225;
        f.robots.push_back(pr);
        f.order.push_back(i);
    }
    GoalDistance gd(f.grid());
    const Deadline expired =
        Deadline::create(0, 100, 5, ClockFn([] { return 1000000LL; }));
    PibtTelemetry tel;
    ClaimWitness w;
    const std::vector<Act> acts = atlas::pibt_step(
        f.states, f.robots, f.order, f.grid(), AgentSize{1.0f}, PibtCaps{}, tel, gd,
        /*step_id=*/0, /*guide=*/nullptr, /*disposition=*/nullptr,
        /*guide_everywhere=*/false, /*lanes=*/nullptr, &expired, /*claims=*/nullptr,
        /*guided=*/nullptr, /*forced=*/nullptr, &w);
    check(acts.size() == f.states.size(),
          "DEADLINE: every robot still gets an action");
    check(tel.deadline_hit, "DEADLINE: the cut is reported");
    bool all_claimed = true;
    for (std::size_t i = 0; i < f.states.size(); ++i) {
        if (w.claimed[i] < 0) all_claimed = false;
    }
    check(all_claimed, "DEADLINE: every robot still gets a claim (a cut robot holds)");
    check(w.claimed.size() == f.states.size() && w.candidates.size() == f.states.size(),
          "DEADLINE: the witness is complete");
    assert_certified(f.states, acts, f.grid(),
                     "DEADLINE: the truncated vector is still a certified fixed point");
}

}  // namespace

int main() {
    null_views_reproduce_the_pre_change_bytes();
    an_all_unset_guided_view_changes_nothing();
    a_valid_guidance_cell_is_ranked_first_and_claimed();
    an_infeasible_guidance_cell_falls_through_to_the_atlas_ranking();
    guidance_still_pushes_a_blocker_through_priority_inheritance();
    a_valid_forced_claim_is_honoured_and_its_action_is_derived();
    an_invalid_forced_claim_is_rejected_counted_and_the_robot_plans_normally();
    a_forced_claim_may_never_override_a_committed_action();
    a_forced_claim_on_a_cell_a_committed_robot_owns_is_rejected();
    two_forced_claims_on_one_cell_reject_the_second();
    a_forced_swap_is_vetoed_by_the_certificate_and_the_witness_still_names_the_claims();
    a_demoted_motion_is_visible_while_the_witness_keeps_the_claim();
    the_witness_reports_a_ranked_list_that_contains_the_claim();
    the_witness_is_deterministic_across_ten_identical_calls();
    a_deadline_cut_still_returns_every_robot_a_certified_action();

    if (g_fail != 0) {
        std::fprintf(stderr, "lllg_pibt: FAILED (%d of %d checks)\n", g_fail, g_checks);
        return 1;
    }
    std::printf("lllg_pibt: OK (%d checks)\n", g_checks);
    return 0;
}

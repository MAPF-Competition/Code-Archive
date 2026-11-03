// C0 unit test -- canonical action/state values (A0 section 6 "C0";
// PLANNER_FOUNDATION sections 2.1, 3.1, 3.2). Framework-FREE: this compiles with
// -I<atlas> only. No ../inc, no boost, no ../src.
//
// It pins the frozen 2026 truth table for one robot:
//   * the single canonical action enum round-trips the framework integer codes;
//   * oriented forward successors and row-wrap rejection;
//   * CR/CCR turn arithmetic, including the simulator's -1->3 CCR patch;
//   * a motion action completes on exactly the d-th successful tick, d=3..10;
//   * a committed action pauses and resumes at EVERY intermediate counter;
//   * a different requested action cannot replace a committed one;
//   * planner W, staged W, and executor STOP are DISTINCT in the type system and
//     in the physics (a committed W pauses; an uncommitted W is a real wait tick).
//
// Physics come from geom/action_tube.h (atlas::next_state / real_position); the
// canonical vocabulary and value types come from core/.
#include <cstdio>
#include <optional>
#include <stdexcept>
#include <type_traits>

#include "core/action.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "geom/action_tube.h"

namespace {

int g_checks = 0;

void check(bool ok, const char* what) {
    if (!ok) {
        std::fprintf(stderr, "action_state: FAILED: %s\n", what);
        std::abort();
    }
    ++g_checks;
}

using atlas::Act;

// ---------------------------------------------------------------- helpers ------

// A fresh, uncommitted robot at an action boundary: no counter, no action.
atlas::TubeState fresh(int loc, int ori, int d) {
    atlas::TubeState s;
    s.location = loc;
    s.timestep = 0;
    s.orientation = ori;
    s.counter_count = 0;
    s.counter_max = d;
    s.current_action = Act::NA;
    return s;
}

// A robot mid-`act`, having taken k successful ticks out of d.
atlas::TubeState committed(int loc, int ori, Act act, int k, int d) {
    atlas::TubeState s;
    s.location = loc;
    s.timestep = 0;
    s.orientation = ori;
    s.counter_count = k;
    s.counter_max = d;
    s.current_action = act;
    return s;
}

// ---------------------------------------------------- enum round-trip ----------

void enum_round_trip() {
    check(atlas::to_int(Act::FW) == 0, "FW==0");
    check(atlas::to_int(Act::CR) == 1, "CR==1");
    check(atlas::to_int(Act::CCR) == 2, "CCR==2");
    check(atlas::to_int(Act::W) == 3, "W==3");
    check(atlas::to_int(Act::NA) == 4, "NA==4");

    check(atlas::from_int(0) == Act::FW, "from_int 0");
    check(atlas::from_int(1) == Act::CR, "from_int 1");
    check(atlas::from_int(2) == Act::CCR, "from_int 2");
    check(atlas::from_int(3) == Act::W, "from_int 3");
    check(atlas::from_int(4) == Act::NA, "from_int 4");

    // The full round-trip for every documented code.
    for (int v = 0; v <= 4; ++v) {
        check(atlas::to_int(atlas::from_int(v)) == v, "round-trip code");
    }

    // Out-of-range codes are rejected, not silently coerced.
    bool threw_high = false, threw_low = false;
    try { atlas::from_int(5); } catch (const std::out_of_range&) { threw_high = true; }
    try { atlas::from_int(-1); } catch (const std::out_of_range&) { threw_low = true; }
    check(threw_high, "from_int(5) rejected");
    check(threw_low, "from_int(-1) rejected");

    check(atlas::is_motion(Act::FW) && atlas::is_motion(Act::CR) &&
              atlas::is_motion(Act::CCR),
          "FW/CR/CCR are motion");
    check(!atlas::is_motion(Act::W) && !atlas::is_motion(Act::NA),
          "W/NA are not motion");
}

// ------------------------------------------------- forward successors ----------

void forward_successors_all_orientations() {
    const int cols = 5;
    check(atlas::forward_delta(atlas::kEast, cols) == 1, "delta east");
    check(atlas::forward_delta(atlas::kSouth, cols) == cols, "delta south");
    check(atlas::forward_delta(atlas::kWest, cols) == -1, "delta west");
    check(atlas::forward_delta(atlas::kNorth, cols) == -cols, "delta north");

    // Cross-check the offsets against the physics: a completed FW lands exactly
    // one forward_delta away for every orientation. Center cell of a 5x5 grid.
    const int rows = 5, start = 12, d = 3;
    for (int ori = 0; ori < 4; ++ori) {
        check(atlas::forward_legal(start, ori, rows, cols), "center FW legal");
        atlas::TubeState s = fresh(start, ori, d);
        for (int t = 1; t <= d; ++t) s = atlas::next_state(s, Act::FW, cols);
        check(s.location == start + atlas::forward_delta(ori, cols),
              "FW lands at forward_delta");
        check(s.orientation == ori, "FW does not rotate");
        check(s.current_action == Act::NA, "FW completed to NA");
    }
}

// ------------------------------------------- row-wrap boundary rejection -------

void forward_row_wrap_rejected() {
    const int rows = 3, cols = 4;  // cells 0..11

    // East from the final column: linear index stays in range but wraps a row.
    check(3 + 1 < rows * cols, "east target index still in range");
    check(!atlas::forward_legal(3, atlas::kEast, rows, cols),
          "east from last column rejected");

    // West from the first column: index stays in range but wraps a row.
    check(4 - 1 >= 0, "west target index still in range");
    check(!atlas::forward_legal(4, atlas::kWest, rows, cols),
          "west from first column rejected");

    // Off-grid vertical moves are rejected too.
    check(!atlas::forward_legal(0, atlas::kNorth, rows, cols), "north from row 0");
    check(!atlas::forward_legal(11, atlas::kSouth, rows, cols),
          "south from last row");

    // Interior cell: every direction is legal.
    check(atlas::forward_legal(5, atlas::kEast, rows, cols), "interior east");
    check(atlas::forward_legal(5, atlas::kSouth, rows, cols), "interior south");
    check(atlas::forward_legal(5, atlas::kWest, rows, cols), "interior west");
    check(atlas::forward_legal(5, atlas::kNorth, rows, cols), "interior north");
}

// ------------------------------------------------------ turn arithmetic --------

void turns_all_orientations() {
    // CR = clockwise (o+1) mod 4.
    check(atlas::turn_cw(0) == 1 && atlas::turn_cw(1) == 2 &&
              atlas::turn_cw(2) == 3 && atlas::turn_cw(3) == 0,
          "turn_cw cycle");

    // CCR = the simulator's (o-1)%4 with -1 patched to 3.
    check(atlas::turn_ccw(0) == 3 && atlas::turn_ccw(1) == 0 &&
              atlas::turn_ccw(2) == 1 && atlas::turn_ccw(3) == 2,
          "turn_ccw cycle");

    // PROOF (not prose): the patched signed form equals (o+3)%4 for o in 0..3.
    for (int o = 0; o < 4; ++o) {
        int signed_form = (o - 1) % 4;
        if (signed_form == -1) signed_form = 3;
        check(signed_form == (o + 3) % 4, "ccr signed == (o+3)%4");
        check(atlas::turn_ccw(o) == (o + 3) % 4, "turn_ccw == (o+3)%4");
    }

    // Cross-check against the physics: a completed CR/CCR snaps orientation.
    const int cols = 5, cell = 12, d = 3;
    for (int ori = 0; ori < 4; ++ori) {
        atlas::TubeState cr = fresh(cell, ori, d);
        atlas::TubeState ccr = fresh(cell, ori, d);
        for (int t = 1; t <= d; ++t) {
            cr = atlas::next_state(cr, Act::CR, cols);
            ccr = atlas::next_state(ccr, Act::CCR, cols);
        }
        check(cr.orientation == atlas::turn_cw(ori) && cr.location == cell,
              "CR snaps to turn_cw, no translate");
        check(ccr.orientation == atlas::turn_ccw(ori) && ccr.location == cell,
              "CCR snaps to turn_ccw, no translate");
    }
}

// --------------------------------------- d=3..10 completion on the d-th tick ----

void motion_completes_on_dth_tick() {
    const int cols = 5, cell = 12;
    for (int d = 3; d <= 10; ++d) {
        for (Act act : {Act::FW, Act::CR, Act::CCR}) {
            atlas::TubeState s = fresh(cell, 0, d);
            for (int t = 1; t <= d; ++t) {
                s = atlas::next_state(s, act, cols);
                if (t < d) {
                    check(s.current_action == act, "in progress before d");
                    check(s.counter_count == t, "counter tracks successful ticks");
                    if (act == Act::FW) check(s.location == cell, "FW not yet moved");
                    else check(s.orientation == 0, "turn not yet snapped");
                } else {
                    check(s.counter_count == 0, "counter wraps at d");
                    check(s.current_action == Act::NA, "completed to NA on d-th tick");
                }
            }
        }
    }
}

// ------------------------------- mid-action pause/resume at every counter -------

void mid_action_pause_resume_every_counter() {
    const int cols = 5, cell = 12;
    for (int d = 3; d <= 10; ++d) {
        for (Act act : {Act::FW, Act::CR, Act::CCR}) {
            for (int k = 1; k < d; ++k) {
                atlas::TubeState s = committed(cell, 0, act, k, d);

                // Pause twice: a committed W makes NO counter progress and keeps
                // the same spatial action -- this is STOP/delay physics.
                atlas::TubeState p = atlas::next_state(s, Act::W, cols);
                p = atlas::next_state(p, Act::W, cols);
                check(p.counter_count == k, "committed W does not advance counter");
                check(p.current_action == act, "committed W keeps the action");
                check(p.location == cell, "committed W does not translate");
                check(p.orientation == 0, "committed W does not rotate");
                check(p.timestep == 2, "each W still consumes a tick");

                // Resume from the paused state: one successful tick advances.
                atlas::TubeState r = atlas::next_state(p, act, cols);
                if (k + 1 < d) {
                    check(r.counter_count == k + 1, "resume advances counter");
                    check(r.current_action == act, "resume keeps the action");
                } else {
                    check(r.counter_count == 0, "resume on last tick completes");
                    check(r.current_action == Act::NA, "resume completes to NA");
                }
            }
        }
    }
}

// -------------------------- committed action cannot be replaced ----------------

void committed_action_is_not_replaceable() {
    const int cols = 5, cell = 12, d = 3;

    // Mid-FW: requesting CR/CCR/NA is ignored; the committed FW continues.
    for (Act requested : {Act::CR, Act::CCR, Act::NA, Act::FW}) {
        atlas::TubeState s = committed(cell, 0, Act::FW, 1, d);
        atlas::TubeState n = atlas::next_state(s, requested, cols);
        check(n.current_action == Act::FW, "committed FW ignores other request");
        check(n.counter_count == 2, "committed FW keeps advancing");
        check(n.orientation == 0, "committed FW does not rotate on a CR request");
    }
    // Drive the committed FW to completion under a CR request: it moves forward,
    // it does NOT rotate.
    {
        atlas::TubeState s = committed(cell, 0, Act::FW, 1, d);
        s = atlas::next_state(s, Act::CR, cols);  // count 2
        s = atlas::next_state(s, Act::CR, cols);  // count 3 -> completes as FW
        check(s.location == cell + atlas::forward_delta(0, cols),
              "committed FW completes forward, not a turn");
        check(s.orientation == 0, "committed FW completion keeps orientation");
    }

    // The type system also forbids fabricating a FrozenPrefix whose action
    // disagrees with the robot: FrozenPrefix has no public (Act,int) constructor.
    atlas::RobotState rs(7, cell, 0, Act::FW, 1, d, 1, 10, false, 0);
    std::optional<atlas::FrozenPrefix> fp = rs.frozen_prefix();
    check(fp.has_value(), "committed robot has a frozen prefix");
    check(fp->action() == Act::FW, "frozen prefix action == committed action");
    check(fp->remaining_ticks() == d - 1, "frozen prefix remaining == max-count");
}

// ---------------- planner W vs staged W vs executor STOP: distinct -------------

void wait_intents_are_distinct() {
    // Type-level: none of the three intents converts to another, so a hint can
    // never be handed to the queue and a STOP can never be mistaken for a wait.
    static_assert(!std::is_convertible<atlas::RouteAction, atlas::StagedEntry>::value, "");
    static_assert(!std::is_convertible<atlas::StagedEntry, atlas::RouteAction>::value, "");
    static_assert(!std::is_convertible<atlas::StagedEntry, atlas::TickCommand>::value, "");
    static_assert(!std::is_convertible<atlas::RouteAction, atlas::TickCommand>::value, "");
    static_assert(!std::is_convertible<Act, atlas::TickCommand>::value, "");
    static_assert(!std::is_convertible<atlas::TickCommand, Act>::value, "");
    static_assert(!std::is_convertible<Act, atlas::RouteAction>::value, "");
    static_assert(!std::is_convertible<atlas::RouteAction, Act>::value, "");

    // Planner W is a temporal hint, NOT a spatial route edge.
    atlas::RouteAction hint = atlas::RouteAction::wait_hint();
    check(hint.is_wait_hint() && !hint.is_motion(), "planner W is a hint");
    check(hint.action() == Act::W, "hint underlying action is W");
    atlas::RouteAction step = atlas::RouteAction::motion(Act::FW);
    check(step.is_motion() && !step.is_wait_hint() && step.action() == Act::FW,
          "route motion step");

    // A route step / staged entry can only be a motion action; W is not a motion.
    bool route_rejects_w = false, staged_rejects_w = false, route_rejects_na = false;
    try { atlas::RouteAction::motion(Act::W); }
    catch (const std::invalid_argument&) { route_rejects_w = true; }
    try { atlas::StagedEntry::motion(Act::W); }
    catch (const std::invalid_argument&) { staged_rejects_w = true; }
    try { atlas::RouteAction::motion(Act::NA); }
    catch (const std::invalid_argument&) { route_rejects_na = true; }
    check(route_rejects_w, "RouteAction::motion rejects W");
    check(staged_rejects_w, "StagedEntry::motion rejects W");
    check(route_rejects_na, "RouteAction::motion rejects NA");

    atlas::StagedEntry staged_wait = atlas::StagedEntry::wait();
    atlas::StagedEntry staged_move = atlas::StagedEntry::motion(Act::CR);
    check(staged_wait.is_wait() && !staged_wait.is_motion(), "staged W is a wait");
    check(staged_move.is_motion() && !staged_move.is_wait(), "staged CR is a motion");

    check(atlas::TickCommand::GO != atlas::TickCommand::STOP, "GO != STOP");

    // Physics distinction the types sit on top of:
    //   staged W  = an UNCOMMITTED W = a real wait tick (action becomes NA, the
    //               queue entry is consumed, zero counter progress);
    //   STOP/delay = a committed W = a pause (action retained, counter unchanged).
    const int cols = 5, cell = 12, d = 3;

    atlas::TubeState idle = fresh(cell, 0, d);
    atlas::TubeState waited = atlas::next_state(idle, Act::W, cols);
    check(waited.location == cell, "staged W does not move");
    check(waited.counter_count == 0, "staged W makes no counter progress");
    check(waited.current_action == Act::NA, "staged W leaves no committed action");
    check(waited.timestep == 1, "staged W consumes one tick");

    atlas::TubeState moving = committed(cell, 0, Act::FW, 1, d);
    atlas::TubeState stopped = atlas::next_state(moving, Act::W, cols);
    check(stopped.location == cell, "STOP does not move");
    check(stopped.counter_count == 1, "STOP does not advance the counter");
    check(stopped.current_action == Act::FW, "STOP keeps the committed action");
    check(stopped.timestep == 1, "STOP consumes one tick");
}

// -------------------- RobotState views and lossless TubeState round-trip -------

void robot_state_views_and_conversion() {
    // Boundary robot: a boundary view exists, no frozen prefix.
    atlas::RobotState at_boundary(3, 12, 2, Act::NA, 0, 3, 1, 10, false, 42);
    std::optional<atlas::BoundaryState> bs = at_boundary.boundary_state();
    check(bs.has_value(), "boundary robot yields a boundary state");
    check(bs->cell() == 12 && bs->orientation() == 2, "boundary fields");
    check(!at_boundary.frozen_prefix().has_value(), "boundary robot has no prefix");
    check(!at_boundary.is_committed(), "boundary robot is not committed");

    // Committed robot: no boundary view, a frozen prefix instead.
    atlas::RobotState mid(3, 12, 2, Act::CR, 2, 5, 1, 10, true, 42);
    check(!mid.boundary_state().has_value(), "committed robot has no boundary");
    check(mid.is_committed(), "mid robot is committed");
    std::optional<atlas::FrozenPrefix> fp = mid.frozen_prefix();
    check(fp.has_value() && fp->action() == Act::CR, "committed prefix action");
    check(fp->remaining_ticks() == 3, "remaining == counter_max - counter_count");

    // Lossless projection: RobotState -> TubeState carries every physics field.
    atlas::TubeState t = mid.to_tube_state();
    check(t.location == 12 && t.orientation == 2 && t.current_action == Act::CR,
          "to_tube_state physics fields");
    check(t.counter_count == 2 && t.counter_max == 5 && t.timestep == 42,
          "to_tube_state counter/tick fields");

    // Round-trip through TubeState plus the RobotState-only fields is exact.
    atlas::RobotState back = atlas::RobotState::from_tube_state(
        mid.to_tube_state(), mid.robot_id(), mid.delay_min(), mid.delay_max(),
        mid.in_delay());
    check(back == mid, "RobotState round-trips losslessly through TubeState");
}

// Compile-time guard: a FrozenPrefix cannot be minted from a raw (Act,int); only
// RobotState (its friend) can, so its action always matches the committed robot.
static_assert(!std::is_constructible<atlas::FrozenPrefix, Act, int>::value,
              "FrozenPrefix must not be publicly constructible");

}  // namespace

int main() {
    enum_round_trip();
    forward_successors_all_orientations();
    forward_row_wrap_rejected();
    turns_all_orientations();
    motion_completes_on_dth_tick();
    mid_action_pause_resume_every_counter();
    committed_action_is_not_replaceable();
    wait_intents_are_distinct();
    robot_state_views_and_conversion();
    std::printf("action_state: OK (%d checks)\n", g_checks);
    return 0;
}

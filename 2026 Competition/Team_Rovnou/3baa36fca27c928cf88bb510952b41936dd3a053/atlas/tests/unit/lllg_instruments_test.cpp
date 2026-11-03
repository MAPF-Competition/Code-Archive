// N0 (S3b recovery plan section 4): THE FIVE INSTRUMENTS. Measurements taken without
// these are invalid, and the S3 HARM forensics proved each gap the hard way:
//
//   * GAP1 (N0a): small_lllg_plan filled the published plan but never plan.disposition,
//     so the controller's pre-seeded kNoRoute survived every LLLG window and the M0
//     no_route=0.769 headline was a CONSTANT ARTIFACT, not a measurement.
//   * GAP2 (N0b): the in-search PIBT counters were merged into LllgTelemetry and never
//     copied into the PibtTelemetry the [ATLAS:PIBT] line prints, so the joint layer's
//     own engagement read all-zero exactly on the windows under investigation.
//   * GAP3 (N0c): no [ATLAS:LLLG] line was emitted at all; the guidance engagement
//     band (gfc_req) that the N1 validation ladder gates on was unprintable.
//   * N0d: derive_hold_ledger's held_contended (field-based, post-hoc) and pibt.cpp
//     record_outcome's held_contended (solver-based, in-decision) have DIFFERENT
//     meanings; an [ATLAS:HOLD] line that does not name its source invites the exact
//     invalid A/B the registry refuses. `derived` + hold_src token make the source
//     explicit.
//
// Framework-FREE: stdlib + atlas headers only. Convention: check()/g_fail/main.
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/episode_snapshot.h"
#include "core/loss_class.h"
#include "core/orientation.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "integration/controller_runtime.h"
#include "integration/snapshot_adapter.h"
#include "joint/goal_distance.h"
#include "joint/lllg/planner.h"
#include "joint/lllg/telemetry.h"
#include "runtime/deadline.h"

namespace {

using atlas::Act;
using atlas::AgentSize;
using atlas::AssignmentGeneration;
using atlas::ControllerRuntime;
using atlas::Deadline;
using atlas::EpisodeSnapshot;
using atlas::GoalDistance;
using atlas::GridView;
using atlas::LllgOutcome;
using atlas::LllgTelemetry;
using atlas::PibtTelemetry;
using atlas::PlanDisposition;
using atlas::RobotState;
using atlas::RuntimeParams;
using atlas::SmallLllgProfile;
using atlas::SmallLllgRequest;
using atlas::SmallLllgResult;
using atlas::SnapshotInputs;
using atlas::TaskObservation;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "lllg_instruments: FAIL: %s\n", what);
    }
}

constexpr int kRobots = 6;
constexpr int kHorizon = 5;
constexpr int kDuration = 3;

// ---------------------------------------------------------------- the fixture ----
// Byte-for-byte the loader and construction discipline of lllg_planner_test.cpp: the
// fixture is a function of the tracked map file and integer arithmetic alone.

struct LoadedMap {
    bool ok = false;
    int rows = 0;
    int cols = 0;
    std::vector<int> cells;
};

LoadedMap load_map(const std::string& relative) {
    const std::string roots[] = {"../", "", "../../"};
    for (const std::string& root : roots) {
        std::ifstream f(root + relative);
        if (!f.is_open()) continue;
        LoadedMap m;
        std::string line;
        std::getline(f, line);
        std::getline(f, line);
        m.rows = std::atoi(line.c_str() + line.find(' ') + 1);
        std::getline(f, line);
        m.cols = std::atoi(line.c_str() + line.find(' ') + 1);
        std::getline(f, line);
        m.cells.assign(static_cast<std::size_t>(m.rows) * static_cast<std::size_t>(m.cols), 0);
        for (int r = 0; r < m.rows; ++r) {
            if (!std::getline(f, line)) return LoadedMap{};
            if (static_cast<int>(line.size()) < m.cols) return LoadedMap{};
            for (int c = 0; c < m.cols; ++c) {
                const char ch = line[static_cast<std::size_t>(c)];
                m.cells[static_cast<std::size_t>(r) * static_cast<std::size_t>(m.cols) +
                        static_cast<std::size_t>(c)] = (ch == '@' || ch == 'T') ? 1 : 0;
            }
        }
        m.ok = true;
        return m;
    }
    return LoadedMap{};
}

struct Fixture {
    LoadedMap map;
    std::vector<RobotState> robots;
    std::vector<TaskObservation> tasks;

    bool build(const std::string& relative) {
        map = load_map(relative);
        if (!map.ok) return false;
        std::vector<int> free_cells;
        for (int i = 0; i < map.rows * map.cols; ++i) {
            if (map.cells[static_cast<std::size_t>(i)] == 0) free_cells.push_back(i);
        }
        const std::size_t n_free = free_cells.size();
        for (int r = 0; r < kRobots; ++r) {
            const int cell = free_cells[static_cast<std::size_t>(r) * 97 % n_free];
            robots.push_back(
                RobotState(r, cell, atlas::kEast, Act::NA, 0, kDuration, 0, 0, false, 0));
        }
        for (int t = 0; t < kRobots; ++t) {
            TaskObservation ob;
            ob.task_id = 100 + t;
            ob.ordered_locations = {free_cells[static_cast<std::size_t>(t) * 211 % n_free],
                                    free_cells[static_cast<std::size_t>(t) * 331 % n_free]};
            tasks.push_back(ob);
        }
        return true;
    }

    GridView grid() const { return GridView{map.rows, map.cols, &map.cells}; }
};

SmallLllgRequest request_of(const Fixture& fx) {
    SmallLllgRequest req;
    req.generation_id = 7;
    req.states = fx.robots;
    req.goal_cell.assign(static_cast<std::size_t>(kRobots), -1);
    req.residual_digest.assign(static_cast<std::size_t>(kRobots), 0);
    for (int r = 0; r < kRobots; ++r) {
        req.goal_cell[static_cast<std::size_t>(r)] =
            fx.tasks[static_cast<std::size_t>(r)].ordered_locations[0];
        req.priority_order.push_back(r);
    }
    return req;
}

// One planned controller window (knob on/off), so the controller-side surfacing of each
// instrument can be asserted against the SAME entry the bridge prints from.
RuntimeParams params_of(bool knob_on) {
    RuntimeParams p;
    p.small_lllg = knob_on;
    return p;
}

struct Window {
    ControllerRuntime planner;
    Window(const Fixture& fx, bool knob_on)
        : planner(fx.grid(), AgentSize{1.0f}, kRobots, params_of(knob_on)) {}
};

void plan_one_window(const Fixture& fx, ControllerRuntime& planner) {
    SnapshotInputs in;
    in.rows = fx.map.rows;
    in.cols = fx.map.cols;
    in.map = fx.map.cells;
    in.simulation_tick = 0;
    in.action_duration = kDuration;
    for (const RobotState& s : fx.robots) in.actual.push_back(atlas::observe(s));
    in.planning_start = in.actual;
    in.tasks = fx.tasks;
    in.accepted_assignments.assign(static_cast<std::size_t>(kRobots), -1);
    in.staged_head_actions.assign(static_cast<std::size_t>(kRobots), -1);
    const EpisodeSnapshot snap = atlas::build_snapshot(in);
    const AssignmentGeneration asg = planner.schedule(snap);
    planner.plan(snap, asg, Deadline::unlimited(), kHorizon);
}

// THE SPEC OF N0a, restated independently: the slot-0 bucket a robot must be filed
// under, recomputed here from (grid, dist, state, goal, action) alone so the test does
// not trust the implementation it checks.
PlanDisposition expected_slot0(const GridView& grid, GoalDistance& dist,
                               const RobotState& s, int goal, Act a) {
    if (atlas::is_motion(a)) return PlanDisposition::kPlanned;
    if (goal < 0) return PlanDisposition::kNoErrand;
    const int own = s.cell();
    const int h_own = dist.distance(goal, own);
    if (h_own == 0) return PlanDisposition::kAtErrand;
    if (h_own < GoalDistance::kUnreachable) {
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
            if ((*grid.map)[static_cast<std::size_t>(nb)] == 1) continue;
            const int nd = dist.distance(goal, nb);
            if (nd >= GoalDistance::kUnreachable) continue;
            if (nd < h_own) return PlanDisposition::kHeld;  // a better cell existed: contended
        }
    }
    return PlanDisposition::kNoRoute;  // nothing closer: the route's problem, honestly named
}

// ---- N0a: a complete plan carries the joint layer's own per-robot verdict ----------

void a_complete_plan_fills_a_disposition_for_every_robot(const Fixture& fx) {
    const GridView grid = fx.grid();
    GoalDistance dist(grid);
    dist.begin_window(1000000);

    // Two deliberate bucket probes: robot 4 stands ON its errand (kAtErrand unless it is
    // pushed into a motion), robot 5 has NO errand at all (kNoErrand unless pushed).
    SmallLllgRequest req = request_of(fx);
    req.goal_cell[4] = fx.robots[4].cell();
    req.goal_cell[5] = -1;

    const SmallLllgResult r =
        atlas::small_lllg_plan(req, atlas::AcceptedLllgSeed{}, grid, AgentSize{1.0f},
                               SmallLllgProfile{}, atlas::PibtCaps{}, dist,
                               Deadline::unlimited());
    check(r.complete, "PREMISE: the fixture window publishes a complete plan");
    check(r.plan.disposition.size() == static_cast<std::size_t>(kRobots),
          "N0a: disposition covers the fleet (today the vector is EMPTY -- GAP1)");
    if (r.plan.disposition.size() != static_cast<std::size_t>(kRobots)) return;

    int planned = 0;
    bool law = true;
    for (int i = 0; i < kRobots; ++i) {
        const std::size_t ri = static_cast<std::size_t>(i);
        const Act a0 = r.plan.actions[ri].front();
        const PlanDisposition want =
            expected_slot0(grid, dist, req.states[ri], req.goal_cell[ri], a0);
        if (r.plan.disposition[ri] != want) law = false;
        if (r.plan.disposition[ri] == PlanDisposition::kPlanned) ++planned;
        // kPlanned if and only if slot 0 is a motion: the two claims must never drift.
        if ((r.plan.disposition[ri] == PlanDisposition::kPlanned) != atlas::is_motion(a0)) {
            law = false;
        }
    }
    check(law, "N0a: every robot's slot-0 bucket equals the ledger spec, recomputed");
    check(planned > 0, "N0a: a moving fixture window books at least one kPlanned");
    check(r.plan.disposition[5] == PlanDisposition::kNoErrand ||
              r.plan.disposition[5] == PlanDisposition::kPlanned,
          "N0a: the no-errand probe is kNoErrand (or kPlanned when pushed) -- never kNoRoute");
    check(r.plan.disposition[4] == PlanDisposition::kAtErrand ||
              r.plan.disposition[4] == PlanDisposition::kPlanned,
          "N0a: the at-errand probe is kAtErrand (or kPlanned when pushed) -- never kNoRoute");

    // Determinism: the instrument must not perturb the plan or itself across identical calls.
    const SmallLllgResult r2 =
        atlas::small_lllg_plan(req, atlas::AcceptedLllgSeed{}, grid, AgentSize{1.0f},
                               SmallLllgProfile{}, atlas::PibtCaps{}, dist,
                               Deadline::unlimited());
    check(r2.plan.actions == r.plan.actions && r2.plan.disposition == r.plan.disposition,
          "N0a: two identical calls produce identical actions AND dispositions");
}

void an_lllg_window_overwrites_the_preseeded_no_route(const Fixture& fx) {
    Window w(fx, /*knob_on=*/true);
    check(w.planner.small_lllg_active(), "PREMISE: the maze signature resolves active");
    plan_one_window(fx, w.planner);
    check(w.planner.last_lllg_outcome() == LllgOutcome::kSelected,
          "PREMISE: the window is an LLLG publication");

    const std::vector<PlanDisposition>& disp = w.planner.plan_disposition();
    check(disp.size() == static_cast<std::size_t>(kRobots),
          "controller: the M0 disposition covers the fleet");
    const std::vector<std::vector<Act>>& scheds = w.planner.order_schedules();
    int moving = 0;
    bool planned_ok = true;
    for (int r = 0; r < kRobots; ++r) {
        const std::size_t ri = static_cast<std::size_t>(r);
        if (scheds[ri].empty() || !atlas::is_motion(scheds[ri].front())) continue;
        ++moving;
        if (disp[ri] != PlanDisposition::kPlanned) planned_ok = false;
    }
    check(moving > 0, "PREMISE: some robot's published head is a motion");
    check(planned_ok,
          "N0a: a robot whose published head is a motion is kPlanned -- the pre-seeded "
          "kNoRoute constant (M0 no_route=0.769, the GAP1 artifact) does not survive");
}

// ---- N0b: the in-search PIBT counters reach the ledger the bridge prints ----------

void the_search_side_pibt_counters_reach_the_hold_ledger(const Fixture& fx) {
    const GridView grid = fx.grid();
    GoalDistance dist(grid);
    dist.begin_window(1000000);
    const SmallLllgResult r =
        atlas::small_lllg_plan(request_of(fx), atlas::AcceptedLllgSeed{}, grid, AgentSize{1.0f},
                               SmallLllgProfile{}, atlas::PibtCaps{}, dist,
                               Deadline::unlimited());
    check(r.complete, "PREMISE: the fixture window publishes a complete plan");
    check(r.tel.pibt_nodes > 0, "PREMISE: the search ran PIBT (LllgTelemetry has the nodes)");
    check(r.plan.telemetry.nodes == r.tel.pibt_nodes && r.plan.telemetry.nodes > 0,
          "N0b: nodes reach PibtTelemetry -- [ATLAS:PIBT] prints nodes>0 on an LLLG window");
    check(r.plan.telemetry.pushes == r.tel.pibt_pushes,
          "N0b: pushes are copied, not re-derived");
    check(r.plan.telemetry.demoted_by_certificate == r.tel.certificate_demotions,
          "N0b: certificate demotions are copied under their PIBT name");
    check(r.plan.telemetry.rot_geometry == 0 && r.plan.telemetry.rot_shape == 0 &&
              r.plan.telemetry.rot_contention == 0,
          "N0b: rot_* stay zero -- they are NOT collected in-search, and a zero that means "
          "'not measured' must not impersonate a measurement");

    // The controller surfaces the same entry the bridge accumulates into [ATLAS:PIBT].
    Window w(fx, /*knob_on=*/true);
    plan_one_window(fx, w.planner);
    check(w.planner.last_lllg_outcome() == LllgOutcome::kSelected,
          "PREMISE: the controller window is an LLLG publication");
    check(w.planner.last_pibt_telemetry().nodes > 0,
          "N0b: the controller's last_pibt_telemetry carries nodes>0 (GAP2 closed)");
}

// ---- N0d: the hold ledger names its source -----------------------------------------

void derived_marks_the_hold_ledger_source(const Fixture& fx) {
    check(!PibtTelemetry{}.derived,
          "N0d: `derived` defaults to false -- every existing user is untouched");

    const GridView grid = fx.grid();
    GoalDistance dist(grid);
    dist.begin_window(1000000);
    const SmallLllgResult r =
        atlas::small_lllg_plan(request_of(fx), atlas::AcceptedLllgSeed{}, grid, AgentSize{1.0f},
                               SmallLllgProfile{}, atlas::PibtCaps{}, dist,
                               Deadline::unlimited());
    check(r.complete && r.plan.telemetry.derived,
          "N0d: an LLLG plan's hold ledger says derived=true");

    Window off(fx, /*knob_on=*/false);
    plan_one_window(fx, off.planner);
    check(!off.planner.last_pibt_telemetry().derived,
          "N0d: the OFF path's rollout ledger stays solver-sourced (derived=false)");

    // The golden token, both values: what the [ATLAS:HOLD] line appends.
    check(std::strcmp(atlas::hold_src_token(false), "solver") == 0,
          "N0d: hold_src token for the solver ledger is exactly 'solver'");
    check(std::strcmp(atlas::hold_src_token(true), "derived") == 0,
          "N0d: hold_src token for the derived ledger is exactly 'derived'");
}

// ---- N0c: the per-window [ATLAS:LLLG] line, emitted only when active ---------------

void the_lllg_line_appears_only_when_active(const Fixture& fx) {
    LllgTelemetry tel;
    tel.guidance_paths = 6;
    tel.replanned_paths = 2;
    tel.terminal_hold_paths = 1;
    tel.reused_paths = 3;
    tel.guided_first_choices_requested = 5;
    tel.guided_first_choices_certified = 4;
    tel.seed_slots_reused = 7;
    tel.high_level_nodes_created = 9;
    tel.successors_certified = 8;
    tel.continuity_uses = 0;
    // N2 (S3b): the acceptance-guard rejection total and the fleet-max hold streak
    // joined the registered format; the pinned bytes below carry them.
    tel.guard_rejections = 1;
    tel.hold_streak_max = 4;

    char buf[512];
    const int n =
        atlas::format_lllg_line(buf, sizeof buf, /*active=*/true, LllgOutcome::kSelected, tel);
    check(n > 0, "N0c: an active window formats a line");
    check(std::strcmp(buf,
                      "[ATLAS:LLLG] owner=planner outcome=selected guidance_paths=6 "
                      "replanned=2 terminal_hold=1 gfc_req=5 gfc_cert=4 seed_slots_reused=7 "
                      "high_level_nodes=9 successors_certified=8 continuity_uses=0 "
                      "guard_rejections=1 hold_streak_max=4") == 0,
          "N0c: the line is byte-for-byte the registered format");

    buf[0] = 'x';
    const int off =
        atlas::format_lllg_line(buf, sizeof buf, /*active=*/false, LllgOutcome::kDisabled, tel);
    check(off == 0 && buf[0] == '\0',
          "N0c: an INACTIVE window emits NOTHING -- the OFF path gains no line and no "
          "parser learns a token that is sometimes a lie");

    // Against a real window: the controller's accessors feed the formatter directly.
    Window on(fx, /*knob_on=*/true);
    plan_one_window(fx, on.planner);
    const LllgTelemetry real = on.planner.last_lllg_telemetry();
    const int rn = atlas::format_lllg_line(buf, sizeof buf, on.planner.small_lllg_active(),
                                           on.planner.last_lllg_outcome(), real);
    check(rn > 0 && std::strstr(buf, "outcome=selected") != nullptr,
          "N0c: a real LLLG window formats outcome=selected");
    check(std::strstr(buf, "guidance_paths=") != nullptr &&
              std::strstr(buf, "gfc_req=") != nullptr,
          "N0c: the engagement-band fields the N1 gate reads are on the line");

    Window offw(fx, /*knob_on=*/false);
    plan_one_window(fx, offw.planner);
    const LllgTelemetry none = offw.planner.last_lllg_telemetry();
    const int on_off = atlas::format_lllg_line(buf, sizeof buf, offw.planner.small_lllg_active(),
                                               offw.planner.last_lllg_outcome(), none);
    check(on_off == 0, "N0c: the OFF controller's window formats NO line");
}

}  // namespace

int main() {
    Fixture fx;
    if (!fx.build("example_problems/maze.domain/maps/maze-32-32-2.map")) {
        std::fprintf(stderr, "lllg_instruments: FAIL: maze-32-32-2.map not readable\n");
        return 1;
    }

    a_complete_plan_fills_a_disposition_for_every_robot(fx);
    an_lllg_window_overwrites_the_preseeded_no_route(fx);
    the_search_side_pibt_counters_reach_the_hold_ledger(fx);
    derived_marks_the_hold_ledger_source(fx);
    the_lllg_line_appears_only_when_active(fx);

    if (g_fail != 0) {
        std::fprintf(stderr, "lllg_instruments: FAILED (%d of %d checks)\n", g_fail, g_checks);
        return 1;
    }
    std::printf("lllg_instruments: OK (%d checks)\n", g_checks);
    return 0;
}

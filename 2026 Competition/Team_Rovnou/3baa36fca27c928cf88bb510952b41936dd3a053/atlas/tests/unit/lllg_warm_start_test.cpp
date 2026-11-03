// P6 RED -- the ACCEPTED-PLAN WARM START (LLLG_Pi): the next window's guidance is seeded
// from the UNCONSUMED SUFFIX of the previously ACCEPTED plan, per robot, reconciled
// against what the executor actually did. Framework-FREE: stdlib + atlas headers only.
//
// WHAT THESE FIXTURES PIN, AND WHY EACH ONE EXISTS.
//
//   * A seed is a claim about the FUTURE of a plan that the executor is already halfway
//     through. The only honest way to know how much of it survived is to REPLAY it
//     through the same physics the executor runs (the Atlas tube model, one full action
//     = counter_max ticks) and see where the fleet actually is. A prefix-length guessed
//     from tick arithmetic would drift the first time a robot is delayed.
//   * Reuse needs IDENTITY, not just geometry. A robot standing on the right cell for
//     the wrong errand is the single most dangerous warm start there is: it looks
//     reusable and it drives the fleet at a goal that no longer exists. So goal,
//     residual digest, profile, and accepted-generation identity are all conjuncts, and
//     each one has its own fixture and its own NAMED cause.
//   * The causes are a CLOSED enum. A fixture per cause is the only thing that stops a
//     future maintainer from adding an `other` bucket -- the bucket where a mechanism
//     that has quietly stopped reusing anything hides while its totals still look fine.
//   * Section 9 conservation: every seed slot has exactly ONE fate. Every fixture below
//     asserts slots_considered == slots_reused + slots_invalidated, because a counter
//     that does not close is not evidence.
#include <cstdio>
#include <stdexcept>
#include <vector>

#include "core/action.h"
#include "core/robot_state.h"
#include "geom/box_motion.h"
#include "joint/lllg/types.h"
#include "joint/lllg/warm_start.h"

namespace {

using atlas::AcceptedLllgSeed;
using atlas::Act;
using atlas::GridView;
using atlas::RobotState;
using atlas::SmallLllgProfile;
using atlas::WarmStartCause;
using atlas::WarmStartResult;
using atlas::warm_start;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "lllg_warm_start: FAIL: %s\n", what);
    }
}

// An 8x8 open grid. Cell = row * 8 + col; east (+1) is the readable direction.
constexpr int kRows = 8;
constexpr int kCols = 8;

std::vector<int> open_map() { return std::vector<int>(kRows * kCols, 0); }

GridView grid_of(const std::vector<int>& m) { return GridView{kRows, kCols, &m}; }

// A robot AT AN ACTION BOUNDARY: no action in progress, so it may be freely routed.
// d is counter_max -- the number of ticks one action takes.
RobotState rb(int id, int cell, int ori, int d = 1) {
    return RobotState(id, cell, ori, Act::NA, 0, d, 0, 0, false, 0);
}

// A robot MID-ACTION: the counter has started, so `act` is committed and the executor
// will finish it whatever the planner says. Note the tube model keeps the robot's cell
// and orientation at their PRE-action values until the counter completes.
RobotState mid(int id, int cell, int ori, Act act, int count, int d) {
    return RobotState(id, cell, ori, act, count, d, 0, 0, false, count);
}

const char* name_of(Act a) {
    switch (a) {
        case Act::FW: return "FW";
        case Act::CR: return "CR";
        case Act::CCR: return "CCR";
        case Act::W: return "W";
        default: return "NA";
    }
}

// The section 9 law, asserted on EVERY fixture: a seed slot is either reused or
// invalidated, never both, never neither.
void check_closes(const WarmStartResult& r, const char* what) {
    check(r.closes(), what);
    if (!r.closes()) {
        std::fprintf(stderr,
                     "lllg_warm_start:   considered=%lld reused=%lld invalidated=%lld\n",
                     r.slots_considered, r.slots_reused, r.slots_invalidated);
    }
}

bool is_all_wait(const std::vector<Act>& s, std::size_t from) {
    for (std::size_t i = from; i < s.size(); ++i) {
        if (s[i] != Act::W) return false;
    }
    return true;
}

// A seed that is ACCEPTED (a real generation id) and internally consistent. Fixtures
// below mutate their own COPY of it -- never a shared one.
AcceptedLllgSeed accepted_seed(const std::vector<std::vector<Act>>& schedule,
                              const std::vector<RobotState>& root,
                              const std::vector<int>& goal,
                              const std::vector<std::uint64_t>& residual) {
    AcceptedLllgSeed s;
    s.generation_id = 7;
    s.profile_hash = SmallLllgProfile{}.hash();
    s.schedule = schedule;
    s.root = root;
    s.goal_cell = goal;
    s.residual_digest = residual;
    return s;
}

// ---------------------------------------------------------------------------------
// 1. One completed slot reuses the EXACT remaining suffix, terminal-padded.
// ---------------------------------------------------------------------------------
void one_completed_slot_reuses_the_exact_suffix() {
    const std::vector<int> m = open_map();
    const SmallLllgProfile profile;
    const AcceptedLllgSeed seed = accepted_seed({{Act::FW, Act::FW, Act::CR}},
                                                {rb(0, 9, 0)}, {11}, {0xA1ull});
    // The executor completed slot 0 (FW): the robot is one cell east, at a boundary.
    const std::vector<RobotState> now = {rb(0, 10, 0)};

    const WarmStartResult r =
        warm_start(seed, now, {11}, {0xA1ull}, profile, grid_of(m));

    check(r.cause.size() == 1 && r.cause[0] == WarmStartCause::kReused,
          "one completed slot: the surviving suffix is REUSED");
    check(r.seed.size() == 1 &&
              r.seed[0].size() == static_cast<std::size_t>(profile.guidance_horizon),
          "one completed slot: the seed is padded to the guidance horizon");
    if (r.seed.size() == 1 && r.seed[0].size() == 8) {
        check(r.seed[0][0] == Act::FW && r.seed[0][1] == Act::CR,
              "one completed slot: the suffix is the exact unconsumed remainder");
        check(is_all_wait(r.seed[0], 2),
              "one completed slot: the pad is terminal HOLDS, not invented motions");
        if (r.seed[0][0] != Act::FW || r.seed[0][1] != Act::CR) {
            std::fprintf(stderr, "lllg_warm_start:   got %s %s\n", name_of(r.seed[0][0]),
                         name_of(r.seed[0][1]));
        }
    }
    check(r.slots_considered == 3 && r.slots_reused == 2 && r.slots_invalidated == 1,
          "one completed slot: 3 considered = 2 reused + 1 consumed");
    check_closes(r, "one completed slot: the seed-slot ledger closes");
}

// ---------------------------------------------------------------------------------
// 2. Two robots with DIFFERENT realized progress consume different prefix lengths.
//    A delayed robot (zero progress) must reuse its WHOLE schedule, not be punished
//    for standing still.
// ---------------------------------------------------------------------------------
void different_progress_consumes_different_prefixes() {
    const std::vector<int> m = open_map();
    const SmallLllgProfile profile;
    const AcceptedLllgSeed seed = accepted_seed(
        {{Act::FW, Act::FW, Act::CR}, {Act::FW, Act::FW, Act::FW}},
        {rb(0, 9, 0), rb(1, 17, 0)}, {11, 20}, {0xA1ull, 0xB2ull});
    // Robot 0 completed two slots; robot 1 was delayed and completed none.
    const std::vector<RobotState> now = {rb(0, 11, 0), rb(1, 17, 0)};

    const WarmStartResult r =
        warm_start(seed, now, {11, 20}, {0xA1ull, 0xB2ull}, profile, grid_of(m));

    check(r.cause.size() == 2 && r.cause[0] == WarmStartCause::kReused &&
              r.cause[1] == WarmStartCause::kReused,
          "different progress: both robots reuse");
    check(r.seed.size() == 2 && r.seed[0].size() == 8 && r.seed[1].size() == 8,
          "different progress: both seeds fill the guidance horizon");
    if (r.seed.size() == 2 && r.seed[0].size() == 8 && r.seed[1].size() == 8) {
        check(r.seed[0][0] == Act::CR && is_all_wait(r.seed[0], 1),
              "different progress: the advanced robot keeps only its 1-slot tail");
        check(r.seed[1][0] == Act::FW && r.seed[1][1] == Act::FW &&
                  r.seed[1][2] == Act::FW && is_all_wait(r.seed[1], 3),
              "different progress: the delayed robot keeps its whole schedule");
    }
    check(r.slots_considered == 6 && r.slots_reused == 4 && r.slots_invalidated == 2,
          "different progress: 6 considered = 4 reused + 2 consumed");
    check_closes(r, "different progress: the seed-slot ledger closes");
}

// ---------------------------------------------------------------------------------
// 3. A MID-ACTION committed robot keeps its current action and only a suffix that sits
//    BEHIND it. A seed whose head disagreed with the action already in flight would be
//    a lie the executor cannot obey.
// ---------------------------------------------------------------------------------
void a_committed_robot_keeps_its_action_and_a_compatible_suffix() {
    const std::vector<int> m = open_map();
    const SmallLllgProfile profile;
    const AcceptedLllgSeed seed = accepted_seed({{Act::FW, Act::FW, Act::CR}},
                                                {rb(0, 9, 0, 3)}, {11}, {0xA1ull});
    // Slot 0 (FW) completed; the robot is 1 tick into slot 1 (FW), so the tube still
    // reports it on cell 10 facing east.
    const std::vector<RobotState> now = {mid(0, 10, 0, Act::FW, 1, 3)};

    const WarmStartResult r =
        warm_start(seed, now, {11}, {0xA1ull}, profile, grid_of(m));

    check(r.cause.size() == 1 && r.cause[0] == WarmStartCause::kReused,
          "committed robot: the compatible suffix is REUSED");
    if (r.seed.size() == 1 && r.seed[0].size() == 8) {
        check(r.seed[0][0] == now[0].current_action(),
              "committed robot: the seed head IS the action already in flight");
        check(r.seed[0][1] == Act::CR && is_all_wait(r.seed[0], 2),
              "committed robot: the rest of the plan follows behind it");
    } else {
        check(false, "committed robot: a horizon-length seed is produced");
    }
    check(r.slots_considered == 3 && r.slots_reused == 2 && r.slots_invalidated == 1,
          "committed robot: 3 considered = 2 reused + 1 consumed");
    check_closes(r, "committed robot: the seed-slot ledger closes");

    // The executor is mid-CR where the plan ordered FW: the robot is NOT executing this
    // plan, so no part of it may be reused.
    const std::vector<RobotState> off = {mid(0, 10, 0, Act::CR, 2, 3)};
    const WarmStartResult d =
        warm_start(seed, off, {11}, {0xA1ull}, profile, grid_of(m));
    check(d.cause.size() == 1 && d.cause[0] == WarmStartCause::kStateDeviation,
          "committed robot: an action the plan never ordered is a STATE DEVIATION");
    check(d.seed.size() == 1 && d.seed[0].empty(),
          "committed robot: an incompatible commitment reuses NOTHING");
    check(d.slots_considered == 3 && d.slots_reused == 0 && d.slots_invalidated == 3,
          "committed robot: an incompatible commitment invalidates every slot");
    check_closes(d, "committed robot (deviation): the seed-slot ledger closes");
}

// ---------------------------------------------------------------------------------
// 4. A NEW TASK invalidates exactly ONE robot -- and its neighbour keeps its seed.
// ---------------------------------------------------------------------------------
void a_new_task_invalidates_only_that_robot() {
    const std::vector<int> m = open_map();
    const SmallLllgProfile profile;
    const AcceptedLllgSeed seed = accepted_seed(
        {{Act::FW, Act::FW, Act::CR}, {Act::FW, Act::FW, Act::FW}},
        {rb(0, 9, 0), rb(1, 17, 0)}, {11, 20}, {0xA1ull, 0xB2ull});
    const std::vector<RobotState> now = {rb(0, 10, 0), rb(1, 18, 0)};

    // Robot 1 finished its errand and was given a new one; robot 0 did not.
    const WarmStartResult r =
        warm_start(seed, now, {11, 42}, {0xA1ull, 0xB2ull}, profile, grid_of(m));

    check(r.cause.size() == 2 && r.cause[0] == WarmStartCause::kReused &&
              r.cause[1] == WarmStartCause::kNewTask,
          "new task: only the re-tasked robot is invalidated, by NAME");
    check(r.seed.size() == 2 && r.seed[0].size() == 8 && r.seed[1].empty(),
          "new task: the re-tasked robot reuses NOTHING, its neighbour is untouched");
    check(r.slots_considered == 6 && r.slots_reused == 2 && r.slots_invalidated == 4,
          "new task: 6 considered = 2 reused + (1 consumed + 3 dropped)");
    check_closes(r, "new task: the seed-slot ledger closes");
}

// ---------------------------------------------------------------------------------
// 5. A RESIDUAL DIGEST change invalidates exactly one robot. The robot is on the right
//    cell with the right errand -- only its residual queue moved -- and that is still
//    enough to refuse the suffix.
// ---------------------------------------------------------------------------------
void a_residual_change_invalidates_only_that_robot() {
    const std::vector<int> m = open_map();
    const SmallLllgProfile profile;
    const AcceptedLllgSeed seed = accepted_seed(
        {{Act::FW, Act::FW, Act::CR}, {Act::FW, Act::FW, Act::FW}},
        {rb(0, 9, 0), rb(1, 17, 0)}, {11, 20}, {0xA1ull, 0xB2ull});
    const std::vector<RobotState> now = {rb(0, 10, 0), rb(1, 18, 0)};

    const WarmStartResult r =
        warm_start(seed, now, {11, 20}, {0xC3ull, 0xB2ull}, profile, grid_of(m));

    check(r.cause.size() == 2 && r.cause[0] == WarmStartCause::kResidualMismatch &&
              r.cause[1] == WarmStartCause::kReused,
          "residual mismatch: named, and scoped to the one robot");
    check(r.seed.size() == 2 && r.seed[0].empty() && r.seed[1].size() == 8,
          "residual mismatch: that robot reuses NOTHING");
    check(r.slots_considered == 6 && r.slots_reused == 2 && r.slots_invalidated == 4,
          "residual mismatch: 6 considered = 2 reused + 4 invalidated");
    check_closes(r, "residual mismatch: the seed-slot ledger closes");
}

// ---------------------------------------------------------------------------------
// 6. A robot that is nowhere on its replayed plan is a STATE DEVIATION -- never a
//    silently shortened suffix.
// ---------------------------------------------------------------------------------
void an_off_plan_robot_is_a_state_deviation() {
    const std::vector<int> m = open_map();
    const SmallLllgProfile profile;
    const AcceptedLllgSeed seed = accepted_seed({{Act::FW, Act::FW, Act::CR}},
                                                {rb(0, 9, 0)}, {11}, {0xA1ull});
    // Cell 25 is on no replay of this schedule.
    const std::vector<RobotState> now = {rb(0, 25, 0)};

    const WarmStartResult r =
        warm_start(seed, now, {11}, {0xA1ull}, profile, grid_of(m));

    check(r.cause.size() == 1 && r.cause[0] == WarmStartCause::kStateDeviation,
          "off plan: the cause is STATE DEVIATION");
    check(r.seed.size() == 1 && r.seed[0].empty(), "off plan: reuse NOTHING");
    check(r.slots_considered == 3 && r.slots_reused == 0 && r.slots_invalidated == 3,
          "off plan: every slot is invalidated");
    check_closes(r, "off plan: the seed-slot ledger closes");

    // The ORIENTATION is part of the state: the same cell facing the wrong way is a
    // different robot to an oriented executor, and reusing an FW there drives it into
    // a wall.
    const std::vector<RobotState> turned = {rb(0, 10, 1)};
    const WarmStartResult t =
        warm_start(seed, turned, {11}, {0xA1ull}, profile, grid_of(m));
    check(t.cause.size() == 1 && t.cause[0] == WarmStartCause::kStateDeviation,
          "off plan: a matching CELL with the wrong ORIENTATION is still a deviation");
    check(t.seed.size() == 1 && t.seed[0].empty(),
          "off plan: the wrongly-facing robot reuses NOTHING");
    check_closes(t, "off plan (orientation): the seed-slot ledger closes");
}

// ---------------------------------------------------------------------------------
// 7. A PROFILE change invalidates the WHOLE joint seed. A suffix planned under a
//    different horizon or collision weight is not this mechanism's plan.
// ---------------------------------------------------------------------------------
void a_profile_change_invalidates_the_whole_seed() {
    const std::vector<int> m = open_map();
    const SmallLllgProfile profile;
    AcceptedLllgSeed seed = accepted_seed(
        {{Act::FW, Act::FW, Act::CR}, {Act::FW, Act::FW, Act::FW}},
        {rb(0, 9, 0), rb(1, 17, 0)}, {11, 20}, {0xA1ull, 0xB2ull});
    SmallLllgProfile other;
    other.collision_penalty = 9;
    seed.profile_hash = other.hash();
    const std::vector<RobotState> now = {rb(0, 10, 0), rb(1, 18, 0)};

    const WarmStartResult r =
        warm_start(seed, now, {11, 20}, {0xA1ull, 0xB2ull}, profile, grid_of(m));

    check(r.cause.size() == 2 && r.cause[0] == WarmStartCause::kProfileChange &&
              r.cause[1] == WarmStartCause::kProfileChange,
          "profile change: EVERY robot is invalidated, by name");
    check(r.seed.size() == 2 && r.seed[0].empty() && r.seed[1].empty(),
          "profile change: nothing survives an invalidated seed");
    check(r.slots_considered == 6 && r.slots_reused == 0 && r.slots_invalidated == 6,
          "profile change: every seed slot is accounted as invalidated");
    check_closes(r, "profile change: the seed-slot ledger closes");
}

// ---------------------------------------------------------------------------------
// 8. A merely PROPOSED generation (one that never became an accepted generation, so it
//    carries no generation id) is NEVER a seed -- however complete its schedule looks.
// ---------------------------------------------------------------------------------
void a_proposed_generation_is_never_a_seed() {
    const std::vector<int> m = open_map();
    const SmallLllgProfile profile;
    AcceptedLllgSeed seed = accepted_seed({{Act::FW, Act::FW, Act::CR}},
                                          {rb(0, 9, 0)}, {11}, {0xA1ull});
    seed.generation_id = -1;  // proposed, or rejected at ingress: never adopted
    const std::vector<RobotState> now = {rb(0, 10, 0)};

    const WarmStartResult r =
        warm_start(seed, now, {11}, {0xA1ull}, profile, grid_of(m));

    check(r.cause.size() == 1 && r.cause[0] == WarmStartCause::kNoAcceptedSource,
          "proposed generation: the cause is NO ACCEPTED SOURCE");
    check(r.seed.size() == 1 && r.seed[0].empty(),
          "proposed generation: a plan the fleet never adopted seeds NOTHING");
    check(!seed.valid(), "proposed generation: valid() refuses an unaccepted seed");
    check(r.slots_considered == 3 && r.slots_reused == 0 && r.slots_invalidated == 3,
          "proposed generation: its slots are counted and then thrown away");
    check_closes(r, "proposed generation: the seed-slot ledger closes");
}

// ---------------------------------------------------------------------------------
// 9. A root snapshot that does not describe THIS fleet is a GENERATION MISMATCH, and it
//    invalidates the whole joint seed: a per-robot decision would require guessing which
//    robot is which.
// ---------------------------------------------------------------------------------
void an_ambiguous_root_snapshot_invalidates_the_joint_seed() {
    const std::vector<int> m = open_map();
    const SmallLllgProfile profile;

    // (a) the seed knows a smaller fleet than the one that is standing here.
    const AcceptedLllgSeed shorter = accepted_seed({{Act::FW, Act::FW}}, {rb(0, 9, 0)},
                                                   {11}, {0xA1ull});
    const std::vector<RobotState> now = {rb(0, 10, 0), rb(1, 18, 0)};
    const WarmStartResult a =
        warm_start(shorter, now, {11, 20}, {0xA1ull, 0xB2ull}, profile, grid_of(m));
    check(a.cause.size() == 2 && a.cause[0] == WarmStartCause::kGenerationMismatch &&
              a.cause[1] == WarmStartCause::kGenerationMismatch,
          "ambiguous root: a fleet-size change invalidates the JOINT seed");
    check(a.seed.size() == 2 && a.seed[0].empty() && a.seed[1].empty(),
          "ambiguous root: nothing survives it");
    check(a.slots_considered == 2 && a.slots_reused == 0 && a.slots_invalidated == 2,
          "ambiguous root: the stale seed's slots are still counted");
    check_closes(a, "ambiguous root (size): the seed-slot ledger closes");

    // (b) the seed's robots are not the robots standing here: identity, not position.
    const AcceptedLllgSeed relabelled =
        accepted_seed({{Act::FW, Act::FW, Act::CR}}, {rb(5, 9, 0)}, {11}, {0xA1ull});
    const std::vector<RobotState> one = {rb(0, 10, 0)};
    const WarmStartResult b =
        warm_start(relabelled, one, {11}, {0xA1ull}, profile, grid_of(m));
    check(b.cause.size() == 1 && b.cause[0] == WarmStartCause::kGenerationMismatch,
          "ambiguous root: a robot_id that does not line up is a GENERATION MISMATCH");
    check(b.seed.size() == 1 && b.seed[0].empty(), "ambiguous root: reuse NOTHING");
    check_closes(b, "ambiguous root (identity): the seed-slot ledger closes");

    // (c) an internally inconsistent snapshot (schedule/goal arrays disagree) is
    //     ambiguous at the source and may not be reconciled robot by robot.
    AcceptedLllgSeed ragged = accepted_seed({{Act::FW}}, {rb(0, 9, 0)}, {11}, {0xA1ull});
    ragged.goal_cell.clear();
    const WarmStartResult c =
        warm_start(ragged, one, {11}, {0xA1ull}, profile, grid_of(m));
    check(!ragged.valid(), "ambiguous root: valid() refuses a ragged snapshot");
    check(c.cause.size() == 1 && c.cause[0] == WarmStartCause::kGenerationMismatch,
          "ambiguous root: a ragged snapshot is a GENERATION MISMATCH");
    check_closes(c, "ambiguous root (ragged): the seed-slot ledger closes");
}

// ---------------------------------------------------------------------------------
// 10. What the mechanism cannot honestly replay it REFUSES: the cause is kUnsupported
//     and it reuses nothing. There is no `other` bucket to fall into.
// ---------------------------------------------------------------------------------
void an_unusable_input_is_a_typed_refusal() {
    const SmallLllgProfile profile;
    const AcceptedLllgSeed seed = accepted_seed({{Act::FW, Act::FW, Act::CR}},
                                                {rb(0, 9, 0)}, {11}, {0xA1ull});
    const std::vector<RobotState> now = {rb(0, 10, 0)};

    // (a) no grid: the tube cannot be replayed, so no suffix can be believed.
    const GridView no_map{kRows, kCols, nullptr};
    const WarmStartResult a = warm_start(seed, now, {11}, {0xA1ull}, profile, no_map);
    check(a.cause.size() == 1 && a.cause[0] == WarmStartCause::kUnsupported,
          "unusable input: a missing grid is REFUSED, by name");
    check(a.seed.size() == 1 && a.seed[0].empty(), "unusable input: reuse NOTHING");
    check_closes(a, "unusable input (grid): the seed-slot ledger closes");

    // (b) a zero guidance horizon: there is no window to seed.
    const std::vector<int> m = open_map();
    SmallLllgProfile no_horizon;
    no_horizon.guidance_horizon = 0;
    AcceptedLllgSeed matched = seed;
    matched.profile_hash = no_horizon.hash();  // NOT a profile change: an unusable one
    const WarmStartResult b =
        warm_start(matched, now, {11}, {0xA1ull}, no_horizon, grid_of(m));
    check(b.cause.size() == 1 && b.cause[0] == WarmStartCause::kUnsupported,
          "unusable input: a zero guidance horizon is REFUSED, by name");
    check(b.seed.size() == 1 && b.seed[0].empty(),
          "unusable input: a zero horizon seeds NOTHING");
    check_closes(b, "unusable input (horizon): the seed-slot ledger closes");

    // (c) a robot whose action takes zero ticks cannot be replayed: refuse THAT robot
    //     and keep its neighbour's seed.
    const AcceptedLllgSeed pair = accepted_seed(
        {{Act::FW, Act::FW, Act::CR}, {Act::FW, Act::FW, Act::FW}},
        {rb(0, 9, 0, 0), rb(1, 17, 0)}, {11, 20}, {0xA1ull, 0xB2ull});
    const std::vector<RobotState> two = {rb(0, 9, 0, 0), rb(1, 18, 0)};
    const WarmStartResult c =
        warm_start(pair, two, {11, 20}, {0xA1ull, 0xB2ull}, profile, grid_of(m));
    check(c.cause.size() == 2 && c.cause[0] == WarmStartCause::kUnsupported &&
              c.cause[1] == WarmStartCause::kReused,
          "unusable input: an unreplayable robot is refused ALONE");
    check(c.seed.size() == 2 && c.seed[0].empty() && c.seed[1].size() == 8,
          "unusable input: its neighbour's seed survives");
    check_closes(c, "unusable input (counter): the seed-slot ledger closes");
}

// ---------------------------------------------------------------------------------
// 11. A schedule the executor has fully consumed still MATCHES -- the robot is exactly
//     where the plan said it would be. The reusable suffix is empty, so the seed is a
//     pure TERMINAL HOLD. That is a legitimate warm start, not a deviation: reporting it
//     as one would slander the plan that worked.
// ---------------------------------------------------------------------------------
void an_exhausted_schedule_is_a_terminal_hold() {
    const std::vector<int> m = open_map();
    const SmallLllgProfile profile;
    const AcceptedLllgSeed seed = accepted_seed({{Act::FW, Act::FW, Act::CR}},
                                                {rb(0, 9, 0)}, {11}, {0xA1ull});
    // FW, FW, CR from (cell 9, east): cell 11, facing south.
    const std::vector<RobotState> now = {rb(0, 11, 1)};

    const WarmStartResult r =
        warm_start(seed, now, {11}, {0xA1ull}, profile, grid_of(m));

    check(r.cause.size() == 1 && r.cause[0] == WarmStartCause::kReused,
          "exhausted schedule: a plan the fleet completed is NOT a deviation");
    check(r.seed.size() == 1 && r.seed[0].size() == 8 && is_all_wait(r.seed[0], 0),
          "exhausted schedule: the seed is a pure terminal hold");
    check(r.slots_considered == 3 && r.slots_reused == 0 && r.slots_invalidated == 3,
          "exhausted schedule: no slot is reused, and every slot is accounted");
    check_closes(r, "exhausted schedule: the seed-slot ledger closes");
}

// ---------------------------------------------------------------------------------
// 12. A suffix LONGER than the guidance horizon is truncated to it -- and the dropped
//     slots are accounted, not lost. The ledger closes under truncation too.
// ---------------------------------------------------------------------------------
void a_long_suffix_is_truncated_and_accounted() {
    const std::vector<int> m = open_map();
    const SmallLllgProfile profile;
    const std::vector<Act> ten(10, Act::W);
    const AcceptedLllgSeed seed = accepted_seed({ten}, {rb(0, 9, 0)}, {11}, {0xA1ull});
    const std::vector<RobotState> now = {rb(0, 9, 0)};

    const WarmStartResult r =
        warm_start(seed, now, {11}, {0xA1ull}, profile, grid_of(m));

    check(r.seed.size() == 1 &&
              r.seed[0].size() == static_cast<std::size_t>(profile.guidance_horizon),
          "long suffix: the seed never exceeds the guidance horizon");
    check(r.slots_considered == 10 && r.slots_reused == 8 && r.slots_invalidated == 2,
          "long suffix: the slots outside the window are accounted, not lost");
    check_closes(r, "long suffix: the seed-slot ledger closes");
}

// ---------------------------------------------------------------------------------
// 13. The CURRENT-fleet vectors must cover the fleet exactly. A short one is a CALLER
//     bug, not a warm-start cause: padding it with a guessed goal is how a suffix
//     survives a goal change.
// ---------------------------------------------------------------------------------
void a_short_current_vector_is_refused_by_type() {
    const std::vector<int> m = open_map();
    const SmallLllgProfile profile;
    const AcceptedLllgSeed seed = accepted_seed({{Act::FW}}, {rb(0, 9, 0)}, {11},
                                                {0xA1ull});
    const std::vector<RobotState> now = {rb(0, 10, 0)};

    bool threw = false;
    try {
        (void)warm_start(seed, now, {}, {0xA1ull}, profile, grid_of(m));
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    check(threw, "short goal vector: REFUSED as a caller bug, never padded");

    threw = false;
    try {
        (void)warm_start(seed, now, {11}, {}, profile, grid_of(m));
    } catch (const std::invalid_argument&) {
        threw = true;
    }
    check(threw, "short residual vector: REFUSED as a caller bug, never padded");
}

// ---------------------------------------------------------------------------------
// 14. The reconciliation is a pure function of its inputs: same inputs, byte-identical
//     result, and the seed it read is unchanged.
// ---------------------------------------------------------------------------------
void reconciliation_is_pure_and_deterministic() {
    const std::vector<int> m = open_map();
    const SmallLllgProfile profile;
    const AcceptedLllgSeed seed = accepted_seed(
        {{Act::FW, Act::FW, Act::CR}, {Act::FW, Act::FW, Act::FW}},
        {rb(0, 9, 0), rb(1, 17, 0)}, {11, 20}, {0xA1ull, 0xB2ull});
    const std::vector<RobotState> now = {rb(0, 10, 0), rb(1, 17, 0)};

    const WarmStartResult a =
        warm_start(seed, now, {11, 20}, {0xA1ull, 0xB2ull}, profile, grid_of(m));
    const WarmStartResult b =
        warm_start(seed, now, {11, 20}, {0xA1ull, 0xB2ull}, profile, grid_of(m));

    check(a.seed == b.seed && a.cause == b.cause &&
              a.slots_considered == b.slots_considered &&
              a.slots_reused == b.slots_reused &&
              a.slots_invalidated == b.slots_invalidated,
          "purity: two identical calls give one identical answer");
    check(seed.root.size() == 2 && seed.root[0] == rb(0, 9, 0) &&
              seed.schedule.size() == 2 && seed.schedule[0].size() == 3,
          "purity: the accepted seed is READ, never mutated");
    check_closes(a, "purity: the seed-slot ledger closes");
}

}  // namespace

int main() {
    one_completed_slot_reuses_the_exact_suffix();
    different_progress_consumes_different_prefixes();
    a_committed_robot_keeps_its_action_and_a_compatible_suffix();
    a_new_task_invalidates_only_that_robot();
    a_residual_change_invalidates_only_that_robot();
    an_off_plan_robot_is_a_state_deviation();
    a_profile_change_invalidates_the_whole_seed();
    a_proposed_generation_is_never_a_seed();
    an_ambiguous_root_snapshot_invalidates_the_joint_seed();
    an_unusable_input_is_a_typed_refusal();
    an_exhausted_schedule_is_a_terminal_hold();
    a_long_suffix_is_truncated_and_accounted();
    a_short_current_vector_is_refused_by_type();
    reconciliation_is_pure_and_deterministic();

    if (g_fail != 0) {
        std::fprintf(stderr, "lllg_warm_start: FAILED (%d of %d checks)\n", g_fail,
                     g_checks);
        return 1;
    }
    std::printf("lllg_warm_start: OK (%d checks)\n", g_checks);
    return 0;
}

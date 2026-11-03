// atlas::ControllerRuntime -- the A4 process-local PLANNING runtime that wires the
// slow domain of the vertical slice (S1 schedule -> R1 route + J1 seed) without the
// framework. Execution-side state lives in the single atlas::ExecutionRuntime (R3
// defect D3); this class no longer owns an executor or residual queue. See
// controller_runtime.h for the contract. Framework-FREE: standard library + atlas
// headers only.
#include "integration/controller_runtime.h"

#include <algorithm>
#include <cstddef>
#include <exception>
#include <optional>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

#include "core/action.h"
#include "core/orientation.h"
#include "core/robot_state.h"
#include "core/task.h"
#include "exec/stage_prefix.h"  // staged_motion_prefix
#include "joint/pibt.h"
#include "joint/priority_seed.h"  // SeedRobotInput, PriorityInputs, build_priority_seed
#include "map/map_view.h"
#include "route/oriented_astar.h"
#include "route/route.h"
#include "route/route_request.h"

namespace atlas {

ControllerRuntime::ControllerRuntime(GridView grid, AgentSize agent_size,
                                     int robot_count, RuntimeParams params)
    : grid_(grid),
      agent_size_(agent_size),
      robot_count_(robot_count),
      params_(params),
      topology_(OrientedTopology::build(MapView::validated(grid))),
      scheduler_(topology_,
                 SchedulerParams{/*candidate_cap=*/params.candidate_cap,
                                 /*rotation_offset=*/0, params.max_expansions,
                                 /*fill_only=*/params.fill_only}),
      accepted_assignment_(static_cast<std::size_t>(robot_count), -1),
      // THE CACHE MUST HOLD THE LIVE SET, or it holds nothing. Every robot carries its
      // own errand, so one PIBT step queries robot_count DISTINCT goals back to back.
      // With fewer fields than robots the LRU evicts a goal long before the next step
      // asks for it again, so every field is rebuilt from scratch EVERY step, the
      // window's expansion budget dies part-way through the fleet, and the rest of the
      // fleet ranks its candidates with the Manhattan bound instead. MEASURED on
      // fulfill-2500 with the old 512-field cap: 88.3% of all PIBT rankings fell back
      // to the bound, and 19.5% of robot-steps then HELD because the bound saw no
      // neighbour any closer -- a local minimum against a shelf wall that a true graph
      // distance does not have. The reference planner's table is unbounded and never
      // evicts, for exactly this reason. Sized to the fleet (with headroom for errands
      // handed over mid-window) the work AMORTISES: a field is grown once and then
      // answers for free.
      goal_distance_(grid, static_cast<std::size_t>(robot_count) * 2 + 512),
      route_guide_(grid, robot_count),
      usage_(grid.rows * grid.cols),
      route_usage_(grid.rows * grid.cols),
      live_flow_(grid.rows * grid.cols),
      live_routes_(static_cast<std::size_t>(robot_count < 0 ? 0 : robot_count)),
      fairness_ledger_(robot_count < 0 ? 0 : robot_count) {
    errand_age_.assign(static_cast<std::size_t>(robot_count < 0 ? 0 : robot_count), 0);
    errand_task_.assign(static_cast<std::size_t>(robot_count < 0 ? 0 : robot_count), -1);
    // P4e: the free-neighbour count of every cell, computed ONCE. A degree-1 free cell is a DEAD
    // END -- the closed end of an aisle, a spur -- and a robot standing in one corks everything
    // behind it.
    {
        const int rows = grid_.rows, cols = grid_.cols;
        cell_degree_.assign(static_cast<std::size_t>(rows * cols), 0);
        const auto is_free = [&](int r, int c) {
            if (r < 0 || r >= rows || c < 0 || c >= cols) return false;
            return (*grid_.map)[static_cast<std::size_t>(r * cols + c)] == 0;
        };
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                if (!is_free(r, c)) continue;
                int d = 0;
                if (is_free(r - 1, c)) ++d;
                if (is_free(r + 1, c)) ++d;
                if (is_free(r, c - 1)) ++d;
                if (is_free(r, c + 1)) ++d;
                cell_degree_[static_cast<std::size_t>(r * cols + c)] =
                    static_cast<std::uint8_t>(d);
            }
        }
    }
    if (robot_count < 0) {
        throw std::invalid_argument("ControllerRuntime: negative robot_count");
    }
    // S1: the scheduler prices candidates by the thousand. Give it the LOOKUP it needs so it
    // does not pay for a route to do it.
    lanes_.build(grid_);   // N5b: a pure function of the map, built once
    free_cells_ = 0;
    for (std::size_t c = 0; c < grid_.map->size(); ++c) {
        if ((*grid_.map)[c] == 0) ++free_cells_;
    }

    // THE MAP-CLASS PIN. Lanes ship OFF unless the map IS a warehouse -- meaning most of its
    // free space is one-wide aisle, and that aisle system PROVED strongly connected under the
    // short-return alternating orientation.
    //
    // The separation is not a threshold hunted for between six instances; it is a chasm. With
    // the arm named in the banner, the real maps say:
    //
    //     fulfill   alternating PROVED   27,151 laned / 38,643 free  =  70.3%   (+63.6%)
    //     room      not proved                    0 / 3,646          =   0.0%
    //     random    not proved                    0 / 3,687          =   0.0%
    //     orz       not proved                    0 / 96,603         =   0.0%
    //     maze      proved, but a TREE            0 / 666            =   0.0%
    //     ironmini  lanes dropped                 0 / 2,217,759      =   0.0%
    //
    // Nothing sits between 0% and 70%, so any threshold in that gap is the same predicate. A
    // FIFTH is chosen because it has a mechanism behind it rather than a data point: lanes cure
    // head-on contention in aisles, so a map whose aisles are a rounding error cannot be cured
    // by them -- and it would still pay the whole cost of the weighted (Dijkstra) frontier the
    // lanes force the distance field into. That exact tax, on a map the mechanism was not even
    // engaged on, is what cost maze -11.6% before it was caught.
    //
    // And this generalises to a map we have never seen, which is the only test that matters:
    // it asks whether the map IS an aisle system, not whether it is one of ours.
    // S0e: THE PIN IS OFF UNTIL THE MEASUREMENT SAYS OTHERWISE, and that is the point.
    //
    // A first version of this guessed the class before measuring it: "corridor-dominated and small",
    // on the theory that reassignment pays where being on the wrong side of a wall is a long way
    // round. It selected FULFILL and rejected MAZE -- the map the verdict is registered on -- because
    // maze-32-32-2 has corridors two cells wide and almost no one-wide runs at all. The predicate
    // was not wrong about the mechanism; it was a guess about which maps have the property, dressed
    // as a measurement of it.
    //
    // A pin is a CONCLUSION. It is derived from the maps the mechanism was shown to win on, after it
    // was shown to win. Until then this ships OFF everywhere and the A/B forces it on with the knob,
    // which is exactly what default-OFF means.
    reassign_pinned_ = false;
    if (params_.reassign_request < 0) {
        params_.reassign_enabled = false;
        params_.reassign.min_improvement_pct = 0;
    } else {
        params_.reassign_enabled = params_.reassign_request > 0;
        params_.reassign.min_improvement_pct = params_.reassign_request;
    }

    lane_pinned_ = false;
    if (params_.lane_penalty_request < 0) {
        const bool warehouse_class = lanes_.alternating() &&
                                     lanes_.corridor_cells() > 0 &&
                                     lanes_.corridor_cells() * 5 >= free_cells_;
        lane_pinned_ = warehouse_class;
        params_.pibt.lane_penalty = warehouse_class ? kLanePinPenalty : 0;
    } else {
        params_.pibt.lane_penalty = params_.lane_penalty_request;
    }
    // N5b: the lanes live in the DISTANCE, not in a local override. "Descend the field" and
    // "respect the lane" then say the same thing, and there is nothing left to disagree.
    goal_distance_.set_lanes(&lanes_, params_.pibt.lane_penalty);
    // LORR_ATLAS_ROUTE_LANES: effective only when the knob asked AND lanes are pinned (penalty>0),
    // so a non-warehouse map is byte-identical even with the knob on. When effective, weight the
    // RouteGuide d2p as well, so the route the fleet FOLLOWS and the field PIBT RANKS against agree
    // -- ranking against a lane-blind route while charging PIBT's local +penalty is what froze the
    // fleet in held_no_better_cell.
    route_lanes_effective_ = params_.route_lanes && params_.pibt.lane_penalty > 0;
    if (route_lanes_effective_) {
        route_guide_.set_lanes(&lanes_, params_.pibt.lane_penalty);
    }
    scheduler_.set_distance_oracle(&goal_distance_);
    // S1: PER-MAP PIN, not a global default -- because the measurement is map-conditional
    // and the standing rule is that a map-conditional lever is pinned, never globalised.
    //
    //   iron-mini   445 -> 705  (+58.4%)   -- and past the incumbent's 606, the first map
    //                                          in this campaign where atlas leads
    //   random     1819 -> 1877 (+3.2%)     orz  837 -> 842 (+0.6%)
    //   maze        268 ->  266 (-0.7%)     fulfill 1752 -> 1694 (-3.3%)
    //   room        219 ->  201 (-8.2%)
    //
    // The split is not arbitrary. Above the large-map switch there is no exact field, so a
    // route search was the ONLY accurate price -- and it is unaffordable: on iron it got
    // through 91 robots of 2000 before the deadline, leaving 86% of the fleet with no task.
    // Below the switch the field EXISTS, the route is affordable, and its price is strictly
    // better information than a field lookup, because a route knows what the rotations cost
    // and a distance does not. So: pin it on exactly where the accurate price cannot be
    // bought, and nowhere else. The env knob still overrides, in both directions.
    const bool big_map = !goal_distance_.exact();
    scheduler_.set_cheap_candidate_price(params_.cheap_candidate_price || big_map);

    // P7/P8: LLLG eligibility, resolved ONCE from the map SIGNATURE. A dimension is not an
    // identity -- an unknown 32x32 map is unsupported_map, not eligible -- and the capability
    // ceiling is a SECOND, defensive conjunct. The knob only ASKS; the map RESOLVES. Default-OFF:
    // with the knob unset the mechanism is never considered and the OFF action bytes are
    // byte-identical to the pre-LLLG controller.
    if (!params_.small_lllg) {
        lllg_active_ = false;
        lllg_reason_ = "disabled";
    } else {
        const long long cells =
            static_cast<long long>(grid_.rows) * static_cast<long long>(grid_.cols);
        if (cells > kLllgMaxCells) {
            lllg_active_ = false;
            lllg_reason_ = "unsupported_size";
        } else if (lllg_map_key(map_signature(grid_)) != nullptr) {
            lllg_active_ = true;
            lllg_reason_ = "eligible";
        } else {
            lllg_active_ = false;
            lllg_reason_ = "unsupported_map";
        }
    }
}

PlanGeneration ControllerRuntime::all_wait_generation(
    long long generation_id, const std::vector<RobotState>& states) const {
    const std::size_t n = states.size();
    std::vector<Act> waits(n, Act::W);
    std::vector<RobotState> predicted = states;  // a wait leaves the state (a copy)
    return PlanGeneration(generation_id, waits, waits, std::move(predicted),
                          plan_digest(generation_id, waits));
}

// M0-cut v2, AXIS 2 -- THE RE-SEARCH BILL. Price ONE per-robot route lookup and book it to
// whether the ORDER CUT that robot in the window just staged. A cache HIT is a hash lookup; a MISS
// is one real oriented A*, and a MISS is exactly what a persistent route store (P1) would prevent
// for a robot whose suffix was still legal. Every route-producing call site is billed -- the sites
// are not interchangeable, and the one that is live depends on whether PIBT is on and whether the
// map has an exact field.
ControllerRuntime::RouteBillSample ControllerRuntime::begin_route_bill() const {
    return RouteBillSample{scheduler_.route_cache_misses(), scheduler_.astar_expansions(),
                           std::chrono::steady_clock::now()};
}

void ControllerRuntime::end_route_bill(int r, const RouteBillSample& s) {
    const long long dmiss = scheduler_.route_cache_misses() - s.misses;
    const long long dexp = scheduler_.astar_expansions() - s.expansions;
    const long long dus = std::chrono::duration_cast<std::chrono::microseconds>(
                              std::chrono::steady_clock::now() - s.started).count();
    const bool was_cut = prior_cut_ != nullptr &&
                         static_cast<std::size_t>(r) < prior_cut_->size() &&
                         (*prior_cut_)[static_cast<std::size_t>(r)] != 0;
    if (was_cut) {
        ++research_cut_lookups_;
        research_cut_misses_ += dmiss;
        research_cut_expansions_ += dexp;
        research_cut_us_ += dus;
    } else {
        ++research_other_lookups_;
        research_other_misses_ += dmiss;
        research_other_expansions_ += dexp;
        research_other_us_ += dus;
    }
}

// -----------------------------------------------------------------------------
// schedule: S1 greedy assignment from planning-start states, validated, published.
// -----------------------------------------------------------------------------
AssignmentGeneration ControllerRuntime::schedule(const EpisodeSnapshot& snap) {
    return schedule(snap, Deadline::unlimited());
}

AssignmentGeneration ControllerRuntime::schedule(const EpisodeSnapshot& snap,
                                                 const Deadline& deadline) {
    if (snap.robot_count() != robot_count_) {
        throw std::invalid_argument(
            "ControllerRuntime::schedule: snapshot robot count mismatch");
    }
    const std::vector<int> assignment =
        scheduler_.assign(snap.planning_start_states(),
                          snap.accepted_assignments(), snap.tasks(), deadline);

    // Self-check legality (SCHEDULER.md 2): Atlas validates its own output. The
    // greedy scheduler guarantees a legal vector, so `legal` is true; it is carried
    // on the generation so a caller can assert it rather than trust a comment.
    const OwnershipLedger ledger = OwnershipLedger::reconstruct(
        robot_count_, snap.accepted_assignments(), snap.tasks());
    const bool legal =
        scheduler_.validate_schedule(assignment, snap.tasks(), ledger);

    // S0e: PROPOSE reassignments of TENTATIVE (assigned, unopened) tasks. The greedy assign above
    // fills only the slots that are -1: SchedulePatch can never MOVE a task, and that is the gap.
    // This proposes; it does not publish. The bridge builds the transaction (it holds the executor,
    // and therefore the suffix identities, and the live vector), the transaction re-validates
    // everything against one FRESH snapshot, and the protected framework decides whether the
    // resulting vector is legal. Three gates, and this is the loosest of them on purpose.
    reassign_props_.clear();
    if (params_.reassign_enabled && params_.reassign.min_improvement_pct > 0) {
        long long eligible = 0;
        for (const TaskSnapshot& t : snap.tasks()) {
            if (t.next_errand_index() == 0 && t.assigned_robot() >= 0) ++eligible;
        }
        reassign_eligible_ += eligible;

        const std::vector<RobotState>& starts = snap.planning_start_states();
        reassign_props_ = propose_reassignments(
            params_.reassign, assignment_gen_id_ + 1, snap.accepted_assignments(), snap.tasks(),
            ledger.free_robots(),
            [&](int robot, int task_id) -> LegEstimate {
                if (robot < 0 || robot >= robot_count_) return LegEstimate{false, 0};
                for (const TaskSnapshot& t : snap.tasks()) {
                    if (t.task_id() != task_id) continue;
                    if (t.ordered_locations().empty()) return LegEstimate{false, 0};
                    return scheduler_.first_leg_cost(starts[static_cast<std::size_t>(robot)],
                                                     t.ordered_locations().front(), &deadline);
                }
                return LegEstimate{false, 0};
            },
            &reassign_cooldown_);
        reassign_proposed_ += static_cast<long long>(reassign_props_.size());
    }

    ++assignment_gen_id_;
    auto gen = std::make_shared<const AssignmentGeneration>(assignment_gen_id_,
                                                            assignment, legal);
    front_assignment_ = gen;              // atomic immutable handle swap
    accepted_assignment_ = assignment;
    return *gen;
}

// -----------------------------------------------------------------------------
// publish_patch: the bridge's guarded SchedulePatch becomes the front patch the
// planner composes at plan time (R1, owner 2nd review finding 2). Publishing the
// PATCH instead of a schedule-time vector copy is the fix: a completion the main
// thread performs after the schedule-time snapshot is picked up by the planner's
// OWN fresh snapshot in compose_assignment(), never overwritten by a frozen copy.
// -----------------------------------------------------------------------------
void ControllerRuntime::publish_patch(std::shared_ptr<const SchedulePatch> patch) {
    front_patch_ = std::move(patch);      // atomic immutable handle swap
}

// -----------------------------------------------------------------------------
// compose_assignment: fresh snapshot accepted schedule + published patch, each
// entry re-qualified against the FRESH observation (see apply_guarded). The
// composed vector is what the planner routes; because every non-patched slot is
// the fresh observation and every patched slot re-qualified, it equals what the
// framework accepts up to the irreducible single-observation skew the framework
// itself has. Throws on a robot-count mismatch.
// -----------------------------------------------------------------------------
AssignmentGeneration ControllerRuntime::compose_assignment(
    const EpisodeSnapshot& snap) {
    if (snap.robot_count() != robot_count_) {
        throw std::invalid_argument(
            "ControllerRuntime::compose_assignment: snapshot robot count mismatch");
    }
    std::vector<int> composed = snap.accepted_assignments();
    const std::shared_ptr<const SchedulePatch> patch = front_patch_;
    if (patch) {
        const OwnershipLedger fresh_ledger = OwnershipLedger::reconstruct(
            robot_count_, composed, snap.tasks());
        patch->apply_guarded(composed, fresh_ledger, snap.tasks());
    }
    ++assignment_gen_id_;
    auto gen = std::make_shared<const AssignmentGeneration>(
        assignment_gen_id_, std::move(composed), /*legal=*/true);
    front_assignment_ = gen;              // atomic immutable handle swap
    accepted_assignment_ = gen->assignment();
    return *gen;
}

// -----------------------------------------------------------------------------
// plan: R1 route head per assigned robot -> J1 certified one-action generation.
// -----------------------------------------------------------------------------
PlanGeneration ControllerRuntime::plan(const EpisodeSnapshot& snap,
                                       const AssignmentGeneration& asg) {
    return plan(snap, asg, Deadline::unlimited());
}

PlanGeneration ControllerRuntime::plan(const EpisodeSnapshot& snap,
                                       const AssignmentGeneration& asg,
                                       const Deadline& deadline) {
    // The depth-1 (head-only) shape: reproduce the pre-R4 behaviour by requesting a
    // single-action horizon. The R4 bridge calls the four-arg overload with the derived
    // rolling-horizon depth.
    return plan(snap, asg, deadline, /*horizon_depth=*/1);
}

PlanGeneration ControllerRuntime::plan(const EpisodeSnapshot& snap,
                                       const AssignmentGeneration& asg,
                                       const Deadline& deadline, int horizon_depth) {
    if (snap.robot_count() != robot_count_) {
        throw std::invalid_argument(
            "ControllerRuntime::plan: snapshot robot count mismatch");
    }
    const std::vector<RobotState>& starts = snap.planning_start_states();
    const std::vector<TaskSnapshot>& tasks = snap.tasks();
    const std::vector<int>& assignment = asg.assignment();

    // task id -> index, once.
    std::unordered_map<int, int> id_to_index;
    id_to_index.reserve(tasks.size() * 2 + 1);
    for (int i = 0; i < static_cast<int>(tasks.size()); ++i) {
        id_to_index[tasks[i].task_id()] = i;
    }

    ++plan_gen_id_;
    last_plan_tier_ = 0;  // Tier 0 (continuity) until the certificate actually runs
    last_repair_ = RepairTelemetry{};   // R5: cleared unless the fresh seed runs the repair
    last_all_wait_with_work_ = false;
    // P7/P8: reset the per-window LLLG verdict so a window that returns continuity BEFORE the
    // joint dispatch (an expired deadline, a head-refresh cut) is never left wearing the
    // previous window's kSelected. The accepted seed and its generation are NOT touched here:
    // a seed is minted only by a publication.
    if (lllg_active_) {
        last_lllg_tel_ = LllgTelemetry{};
        last_lllg_outcome_ = LllgOutcome::kContinuity;
    }
    // R4 (recovery §4.7): size the per-robot route prefixes up front so they are valid
    // (all-empty) on EVERY return path -- the deadline-expired Tier 0 return, an
    // exception, and a robot the loop never reaches all leave an empty prefix, which the
    // bridge stamps as "no fresh continuation" (that robot's residual is preserved).
    last_order_schedules_.assign(static_cast<std::size_t>(robot_count_),
                                    std::vector<Act>{});
        last_route_prefixes_.assign(static_cast<std::size_t>(robot_count_),
                                std::vector<Act>{});
    const int horizon = horizon_depth > 1 ? horizon_depth : 1;

    // THE FLEET'S OWN FIELD QUERIES ARE BOUNDED IN TIME. THEY WERE NOT, AND IT COST A DEADLINE.
    //
    // GoalDistance::out_of_time() reads `if (deadline_at_ < 0 || !clock_) return false;` -- so with
    // no clock it is ALWAYS false, and the expansion runs as long as it likes. The clock was set in
    // exactly ONE place: inside the P3 prewarm block, which is gated on the price being enabled and
    // therefore NEVER RUNS on a default arm. And even with the price on, the prewarm ENDED by
    // calling clear_expansion_deadline() -- with the comment "the fleet's own queries are next",
    // which is to say: I deliberately handed the fleet unlimited time, reasoning that its queries
    // are the ones we must not starve.
    //
    // That reasoning is wrong, and fulfill_hi (5,000 robots, 70k cells) proved it on the CONTROL
    // arm: window_ms_max = 1614ms against a 1000ms budget (util_max 1.614), one planner call at
    // 1272ms, busy_after_deadline=1. A run that crosses the hard deadline has not won anything --
    // it bought throughput with time the evaluation host will not give it.
    //
    // A LAZY FIELD BUILD IS A WORK UNIT LIKE ANY OTHER. The deadline rule "a work unit must not
    // BEGIN past the deadline" bounds when work STARTS, not when it ENDS -- and a single 70k-cell
    // Dijkstra started at t=500ms does not care that the window closes at t=1000ms.
    //
    // Bounded, a query that runs out of time answers kUnknown, and PIBT degrades EXACTLY as it was
    // designed to: `fallback = true` (pibt.cpp:227,234) re-ranks all five of that robot's candidates
    // on the Manhattan bound, so the robot never mixes an exact value with a bound in one ordering.
    // Degraded, correct, and inside the deadline.
    goal_distance_.set_clock(deadline.clock());
    goal_distance_.set_expansion_deadline(deadline.safe_deadline_tick());

    try {
        // Assemble one seed input per robot: the R1 route head (a boundary robot's
        // first suffix action) plus the priority terms. A committed robot's head is
        // left absent -- the seed IGNORES it and progresses the committed action
        // (Tier 0: a committed robot's safe spatial suffix is preserved for free, no
        // A* work needed). Boundary robots' heads are the Tier 1 refresh.
        std::vector<SeedRobotInput> inputs(static_cast<std::size_t>(robot_count_));
        // Route-INDEPENDENT "reachable work" flag per robot (recovery §6.3, sound liveness).
        // A robot has work when it holds an assigned task with a PENDING ERRAND -- not merely
        // when the router produced a head this cycle. The R5 reroute can empty a blocked
        // robot's head (it avoids the only forward cell), which must NOT read as "no work"
        // and reset the all-W streak -- that would reintroduce the exact D6 false-observability
        // the streak exists to catch (a frozen fleet reporting itself live). Committed robots
        // are counted separately via is_committed().
        std::vector<char> has_errand(static_cast<std::size_t>(robot_count_), 0);
        // P4: the errand cell each robot is heading for -- PIBT's goal. -1 == no
        // demand (idle): it prefers to stay, but can still be PUSHED aside, which is
        // exactly what stops an idle robot from jamming a working one forever.
        std::vector<int> goal_cell(static_cast<std::size_t>(robot_count_), -1);
        // D6 (owner 2nd review finding 6): the reachable-work flags are computed in
        // a cheap deadline-INDEPENDENT pre-pass (one id lookup per robot), so the
        // liveness accounting is honest on EVERY return path -- including the Tier-0
        // deadline-expired return, where the head-refresh loop below never runs.
        for (int r = 0; r < robot_count_; ++r) {
            const int tid =
                (r < static_cast<int>(assignment.size())) ? assignment[r] : -1;
            if (tid == -1) continue;
            const auto it = id_to_index.find(tid);
            if (it != id_to_index.end() && tasks[it->second].has_next_errand()) {
                goal_cell[static_cast<std::size_t>(r)] =
                    tasks[it->second].next_errand_cell();
                if (!starts[r].is_committed()) {
                    has_errand[static_cast<std::size_t>(r)] = 1;
                }
            }
        }
        errand_flags_ = has_errand;  // P8: published for the fleet-utilisation gate

        // ================= THE PRIORITY IS NOT THE CLOCK'S BUSINESS ==============================
        //
        // Every robot's PriorityInputs is built HERE, in the deadline-INDEPENDENT pre-pass, for the
        // WHOLE fleet -- and the deadline-bounded loop below now refreshes only ROUTE HEADS.
        //
        // IT USED TO BE BUILT INSIDE THAT LOOP, and the loop breaks at Tier::RefreshHeads -- ONE
        // THIRD of the window (PhaseWeights{1,3,3,2,3}: cumulative(Tier1) = 4/12). `inputs` is
        // default-constructed, so every robot past the break was handed to the ranker with
        // starvation_urgency = 0 -- which priority_key encodes as the LOWEST priority in a field
        // whose live range reaches 287. A robot the clock did not reach was not merely skipped: it
        // was ranked as though it had picked its task up this instant, and sorted behind every
        // robot the loop did reach. And the cut set is the TAIL OF A ROTATING SWEEP
        // (start_r = plan_gen_id_ % robot_count_), so a different arbitrary slice of the fleet was
        // demoted every window.
        //
        // BEFORE P4d THIS WAS SURVIVABLE, AND THAT IS THE WHOLE POINT. With urgency identically 0
        // across the fleet, every robot TIED at starvation_rank and fell through to fairness_rank --
        // the rotating epoch that exists precisely to stop a robot being permanently outranked.
        // P4d separated cut robots from reached ones in a field ABOVE that rotation, so the
        // rotation could no longer break the tie. **P4d did not create the demotion; it disabled
        // the fairness mechanism that was compensating for it.**
        //
        // MEASURED, and it is a NAMED GATE FAILURE, not a statistical wobble:
        //   maze_seed5_B: no_progress_max=0.441 GATE_no_progress(<=0.10)=FAIL, starved=0.300 FAIL
        //   maze_seed5_A: no_progress_max=0.000 PASS   (control max across all 8 seeds: 0.079)
        //   maze deltas:  [+7, -3, -5, -9, -52, -3, -18, -3]   <- the -52 IS seed 5.
        // and no_progress rose on room (0.0096 -> 0.0279, B >= A on 8/8 seeds) and random too.
        //
        // A rank must not depend on how far a clock happened to get. Built here, it does not.
        std::vector<PriorityInputs> pins(static_cast<std::size_t>(robot_count_));
        for (int r = 0; r < robot_count_; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            PriorityInputs& pin = pins[ri];
            pin.blocked_age = fairness_ledger_.wait_age(r);
            const int tid =
                (r < static_cast<int>(assignment.size())) ? assignment[r] : -1;

            // P4d: THE ERRAND AGE. How long this robot has held THIS task. It grows while the task
            // is kept -- including while the robot is MOVING, which is the whole point -- and is
            // reset only when a DIFFERENT task arrives. A robot deep into an errand is the one
            // closest to finishing it; `blocked_age` cannot say that, because it is cleared the
            // moment the robot moves (fairness_ledger.h:47).
            if (params_.errand_age_priority) {
                if (errand_task_[ri] != tid) {
                    errand_task_[ri] = tid;
                    errand_age_[ri] = 0;
                } else if (tid >= 0) {
                    ++errand_age_[ri];
                }
                // P4e: the dead-end bump. DEFAULT-OFF and KILLed (no map in the portfolio has the
                // dead ends for it to reach) -- it stays only because it costs nothing.
                if (params_.dead_end_bump && tid >= 0) {
                    const int c = starts[r].cell();
                    if (c >= 0 && static_cast<std::size_t>(c) < cell_degree_.size() &&
                        cell_degree_[static_cast<std::size_t>(c)] == 1) {
                        errand_age_[ri] += 10;
                        ++dead_end_bumps_;
                    }
                }
                const long long age = tid >= 0 ? errand_age_[ri] : 0;
                // THE BACKSTOP, LIFTED INTO THE FIELD THAT DOMINATES IT. A robot that has yielded
                // past the bar is escalated above ANY seniority -- otherwise blocked_age_rank and
                // fairness_rank sit below a term that never ties, and a corridor livelocks. That is
                // exactly what maze seed 5 did: no_progress_max=0.441 against a bar of 0.10.
                const long long urgency = escalated_urgency(
                    age, pin.blocked_age, params_.starvation_bar);
                pin.starvation_urgency = static_cast<int>(
                    urgency > 2000000 ? 2000000 : urgency);
                // MEASURE THE QUANTITY THE MECHANISM MOVES, NOT THE ONE IT READS. This counted the
                // raw `age` and so could not say whether the ESCALATION had fired at all -- the
                // exact mistake that let three no-op knobs through this campaign. An escalated robot
                // is one that JUMPED THE QUEUE past every seniority, and the only number that
                // matters about the bar is HOW OFTEN IT IS CROSSED.
                if (urgency >= kStarvationEscalation) ++prio_escalations_;
                prio_urgency_sum_ += age;
                prio_urgency_max_ = age > prio_urgency_max_ ? age : prio_urgency_max_;
                ++prio_urgency_n_;
            }
            if (tid != -1) {
                const auto it = id_to_index.find(tid);
                if (it != id_to_index.end()) pin.opened_task = tasks[it->second].opened();
            }
        }
        // Every robot now carries its rank BEFORE any clock is consulted. The loop below may fail
        // to give a robot a route head; it can no longer fail to give it a PRIORITY.
        for (int r = 0; r < robot_count_; ++r) {
            inputs[static_cast<std::size_t>(r)] =
                SeedRobotInput{std::nullopt, pins[static_cast<std::size_t>(r)]};
        }
        // M0 default: a robot with no errand at all. The joint layer overwrites this for
        // every robot it decides on; a robot the planner never reached keeps it, and a
        // robot with an errand that the planner never reached is NOT "no errand" -- so
        // seed those as kNoRoute, which is the honest label for "we never routed it".
        plan_disposition_.assign(static_cast<std::size_t>(robot_count_),
                                 PlanDisposition::kNoErrand);
        for (int r = 0; r < robot_count_; ++r) {
            if (goal_cell[static_cast<std::size_t>(r)] >= 0) {
                plan_disposition_[static_cast<std::size_t>(r)] = PlanDisposition::kNoRoute;
            }
        }
        // THE ROUTE-SUPPLY DEMAND (see route_demand() in the header). Counted HERE, in the
        // deadline-INDEPENDENT pre-pass, precisely because a robot the deadline never reaches must
        // still appear in the denominator: "how many needed a path" is the question, and a loop
        // that gets cut cannot be trusted to count its own victims. Only in the regime where a
        // route is the robot's distance function at all -- above the large-map switch, or when the
        // guide is forced on -- because below it the field answers and no robot needs a route.
        route_attempted_.assign(static_cast<std::size_t>(robot_count_), 0);
        if (params_.guide_everywhere || !goal_distance_.exact()) {
            for (int r = 0; r < robot_count_; ++r) {
                const std::size_t ri = static_cast<std::size_t>(r);
                const int g = goal_cell[ri];
                if (g < 0) continue;                          // no errand: nothing to route to
                if (starts[ri].is_committed()) continue;      // mid-action: not the planner's call
                if (route_guide_.path_goal(r) == g) continue;  // already holds the right path
                ++route_demand_;
            }
        }
        // M0 route efficiency: when a robot's ERRAND changes, record the shortest distance
        // to it from where it stands. Measured ONCE, at handover -- re-measuring it later
        // would silently forgive every detour already walked.
        if (errand_cell_.size() != static_cast<std::size_t>(robot_count_)) {
            errand_cell_.assign(static_cast<std::size_t>(robot_count_), -1);
            errand_shortest_.assign(static_cast<std::size_t>(robot_count_), -1);
        }
        for (int r = 0; r < robot_count_; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            const int g = goal_cell[ri];
            if (g == errand_cell_[ri]) continue;   // same errand: keep the original measure
            errand_cell_[ri] = g;
            errand_shortest_[ri] = -1;
            if (g < 0) continue;
            int d = goal_distance_.exact()
                        ? goal_distance_.distance(g, starts[ri].cell())
                        : GoalDistance::kUnknown;
            if (d == GoalDistance::kUnknown || d >= GoalDistance::kUnreachable) {
                // Above the large-map switch there is no field. The robot's OWN route
                // length is what its A* said the trip costs, and it is the only honest
                // denominator here -- without it orz and iron report legs=0 and the
                // DOMINANT term in the 2x gap goes unmeasured on the worst maps.
                d = route_guide_.path_goal(r) == g ? route_guide_.path_length(r) : -1;
            }
            if (d > 0 && d < GoalDistance::kUnreachable) errand_shortest_[ri] = d;
        }

        // D6 (finding 6): update the liveness ledgers on EVERY return path. With a
        // fresh certificate `moved` is the certified motion; on the Tier-0 path no
        // fresh motion was planned this window, so only a committed (mid-motion)
        // robot counts as moving -- a fully stalled fleet with reachable work
        // accrues the streak instead of reporting itself live.
        const auto update_liveness = [&](const std::vector<Act>* certified) {
            std::vector<char> wanted(static_cast<std::size_t>(robot_count_), 0);
            std::vector<char> moved(static_cast<std::size_t>(robot_count_), 0);
            bool any_work = false;
            bool all_wait = true;
            for (int r = 0; r < robot_count_; ++r) {
                const std::size_t ri = static_cast<std::size_t>(r);
                const bool wants = has_errand[ri] || starts[ri].is_committed();
                wanted[ri] = wants ? 1 : 0;
                if (wants) any_work = true;
                const bool did_move =
                    certified != nullptr
                        ? (r < static_cast<int>(certified->size()) &&
                           is_motion((*certified)[ri]))
                        : starts[ri].is_committed();
                moved[ri] = did_move ? 1 : 0;
                if (did_move) all_wait = false;
            }
            fairness_ledger_.update(wanted, moved);
            last_all_wait_with_work_ = all_wait && any_work;
            if (last_all_wait_with_work_) {
                ++all_wait_streak_;
            } else {
                all_wait_streak_ = 0;
            }
            // D5 escalation (§8.1 "no all-W streak > 2"): once the streak reaches
            // the bar, the NEXT window force-engages the joint repair + reroute
            // regardless of the per-map gate. A frozen window costs nothing to
            // repair (any certified motion beats a guaranteed W), and normal
            // operation (streak < 2) keeps the measured per-map defaults.
            escalate_liveness_ = all_wait_streak_ >= 2;
        };

        // ROTATING START (P3 fairness): the head-refresh loop is deadline-bounded, so
        // on a big fleet it can only serve a PREFIX of the robots each window. A fixed
        // start would starve the tail forever. Rotating the start by the plan
        // generation gives every robot its turn across windows -- deterministic (a pure
        // function of the generation id), never random.
        const int start_r = robot_count_ > 0
                                ? static_cast<int>(plan_gen_id_ % robot_count_)
                                : 0;
        for (int step = 0; step < robot_count_; ++step) {
            const int r = (start_r + step) % robot_count_;
            // TIER-1 BOUNDARY (recovery §4.5, fixed in P3). This loop used to run until
            // the HARD deadline, which on a big fleet consumed the ENTIRE window: the
            // fleet certificate below never started, plan() returned Tier 0, and the
            // whole fleet waited every window (measured on fulfill-2500: 2500 head
            // refreshes = 891 ms of the ~450 ms planner share, tier=0 forever, ZERO
            // tasks -- while route supply itself was healthy at 158k robot-routes).
            // The Deadline's TIER partition exists precisely for this: RefreshHeads is
            // an OPTIONAL tier and must hand back before its cumulative cutoff so the
            // MANDATORY publish work (the joint seed + certificate, which is what turns
            // heads into executable actions) always has its slice. Robots the cutoff
            // leaves unrefreshed keep their default (no head): committed robots still
            // progress, boundary robots wait -- a legal, safe fixed point.
            if (!deadline.may_start(Tier::RefreshHeads)) break;
            std::optional<Act> head;
            // THE RANK IS ALREADY DECIDED. It was built for the WHOLE fleet in the
            // deadline-independent pre-pass above, so a robot this loop never reaches still carries
            // its true seniority. This loop refreshes ROUTE HEADS and nothing else.
            const PriorityInputs& pin = pins[static_cast<std::size_t>(r)];
            const int tid = (r < static_cast<int>(assignment.size())) ? assignment[r] : -1;
            if (tid != -1) {
                const auto it = id_to_index.find(tid);
                if (it != id_to_index.end()) {
                    const TaskSnapshot& task = tasks[it->second];
                    if (task.has_next_errand() && !starts[r].is_committed()) {
                        // (has_errand[r] was set by the deadline-independent
                        // pre-pass above -- reachable work exists regardless of
                        // whether the route search returns a head below.)
                        // The route HEAD feeds the J1 seed and the first `horizon` route
                        // motions are the R4 rolling-horizon prefix. Both guard every
                        // precondition and yield an empty prefix / nullopt head on
                        // unreachable/at-goal/deadline, so the robot simply waits on a miss
                        // and no exception escapes. Normally the route is served from the
                        // scheduler's persistent cache (recovery §4.6, the else branch);
                        // a persistently blocked robot is REROUTED around the jam instead.
                        //
                        // R5 GLOBAL REROUTE (recovery §4.8 defect D5 note). A robot the
                        // component-local repair cannot free -- one that keeps WANTING to
                        // move but does NOT (its FairnessLedger wait age has reached the
                        // threshold) -- is served an ALTERNATE route that avoids the cell
                        // it is blocked on, so the robot-blind straight-line head stops
                        // re-proposing the same blocked forward move and the persistent
                        // all-W fixed point is broken. Gated on enable_liveness_repair, so
                        // an open map (repair OFF) is never rerouted (its throughput is
                        // reactivity-driven; a rare corridor wait must not churn it).
                        const int errand_cell = task.next_errand_cell();

                        // P7: WHO ACTUALLY READS A ROUTE HEAD? Not the PIBT path.
                        // compute_priority_order reads only the fairness pin, and the
                        // rollout overwrites last_route_prefixes_ with its own certified
                        // prefix -- so on the PIBT path the head, and the reroute that
                        // produces it, are computed and then thrown away. MEASURED on
                        // orz: 4.6 MILLION A* expansions and 359 ms of a ~500 ms window,
                        // every window, for a value nothing reads. (The route cache is
                        // keyed by the robot's POSE, so a robot that moved is a cache
                        // MISS -- 297 misses against 100 hits per window -- which is why
                        // it never got cheaper.) The head is still built for the
                        // ESCALATION path, which does seed from it, and a route is still
                        // fetched when the ROUTE GUIDE needs a fresh path for a changed
                        // errand. Nothing else pays for one.
                        const bool seed_reads_head =
                            !params_.use_pibt || escalate_liveness_;
                        const bool guide_needs_path =
                            (params_.guide_everywhere || !goal_distance_.exact()) &&
                            route_guide_.path_goal(r) != errand_cell;
                        if (!seed_reads_head && !guide_needs_path) {
                            inputs[static_cast<std::size_t>(r)] =
                                SeedRobotInput{head, pin};
                            continue;
                        }
                        if (!seed_reads_head) {
                            // Guide only: fetch the path, skip the head and the reroute.
                            //
                            // AND THIS IS THE LIVE ROUTE PATH. With PIBT on (every shipped arm)
                            // seed_reads_head is FALSE, so the reroute/straight branch below never
                            // runs and the ONLY per-robot route work in the fleet happens right
                            // here -- on the maps whose field is not exact, which is where a route
                            // is fetched at all. Billing axis 2 below that `continue` measured a
                            // clean 0.00% miss rate on all six maps because the counter was in a
                            // branch the planner does not take. A zero from a probe that never ran
                            // is not a null; it is nothing.
                            const RouteBillSample bill = begin_route_bill();
                            // ROUTE-SUPPLY LEDGER: this robot is in the demand (guide_needs_path
                            // is exactly the demand predicate), and the search is about to RUN.
                            // What comes back decides which of the two causes owns this robot.
                            const bool first_try =
                                !route_attempted_[static_cast<std::size_t>(r)];
                            if (first_try) {
                                ++route_searched_;
                                route_attempted_[static_cast<std::size_t>(r)] = 1;
                            }
                            const OrientedAStar::RoutePrice rp = route_price_for(r);
                            const std::vector<int> cells =
                                scheduler_.first_leg_cells(starts[r], errand_cell,
                                                           &deadline, &rp);
                            if (rp.lambda > 0) ++route_priced_searches_;
                            end_route_bill(r, bill);
                            if (!cells.empty()) {
                                route_guide_.set_path(r, cells);
                                if (first_try) ++route_found_;
                            }
                            inputs[static_cast<std::size_t>(r)] =
                                SeedRobotInput{head, pin};
                            continue;
                        }

                        // D5 escalation: a streak past the §8.1 bar (previous
                        // window's verdict) force-enables the reroute layer even
                        // where the per-map gate keeps it OFF.
                        const bool persistently_blocked =
                            (params_.enable_liveness_repair || escalate_liveness_) &&
                            params_.reroute_wait_age > 0 &&
                            pin.blocked_age >= params_.reroute_wait_age;

                        // M0-cut v2, AXIS 2 (the half the ledger cannot see): what does the
                        // re-search ACTUALLY COST the robots the order cut last window?
                        //
                        // This is the currency of P1, and naming it is the whole reason that node
                        // was not closeable on the cut ledger alone. A persistent route store
                        // retains a cut robot's still-legal suffix so the next window does not
                        // re-search it. But the scheduler ALREADY holds a persistent route cache
                        // keyed on (oriented start, committed action, errand) -- so a cut robot
                        // that stood still presents the SAME KEY and is served from cache for
                        // nothing, and only one that PARTIALLY moved misses and pays a fresh A*.
                        // Which of those is true is an empirical question about the fleet, not an
                        // argument, and P1's ceiling is exactly the bill measured here.
                        const RouteBillSample bill = begin_route_bill();

                        std::vector<Act> prefix;
                        if (persistently_blocked) {
                            // The cell the robot keeps failing to enter is its forward
                            // cell in the current orientation (a persistently blocked robot
                            // has a FORWARD head; a rotation head would have moved and reset
                            // the age). Avoid it so the search routes around the jam.
                            int avoid_cell = -1;
                            if (forward_legal(starts[r].cell(), starts[r].orientation(),
                                              grid_.rows, grid_.cols)) {
                                const int fwd =
                                    starts[r].cell() +
                                    forward_delta(starts[r].orientation(), grid_.cols);
                                if (fwd >= 0 && fwd < grid_.rows * grid_.cols &&
                                    (*grid_.map)[static_cast<std::size_t>(fwd)] != 1) {
                                    avoid_cell = fwd;
                                }
                            }
                            prefix = scheduler_.first_leg_prefix_avoiding(
                                starts[r], errand_cell, avoid_cell, horizon, &deadline);
                            ++reroute_attempts_;
                            if (!prefix.empty()) {
                                ++reroutes_engaged_;
                            } else {
                                // No alternate exists (a true dead-end). Fall back
                                // to the cached straight route so the conflict
                                // stays VISIBLE to the joint repair layer: an empty
                                // head here would hide the head-on from the
                                // interaction-component builder, the repair would
                                // see two idle singletons, and the fleet would
                                // freeze silently (the S5 escalation bug).
                                prefix = scheduler_.first_leg_prefix(
                                    starts[r], errand_cell, horizon, &deadline);
                            }
                        } else {
                            // The route is served from the scheduler's persistent route
                            // cache (recovery §4.6): the route the greedy scheduler already
                            // computed for this (oriented start, committed state, goal) is
                            // reused instead of re-searched.
                            prefix = scheduler_.first_leg_prefix(
                                starts[r], errand_cell, horizon, &deadline);
                        }
                        end_route_bill(r, bill);

                        if (!prefix.empty()) head = prefix.front();
                        last_route_prefixes_[static_cast<std::size_t>(r)] =
                            std::move(prefix);
                        // P7: install this robot's route as the joint layer's ranking on
                        // a map too big for a per-errand field. The route was JUST fetched
                        // for the head above, so this is served from the same cache entry
                        // -- a hash lookup, not a second search. Coverage grows with the
                        // refresh loop's rotating start; the invariant below clears any
                        // path the loop did not reach in time.
                        // ONLY when the robot has no CURRENT path. A robot walking its
                        // route does not need a new one: the path it was given still
                        // passes through the cell it now stands on, and the guide reads
                        // its remaining length straight off the seed. Re-fetching every
                        // window would be a fresh A* EVERY TIME (the route cache is keyed
                        // by the robot's pose, which changes the moment it moves) and
                        // would rebuild the settled field for nothing. The path is
                        // replaced only when the ERRAND changes -- which is exactly when
                        // the invariant below has cleared it.
                        if ((params_.guide_everywhere || !goal_distance_.exact()) &&
                            route_guide_.path_goal(r) != errand_cell) {
                            const RouteBillSample bill = begin_route_bill();
                            // Carry the lane price here too (the escalation seed): without it this
                            // route -- installed as the guide the d2p weights -- would be lane-BLIND
                            // on exactly the frozen windows the lane arm exists to break.
                            const OrientedAStar::RoutePrice rp = route_price_for(r);
                            const std::vector<int> cells =
                                scheduler_.first_leg_cells(starts[r], errand_cell,
                                                           &deadline, &rp);
                            end_route_bill(r, bill);
                            if (!cells.empty()) route_guide_.set_path(r, cells);
                        }
                    }
                }
            }
            inputs[static_cast<std::size_t>(r)] = SeedRobotInput{head, pin};
        }

        // (e) fleet CERTIFICATE boundary (recovery §4.5): the priority_seed certify
        // rounds are a bounded but non-trivial work unit. A work unit must NOT BEGIN
        // after the deadline, so if the clock expired (during or before head refresh)
        // return Tier 0 continuity -- the last published plan, or a verified all-wait
        // floor -- WITHOUT running the certificate. This keeps busy-after-deadline at
        // zero: no certify round ever starts past the deadline.
        if (deadline.expired()) {
            // D6 (finding 6): the stalled window is COUNTED before returning.
            update_liveness(nullptr);
            if (!front_plan_) {
                front_plan_ = std::make_shared<const PlanGeneration>(
                    all_wait_generation(plan_gen_id_, starts));
            }
            last_plan_tier_ = 0;
            return *front_plan_;
        }

        // ---- (f) THE JOINT DECISION LAYER -----------------------------------
        // P4: PIBT rollout. The old layer proposed each robot's route head
        // INDEPENDENTLY and let the resolver VETO the collisions, so a robot blocked
        // by a stationary robot simply lost its motion -- and one action per 10-tick
        // window left 77% of all agent-ticks in W. PIBT pushes the blocker (priority
        // inheritance) and the rollout fills the whole window with jointly-certified
        // actions. The certificate is still the safety authority: every step returns a
        // resolver fixed point, and pibt_rollout stops rather than begin a step past
        // the deadline.
        //
        // TWO-TIER LIVENESS. PIBT is strong and cheap, but it is a GREEDY joint layer:
        // its candidate ranking is an admissible distance bound, so in a one-wide
        // corridor whose only escape is a side pocket it will never rotate INTO the
        // pocket (turning away from the goal scores worse) and a head-on can sit
        // forever. That pathological case is exactly what R5's bounded exact repair was
        // built for. So: PIBT normally; the moment the all-W streak reaches the §8.1 bar
        // (escalate_liveness_ -- a genuine fixed point PIBT could not break), this
        // window falls back to the priority seed WITH the exact repair, which searches
        // certified joint transitions and finds the pocket. One move resets the streak
        // and the next window is PIBT again.
        if (params_.use_pibt && !escalate_liveness_) {
            std::vector<PibtRobot> demands(static_cast<std::size_t>(robot_count_));
            for (int r = 0; r < robot_count_; ++r) {
                const std::size_t ri = static_cast<std::size_t>(r);
                demands[ri].goal_cell = goal_cell[ri];
            }
            const std::vector<int> order =
                compute_priority_order(starts, inputs, params_.fairness);
            // The oracle's expansion budget for THIS window. Unbounded lazy BFS is what
            // pushed fulfill's busy_after_deadline to 112: hundreds of fresh errands
            // each seed a new field, and their first queries add up to more cells than
            // the window can pay for. Scaled to the fleet so a big fleet still gets a
            // useful field, and hard-capped so no map can blow the window.
            // THE PREVIOUS GENERATION'S QUERIES BECOME THE BAR A WARMING FIELD MUST CLEAR -- and
            // what the fleet asked BEFORE that is forgotten, because the fleet has moved. Carrying
            // it forever is what saturated the demand set at its 64-cell cap on fulfill (59.6 of
            // 64) and made a new epoch rebuild paths that had already been walked.
            goal_distance_.end_generation();
            goal_distance_.begin_window(
                std::min<long long>(2000000,
                                    static_cast<long long>(robot_count_) * 2000 + 50000));

            // ------------------------------------------------------------------------- P3 --
            // THE PRICE EPOCH. Accumulate -> seal -> prewarm -> COVERAGE GATE -> switch, and
            // never anything else.
            //
            // The field is never updated in place, because a robot's five candidate cells must
            // all be scored against ONE world -- score them against two and the ranking is not a
            // ranking of anything. And the new epoch's fields are never built inside the window
            // they are for, because that is exactly how the lanes came to cross the hard deadline
            // fourteen times: a rebuild that lands in the planning window IS the planning window.
            //
            // So the switch happens only at a window boundary, only when enough of the goals the
            // fleet is ACTUALLY CHASING are warm. If they are not, the OLD epoch simply continues
            // -- which is always correct. A stale price is a price; a torn one is not.
            // P3 IS A NO-OP WHERE THE FIELD CANNOT REACH A DECISION. Over kLargeMapCells the
            // distance oracle is not exact: distance() returns kUnknown, PIBT falls back to the
            // route guide, and a priced field is a priced field NOBODY LOOKS AT. Running the epoch
            // machinery there burns the planner's wall clock to build something no robot will ever
            // read -- which is exactly what it was doing on orz (978k cells) and iron (3.4M).
            //
            // eligible=0 is reported in the banner, so that a coverage of 0 on those maps is read
            // as "the mechanism does not apply" and never as "the mechanism failed".
            if (goal_distance_.exact() &&
                (effective_price_max() > 0 || params_.price_shadow) &&
                params_.price_period > 0) {
                // A NEW EPOCH ONLY WHEN THE LAST ONE IS DONE. Starting one while another is still
                // warming is how the machinery came to thrash.
                if (!goal_distance_.warming() &&
                    plan_gen_id_ - epoch_started_gen_ >= params_.price_period) {
                    // SEAL. From here the snapshot is immutable, and every field build -- however
                    // many, on however many threads -- reads the same numbers and returns the
                    // same distances.
                    // ARM B seals at ZERO: all the work, none of the effect. And the snapshot is
                    // a NEW object the builder hands over -- the builder goes on accumulating the
                    // next epoch without touching a number anybody is reading.
                    // WHERE THE TRAFFIC COMES FROM, and it is the whole node.
                    //
                    // `usage_` is a reduction over the STAGED MOTIONS the executor is holding --
                    // about four actions, TWELVE TICKS of lookahead. The reference's flow is a
                    // reduction over every robot's FULL TRAJECTORY, start to goal
                    // (default_planner/flow.cpp:46-53).
                    //
                    // Twelve ticks cannot see a jam FORM. A price built from a twelve-tick peek can
                    // only charge for congestion that already exists; the reference charges for the
                    // congestion its fleet is ABOUT TO CREATE. And the fleet measurably creates it:
                    // atlas piles onto the busiest 1% of cells 2.36x harder than the reference does,
                    // and waits 2.33x more for it (evidence/fleet_clumps/). Those two ratios are the
                    // same number.
                    //
                    // On a map with an EXACT FIELD a robot's full route is FREE -- descend the field.
                    // No A* is needed and none is run: shortest_path() walks an array that is already
                    // built. So the long-horizon flow the reference has is available here for the
                    // cost of one descent per robot per EPOCH (not per window).
                    //
                    // Chicken-and-egg, resolved exactly as the reference resolves it: the routes are
                    // descended from the CURRENT (previous epoch's) fields, reduced, and sealed into
                    // the price the NEXT fields are built with. That is a Frank-Wolfe sweep with the
                    // epoch as its step, and it is why the cadence exists.
                    if (params_.price_from_routes) {
                        usage_.reset();
                        std::vector<int> cells;
                        for (int r = 0; r < robot_count_; ++r) {
                            const std::size_t ri = static_cast<std::size_t>(r);
                            const int g = goal_cell[ri];
                            if (g < 0) continue;
                            cells = goal_distance_.shortest_path(g, starts[ri].cell(),
                                                                 starts[ri].orientation());
                            if (cells.size() > 1) usage_.add_path(cells, grid_.cols);
                        }
                        ++price_route_epochs_;
                    }
                    goal_distance_.begin_epoch(
                        usage_.seal(params_.price_shadow ? 0 : effective_price_max(),
                                    params_.price_crowd ? PriceMode::kHeadOnAndCrowd
                                                        : PriceMode::kHeadOn),
                        plan_gen_id_);
                    usage_.reset();
                    ++price_builds_;
                    ++epochs_started_;
                }
                if (goal_distance_.warming()) {
                    // THE PREWARM'S OWN BUDGET. It is NOT the planner's, and it used to be -- both
                    // spent the same allowance, so every cell the prewarm settled was a cell the
                    // fleet's own queries could not have. The SHADOW arm caught it: with every
                    // price sealed to zero, so that every decision was bit-identical to price-off,
                    // random still went 217 -> 208. The machinery was starving the planner to warm
                    // a price nobody had asked for yet, and that -4% would have been booked as
                    // congestion.
                    // A SMALL SLICE OF A WINDOW, not a second window. The prewarm is preparing a
                    // world it is not in; the fleet's own queries come first, always. Sized so that
                    // the whole epoch (price_period windows) buys about one planner-window's worth
                    // of warming, spread thin -- and interruptible at every goal, so a field that
                    // does not finish resumes next window instead of being abandoned.
                    goal_distance_.begin_prewarm_window(kPrewarmWindowBudget);
                    // AND THE CLOCK, INSIDE THE EXPANSION. The budget bounds the WORK; only this
                    // bounds the TIME, and the two part company the moment an expansion gets
                    // expensive. Checking the deadline BETWEEN goals is not a check: one goal's
                    // settle on fulfill is bigger than the whole window, and the SHADOW arm --
                    // where not one decision changed -- still crossed the hard limit seven times.
                    goal_distance_.set_clock(deadline.clock());
                    // The prewarm's OWN tier boundary, not the window's. It is the lowest tier -- the
                    // optional one -- so it must give the clock back before anything the fleet
                    // actually needs is due.
                    goal_distance_.set_expansion_deadline(
                        deadline.tier_deadline_tick(Tier::Improve));
                    active_goals_.clear();
                    for (int r = 0; r < robot_count_; ++r) {
                        const int g = goal_cell[static_cast<std::size_t>(r)];
                        if (g >= 0) active_goals_.push_back(g);
                    }
                    std::sort(active_goals_.begin(), active_goals_.end());
                    active_goals_.erase(std::unique(active_goals_.begin(), active_goals_.end()),
                                        active_goals_.end());
                    // Tier::Improve is the LOWEST tier -- the optional one. The prewarm is
                    // preparing a window it is not in, so it must never displace work the window
                    // it IS in needs. Putting it on RefreshHeads (the tier that supplies routes)
                    // would let a prewarm starve the fleet to warm a price nobody has asked for
                    // yet, which is the same trade that put the lanes over the deadline.
                    // ROUND-ROBIN, AND SKIP WHAT IS ALREADY READY.
                    //
                    // This loop started at active_goals_[0] EVERY window. With a 60,000-expansion
                    // budget and a 4,000 slice it could touch fifteen goals -- and on fulfill there
                    // are 1,505, so it spent every window re-warming the same fifteen and never
                    // reached the other 1,490. The estimate said two windows to coverage; the loop
                    // could not have got there in a thousand.
                    const long long before = goal_distance_.cells_expanded();
                    const std::size_t n_goals = active_goals_.size();
                    for (std::size_t k = 0; k < n_goals; ++k) {
                        if (!deadline.may_start(Tier::Improve)) break;
                        if (goal_distance_.prewarm_budget_left() <= 0) break;
                        const int g = active_goals_[(prewarm_cursor_ + k) % n_goals];
                        if (goal_distance_.in_new_epoch(g)) continue;   // done: do not re-settle it
                        goal_distance_.prewarm(g, kPrewarmGoalSlice);
                    }
                    prewarm_cursor_ += 16;
                    if (n_goals > 0) prewarm_cursor_ %= n_goals;
                    prewarm_expansions_ += goal_distance_.cells_expanded() - before;
                    // RESTORE the fleet's own bound -- do not CLEAR it. Clearing it is what gave
                    // the fleet unlimited time, and unlimited time is how a window reaches 1614ms
                    // against a 1000ms budget. The prewarm is the LOWEST tier and gives the clock
                    // back to the fleet; the fleet still has to finish inside the window.
                    goal_distance_.set_expansion_deadline(deadline.safe_deadline_tick());

                    // THE SWAP, PER GOAL, AT A PLANNING BOUNDARY. Every goal whose warming field
                    // can answer what the fleet ASKED of it moves; every other keeps the field --
                    // and the price -- it already had. There is no global bank replacement, because
                    // throwing away the fields the fleet has not had time to rewarm is a decision
                    // change even when every price is zero.
                    last_coverage_ = goal_distance_.warm_coverage(active_goals_);
                    goals_ready_ = 0;
                    for (const int g : active_goals_) {
                        if (goal_distance_.in_new_epoch(g)) ++goals_ready_;
                    }
                    // ROBOT coverage, not GOAL coverage: what fraction of the FLEET would actually
                    // be scored by the new epoch. Two robots chasing the same goal are one goal and
                    // two robots, and it is the robots whose decisions change.
                    long long robots_ready = 0;
                    long long robots_with_goal = 0;
                    for (int r = 0; r < robot_count_; ++r) {
                        const int g = goal_cell[static_cast<std::size_t>(r)];
                        if (g < 0) continue;
                        ++robots_with_goal;
                        if (goal_distance_.in_new_epoch(g)) ++robots_ready;
                    }
                    // THE SCALING MEASUREMENT. Everything needed to answer "can this design ever
                    // reach the fleet on this map", before a single worker thread is written.
                    active_goals_seen_ = static_cast<long long>(active_goals_.size());
                    {
                        long long demand_cells = 0;
                        for (const int g : active_goals_) {
                            demand_cells += goal_distance_.demand_of(g);
                        }
                        demand_per_goal_ = active_goals_seen_ > 0
                                               ? static_cast<double>(demand_cells) /
                                                     static_cast<double>(active_goals_seen_)
                                               : 0.0;
                        // A GOAL'S LIFETIME. It exists while the errand does; when it leaves the
                        // active set, the field warmed for it is worth nothing.
                        std::unordered_map<int, long long> seen_now;
                        for (const int g : active_goals_) {
                            const auto it = goal_first_seen_.find(g);
                            seen_now[g] = (it == goal_first_seen_.end()) ? plan_gen_id_ : it->second;
                        }
                        for (const auto& kv : goal_first_seen_) {
                            if (seen_now.count(kv.first) == 0) {
                                lifetime_sum_ += plan_gen_id_ - kv.second;
                                ++lifetime_n_;
                            }
                        }
                        goal_first_seen_ = std::move(seen_now);
                        goal_lifetime_ = lifetime_n_ > 0
                                             ? static_cast<double>(lifetime_sum_) /
                                                   static_cast<double>(lifetime_n_)
                                             : 0.0;
                        settle_rate_ = plan_gen_id_ > 0
                                           ? static_cast<double>(prewarm_expansions_) /
                                                 static_cast<double>(plan_gen_id_)
                                           : 0.0;
                        // HOW MUCH WORK A NEW EPOCH ACTUALLY COSTS -- measured, not estimated.
                        // It is the cells the ACTIVE fields have already had to settle to answer
                        // what the fleet asked them: exactly the work the new epoch must redo.
                        long long need = 0;
                        for (const int g : active_goals_) {
                            need += goal_distance_.rebuild_cost_of(g);
                        }
                        epoch_work_ = need;
                        windows_to_coverage_ =
                            settle_rate_ > 1.0 ? static_cast<double>(need) / settle_rate_ : 0.0;
                    }
                    robot_coverage_ = robots_with_goal > 0
                                          ? static_cast<double>(robots_ready) /
                                                static_cast<double>(robots_with_goal)
                                          : 0.0;

                    // ARM B NEVER PUBLISHES. It pays for the computation and hands the planner
                    // nothing, which is what isolates the COST of the machinery from the COST of
                    // the swap. Arm B2 publishes at Pmax=0: same swap, same churn, still not one
                    // price. Only both together are what arm C changes.
                    if (params_.price_publish) {
                        goal_distance_.commit_ready(active_goals_);
                        active_price_ = goal_distance_.active_price();
                        // THE EPOCH ENDS WHEN IT HAS LANDED, NOT WHEN THE BANK LOOKS EMPTY.
                        //
                        // end_epoch_if_drained() ended it the moment warm_fields_ was empty -- and a
                        // goal that has not been PREWARMED YET is not in that bank at all. So the
                        // epoch ended before it had warmed anything, a new one started, and the
                        // cycle repeated: 53 epochs started in 150 windows on fulfill, and a robot
                        // coverage of 0.005. The mechanism was thrashing, not warming.
                        if (robot_coverage_ >= kPriceCoverageGate) {
                            goal_distance_.abandon_epoch();   // landed: the bank's leftovers are moot
                        }
                    } else {
                        goal_distance_.abandon_epoch();
                    }
                    const long long bytes = goal_distance_.field_bytes();
                    if (bytes > field_bytes_peak_) field_bytes_peak_ = bytes;
                    if (robot_coverage_ >= kPriceCoverageGate || !params_.price_publish) {
                        epoch_started_gen_ = plan_gen_id_;   // it landed; the next one may begin
                    }
                }
            }
            // P7: THE ROUTE GUIDE'S INVARIANT -- a robot's installed path ENDS at the
            // errand it is currently chasing, or the robot has no path at all. There is
            // no third state, because the third state is a LIE: a path left over from a
            // finished errand scores the robot 0 where it stands, PIBT reads that as
            // "arrived", and the robot holds there forever -- it never moves, so it
            // never completes, so the path is never replaced. MEASURED before this
            // guard, on orz: 80% of all robot-steps reported held_at_errand while the
            // fleet completed 172 tasks in 3000 ticks. A stale path is worse than no
            // path; a robot without one simply ranks with the bound.
            //
            // The route is served from the scheduler's persistent cache -- the same
            // route the head refresh above already fetched for this (robot, errand) --
            // so a robot whose errand is unchanged costs a comparison, and one whose
            // errand just changed costs a hash lookup. Past the tier's deadline the
            // path is CLEARED rather than left stale.
            if (params_.guide_everywhere || !goal_distance_.exact()) {
                for (int r = 0; r < robot_count_; ++r) {
                    const int g = goal_cell[static_cast<std::size_t>(r)];
                    if (route_guide_.path_goal(r) != g) route_guide_.clear_path(r);
                }
                // THE ROUTE PRICE, rebuilt on a CADENCE from the routes actually in flight.
                //
                // This is the reference's flow field: a reduction over every robot's FULL guide
                // trajectory (default_planner/flow.cpp:46-53), not over the four staged actions the
                // executor happens to be holding. It is what makes a route the cheapest path GIVEN
                // THE TRAFFIC instead of the shortest path -- and a shortest path handed to every
                // robot in a 3,600-robot fleet sends them all down the same corridor, which is
                // exactly what evidence/route_supply_kill/ measured.
                //
                // Cadence, not every window: the reduction is O(total route length) and the
                // searches that read it must all see the SAME field, or two robots pick their paths
                // in different worlds. Rebuilt in place -- route_usage_ is a member and is only
                // reset(), never reallocated (see the header: 55 MB on iron).
                // THE GAUSS-SEIDEL FLOW. Seeded ONCE from the routes in flight and then kept LIVE:
                // every route this window is REMOVED before its robot searches and ADDED back after,
                // so robot i+1 best-responds to a world that already contains robot i's new route.
                // No epoch, no snapshot, no cadence -- the reference has none either (flow.cpp is
                // maintained purely incrementally and cleared exactly once, at construction).
                if (params_.route_price_max > 0 && params_.route_price_gs && !live_flow_seeded_) {
                    live_flow_.reset();
                    for (int r = 0; r < robot_count_; ++r) {
                        const auto& cells = live_routes_[static_cast<std::size_t>(r)];
                        if (cells.size() > 1) live_flow_.add_path(cells, grid_.cols);
                    }
                    live_flow_seeded_ = true;
                }
                if (params_.route_price_max > 0 && !params_.route_price_gs) {
                    const int period = params_.price_period > 0 ? params_.price_period : 1;
                    const long long epoch = plan_gen_id_ / period;
                    if (epoch != route_price_epoch_) {
                        route_price_epoch_ = epoch;
                        route_usage_.reset();
                        for (int r = 0; r < robot_count_; ++r) {
                            const auto& cells = live_routes_[static_cast<std::size_t>(r)];
                            if (cells.size() > 1) route_usage_.add_path(cells, grid_.cols);
                        }
                        route_price_ = route_usage_.seal(
                            params_.route_price_max,
                            params_.price_crowd ? PriceMode::kHeadOnAndCrowd
                                                : PriceMode::kHeadOn);
                        // AND EACH ROBOT'S OWN CONTRIBUTION, so its own search can subtract it.
                        // Built from the SAME routes the field was built from, so the two agree
                        // edge for edge and the subtraction can never go negative.
                        if (self_flow_.size() != static_cast<std::size_t>(robot_count_)) {
                            self_flow_.assign(static_cast<std::size_t>(robot_count_), SelfFlow{});
                        }
                        for (int r = 0; r < robot_count_; ++r) {
                            const std::size_t ri2 = static_cast<std::size_t>(r);
                            if (live_routes_[ri2].size() > 1) {
                                self_flow_[ri2].assign(live_routes_[ri2], grid_.cols);
                            } else {
                                self_flow_[ri2].clear();
                            }
                        }
                        ++route_price_builds_;
                    }
                }

                // F1: KEEP THE ROUTES FRESH. The first version of this installed a route
                // when the ERRAND changed and then never touched it again -- so a robot
                // followed a path computed windows ago straight into a jam it could have
                // flowed around, and ranking against it made things WORSE (random 944 ->
                // 564). The reference does not do that: it churns through agents in a
                // rotating order, recomputing each one's trajectory, for as long as the
                // deadline allows. A stale guide is worse than no guide, and a guide that
                // is never refreshed is a stale guide by the second window.
                //
                // Deadline-bounded and rotating, so no robot is starved of a refresh and
                // no window is overrun: whatever the tier can afford, taken from where the
                // last window stopped.
                // P3: THE PRICE SNAPSHOT. Rebuilt on a CADENCE, by a deterministic
                // reduction over the routes currently in flight, and then IMMUTABLE for the
                // windows that read it. Nothing the searches do can write to it, so they are
                // independent by construction -- which is the property the parallel node
                // buys, not the speed. A full rebuild every window is not affordable and,
                // and the cadence is atlas's own engineering choice -- the reference has no such period.
                const int start = robot_count_ > 0
                                      ? static_cast<int>(refresh_cursor_ % robot_count_)
                                      : 0;
                int refreshed = 0;
                for (int k = 0; k < robot_count_; ++k) {
                    if (!deadline.may_start(Tier::RefreshHeads)) break;
                    const int r = (start + k) % robot_count_;
                    const std::size_t ri = static_cast<std::size_t>(r);
                    const int g = goal_cell[ri];
                    if (g < 0) continue;
                    if (starts[ri].is_committed()) continue;
                    // The field is ALREADY built. Descending it costs O(path length); an
                    // oriented A* per robot per window searches 4x the state space and eats
                    // the deadline (measured: random 944 -> 794). And the descent is
                    // STRAIGHTENED -- it prefers to keep going the way the robot is already
                    // facing -- which is what stops the zig-zag that makes atlas rotate
                    // once every 3 forward moves against the incumbent's once every 12.
                    std::vector<int> cells;
                    // THE PRICED ROUTE SEARCH IS GONE. It was P3's first form -- an A* whose step
                    // cost was 1 + lambda*contra -- and it measured null. The price now lives in
                    // the DISTANCE FIELD instead, which is the only place it can reach a decision:
                    // PIBT ranks CELLS by that field, and route-following lost to field-descent in
                    // six variants. So this route is a GUIDE, and the field it descends is already
                    // priced. See GoalDistance.
                    const RouteBillSample bill = begin_route_bill();
                    // ROUTE-SUPPLY LEDGER. This loop serves TWO populations out of ONE budget: a
                    // robot that HAS a path (a refresh -- a luxury) and a robot that has NONE (a
                    // robot that will otherwise rank its cells against a wall-blind bound). Only
                    // the second is in the demand, so only the second is counted -- charging a
                    // refresh to the supply ledger would report a fleet that is being served while
                    // its routeless robots starve.
                    const bool routeless = !route_guide_.has_path(r) && !route_attempted_[ri];
                    // THE CHURN ARM. This loop serves TWO populations out of one budget: robots
                    // with NO path (supply) and robots that already have one (refresh). Giving the
                    // route work more of the window raised supply 2.5x on orz -- and throughput FELL,
                    // monotonically, on both big maps (ironmini 684 -> 366). The two cannot be told
                    // apart by giving the loop more time, because more time buys MORE OF BOTH. With
                    // this set, the loop refreshes nobody: only the routeless are searched, so an
                    // arm with more time buys ONLY supply. If throughput still falls, the supply
                    // axis is dead; if it rises, the refresh was the thing killing it.
                    if (params_.supply_only && !routeless) continue;
                    if (routeless) {
                        ++route_searched_;
                        route_attempted_[ri] = 1;
                    }
                    if (goal_distance_.exact()) {
                        cells = goal_distance_.shortest_path(g, starts[ri].cell(),
                                                             starts[ri].orientation());
                        if (!cells.empty()) ++unpriced_paths_;
                    }
                    if (cells.empty()) {
                        // GAUSS-SEIDEL: take MY route out of the world, best-respond to what is left,
                        // put the new one back. Exactly remove_traj -> astar -> add_traj
                        // (default_planner/flow.cpp:117-132). The next robot in this loop searches
                        // against the world I just changed -- which is the entire difference between
                        // an equilibrium and a stampede.
                        const bool gs = params_.route_price_gs && params_.route_price_max > 0 &&
                                        live_flow_seeded_;
                        if (gs && live_routes_[ri].size() > 1) {
                            live_flow_.remove_path(live_routes_[ri], grid_.cols);
                        }
                        const OrientedAStar::RoutePrice rp = route_price_for(r);
                        cells = scheduler_.first_leg_cells(starts[ri], g, &deadline, &rp);
                        if (rp.lambda > 0) ++route_priced_searches_;
                        if (gs) {
                            const std::vector<int>& back =
                                cells.size() > 1 ? cells : live_routes_[ri];
                            if (back.size() > 1) live_flow_.add_path(back, grid_.cols);
                            ++gs_sweeps_;
                        }
                    }
                    if (routeless && !cells.empty()) ++route_found_;
                    // THE ONE SITE WHERE P1 COULD SAVE ANYTHING. Every other route call in this
                    // planner is gated on the ERRAND CHANGING -- and a suffix retained across a
                    // window is worthless the moment the robot is sent somewhere else. This loop
                    // is different: it re-derives the guide path for a rotating subset of robots
                    // EVERY window, whether or not their errand moved. If the order cut a robot
                    // and this loop then re-searched it, that is work a persistent plan store
                    // would have kept. So it is billed, and the bill is P1's ceiling.
                    end_route_bill(r, bill);
                    if (!cells.empty()) {
                        live_routes_[ri] = cells;   // what the NEXT snapshot reduces over
                        route_guide_.set_path(r, cells);
                        ++refreshed;
                    }
                }
                refresh_cursor_ += static_cast<long long>(refreshed) + 1;
                guide_refreshes_ += refreshed;
            }
            // The route guide is cheap because robots sit ON their routes (the query
            // settles on a seed cell), but a fleet knocked far off them must not be
            // allowed to spend the window walking back. Same shape of ceiling as the
            // field oracle's.
            route_guide_.begin_window(
                std::min<long long>(1000000,
                                    static_cast<long long>(robot_count_) * 200 + 20000));
            ++guide_windows_;
            // P7 DISPATCH. When LLLG is inactive (the default, and every unsupported map) the
            // OFF branch runs the EXISTING pibt_rollout, byte-for-byte unchanged -- that
            // byte-identity is what the lllg_planner_test golden pins. When LLLG is active it
            // plans the window; an incomplete search falls back to the SAME pibt_rollout as
            // CONTINUITY, which is booked kContinuity with zero LLLG action slots.
            PibtPlan jp;
            if (lllg_active_) {
                SmallLllgRequest req;
                req.generation_id = plan_gen_id_;
                req.states = starts;
                req.goal_cell = goal_cell;  // the per-robot errand, the same source demands uses
                req.residual_digest.assign(static_cast<std::size_t>(robot_count_), 0);
                req.priority_order = order;
                SmallLllgResult lr =
                    small_lllg_plan(req, accepted_lllg_seed_, grid_, agent_size_, profile_,
                                    params_.pibt, goal_distance_, deadline);
                last_lllg_tel_ = lr.tel;
                last_lllg_outcome_ = lr.outcome;
                if (lr.complete) {
                    // N2 ACCEPTANCE GUARD (S3b root-cause link 6: "acceptance is
                    // unconditional and waits stage nothing"). Run the SAME rollout the
                    // continuity path would (~0.4ms) and adopt the LLLG plan only when
                    // its per-slot motion supply is not LOWER than what continuity
                    // would put in the staged queue. Mechanism-independent: whatever
                    // upstream failure mass-produces waits, an under-supplying plan is
                    // refused HERE, published as continuity, and COUNTED -- the guard
                    // is measured, not assumed.
                    PibtPlan cont = pibt_rollout(starts, demands, order, grid_, agent_size_,
                                                 horizon, goal_distance_, params_.pibt,
                                                 &deadline, &route_guide_,
                                                 params_.guide_everywhere, &lanes_);
                    if (lllg_guard_adopts(lr.plan, cont)) {
                        jp = std::move(lr.plan);
                        accepted_lllg_seed_ = lr.next_seed;
                        accepted_lllg_generation_ = lr.next_seed.generation_id;
                    } else {
                        ++lllg_guard_rejections_;
                        record_continuity(last_lllg_tel_);
                        last_lllg_outcome_ = LllgOutcome::kContinuity;
                        // The plan was SELECTED by the search but never published: the
                        // slot ladder must say so (selected >= published still closes),
                        // and no seed is minted -- a plan nobody published is not
                        // evidence about the fleet (same rule as the refuse path).
                        last_lllg_tel_.published_slots = 0;
                        jp = std::move(cont);
                    }
                } else {
                    record_continuity(last_lllg_tel_);
                    last_lllg_outcome_ = LllgOutcome::kContinuity;
                    jp = pibt_rollout(starts, demands, order, grid_, agent_size_, horizon,
                                      goal_distance_, params_.pibt, &deadline, &route_guide_,
                                      params_.guide_everywhere, &lanes_);
                }
                // N2 HOLD-STREAK VISIBILITY. Per robot: consecutive PUBLISHED windows
                // with an errand and no motion, fleet max surfaced on [ATLAS:LLLG].
                // The all-wait detector is structurally blind to a partial hold
                // (all_wait_streak_max stayed 0 through the entire S3 collapse); this
                // instrument is not. Updated only when the window actually publishes
                // (steps > 0), and NEVER read back into a decision.
                if (jp.telemetry.steps > 0) {
                    if (lllg_hold_streaks_.size() != static_cast<std::size_t>(robot_count_)) {
                        lllg_hold_streaks_.assign(static_cast<std::size_t>(robot_count_), 0);
                    }
                    lllg_hold_streak_max_ =
                        lllg_hold_streak_update(jp.actions, goal_cell, lllg_hold_streaks_);
                }
                last_lllg_tel_.guard_rejections = lllg_guard_rejections_;
                last_lllg_tel_.hold_streak_max = lllg_hold_streak_max_;
            } else {
                jp = pibt_rollout(starts, demands, order, grid_, agent_size_, horizon,
                                  goal_distance_, params_.pibt, &deadline, &route_guide_,
                                  params_.guide_everywhere, &lanes_);
            }
            // DID THE CEILING BIND? A window that ends with the shared d2p budget at zero did not
            // merely spend it -- it RAN OUT, and every robot ranked after that moment was handed
            // the wall-blind bound, in priority order. That is a claim about the ceiling, so it is
            // read off the ceiling, not inferred from the fallback count.
            if (route_guide_.budget_left() <= 0) ++guide_budget_dry_windows_;
            guide_expansions_ = route_guide_.cells_expanded();
            last_pibt_ = jp.telemetry;
            if (jp.disposition.size() == static_cast<std::size_t>(robot_count_)) {
                plan_disposition_ = jp.disposition;   // M0: the joint layer's own verdict
            }

            if (jp.telemetry.steps > 0) {
                std::vector<Act> tick1(static_cast<std::size_t>(robot_count_), Act::W);
                for (int r = 0; r < robot_count_; ++r) {
                    const std::size_t ri = static_cast<std::size_t>(r);
                    tick1[ri] = jp.actions[ri].front();
                    // The staged queue carries MOTIONS ONLY, and a planned W is SKIPPED
                    // rather than treated as a truncation point. Stopping at the first W
                    // (what this replaces) staged NOTHING for any robot that had to yield
                    // once -- and an empty queue does not hold for one action, it holds
                    // until the next plan, i.e. the whole window. PIBT yields constantly,
                    // so most of a crowded fleet stood still: 865 of 2500 robots served
                    // per window on fulfill, 0.65 staged motions per robot against the
                    // ~3.3 a 10-tick window can drain. See exec/stage_prefix.h.
                    std::vector<Act> prefix = staged_motion_prefix(jp.actions[ri], 0);
                    // A COMMITTED robot's front is already staged: never restage it.
                    const bool committed = starts[ri].is_committed();
                    last_route_prefixes_[ri] =
                        committed ? std::vector<Act>{} : std::move(prefix);
                    // P10c: and publish the SCHEDULE -- the same actions with the planned
                    // WAITS still at their true slots. The executor stages the motions and
                    // ORDERS by this; the order the joint layer actually solved for is a
                    // statement about time, and the motion queue cannot carry it.
                    last_order_schedules_[ri] =
                        committed ? std::vector<Act>{} : jp.actions[ri];
                }
                auto pgen = std::make_shared<const PlanGeneration>(
                    plan_gen_id_, tick1, tick1, jp.predicted,
                    plan_digest(plan_gen_id_, tick1));
                front_plan_ = pgen;
                last_plan_tier_ = 1;
                last_repair_ = RepairTelemetry{};
                update_liveness(&pgen->certified_actions());
                return *pgen;
            }
            // The deadline cut every step: fall through to Tier 0 continuity.
            update_liveness(nullptr);
            if (!front_plan_) {
                front_plan_ = std::make_shared<const PlanGeneration>(
                    all_wait_generation(plan_gen_id_, starts));
            }
            last_plan_tier_ = 0;
            return *front_plan_;
        }

        SeedConfig seed_cfg;
        // D5 escalation: the previous window's streak verdict force-engages the
        // repair regardless of the per-map default (normal operation unchanged).
        seed_cfg.enable_liveness_repair =
            params_.enable_liveness_repair || escalate_liveness_;
        seed_cfg.repair = params_.repair;
        SeedResult seed = build_priority_seed(plan_gen_id_, starts, inputs, grid_,
                                              agent_size_, params_.fairness,
                                              params_.certify_max_rounds, seed_cfg,
                                              &deadline);
        auto gen = std::make_shared<const PlanGeneration>(std::move(seed.generation));
        front_plan_ = gen;  // atomic immutable handle swap: publish the whole plan
        last_plan_tier_ = 1;  // heads refreshed + fleet certificate ran

        // R5 telemetry + fairness update from the EXECUTED (certified) outcome via
        // the shared D6 helper (finding 6: the SAME accounting runs on the Tier-0
        // path above). A robot that DEMANDED motion but was left waiting accrues
        // wait age; one that moved resets. The all-W streak counts consecutive
        // plans that waited the whole fleet while reachable work existed -- the
        // fixed-point signal the R5 exit gate watches (recovery §6.3, §8.1).
        last_repair_ = seed.repair;
        const std::vector<Act>& certified = gen->certified_actions();
        update_liveness(&certified);

        // R5: make the repaired tick-1 decision REACH THE EXECUTOR (recovery §4.8). The
        // bridge stages route_prefixes(); reconcile them with the repaired certified action
        // so the executor does not barrel ahead on the stale straight-line route into the
        // very conflict the joint repair just resolved (which would re-freeze the corridor
        // at the executor's own per-tick certificate -- the D5 bug one layer down):
        //   * certified == the prefix front  -> the robot advances on route; keep the FULL
        //     multi-action prefix (R4 coverage preserved);
        //   * certified is a DIFFERENT motion (an evasive yield) -> stage exactly that one
        //     action; the planner reroutes from the post-yield state next window;
        //   * certified is W (the robot yields by waiting) -> stage NOTHING (an empty queue
        //     makes the executor STOP), never a stale motion into the conflict.
        // A committed robot is left untouched: its committed front is the residual and must
        // never be restaged (R4 invariant).
        if (params_.enable_liveness_repair) {
            for (int r = 0; r < robot_count_; ++r) {
                const std::size_t ri = static_cast<std::size_t>(r);
                if (starts[ri].is_committed()) continue;
                std::vector<Act>& pref = last_route_prefixes_[ri];
                const Act a = r < static_cast<int>(certified.size()) ? certified[ri] : Act::W;
                if (!is_motion(a)) {
                    pref.clear();
                } else if (pref.empty() || pref.front() != a) {
                    pref.assign(1, a);
                }
            }
        }
        return *gen;
    } catch (const std::exception&) {
        // Continuity (never a legacy fallback): keep the previous generation active.
        // With no previous generation, publish a verified all-wait plan.
        if (!front_plan_) {
            front_plan_ = std::make_shared<const PlanGeneration>(
                all_wait_generation(plan_gen_id_, starts));
        }
        last_plan_tier_ = 0;
        return *front_plan_;
    }
}


// ---------------------------------------------------------------------------------------- P3 --
// THE PRICE IS PAID FOR TRAFFIC THAT EXISTS. Roll each robot through the motions it is ACTUALLY
// HOLDING and count the directed edges it will cross. Not the rollout, not the candidates, not
// anything the order threw away -- what the executor has in its hand.
void ControllerRuntime::observe_staged(const std::vector<RobotState>& states,
                                       const std::vector<std::vector<Act>>& staged_motions) {
    if (!goal_distance_.exact()) return;   // the field never reaches a decision here
    if (effective_price_max() <= 0 && !params_.price_shadow) return;
    std::vector<int> cells;
    const int m = std::min(robot_count_, static_cast<int>(states.size()));
    for (int r = 0; r < m; ++r) {
        const std::size_t ri = static_cast<std::size_t>(r);
        if (ri >= staged_motions.size() || staged_motions[ri].empty()) continue;
        int cell = states[ri].cell();
        int ori = states[ri].orientation();
        cells.clear();
        cells.push_back(cell);
        for (const Act a : staged_motions[ri]) {
            if (a == Act::CR) {
                ori = (ori + 1) % 4;
            } else if (a == Act::CCR) {
                ori = (ori + 3) % 4;
            } else if (a == Act::FW) {
                const int d[4] = {1, grid_.cols, -1, -grid_.cols};
                const int nc = cell + d[ori];
                if (nc < 0 || nc >= grid_.rows * grid_.cols) break;
                cell = nc;
                cells.push_back(cell);
            }
        }
        if (cells.size() > 1) usage_.add_path(cells, grid_.cols);
    }
}

}  // namespace atlas

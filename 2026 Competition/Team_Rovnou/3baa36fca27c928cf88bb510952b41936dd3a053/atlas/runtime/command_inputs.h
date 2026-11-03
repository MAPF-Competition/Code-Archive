#pragma once
// atlas::CommandInputs -- THE ONE generation-tagged immutable snapshot that carries EVERY
// planner-produced input to a published executor command, across the one concurrency window
// this system actually has.
//
// ============================ WHAT WAS WRONG ==================================================
// CompetitionSystem::simulate launches the planner thread (src/CompetitionSystem.cpp:226) and
// then drives simulator.move on the main thread (:236), so controller_schedule and
// controller_plan run CONCURRENTLY WITH EVERY EXECUTOR TICK of that window. The bridge's own
// header asserted "the two arms share only the const-after-init map/geometry, so there is no
// data race". That sentence was false, and it is what allowed the races to be added one at a
// time:
//
//   * accepted_asg_gen_ -- the PLANNER wrote it per robot (set_assignment_generation) while
//     MAIN read it inside its fleet loop at execution_runtime.cpp:464. The fall-through of
//     that branch is `out[ri] = TickCommand::STOP`. THE RACED LOAD IS THE BRANCH THAT TURNS A
//     GO INTO A STOP, and a STOP is a PUBLISHED COMMAND. ThreadSanitizer named this one on the
//     real lifelong binary, on the registry maze instance.
//   * m0_disposition -- the PLANNER did `b.m0_disposition = ...`, a vector::operator= that
//     FREES the old buffer, while MAIN indexed b.m0_disposition[ri] every tick. The raced eight
//     bytes are the vector CONTROL BLOCK: main can take size() from the new vector and the data
//     pointer from the old. That is a heap use-after-free, not a stale value, and the bounds
//     check that was supposed to protect it IS the load that tears.
//   * eff_forwards -- MAIN incremented into a heap block the PLANNER reallocated with
//     .assign(n, 0). Same shape, opposite direction.
//   * errand flags -- the PLANNER pushed them element-wise into FleetUtilization while MAIN
//     read them every tick.
//
// "It is only telemetry" is true of the VALUE and false of the PROGRAM: controller_next_command
// catches std::exception, and a SIGSEGV is not a std::exception. A dead process publishes no
// commands at all. So all four travel together, here.
//
// ============================ WHY ONE SNAPSHOT AND NOT FOUR ATOMICS ===========================
// Individual atomics are precisely how a fleet ends up reading a MIXED GENERATION. The proof is
// in the source, not in theory. A reassignment is ONE transaction -- the bridge says so itself:
// "a swap passes through a state in which one task is in two robots' hands, the protected
// validator records that as a schedule error" -- but it was PUBLISHED as a loop of independent
// scalar stores:
//
//     for (const ReassignProposal& p : props) {
//         set_assignment_generation(p.from_robot, gen);   // <-- MAIN's fleet loop can run
//         set_assignment_generation(p.to_robot,   gen);   // <-- BETWEEN THESE TWO
//     }
//
// Main's barrier loop running between those two stores barriers the GIVER while the TAKER runs
// free, in a tick whose framework schedule has already been swapped: two robots dispatched to
// one errand. Making accepted_asg_gen a vector<atomic<long long>> would make each store
// indivisible and would fix NOTHING, because the defect is not a torn integer -- it is a torn
// SET. The unit of publication is THE FLEET x THE GENERATION, because that is the unit the
// reassignment transaction, the ingress barrier and the M0 ledger all reason about.
//
// So: values only. No pointer into a planner-owned container, no handle the planner reassigns.
// The planner builds one of these, complete, and publishes it through the SAME immutable mailbox
// the PlanGeneration already uses (runtime/immutable_mailbox.h). MAIN acquires it EXACTLY ONCE,
// at the top of the executor tick, and the whole fleet uses THAT ONE GENERATION for the whole
// tick. Only a complete old snapshot or a complete new snapshot is ever observable.
//
// ============================ WHY THE PUBLISH IS AT THE END OF THE PLAN =======================
// Entry::compute (src/Entry.cpp:22-31) calls scheduler->plan() and THEN planner->plan() on the
// one planner thread. Publishing between them would leak a HALF WINDOW -- a schedule from window
// N+1 with a plan from window N -- which is the exact hybrid that sank the reverted R2 lock
// attempt. There is therefore ONE publish per window, after the schedule+plan pair, and the gap
// between them is not a publish point.
//
// This costs nothing in barrier latency, and the framework is why: the schedule the planner
// proposes is not applied when it is proposed. BaseSystem::simulate joins the planner
// (CompetitionSystem.cpp:142/171/195), THEN applies the schedule (task_manager.set_task_assignment),
// THEN runs plan ingress (simulator.process_new_plan), and only THEN launches the next planner
// and ticks. So the schedule and the plan of window N both become real on MAIN at the SAME
// boundary, and a snapshot published at the end of window N is in MAIN's hands before the first
// tick that could possibly need it.
//
// Framework-FREE: C++ standard library + atlas headers only.
#include <cstddef>
#include <vector>

#include "core/loss_class.h"  // PlanDisposition

namespace atlas {

// IMMUTABLE. Every member is a VALUE, sized to the fleet, fixed at construction. Nothing here
// aliases planner-owned storage, so nothing here can be freed or rewritten under a reader.
struct CommandInputs {
    // Which publication this is. Monotonic, one per planning window. It exists so a reader can
    // SAY which generation it executed -- an oracle that cannot name the generation cannot
    // detect a hybrid, and a hybrid was the defect.
    long long snapshot_id = 0;
    int robot_count = 0;

    // ---- THE COMMAND DATUM ---------------------------------------------------------------
    // Per robot, the ASSIGNMENT generation whose schedule it has accepted. The ingress barrier
    // holds a robot whose accepted assignment has outrun the plan generation staged in its
    // queue: that queue is spatial work toward an errand that now belongs to someone else. This
    // is the only planner-written datum that changes a command BY VALUE, and it is the one
    // ThreadSanitizer caught.
    std::vector<long long> accepted_asg_gen;

    // ---- THE MEMORY-SAFETY PAYLOAD -------------------------------------------------------
    // These three cannot change a command's value. They are here because they were
    // vector::operator= / .assign() reallocations racing a live indexer, and there is no such
    // thing as a heap use-after-free that stays inside the telemetry.

    // What the PLANNER decided about each robot this window (M0's per-robot verdict).
    std::vector<PlanDisposition> disposition;

    // The FleetUtilization errand payload the planner used to push element-wise into live
    // execution state. MAIN now applies it from the snapshot at the top of its tick.
    std::vector<char> errand_flags;

    // THE ERRAND-LEG RESET REQUEST, not the counter. eff_forwards is a MAIN-OWNED accumulator
    // that the planner wanted to read AND zero; handing MAIN an immutable copy of its own
    // counter would simply lose the increments. So ownership moves instead: MAIN owns
    // eff_forwards outright, the planner never touches it again, and what travels here is the
    // planner's REQUEST -- this robot's current errand cell and the shortest distance to it.
    // MAIN compares the request against the leg it last applied and, when the errand has
    // changed, banks the old leg and zeroes the counter ITSELF, at the top of a tick, between
    // two increments rather than in the middle of one.
    //
    // This also closes a correctness bug that was hiding under the memory-safety bug: the
    // planner's unsynchronised reset meant a forward MAIN executed on the OLD leg but booked
    // after the zero was credited against the NEW leg's shortest distance. The detour factor was
    // measuring a quantity no leg ever had.
    std::vector<int> errand_cell;
    std::vector<int> errand_shortest;

    // ---- TOTAL ACCESSORS -----------------------------------------------------------------
    // Every accessor is TOTAL: an out-of-range robot gets the neutral value rather than
    // undefined behaviour. The fleet size cannot change mid-run, but a snapshot published
    // before the fleet was sized (the seed snapshot below) is legitimately short, and the
    // command path must not need a bounds check of its own to survive it -- a bounds check on
    // the command path is what tore.

    // NEUTRAL = 0: generation 0 never outruns a staged plan generation, so an absent snapshot
    // RELEASES the barrier rather than holding the fleet. Fail-open is right here and only here:
    // the barrier exists to ADD stops, and inventing one from a missing snapshot would stop a
    // fleet for a reassignment that never happened.
    long long accepted_generation(int robot) const {
        const std::size_t ri = static_cast<std::size_t>(robot);
        return (robot >= 0 && ri < accepted_asg_gen.size()) ? accepted_asg_gen[ri] : 0;
    }
    PlanDisposition disposition_of(int robot) const {
        const std::size_t ri = static_cast<std::size_t>(robot);
        return (robot >= 0 && ri < disposition.size()) ? disposition[ri]
                                                       : PlanDisposition::kNoErrand;
    }
    // -1 == "no errand known". It can never equal a real cell, so it never spuriously ends a
    // leg, and it never banks one.
    int errand_cell_of(int robot) const {
        const std::size_t ri = static_cast<std::size_t>(robot);
        return (robot >= 0 && ri < errand_cell.size()) ? errand_cell[ri] : -1;
    }
    int errand_shortest_of(int robot) const {
        const std::size_t ri = static_cast<std::size_t>(robot);
        return (robot >= 0 && ri < errand_shortest.size()) ? errand_shortest[ri] : -1;
    }
};

}  // namespace atlas

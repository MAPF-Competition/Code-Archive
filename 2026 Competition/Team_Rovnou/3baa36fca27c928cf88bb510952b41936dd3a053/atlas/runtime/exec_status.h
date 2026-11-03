#pragma once
// atlas::ExecStatus -- THE MIRROR OF CommandInputs. One generation-tagged immutable snapshot
// carrying EVERY executor-owned datum the PLANNER thread reads, across the same single
// concurrency window.
//
// ============================ WHY THIS EXISTS =================================================
// CommandInputs closed the planner->executor direction. It did not close the REVERSE one, and the
// reverse one is not telemetry:
//
//   * controller_schedule (PLANNER) built the reassignment transaction's RobotSuffixIdentity from
//     `exec_runtime->robot_residual_digest(r)`, which WALKS residual_[r].entries() -- while MAIN,
//     in reconcile_executed, executes `residual_[ri] = protected_staged[ri]`, a vector copy-assign
//     that FREES the buffer being walked. ThreadSanitizer named it on the real lifelong binary:
//     "Location is heap block of size 960 allocated by main thread in ExecutionRuntime::adopt".
//     That digest is not a log line -- it decides whether the transaction applies, which decides
//     whether the accepted assignment generation moves, which is the branch inside next_command
//     whose fall-through is `out[ri] = TickCommand::STOP`. A freed read decides a PUBLISHED
//     COMMAND.
//   * print_plan_summary (PLANNER, default-ON) read counter_in_queue(), which walks EVERY robot's
//     queue -- the same free, every tick, at the shipped default with no knob set.
//   * the same print read completed_ / order_stops_ / order_gate_us_ while MAIN was incrementing
//     them inside reconcile_executed and next_command.
//
// The exemption those last two used to hold -- "they corrupt the evidence, not the commands" -- is
// the exact argument command_inputs.h refuses for the identical shape: a SIGSEGV is not a
// std::exception, and a dead process publishes no commands at all. A use-after-free is not a stale
// value. So the walkers travel here, and the accessors that used to expose them to the planner are
// PRIVATE now: the compiler, not a comment, is what stops the next one.
//
// ============================ WHY ONE SNAPSHOT AND NOT PER-FIELD ATOMICS =====================
// Same reason as CommandInputs, in the other direction, and it is not an aesthetic one:
//
//   * THE LEDGER IS AN IDENTITY ACROSS FIELDS. `[ATLAS:LEDGER]` asserts
//     published == rejected + staged and staged == completed + superseded + in_queue. Five of
//     those are CUMULATIVE counters and `in_queue` is an INSTANTANEOUS walk of the queues. Sampled
//     at different instants of a live tick they describe a state that never existed, and the
//     identity can fail -- with a NEGATIVE residue -- while not one motion was lost. 25 committed
//     logs fail eq2/eq5 with a negative residue. Per-field atomics would make each read indivisible
//     and would not fix ONE of those logs, because the defect is a torn SET, not a torn integer.
//   * THE SUFFIX IDENTITY IS A PAIR. RobotSuffixIdentity is (residual digest, staged plan
//     generation). A digest from tick t with a plan generation from tick t+1 is a robot that never
//     existed, and the transaction would be built against it.
//
// ============================ WHO PUBLISHES, AND WHEN =========================================
// MAIN publishes at the END of controller_next_command (after reconcile + the fleet loop) and at
// the end of controller_process_new_plan (after adoption). Both are quiescent points on MAIN --
// no half-applied adoption, no half-reconciled queue -- so the ledger identities hold AT THE
// INSTANT OF PUBLICATION, and a planner that reads one is reading a state the executor really was
// in. The planner acquires ONE handle and uses it for the whole of its window.
//
// A snapshot is at most one tick old by the time the planner reads it, and that is not a
// weakening: the previous code read a value MAIN was concurrently freeing, which is not "fresher",
// it is undefined. For the reassignment transaction, a one-tick-old suffix digest can only cause
// adoption to REJECT the composition later (the source-residual identity check in
// ExecutionRuntime::adopt re-verifies against the live residual on MAIN) -- never an unsafe
// accept. Conservative, and the check that matters still runs on the owning thread.
//
// Framework-FREE: C++ standard library + atlas headers only.
#include <cstddef>
#include <cstdint>
#include <vector>

namespace atlas {

// IMMUTABLE. Every member is a VALUE, fixed at construction. Nothing here aliases executor-owned
// storage, so nothing here can be freed or rewritten under the planner.
struct ExecStatus {
    // Which publication this is: one per MAIN-side commit point. It exists so a reader can SAY
    // which executor state it reasoned about.
    long long snapshot_id = 0;
    int robot_count = 0;

    // ---- THE CONSERVATION LEDGER, FROM ONE INSTANT ----------------------------------------
    // Five cumulative counters and one instantaneous queue walk, taken together. The identities
    // below are only meaningful because these six agree about what time it is.
    long long published_visits = 0;      // independent witness (from the generations offered)
    long long rejected_at_adoption = 0;
    long long newly_staged = 0;
    long long completed = 0;
    long long superseded_unstarted = 0;
    long long in_queue = 0;              // the walk MAIN performs on its own thread

    // ---- THE ORDER (P9/TPG) ---------------------------------------------------------------
    long long order_truncated = 0;
    long long order_stops = 0;
    long long order_build_us = 0;
    long long order_gate_us = 0;
    long long cut_oversupply = 0;
    long long cut_contended = 0;
    long long cut_no_supply = 0;
    long long cut_turning_root = 0;
    long long cut_held_root = 0;
    long long cut_unknown = 0;
    long long retainable_motions = 0;

    // ---- THE BARRIER ----------------------------------------------------------------------
    long long barrier_stops = 0;

    // ---- THE FLEET'S MEASURED STARVATION -- A DECISION INPUT, NOT A LOG LINE (N2) ----------
    // THIS ONE IS NOT TELEMETRY, AND THAT IS WHY IT IS HERE INSTEAD OF DELETED.
    //
    // controller_plan feeds `b.runtime->observe_fleet_starvation(b.fleet->starved_share())` to the
    // route-price gate BEFORE it plans. starved_share() divides starved_ticks_ by errand_ticks_ --
    // two counters MAIN increments inside FleetUtilization::tick(), on every robot, on every tick.
    // ThreadSanitizer names both reads on the real bridge.
    //
    // Every other main-owned counter the planner read was a NUMBER IN A RECORD, and the fix for
    // those was to delete the read and let the owner print it. This is the one that decides
    // something: delete the read and the gate is never fed, never opens, and a shipped mechanism
    // goes quietly inert -- which is a failure this campaign has already paid for four times over.
    //
    // So it travels the way B3 established for main->planner DECISION data: MAIN computes it on its
    // own thread, from its own counters, and publishes it in the snapshot it already publishes at
    // the end of every tick. No lock, no atomic, no new mailbox -- the channel exists, and this is
    // what it is for. A share that is one tick old cannot open a gate that should be shut: it is a
    // 3000-tick running ratio, and the planner's own window is ten ticks wide.
    //
    // AND THE BYTE-IDENTITY RECEIPT FOR THIS CHANGE IS SCOPED -- SAY SO BEFORE SOMEBODY QUOTES IT.
    // The K=10 maze census that proves the telemetry-ownership work published byte-identical actions
    // was collected on arms where THIS INPUT'S CONSUMER IS INERT: route_price defaults to 0 and
    // price_gate_bar_pct defaults to 0, so observe_fleet_starvation returns before it ever reads the
    // value; and with the gate forced open on room (LORR_ATLAS_ROUTE_PRICE=8 LORR_ATLAS_PRICE_GATE=10)
    // the price layer still reports price_epochs_started=0 / price_robot_coverage=0.000. The identity
    // receipt therefore certifies the DEFAULT arms; it does NOT certify a live route-price arm.
    //
    // A one-tick-stale cumulative ratio can cross the bar one window earlier or later than the old
    // (racing, undefined) live read did, which would change the generation at which pricing turns on
    // and therefore the actions. That is race -> deterministic, an improvement, not a regression --
    // but the next price A/B must ASSERT ENGAGEMENT (price_epochs_published > 0) before it compares
    // anything, or it will compare two arms in which the mechanism never ran. This ledger has made
    // that exact mistake four times.
    double fleet_starved_share = 0.0;

    // ---- THE PER-ROBOT SUFFIX IDENTITY, AS A PAIR -----------------------------------------
    // The reassignment transaction's input. Digest and plan generation are published TOGETHER
    // because they are read together and mean nothing apart.
    std::vector<std::uint64_t> residual_digest;
    std::vector<long long> staged_plan_gen;

    // ---- TOTAL ACCESSORS ------------------------------------------------------------------
    // Out of range gets the neutral value rather than undefined behaviour. 0 is the established
    // "no residual identity" sentinel (execution_runtime.h residual_digest forces a real digest
    // nonzero), so an unsized snapshot cannot forge an identity for a robot it does not know.
    std::uint64_t digest_of(int robot) const {
        const std::size_t ri = static_cast<std::size_t>(robot);
        return (robot >= 0 && ri < residual_digest.size()) ? residual_digest[ri] : 0;
    }
    long long staged_plan_generation_of(int robot) const {
        const std::size_t ri = static_cast<std::size_t>(robot);
        return (robot >= 0 && ri < staged_plan_gen.size()) ? staged_plan_gen[ri] : 0;
    }

    // The two identities the [ATLAS:LEDGER] line asserts, evaluated on ONE coherent state. If
    // either fails HERE, a motion really did vanish -- it can no longer be an artefact of reading
    // six counters at six different instants of a live tick.
    bool eq1() const { return published_visits == rejected_at_adoption + newly_staged; }
    bool eq2() const {
        return newly_staged == completed + superseded_unstarted + in_queue;
    }
    long long cut_sum() const {
        return cut_oversupply + cut_contended + cut_no_supply + cut_turning_root + cut_held_root +
               cut_unknown;
    }
    bool eq3() const { return cut_sum() == order_truncated; }
};

}  // namespace atlas

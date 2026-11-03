// R6 unit test -- run-end conservation-ledger closure audit (recovery §7-R6
// deliverable 1: "conservation ledgers CLOSE (closes()==true) at run end -- not
// just at sampled cycles"). Framework-FREE: compiles with -I<atlas> only.
//
// The driver terminates with POSIX _exit(), which skips std::atexit, so a run-end
// closure guarantee cannot be an atexit hook. The audit instead accumulates the
// per-cycle closure verdict of the two documented conservation equations (recovery
// §6.4 eq1 published/eq2 staged) into a STICKY run-level state: all_closed() is
// true only if EVERY observed cycle closed both equations, and ever_open() latches
// the first cycle that did not. Emitting the audit on a bounded cadence (and always
// on an open cycle) then makes the run-end closure visible in the log without an
// atexit hook.
//
// This file pins:
//   * a run of closing cycles ends all_closed(), never ever_open();
//   * a single open cycle latches ever_open() forever (sticky), and records WHICH
//     cycle first opened -- an open ledger is a correctness failure, not a warning;
//   * driving a REAL ExecutionRuntime through the bridge usage pattern and feeding
//     its per-cycle eq1/eq2 verdicts keeps the audit closed at run end (the D3
//     production-path proof, now asserted cumulatively rather than at one sample).
#include <cstdio>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/orientation.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "exec/execution_runtime.h"
#include "exec/staged_queue.h"
#include "geom/box_motion.h"
#include "telemetry/ledger_closure_audit.h"

namespace {

using atlas::Act;
using atlas::AgentSize;
using atlas::ExecutionLedger;
using atlas::ExecutionRuntime;
using atlas::GridView;
using atlas::PlanGeneration;
using atlas::RobotState;
using atlas::StagedQueue;
using atlas::telemetry::LedgerClosureAudit;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "ledger_closure: FAIL: %s\n", what);
    }
}

constexpr int kRows = 1;
constexpr int kCols = 6;
constexpr int kD = 3;

std::vector<int> corridor() { return std::vector<int>(kRows * kCols, 0); }
RobotState boundary(int id, int cell, int ori) {
    return RobotState(id, cell, ori, Act::NA, 0, kD, 0, 0, false, 0);
}
std::shared_ptr<const PlanGeneration> make_gen(long long id, std::vector<Act> actions,
                                               const std::vector<RobotState>& states) {
    std::vector<Act> proposed = actions;
    std::vector<Act> certified = actions;
    std::vector<RobotState> predicted = states;
    const std::uint64_t d = atlas::plan_digest(id, certified);
    return std::make_shared<const PlanGeneration>(id, std::move(proposed),
                                                  std::move(certified),
                                                  std::move(predicted), d);
}

// ---- a run of closing cycles ends all_closed() -------------------------------
void all_closing_cycles_end_closed() {
    LedgerClosureAudit audit;
    check(!audit.all_closed(), "audit: not closed before any observation");
    for (int i = 0; i < 10; ++i) {
        audit.observe(/*eq1_closed=*/true, /*eq2_closed=*/true);
    }
    check(audit.cycles() == 10, "audit: 10 cycles observed");
    check(audit.cycles_closed() == 10, "audit: all 10 closed");
    check(audit.all_closed(), "audit: all_closed() true at run end");
    check(!audit.ever_open(), "audit: never opened");
}

// ---- a single open cycle latches ever_open() forever -------------------------
void one_open_cycle_latches_forever() {
    LedgerClosureAudit audit;
    audit.observe(true, true);   // cycle 1: closed
    audit.observe(true, false);  // cycle 2: eq2 open -- a correctness failure
    audit.observe(true, true);   // cycle 3: closed again
    check(audit.cycles() == 3, "latch: three cycles observed");
    check(audit.cycles_closed() == 2, "latch: two of three closed");
    check(audit.ever_open(), "latch: ever_open latched by the open cycle");
    check(!audit.all_closed(), "latch: all_closed() false once any cycle opened");
    check(audit.first_open_cycle() == 2, "latch: the FIRST open cycle is recorded");
}

// ---- eq1 alone opening also latches -------------------------------------------
void eq1_open_also_latches() {
    LedgerClosureAudit audit;
    audit.observe(false, true);  // eq1 (published) open
    check(audit.ever_open(), "eq1: an open published equation latches");
    check(!audit.all_closed(), "eq1: not all closed");
    check(audit.first_open_cycle() == 1, "eq1: first open cycle 1");
}

// ---- driving a REAL ExecutionRuntime keeps the audit closed at run end -------
// Mirrors controller_process_new_plan over several cycles and feeds the audit the
// two conservation verdicts each cycle. The audit must be closed at run END.
void real_runtime_closes_at_run_end() {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);
    LedgerClosureAudit audit;
    std::vector<StagedQueue> empty(1);

    // Cycle 1: publish + reconcile(empty) + adopt -> one FW staged.
    std::vector<RobotState> s0 = {boundary(0, 0, atlas::kEast)};
    rt.publish(make_gen(1, {Act::FW}, s0));
    rt.reconcile_executed(empty);
    rt.adopt_pending(s0);
    {
        const ExecutionLedger led = rt.conservation_ledger(s0);
        audit.observe(led.published_closes(),
                      led.staged_closes() && led.split_consistent());
    }

    // Cycle 2: the FW executed (robot advanced); reconcile the consumed front,
    // then stage the next FW.
    std::vector<RobotState> s1 = {boundary(0, 1, atlas::kEast)};
    rt.reconcile_executed(empty);
    rt.publish(make_gen(2, {Act::FW}, s1));
    rt.adopt_pending(s1);
    {
        const ExecutionLedger led = rt.conservation_ledger(s1);
        audit.observe(led.published_closes(),
                      led.staged_closes() && led.split_consistent());
    }

    // Cycle 3: second FW executed; drain.
    std::vector<RobotState> s2 = {boundary(0, 2, atlas::kEast)};
    rt.reconcile_executed(empty);
    {
        const ExecutionLedger led = rt.conservation_ledger(s2);
        audit.observe(led.published_closes(),
                      led.staged_closes() && led.split_consistent());
    }

    check(audit.cycles() == 3, "real: three production cycles observed");
    check(audit.all_closed(),
          "real: the D3 conservation ledger closes at RUN END (every cycle)");
    check(!audit.ever_open(), "real: no cycle ever opened");
    check(audit.cycles_closed() == 3, "real: all three cycles closed");
}

}  // namespace

int main() {
    all_closing_cycles_end_closed();
    one_open_cycle_latches_forever();
    eq1_open_also_latches();
    real_runtime_closes_at_run_end();

    if (g_fail != 0) {
        std::fprintf(stderr, "ledger_closure: FAILED (%d of %d checks failed)\n",
                     g_fail, g_checks);
        return 1;
    }
    std::printf("ledger_closure: OK (%d checks)\n", g_checks);
    return 0;
}

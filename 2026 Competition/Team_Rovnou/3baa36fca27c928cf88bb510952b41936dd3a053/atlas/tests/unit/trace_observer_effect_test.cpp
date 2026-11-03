// R6 unit test -- default-OFF sampled detailed trace + observer-effect A/A check
// (recovery §7-R6 deliverables 3 and 4). Framework-FREE: -I<atlas> only.
//
// Two guarantees this file exists to PROVE, not assert by inspection:
//
//   OFF ZERO OVERHEAD   with the trace gate OFF, active() is a single short-circuit
//                       branch: it never formats, never writes, never allocates. A
//                       hot loop that guards its trace behind active() pays nothing.
//                       The overridden global operator new counts heap traffic so
//                       the zero-allocation claim is measured.
//
//   OBSERVER-EFFECT A/A the detailed trace is OBSERVE-ONLY: running the identical
//                       decision sequence with the trace ON vs OFF produces
//                       BYTE-IDENTICAL decisions (command sequence) and identical
//                       conservation ledgers -- only the emitted trace TEXT differs.
//                       Turning the trace off restores the exact baseline behaviour
//                       (the §7-R6 exit criterion).
//
// It also pins the sampling (every Nth tick when ON) and the env resolution
// (default OFF, mirroring the map-conditional-lever four-point discipline).
#include <cstdio>
#include <cstdlib>
#include <new>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "core/action.h"
#include "core/agent_size.h"
#include "core/orientation.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"
#include "exec/execution_runtime.h"
#include "exec/staged_queue.h"
#include "geom/box_motion.h"
#include "telemetry/trace_gate.h"

// ------------------------------------------------------- allocation counter ----
namespace {
long g_alloc_count = 0;
bool g_count_alloc = false;
}  // namespace

void* operator new(std::size_t n) {
    if (g_count_alloc) ++g_alloc_count;
    void* p = std::malloc(n ? n : 1);
    if (!p) throw std::bad_alloc();
    return p;
}
void* operator new[](std::size_t n) {
    if (g_count_alloc) ++g_alloc_count;
    void* p = std::malloc(n ? n : 1);
    if (!p) throw std::bad_alloc();
    return p;
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

namespace {

using atlas::Act;
using atlas::AgentSize;
using atlas::ExecutionLedger;
using atlas::ExecutionRuntime;
using atlas::GridView;
using atlas::PlanGeneration;
using atlas::RobotState;
using atlas::StagedQueue;
using atlas::TickCommand;
using atlas::telemetry::TraceGate;

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "trace_observer_effect: FAIL: %s\n", what);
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

// ---- OFF gate is silent and allocation-free ----------------------------------
void off_gate_is_silent_and_allocation_free() {
    const TraceGate off;  // default: OFF
    check(!off.enabled(), "off: default gate is disabled");
    std::ostringstream captured;

    g_alloc_count = 0;
    g_count_alloc = true;
    long active_hits = 0;
    for (long long tick = 0; tick < 5000; ++tick) {
        if (off.active(tick)) {  // OFF: single short-circuit branch, always false
            ++active_hits;
            char buf[atlas::telemetry::kTraceLineCap];
            // BOTH lines the ON path emits -- one per owner. If either formatter allocated, the
            // OFF path's zero-allocation claim would be measuring only half the trace.
            captured << atlas::telemetry::format_trace_main(
                buf, sizeof(buf), tick, /*robots=*/1, /*n_go=*/1, /*n_stop=*/0);
            captured << atlas::telemetry::format_trace_planner(
                buf, sizeof(buf), /*cycle=*/tick, /*tier=*/1, /*repaired=*/0, /*reroutes=*/0,
                /*all_wait_streak=*/0);
        }
    }
    g_count_alloc = false;

    check(active_hits == 0, "off: active() is always false when disabled");
    check(g_alloc_count == 0, "off: OFF trace path performs zero heap allocations");
    check(captured.str().empty(), "off: OFF trace path writes nothing");
}

// ---- ON gate samples every Nth tick ------------------------------------------
void on_gate_samples_every_nth() {
    const TraceGate g(/*enabled=*/true, /*sample_period=*/4);
    check(g.enabled(), "on: gate enabled");
    check(g.sample_period() == 4, "on: sample period 4");
    check(g.active(0), "on: tick 0 sampled");
    check(!g.active(1), "on: tick 1 not sampled");
    check(!g.active(2), "on: tick 2 not sampled");
    check(!g.active(3), "on: tick 3 not sampled");
    check(g.active(4), "on: tick 4 sampled");
    check(g.active(8), "on: tick 8 sampled");

    // A degenerate / non-positive period clamps to 1 (every tick), never a modulo
    // by zero.
    const TraceGate every(/*enabled=*/true, /*sample_period=*/0);
    check(every.sample_period() == 1, "on: period 0 clamps to 1");
    check(every.active(0) && every.active(1) && every.active(2),
          "on: clamped period samples every tick");
}

// ---- env resolution: default OFF, four-point discipline ----------------------
void env_resolution_defaults_off() {
    using atlas::telemetry::resolve_trace_gate;
    // Unset -> OFF (the safe default; a trace never turns itself on).
    const TraceGate unset = resolve_trace_gate(std::nullopt, std::nullopt);
    check(!unset.enabled(), "env: unset -> OFF");

    // "1" -> ON with the default sample period.
    const TraceGate on = resolve_trace_gate(std::string("1"), std::nullopt);
    check(on.enabled(), "env: LORR_ATLAS_TRACE=1 -> ON");
    check(on.sample_period() == atlas::telemetry::kDefaultTraceSample,
          "env: default sample period applied");

    // "0" -> OFF (explicit disable).
    const TraceGate zero = resolve_trace_gate(std::string("0"), std::nullopt);
    check(!zero.enabled(), "env: LORR_ATLAS_TRACE=0 -> OFF");

    // "1" + "10" -> ON, period 10.
    const TraceGate p = resolve_trace_gate(std::string("1"), std::string("10"));
    check(p.enabled() && p.sample_period() == 10, "env: explicit period honoured");

    // Invalid period -> the default period, still ON (fail to a safe bounded value,
    // never a modulo-by-zero or an unbounded sample).
    const TraceGate bad = resolve_trace_gate(std::string("1"), std::string("garbage"));
    check(bad.enabled() && bad.sample_period() == atlas::telemetry::kDefaultTraceSample,
          "env: invalid period falls back to the default, still ON");

    // The banner names the gate so a harness --expect can prove it reached the binary.
    const std::vector<std::string> tokens = atlas::telemetry::trace_banner_tokens(on);
    bool has_trace_token = false;
    for (const std::string& t : tokens) {
        if (t.find("trace=") != std::string::npos) has_trace_token = true;
    }
    check(has_trace_token, "env: banner exposes the trace gate token");
}

// ---- the A/A scenario: run a fixed decision sequence with a trace gate -------
// Returns the per-tick command sequence and the final conservation ledger. The
// ONLY difference between the ON and OFF runs is whether the trace formatter is
// invoked and its text written to `trace_out`; the decision path is identical.
struct ScenarioResult {
    std::vector<int> commands;  // TickCommand code per tick
    ExecutionLedger final_ledger;
};

ScenarioResult run_scenario(const TraceGate& gate, std::ostream& trace_out) {
    std::vector<int> map = corridor();
    GridView grid{kRows, kCols, &map};
    ExecutionRuntime rt(grid, AgentSize{1.0f}, 1);
    std::vector<StagedQueue> empty(1);
    ScenarioResult result;

    // Five deterministic cycles: stage an FW, emit a command, then execute it.
    for (long long cycle = 0; cycle < 5; ++cycle) {
        std::vector<RobotState> s = {boundary(0, static_cast<int>(cycle), atlas::kEast)};
        rt.reconcile_executed(empty);
        rt.publish(make_gen(cycle + 1, {Act::FW}, s));
        rt.adopt_pending(s);

        std::vector<TickCommand> cmd = rt.next_command(s);
        int n_go = 0, n_stop = 0;
        for (TickCommand c : cmd) {
            result.commands.push_back(static_cast<int>(c));
            if (c == TickCommand::GO) ++n_go; else ++n_stop;
        }

        // The OBSERVE-ONLY trace: read the decisions just made and format them. It
        // takes only by-value scalars and must not touch the runtime's mutable
        // state. When the gate is OFF this whole block is skipped.
        if (gate.active(cycle)) {
            char buf[atlas::telemetry::kTraceLineCap];
            trace_out << atlas::telemetry::format_trace_main(
                             buf, sizeof(buf), cycle, /*robots=*/1, n_go, n_stop)
                      << '\n';
            trace_out << atlas::telemetry::format_trace_planner(
                             buf, sizeof(buf), cycle, /*tier=*/1, /*repaired=*/0, /*reroutes=*/0,
                             /*all_wait_streak=*/0)
                      << '\n';
        }

        // Execute the FW (robot advances one cell): the protected queue drains.
        std::vector<RobotState> before = {boundary(0, static_cast<int>(cycle), atlas::kEast)};
        std::vector<RobotState> after = {boundary(0, static_cast<int>(cycle) + 1, atlas::kEast)};
        rt.observe_transition(before, after, {Act::FW});
        result.final_ledger = rt.conservation_ledger(after);
    }
    return result;
}

bool ledgers_equal(const ExecutionLedger& a, const ExecutionLedger& b) {
    return a.newly_staged == b.newly_staged &&
           a.superseded_unstarted == b.superseded_unstarted &&
           a.completed == b.completed &&
           a.rejected_at_adoption == b.rejected_at_adoption &&
           a.in_queue == b.in_queue && a.committed_front == b.committed_front &&
           a.retained_suffix == b.retained_suffix;
}

void trace_is_observe_only_aa() {
    // A/A: identical scenario, trace ON vs OFF.
    std::ostringstream on_text;
    std::ostringstream off_text;
    const TraceGate on(/*enabled=*/true, /*sample_period=*/1);
    const TraceGate off;  // OFF

    const ScenarioResult with_trace = run_scenario(on, on_text);
    const ScenarioResult without_trace = run_scenario(off, off_text);

    check(with_trace.commands == without_trace.commands,
          "AA: the command sequence is BYTE-IDENTICAL with the trace on vs off");
    check(ledgers_equal(with_trace.final_ledger, without_trace.final_ledger),
          "AA: the conservation ledger is identical with the trace on vs off");
    check(with_trace.final_ledger.closes(), "AA: the traced run's ledger closes");
    check(without_trace.final_ledger.closes(), "AA: the untraced run's ledger closes");

    // Only the emitted TEXT differs: ON writes trace lines, OFF writes nothing.
    check(!on_text.str().empty(), "AA: the trace ON run emitted trace text");
    check(off_text.str().empty(),
          "AA: turning the trace OFF restores the non-observed path (no text)");
}

}  // namespace

int main() {
    off_gate_is_silent_and_allocation_free();
    on_gate_samples_every_nth();
    env_resolution_defaults_off();
    trace_is_observe_only_aa();

    if (g_fail != 0) {
        std::fprintf(stderr, "trace_observer_effect: FAILED (%d of %d checks failed)\n",
                     g_fail, g_checks);
        return 1;
    }
    std::printf("trace_observer_effect: OK (%d checks)\n", g_checks);
    return 0;
}

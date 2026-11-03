// RED-first unit test for the DEFAULT-path scheduler cold-BFS probe
// (src/dp_fork/sched_cold_probe.h). Framework-independent asserts, mirroring
// the self-contained chain_tail_probe_test / door_detour_test convention.
//
// WHAT THIS PINS. On fulfill the scheduler is a delegation to
// DefaultPlanner::schedule_plan (v3.1.0 time_limit/2 convention) and LORR_PROF
// measured avg 80.9ms / p95 490ms pegged at that cap. Two candidate eaters
// with DIFFERENT fixes: (a) cold get_h roots (fix = warm-up/prefetch), or
// (b) the O(agents x tasks x legs) scan itself (fix = assignment algorithm).
// The probe logs, per window, the cold-root count NEXT TO the wall time so the
// across-window correlation attributes p95 without changing any assignment.
//
// THE READING MUST BE HONEST, so the tests pin three properties:
//   - the cold predicate is consulted EXACTLY ONCE per DISTINCT root (t2, t3):
//     double-counting a shared errand cell would inflate "cold" and fake (a);
//   - the accumulator never mutates what it measures (the predicate is the
//     only window into the table -- t3 counts its calls);
//   - the emitted line is stable and parseable (t5, t6), because this line IS
//     the engagement witness (a banner cannot witness a gate that is read at
//     plan() time -- feedback_assert_engagement_not_env).
//
// Build: g++ -std=c++17 -O2 -I inc -I src -I . \
//   tests/sched_cold_probe_test.cpp -o /tmp/sched_cold_probe_test && \
//   /tmp/sched_cold_probe_test
#include <cassert>
#include <iostream>
#include <string>
#include <vector>

#include "../src/dp_fork/sched_cold_probe.h"

namespace SC = DPFork::SchedColdProbe;

// t1: gate parsing is exact-match "on"/"1", everything else (including NULL,
// empty, "ON", "off") stays OFF. Same convention as the sibling env gates.
static void t1_gate_parsing() {
    assert(!SC::enabled_value(nullptr));
    assert(!SC::enabled_value(""));
    assert(!SC::enabled_value("off"));
    assert(!SC::enabled_value("ON"));
    assert(!SC::enabled_value("2"));
    assert(SC::enabled_value("on"));
    assert(SC::enabled_value("1"));
    std::cout << "t1 gate parsing OK\n";
}

// t2: roots are deduped ACROSS add() calls (two tasks sharing an errand cell
// count that cell once), and the cold count follows the predicate.
static void t2_dedupe_across_tasks() {
    SC::RootAccumulator acc;
    const std::vector<int> task_a = {5, 7};
    const std::vector<int> task_b = {7, 9};
    auto cold_only_5 = [](int root) { return root == 5; };
    acc.add(task_a, cold_only_5);
    acc.add(task_b, cold_only_5);
    assert(acc.stats().roots_total == 3);  // {5, 7, 9}
    assert(acc.stats().roots_cold == 1);   // only 5
    std::cout << "t2 dedupe across tasks OK\n";
}

// t3: the cold predicate is consulted exactly once per DISTINCT root. The
// predicate is the probe's only window into global_heuristictable; calling it
// twice for a repeated root would both double-count and double-touch the
// structure being measured.
static void t3_predicate_called_once_per_root() {
    SC::RootAccumulator acc;
    int calls = 0;
    auto counting_pred = [&calls](int) {
        ++calls;
        return true;
    };
    const std::vector<int> locs = {4, 4, 8};
    acc.add(locs, counting_pred);
    acc.add(locs, counting_pred);
    assert(calls == 2);  // roots {4, 8}, each probed once ever
    assert(acc.stats().roots_total == 2);
    assert(acc.stats().roots_cold == 2);
    std::cout << "t3 predicate once per root OK\n";
}

// t4: empty inputs observe nothing (no convenient zeros pretending to be
// data is the chain_tail lesson, but here zero IS the honest reading for an
// empty pool -- the line still prints so the window is visibly covered).
static void t4_empty() {
    SC::RootAccumulator acc;
    auto never = [](int) { return false; };
    acc.add(std::vector<int>{}, never);
    assert(acc.stats().roots_total == 0);
    assert(acc.stats().roots_cold == 0);
    std::cout << "t4 empty OK\n";
}

// t5: the emitted line is stable: fixed key order, fixed tag, wall printed
// with millisecond precision to 3 decimals.
static void t5_format_line() {
    SC::RootStats s;
    s.roots_total = 512;
    s.roots_cold = 87;
    const std::string line =
        SC::format_line(/*tick=*/42, /*pool_ag=*/100, /*pool_tk=*/200,
                        /*left_ag=*/63, /*wall_ms=*/123.4564, s);
    assert(line ==
           "[SCHED_COLD] tick=42 wall_ms=123.456 pool_ag=100 pool_tk=200 "
           "assigned=37 left_ag=63 roots=512 cold=87");
    std::cout << "t5 format line OK\n";
}

// t6: assigned is derived (pool_ag - left_ag) and clamps at zero rather than
// underflowing when the pools shrink for reasons the probe cannot see.
static void t6_assigned_clamps() {
    SC::RootStats s;
    const std::string line =
        SC::format_line(/*tick=*/1, /*pool_ag=*/3, /*pool_tk=*/0,
                        /*left_ag=*/5, /*wall_ms=*/0.0, s);
    assert(line.find("assigned=0") != std::string::npos);
    assert(line.find("left_ag=5") != std::string::npos);
    std::cout << "t6 assigned clamps OK\n";
}

int main() {
    t1_gate_parsing();
    t2_dedupe_across_tasks();
    t3_predicate_called_once_per_root();
    t4_empty();
    t5_format_line();
    t6_assigned_clamps();
    std::cout << "sched_cold_probe_test: ALL OK\n";
    return 0;
}

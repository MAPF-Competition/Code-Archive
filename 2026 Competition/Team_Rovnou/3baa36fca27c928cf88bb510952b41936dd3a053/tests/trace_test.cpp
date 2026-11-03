// T0.1 RED-first unit tests for the agent-microscope [TRACE] rails
// (docs/MICROSCOPE_PLAN.md §2.4). Pure-logic seams only — planner/pibt emission
// hooks (T0.3) are integration-tested separately. Build with -UNDEBUG so asserts
// are live in release configs.
#include <algorithm>
#include <cassert>
#include <sstream>
#include <string>
#include <vector>

#include "../src/dp_fork/trace.h"

using namespace DPFork::Trace;

// t1: OFF safety — a disabled config traces nothing; the pure seams have no
// global state, so identical inputs yield identical outputs (no perturbation).
static void test_off_identity() {
    Config off = Config();
    assert(!off.active);
    assert(!should_trace(off, 0, 0));
    assert(!should_trace(off, 5, 15));

    WaitFeatures f;
    f.in_queue = true;
    assert(classify_wait(f) == classify_wait(f));

    std::ostringstream a, b;
    emit_event(a, 1, 2, "pibt", "e", "\"k\":1");
    emit_event(b, 1, 2, "pibt", "e", "\"k\":1");
    assert(a.str() == b.str());
}

// t2: emission gate — only the target agents within the tick window trace.
static void test_emission_gate() {
    Config c;
    c.active = true;
    c.all_agents = false;
    c.agents = {5, 9};
    c.tick_start = 10;
    c.tick_end = 20;
    assert(should_trace(c, 5, 15));    // target agent, mid window
    assert(should_trace(c, 9, 10));    // boundary: start inclusive
    assert(should_trace(c, 9, 20));    // boundary: end inclusive
    assert(!should_trace(c, 6, 15));   // non-target agent
    assert(!should_trace(c, 5, 25));   // after window
    assert(!should_trace(c, 5, 9));    // before window

    Config all;
    all.active = true;
    all.all_agents = true;
    all.tick_start = 0;
    all.tick_end = -1;                 // open-ended window
    assert(should_trace(all, 123, 999));

    Config off;                        // inactive => never trace
    assert(!should_trace(off, 5, 15));
}

// t3: wait taxonomy — every code reachable (coverage) and priority deterministic
// when multiple flags are set (exclusivity).
static void test_wait_taxonomy() {
    { WaitFeatures f; f.no_task = true;            assert(classify_wait(f) == WaitCode::IDLE); }
    { WaitFeatures f; f.parked = true;             assert(classify_wait(f) == WaitCode::PARKED); }
    { WaitFeatures f; f.self_delayed = true;       assert(classify_wait(f) == WaitCode::DLY_SELF); }
    { WaitFeatures f; f.exec_stopped = true;       assert(classify_wait(f) == WaitCode::EXEC_STOP); }
    { WaitFeatures f; f.head_on_loser = true;      assert(classify_wait(f) == WaitCode::HEADON); }
    { WaitFeatures f; f.blocked_by_delayed = true; assert(classify_wait(f) == WaitCode::DLY_AMP); }
    { WaitFeatures f; f.in_queue = true;           assert(classify_wait(f) == WaitCode::QUEUE); }
    { WaitFeatures f; f.rotating = true;           assert(classify_wait(f) == WaitCode::ROT); }
    { WaitFeatures f; f.detour = true;             assert(classify_wait(f) == WaitCode::DEADHEAD); }
    { WaitFeatures f; f.planned_wait = true;       assert(classify_wait(f) == WaitCode::WAIT_PLAN); }
    { WaitFeatures f; f.progressed = true;         assert(classify_wait(f) == WaitCode::FORWARD); }
    { WaitFeatures f;                              assert(classify_wait(f) == WaitCode::FORWARD); }

    // exclusivity: the higher-priority flag wins deterministically.
    { WaitFeatures f; f.no_task = true; f.in_queue = true;       assert(classify_wait(f) == WaitCode::IDLE); }
    { WaitFeatures f; f.parked = true; f.no_task = true;         assert(classify_wait(f) == WaitCode::PARKED); }
    { WaitFeatures f; f.self_delayed = true; f.detour = true;    assert(classify_wait(f) == WaitCode::DLY_SELF); }
    { WaitFeatures f; f.head_on_loser = true; f.in_queue = true; assert(classify_wait(f) == WaitCode::HEADON); }
    // R1: a planned hold must be WAIT_PLAN, never FORWARD; and it loses to a
    // more specific loss (rotating in place, or a wrong-way move).
    { WaitFeatures f; f.planned_wait = true; f.progressed = false; assert(classify_wait(f) == WaitCode::WAIT_PLAN); }
    { WaitFeatures f; f.planned_wait = true; f.rotating = true;    assert(classify_wait(f) == WaitCode::ROT); }
    { WaitFeatures f; f.planned_wait = true; f.detour = true;      assert(classify_wait(f) == WaitCode::DEADHEAD); }

    assert(std::string(wait_code_name(WaitCode::DLY_SELF)) == "DLY-SELF");
    assert(std::string(wait_code_name(WaitCode::DLY_AMP)) == "DLY-AMP");
    assert(std::string(wait_code_name(WaitCode::HEADON)) == "HEADON");
    assert(std::string(wait_code_name(WaitCode::DEADHEAD)) == "DEADHEAD");
    assert(std::string(wait_code_name(WaitCode::WAIT_PLAN)) == "WAIT-PLAN");
    assert(std::string(wait_code_name(WaitCode::FORWARD)) == "FORWARD");
    assert(std::string(wait_code_name(WaitCode::PARKED)) == "PARKED");
}

// t4: blocker chain reaches the root; a 1x4-corridor head-on is a detected cycle.
static void test_blocker_chain() {
    // blocker_of[a] = the agent blocking a this tick, or -1 if a is free.
    // agent0 free; 1 blocked-by 2 blocked-by 3 (free).
    std::vector<int> chain = {-1, 2, 3, -1};
    BlockerRoot r = resolve_blocker_root(chain, 1);
    assert(r.root == 3);
    assert(!r.is_cycle);
    assert(r.depth == 2);

    BlockerRoot r0 = resolve_blocker_root(chain, 0);  // not blocked -> itself
    assert(r0.root == 0);
    assert(!r0.is_cycle);
    assert(r0.depth == 0);

    // 1x4 corridor head-on: A(0) and B(1) block each other -> cycle detected.
    std::vector<int> headon = {1, 0};
    BlockerRoot h = resolve_blocker_root(headon, 0);
    assert(h.is_cycle);
}

// t5: JSONL schema — a single object line with the required top-level keys.
static void test_jsonl_schema() {
    std::ostringstream out;
    emit_event(out, /*tick=*/3, /*agent=*/7, "pibt", "successor",
               "\"gp_h\":12,\"rank\":2");
    const std::string s = out.str();
    assert(!s.empty());
    assert(s.front() == '{');
    assert(s.find("\"tick\":3") != std::string::npos);
    assert(s.find("\"agent\":7") != std::string::npos);
    assert(s.find("\"layer\":\"pibt\"") != std::string::npos);
    assert(s.find("\"event\":\"successor\"") != std::string::npos);
    assert(s.find("\"data\":{") != std::string::npos);
    assert(s.find("\"gp_h\":12") != std::string::npos);
    assert(s.find("\"rank\":2") != std::string::npos);
    assert(std::count(s.begin(), s.end(), '\n') == 1);  // exactly one JSONL record
}

// t6: record() sink helper emits exactly for the selected (agent,tick) and is a
// no-op otherwise (the predicate that guards every hot-path call site).
static void test_record_gating() {
    Config c;
    c.active = true;
    c.agents = {5};
    c.tick_start = 0;
    c.tick_end = 100;

    std::ostringstream out;
    assert(record(out, c, 10, 5, "guide", "rebuild", "\"len\":7"));  // selected
    assert(!record(out, c, 10, 6, "guide", "rebuild"));              // wrong agent
    assert(!record(out, c, 200, 5, "guide", "rebuild"));             // out of window

    const std::string s = out.str();
    assert(s.find("\"agent\":5") != std::string::npos);
    assert(s.find("\"agent\":6") == std::string::npos);
    assert(s.find("\"len\":7") != std::string::npos);
    assert(std::count(s.begin(), s.end(), '\n') == 1);  // exactly one emission

    Config off;                          // inactive => record never emits
    std::ostringstream out2;
    assert(!record(out2, off, 10, 5, "guide", "rebuild"));
    assert(out2.str().empty());
}

// t7 (AE-0 R-2 prerequisite, docs/ANNEAL_EXEC_PLAN.md): the [TRACE] exec-layer
// data fragment now carries the agent's current goal cell so a real recorded
// run's window-completions can be reconstructed from the trace alone,
// without a second instrumentation pass. Extracted as a pure function so it
// is unit-testable without a SharedEnvironment fixture.
static void test_exec_layer_data() {
    const std::string d = exec_layer_data(/*x=*/3, /*y=*/4, /*ori=*/1, /*cmd=*/0,
                                          /*indelay=*/0, /*counter=*/2, /*goal=*/57,
                                          /*staged_action=*/2);
    assert(d.find("\"x\":3") != std::string::npos);
    assert(d.find("\"y\":4") != std::string::npos);
    assert(d.find("\"ori\":1") != std::string::npos);
    assert(d.find("\"cmd\":0") != std::string::npos);
    assert(d.find("\"indelay\":0") != std::string::npos);
    assert(d.find("\"counter\":2") != std::string::npos);
    assert(d.find("\"goal\":57") != std::string::npos);
    assert(d.find("\"act\":2") != std::string::npos);
    // no task: goal is -1, not omitted (a fixed schema keeps downstream
    // parsing -- the AE-0 calibration harness -- branch-free).
    const std::string none = exec_layer_data(0, 0, 0, 1, 0, 0, -1);
    assert(none.find("\"goal\":-1") != std::string::npos);
}

// t8: iron guide-value counterfactual.  The probe compares the shipped
// guide-path ordering with a Manhattan fallback ordering on the SAME candidate
// cells.  It must mirror the default PIBT tie chain (lower h, then forward,
// then deterministic tie) so a tie cannot fabricate an argmin change.
static void test_guide_counterfactual() {
    const std::vector<GuideRankCandidate> changed = {
        {10, /*guide_h=*/4, /*fallback_h=*/6, /*forward=*/false, /*tie=*/2},
        {11, /*guide_h=*/5, /*fallback_h=*/4, /*forward=*/true,  /*tie=*/9},
        {12, /*guide_h=*/7, /*fallback_h=*/7, /*forward=*/false, /*tie=*/1},
    };
    const GuideCounterfactual v = compare_guide_fallback(changed);
    assert(v.guide_best_loc == 10);
    assert(v.fallback_best_loc == 11);
    assert(v.argmin_changed);

    const std::vector<GuideRankCandidate> tied = {
        {20, 8, 8, false, 1},
        {21, 8, 8, true,  9},
    };
    const GuideCounterfactual t = compare_guide_fallback(tied);
    assert(t.guide_best_loc == 21);
    assert(t.fallback_best_loc == 21);
    assert(!t.argmin_changed);

    const GuideCounterfactual empty = compare_guide_fallback({});
    assert(empty.guide_best_loc == -1);
    assert(empty.fallback_best_loc == -1);
    assert(!empty.argmin_changed);

    const std::string data = guide_counterfactual_data(
        /*guide_valid=*/true, v);
    assert(data.find("\"guide_valid\":1") != std::string::npos);
    assert(data.find("\"guide_best_loc\":10") != std::string::npos);
    assert(data.find("\"fallback_best_loc\":11") != std::string::npos);
    assert(data.find("\"argmin_changed\":1") != std::string::npos);
}

int main() {
    test_off_identity();
    test_emission_gate();
    test_wait_taxonomy();
    test_blocker_chain();
    test_jsonl_schema();
    test_record_gating();
    test_exec_layer_data();
    test_guide_counterfactual();
    return 0;
}

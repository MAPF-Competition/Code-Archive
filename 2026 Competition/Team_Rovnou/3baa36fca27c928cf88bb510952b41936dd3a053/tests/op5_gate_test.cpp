// F0 unit tests for the OP5 five-step-generation instruments.
//
// Covers THREE header-only, framework-free units (docs/FIVE_STEP_GENERATION_PLAN.md
// §7 F0):
//   * op5_gate.h      -- the LORR_OP5 three-state gate (the local_phi.h idiom).
//   * op5_telemetry.h -- the [OP5] funnel line + engagement predicate.
//   * op5_contract.h  -- the three imported atlas invariants as test scaffolds
//                        (complete-or-refuse, the >=5-slot assert, OFF identity).
//
// TDD (docs/FIVE_STEP_GENERATION_PLAN.md §7): RED first, then GREEN. Determinism:
// pure integer/string logic; acc_pct/engaged are DIAGNOSTIC predicates, never
// ordering keys, so their double math violates no ordering-determinism rule.
//
// Build (header-only; login shell is fish, so bash -c the whole thing):
//   g++ -std=c++17 -O2 -I. -Isrc/dp_fork tests/op5_gate_test.cpp \
//       -o build/scratch_op5_gate && ./build/scratch_op5_gate
//
// The cached env gate reads LORR_OP5 ONCE per process, so the four-point / on
// arms are selected by argv[1] (one arm per process), exactly the
// parallel_guide_gate_test idiom:
//   unset | off | zero | garbage -> OFF ; on | one -> ON
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "../src/dp_fork/op5_contract.h"
#include "../src/dp_fork/op5_gate.h"
#include "../src/dp_fork/op5_telemetry.h"

using namespace DPFork;

namespace {

int tests_run = 0;
int tests_passed = 0;

#define CHECK(cond)                                                          \
    do {                                                                     \
        ++tests_run;                                                         \
        if (cond) {                                                          \
            ++tests_passed;                                                  \
        } else {                                                             \
            std::fprintf(stderr, "FAIL %s:%d  %s\n", __FILE__, __LINE__,     \
                         #cond);                                             \
        }                                                                    \
    } while (0)

// ---------------------------------------------------------------------------
// Gate: the four-point tri-state parse is a PURE, uncached function so every
// arm can be checked in one process without touching the cached env read.
// ---------------------------------------------------------------------------
void t_parse_tristate() {
    CHECK(Op5::parse_tristate(nullptr) == 0);   // unset
    CHECK(Op5::parse_tristate("") == 0);         // empty -> unset
    CHECK(Op5::parse_tristate("off") == -1);     // explicit off
    CHECK(Op5::parse_tristate("0") == -1);       // explicit off
    CHECK(Op5::parse_tristate("on") == 1);       // explicit on
    CHECK(Op5::parse_tristate("1") == 1);        // explicit on
    CHECK(Op5::parse_tristate("banana") == 0);   // garbage -> default (off)
    CHECK(Op5::parse_tristate("2") == 0);        // garbage -> default (off)
}

// ---------------------------------------------------------------------------
// Gate: env override beats the per-map default both ways; unset falls through
// to the map default. Map default ships 0 (OFF everywhere) at F0.
// ---------------------------------------------------------------------------
void t_resolve_fourpoint() {
    CHECK(Op5::resolve(0, 0) == false);    // unset, default off -> off
    CHECK(Op5::resolve(-1, 0) == false);   // off/0/garbage -> off
    CHECK(Op5::resolve(1, 0) == true);     // on/1 -> on
    CHECK(Op5::resolve(-1, 1) == false);   // env off OVERRIDES map-on
    CHECK(Op5::resolve(1, 0) == true);     // env on OVERRIDES map-off
    CHECK(Op5::resolve(0, 1) == true);     // unset falls to map default on
    CHECK(Op5::map_default() == 0);        // F0 ships OFF everywhere
}

// ---------------------------------------------------------------------------
// Telemetry: acc_pct = 100 * accepted / CONSIDERED (won / tried; a PERCENT; L7's
// single-digit bar reads this field directly -- old engine 5.9-7.8% of tried).
// The denominator is ops_considered, NOT ops_generated (the full pool offered):
// generated ~= 128/robot would peg a healthy fleet near 0.8% and kill falsely.
// considered==0 -> 0.
// ---------------------------------------------------------------------------
void t_funnel_acc_pct() {
    Op5::Op5Funnel f;
    f.ops_considered = 100;
    f.ops_accepted = 6;
    CHECK(f.acc_pct() > 5.999 && f.acc_pct() < 6.001);  // 6.00% (single digit)

    f.ops_considered = 200;
    f.ops_accepted = 25;
    CHECK(f.acc_pct() > 12.499 && f.acc_pct() < 12.501);  // 12.50% (funnel opened)

    Op5::Op5Funnel z;  // nothing considered
    CHECK(z.acc_pct() == 0.0);
}

// ---------------------------------------------------------------------------
// Telemetry: engaged() (executor-reach, §8) = committed_from_5slot/committed
// >= 0.95 AND motions_staged > 0. Planner-side counts alone never engage.
// ---------------------------------------------------------------------------
void t_engaged() {
    Op5::Op5Funnel f;
    f.actions_committed = 100;
    f.committed_from_5slot = 100;
    f.motions_staged = 50;
    CHECK(f.engaged() == true);  // full mandate + real motion

    f.committed_from_5slot = 96;  // 0.96 >= 0.95
    f.motions_staged = 1;
    CHECK(f.engaged() == true);

    f.committed_from_5slot = 94;  // 0.94 < 0.95 -> below the mandate bar
    CHECK(f.engaged() == false);

    f.committed_from_5slot = 100;
    f.motions_staged = 0;  // nothing reached the executor's wire
    CHECK(f.engaged() == false);

    Op5::Op5Funnel none;  // no committed actions at all
    none.motions_staged = 10;
    CHECK(none.engaged() == false);
}

// ---------------------------------------------------------------------------
// Telemetry: the exact [OP5] one-line format + tokens.
// ---------------------------------------------------------------------------
void t_format_line() {
    Op5::Op5Funnel f;
    f.ops_generated = 100;
    f.ops_valid = 80;
    f.ops_considered = 80;
    f.ops_accepted = 6;  // acc_pct = accepted/considered = 6/80 = 7.50%
    f.actions_committed = 4;
    f.committed_from_5slot = 4;
    f.motions_staged = 3;
    f.outcome = Op5::Outcome::GreedyComplete;

    const std::string line = Op5::format_line(f);
    CHECK(line.rfind("[OP5] owner=planner op5=on ", 0) == 0);
    CHECK(line.find("generated=100") != std::string::npos);
    CHECK(line.find("valid=80") != std::string::npos);
    CHECK(line.find("considered=80") != std::string::npos);
    CHECK(line.find("accepted=6") != std::string::npos);
    CHECK(line.find("committed=4") != std::string::npos);
    CHECK(line.find("committed_from_5slot=4") != std::string::npos);
    CHECK(line.find("staged=3") != std::string::npos);
    CHECK(line.find("outcome=greedy_complete") != std::string::npos);
    CHECK(line.find("acc_pct=7.50") != std::string::npos);

    f.outcome = Op5::Outcome::AllWRefuse;
    CHECK(Op5::format_line(f).find("outcome=all_w_refuse") != std::string::npos);
}

// ---------------------------------------------------------------------------
// Contract (a): complete-or-refuse (§1, L12). Full-fleet OK; all-W refuse OK;
// partial fleet REJECTED; an AllWRefuse tagged output that hides a motion
// REJECTED.
// ---------------------------------------------------------------------------
void t_contract_complete_or_refuse() {
    Op5::FleetResult greedy;
    greedy.per_robot = {{'F', 'W', 'W', 'W'}, {'R', 'F', 'W', 'W'}, {'W', 'W', 'W', 'W'}};
    greedy.outcome = Op5::Outcome::GreedyComplete;
    CHECK(Op5::is_complete_or_refuse(greedy, 3) == true);
    CHECK(Op5::is_complete_or_refuse(greedy, 4) == false);  // partial vs fleet=4

    Op5::FleetResult refuse;
    refuse.per_robot = {{'W', 'W', 'W', 'W'}, {'W', 'W', 'W', 'W'}};
    refuse.outcome = Op5::Outcome::AllWRefuse;
    CHECK(Op5::is_complete_or_refuse(refuse, 2) == true);  // documented all-W

    Op5::FleetResult liar;  // tagged refuse but a robot actually moves
    liar.per_robot = {{'W', 'W', 'W', 'W'}, {'F', 'W', 'W', 'W'}};
    liar.outcome = Op5::Outcome::AllWRefuse;
    CHECK(Op5::is_complete_or_refuse(liar, 2) == false);  // a refuse must be all-W

    Op5::FleetResult partial;  // fewer entries than the fleet -> never allowed
    partial.per_robot = {{'F', 'W', 'W', 'W'}};
    partial.outcome = Op5::Outcome::GreedyComplete;
    CHECK(Op5::is_complete_or_refuse(partial, 3) == false);
}

// ---------------------------------------------------------------------------
// Contract (b): the >=5 evaluation assert (§1). Every committed action's source
// op must have been evaluated over >= 5 slots.
// ---------------------------------------------------------------------------
void t_contract_five_slot() {
    CHECK(Op5::committed_actions_five_slot_backed({5, 5, 5, 5}) == true);
    CHECK(Op5::committed_actions_five_slot_backed({5, 6, 7}) == true);  // >=5 fine
    CHECK(Op5::committed_actions_five_slot_backed({5, 4, 5}) == false);  // a 4-slot
    CHECK(Op5::committed_actions_five_slot_backed({3, 3}) == false);
    CHECK(Op5::committed_actions_five_slot_backed({}) == true);  // vacuous
}

// ---------------------------------------------------------------------------
// Contract (c): OFF-path identity (L12, the swap contract). When OP5 is OFF the
// engine output must byte-equal the incumbent output.
// ---------------------------------------------------------------------------
void t_contract_off_identity() {
    const std::vector<std::vector<char>> incumbent = {{'F', 'W'}, {'R', 'W'}};
    std::vector<std::vector<char>> off = incumbent;  // OFF path copies incumbent
    CHECK(Op5::off_path_identical(off, incumbent) == true);
    off[1][0] = 'C';  // any divergence -> not byte-identical
    CHECK(Op5::off_path_identical(off, incumbent) == false);
}

// ---------------------------------------------------------------------------
// Emit-guard: emit() writes exactly one [OP5] line ONLY when enabled(). Checked
// per arm via a tmpfile round-trip.
// ---------------------------------------------------------------------------
std::string emit_to_tmp(const Op5::Op5Funnel& f) {
    std::FILE* tmp = std::tmpfile();
    Op5::emit(f, tmp);
    std::rewind(tmp);
    std::string out;
    char buf[512];
    std::size_t n;
    while ((n = std::fread(buf, 1, sizeof(buf), tmp)) > 0) out.append(buf, n);
    std::fclose(tmp);
    return out;
}

}  // namespace

int main(int argc, char** argv) {
    // ---- pure logic: no env, no cached gate reads ----
    t_parse_tristate();
    t_resolve_fourpoint();
    t_funnel_acc_pct();
    t_engaged();
    t_format_line();
    t_contract_complete_or_refuse();
    t_contract_five_slot();
    t_contract_off_identity();

    // ---- env-wiring arm: the cached gate is first read HERE (once) ----
    const char* arm = argc >= 2 ? argv[1] : "unset";
    Op5::Op5Funnel f;  // a trivially engaged funnel for the emit-guard
    f.ops_generated = 1;
    f.ops_accepted = 1;
    f.actions_committed = 1;
    f.committed_from_5slot = 1;
    f.motions_staged = 1;
    f.outcome = Op5::Outcome::GreedyComplete;

    if (std::strcmp(arm, "unset") == 0) {
        unsetenv("LORR_OP5");
        CHECK(Op5::enabled() == false);
        CHECK(std::strcmp(Op5::banner_token(), "op5=off") == 0);
        CHECK(emit_to_tmp(f).empty());  // OFF: no line
    } else if (std::strcmp(arm, "off") == 0) {
        setenv("LORR_OP5", "off", 1);
        CHECK(Op5::enabled() == false);
        CHECK(std::strcmp(Op5::banner_token(), "op5=off") == 0);
        CHECK(emit_to_tmp(f).empty());
    } else if (std::strcmp(arm, "zero") == 0) {
        setenv("LORR_OP5", "0", 1);
        CHECK(Op5::enabled() == false);
        CHECK(std::strcmp(Op5::banner_token(), "op5=off") == 0);
    } else if (std::strcmp(arm, "garbage") == 0) {
        setenv("LORR_OP5", "banana", 1);
        CHECK(Op5::enabled() == false);  // garbage -> map default (off)
        CHECK(std::strcmp(Op5::banner_token(), "op5=off") == 0);
    } else if (std::strcmp(arm, "on") == 0) {
        setenv("LORR_OP5", "on", 1);
        CHECK(Op5::enabled() == true);
        CHECK(std::strcmp(Op5::banner_token(), "op5=on") == 0);
        const std::string line = emit_to_tmp(f);
        CHECK(line.rfind("[OP5] owner=planner op5=on ", 0) == 0);  // ON: one line
    } else if (std::strcmp(arm, "one") == 0) {
        setenv("LORR_OP5", "1", 1);
        CHECK(Op5::enabled() == true);
        CHECK(std::strcmp(Op5::banner_token(), "op5=on") == 0);
    } else {
        std::fprintf(stderr, "unknown op5_gate_test arm: %s\n", arm);
        return 2;
    }

    std::printf("op5_gate_test[%s]: %d/%d checks passed\n", arm, tests_passed,
                tests_run);
    return tests_passed == tests_run ? 0 : 1;
}

// Unit test for the OP1 definitive discriminator (src/dp_fork/op_gen_var.h).
//
// The tickdump funnel proved EPIBT's op acceptance is distance-only
// (turn_pen=flow_pen=0 on accepted ops) yet the candidate pool is differentiated
// (acc% 6-8%). The open question the funnel CANNOT answer: among the ops that
// tie on distance (h_key), is there a lower-ROTATION alternative the distance-
// only objective throws away? If yes -> headroom for a tie-level rotation-aware
// objective (H-B survives, OP2/OP3 go). If no -> distance-tied ops are rotation-
// identical -> feasibility-bound -> bank. observe() computes exactly that per
// adoption; op_gen_var.h accumulates it into [OPGENVAR].
//
// Framework-free: `g++ -std=c++17 -O2 tests/op_gen_var_test.cpp`.
#include <cassert>
#include <iostream>
#include <sstream>
#include <vector>

#include "../src/dp_fork/op_gen_var.h"

using namespace DPFork;
using OpGenVar::Cand;

namespace {
int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; \
    std::cerr << "FAIL " << __LINE__ << ": " #c "\n"; } } while (0)

void t_headroom_present() {
    // Two ops tie on distance (h_key=100); the adopted one rotates twice, but a
    // distance-tied alternative rotates zero -> rotation headroom of 2.
    const std::vector<Cand> cands = {{100, 2}, {100, 0}, {105, 0}};
    const OpGenVar::Obs o = OpGenVar::observe(/*adopted_hkey=*/100,
                                              /*adopted_rot=*/2, cands);
    CHECK(o.tied2 == true);          // >=2 distance-tied candidates
    CHECK(o.rot_headroom == true);   // a tied op rotates less
    CHECK(o.rot_saved == 2);         // 2 - 0
}

void t_no_headroom_adopted_is_min() {
    // Same tie band, but the adopted op is already the min-rotation one.
    const std::vector<Cand> cands = {{100, 0}, {100, 2}, {105, 0}};
    const OpGenVar::Obs o = OpGenVar::observe(100, 0, cands);
    CHECK(o.tied2 == true);
    CHECK(o.rot_headroom == false);
    CHECK(o.rot_saved == 0);
}

void t_no_tie() {
    // Only one candidate at the adopted distance -> no tie, no headroom.
    const std::vector<Cand> cands = {{100, 1}, {105, 0}, {110, 0}};
    const OpGenVar::Obs o = OpGenVar::observe(100, 1, cands);
    CHECK(o.tied2 == false);
    CHECK(o.rot_headroom == false);
    CHECK(o.rot_saved == 0);
}

void t_accumulate_and_emit() {
    OpGenVar::reset();
    OpGenVar::record(OpGenVar::observe(100, 2, {{100, 2}, {100, 0}}));  // headroom 2
    OpGenVar::record(OpGenVar::observe(50, 0, {{50, 0}, {50, 1}}));     // no headroom
    OpGenVar::record(OpGenVar::observe(30, 1, {{30, 1}}));              // no tie
    const OpGenVar::Accum& a = OpGenVar::accum();
    CHECK(a.sel == 3);
    CHECK(a.tied2 == 2);
    CHECK(a.rot_headroom == 1);
    CHECK(a.rot_saved == 2);

    std::ostringstream os;
    OpGenVar::emit(os, /*tick=*/7);
    const std::string s = os.str();
    CHECK(s.find("[OPGENVAR]") == 0);
    CHECK(s.find("sel=3") != std::string::npos);
    CHECK(s.find("rot_headroom=1") != std::string::npos);
    CHECK(s.find("rot_saved=2") != std::string::npos);
}

void t_empty() {
    const OpGenVar::Obs o = OpGenVar::observe(100, 0, {});
    CHECK(o.tied2 == false && o.rot_headroom == false && o.rot_saved == 0);
}
}  // namespace

int main() {
    t_headroom_present();
    t_no_headroom_adopted_is_min();
    t_no_tie();
    t_accumulate_and_emit();
    t_empty();
    if (fails) { std::cerr << "op_gen_var_test: " << fails << " FAILED\n"; return 1; }
    std::cout << "op_gen_var_test: all checks passed\n";
    return 0;
}

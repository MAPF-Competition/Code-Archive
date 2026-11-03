// Unit test for the OP1 real-run producer form computations
// (src/dp_fork/op_gen_dump.h). docs/OP_TRACK_PLAN.md OP1 / OP0 finding:
// H-B (objective myopia) is the prime suspect. LORR_OPGEN_DUMP emits, per
// racing candidate, several objective forms + a 2-window realized-throughput
// proxy so scripts/opgen_corr.py can measure (non-circularly, on real dense
// proxies) whether the current acceptance objective ranks candidates the way
// 2-window throughput does. This pins the pure form arithmetic.
//
// Framework-free: `g++ -std=c++17 -O2 tests/op_gen_dump_test.cpp`.
#include <cassert>
#include <iostream>
#include <sstream>
#include <vector>

#include "../src/dp_fork/op_gen_dump.h"

using namespace DPFork;

namespace {
int fails = 0;
#define CHECK(c) do { if (!(c)) { ++fails; \
    std::cerr << "FAIL " << __LINE__ << ": " #c "\n"; } } while (0)

void t_compute() {
    // 3 agents. h_start=[5,3,4], h_end=[0,3,2], reached=[1,0,0], window=4.
    const std::vector<int> h0 = {5, 3, 4};
    const std::vector<int> h1 = {0, 3, 2};
    const std::vector<unsigned char> reached = {1, 0, 0};
    const OpGenDump::Forms f = OpGenDump::compute(h0, h1, reached, /*window=*/4);

    // dist = 5 + 0 + 2 = 7
    CHECK(f.dist == 7);
    // block = dist + kGoalBonus * 1 reached = 7 + 1000
    CHECK(f.block == 1007);
    CHECK(f.tput2 == f.tput);
    // o6 = power-weighted progress; power by descending h_start:
    //   agent0(h5)->power3, agent2(h4)->power2, agent1(h3)->power1
    //   = 3*(5-0) + 1*(3-3) + 2*(4-2) = 15 + 0 + 4 = 19
    CHECK(f.o6 == 19);
    // realized_2w = reached(1) + completable-next-window(agent1 h1=3<=4,
    //   agent2 h1=2<=4) = 1 + 2 = 3
    CHECK(f.realized_2w == 3);
}

void t_all_reached() {
    const std::vector<int> h0 = {2, 2};
    const std::vector<int> h1 = {0, 0};
    const std::vector<unsigned char> reached = {1, 1};
    const OpGenDump::Forms f = OpGenDump::compute(h0, h1, reached, 4);
    CHECK(f.dist == 4);
    CHECK(f.block == 4 + 2 * OpGenDump::kGoalBonus);
    CHECK(f.tput == f.tput2);
    CHECK(f.realized_2w == 2);  // both reached, none double-counted
}

void t_none_completable() {
    // No agent reaches or is completable within the window.
    const std::vector<int> h0 = {9, 9};
    const std::vector<int> h1 = {8, 8};
    const std::vector<unsigned char> reached = {0, 0};
    const OpGenDump::Forms f = OpGenDump::compute(h0, h1, reached, 4);
    CHECK(f.realized_2w == 0);
    CHECK(f.block == 2);  // dist only, no goal bonus
}

void t_tput2_counts_pushed_out_goal() {
    const std::vector<int> h0 = {5};
    const std::vector<int> h1 = {2};
    const std::vector<unsigned char> reached = {1};
    const OpGenDump::Forms f = OpGenDump::compute(h0, h1, reached, 4);
    CHECK(f.tput2 > f.tput);
    CHECK(f.realized_2w == 1);
}

void t_emit_format() {
    OpGenDump::Forms f;
    f.block = 1007;
    f.tput = 2007;
    f.tput2 = 3007;
    f.o6 = 19;
    f.dist = 7;
    f.realized_2w = 3;
    std::ostringstream os;
    OpGenDump::emit(os, /*ep=*/12, /*cand=*/5, f);
    const std::string s = os.str();
    // Must be a single [OPGEN] row parseable by opgen_corr.py.
    CHECK(s.find("[OPGEN] ") == 0);
    CHECK(s.find("ep=12") != std::string::npos);
    CHECK(s.find("cand=5") != std::string::npos);
    CHECK(s.find("block=1007") != std::string::npos);
    CHECK(s.find("o6=19") != std::string::npos);
    CHECK(s.find("dist=7") != std::string::npos);
    CHECK(s.find("realized=3") != std::string::npos);
    CHECK(s.find('\n') != std::string::npos);
}

void t_emit_score_format() {
    OpGenDump::Forms f;
    f.block = 1007;
    f.tput = 2007;
    f.tput2 = 3007;
    f.o6 = 19;
    f.dist = 7;
    f.realized_2w = 3;
    std::ostringstream os;
    OpGenDump::emit_score(os, /*ep=*/12, /*cand=*/5, f);
    const std::string s = os.str();
    CHECK(s.find("[OPGEN_SCORE] ") == 0);
    CHECK(s.find("block=1007") != std::string::npos);
    CHECK(s.find("tput=2007") != std::string::npos);
    CHECK(s.find("tput2=3007") != std::string::npos);
    CHECK(s.find("realized=3") != std::string::npos);
}

void t_empty() {
    const OpGenDump::Forms f = OpGenDump::compute({}, {}, {}, 4);
    CHECK(f.block == 0 && f.o6 == 0 && f.dist == 0 && f.realized_2w == 0);
}
}  // namespace

int main() {
    t_compute();
    t_all_reached();
    t_none_completable();
    t_tput2_counts_pushed_out_goal();
    t_emit_format();
    t_emit_score_format();
    t_empty();
    if (fails) {
        std::cerr << "op_gen_dump_test: " << fails << " FAILED\n";
        return 1;
    }
    std::cout << "op_gen_dump_test: all checks passed\n";
    return 0;
}

// Unit test for DPFork::Meter::apply_metering — the PURE executor seam that
// downgrades granted forward GOs into a closed region to STOP via the stateful
// RampMeter. Keeping the seam pure (int command codes, injected positions, no
// SharedEnv) lets the executor change stay a one-line call and makes the safety
// contracts unit-testable standalone:
//   C2 STOP-only : an entry is only ever GO(kGo)->STOP(kStop); a STOP is NEVER
//                  promoted to GO, and a non-GO command is never touched.
//   C8/C9        : an agent whose next move is not a boundary forward entry
//                  (next_fw < 0: rotation / wait / mid-action / no plan) is
//                  never metered.
//   identity     : when no region is closed, the command vector is unchanged
//                  (the basis of the executor's OFF=byte-identical guarantee).
//
// t-wada TDD: written FIRST — apply_metering does not exist yet, so this must
// FAIL TO COMPILE (RED) before the GREEN implementation.
//   g++ -std=c++17 -O2 tests/meter_apply_test.cpp -o /tmp/meter_apply_test
//
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "../src/dp_fork/meter.h"

using namespace DPFork::Meter;

static int g_checks = 0;
#define CHECK(cond, msg)                                                        \
    do {                                                                        \
        ++g_checks;                                                             \
        if (!(cond)) {                                                          \
            std::fprintf(stderr, "FAIL: %s (line %d)\n", (msg), __LINE__);      \
            std::abort();                                                       \
        }                                                                       \
    } while (0)

static int rc(int r, int c, int cols) { return r * cols + c; }

static const int kRows = 8, kCols = 8, kBlock = 4;
static const int kR0 = rc(0, 0, kCols);       // region 0 (source)
static const int kIntoR3 = rc(4, 4, kCols);   // region 3 (jammed)
static const int kIntoR1 = rc(0, 4, kCols);   // region 1 (open)

static RampMeter make_meter(int max_hold, int release) {
    RampMeter m;
    m.begin(4, 8,
            compute_region_capacity(std::vector<int>(64, 0), kRows, kCols, kBlock),
            /*hi=*/0.5, /*lo=*/0.25, max_hold, release);
    return m;
}

// Core seam behaviour: into a closed region, the first waiter is admitted
// (token) and the rest held; open-region / non-GO / non-boundary are untouched.
static void test_apply_seam() {
    RampMeter m = make_meter(/*max_hold=*/100, /*release=*/1000);
    std::vector<int> occ(4, 0);
    occ[3] = 16;  // region 3 jammed
    m.update_states(occ);

    // a0,a1 -> closed r3 ; a2 -> open r1 ; a3 STOP into r3 ; a4 GO non-boundary.
    std::vector<int> cmd = {kGo, kGo, kGo, kStop, kGo};
    std::vector<int> loc = {kR0, kR0, kR0, kR0, kR0};
    std::vector<int> next_fw = {kIntoR3, kIntoR3, kIntoR1, kIntoR3, -1};

    const int holds =
        apply_metering(cmd, loc, next_fw, occ, m, /*t=*/0, kRows, kCols, kBlock);

    CHECK(cmd[0] == kGo, "a0 admitted (token) stays GO");
    CHECK(cmd[1] == kStop, "a1 held -> STOP");
    CHECK(cmd[2] == kGo, "a2 into open region stays GO");
    CHECK(cmd[3] == kStop, "a3 was STOP -> untouched (C2: no GO promotion)");
    CHECK(cmd[4] == kGo, "a4 non-boundary (next_fw<0) untouched (C8/C9)");
    CHECK(holds == 1, "exactly one hold applied");
}

// C2: the seam NEVER promotes a STOP to GO, for any input.
static void test_never_promotes_stop() {
    RampMeter m = make_meter(1, 1);
    std::vector<int> occ(4, 0);
    occ[3] = 16;
    m.update_states(occ);
    std::vector<int> cmd = {kStop, kStop, kStop};
    std::vector<int> before = cmd;
    std::vector<int> loc = {kR0, kR0, kR0};
    std::vector<int> next_fw = {kIntoR3, kIntoR3, kIntoR3};
    apply_metering(cmd, loc, next_fw, occ, m, 0, kRows, kCols, kBlock);
    CHECK(cmd == before, "C2: STOP commands are never promoted to GO");
}

// identity: with no closed region, the command vector is returned unchanged
// (the executor's OFF=byte-identical guarantee in the engaged-but-uncongested
// case; the true OFF path is the Meter::enabled() gate around the call).
static void test_identity_when_open() {
    RampMeter m = make_meter(3, 2);
    std::vector<int> occ(4, 0);  // nothing jammed -> no region closes
    m.update_states(occ);
    std::vector<int> cmd = {kGo, kGo, kGo, kGo};
    std::vector<int> before = cmd;
    std::vector<int> loc = {kR0, kR0, kR0, kR0};
    std::vector<int> next_fw = {kIntoR3, kIntoR1, kIntoR3, kIntoR1};
    const int holds =
        apply_metering(cmd, loc, next_fw, occ, m, 0, kRows, kCols, kBlock);
    CHECK(cmd == before && holds == 0,
          "no closed region -> command vector unchanged, zero holds");
}

int main() {
    test_apply_seam();
    test_never_promotes_stop();
    test_identity_when_open();
    std::printf("meter_apply: OK (%d checks)\n", g_checks);
    return 0;
}

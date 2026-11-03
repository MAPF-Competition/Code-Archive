// RED -- A COUNT CANNOT BE RECOVERED FROM A ROUNDED SHARE, AND [ATLAS:FLEET] ONLY PRINTS SHARES.
// Framework-FREE: stdlib + atlas headers only.
//
// L0b-3b changed the bool the fleet gate is built from -- `moving = committed || (go && !queue_empty)`
// became `commanded_motion = GO && motion_front` -- so every past GATE_starved and GATE_no_progress
// value is superseded. Condition 2 of the owner's five requires that change to be VISIBLE.
//
// It was not. The line prints `moving=%.3f`, and I read "= 81382 ticks" back out of it by
// multiplying the rounded share by errand_ticks -- which is the divide-two-averages error RULES.md
// section 13 forbids, committed by the person who had spent the day pointing it out. The counts on
// maze differ by ~30 in 107,934: three decimals cannot see that, and neither could I.
//
// So the line carries the integers, exactly as the M0 line now does, and the shares stay so no
// existing parser breaks. And the counts must CLOSE: a robot-tick is delayed, or idle, or it has an
// errand -- and an errand-tick is moving, starved, blocked by the certificate, or blocked by the
// order (disjoint: tick() is an if/else-if chain). A ledger whose parts do not sum to its whole is
// not a ledger.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "exec/fleet_utilization.h"
#include "telemetry/fleet_line.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

using atlas::FleetGateBars;
using atlas::FleetUtilization;

long long field(const std::string& s, const char* key) {
    const std::string k = std::string(" ") + key + "=";
    const std::size_t at = s.find(k);
    if (at == std::string::npos) return -1;
    return std::strtoll(s.c_str() + at + k.size(), nullptr, 10);
}

bool has(const std::string& s, const std::string& what) {
    return s.find(what) != std::string::npos;
}

// Four robots, one tick each, one per outcome, plus a delayed one and an idle one.
FleetUtilization populated() {
    FleetUtilization f(6);
    std::vector<char> errands(6, 1);
    errands[5] = 0;                       // robot 5 has no errand: the SCHEDULER's account
    f.set_errands(errands);

    f.tick(0, /*queue_empty=*/false, /*commanded=*/true, /*delayed=*/false);   // moving
    f.tick(1, /*queue_empty=*/true, /*commanded=*/false, /*delayed=*/false);   // starved
    f.tick(2, false, false, false, /*stopped_by_order=*/true);                 // blocked by ORDER
    f.tick(3, false, false, false, /*stopped_by_order=*/false);                // blocked by CERT
    f.tick(4, false, false, /*delayed=*/true);                                 // delayed
    f.tick(5, true, false, false);                                             // idle
    return f;
}

std::string render(const FleetUtilization& f, const FleetGateBars& bars) {
    char buf[1024];
    const int written = atlas::format_fleet_line(buf, sizeof(buf), f, bars);
    check(written > 0, "the line must fit its buffer and report how much it wrote");
    check(written == static_cast<int>(std::strlen(buf)), "the return is the length it wrote");
    return std::string(buf);
}

void test_the_line_carries_the_integers_not_only_the_shares() {
    const FleetUtilization f = populated();
    const FleetGateBars bars;
    const std::string s = render(f, bars);

    check(field(s, "moving_n") == 1, "moving_n");
    check(field(s, "starved_n") == 1, "starved_n");
    check(field(s, "blocked_order_n") == 1, "blocked_order_n");
    check(field(s, "blocked_cert_n") == 1,
          "blocked_cert_n is the CERTIFICATE's alone. FleetUtilization::tick is an if/else-if chain, "
          "so the order's ticks and the certificate's are DISJOINT -- and they are different defects "
          "with different owners. This test caught me asserting they were one bucket");
    check(field(s, "errand_n") == 4, "errand_n");
    check(field(s, "delayed_n") == 1, "delayed_n");
    check(field(s, "idle_n") == 1, "idle_n");
}

void test_the_fleet_ledger_closes() {
    const FleetUtilization f = populated();
    const std::string s = render(f, FleetGateBars{});

    const long long errand = field(s, "errand_n");
    check(field(s, "moving_n") + field(s, "starved_n") + field(s, "blocked_cert_n") +
              field(s, "blocked_order_n") == errand,
          "AN ERRAND-TICK IS MOVING, STARVED, BLOCKED BY THE CERTIFICATE, OR BLOCKED BY THE ORDER. "
          "If those four do not sum to errand_n, the shares built on them describe nothing");
    check(errand + field(s, "delayed_n") + field(s, "idle_n") == 6,
          "and every robot-tick is an errand-tick, a delay, or an idle -- 6 robots, one tick");
}

void test_the_shares_are_unchanged_so_no_existing_parser_breaks() {
    const FleetUtilization f = populated();
    const std::string s = render(f, FleetGateBars{});

    // The tag is unchanged (every evidence grep is `[ATLAS:FLEET]`) and every k=v field is
    // unchanged. What is new is `owner=main`, and it is new because it is now TRUE: the planner
    // used to write no_progress_share_max_ onto this line from its own thread.
    check(s.rfind("[ATLAS:FLEET] owner=main errand_ticks=", 0) == 0,
          "the line names its owner, then starts the way every committed evidence row expects");
    char want[64];
    std::snprintf(want, sizeof(want), " moving=%.3f", f.moving_share());
    check(has(s, want), "and the %.3f shares still print, byte for byte");
    check(has(s, "GATE_starved(<=0.25)="), "and the gates keep their names and their bars");
    check(has(s, "GATE_no_progress(<=0.10)="), "both of them");
}

void test_the_gate_verdicts_still_print() {
    FleetUtilization f(1);
    f.set_errands(std::vector<char>(1, 1));
    for (int i = 0; i < 10; ++i) f.tick(0, /*queue_empty=*/true, false, false);  // all starved
    const std::string s = render(f, FleetGateBars{});
    check(has(s, "GATE_starved(<=0.25)=FAIL"),
          "a fleet that starved every tick FAILS its bar, and the line says FAIL -- the binary has "
          "been printing that verdict all along and no verifier ever grepped it");
}

}  // namespace

int main() {
    test_the_line_carries_the_integers_not_only_the_shares();
    test_the_fleet_ledger_closes();
    test_the_shares_are_unchanged_so_no_existing_parser_breaks();
    test_the_gate_verdicts_still_print();

    if (failures != 0) {
        std::printf("fleet_line_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("fleet_line_test: OK\n");
    return 0;
}

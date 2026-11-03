// RED -- A1 (part 2). The shadow objective: total opposite-edge overlap of the CURRENT assignment.
// Framework-FREE: stdlib + atlas headers only.
//
// A2 will minimize this over a permutation of unopened tasks. A1 measures it for the assignment the
// scheduler already made, changing no decision, so the plan can see -- before any behaviour code --
// whether there is nonzero predicted opportunity to reduce. Per the shadow gate (plan 17.3): if the
// predicted opportunity is zero on both requested maps, A2 is KILL without implementation.
//
// This is the aggregate over A0's per-pair overlap: one profile per ASSIGNED robot (built by the
// caller via build_route_profile / the route adapter), summed over every unordered reachable pair.
// It closes: every assigned robot's profile is reachable, unreachable, or deadline-cut, and the
// three must account for all of them -- a profile that is none is an accounting hole.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "schedule/congestion_shadow.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

using atlas::AssignmentRouteProfile;
using atlas::build_route_profile;
using atlas::compute_congestion_shadow;
using atlas::CongestionShadow;
using atlas::deadline_cut_profile;
using atlas::ProfileStep;

long long field(const std::string& s, const char* key) {
    const std::string k = std::string(" ") + key + "=";
    const std::size_t at = s.find(k);
    if (at == std::string::npos) return -1;
    return std::strtoll(s.c_str() + at + k.size(), nullptr, 10);
}

ProfileStep mv(int from, int to) { return ProfileStep{true, from, to}; }

// Two robots crossing edge {1,2} in opposite directions, offset so they overlap for exactly 1 tick
// (the A0 fixture): A 0->1->2, B (offset 1) 2->1->0. d=3.
AssignmentRouteProfile head_on_a() {
    return build_route_profile(1, 100, true, /*offset=*/0, 3, {mv(0, 1), mv(1, 2)});
}
AssignmentRouteProfile head_on_b() {
    return build_route_profile(2, 200, true, /*offset=*/1, 3, {mv(2, 1), mv(1, 0)});
}

void test_the_shadow_sums_every_reachable_pair() {
    // Three robots: A and B are the head-on pair (1 tick); C runs elsewhere (edge {5,6}), no overlap.
    const AssignmentRouteProfile c = build_route_profile(3, 300, true, 0, 3, {mv(5, 6)});
    const std::vector<AssignmentRouteProfile> profiles{head_on_a(), head_on_b(), c};
    const CongestionShadow sh = compute_congestion_shadow(profiles);
    check(sh.opposite_overlap_ticks == 1,
          "one tick of head-on overlap between A and B; C shares no edge with either, so the "
          "assignment's total predicted opposite-edge overlap is exactly 1");
    check(sh.assigned == 3 && sh.profiles_built == 3, "three assigned robots, three reachable routes");
    check(sh.unreachable == 0 && sh.deadline_cut == 0, "none walled off, none timed out");
    check(sh.closes(), "profiles_built + unreachable + deadline_cut == assigned");
}

void test_an_unreachable_or_cut_profile_carries_no_overlap_but_still_counts() {
    const std::vector<AssignmentRouteProfile> profiles{
        head_on_a(), head_on_b(),
        build_route_profile(3, 300, /*reachable=*/false, 0, 3, {}),  // walled off
        deadline_cut_profile(4, 400),                                // timed out
    };
    const CongestionShadow sh = compute_congestion_shadow(profiles);
    check(sh.opposite_overlap_ticks == 1, "the unreachable and cut rows add no edges, so overlap is still 1");
    check(sh.assigned == 4, "all four were assigned a task");
    check(sh.profiles_built == 2 && sh.unreachable == 1 && sh.deadline_cut == 1,
          "and they are accounted for by kind, not silently dropped");
    check(sh.closes(), "2 + 1 + 1 == 4");
}

void test_a_conflict_free_assignment_has_zero_opportunity() {
    // Two robots on disjoint edges: the shadow is zero. On such a map A2 is KILL (nothing to reduce).
    const AssignmentRouteProfile a = build_route_profile(1, 100, true, 0, 3, {mv(0, 1)});
    const AssignmentRouteProfile b = build_route_profile(2, 200, true, 0, 3, {mv(8, 9)});
    const CongestionShadow sh = compute_congestion_shadow({a, b});
    check(sh.opposite_overlap_ticks == 0,
          "no shared edge, no opposite overlap: predicted opportunity is zero and the plan's shadow "
          "gate would KILL A2 on a map that looked like this");
    check(sh.closes() && sh.profiles_built == 2, "and it still closes");
}

void test_the_line_carries_the_overlap_and_the_closure() {
    const CongestionShadow sh = compute_congestion_shadow({head_on_a(), head_on_b()});
    char buf[512];
    const int n = atlas::format_shadow_congest_line(buf, sizeof(buf), sh, /*errand_ticks=*/1000,
                                                    /*windows=*/1, /*deadline_cut_windows=*/0);
    check(n > 0 && n == static_cast<int>(std::strlen(buf)), "the line reports its own length");
    const std::string s(buf);
    check(s.rfind("[ATLAS:SHADOW_CONGEST] ", 0) == 0, "owner tag leads");
    check(field(s, "opposite_overlap_ticks") == 1, "the objective A2 will minimize");
    check(field(s, "assigned") == 2, "assigned robots");
    check(field(s, "profiles_built") == 2, "reachable profiles");
    check(field(s, "unknown") == 0, "closure residue -- assigned minus the three accounted kinds");
    check(field(s, "closes") == 1, "and the ledger closes");
}

}  // namespace

int main() {
    test_the_shadow_sums_every_reachable_pair();
    test_an_unreachable_or_cut_profile_carries_no_overlap_but_still_counts();
    test_a_conflict_free_assignment_has_zero_opportunity();
    test_the_line_carries_the_overlap_and_the_closure();

    if (failures != 0) {
        std::printf("congestion_shadow_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("congestion_shadow_test: OK\n");
    return 0;
}

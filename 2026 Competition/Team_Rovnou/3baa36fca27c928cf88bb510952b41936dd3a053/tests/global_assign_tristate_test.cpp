// Unit test for the GlobalAssign three-state env resolution
// (src/dp_fork/global_assign.h: GlobalAssign::enabled() / map_default()).
//
// ANTI-MALFORMED-A/B LOCK (2026-06-26). A scheduler A/B compared
//   A = ''                      (LORR_GLOBAL_ASSIGN unset)
//   B = LORR_GLOBAL_ASSIGN=on
// on a map-default-true global_assign build and reported "NULL / no effect".
// That test was MALFORMED: enabled() with the env UNSET ALSO returned true ->
// it compared ON-vs-ON and proved nothing. The only valid OFF arm in that
// configuration is LORR_GLOBAL_ASSIGN=off.
//
// The three-state rule (global_assign.h:71-77) is:
//   env in {"on","1"}  -> true   (regardless of map default)
//   env in {"off","0"} -> false  (regardless of map default)
//   anything else (unset, "", "ON", "true", "2", " on", "on ") -> map_default()
//
// These asserts pin that rule and, crucially, prove that when the map default
// is true the unset/empty arm is INDISTINGUISHABLE from the explicit "on" arm,
// so the malformed comparison can never be written as a "valid" off-vs-on A/B
// again.
#include <cassert>
#include <cstdlib>

#include "../src/dp_fork/global_assign.h"

using DPFork::GlobalAssign::enabled;
using DPFork::GlobalAssign::map_default;

static bool enabled_with(const char* env_val, bool dflt) {
    map_default() = dflt;
    if (env_val == nullptr) {
        unsetenv("LORR_GLOBAL_ASSIGN");
    } else {
        setenv("LORR_GLOBAL_ASSIGN", env_val, 1);
    }
    return enabled();
}

static void test_explicit_tokens_win_over_default() {
    // Explicit ON tokens force true regardless of the map default.
    assert(enabled_with("on", false) == true);
    assert(enabled_with("1", false) == true);
    assert(enabled_with("on", true) == true);
    assert(enabled_with("1", true) == true);
    // Explicit OFF tokens force false regardless of the map default.
    assert(enabled_with("off", true) == false);
    assert(enabled_with("0", true) == false);
    assert(enabled_with("off", false) == false);
    assert(enabled_with("0", false) == false);
}

static void test_unset_inherits_map_default() {
    // The load-bearing fact behind the malformed A/B.
    assert(enabled_with(nullptr, true) == true);
    assert(enabled_with(nullptr, false) == false);
}

static void test_noncanonical_tokens_fall_through_to_default() {
    // strcmp is exact and case-sensitive: only "on"/"1"/"off"/"0" are honored.
    // EVERYTHING else (including empty string and "ON") inherits map_default().
    const char* fallthrough[] = {"", "ON", "On", "true", "false",
                                 "yes", "no", "2", "-1", " on", "on ", "1 "};
    for (const char* v : fallthrough) {
        assert(enabled_with(v, true) == true);    // default true  -> stays ON
        assert(enabled_with(v, false) == false);  // default false -> stays OFF
    }
}

static void test_malformed_ab_is_impossible_to_misread() {
    // When a map default is TRUE, the unset/empty env arm is
    // BYTE-FOR-BYTE the same outcome as the explicit "on" arm. So an
    // A=''/B='on' comparison is ON-vs-ON and measures nothing.
    assert(enabled_with(nullptr, true) == enabled_with("on", true));   // both true
    assert(enabled_with("", true)      == enabled_with("on", true));   // both true
    // The ONLY arm that actually contrasts against "on" when default is true.
    assert(enabled_with("off", true)   != enabled_with("on", true));   // false != true
    // (For a default-FALSE map, A='' IS a valid off arm — so the trap is
    // specific to per-map default-TRUE knob configurations.)
    assert(enabled_with(nullptr, false) != enabled_with("on", false));  // false != true
}

int main() {
    test_explicit_tokens_win_over_default();
    test_unset_inherits_map_default();
    test_noncanonical_tokens_fall_through_to_default();
    test_malformed_ab_is_impossible_to_misread();
    unsetenv("LORR_GLOBAL_ASSIGN");  // don't leak env to sibling tests
    return 0;
}

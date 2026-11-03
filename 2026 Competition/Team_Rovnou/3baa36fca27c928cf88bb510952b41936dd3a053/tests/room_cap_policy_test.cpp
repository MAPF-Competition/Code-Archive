// R3 unit tests -- src/dp_fork/room_cap_policy.h (the LORR_CAP_FRACTION knob
// and the pure fleet-fraction cap resolution).
//
// THE ACCEPTANCE BAR IS MUTATION, NOT GREEN. Each named test below is written
// so that deleting the mechanism it covers turns THAT test RED. The headline
// pins and the mutation that must kill each one:
//
//   test_env_fraction_replaces_not_maxes
//       mutation: make the env branch max() like effective_cap_agents does
//                 (`if (cap < cap_agents) cap = cap_agents;`)
//       -> RED: resolve_cap(100, 0, 0.55, 150) yields 100, expected 82.
//   test_tiny_fraction_never_yields_uncapped_sentinel
//       mutation: delete the `if (cap < 1) cap = 1;` floor
//       -> RED: resolve_cap(0, 0, 0.001, 150) yields 0 = UNCAPPED.
//   test_unset_is_inert_vs_today
//       mutation: let an unset (0.0) fraction take the env branch
//       -> RED: the room/fulfill/iron/random legacy pins move.
//
// Determinism: pure integer/double arithmetic and string formatting; no
// framework, no env except the explicitly-armed cached-read tests.
//
// The cached env_fraction() reads LORR_CAP_FRACTION ONCE per process, so the
// env arms are selected by argv[1] (one arm per process) -- exactly the
// op5_gate_test / parallel_guide_gate_test idiom:
//   unset | zero | negative | garbage | trailing -> off ; valid | huge -> on
// The PURE tests run in every arm.
//
// Build (header-only; login shell is fish, so bash -c the whole thing):
//   g++ -std=c++17 -O2 -I. -Isrc/dp_fork tests/room_cap_policy_test.cpp
//       -o build/scratch_room_cap && ./build/scratch_room_cap
// (no trailing backslash above: it would continue the // comment, -Wcomment)
#include <cassert>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "../src/dp_fork/room_cap_policy.h"

using namespace DPFork::RoomCapPolicy;

namespace {

int tests_run = 0;
int tests_failed = 0;
const char* current_test = "<none>";

#define CHECK(cond)                                                          \
    do {                                                                     \
        ++tests_run;                                                         \
        if (!(cond)) {                                                       \
            ++tests_failed;                                                  \
            std::printf("  FAIL [%s] %s:%d: %s\n", current_test, __FILE__,   \
                        __LINE__, #cond);                                    \
        }                                                                    \
    } while (0)

#define CHECK_EQ(a, b)                                                       \
    do {                                                                     \
        ++tests_run;                                                         \
        const long long a_ = (long long)(a);                                 \
        const long long b_ = (long long)(b);                                 \
        if (a_ != b_) {                                                      \
            ++tests_failed;                                                  \
            std::printf("  FAIL [%s] %s:%d: %s == %s (%lld != %lld)\n",      \
                        current_test, __FILE__, __LINE__, #a, #b, a_, b_);   \
        }                                                                    \
    } while (0)

#define RUN(fn)                                                              \
    do {                                                                     \
        current_test = #fn;                                                  \
        fn();                                                                \
        current_test = "<none>";                                             \
    } while (0)

// The REAL public-room parameters (map_config.h ~:541): the cap=100 that won
// 4/4 seeds (+46.75 tasks) and the 150-agent public fleet it was measured on.
constexpr int kRoomCap = 100;
constexpr int kRoomAgents = 150;
// A hidden room that identify_map() cannot recognise: the room signature check
// is nested inside `r == 64 && c == 64`, so a non-64x64 room falls through to
// the default MapConfig -- cap_agents = 0, cap_fraction = 0.
constexpr int kUnknownCap = 0;
constexpr double kNoMapFraction = 0.0;

// An independent restatement of TODAY's effective_cap_agents(), written out
// longhand rather than calling the header under test, so the inertness pin
// compares against the SPEC and not against the code it is meant to police.
int today_effective_cap_agents(int cap_agents, double map_fraction,
                               int num_agents) {
    int cap = cap_agents;
    if (map_fraction > 0.0 && num_agents > 0) {
        const int frac = static_cast<int>(map_fraction * num_agents);
        if (frac > cap) cap = frac;
    }
    return cap;
}

// --- PURE: inertness -------------------------------------------------------

// Unset (0.0) must leave resolve_cap byte-identical to today's binary, for
// every shipped cap shape. This is the "changes nothing until asked" pin.
void test_unset_is_inert_vs_today() {
    struct Case {
        int cap_agents;
        double map_fraction;
        int num_agents;
    };
    const std::vector<Case> cases = {
        {kRoomCap, kNoMapFraction, kRoomAgents},  // room: the 100 pin
        {kRoomCap, kNoMapFraction, 300},          // room-shaped, bigger fleet
        {kUnknownCap, kNoMapFraction, 300},       // hidden room: uncapped today
        {6000, 0.8, 2500},                        // fulfill: cap >= N, inert
        {6000, 0.8, 7500},                        // fulfill: measured optimum
        {6000, 0.8, 10000},                       // fulfill: fraction reaches
        {6000, 0.0, 10000},                       // iron: absolute only
        {0, 0.0, 10000},                          // random: uncapped
        {0, 0.0, 0},                              // degenerate: no fleet
        {100, 0.0, 0},                            // cap with no fleet
    };
    for (const Case& c : cases) {
        const int today =
            today_effective_cap_agents(c.cap_agents, c.map_fraction,
                                       c.num_agents);
        CHECK_EQ(resolve_cap(c.cap_agents, c.map_fraction, kInertFraction,
                             c.num_agents),
                 today);
    }
    // The four fulfill pins from map_config_test.cpp:194-197, verbatim, so a
    // drift in this header shows up against the ALREADY-SHIPPED expectations.
    CHECK_EQ(resolve_cap(6000, 0.8, kInertFraction, 2500), 6000);
    CHECK_EQ(resolve_cap(6000, 0.8, kInertFraction, 6999), 6000);
    CHECK_EQ(resolve_cap(6000, 0.8, kInertFraction, 7500), 6000);
    CHECK_EQ(resolve_cap(6000, 0.8, kInertFraction, 10000), 8000);
    // map_config_test.cpp:203,206.
    CHECK_EQ(resolve_cap(6000, 0.0, kInertFraction, 10000), 6000);
    CHECK_EQ(resolve_cap(0, 0.0, kInertFraction, 10000), 0);
}

// --- PURE: THE precedence rule --------------------------------------------

// An ENGAGED env fraction REPLACES the map cap; it must NOT max() against it
// the way effective_cap_agents does. Under a max(), every sweep arm below
// 100/150 = 0.667 collapses onto the 100 baseline and the sweep silently
// measures the SAME arm twice.
void test_env_fraction_replaces_not_maxes() {
    // 0.55 * 150 = 82.5 -> 82, which is BELOW the map's cap_agents = 100.
    // A max()-ing implementation returns 100 here. That is the mutation.
    CHECK_EQ(resolve_cap(kRoomCap, kNoMapFraction, 0.55, kRoomAgents), 82);
    // Same shape against a map FRACTION rather than an absolute cap: env must
    // replace the 0.8 map fraction, not lose the max() against it.
    // 0.55 * 10000 = 5500 < 0.8 * 10000 = 8000.
    CHECK_EQ(resolve_cap(0, 0.8, 0.55, 10000), 5500);
    // And against BOTH at once (fulfill's real shape: 6000 absolute + 0.8).
    // A max() would return 8000; replace returns 5500.
    CHECK_EQ(resolve_cap(6000, 0.8, 0.55, 10000), 5500);
    // The env fraction is allowed to cap BELOW the absolute map cap: that is
    // the whole point of an override.
    CHECK(resolve_cap(6000, 0.0, 0.55, 10000) < 6000);
}

// The owner's four sweep arms must produce four DISTINCT caps on public room,
// otherwise the sweep cannot measure what it claims to measure.
void test_sweep_arms_are_distinct_on_public_room() {
    const int a55 = resolve_cap(kRoomCap, kNoMapFraction, 0.55, kRoomAgents);
    const int a667 = resolve_cap(kRoomCap, kNoMapFraction, 0.667, kRoomAgents);
    const int a80 = resolve_cap(kRoomCap, kNoMapFraction, 0.8, kRoomAgents);
    const int a100 = resolve_cap(kRoomCap, kNoMapFraction, 1.0, kRoomAgents);
    CHECK_EQ(a55, 82);
    CHECK_EQ(a667, 100);  // 0.667*150 = 100.05 -> 100 = the shipped cap
    CHECK_EQ(a80, 120);
    CHECK_EQ(a100, 150);  // = num_agents = the uncapped control arm
    CHECK(a55 < a667 && a667 < a80 && a80 < a100);
    // 0.667 reproduces the MEASURED cap=100 exactly: the sweep's centre arm is
    // the shipped lever, so the sweep is anchored to the known-good point.
    CHECK_EQ(a667, kRoomCap);
}

// Precedence across every combination of {map cap, map fraction, env fraction}.
void test_precedence_every_combination() {
    const int n = 150;
    const int caps[] = {kUnknownCap, kRoomCap};
    const double map_fracs[] = {0.0, 0.8};
    const double env_fracs[] = {kInertFraction, 0.55, 1.0};
    for (int cap : caps) {
        for (double mf : map_fracs) {
            for (double ef : env_fracs) {
                const int got = resolve_cap(cap, mf, ef, n);
                if (ef > 0.0) {
                    // ENV WINS: identical for every (cap, map_fraction).
                    CHECK_EQ(got, static_cast<int>(ef * n));
                } else {
                    // MAP WINS: exactly today's behaviour.
                    CHECK_EQ(got, today_effective_cap_agents(cap, mf, n));
                }
            }
        }
    }
    // Env engaged but no fleet to take a fraction OF -> fall back to legacy,
    // never fabricate a cap.
    CHECK_EQ(resolve_cap(kRoomCap, kNoMapFraction, 0.55, 0), kRoomCap);
    CHECK_EQ(resolve_cap(kUnknownCap, kNoMapFraction, 0.55, 0), kUnknownCap);
    CHECK_EQ(resolve_cap(kRoomCap, kNoMapFraction, 0.55, -1), kRoomCap);
}

// The defect this node exists for: on a room identify_map() does not recognise,
// the map default CANNOT cap (0 = uncapped) but the knob still reaches.
void test_hidden_room_reaches_cap_where_map_default_cannot() {
    const int hidden_n = 300;
    // Today, un-capped -- this is the room-A/.389 / room-B/.618 baseline shape.
    CHECK_EQ(resolve_cap(kUnknownCap, kNoMapFraction, kInertFraction, hidden_n),
             0);
    // With the knob: the public room's 0.667 fleet fraction transfers.
    CHECK_EQ(resolve_cap(kUnknownCap, kNoMapFraction, 0.667, hidden_n), 200);
    // A cap must actually park somebody to be a cap at all.
    CHECK(resolve_cap(kUnknownCap, kNoMapFraction, 0.667, hidden_n) < hidden_n);
    CHECK(resolve_cap(kUnknownCap, kNoMapFraction, 0.667, hidden_n) > 0);
}

// 0 is the UNCAPPED sentinel (TaskScheduler.cpp:164, planner_cap.h:33), so an
// engaged fraction must never resolve to it: asking for maximum throttle and
// getting none is the worst possible inversion.
void test_tiny_fraction_never_yields_uncapped_sentinel() {
    CHECK_EQ(resolve_cap(0, 0.0, 0.001, 150), 1);      // 0.15 -> 0 -> floored
    CHECK_EQ(resolve_cap(kRoomCap, 0.0, 0.0001, 150), 1);
    CHECK_EQ(resolve_cap(0, 0.0, 0.5, 1), 1);          // 0.5 -> 0 -> floored
    // Every engaged fraction over a real fleet is a REAL cap.
    for (int n = 1; n <= 400; n += 7) {
        for (double f = 0.001; f <= 1.0; f += 0.037) {
            const int cap = resolve_cap(kRoomCap, 0.0, f, n);
            CHECK(cap >= 1);
            CHECK(cap <= n);
        }
    }
}

// --- PURE: monotonicity ----------------------------------------------------

void test_monotonic_in_fraction() {
    const int n = kRoomAgents;
    int prev = 0;
    for (double f = 0.01; f <= 1.0001; f += 0.01) {
        const int cap = resolve_cap(kRoomCap, kNoMapFraction, f, n);
        CHECK(cap >= prev);  // non-decreasing
        prev = cap;
    }
    CHECK_EQ(prev, n);  // the top arm is the uncapped control
    // Monotone for a hidden (uncapped-by-default) room too.
    prev = 0;
    for (double f = 0.01; f <= 1.0001; f += 0.01) {
        const int cap = resolve_cap(kUnknownCap, kNoMapFraction, f, 300);
        CHECK(cap >= prev);
        prev = cap;
    }
    CHECK_EQ(prev, 300);
    // Strictly increasing where the fleet is big enough to resolve the step.
    CHECK(resolve_cap(0, 0.0, 0.55, 1000) < resolve_cap(0, 0.0, 0.667, 1000));
    CHECK(resolve_cap(0, 0.0, 0.667, 1000) < resolve_cap(0, 0.0, 0.8, 1000));
    CHECK(resolve_cap(0, 0.0, 0.8, 1000) < resolve_cap(0, 0.0, 1.0, 1000));
}

// --- PURE: parse -----------------------------------------------------------

void test_parse_valid() {
    CHECK(parse_fraction("0.55") > 0.549 && parse_fraction("0.55") < 0.551);
    CHECK(parse_fraction("0.667") > 0.666 && parse_fraction("0.667") < 0.668);
    CHECK(parse_fraction("0.8") > 0.799 && parse_fraction("0.8") < 0.801);
    CHECK(parse_fraction("1.0") == 1.0);
    CHECK(parse_fraction("1") == 1.0);
    CHECK(parse_fraction(".5") == 0.5);
    CHECK(parse_fraction("5e-1") == 0.5);
    CHECK(parse_fraction("0.667  ") > 0.666);  // trailing whitespace is ok
}

void test_parse_garbage_is_inert() {
    CHECK_EQ(parse_fraction(nullptr) == kInertFraction, true);
    CHECK_EQ(parse_fraction("") == kInertFraction, true);
    CHECK_EQ(parse_fraction("abc") == kInertFraction, true);
    CHECK_EQ(parse_fraction("banana") == kInertFraction, true);
    CHECK_EQ(parse_fraction("-") == kInertFraction, true);
    CHECK_EQ(parse_fraction("on") == kInertFraction, true);   // not a tri-state
    CHECK_EQ(parse_fraction("off") == kInertFraction, true);
    CHECK_EQ(parse_fraction("0.667x") == kInertFraction, true);  // trailing junk
    CHECK_EQ(parse_fraction("0.5 0.6") == kInertFraction, true);
    CHECK_EQ(parse_fraction("nan") == kInertFraction, true);
    CHECK_EQ(parse_fraction("inf") == kInertFraction, true);
}

void test_parse_negative_and_zero_are_inert() {
    CHECK_EQ(parse_fraction("-0.5") == kInertFraction, true);
    CHECK_EQ(parse_fraction("-1") == kInertFraction, true);
    CHECK_EQ(parse_fraction("-0.0") == kInertFraction, true);
    CHECK_EQ(parse_fraction("0") == kInertFraction, true);
    CHECK_EQ(parse_fraction("0.0") == kInertFraction, true);
    CHECK_EQ(parse_fraction("0e5") == kInertFraction, true);
    // An inert parse must leave resolve_cap on the legacy branch.
    CHECK_EQ(resolve_cap(kRoomCap, kNoMapFraction, parse_fraction("-0.5"),
                         kRoomAgents),
             kRoomCap);
}

void test_parse_huge_is_clamped() {
    CHECK_EQ(parse_fraction("2") == kMaxFraction, true);
    CHECK_EQ(parse_fraction("1.5") == kMaxFraction, true);
    CHECK_EQ(parse_fraction("100") == kMaxFraction, true);
    CHECK_EQ(parse_fraction("1e9") == kMaxFraction, true);
    CHECK_EQ(parse_fraction("1e999") == kInertFraction, true);  // -> inf
    // Clamped, not inert: a huge fraction is the UNCAPPED control, not OFF.
    CHECK_EQ(resolve_cap(kRoomCap, kNoMapFraction, parse_fraction("100"),
                         kRoomAgents),
             kRoomAgents);
}

// --- PURE: banner ----------------------------------------------------------

void test_banner_strings() {
    CHECK(format_banner(kInertFraction) == "cap_frac=off");
    CHECK(format_banner(-1.0) == "cap_frac=off");
    CHECK(format_banner(0.55) == "cap_frac=0.550");
    CHECK(format_banner(0.667) == "cap_frac=0.667");
    CHECK(format_banner(0.8) == "cap_frac=0.800");
    CHECK(format_banner(1.0) == "cap_frac=1.000");
    // The banner prints the EFFECTIVE (post-parse, post-clamp) value.
    CHECK(format_banner(parse_fraction("100")) == "cap_frac=1.000");
    CHECK(format_banner(parse_fraction("banana")) == "cap_frac=off");
    CHECK(format_banner(parse_fraction("-0.5")) == "cap_frac=off");
    CHECK(format_banner(parse_fraction("0.667")) == "cap_frac=0.667");
}

// Every banner token must match verify_knobs' \w+=\S+ : a \w+ key, '=', and a
// non-empty run of non-space. Checked structurally rather than by eyeballing.
void test_banner_matches_verify_knobs_shape() {
    const double fracs[] = {kInertFraction, 0.55, 0.667, 0.8, 1.0, 0.001};
    for (double f : fracs) {
        const std::string s = format_banner(f);
        const std::size_t eq = s.find('=');
        CHECK(eq != std::string::npos);
        if (eq == std::string::npos) continue;
        CHECK(eq > 0);              // \w+ before '='
        CHECK(eq + 1 < s.size());   // \S+ after '='
        for (std::size_t i = 0; i < eq; ++i) {
            const char c = s[i];
            CHECK(std::isalnum(static_cast<unsigned char>(c)) || c == '_');
        }
        for (std::size_t i = eq + 1; i < s.size(); ++i) {
            CHECK(!std::isspace(static_cast<unsigned char>(s[i])));
        }
        CHECK(s.compare(0, eq, "cap_frac") == 0);
    }
}

void run_pure_tests() {
    RUN(test_unset_is_inert_vs_today);
    RUN(test_env_fraction_replaces_not_maxes);
    RUN(test_sweep_arms_are_distinct_on_public_room);
    RUN(test_precedence_every_combination);
    RUN(test_hidden_room_reaches_cap_where_map_default_cannot);
    RUN(test_tiny_fraction_never_yields_uncapped_sentinel);
    RUN(test_monotonic_in_fraction);
    RUN(test_parse_valid);
    RUN(test_parse_garbage_is_inert);
    RUN(test_parse_negative_and_zero_are_inert);
    RUN(test_parse_huge_is_clamped);
    RUN(test_banner_strings);
    RUN(test_banner_matches_verify_knobs_shape);
}

// --- ARMED: the cached env read (one arm per process) ----------------------

void test_env_arm_unset_is_off() {
    CHECK_EQ(env_fraction() == kInertFraction, true);
    CHECK(std::strcmp(banner_token(), "cap_frac=off") == 0);
    // The cached-unset arm must leave the shipped room cap exactly as-is.
    CHECK_EQ(resolve_cap(kRoomCap, kNoMapFraction, env_fraction(), kRoomAgents),
             kRoomCap);
}

void test_env_arm_valid_is_on() {
    CHECK(env_fraction() > 0.549 && env_fraction() < 0.551);
    CHECK(std::strcmp(banner_token(), "cap_frac=0.550") == 0);
    CHECK_EQ(resolve_cap(kRoomCap, kNoMapFraction, env_fraction(), kRoomAgents),
             82);
}

void test_env_arm_huge_is_clamped_on() {
    CHECK_EQ(env_fraction() == kMaxFraction, true);
    CHECK(std::strcmp(banner_token(), "cap_frac=1.000") == 0);
}

void test_env_arm_garbage_is_off() {
    CHECK_EQ(env_fraction() == kInertFraction, true);
    // A typo'd arm SAYS SO in its own banner instead of quietly running the
    // baseline while being recorded as a measured arm.
    CHECK(std::strcmp(banner_token(), "cap_frac=off") == 0);
    CHECK_EQ(resolve_cap(kRoomCap, kNoMapFraction, env_fraction(), kRoomAgents),
             kRoomCap);
}

void test_env_arm_negative_is_off() {
    CHECK_EQ(env_fraction() == kInertFraction, true);
    CHECK(std::strcmp(banner_token(), "cap_frac=off") == 0);
}

void test_env_arm_zero_is_off() {
    CHECK_EQ(env_fraction() == kInertFraction, true);
    CHECK(std::strcmp(banner_token(), "cap_frac=off") == 0);
}

void test_env_arm_trailing_junk_is_off() {
    CHECK_EQ(env_fraction() == kInertFraction, true);
    CHECK(std::strcmp(banner_token(), "cap_frac=off") == 0);
}

void test_env_read_is_cached() {
    const double first = env_fraction();
    // A later mutation of the environment must NOT change the resolved knob:
    // the banner and the cap must describe the SAME configuration all run.
    setenv("LORR_CAP_FRACTION", "0.123", 1);
    CHECK_EQ(env_fraction() == first, true);
    CHECK(std::strcmp(banner_token(), format_banner(first).c_str()) == 0);
}

}  // namespace

int main(int argc, char** argv) {
    const char* arm = argc >= 2 ? argv[1] : "unset";

    // Arm the cached read BEFORE any env_fraction() call.
    if (std::strcmp(arm, "unset") == 0) {
        unsetenv("LORR_CAP_FRACTION");
    } else if (std::strcmp(arm, "valid") == 0) {
        setenv("LORR_CAP_FRACTION", "0.55", 1);
    } else if (std::strcmp(arm, "huge") == 0) {
        setenv("LORR_CAP_FRACTION", "100", 1);
    } else if (std::strcmp(arm, "garbage") == 0) {
        setenv("LORR_CAP_FRACTION", "banana", 1);
    } else if (std::strcmp(arm, "negative") == 0) {
        setenv("LORR_CAP_FRACTION", "-0.5", 1);
    } else if (std::strcmp(arm, "zero") == 0) {
        setenv("LORR_CAP_FRACTION", "0", 1);
    } else if (std::strcmp(arm, "trailing") == 0) {
        setenv("LORR_CAP_FRACTION", "0.667x", 1);
    } else {
        std::printf("unknown arm: %s\n", arm);
        return 2;
    }

    std::printf("[room_cap_policy_test] arm=%s\n", arm);
    run_pure_tests();

    if (std::strcmp(arm, "unset") == 0) {
        RUN(test_env_arm_unset_is_off);
    } else if (std::strcmp(arm, "valid") == 0) {
        RUN(test_env_arm_valid_is_on);
    } else if (std::strcmp(arm, "huge") == 0) {
        RUN(test_env_arm_huge_is_clamped_on);
    } else if (std::strcmp(arm, "garbage") == 0) {
        RUN(test_env_arm_garbage_is_off);
    } else if (std::strcmp(arm, "negative") == 0) {
        RUN(test_env_arm_negative_is_off);
    } else if (std::strcmp(arm, "zero") == 0) {
        RUN(test_env_arm_zero_is_off);
    } else if (std::strcmp(arm, "trailing") == 0) {
        RUN(test_env_arm_trailing_junk_is_off);
    }
    RUN(test_env_read_is_cached);

    std::printf("[room_cap_policy_test] arm=%s %d checks, %d failed\n", arm,
                tests_run, tests_failed);
    return tests_failed == 0 ? 0 : 1;
}

// Unit test for src/dp_fork/epibt_ext.h — the opt-in EPIBT extensions:
//   LORR_EPIBT_DR  (delay-robust reservations)
//   LORR_EPIBT_JAM (jam-aware h term, +2 ACTION-STEPS per jam cell, R1)
//
// Pure logic, no framework headers (prepare_impl is duck-typed on the env);
// compiled standalone by `make test-standalone` (own Makefile line —
// tests/epibt_core_test.cpp belongs to the core port's test owner).
#include <cassert>
#include <vector>

#include "../src/dp_fork/epibt_ext.h"

namespace Ext = DPFork::EPIBT::Ext;

// Minimal duck-typed stand-ins for the SharedEnvironment fields prepare()
// reads: num_of_agents, map (size = cell count), curr_states[i].location
// and .delay.inDelay.
struct FakeDelay { bool inDelay = false; };
struct FakeState { int location = -1; FakeDelay delay; };
struct FakeEnv {
    int num_of_agents = 0;
    std::vector<int> map;
    std::vector<FakeState> curr_states;
};

static void test_gates_and_parser() {
    // Production default (R3): the test runner sets neither env var, so the
    // real gates must read OFF.
    assert(!Ext::dr_enabled());
    assert(!Ext::jam_enabled());

    // Shared parser: only "on"/"1" enable (same convention as LORR_EPIBT).
    assert(Ext::parse_on("on"));
    assert(Ext::parse_on("1"));
    assert(!Ext::parse_on("off"));
    assert(!Ext::parse_on("0"));
    assert(!Ext::parse_on(""));
    assert(!Ext::parse_on("ON"));    // strict, like every other knob gate
    assert(!Ext::parse_on("true"));
    assert(!Ext::parse_on(nullptr));
}

static void test_predicates() {
    // DR: episode-synced inDelay flag OR any positive freeze streak.
    assert(!Ext::dr_hold(false, 0));
    assert(Ext::dr_hold(true, 0));
    assert(Ext::dr_hold(false, 1));
    assert(Ext::dr_hold(true, 12));

    // JAM threshold pins to DelayClock::kFrozenThresholdTicks == 8: the
    // standard profile's 1-8-tick micro-delays must not qualify below 8,
    // official 50-200-tick freezes must.
    static_assert(Ext::kJamStreakTicks == 8, "spec: streak >= 8 ticks");
    assert(!Ext::jam_host(0));
    assert(!Ext::jam_host(7));
    assert(Ext::jam_host(8));
    assert(Ext::jam_host(200));

    // R1: the h bump is +2 ACTION-STEPS — the unit contract is part of the
    // public constant, sized to bias ties, not force detours.
    static_assert(Ext::kJamHBumpSteps == 2, "spec: +2 action-steps");
}

static void test_jam_penalty() {
    // 10-cell toy map; cells 4 and 7 host long-frozen agents.
    std::vector<char> jam(10, 0);
    jam[4] = 1;
    jam[7] = 1;

    // No jam cell on the path -> 0.
    {
        const int cell[4] = {0, 1, 2, 3};
        assert(Ext::jam_penalty(jam, cell, 3) == 0);
    }
    // Op ENDING on a jam cell -> +2.
    {
        const int cell[4] = {1, 2, 3, 4};
        assert(Ext::jam_penalty(jam, cell, 3) == 2);
    }
    // Op PASSING THROUGH a jam cell (not ending there) -> +2.
    {
        const int cell[4] = {3, 4, 5, 6};
        assert(Ext::jam_penalty(jam, cell, 3) == 2);
    }
    // Two distinct jam cells on one path -> +4 (each cell adds +2).
    {
        const int cell[4] = {3, 4, 7, 8};
        assert(Ext::jam_penalty(jam, cell, 3) == 4);
    }
    // Lingering on one jam cell (e.g. FWW: enter then wait twice) is
    // charged once, not per timestep.
    {
        const int cell[4] = {3, 4, 4, 4};
        assert(Ext::jam_penalty(jam, cell, 3) == 2);
    }
    // The op's START cell never counts, even when re-entered later in the
    // path window (leading W/R ops keep cell[t] == cell[0]): WWW on a jam
    // cell -> 0 (only the jam host itself can start there).
    {
        const int cell[4] = {4, 4, 4, 4};
        assert(Ext::jam_penalty(jam, cell, 3) == 0);
    }
    // RFW from a jam cell: cell[1] == start (rotation), then leaves -> 0.
    {
        const int cell[4] = {4, 4, 5, 5};
        assert(Ext::jam_penalty(jam, cell, 3) == 0);
    }
    // Out-of-range cells are ignored safely (walls are -1 only in unused
    // OpPath slots, but the helper must not read out of bounds).
    {
        const int cell[4] = {0, -1, 99, 7};
        assert(Ext::jam_penalty(jam, cell, 3) == 2);
    }
}

static void test_prepare_impl() {
    // DelayClock streaks: agent 0 clean, agent 1 streak 3 (delayed but not
    // long-frozen), agent 2 streak 8 (jam host), agent 3 clean but with the
    // episode-synced inDelay flag set.
    DelayClock::init(4);
    for (int t = 0; t < 3; ++t) DelayClock::observe(1, true);
    for (int t = 0; t < 8; ++t) DelayClock::observe(2, true);

    FakeEnv env;
    env.num_of_agents = 4;
    env.map.assign(16, 0);
    env.curr_states.resize(4);
    env.curr_states[0].location = 1;
    env.curr_states[1].location = 5;
    env.curr_states[2].location = 9;
    env.curr_states[3].location = 13;
    env.curr_states[3].delay.inDelay = true;

    // Both ON: holds = {1 (streak>0), 2 (streak>0), 3 (inDelay)};
    // jam cells = {9} (only agent 2 reaches streak >= 8).
    Ext::State s;
    Ext::prepare_impl(s, &env, /*dr_on=*/true, /*jam_on=*/true);
    assert(s.dr_active && s.jam_active);
    assert(s.hold[0] == 0 && s.hold[1] == 1 && s.hold[2] == 1 &&
           s.hold[3] == 1);
    assert(s.hold_cell[1] == 5 && s.hold_cell[2] == 9 &&
           s.hold_cell[3] == 13);
    assert(s.jam[9] == 1);
    assert(s.jam[1] == 0 && s.jam[5] == 0 && s.jam[13] == 0);

    // Gates OFF -> inactive snapshot regardless of agent state (R3: the
    // hooks in epibt_core.h key on *_active and become no-ops).
    Ext::prepare_impl(s, &env, false, false);
    assert(!s.dr_active && !s.jam_active);

    // DR only / JAM only stay independent.
    Ext::prepare_impl(s, &env, true, false);
    assert(s.dr_active && !s.jam_active);
    Ext::prepare_impl(s, &env, false, true);
    assert(!s.dr_active && s.jam_active);

    // Nothing qualifying -> inactive even with gates ON (zero-cost hooks).
    DelayClock::init(4);
    env.curr_states[3].delay.inDelay = false;
    Ext::prepare_impl(s, &env, true, true);
    assert(!s.dr_active && !s.jam_active);

    // Defensive: null env / empty maps never crash and stay inactive.
    Ext::prepare_impl(s, static_cast<const FakeEnv*>(nullptr), true, true);
    assert(!s.dr_active && !s.jam_active);
    FakeEnv empty;
    Ext::prepare_impl(s, &empty, true, true);
    assert(!s.dr_active && !s.jam_active);

    // Out-of-range location: agent is still held (it exists), but no cell
    // is recorded (-1) — the core hook falls back to the staged start.
    DelayClock::init(2);
    DelayClock::observe(0, true);
    FakeEnv oob;
    oob.num_of_agents = 2;
    oob.map.assign(4, 0);
    oob.curr_states.resize(2);
    oob.curr_states[0].location = 99;
    oob.curr_states[1].location = 2;
    Ext::prepare_impl(s, &oob, true, true);
    assert(s.dr_active && s.hold[0] == 1 && s.hold_cell[0] == -1);
    assert(!s.jam_active);
}

int main() {
    test_gates_and_parser();
    test_predicates();
    test_jam_penalty();
    test_prepare_impl();
    return 0;
}

// Unit tests for static planner-cap bounds.
//
// Scheduler cap keeps id>=cap agents unassigned on iron/orz/room, but Planner
// still has to keep them as physical obstacles. The safe optimization target is
// the expensive FW metric/sort/replan scan; guide/PIBT keep seeing all agents.
// Dynamic cap probes must not use this shortcut because cap membership changes
// over time.
#include <cassert>
#include <cstdlib>

#include "../src/dp_fork/planner_cap.h"

static SharedEnvironment make_env(int rows, int cols, int agents) {
    SharedEnvironment env;
    env.rows = rows;
    env.cols = cols;
    env.num_of_agents = agents;
    return env;
}

static void clear_env() {
    unsetenv("LORR_CAP");
    unsetenv("LORR_DYN_CAP");
}

static void test_iron_static_limit_uses_map_cap() {
    clear_env();
    // iron ships cap=6000 (2026-07-02 box 3000t peak). At teamSize 2000 the
    // cap exceeds the fleet => no-op: everyone active, nobody parked.
    SharedEnvironment env = make_env(1912, 1800, 2000);
    assert(DPFork::PlannerCap::static_active_limit(&env) == 2000);
    assert(!DPFork::PlannerCap::is_static_parked(&env, 1749));
    assert(!DPFork::PlannerCap::is_static_parked(&env, 1999));
}

static void test_fulfill_fraction_cap_limits() {
    clear_env();
    // fulfill (140x500): cap = max(6000, 0.8*N). At N=10000 the planner
    // parks id>=8000; at N=7500 the 6000 absolute (measured optimum) holds;
    // at N=2500 the cap exceeds the fleet => no-op.
    SharedEnvironment big = make_env(140, 500, 10000);
    assert(DPFork::PlannerCap::static_active_limit(&big) == 8000);
    assert(DPFork::PlannerCap::is_static_parked(&big, 8000));
    assert(!DPFork::PlannerCap::is_static_parked(&big, 7999));
    SharedEnvironment mid = make_env(140, 500, 7500);
    assert(DPFork::PlannerCap::static_active_limit(&mid) == 6000);
    SharedEnvironment small = make_env(140, 500, 2500);
    assert(DPFork::PlannerCap::static_active_limit(&small) == 2500);
}

static void test_full_iron_prunes_only_to_cap() {
    clear_env();
    SharedEnvironment env = make_env(1800, 1912, 10000);
    assert(DPFork::PlannerCap::static_active_limit(&env) == 6000);
    assert(DPFork::PlannerCap::is_static_parked(&env, 6000));
    assert(!DPFork::PlannerCap::is_static_parked(&env, 5999));
}

static void test_env_cap_override_and_uncap() {
    SharedEnvironment env = make_env(1912, 1800, 2000);

    clear_env();
    setenv("LORR_CAP", "800", 1);
    assert(DPFork::PlannerCap::static_active_limit(&env) == 800);
    assert(DPFork::PlannerCap::is_static_parked(&env, 800));

    setenv("LORR_CAP", "0", 1);
    assert(DPFork::PlannerCap::static_active_limit(&env) == 2000);
    assert(!DPFork::PlannerCap::is_static_parked(&env, 1999));
    clear_env();
}

static void test_dynamic_cap_disables_static_pruning() {
    SharedEnvironment env = make_env(1912, 1800, 2000);
    clear_env();
    setenv("LORR_DYN_CAP", "on", 1);
    assert(DPFork::PlannerCap::static_active_limit(&env) == 2000);
    assert(!DPFork::PlannerCap::is_static_parked(&env, 1999));
    clear_env();
}

static void test_uncapped_maps_keep_all_agents() {
    clear_env();
    SharedEnvironment env = make_env(140, 500, 2500);
    assert(DPFork::PlannerCap::static_active_limit(&env) == 2500);
    assert(!DPFork::PlannerCap::is_static_parked(&env, 2499));
}

int main() {
    test_iron_static_limit_uses_map_cap();
    test_fulfill_fraction_cap_limits();
    test_full_iron_prunes_only_to_cap();
    test_env_cap_override_and_uncap();
    test_dynamic_cap_disables_static_pruning();
    test_uncapped_maps_keep_all_agents();
    return 0;
}

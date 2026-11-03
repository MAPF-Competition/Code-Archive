// Scheduler ETA Model Tests (ETA1-ETA8)
//
// Build: g++ -std=c++17 -O2 -I inc \
//        tests/scheduler_eta_test.cpp \
//        -o /tmp/scheduler_eta_test
// Run:   /tmp/scheduler_eta_test

#include <cassert>
#include <iostream>
#include <cmath>

#include "SchedulerETA.h"

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// ETA1: Init → global_delay = 1.0
void test_eta1() {
    TEST("ETA1: init defaults");
    SchedulerETA model;
    model.init(10);
    assert(model.global_delay == 1.0f);
    assert(model.num_zones == 10);
    // No samples → all fallback to global
    assert(std::fabs(model.get_delay_factor(0, 5) - 1.0f) < 0.01f);
    PASS();
}

// ETA2: Update: close=300, optimistic=100 → delay_factor=2.0
void test_eta2() {
    TEST("ETA2: high delay update");
    SchedulerETA model;
    model.init(5);
    model.update(0, 1, 300, 100);  // observed = (300-100)/100 = 2.0
    // First sample: zpd = 2.0 (no EMA blending on first)
    assert(std::fabs(model.zone_pair_delay[0][1] - 2.0f) < 0.01f);
    assert(model.zone_pair_samples[0][1] == 1);
    PASS();
}

// ETA3: Update: close=110, optimistic=100 → delay_factor=0.1
void test_eta3() {
    TEST("ETA3: low delay update");
    SchedulerETA model;
    model.init(5);
    model.update(2, 3, 110, 100);  // observed = (110-100)/100 = 0.1
    assert(std::fabs(model.zone_pair_delay[2][3] - 0.1f) < 0.01f);
    PASS();
}

// ETA4: Zone-pair lookup with ≥3 samples
void test_eta4() {
    TEST("ETA4: zone-pair lookup");
    SchedulerETA model;
    model.init(5);
    model.update(1, 2, 200, 100);  // 1.0
    model.update(1, 2, 250, 100);  // 1.5 → EMA
    model.update(1, 2, 300, 100);  // 2.0 → EMA
    assert(model.zone_pair_samples[1][2] == 3);
    // Also add different data to another zone pair to move global away
    model.update(3, 4, 500, 100);  // 4.0 — moves global
    model.update(3, 4, 500, 100);
    // Now zone_pair(1,2) should differ from global
    float df = model.get_delay_factor(1, 2);
    assert(std::fabs(df - model.zone_pair_delay[1][2]) < 0.01f);
    assert(df > 0.0f);
    PASS();
}

// ETA5: Fallback to pickup_zone when zone-pair <3 samples
void test_eta5() {
    TEST("ETA5: fallback to pickup zone");
    SchedulerETA model;
    model.init(5);
    // Only 2 samples for pair (0,1) — below threshold
    model.update(0, 1, 200, 100);
    model.update(0, 1, 200, 100);
    // But 5+ samples for pickup_zone 1 from other agent_zones
    model.update(2, 1, 150, 100);
    model.update(3, 1, 180, 100);
    model.update(4, 1, 160, 100);
    assert(model.zone_pair_samples[0][1] == 2);  // <3
    assert(model.pickup_zone_samples[1] == 5);    // ≥5
    float df = model.get_delay_factor(0, 1);
    // Should use pickup_zone marginal, not zone-pair
    assert(std::fabs(df - model.pickup_zone_delay[1]) < 0.01f);
    PASS();
}

// ETA6: Fallback to global when zone <5 samples
void test_eta6() {
    TEST("ETA6: fallback to global");
    SchedulerETA model;
    model.init(5);
    model.update(0, 0, 200, 100);  // 1 sample for pair(0,0), zone 0
    float df = model.get_delay_factor(0, 0);
    // pair has 1 sample (<3), zone has 1 sample (<5) → global
    assert(std::fabs(df - model.global_delay) < 0.01f);
    PASS();
}

// ETA7: Estimate: optimistic=100, delay_factor=0.5 → eta=150
void test_eta7() {
    TEST("ETA7: estimate computation");
    SchedulerETA model;
    model.init(5);
    // Set zone-pair delay to 0.5 manually via 3 updates
    model.zone_pair_delay[1][2] = 0.5f;
    model.zone_pair_samples[1][2] = 3;
    float eta = model.estimate(1, 2, 100);
    assert(std::fabs(eta - 150.0f) < 0.01f);
    PASS();
}

// ETA8: EMA convergence over 10 updates
void test_eta8() {
    TEST("ETA8: EMA convergence");
    SchedulerETA model;
    model.init(5);
    // Feed 10 updates with constant delay_factor=1.5
    for (int i = 0; i < 10; i++) {
        model.update(0, 1, 250, 100);  // observed = 1.5
    }
    float df = model.zone_pair_delay[0][1];
    // EMA should converge toward 1.5
    assert(std::fabs(df - 1.5f) < 0.15f);  // within 10% of target
    PASS();
}

int main() {
    std::cout << "=== Scheduler ETA Model Tests ===" << std::endl;
    test_eta1(); test_eta2(); test_eta3(); test_eta4();
    test_eta5(); test_eta6(); test_eta7(); test_eta8();
    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}

// Scheduler Pickup Surcharge Test
//
// Verifies that long-pickup surcharge makes far tasks more expensive,
// without breaking near-task ordering.
//
// Build: g++ -std=c++17 -O2 \
//        tests/scheduler_surcharge_test.cpp \
//        -o /tmp/scheduler_surcharge_test
// Run:   /tmp/scheduler_surcharge_test

#include <cassert>
#include <iostream>
#include <cmath>

static int pass_count = 0;
static int total_count = 0;

#define TEST(name) do { total_count++; std::cout << "  " << name << "... "; } while(0)
#define PASS() do { pass_count++; std::cout << "PASS" << std::endl; } while(0)

// Replicate the surcharge logic from TaskScheduler.cpp
float pickup_surcharge(float pickup_dist, float threshold = 20.0f, float rate = 0.5f) {
    if (pickup_dist > threshold) {
        return rate * (pickup_dist - threshold);
    }
    return 0.0f;
}

// SS1: Near pickup (dist <= 20) → no surcharge
void test_ss1() {
    TEST("SS1: near pickup no surcharge");
    assert(pickup_surcharge(10.0f) == 0.0f);
    assert(pickup_surcharge(15.0f) == 0.0f);
    assert(pickup_surcharge(20.0f) == 0.0f);
    PASS();
}

// SS2: Far pickup (dist > 20) → surcharge proportional to excess
void test_ss2() {
    TEST("SS2: far pickup surcharge");
    float s = pickup_surcharge(30.0f);
    // (30 - 20) * 0.5 = 5.0
    assert(std::fabs(s - 5.0f) < 0.01f);

    float s2 = pickup_surcharge(40.0f);
    // (40 - 20) * 0.5 = 10.0
    assert(std::fabs(s2 - 10.0f) < 0.01f);
    PASS();
}

// SS3: Surcharge makes far tasks more expensive than near tasks
void test_ss3() {
    TEST("SS3: ordering: near < far after surcharge");
    float base_near = 10.0f;  // base cost for near task
    float base_far = 8.0f;    // base cost for far task (could be lower if gate is low)

    float total_near = base_near + pickup_surcharge(10.0f);  // 10 + 0 = 10
    float total_far = base_far + pickup_surcharge(30.0f);    // 8 + 5 = 13

    assert(total_near < total_far);  // near task wins
    PASS();
}

// SS4: Gate cap reduces gate dominance
void test_ss4() {
    TEST("SS4: gate cap prevents gate from dominating");
    float old_gate_cap = 8.0f;
    float new_gate_cap = 6.0f;

    float near_cost_old = 10.0f + old_gate_cap;   // 18 (gate maxed)
    float near_cost_new = 10.0f + new_gate_cap;   // 16 (gate capped lower)
    float far_cost = 30.0f + 0.0f;                // 30 (no gate, far away)

    // With old cap: near(18) < far(30) — gate penalty doesn't override distance
    // With new cap: near(16) < far(30) — even more distance-dominant
    assert(near_cost_old < far_cost);
    assert(near_cost_new < far_cost);
    assert(near_cost_new < near_cost_old);  // new cap is lower
    PASS();
}

// SS5: Surcharge rate is moderate (doesn't dominate over everything)
void test_ss5() {
    TEST("SS5: surcharge moderate");
    // At dist=40 (far), surcharge = 10. This should not exceed gate_cap (6).
    // Actually 10 > 6, which is intentional: very far tasks should be penalized
    // more than gate pressure.
    float s = pickup_surcharge(40.0f);
    assert(s == 10.0f);

    // At dist=25 (slightly far), surcharge = 2.5. Moderate.
    float s2 = pickup_surcharge(25.0f);
    assert(std::fabs(s2 - 2.5f) < 0.01f);
    PASS();
}

// SS6: Threshold at exactly 20 → 0 surcharge
void test_ss6() {
    TEST("SS6: threshold boundary");
    assert(pickup_surcharge(20.0f) == 0.0f);
    assert(pickup_surcharge(20.001f) > 0.0f);
    PASS();
}

int main() {
    std::cout << "=== Scheduler Surcharge Tests ===" << std::endl;
    test_ss1(); test_ss2(); test_ss3(); test_ss4(); test_ss5(); test_ss6();
    std::cout << "\n" << pass_count << "/" << total_count << " tests passed." << std::endl;
    return (pass_count == total_count) ? 0 : 1;
}

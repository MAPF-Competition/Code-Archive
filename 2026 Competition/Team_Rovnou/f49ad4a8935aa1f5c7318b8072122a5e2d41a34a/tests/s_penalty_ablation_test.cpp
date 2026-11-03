// Unit test: S penalty shape ablation (Phase 3).
// Compares sqrt(S), linear S, superlinear S*log2(S+1) penalty profiles.
// Determines which shape best separates congested vs uncongested edges
// without over-penalizing moderate traffic.
//
// Build: g++ -std=c++17 -O2 -o s_penalty_ablation_test \
//        tests/s_penalty_ablation_test.cpp
// Run:   ./s_penalty_ablation_test

#include <cassert>
#include <iostream>
#include <vector>
#include <cmath>
#include <iomanip>

// ============================================================
// Penalty shape functions
// ============================================================

enum class PenaltyShape { SQRT, LINEAR, SUPERLINEAR };

static int compute_penalty(PenaltyShape shape, float weight, int S) {
    if (S <= 0 || weight <= 0.0f) return 0;
    float raw = 0.0f;
    switch (shape) {
        case PenaltyShape::SQRT:
            raw = weight * std::sqrt(static_cast<float>(S));
            break;
        case PenaltyShape::LINEAR:
            raw = weight * static_cast<float>(S);
            break;
        case PenaltyShape::SUPERLINEAR:
            raw = weight * static_cast<float>(S) * std::log2(static_cast<float>(S) + 1.0f);
            break;
    }
    return static_cast<int>(raw + 0.5f);
}

// Full edge cost with penalty: (S+1)*O + penalty(S)
static int full_cost(PenaltyShape shape, float weight, int S, int O) {
    return (S + 1) * O + compute_penalty(shape, weight, S);
}

// ============================================================
// Test infrastructure
// ============================================================
static int tests_passed = 0;
static int tests_total = 0;

#define CHECK(cond, msg) do { \
    tests_total++; \
    if (!(cond)) { \
        std::cerr << "FAIL: " << msg << " (line " << __LINE__ << ")" << std::endl; \
        assert(false); \
    } else { \
        tests_passed++; \
    } \
} while(0)

// ============================================================
// Tests: penalty properties
// ============================================================

void test_all_shapes_zero_at_S0() {
    float weights[] = {0.1f, 0.2f, 0.3f, 0.5f, 1.0f};
    for (float w : weights) {
        CHECK(compute_penalty(PenaltyShape::SQRT, w, 0) == 0, "sqrt(0)=0");
        CHECK(compute_penalty(PenaltyShape::LINEAR, w, 0) == 0, "linear(0)=0");
        CHECK(compute_penalty(PenaltyShape::SUPERLINEAR, w, 0) == 0, "superlinear(0)=0");
    }
    std::cout << "  test_all_shapes_zero_at_S0: PASSED" << std::endl;
}

void test_all_shapes_zero_when_disabled() {
    for (int S = 0; S <= 20; S++) {
        CHECK(compute_penalty(PenaltyShape::SQRT, 0.0f, S) == 0, "sqrt disabled");
        CHECK(compute_penalty(PenaltyShape::LINEAR, 0.0f, S) == 0, "linear disabled");
        CHECK(compute_penalty(PenaltyShape::SUPERLINEAR, 0.0f, S) == 0, "superlinear disabled");
    }
    std::cout << "  test_all_shapes_zero_when_disabled: PASSED" << std::endl;
}

void test_monotonicity() {
    // All shapes must be monotonically non-decreasing with S
    float w = 0.3f;
    for (auto shape : {PenaltyShape::SQRT, PenaltyShape::LINEAR, PenaltyShape::SUPERLINEAR}) {
        int prev = 0;
        for (int S = 0; S <= 50; S++) {
            int p = compute_penalty(shape, w, S);
            CHECK(p >= prev, "penalty must be non-decreasing");
            prev = p;
        }
    }
    std::cout << "  test_monotonicity: PASSED (3 shapes × 50 values)" << std::endl;
}

void test_ordering_sqrt_lt_linear_lt_superlinear() {
    // For S >= 2 and same weight: sqrt(S) <= S <= S*log2(S+1)
    float w = 0.3f;
    for (int S = 2; S <= 30; S++) {
        int p_sqrt = compute_penalty(PenaltyShape::SQRT, w, S);
        int p_lin = compute_penalty(PenaltyShape::LINEAR, w, S);
        int p_sup = compute_penalty(PenaltyShape::SUPERLINEAR, w, S);
        CHECK(p_sqrt <= p_lin, "sqrt <= linear");
        CHECK(p_lin <= p_sup, "linear <= superlinear");
    }
    std::cout << "  test_ordering_sqrt_lt_linear_lt_superlinear: PASSED" << std::endl;
}

// ============================================================
// Tests: sensitivity analysis
// ============================================================

void test_penalty_ratio_to_distance() {
    // Key safety check: penalty should not exceed typical path distance.
    // Typical warehouse path = 10-30 steps. If penalty > path_distance,
    // agents will make absurd detours.
    //
    // Test: for S=10 (heavy congestion), check penalty < 15 (safety margin)
    float w = 0.3f;
    int S = 10;

    int p_sqrt = compute_penalty(PenaltyShape::SQRT, w, S);
    int p_lin = compute_penalty(PenaltyShape::LINEAR, w, S);
    int p_sup = compute_penalty(PenaltyShape::SUPERLINEAR, w, S);

    // sqrt(10)*0.3 ≈ 0.95 → 1
    CHECK(p_sqrt <= 2, "sqrt penalty at S=10 is small");
    // 10*0.3 = 3
    CHECK(p_lin <= 5, "linear penalty at S=10 is moderate");
    // 10*log2(11)*0.3 ≈ 10*3.46*0.3 ≈ 10.4 → 10
    CHECK(p_sup <= 15, "superlinear penalty at S=10 < path distance");

    // Extreme: S=20
    S = 20;
    p_sup = compute_penalty(PenaltyShape::SUPERLINEAR, w, S);
    // 20*log2(21)*0.3 ≈ 20*4.39*0.3 ≈ 26.4 → 26
    // This is getting close to path distance — may need lower weight
    CHECK(p_sup <= 30, "superlinear at S=20 still bounded");

    std::cout << "  test_penalty_ratio_to_distance: PASSED" << std::endl;
}

void test_discrimination_power() {
    // How well does each shape distinguish S=1 (light) from S=10 (heavy)?
    // Higher ratio = better discrimination.
    float w = 0.3f;

    // We need at least some nonzero at S=1 to compute ratio
    // At S=1: sqrt(1)*0.3=0.3→0, linear 0.3→0, superlinear 0.3*log2(2)=0.3→0
    // All round to 0 at S=1 with w=0.3.

    // Use S=3 (light) vs S=10 (heavy)
    int sqrt_3 = compute_penalty(PenaltyShape::SQRT, w, 3);
    int sqrt_10 = compute_penalty(PenaltyShape::SQRT, w, 10);
    int lin_3 = compute_penalty(PenaltyShape::LINEAR, w, 3);
    int lin_10 = compute_penalty(PenaltyShape::LINEAR, w, 10);
    int sup_3 = compute_penalty(PenaltyShape::SUPERLINEAR, w, 3);
    int sup_10 = compute_penalty(PenaltyShape::SUPERLINEAR, w, 10);

    // sqrt: sqrt(3)*0.3≈0.52→1, sqrt(10)*0.3≈0.95→1 → ratio=1.0
    // linear: 3*0.3=0.9→1, 10*0.3=3 → ratio=3.0
    // superlinear: 3*2*0.3=1.8→2, 10*3.46*0.3≈10.4→10 → ratio=5.0

    // linear and superlinear should have better discrimination
    // (sqrt compresses the range too much)
    if (sqrt_3 > 0 && lin_3 > 0 && sup_3 > 0) {
        float ratio_sqrt = static_cast<float>(sqrt_10) / static_cast<float>(sqrt_3);
        float ratio_lin = static_cast<float>(lin_10) / static_cast<float>(lin_3);
        float ratio_sup = static_cast<float>(sup_10) / static_cast<float>(sup_3);

        CHECK(ratio_lin >= ratio_sqrt, "linear discriminates >= sqrt");
        CHECK(ratio_sup >= ratio_lin, "superlinear discriminates >= linear");
    }

    std::cout << "  test_discrimination_power: PASSED" << std::endl;
}

void test_weight_sensitivity() {
    // For each shape, how does the penalty change with weight?
    // All shapes should scale linearly with weight.
    int S = 8;

    for (auto shape : {PenaltyShape::SQRT, PenaltyShape::LINEAR, PenaltyShape::SUPERLINEAR}) {
        int p_low = compute_penalty(shape, 0.1f, S);
        int p_mid = compute_penalty(shape, 0.3f, S);
        int p_high = compute_penalty(shape, 0.5f, S);
        CHECK(p_low <= p_mid, "w=0.1 <= w=0.3");
        CHECK(p_mid <= p_high, "w=0.3 <= w=0.5");
    }
    std::cout << "  test_weight_sensitivity: PASSED" << std::endl;
}

// ============================================================
// Tests: full cost interaction with original formula
// ============================================================

void test_full_cost_O0_visible() {
    // When O=0, only penalty term matters.
    // This is the key scenario: same-direction-only corridors.
    float w = 0.3f;
    for (auto shape : {PenaltyShape::SQRT, PenaltyShape::LINEAR, PenaltyShape::SUPERLINEAR}) {
        // S=0, O=0: cost = 0
        CHECK(full_cost(shape, w, 0, 0) == 0, "S=0,O=0 → 0");
        // S=5, O=0: cost = penalty only
        int fc = full_cost(shape, w, 5, 0);
        int pen = compute_penalty(shape, w, 5);
        CHECK(fc == pen, "O=0: cost = penalty");
        CHECK(fc > 0, "same-dir visible");
    }
    std::cout << "  test_full_cost_O0_visible: PASSED" << std::endl;
}

void test_full_cost_penalty_subordinate_to_contraflow() {
    // When O>0, (S+1)*O dominates. Penalty is secondary signal.
    float w = 0.3f;
    int S = 5, O = 5;
    int original = (S + 1) * O;  // = 30

    for (auto shape : {PenaltyShape::SQRT, PenaltyShape::LINEAR, PenaltyShape::SUPERLINEAR}) {
        int pen = compute_penalty(shape, w, S);
        int fc = full_cost(shape, w, S, O);
        CHECK(fc == original + pen, "full = original + penalty");
        // Penalty should be < 50% of original for moderate congestion
        CHECK(pen <= original / 2, "penalty < 50% of original when O>0");
    }
    std::cout << "  test_full_cost_penalty_subordinate_to_contraflow: PASSED" << std::endl;
}

// ============================================================
// Profile: print penalty profiles for manual inspection
// ============================================================

void print_penalty_profiles() {
    std::cout << std::endl << "--- Penalty Profiles (w=0.3) ---" << std::endl;
    std::cout << std::setw(4) << "S"
              << std::setw(8) << "sqrt"
              << std::setw(8) << "linear"
              << std::setw(10) << "superlin"
              << std::setw(10) << "orig(O=3)"
              << std::endl;
    std::cout << std::string(40, '-') << std::endl;

    float w = 0.3f;
    for (int S = 0; S <= 20; S++) {
        int p_sqrt = compute_penalty(PenaltyShape::SQRT, w, S);
        int p_lin = compute_penalty(PenaltyShape::LINEAR, w, S);
        int p_sup = compute_penalty(PenaltyShape::SUPERLINEAR, w, S);
        int orig = (S + 1) * 3;  // O=3 for reference

        std::cout << std::setw(4) << S
                  << std::setw(8) << p_sqrt
                  << std::setw(8) << p_lin
                  << std::setw(10) << p_sup
                  << std::setw(10) << orig
                  << std::endl;
    }
}

// ============================================================
// Main
// ============================================================

int main() {
    std::cout << "=== S Penalty Ablation Tests (Phase 3) ===" << std::endl;

    std::cout << std::endl << "--- Properties ---" << std::endl;
    test_all_shapes_zero_at_S0();
    test_all_shapes_zero_when_disabled();
    test_monotonicity();
    test_ordering_sqrt_lt_linear_lt_superlinear();

    std::cout << std::endl << "--- Sensitivity ---" << std::endl;
    test_penalty_ratio_to_distance();
    test_discrimination_power();
    test_weight_sensitivity();

    std::cout << std::endl << "--- Full cost ---" << std::endl;
    test_full_cost_O0_visible();
    test_full_cost_penalty_subordinate_to_contraflow();

    print_penalty_profiles();

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total
              << " tests PASSED." << std::endl;
    return 0;
}

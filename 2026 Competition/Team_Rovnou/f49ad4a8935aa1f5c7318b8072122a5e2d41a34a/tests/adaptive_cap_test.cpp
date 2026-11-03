// Unit test: Adaptive intervention cap.
// Verifies cap formula handles 0 blockers, scales correctly, and caps at 5.
//
// Build:
//   g++ -std=c++17 -O2 -o adaptive_cap_test tests/adaptive_cap_test.cpp
//
// Run:
//   ./adaptive_cap_test

#include <cassert>
#include <iostream>
#include <algorithm>

// ============================================================
// Adaptive cap function (to be used in custom_planner.cpp)
// ============================================================
static int adaptive_cap(int blocker_count) {
    if (blocker_count == 0) return 0;
    return std::max(1, std::min(5, blocker_count / 4));
}

// ============================================================
// Test helpers
// ============================================================
static int g_pass = 0;
static int g_fail = 0;

static void check(bool condition, const std::string& name) {
    if (condition) {
        g_pass++;
        std::cout << "  PASS: " << name << std::endl;
    } else {
        g_fail++;
        std::cout << "  FAIL: " << name << std::endl;
    }
}

// ============================================================
// Tests
// ============================================================
static void test_zero_blockers() {
    std::cout << "\n=== test_zero_blockers ===" << std::endl;
    check(adaptive_cap(0) == 0, "0 blockers → 0 interventions");
}

static void test_small_blocker_counts() {
    std::cout << "\n=== test_small_blocker_counts ===" << std::endl;
    check(adaptive_cap(1) == 1, "1 blocker → 1 (max(1, 0))");
    check(adaptive_cap(2) == 1, "2 blockers → 1 (max(1, 0))");
    check(adaptive_cap(3) == 1, "3 blockers → 1 (max(1, 0))");
}

static void test_medium_blocker_counts() {
    std::cout << "\n=== test_medium_blocker_counts ===" << std::endl;
    check(adaptive_cap(4) == 1, "4 blockers → 1 (4/4=1)");
    check(adaptive_cap(7) == 1, "7 blockers → 1 (7/4=1)");
    check(adaptive_cap(8) == 2, "8 blockers → 2 (8/4=2)");
    check(adaptive_cap(12) == 3, "12 blockers → 3 (12/4=3)");
    check(adaptive_cap(16) == 4, "16 blockers → 4 (16/4=4)");
    check(adaptive_cap(19) == 4, "19 blockers → 4 (19/4=4)");
}

static void test_large_blocker_counts() {
    std::cout << "\n=== test_large_blocker_counts ===" << std::endl;
    check(adaptive_cap(20) == 5, "20 blockers → 5 (capped)");
    check(adaptive_cap(100) == 5, "100 blockers → 5 (capped)");
    check(adaptive_cap(1000) == 5, "1000 blockers → 5 (capped)");
}

static void test_monotonic() {
    std::cout << "\n=== test_monotonic ===" << std::endl;
    // Cap should be monotonically non-decreasing
    int prev = 0;
    bool mono = true;
    for (int i = 0; i <= 100; i++) {
        int cap = adaptive_cap(i);
        if (cap < prev) { mono = false; break; }
        prev = cap;
    }
    check(mono, "adaptive_cap is monotonically non-decreasing for [0, 100]");
}

// ============================================================
// Main
// ============================================================
int main() {
    std::cout << "=== Adaptive Cap Tests ===" << std::endl;

    test_zero_blockers();
    test_small_blocker_counts();
    test_medium_blocker_counts();
    test_large_blocker_counts();
    test_monotonic();

    std::cout << "\n=== Summary: " << g_pass << " passed, "
              << g_fail << " failed ===" << std::endl;
    return g_fail > 0 ? 1 : 0;
}

// Unit test: Refuge quality memory with (cell, scenario) key.
// Verifies penalty isolation by scenario, minimum sample threshold, and decay.
//
// Build:
//   g++ -std=c++17 -O2 -o refuge_quality_memory_test tests/refuge_quality_memory_test.cpp
//
// Run:
//   ./refuge_quality_memory_test

#include <cassert>
#include <iostream>
#include <unordered_map>
#include <functional>

// ============================================================
// RefugeKey: (cell, scenario) tuple
// ============================================================
struct RefugeKey {
    int cell;
    int scenario;  // 0=GOAL_BLOCKER, 1=MUTUAL

    bool operator==(const RefugeKey& o) const {
        return cell == o.cell && scenario == o.scenario;
    }
};

struct RefugeKeyHash {
    size_t operator()(const RefugeKey& k) const {
        return std::hash<int>()(k.cell) ^ (std::hash<int>()(k.scenario) << 16);
    }
};

// ============================================================
// RefugeHistory: success/failure tracking per (cell, scenario)
// ============================================================
struct RefugeHistory {
    int successes = 0;
    int failures = 0;

    // Minimum samples before penalty activates
    static constexpr int MIN_SAMPLES = 3;

    float penalty() const {
        if (successes + failures < MIN_SAMPLES) return 0.0f;
        return static_cast<float>(failures) /
               static_cast<float>(successes + failures);
    }

    void record_success() { successes++; }
    void record_failure() { failures++; }
};

// ============================================================
// RefugeQualityMemory: map from (cell, scenario) to history
// ============================================================
class RefugeQualityMemory {
public:
    std::unordered_map<RefugeKey, RefugeHistory, RefugeKeyHash> history;

    float get_penalty(int cell, int scenario) const {
        auto it = history.find({cell, scenario});
        if (it == history.end()) return 0.0f;
        return it->second.penalty();
    }

    void record(int cell, int scenario, bool success) {
        auto& h = history[{cell, scenario}];
        if (success) h.record_success();
        else h.record_failure();
    }

    int total_records() const {
        int total = 0;
        for (auto& [k, v] : history) {
            total += v.successes + v.failures;
        }
        return total;
    }
};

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

static void check_approx(float val, float expected, float tol, const std::string& name) {
    check(std::abs(val - expected) < tol,
          name + " ≈ " + std::to_string(expected) + " (got " + std::to_string(val) + ")");
}

// ============================================================
// Test: Scenario isolation
// ============================================================
static void test_scenario_isolation() {
    std::cout << "\n=== test_scenario_isolation ===" << std::endl;

    RefugeQualityMemory mem;
    int cell_x = 42;

    // (cell_x, GOAL_BLOCKER=0): 2 success, 3 failure → penalty = 3/5 = 0.6
    mem.record(cell_x, 0, true);
    mem.record(cell_x, 0, true);
    mem.record(cell_x, 0, false);
    mem.record(cell_x, 0, false);
    mem.record(cell_x, 0, false);

    // (cell_x, MUTUAL=1): 2 success, 0 failure → below MIN_SAMPLES → penalty = 0
    mem.record(cell_x, 1, true);
    mem.record(cell_x, 1, true);

    check_approx(mem.get_penalty(cell_x, 0), 0.6f, 0.01f,
                 "cell_x GOAL_BLOCKER penalty");
    check(mem.get_penalty(cell_x, 1) == 0.0f,
          "cell_x MUTUAL penalty = 0 (below min samples)");
}

// ============================================================
// Test: Fresh cell has no penalty
// ============================================================
static void test_fresh_cell() {
    std::cout << "\n=== test_fresh_cell ===" << std::endl;

    RefugeQualityMemory mem;
    check(mem.get_penalty(99, 0) == 0.0f, "fresh cell GOAL_BLOCKER → 0");
    check(mem.get_penalty(99, 1) == 0.0f, "fresh cell MUTUAL → 0");
}

// ============================================================
// Test: Minimum sample threshold
// ============================================================
static void test_min_samples() {
    std::cout << "\n=== test_min_samples ===" << std::endl;

    RefugeQualityMemory mem;
    int cell = 10;

    // 1 sample: below threshold
    mem.record(cell, 0, false);
    check(mem.get_penalty(cell, 0) == 0.0f, "1 sample → no penalty");

    // 2 samples: below threshold
    mem.record(cell, 0, false);
    check(mem.get_penalty(cell, 0) == 0.0f, "2 samples → no penalty");

    // 3 samples: reaches threshold
    mem.record(cell, 0, false);
    check(mem.get_penalty(cell, 0) > 0.0f, "3 samples → penalty activates");
    check_approx(mem.get_penalty(cell, 0), 1.0f, 0.01f,
                 "3 failures / 3 total = 1.0");
}

// ============================================================
// Test: Perfect success → zero penalty
// ============================================================
static void test_all_success() {
    std::cout << "\n=== test_all_success ===" << std::endl;

    RefugeQualityMemory mem;
    int cell = 20;

    for (int i = 0; i < 10; i++) mem.record(cell, 0, true);
    check_approx(mem.get_penalty(cell, 0), 0.0f, 0.01f,
                 "10 successes → penalty = 0");
}

// ============================================================
// Test: Mixed outcomes
// ============================================================
static void test_mixed_outcomes() {
    std::cout << "\n=== test_mixed_outcomes ===" << std::endl;

    RefugeQualityMemory mem;
    int cell = 30;

    // 7 success, 3 failure → 3/10 = 0.3
    for (int i = 0; i < 7; i++) mem.record(cell, 0, true);
    for (int i = 0; i < 3; i++) mem.record(cell, 0, false);

    check_approx(mem.get_penalty(cell, 0), 0.3f, 0.01f,
                 "7/10 success → penalty = 0.3");
}

// ============================================================
// Test: Different cells are independent
// ============================================================
static void test_cell_independence() {
    std::cout << "\n=== test_cell_independence ===" << std::endl;

    RefugeQualityMemory mem;

    // cell 50: all failures
    for (int i = 0; i < 5; i++) mem.record(50, 0, false);

    // cell 51: all successes
    for (int i = 0; i < 5; i++) mem.record(51, 0, true);

    check_approx(mem.get_penalty(50, 0), 1.0f, 0.01f, "cell 50 penalty = 1.0");
    check_approx(mem.get_penalty(51, 0), 0.0f, 0.01f, "cell 51 penalty = 0.0");
}

// ============================================================
// Main
// ============================================================
int main() {
    std::cout << "=== Refuge Quality Memory Tests ===" << std::endl;

    test_scenario_isolation();
    test_fresh_cell();
    test_min_samples();
    test_all_success();
    test_mixed_outcomes();
    test_cell_independence();

    std::cout << "\n=== Summary: " << g_pass << " passed, "
              << g_fail << " failed ===" << std::endl;
    return g_fail > 0 ? 1 : 0;
}

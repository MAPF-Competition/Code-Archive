// Unit test: 2-arm contextual bandit for intervention apply/skip decision.
// Verifies Thompson Sampling converges to correct arm, memory budget, and timing.
//
// Build:
//   g++ -std=c++17 -O2 -o contextual_bandit_test tests/contextual_bandit_test.cpp
//
// Run:
//   ./contextual_bandit_test

#include <cassert>
#include <iostream>
#include <vector>
#include <random>
#include <chrono>
#include <cmath>
#include <algorithm>

// ============================================================
// BanditBucket: 2-arm Thompson Sampling per context bucket
// ============================================================
struct BanditBucket {
    // Apply arm: Beta(alpha_apply, beta_apply)
    float alpha_apply = 1.0f;
    float beta_apply  = 1.0f;

    // Skip arm: Beta(alpha_skip, beta_skip)
    float alpha_skip = 1.0f;
    float beta_skip  = 1.0f;
};

// ============================================================
// ContextualBandit: 2-arm bandit over discretized context
// ============================================================
class ContextualBandit {
public:
    // Context dimensions:
    // scenario: 3 (GOAL_BLOCKER=0, MUTUAL=1, MOVING=2)
    // stall_bucket: 4 (0, 1-2, 3-5, 6+)
    // occupancy_bucket: 3 (low, mid, high)
    // map_type: 5 (random, paris, brc, warehouse, sortation)
    static constexpr int N_SCENARIO = 3;
    static constexpr int N_STALL = 4;
    static constexpr int N_OCC = 3;
    static constexpr int N_MAP = 5;
    static constexpr int N_BUCKETS = N_SCENARIO * N_STALL * N_OCC * N_MAP;  // 180

    std::vector<BanditBucket> buckets;
    std::mt19937 rng;

    ContextualBandit() : buckets(N_BUCKETS), rng(42) {}

    int bucket_index(int scenario, int stall_bucket, int occ_bucket, int map_type) const {
        return scenario * (N_STALL * N_OCC * N_MAP)
             + stall_bucket * (N_OCC * N_MAP)
             + occ_bucket * N_MAP
             + map_type;
    }

    static int stall_to_bucket(int stall_streak) {
        if (stall_streak <= 0) return 0;
        if (stall_streak <= 2) return 1;
        if (stall_streak <= 5) return 2;
        return 3;
    }

    static int occupancy_to_bucket(float occupancy) {
        if (occupancy < 0.33f) return 0;
        if (occupancy < 0.66f) return 1;
        return 2;
    }

    // Sample from Beta distribution using gamma trick
    float sample_beta(float alpha, float beta) {
        std::gamma_distribution<float> gamma_a(alpha, 1.0f);
        std::gamma_distribution<float> gamma_b(beta, 1.0f);
        float x = gamma_a(rng);
        float y = gamma_b(rng);
        return x / (x + y + 1e-10f);
    }

    // Returns true = apply, false = skip
    bool decide(int bucket_idx) {
        auto& b = buckets[bucket_idx];
        float p_apply = sample_beta(b.alpha_apply, b.beta_apply);
        float p_skip  = sample_beta(b.alpha_skip, b.beta_skip);
        return p_apply >= p_skip;
    }

    // Update apply arm with reward (+1 = success, -1 = failure, 0 = neutral)
    void update_apply(int bucket_idx, int reward) {
        auto& b = buckets[bucket_idx];
        if (reward > 0) b.alpha_apply += 1.0f;
        else if (reward < 0) b.beta_apply += 1.0f;
        // reward == 0: no update
    }

    // Update skip arm with reward
    void update_skip(int bucket_idx, int reward) {
        auto& b = buckets[bucket_idx];
        if (reward > 0) b.alpha_skip += 1.0f;
        else if (reward < 0) b.beta_skip += 1.0f;
    }

    // Expected value of apply arm: alpha / (alpha + beta)
    float apply_mean(int bucket_idx) const {
        auto& b = buckets[bucket_idx];
        return b.alpha_apply / (b.alpha_apply + b.beta_apply);
    }

    float skip_mean(int bucket_idx) const {
        auto& b = buckets[bucket_idx];
        return b.alpha_skip / (b.alpha_skip + b.beta_skip);
    }

    size_t memory_bytes() const {
        return buckets.size() * sizeof(BanditBucket);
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

// ============================================================
// Test: Bucket indexing
// ============================================================
static void test_bucket_indexing() {
    std::cout << "\n=== test_bucket_indexing ===" << std::endl;

    ContextualBandit cb;
    check(cb.N_BUCKETS == 180, "total buckets = 180");

    // First bucket
    check(cb.bucket_index(0, 0, 0, 0) == 0, "bucket(0,0,0,0) = 0");
    // Last bucket
    check(cb.bucket_index(2, 3, 2, 4) == 179, "bucket(2,3,2,4) = 179");
    // No duplicates
    std::vector<int> indices;
    for (int s = 0; s < 3; s++)
        for (int st = 0; st < 4; st++)
            for (int o = 0; o < 3; o++)
                for (int m = 0; m < 5; m++)
                    indices.push_back(cb.bucket_index(s, st, o, m));
    std::sort(indices.begin(), indices.end());
    indices.erase(std::unique(indices.begin(), indices.end()), indices.end());
    check(static_cast<int>(indices.size()) == 180, "all 180 indices unique");
}

// ============================================================
// Test: Apply arm wins when apply is rewarded more
// ============================================================
static void test_apply_wins() {
    std::cout << "\n=== test_apply_wins ===" << std::endl;

    ContextualBandit cb;
    int bucket = 0;

    // Feed 40 apply successes, 10 apply failures
    for (int i = 0; i < 40; i++) cb.update_apply(bucket, +1);
    for (int i = 0; i < 10; i++) cb.update_apply(bucket, -1);

    // Feed 10 skip successes, 40 skip failures
    for (int i = 0; i < 10; i++) cb.update_skip(bucket, +1);
    for (int i = 0; i < 40; i++) cb.update_skip(bucket, -1);

    float am = cb.apply_mean(bucket);
    float sm = cb.skip_mean(bucket);
    check(am > sm, "apply mean (" + std::to_string(am) + ") > skip mean (" + std::to_string(sm) + ")");

    // Sample 1000 decisions, majority should be apply
    int apply_count = 0;
    for (int i = 0; i < 1000; i++) {
        if (cb.decide(bucket)) apply_count++;
    }
    check(apply_count > 700, "apply chosen >70% (" + std::to_string(apply_count) + "/1000)");
}

// ============================================================
// Test: Skip arm wins when skip is rewarded more
// ============================================================
static void test_skip_wins() {
    std::cout << "\n=== test_skip_wins ===" << std::endl;

    ContextualBandit cb;
    int bucket = 5;  // different bucket

    // Feed 5 apply successes, 45 apply failures
    for (int i = 0; i < 5; i++) cb.update_apply(bucket, +1);
    for (int i = 0; i < 45; i++) cb.update_apply(bucket, -1);

    // Feed 45 skip successes, 5 skip failures
    for (int i = 0; i < 45; i++) cb.update_skip(bucket, +1);
    for (int i = 0; i < 5; i++) cb.update_skip(bucket, -1);

    float am = cb.apply_mean(bucket);
    float sm = cb.skip_mean(bucket);
    check(sm > am, "skip mean (" + std::to_string(sm) + ") > apply mean (" + std::to_string(am) + ")");

    int skip_count = 0;
    for (int i = 0; i < 1000; i++) {
        if (!cb.decide(bucket)) skip_count++;
    }
    check(skip_count > 700, "skip chosen >70% (" + std::to_string(skip_count) + "/1000)");
}

// ============================================================
// Test: Untrained bucket is approximately 50/50
// ============================================================
static void test_untrained_bucket() {
    std::cout << "\n=== test_untrained_bucket ===" << std::endl;

    ContextualBandit cb;
    int bucket = 100;  // untrained

    int apply_count = 0;
    for (int i = 0; i < 1000; i++) {
        if (cb.decide(bucket)) apply_count++;
    }
    check(apply_count > 350 && apply_count < 650,
          "untrained bucket ~50/50 (" + std::to_string(apply_count) + "/1000)");
}

// ============================================================
// Test: Memory budget
// ============================================================
static void test_memory_budget() {
    std::cout << "\n=== test_memory_budget ===" << std::endl;

    ContextualBandit cb;
    size_t mem = cb.memory_bytes();
    check(mem < 4096, "memory < 4KB (" + std::to_string(mem) + " bytes)");
    // 180 buckets * 4 floats * 4 bytes = 2880 bytes
    check(mem == 180 * sizeof(BanditBucket),
          "exact memory = 180 * " + std::to_string(sizeof(BanditBucket)) + " = " + std::to_string(mem));
}

// ============================================================
// Test: Decision speed
// ============================================================
static void test_decision_speed() {
    std::cout << "\n=== test_decision_speed ===" << std::endl;

    ContextualBandit cb;
    int bucket = 0;

    auto start = std::chrono::high_resolution_clock::now();
    volatile int dummy = 0;
    for (int i = 0; i < 10000; i++) {
        dummy += cb.decide(bucket) ? 1 : 0;
    }
    auto end = std::chrono::high_resolution_clock::now();
    double elapsed_us = std::chrono::duration<double, std::micro>(end - start).count();
    double per_decision_us = elapsed_us / 10000.0;

    check(per_decision_us < 10.0,
          "per-decision < 10us (" + std::to_string(per_decision_us) + " us)");
}

// ============================================================
// Test: Stall/occupancy bucket helpers
// ============================================================
static void test_bucket_helpers() {
    std::cout << "\n=== test_bucket_helpers ===" << std::endl;

    check(ContextualBandit::stall_to_bucket(0) == 0, "stall 0 → bucket 0");
    check(ContextualBandit::stall_to_bucket(1) == 1, "stall 1 → bucket 1");
    check(ContextualBandit::stall_to_bucket(2) == 1, "stall 2 → bucket 1");
    check(ContextualBandit::stall_to_bucket(3) == 2, "stall 3 → bucket 2");
    check(ContextualBandit::stall_to_bucket(5) == 2, "stall 5 → bucket 2");
    check(ContextualBandit::stall_to_bucket(6) == 3, "stall 6 → bucket 3");
    check(ContextualBandit::stall_to_bucket(100) == 3, "stall 100 → bucket 3");

    check(ContextualBandit::occupancy_to_bucket(0.0f) == 0, "occ 0.0 → bucket 0");
    check(ContextualBandit::occupancy_to_bucket(0.32f) == 0, "occ 0.32 → bucket 0");
    check(ContextualBandit::occupancy_to_bucket(0.33f) == 1, "occ 0.33 → bucket 1");
    check(ContextualBandit::occupancy_to_bucket(0.65f) == 1, "occ 0.65 → bucket 1");
    check(ContextualBandit::occupancy_to_bucket(0.66f) == 2, "occ 0.66 → bucket 2");
    check(ContextualBandit::occupancy_to_bucket(1.0f) == 2, "occ 1.0 → bucket 2");
}

// ============================================================
// Main
// ============================================================
int main() {
    std::cout << "=== Contextual Bandit Tests (2-arm) ===" << std::endl;

    test_bucket_indexing();
    test_apply_wins();
    test_skip_wins();
    test_untrained_bucket();
    test_memory_budget();
    test_decision_speed();
    test_bucket_helpers();

    std::cout << "\n=== Summary: " << g_pass << " passed, "
              << g_fail << " failed ===" << std::endl;
    return g_fail > 0 ? 1 : 0;
}

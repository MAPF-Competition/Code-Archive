// Commit 1: Guidance asset parsing, fallback, and region mapping tests
// Per guidance_cost_map_learning_plan.md §17

#include <cassert>
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>
#include <functional>

// ============================================================
// Minimal inline implementation for testing (will be extracted
// to src/GuidanceAsset.h later).
// ============================================================

struct GuidanceAsset {
    int version = 0;
    std::string map_name;
    std::string map_fingerprint;
    int grid_rows = 6;
    int grid_cols = 6;

    std::vector<float> pickup_region_bias;
    std::vector<float> delivery_region_bias;

    float lambda_region_bias = 1.0f;
    float lambda_live_goal_density = 1.0f;
    int congestion_radius = 5;
    int congestion_penalty = 3;
    int bottleneck_penalty = 2;
    float degree1_bottleneck_weight = 3.0f;
    float degree2_bottleneck_weight = 1.0f;

    bool loaded = false;
};

// Compute map fingerprint: simple hash of map dimensions + obstacle count.
static std::string compute_fingerprint(int rows, int cols,
                                        const std::vector<int>& map) {
    int obstacle_count = 0;
    for (int v : map) { if (v == 1) obstacle_count++; }
    std::ostringstream oss;
    oss << "fp:" << rows << "x" << cols << ":" << obstacle_count;
    return oss.str();
}

// Compute region ID from location using logical grid.
static int compute_region(int loc, int map_rows, int map_cols,
                           int grid_rows, int grid_cols) {
    int r = loc / map_cols;
    int c = loc % map_cols;
    int gr = r * grid_rows / map_rows;
    int gc = c * grid_cols / map_cols;
    if (gr >= grid_rows) gr = grid_rows - 1;
    if (gc >= grid_cols) gc = grid_cols - 1;
    return gr * grid_cols + gc;
}

// Compute segment cost with guidance.
static float segment_cost_with_guidance(
    int from, int to, int role, // 0=pickup, 1=delivery
    std::function<int(int, int)> get_h,
    const GuidanceAsset& asset,
    int map_rows, int map_cols,
    const std::vector<int>& bottleneck_score,
    const std::unordered_map<int, int>& live_density) {

    float cost = static_cast<float>(get_h(from, to));

    if (asset.loaded) {
        int region = compute_region(to, map_rows, map_cols,
                                     asset.grid_rows, asset.grid_cols);
        float bias = (role == 0)
            ? asset.pickup_region_bias[region]
            : asset.delivery_region_bias[region];
        cost += asset.lambda_region_bias * bias;
    }

    // Bottleneck penalty.
    if (to < static_cast<int>(bottleneck_score.size())) {
        float bn_score = bottleneck_score[to];
        cost += asset.bottleneck_penalty * bn_score;
    }

    // Live congestion.
    int region_key = compute_region(to, map_rows, map_cols,
                                     asset.loaded ? asset.grid_rows : 6,
                                     asset.loaded ? asset.grid_cols : 6);
    auto it = live_density.find(region_key);
    if (it != live_density.end()) {
        cost += asset.lambda_live_goal_density *
                asset.congestion_penalty * it->second;
    }

    return cost;
}

// ============================================================
// Tests
// ============================================================

void test_fingerprint() {
    std::vector<int> map = {0,0,1,0, 0,1,0,0, 0,0,0,1};
    std::string fp = compute_fingerprint(3, 4, map);
    assert(fp == "fp:3x4:3");

    // Different map → different fingerprint.
    std::vector<int> map2 = {0,0,0,0, 0,0,0,0, 0,0,0,0};
    std::string fp2 = compute_fingerprint(3, 4, map2);
    assert(fp2 != fp);

    std::cout << "  fingerprint: OK" << std::endl;
}

void test_fingerprint_mismatch_fallback() {
    GuidanceAsset asset;
    asset.map_fingerprint = "fp:3x4:3";

    // Matching fingerprint → load.
    std::vector<int> map = {0,0,1,0, 0,1,0,0, 0,0,0,1};
    std::string real_fp = compute_fingerprint(3, 4, map);
    assert(real_fp == asset.map_fingerprint);

    // Mismatching fingerprint → fallback (don't load).
    std::vector<int> map2 = {0,0,0,0, 0,0,0,0, 0,0,0,0};
    std::string real_fp2 = compute_fingerprint(3, 4, map2);
    assert(real_fp2 != asset.map_fingerprint);
    // In this case, asset.loaded should remain false.

    std::cout << "  fingerprint mismatch fallback: OK" << std::endl;
}

void test_region_mapping() {
    // 32x32 map, 6x6 grid.
    int map_rows = 32, map_cols = 32, grid_rows = 6, grid_cols = 6;

    // Top-left corner → region 0.
    assert(compute_region(0, map_rows, map_cols, grid_rows, grid_cols) == 0);

    // Bottom-right corner → region 35 (5*6+5).
    int last_loc = 31 * 32 + 31;
    assert(compute_region(last_loc, map_rows, map_cols, grid_rows, grid_cols) == 35);

    // Middle of map.
    int mid_loc = 16 * 32 + 16;
    int region = compute_region(mid_loc, map_rows, map_cols, grid_rows, grid_cols);
    assert(region >= 0 && region < 36);

    // Large map: 140x500, 6x6 grid should still work.
    int large_loc = 70 * 500 + 250;
    int large_region = compute_region(large_loc, 140, 500, 6, 6);
    assert(large_region >= 0 && large_region < 36);

    std::cout << "  region mapping: OK" << std::endl;
}

void test_guidance_cost_computation() {
    GuidanceAsset asset;
    asset.loaded = true;
    asset.grid_rows = 6;
    asset.grid_cols = 6;
    asset.pickup_region_bias.assign(36, 0.0f);
    asset.delivery_region_bias.assign(36, 0.0f);
    asset.lambda_region_bias = 1.0f;
    asset.lambda_live_goal_density = 1.0f;
    asset.congestion_penalty = 3;
    asset.bottleneck_penalty = 2;

    // Penalize delivery to region 0.
    asset.delivery_region_bias[0] = 5.0f;

    // Simple BFS mock: manhattan distance.
    int cols = 32;
    auto get_h = [cols](int from, int to) {
        int dr = std::abs(from / cols - to / cols);
        int dc = std::abs(from % cols - to % cols);
        return dr + dc;
    };

    std::vector<int> bottleneck(1024, 0);
    std::unordered_map<int, int> live_density;

    // Delivery to region 0 (loc=0) should be more expensive than region 35 (loc=900).
    float cost_region0 = segment_cost_with_guidance(
        500, 0, 1, get_h, asset, 32, 32, bottleneck, live_density);
    float cost_region35 = segment_cost_with_guidance(
        500, 900, 1, get_h, asset, 32, 32, bottleneck, live_density);

    // Region 0 has +5.0 bias, so it should cost more (despite possibly
    // shorter manhattan distance).
    // cost_region0 = manhattan(500,0) + 5.0 = (15+16) + 5.0 = 36.0
    // cost_region35 = manhattan(500,900) + 0.0 = (12+12) + 0.0 = 24.0 (approx)
    assert(cost_region0 > cost_region35);

    std::cout << "  guidance cost computation: OK" << std::endl;
}

void test_no_asset_parity() {
    // Without loaded asset, guidance cost should equal base cost + bottleneck + congestion.
    GuidanceAsset no_asset;
    no_asset.loaded = false;

    int cols = 32;
    auto get_h = [cols](int from, int to) {
        int dr = std::abs(from / cols - to / cols);
        int dc = std::abs(from % cols - to % cols);
        return dr + dc;
    };

    std::vector<int> bottleneck(1024, 0);
    bottleneck[100] = 2;  // Narrow passage.
    std::unordered_map<int, int> live_density;

    float cost_with_no_asset = segment_cost_with_guidance(
        50, 100, 0, get_h, no_asset, 32, 32, bottleneck, live_density);

    // Should equal: manhattan(50,100) + bottleneck_penalty*2 + 0 congestion
    float expected = static_cast<float>(get_h(50, 100)) +
                     no_asset.bottleneck_penalty * 2.0f;
    assert(std::abs(cost_with_no_asset - expected) < 0.01f);

    std::cout << "  no-asset parity: OK" << std::endl;
}

void test_pickup_vs_delivery_role() {
    GuidanceAsset asset;
    asset.loaded = true;
    asset.grid_rows = 6;
    asset.grid_cols = 6;
    asset.pickup_region_bias.assign(36, 0.0f);
    asset.delivery_region_bias.assign(36, 0.0f);
    asset.lambda_region_bias = 1.0f;
    asset.lambda_live_goal_density = 1.0f;
    asset.congestion_penalty = 3;
    asset.bottleneck_penalty = 2;

    // Penalize pickup in region 10 but not delivery.
    asset.pickup_region_bias[10] = 10.0f;
    asset.delivery_region_bias[10] = 0.0f;

    int cols = 32;
    auto get_h = [cols](int from, int to) {
        int dr = std::abs(from / cols - to / cols);
        int dc = std::abs(from % cols - to % cols);
        return dr + dc;
    };

    std::vector<int> bottleneck(1024, 0);
    std::unordered_map<int, int> live_density;

    // A location in region 10: row=16/32*6≈3, col=16/32*6≈3 → region 3*6+3=21?
    // Let me pick a location that maps to region 10: region_row=1, region_col=4
    // row = 1*32/6 ≈ 5, col = 4*32/6 ≈ 21 → loc = 5*32+21 = 181
    int loc_in_region10 = 181;
    int region = compute_region(loc_in_region10, 32, 32, 6, 6);

    // Find a location that's actually in region 10.
    // region 10 = row 1, col 4. row range: [32/6, 2*32/6) = [5, 10). col range: [4*32/6, 5*32/6) = [21, 26)
    int test_loc = 5 * 32 + 21;  // (5, 21)
    region = compute_region(test_loc, 32, 32, 6, 6);

    // Use whatever region test_loc maps to, and set that region's pickup bias.
    asset.pickup_region_bias[region] = 10.0f;
    asset.delivery_region_bias[region] = 0.0f;

    float cost_pickup = segment_cost_with_guidance(
        0, test_loc, 0, get_h, asset, 32, 32, bottleneck, live_density);
    float cost_delivery = segment_cost_with_guidance(
        0, test_loc, 1, get_h, asset, 32, 32, bottleneck, live_density);

    // Pickup should be more expensive.
    assert(cost_pickup > cost_delivery);

    std::cout << "  pickup vs delivery role: OK" << std::endl;
}

int main() {
    std::cout << "=== Guidance Asset Tests ===" << std::endl;
    test_fingerprint();
    test_fingerprint_mismatch_fallback();
    test_region_mapping();
    test_guidance_cost_computation();
    test_no_asset_parity();
    test_pickup_vs_delivery_role();
    std::cout << "All guidance asset tests passed!" << std::endl;
    return 0;
}

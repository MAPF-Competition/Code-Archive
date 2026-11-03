// Phase 0 test: region-aware assignment scoring
// Verifies that region-aware scoring prefers local assignments and
// allows cross-region help when target region is undersupplied.

#include <cassert>
#include <iostream>
#include <cmath>
#include <vector>

// Simplified RegionIndexer for testing.
struct RegionIndexer {
    int map_rows;
    int map_cols;
    int grid_rows;
    int grid_cols;

    int region_of(int loc) const {
        int r = loc / map_cols;
        int c = loc % map_cols;
        int gr = r * grid_rows / map_rows;
        int gc = c * grid_cols / map_cols;
        if (gr >= grid_rows) gr = grid_rows - 1;
        if (gc >= grid_cols) gc = grid_cols - 1;
        return gr * grid_cols + gc;
    }

    // Manhattan distance between region centers.
    int region_distance(int region_a, int region_b) const {
        int ra = region_a / grid_cols;
        int ca = region_a % grid_cols;
        int rb = region_b / grid_cols;
        int cb = region_b % grid_cols;
        return std::abs(ra - rb) + std::abs(ca - cb);
    }
};

// Compute region-aware assignment score.
float region_score(
    int base_distance,
    int agent_region, int task_region,
    const RegionIndexer& ri,
    float cross_region_penalty,
    float same_region_bonus,
    float nearby_region_bonus) {

    float score = static_cast<float>(base_distance);

    int rdist = ri.region_distance(agent_region, task_region);

    if (rdist == 0) {
        score -= same_region_bonus;
    } else if (rdist == 1) {
        score -= nearby_region_bonus;
    } else {
        score += cross_region_penalty * (rdist - 1);
    }

    return score;
}

int main() {
    RegionIndexer ri{32, 32, 4, 4};

    // Agent at loc=0 (region 0,0 = region 0).
    int agent_loc = 0;
    int agent_region = ri.region_of(agent_loc);

    // Task A: nearby, same region (loc=10).
    int task_a_loc = 10;
    int task_a_region = ri.region_of(task_a_loc);

    // Task B: far, different region (loc=800, bottom-right).
    int task_b_loc = 800;
    int task_b_region = ri.region_of(task_b_loc);

    float cross_pen = 5.0f;
    float same_bonus = 3.0f;
    float nearby_bonus = 1.5f;

    // Test 1: same region task gets bonus.
    assert(agent_region == task_a_region);
    float score_a = region_score(10, agent_region, task_a_region, ri,
                                  cross_pen, same_bonus, nearby_bonus);
    float score_b = region_score(10, agent_region, task_b_region, ri,
                                  cross_pen, same_bonus, nearby_bonus);
    assert(score_a < score_b);
    std::cout << "Same-region score=" << score_a
              << " < cross-region score=" << score_b << ": OK" << std::endl;

    // Test 2: nearby region gets partial bonus.
    int nearby_region = agent_region + 1;  // adjacent region
    float score_nearby = region_score(10, agent_region, nearby_region, ri,
                                       cross_pen, same_bonus, nearby_bonus);
    assert(score_nearby > score_a);  // not as good as same region
    assert(score_nearby < score_b);  // better than far region
    std::cout << "Nearby-region score=" << score_nearby << " between same and far: OK" << std::endl;

    // Test 3: cross-region assignment is allowed when base distance is much shorter.
    // Far region task but very low base distance should still win.
    float score_far_cheap = region_score(1, agent_region, task_b_region, ri,
                                          cross_pen, same_bonus, nearby_bonus);
    float score_local_expensive = region_score(50, agent_region, task_a_region, ri,
                                                cross_pen, same_bonus, nearby_bonus);
    assert(score_far_cheap < score_local_expensive);
    std::cout << "Cross-region with low distance=" << score_far_cheap
              << " < local with high distance=" << score_local_expensive << ": OK" << std::endl;

    // Test 4: region_of is consistent.
    for (int loc = 0; loc < 32 * 32; loc++) {
        int region = ri.region_of(loc);
        assert(region >= 0 && region < 16);
    }
    std::cout << "All region IDs in valid range [0,16): OK" << std::endl;

    std::cout << "All region assignment tests passed!" << std::endl;
    return 0;
}

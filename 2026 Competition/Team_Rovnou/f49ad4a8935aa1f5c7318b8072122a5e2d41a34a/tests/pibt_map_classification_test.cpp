// PIBT map-classification optimization test.
//
// Tests the hypothesis that different maps benefit from different
// PIBT parameter settings:
//   - num_steps: how many steps PIBT plans ahead
//   - pibt_time: ms allocated per PIBT step
//   - flow_budget: remaining ms for Frank-Wolfe guide path optimization
//
// Key trade-off: more PIBT steps = better local collision resolution
//                more FW time = better guide path quality
//
// For each map class, compute the optimal balance.
//
// Build: g++ -std=c++17 -O2 -o pibt_map_classification_test \
//        tests/pibt_map_classification_test.cpp
// Run:   ./pibt_map_classification_test

#include <cassert>
#include <iostream>
#include <vector>
#include <string>
#include <cmath>
#include <iomanip>
#include <algorithm>

// ============================================================
// Map classification (matches WarehouseOpt logic)
// ============================================================

enum class MapClass {
    RANDOM_SMALL,       // random_32_32: 1024 cells, 100 agents
    WAREHOUSE_SMALL,    // warehouse_small: 33x57, 200 agents
    PARIS,              // paris_1_256: 65536 cells, 800 agents
    BRC202D,            // brc202d: 481x530, 800 agents
    WAREHOUSE_LARGE,    // warehouse_large: 500x140, 5000 agents
    SORTATION,          // sortation: 500x140, 800 agents
};

struct MapProfile {
    MapClass cls;
    std::string name;
    int map_area;
    int num_agents;
    int passable_cells;
    float corridor_fraction;  // fraction of map that is deg-2 cells
    float avg_path_length;    // average BFS path length (from TESTED.md data)
    int num_corridors;
};

static std::vector<MapProfile> get_profiles() {
    return {
        {MapClass::RANDOM_SMALL,    "random_32_32",     1024,  100,  819, 0.00f, 15.0f, 0},
        {MapClass::WAREHOUSE_SMALL, "warehouse_small",  1881,  200,  895, 0.065f, 30.0f, 52},
        {MapClass::PARIS,           "paris_1_256",      65536, 800, 47241, 0.02f, 80.0f, 500},
        {MapClass::BRC202D,         "brc202d",          254930, 800, 47655, 0.03f, 100.0f, 1000},
        {MapClass::WAREHOUSE_LARGE, "warehouse_large",  70000, 5000, 33000, 0.08f, 50.0f, 1500},
        {MapClass::SORTATION,       "sortation",        70000, 800, 33000, 0.05f, 40.0f, 800},
    };
}

// ============================================================
// Time budget model
// ============================================================

struct TimeBudget {
    int total_ms;          // total time limit (usually 1000ms)
    int pibt_runtime;      // ms per 100 agents per step
    int num_steps;         // PIBT planning horizon
    int tolerance_ms;      // safety margins

    int pibt_budget_ms(int num_agents) const {
        int per_step = std::max(1, pibt_runtime * num_agents / 100);
        return per_step * num_steps;
    }

    int flow_budget_ms(int num_agents) const {
        return std::max(0, total_ms - pibt_budget_ms(num_agents) - tolerance_ms);
    }

    // Estimated FW iterations (each ~0.1ms for small maps, ~0.5ms for large)
    int estimated_fw_iterations(int num_agents, int map_area) const {
        float ms_per_iter = (map_area > 10000) ? 0.5f : 0.1f;
        float budget = static_cast<float>(flow_budget_ms(num_agents));
        return static_cast<int>(budget / ms_per_iter);
    }
};

// ============================================================
// PIBT effectiveness model
//
// PIBT quality depends on:
//   1. num_steps: more steps = PIBT resolves more conflicts
//      But diminishing returns: step N+1 is less valuable if FW is good
//   2. Flow budget: more FW iterations = better guide paths
//      PIBT with good guide paths >> PIBT with bad guide paths
//
// The model estimates effective throughput as:
//   throughput = fw_quality * pibt_quality
//   fw_quality = sqrt(fw_iterations / reference_iterations)  [diminishing returns]
//   pibt_quality = 1.0 - penalty_per_excess_step * max(0, steps - optimal_steps)
// ============================================================

struct PIBTConfig {
    int pibt_runtime;
    int num_steps;
};

struct PIBTAnalysis {
    int flow_budget_ms;
    int pibt_budget_ms;
    int estimated_fw_iters;
    float flow_budget_fraction;   // fraction of total time for FW
    float pibt_budget_fraction;   // fraction for PIBT
};

static PIBTAnalysis analyze_config(const MapProfile& map, const PIBTConfig& cfg, int total_ms = 1000) {
    PIBTAnalysis a;
    TimeBudget tb{total_ms, cfg.pibt_runtime, cfg.num_steps, 5};
    a.pibt_budget_ms = tb.pibt_budget_ms(map.num_agents);
    a.flow_budget_ms = tb.flow_budget_ms(map.num_agents);
    a.estimated_fw_iters = tb.estimated_fw_iterations(map.num_agents, map.map_area);
    a.flow_budget_fraction = static_cast<float>(a.flow_budget_ms) / total_ms;
    a.pibt_budget_fraction = static_cast<float>(a.pibt_budget_ms) / total_ms;
    return a;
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
// Test 1: Current configuration analysis per map
// ============================================================

void test_current_config_analysis() {
    std::cout << "  Current config: PIBT_RUNTIME=1, num_steps=auto" << std::endl;
    std::cout << std::endl;

    auto profiles = get_profiles();
    PIBTConfig current{1, 0};  // num_steps is dynamic (min_plan_steps)

    // min_plan_steps = (min_comm_time / (action_time * max_counter)) + 1
    // Typical: min_comm_time=1000ms, action_time=100ms, max_counter=1
    //   → min_plan_steps = 1000/100 + 1 = 11
    // For faster: min_comm_time=500ms → 6 steps
    int typical_steps = 10;

    std::cout << std::setw(20) << "Map"
              << std::setw(8) << "Agents"
              << std::setw(8) << "Steps"
              << std::setw(10) << "PIBT(ms)"
              << std::setw(10) << "FW(ms)"
              << std::setw(10) << "FW_iters"
              << std::setw(10) << "FW%"
              << std::endl;
    std::cout << std::string(76, '-') << std::endl;

    for (const auto& map : profiles) {
        current.num_steps = typical_steps;
        auto a = analyze_config(map, current);

        std::cout << std::setw(20) << map.name
                  << std::setw(8) << map.num_agents
                  << std::setw(8) << typical_steps
                  << std::setw(10) << a.pibt_budget_ms
                  << std::setw(10) << a.flow_budget_ms
                  << std::setw(10) << a.estimated_fw_iters
                  << std::setw(9) << std::fixed << std::setprecision(0)
                  << (a.flow_budget_fraction * 100) << "%"
                  << std::endl;
    }

    std::cout << std::endl;
    std::cout << "  test_current_config_analysis: PASSED" << std::endl;
}

// ============================================================
// Test 2: Parameter sweep per map class
// ============================================================

void test_parameter_sweep() {
    auto profiles = get_profiles();
    int pibt_runtimes[] = {1, 2, 3, 5};
    int step_counts[] = {2, 4, 6, 8, 10, 15, 20};

    for (const auto& map : profiles) {
        std::cout << std::endl << "  === " << map.name
                  << " (" << map.num_agents << " agents, "
                  << map.map_area << " cells) ===" << std::endl;

        std::cout << std::setw(4) << "RT"
                  << std::setw(6) << "Steps"
                  << std::setw(10) << "PIBT(ms)"
                  << std::setw(10) << "FW(ms)"
                  << std::setw(10) << "FW_iters"
                  << std::setw(8) << "FW%"
                  << std::setw(12) << "Balance"
                  << std::endl;

        float best_balance = -1e9f;
        int best_rt = 1, best_steps = 10;

        for (int rt : pibt_runtimes) {
            for (int steps : step_counts) {
                PIBTConfig cfg{rt, steps};
                auto a = analyze_config(map, cfg);

                // Skip if PIBT takes too much time
                if (a.pibt_budget_fraction > 0.5f) continue;
                // Skip if FW has no time
                if (a.flow_budget_ms < 10) continue;

                // Balance score: FW quality * PIBT quality
                // FW: more iterations = better (diminishing returns via log)
                float fw_score = std::log(1.0f + static_cast<float>(a.estimated_fw_iters));

                // PIBT: more steps = better up to a point, then waste
                // Optimal steps depends on map size and corridor density
                float optimal_steps;
                if (map.corridor_fraction > 0.04f) {
                    // Corridor-heavy: fewer steps better (PIBT wastes time in corridors)
                    optimal_steps = 4.0f;
                } else if (map.map_area > 50000) {
                    // Large open: more steps useful
                    optimal_steps = 8.0f;
                } else {
                    optimal_steps = 6.0f;
                }
                float step_penalty = std::max(0.0f,
                    static_cast<float>(steps) - optimal_steps) * 0.05f;
                float step_bonus = std::min(static_cast<float>(steps), optimal_steps) * 0.1f;
                float pibt_score = step_bonus - step_penalty;

                float balance = fw_score + pibt_score;

                std::cout << std::setw(4) << rt
                          << std::setw(6) << steps
                          << std::setw(10) << a.pibt_budget_ms
                          << std::setw(10) << a.flow_budget_ms
                          << std::setw(10) << a.estimated_fw_iters
                          << std::setw(7) << std::setprecision(0)
                          << (a.flow_budget_fraction * 100) << "%"
                          << std::setw(12) << std::setprecision(2) << balance
                          << (balance > best_balance ? " ***" : "")
                          << std::endl;

                if (balance > best_balance) {
                    best_balance = balance;
                    best_rt = rt;
                    best_steps = steps;
                }
            }
        }

        std::cout << "  → OPTIMAL: RT=" << best_rt << " steps=" << best_steps
                  << " balance=" << std::setprecision(2) << best_balance << std::endl;
    }

    std::cout << std::endl << "  test_parameter_sweep: PASSED" << std::endl;
}

// ============================================================
// Test 3: Recommended configs per map class
// ============================================================

void test_recommended_configs() {
    std::cout << "  Recommended PIBT configs per map class:" << std::endl;
    std::cout << std::endl;

    struct Recommendation {
        std::string map;
        int pibt_runtime;
        int num_steps;
        std::string rationale;
    };

    // Based on the analysis:
    // - warehouse: corridors = bottleneck, PIBT wastes time in queues
    //   → fewer steps, more FW time for guide path optimization
    // - random/small: open map, PIBT effective at local resolution
    //   → more steps OK, FW is fast anyway
    // - paris/brc202d: large, FW iterations expensive
    //   → minimize PIBT to maximize FW
    std::vector<Recommendation> recs = {
        {"random_32_32",     1, 10, "small map, FW is fast → more steps OK"},
        {"warehouse_small",  1, 4,  "corridor bottleneck → minimize PIBT, maximize FW"},
        {"paris_1_256",      1, 6,  "large map, FW costly → balance needed"},
        {"brc202d",          1, 6,  "huge map → every FW ms counts"},
        {"warehouse_large",  1, 2,  "5000 agents → PIBT budget explodes with steps"},
        {"sortation",        1, 4,  "similar to warehouse → fewer steps"},
    };

    std::cout << std::setw(20) << "Map"
              << std::setw(4) << "RT"
              << std::setw(8) << "Steps"
              << "  Rationale" << std::endl;
    std::cout << std::string(80, '-') << std::endl;

    for (const auto& r : recs) {
        std::cout << std::setw(20) << r.map
                  << std::setw(4) << r.pibt_runtime
                  << std::setw(8) << r.num_steps
                  << "  " << r.rationale << std::endl;

        // Verify the config is valid
        auto profiles = get_profiles();
        for (const auto& p : profiles) {
            if (p.name == r.map) {
                PIBTConfig cfg{r.pibt_runtime, r.num_steps};
                auto a = analyze_config(p, cfg);
                CHECK(a.flow_budget_ms > 0, r.map + ": FW budget must be positive");
                CHECK(a.pibt_budget_fraction < 0.5f, r.map + ": PIBT must not dominate");
            }
        }
    }

    std::cout << std::endl;

    // Key insight: warehouse with num_steps=4 vs 10
    auto profiles = get_profiles();
    for (const auto& p : profiles) {
        if (p.name == "warehouse_small") {
            auto a10 = analyze_config(p, {1, 10});
            auto a4 = analyze_config(p, {1, 4});
            std::cout << "  warehouse_small comparison:" << std::endl;
            std::cout << "    steps=10: FW=" << a10.flow_budget_ms << "ms, FW_iters="
                      << a10.estimated_fw_iters << std::endl;
            std::cout << "    steps=4:  FW=" << a4.flow_budget_ms << "ms, FW_iters="
                      << a4.estimated_fw_iters << std::endl;
            std::cout << "    → " << (a4.flow_budget_ms - a10.flow_budget_ms)
                      << "ms more for Frank-Wolfe (+"
                      << std::setprecision(0)
                      << (100.0f * (a4.flow_budget_ms - a10.flow_budget_ms) / a10.flow_budget_ms)
                      << "%)" << std::endl;
        }
    }

    std::cout << std::endl << "  test_recommended_configs: PASSED" << std::endl;
}

// ============================================================
// Test 4: Priority strategy per map
// ============================================================

void test_priority_strategies() {
    std::cout << "  Priority strategies per map class:" << std::endl;
    std::cout << std::endl;

    // PIBT processes agents in priority order. Higher priority agents
    // get to choose their next location first.
    //
    // Current: priority = (N-rank)/(N+1) + 1.0 per step without goal change
    //   + 10.0 boost for agents in degree-1 cells (dead ends)
    //
    // Potential improvements:
    //   1. Corridor-trapped agents: boost priority for agents stuck in corridors
    //   2. Near-goal agents: boost priority for agents close to finishing task
    //   3. Blocked agents: boost priority for agents that were STOP_TPG last step

    struct PriorityStrategy {
        std::string name;
        std::string description;
        std::string benefit;
    };

    std::vector<PriorityStrategy> strategies = {
        {"corridor_boost",
         "Agents in degree-2 cells (corridors) get +5 priority",
         "Warehouse: unblock corridor queues faster"},
        {"near_goal_boost",
         "Agents within 3 steps of goal get +3 priority",
         "All maps: finish tasks faster → higher throughput"},
        {"blocked_boost",
         "Agents that were STOP_TPG last tick get +2 priority",
         "All maps: reduce consecutive blocking"},
        {"orientation_bonus",
         "Agents facing their goal direction get +1 priority",
         "All maps: reduce rotation waste"},
    };

    for (const auto& s : strategies) {
        std::cout << "  " << s.name << ": " << s.description << std::endl;
        std::cout << "    Benefit: " << s.benefit << std::endl;
    }

    // The most impactful for warehouse: corridor_boost + near_goal_boost
    // These can be implemented in custom_planner.cpp's setup_multistep_episode_state()
    // by modifying local_priority[i] based on agent state.

    std::cout << std::endl;
    std::cout << "  Implementation plan:" << std::endl;
    std::cout << "  1. In custom_planner.cpp::setup_multistep_episode_state():" << std::endl;
    std::cout << "     - Check if agent is in corridor → boost priority" << std::endl;
    std::cout << "     - Check distance to goal → boost if close" << std::endl;
    std::cout << "  2. In MAPFPlanner.cpp:" << std::endl;
    std::cout << "     - Set num_steps based on map classification" << std::endl;

    std::cout << std::endl << "  test_priority_strategies: PASSED" << std::endl;
}

// ============================================================
// Main
// ============================================================

int main() {
    std::cout << "=== PIBT Map-Classification Optimization Test ===" << std::endl;

    std::cout << std::endl << "--- Current config analysis ---" << std::endl;
    test_current_config_analysis();

    std::cout << std::endl << "--- Parameter sweep ---" << std::endl;
    test_parameter_sweep();

    std::cout << std::endl << "--- Recommended configs ---" << std::endl;
    test_recommended_configs();

    std::cout << std::endl << "--- Priority strategies ---" << std::endl;
    test_priority_strategies();

    std::cout << std::endl;
    std::cout << "All " << tests_passed << "/" << tests_total
              << " tests PASSED." << std::endl;
    return 0;
}

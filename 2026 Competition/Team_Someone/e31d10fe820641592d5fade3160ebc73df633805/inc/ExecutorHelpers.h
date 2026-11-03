#pragma once

#include <array>
#include <cstdlib>
#include <string>
#include <vector>

namespace executor_helpers {

enum class StrategyMode
{
    Baseline = 0,
    AllGo = 1,
    PreserveWaits = 2,
    Convoy = 3,
    ConvoyPreserveWaits = 4,
    ConvoyTurns = 5,
    Priority = 6,
    PriorityHold = 7,
    Adaptive = 8,
    AdaptiveHold = 9,
};

struct MapAnalysis
{
    int rows = 0;
    int cols = 0;
    std::string map_name;
    std::vector<int> degree;
    std::vector<int> bottleneck_component;
    std::vector<int> bottleneck_component_size;
    std::vector<std::array<int, 4>> forward_run;
    std::vector<char> is_bottleneck;
    std::vector<char> is_junction;
    double bottleneck_ratio = 0.0;
    double junction_ratio = 0.0;
    bool structured = false;
    bool warehouse_like = false;
    bool sortation_like = false;
    bool random_like = false;
};

StrategyMode parse_strategy_mode(const char* raw_value);
const char* to_string(StrategyMode mode);
bool preserve_wait_actions(StrategyMode mode);
bool allow_all_forward(StrategyMode mode);
bool allow_convoy(StrategyMode mode);
bool allow_turning_convoy(StrategyMode mode);
bool use_priority_order(StrategyMode mode);
bool hold_bottleneck_entries(StrategyMode mode);
bool allow_adaptive_overtake(StrategyMode mode);

void preprocess_map(const std::vector<int>& map, int rows, int cols, const std::string& map_name);
bool has_map_analysis();
const MapAnalysis& map_analysis();

} // namespace executor_helpers

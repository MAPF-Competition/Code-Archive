#include "ExecutorHelpers.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <queue>
#include <string>

namespace executor_helpers {
namespace {
std::string lowercase(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return value;
}

MapAnalysis g_map_analysis;
bool g_has_map_analysis = false;

inline bool valid_location(int loc, int rows, int cols)
{
    return loc >= 0 && loc < rows * cols;
}

inline int next_location(int location, int orientation, int rows, int cols, const std::vector<int>& map)
{
    static const int move_x[4] = {1, 0, -1, 0};
    static const int move_y[4] = {0, 1, 0, -1};

    if (!valid_location(location, rows, cols))
    {
        return -1;
    }

    const int col = location % cols;
    const int row = location / cols;
    const int next_col = col + move_x[orientation];
    const int next_row = row + move_y[orientation];

    if (next_col < 0 || next_col >= cols || next_row < 0 || next_row >= rows)
    {
        return -1;
    }

    const int next = next_row * cols + next_col;
    if (!valid_location(next, rows, cols) || map[next] == 1)
    {
        return -1;
    }
    return next;
}
} // namespace

StrategyMode parse_strategy_mode(const char* raw_value)
{
    if (raw_value == nullptr)
    {
        return StrategyMode::ConvoyTurns;
    }

    const std::string value = lowercase(std::string(raw_value));
    if (value == "0" || value == "baseline")
    {
        return StrategyMode::Baseline;
    }
    if (value == "1" || value == "allgo" || value == "all_go")
    {
        return StrategyMode::AllGo;
    }
    if (value == "2" || value == "preservewaits" || value == "preserve_waits")
    {
        return StrategyMode::PreserveWaits;
    }
    if (value == "3" || value == "convoy")
    {
        return StrategyMode::Convoy;
    }
    if (value == "4" || value == "convoypreservewaits" || value == "convoy_preserve_waits")
    {
        return StrategyMode::ConvoyPreserveWaits;
    }
    if (value == "5" || value == "convoyturns" || value == "convoy_turns")
    {
        return StrategyMode::ConvoyTurns;
    }
    if (value == "6" || value == "priority" || value == "convoypriority" || value == "convoy_priority")
    {
        return StrategyMode::Priority;
    }
    if (value == "7" || value == "priorityhold" || value == "priority_hold" ||
        value == "convoypriorityhold" || value == "convoy_priority_hold")
    {
        return StrategyMode::PriorityHold;
    }
    if (value == "8" || value == "adaptive" || value == "adaptive_overtake" || value == "convoyadaptive" || value == "convoy_adaptive")
    {
        return StrategyMode::Adaptive;
    }
    if (value == "9" || value == "adaptivehold" || value == "adaptive_hold" || value == "convoyadaptivehold" || value == "convoy_adaptive_hold")
    {
        return StrategyMode::AdaptiveHold;
    }
    return StrategyMode::ConvoyTurns;
}

const char* to_string(StrategyMode mode)
{
    switch (mode)
    {
    case StrategyMode::Baseline:
        return "baseline";
    case StrategyMode::AllGo:
        return "allgo";
    case StrategyMode::PreserveWaits:
        return "preserve_waits";
    case StrategyMode::Convoy:
        return "convoy";
    case StrategyMode::ConvoyPreserveWaits:
        return "convoy_preserve_waits";
    case StrategyMode::ConvoyTurns:
        return "convoy_turns";
    case StrategyMode::Priority:
        return "priority";
    case StrategyMode::PriorityHold:
        return "priority_hold";
    case StrategyMode::Adaptive:
        return "adaptive";
    case StrategyMode::AdaptiveHold:
        return "adaptive_hold";
    }
    return "baseline";
}

bool preserve_wait_actions(StrategyMode mode)
{
    return mode == StrategyMode::PreserveWaits || mode == StrategyMode::ConvoyPreserveWaits;
}

bool allow_all_forward(StrategyMode mode)
{
    return mode == StrategyMode::AllGo;
}

bool allow_convoy(StrategyMode mode)
{
    return mode == StrategyMode::Convoy ||
           mode == StrategyMode::ConvoyPreserveWaits ||
           mode == StrategyMode::ConvoyTurns ||
           mode == StrategyMode::Priority ||
           mode == StrategyMode::PriorityHold ||
           mode == StrategyMode::Adaptive ||
           mode == StrategyMode::AdaptiveHold;
}

bool allow_turning_convoy(StrategyMode mode)
{
    return mode == StrategyMode::ConvoyTurns ||
           mode == StrategyMode::Priority ||
           mode == StrategyMode::PriorityHold ||
           mode == StrategyMode::Adaptive ||
           mode == StrategyMode::AdaptiveHold;
}

bool use_priority_order(StrategyMode mode)
{
    return mode == StrategyMode::Priority ||
           mode == StrategyMode::PriorityHold ||
           mode == StrategyMode::Adaptive ||
           mode == StrategyMode::AdaptiveHold;
}

bool hold_bottleneck_entries(StrategyMode mode)
{
    return mode == StrategyMode::PriorityHold || mode == StrategyMode::AdaptiveHold;
}

bool allow_adaptive_overtake(StrategyMode mode)
{
    return mode == StrategyMode::Adaptive || mode == StrategyMode::AdaptiveHold;
}

void preprocess_map(const std::vector<int>& map, int rows, int cols, const std::string& map_name)
{
    g_map_analysis = MapAnalysis();
    g_map_analysis.rows = rows;
    g_map_analysis.cols = cols;
    g_map_analysis.map_name = map_name;

    const int map_size = static_cast<int>(map.size());
    g_map_analysis.degree.assign(map_size, 0);
    g_map_analysis.bottleneck_component.assign(map_size, -1);
    g_map_analysis.bottleneck_component_size.assign(map_size, 0);
    g_map_analysis.forward_run.assign(map_size, std::array<int, 4>{0, 0, 0, 0});
    g_map_analysis.is_bottleneck.assign(map_size, 0);
    g_map_analysis.is_junction.assign(map_size, 0);

    int free_cells = 0;
    int bottleneck_cells = 0;
    int junction_cells = 0;

    for (int loc = 0; loc < map_size; ++loc)
    {
        if (map[loc] == 1)
        {
            continue;
        }

        ++free_cells;
        int degree = 0;
        for (int orientation = 0; orientation < 4; ++orientation)
        {
            if (next_location(loc, orientation, rows, cols, map) >= 0)
            {
                ++degree;
            }
        }
        g_map_analysis.degree[loc] = degree;
        if (degree <= 2)
        {
            g_map_analysis.is_bottleneck[loc] = 1;
            ++bottleneck_cells;
        }
        if (degree >= 3)
        {
            g_map_analysis.is_junction[loc] = 1;
            ++junction_cells;
        }
    }

    int next_component_id = 0;
    std::vector<int> component_size;
    std::queue<int> frontier;
    for (int start = 0; start < map_size; ++start)
    {
        if (!g_map_analysis.is_bottleneck[start] || g_map_analysis.bottleneck_component[start] != -1)
        {
            continue;
        }

        g_map_analysis.bottleneck_component[start] = next_component_id;
        frontier.push(start);
        int size = 0;

        while (!frontier.empty())
        {
            const int loc = frontier.front();
            frontier.pop();
            ++size;

            for (int orientation = 0; orientation < 4; ++orientation)
            {
                const int nxt = next_location(loc, orientation, rows, cols, map);
                if (nxt < 0 || !g_map_analysis.is_bottleneck[nxt] || g_map_analysis.bottleneck_component[nxt] != -1)
                {
                    continue;
                }
                g_map_analysis.bottleneck_component[nxt] = next_component_id;
                frontier.push(nxt);
            }
        }

        component_size.push_back(size);
        ++next_component_id;
    }

    for (int loc = 0; loc < map_size; ++loc)
    {
        const int cid = g_map_analysis.bottleneck_component[loc];
        if (cid >= 0)
        {
            g_map_analysis.bottleneck_component_size[loc] = component_size[cid];
        }

        if (map[loc] == 1)
        {
            continue;
        }

        for (int orientation = 0; orientation < 4; ++orientation)
        {
            int steps = 0;
            int cursor = next_location(loc, orientation, rows, cols, map);
            while (cursor >= 0 && g_map_analysis.is_bottleneck[cursor])
            {
                ++steps;
                cursor = next_location(cursor, orientation, rows, cols, map);
            }
            g_map_analysis.forward_run[loc][orientation] = steps;
        }
    }

    if (free_cells > 0)
    {
        g_map_analysis.bottleneck_ratio = static_cast<double>(bottleneck_cells) / static_cast<double>(free_cells);
        g_map_analysis.junction_ratio = static_cast<double>(junction_cells) / static_cast<double>(free_cells);
    }

    const std::string lowered_name = lowercase(map_name);
    g_map_analysis.warehouse_like = lowered_name.find("warehouse") != std::string::npos;
    g_map_analysis.sortation_like = lowered_name.find("sortation") != std::string::npos;
    g_map_analysis.random_like = lowered_name.find("random") != std::string::npos;
    g_map_analysis.structured = g_map_analysis.warehouse_like ||
                               g_map_analysis.sortation_like ||
                               g_map_analysis.bottleneck_ratio >= 0.50;

    g_has_map_analysis = true;
}

bool has_map_analysis()
{
    return g_has_map_analysis;
}

const MapAnalysis& map_analysis()
{
    return g_map_analysis;
}

} // namespace executor_helpers

#include "GuidanceGraph.h"
#include <algorithm>
#include <iostream>

// Directions: 0=East, 1=South, 2=West, 3=North

bool GuidanceGraph::detect_warehouse_structure(SharedEnvironment* env)
{
    // A warehouse-like map has regular rows of obstacles forming aisles.
    // Heuristic: if the map is wider than tall (cols >> rows) or has lots of
    // regular obstacle patterns, it's warehouse-like.
    // Simple check: map name or aspect ratio
    if (env->map_name.find("warehouse") != std::string::npos ||
        env->map_name.find("sortation") != std::string::npos)
        return true;

    // Aspect ratio check: warehouse maps are typically 500x140 (wide)
    if (env->cols > env->rows * 2)
        return true;

    return false;
}

void GuidanceGraph::build(SharedEnvironment* env)
{
    weights.assign(env->map.size(), Int4({0, 0, 0, 0}));

    if (detect_warehouse_structure(env))
    {
        build_warehouse_guidance(env);
        active = true;
        std::cout << "[GuidanceGraph] Built warehouse guidance for "
                  << env->rows << "x" << env->cols << " map" << std::endl;
    }
    else
    {
        build_open_guidance(env);
        active = false; // No strong guidance for open maps
        std::cout << "[GuidanceGraph] Open map detected, minimal guidance" << std::endl;
    }
}

void GuidanceGraph::build_warehouse_guidance(SharedEnvironment* env)
{
    // Warehouse/sortation strategy:
    // Create alternating one-way corridors to minimize head-on conflicts.
    //
    // For horizontal corridors (free cells in a row):
    //   Even rows: prefer East (direction 0)
    //   Odd rows: prefer West (direction 2)
    //
    // For vertical corridors:
    //   Even cols: prefer South (direction 1)
    //   Odd cols: prefer North (direction 3)
    //
    // Weight: preferred direction gets 0 penalty, opposite gets PENALTY.
    // Cross-traffic (perpendicular) gets small penalty.

    const int PENALTY = 20;       // Strong bias for preferred direction
    const int CROSS_PENALTY = 2;  // Mild penalty for perpendicular movement

    for (int r = 0; r < env->rows; r++)
    {
        for (int c = 0; c < env->cols; c++)
        {
            int loc = r * env->cols + c;
            if (env->map[loc] == 1) continue; // Obstacle

            // Check if this is a corridor cell (narrow passage)
            // Count free neighbors
            int free_neighbors = 0;
            bool has_east = (c + 1 < env->cols && env->map[loc + 1] == 0);
            bool has_west = (c - 1 >= 0 && env->map[loc - 1] == 0);
            bool has_south = (r + 1 < env->rows && env->map[loc + env->cols] == 0);
            bool has_north = (r - 1 >= 0 && env->map[loc - env->cols] == 0);
            if (has_east) free_neighbors++;
            if (has_west) free_neighbors++;
            if (has_south) free_neighbors++;
            if (has_north) free_neighbors++;

            // Horizontal corridor (east-west movement)
            if (has_east && has_west && !has_south && !has_north)
            {
                // Pure horizontal corridor
                if (r % 2 == 0)
                {
                    // Even row: prefer East
                    weights[loc].d[2] = PENALTY; // Penalize West
                }
                else
                {
                    // Odd row: prefer West
                    weights[loc].d[0] = PENALTY; // Penalize East
                }
            }
            // Vertical corridor (north-south movement)
            else if (has_south && has_north && !has_east && !has_west)
            {
                if (c % 2 == 0)
                {
                    // Even col: prefer South
                    weights[loc].d[3] = PENALTY; // Penalize North
                }
                else
                {
                    // Odd col: prefer North
                    weights[loc].d[1] = PENALTY; // Penalize South
                }
            }
            // Open area or intersection: mild guidance
            else if (free_neighbors >= 3)
            {
                // Intersection: prefer through-traffic in alternating directions
                if (r % 2 == 0)
                    weights[loc].d[2] = CROSS_PENALTY;
                else
                    weights[loc].d[0] = CROSS_PENALTY;

                if (c % 2 == 0)
                    weights[loc].d[3] = CROSS_PENALTY;
                else
                    weights[loc].d[1] = CROSS_PENALTY;
            }
        }
    }
}

void GuidanceGraph::build_open_guidance(SharedEnvironment* env)
{
    // For open/random maps: no strong guidance.
    // Could add mild alternating flow, but risk is too high for random maps.
    // Leave weights at 0 (neutral).
}

void GuidanceGraph::apply_to_flow(std::vector<Int4>& flow) const
{
    if (!active) return;
    for (size_t i = 0; i < flow.size() && i < weights.size(); i++)
    {
        for (int d = 0; d < 4; d++)
            flow[i].d[d] += weights[i].d[d];
    }
}

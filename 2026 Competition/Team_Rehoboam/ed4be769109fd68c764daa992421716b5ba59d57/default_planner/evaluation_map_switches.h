#pragma once

namespace DefaultPlanner {

// Local/online evaluation switches.
// Set a map family to 1 to run it, or 0 to skip it with all-W actions.
// Multiple switches can be enabled together.
constexpr int RUN_ALL_MAPS = 1;

constexpr int RUN_BOS_MAP = 1;      // city / Boston
constexpr int RUN_FULFILL_MAP = 1;  // warehouse / fulfill
constexpr int RUN_IRON_MAP = 0;     // iron_harvest / scene_mp
constexpr int RUN_MAZE_MAP = 1;     // maze
constexpr int RUN_ORZ_MAP = 0;      // game / orz
constexpr int RUN_RANDOM_MAP = 0;   // random / rand
constexpr int RUN_ROOM_MAP = 1;     // room
constexpr int RUN_GENERAL_MAP = 0;  // fallback for unknown maps

constexpr int USE_MAZE_EPIBT = 1;
constexpr int USE_MAZE_EPIBT_LNS = 1;
constexpr int USE_MAZE_PARALLEL_EPIBT_LNS = 1;
constexpr int MAZE_EPIBT_DEPTH = 4;
constexpr int USE_ROOM_EPIBT_LNS = 1;
constexpr int USE_ROOM_PARALLEL_EPIBT_LNS = 1;
constexpr int ROOM_EPIBT_DEPTH = 4;
constexpr int USE_IRON_WEIGHTED_ASTAR = 1;
constexpr int IRON_WEIGHTED_ASTAR_NUMERATOR = 3;
constexpr int IRON_WEIGHTED_ASTAR_DENOMINATOR = 2;
constexpr int USE_IRON_CURRENT_SCHEDULER = 0;
constexpr int USE_IRON_0_SCHEDULER = 0;
constexpr int USE_IRON_1_SCHEDULER = 1;
constexpr int USE_IRON_11_SCHEDULER = 0;
constexpr int USE_IRON_SOLUTION2_LITE_PLANNER = 0;
constexpr int USE_ORZ_SOLUTION2_LITE_PLANNER = 0;

// Scheduler-side LNS budget in milliseconds.
// This budget is only meaningful on the GREEDY/LNS scheduler branch.
constexpr int MAZE_SCHEDULER_LNS_SOLVE_TIME_MS = 200;
constexpr int ROOM_SCHEDULER_LNS_SOLVE_TIME_MS = 40;
constexpr int CITY_SCHEDULER_LNS_SOLVE_TIME_MS = 0;

// LORR24 scheduler selection.
// Keep the choice explicit per map family so the adapter can switch without
// touching system-level scheduling semantics.
constexpr int USE_MAZE_HUNGARIAN_SCHEDULER = 1;
constexpr int USE_CITY_HUNGARIAN_SCHEDULER = 0;

} // namespace DefaultPlanner

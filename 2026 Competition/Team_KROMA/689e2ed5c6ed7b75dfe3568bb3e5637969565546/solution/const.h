
#ifndef CONST_H
#define CONST_H
namespace DefaultPlanner
{
    // pibt runtime (ms) per 100 agents. 
    // The default planner will use this value to determine how much time to allocate for PIBT action time.
    // The default planner compute the end time for traffic flow assignment by subtracting PIBT action time from the time limit.
    const int PIBT_RUNTIME_PER_100_AGENTS = 1;

    //The minimal time left for PIBT for multiple steps in ms. 
    const int MIN_PIBT_TIME = 100; 

    // Traffic flow assignment end time tolerance in ms.
    // The default planner will end the traffic flow assignment phase this many milliseconds before traffic flow assignment end time.
    const int TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE = 10;


    // The default planner timelimit tolerance in ms.
    // The MAPFPlanner will deduct this value from the time limit for default planner.
    const int PLANNER_TIMELIMIT_TOLERANCE = 10;

    // The default scheduler timelimit tolerance in ms.
    // The TaskScheduler will deduct this value from the time limit for default scheduler.
    const int SCHEDULER_TIMELIMIT_TOLERANCE = 10;

    // Tail Frank-Wolfe warm-start: optional FW pass after the multi-step loop.
    // Benefit, if any, shows up in the next episode's guide paths.
    // Default OFF — flip to true to experiment.
    constexpr bool ENABLE_TAIL_FW = false;
    constexpr int TAIL_FW_SAFETY_MARGIN_MS = 15;
    constexpr int TAIL_FW_MIN_MS = 10;

    // Large-map guide-path header length: number of path prefix cells seeded as
    // zero-cost sources in init_dist_2_path. The header window shifts forward
    // as the agent advances along its guide path to keep memory bounded.
    constexpr int GUIDE_PATH_HEADER_LEN = 5;

    // Maps up to this size keep exact per-goal BFS heuristic seeds. Larger maps
    // use max(manhattan, differential heuristic) to avoid BFS-table blow-up.
    constexpr int BFS_HEURISTIC_MAX_CELLS = 5000;

}
#endif

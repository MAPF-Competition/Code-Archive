
#ifndef CONST_H
#define CONST_H
namespace DefaultPlanner
{
    // pibt runtime (ms) per 100 agents.
    // The default planner will use this value to determine how much time to allocate for PIBT action time.
    // The default planner compute the end time for traffic flow assignment by subtracting PIBT action time from the time limit.
    // Increased from 1 to 10: with 1ms, PIBT only produces 2-step plans on small maps,
    // causing agents to wait 180+ timesteps. At 10ms, PIBT can compute 10-20 step plans,
    // dramatically reducing congestion. Impact on large maps: flow budget reduced by ~7%
    // for 800 agents (907ms vs 979ms), which is acceptable.
    // Reduced from 10 to 5: PIBT runs to completion regardless (soft limit).
    // Lower value gives Frank-Wolfe more iterations → better guide paths.
    // flow_budget: 955ms → 975ms (+2.1% for 200 agents).
    const int PIBT_RUNTIME_PER_100_AGENTS = 1;

    // Traffic flow assignment end time tolerance in ms.
    // The default planner will end the traffic flow assignment phase this many milliseconds before traffic flow assignment end time.
    // Reduced from 10 to 5 to give more time to traffic flow optimization
    // Reduced from 5 to 2: extra 3ms for Frank-Wolfe
    const int TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE = 2;


    // The default planner timelimit tolerance in ms.
    // Reduced from 5 to 3: extra 2ms for planner total
    const int PLANNER_TIMELIMIT_TOLERANCE = 3;

    // The default scheduler timelimit tolerance in ms.
    // The TaskScheduler will deduct this value from the time limit for default scheduler.
    const int SCHEDULER_TIMELIMIT_TOLERANCE = 5;

    // Feature flag: use custom planner with direction-aware flow cost.
    // When true, MAPFPlanner calls CustomPlanner instead of DefaultPlanner.
    // Set to false to revert to baseline for A/B comparison.
    constexpr bool USE_CUSTOM_PLANNER = true;

    // === v3 flags (active) ===
    // E1 regime: planner features are neutral-to-slightly-harmful.
    // Planner OFF = 565, ON = 556 (variance range, essentially equal).
    // Keep OFF for cleaner baseline. Custom planner still runs but
    // without macro scoring or adaptive guide overhead.
    constexpr bool USE_CORRIDOR_METRICS = false;
    constexpr bool USE_ADAPTIVE_GUIDE = false;
    constexpr bool USE_HOTSPOT_SOLVER = false;
    constexpr bool USE_NEIGHBORHOOD_SOLVER = false;
    constexpr bool USE_PIBT_PREFERENCE = false;
    constexpr bool USE_JOINT_SOLVER = false;           // REVERTED: -25 tasks

    // Macro scorer sweep parameters
    constexpr float MACRO_PROGRESS_PER_TICK = 15.0f;   // sweep: 10, 15, 20
    constexpr float MACRO_ROTATION_PENALTY = 1.0f;     // sweep: 0.5, 1, 2, 3
    constexpr float MACRO_HOTSPOT_THRESHOLD = 50.0f;   // best: Exp 6 original

    // === v1/v2 flags (deprecated, permanently OFF) ===
    constexpr bool USE_SERVING_WINDOW = false;
    constexpr bool USE_ADMISSION_CONTROL = false;
    constexpr bool USE_HOTSPOT_REPAIR = false;
    constexpr bool USE_FW_SERVING_BARRIER = false;
}

// Stage 2: Experimental TPG suspect-front queue rotation.
// When enabled, rotate_suspect_fronts() runs before MCP each tick.
// Rotates suspect ghost entries to back of TPG queue so live agents can pass.
// Default OFF. Enable for A/B testing only.
#ifndef ENABLE_TPG_ROTATION_EXPERIMENT
#define ENABLE_TPG_ROTATION_EXPERIMENT 0
#endif

#endif

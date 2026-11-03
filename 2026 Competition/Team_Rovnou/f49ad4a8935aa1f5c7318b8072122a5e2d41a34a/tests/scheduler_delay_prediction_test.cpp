// Phase 0 test: delay prediction ordering
// Verifies that a congested short-distance task loses to a
// less-congested slightly-longer-distance task.

#include <cassert>
#include <iostream>
#include <cmath>

// Simplified linear delay model matching Phase 4 spec.
struct DelayFeatures {
    float start_pickup_distance;
    float in_task_distance;
    float src_agent_density;
    float pickup_agent_density;
    float delivery_agent_density;
    float pickup_goal_density;
    float delivery_goal_density;
    float pickup_bottleneck;
    float delivery_bottleneck;
    float region_distance;
    float target_pressure;
};

// Weights (hand-tuned initial values).
struct DelayWeights {
    float w1 = 1.0f;   // start_pickup_distance
    float w2 = 1.0f;   // in_task_distance
    float w3 = 0.5f;   // src_agent_density
    float w4 = 1.5f;   // pickup_agent_density
    float w5 = 1.0f;   // delivery_agent_density
    float w6 = 1.5f;   // pickup_goal_density
    float w7 = 1.0f;   // delivery_goal_density
    float w8 = 2.0f;   // pickup_bottleneck
    float w9 = 1.0f;   // delivery_bottleneck
    float w10 = 0.5f;  // region_distance
    float w11 = 1.0f;  // target_pressure
};

float predict_delay(const DelayFeatures& f, const DelayWeights& w) {
    return w.w1 * f.start_pickup_distance
         + w.w2 * f.in_task_distance
         + w.w3 * f.src_agent_density
         + w.w4 * f.pickup_agent_density
         + w.w5 * f.delivery_agent_density
         + w.w6 * f.pickup_goal_density
         + w.w7 * f.delivery_goal_density
         + w.w8 * f.pickup_bottleneck
         + w.w9 * f.delivery_bottleneck
         + w.w10 * f.region_distance
         + w.w11 * f.target_pressure;
}

int main() {
    DelayWeights w;

    // Task A: short distance but heavily congested.
    DelayFeatures task_a = {
        .start_pickup_distance = 5.0f,
        .in_task_distance = 3.0f,
        .src_agent_density = 2.0f,
        .pickup_agent_density = 10.0f,  // very congested
        .delivery_agent_density = 8.0f,
        .pickup_goal_density = 12.0f,   // many goals here
        .delivery_goal_density = 10.0f,
        .pickup_bottleneck = 3.0f,      // narrow passage
        .delivery_bottleneck = 2.0f,
        .region_distance = 0.0f,
        .target_pressure = 5.0f,
    };

    // Task B: longer distance but low congestion.
    DelayFeatures task_b = {
        .start_pickup_distance = 12.0f,
        .in_task_distance = 8.0f,
        .src_agent_density = 2.0f,
        .pickup_agent_density = 1.0f,   // sparse
        .delivery_agent_density = 1.0f,
        .pickup_goal_density = 1.0f,    // few goals
        .delivery_goal_density = 1.0f,
        .pickup_bottleneck = 0.0f,      // open area
        .delivery_bottleneck = 0.0f,
        .region_distance = 2.0f,
        .target_pressure = 0.0f,
    };

    float delay_a = predict_delay(task_a, w);
    float delay_b = predict_delay(task_b, w);

    std::cout << "Task A (short+congested) delay=" << delay_a << std::endl;
    std::cout << "Task B (long+sparse) delay=" << delay_b << std::endl;

    // Test 1: congested short task should have higher predicted delay.
    assert(delay_a > delay_b &&
           "Congested short-distance task should have higher predicted delay");
    std::cout << "Congested task loses to sparse task: OK" << std::endl;

    // Test 2: delivery region preference.
    // Two tasks with same pickup but different delivery congestion.
    DelayFeatures task_c = task_b;
    task_c.delivery_agent_density = 15.0f;
    task_c.delivery_goal_density = 15.0f;
    float delay_c = predict_delay(task_c, w);
    assert(delay_c > delay_b &&
           "Higher delivery congestion should increase delay");
    std::cout << "Higher delivery congestion increases delay: OK" << std::endl;

    // Test 3: all-zero features produce zero delay.
    DelayFeatures zero = {};
    assert(predict_delay(zero, w) == 0.0f);
    std::cout << "Zero features produce zero delay: OK" << std::endl;

    std::cout << "All delay prediction tests passed!" << std::endl;
    return 0;
}

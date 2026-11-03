#include <cassert>
#include <iostream>
#include <cmath>
#include "lorr_lib/OnlineDelayEstimator.h"

int main() {
    // Window of 100 ticks, 10 agents. Inject 0.1 prob per tick -> ~10 events total.
    lorr::OnlineDelayEstimator est(100, 10);

    for (int t = 0; t < 100; ++t) {
        // Inject 1 delay event at tick t % 10
        est.observe_tick(/*delay_count=*/1);
    }
    // Expected pDelay_observed ~= 100 / (100 * 10) = 0.1
    float p = est.p_delay_observed();
    assert(p >= 0.08f && p <= 0.12f);

    // Now 500 ticks of no events — window shifts, estimate should decay to near 0.
    for (int t = 0; t < 500; ++t) est.observe_tick(0);
    float p2 = est.p_delay_observed();
    assert(p2 < 0.01f);

    // Blending: with config=0.05 and observed=0.0 after warmup, blend = 0.025 (50/50 post-warmup)
    est.set_config_p_delay(0.05f);
    est.set_warmup_ticks(0);
    float b = est.p_delay_effective();
    assert(std::fabs(b - 0.025f) < 0.005f);

    std::cout << "online_delay_estimator_test ok\n";
    return 0;
}

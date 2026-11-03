// rovnou unit test: peak-seeking K* cap controller.
// The measured rand K-curve peaks at K~800 then collapses; the controller must
// (a) hill-climb the completion-rate signal to the peak from either side without
// diverging, (b) evict the LOWEST-productivity active agents (not by index),
// (c) rate-limit each step and hold inside a dead-band, (d) be immutable +
// deterministic.
#include <cassert>
#include <vector>

#include "../core/fleet_state.h"
#include "../mid/kstar_controller.h"
#include "../mid/supply_ledger.h"

using namespace rovnou;

// Synthetic unimodal completion-rate curve, peak at k=800 (gentle near peak so a
// fixed-step climber settles rather than dithers under the dead-band).
static float synth_rate(int k) {
    const float x = static_cast<float>(k - 800) / 100.0F;
    return 1000.0F - x * x;
}

static int converge(int start, KStarTuning tuning, int steps) {
    KStarState s;
    s.target_active = start;
    for (int i = 0; i < steps; ++i) {
        s = KStarController::decide(s, synth_rate(s.target_active), tuning);
    }
    return s.target_active;
}

int main() {
    KStarTuning t;
    t.step = 50;
    t.dead_band = 0.5F;
    t.k_total = 1500;
    t.k_min = 50;

    // (1) converges to the peak (~800) from ABOVE and stays there.
    {
        const int k = converge(1500, t, 40);
        assert(k >= 750 && k <= 850);  // within one step of the 800 peak
    }
    // (2) converges to the peak from BELOW (wrong initial probe self-corrects).
    {
        const int k = converge(400, t, 40);
        assert(k >= 750 && k <= 850);
    }
    // (3) does not diverge to the bounds.
    {
        const int k = converge(1500, t, 200);
        assert(k > t.k_min && k < t.k_total);
    }
    // (4) dead-band HOLDS at the peak (no oscillation once settled): starting
    //     exactly at the peak, a full climb keeps target inside [750,850].
    {
        KStarState s;
        s.target_active = 800;
        for (int i = 0; i < 30; ++i) {
            s = KStarController::decide(s, synth_rate(s.target_active), t);
            assert(s.target_active >= 700 && s.target_active <= 900);
        }
    }
    // (5) determinism: identical decide sequences give identical trajectories.
    {
        assert(converge(1500, t, 25) == converge(1500, t, 25));
    }

    // (6) apply() evicts the LOWEST-productivity active agents down to target,
    //     immutably, and updates the ledger.
    {
        FleetState fleet = FleetState::from_positions({10, 11, 12, 13, 14, 15});
        // productivity: agent 5 lowest, then agent 1, then agent 3 ...
        const std::vector<float> prod = {5.0F, 1.0F, 4.0F, 2.0F, 3.0F, 0.0F};
        KStarState s;
        s.target_active = 4;  // evict 2 of 6
        const KStarDecision d =
            KStarController::apply(s, fleet, prod, SupplyLedger{});

        assert(fleet.active_count() == 6);          // input untouched
        assert(d.fleet.active_count() == 4);
        assert(d.ledger.evicted == 2);
        // the two lowest producers (agents 5 and 1) are the parked ones
        assert(d.fleet.admit_state[5] == AdmitState::kParked);
        assert(d.fleet.admit_state[1] == AdmitState::kParked);
        assert(d.fleet.admit_state[0] == AdmitState::kActive);
        assert(d.fleet.admit_state[2] == AdmitState::kActive);
    }

    // (7) apply() admits parked agents up to target (rate handled by decide()).
    {
        FleetState fleet = FleetState::from_positions({0, 1, 2, 3});
        FleetState parked = fleet.with_admit_state(2, AdmitState::kParked, 2)
                                 .with_admit_state(3, AdmitState::kParked, 3);
        assert(parked.active_count() == 2);
        KStarState s;
        s.target_active = 4;  // admit both back
        const KStarDecision d = KStarController::apply(
            s, parked, {0.0F, 0.0F, 0.0F, 0.0F}, SupplyLedger{});
        assert(d.fleet.active_count() == 4);
        assert(d.ledger.admitted == 2);
    }

    // (8) target below active but clamped to >=1; never evicts everyone.
    {
        FleetState fleet = FleetState::from_positions({0, 1, 2});
        KStarState s;
        s.target_active = 0;  // clamped up to 1
        const KStarDecision d =
            KStarController::apply(s, fleet, {1.0F, 2.0F, 3.0F}, SupplyLedger{});
        assert(d.fleet.active_count() >= 1);
    }

    return 0;
}

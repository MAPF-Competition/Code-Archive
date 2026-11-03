#pragma once
// atlas::FairnessLedger -- the R5 WAIT-AGE / FAIRNESS accrual driven by EXECUTED outcomes
// (A4_A5_CORRECTNESS_RECOVERY §4.8, §7-R5 deliverable 4). A robot that keeps YIELDING (it
// wanted to move but the certified joint action left it waiting) accrues wait age that
// raises its priority next cycle, so no robot starves under repeated contention. A robot
// that actually MOVED has its age reset. The update is fed by what actually executed --
// not by intent -- and is fully DETERMINISTIC (no RNG, no clock): the same outcome stream
// always produces the same ages, so replays stay byte-identical.
//
// It is the persistent state the D5 fix needs between planning cycles: build_priority_seed
// reads the age into PriorityInputs::blocked_age (older waiter sorts first), and after the
// generation is chosen ControllerRuntime feeds the executed outcome back here. Keyed by
// FLEET POSITION (robot index), which is stable across cycles.
//
// Framework-FREE: standard library only.
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace atlas {

class FairnessLedger {
public:
    explicit FairnessLedger(int robot_count)
        : wait_age_(static_cast<std::size_t>(robot_count < 0 ? 0 : robot_count), 0) {
        if (robot_count < 0) {
            throw std::invalid_argument("FairnessLedger: negative robot_count");
        }
    }

    int robot_count() const { return static_cast<int>(wait_age_.size()); }

    // Update every robot's wait age from ONE cycle's executed outcome (deliverable 4).
    //   wanted_move[i]  the robot had a demand (a route head / motion it wanted to run);
    //   moved[i]        the robot's certified/executed action actually made it act (a
    //                   motion, not a forced W).
    // A robot that WANTED to move but did NOT accrues one more tick of age (it yielded);
    // a robot that moved (or had no demand this cycle) resets to 0. Throws on a length
    // mismatch. Deterministic and total.
    void update(const std::vector<char>& wanted_move, const std::vector<char>& moved) {
        const std::size_t n = wait_age_.size();
        if (wanted_move.size() != n || moved.size() != n) {
            throw std::invalid_argument("FairnessLedger::update: length mismatch");
        }
        for (std::size_t i = 0; i < n; ++i) {
            if (moved[i]) {
                wait_age_[i] = 0;  // it advanced -> starvation cleared
            } else if (wanted_move[i]) {
                ++wait_age_[i];    // it yielded again -> accrue age (raises priority)
            } else {
                wait_age_[i] = 0;  // no demand this cycle -> not starving
            }
        }
    }

    // The accrued wait age for a fleet position (0 outside range). Higher == waited longer
    // == higher priority next cycle (fed into PriorityInputs::blocked_age).
    long long wait_age(int robot) const {
        if (robot < 0 || robot >= static_cast<int>(wait_age_.size())) return 0;
        return wait_age_[static_cast<std::size_t>(robot)];
    }

    void reset() {
        for (long long& a : wait_age_) a = 0;
    }

private:
    std::vector<long long> wait_age_;
};

}  // namespace atlas

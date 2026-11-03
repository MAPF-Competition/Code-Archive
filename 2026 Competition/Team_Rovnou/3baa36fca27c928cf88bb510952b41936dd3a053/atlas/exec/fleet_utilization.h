#pragma once
// atlas::FleetUtilization -- the gate that would have caught the frozen fleet.
// Framework-FREE: standard library + atlas headers only.
//
// WHY IT EXISTS. R7's named liveness gate was all_wait_streak_max <= 2, and it PASSED
// on every map -- while fulfill's fleet stood still for 80% of every agent-tick and
// completed 428 tasks against the reference planner's 5,184. The gate was not lying;
// it was measuring the wrong thing. A streak counts CONSECUTIVE windows in which NOT
// ONE robot in the whole fleet moved. A fleet where 5% of robots trickle forward while
// 95% stand with an empty queue never trips it. "Not totally dead" is not "working".
//
// So this ledger measures UTILISATION, and it separates the two reasons a robot stands
// still -- because they have different owners:
//
//   * BLOCKED  -- it has an errand, it has staged work, and the executor's certificate
//                 STOPped it this tick. Something is in the way. This is CONGESTION,
//                 and it is legitimate: the reference planner's fleet is blocked 22% of
//                 its agent-ticks too.
//   * STARVED  -- it has an errand and its queue is EMPTY. Nothing is in the way. It is
//                 standing still because the PLANNER GAVE IT NOTHING TO DO. There is no
//                 innocent reading of this: it is always a supply failure, and it is the
//                 defect the streak gate could not see.
//
// The physics fixes the bar. One planning window is min_comm_time / simulator_time_limit
// = 10 ticks; one action takes d = 3 ticks. A robot therefore needs ~3.3 staged motions
// per window to be busy for all of it. Anything less and it idles the remainder BY
// CONSTRUCTION -- so starvation is a property of the plan, measurable without knowing
// anything about the map.
//
// NO_PROGRESS is the third: a robot that holds an errand and has executed no motion at
// all for a long stretch is stuck, whatever the aggregate says. A fleet can look busy in
// the mean while a tail of robots is welded to the floor.
#include <algorithm>
#include <cstddef>
#include <vector>

namespace atlas {

// The named bars. They are DEFAULTS, not law: the entry can override them, and the
// verdict is reported either way. What is not negotiable is that they are MEASURED and
// PRINTED, because the whole failure above was a number nobody had.
struct FleetGateBars {
    // A robot with an errand and an empty queue, over robot-ticks with an errand.
    // A quarter is already generous: the reference planner's executor ALWAYS appends,
    // so its steady-state starvation is near zero.
    double max_starved_share = 0.25;
    // Robots holding an errand that executed NO motion for `no_progress_ticks`, over
    // robots holding an errand. A stuck tail is a freeze whatever the mean says.
    double max_no_progress_share = 0.10;
    int no_progress_ticks = 300;
};

class FleetUtilization {
public:
    explicit FleetUtilization(int robot_count)
        : n_(robot_count < 0 ? 0 : robot_count),
          ticks_since_motion_(static_cast<std::size_t>(n_), 0),
          errand_(static_cast<std::size_t>(n_), 0) {}

    // The planner's view of who is trying to get somewhere. Refreshed once per planning
    // window, on the thread that owns the plan handover.
    void set_errands(const std::vector<char>& errand) {
        const std::size_t m = std::min(errand.size(), errand_.size());
        for (std::size_t i = 0; i < m; ++i) errand_[i] = errand[i];
    }

    // ONE simulator tick, for one robot. `queue_empty` is its staged residual;
    // `moving` is true when it is executing a motion this tick (a GO on a motion, or a
    // committed action still running); `delayed` is the exogenous delay, which is
    // nobody's fault and is excluded from every share.
    void tick(int r, bool queue_empty, bool moving, bool delayed,
              bool stopped_by_order = false) {
        if (r < 0 || r >= n_) return;
        const std::size_t ri = static_cast<std::size_t>(r);
        if (moving) {
            ticks_since_motion_[ri] = 0;
        } else {
            ++ticks_since_motion_[ri];
        }
        if (delayed) {
            ++delayed_ticks_;
            return;
        }
        if (errand_[ri] == 0) {
            ++idle_ticks_;  // no errand: the scheduler's account, not the planner's
            return;
        }
        ++errand_ticks_;
        if (moving) {
            ++moving_ticks_;
        } else if (queue_empty) {
            ++starved_ticks_;  // THE DEFECT: nothing in the way, nothing to do
        } else if (stopped_by_order) {
            // The TPG held it: the cell is free, the certificate would allow it, but the
            // plan says another robot goes first. A DIFFERENT owner from congestion --
            // if this is large, the ORDER is the thing throttling the fleet, and lumping
            // it in with "blocked" would hide that behind a word that means "traffic".
            ++blocked_by_order_ticks_;
        } else {
            ++blocked_ticks_;  // congestion: work staged, the certificate said no
        }
    }

    // Sampled once per window (cheap): robots with an errand that have not moved for a
    // long stretch. Recorded as a running MAXIMUM, so a freeze that heals still shows.
    void sample_no_progress(const FleetGateBars& bars) {
        long long with_errand = 0;
        long long stuck = 0;
        for (int r = 0; r < n_; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            if (errand_[ri] == 0) continue;
            ++with_errand;
            if (ticks_since_motion_[ri] >= bars.no_progress_ticks) ++stuck;
        }
        ++samples_;
        if (with_errand > 0) {
            const double share = static_cast<double>(stuck) / static_cast<double>(with_errand);
            if (share > no_progress_share_max_) no_progress_share_max_ = share;
        }
        no_progress_robots_max_ = std::max(no_progress_robots_max_, stuck);
    }

    long long errand_ticks() const { return errand_ticks_; }
    long long moving_ticks() const { return moving_ticks_; }
    long long starved_ticks() const { return starved_ticks_; }
    long long blocked_ticks() const { return blocked_ticks_; }
    long long blocked_by_order_ticks() const { return blocked_by_order_ticks_; }
    long long delayed_ticks() const { return delayed_ticks_; }
    long long idle_ticks() const { return idle_ticks_; }
    long long no_progress_robots_max() const { return no_progress_robots_max_; }
    double no_progress_share_max() const { return no_progress_share_max_; }

    // Of the ticks a robot HAD somewhere to be, the share it stood still with an empty
    // queue. This is the planner's supply failure, isolated from congestion.
    double starved_share() const {
        return errand_ticks_ > 0
                   ? static_cast<double>(starved_ticks_) / static_cast<double>(errand_ticks_)
                   : 0.0;
    }
    double moving_share() const {
        return errand_ticks_ > 0
                   ? static_cast<double>(moving_ticks_) / static_cast<double>(errand_ticks_)
                   : 0.0;
    }

    bool starvation_gate_passes(const FleetGateBars& bars) const {
        return starved_share() <= bars.max_starved_share;
    }
    bool no_progress_gate_passes(const FleetGateBars& bars) const {
        return no_progress_share_max_ <= bars.max_no_progress_share;
    }
    bool passes(const FleetGateBars& bars) const {
        return starvation_gate_passes(bars) && no_progress_gate_passes(bars);
    }

private:
    int n_;
    std::vector<int> ticks_since_motion_;
    std::vector<char> errand_;
    long long errand_ticks_ = 0;
    long long moving_ticks_ = 0;
    long long starved_ticks_ = 0;
    long long blocked_ticks_ = 0;
    long long blocked_by_order_ticks_ = 0;
    long long delayed_ticks_ = 0;
    long long idle_ticks_ = 0;
    long long samples_ = 0;
    long long no_progress_robots_max_ = 0;
    double no_progress_share_max_ = 0.0;
};

}  // namespace atlas

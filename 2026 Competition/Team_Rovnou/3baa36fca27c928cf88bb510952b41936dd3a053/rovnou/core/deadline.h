#pragma once
#include <algorithm>
#include <cstdint>

namespace rovnou {

class WorkBudget {
  public:
    explicit WorkBudget(std::int64_t limit) : limit_(std::max<std::int64_t>(0, limit)) {}

    bool consume(std::int64_t units = 1) {
        if (limit_ == 0) return true;
        if (used_ + units > limit_) return false;
        used_ += units;
        return true;
    }

    std::int64_t used() const { return used_; }
    std::int64_t limit() const { return limit_; }
    bool exhausted() const { return limit_ > 0 && used_ >= limit_; }

  private:
    std::int64_t limit_;
    std::int64_t used_ = 0;
};

// The plan call's SHARED work currency (X-1b).
//
// The skeleton deadline below priced only PIBT's candidate evaluations, which
// is not where a plan call dies: on warehouse the budget is spent building the
// per-cycle congestion distance fields (a Dijkstra over ~70k cells for every
// distinct goal), and the run collapsed to tasks=0 while deadline_fires stayed
// at 0 because the currency could not see that phase.
//
// A build is charged a STATIC cost -- the number of states in the field, i.e.
// walkable cells (times four when the field is orientation-expanded). It is
// not the measured expansion count, deliberately: the per-goal builds run as a
// fork-join burst, so a measured counter would be charged in thread-completion
// order and the resulting build/skip decisions would differ run to run. The
// static cost is proportional to the expansion count and depends only on the
// grid, so replay stays byte-identical for any thread count.
//
// PIBT is never charged here. It keeps its own reserved bound so that running
// out of field budget DEGRADES the heuristic (a goal falls back to its
// unpriced field) instead of starving the fleet.
class WorkMeter {
  public:
    // `field_budget` of 0 means unlimited (the historical behaviour, and what
    // every deadline-off run gets).
    explicit WorkMeter(std::int64_t field_budget)
        : field_budget_(std::max<std::int64_t>(0, field_budget)) {}

    // Units available to the field phase after PIBT's reserve is set aside.
    // Clamped to >= 1: 0 is the unlimited sentinel, so a starved budget must
    // degrade everything rather than silently become infinite.
    static std::int64_t field_budget_from_ms(int plan_budget_ms,
                                             int units_per_ms,
                                             std::int64_t pibt_reserve) {
        const std::int64_t total =
            static_cast<std::int64_t>(std::max(0, plan_budget_ms)) *
            static_cast<std::int64_t>(std::max(1, units_per_ms));
        return std::max<std::int64_t>(
            1, total - std::max<std::int64_t>(0, pibt_reserve));
    }

    void charge_field_build(std::int64_t units) {
        field_units_ += std::max<std::int64_t>(0, units);
        ++field_builds_;
    }

    bool field_exhausted() const {
        return field_budget_ > 0 && field_units_ >= field_budget_;
    }

    // A goal that wanted a priced field and got its unpriced one instead.
    void note_degraded_goal() { ++degraded_goals_; }

    // The deadline FIRED iff it actually changed what the planner saw. An
    // exhausted budget that never had to refuse a build changed nothing.
    bool fired() const { return degraded_goals_ > 0; }

    std::int64_t field_budget() const { return field_budget_; }
    std::int64_t field_units() const { return field_units_; }
    std::int64_t field_builds() const { return field_builds_; }
    std::int64_t degraded_goals() const { return degraded_goals_; }

  private:
    std::int64_t field_budget_;
    std::int64_t field_units_ = 0;
    std::int64_t field_builds_ = 0;
    std::int64_t degraded_goals_ = 0;
};

// (X-1a's WorkDeadline, which scaled PIBT's work bound by plan_budget_ms, is
// deliberately gone. It could not fire: its floor was 32n and its base was
// max(4000, 32n), so for any fleet of 125 agents or more the two coincided and
// `cut()` was identically false, whatever the budget. And cutting PIBT is the
// wrong response to a short call anyway -- the planner should price less, not
// plan less. WorkMeter replaces it.)

}  // namespace rovnou

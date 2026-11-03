#pragma once
#include <algorithm>
#include <cassert>
#include <sstream>
#include <string>
#include <vector>

#include "../../core/grid.h"
#include "../../core/oracle.h"
#include "../../core/types.h"

namespace rovnou::test {

struct DelayEvent {
    Tick tick = 0;
    AgentId agent = kNoAgent;
    std::int16_t duration = 0;
};

struct TimedAgent {
    Cell loc = kNoCell;
    Cell target = kNoCell;
    Cell move_from = kNoCell;
    Cell move_to = kNoCell;
    std::int16_t action_ticks_left = 0;
    std::int16_t delay_ticks_left = 0;
};

class TimedArena {
  public:
    TimedArena(Grid grid, Oracle oracle, std::vector<TimedAgent> agents,
               std::vector<DelayEvent> delays)
        : grid_(std::move(grid)),
          oracle_(std::move(oracle)),
          agents_(std::move(agents)),
          delays_(std::move(delays)) {
        std::stable_sort(delays_.begin(), delays_.end(),
                         [](const DelayEvent& a, const DelayEvent& b) {
                             if (a.tick != b.tick) return a.tick < b.tick;
                             return a.agent < b.agent;
                         });
        assert_safe_positions();
    }

    const std::vector<TimedAgent>& agents() const { return agents_; }

    void tick(Tick now) {
        apply_delays(now);

        std::vector<TimedAgent> next = agents_;
        for (size_t i = 0; i < next.size(); ++i) {
            TimedAgent& agent = next[i];
            if (agent.delay_ticks_left > 0) {
                agent.delay_ticks_left -= 1;
                continue;
            }
            if (agent.action_ticks_left > 0) {
                agent.action_ticks_left -= 1;
                if (agent.action_ticks_left == 0) {
                    agent.loc = agent.move_to;
                    agent.move_from = agent.loc;
                    agent.move_to = agent.loc;
                }
                continue;
            }
            if (agent.loc == agent.target) continue;
            const Cell chosen = choose_next(agent.loc, agent.target);
            if (chosen != agent.loc) {
                agent.move_from = agent.loc;
                agent.move_to = chosen;
                agent.action_ticks_left = kActionTicks - 1;
            }
        }
        agents_ = next;
        assert_safe_positions();
        assert_no_swap_edges();
    }

    std::string snapshot_line(Tick tick) const {
        std::ostringstream out;
        out << "tick=" << tick;
        for (size_t i = 0; i < agents_.size(); ++i) {
            out << " a" << i << "=" << agents_[i].loc;
            out << ":" << agents_[i].action_ticks_left;
            out << ":" << agents_[i].delay_ticks_left;
        }
        return out.str();
    }

  private:
    static constexpr std::int16_t kActionTicks = 3;

    Cell choose_next(Cell from, Cell target) const {
        Cell best = from;
        int best_dist = oracle_.dist(from, target);
        if (best_dist < 0) best_dist = 1 << 20;
        Cell nb[4];
        const int count = grid_.neighbors(from, nb);
        for (int i = 0; i < count; ++i) {
            const int d = oracle_.dist(nb[i], target);
            const int score = d < 0 ? 1 << 20 : d;
            if (score < best_dist || (score == best_dist && nb[i] < best)) {
                best = nb[i];
                best_dist = score;
            }
        }
        return best;
    }

    void apply_delays(Tick now) {
        while (delay_cursor_ < delays_.size() &&
               delays_[delay_cursor_].tick == now) {
            const DelayEvent& event = delays_[delay_cursor_];
            if (event.agent >= 0 &&
                event.agent < static_cast<AgentId>(agents_.size())) {
                TimedAgent& agent = agents_[static_cast<size_t>(event.agent)];
                agent.delay_ticks_left =
                    std::max<std::int16_t>(agent.delay_ticks_left,
                                           event.duration);
            }
            ++delay_cursor_;
        }
    }

    void assert_safe_positions() const {
        std::vector<AgentId> occ(static_cast<size_t>(grid_.cells()), kNoAgent);
        for (AgentId agent = 0; agent < static_cast<AgentId>(agents_.size());
             ++agent) {
            const Cell loc = agents_[static_cast<size_t>(agent)].loc;
            assert(grid_.walkable(loc));
            assert(occ[static_cast<size_t>(loc)] == kNoAgent);
            occ[static_cast<size_t>(loc)] = agent;
        }
    }

    void assert_no_swap_edges() const {
        for (size_t i = 0; i < agents_.size(); ++i) {
            if (agents_[i].action_ticks_left <= 0) continue;
            for (size_t j = i + 1; j < agents_.size(); ++j) {
                if (agents_[j].action_ticks_left <= 0) continue;
                const bool swap = agents_[i].move_from == agents_[j].move_to &&
                                  agents_[i].move_to == agents_[j].move_from;
                assert(!swap);
            }
        }
    }

    Grid grid_;
    Oracle oracle_;
    std::vector<TimedAgent> agents_;
    std::vector<DelayEvent> delays_;
    size_t delay_cursor_ = 0;
};

inline std::string run_timed_trace(TimedArena arena, Tick ticks) {
    std::ostringstream out;
    for (Tick tick = 0; tick < ticks; ++tick) {
        out << arena.snapshot_line(tick) << "\n";
        arena.tick(tick);
    }
    return out.str();
}

inline std::vector<DelayEvent> adversarial_near_goal_delays(
    const Oracle& oracle, const std::vector<TimedAgent>& agents,
    Tick first_tick, Tick stride, int events, std::int16_t duration) {
    std::vector<AgentId> order;
    order.reserve(agents.size());
    for (AgentId agent = 0; agent < static_cast<AgentId>(agents.size());
         ++agent) {
        order.push_back(agent);
    }
    std::stable_sort(order.begin(), order.end(), [&](AgentId lhs, AgentId rhs) {
        const TimedAgent& a = agents[static_cast<size_t>(lhs)];
        const TimedAgent& b = agents[static_cast<size_t>(rhs)];
        int da = oracle.dist(a.loc, a.target);
        int db = oracle.dist(b.loc, b.target);
        if (da < 0) da = 1 << 20;
        if (db < 0) db = 1 << 20;
        if (da != db) return da < db;
        return lhs < rhs;
    });

    std::vector<DelayEvent> delays;
    if (order.empty() || events <= 0) return delays;
    delays.reserve(static_cast<size_t>(events));
    for (int i = 0; i < events; ++i) {
        delays.push_back(DelayEvent{
            static_cast<Tick>(first_tick + stride * i),
            order[static_cast<size_t>(i) % order.size()],
            duration,
        });
    }
    return delays;
}

}  // namespace rovnou::test

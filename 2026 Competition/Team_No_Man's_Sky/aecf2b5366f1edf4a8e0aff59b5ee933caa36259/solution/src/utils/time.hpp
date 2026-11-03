#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <limits>

namespace straple {

using TimePoint = std::chrono::steady_clock::time_point;
using Milliseconds = std::chrono::milliseconds;
using Nanoseconds = std::chrono::nanoseconds;

TimePoint get_now();

// Deadline — cooperative-выход по РЕАЛЬНОМУ времени (planning-54/55). disarmed (default) →
// expired() всегда false («всё ок, продолжай работать»). arm(when) → expired() true после
// момента when. Идея: не считать «через N тиков пройдёт T времени», а проставить дедлайн
// по ФАКТУ в тот тик, когда результат нужен. Executor arm'ит planner_solve_deadline() на
// step-boundary тике (когда план понадобился) = tick_start + (move_tl − margin − transfer);
// worker-solve (pepibtx/epibtx/epibt) проверяет expired() и выходит НЕМЕДЛЕННО с лучшим
// найденным планом → executor всегда забирает в пределах своего move_tl-окна →
// Simulator::move не штампует dead-тики (executor block > move_tl → мёртвый тик →
// congestion spiral). Это ЕДИНСТВЕННЫЙ штатный механизм остановки STEP-worker'а: end_time
// job'а — лишь дальний safety-cap на случай, когда arm не случится (конец прогона).
// thread-safe (atomic): executor arm/disarm на main, worker читает expired() на своём потоке.
class Deadline {
public:
    void arm(TimePoint when) {
        deadline_ns_.store(std::chrono::duration_cast<Nanoseconds>(
                                   when.time_since_epoch()).count(),
                           std::memory_order_relaxed);
    }
    void disarm() {
        deadline_ns_.store(std::numeric_limits<int64_t>::max(),
                           std::memory_order_relaxed);
    }
    [[nodiscard]] bool expired_at(TimePoint now) const {
        // disarmed == max() → now никогда не достигнет (steady_clock от boot ≪ 292 года) → false.
        return std::chrono::duration_cast<Nanoseconds>(now.time_since_epoch()).count()
                >= deadline_ns_.load(std::memory_order_relaxed);
    }
    [[nodiscard]] bool expired() const {
        return expired_at(get_now());
    }

private:
    std::atomic<int64_t> deadline_ns_{std::numeric_limits<int64_t>::max()};
};

// Глобальный planner-solve дедлайн: executor (main) arm/disarm'ит, worker-solve читает.
Deadline &planner_solve_deadline();

// Единая проверка выхода solve-циклов планеров: собственный end_time солвера (SYNC-бюджет
// или safety-cap STEP-job'а) ЛИБО cooperative-дедлайн executor'а. Один get_now() на обе.
[[nodiscard]] inline bool planner_deadline_reached(TimePoint end_time) {
    const TimePoint now = get_now();
    return now >= end_time || planner_solve_deadline().expired_at(now);
}

class Timer {
    TimePoint start;

public:
    Timer();

    [[nodiscard]] uint64_t get_ms() const;

    [[nodiscard]] uint64_t get_ns() const;

    void reset();
};

}

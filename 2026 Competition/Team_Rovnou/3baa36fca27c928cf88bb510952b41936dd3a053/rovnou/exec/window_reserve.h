#pragma once
#include <algorithm>
#include <utility>
#include <vector>

#include "../core/types.h"

namespace rovnou {

struct ReservationWindow {
    AgentId agent = kNoAgent;
    Cell cell = kNoCell;
    Tick t_in = 0;
    Tick t_out = 0;
    Tick slack = 0;
};

struct ReservationResult;

class ReservationTable {
  public:
    ReservationTable() = default;

    ReservationResult reserve(const ReservationWindow& window) const;

    const std::vector<ReservationWindow>& windows() const {
        return windows_;
    }

  private:
    std::vector<ReservationWindow> windows_;

    explicit ReservationTable(std::vector<ReservationWindow> windows)
        : windows_(std::move(windows)) {}

    friend struct ReservationResult;
};

struct ReservationResult {
    bool accepted = false;
    ReservationTable table;
};

inline bool windows_overlap(const ReservationWindow& a,
                            const ReservationWindow& b) {
    if (a.cell != b.cell) return false;
    const Tick a_start = a.t_in - a.slack;
    const Tick a_end = a.t_out + a.slack;
    const Tick b_start = b.t_in - b.slack;
    const Tick b_end = b.t_out + b.slack;
    return std::max(a_start, b_start) < std::min(a_end, b_end);
}

inline ReservationResult ReservationTable::reserve(
    const ReservationWindow& window) const {
    for (const ReservationWindow& existing : windows_) {
        if (windows_overlap(existing, window)) {
            return ReservationResult{false, *this};
        }
    }
    std::vector<ReservationWindow> next = windows_;
    next.push_back(window);
    return ReservationResult{true, ReservationTable(std::move(next))};
}

}  // namespace rovnou

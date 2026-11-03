#pragma once
#include <array>
#include <cstdint>
#include <sstream>
#include <string>

namespace rovnou {

enum class WaitCode : std::uint8_t {
    kForward = 0,
    kParked,
    kIdle,
    kDelaySelf,
    kExecStop,
    kHeadOn,
    kDelayAmp,
    kQueue,
    kRot,
    kDeadhead,
    kWaitPlan,
    kCount,
};

class AgentTickLedger {
  public:
    AgentTickLedger with(WaitCode code, std::uint64_t count) const {
        AgentTickLedger next = *this;
        next.counts_[index(code)] += count;
        return next;
    }

    std::uint64_t count(WaitCode code) const {
        return counts_[index(code)];
    }

    std::uint64_t total() const {
        std::uint64_t sum = 0;
        for (std::uint64_t value : counts_) sum += value;
        return sum;
    }

    bool covers(std::uint64_t fleet, std::uint64_t ticks) const {
        return total() == fleet * ticks;
    }

    std::string to_line(const std::string& prefix) const {
        std::ostringstream out;
        out << prefix << " total=" << total();
        for (std::uint8_t i = 0; i < static_cast<std::uint8_t>(WaitCode::kCount);
             ++i) {
            const WaitCode code = static_cast<WaitCode>(i);
            out << ' ' << name(code) << '=' << count(code);
        }
        return out.str();
    }

    static const char* name(WaitCode code) {
        switch (code) {
            case WaitCode::kForward: return "FORWARD";
            case WaitCode::kParked: return "PARKED";
            case WaitCode::kIdle: return "IDLE";
            case WaitCode::kDelaySelf: return "DLY-SELF";
            case WaitCode::kExecStop: return "EXEC-STOP";
            case WaitCode::kHeadOn: return "HEADON";
            case WaitCode::kDelayAmp: return "DLY-AMP";
            case WaitCode::kQueue: return "QUEUE";
            case WaitCode::kRot: return "ROT";
            case WaitCode::kDeadhead: return "DEADHEAD";
            case WaitCode::kWaitPlan: return "WAIT-PLAN";
            case WaitCode::kCount: return "COUNT";
        }
        return "UNKNOWN";
    }

  private:
    static constexpr size_t index(WaitCode code) {
        return static_cast<size_t>(code);
    }

    std::array<std::uint64_t, static_cast<size_t>(WaitCode::kCount)> counts_{};
};

}  // namespace rovnou

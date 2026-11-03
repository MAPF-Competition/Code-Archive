#pragma once
#include <cstdint>

#include "types.h"

namespace rovnou {

class SplitMix64 {
  public:
    explicit SplitMix64(std::uint64_t seed) : state_(seed) {}

    std::uint64_t next() {
        std::uint64_t z = (state_ += 0x9E3779B97F4A7C15ull);
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
        return z ^ (z >> 31);
    }

    static std::uint32_t seed_for_agent(std::uint64_t base, AgentId agent) {
        SplitMix64 rng(base ^ (0xA24BAED4963EE407ull +
                               static_cast<std::uint64_t>(agent)));
        return static_cast<std::uint32_t>(rng.next() >> 32);
    }

    static std::uint32_t seed_for_cell(std::uint64_t base, Cell cell) {
        SplitMix64 rng(base ^ (0x9FB21C651E98DF25ull +
                               static_cast<std::uint64_t>(cell)));
        return static_cast<std::uint32_t>(rng.next() >> 32);
    }

  private:
    std::uint64_t state_;
};

}  // namespace rovnou

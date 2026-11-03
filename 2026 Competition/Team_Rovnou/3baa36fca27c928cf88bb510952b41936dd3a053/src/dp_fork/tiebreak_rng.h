#pragma once
#include <cstdint>
#include <cstdlib>

namespace DPFork {

// Successor tie-break source for causalPIBT.
//
// Ordinary production rollouts preserve the historical process-global rand()
// stream. Only parallel restart workers switch to the deterministic stream
// below, because rand() would be a shared-state data race across workers.
//
// splitmix64 advance: the caller threads ONE `uint64_t` state per rollout,
// seeded from seed_for(episode, restart) (call-order derived, never wall clock,
// R5), so every parallel restart tie-break stream is reproducible and isolated.
// Returns a non-negative int (matching rand()'s 0..INT_MAX domain so the
// existing PIBT_C tie-break field semantics are unchanged).
inline int tiebreak(std::uint64_t& state) {
    state += 0x9e3779b97f4a7c15ULL;
    std::uint64_t z = state;
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
    z = z ^ (z >> 31);
    return static_cast<int>(z & 0x7fffffffULL);
}

struct TiebreakSource {
    std::uint64_t state = 0;
    bool deterministic = false;
};

inline TiebreakSource legacy_tiebreak_source() {
    return {};
}

inline TiebreakSource deterministic_tiebreak_source(std::uint64_t seed) {
    TiebreakSource source;
    source.state = seed;
    source.deterministic = true;
    return source;
}

inline int next_tiebreak(TiebreakSource& source) {
    return source.deterministic ? tiebreak(source.state) : std::rand();
}

}  // namespace DPFork

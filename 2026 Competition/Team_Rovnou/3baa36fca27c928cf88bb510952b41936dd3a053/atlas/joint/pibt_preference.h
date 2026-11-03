#pragma once
// atlas::pibt -- THE CELL-RANKING CONTRACT, factored out of pibt.cpp (A0).
// Framework-FREE: standard library only.
//
// WHY THIS LIVES IN ONE PLACE. pibt.cpp ranks a robot's five candidate cells and it did so with
// three pieces of rule spelled inline: the Cand key, the deterministic tie_break, and the two-level
// order (guide_miss first, then the existing Atlas order). The guidance counters ALSO need to know
// what Atlas WOULD have preferred un-guided, so the rule was already being read from two places --
// and a second, drifting copy of a comparator is exactly how a "behaviour-neutral" refactor stops
// being neutral. Lifting the rule here makes it a single named contract:
//
//   * ranks_before_unguided -- the EXISTING Atlas order (h, then the faced cell, then the
//     deterministic tie-break). The only order the fleet has ever shipped.
//   * preference_less -- the guide_miss key as a strict PREFIX of that order: it dominates when it
//     differs and falls through to ranks_before_unguided when it agrees. This is byte-for-byte the
//     comparator pibt.cpp's final std::sort used to spell as an inline lambda.
//
// Shared functions are `inline` so every translation unit that includes this header agrees on one
// definition (COMDAT-folded), with no ODR hazard.
#include <cstdint>

namespace atlas {

struct Cand {
    // 0 == this IS the guidance cell, or this robot has no guidance. Unguided, every candidate
    // scores 0 here, the key is inert, and the order below is bit-identical to the shipped one.
    int guide_miss;
    long long h;             // CELL distance from this candidate to the errand
    int forward;             // 0 if this is the cell the robot already faces, else 1
    std::uint64_t tb;        // deterministic tie-break
    int cell;
};

// A deterministic stand-in for the reference's rand() tie-break. PIBT needs candidates
// that score EQUALLY to be split in a way that does not correlate across robots (a
// fixed order makes a whole crowd pick the same lane and jam), but atlas may never be
// nondeterministic. splitmix64 over (robot, step, cell) is both: stable across runs and
// hosts, uncorrelated across robots.
inline std::uint64_t tie_break(int robot, int step, int cell) {
    std::uint64_t x = static_cast<std::uint64_t>(robot) * 0x9E3779B97F4A7C15ull;
    x ^= static_cast<std::uint64_t>(step) * 0xBF58476D1CE4E5B9ull;
    x ^= static_cast<std::uint64_t>(cell) * 0x94D049BB133111EBull;
    x += 0x9E3779B97F4A7C15ull;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ull;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBull;
    return x ^ (x >> 31);
}

// THE EXISTING ATLAS RANKING, and the only one. Factored out so the guidance counters can report
// what Atlas WOULD have preferred without a second, drifting copy of the rule: the guidance key
// is a PREFIX of this order, never a replacement for it.
inline bool ranks_before_unguided(const Cand& a, const Cand& b) {
    if (a.h != b.h) return a.h < b.h;                          // closer to the errand first
    if (a.forward != b.forward) return a.forward < b.forward;  // no needless turn
    return a.tb < b.tb;                                        // deterministic, uncorrelated
}

// The guidance key FIRST, then the existing Atlas order. A guide_miss==0 candidate (the guidance
// cell, or a robot with no guidance) precedes a guide_miss==1 candidate however much worse its h,
// forward and tie are; among equal guide_miss the order is EXACTLY ranks_before_unguided -- so among
// cells that are equally close, the one the robot already faces wins (a rotation is three certain
// ticks that move it nowhere). This is the comparator pibt.cpp's final std::sort used to spell
// inline.
//
// CONGESTION IS NOT A KEY HERE, deliberately. It used to be, as a key below forward, and it was
// NULL -- a lexicographic tie-break can only speak when everything above it is exactly equal (1.9%
// of decisions). The price of congestion belongs in the FIELD that computes `h`, which is where a
// cost has to be to matter. The guidance key is not an exception to that lesson: it sits ABOVE
// everything, so it speaks on every decision it is present for -- and only a search ever puts it
// there.
inline bool preference_less(const Cand& a, const Cand& b) {
    if (a.guide_miss != b.guide_miss) return a.guide_miss < b.guide_miss;
    return ranks_before_unguided(a, b);
}

}  // namespace atlas

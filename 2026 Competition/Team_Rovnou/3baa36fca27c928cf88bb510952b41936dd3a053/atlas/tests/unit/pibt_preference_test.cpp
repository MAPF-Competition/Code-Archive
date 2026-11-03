// THE CELL-RANKING CONTRACT IS PURE, AND IT MUST STAY BYTE-IDENTICAL TO THE SHIPPED SORT.
// Framework-FREE: stdlib + atlas headers only.
//
// A0 lifts the ranking rule out of pibt.cpp so it lives in ONE place: the Cand struct, the
// deterministic tie_break, the un-guided order (h -> forward -> tie), and preference_less --
// the guide_miss-then-un-guided comparator that pibt.cpp's final std::sort used to spell inline.
// This test PINS that contract so the extraction can be proven behaviour-neutral:
//
//   1. the un-guided order (h, forward, tie) reproduced EXACTLY on constructed Cand arrays;
//   2. the guided key is a strict PREFIX -- guide_miss dominates, and among equal guide_miss the
//      order falls through to exactly the un-guided rule (preference_less == ranks_before_unguided
//      whenever guide_miss agrees);
//   3. exact-equality candidates resolve by tie_break, deterministically and stably, and two Cands
//      identical in every field are EQUIVALENT under the strict-weak-ordering (neither precedes);
//   4. tie_break is a PURE function of (robot, step, cell): same key -> same value, distinct keys ->
//      distinct values, and -- the anti-jam property -- it does NOT correlate across robots, so a
//      crowd all weighing the same two cells does not unanimously pick the same lane.
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "joint/pibt_preference.h"

namespace {

int failures = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        ++failures;
        std::printf("  FAIL: %s\n", what);
    }
}

// Build a Cand by field, using `cell` as a stable identity so a sorted order can be asserted by
// reading the cells back out.
atlas::Cand mk(int guide_miss, long long h, int forward, std::uint64_t tb, int cell) {
    return atlas::Cand{guide_miss, h, forward, tb, cell};
}

std::vector<int> cells_after_sort(std::vector<atlas::Cand> v) {
    std::sort(v.begin(), v.end(), atlas::preference_less);
    std::vector<int> out;
    out.reserve(v.size());
    for (const atlas::Cand& c : v) out.push_back(c.cell);
    return out;
}

// (1) THE UN-GUIDED ORDER, REPRODUCED EXACTLY. Every candidate is guided-neutral (guide_miss == 0),
// so the whole order is decided by h, then forward (the cell the robot already faces first), then
// the deterministic tie-break -- the three keys of ranks_before_unguided, in that priority.
void test_the_unguided_order_is_h_then_forward_then_tie() {
    // Identity by cell:  A=10 B=11 C=12 D=13 E=14
    //   A: h=5 f=1 tb=100     E: h=5 f=0 tb=1      (same h as A; f=0 beats f=1 -> E before A)
    //   B: h=3 f=1 tb=200     C: h=3 f=0 tb=999    D: h=3 f=0 tb=50
    // h=3 group: forward 0 before 1 -> {C,D} before B; among f=0, smaller tb first -> D before C.
    // Expected: D(13) C(12) B(11) E(14) A(10).
    const std::vector<atlas::Cand> v = {
        mk(0, 5, 1, 100, 10),  // A
        mk(0, 3, 1, 200, 11),  // B
        mk(0, 3, 0, 999, 12),  // C
        mk(0, 3, 0, 50, 13),   // D
        mk(0, 5, 0, 1, 14),    // E
    };
    const std::vector<int> got = cells_after_sort(v);
    const std::vector<int> want = {13, 12, 11, 14, 10};
    check(got == want,
          "the un-guided order is h ASC, then forward ASC (the faced cell first), then tie-break "
          "ASC -- reproduced exactly on a constructed array");

    // And the pairwise rule agrees with each key in isolation.
    check(atlas::ranks_before_unguided(mk(0, 3, 1, 0, 0), mk(0, 5, 1, 0, 1)),
          "closer to the errand ranks first (h dominates forward and tie)");
    check(atlas::ranks_before_unguided(mk(0, 4, 0, 999, 0), mk(0, 4, 1, 0, 1)),
          "at equal h, the cell the robot already faces ranks first (forward before tie)");
    check(atlas::ranks_before_unguided(mk(0, 4, 1, 7, 0), mk(0, 4, 1, 8, 1)),
          "at equal h and forward, the smaller tie-break ranks first");
    check(!atlas::ranks_before_unguided(mk(0, 4, 1, 8, 0), mk(0, 4, 1, 7, 1)),
          "and the tie-break order is strict (the larger never precedes the smaller)");
}

// (2) THE GUIDE_MISS KEY IS A STRICT PREFIX. A guided candidate (guide_miss==0) precedes an
// un-guided one (guide_miss==1) no matter how much WORSE it is on every other key; and among equal
// guide_miss, preference_less is byte-for-byte the un-guided rule.
void test_guide_miss_dominates_then_falls_through() {
    // P is guided but terrible; Q is un-guided but perfect. P must still win.
    const atlas::Cand p = mk(0, 1000, 1, 0xFFFFFFFFFFFFFFFFull, 1);
    const atlas::Cand q = mk(1, 0, 0, 0, 2);
    check(atlas::preference_less(p, q),
          "guide_miss dominates: a guided candidate precedes an un-guided one however much worse "
          "its h/forward/tie are");
    check(!atlas::preference_less(q, p),
          "and the relation is antisymmetric across the guide_miss boundary");
    check(cells_after_sort({q, p}) == std::vector<int>({1, 2}),
          "so the guided candidate sorts first regardless of input order");

    // Among equal guide_miss, the order falls through to EXACTLY ranks_before_unguided.
    // R,S,T are all guided (guide_miss==0):  T(h4) beats S(h5,f0) beats R(h5,f1).
    const atlas::Cand r = mk(0, 5, 1, 10, 3);
    const atlas::Cand s = mk(0, 5, 0, 10, 4);
    const atlas::Cand t = mk(0, 4, 1, 10, 5);
    check(cells_after_sort({r, s, t}) == std::vector<int>({5, 4, 3}),
          "among equal guide_miss the order is exactly the un-guided rule (h, then forward)");
    check(atlas::preference_less(r, s) == atlas::ranks_before_unguided(r, s) &&
              atlas::preference_less(s, r) == atlas::ranks_before_unguided(s, r) &&
              atlas::preference_less(r, t) == atlas::ranks_before_unguided(r, t) &&
              atlas::preference_less(t, r) == atlas::ranks_before_unguided(t, r),
          "preference_less is byte-for-byte ranks_before_unguided whenever guide_miss agrees -- the "
          "guided key is a PREFIX, never a replacement");

    // A worse guide_miss is never rescued by a better secondary key, in either direction.
    check(atlas::preference_less(mk(0, 9, 1, 999, 6), mk(1, 0, 0, 0, 7)),
          "guide_miss 0 precedes guide_miss 1 even when every other key is worse");
    check(!atlas::preference_less(mk(1, 0, 0, 0, 8), mk(0, 9, 1, 999, 9)),
          "and guide_miss 1 never precedes guide_miss 0, even when every other key is better");
}

// (3) EXACT-EQUALITY CANDIDATES RESOLVE BY tie_break, DETERMINISTICALLY AND STABLY. When
// guide_miss, h and forward are all equal, the tie-break is the ONLY separator, and it is a real
// value from tie_break over the (robot, step, cell) key -- so distinct cells never collide into an
// order the sort has to invent.
void test_exact_equality_resolves_by_tie_break_and_is_stable() {
    const int robot = 3;
    const int step = 8;
    const int cellv[5] = {40, 41, 42, 43, 44};
    std::vector<atlas::Cand> v;
    for (int k = 0; k < 5; ++k) {
        v.push_back(mk(0, 7, 0, atlas::tie_break(robot, step, cellv[k]), cellv[k]));
    }

    // The order the comparator produces...
    const std::vector<int> got = cells_after_sort(v);

    // ...must equal the order of the cells sorted purely by their tie_break value, because every
    // other key is equal. Compute that reference order independently.
    std::vector<std::pair<std::uint64_t, int>> ref;
    for (int k = 0; k < 5; ++k) ref.emplace_back(atlas::tie_break(robot, step, cellv[k]), cellv[k]);
    std::sort(ref.begin(), ref.end());
    std::vector<int> want;
    for (const auto& pr : ref) want.push_back(pr.second);
    check(got == want,
          "all-equal-but-tie-break candidates resolve strictly by the tie-break value");

    // DETERMINISTIC AND STABLE: sorting the SAME input again yields the SAME order.
    check(cells_after_sort(v) == got, "the resolution is deterministic across repeated sorts");

    // And a genuinely identical pair (every field equal, tie-break included) is EQUIVALENT under the
    // strict-weak-ordering: neither precedes the other, so a stable sort keeps their input order.
    const atlas::Cand a = mk(0, 7, 0, 12345, 99);
    const atlas::Cand b = mk(0, 7, 0, 12345, 99);
    check(!atlas::preference_less(a, b) && !atlas::preference_less(b, a),
          "two identical candidates are equivalent: neither preference_less direction holds");
    check(!atlas::ranks_before_unguided(a, b) && !atlas::ranks_before_unguided(b, a),
          "and the same holds for the un-guided rule -- it is a strict weak ordering");
}

// (4) tie_break IS A PURE FUNCTION, AND IT DECORRELATES ACROSS ROBOTS. Same key -> same value;
// distinct keys -> distinct values (over a real sample); and the anti-jam property that is the whole
// reason it exists instead of a fixed order: a crowd all weighing the same two cells must NOT
// unanimously prefer the same one.
void test_tie_break_is_pure_and_decorrelated() {
    // PURE: identical (robot, step, cell) yields an identical value, every call.
    check(atlas::tie_break(7, 3, 42) == atlas::tie_break(7, 3, 42),
          "tie_break is pure: the same (robot, step, cell) always yields the same value");
    check(atlas::tie_break(7, 3, 42) != atlas::tie_break(7, 3, 43),
          "a different cell yields a different value");
    check(atlas::tie_break(7, 3, 42) != atlas::tie_break(8, 3, 42),
          "a different robot yields a different value");
    check(atlas::tie_break(7, 3, 42) != atlas::tie_break(7, 4, 42),
          "a different step yields a different value");

    // DISTINCT KEYS -> DISTINCT VALUES over a 16x16 sample of (robot, cell) at a fixed step: no two
    // keys may collide into the same 64-bit value, or the sort would have to invent an order.
    std::vector<std::uint64_t> vals;
    for (int r = 0; r < 16; ++r) {
        for (int c = 0; c < 16; ++c) vals.push_back(atlas::tie_break(r, 0, c));
    }
    std::sort(vals.begin(), vals.end());
    bool all_distinct = true;
    for (std::size_t k = 1; k < vals.size(); ++k) {
        if (vals[k] == vals[k - 1]) all_distinct = false;
    }
    check(all_distinct, "distinct keys map to distinct values across a 256-key sample (no collision)");

    // DECORRELATION (anti-jam). Fix two distinct cells and a step; over a crowd of robots, count how
    // many prefer cell A over cell B by tie-break. A fixed or correlated order would make EVERY
    // robot pick the same lane and jam; a good mixer splits the crowd roughly in half.
    const int cellA = 5;
    const int cellB = 6;
    const int step = 0;
    const int crowd = 1000;
    int a_wins = 0;
    for (int r = 0; r < crowd; ++r) {
        if (atlas::tie_break(r, step, cellA) < atlas::tie_break(r, step, cellB)) ++a_wins;
    }
    check(a_wins > 0 && a_wins < crowd,
          "the crowd does NOT unanimously pick one lane: both cells are preferred by some robots");
    check(a_wins > crowd / 4 && a_wins < 3 * crowd / 4,
          "and the split is genuinely balanced (not a 1-in-1000 fluke) -- the anti-jam property that "
          "is the whole reason tie_break exists instead of a fixed candidate order");
}

}  // namespace

int main() {
    test_the_unguided_order_is_h_then_forward_then_tie();
    test_guide_miss_dominates_then_falls_through();
    test_exact_equality_resolves_by_tie_break_and_is_stable();
    test_tie_break_is_pure_and_decorrelated();

    if (failures != 0) {
        std::printf("pibt_preference_test: %d FAILURE(S)\n", failures);
        return 1;
    }
    std::printf("pibt_preference_test: OK\n");
    return 0;
}

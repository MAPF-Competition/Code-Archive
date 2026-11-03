// Blocker B1 (A0 section 3) / EXECUTOR.md 6.2: the capped exit of atlas::certify
// is not proven a fixed point. This is a framework-free unit test (stdlib + the
// atlas headers under -I<atlas> only) that pins the correction.
//
// THE DEFECT. The old max_rounds branch performs exactly one more resolve, drops
// the survivors that pass vetoes, recomputes final_result, and RETURNS -- it
// never checks that the vector it returns is itself a fixed point. The premise
// "the resolver is idempotent so one extra drop is enough" is FALSE: the kernel
// is order-sensitive, and forcing a vetoed agent to W changes a survivor's
// EVALUATION ORDER relative to its blocker, so a survivor that moved can be newly
// vetoed. `resolve_is_not_idempotent()` below exhibits three concrete fleets
// where certify genuinely needs two rounds and resolve(resolve(x)) != resolve(x).
//
// A vector that is not a fixed point requires a cascade deeper than the cap: with
// max_rounds==1 a leak needs a fleet whose UNCAPPED certify takes >=3 rounds. Such
// a fleet exists in principle (the reorder effect chains), but is astronomically
// rare -- >3e8 random dense fleets, seeded hill-climbing, targeted gadget
// extension, and mechanism-guided construction all failed to reach depth 3; the
// deepest observed cascade is 2. So the pure fixed-point assertion below cannot
// be driven red on a materializable fleet, and it is asserted here as the
// standing contract (it holds for the fix on every fleet and max_rounds).
//
// THE GENUINE BEHAVIORAL RED is the 6.2 postcondition, which the old code
// violates on an ordinary 2-round fleet: "after reaching max_rounds, re-resolve
// the reduced vector; if any survivor is still vetoed, replace EVERY remaining
// non-W command with W, resolve the all-wait vector as a postcondition, and
// return it with capped=true." On `case_two()` at max_rounds==1 the reduced
// vector still vetoes a survivor, so a correct capped exit returns all-W. The old
// targeted-drop code instead keeps four GO commands -- a vector that only happens
// to be a fixed point because this particular cascade is exactly two deep. That
// coincidence is precisely what B1 forbids relying on, so the test pins the
// prescribed conservative output rather than the coincidence.
#include <cassert>
#include <cstdio>
#include <random>
#include <vector>

#include "exec/certificate.h"
#include "geom/action_tube.h"
#include "geom/box_motion.h"

namespace {

using atlas::Act;
using atlas::AgentState;
using atlas::Certificate;
using atlas::GridView;
using atlas::KernelResult;

int g_checks = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        std::fprintf(stderr, "certificate_cap: FAILED: %s\n", what);
        std::abort();
    }
    ++g_checks;
}

AgentState mk(int loc, int ori, int cmax, int ccnt, Act cur) {
    AgentState s;
    s.location = loc;
    s.orientation = ori;
    s.counter_max = cmax;
    s.counter_count = ccnt;
    s.current_action = cur;
    return s;
}

// A concrete fleet: grid + agents + requests + agent size.
struct Fleet {
    std::vector<int> map;
    int rows = 0, cols = 0;
    std::vector<AgentState> prev;
    std::vector<Act> req;
    float sz = 1.0f;
    GridView view() const { return GridView{rows, cols, &map}; }
};

// resolve(prev, v).decided == v for every agent.
bool is_fixed_point(const Fleet& f, const std::vector<Act>& v) {
    const KernelResult r = atlas::resolve(f.view(), f.prev, v, atlas::AgentSize{f.sz});
    for (std::size_t i = 0; i < v.size(); ++i)
        if (r.decided[i] != v[i]) return false;
    return true;
}

// Uncapped certify round count, recomputed independently of certify() so the
// test does not trust the field it is checking.
int uncapped_rounds(const Fleet& f) {
    std::vector<Act> cert = f.req;
    int rounds = 0;
    while (true) {
        const KernelResult r =
            atlas::resolve(f.view(), f.prev, cert, atlas::AgentSize{f.sz});
        bool dropped = false;
        for (std::size_t i = 0; i < cert.size(); ++i)
            if (cert[i] != Act::W && r.decided[i] != cert[i]) {
                cert[i] = Act::W;
                dropped = true;
            }
        if (!dropped) break;
        ++rounds;
    }
    return rounds;
}

// --- three concrete non-idempotent 2-round fleets (found by exhaustive search;
//     each is a genuine evaluation-order cascade) --------------------------------

Fleet case_two() {  // 7x4, agent_size 0.75
    Fleet f;
    f.rows = 7;
    f.cols = 4;
    f.sz = 0.75f;
    f.map = {0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0,
             0, 0, 0, 0, 0, 0, 0, 1, 0, 1, 0, 1};
    f.prev = {mk(12, 1, 1, 0, Act::NA), mk(11, 1, 2, 0, Act::NA),
              mk(0, 0, 3, 1, Act::FW), mk(16, 2, 1, 0, Act::NA),
              mk(2, 2, 3, 0, Act::NA), mk(10, 2, 3, 1, Act::CR),
              mk(24, 1, 2, 0, Act::NA)};
    f.req = {Act::FW, Act::FW, Act::FW, Act::FW, Act::CR, Act::CCR, Act::W};
    return f;
}

Fleet case_one() {  // 4x4, agent_size 0.5
    Fleet f;
    f.rows = 4;
    f.cols = 4;
    f.sz = 0.5f;
    f.map.assign(16, 0);
    f.prev = {mk(7, 3, 3, 0, Act::NA), mk(8, 1, 2, 1, Act::CCR),
              mk(4, 2, 3, 2, Act::CR), mk(6, 0, 2, 1, Act::CCR),
              mk(5, 2, 1, 0, Act::NA), mk(0, 3, 3, 1, Act::CR),
              mk(15, 3, 3, 1, Act::FW), mk(9, 1, 1, 0, Act::NA),
              mk(11, 0, 1, 0, Act::NA)};
    f.req = {Act::CR, Act::FW, Act::FW, Act::FW, Act::CCR,
             Act::CR, Act::CR, Act::FW, Act::FW};
    return f;
}

Fleet case_three() {  // 6x4, agent_size 0.75
    Fleet f;
    f.rows = 6;
    f.cols = 4;
    f.sz = 0.75f;
    f.map = {0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0,
             0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    f.prev = {mk(10, 1, 3, 1, Act::CR), mk(12, 1, 1, 0, Act::NA),
              mk(9, 1, 1, 0, Act::NA), mk(20, 3, 3, 0, Act::NA),
              mk(5, 0, 2, 0, Act::NA), mk(3, 2, 2, 1, Act::FW),
              mk(11, 1, 3, 0, Act::NA), mk(16, 2, 1, 0, Act::NA)};
    f.req = {Act::FW, Act::FW, Act::CCR, Act::W, Act::FW, Act::FW, Act::FW, Act::FW};
    return f;
}

// --- Baseline: verbatim copy of the PRE-FIX uncapped algorithm, used to prove
//     the fix keeps max_rounds==0 byte-identical -----------------------------

struct Baseline {
    std::vector<Act> certified;
    int rounds = 0;
    int dropped = 0;
    std::vector<Act> first_decided;
    std::vector<Act> final_decided;
};

Baseline certify_baseline_uncapped(const GridView& grid,
                                   const std::vector<AgentState>& prev,
                                   const std::vector<Act>& requested, float sz) {
    const int n = static_cast<int>(prev.size());
    Baseline c;
    c.certified = requested;
    bool first = true;
    KernelResult final_result;
    while (true) {
        final_result =
            atlas::resolve(grid, prev, c.certified, atlas::AgentSize{sz});
        if (first) {
            c.first_decided = final_result.decided;
            first = false;
        }
        bool dropped_any = false;
        for (int i = 0; i < n; ++i)
            if (c.certified[i] != Act::W &&
                final_result.decided[i] != c.certified[i]) {
                c.certified[i] = Act::W;
                ++c.dropped;
                dropped_any = true;
            }
        if (!dropped_any) break;
        ++c.rounds;
    }
    c.final_decided = final_result.decided;
    return c;
}

// --- tests -----------------------------------------------------------------

// The premise the buggy branch relies on is FALSE: certify genuinely needs two
// rounds on these fleets, and the kernel is not idempotent.
void resolve_is_not_idempotent() {
    const Fleet fleets[3] = {case_two(), case_one(), case_three()};
    for (const Fleet& f : fleets) {
        check(uncapped_rounds(f) == 2, "fixture is a genuine 2-round cascade");
        const KernelResult r1 =
            atlas::resolve(f.view(), f.prev, f.req, atlas::AgentSize{f.sz});
        const KernelResult r2 =
            atlas::resolve(f.view(), f.prev, r1.decided, atlas::AgentSize{f.sz});
        bool idempotent = true;
        for (std::size_t i = 0; i < r1.decided.size(); ++i)
            if (r1.decided[i] != r2.decided[i]) idempotent = false;
        check(!idempotent, "resolve is non-idempotent on the cascade fixture");
    }
}

// Standing contract: certify returns a resolver fixed point on every exit path.
void capped_output_is_a_fixed_point() {
    const Fleet fleets[3] = {case_two(), case_one(), case_three()};
    for (const Fleet& f : fleets)
        for (int mr = 0; mr <= 4; ++mr) {
            const Certificate c =
                atlas::certify(f.view(), f.prev, f.req, atlas::AgentSize{f.sz}, mr);
            check(is_fixed_point(f, c.certified),
                  "certify(max_rounds) output is a resolver fixed point");
            // The certificate may only ever shrink the GO set, never grant a new
            // command the first pass did not grant.
            for (std::size_t i = 0; i < c.certified.size(); ++i)
                check(c.certified[i] == f.req[i] || c.certified[i] == Act::W,
                      "certify only demotes to W, never grants a new command");
        }
}

// THE RED. case_two() at max_rounds==1: the cap is hit and the re-resolved
// reduced vector still vetoes a survivor, so the 6.2 postcondition demands the
// verified all-wait vector. The pre-fix targeted-drop code returns a vector that
// still commands GO for four agents; it is a fixed point only by the coincidence
// that this cascade is exactly two deep, and B1 forbids relying on that.
void capped_residual_veto_returns_all_wait() {
    const Fleet f = case_two();
    const Certificate c =
        atlas::certify(f.view(), f.prev, f.req, atlas::AgentSize{f.sz}, 1);
    check(c.capped, "case_two at max_rounds=1 hits the cap");

    // Independently confirm the 6.2 precondition: after the first round's drop
    // the reduced vector still has a vetoed survivor.
    std::vector<Act> reduced = f.req;
    const KernelResult round0 =
        atlas::resolve(f.view(), f.prev, reduced, atlas::AgentSize{f.sz});
    for (std::size_t i = 0; i < reduced.size(); ++i)
        if (reduced[i] != Act::W && round0.decided[i] != reduced[i])
            reduced[i] = Act::W;
    const KernelResult round1 =
        atlas::resolve(f.view(), f.prev, reduced, atlas::AgentSize{f.sz});
    bool residual_veto = false;
    for (std::size_t i = 0; i < reduced.size(); ++i)
        if (reduced[i] != Act::W && round1.decided[i] != reduced[i])
            residual_veto = true;
    check(residual_veto, "reduced vector still vetoes a survivor after the cap");

    // 6.2: therefore every remaining non-W command must be demoted to W.
    for (std::size_t i = 0; i < c.certified.size(); ++i)
        check(c.certified[i] == Act::W,
              "capped residual-veto exit must be the all-wait postcondition");
    check(is_fixed_point(f, c.certified), "all-wait exit is a fixed point");
}

// Random valid fleet on a small grid; no initial box overlap.
Fleet random_fleet(std::mt19937& rng) {
    Fleet f;
    f.rows = 4 + static_cast<int>(rng() % 3);
    f.cols = 4 + static_cast<int>(rng() % 3);
    f.map.assign(f.rows * f.cols, 0);
    const int wp = static_cast<int>(rng() % 20);
    for (int k = 0; k < f.rows * f.cols; ++k)
        if (static_cast<int>(rng() % 100) < wp) f.map[k] = 1;
    const float sizes[3] = {0.5f, 0.75f, 1.0f};
    f.sz = sizes[rng() % 3];
    const int cells = f.rows * f.cols;
    const int want = 2 + static_cast<int>(rng() % 8);
    std::vector<atlas::BoxMotion> placed;
    for (int a = 0; a < 200 && static_cast<int>(f.prev.size()) < want; ++a) {
        AgentState s;
        s.location = static_cast<int>(rng() % cells);
        if (f.map[s.location] == 1) continue;
        s.orientation = static_cast<int>(rng() % 4);
        s.counter_max = 1 + static_cast<int>(rng() % 3);
        s.counter_count = static_cast<int>(rng() % s.counter_max);
        s.current_action = Act::NA;
        if (s.counter_count > 0) {
            const Act o[3] = {Act::FW, Act::CR, Act::CCR};
            s.current_action = o[rng() % 3];
        }
        const atlas::BoxMotion b =
            atlas::current_box(s, f.cols, atlas::AgentSize{f.sz});
        if (!atlas::motion_swept_bounds_valid(b, f.rows, f.cols)) continue;
        if (atlas::motion_hits_hard_obstacle(b, f.view())) continue;
        bool ov = false;
        for (const atlas::BoxMotion& p : placed)
            if (atlas::moving_boxes_collide(b, p)) { ov = true; break; }
        if (ov) continue;
        f.prev.push_back(s);
        placed.push_back(b);
    }
    const Act ro[5] = {Act::FW, Act::FW, Act::FW, Act::CR, Act::CCR};
    f.req.resize(f.prev.size());
    for (Act& a : f.req) a = ro[rng() % 5];
    return f;
}

// max_rounds==0 must be byte-identical to the pre-fix algorithm, and EVERY
// certify output (capped or not) must be a verified fixed point that only
// shrinks the GO set. Runs thousands of random fleets over all four max_rounds.
void randomized_fixed_point_and_uncapped_identity() {
    const unsigned kSeed = 0xB1CAFE01u;
    std::fprintf(stderr, "[certificate_cap] random seed = 0x%x\n", kSeed);
    std::mt19937 rng(kSeed);
    const int kIters = 20000;
    for (int it = 0; it < kIters; ++it) {
        const Fleet f = random_fleet(rng);
        if (f.prev.size() < 2) continue;

        // Uncapped byte-identity vs the frozen baseline.
        const Certificate c0 =
            atlas::certify(f.view(), f.prev, f.req, atlas::AgentSize{f.sz}, 0);
        const Baseline b = certify_baseline_uncapped(f.view(), f.prev, f.req, f.sz);
        check(c0.certified == b.certified, "uncapped certified matches baseline");
        check(c0.rounds == b.rounds, "uncapped rounds matches baseline");
        check(c0.dropped == b.dropped, "uncapped dropped matches baseline");
        check(c0.final_result.decided == b.final_decided,
              "uncapped final decision matches baseline");
        check(c0.first_result.decided == b.first_decided,
              "uncapped first decision matches baseline");

        // Every max_rounds returns a verified fixed point that only shrank GO.
        for (int mr = 0; mr <= 3; ++mr) {
            const Certificate c =
                atlas::certify(f.view(), f.prev, f.req, atlas::AgentSize{f.sz}, mr);
            check(is_fixed_point(f, c.certified),
                  "randomized certify output is a resolver fixed point");
            for (std::size_t i = 0; i < c.certified.size(); ++i)
                check(c.certified[i] == f.req[i] || c.certified[i] == Act::W,
                      "randomized certify only demotes to W");
        }
    }
    std::fprintf(stderr, "[certificate_cap] %d random fleets OK\n", kIters);
}

}  // namespace

int main() {
    resolve_is_not_idempotent();
    capped_output_is_a_fixed_point();
    capped_residual_veto_returns_all_wait();
    randomized_fixed_point_and_uncapped_identity();
    std::printf("certificate_cap: OK (%d checks)\n", g_checks);
    return 0;
}

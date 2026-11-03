// ADVERSARIAL red-team probe of the ATLAS P0 kernel/geometry against the real
// simulator, LENS = floating-point boundary.
//
// The kernel (atlas::resolve) and its geometry (atlas::moving_boxes_collide and
// friends) claim to be a bit-exact mirror of src/ActionModel.cpp. If that is
// true the DECISIONS agree everywhere. This file does not take the claim on
// faith: it hunts the one region the shipped resolution_parity_test never
// enters. That test fuzzes counters cmax in {1,2,3} only, so the fractions it
// ever forms are 0, 1/2, 1/3, 2/3 -- and it runs NO direct geometry probe at the
// exact touching boundary. This file attacks precisely:
//
//   * d in {3,7,9} (and up to 10): fractions k/d that are NOT representable in
//     binary float, so real_position offsets land on ragged mantissa bits.
//   * boxes that EXACTLY touch (overlap 0) and deltas that EXACTLY cancel
//     (relative velocity 0), which drive both interval-eps branches of
//     intersect_open_linear_interval.
//   * the 1e-6 swept interval eps vs the 1e-4 post-resolution sanity eps: a
//     legal start whose resolved result the simulator's sanity_check would throw
//     on while the kernel returns a clean decision.
//
// Two independent oracles:
//   (A) primitive differential -- atlas::moving_boxes_collide vs the simulator's
//       own anonymous-namespace ::moving_boxes_collide (oracle.h makes the latter
//       callable) over crafted touching / cancelling box pairs.
//   (B) end-to-end differential -- atlas::resolve / atlas::certify vs
//       ActionModelWithRotate::step over dense mid-forward fleets at d in {3,7,9}.
//
// A disagreement is left FAILING and reported. The simulator is ground truth.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "../../exec/certificate.h"
#include "../../exec/resolution_kernel.h"
#include "oracle.h"

using namespace atlas_test;

namespace {

int g_prim_pairs = 0;
int g_fleet_cfgs = 0;
int g_mismatches = 0;

// --- (A) primitive differential: touching / cancelling box pairs ----------- #
//
// Build the SAME five floats into both the atlas mirror box and the simulator's
// anonymous-namespace box, then compare the two collision verdicts. `::BoxMotion`
// and `::moving_boxes_collide` are the ActionModel.cpp anonymous-namespace
// primitives, visible here because oracle.h includes that TU (its whole point).

atlas::BoxMotion abox(float x0, float y0, float x1, float y1, float s) {
    return atlas::BoxMotion{x0, y0, x1, y1, s};
}
::BoxMotion sbox(float x0, float y0, float x1, float y1, float s) {
    ::BoxMotion b;
    b.x0 = x0; b.y0 = y0; b.x1 = x1; b.y1 = y1; b.size = s;
    return b;
}

// Compare the two implementations on one ordered pair, in BOTH argument orders
// (the interval maths is not symmetric in its rounding: a-b vs b-a differ in the
// last bit, and the simulator always calls it (i-motion, j-motion)).
void probe_pair(const char* label, float ax0, float ay0, float ax1, float ay1,
                float bx0, float by0, float bx1, float by1, float s) {
    const bool atl0 =
        atlas::moving_boxes_collide(abox(ax0, ay0, ax1, ay1, s),
                                    abox(bx0, by0, bx1, by1, s));
    const bool sim0 =
        ::moving_boxes_collide(sbox(ax0, ay0, ax1, ay1, s),
                               sbox(bx0, by0, bx1, by1, s));
    const bool atl1 =
        atlas::moving_boxes_collide(abox(bx0, by0, bx1, by1, s),
                                    abox(ax0, ay0, ax1, ay1, s));
    const bool sim1 =
        ::moving_boxes_collide(sbox(bx0, by0, bx1, by1, s),
                               sbox(ax0, ay0, ax1, ay1, s));
    g_prim_pairs += 2;
    if (atl0 != sim0 || atl1 != sim1) {
        ++g_mismatches;
        std::fprintf(stderr,
                     "PRIM MISMATCH [%s] fwd atlas=%d sim=%d / rev atlas=%d "
                     "sim=%d  A(%g,%g->%g,%g) B(%g,%g->%g,%g) s=%g\n",
                     label, atl0, sim0, atl1, sim1, ax0, ay0, ax1, ay1, bx0, by0,
                     bx1, by1, s);
    }
}

// Fraction exactly as the simulator forms it: float(k)/float(d).
float frac(int k, int d) {
    return static_cast<float>(k) / static_cast<float>(d);
}

// Sweep a dense lattice of touching / near-touching / cancelling configurations
// built from non-representable k/d offsets. The provided instances use agent_size
// 1.0, so this red-team probe pins the float-eps boundary at that size; the size
// sweep that pins the geometry across sizes lives in the geom/tube/resolution
// parity tests, not here.
void primitive_boundary_sweep() {
    const int ds[] = {3, 7, 9};
    const float s = 1.0f;

    // Two boxes on the same row. A sits at column 0; B sits one cell east and
    // both may protrude a k/d fraction. When A's right edge (0+frac_a+s) meets
    // B's left edge (1-... ), the boxes EXACTLY touch -- the overlap-0 knife.
    for (int d : ds) {
        for (int ka = 0; ka <= d; ++ka) {
            for (int kb = 0; kb <= d; ++kb) {
                const float fa = frac(ka, d);
                const float fb = frac(kb, d);
                // static (both endpoints equal): pure touching test.
                probe_pair("row-static", 0.0f + fa, 0.0f, 0.0f + fa, 0.0f,
                           1.0f - fb, 0.0f, 1.0f - fb, 0.0f, s);
                // A creeps east by 1/d, B creeps east by 1/d: dv == 0 exactly,
                // exercises the |dv|<eps branch with d0 on the touch boundary.
                probe_pair("row-comove", 0.0f + fa, 0.0f, 0.0f + fa + frac(1, d),
                           0.0f, 1.0f - fb, 0.0f, 1.0f - fb + frac(1, d), 0.0f,
                           s);
                // Head-on closing on the same row: deltas add, endpoint t=1.
                probe_pair("row-headon", 0.0f + fa, 0.0f, 0.0f + fa + frac(1, d),
                           0.0f, 1.0f - fb, 0.0f, 1.0f - fb - frac(1, d), 0.0f,
                           s);
            }
        }
    }

    // Perpendicular corner clips: A moves east along row 1, B moves north up
    // column 1, both by a k/d fraction, so their swept boxes graze the shared
    // corner. This is the (loc,ori) contested-wedge geometry at ragged offsets.
    for (int d : ds) {
        for (int k = 0; k <= d; ++k) {
            const float f = frac(k, d);
            probe_pair("perp-corner", 0.0f + f, 1.0f, 0.0f + f + frac(1, d), 1.0f,
                       1.0f, 1.0f + f, 1.0f, 1.0f + f - frac(1, d), s);
        }
    }

    // Diagonal exact-cancel: both boxes translate by the identical vector, so
    // (dvx,dvy) == (0,0) and the verdict is decided purely by static overlap of
    // ragged-offset origins -- the worst case for the |dv|<eps early return.
    for (int d : ds) {
        for (int k = 1; k < d; ++k) {
            const float f = frac(k, d);
            probe_pair("diag-cancel", 0.0f + f, 0.0f + f, 0.0f + f + frac(1, d),
                       0.0f + f + frac(1, d), 1.0f, 1.0f, 1.0f + frac(1, d),
                       1.0f + frac(1, d), s);
        }
    }
}

// --- (B) end-to-end differential over dense d in {3,7,9} fleets ------------ #

atlas::AgentState to_atlas(const State& s) {
    atlas::AgentState a;
    a.location = s.location;
    a.orientation = s.orientation;
    a.counter_count = s.counter.count;
    a.counter_max = s.counter.maxCount;
    a.current_action =
        static_cast<atlas::Act>(static_cast<int>(s.current_action));
    return a;
}
atlas::Act to_atlas(Action a) {
    return static_cast<atlas::Act>(static_cast<int>(a));
}

bool box_ok_against(const atlas::BoxMotion& box,
                    const std::vector<atlas::BoxMotion>& placed,
                    const atlas::GridView& gv) {
    if (!atlas::motion_swept_bounds_valid(box, gv.rows, gv.cols)) return false;
    if (atlas::motion_hits_hard_obstacle(box, gv)) return false;
    for (const atlas::BoxMotion& p : placed)
        if (atlas::moving_boxes_collide(box, p)) return false;
    return true;
}

// One fleet: compare atlas::resolve against ActionModelWithRotate::step, and
// additionally certify the batch and confirm the simulator accepts it verbatim.
// The simulator's step() runs a post-resolution sanity_check that THROWS on a
// >1e-4 overlap; a legal start that provokes a throw while the kernel returns a
// clean decision is itself a divergence, so throws are caught and reported.
void compare_fleet(Grid& g, const std::vector<State>& prev,
                   const std::vector<Action>& requested,
                   const std::vector<atlas::AgentState>& aprev,
                   const std::vector<atlas::Act>& areq, const char* tag,
                   int it) {
    atlas::GridView gv{g.rows, g.cols, &g.map};
    const atlas::KernelResult r =
        atlas::resolve(gv, aprev, areq, atlas::AgentSize{1.0f});
    ++g_fleet_cfgs;

    ActionModelWithRotate m(g, 1.0f);
    bool threw = false;
    Decision d;
    try {
        d = official_step(m, prev, requested);
    } catch (const std::exception& e) {
        threw = true;
        ++g_mismatches;
        std::fprintf(stderr,
                     "SANITY THROW [%s it=%d]: simulator threw \"%s\" on a "
                     "legal start where the kernel returned a decision\n",
                     tag, it, e.what());
    }
    if (threw) return;

    for (std::size_t i = 0; i < prev.size(); ++i) {
        if (static_cast<int>(d.decided[i]) != static_cast<int>(r.decided[i])) {
            ++g_mismatches;
            std::fprintf(stderr,
                         "RESOLVE MISMATCH [%s it=%d] agent %zu: sim=%d atlas=%d "
                         "(loc=%d ori=%d cnt=%d/%d cur=%d req=%d)\n",
                         tag, it, i, static_cast<int>(d.decided[i]),
                         static_cast<int>(r.decided[i]), prev[i].location,
                         prev[i].orientation, prev[i].counter.count,
                         prev[i].counter.maxCount,
                         static_cast<int>(prev[i].current_action),
                         static_cast<int>(requested[i]));
        }
    }

    // Certification: the returned batch must be accepted with zero forced waits.
    const atlas::Certificate c =
        atlas::certify(gv, aprev, areq, atlas::AgentSize{1.0f});
    std::vector<Action> cert(prev.size());
    for (std::size_t i = 0; i < prev.size(); ++i)
        cert[i] = static_cast<Action>(static_cast<int>(c.certified[i]));
    ActionModelWithRotate mc(g, 1.0f);
    try {
        const Decision dc = official_step(mc, prev, cert);
        for (std::size_t i = 0; i < prev.size(); ++i) {
            if (dc.decided[i] != cert[i]) {
                ++g_mismatches;
                std::fprintf(stderr,
                             "CERTIFY BREACH [%s it=%d] agent %zu: certified=%d "
                             "but simulator forced=%d\n",
                             tag, it, i, static_cast<int>(cert[i]),
                             static_cast<int>(dc.decided[i]));
            }
        }
    } catch (const std::exception& e) {
        ++g_mismatches;
        std::fprintf(stderr,
                     "CERTIFY THROW [%s it=%d]: simulator threw \"%s\" on a "
                     "certified batch\n",
                     tag, it, e.what());
    }
}

// Deterministic dense trains and crosses at exactly d in {3,7,9}, every mid-FW
// phase count in [0,d). Same-direction column => relative velocity zero => the
// |dv|<eps branch on touching protruded boxes, the exact case ATLAS relies on.
void deterministic_mid_fw_phases() {
    const std::string open = "..........\n..........\n..........\n..........\n";
    Grid g = make_grid(open, 4, 10, "/tmp/atlas_redteam_eps_det.map");
    atlas::GridView gv{g.rows, g.cols, &g.map};

    const int ds[] = {3, 7, 9};
    for (int d : ds) {
        for (int ca = 0; ca < d; ++ca) {
            for (int cb = 0; cb < d; ++cb) {
                // Two-cell same-direction column, each mid-FW at its own phase.
                std::vector<State> prev = {state_at(0, 0, d), state_at(1, 0, d)};
                if (ca > 0) {
                    prev[0].current_action = Action::FW;
                    prev[0].counter.count = ca;
                }
                if (cb > 0) {
                    prev[1].current_action = Action::FW;
                    prev[1].counter.count = cb;
                }
                std::vector<atlas::AgentState> aprev = {to_atlas(prev[0]),
                                                        to_atlas(prev[1])};
                // Reject illegal (already-overlapping) starts up front.
                std::vector<atlas::BoxMotion> placed;
                bool ok = true;
                for (const auto& a : aprev) {
                    atlas::BoxMotion b =
                        atlas::current_box(a, gv.cols, atlas::AgentSize{1.0f});
                    if (!box_ok_against(b, placed, gv)) { ok = false; break; }
                    placed.push_back(b);
                }
                if (!ok) continue;

                for (Action r0 : {Action::FW, Action::W}) {
                    for (Action r1 : {Action::FW, Action::W}) {
                        std::vector<Action> req = {r0, r1};
                        std::vector<atlas::Act> areq = {to_atlas(r0),
                                                        to_atlas(r1)};
                        compare_fleet(g, prev, req, aprev, areq, "det-train", d);
                    }
                }
            }
        }
    }
}

// Randomized DENSE fleets on a small open grid, counters drawn from {1,2,3,7,9}
// so half the phases are non-representable. Small grid + many agents forces
// clustering => touching boxes and trains, the eps boundary, on every tick.
void dense_random_fleets() {
    const unsigned kSeed = 0xA7C0FFEEu;
    std::fprintf(stderr, "[redteam_eps] dense fuzz seed = 0x%x\n", kSeed);
    std::mt19937 rng(kSeed);

    const int rows = 6, cols = 6;
    const std::string open =
        "......\n......\n......\n......\n......\n......\n";
    Grid g = make_grid(open, rows, cols, "/tmp/atlas_redteam_eps_rand.map");
    atlas::GridView gv{g.rows, g.cols, &g.map};

    const int kIters = 40000;
    const int dpool[] = {1, 2, 3, 7, 9};
    const Action ropts[4] = {Action::FW, Action::CR, Action::CCR, Action::W};

    for (int it = 0; it < kIters; ++it) {
        const int want = 3 + static_cast<int>(rng() % 8);  // 3..10, dense
        std::vector<State> prev;
        std::vector<atlas::AgentState> aprev;
        std::vector<atlas::BoxMotion> placed;

        int attempts = 0;
        while (static_cast<int>(prev.size()) < want && attempts < 300) {
            ++attempts;
            const int loc = static_cast<int>(rng() % (rows * cols));
            const int ori = static_cast<int>(rng() % 4);
            const int cmax = dpool[rng() % 5];
            const int ccount =
                (cmax > 1) ? static_cast<int>(rng() % cmax) : 0;  // 0..cmax-1
            Action cur = Action::NA;
            if (ccount > 0) {
                const Action opts[3] = {Action::FW, Action::CR, Action::CCR};
                cur = opts[rng() % 3];
            }
            State s = state_at(loc, ori, cmax);
            s.current_action = cur;
            s.counter.count = ccount;

            atlas::AgentState a = to_atlas(s);
            const atlas::BoxMotion box =
                atlas::current_box(a, cols, atlas::AgentSize{1.0f});
            if (!box_ok_against(box, placed, gv)) continue;

            prev.push_back(s);
            aprev.push_back(a);
            placed.push_back(box);
        }
        if (prev.size() < 2) continue;

        std::vector<Action> requested(prev.size());
        std::vector<atlas::Act> areq(prev.size());
        for (std::size_t i = 0; i < prev.size(); ++i) {
            requested[i] = ropts[rng() % 4];
            areq[i] = to_atlas(requested[i]);
        }
        compare_fleet(g, prev, requested, aprev, areq, "dense-rand", it);
    }
}

}  // namespace

int main() {
    primitive_boundary_sweep();
    deterministic_mid_fw_phases();
    dense_random_fleets();

    std::fprintf(stderr,
                 "[redteam_eps] primitive pairs=%d fleet configs=%d "
                 "mismatches=%d\n",
                 g_prim_pairs, g_fleet_cfgs, g_mismatches);
    // A single disagreement anywhere fails the node: the kernel is claimed to be
    // bit-exact with the simulator, so ANY divergence at the eps boundary breaks
    // the parity claim. If this fires, do NOT relax it -- the kernel is wrong.
    assert(g_mismatches == 0 && "atlas diverged from the simulator (see stderr)");
    return 0;
}

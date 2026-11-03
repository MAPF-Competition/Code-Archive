// ADVERSARIAL parity hunt, agent-ID-order lens.
//
// atlas::resolve claims to decide byte-identically to ActionModelWithRotate::step.
// The two places that claim is most fragile are exactly where order enters:
//
//   1. The tie-break. The simulator resolves agents in ASCENDING id order and a
//      contested free cell goes to the lower id. Relabelling the fleet must move
//      the win to whoever now holds the lower id -- and atlas must move with it.
//      A kernel that memoised anything by physical position, or that seeded its
//      DFS from a fixed physical order, would pass the existing contiguous fuzz
//      yet break the instant ids are permuted. So every hand fleet here is run
//      over ALL permutations of its ids, and the atlas decision is checked
//      against the simulator on each one.
//
//   2. The neighbour-visit order. The simulator does NOT scan all agents O(n^2);
//      it queries a spatial hash and walks the hit cells in row-major, then
//      by-id-within-cell order. When the physical layout is scrambled relative to
//      id, that visiting order differs from a naive ascending-id scan, and the
//      DFS can detect a different cycle / resolve a dependency in a different
//      order -> a different decision. A kernel that replaced the binned walk with
//      an O(n^2) id-order scan would agree on tidy contiguous fleets and diverge
//      here. The fuzz places agents at uniformly random cells (spatial order
//      uncorrelated with id) and additionally permutes ids, so any such
//      substitution is exercised.
//
// This test asserts nothing about atlas in isolation: the simulator is ground
// truth. A mismatch is a kernel bug and the test is left RED on purpose.
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <map>
#include <numeric>
#include <random>
#include <set>
#include <string>
#include <vector>

#include "../../exec/resolution_kernel.h"
#include "oracle.h"

using namespace atlas_test;

namespace {

atlas::AgentState to_atlas(const State& s) {
    atlas::AgentState a;
    a.location = s.location;
    a.orientation = s.orientation;
    a.counter_count = s.counter.count;
    a.counter_max = s.counter.maxCount;
    a.current_action = static_cast<atlas::Act>(static_cast<int>(s.current_action));
    return a;
}
atlas::Act to_atlas(Action a) {
    return static_cast<atlas::Act>(static_cast<int>(a));
}

// Decide with the simulator and with atlas on the SAME already-built Grid, assert
// element-wise agreement, and return the (shared) decision. Aborts loudly with
// the exact fleet on the first divergence so the failure is a reproduction.
std::vector<int> decide_and_check(const char* label, Grid& g,
                                  const std::vector<State>& prev,
                                  const std::vector<Action>& requested) {
    ActionModelWithRotate m(g, 1.0f);
    const Decision d = official_step(m, prev, requested);

    std::vector<atlas::AgentState> aprev;
    aprev.reserve(prev.size());
    for (const State& s : prev) aprev.push_back(to_atlas(s));
    std::vector<atlas::Act> areq;
    areq.reserve(requested.size());
    for (Action a : requested) areq.push_back(to_atlas(a));

    atlas::GridView gv{g.rows, g.cols, &g.map};
    const atlas::KernelResult r =
        atlas::resolve(gv, aprev, areq, atlas::AgentSize{1.0f});

    std::vector<int> out(prev.size());
    for (std::size_t i = 0; i < prev.size(); ++i) {
        const int sim = static_cast<int>(d.decided[i]);
        const int atl = static_cast<int>(r.decided[i]);
        out[i] = sim;
        if (sim != atl) {
            std::fprintf(stderr, "\nMISMATCH [%s] agent %zu: sim=%d atlas=%d\n",
                         label, i, sim, atl);
            std::fprintf(stderr, "  fleet (loc,ori,cmax,count,cur,req):\n");
            for (std::size_t k = 0; k < prev.size(); ++k) {
                std::fprintf(stderr,
                             "    a%zu: loc=%d ori=%d cmax=%d cnt=%d cur=%d req=%d "
                             "-> sim=%d atlas=%d\n",
                             k, prev[k].location, prev[k].orientation,
                             prev[k].counter.maxCount, prev[k].counter.count,
                             static_cast<int>(prev[k].current_action),
                             static_cast<int>(requested[k]),
                             static_cast<int>(d.decided[k]),
                             static_cast<int>(r.decided[k]));
            }
            assert(false && "atlas kernel disagreed with the simulator");
        }
    }
    return out;
}

// A physical agent keeps its (loc,ori,counter,current_action) and its requested
// action together, so a fleet can be relabelled by permuting these records.
struct Unit {
    State state;
    Action request;
};

// Run `base` under EVERY permutation of agent ids on a fixed map. Returns the
// number of DISTINCT physical-outcome vectors observed across permutations: 1
// means the fleet's decision does not depend on labelling (an order-INsensitive
// fleet), >1 proves permuting ids changed the simulator's decision -- the very
// property the lens is about, so the guard is not vacuous on those fleets.
int exhaustive_permutation_parity(const char* label, const std::string& body,
                                  int rows, int cols,
                                  const std::vector<Unit>& base) {
    Grid g = make_grid(body, rows, cols, "/tmp/atlas_redteam_order.map");
    const int n = static_cast<int>(base.size());
    std::vector<int> perm(n);
    std::iota(perm.begin(), perm.end(), 0);

    // Distinct decisions keyed by PHYSICAL agent, so a pure relabelling that
    // leaves physical outcomes identical collapses to one signature.
    std::set<std::vector<int>> physical_signatures;

    do {
        std::vector<State> prev(n);
        std::vector<Action> req(n);
        for (int k = 0; k < n; ++k) {
            prev[k] = base[perm[k]].state;   // id k is now physical perm[k]
            req[k] = base[perm[k]].request;
        }
        const std::vector<int> decided = decide_and_check(label, g, prev, req);

        std::vector<int> phys(n);
        for (int k = 0; k < n; ++k) phys[perm[k]] = decided[k];
        physical_signatures.insert(phys);
    } while (std::next_permutation(perm.begin(), perm.end()));

    return static_cast<int>(physical_signatures.size());
}

Unit unit(int loc, int ori, Action req, int cmax = 1) {
    return Unit{state_at(loc, ori, cmax), req};
}

// --- order-sensitive hand fleets ------------------------------------------- #

// Two robots drive into the same free cell from opposite ends of a 1x3 corridor.
// The simulator gives the cell to the lower id; the loser waits. Over both
// labellings this must flip, and atlas must flip with it.
void two_way_contest() {
    std::vector<Unit> base = {unit(0, 0, Action::FW), unit(2, 2, Action::FW)};
    const int sig = exhaustive_permutation_parity("two_way_contest", ".....\n", 1,
                                                  5, base);
    assert(sig >= 2 && "contest must be order-sensitive or the guard is vacuous");
}

// Three robots wedge into one centre cell from west/north/east (perp cross plus a
// head-on). Only the lowest id can hold the cell. 6 permutations; the winner
// walks across all three physical agents.
void three_way_wedge() {
    // 3x3, centre = cell 4. West=3(face E), North=1(face S), East=5(face W).
    std::vector<Unit> base = {unit(3, 0, Action::FW), unit(1, 1, Action::FW),
                              unit(5, 2, Action::FW)};
    const int sig = exhaustive_permutation_parity("three_way_wedge",
                                                  "...\n...\n...\n", 3, 3, base);
    assert(sig >= 2 && "wedge must be order-sensitive");
}

// Four robots contest the centre of a plus from all four sides. 24 permutations.
void four_way_wedge() {
    // 3x3, centre = 4. W=3(E), N=1(S), E=5(W), S=7(N).
    std::vector<Unit> base = {unit(3, 0, Action::FW), unit(1, 1, Action::FW),
                              unit(5, 2, Action::FW), unit(7, 3, Action::FW)};
    const int sig = exhaustive_permutation_parity("four_way_wedge",
                                                  "...\n...\n...\n", 3, 3, base);
    assert(sig >= 2 && "four-way wedge must be order-sensitive");
}

// A rotation cycle around a 2x2 block: every member depends on the next, the DFS
// finds the cycle and vetoes all to W. Outcome is the SAME for every labelling
// (all wait), but the PATH to it -- which agent is on the stack when the back
// edge is found -- is entirely id-order dependent. Pins that atlas reaches the
// all-wait verdict from every one of the 24 stack orders.
void two_by_two_cycle_all_orders() {
    // cells 0,1,4,5 of a 3x3. 0->1(E), 1->5(S), 5->4(W), 4->0(N).
    std::vector<Unit> base = {unit(0, 0, Action::FW), unit(1, 1, Action::FW),
                              unit(5, 2, Action::FW), unit(4, 3, Action::FW)};
    const int sig = exhaustive_permutation_parity("2x2_cycle",
                                                  "...\n...\n...\n", 3, 3, base);
    assert(sig == 1 && "a full cycle vetoes everyone regardless of labelling");
}

// A four-long same-direction train, but the physical order is the REVERSE of id
// order: the leftmost (rear) cell holds the HIGHEST id. The binned neighbour
// walk hits cells left-to-right, so it emits neighbours in an order opposite to
// ascending id -- the exact case where an O(n^2) id-order scan would visit
// dependencies in a different sequence. The whole train must still advance, from
// every labelling.
void reversed_id_train() {
    // 1x6 corridor, all face east, all FW. Base index 0 sits at the FRONT.
    std::vector<Unit> base = {unit(4, 0, Action::FW), unit(3, 0, Action::FW),
                              unit(2, 0, Action::FW), unit(1, 0, Action::FW)};
    // Every agent advances one cell in every labelling: a train is order-robust.
    const int sig = exhaustive_permutation_parity("reversed_id_train",
                                                  "......\n", 1, 6, base);
    assert(sig == 1 && "a clear train advances regardless of labelling");
}

// A mid-forward leader (box straddling two cells, hence binned in BOTH) with a
// follower behind. The straddle means the neighbour query for the follower hits
// two cells and must dedup the leader; scrambling ids stresses that the
// dedup + directional edge survive relabelling.
void straddling_leader_all_orders() {
    // 1x6. Leader mid-FW at cell 2 (box spans cols 2..3), follower at cell 1.
    std::vector<Unit> base = {
        Unit{state_midaction(2, 0, 3, Action::FW, 1), Action::W},
        Unit{state_at(1, 0, 3), Action::FW}};
    exhaustive_permutation_parity("straddling_leader", "......\n", 1, 6, base);
}

// --- randomized dense fuzz with id permutation ----------------------------- #

bool box_ok_against(const atlas::BoxMotion& box,
                    const std::vector<atlas::BoxMotion>& placed,
                    const atlas::GridView& gv) {
    if (!atlas::motion_swept_bounds_valid(box, gv.rows, gv.cols)) return false;
    if (atlas::motion_hits_hard_obstacle(box, gv)) return false;
    for (const atlas::BoxMotion& p : placed)
        if (atlas::moving_boxes_collide(box, p)) return false;
    return true;
}

// Small, DENSE maps so agents are packed and contention (multi-agent dependency
// chains, wedges, cycles) is common; every fleet is then run under several
// random id permutations. Distinct seed from resolution_parity so this covers
// fresh geometry. A divergence under permutation but not identity would be the
// signature of an id-order bug the contiguous fuzz cannot see.
void dense_permuted_fuzz() {
    const unsigned kSeed = 0xA11CEB0Bu;
    std::fprintf(stderr, "[redteam_order] fuzz seed = 0x%x\n", kSeed);
    std::mt19937 rng(kSeed);

    const int kIters = 5000;
    int permuted_runs = 0;
    long order_sensitive_fleets = 0;

    for (int it = 0; it < kIters; ++it) {
        // 5x5..7x7 with light walls: small enough to force packing.
        const int rows = 5 + static_cast<int>(rng() % 3);
        const int cols = 5 + static_cast<int>(rng() % 3);
        std::string body;
        std::vector<int> map(rows * cols, 0);
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                const bool wall = (rng() % 100) < 8;
                map[r * cols + c] = wall ? 1 : 0;
                body += wall ? '@' : '.';
            }
            body += '\n';
        }
        Grid g = make_grid(body, rows, cols, "/tmp/atlas_redteam_fuzz.map");
        atlas::GridView gv{g.rows, g.cols, &g.map};

        // Pack HARD: aim for a large fraction of the free cells occupied.
        const int want = 3 + static_cast<int>(rng() % 8);  // 3..10
        std::vector<Unit> base;
        std::vector<atlas::BoxMotion> placed;
        int attempts = 0;
        while (static_cast<int>(base.size()) < want && attempts < 600) {
            ++attempts;
            const int loc = static_cast<int>(rng() % (rows * cols));
            if (g.map[loc] != 0) continue;
            const int ori = static_cast<int>(rng() % 4);
            const int cmax = 1 + static_cast<int>(rng() % 3);
            const int ccount = static_cast<int>(rng() % cmax);
            State s = state_at(loc, ori, cmax);
            if (ccount > 0) {
                const Action opts[3] = {Action::FW, Action::CR, Action::CCR};
                s.current_action = opts[rng() % 3];
                s.counter.count = ccount;
            }
            atlas::AgentState a = to_atlas(s);
            const atlas::BoxMotion box =
                atlas::current_box(a, cols, atlas::AgentSize{1.0f});
            if (!box_ok_against(box, placed, gv)) continue;

            // FW-heavy so agents actually drive into shared cells: contested
            // cells, wedges and cycles -- where the id tie-break decides -- are
            // otherwise vanishingly rare under a uniform action mix.
            const Action ropts[6] = {Action::FW, Action::FW, Action::FW,
                                     Action::CR, Action::CCR, Action::W};
            base.push_back(Unit{s, ropts[rng() % 6]});
            placed.push_back(box);
        }
        if (base.size() < 2) continue;
        const int n = static_cast<int>(base.size());

        // Try a handful of random labellings plus identity, comparing atlas to
        // the simulator on each and recording whether the physical outcome moved.
        std::set<std::vector<int>> physical_signatures;
        std::vector<int> perm(n);
        std::iota(perm.begin(), perm.end(), 0);
        // PORTABLE Fisher-Yates: std::shuffle's permutation is implementation-
        // defined even for the same mt19937 stream (libc++ vs libstdc++), so the
        // macOS and Linux (eval-toolchain) runs used to explore DIFFERENT cases
        // -- the remote-only oracle abort of 2026-07-12. Hand-rolled draws keep
        // the differential fuzz byte-identical on every host.
        const auto portable_shuffle = [&rng](std::vector<int>& v) {
            for (std::size_t i = v.size(); i > 1; --i) {
                const std::size_t j =
                    static_cast<std::size_t>(rng() % static_cast<unsigned>(i));
                std::swap(v[i - 1], v[j]);
            }
        };
        const int kPerms = 5;
        for (int pi = 0; pi < kPerms; ++pi) {
            if (pi > 0) portable_shuffle(perm);
            std::vector<State> prev(n);
            std::vector<Action> req(n);
            for (int k = 0; k < n; ++k) {
                prev[k] = base[perm[k]].state;
                req[k] = base[perm[k]].request;
            }
            const std::vector<int> decided =
                decide_and_check("dense_permuted_fuzz", g, prev, req);
            std::vector<int> phys(n);
            for (int k = 0; k < n; ++k) phys[perm[k]] = decided[k];
            physical_signatures.insert(phys);
            ++permuted_runs;
        }
        if (physical_signatures.size() > 1) ++order_sensitive_fleets;
    }
    std::fprintf(stderr,
                 "[redteam_order] %d fleets, %d permuted runs, %ld were "
                 "order-sensitive (winner moved with id)\n",
                 kIters, permuted_runs, order_sensitive_fleets);
    // The whole point of the lens: id-order genuinely decides outcomes in this
    // regime. If NOTHING was order-sensitive the search never touched the
    // tie-break and the guard would be hollow.
    assert(order_sensitive_fleets > 0 &&
           "dense fuzz produced no order-sensitive fleet -- lens not exercised");
}

}  // namespace

int main() {
    two_way_contest();
    three_way_wedge();
    four_way_wedge();
    two_by_two_cycle_all_orders();
    reversed_id_train();
    straddling_leader_all_orders();
    dense_permuted_fuzz();
    std::fprintf(stderr, "[redteam_order] all order-lens checks passed\n");
    return 0;
}

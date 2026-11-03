// ADVERSARIAL differential test -- cycle-veto lens.
//
// atlas::resolve claims to reproduce ActionModelWithRotate::step byte-for-byte.
// This file attacks that claim where cycles live: nested cycles, a cycle whose
// members also block outsiders, a chain feeding a cycle, a cycle that decays to
// an acyclic chain when one member is mid-action, and geometrically-realizable
// rings of length 2, 3, 4, 8 -- each stressed under EVERY agent-id relabelling,
// because the veto that fires and the cascade that follows are decided in
// ascending id order and a one-agent ordering slip is exactly the bug a fuzzer
// that fixes ids would miss.
//
// It predicts nothing about ATLAS: it compares the framework-free kernel to the
// real simulator on the same fleet. A disagreement is a kernel defect and the
// test is left failing on purpose. The simulator is ground truth.
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <numeric>
#include <random>
#include <string>
#include <vector>

#include "../../exec/resolution_kernel.h"
#include "oracle.h"

using namespace atlas_test;

namespace {

// --- framework <-> atlas conversion (identical to resolution_parity_test) --- #

atlas::AgentState to_atlas(const State& s) {
    atlas::AgentState a;
    a.location = s.location;
    a.orientation = s.orientation;
    a.counter_count = s.counter.count;
    a.counter_max = s.counter.maxCount;
    a.current_action = static_cast<atlas::Act>(static_cast<int>(s.current_action));
    return a;
}
atlas::Act to_atlas(Action a) { return static_cast<atlas::Act>(static_cast<int>(a)); }

int g_configs = 0;       // total fleets driven through BOTH resolvers
int g_cycle_configs = 0; // configs where the simulator logged a cycle veto

// Drives one fleet through both resolvers, asserts the decided vector is
// element-wise identical, and returns the simulator's Decision so a caller can
// inspect the chatter (did a cycle actually fire?) or the wait pattern.
Decision compare(const char* label, const std::string& body, int rows, int cols,
                 const std::vector<State>& prev,
                 const std::vector<Action>& requested) {
    Grid g = make_grid(body, rows, cols, "/tmp/atlas_redteam_cycles.map");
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

    ++g_configs;
    if (d.chatter.find("cycle") != std::string::npos) ++g_cycle_configs;

    for (std::size_t i = 0; i < prev.size(); ++i) {
        const int sim = static_cast<int>(d.decided[i]);
        const int atl = static_cast<int>(r.decided[i]);
        if (sim != atl) {
            std::fprintf(stderr,
                         "MISMATCH [%s] agent %zu: sim=%d atlas=%d\n"
                         "  loc=%d ori=%d cnt=%d/%d cur=%d req=%d\n"
                         "  sim chatter: %s\n",
                         label, i, sim, atl, prev[i].location,
                         prev[i].orientation, prev[i].counter.count,
                         prev[i].counter.maxCount,
                         static_cast<int>(prev[i].current_action),
                         static_cast<int>(requested[i]), d.chatter.c_str());
            assert(false && "kernel decided differently from the simulator");
        }
        // The resulting states must also agree: a decision can match while the
        // committed multi-tick continuation diverges.
        if (d.next[i].location != r.decided_states[i].location ||
            d.next[i].orientation != r.decided_states[i].orientation) {
            std::fprintf(stderr,
                         "STATE MISMATCH [%s] agent %zu: sim loc=%d ori=%d "
                         "atlas loc=%d ori=%d\n",
                         label, i, d.next[i].location, d.next[i].orientation,
                         r.decided_states[i].location,
                         r.decided_states[i].orientation);
            assert(false && "kernel result-state diverged from the simulator");
        }
    }
    return d;
}

// A ring position: a cell and the orientation that walks to the next ring cell.
struct Node {
    int loc;
    int ori;
    Action cur = Action::NA;  // NA = at rest; else mid-action
    int cnt = 0;              // counter.count when mid-action
    int cmax = 1;             // counter.maxCount
};

// Assembles `prev`/`requested` from ring nodes under an id permutation: agent
// `perm[k]` takes ring slot k. All request FW unless the slot is mid-rotation.
void build(const std::vector<Node>& ring, const std::vector<int>& perm,
           std::vector<State>& prev, std::vector<Action>& req) {
    const int n = static_cast<int>(ring.size());
    prev.assign(n, State{});
    req.assign(n, Action::W);
    for (int slot = 0; slot < n; ++slot) {
        const Node& nd = ring[slot];
        const int id = perm[slot];
        State s = state_at(nd.loc, nd.ori, nd.cmax);
        if (nd.cur != Action::NA) {
            s.current_action = nd.cur;
            s.counter.count = nd.cnt;
        }
        prev[id] = s;
        req[id] = Action::FW;  // even mid-rotation slots ask to advance
    }
}

// Drives a ring through a batch of id permutations and asserts parity for each.
// `full` iterates all n! permutations (n<=4); otherwise a random sample.
void sweep(const char* label, const std::string& body, int rows, int cols,
           const std::vector<Node>& ring, bool full, int sample,
           std::mt19937& rng) {
    const int n = static_cast<int>(ring.size());
    std::vector<int> perm(n);
    std::iota(perm.begin(), perm.end(), 0);
    int done = 0;
    do {
        std::vector<State> prev;
        std::vector<Action> req;
        build(ring, perm, prev, req);
        compare(label, body, rows, cols, prev, req);
        ++done;
        if (!full) {
            std::shuffle(perm.begin(), perm.end(), rng);
            if (done >= sample) break;
        }
    } while (full && std::next_permutation(perm.begin(), perm.end()));
}

const std::string kOpen3x3 = "...\n...\n...\n";
const std::string kOpen3x6 = "......\n......\n......\n";
const std::string kOpen4x4 = "....\n....\n....\n....\n";
const std::string kRow1x10 = "..........\n";

// --- length-2: swap, under both id orders --------------------------------- #

void ring2_swap(std::mt19937& rng) {
    // cells 0<->1 on one row; a0 east into 1, a1 west into 0.
    const std::vector<Node> ring = {{0, 0}, {1, 2}};
    sweep("ring2", kRow1x10, 1, 10, ring, /*full=*/true, 0, rng);
}

// --- length-4: ring around a 2x2 block, all 24 relabellings --------------- #

void ring4(std::mt19937& rng) {
    // 3x6: 0->1->7->6->0.
    const std::vector<Node> ring = {{0, 0}, {1, 1}, {7, 2}, {6, 3}};
    const Decision d = compare("ring4_id", kOpen3x6, 3, 6,
                               {state_at(0, 0, 1), state_at(1, 1, 1),
                                state_at(7, 2, 1), state_at(6, 3, 1)},
                               std::vector<Action>(4, Action::FW));
    assert(d.chatter.find("cycle") != std::string::npos);  // this IS a cycle
    for (Action a : d.decided) assert(a == Action::W);
    sweep("ring4", kOpen3x6, 3, 6, ring, /*full=*/true, 0, rng);
}

// --- length-8: ring around the centre of a 3x3, sampled relabellings ------ #

void ring8(std::mt19937& rng) {
    // 0->1->2->5->8->7->6->3->0 around empty centre 4.
    const std::vector<Node> ring = {{0, 0}, {1, 0}, {2, 1}, {5, 1},
                                     {8, 2}, {7, 2}, {6, 3}, {3, 3}};
    const Decision d = compare("ring8_id", kOpen3x3, 3, 3,
                               {state_at(0, 0, 1), state_at(1, 0, 1),
                                state_at(2, 1, 1), state_at(5, 1, 1),
                                state_at(8, 2, 1), state_at(7, 2, 1),
                                state_at(6, 3, 1), state_at(3, 3, 1)},
                               std::vector<Action>(8, Action::FW));
    assert(d.chatter.find("cycle") != std::string::npos);
    for (Action a : d.decided) assert(a == Action::W);
    sweep("ring8", kOpen3x3, 3, 3, ring, /*full=*/false, 240, rng);
}

// --- length-3: a tightly packed triangle. A true 3-cell orthogonal ring is
// parity-impossible, so three movers cannot form a pure ring; but corner-clip
// swept boxes still create rich 3-agent dependency tangles. We do not predict
// the verdict -- we only demand the kernel matches whatever the simulator says,
// across every orientation triple and both packings, under all 6 id orders. --- #

void triples(std::mt19937& rng) {
    // Three agents packed into the top-left 2x2 of a 4x4 grid: cells 0,1,4.
    // Sweep every orientation each agent could face (4^3) so some triples clip
    // into mutual dependencies and some don't; all must agree.
    const int slots[3] = {0, 1, 4};
    for (int o0 = 0; o0 < 4; ++o0)
        for (int o1 = 0; o1 < 4; ++o1)
            for (int o2 = 0; o2 < 4; ++o2) {
                const int oris[3] = {o0, o1, o2};
                std::vector<int> perm = {0, 1, 2};
                do {
                    std::vector<State> prev(3);
                    std::vector<Action> req(3, Action::FW);
                    for (int k = 0; k < 3; ++k)
                        prev[perm[k]] = state_at(slots[k], oris[k], 1);
                    compare("triple", kOpen4x4, 4, 4, prev, req);
                } while (std::next_permutation(perm.begin(), perm.end()));
            }
    (void)rng;
}

// --- a chain FEEDING a cycle ---------------------------------------------- #
//
// The ring4 (0,1,7,6) plus a straight tail behind cell 0: cells 12,18 on a
// 4x6 grid feed north into 6 then 0. The whole structure must collapse to W:
// the cycle vetoes, and the veto cascades back down the feeder chain.
void chain_into_cycle() {
    const std::string body = "......\n......\n......\n......\n";
    // ring: 0->1->7->6->0. feeder: 13 east? no -- feed cell 6 from behind.
    // cell 6 is (1,0); behind it (south) are 12(2,0),18(3,0) facing north.
    const std::vector<State> prev = {
        state_at(0, 0, 1), state_at(1, 1, 1), state_at(7, 2, 1),
        state_at(6, 3, 1),                       // ring
        state_at(12, 3, 1), state_at(18, 3, 1)};  // feeder into the ring
    const Decision d = compare("chain_into_cycle", body, 4, 6, prev,
                               std::vector<Action>(6, Action::FW));
    assert(d.chatter.find("cycle") != std::string::npos);
    for (Action a : d.decided) assert(a == Action::W);  // full collapse
}

// --- a cycle whose members ALSO block an outsider ------------------------- #
//
// ring4 plus an outsider at cell 2 (1 east of ring cell 1) facing WEST into
// ring cell 1. The ring vetoes to W; the outsider then collides ring member at
// 1 (now stationary) and must also wait.
void cycle_blocks_outsider() {
    const std::vector<State> prev = {
        state_at(0, 0, 1), state_at(1, 1, 1), state_at(7, 2, 1),
        state_at(6, 3, 1),          // ring
        state_at(2, 2, 1)};         // outsider: cell 2 facing west into 1
    const Decision d = compare("cycle_blocks_outsider", kOpen3x6, 3, 6, prev,
                               std::vector<Action>(5, Action::FW));
    assert(d.chatter.find("cycle") != std::string::npos);
    for (Action a : d.decided) assert(a == Action::W);
}

// --- NESTED cycles: two independent rings sharing no cell ----------------- #
//
// ring4 at {0,1,7,6} and a swap-2 at {4,5}. Both are cycles; the resolver runs
// one DFS over all agents, so the two vetoes must fire independently and every
// agent waits. Id interleaving across the two rings is where a shared-visited
// flag bug would surface, so we interleave the ids by construction.
void nested_cycles() {
    // 3x6. ring cells 0,1,7,6 ; swap cells 4,5 (a4 east into 5, a5 west into 4).
    const std::vector<State> prev = {
        state_at(0, 0, 1),   // a0 ring
        state_at(4, 0, 1),   // a1 swap
        state_at(1, 1, 1),   // a2 ring
        state_at(5, 2, 1),   // a3 swap
        state_at(7, 2, 1),   // a4 ring
        state_at(6, 3, 1)};  // a5 ring
    const Decision d = compare("nested_cycles", kOpen3x6, 3, 6, prev,
                               std::vector<Action>(6, Action::FW));
    assert(d.chatter.find("cycle") != std::string::npos);
    for (Action a : d.decided) assert(a == Action::W);
}

// --- a cycle that becomes ACYCLIC when one member is mid-action ----------- #
//
// The ring4 at rest is a vetoed cycle (all W). Replace one member with a
// mid-ROTATION agent: rotations never translate, so it stays in its cell but is
// committed to keep rotating regardless of the FW request -- it becomes a fixed
// blocker. The ring is then an acyclic chain terminating at the rotator: NO
// cycle fires, the rotator keeps turning, everyone else jams behind it. The two
// verdicts must DIFFER (proving the phenomenon is real) and each must match the
// simulator.
void cycle_decays_when_mid_action() {
    // At-rest ring: a cycle.
    const Decision rest = compare("decay_rest", kOpen3x6, 3, 6,
                                  {state_at(0, 0, 1), state_at(1, 1, 1),
                                   state_at(7, 2, 1), state_at(6, 3, 1)},
                                  std::vector<Action>(4, Action::FW));
    const bool rest_is_cycle = rest.chatter.find("cycle") != std::string::npos;
    assert(rest_is_cycle);

    // a3 mid-CR (1 of 2). It stays at cell 6, keeps rotating, blocks a2.
    std::vector<State> prev = {state_at(0, 0, 1), state_at(1, 1, 1),
                               state_at(7, 2, 1),
                               state_midaction(6, 3, 2, Action::CR, 1)};
    const Decision decayed = compare("decay_mid_cr", kOpen3x6, 3, 6, prev,
                                     std::vector<Action>(4, Action::FW));
    const bool decayed_is_cycle =
        decayed.chatter.find("cycle") != std::string::npos;
    // The ring no longer closes: the mid-rotation member is not a mover.
    assert(!decayed_is_cycle);
    // a3's committed rotation is a valid non-conflicting motion, so its FW
    // request is "accepted" (the DECIDED label is the request; the rotation
    // continues underneath). Everyone else jams behind the fixed rotator. The
    // verdict [W,W,W,FW] with no cycle differs from the rest verdict [W,W,W,W]
    // with a cycle veto -- so the "decays" claim is genuinely exercised.
    assert(decayed.decided[3] == Action::FW);
    assert(decayed.next[3].location == 6);  // rotates in place, never moves
    assert(decayed.decided[0] == Action::W && decayed.decided[1] == Action::W &&
           decayed.decided[2] == Action::W);
    // (A mid-FORWARD member is not usable here: the closed ring leaves its
    // target cell occupied, so any partial advance overlaps the occupant at the
    // input -- an impossible start the simulator rejects. Mid-forward geometry
    // inside cycles is instead covered by dense_fuzz, where placements are
    // guarded against overlap.)
}

// --- dense cycle-rich fuzz ------------------------------------------------ #
//
// Small grids packed near capacity maximise cyclic dependency structure. Boxes
// are placed against the exact geometry the resolver uses so the simulator's
// post-resolution sanity check never throws on a valid input. Every fleet is
// checked; we count how many actually drove the cycle path.
bool box_ok(const atlas::BoxMotion& box,
            const std::vector<atlas::BoxMotion>& placed,
            const atlas::GridView& gv) {
    if (!atlas::motion_swept_bounds_valid(box, gv.rows, gv.cols)) return false;
    if (atlas::motion_hits_hard_obstacle(box, gv)) return false;
    for (const atlas::BoxMotion& p : placed)
        if (atlas::moving_boxes_collide(box, p)) return false;
    return true;
}

void dense_fuzz(std::mt19937& rng) {
    const int kIters = 4000;
    for (int it = 0; it < kIters; ++it) {
        // 4x4 or 5x5, no walls: pack agents until they no longer fit so the
        // graph is maximally cyclic.
        const int side = 4 + static_cast<int>(rng() % 2);  // 4..5
        std::string body;
        for (int r = 0; r < side; ++r) {
            for (int c = 0; c < side; ++c) body += '.';
            body += '\n';
        }
        Grid g = make_grid(body, side, side, "/tmp/atlas_redteam_fuzz.map");
        atlas::GridView gv{g.rows, g.cols, &g.map};

        const int want = side * side;  // try to fill the whole grid
        std::vector<State> prev;
        std::vector<atlas::AgentState> aprev;
        std::vector<atlas::BoxMotion> placed;
        for (int loc = 0; loc < side * side; ++loc) {
            if (static_cast<int>(prev.size()) >= want) break;
            const int ori = static_cast<int>(rng() % 4);
            // ~30% mid-action to exercise committed continuations inside cycles.
            State s = state_at(loc, ori, 1);
            if (rng() % 10 < 3) {
                const int cmax = 2 + static_cast<int>(rng() % 2);  // 2..3
                const Action opts[3] = {Action::FW, Action::CR, Action::CCR};
                s = state_at(loc, ori, cmax);
                s.current_action = opts[rng() % 3];
                s.counter.count = 1 + static_cast<int>(rng() % (cmax - 1));
            }
            atlas::AgentState a = to_atlas(s);
            const atlas::BoxMotion box =
                atlas::current_box(a, side, atlas::AgentSize{1.0f});
            if (!box_ok(box, placed, gv)) continue;
            prev.push_back(s);
            aprev.push_back(a);
            placed.push_back(box);
        }
        if (prev.size() < 2) continue;

        std::vector<Action> requested(prev.size());
        const Action ropts[4] = {Action::FW, Action::CR, Action::CCR, Action::W};
        // Bias hard toward FW so movers contend and cycles form.
        for (std::size_t i = 0; i < prev.size(); ++i)
            requested[i] = (rng() % 5 == 0) ? ropts[rng() % 4] : Action::FW;

        compare("dense_fuzz", body, side, side, prev, requested);
    }
}

}  // namespace

int main() {
    std::mt19937 rng(0xC0FFEEu);  // fixed: any failure reproduces exactly
    std::fprintf(stderr, "[redteam_cycles] seed = 0xC0FFEE\n");

    ring2_swap(rng);
    ring4(rng);
    ring8(rng);
    triples(rng);
    chain_into_cycle();
    cycle_blocks_outsider();
    nested_cycles();
    cycle_decays_when_mid_action();
    dense_fuzz(rng);

    std::fprintf(stderr,
                 "[redteam_cycles] %d configs compared, %d drove a cycle veto\n",
                 g_configs, g_cycle_configs);
    return 0;
}

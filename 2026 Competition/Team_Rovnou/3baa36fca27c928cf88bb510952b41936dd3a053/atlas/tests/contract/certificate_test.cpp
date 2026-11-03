// atlas::certify must return a command set the OFFICIAL simulator accepts in
// full: decided == requested for every agent, zero forced waits. This is the
// contract that lets the planner commit a batch and know the executor will run
// it unchanged. Verified against ActionModelWithRotate, not against the kernel.
//
// AGENT SIZE. The provided instances use agent_size 1.0, but certify is a
// size-parametric fixed-point loop over resolve. `certify_fixed_point_at_size`
// exercises a couple of within-cell non-1.0 sizes on the open synthetic grid and
// confirms the returned vector is still a fixed point of resolve AT THAT SIZE
// (and is accepted verbatim by the simulator built at that size).
#include <cassert>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "../../exec/certificate.h"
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
atlas::Act to_atlas(Action a) { return static_cast<atlas::Act>(static_cast<int>(a)); }
Action to_framework(atlas::Act a) { return static_cast<Action>(static_cast<int>(a)); }

const std::string kOpen = "..........\n..........\n..........\n..........\n"
                          "..........\n..........\n..........\n..........\n"
                          "..........\n..........\n";

// Feed the certificate through the simulator and assert it survives verbatim.
void assert_simulator_accepts_verbatim(const char* label, const std::string& body,
                                       int rows, int cols,
                                       const std::vector<State>& prev,
                                       const atlas::Certificate& cert) {
    Grid g = make_grid(body, rows, cols, "/tmp/atlas_certificate.map");
    ActionModelWithRotate m(g, 1.0f);
    std::vector<Action> req(cert.certified.size());
    for (std::size_t i = 0; i < cert.certified.size(); ++i)
        req[i] = to_framework(cert.certified[i]);

    const Decision d = official_step(m, prev, req);
    for (std::size_t i = 0; i < prev.size(); ++i) {
        if (static_cast<int>(d.decided[i]) != static_cast<int>(req[i])) {
            std::fprintf(stderr, "CERT [%s] agent %zu: sim=%d certified=%d\n",
                         label, i, static_cast<int>(d.decided[i]),
                         static_cast<int>(req[i]));
            assert(false && "simulator did not accept certificate verbatim");
        }
        assert(d.waited[i] == 0);  // zero forced waits
    }
}

atlas::GridView view_of(Grid& g) { return atlas::GridView{g.rows, g.cols, &g.map}; }

std::vector<atlas::AgentState> atlas_states(const std::vector<State>& prev) {
    std::vector<atlas::AgentState> v;
    v.reserve(prev.size());
    for (const State& s : prev) v.push_back(to_atlas(s));
    return v;
}

// A train of 5 same-direction forwards: the headroom is real, so the
// certificate keeps ALL five (the whole column advances in one tick).
void train_of_five_keeps_all() {
    const std::vector<State> prev = {state_at(0, 0, 1), state_at(1, 0, 1),
                                     state_at(2, 0, 1), state_at(3, 0, 1),
                                     state_at(4, 0, 1)};
    const std::vector<atlas::Act> req(5, atlas::Act::FW);
    Grid g = make_grid(kOpen, 10, 10, "/tmp/atlas_certificate.map");
    const atlas::Certificate c =
        atlas::certify(view_of(g), atlas_states(prev), req, atlas::AgentSize{1.0f});

    for (atlas::Act a : c.certified) assert(a == atlas::Act::FW);
    assert(c.dropped == 0);
    assert(c.rounds <= 5);
    assert_simulator_accepts_verbatim("train5", kOpen, 10, 10, prev, c);
}

// A four-robot rotation around a 2x2 block: every request is a cycle member, so
// the certificate keeps NONE (all become W).
void four_cycle_keeps_none() {
    const std::vector<State> prev = {state_at(0, 0, 1), state_at(1, 1, 1),
                                     state_at(11, 2, 1), state_at(10, 3, 1)};
    const std::vector<atlas::Act> req(4, atlas::Act::FW);
    Grid g = make_grid(kOpen, 10, 10, "/tmp/atlas_certificate.map");
    const atlas::Certificate c =
        atlas::certify(view_of(g), atlas_states(prev), req, atlas::AgentSize{1.0f});

    for (atlas::Act a : c.certified) assert(a == atlas::Act::W);
    assert(c.dropped == 4);
    assert(c.rounds <= 4);
    assert_simulator_accepts_verbatim("four_cycle", kOpen, 10, 10, prev, c);
}

// Dropping one agent to W can freeze a follower: a head-on swap. Neither can go;
// the certificate must converge to both-W and stay a fixed point.
void swap_converges_to_none() {
    const std::vector<State> prev = {state_at(0, 0, 1), state_at(1, 2, 1)};
    const std::vector<atlas::Act> req(2, atlas::Act::FW);
    Grid g = make_grid(kOpen, 10, 10, "/tmp/atlas_certificate.map");
    const atlas::Certificate c =
        atlas::certify(view_of(g), atlas_states(prev), req, atlas::AgentSize{1.0f});

    for (atlas::Act a : c.certified) assert(a == atlas::Act::W);
    assert(c.rounds <= 2);
    assert_simulator_accepts_verbatim("swap", kOpen, 10, 10, prev, c);
}

// The cascade case the brief warns about: a contested wedge where the loser,
// once frozen, must not re-block. certify holds all survivors accepted.
void contested_wedge_certifies() {
    const std::vector<State> prev = {state_at(0, 0, 1), state_at(11, 3, 1)};
    const std::vector<atlas::Act> req(2, atlas::Act::FW);
    Grid g = make_grid(kOpen, 10, 10, "/tmp/atlas_certificate.map");
    const atlas::Certificate c =
        atlas::certify(view_of(g), atlas_states(prev), req, atlas::AgentSize{1.0f});
    assert_simulator_accepts_verbatim("wedge", kOpen, 10, 10, prev, c);
    assert(c.rounds <= 2);
}

// --- fixed-point bound fuzz ------------------------------------------------ #

// On random fleets certify must (a) always be accepted verbatim by the
// simulator and (b) converge in <= n rounds.
void fixed_point_fuzz() {
    const unsigned kSeed = 0xce27abcdu;
    std::fprintf(stderr, "[certificate] fuzz seed = 0x%x\n", kSeed);
    std::mt19937 rng(kSeed);
    const int rows = 8, cols = 8, kIters = 1200;

    for (int it = 0; it < kIters; ++it) {
        std::string body;
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) body += ((rng() % 100) < 10) ? '@' : '.';
            body += '\n';
        }
        Grid g = make_grid(body, rows, cols, "/tmp/atlas_cert_fuzz.map");
        atlas::GridView gv = view_of(g);

        const int want = 2 + static_cast<int>(rng() % 9);
        std::vector<State> prev;
        std::vector<atlas::AgentState> aprev;
        std::vector<atlas::BoxMotion> placed;
        int attempts = 0;
        while (static_cast<int>(prev.size()) < want && attempts < 300) {
            ++attempts;
            const int loc = static_cast<int>(rng() % (rows * cols));
            if (g.map[loc] != 0) continue;
            const int ori = static_cast<int>(rng() % 4);
            const int cmax = 1 + static_cast<int>(rng() % 3);
            const int ccount = static_cast<int>(rng() % cmax);
            State s = state_at(loc, ori, cmax);
            s.counter.count = ccount;
            if (ccount > 0) {
                const Action opts[3] = {Action::FW, Action::CR, Action::CCR};
                s.current_action = opts[rng() % 3];
            }
            atlas::AgentState a = to_atlas(s);
            const atlas::BoxMotion box =
                atlas::current_box(a, cols, atlas::AgentSize{1.0f});
            if (!atlas::motion_swept_bounds_valid(box, rows, cols)) continue;
            if (atlas::motion_hits_hard_obstacle(box, gv)) continue;
            bool overlap = false;
            for (const atlas::BoxMotion& p : placed)
                if (atlas::moving_boxes_collide(box, p)) { overlap = true; break; }
            if (overlap) continue;
            prev.push_back(s);
            aprev.push_back(a);
            placed.push_back(box);
        }
        if (prev.empty()) continue;

        std::vector<atlas::Act> areq(prev.size());
        const atlas::Act ro[4] = {atlas::Act::FW, atlas::Act::CR, atlas::Act::CCR,
                                  atlas::Act::W};
        for (std::size_t i = 0; i < prev.size(); ++i) areq[i] = ro[rng() % 4];

        const atlas::Certificate c =
            atlas::certify(gv, aprev, areq, atlas::AgentSize{1.0f});
        assert(c.rounds <= static_cast<int>(prev.size()));

        ActionModelWithRotate m(g, 1.0f);
        std::vector<Action> req(prev.size());
        for (std::size_t i = 0; i < prev.size(); ++i) req[i] = to_framework(c.certified[i]);
        const Decision d = official_step(m, prev, req);
        for (std::size_t i = 0; i < prev.size(); ++i) {
            if (static_cast<int>(d.decided[i]) != static_cast<int>(req[i])) {
                std::fprintf(stderr,
                             "CERT FUZZ iter=%d agent=%zu sim=%d certified=%d\n",
                             it, i, static_cast<int>(d.decided[i]),
                             static_cast<int>(req[i]));
                assert(false && "certificate not accepted verbatim by simulator");
            }
        }
    }
    std::fprintf(stderr, "[certificate] fuzz %d iters OK\n", kIters);
}

// --- non-1.0 agent size: fixed point of resolve AT THAT SIZE ---------------- #

// Certify `prev` (all requesting FW) at box side length `size`, then confirm the
// three properties the executor depends on hold at that size:
//   (1) certify's own postcondition -- fixed_point_verified;
//   (2) an INDEPENDENT re-resolve at that size returns the same vector;
//   (3) the official simulator built at that size accepts it verbatim, 0 waits.
void certify_fixed_point_at_size(const char* label, const std::vector<State>& prev,
                                 float size) {
    Grid g = make_grid(kOpen, 10, 10, "/tmp/atlas_certificate.map");
    atlas::GridView gv = view_of(g);
    const std::vector<atlas::AgentState> aprev = atlas_states(prev);
    const std::vector<atlas::Act> req(prev.size(), atlas::Act::FW);

    const atlas::Certificate c =
        atlas::certify(gv, aprev, req, atlas::AgentSize{size});

    // (1) certify reports its result is a resolver fixed point.
    assert(c.fixed_point_verified);

    // (2) an independent resolve at THIS size reproduces the certified vector --
    // resolve(certified).decided == certified, the fixed-point definition.
    const atlas::KernelResult rr =
        atlas::resolve(gv, aprev, c.certified, atlas::AgentSize{size});
    for (std::size_t i = 0; i < prev.size(); ++i) {
        if (rr.decided[i] != c.certified[i]) {
            std::fprintf(stderr, "CERT-FP [%s size=%.2f] agent %zu: certified=%d "
                         "re-resolved=%d\n",
                         label, size, i, static_cast<int>(c.certified[i]),
                         static_cast<int>(rr.decided[i]));
            assert(false && "certified vector is not a fixed point of resolve at this size");
        }
    }

    // (3) the official simulator built at this size accepts it verbatim.
    ActionModelWithRotate m(g, size);
    std::vector<Action> fw(c.certified.size());
    for (std::size_t i = 0; i < c.certified.size(); ++i)
        fw[i] = to_framework(c.certified[i]);
    const Decision d = official_step(m, prev, fw);
    for (std::size_t i = 0; i < prev.size(); ++i) {
        assert(static_cast<int>(d.decided[i]) == static_cast<int>(fw[i]));
        assert(d.waited[i] == 0);
    }
}

}  // namespace

int main() {
    train_of_five_keeps_all();
    four_cycle_keeps_none();
    swap_converges_to_none();
    contested_wedge_certifies();
    fixed_point_fuzz();

    // Non-1.0 within-cell sizes: certify stays a fixed point of resolve at each.
    // A train (all kept) and a four-cycle (all dropped to W) span both extremes.
    const std::vector<State> train5 = {state_at(0, 0, 1), state_at(1, 0, 1),
                                       state_at(2, 0, 1), state_at(3, 0, 1),
                                       state_at(4, 0, 1)};
    const std::vector<State> cycle4 = {state_at(0, 0, 1), state_at(1, 1, 1),
                                       state_at(11, 2, 1), state_at(10, 3, 1)};
    for (float size : {0.25f, 0.5f, 0.75f}) {
        certify_fixed_point_at_size("train5", train5, size);
        certify_fixed_point_at_size("four_cycle", cycle4, size);
        std::printf("certificate size=%.2f: fixed-point verified (train + cycle)\n",
                    size);
    }
    return 0;
}

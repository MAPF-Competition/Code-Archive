// Differential contract for the capped certificate (B1 / EXECUTOR.md 6.2).
//
// certificate_cap_test.cpp proves the cap correction against the atlas kernel.
// This test closes the loop against the OFFICIAL simulator: it feeds the vector
// certify() returns -- INCLUDING the capped branch (max_rounds small enough that
// the cap is reached) and the all-wait postcondition -- into the protected
// ActionModelWithRotate and asserts the model forces ZERO waits, i.e. it accepts
// every certified command verbatim. A certificate that is a resolver fixed point
// must be a simulator fixed point too; that is the whole point of the kernel
// being byte-faithful. Over thousands of random fleets plus the three concrete
// cascade fixtures, at several max_rounds, none may produce a forced wait.
#include <cassert>
#include <cstdio>
#include <random>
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
State to_framework_state(const atlas::AgentState& a) {
    State s;
    s.location = a.location;
    s.timestep = 0;
    s.orientation = a.orientation;
    s.counter = Counter(a.counter_max);
    s.counter.count = a.counter_count;
    s.current_action = static_cast<Action>(static_cast<int>(a.current_action));
    return s;
}
Action to_framework(atlas::Act a) { return static_cast<Action>(static_cast<int>(a)); }

atlas::GridView view_of(Grid& g) { return atlas::GridView{g.rows, g.cols, &g.map}; }

// Feed a certified vector into the OFFICIAL model and assert zero forced waits.
void assert_zero_forced_waits(const char* label, Grid& g, float agent_size,
                              const std::vector<State>& prev,
                              const atlas::Certificate& cert) {
    // The certificate must be internally verified as a fixed point on every exit.
    assert(cert.fixed_point_verified &&
           "certify must return a verified fixed point");

    ActionModelWithRotate m(g, agent_size);
    std::vector<Action> req(cert.certified.size());
    for (std::size_t i = 0; i < cert.certified.size(); ++i)
        req[i] = to_framework(cert.certified[i]);
    const Decision d = official_step(m, prev, req);
    for (std::size_t i = 0; i < prev.size(); ++i) {
        if (static_cast<int>(d.decided[i]) != static_cast<int>(req[i])) {
            std::fprintf(stderr, "CAP-CONTRACT [%s] agent %zu: sim=%d certified=%d\n",
                         label, i, static_cast<int>(d.decided[i]),
                         static_cast<int>(req[i]));
            assert(false && "simulator did not accept the capped certificate");
        }
        if (d.waited[i] != 0) {
            std::fprintf(stderr, "CAP-CONTRACT [%s] agent %zu FORCED WAIT\n", label, i);
            assert(false && "capped certificate produced a forced wait");
        }
    }
}

atlas::AgentState mk(int loc, int ori, int cmax, int ccnt, atlas::Act cur) {
    atlas::AgentState a;
    a.location = loc; a.orientation = ori; a.counter_max = cmax;
    a.counter_count = ccnt; a.current_action = cur; return a;
}

const char* kOpenBody(int rows, int cols, std::string& out) {
    out.clear();
    for (int r = 0; r < rows; ++r) { for (int c = 0; c < cols; ++c) out += '.'; out += '\n'; }
    return out.c_str();
}

// The three concrete 2-round cascade fixtures, driven through the CAPPED branch
// (max_rounds=1) so the simulator sees the all-wait postcondition (case_two) and
// the reduced fixed points.
void concrete_cascades_are_accepted() {
    struct F { int rows, cols; std::vector<int> map;
               std::vector<atlas::AgentState> prev; std::vector<atlas::Act> req; float sz; };
    std::vector<F> fs;
    fs.push_back({7, 4,
        {0,0,0,0,0,0,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,1,0,1,0,1},
        {mk(12,1,1,0,atlas::Act::NA),mk(11,1,2,0,atlas::Act::NA),mk(0,0,3,1,atlas::Act::FW),
         mk(16,2,1,0,atlas::Act::NA),mk(2,2,3,0,atlas::Act::NA),mk(10,2,3,1,atlas::Act::CR),
         mk(24,1,2,0,atlas::Act::NA)},
        {atlas::Act::FW,atlas::Act::FW,atlas::Act::FW,atlas::Act::FW,atlas::Act::CR,atlas::Act::CCR,atlas::Act::W},
        0.75f});
    fs.push_back({4, 4, std::vector<int>(16,0),
        {mk(7,3,3,0,atlas::Act::NA),mk(8,1,2,1,atlas::Act::CCR),mk(4,2,3,2,atlas::Act::CR),
         mk(6,0,2,1,atlas::Act::CCR),mk(5,2,1,0,atlas::Act::NA),mk(0,3,3,1,atlas::Act::CR),
         mk(15,3,3,1,atlas::Act::FW),mk(9,1,1,0,atlas::Act::NA),mk(11,0,1,0,atlas::Act::NA)},
        {atlas::Act::CR,atlas::Act::FW,atlas::Act::FW,atlas::Act::FW,atlas::Act::CCR,
         atlas::Act::CR,atlas::Act::CR,atlas::Act::FW,atlas::Act::FW}, 0.5f});
    fs.push_back({6, 4,
        {0,0,0,0,0,0,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0},
        {mk(10,1,3,1,atlas::Act::CR),mk(12,1,1,0,atlas::Act::NA),mk(9,1,1,0,atlas::Act::NA),
         mk(20,3,3,0,atlas::Act::NA),mk(5,0,2,0,atlas::Act::NA),mk(3,2,2,1,atlas::Act::FW),
         mk(11,1,3,0,atlas::Act::NA),mk(16,2,1,0,atlas::Act::NA)},
        {atlas::Act::FW,atlas::Act::FW,atlas::Act::CCR,atlas::Act::W,atlas::Act::FW,
         atlas::Act::FW,atlas::Act::FW,atlas::Act::FW}, 0.75f});

    int idx = 0;
    for (const F& f : fs) {
        std::string body;
        for (int r = 0; r < f.rows; ++r) {
            for (int c = 0; c < f.cols; ++c) body += (f.map[r * f.cols + c] == 1) ? '@' : '.';
            body += '\n';
        }
        Grid g = make_grid(body, f.rows, f.cols, "/tmp/atlas_cap_contract.map");
        std::vector<State> prev;
        for (const atlas::AgentState& a : f.prev) prev.push_back(to_framework_state(a));
        for (int mr = 1; mr <= 3; ++mr) {
            const atlas::Certificate c =
                atlas::certify(view_of(g), f.prev, f.req, atlas::AgentSize{f.sz}, mr);
            char lbl[32];
            std::snprintf(lbl, sizeof lbl, "fixture%d/mr%d", idx, mr);
            assert_zero_forced_waits(lbl, g, f.sz, prev, c);
        }
        ++idx;
    }
    std::fprintf(stderr, "[cap_contract] 3 cascade fixtures accepted (capped)\n");
}

// Randomized fleets at agent_size 1.0 (the shipped value): at max_rounds==1 the
// cap is reached whenever round 0 vetoes anyone, so the capped branch is heavily
// exercised. Every returned vector must be accepted verbatim with zero waits.
void randomized_capped_is_accepted() {
    const unsigned seed = 0xCA99EED1u;
    std::fprintf(stderr, "[cap_contract] random seed = 0x%x\n", seed);
    std::mt19937 rng(seed);
    const int rows = 8, cols = 8, kIters = 4000;
    long capped_cases = 0, capped_with_go = 0;

    for (int it = 0; it < kIters; ++it) {
        std::string body;
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) body += ((rng() % 100) < 10) ? '@' : '.';
            body += '\n';
        }
        Grid g = make_grid(body, rows, cols, "/tmp/atlas_cap_contract2.map");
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
        if (prev.size() < 2) continue;

        std::vector<atlas::Act> areq(prev.size());
        const atlas::Act ro[4] = {atlas::Act::FW, atlas::Act::CR, atlas::Act::CCR,
                                  atlas::Act::W};
        for (std::size_t i = 0; i < prev.size(); ++i) areq[i] = ro[rng() % 4];

        for (int mr = 1; mr <= 2; ++mr) {
            const atlas::Certificate c =
                atlas::certify(gv, aprev, areq, atlas::AgentSize{1.0f}, mr);
            if (c.capped) {
                ++capped_cases;
                for (atlas::Act a : c.certified)
                    if (a != atlas::Act::W) { ++capped_with_go; break; }
            }
            char lbl[24];
            std::snprintf(lbl, sizeof lbl, "rand%d/mr%d", it, mr);
            assert_zero_forced_waits(lbl, g, 1.0f, prev, c);
        }
    }
    std::fprintf(stderr,
                 "[cap_contract] %d random fleets OK; capped=%ld (with GO=%ld)\n",
                 kIters, capped_cases, capped_with_go);
    // The capped branch (and the non-trivial capped-with-GO case) must actually
    // have been exercised, or this test proves nothing.
    assert(capped_cases > 0 && "capped branch was never exercised");
    assert(capped_with_go > 0 && "capped branch never kept a GO command");
}

}  // namespace

int main() {
    concrete_cascades_are_accepted();
    randomized_capped_is_accepted();
    std::printf("certificate_cap_contract: OK\n");
    return 0;
}

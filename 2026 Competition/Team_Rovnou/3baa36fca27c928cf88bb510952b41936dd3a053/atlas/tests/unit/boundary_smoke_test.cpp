// T0 unit-boundary smoke -- the whole point of the `unit` target.
//
// This is NOT an algorithm test. The differential/contract suite (which links
// the protected simulator) owns every correctness claim about geometry,
// resolution, and certification. This translation unit proves exactly one thing:
// the Atlas algorithm headers under geom/ and exec/ compile and link with the
// C++ standard library and `-I.` (the atlas root) ALONE -- no ../inc, no boost,
// no ../src/*.cpp, no framework header. If any of those headers ever grows a
// hidden framework dependency, `make -C atlas unit` fails to compile HERE, at
// the boundary, instead of silently only working inside the contract build.
//
// The assertions below are wiring facts (enum integer codes, callability,
// by-construction identities), never optimality or resolver-parity claims.
#include <cassert>
#include <cstdio>
#include <vector>

// Deepest atlas algorithm headers, reached only through `-I.`; this stack pulls
// in exec/resolution_kernel.h -> geom/action_tube.h -> geom/box_motion.h.
#include "exec/certificate.h"
#include "geom/action_tube.h"
#include "geom/box_motion.h"

namespace {

int g_checks = 0;

void check(bool ok, const char* what) {
    if (!ok) {
        std::fprintf(stderr, "boundary_smoke: FAILED: %s\n", what);
        std::abort();
    }
    ++g_checks;
}

// Framework Action is `enum {FW,CR,CCR,W,NA}`; atlas::Act mirrors those integer
// codes so a framework value round-trips through static_cast. That contract is a
// boundary fact this TU can assert without touching the framework header.
void act_codes_are_framework_compatible() {
    check(static_cast<int>(atlas::Act::FW) == 0, "Act::FW==0");
    check(static_cast<int>(atlas::Act::CR) == 1, "Act::CR==1");
    check(static_cast<int>(atlas::Act::CCR) == 2, "Act::CCR==2");
    check(static_cast<int>(atlas::Act::W) == 3, "Act::W==3");
    check(static_cast<int>(atlas::Act::NA) == 4, "Act::NA==4");
}

// The state physics header is reachable and callable standalone. A fresh W on a
// non-committed state must not translate -- a wiring fact, not an algorithm.
void state_physics_links_standalone() {
    atlas::TubeState s;
    s.location = 5;
    s.orientation = 0;
    s.counter_max = 3;
    s.current_action = atlas::Act::NA;

    const atlas::TubeState after_wait = atlas::next_state(s, atlas::Act::W, 8);
    check(after_wait.location == s.location, "fresh W does not move");
    check(after_wait.timestep == s.timestep + 1, "a tick advances timestep");

    const atlas::RealPos p = atlas::real_position(s, 8);
    check(p.x == 5.0f && p.y == 0.0f, "idle real_position is the cell centre");
}

// The swept-box primitive links from box_motion.h with stdlib only.
void geometry_links_standalone() {
    atlas::BoxMotion a{0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    atlas::BoxMotion b{0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
    check(atlas::moving_boxes_collide(a, b), "coincident unit boxes overlap");

    atlas::BoxMotion far_apart{10.0f, 10.0f, 10.0f, 10.0f, 1.0f};
    check(!atlas::moving_boxes_collide(a, far_apart), "distant boxes do not overlap");
}

// The exec kernel + certificate compile and link with no framework oracle. A
// single all-W agent is a fixed point by construction: W stays W, zero drops.
void resolution_and_certificate_link_standalone() {
    // A 1x2 free grid; map[loc] != 1 means free (matches src/Grid.cpp).
    const std::vector<int> map = {0, 0};
    atlas::GridView grid;
    grid.rows = 1;
    grid.cols = 2;
    grid.map = &map;

    atlas::TubeState s;
    s.location = 0;
    s.orientation = 0;
    s.counter_max = 3;
    s.current_action = atlas::Act::NA;
    const std::vector<atlas::AgentState> prev{s};
    const std::vector<atlas::Act> requested{atlas::Act::W};

    const atlas::KernelResult kr =
        atlas::resolve(grid, prev, requested, atlas::AgentSize{1.0f});
    check(kr.decided.size() == prev.size(), "resolve returns one command per agent");
    check(kr.decided[0] == atlas::Act::W, "an all-W batch is accepted verbatim");

    const atlas::Certificate cert =
        atlas::certify(grid, prev, requested, atlas::AgentSize{1.0f});
    check(cert.certified.size() == prev.size(), "certify returns one command per agent");
    check(cert.certified[0] == atlas::Act::W, "a W survivor stays W");
    check(cert.dropped == 0, "an all-W batch drops nobody");
    check(!cert.capped, "an uncapped certify does not cap");
}

}  // namespace

int main() {
    act_codes_are_framework_compatible();
    state_physics_links_standalone();
    geometry_links_standalone();
    resolution_and_certificate_link_standalone();
    std::printf("boundary_smoke: OK (%d framework-free boundary checks)\n", g_checks);
    return 0;
}

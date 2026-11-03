// ADVERSARIAL differential test -- lens: WALLS and BOUNDARY.
//
// Claim under attack: atlas::resolve predicts ActionModelWithRotate::step
// byte-identically. This file hunts for a disagreement specifically where the
// map edge and hard obstacles bite: agents pressed against row 0 / col 0 / the
// last row / the last col, forwards driven straight into a wall, forwards that
// would sweep a wall's corner, single-cell pockets walled in on all sides, and
// 1-wide corridors. The existing resolution_parity_test compares only the
// decided ACTION on a low-density 10x10; here we
//   * ENUMERATE every single-agent config on tiny grids (the boundary-to-
//     interior ratio is maximal there, so the swept-rect obstacle scan bounds
//     and the location-index / swept-bounds validity gates are exercised on
//     every cell and orientation), and
//   * compare the FULL resulting state (location, orientation, current_action,
//     counter) AND the forced-wait flag, not just the action -- a kernel that
//     picked the right verdict but mis-advanced the box would slip past an
//     action-only check.
//
// A mismatch here is a kernel bug against ground truth; the simulator wins. If
// nothing mismatches this becomes a permanent boundary/wall regression guard.
#include <cassert>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "../../exec/resolution_kernel.h"
#include "oracle.h"

using namespace atlas_test;

namespace {

// --- framework <-> atlas conversion --------------------------------------- #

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

// A compact start-state description; state_at seeds count=0/current_action=NA,
// we override for mid-action agents.
struct Spec {
    int loc;
    int ori;
    int cmax;
    int ccount;
    Action cact;
};
State build(const Spec& sp) {
    State s = state_at(sp.loc, sp.ori, sp.cmax);
    s.current_action = sp.cact;
    s.counter.count = sp.ccount;
    return s;
}

// Global counters so the final report states exactly how much ground was
// covered (an absent disagreement is only meaningful with a denominator).
long long g_compared = 0;
long long g_skipped_illegal_start = 0;
long long g_boundary_forward_rejected = 0;  // FW that fell to W at edge/wall
long long g_wrap_forward_accepted = 0;      // FW across an index-row edge, allowed

// The simulator throws (post-resolution sanity check) only when the START
// placement is itself illegal -- a box off the map or clipping a wall. Those
// are not decisions to compare, so we mirror the simulator's own admissibility
// test up front and skip anything it would reject, counting it.
bool start_boxes_ok(const std::vector<atlas::AgentState>& a,
                    const atlas::GridView& gv, float size) {
    std::vector<atlas::BoxMotion> placed;
    for (const atlas::AgentState& s : a) {
        const atlas::BoxMotion box =
            atlas::current_box(s, gv.cols, atlas::AgentSize{size});
        if (!atlas::motion_swept_bounds_valid(box, gv.rows, gv.cols)) return false;
        if (atlas::motion_hits_hard_obstacle(box, gv)) return false;
        for (const atlas::BoxMotion& p : placed)
            if (atlas::moving_boxes_collide(box, p)) return false;
        placed.push_back(box);
    }
    return true;
}

// Run BOTH resolvers on one config and assert every observable agrees: decided
// action, resulting location/orientation/current_action/counter, forced-wait.
// Returns false (without asserting) when the start is illegal so the caller can
// account for it; asserts hard on any genuine divergence.
bool check(const char* label, Grid& g, const std::vector<State>& prev,
           const std::vector<Action>& requested) {
    atlas::GridView gv{g.rows, g.cols, &g.map};

    std::vector<atlas::AgentState> aprev;
    aprev.reserve(prev.size());
    for (const State& s : prev) aprev.push_back(to_atlas(s));
    std::vector<atlas::Act> areq;
    areq.reserve(requested.size());
    for (Action a : requested) areq.push_back(to_atlas(a));

    if (!start_boxes_ok(aprev, gv, 1.0f)) {
        ++g_skipped_illegal_start;
        return false;
    }

    // The simulator mutates `requested` in place; hand it a copy via oracle.
    ActionModelWithRotate m(g, 1.0f);
    Decision d;
    try {
        d = official_step(m, prev, requested);
    } catch (const std::exception& e) {
        // A throw on a start we pre-validated would itself be a finding: the
        // resolver produced an overlapping result the sanity check rejected.
        std::fprintf(stderr, "SIM THREW on validated start [%s]: %s\n", label,
                     e.what());
        assert(false && "simulator threw on a pre-validated start");
        return false;
    }
    const atlas::KernelResult r =
        atlas::resolve(gv, aprev, areq, atlas::AgentSize{1.0f});

    for (std::size_t i = 0; i < prev.size(); ++i) {
        const State& sn = d.next[i];
        const atlas::AgentState& an = r.decided_states[i];
        const int sim_act = static_cast<int>(d.decided[i]);
        const int atl_act = static_cast<int>(r.decided[i]);

        const bool ok =
            sim_act == atl_act && sn.location == an.location &&
            sn.orientation == an.orientation &&
            static_cast<int>(sn.current_action) ==
                static_cast<int>(an.current_action) &&
            sn.counter.count == an.counter_count &&
            sn.counter.maxCount == an.counter_max &&
            (d.waited[i] != 0) == (r.waited[i] != 0);

        if (!ok) {
            std::fprintf(stderr,
                         "MISMATCH [%s] agent %zu\n"
                         "  prev: loc=%d ori=%d cnt=%d/%d act=%d  req=%d\n"
                         "  sim : act=%d -> loc=%d ori=%d cnt=%d/%d act=%d wait=%d\n"
                         "  atl : act=%d -> loc=%d ori=%d cnt=%d/%d act=%d wait=%d\n",
                         label, i, prev[i].location, prev[i].orientation,
                         prev[i].counter.count, prev[i].counter.maxCount,
                         static_cast<int>(prev[i].current_action),
                         static_cast<int>(requested[i]), sim_act, sn.location,
                         sn.orientation, sn.counter.count, sn.counter.maxCount,
                         static_cast<int>(sn.current_action), d.waited[i], atl_act,
                         an.location, an.orientation, an.counter_count,
                         an.counter_max, static_cast<int>(an.current_action),
                         r.waited[i]);
            assert(false && "kernel diverged from simulator in the wall/boundary lens");
        }

        // Diagnostics: record what kind of boundary event we actually observed
        // so the report can prove the lens was populated, not merely swept.
        if (requested[i] == Action::FW) {
            if (d.decided[i] == Action::W)
                ++g_boundary_forward_rejected;
            else if (sn.location != prev[i].location) {
                const int moves[4] = {1, g.cols, -1, -g.cols};
                if (sn.location != prev[i].location + moves[prev[i].orientation])
                    ++g_wrap_forward_accepted;  // index moved, but not by the facing step
            }
        }
        ++g_compared;
    }
    return true;
}

// Build the wall map that make_grid would load (map[id]=1 iff '@'), so callers
// need not hand-maintain both the body and the map.
std::string mkbody(const std::vector<std::string>& rows) {
    std::string b;
    for (const std::string& r : rows) b += r + "\n";
    return b;
}

// --- exhaustive single-agent over tiny grids ------------------------------- #

// Every free cell, every orientation, idle at each duration 1..3, and every
// legal mid-action, against every requested command. One agent means the
// verdict is pure boundary/wall geometry -- no inter-agent coupling to hide a
// misplaced edge test.
void exhaustive_single_agent(const char* label,
                             const std::vector<std::string>& rows) {
    const std::string body = mkbody(rows);
    const int R = static_cast<int>(rows.size());
    const int C = static_cast<int>(rows[0].size());
    Grid g = make_grid(body, R, C, "/tmp/atlas_redteam_single.map");

    const Action reqs[4] = {Action::FW, Action::CR, Action::CCR, Action::W};
    const Action mids[3] = {Action::FW, Action::CR, Action::CCR};

    for (int loc = 0; loc < R * C; ++loc) {
        if (g.map[loc] == 1) continue;  // cannot stand on a wall
        for (int ori = 0; ori < 4; ++ori) {
            std::vector<Spec> starts;
            for (int cmax = 1; cmax <= 3; ++cmax)
                starts.push_back({loc, ori, cmax, 0, Action::NA});  // idle
            for (int cmax = 2; cmax <= 3; ++cmax)
                for (int cc = 1; cc < cmax; ++cc)
                    for (Action ma : mids)
                        starts.push_back({loc, ori, cmax, cc, ma});  // mid-action
            for (const Spec& sp : starts)
                for (Action rq : reqs)
                    check(label, g, {build(sp)}, {rq});
        }
    }
}

// --- multi-agent boundary / corridor hand scenarios ------------------------ #

// A train in a 1-wide corridor whose head faces a wall cap: the head's forward
// is obstacle-invalid, and the veto must cascade so the whole column freezes.
void corridor_train_into_wall_cap() {
    Grid g = make_grid("....@\n", 1, 5, "/tmp/atlas_redteam_cap.map");
    check("corridor_cap", g,
          {state_at(1, 0, 1), state_at(2, 0, 1), state_at(3, 0, 1)},
          {Action::FW, Action::FW, Action::FW});
}

// Head-on swap pinned between two walls in a 1-wide corridor: an occupancy
// cycle that must veto both, with no room to sidestep.
void corridor_headon_between_walls() {
    Grid g = make_grid("@...@\n", 1, 5, "/tmp/atlas_redteam_pinch.map");
    check("corridor_headon", g, {state_at(1, 0, 1), state_at(3, 2, 1)},
          {Action::FW, Action::FW});
}

// Two agents in the same corner cell region contesting the one free diagonal:
// perpendicular approach that clips at the boundary corner.
void corner_perpendicular_clip() {
    // 2x2 open; agent A at (0,0) faces east into (0,1); agent B at (1,1) faces
    // north into (0,1). The shared target sits against the top-right corner.
    Grid g = make_grid("..\n..\n", 2, 2, "/tmp/atlas_redteam_corner.map");
    check("corner_clip", g, {state_at(0, 0, 1), state_at(3, 3, 1)},
          {Action::FW, Action::FW});
}

// A cell walled in on all four sides (a pocket): every forward is invalid, only
// rotations and W survive, from every orientation.
void walled_pocket() {
    Grid g = make_grid("@@@\n@.@\n@@@\n", 3, 3, "/tmp/atlas_redteam_pocket.map");
    for (int ori = 0; ori < 4; ++ori)
        for (Action rq : {Action::FW, Action::CR, Action::CCR, Action::W})
            check("pocket", g, {build({4, ori, 1, 0, Action::NA})}, {rq});
}

// --- randomized boundary-heavy fuzz ---------------------------------------- #

// High wall density on a SMALL grid forces most agents against a wall or the
// edge every tick -- the opposite regime to the incumbent 12%/10x10 fuzz. We
// also compare full states + waited, and deliberately include mid-forward
// agents whose swept box can graze a wall corner.
void boundary_heavy_fuzz() {
    const unsigned kSeed = 0xB0117A11u;
    std::fprintf(stderr, "[redteam_obstacles] fuzz seed = 0x%x\n", kSeed);
    std::mt19937 rng(kSeed);

    const int kIters = 6000;
    long long ran = 0;
    for (int it = 0; it < kIters; ++it) {
        // Rotate grid shapes so 1-wide corridors (both axes), squares, and thin
        // slabs all appear; the edge is never far from any cell.
        const int shape = it % 5;
        int R, C, density;
        switch (shape) {
            case 0: R = 1; C = 8; density = 25; break;   // horizontal corridor
            case 1: R = 8; C = 1; density = 25; break;   // vertical corridor
            case 2: R = 2; C = 6; density = 30; break;   // thin slab
            case 3: R = 3; C = 3; density = 22; break;   // tiny square
            default: R = 5; C = 5; density = 33; break;  // dense square
        }
        std::string body;
        for (int r = 0; r < R; ++r) {
            for (int c = 0; c < C; ++c)
                body += (static_cast<int>(rng() % 100) < density) ? '@' : '.';
            body += '\n';
        }
        Grid g = make_grid(body, R, C, "/tmp/atlas_redteam_fuzz.map");
        atlas::GridView gv{g.rows, g.cols, &g.map};

        // Collect free cells; bail if too few for a meaningful contest.
        std::vector<int> freecells;
        for (int i = 0; i < R * C; ++i)
            if (g.map[i] == 0) freecells.push_back(i);
        if (freecells.size() < 2) continue;

        const int want =
            1 + static_cast<int>(rng() % std::min<std::size_t>(4, freecells.size()));
        std::vector<State> prev;
        std::vector<atlas::AgentState> aprev;
        std::vector<atlas::BoxMotion> placed;

        for (int a = 0; a < want; ++a) {
            const int loc = freecells[rng() % freecells.size()];
            const int ori = static_cast<int>(rng() % 4);
            const int cmax = 1 + static_cast<int>(rng() % 3);
            const int cc = static_cast<int>(rng() % cmax);
            Action cur = Action::NA;
            if (cc > 0) {
                const Action opts[3] = {Action::FW, Action::CR, Action::CCR};
                cur = opts[rng() % 3];
            }
            State s = build({loc, ori, cmax, cc, cur});
            atlas::AgentState as = to_atlas(s);
            const atlas::BoxMotion box =
                atlas::current_box(as, C, atlas::AgentSize{1.0f});
            if (!atlas::motion_swept_bounds_valid(box, R, C)) continue;
            if (atlas::motion_hits_hard_obstacle(box, gv)) continue;
            bool clash = false;
            for (const atlas::BoxMotion& p : placed)
                if (atlas::moving_boxes_collide(box, p)) clash = true;
            if (clash) continue;
            prev.push_back(s);
            aprev.push_back(as);
            placed.push_back(box);
        }
        if (prev.empty()) continue;

        std::vector<Action> requested(prev.size());
        const Action ropts[4] = {Action::FW, Action::CR, Action::CCR, Action::W};
        for (std::size_t i = 0; i < prev.size(); ++i)
            requested[i] = ropts[rng() % 4];

        if (check("fuzz", g, prev, requested)) ++ran;
    }
    std::fprintf(stderr, "[redteam_obstacles] fuzz %lld/%d configs ran\n", ran,
                 kIters);
}

}  // namespace

int main() {
    // Tiny open grids: every boundary cell and corner, all four facings.
    exhaustive_single_agent("1x1", {"."});
    exhaustive_single_agent("1x2", {".."});
    exhaustive_single_agent("2x1", {".", "."});
    exhaustive_single_agent("1x3", {"..."});
    exhaustive_single_agent("3x1", {".", ".", "."});
    exhaustive_single_agent("2x2", {"..", ".."});
    exhaustive_single_agent("2x3", {"...", "..."});
    exhaustive_single_agent("3x3", {"...", "...", "..."});
    exhaustive_single_agent("1x5", {"....."});

    // Tiny grids with walls: forwards into walls, along wall edges, wall corners.
    exhaustive_single_agent("2x2_tl_wall", {"@.", ".."});
    exhaustive_single_agent("2x2_br_wall", {"..", ".@"});
    exhaustive_single_agent("3x3_center_wall", {"...", ".@.", "..."});
    exhaustive_single_agent("3x3_corners", {"@.@", "...", "@.@"});
    exhaustive_single_agent("3x3_diag", {"@..", ".@.", "..@"});
    exhaustive_single_agent("1x5_wallcap", {"....@"});
    exhaustive_single_agent("1x5_wallmid", {"..@.."});
    exhaustive_single_agent("5x1_wallmid", {".", ".", "@", ".", "."});

    corridor_train_into_wall_cap();
    corridor_headon_between_walls();
    corner_perpendicular_clip();
    walled_pocket();

    boundary_heavy_fuzz();

    std::printf(
        "redteam_obstacles: %lld configs compared, %lld illegal-starts skipped, "
        "%lld boundary-FW->W, %lld edge-wrap-FW accepted\n",
        g_compared, g_skipped_illegal_start, g_boundary_forward_rejected,
        g_wrap_forward_accepted);
    return 0;
}

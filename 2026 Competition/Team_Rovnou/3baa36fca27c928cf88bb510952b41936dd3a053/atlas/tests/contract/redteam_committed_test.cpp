// ADVERSARIAL differential test -- committed-action lens.
//
// resolution_parity_test already fuzzes the DECIDED action vector, but it never
// looks at the states the resolver RETURNS. Committed-action semantics live
// entirely in those states: an agent mid-FW/CR/CCR at counter in (0, maxCount)
// ignores every command but W, and a committed agent forced (or commanded) to W
// must PAUSE -- its counter does not advance. A kernel could decide the right
// action yet still produce the wrong next State (advance a paused counter, drop
// a committed current_action, mis-wrap a CCR orientation) and every existing
// atlas test would stay green.
//
// So this file compares atlas::resolve's decided_states, field for field, with
// ActionModelWithRotate::step's returned next_states, concentrating the fleets
// on committed agents (large maxCount so count == maxCount-1 -- the completing
// tick -- is hit often) and on the delay path where a mid-action agent is forced
// to W by a neighbour. It also drives atlas::certify through the same lens: the
// certified batch must be accepted by the real simulator verbatim, with zero
// forced waits, and yield identical states.
//
// Ground truth is the simulator. A disagreement is a kernel bug, never a test to
// relax.
#include <cassert>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

#include "../../exec/certificate.h"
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

int fail_count = 0;

// Compares one simulator next State against one atlas decided AgentState across
// every field the committed semantics touch. Returns true on a mismatch and
// prints the offending fleet member; the caller decides whether to abort.
bool state_mismatch(const char* label, std::size_t i, const State& sim,
                    const atlas::AgentState& atl) {
    const int sim_act = static_cast<int>(sim.current_action);
    const int atl_act = static_cast<int>(atl.current_action);
    const bool bad = sim.location != atl.location ||
                     sim.orientation != atl.orientation ||
                     sim.counter.count != atl.counter_count ||
                     sim.counter.maxCount != atl.counter_max ||
                     sim_act != atl_act;
    if (bad) {
        std::fprintf(stderr,
                     "STATE MISMATCH [%s] agent %zu:\n"
                     "  sim   loc=%d ori=%d cnt=%d/%d act=%d\n"
                     "  atlas loc=%d ori=%d cnt=%d/%d act=%d\n",
                     label, i, sim.location, sim.orientation, sim.counter.count,
                     sim.counter.maxCount, sim_act, atl.location, atl.orientation,
                     atl.counter_count, atl.counter_max, atl_act);
        ++fail_count;
    }
    return bad;
}

// Runs both resolvers and asserts decided action AND every resulting state field
// agree. `prev` must be a valid (pairwise non-overlapping, on-map) fleet.
void expect_full_match(const char* label, const std::string& body, int rows,
                       int cols, const std::vector<State>& prev,
                       const std::vector<Action>& requested) {
    Grid g = make_grid(body, rows, cols, "/tmp/atlas_redteam_committed.map");
    ActionModelWithRotate m(g, 1.0f);
    const Decision d = official_step(m, prev, requested);

    std::vector<atlas::AgentState> aprev;
    std::vector<atlas::Act> areq;
    for (const State& s : prev) aprev.push_back(to_atlas(s));
    for (Action a : requested) areq.push_back(to_atlas(a));

    atlas::GridView gv{g.rows, g.cols, &g.map};
    const atlas::KernelResult r = atlas::resolve(gv, aprev, areq, atlas::AgentSize{1.0f});

    for (std::size_t i = 0; i < prev.size(); ++i) {
        const int sim = static_cast<int>(d.decided[i]);
        const int atl = static_cast<int>(r.decided[i]);
        if (sim != atl) {
            std::fprintf(stderr, "DECIDE MISMATCH [%s] agent %zu: sim=%d atlas=%d\n",
                         label, i, sim, atl);
            ++fail_count;
        }
        state_mismatch(label, i, d.next[i], r.decided_states[i]);
    }
}

const std::string kOpen3x6 = "......\n......\n......\n";
const std::string kRow = "..........\n";

// --- committed-action hand scenarios --------------------------------------- #

// A mid-CR agent commanded W must PAUSE: counter frozen, current_action kept.
// Any non-W command must CONTINUE the rotation, not switch to the command.
void mid_cr_commit_pause_vs_continue() {
    expect_full_match("mid_cr_W_pause", kOpen3x6, 3, 6,
                      {state_midaction(0, 0, 3, Action::CR, 1)}, {Action::W});
    expect_full_match("mid_cr_FW_continues", kOpen3x6, 3, 6,
                      {state_midaction(0, 0, 3, Action::CR, 1)}, {Action::FW});
    expect_full_match("mid_ccr_W_pause", kOpen3x6, 3, 6,
                      {state_midaction(0, 0, 3, Action::CCR, 1)}, {Action::CR});
}

// The completing tick: count == maxCount-1. The action finishes THIS tick, so the
// counter wraps to 0, current_action becomes NA, and loc/ori commit. Exercised
// for FW, CR and the CCR orientation-wrap (east -> north).
void completing_tick_all_actions() {
    expect_full_match("fw_complete", kOpen3x6, 3, 6,
                      {state_midaction(0, 0, 3, Action::FW, 2)}, {Action::W});
    // W would pause a committed action, so the FW above stays mid-flight; command
    // FW instead to let it complete.
    expect_full_match("fw_complete_go", kOpen3x6, 3, 6,
                      {state_midaction(0, 0, 3, Action::FW, 2)}, {Action::FW});
    expect_full_match("cr_complete", kOpen3x6, 3, 6,
                      {state_midaction(0, 0, 3, Action::CR, 2)}, {Action::CR});
    // CCR from east(0): completing wraps orientation to north(3).
    expect_full_match("ccr_wrap_complete", kOpen3x6, 3, 6,
                      {state_midaction(7, 0, 2, Action::CCR, 1)}, {Action::CCR});
}

// A committed mid-FW leader one tick from vacating its cell; its follower asks to
// enter. The follower must advance while the leader completes, and BOTH resulting
// states must be exact (leader wraps to NA at the new cell, follower mid-flight).
void committed_leader_completing_follower_enters() {
    expect_full_match("commit_leader_complete_follower", kRow, 1, 10,
                      {state_midaction(1, 0, 3, Action::FW, 2), state_at(0, 0, 3)},
                      {Action::FW, Action::FW});
    // And with the leader only 1/3 out (already pinned for decision elsewhere) --
    // here we additionally pin the returned states.
    expect_full_match("commit_leader_paused_follower", kRow, 1, 10,
                      {state_midaction(1, 0, 3, Action::FW, 1), state_at(0, 0, 3)},
                      {Action::W, Action::FW});
}

// Delay path: two committed mid-FW agents in a head-on swap. Each is 1/3 out of
// its cell (boxes [0.33,1.33] and [1.67,2.67] -- a clean gap, so the input is
// valid), but their completions would collide. The cycle veto forces BOTH to W,
// and because both are committed a forced W must PAUSE them (counter stays at 1,
// current_action stays FW), not reset. This is the exact "forced to W while
// mid-action" case, and it is where a naive kernel would wrongly zero the counter
// or drop the committed action.
void committed_headon_both_pause() {
    expect_full_match("committed_headon_pause", kOpen3x6, 3, 6,
                      {state_midaction(0, 0, 3, Action::FW, 1),
                       state_midaction(2, 2, 3, Action::FW, 1)},
                      {Action::FW, Action::FW});
}

// A same-direction column of committed mid-FW agents, each at a different phase,
// all advance together and each resulting state must be exact.
void committed_train_mixed_phase() {
    expect_full_match("commit_train_phase", kRow, 1, 10,
                      {state_midaction(0, 0, 3, Action::FW, 2),
                       state_midaction(1, 0, 3, Action::FW, 2),
                       state_midaction(2, 0, 3, Action::FW, 2)},
                      {Action::FW, Action::FW, Action::FW});
}

// --- committed-heavy fuzz (decided AND states) ----------------------------- #

bool box_ok_against(const atlas::BoxMotion& box,
                    const std::vector<atlas::BoxMotion>& placed,
                    const atlas::GridView& gv) {
    if (!atlas::motion_swept_bounds_valid(box, gv.rows, gv.cols)) return false;
    if (atlas::motion_hits_hard_obstacle(box, gv)) return false;
    for (const atlas::BoxMotion& p : placed)
        if (atlas::moving_boxes_collide(box, p)) return false;
    return true;
}

// Unlike resolution_parity's fuzz this (a) forces most agents to be committed,
// (b) uses maxCount up to 5 so the completing tick is common, (c) compares the
// returned states, and (d) certifies the batch and re-checks the certified run.
void committed_fuzz() {
    const unsigned kSeed = 0xC0117EDu;
    std::fprintf(stderr, "[redteam_committed] fuzz seed = 0x%x\n", kSeed);
    std::mt19937 rng(kSeed);

    const int rows = 10, cols = 10;
    const int kIters = 4000;
    int committed_agents = 0, completing_agents = 0, forced_waits = 0;

    for (int it = 0; it < kIters; ++it) {
        std::string body;
        std::vector<int> map(rows * cols, 0);
        for (int r = 0; r < rows; ++r) {
            for (int c = 0; c < cols; ++c) {
                const bool wall = (rng() % 100) < 10;
                map[r * cols + c] = wall ? 1 : 0;
                body += wall ? '@' : '.';
            }
            body += '\n';
        }
        Grid g = make_grid(body, rows, cols, "/tmp/atlas_redteam_fuzz.map");
        atlas::GridView gv{g.rows, g.cols, &g.map};

        const int want = 2 + static_cast<int>(rng() % 11);
        std::vector<State> prev;
        std::vector<atlas::AgentState> aprev;
        std::vector<atlas::BoxMotion> placed;

        int attempts = 0;
        while (static_cast<int>(prev.size()) < want && attempts < 400) {
            ++attempts;
            const int loc = static_cast<int>(rng() % (rows * cols));
            if (g.map[loc] != 0) continue;
            const int ori = static_cast<int>(rng() % 4);
            const int cmax = 2 + static_cast<int>(rng() % 4);  // 2..5
            // Bias hard toward committed: 80% of agents carry an in-progress
            // action, and among those the completing phase (count==cmax-1) is
            // sampled explicitly a third of the time.
            int ccount = 0;
            Action cur = Action::NA;
            if ((rng() % 100) < 80) {
                if ((rng() % 3) == 0)
                    ccount = cmax - 1;  // the completing tick
                else
                    ccount = 1 + static_cast<int>(rng() % (cmax - 1));  // 1..cmax-1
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
            if (cur != Action::NA) ++committed_agents;
            if (cur != Action::NA && ccount == cmax - 1) ++completing_agents;
        }
        if (prev.empty()) continue;

        std::vector<Action> requested(prev.size());
        std::vector<atlas::Act> areq(prev.size());
        const Action ropts[4] = {Action::FW, Action::CR, Action::CCR, Action::W};
        for (std::size_t i = 0; i < prev.size(); ++i) {
            requested[i] = ropts[rng() % 4];
            areq[i] = to_atlas(requested[i]);
        }

        ActionModelWithRotate m(g, 1.0f);
        const Decision d = official_step(m, prev, requested);
        const atlas::KernelResult r = atlas::resolve(gv, aprev, areq, atlas::AgentSize{1.0f});

        char label[64];
        std::snprintf(label, sizeof(label), "fuzz#%d", it);
        for (std::size_t i = 0; i < prev.size(); ++i) {
            const int sim = static_cast<int>(d.decided[i]);
            const int atl = static_cast<int>(r.decided[i]);
            if (sim != atl) {
                std::fprintf(stderr, "DECIDE MISMATCH [%s] agent %zu sim=%d atlas=%d\n",
                             label, i, sim, atl);
                ++fail_count;
            }
            if (d.waited[i]) ++forced_waits;
            state_mismatch(label, i, d.next[i], r.decided_states[i]);
        }
        if (fail_count > 0) {
            std::fprintf(stderr, "aborting fuzz at iter %d after first mismatch\n", it);
            return;
        }

        // Certificate lens: the certified batch must be accepted verbatim by the
        // REAL simulator with zero forced waits, and yield states matching the
        // kernel. This is the "forced to W while a neighbour is mid-action" path.
        const atlas::Certificate cert =
            atlas::certify(gv, aprev, areq, atlas::AgentSize{1.0f});
        std::vector<Action> cert_req(prev.size());
        for (std::size_t i = 0; i < prev.size(); ++i)
            cert_req[i] = static_cast<Action>(static_cast<int>(cert.certified[i]));
        ActionModelWithRotate mc(g, 1.0f);
        const Decision dc = official_step(mc, prev, cert_req);
        for (std::size_t i = 0; i < prev.size(); ++i) {
            if (dc.waited[i]) {
                std::fprintf(stderr,
                             "CERT MISMATCH [%s] agent %zu: simulator forced a wait "
                             "on a certified (supposedly self-consistent) batch\n",
                             label, i);
                ++fail_count;
            }
            if (static_cast<int>(dc.decided[i]) !=
                static_cast<int>(cert.certified[i])) {
                std::fprintf(stderr,
                             "CERT DECIDE MISMATCH [%s] agent %zu sim=%d cert=%d\n",
                             label, i, static_cast<int>(dc.decided[i]),
                             static_cast<int>(cert.certified[i]));
                ++fail_count;
            }
            state_mismatch(label, i, dc.next[i], cert.final_result.decided_states[i]);
        }
        if (fail_count > 0) {
            std::fprintf(stderr, "aborting fuzz (certificate) at iter %d\n", it);
            return;
        }
    }
    std::fprintf(stderr,
                 "[redteam_committed] %d iters OK; committed=%d completing=%d "
                 "forced_waits=%d\n",
                 kIters, committed_agents, completing_agents, forced_waits);
}

}  // namespace

int main() {
    mid_cr_commit_pause_vs_continue();
    completing_tick_all_actions();
    committed_leader_completing_follower_enters();
    committed_headon_both_pause();
    committed_train_mixed_phase();
    committed_fuzz();

    if (fail_count > 0) {
        std::fprintf(stderr, "redteam_committed: %d MISMATCH(es) -- PARITY BROKEN\n",
                     fail_count);
        assert(false && "atlas kernel disagreed with the simulator (committed lens)");
    }
    return 0;
}

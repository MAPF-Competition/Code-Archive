// Framework-free unit suite for the staged queue and the production command core
// (A0 slice node E1; EXECUTOR.md 2.2/2.3, 5.2, 6.1-6.2). Compiles with the unit
// flags (stdlib + atlas headers under -I<atlas> only); it reaches NO framework
// header. The differential proof against the official simulator lives in the
// contract test; this file pins the framework-free mechanics.
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "core/orientation.h"
#include "exec/executor_core.h"
#include "exec/staged_queue.h"
#include "geom/action_tube.h"

using atlas::Act;
using atlas::AgentSize;
using atlas::ExecutorCore;
using atlas::GridView;
using atlas::RobotState;
using atlas::RouteAction;
using atlas::StagedEntry;
using atlas::StagedQueue;
using atlas::TickCommand;
using atlas::TubeState;

namespace {

int g_checks = 0;
void check(bool ok, const char* what) {
    if (!ok) {
        std::fprintf(stderr, "staged_queue_test: FAILED: %s\n", what);
        std::abort();
    }
    ++g_checks;
}

std::vector<StagedEntry> motions(std::initializer_list<Act> as) {
    std::vector<StagedEntry> v;
    for (Act a : as) v.push_back(StagedEntry::motion(a));
    return v;
}

// --- 1. normalized prefix + a residual motion may not be skipped ---------------
void prefix_and_no_skip() {
    const std::vector<StagedEntry> old = motions({Act::FW, Act::CR});
    const std::vector<RouteAction> plan = {RouteAction::motion(Act::FW),
                                           RouteAction::wait_hint(),
                                           RouteAction::motion(Act::CCR)};
    const StagedQueue q = StagedQueue::build(old, plan, 0);

    check(q.normalized() ==
              (std::vector<Act>{Act::FW, Act::CR, Act::FW, Act::CCR}),
          "built spatial sequence is old-motions ++ new-motions (W hint dropped)");
    check(atlas::is_normalized_prefix(old, plan, q.entries()),
          "built queue satisfies the protected prefix predicate");
    check(!q.empty() && q.front().action() == Act::FW,
          "front is the first residual motion");

    // A candidate that SKIPS the residual to stage a newer motion is rejected.
    const std::vector<StagedEntry> skipper = motions({Act::CCR});
    check(!atlas::is_normalized_prefix(old, plan, skipper),
          "skipping the residual is not a normalized prefix");
    // A candidate that REORDERS the residual is rejected.
    const std::vector<StagedEntry> reorder = motions({Act::CR, Act::FW});
    check(!atlas::is_normalized_prefix(old, plan, reorder),
          "reordering the residual is not a normalized prefix");
    // A candidate LONGER than old ++ new is rejected.
    const std::vector<StagedEntry> too_long =
        motions({Act::FW, Act::CR, Act::FW, Act::CCR, Act::FW});
    check(!atlas::is_normalized_prefix(old, plan, too_long),
          "a candidate longer than old ++ new is not a prefix");
}

// --- 2. W/NA hints vs a deliberately staged W ---------------------------------
void wait_hints_and_staged_wait_distinct() {
    // Planner W hints add no spatial edge and are not staged.
    const std::vector<RouteAction> plan = {RouteAction::motion(Act::FW),
                                           RouteAction::wait_hint(),
                                           RouteAction::motion(Act::FW)};
    const StagedQueue q = StagedQueue::build({}, plan, 0);
    check(q.normalized() == (std::vector<Act>{Act::FW, Act::FW}),
          "a planner W hint is not a spatial edge");
    check(q.size() == 2, "planner W hints are not staged as queue entries");

    // A deliberately staged W is ONE wait entry, type-distinct from a paused
    // motion (StagedEntry::wait vs StagedEntry::motion) -- core/action.h makes
    // them non-interconvertible.
    const StagedEntry staged_wait = StagedEntry::wait();
    const StagedEntry paused_motion = StagedEntry::motion(Act::FW);
    check(staged_wait.is_wait() && !staged_wait.is_motion() &&
              staged_wait.action() == Act::W,
          "a staged W is a wait entry carrying Act::W");
    check(paused_motion.is_motion() && !paused_motion.is_wait(),
          "a paused motion is a motion entry, not a wait");

    // The staged W occupies a queue slot but contributes no spatial edge.
    const std::vector<StagedEntry> with_wait = {StagedEntry::motion(Act::FW),
                                                StagedEntry::wait(),
                                                StagedEntry::motion(Act::CR)};
    check(atlas::normalize(with_wait) == (std::vector<Act>{Act::FW, Act::CR}),
          "normalize strips a deliberately staged W");
    const StagedQueue sq(with_wait);
    check(sq.size() == 3, "the staged W still occupies a queue slot");
    check(sq.front().is_motion(),
          "the front of that queue is the motion, not the staged W");
}

// --- 3. queue advances only on OBSERVED completion, across d=3 and d=10 --------
void advance_only_on_completion() {
    for (int d : {3, 10}) {
        StagedQueue q(motions({Act::FW, Act::CR}));
        TubeState s;
        s.location = 10;
        s.orientation = atlas::kEast;
        s.counter_max = d;
        s.counter_count = 0;
        s.current_action = Act::NA;
        s.timestep = 0;
        const int cols = 100;  // wide grid so an east FW is always legal

        for (int tick = 1; tick <= d; ++tick) {
            const TubeState next = atlas::next_state(s, Act::FW, cols);
            const StagedQueue advanced = q.advance_on_completion(
                s.location, s.orientation, next.location, next.orientation,
                Act::FW);
            if (tick < d) {
                check(!advanced.empty() && advanced.front().action() == Act::FW &&
                          advanced.size() == 2,
                      "mid-FW: GO began the forward but the front is unchanged");
            } else {
                check(advanced.size() == 1 && advanced.front().action() == Act::CR,
                      "FW completion (cell changed) advances the front to CR");
            }
            q = advanced;
            s = next;
        }
    }

    // A staged W advances on exactly one actual wait tick, and NOT on a
    // stationary non-wait observation.
    StagedQueue wq(std::vector<StagedEntry>{StagedEntry::wait(),
                                            StagedEntry::motion(Act::FW)});
    const StagedQueue not_yet =
        wq.advance_on_completion(4, atlas::kEast, 4, atlas::kEast, Act::CR);
    check(not_yet.size() == 2, "a staged W is not consumed without an actual wait");
    const StagedQueue consumed =
        wq.advance_on_completion(4, atlas::kEast, 4, atlas::kEast, Act::W);
    check(consumed.size() == 1 && consumed.front().action() == Act::FW,
          "a staged W is consumed by exactly one actual wait tick");
}

// --- 4. a committed robot's front must equal its committed action --------------
void mid_action_front_matches_commit() {
    const RobotState committed_fw(0, 10, atlas::kEast, Act::FW, 1, 3, 0, 0, false,
                                  0);
    const RobotState committed_cr(1, 10, atlas::kEast, Act::CR, 2, 3, 0, 0, false,
                                  0);
    const RobotState boundary(2, 10, atlas::kEast, Act::NA, 0, 3, 0, 0, false, 0);

    const StagedQueue front_fw(motions({Act::FW, Act::CR}));
    const StagedQueue front_cr(motions({Act::CR}));
    const StagedQueue empty;

    check(front_fw.front_matches_commit(committed_fw),
          "committed FW with front FW matches");
    check(!front_cr.front_matches_commit(committed_fw),
          "committed FW with front CR does NOT match");
    check(!empty.front_matches_commit(committed_fw),
          "committed FW with an empty queue does NOT match");
    check(front_cr.front_matches_commit(committed_cr),
          "committed CR with front CR matches");
    check(empty.front_matches_commit(boundary),
          "a boundary robot has no commitment to match (empty ok)");
    check(front_cr.front_matches_commit(boundary),
          "a boundary robot may hold any front");
}

// --- 5. empty queue and known delay both yield STOP; a free FW yields GO -------
void empty_delay_and_go() {
    const int rows = 1, cols = 7;
    const std::vector<int> map(rows * cols, 0);
    const GridView gv{rows, cols, &map};

    const std::vector<RobotState> states = {
        RobotState(0, 0, atlas::kEast, Act::NA, 0, 3, 0, 0, false, 0),  // empty q
        RobotState(1, 3, atlas::kEast, Act::NA, 0, 3, 0, 0, true, 0),   // delayed
        RobotState(2, 5, atlas::kEast, Act::NA, 0, 3, 0, 0, false, 0),  // free FW
    };
    const std::vector<StagedQueue> queues = {
        StagedQueue(),                       // empty
        StagedQueue(motions({Act::FW})),     // delayed robot wants FW
        StagedQueue(motions({Act::FW})),     // boundary robot, target free
    };

    ExecutorCore ex(gv, AgentSize{1.0f}, 3, 0);
    std::vector<TickCommand> out;
    ex.next_command(states, queues, out);

    check(out.size() == 3, "exactly N commands returned");
    check(out[0] == TickCommand::STOP, "empty queue -> STOP");
    check(out[1] == TickCommand::STOP, "known delay -> STOP");
    check(out[2] == TickCommand::GO, "boundary robot with a free FW target -> GO");

    // The emergency tier is preallocated all-STOP.
    std::vector<TickCommand> emerg;
    ex.emergency_all_stop(emerg);
    check(emerg.size() == 3 && emerg[0] == TickCommand::STOP &&
              emerg[1] == TickCommand::STOP && emerg[2] == TickCommand::STOP,
          "emergency path returns all-STOP");
}

// --- 6. tail trim and legal append --------------------------------------------
void tail_trim_and_legal_append() {
    // Legal append: the residual is preserved and the new plan is appended.
    const std::vector<StagedEntry> old1 = motions({Act::FW});
    const std::vector<RouteAction> new1 = {RouteAction::motion(Act::CR),
                                           RouteAction::motion(Act::FW)};
    const StagedQueue q1 = StagedQueue::build(old1, new1, 0);
    check(q1.normalized() == (std::vector<Act>{Act::FW, Act::CR, Act::FW}),
          "legal append: old residual then new motions");
    check(q1.front().action() == Act::FW, "append keeps the residual front");
    check(atlas::is_normalized_prefix(old1, new1, q1.entries()),
          "the appended queue is a normalized prefix");

    // Tail trim: a coverage cap truncates the tail (dropping the residual's last
    // motion and the new motion), still a valid prefix.
    const std::vector<StagedEntry> old2 =
        motions({Act::FW, Act::CR, Act::FW});
    const std::vector<RouteAction> new2 = {RouteAction::motion(Act::CCR)};
    const StagedQueue q2 = StagedQueue::build(old2, new2, 2);
    check(q2.normalized() == (std::vector<Act>{Act::FW, Act::CR}),
          "coverage cap of 2 trims to the first two motions");
    check(atlas::is_normalized_prefix(old2, new2, q2.entries()),
          "the trimmed queue is still a normalized prefix");

    // Cap applied while appending the new plan.
    const std::vector<StagedEntry> old3 = motions({Act::FW});
    const std::vector<RouteAction> new3 = {RouteAction::motion(Act::CR),
                                           RouteAction::motion(Act::CCR),
                                           RouteAction::motion(Act::FW)};
    const StagedQueue q3 = StagedQueue::build(old3, new3, 2);
    check(q3.normalized() == (std::vector<Act>{Act::FW, Act::CR}),
          "cap stops the append at two motions");
}

}  // namespace

int main() {
    prefix_and_no_skip();
    wait_hints_and_staged_wait_distinct();
    advance_only_on_completion();
    mid_action_front_matches_commit();
    empty_delay_and_go();
    tail_trim_and_legal_append();
    std::printf("staged_queue_test: OK (%d checks)\n", g_checks);
    return 0;
}

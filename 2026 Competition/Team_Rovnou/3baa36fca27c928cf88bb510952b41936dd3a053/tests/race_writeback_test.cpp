#include <cassert>
#include <cstring>
#include <unordered_map>
#include <vector>

#include "../src/dp_fork/flow.h"
#include "../src/dp_fork/pibt.h"
#include "../src/dp_fork/race_writeback.h"

namespace RW = DPFork::RaceWriteback;

static SharedEnvironment make_env() {
    SharedEnvironment env;
    env.rows = 2;
    env.cols = 3;
    env.map.assign(6, 0);
    env.num_of_agents = 1;
    env.curr_timestep = 0;
    env.system_timestep = 0;
    env.curr_states = {State(0, 0, 0)};
    env.start_states = env.curr_states;
    env.system_states = env.curr_states;
    env.goal_locations = {{{5, 0}}};
    DefaultPlanner::init_neighbor(&env);
    return env;
}

static void test_reaches_task_truncates_at_goal() {
    SharedEnvironment env = make_env();
    const std::vector<Action> block = {
        Action::CR, Action::FW, Action::CCR, Action::FW, Action::FW, Action::W};
    const RW::BuildResult r = RW::build_task_ending_traj(
        &env, State(0, 0, 0), block, /*goal=*/5, {0, 1, 2, 5});

    assert(r.status == RW::BuildStatus::Built);
    assert((r.traj == std::vector<int>{0, 3, 4, 5}));
}

static void test_joins_incumbent_tail() {
    SharedEnvironment env = make_env();
    const std::vector<Action> block = {
        Action::CR, Action::FW, Action::CCR, Action::FW};
    const RW::BuildResult r = RW::build_task_ending_traj(
        &env, State(0, 0, 0), block, /*goal=*/5, {0, 1, 4, 5});

    assert(r.status == RW::BuildStatus::Built);
    assert((r.traj == std::vector<int>{0, 3, 4, 5}));
}

static void test_unjoined_prefix_is_skipped() {
    SharedEnvironment env = make_env();
    const std::vector<Action> block = {
        Action::CR, Action::FW, Action::CCR, Action::FW};
    const RW::BuildResult r = RW::build_task_ending_traj(
        &env, State(0, 0, 0), block, /*goal=*/2, {0, 1, 2});

    assert(r.status == RW::BuildStatus::SkippedNoJoin);
    assert(r.traj.empty());
}

static void test_apply_updates_flow_and_dist2path_label() {
    SharedEnvironment env = make_env();
    std::unordered_map<int, DefaultPlanner::HeuristicTable> heuristics;
    DefaultPlanner::Neighbors neighbors = DefaultPlanner::global_neighbors;
    DefaultPlanner::TrajLNS lns(&env, heuristics, neighbors);
    lns.tasks[0] = 5;
    lns.trajs[0] = {0, 1, 4, 5};
    DPFork::add_traj(lns, 0);
    DPFork::update_dist_2_path(lns, 0);

    const int old_label = lns.traj_dists[0].label;
    assert(lns.flow[0].d[0] == 1);
    assert(lns.flow[3].d[0] == 0);

    const std::vector<std::vector<Action>> candidate = {{
        Action::CR, Action::FW, Action::CCR, Action::FW}};
    const RW::ApplyStats stats = RW::apply_traj_writeback(
        lns, &env, env.curr_states, candidate);

    assert(stats.written == 1);
    assert(stats.d2p_rebuilt == 1);
    assert((lns.trajs[0] == std::vector<int>{0, 3, 4, 5}));
    assert(lns.flow[0].d[0] == 0);
    assert(lns.flow[3].d[0] == 1);
    assert(lns.traj_dists[0].label == old_label + 1);
}

static void test_commit_arm_persists_action_suffix() {
    SharedEnvironment env = make_env();
    const std::vector<std::vector<Action>> candidate = {{
        Action::CR, Action::FW, Action::CCR}};
    const RW::CommitStats stored =
        RW::apply_commit_writeback(&env, env.curr_states, candidate);
    assert(stored.supported);
    assert(stored.active);
    assert(stored.written == 1);
    assert(stored.horizon == 3);
    assert(std::strcmp(stored.reason, "stored") == 0);

    bool valid = true;
    env.system_timestep = 1;
    env.curr_states[0] =
        RW::replay_one(&env, State(0, 0, 0), Action::CR, &valid);
    assert(valid);
    std::vector<std::vector<Action>> incumbent = {{
        Action::W, Action::W}};
    const RW::CommitStats applied =
        RW::apply_committed_actions(&env, incumbent);
    assert(applied.supported);
    assert(applied.active);
    assert(applied.written == 1);
    assert(applied.age == 1);
    assert(std::strcmp(applied.reason, "applied") == 0);
    assert((incumbent[0] == std::vector<Action>{Action::FW, Action::CCR}));
}

int main() {
    test_reaches_task_truncates_at_goal();
    test_joins_incumbent_tail();
    test_unjoined_prefix_is_skipped();
    test_apply_updates_flow_and_dist2path_label();
    test_commit_arm_persists_action_suffix();
    return 0;
}

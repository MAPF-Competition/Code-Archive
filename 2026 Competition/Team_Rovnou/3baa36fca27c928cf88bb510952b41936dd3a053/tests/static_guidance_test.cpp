// TDD for S0a static guide bake plumbing:
//   - .w artifact v1 round-trip and corrupt-load rejection
//   - base_flow stays separate from TrajLNS::flow live add/remove updates
//   - flow reads are saturated base+live accessors, not copied arrays
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "SharedEnv.h"
#include "TrajLNS.h"
#include "../src/dp_fork/flow.h"
#include "../src/dp_fork/planner_cap.h"
#include "../src/dp_fork/static_guidance.h"

namespace {

SharedEnvironment make_env() {
    SharedEnvironment env;
    env.rows = 2;
    env.cols = 3;
    env.map.assign(6, 0);
    env.num_of_agents = 1;
    env.curr_states = {State(0, 0, 0)};
    env.start_states = env.curr_states;
    env.system_states = env.curr_states;
    env.goal_locations = {{{2, 0}}};
    return env;
}

DefaultPlanner::Int4 flow4(int a, int b, int c, int d) {
    return DefaultPlanner::Int4{{a, b, c, d}};
}

std::string temp_path(const char* suffix) {
    return std::string("/tmp/lorr_static_guidance_") + suffix + ".w";
}

void test_artifact_round_trip_and_rejects_corruption() {
    SharedEnvironment env = make_env();
    std::vector<DefaultPlanner::Int4> field = {
        flow4(1, 2, 3, 4),
        flow4(5, 6, 7, 8),
        flow4(9, 10, 11, 12),
        flow4(13, 14, 15, 16),
        flow4(17, 18, 19, 20),
        flow4(21, 22, 23, 24),
    };
    const std::string path = temp_path("round_trip");

    DPFork::StaticGuide::SaveResult saved =
        DPFork::StaticGuide::save_artifact(path, env, field, /*active_bucket=*/7);
    assert(saved.ok);

    DPFork::StaticGuide::LoadResult loaded =
        DPFork::StaticGuide::load_artifact(path, env);
    assert(loaded.ok);
    assert(loaded.active_bucket == 7);
    assert(loaded.field.size() == field.size());
    for (std::size_t i = 0; i < field.size(); ++i) {
        for (int d = 0; d < 4; ++d) assert(loaded.field[i].d[d] == field[i].d[d]);
    }

    const std::string corrupt = temp_path("bad_magic");
    {
        std::ifstream in(path, std::ios::binary);
        std::ofstream out(corrupt, std::ios::binary);
        out << in.rdbuf();
    }
    {
        std::fstream io(corrupt, std::ios::binary | std::ios::in | std::ios::out);
        char bad = 'X';
        io.seekp(0);
        io.write(&bad, 1);
    }
    DPFork::StaticGuide::LoadResult rejected =
        DPFork::StaticGuide::load_artifact(corrupt, env);
    assert(!rejected.ok);
    assert(!rejected.active);

    const std::string bad_shape = temp_path("bad_shape");
    {
        std::ifstream in(path, std::ios::binary);
        std::ofstream out(bad_shape, std::ios::binary);
        out << in.rdbuf();
    }
    {
        std::fstream io(bad_shape, std::ios::binary | std::ios::in | std::ios::out);
        const unsigned char wrong_rows[4] = {9, 0, 0, 0};
        io.seekp(8);
        io.write(reinterpret_cast<const char*>(wrong_rows), 4);
    }
    assert(!DPFork::StaticGuide::load_artifact(bad_shape, env).ok);

    const std::string bad_checksum = temp_path("bad_checksum");
    {
        std::ifstream in(path, std::ios::binary);
        std::ofstream out(bad_checksum, std::ios::binary);
        out << in.rdbuf();
    }
    {
        std::fstream io(bad_checksum, std::ios::binary | std::ios::in | std::ios::out);
        char bad = '\x7f';
        io.seekp(8 + 4 * 6 + 1 + 4);
        io.write(&bad, 1);
    }
    assert(!DPFork::StaticGuide::load_artifact(bad_checksum, env).ok);

    const std::string truncated = temp_path("truncated");
    {
        std::ifstream in(path, std::ios::binary);
        std::ofstream out(truncated, std::ios::binary);
        char ch = 0;
        int copied = 0;
        while (copied < 20 && in.get(ch)) {
            out.put(ch);
            ++copied;
        }
    }
    assert(!DPFork::StaticGuide::load_artifact(truncated, env).ok);
}

void test_active_bucket_and_dump_use_post_cap_count() {
    SharedEnvironment env = make_env();
    env.num_of_agents = 4;
    env.curr_states.assign(4, State(0, 0, 0));
    env.start_states = env.curr_states;
    env.system_states = env.curr_states;
    env.goal_locations.assign(4, {{2, 0}});
    assert(DPFork::StaticGuide::active_bucket(env) == 4);

    const std::string path = temp_path("dump_post_cap");
    std::vector<DefaultPlanner::Int4> field(env.map.size(), flow4(0, 0, 0, 0));
    field[1] = flow4(4, 3, 2, 1);
    const DPFork::StaticGuide::SaveResult dumped =
        DPFork::StaticGuide::dump_field(path, env, field);
    assert(dumped.ok);
    const DPFork::StaticGuide::LoadResult loaded =
        DPFork::StaticGuide::load_artifact(path, env);
    assert(loaded.ok);
    assert(loaded.active_bucket == 4);
    assert(loaded.field[1].d[0] == 4);
}

void test_base_flow_is_not_mutated_by_live_flow_updates() {
    SharedEnvironment env = make_env();
    std::unordered_map<int, DefaultPlanner::HeuristicTable> heuristics;
    DefaultPlanner::Neighbors neighbors;
    DefaultPlanner::init_neighbor(&env);
    neighbors = DefaultPlanner::global_neighbors;
    DefaultPlanner::TrajLNS lns(&env, heuristics, neighbors);
    DPFork::StaticGuide::base_flow_store().assign(env.map.size(), flow4(0, 0, 0, 0));
    DPFork::StaticGuide::base_flow_store()[0] = flow4(11, 12, 13, 14);
    const std::vector<DefaultPlanner::Int4> before = DPFork::StaticGuide::base_flow_store();

    lns.trajs[0] = {0, 1, 2};
    DPFork::add_traj(lns, 0);
    DPFork::remove_traj(lns, 0);

    assert(DPFork::StaticGuide::base_flow_store().size() == before.size());
    for (std::size_t i = 0; i < before.size(); ++i) {
        for (int d = 0; d < 4; ++d) assert(DPFork::StaticGuide::base_flow_store()[i].d[d] == before[i].d[d]);
    }
}

// GGO-G1 C5 (docs/GGO_G1_IMPL.md §5.1): flow_at_lambda pure seam, 4 lambdas
// in ONE binary. read = live + round(lam*base/100), int64 clamp once.
void test_flow_at_lambda_arms() {
    DefaultPlanner::Int4 live = flow4(10, 20, 30, 40);
    DefaultPlanner::Int4 base = flow4(4, 8, 100, -60);
    // lambda=100 -> live + base (HEAD identity)
    assert(DPFork::StaticGuide::flow_at_lambda(live, base, 0, 100) == 14);
    assert(DPFork::StaticGuide::flow_at_lambda(live, base, 3, 100) == -20);
    assert(DPFork::StaticGuide::flow_at_lambda(
               live, base, 0, 100, /*include_live=*/false) == 4);
    assert(DPFork::StaticGuide::flow_at_lambda(
               live, base, 3, 100, /*include_live=*/false) == -60);
    // lambda=0 -> pure live (base drops) = incumbent
    assert(DPFork::StaticGuide::flow_at_lambda(live, base, 0, 0) == 10);
    assert(DPFork::StaticGuide::flow_at_lambda(live, base, 2, 0) == 30);
    // lambda=50 -> live + base/2 (truncated toward zero)
    assert(DPFork::StaticGuide::flow_at_lambda(live, base, 0, 50) == 12);  // 10+4*50/100=12
    assert(DPFork::StaticGuide::flow_at_lambda(live, base, 2, 50) == 80);  // 30+100*50/100=80
    // saturation: big base * big lambda clamps once at INT_MAX (C2-N1)
    DefaultPlanner::Int4 big = flow4(1000000000, 0, 0, 0);
    assert(DPFork::StaticGuide::flow_at_lambda(live, big, 0, 400) ==
           2147483647);  // 10 + 1e9*4 clamps
    // default flow_at (lambda_num()==100 unset) == live+base
    assert(DPFork::StaticGuide::flow_at(live, base, 0) == 14);
}

// GGO-G1 C5: deadline_policy 4-state. Static arms keep the FW repair loop;
// arm P differs by suppressing live-flow pricing inside flow_at().
void test_deadline_policy_fw_keep_arm() {
    const auto start = std::chrono::steady_clock::now();
    // arm B: static=on, fw_keep=on -> skip_frank_wolfe FALSE (FW runs)
    const auto armB = DPFork::StaticGuide::deadline_policy(
        start, 100, /*static=*/true, /*fw_keep=*/true);
    assert(!armB.skip_frank_wolfe);
    assert(armB.fw_end_time == armB.guide_astar_end_time);  // FW to full budget
    // arm P: static=on, fw_keep=off -> FW repair still runs.
    const auto armP = DPFork::StaticGuide::deadline_policy(
        start, 100, /*static=*/true, /*fw_keep=*/false);
    assert(!armP.skip_frank_wolfe);
    assert(armP.fw_end_time == armP.guide_astar_end_time);
    // baseline: static=off -> never skip regardless of fw_keep
    const auto base_fk = DPFork::StaticGuide::deadline_policy(
        start, 100, /*static=*/false, /*fw_keep=*/true);
    assert(!base_fk.skip_frank_wolfe);
    // 3-arg default (fw_keep defaults false) keeps repair, not pricing.
    const auto def = DPFork::StaticGuide::deadline_policy(start, 100, true);
    assert(!def.skip_frank_wolfe);

    assert(DPFork::StaticGuide::live_pricing_enabled(
        /*static_guide=*/false, /*fw_keep_arm=*/false,
        /*noprice_env=*/false));
    assert(DPFork::StaticGuide::live_pricing_enabled(
        /*static_guide=*/true, /*fw_keep_arm=*/true,
        /*noprice_env=*/false));
    assert(!DPFork::StaticGuide::live_pricing_enabled(
        /*static_guide=*/true, /*fw_keep_arm=*/false,
        /*noprice_env=*/false));
    assert(!DPFork::StaticGuide::live_pricing_enabled(
        /*static_guide=*/false, /*fw_keep_arm=*/false,
        /*noprice_env=*/true));
}

void test_flow_accessor_is_identity_and_saturating_sum() {
    DefaultPlanner::Int4 live = flow4(3, 4, 5, 6);
    DefaultPlanner::Int4 zero = flow4(0, 0, 0, 0);
    assert(DPFork::StaticGuide::flow_at(live, zero, 0) == 3);
    assert(DPFork::StaticGuide::flow_at(live, zero, 3) == 6);

    DefaultPlanner::Int4 huge = flow4(INT_MAX, INT_MAX - 1, 0, 7);
    DefaultPlanner::Int4 base = flow4(1, 10, INT_MAX, INT_MAX);
    assert(DPFork::StaticGuide::flow_at(huge, base, 0) == INT_MAX);
    assert(DPFork::StaticGuide::flow_at(huge, base, 1) == INT_MAX);
    assert(DPFork::StaticGuide::flow_at(huge, base, 2) == INT_MAX);
    assert(DPFork::StaticGuide::flow_at(huge, base, 3) == INT_MAX);
}

void test_deadline_policy_keeps_fw_repair_under_static() {
    const auto start = std::chrono::steady_clock::now();
    const int flow_budget_ms = 123;
    unsetenv("LORR_GUIDE_SHARE");
    DPFork::StaticGuide::guide_share_map_default() = -1;
    const auto policy_off = DPFork::StaticGuide::deadline_policy(
        start, flow_budget_ms, /*static_guide=*/false);
    const auto policy_on = DPFork::StaticGuide::deadline_policy(
        start, flow_budget_ms, /*static_guide=*/true);

    assert(policy_off.guide_astar_end_time == start + std::chrono::milliseconds(flow_budget_ms));
    assert(policy_off.fw_end_time == policy_off.guide_astar_end_time);
    assert(!policy_off.skip_frank_wolfe);
    assert(!policy_off.minimum_guide_attempt);

    assert(policy_on.guide_astar_end_time == policy_off.guide_astar_end_time);
    assert(policy_on.fw_end_time == policy_on.guide_astar_end_time);
    assert(!policy_on.skip_frank_wolfe);
    assert(!policy_on.minimum_guide_attempt);

    const auto zero_off = DPFork::StaticGuide::deadline_policy(
        start, /*flow_budget_ms=*/0, /*static_guide=*/false);
    assert(zero_off.guide_astar_end_time == start);
    assert(zero_off.fw_end_time == start);
    assert(!zero_off.skip_frank_wolfe);
    assert(!zero_off.minimum_guide_attempt);

    const auto zero_on = DPFork::StaticGuide::deadline_policy(
        start, /*flow_budget_ms=*/0, /*static_guide=*/true);
    assert(zero_on.guide_astar_end_time == start);
    assert(zero_on.fw_end_time == start);
    assert(!zero_on.skip_frank_wolfe);
    assert(zero_on.minimum_guide_attempt);
}

void test_deadline_policy_splits_guide_share() {
    const auto start = std::chrono::steady_clock::now();
    unsetenv("LORR_GUIDE_SHARE");
    DPFork::StaticGuide::guide_share_map_default() = 80;

    const auto policy = DPFork::StaticGuide::deadline_policy(
        start, /*flow_budget_ms=*/880, /*static_guide=*/false);

    assert(policy.guide_astar_end_time ==
           start + std::chrono::milliseconds(704));
    assert(policy.fw_end_time == start + std::chrono::milliseconds(880));
    assert(!policy.skip_frank_wolfe);
}

void test_deadline_policy_share_env_overrides_and_off_restores_identity() {
    const auto start = std::chrono::steady_clock::now();
    DPFork::StaticGuide::guide_share_map_default() = 80;

    setenv("LORR_GUIDE_SHARE", "25", 1);
    const auto quarter = DPFork::StaticGuide::deadline_policy(
        start, /*flow_budget_ms=*/400, /*static_guide=*/false);
    assert(quarter.guide_astar_end_time ==
           start + std::chrono::milliseconds(100));
    assert(quarter.fw_end_time == start + std::chrono::milliseconds(400));
    assert(DPFork::StaticGuide::guide_share() == 25);

    setenv("LORR_GUIDE_SHARE", "off", 1);
    const auto off = DPFork::StaticGuide::deadline_policy(
        start, /*flow_budget_ms=*/400, /*static_guide=*/false);
    assert(off.guide_astar_end_time == off.fw_end_time);
    assert(off.fw_end_time == start + std::chrono::milliseconds(400));
    assert(DPFork::StaticGuide::guide_share() == -1);

    unsetenv("LORR_GUIDE_SHARE");
    DPFork::StaticGuide::guide_share_map_default() = -1;
}

void test_deadline_policy_preserves_fw_floor_at_share_100() {
    const auto start = std::chrono::steady_clock::now();
    setenv("LORR_GUIDE_SHARE", "100", 1);
    DPFork::StaticGuide::guide_share_map_default() = -1;

    const auto policy = DPFork::StaticGuide::deadline_policy(
        start, /*flow_budget_ms=*/1000, /*static_guide=*/false);

    assert(policy.guide_astar_end_time ==
           start + std::chrono::milliseconds(950));
    assert(policy.fw_end_time == start + std::chrono::milliseconds(1000));
    assert(policy.fw_end_time - policy.guide_astar_end_time >=
           std::chrono::milliseconds(50));

    unsetenv("LORR_GUIDE_SHARE");
}

void test_deadline_policy_handles_250ms_endpoint_without_inversion() {
    const auto start = std::chrono::steady_clock::now();
    setenv("LORR_GUIDE_SHARE", "100", 1);
    DPFork::StaticGuide::guide_share_map_default() = -1;

    const auto policy = DPFork::StaticGuide::deadline_policy(
        start, /*flow_budget_ms=*/250, /*static_guide=*/false);

    assert(policy.guide_astar_end_time ==
           start + std::chrono::milliseconds(238));
    assert(policy.fw_end_time == start + std::chrono::milliseconds(250));
    assert(policy.guide_astar_end_time <= policy.fw_end_time);

    unsetenv("LORR_GUIDE_SHARE");
}

void test_guide_bake_log_line_reports_phase_ms_and_freed_budget() {
    std::ostringstream out;
    DPFork::StaticGuide::GuideBakeStats stats;
    stats.tick = 12;
    stats.active_bucket = 7;
    stats.guide_astar_ms = 31;
    stats.frank_wolfe_ms = 44;
    stats.freed_budget_ms = 44;
    stats.flow_budget_ms = 100;
    stats.static_guide_active = true;
    stats.fw_skipped = true;
    stats.live_pricing = false;
    DPFork::StaticGuide::emit_guide_bake_stats(out, stats);
    const std::string line = out.str();
    assert(line.find("[GUIDE_BAKE]") != std::string::npos);
    assert(line.find("tick=12") != std::string::npos);
    assert(line.find("active_bucket=7") != std::string::npos);
    assert(line.find("guide_astar_ms=31") != std::string::npos);
    assert(line.find("fw_ms=44") != std::string::npos);
    assert(line.find("freed_budget_ms=44") != std::string::npos);
    assert(line.find("static=1") != std::string::npos);
    assert(line.find("fw_skipped=1") != std::string::npos);
    assert(line.find("live_pricing=0") != std::string::npos);
}

}  // namespace

int main() {
    test_artifact_round_trip_and_rejects_corruption();
    test_active_bucket_and_dump_use_post_cap_count();
    test_base_flow_is_not_mutated_by_live_flow_updates();
    test_flow_at_lambda_arms();
    test_deadline_policy_fw_keep_arm();
    test_flow_accessor_is_identity_and_saturating_sum();
    test_deadline_policy_keeps_fw_repair_under_static();
    test_deadline_policy_splits_guide_share();
    test_deadline_policy_share_env_overrides_and_off_restores_identity();
    test_deadline_policy_preserves_fw_floor_at_share_100();
    test_deadline_policy_handles_250ms_endpoint_without_inversion();
    test_guide_bake_log_line_reports_phase_ms_and_freed_budget();
    std::printf("static_guidance_test: OK\n");
    return 0;
}

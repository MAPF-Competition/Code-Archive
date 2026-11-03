#include <cassert>
#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "SharedEnv.h"
#include "combined_track_profile.h"

namespace {

void require(bool condition, const char* message)
{
    if (!condition)
    {
        std::cerr << "combined_profile_gate_test failed: " << message
                  << std::endl;
        std::exit(1);
    }
}

class ScopedEnvVar
{
public:
    ScopedEnvVar(const char* key, const char* value) : key_(key)
    {
        const char* old = std::getenv(key_);
        if (old != nullptr)
        {
            had_old_ = true;
            old_value_ = old;
        }

        if (value != nullptr)
            setenv(key_, value, 1);
        else
            unsetenv(key_);
    }

    ~ScopedEnvVar()
    {
        if (had_old_)
            setenv(key_, old_value_.c_str(), 1);
        else
            unsetenv(key_);
    }

private:
    const char* key_;
    bool had_old_ = false;
    std::string old_value_;
};

SharedEnvironment make_env(const std::string& map_name, int num_agents = 0)
{
    SharedEnvironment env;
    env.map_name = map_name;
    env.num_of_agents = num_agents;
    return env;
}

SharedEnvironment make_grid_env(
    const std::string& map_name,
    const std::vector<std::string>& rows,
    int num_agents = 0)
{
    SharedEnvironment env = make_env(map_name, num_agents);
    env.rows = static_cast<int>(rows.size());
    env.cols = rows.empty() ? 0 : static_cast<int>(rows.front().size());
    env.map.reserve(static_cast<std::size_t>(env.rows * env.cols));
    for (const std::string& row : rows)
    {
        assert(static_cast<int>(row.size()) == env.cols);
        for (char cell : row)
            env.map.push_back(cell == '@' ? 1 : 0);
    }
    return env;
}

bool planner_enabled(const SharedEnvironment& env)
{
    return CombinedTrackProfile::component_enabled(
        env,
        "LORR_COMBINED_PLANNER_ENABLE",
        CombinedTrackProfile::Component::Planner);
}

bool scheduler_enabled(const SharedEnvironment& env)
{
    return CombinedTrackProfile::component_enabled(
        env,
        "LORR_COMBINED_SCHEDULER_ENABLE",
        CombinedTrackProfile::Component::Scheduler);
}

} // namespace

int main()
{
    ScopedEnvVar clear_track("LORR_COMBINED_TRACK_ENABLE", nullptr);
    ScopedEnvVar clear_allowlist("LORR_COMBINED_SCENE_PROFILE_ALLOWLIST", nullptr);
    ScopedEnvVar clear_experimental(
        "LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST",
        nullptr);
    ScopedEnvVar clear_forced("LORR_COMBINED_SCENE_PROFILE", nullptr);
    ScopedEnvVar clear_planner("LORR_COMBINED_PLANNER_ENABLE", nullptr);
    ScopedEnvVar clear_scheduler("LORR_COMBINED_SCHEDULER_ENABLE", nullptr);
    ScopedEnvVar clear_official_instance(
        "LORR_COMBINED_OFFICIAL_INSTANCE",
        nullptr);

    SharedEnvironment warehouse = make_env("warehouse_long_corridor_large.map");
    SharedEnvironment warehouse_1200 =
        make_env("warehouse_long_corridor_large.map", 1200);
    SharedEnvironment warehouse_2500 =
        make_env("warehouse_long_corridor_large.map", 2500);
    SharedEnvironment warehouse_5000 =
        make_env("warehouse_long_corridor_large.map", 5000);
    SharedEnvironment fulfill_a = make_env("fulfill-A.map", 2500);
    SharedEnvironment fulfill_b = make_env("fulfill-B.map", 5000);
    SharedEnvironment fulfill_c = make_env("fulfill-C.map", 1200);
    SharedEnvironment iron = make_env("scene_mp_10k.map");
    SharedEnvironment iron_10000 = make_env("scene_mp_10k.map", 10000);
    SharedEnvironment city = make_env("boston.map");
    SharedEnvironment game = make_env("orz-example_1800.map");
    SharedEnvironment maze_40 = make_env("maze-32-32-2.map", 40);
    SharedEnvironment maze_120 = make_env("maze-32-32-2.map", 120);
    SharedEnvironment room = make_env("room-example_150.map");
    SharedEnvironment room_250 = make_env("room-example_150.map", 250);
    SharedEnvironment room_b = make_env("room-B.map", 250);
    SharedEnvironment random_large = make_env("random-example_400.map", 400);
    SharedEnvironment random_map_without_agents =
        make_env("maps/random-64-64-10.map");
    SharedEnvironment random_small = make_env("random_32_32_20_100.map", 100);
    SharedEnvironment warehouse_huge = make_env("fulfill_huge_proxy.map", 5000);
    SharedEnvironment maze_junction = make_grid_env(
        "maze_junction_proxy.map",
        {
            "@@@@@@@",
            "@.....@",
            "@.....@",
            "@.....@",
            "@.....@",
            "@.....@",
            "@@@@@@@",
        });
    SharedEnvironment maze_corridor = make_grid_env(
        "maze_corridor_proxy.map",
        {
            "@@@@@@@",
            "@.....@",
            "@@@@@.@",
            "@.....@",
            "@.@@@@@",
            "@.....@",
            "@@@@@@@",
        });
    warehouse_huge.map.assign(1000000, 0);

    assert(CombinedTrackProfile::scene_profile_name(warehouse) == "warehouse");
    assert(CombinedTrackProfile::scene_profile_name(fulfill_a) == "warehouse");
    assert(
        CombinedTrackProfile::scene_official_instance_name(warehouse_1200) ==
        "fulfill_c");
    assert(
        CombinedTrackProfile::scene_official_instance_name(warehouse_2500) ==
        "fulfill_a");
    assert(
        CombinedTrackProfile::scene_official_instance_name(warehouse_5000) ==
        "fulfill_b");
    assert(CombinedTrackProfile::scene_official_instance_name(fulfill_a) == "fulfill_a");
    assert(CombinedTrackProfile::scene_official_instance_name(fulfill_b) == "fulfill_b");
    assert(CombinedTrackProfile::scene_official_instance_name(fulfill_c) == "fulfill_c");
    assert(CombinedTrackProfile::scene_profile_name(iron) == "iron_harvest");
    assert(CombinedTrackProfile::scene_profile_name(city) == "city");
    assert(CombinedTrackProfile::scene_official_instance_name(city) == "bos");
    assert(CombinedTrackProfile::scene_profile_name(game) == "game");
    assert(CombinedTrackProfile::scene_official_instance_name(game) == "orz");
    assert(CombinedTrackProfile::scene_official_instance_name(maze_40) == "maze_a");
    assert(CombinedTrackProfile::scene_official_instance_name(maze_120) == "maze_b");
    assert(CombinedTrackProfile::scene_profile_name(room) == "room");
    assert(CombinedTrackProfile::scene_official_instance_name(room) == "room_a");
    assert(CombinedTrackProfile::scene_official_instance_name(room_250) == "room_b");
    assert(CombinedTrackProfile::scene_official_instance_name(room_b) == "room_b");
    require(
        CombinedTrackProfile::scene_official_instance_name(random_large) ==
            "rand_a",
        "random_large should infer rand_a");
    require(
        CombinedTrackProfile::scene_official_instance_name(
            random_map_without_agents) == "rand_a",
        "random map without agents should infer rand_a");
    assert(CombinedTrackProfile::scene_matches_profile(
        warehouse,
        CombinedTrackProfile::SceneProfile::Warehouse));
    assert(CombinedTrackProfile::scene_matches_profile(
        iron,
        CombinedTrackProfile::SceneProfile::IronHarvest));
    assert(CombinedTrackProfile::scene_matches_profile(
        game,
        CombinedTrackProfile::SceneProfile::Game));
    assert(
        CombinedTrackProfile::classify_map_name("warehouse_long_corridor_large.map") ==
        CombinedTrackProfile::SceneProfile::Warehouse);
    assert(
        CombinedTrackProfile::classify_map_name("scene_mp_10k.map") ==
        CombinedTrackProfile::SceneProfile::IronHarvest);
    assert(
        CombinedTrackProfile::classify_map_name("orz-example_1800.map") ==
        CombinedTrackProfile::SceneProfile::Game);
    assert(CombinedTrackProfile::map_name_matches_city_like_family("paris_1_256.map"));
    assert(CombinedTrackProfile::map_name_matches_arena_like_family("brc202d.map"));
    assert(CombinedTrackProfile::map_name_matches_generic_open_family(
        "generic_open_32_32_20_100.map"));
    assert(CombinedTrackProfile::map_name_matches_sparse_open_family(
        "generic_open_sparse_32_32_20_100.map"));
    assert(CombinedTrackProfile::map_name_matches_topology_like_family(
        "topology_room_proxy.map"));

    const CombinedTrackProfile::ScenePolicy room_policy =
        CombinedTrackProfile::scene_policy(room);
    assert(room_policy.scene.profile == CombinedTrackProfile::SceneProfile::Room);
    assert(room_policy.default_scheduler_enabled);
    assert(!room_policy.default_planner_enabled);
    assert(room_policy.default_executor_enabled);

    const CombinedTrackProfile::ScenePolicy iron_policy =
        CombinedTrackProfile::scene_policy(iron);
    assert(iron_policy.scene.profile ==
           CombinedTrackProfile::SceneProfile::IronHarvest);
    assert(iron_policy.experimental_profile_default_disabled);
    assert(!iron_policy.default_scheduler_enabled);
    assert(!iron_policy.default_planner_enabled);
    assert(!iron_policy.default_executor_enabled);

    const CombinedTrackProfile::ScenePolicy huge_warehouse_policy =
        CombinedTrackProfile::scene_policy(warehouse_huge);
    assert(huge_warehouse_policy.scene.profile ==
           CombinedTrackProfile::SceneProfile::Warehouse);
    assert(huge_warehouse_policy.scene.huge_instance);
    assert(huge_warehouse_policy.experimental_profile_default_disabled);

    const CombinedTrackProfile::ScenePolicy maze_junction_policy =
        CombinedTrackProfile::scene_policy(maze_junction);
    assert(maze_junction_policy.scene.profile ==
           CombinedTrackProfile::SceneProfile::Maze);
    assert(maze_junction_policy.scene.traversable_cells == 25);
    assert(maze_junction_policy.scene.junction_dense_topology);
    assert(!maze_junction_policy.scene.narrow_corridor_topology);
    assert(!maze_junction_policy.default_scheduler_enabled);

    const CombinedTrackProfile::ScenePolicy maze_corridor_policy =
        CombinedTrackProfile::scene_policy(maze_corridor);
    assert(maze_corridor_policy.scene.profile ==
           CombinedTrackProfile::SceneProfile::Maze);
    assert(maze_corridor_policy.scene.narrow_corridor_topology);
    assert(!maze_corridor_policy.scene.junction_dense_topology);
    assert(!maze_corridor_policy.default_scheduler_enabled);

    assert(!planner_enabled(warehouse));
    assert(!planner_enabled(iron));
    assert(!scheduler_enabled(iron));
    assert(scheduler_enabled(city));
    assert(!planner_enabled(game));
    assert(!planner_enabled(room));
    assert(scheduler_enabled(room));
    assert(!scheduler_enabled(maze_junction));
    assert(!scheduler_enabled(maze_corridor));
    assert(scheduler_enabled(random_large));
    assert(!scheduler_enabled(random_small));

    {
        ScopedEnvVar track("LORR_COMBINED_TRACK_ENABLE", "0");
        assert(!scheduler_enabled(room));
        assert(!planner_enabled(iron));
        assert(!scheduler_enabled(iron));
        assert(!scheduler_enabled(random_large));
    }

    {
        ScopedEnvVar scheduler_override("LORR_COMBINED_SCHEDULER_ENABLE", "0");
        assert(!scheduler_enabled(room));
        assert(!scheduler_enabled(iron));
        assert(!scheduler_enabled(city));
        assert(!scheduler_enabled(random_large));
    }

    {
        ScopedEnvVar planner_override("LORR_COMBINED_PLANNER_ENABLE", "0");
        assert(!planner_enabled(iron));
    }

    {
        ScopedEnvVar rand_a_planner(
            "LORR_RAND_A_COMBINED_PLANNER_ENABLE",
            "1");
        require(
            planner_enabled(random_large),
            "rand_a scoped planner should enable random_large");
        require(
            planner_enabled(random_map_without_agents),
            "rand_a scoped planner should enable random map without agents");
    }

    {
        assert(CombinedTrackProfile::scene_map_token(iron) == "scene_mp_10k_map");
        assert(
            CombinedTrackProfile::scene_instance_name(iron) ==
            "scene_mp_10k_map_a0");
        assert(
            CombinedTrackProfile::scene_profile_instance_name(iron) ==
            "iron_harvest_scene_mp_10k_map_a0");
        assert(
            CombinedTrackProfile::scene_instance_name(iron_10000) ==
            "scene_mp_10k_map_a10000");
        assert(
            CombinedTrackProfile::scene_profile_instance_name(iron_10000) ==
            "iron_harvest_scene_mp_10k_map_a10000");
        ScopedEnvVar iron_planner(
            "LORR_IRON_HARVEST_SCENE_MP_10K_MAP_A0_COMBINED_PLANNER_ENABLE",
            "1");
        ScopedEnvVar iron_scheduler(
            "LORR_SCENE_MP_10K_MAP_A0_COMBINED_SCHEDULER_ENABLE",
            "1");
        assert(planner_enabled(iron));
        assert(scheduler_enabled(iron));
        assert(scheduler_enabled(room));
    }

    {
        ScopedEnvVar room_scheduler(
            "LORR_ROOM_EXAMPLE_150_MAP_A0_COMBINED_SCHEDULER_ENABLE",
            "0");
        assert(!scheduler_enabled(room));
        assert(!scheduler_enabled(iron));
        assert(scheduler_enabled(random_large));
    }

    {
        ScopedEnvVar fulfill_a_scheduler(
            "LORR_FULFILL_A_COMBINED_SCHEDULER_ENABLE",
            "1");
        ScopedEnvVar fulfill_b_scheduler(
            "LORR_WAREHOUSE_FULFILL_B_COMBINED_SCHEDULER_ENABLE",
            "1");
        assert(scheduler_enabled(fulfill_a));
        assert(scheduler_enabled(fulfill_b));
        assert(!scheduler_enabled(fulfill_c));
    }

    {
        ScopedEnvVar official_instance(
            "LORR_COMBINED_OFFICIAL_INSTANCE",
            "room-A");
        ScopedEnvVar room_a_scheduler(
            "LORR_ROOM_A_COMBINED_SCHEDULER_ENABLE",
            "0");
        assert(CombinedTrackProfile::scene_official_instance_name(room) == "room_a");
        assert(!scheduler_enabled(room));
    }

    {
        ScopedEnvVar room_b_scheduler(
            "LORR_ROOM_B_COMBINED_SCHEDULER_ENABLE",
            "0");
        assert(!scheduler_enabled(room_b));
        assert(scheduler_enabled(room));
    }

    {
        ScopedEnvVar fulfill_a_cap("LORR_FULFILL_A_ACTIVE_TASK_CAP", "321");
        ScopedEnvVar fulfill_b_cap(
            "LORR_WAREHOUSE_FULFILL_B_ACTIVE_TASK_CAP",
            "654");
        ScopedEnvVar bos_cap("LORR_CITY_BOS_ACTIVE_TASK_CAP", "777");
        ScopedEnvVar orz_cap("LORR_ORZ_ACTIVE_TASK_CAP", "888");
        ScopedEnvVar rand_a_cap("LORR_RAND_A_ACTIVE_TASK_CAP", "999");
        ScopedEnvVar maze_a_cap("LORR_MAZE_A_ACTIVE_TASK_CAP", "444");
        ScopedEnvVar maze_b_cap("LORR_MAZE_MAZE_B_ACTIVE_TASK_CAP", "555");
        ScopedEnvVar room_a_cap("LORR_ROOM_A_ACTIVE_TASK_CAP", "111");
        ScopedEnvVar room_b_cap("LORR_ROOM_B_ACTIVE_TASK_CAP", "222");
        ScopedEnvVar iron_huge_cap(
            "LORR_IRON_HARVEST_HUGE_ACTIVE_TASK_CAP",
            "2048");
        ScopedEnvVar iron_a10000_cap(
            "LORR_IRON_HARVEST_A10000_ACTIVE_TASK_CAP",
            "2176");
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                warehouse_2500,
                "ACTIVE_TASK_CAP",
                99) == 321);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                warehouse_5000,
                "ACTIVE_TASK_CAP",
                99) == 654);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                room,
                "ACTIVE_TASK_CAP",
                99) == 111);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                room_250,
                "ACTIVE_TASK_CAP",
                99) == 222);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                city,
                "ACTIVE_TASK_CAP",
                99) == 777);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                game,
                "ACTIVE_TASK_CAP",
                99) == 888);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                random_large,
                "ACTIVE_TASK_CAP",
                99) == 999);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                maze_40,
                "ACTIVE_TASK_CAP",
                99) == 444);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                maze_120,
                "ACTIVE_TASK_CAP",
                99) == 555);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                iron_10000,
                "ACTIVE_TASK_CAP",
                99) == 2176);
    }

    {
        ScopedEnvVar fulfill_a_scheduler(
            "LORR_FULFILL_A_EXPERIMENTAL_SCHEDULER_ENABLE",
            "1");
        ScopedEnvVar orz_scheduler(
            "LORR_ORZ_EXPERIMENTAL_SCHEDULER_ENABLE",
            "1");
        ScopedEnvVar rand_a_scheduler(
            "LORR_RAND_A_EXPERIMENTAL_SCHEDULER_ENABLE",
            "1");
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                warehouse_2500,
                "EXPERIMENTAL_SCHEDULER_ENABLE",
                0) == 1);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                warehouse_1200,
                "EXPERIMENTAL_SCHEDULER_ENABLE",
                0) == 0);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                game,
                "EXPERIMENTAL_SCHEDULER_ENABLE",
                0) == 1);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                random_large,
                "EXPERIMENTAL_SCHEDULER_ENABLE",
                0) == 1);
    }

    {
        ScopedEnvVar legacy_warehouse_scheduler(
            "LORR_WAREHOUSE_EXPERIMENTAL_SCHEDULER_ENABLE",
            "1");
        ScopedEnvVar legacy_game_planner(
            "LORR_GAME_EXPERIMENTAL_PLANNER_ENABLE",
            "1");
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                warehouse_1200,
                "EXPERIMENTAL_SCHEDULER_ENABLE",
                0) == 1);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                game,
                "EXPERIMENTAL_PLANNER_ENABLE",
                0) == 1);
    }

    {
        ScopedEnvVar fulfill_a_cap("LORR_FULFILL_A_ACTIVE_TASK_CAP", "321");
        ScopedEnvVar room_a_cap("LORR_ROOM_A_ACTIVE_TASK_CAP", "111");
        ScopedEnvVar maze_a_cap("LORR_MAZE_A_ACTIVE_TASK_CAP", "444");
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                warehouse_1200,
                "ACTIVE_TASK_CAP",
                99) == 99);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                room_250,
                "ACTIVE_TASK_CAP",
                99) == 99);
        assert(
            CombinedTrackProfile::scene_scoped_env_int_or_default(
                maze_120,
                "ACTIVE_TASK_CAP",
                99) == 99);
    }

    {
        ScopedEnvVar track("LORR_COMBINED_TRACK_ENABLE", "1");
        ScopedEnvVar allowlist("LORR_COMBINED_SCENE_PROFILE_ALLOWLIST", "all");
        assert(planner_enabled(city));
        assert(!planner_enabled(warehouse));
        assert(!planner_enabled(iron));
        assert(!planner_enabled(game));
    }

    {
        ScopedEnvVar track("LORR_COMBINED_TRACK_ENABLE", "1");
        ScopedEnvVar allowlist(
            "LORR_COMBINED_SCENE_PROFILE_ALLOWLIST",
            "warehouse,iron_harvest,game");
        assert(!planner_enabled(warehouse));
        assert(!planner_enabled(iron));
        assert(!planner_enabled(game));
    }

    {
        ScopedEnvVar track("LORR_COMBINED_TRACK_ENABLE", "1");
        ScopedEnvVar experimental(
            "LORR_COMBINED_EXPERIMENTAL_SCENE_PROFILE_ALLOWLIST",
            "warehouse,iron_harvest_planner,orz_planner");
        assert(planner_enabled(warehouse));
        assert(scheduler_enabled(warehouse));
        assert(planner_enabled(iron));
        assert(!scheduler_enabled(iron));
        assert(planner_enabled(game));
        assert(!scheduler_enabled(game));
    }

    {
        ScopedEnvVar planner_override("LORR_COMBINED_PLANNER_ENABLE", "1");
        assert(!planner_enabled(warehouse));
        assert(!planner_enabled(game));
        assert(planner_enabled(city));
    }

    {
        ScopedEnvVar track("LORR_COMBINED_TRACK_ENABLE", "1");
        ScopedEnvVar forced("LORR_COMBINED_SCENE_PROFILE", "warehouse");
        assert(planner_enabled(warehouse));
    }

    {
        ScopedEnvVar track("LORR_COMBINED_TRACK_ENABLE", "1");
        ScopedEnvVar forced("LORR_COMBINED_SCENE_PROFILE", "official");
        assert(!planner_enabled(warehouse));
        assert(!planner_enabled(city));
    }

    {
        ScopedEnvVar track("LORR_COMBINED_TRACK_ENABLE", "1");
        ScopedEnvVar forced("LORR_COMBINED_SCENE_PROFILE", "iron_harvest_planner");
        assert(planner_enabled(warehouse));
        assert(!scheduler_enabled(warehouse));
    }

    {
        ScopedEnvVar track("LORR_COMBINED_TRACK_ENABLE", "1");
        ScopedEnvVar forced("LORR_COMBINED_SCENE_PROFILE", "orz_planner");
        assert(planner_enabled(city));
        assert(!scheduler_enabled(city));
    }

    {
        ScopedEnvVar planner_override("LORR_COMBINED_PLANNER_ENABLE", "1");
        ScopedEnvVar forced("LORR_COMBINED_SCENE_PROFILE", "official");
        assert(!planner_enabled(city));
    }

    {
        ScopedEnvVar track("LORR_COMBINED_TRACK_ENABLE", "1");
        ScopedEnvVar unsafe("LORR_COMBINED_SCENE_PROFILE_ALLOWLIST", "unsafe_all");
        assert(planner_enabled(warehouse));
        assert(planner_enabled(iron));
        assert(planner_enabled(game));
    }

    std::cout << "combined_profile_gate_test passed" << std::endl;
    return 0;
}

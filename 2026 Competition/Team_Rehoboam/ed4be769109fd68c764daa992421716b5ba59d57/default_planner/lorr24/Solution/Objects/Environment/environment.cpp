#include <Objects/Environment/environment.hpp>

#include <Objects/Basic/assert.hpp>

//#include <Objects/Basic/randomizer.hpp>

namespace {

MapType classify_lorr24_compatible_map(const SharedEnvironment &env) {
    if (env.map_name == "warehouse_large.map") {
        return MapType::WAREHOUSE;
    }
    if (env.map_name == "warehouse_long_corridor_large.map") {
        return MapType::WAREHOUSE;
    }
    if (env.map_name == "sortation_large.map") {
        return MapType::SORTATION;
    }
    if (env.map_name == "brc202d.map") {
        return MapType::GAME;
    }
    if (env.map_name == "Boston_0_256.map") {
        return MapType::CITY;
    }
    if (env.map_name == "Paris_1_256.map") {
        return MapType::CITY;
    }
    if (env.map_name == "room-64-64-16.map") {
        return MapType::ROOM;
    }
    if (env.map_name == "random-32-32-20.map") {
        return MapType::RANDOM;
    }
    return MapType::NONE;
}

} // namespace

void init_environment(SharedEnvironment &env) {
    static bool already_init = false;
    static std::string prev_map_name;
    static int prev_rows = -1;
    static int prev_cols = -1;

    const bool same_map =
        already_init &&
        prev_map_name == env.map_name &&
        prev_rows == env.rows &&
        prev_cols == env.cols;

    if (same_map) {
        return;
    }
    already_init = true;
    prev_map_name = env.map_name;
    prev_rows = env.rows;
    prev_cols = env.cols;

    get_map_type() = classify_lorr24_compatible_map(env);

    Printer().get() = std::ofstream("printer.txt");

    get_map() = Map(env);
    if (get_map_type() == MapType::RANDOM) {
        get_guidance_map() = GuidanceMap(get_map_type(), get_map());
        get_gg() = GraphGuidance(get_guidance_map());
    } else if (get_map_type() == MapType::NONE) {
        get_gg() = GraphGuidance(env.rows, env.cols);
    } else {
        get_gg() = GraphGuidance(env);
    }
    get_graph() = Graph(get_map(), get_gg());
    get_hm() = HeuristicMatrix(get_graph());
    init_operations();
    get_omap() = OperationsMap(get_graph(), get_operations());
    get_persistent_blocker_hits().clear();

    // generate random agents
    /*Randomizer rnd(2243552234);
    std::ofstream output("agents.txt");
    std::set<uint32_t> S;
    for(int i = 0; i < 9000; i++){
        uint32_t pos = 0;
        while(true){
            pos = rnd.get(1, get_map().get_size() - 1);
            if(get_map().is_free(pos) && !S.count(pos)){
                break;
            }
        }
        S.insert(pos);
    }
    for(uint32_t pos : S){
        pos--;
        output << pos << '\n';
    }
    output.flush();
    _exit(0);*/
}

void update_environment(SharedEnvironment &env) {
    static int prev_agents_num = -1;
    if (prev_agents_num != env.num_of_agents) {
        get_robots_handler() = RobotsHandler(env.num_of_agents);
        get_persistent_blocker_hits().assign(env.num_of_agents, 0);
        prev_agents_num = env.num_of_agents;
    }
    get_robots_handler().update(env);
}

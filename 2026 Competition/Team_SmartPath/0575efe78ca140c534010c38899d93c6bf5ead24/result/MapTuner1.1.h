// optsvr/MapTuner.h — 地图类型识别 + 自动设置 schedule_mode
#pragma once

#include "RuntimeConfig.h"
#include "MapProfile.h"
#include <cstdlib>
#include <iostream>

namespace optsvr {

// 根据地图类型自动调整 RuntimeConfig
inline void apply_map_tuning(const MapProfile& profile, const SharedEnvironment* /*env*/) {
    auto& c = cfg();

    switch (profile.type) {

        case MapType::MAZE_DOMAIN:
            c.skip_test = false;
            c.schedule_mode = 5;
            c.planner_mode = 3;

            c.flow_decay = 1.0;     // no flow decay

            break;

        case MapType::ROOM_DOMAIN:
            c.skip_test = false;
            c.schedule_mode = 7;    // OptRoomScheduler (R2验证: fw=3.5 → 549)
            c.planner_mode = 4;     // EPIBT (轻量turn-cost)
            c.executor_mode = 4;    // RoomOptExecutor: 连续STOP截断 (v10.25)

            c.flow_decay = 0.9;     // 已验证最优

            break;

        case MapType::WAREHOUSE_DOMAIN:
            c.skip_test = false;
            c.schedule_mode = 1;
            c.ware_direct = true;
            break;

        case MapType::CITY_DOMAIN:
            c.skip_test = false;
            break;

        case MapType::GAME_DOMAIN:
            c.skip_test = false;
            c.schedule_mode = 3;  // GameOptScheduler（独立参数）
            c.executor_mode = 3;
            c.planner_mode  = 2;  // GameOptPlanner
            
            //c.heap_max_assign = 0.4;
            c.game_assign_ratio = 0.4;
            c.reassign_enabled=false;
            break;

        case MapType::IRON_HARVEST_DOMAIN:
            c.skip_test = false;
            c.schedule_mode = 4;

            c.reassign_enabled=false;
            break;

        case MapType::RANDOM_DOMAIN:
            c.skip_test = false;
            c.schedule_mode = 2;
            c.planner_mode = 4; // EPIBT (轻量turn-cost)
            break;

        case MapType::UNKNOWN:
            c.skip_test = false;
            break;
    }

    // 环境变量最高优先级：显式设置时覆盖 MapTuner 的自动选择
    if (std::getenv("OPT_SKIP_TEST")) {
        const char* v = std::getenv("OPT_SKIP_TEST");
        std::string s(v);
        c.skip_test = (s == "1" || s == "true" || s == "True" || s == "TRUE");
    }
    if (std::getenv("OPT_SCHEDULE_MODE"))
        c.schedule_mode = std::atoi(std::getenv("OPT_SCHEDULE_MODE"));
    if (std::getenv("OPT_PLANNER_MODE"))
        c.planner_mode = std::atoi(std::getenv("OPT_PLANNER_MODE"));
    if (std::getenv("OPT_EXECUTOR_MODE"))
        c.executor_mode = std::atoi(std::getenv("OPT_EXECUTOR_MODE"));
    if (std::getenv("OPT_HEAP_DIST_WEIGHT"))
        c.heap_dist_weight = std::atof(std::getenv("OPT_HEAP_DIST_WEIGHT"));
    if (std::getenv("OPT_REASSIGN_KEEP_BIAS"))
        c.reassign_keep_bias = std::atof(std::getenv("OPT_REASSIGN_KEEP_BIAS"));
    if (std::getenv("OPT_WARE_DIRECT")) {
        const char* v = std::getenv("OPT_WARE_DIRECT");
        std::string s(v);
        c.ware_direct = (s == "1" || s == "true" || s == "True" || s == "TRUE");
    }


    if (c.skip_test) {
        std::cerr << "[MapTuner] SKIP_TEST for: " << profile.type_to_string() << "\n";
    } else if (c.debug_level >= 1) {
        std::cerr << "[MapTuner] " << profile.type_to_string()
                  << " → schedule_mode=" << c.schedule_mode << "\n";
    }
}

} // namespace optsvr
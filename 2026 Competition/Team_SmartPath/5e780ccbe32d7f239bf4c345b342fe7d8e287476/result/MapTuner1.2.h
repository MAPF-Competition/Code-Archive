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
            c.planner_mode = 0;

            //c.flow_decay = 1.0;     // no flow decay

            break;

        case MapType::ROOM_DOMAIN:
            c.skip_test = false;
            c.schedule_mode = 5;    // OptRoomScheduler (R2验证: fw=3.5 → 549)
            c.executor_mode = 3;    // RoomOptExecutor: 连续STOP截断 (v10.25)
            c.planner_mode = 0;     // 

            //c.flow_decay = 1.0;     // 已验证最优

            break;

        case MapType::WAREHOUSE_DOMAIN:
            c.skip_test = false;
            c.schedule_mode = 1;
            c.ware_direct = true;
            break;

        case MapType::CITY_DOMAIN:
            c.skip_test = false;
            c.planner_mode = 4;
            break;

        case MapType::GAME_DOMAIN:
            c.skip_test = false;
            c.schedule_mode = 8;  // GameOptScheduler（独立参数）
            c.executor_mode = 3;
            c.planner_mode  = 2;  // GameOptPlanner
            
            //c.heap_max_assign = 0.4;
            //c.game_assign_ratio = 0.4;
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
            c.planner_mode = 4;     // EPIBT
            break;

        case MapType::UNKNOWN:
            c.skip_test = false;
            break;
    }

    // 环境变量最高优先级：仅在设置时覆盖 MapTuner 的选择
    c.override_from_env();


    if (c.skip_test) {
        std::cerr << "[MapTuner] SKIP_TEST for: " << profile.type_to_string() << "\n";
    } else if (c.debug_level >= 1) {
        std::cerr << "[MapTuner] " << profile.type_to_string()
                  << " → schedule_mode=" << c.schedule_mode << "\n";
    }
}

} // namespace optsvr
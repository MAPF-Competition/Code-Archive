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
            c.schedule_mode = 7;    // OptRoomScheduler
            c.executor_mode = 5;    // RoomExecutor (Config.h默认关闭=等价DHExecutor)
            c.planner_mode = 7;     // RoomTidalPlanner (潮汐门控, +11% vs RoomPlanner)
            // 最优基础参数 (R10~R12验证)
            c.opt_room_assign_ratio   = 0.55f;  // R12-IDEA3最优
            c.opt_room_time_safety    = 1.5f;   // R10/R11验证
            c.opt_room_match_mode     = 1;      // greedy匹配 (R10验证)
            c.opt_room_dist_first_w   = 2.0f;   // R10/R12验证
            // Scheduler增量策略已在 OptRoomScheduler.cpp 默认启用:
            //   batch_delay=3, priority_decay(w=0.5),
            //   local_swap(k=10), dynamic_batch(1/5/5), task_gravity(w=1,r=20)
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
            c.schedule_mode = 8;  // GameBalanceOptScheduler
            c.executor_mode = 3;
            c.planner_mode  = 2;  // GameOptPlanner
            c.reassign_enabled = false;
            // IDEA3+4 combo 最优参数 (3115任务, +7.7% vs baseline)
            // c.game_width_aware       = true;   // 瓶颈宽度感知容量控制
            // c.game_narrow_threshold  = 4;      // 宽度<=4视为窄瓶颈
            // c.game_narrow_cap_ratio  = 0.5f;   // 窄瓶颈容量 = width * 0.5
            // c.game_pibt_counter_flow = true;   // PIBT逆流惩罚
            // c.game_counter_flow_cost = 20;     // 逆流额外代价
            break;

        case MapType::IRON_HARVEST_DOMAIN:
            c.skip_test = false;
            c.schedule_mode = 4;
            c.executor_mode = 0;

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
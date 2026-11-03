// optsvr/MapTuner.h — 基于地图类型的参数自动调整模块
// 使用 unordered_map<string, string> 作为配置表，灵活调参
//
// 优先级链：Config.h (编译期默认) → MapTuner (地图策略) → 环境变量 (手动覆盖)
// 即：环境变量始终拥有最高优先级，MapTuner 只覆盖未被环境变量设置的参数
#pragma once

#include "RuntimeConfig.h"
#include "MapProfile.h"
#include <cstdlib>
#include <string>
#include <unordered_map>
#include <iostream>

namespace optsvr {

// 配置表类型别名
using ConfigMap = std::unordered_map<std::string, std::string>;

// ================================================================
// 参数 key 常量（避免拼写错误）
// ================================================================
namespace ConfigKey {
    constexpr const char* SCORE_MODE              = "score_mode";
    constexpr const char* USE_GREEDY_HEAP         = "use_greedy_heap";
    constexpr const char* CANDIDATE_TOPK          = "candidate_topk";
    constexpr const char* CONGESTION_DECAY        = "congestion_decay";
    constexpr const char* DIFFICULTY_WEIGHT        = "difficulty_weight";
    constexpr const char* GRID_CELL_SIZE          = "grid_cell_size";
    constexpr const char* GRID_RADIUS             = "grid_radius";
    constexpr const char* CONGESTION_USE_HISTORY   = "congestion_use_history";
    constexpr const char* REASSIGN_ENABLED         = "reassign_enabled";
}

// key → 对应的环境变量名
inline const std::unordered_map<std::string, std::string>& key_to_env() {
    static const std::unordered_map<std::string, std::string> m = {
        {ConfigKey::SCORE_MODE,             "OPT_SCORE_MODE"},
        {ConfigKey::USE_GREEDY_HEAP,        "OPT_USE_GREEDY_HEAP"},
        {ConfigKey::CANDIDATE_TOPK,         "OPT_CANDIDATE_TOPK"},
        {ConfigKey::CONGESTION_DECAY,       "OPT_CONGESTION_DECAY"},
        {ConfigKey::DIFFICULTY_WEIGHT,      "OPT_DIFFICULTY_WEIGHT"},
        {ConfigKey::GRID_CELL_SIZE,         "OPT_GRID_CELL_SIZE"},
        {ConfigKey::GRID_RADIUS,            "OPT_GRID_RADIUS"},
        {ConfigKey::CONGESTION_USE_HISTORY, "OPT_CONGESTION_USE_HISTORY"},
        {ConfigKey::REASSIGN_ENABLED,       "OPT_REASSIGN_ENABLED"},
    };
    return m;
}

// ================================================================
// get_preset — 根据地图类型返回配置表
//
// 目前所有地图类型统一使用 Config.h 默认值。
// 后续调参时只需在对应 case 中修改/添加 key-value 即可。
// 未出现在 ConfigMap 中的 key 不会被覆盖，保留 RuntimeConfig 当前值。
// ================================================================
inline ConfigMap get_preset(MapType type) {
    // 基础默认配置（所有地图通用，使用 Config.h 默认值）
    // 这里留空 = 不覆盖任何参数 = 全部使用 Config.h / 环境变量的值
    // 当你想针对某种地图类型调参时，只需在对应 case 里填入想调的参数

    switch (type) {
        case MapType::WAREHOUSE_SMALL: {
            ConfigMap m;
            // 示例：m[ConfigKey::CANDIDATE_TOPK] = "50";
            return m;
        }
        case MapType::WAREHOUSE_LARGE: {
            ConfigMap m;
            m[ConfigKey::USE_GREEDY_HEAP] = "true";   // 大规模仓库：用 GreedyHeap 匹配算法
            m[ConfigKey::REASSIGN_ENABLED] = "false";  // 大地图关闭 reassign：避免"追光效应"
            return m;
        }
        case MapType::SORTATION: {
            ConfigMap m;
            m[ConfigKey::USE_GREEDY_HEAP] = "true";   // 大规模分拣：用 GreedyHeap 匹配算法
            m[ConfigKey::REASSIGN_ENABLED] = "false";  // 大地图关闭 reassign：避免"追光效应"
            return m;
        }
        case MapType::CITY: {
            ConfigMap m;
            //m[ConfigKey::REASSIGN_ENABLED]  = "true";
            //m[ConfigKey::SCORE_MODE]        = "3";
            //m[ConfigKey::DIFFICULTY_WEIGHT] = "0.2";
            return m;
        }
        case MapType::GAME: {
            ConfigMap m;
            //m[ConfigKey::REASSIGN_ENABLED]  = "false";
            //m[ConfigKey::SCORE_MODE]        = "3";
            //m[ConfigKey::DIFFICULTY_WEIGHT] = "0.2";
            return m;
        }
        case MapType::RANDOM: {
            ConfigMap m;
            return m;
        }
        case MapType::UNKNOWN:
        default: {
            ConfigMap m;
            return m;
        }
    }
}

// ================================================================
// 辅助：从 ConfigMap 中安全读取值
// ================================================================
inline bool has_key(const ConfigMap& m, const std::string& key) {
    return m.find(key) != m.end();
}

inline int get_int(const ConfigMap& m, const std::string& key, int default_val) {
    auto it = m.find(key);
    if (it == m.end()) return default_val;
    try { return std::stoi(it->second); }
    catch (...) { return default_val; }
}

inline float get_float(const ConfigMap& m, const std::string& key, float default_val) {
    auto it = m.find(key);
    if (it == m.end()) return default_val;
    try { return std::stof(it->second); }
    catch (...) { return default_val; }
}

inline bool get_bool(const ConfigMap& m, const std::string& key, bool default_val) {
    auto it = m.find(key);
    if (it == m.end()) return default_val;
    const std::string& s = it->second;
    return (s == "1" || s == "true" || s == "True" || s == "TRUE");
}

// ================================================================
// apply_map_tuning — 核心接口：根据地图类型调整 RuntimeConfig
//
// 逻辑：
//   对于 ConfigMap 中出现的每个 key：
//     - 如果对应的环境变量已设置 → 跳过（环境变量优先）
//     - 否则 → 用 ConfigMap 中的值覆盖 RuntimeConfig
//   ConfigMap 中未出现的 key → 不做任何修改
// ================================================================
inline void apply_map_tuning(const MapProfile& profile) {
    auto& c = cfg();
    ConfigMap preset = get_preset(profile.type);

    if (preset.empty()) {
        if (c.debug_level >= 1) {
            std::cerr << "[MapTuner] No tuning preset for map type: "
                      << profile.type_to_string()
                      << " (using defaults)\n";
        }
        return;
    }

    const auto& env_map = key_to_env();
    int applied = 0;

    // 宏：检查 key 是否在 preset 中，且对应环境变量未被手动设置，然后覆盖
    #define APPLY_IF(key, field, reader) \
        if (has_key(preset, key)) { \
            auto env_it = env_map.find(key); \
            bool env_set = (env_it != env_map.end() && std::getenv(env_it->second.c_str()) != nullptr); \
            if (!env_set) { \
                c.field = reader(preset, key, c.field); \
                applied++; \
            } \
        }

    APPLY_IF(ConfigKey::SCORE_MODE,             score_mode,             get_int);
    APPLY_IF(ConfigKey::USE_GREEDY_HEAP,        use_greedy_heap,        get_bool);
    APPLY_IF(ConfigKey::CANDIDATE_TOPK,         candidate_topk,         get_int);
    APPLY_IF(ConfigKey::CONGESTION_DECAY,       congestion_decay,       get_float);
    APPLY_IF(ConfigKey::DIFFICULTY_WEIGHT,      difficulty_weight,      get_float);
    APPLY_IF(ConfigKey::GRID_CELL_SIZE,         grid_cell_size,         get_int);
    APPLY_IF(ConfigKey::GRID_RADIUS,            grid_radius,            get_int);
    APPLY_IF(ConfigKey::CONGESTION_USE_HISTORY, congestion_use_history, get_bool);
    APPLY_IF(ConfigKey::REASSIGN_ENABLED,       reassign_enabled,       get_bool);

    #undef APPLY_IF

    // 日志输出
    if (c.debug_level >= 1) {
        std::cerr << "[MapTuner] Applied " << applied << " tuning(s) for map type: "
                  << profile.type_to_string() << "\n";
        for (const auto& [k, v] : preset) {
            std::cerr << "  " << k << " = " << v << "\n";
        }
    }
}

} // namespace optsvr

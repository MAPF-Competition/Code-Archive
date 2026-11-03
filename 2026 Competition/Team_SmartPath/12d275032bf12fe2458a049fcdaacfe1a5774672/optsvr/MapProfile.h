// optsvr/MapProfile.h — 地图特征识别与分类
// 在 initialize 阶段调用一次，分析地图结构特征
// 后续 scheduler / planner 根据 MapProfile 选择定制策略
#pragma once

#include "SharedEnv.h"
#include <string>
#include <vector>
#include <iostream>
#include <cmath>
#include <algorithm>
#include <numeric>

namespace optsvr {

// ================================================================
// MapType — 地图类型枚举
// ================================================================
enum class MapType {
    WAREHOUSE_SMALL,    // 仓库小图 (warehouse_small ~33×57, ~200 agents)
    WAREHOUSE_LARGE,    // 仓库大图 (warehouse_large ~140×500, ~5000 agents)
    SORTATION,          // 分拣中心 (sortation_large ~113×148, ~2000 agents)
    CITY,               // 城市街道 (Paris_1_256 ~256×256, ~250 agents)
    GAME,               // 游戏地图 (brc202d ~481×530, ~500 agents)
    RANDOM,             // 随机障碍 (random-32-32-20 ~32×32, ~100 agents)
    UNKNOWN             // 未匹配
};

// ================================================================
// MapSizeClass — 地图尺寸等级
// ================================================================
enum class MapSizeClass {
    TINY,       // < 2,000 cells
    SMALL,      // 2,000 ~ 10,000
    MEDIUM,     // 10,000 ~ 50,000
    LARGE,      // 50,000 ~ 200,000
    XLARGE      // > 200,000
};

// ================================================================
// CongestionLevel — agent 密度/拥塞等级
// ================================================================
enum class CongestionLevel {
    LOW,        // agent_density < 0.02
    MEDIUM,     // 0.02 ~ 0.10
    HIGH,       // 0.10 ~ 0.25
    EXTREME     // > 0.25
};

// ================================================================
// MapProfile — 完整的地图特征档案
// ================================================================
struct MapProfile {
    // ---- 基本分类 ----
    MapType         type         = MapType::UNKNOWN;
    MapSizeClass    size_class   = MapSizeClass::MEDIUM;
    CongestionLevel congestion   = CongestionLevel::MEDIUM;

    // ---- 原始尺寸参数 ----
    int  rows          = 0;
    int  cols          = 0;
    int  map_size      = 0;      // rows * cols
    int  n_agents      = 0;

    // ---- 障碍物统计 ----
    int  n_obstacles   = 0;      // 障碍物格子数
    int  n_free        = 0;      // 可通行格子数
    float obstacle_density = 0;  // n_obstacles / map_size

    // ---- agent 密度 ----
    float agent_density = 0;     // n_agents / n_free

    // ---- 连通性指标 ----
    float avg_degree   = 0;      // 每个可通行格的平均可通行邻居数 (0~4)
    int   bottleneck_count = 0;  // 度数 ≤ 1 的格子（死端/瓶颈）
    int   corridor_count   = 0;  // 度数 == 2 的格子（走廊/通道）
    int   junction_count   = 0;  // 度数 >= 3 的格子（交叉路口）

    // ---- 结构化特征 ----
    bool  is_structured    = false;  // 是否有规则通道（仓库型横竖通道）
    float row_regularity   = 0;     // 行方向通道规律性 (0~1)
    float col_regularity   = 0;     // 列方向通道规律性 (0~1)

    // ---- 衍生布尔标记 ----
    bool  is_large         = false;  // map_size > 50000
    bool  is_dense_agents  = false;  // agent_density > 0.10
    bool  is_open          = false;  // obstacle_density < 0.10
    bool  has_bottleneck   = false;  // bottleneck_count 占比较高

    // ---- 地图名称（调试用） ----
    std::string map_name;

    // ---- 打印函数 ----
    void print() const {
        std::cerr << "[MapProfile] ================================\n"
                  << "  map_name        = " << map_name << "\n"
                  << "  type            = " << type_to_string() << "\n"
                  << "  size_class      = " << size_class_to_string() << "\n"
                  << "  congestion      = " << congestion_to_string() << "\n"
                  << "  rows x cols     = " << rows << " x " << cols
                  << " (" << map_size << " cells)\n"
                  << "  n_agents        = " << n_agents << "\n"
                  << "  n_obstacles     = " << n_obstacles
                  << " (density=" << obstacle_density << ")\n"
                  << "  n_free          = " << n_free
                  << " (agent_density=" << agent_density << ")\n"
                  << "  avg_degree      = " << avg_degree << "\n"
                  << "  bottleneck/corridor/junction = "
                  << bottleneck_count << " / " << corridor_count
                  << " / " << junction_count << "\n"
                  << "  is_structured   = " << is_structured
                  << " (row_reg=" << row_regularity
                  << ", col_reg=" << col_regularity << ")\n"
                  << "  is_large=" << is_large
                  << " is_dense=" << is_dense_agents
                  << " is_open=" << is_open
                  << " has_bottleneck=" << has_bottleneck << "\n"
                  << "[MapProfile] ================================\n";
    }

    std::string type_to_string() const {
        switch (type) {
            case MapType::WAREHOUSE_SMALL: return "WAREHOUSE_SMALL";
            case MapType::WAREHOUSE_LARGE: return "WAREHOUSE_LARGE";
            case MapType::SORTATION:       return "SORTATION";
            case MapType::CITY:            return "CITY";
            case MapType::GAME:            return "GAME";
            case MapType::RANDOM:          return "RANDOM";
            case MapType::UNKNOWN:         return "UNKNOWN";
        }
        return "UNKNOWN";
    }

    std::string size_class_to_string() const {
        switch (size_class) {
            case MapSizeClass::TINY:   return "TINY";
            case MapSizeClass::SMALL:  return "SMALL";
            case MapSizeClass::MEDIUM: return "MEDIUM";
            case MapSizeClass::LARGE:  return "LARGE";
            case MapSizeClass::XLARGE: return "XLARGE";
        }
        return "MEDIUM";
    }

    std::string congestion_to_string() const {
        switch (congestion) {
            case CongestionLevel::LOW:     return "LOW";
            case CongestionLevel::MEDIUM:  return "MEDIUM";
            case CongestionLevel::HIGH:    return "HIGH";
            case CongestionLevel::EXTREME: return "EXTREME";
        }
        return "MEDIUM";
    }
};

// 前向声明
inline MapType identify_map_type(const MapProfile& p);

// ================================================================
// analyze_map — 分析地图特征，返回 MapProfile
// 在 initialize 阶段调用一次
// ================================================================
inline MapProfile analyze_map(const SharedEnvironment* env) {
    MapProfile p;
    p.map_name  = env->map_name;
    p.rows      = env->rows;
    p.cols      = env->cols;
    p.map_size  = env->rows * env->cols;
    p.n_agents  = env->num_of_agents;

    // ================================================================
    // Step 1: 障碍物统计
    // ================================================================
    p.n_obstacles = 0;
    for (int i = 0; i < p.map_size; i++) {
        if (env->map[i] == 1) p.n_obstacles++;
    }
    p.n_free = p.map_size - p.n_obstacles;
    p.obstacle_density = (p.map_size > 0)
        ? static_cast<float>(p.n_obstacles) / p.map_size : 0;
    p.agent_density = (p.n_free > 0)
        ? static_cast<float>(p.n_agents) / p.n_free : 0;

    // ================================================================
    // Step 2: 连通性分析 — 每个可通行格的可通行邻居数
    // ================================================================
    long long total_degree = 0;
    p.bottleneck_count = 0;
    p.corridor_count   = 0;
    p.junction_count   = 0;

    // 四方向偏移: East(+1), South(+cols), West(-1), North(-cols)
    const int dx[4] = {0, 1, 0, -1};
    const int dy[4] = {1, 0, -1, 0};

    for (int r = 0; r < p.rows; r++) {
        for (int c = 0; c < p.cols; c++) {
            int id = r * p.cols + c;
            if (env->map[id] == 1) continue; // 障碍物跳过

            int deg = 0;
            for (int d = 0; d < 4; d++) {
                int nr = r + dx[d];
                int nc = c + dy[d];
                if (nr >= 0 && nr < p.rows && nc >= 0 && nc < p.cols) {
                    int nid = nr * p.cols + nc;
                    if (env->map[nid] == 0) deg++;
                }
            }

            total_degree += deg;
            if (deg <= 1) p.bottleneck_count++;
            else if (deg == 2) p.corridor_count++;
            else p.junction_count++;  // deg >= 3
        }
    }
    p.avg_degree = (p.n_free > 0)
        ? static_cast<float>(total_degree) / p.n_free : 0;

    // ================================================================
    // Step 3: 结构化通道检测（仓库型横竖通道规律性）
    // ================================================================
    // 思路：统计每行/每列的可通行比例。
    // 如果存在交替的"全通行行"和"全障碍行"的规律，说明是仓库结构。
    //
    // row_regularity: 对所有行计算可通行率，然后看方差。
    //   仓库型地图：行可通行率呈双峰分布（有的行几乎全通行，有的行几乎全障碍）
    //   → 方差大 → regularity 高
    //   随机地图：各行可通行率都差不多 → 方差小 → regularity 低

    if (p.map_size > 0 && p.rows > 1 && p.cols > 1) {
        // 行通行率
        std::vector<float> row_free_ratio(p.rows);
        for (int r = 0; r < p.rows; r++) {
            int free_count = 0;
            for (int c = 0; c < p.cols; c++) {
                if (env->map[r * p.cols + c] == 0) free_count++;
            }
            row_free_ratio[r] = static_cast<float>(free_count) / p.cols;
        }

        // 列通行率
        std::vector<float> col_free_ratio(p.cols);
        for (int c = 0; c < p.cols; c++) {
            int free_count = 0;
            for (int r = 0; r < p.rows; r++) {
                if (env->map[r * p.cols + c] == 0) free_count++;
            }
            col_free_ratio[c] = static_cast<float>(free_count) / p.rows;
        }

        // 计算方差 → regularity
        auto compute_variance = [](const std::vector<float>& v) -> float {
            if (v.empty()) return 0;
            float mean = std::accumulate(v.begin(), v.end(), 0.0f) / v.size();
            float var = 0;
            for (float x : v) var += (x - mean) * (x - mean);
            return var / v.size();
        };

        float row_var = compute_variance(row_free_ratio);
        float col_var = compute_variance(col_free_ratio);

        // 归一化到 [0,1]：方差最大为 0.25（二值分布 0/1 各半）
        p.row_regularity = std::min(1.0f, row_var / 0.25f);
        p.col_regularity = std::min(1.0f, col_var / 0.25f);

        // 仓库型：至少一个方向的 regularity > 0.1
        p.is_structured = (p.row_regularity > 0.10f || p.col_regularity > 0.10f);
    }

    // ================================================================
    // Step 4: 尺寸等级分类
    // ================================================================
    if      (p.map_size < 2000)    p.size_class = MapSizeClass::TINY;
    else if (p.map_size < 10000)   p.size_class = MapSizeClass::SMALL;
    else if (p.map_size < 50000)   p.size_class = MapSizeClass::MEDIUM;
    else if (p.map_size < 200000)  p.size_class = MapSizeClass::LARGE;
    else                           p.size_class = MapSizeClass::XLARGE;

    // ================================================================
    // Step 5: 拥塞等级
    // ================================================================
    if      (p.agent_density < 0.02f)  p.congestion = CongestionLevel::LOW;
    else if (p.agent_density < 0.10f)  p.congestion = CongestionLevel::MEDIUM;
    else if (p.agent_density < 0.25f)  p.congestion = CongestionLevel::HIGH;
    else                               p.congestion = CongestionLevel::EXTREME;

    // ================================================================
    // Step 6: 衍生布尔标记
    // ================================================================
    p.is_large = (p.map_size > 50000);
    p.is_dense_agents = (p.agent_density > 0.10f);
    p.is_open = (p.obstacle_density < 0.10f);
    // 如果 bottleneck + corridor 占比 > 60% 的可通行格，视为高瓶颈
    p.has_bottleneck = (p.n_free > 0) &&
        (static_cast<float>(p.bottleneck_count + p.corridor_count) / p.n_free > 0.60f);

    // ================================================================
    // Step 7: 地图类型识别
    // ================================================================
    // 优先用 map_name 关键字匹配，然后用特征兜底
    p.type = identify_map_type(p);

    return p;
}

// ================================================================
// identify_map_type — 根据名称 + 特征判断地图类型
// ================================================================
inline MapType identify_map_type(const MapProfile& p) {
    const std::string& name = p.map_name;

    // ---- 名称匹配（优先级最高） ----
    // map_name 格式示例: "warehouse_small.map", "Paris_1_256.map", "brc202d.map"
    auto contains = [](const std::string& s, const std::string& sub) -> bool {
        // 大小写不敏感查找
        std::string sl = s, subl = sub;
        std::transform(sl.begin(), sl.end(), sl.begin(), ::tolower);
        std::transform(subl.begin(), subl.end(), subl.begin(), ::tolower);
        return sl.find(subl) != std::string::npos;
    };

    // 仓库型
    if (contains(name, "sortation")) return MapType::SORTATION;
    if (contains(name, "warehouse")) {
        return (p.map_size > 20000) ? MapType::WAREHOUSE_LARGE : MapType::WAREHOUSE_SMALL;
    }

    // 城市型
    if (contains(name, "paris") || contains(name, "berlin") ||
        contains(name, "london") || contains(name, "city") ||
        contains(name, "milan") || contains(name, "moscow")) {
        return MapType::CITY;
    }

    // 游戏型（MovingAI benchmark 地图）
    if (contains(name, "brc") || contains(name, "den") ||
        contains(name, "ht_") || contains(name, "lak") ||
        contains(name, "maze") || contains(name, "room") ||
        contains(name, "orz") || contains(name, "ost")) {
        return MapType::GAME;
    }

    // 随机型
    if (contains(name, "random") || contains(name, "empty")) {
        return MapType::RANDOM;
    }

    // ---- 名称未匹配，使用特征推断 ----

    // 高结构化 + 高障碍密度 → 仓库型
    if (p.is_structured && p.obstacle_density > 0.25f) {
        return (p.map_size > 20000) ? MapType::WAREHOUSE_LARGE : MapType::WAREHOUSE_SMALL;
    }

    // 中等障碍密度 + 不规则 + 大地图 → 可能是城市/游戏
    if (!p.is_structured && p.obstacle_density > 0.15f && p.map_size > 50000) {
        // 游戏地图通常障碍密度更高、有很多瓶颈
        if (p.has_bottleneck && p.obstacle_density > 0.30f) {
            return MapType::GAME;
        }
        return MapType::CITY;
    }

    // 小地图 + 中等障碍密度 → 随机
    if (p.map_size < 5000 && p.obstacle_density > 0.05f) {
        return MapType::RANDOM;
    }

    // 低障碍密度 → 开阔地图（归为随机/空旷）
    if (p.is_open) {
        return MapType::RANDOM;
    }

    return MapType::UNKNOWN;
}

// ================================================================
// 全局地图特征档案（单例，initialize 后可随处读取）
// ================================================================
inline MapProfile& map_profile() {
    static MapProfile instance;
    return instance;
}

} // namespace optsvr

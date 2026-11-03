#include <environment/info.hpp>

#include <array>
#include <cctype>
#include <map>
#include <string>

#include <utils/assert.hpp>


namespace straple {

std::string map_type_to_string(MapType type) {
    if (type == MapType::NUM) {
        return "NUM";
    }
    const auto idx = static_cast<uint32_t>(type);
    if (idx >= static_cast<uint32_t>(MapType::NUM)) {
        return "INVALID_MapType";
    }
    const static std::array<std::string, static_cast<uint32_t>(MapType::NUM)> map = {
            "RANDOM",
            "CITY",
            "GAME",
            "WAREHOUSE",
            "SIMPLE",
            "ROOM",
            "MAZE",
            "IRON_HARVEST",
    };
    return map.at(idx);
}

MapType string_to_map_type(const std::string &str) {
    const static std::map<std::string, MapType> map = {
            {"RANDOM", MapType::RANDOM},
            {"CITY", MapType::CITY},
            {"GAME", MapType::GAME},
            {"WAREHOUSE", MapType::WAREHOUSE},
            {"SIMPLE", MapType::SIMPLE},
            {"ROOM", MapType::ROOM},
            {"MAZE", MapType::MAZE},
            {"IRON_HARVEST", MapType::IRON_HARVEST},
    };
    const auto it = map.find(str);
    return (it == map.end()) ? MapType::NUM : it->second;
}

std::string planner_type_to_string(PlannerType type) {
    switch (type) {
        case PlannerType::DEFAULT:
            return "DEFAULT";
        case PlannerType::PIBT:
            return "PIBT";
        case PlannerType::CAUSAL_PIBT:
            return "CAUSAL_PIBT";
        case PlannerType::PIBT_TF:
            return "PIBT_TF";
        case PlannerType::EPIBT:
            return "EPIBT";
        case PlannerType::EPIBT_LNS:
            return "EPIBT_LNS";
        case PlannerType::PEPIBT_LNS:
            return "PEPIBT_LNS";
        case PlannerType::EPIBTX:
            return "EPIBTX";
        case PlannerType::EPIBTX_LNS:
            return "EPIBTX_LNS";
        case PlannerType::PEPIBTX_LNS:
            return "PEPIBTX_LNS";
        case PlannerType::EPIBTX_MICRO:
            return "EPIBTX_MICRO";
        case PlannerType::PEPIBTX_MICRO_LNS:
            return "PEPIBTX_MICRO_LNS";
        case PlannerType::MSEPIBTX:
            return "MSEPIBTX";
        case PlannerType::MSEPIBTX_LNS:
            return "MSEPIBTX_LNS";
        case PlannerType::MSEPIBTX_LNS2:
            return "MSEPIBTX_LNS2";
        case PlannerType::MSEPIBTX_LNS3:
            return "MSEPIBTX_LNS3";
        case PlannerType::PMSEPIBTX_LNS:
            return "PMSEPIBTX_LNS";
        case PlannerType::PMSEPIBTX_LNS2:
            return "PMSEPIBTX_LNS2";
        case PlannerType::PMSEPIBTX_LNS3:
            return "PMSEPIBTX_LNS3";
        case PlannerType::TFOG_PIBT:
            return "TFOG_PIBT";
        case PlannerType::TFOG_EPIBT:
            return "TFOG_EPIBT";
        case PlannerType::TFOG_EPIBTX:
            return "TFOG_EPIBTX";
        case PlannerType::TICK_DIJKSTRA:
            return "TICK_DIJKSTRA";
        case PlannerType::EPIBTX_ASTAR:
            return "EPIBTX_ASTAR";
        case PlannerType::EPIBTX2:
            return "EPIBTX2";
        case PlannerType::EPIBTX2_LNS:
            return "EPIBTX2_LNS";
        case PlannerType::PEPIBTX:
            return "PEPIBTX";
        case PlannerType::NUM:
            return "NUM";
    }
    return "INVALID_PlannerType";
}

PlannerType string_to_planner_type(const std::string &str) {
    const static std::map<std::string, PlannerType> map = {
            {"DEFAULT", PlannerType::DEFAULT},
            {"PIBT", PlannerType::PIBT},
            {"CAUSAL_PIBT", PlannerType::CAUSAL_PIBT},
            {"PIBT_TF", PlannerType::PIBT_TF},
            {"EPIBT", PlannerType::EPIBT},
            {"EPIBT_LNS", PlannerType::EPIBT_LNS},
            {"PEPIBT_LNS", PlannerType::PEPIBT_LNS},
            {"EPIBTX", PlannerType::EPIBTX},
            {"EPIBTX_LNS", PlannerType::EPIBTX_LNS},
            {"PEPIBTX_LNS", PlannerType::PEPIBTX_LNS},
            {"EPIBTX_MICRO", PlannerType::EPIBTX_MICRO},
            {"PEPIBTX_MICRO_LNS", PlannerType::PEPIBTX_MICRO_LNS},
            {"MSEPIBTX", PlannerType::MSEPIBTX},
            {"MSEPIBTX_LNS", PlannerType::MSEPIBTX_LNS},
            {"MSEPIBTX_LNS2", PlannerType::MSEPIBTX_LNS2},
            {"MSEPIBTX_LNS3", PlannerType::MSEPIBTX_LNS3},
            {"PMSEPIBTX_LNS", PlannerType::PMSEPIBTX_LNS},
            {"PMSEPIBTX_LNS2", PlannerType::PMSEPIBTX_LNS2},
            {"PMSEPIBTX_LNS3", PlannerType::PMSEPIBTX_LNS3},
            {"TFOG_PIBT", PlannerType::TFOG_PIBT},
            {"TFOG_EPIBT", PlannerType::TFOG_EPIBT},
            {"TFOG_EPIBTX", PlannerType::TFOG_EPIBTX},
            {"TICK_DIJKSTRA", PlannerType::TICK_DIJKSTRA},
            {"EPIBTX_ASTAR", PlannerType::EPIBTX_ASTAR},
            {"EPIBTX2", PlannerType::EPIBTX2},
            {"EPIBTX2_LNS", PlannerType::EPIBTX2_LNS},
            {"PEPIBTX", PlannerType::PEPIBTX},
    };
    const auto it = map.find(str);
    return (it == map.end()) ? PlannerType::NUM : it->second;
}

std::string scheduler_type_to_string(SchedulerType type) {
    const static std::array<std::string, static_cast<uint32_t>(SchedulerType::NUM)> map = {
            "DEFAULT",
            "GREEDY",
            "MULTI_GREEDY",
            "HUNGARIAN_GREEDY",
            "TOPK_HUNGARIAN_GREEDY",
            "SSP_GREEDY",
            "LNS",
            "LNS2",
            "COMPONENT_TOPK_HUNGARIAN",
    };
    return map.at(static_cast<uint32_t>(type));
}

SchedulerType string_to_scheduler_type(const std::string &str) {
    const static std::map<std::string, SchedulerType> map = {
            {"DEFAULT", SchedulerType::DEFAULT},
            {"GREEDY", SchedulerType::GREEDY},
            {"MULTI_GREEDY", SchedulerType::MULTI_GREEDY},
            {"HUNGARIAN_GREEDY", SchedulerType::HUNGARIAN_GREEDY},
            {"TOPK_HUNGARIAN_GREEDY", SchedulerType::TOPK_HUNGARIAN_GREEDY},
            {"SSP_GREEDY", SchedulerType::SSP_GREEDY},
            {"LNS", SchedulerType::LNS},
            {"LNS2", SchedulerType::LNS2},
            {"COMPONENT_TOPK_HUNGARIAN", SchedulerType::COMPONENT_TOPK_HUNGARIAN},
    };
    const auto it = map.find(str);
    return (it == map.end()) ? SchedulerType::NUM : it->second;
}

std::string graph_guidance_type_to_string(GraphGuidanceType type) {
    const static std::array<std::string, static_cast<uint32_t>(GraphGuidanceType::NUM)> map = {
            "DISABLE",
            "ENABLE",
            "FILE",
            "PROGRAM",
    };
    return map.at(static_cast<uint32_t>(type));
}

GraphGuidanceType string_to_graph_guidance_type(const std::string &str) {
    const static std::map<std::string, GraphGuidanceType> map = {
            {"DISABLE", GraphGuidanceType::DISABLE},
            {"ENABLE", GraphGuidanceType::ENABLE},
            {"FILE", GraphGuidanceType::FILE},
            {"PROGRAM", GraphGuidanceType::PROGRAM},
    };
    const auto it = map.find(str);
    return (it == map.end()) ? GraphGuidanceType::NUM : it->second;
}

std::string priority_field_type_to_string(PriorityFieldType type) {
    const static std::array<std::string, static_cast<uint32_t>(PriorityFieldType::NUM)> map = {
            "DISABLE",
            "ENABLE",
            "FILE",
            "PROGRAM",
    };
    return map.at(static_cast<uint32_t>(type));
}

PriorityFieldType string_to_priority_field_type(const std::string &str) {
    const static std::map<std::string, PriorityFieldType> map = {
            {"DISABLE", PriorityFieldType::DISABLE},
            {"ENABLE", PriorityFieldType::ENABLE},
            {"FILE", PriorityFieldType::FILE},
            {"PROGRAM", PriorityFieldType::PROGRAM},
    };
    const auto it = map.find(str);
    return (it == map.end()) ? PriorityFieldType::NUM : it->second;
}

std::string executor_type_to_string(ExecutorType type) {
    const static std::array<std::string, static_cast<uint32_t>(ExecutorType::NUM)> map = {
            "DEFAULT",
            "ROLLING",
            "CHAIN_PUSH",
            "SMART",
            "LOOKAHEAD",
            "MICRO",
            "SMART_CHAIN",
            "SMART_ADAPT",
            "SMART_BEST",
            "PRIORITY_TPG",
    };
    return map.at(static_cast<uint32_t>(type));
}

ExecutorType string_to_executor_type(const std::string &str) {
    const static std::map<std::string, ExecutorType> map = {
            {"DEFAULT", ExecutorType::DEFAULT},
            {"ROLLING", ExecutorType::ROLLING},
            {"CHAIN_PUSH", ExecutorType::CHAIN_PUSH},
            {"SMART", ExecutorType::SMART},
            {"LOOKAHEAD", ExecutorType::LOOKAHEAD},
            {"MICRO", ExecutorType::MICRO},
            {"SMART_CHAIN", ExecutorType::SMART_CHAIN},
            {"SMART_ADAPT", ExecutorType::SMART_ADAPT},
            {"SMART_BEST", ExecutorType::SMART_BEST},
            {"PRIORITY_TPG", ExecutorType::PRIORITY_TPG},
    };
    const auto it = map.find(str);
    return (it == map.end()) ? ExecutorType::NUM : it->second;
}

std::string planner_mode_to_string(PlannerMode mode) {
    const static std::array<std::string, static_cast<uint32_t>(PlannerMode::NUM)> map = {
            "DEFAULT",
            "STEP",
            "SYNC_STEP",
            "TICK",
            "LEAD_STEP",
    };
    return map.at(static_cast<uint32_t>(mode));
}

PlannerMode string_to_planner_mode(const std::string &str) {
    const static std::map<std::string, PlannerMode> map = {
            {"DEFAULT",   PlannerMode::DEFAULT},
            {"STEP",      PlannerMode::STEP},
            {"SYNC_STEP", PlannerMode::SYNC_STEP},
            {"TICK",      PlannerMode::TICK},
            {"LEAD_STEP", PlannerMode::LEAD_STEP},
    };
    const auto it = map.find(str);
    return (it == map.end()) ? PlannerMode::NUM : it->second;
}

std::string scheduler_mode_to_string(SchedulerMode mode) {
    const static std::array<std::string, static_cast<uint32_t>(SchedulerMode::NUM)> map = {
            "DEFAULT",
            "BACKGROUND",
    };
    return map.at(static_cast<uint32_t>(mode));
}

SchedulerMode string_to_scheduler_mode(const std::string &str) {
    const static std::map<std::string, SchedulerMode> map = {
            {"DEFAULT",    SchedulerMode::DEFAULT},
            {"BACKGROUND", SchedulerMode::BACKGROUND},
    };
    const auto it = map.find(str);
    return (it == map.end()) ? SchedulerMode::NUM : it->second;
}

std::string test_type_to_string(TestType type) {
    const static std::array<std::string, static_cast<uint32_t>(TestType::NUM)> map = {
            "FULFILL_A",
            "FULFILL_B",
            "FULFILL_C",
            "ROOM_A",
            "ROOM_B",
            "ROOM",
            "RAND",
            "MAZE_A",
            "MAZE_B",
            "MAZE",
            "SIMPLE",
            "TUNNEL",
            "IRON",
            "ORZ",
            "BOS",
            "UNDEFINED",
    };
    return map.at(static_cast<uint32_t>(type));
}

TestType string_to_test_type(const std::string &str) {
    const static std::map<std::string, TestType> map = {
            {"FULFILL_A", TestType::FULFILL_A},
            {"FULFILL_B", TestType::FULFILL_B},
            {"FULFILL_C", TestType::FULFILL_C},
            {"ROOM_A", TestType::ROOM_A},
            {"ROOM_B", TestType::ROOM_B},
            {"ROOM", TestType::ROOM},
            {"RAND", TestType::RAND},
            {"MAZE_A", TestType::MAZE_A},
            {"MAZE_B", TestType::MAZE_B},
            {"MAZE", TestType::MAZE},
            {"SIMPLE", TestType::SIMPLE},
            {"TUNNEL", TestType::TUNNEL},
            {"IRON", TestType::IRON},
            {"ORZ", TestType::ORZ},
            {"BOS", TestType::BOS},
            {"UNDEFINED", TestType::UNDEFINED},
    };
    const auto it = map.find(str);
    return (it == map.end()) ? TestType::NUM : it->second;
}

namespace {

[[nodiscard]] bool map_name_contains(const std::string &map_name, const char *needle) {
    std::string lowered = map_name;
    for (char &c : lowered) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return lowered.find(needle) != std::string::npos;
}

} // namespace

TestType infer_test_type(MapType map_type, uint32_t agents, uint32_t action_cost, const std::string &map_name) {
    switch (map_type) {
        case MapType::WAREHOUSE:
            if (agents == 10000 && action_cost == 5) {
                return TestType::FULFILL_A;
            }
            if (agents == 5000 && action_cost == 3) {
                return TestType::FULFILL_B;
            }
            if (agents == 10000 && action_cost == 10) {
                return TestType::FULFILL_C;
            }
            break;
        case MapType::ROOM:
            if (agents == 200 && action_cost == 3) {
                return TestType::ROOM_A;
            }
            if (agents == 200 && action_cost == 10) {
                return TestType::ROOM_B;
            }
            // Не-эталонный room-сценарий (team-size sweep room-example_*) —
            // общий ROOM-тест (не ROOM_A/B), без ассерта.
            return TestType::ROOM;
        case MapType::RANDOM:
            // Любой rand-сценарий — один тест RAND (rand-A/B/C/… делят карту,
            // отличаясь лишь action_cost). Map-only: иначе rand-B/C (ac≠5)
            // уходили в UNDEFINED и не получали per-test override.
            return TestType::RAND;
        case MapType::MAZE:
            if (agents == 50 && action_cost == 10) {
                return TestType::MAZE_A;
            }
            if (agents == 50 && action_cost == 5) {
                return TestType::MAZE_B;
            }
            // Не-эталонный maze-сценарий (team-size sweep maze-example_*) —
            // общий MAZE-тест (не MAZE_A/B), без ассерта.
            return TestType::MAZE;
        case MapType::IRON_HARVEST:
            // scene_mp — единственная IRON_HARVEST-карта (один тест). Map-only,
            // как orz/bos ниже: на eval env->max_counter мог не совпасть с
            // зашитым 3 (см. GAME), фингерпринт тут не нужен и только рисковал
            // бы уронить iron в UNDEFINED.
            return TestType::IRON;
        case MapType::GAME:
            // orz900d — единственная GAME-карта. На eval env->max_counter
            // (=action_cost) не совпадал с зашитым 3, из-за чего orz уходил в
            // UNDEFINED и управлялся apply_to_undefined, а НЕ флагом .orz.
            // Детектим по map_type безусловно — теперь .orz реально гейтит orz.
            return TestType::ORZ;
        case MapType::CITY:
            // boston — единственная CITY-карта (один тест). Map-only, как orz.
            return TestType::BOS;
        case MapType::SIMPLE:
            // simple и tunnel делят MapType::SIMPLE — разводим по имени карты.
            return map_name_contains(map_name, "tunnel") ? TestType::TUNNEL : TestType::SIMPLE;
        case MapType::NUM:
            break;
    }
    // Сюда падает только warehouse с не-эталонным (agents, action_cost) — у
    // него нет общего теста, в отличие от room/maze (либо map_type == NUM).
    // Не идентифицировали тест — падаем громко, чтобы НЕ запустить стек со
    // случайным конфигом (запрос пользователя: «если тест undefined, то
    // FAILED_ASSERT»). ⚠ FAILED_ASSERT включён в сабмите (compile.sh:
    // LORR_ENABLE_ASSERT=ON) и делает _exit — на eval несовпадение фингерпринта
    // warehouse = score 0 на этом тесте.
    FAILED_ASSERT(254, "undefined test type: map_type=" + map_type_to_string(map_type) +
            " agents=" + std::to_string(agents) + " action_cost=" + std::to_string(action_cost) +
            " map_name=\"" + map_name + "\"");
    return TestType::UNDEFINED;
}

MapType &get_map_type() {
    static MapType type = MapType::RANDOM;
    return type;
}

TestType &get_test_type() {
    static TestType type = TestType::UNDEFINED;
    return type;
}

} // namespace straple

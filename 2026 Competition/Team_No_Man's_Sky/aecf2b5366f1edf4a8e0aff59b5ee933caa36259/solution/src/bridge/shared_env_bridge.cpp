#include <bridge/shared_env_bridge.hpp>
#include <bridge/shared_env_bridge_internal.hpp>

#include "ActionModel.h"
#include "const.h"
#include "Plan.h"
#include "SharedEnv.h"
#include "States.h"
#include "Tasks.h"
#include <environment/action_model.hpp>
#include <utils/config.hpp>
#include <utils/env.hpp>

#include <atomic>
#include <mutex>
#include <type_traits>

#include <environment/environment.hpp>
#include <environment/gg_topology_passes.hpp>
#include <environment/graph.hpp>
#include <environment/graph_guidance.hpp>
#include <environment/guidance_map.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/component_field.hpp>
#include <environment/priority_field.hpp>
#include <environment/action_model.hpp>
#include <environment/position.hpp>
#include <bridge/world.hpp>
#include <planner/causal_pibt/planner.hpp>
#include <planner/tfog_pibt/planner.hpp>
#include <planner/traffic_flow/traffic_flow.hpp>
#include <planner/epibt/epibt.hpp>
#include <planner/epibt/epibt_lns.hpp>
#include <planner/epibtx/epibtx.hpp>
#include <planner/epibtx_lns/epibtx_lns.hpp>
#include <planner/pepibtx/pepibtx_lns2.hpp>
#include <planner/msepibtx/msepibtx.hpp>
#include <planner/msepibtx/msepibtx_lns.hpp>
#include <planner/msepibtx/msepibtx_lns2.hpp>
#include <planner/msepibtx/msepibtx_lns3.hpp>
#include <planner/msepibtx/pmsepibtx_lns.hpp>
#include <planner/msepibtx/pmsepibtx_lns2.hpp>
#include <planner/msepibtx/pmsepibtx_lns3.hpp>
#include <planner/msepibtx/traffic_counter.hpp>
#include <planner/epibt/operations.hpp>
#include <planner/epibt/operations_map.hpp>
#include <planner/epibt/pepibt_lns.hpp>
#include <planner/pibt/pibt.hpp>
#include <environment/task.hpp>
#include <utils/assert.hpp>
#include <utils/log.hpp>
#include <utils/time.hpp>

#include <algorithm>
#include <chrono>
#include <climits>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <string>
#include <unordered_set>
#include <vector>

namespace straple::bridge::detail {

// ---------------------------------------------------------------------------
// Process / env helpers (debug flags; optional agent_size override for ActionModel)
// ---------------------------------------------------------------------------

[[nodiscard]] bool env_flag(const char *name) {
    return env_bool(name, false);
}

// Bridge-кэш task-данных: см. описание в shared_env_bridge_internal.hpp.
// Заполняется в начале `plan_paths_impl` (которая вызывается через
// `MAPFPlanner::plan` каждый тяжёлый planner-cycle, в т.ч. при
// MICRO_PLANNER=ENABLE — early-return на ENABLE стоит ниже снимка).
// Читается в executor (`next_command_micro_planner`) под тем же мьютексом.
TaskDataCache &get_task_data_cache() {
    static TaskDataCache cache;
    return cache;
}

std::mutex &task_data_cache_mutex() {
    static std::mutex m;
    return m;
}

// ---------------------------------------------------------------------------
// Backend one-time init (graph, heuristics, operations when EPIBT family)
// ---------------------------------------------------------------------------

// Записываются один раз под std::call_once в ensure_backend, читаются с других
// потоков (scheduler-worker/planner) → atomic (защита от torn read init-гонки).
std::atomic<bool> backend_ready{false};
// No Straple graph/heuristics/EPIBT path: Iron Harvest (huge grid), game/orz900 (huge heuristics RAM), wait-only plan.
std::atomic<bool> backend_straple_stub{false};

[[nodiscard]] std::string trim_spaces(const std::string &s) {
    size_t i = 0;
    while (i < s.size() && (s[i] == ' ' || s[i] == '\t')) {
        i++;
    }
    size_t j = s.size();
    while (j > i && (s[j - 1] == ' ' || s[j - 1] == '\t')) {
        j--;
    }
    return s.substr(i, j - i);
}

[[nodiscard]] MapType infer_map_type_from_map_basename(const std::string &map_name) {
    std::string s = map_name;
    for (char &c : s) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    if (s.find("scene_mp") != std::string::npos) {
        return MapType::IRON_HARVEST;
    }
    if (s.find("boston") != std::string::npos) {
        return MapType::CITY;
    }
    if (s.find("orz900") != std::string::npos) {
        return MapType::GAME;
    }
    if (s.find("warehouse") != std::string::npos) {
        return MapType::WAREHOUSE;
    }
    if (s.find("simple") != std::string::npos) {
        return MapType::SIMPLE;
    }
    if (s.find("tunnel") != std::string::npos) {
        return MapType::SIMPLE;
    }
    if (s.find("room-") != std::string::npos || s.find("room_") != std::string::npos) {
        return MapType::ROOM;
    }
    if (s.find("maze-") != std::string::npos || s.find("maze_") != std::string::npos) {
        return MapType::MAZE;
    }
    if (s.find("random-") != std::string::npos) {
        return MapType::RANDOM;
    }
    FAILED_ASSERT(255, "undefined map type");
    return MapType::RANDOM;
}

// Применить per-test config override (декларативный реестр TestType → правки
// конфига, straple::config::test_config_override). Вызывается ОДИН раз после
// инференса test_type, ДО первого планинга. Явный LORR_* env сильнее таблицы;
// вся таблица целиком выключается LORR_TEST_OVERRIDES=0 (байт-в-байт flagship,
// для A/B и отката).
//
// Сейчас таблица флипает planner.mode STEP → SYNC_STEP на малых картах
// (tunnel/simple/maze-A/B/generic/room-A/B/generic): async-STEP планирует по
// predicted-состоянию следующего boundary, прогноз промахивается из-за
// симуляторных delays, и синхронное решение на ФАКТИЧЕСКОМ состоянии выигрывает
// по throughput (A/B 2026-06-27: simple +27%, tunnel +10%, maze +7%, room +2%;
// см. solution/readme/planners/planner_modes.md). rand НЕ флипаем (на d4 SYNC
// регрессирует −10.6%). fulfill/iron/orz/bos остаются на flagship STEP.
void apply_test_config_overrides() {
    const char *toggle = std::getenv("LORR_TEST_OVERRIDES");
    const bool overrides_disabled = (toggle != nullptr && toggle[0] == '0' && toggle[1] == '\0');
    if (overrides_disabled) {
        return;
    }
    const TestType test_type = get_test_type();
    const config::TestConfigOverride test_override = config::test_config_override(test_type);

    if (test_override.planner_mode != PlannerMode::NUM) {
        const char *explicit_mode = std::getenv("LORR_PLANNER_MODE");
        const bool mode_pinned = (explicit_mode != nullptr && explicit_mode[0] != '\0');
        // Флипаем только из STEP (flagship-дефолт): DEFAULT обязателен для stock
        // planner'а на S-track, TICK не трогаем — оба остаются как заданы.
        if (!mode_pinned && get_config().planner.mode == PlannerMode::STEP) {
            set_planner_mode(test_override.planner_mode);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: planner.mode STEP -> ",
                planner_mode_to_string(test_override.planner_mode), " for test_type=",
                test_type_to_string(test_type));
        }
    }

    if (test_override.step_lead_ticks >= 0) {
        const char *explicit_lead = std::getenv("LORR_STEP_LEAD_TICKS");
        const bool lead_pinned = (explicit_lead != nullptr && explicit_lead[0] != '\0');
        // Per-map lead-time X для LEAD_STEP (planning-54). Явный LORR_STEP_LEAD_TICKS
        // сильнее таблицы. Кламп [0, action_cost] делает step_lead_ticks() в executor.
        if (!lead_pinned) {
            set_step_lead_ticks(test_override.step_lead_ticks);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: planner.step_lead_ticks -> ",
                test_override.step_lead_ticks, " for test_type=",
                test_type_to_string(test_type));
        }
    }

    if (test_override.disable_congestion) {
        // Зануляет dijkstra/stuck/anticipatory lambdas (каждую — только если её
        // LORR_EPIBTX_*_LAMBDA не задан явно). Делает «DHM off» robust к флипу
        // *_random_only-гейтов. См. config::test_config_override (case ORZ).
        set_epibtx_congestion_disabled();
        LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: EPIBTX congestion "
            "(dijkstra/stuck/anticipatory) disabled for test_type=",
            test_type_to_string(test_type));
    }

    if (test_override.planner_type != PlannerType::NUM) {
        const char *explicit_planner = std::getenv("LORR_PLANNER");
        const bool planner_pinned = (explicit_planner != nullptr && explicit_planner[0] != '\0');
        // Per-map planner-type: orz/bos/fulfill-C/iron хотят plain EPIBTX, не
        // LNS-флагман. Применяется ДО первого solve; STEP-воркер пересоздаёт
        // инстанс при смене типа. Явный LORR_PLANNER сильнее таблицы.
        if (!planner_pinned && get_config().planner.type != test_override.planner_type) {
            const PlannerType prev = get_config().planner.type;
            set_planner_type(test_override.planner_type);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: planner.type ",
                planner_type_to_string(prev), " -> ",
                planner_type_to_string(test_override.planner_type), " for test_type=",
                test_type_to_string(test_type));
        }
    }

    if (test_override.epibt_depth != 0) {
        const char *explicit_depth = std::getenv("LORR_EPIBT_DEPTH");
        const bool depth_pinned = (explicit_depth != nullptr && explicit_depth[0] != '\0');
        // Применяется ДО ensure_backend→init_operations (operations строятся по
        // этой глубине). Явный LORR_EPIBT_DEPTH сильнее таблицы.
        if (!depth_pinned && get_config().planner.epibt.depth != test_override.epibt_depth) {
            const uint32_t prev = get_config().planner.epibt.depth;
            set_epibt_depth(test_override.epibt_depth);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: planner.epibt.depth ",
                prev, " -> ", test_override.epibt_depth, " for test_type=",
                test_type_to_string(test_type));
        }
    }

    if (test_override.robot_power_exponent >= 0.0) {
        const char *explicit_exp = std::getenv("LORR_EPIBTX_ROBOT_POWER_EXPONENT");
        if (explicit_exp == nullptr || explicit_exp[0] == '\0') {
            set_epibtx_robot_power_exponent(test_override.robot_power_exponent);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: epibtx.robot_power_exponent -> ",
                test_override.robot_power_exponent, " for test_type=", test_type_to_string(test_type));
        }
    }

    if (test_override.inherit_bonus >= 0.0) {
        const char *explicit_inh = std::getenv("LORR_EPIBTX_INHERIT_BONUS");
        if (explicit_inh == nullptr || explicit_inh[0] == '\0') {
            set_epibtx_inherit_bonus(test_override.inherit_bonus);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: epibtx.inherit_bonus -> ",
                test_override.inherit_bonus, " for test_type=", test_type_to_string(test_type));
        }
    }

    if (test_override.obj_uniform_power >= 0) {
        const char *explicit_uni = std::getenv("LORR_EPIBTX_OBJ_UNIFORM_POWER");
        if (explicit_uni == nullptr || explicit_uni[0] == '\0') {
            set_epibtx_obj_uniform_power(test_override.obj_uniform_power != 0);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: epibtx.obj_uniform_power -> ",
                (test_override.obj_uniform_power != 0), " for test_type=", test_type_to_string(test_type));
        }
    }

    if (test_override.heat_priority_lambda >= 0.0) {
        const char *explicit_heat = std::getenv("LORR_EPIBTX_HEAT_PRIORITY_LAMBDA");
        if (explicit_heat == nullptr || explicit_heat[0] == '\0') {
            set_epibtx_heat_priority_lambda(test_override.heat_priority_lambda);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: epibtx.heat_priority_lambda -> ",
                test_override.heat_priority_lambda, " for test_type=", test_type_to_string(test_type));
        }
    }

    if (test_override.dist_compress_scale >= 0.0) {
        const char *explicit_dc = std::getenv("LORR_EPIBTX_DIST_COMPRESS_SCALE");
        if (explicit_dc == nullptr || explicit_dc[0] == '\0') {
            set_epibtx_dist_compress_scale(test_override.dist_compress_scale);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: epibtx.dist_compress_scale -> ",
                test_override.dist_compress_scale, " for test_type=", test_type_to_string(test_type));
        }
    }

    // AGENT_PRIORITY history-boost per-map (delay/LET/stuck). Гейтинг живёт здесь, а НЕ
    // в планере (планер типа карты не знает). Env-precedence: явный LORR_EPIBTX_AP_*_LAMBDA
    // сильнее таблицы. < 0 в override → не трогаем (config-дефолт 0 = off).
    if (test_override.ap_delay_lambda >= 0.0) {
        const char *explicit_apd = std::getenv("LORR_EPIBTX_AP_DELAY_LAMBDA");
        if (explicit_apd == nullptr || explicit_apd[0] == '\0') {
            set_epibtx_ap_delay_lambda(test_override.ap_delay_lambda);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: epibtx.ap_delay_lambda -> ",
                test_override.ap_delay_lambda, " for test_type=", test_type_to_string(test_type));
        }
    }
    if (test_override.ap_let_lambda >= 0.0) {
        const char *explicit_apl = std::getenv("LORR_EPIBTX_AP_LET_LAMBDA");
        if (explicit_apl == nullptr || explicit_apl[0] == '\0') {
            set_epibtx_ap_let_lambda(test_override.ap_let_lambda);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: epibtx.ap_let_lambda -> ",
                test_override.ap_let_lambda, " for test_type=", test_type_to_string(test_type));
        }
    }
    if (test_override.ap_stuck_lambda >= 0.0) {
        const char *explicit_aps = std::getenv("LORR_EPIBTX_AP_STUCK_LAMBDA");
        if (explicit_aps == nullptr || explicit_aps[0] == '\0') {
            set_epibtx_ap_stuck_lambda(test_override.ap_stuck_lambda);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: epibtx.ap_stuck_lambda -> ",
                test_override.ap_stuck_lambda, " for test_type=", test_type_to_string(test_type));
        }
    }

    // TrafficFlow congestion-presence per-map (density-штраф, избегать скоплений).
    // maze-A/B: λ=1 (3-run свип 2026-07-14). Включает presence+follow+congestion.
    // Явный LORR_EPIBTX_TFLOW_CONGESTION_PENALTY_LAMBDA сильнее таблицы.
    if (test_override.tflow_congestion_lambda >= 0.0) {
        const char *explicit_tfc = std::getenv("LORR_EPIBTX_TFLOW_CONGESTION_PENALTY_LAMBDA");
        if (explicit_tfc == nullptr || explicit_tfc[0] == '\0') {
            set_epibtx_tflow_congestion(test_override.tflow_congestion_lambda);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: epibt.tflow_congestion -> ",
                test_override.tflow_congestion_lambda, " for test_type=", test_type_to_string(test_type));
        }
    }

    // TASK 60 (planning-52): per-map arrive-бонус multi-component LNS-метрики
    // (fulfill-A λ=0.5, +4.6%). Явный LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA сильнее таблицы.
    if (test_override.mobj_arrive_lambda >= 0.0) {
        const char *explicit_arrive = std::getenv("LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA");
        if (explicit_arrive == nullptr || explicit_arrive[0] == '\0') {
            set_epibtx_mobj_arrive_lambda(test_override.mobj_arrive_lambda);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: epibtx.mobj_arrive_lambda -> ",
                test_override.mobj_arrive_lambda, " for test_type=", test_type_to_string(test_type));
        }
    }

    if (get_config().track == config::Track::SCHEDULER && test_override.active_nearest_fraction >= 0.0) {
        // Per-map fleet-throttle («disabling agents»): держать активным
        // ceil(f·N) роботов, остальным free scheduler выдаёт -1. ТОЛЬКО под
        // track==SCHEDULER (S-track сабмит: stock planner уводит -1 к dummy_goals);
        // на Combined-флагмане track!=SCHEDULER → not applied (наш планер паркует
        // иначе, throttle там не тюнился). Применяется до первого scheduler-
        // вызова; явный LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION сильнее таблицы.
        // См. config::test_config_override (case ORZ/FULFILL_*/IRON/BOS).
        const char *explicit_anf = std::getenv("LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION");
        const bool anf_pinned = (explicit_anf != nullptr && explicit_anf[0] != '\0');
        if (!anf_pinned) {
            set_scheduler_active_nearest_fraction(test_override.active_nearest_fraction);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: scheduler."
                "active_nearest_fraction -> ", test_override.active_nearest_fraction,
                " for test_type=", test_type_to_string(test_type));
        }
    }

    if (get_config().track == config::Track::SCHEDULER && test_override.spread_active_zone > 0u) {
        // Per-map spatial-spread active set (поверх fleet-throttle): держать
        // активный флот РАЗНЕСЁННЫМ по зонам вместо F·N ближайших → параллельные
        // коридоры game-карты → +9-10% finished на orz (scheduling-21). ТОЛЬКО под
        // track==SCHEDULER (S-track сабмит). Явный LORR_SCHEDULER_SPREAD_ACTIVE_ZONE
        // сильнее таблицы. См. config::test_config_override (case ORZ).
        const char *explicit_spread = std::getenv("LORR_SCHEDULER_SPREAD_ACTIVE_ZONE");
        const bool spread_pinned = (explicit_spread != nullptr && explicit_spread[0] != '\0');
        if (!spread_pinned) {
            set_scheduler_spread_active_zone(test_override.spread_active_zone);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: scheduler."
                "spread_active_zone -> ", test_override.spread_active_zone,
                " for test_type=", test_type_to_string(test_type));
        }
    }

    if (test_override.scheduler_type != SchedulerType::NUM) {
        // Per-map тип шедулера (флаг юзера 2026-07-17: maze-семейство →
        // COMPONENT_TOPK_HUNGARIAN). Безопасно: на картах без нарисованного
        // COMPONENT-поля этот шедулер байт-в-байт TOPK_HUNGARIAN_GREEDY.
        // Явный LORR_SCHEDULER сильнее таблицы. Применяется в ensure_backend
        // ДО первого построения шедулера (как strack_profile.mode).
        const char *explicit_scheduler = std::getenv("LORR_SCHEDULER");
        const bool scheduler_pinned = (explicit_scheduler != nullptr && explicit_scheduler[0] != '\0');
        if (!scheduler_pinned && get_config().scheduler.type != test_override.scheduler_type) {
            set_scheduler_type(test_override.scheduler_type);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: scheduler.type -> ",
                scheduler_type_to_string(test_override.scheduler_type),
                " for test_type=", test_type_to_string(test_type));
        }
    }

    if (test_override.component_lambda >= 0.0) {
        // Per-map вес component-штрафа COMPONENT_TOPK_HUNGARIAN (граф компонент
        // из COMPONENT-блока GG-редактора). No-op при других типах шедулера,
        // поэтому без track-гейта (шедулер наш на Combined И Scheduling).
        // Явный LORR_SCHEDULER_COMPONENT_LAMBDA сильнее таблицы.
        // См. config::test_config_override (case MAZE_A/MAZE_B).
        const char *explicit_component = std::getenv("LORR_SCHEDULER_COMPONENT_LAMBDA");
        const bool component_pinned = (explicit_component != nullptr && explicit_component[0] != '\0');
        if (!component_pinned) {
            set_scheduler_component_lambda(test_override.component_lambda);
            LOG(BRIDGE, DEBUG, "[straple_bridge] test_override: scheduler."
                "component_lambda -> ", test_override.component_lambda,
                " for test_type=", test_type_to_string(test_type));
        }
    }

    // S-track per-map профиль scheduler'а (opt-in LORR_SCHEDULER_STRACK_PROFILE=1):
    // fulfill/iron → sync+reassign-off (+ sw на fulfill), остальные → BG+reassign.
    // Явные LORR_SCHEDULER_MODE / LORR_SCHEDULER_REASSIGN /
    // LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT сильнее профиля.
    if (get_config().scheduler.strack_profile) {
        const config::StrackSchedulerOverride profile =
                config::strack_scheduler_override(test_type);
        const char *explicit_sched_mode = std::getenv("LORR_SCHEDULER_MODE");
        const bool sched_mode_pinned =
                (explicit_sched_mode != nullptr && explicit_sched_mode[0] != '\0');
        if (!sched_mode_pinned && profile.mode != SchedulerMode::NUM
                && get_config().scheduler.mode != profile.mode) {
            set_scheduler_mode(profile.mode);
            LOG(BRIDGE, DEBUG, "[straple_bridge] strack_profile: scheduler.mode -> ",
                scheduler_mode_to_string(profile.mode), " for test_type=",
                test_type_to_string(test_type));
        }
        const char *explicit_reassign = std::getenv("LORR_SCHEDULER_REASSIGN");
        const bool reassign_pinned =
                (explicit_reassign != nullptr && explicit_reassign[0] != '\0');
        if (!reassign_pinned && profile.reassign >= 0) {
            set_scheduler_reassign(profile.reassign != 0);
            LOG(BRIDGE, DEBUG, "[straple_bridge] strack_profile: scheduler.enable_reassign -> ",
                (profile.reassign != 0), " for test_type=", test_type_to_string(test_type));
        }
        const char *explicit_sw = std::getenv("LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT");
        const bool sw_pinned = (explicit_sw != nullptr && explicit_sw[0] != '\0');
        if (!sw_pinned && profile.topk_source_weight > 0) {
            set_topk_source_weight(profile.topk_source_weight);
            LOG(BRIDGE, DEBUG, "[straple_bridge] strack_profile: topk source_weight -> ",
                profile.topk_source_weight, " for test_type=", test_type_to_string(test_type));
        }
    }

    // Per-tick планировщик на ROOM/RANDOM (гейт LORR_STEP_PERIOD_SMALL_MAPS>0; сам период —
    // в step_boundary_period). Докручиваем два параметра, раскрывающие режим (infinity_dense.md):
    // depth=4 (глубже горизонт) + сильная inertia (inherit_bonus=256, гасит coordination-
    // thrashing при частом реплане). Только там, где per-tick выигрывает над флагман-SYNC:
    // room +14.6%, rand +14.2%. Явные LORR_EPIBT_DEPTH / LORR_EPIBTX_INHERIT_BONUS сильнее.
    {
        const char *pertick_env = std::getenv("LORR_STEP_PERIOD_SMALL_MAPS");
        const bool pertick_on = (pertick_env != nullptr && pertick_env[0] != '\0'
                                 && std::atoi(pertick_env) > 0);
        const MapType mt = get_map_type();
        if (pertick_on && (mt == MapType::RANDOM || mt == MapType::ROOM)) {
            // Гейт = «включить per-tick режим» → depth=4 и сильная inertia — его часть,
            // форсируем (даже поверх заданного depth: режим доминирует). depth ниже 4
            // только поднимаем (не режем более глубокий, если задан явно выше).
            if (get_config().planner.epibt.depth < 4) {
                set_epibt_depth(4);
                LOG(BRIDGE, DEBUG, "[straple_bridge] pertick: epibt.depth -> 4 for ",
                    map_type_to_string(mt));
            }
            const char *explicit_ib = std::getenv("LORR_EPIBTX_INHERIT_BONUS");
            if (explicit_ib == nullptr || explicit_ib[0] == '\0') {
                set_epibtx_inherit_bonus(256.0);
                LOG(BRIDGE, DEBUG, "[straple_bridge] pertick: epibtx.inherit_bonus -> 256 for ",
                    map_type_to_string(mt));
            }
        }
    }
}

void bootstrap_map_type_from_shared_env_once(const SharedEnvironment *env) {
    // call_once гарантирует, что запись get_map_type() видна всем потокам ДО
    // того, как любой из них вернётся отсюда. Прежняя схема (static bool done;
    // done=true ПЕРЕД записью map_type) давала гонку: planner- и scheduler-init
    // зовут bootstrap из разных потоков, второй видел done=true, но читал ещё
    // дефолтный RANDOM → infer_test_type давал RAND для не-random карты
    // (воспроизведено на room-150: map_type=ROOM, но test_type=RAND).
    static std::once_flag flag;
    std::call_once(flag, [env]() {
        std::string source = "map_basename_inference";
        if (const char *raw = std::getenv("LORR_STRAPLE_MAP_TYPE")) {
            if (raw[0] != '\0') {
                const std::string tok = trim_spaces(std::string(raw));
                const MapType parsed = string_to_map_type(tok);
                if (parsed != MapType::NUM) {
                    get_map_type() = parsed;
                    source = "LORR_STRAPLE_MAP_TYPE";
                } else {
                    LOG(BRIDGE, WARN, "[straple_bridge] warning: LORR_STRAPLE_MAP_TYPE=\"", tok,
                        "\" is not a known MapType; inferring from map_name instead.");
                    get_map_type() = infer_map_type_from_map_basename(env->map_name);
                    source = "map_basename_inference (invalid LORR_STRAPLE_MAP_TYPE)";
                }
            } else {
                get_map_type() = infer_map_type_from_map_basename(env->map_name);
            }
        } else {
            get_map_type() = infer_map_type_from_map_basename(env->map_name);
        }

        LOG(BRIDGE, DEBUG, "[straple_bridge] map_type initialized: ", map_type_to_string(get_map_type()), " (source=", source,
            ", map_name=\"", env->map_name, "\", rows=", env->rows, ", cols=", env->cols, ")");
    });
}

[[nodiscard]] bool iron_harvest_memory_stub_requested(const SharedEnvironment *env) {
    if (env == nullptr) {
        return false;
    }
    if (get_map_type() == MapType::IRON_HARVEST) {
        return true;
    }
    // example_problems/iron_harvest.domain/maps/scene_mp_2p_01.map → map_name from driver
    const std::string &mn = env->map_name;
    return mn.find("scene_mp_2p") != std::string::npos;
}

[[nodiscard]] bool game_orz_memory_stub_requested(const SharedEnvironment *env) {
    if (env == nullptr) {
        return false;
    }
    if (get_map_type() == MapType::GAME) {
        return true;
    }
    std::string s = env->map_name;
    for (char &c : s) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s.find("orz900") != std::string::npos;
}

// Все runtime-параметры (planner / scheduler / guidance / executor + числа)
// читаются из единой `straple::get_config()` (utils/config.{hpp,cpp}). Bridge
// своих env-резолверов больше не имеет — call-site'ы используют
// `get_config().<field>` напрямую.

// Planners that use the EPIBT operation-horizon search (shared init_operations /
// OperationsMap, shared horizon post-processing). PIBT / CausalPIBT / PIBT_TF
// use different machinery and fall outside this set.
[[nodiscard]] bool planner_is_epibt_family(PlannerType pt) {
    switch (pt) {
        case PlannerType::EPIBT:
        case PlannerType::EPIBT_LNS:
        case PlannerType::PEPIBT_LNS:
        case PlannerType::EPIBTX:
        case PlannerType::EPIBTX_ASTAR:
        case PlannerType::EPIBTX2:
        case PlannerType::EPIBTX2_LNS:
        case PlannerType::EPIBTX_LNS:
        case PlannerType::PEPIBTX_LNS:
        case PlannerType::PEPIBTX:
        case PlannerType::EPIBTX_MICRO:
        case PlannerType::PEPIBTX_MICRO_LNS:
        case PlannerType::TICK_DIJKSTRA:
        case PlannerType::MSEPIBTX:
        case PlannerType::MSEPIBTX_LNS:
        case PlannerType::MSEPIBTX_LNS2:
        case PlannerType::MSEPIBTX_LNS3:
        case PlannerType::PMSEPIBTX_LNS:
        case PlannerType::PMSEPIBTX_LNS2:
        case PlannerType::PMSEPIBTX_LNS3:
        case PlannerType::TFOG_EPIBT:
        case PlannerType::TFOG_EPIBTX:
            // TFOG_EPIBT[X] внутри bridge-dispatch перехватывается отдельной
            // веткой `plan_paths_tfog_epibt[x]` ДО `plan_paths_epibt_family` —
            // здесь true только чтобы `ensure_backend` поднял init_operations()
            // и OperationsMap (без них EPIBT::add_path падает на "invalid desired").
            return true;
        default:
            return false;
    }
}

[[nodiscard]] bool planner_is_msepibtx_family(PlannerType pt) {
    switch (pt) {
        case PlannerType::MSEPIBTX:
        case PlannerType::MSEPIBTX_LNS:
        case PlannerType::MSEPIBTX_LNS2:
        case PlannerType::MSEPIBTX_LNS3:
        case PlannerType::PMSEPIBTX_LNS:
        case PlannerType::PMSEPIBTX_LNS2:
        case PlannerType::PMSEPIBTX_LNS3:
            return true;
        default:
            return false;
    }
}

int compute_min_plan_steps(const SharedEnvironment *env) {
    return std::max(
            1,
            static_cast<int>(static_cast<double>(env->min_planner_communication_time) /
                             static_cast<double>(std::max(1, env->action_time * env->max_counter))) +
                    1);
}

namespace {

// Однократная инициализация backend'а (map / GG / graph / HM / operations).
// Вынесена под std::call_once (см. ensure_backend): раньше guard был plain-bool
// check-then-set, и конкурентный вход двух потоков (Entry::initialize на init_td
// vs initialise_executor→PriorityTpg::initialize на main, CompetitionSystem.cpp)
// мог дважды выполнить init_operations()/OperationsMap → исторический assert
// "invalid action" в graph::get_to_node.
void ensure_backend_impl(SharedEnvironment *env) {
    // Emergency escape hatch: if LORR_STRAPLE_HM_FORCE_STUB=1, keep the old
    // wait-only behavior for iron_harvest / game_orz maps. By default the Lazy
    // HeuristicMatrix handles these maps without hitting the memory ceiling
    // (init_hm() auto-selects backend via straple::get_config().heuristic_matrix.threshold_gib, see
    //  solution/src/utils/config.hpp).
    if (env_flag("LORR_STRAPLE_HM_FORCE_STUB") &&
            (iron_harvest_memory_stub_requested(env) || game_orz_memory_stub_requested(env))) {
        backend_straple_stub = true;
        backend_ready = true;
        static bool logged_force_stub = false;
        if (!logged_force_stub) {
            logged_force_stub = true;
            LOG(BRIDGE, DEBUG, "[straple_bridge] Forced stub (LORR_STRAPLE_HM_FORCE_STUB=1): wait-only plan for ",
                "map_type=", map_type_to_string(get_map_type()),
                " map_name=\"", env->map_name, "\"");
        }
        return;
    }

    get_map().load_from_lorr_grid(env->rows, env->cols, env->map);

    // Откуда брать GG (приоритет, сверху-вниз):
    //   1. env LORR_LOAD_GG=<path> — явный override.
    //   2. solution/guidance_graphs/<map_basename>.txt (без расширения .map) —
    //      если файл существует, авто-загружаем. Это позволяет редактировать
    //      GG для конкретной карты в editor.html, сохранять туда и сразу
    //      запускать lifelong без env-флагов.
    //   3. Дефолт от GraphGuidance(MapType, Map) — программные set_warehouse/
    //      set_maze/etc. Зовётся только если ни (1), ни (2) не дали файла.
    //      Иначе операция выкидывается: operator>> при загрузке всё равно
    //      перетирает все веса из .txt.
    //
    // Формат файла как у scripts/visualize_gg.py editor → "Save":
    // первые строки MAP_TYPE / MAP_NAME / GUIDANCE_ENABLED / ROWS / COLS /
    // MAP_GRID игнорируются, читаем после маркера "GG\n" через
    // GraphGuidance::operator>> ("rows cols\n" + 16 строк весов).
    std::string map_basename = env->map_name;
    {
        const auto slash_pos = map_basename.find_last_of("/\\");
        if (slash_pos != std::string::npos) {
            map_basename = map_basename.substr(slash_pos + 1);
        }
        const auto dot_pos = map_basename.find_last_of('.');
        if (dot_pos != std::string::npos) {
            map_basename = map_basename.substr(0, dot_pos);
        }
    }
    const std::string guidance_auto_path =
            std::string("solution/guidance_graphs/") + map_basename + ".txt";

    const char *explicit_load_env = std::getenv("LORR_LOAD_GG");
    std::string resolved_load_path;
    bool explicit_load = false;
    if (explicit_load_env != nullptr && *explicit_load_env != '\0') {
        resolved_load_path = explicit_load_env;
        explicit_load = true;
    } else {
        std::ifstream probe(guidance_auto_path);
        if (probe) {
            resolved_load_path = guidance_auto_path;
        }
    }
    const bool will_load_from_file = !resolved_load_path.empty();
    const GraphGuidanceType gg_mode = get_config().guidance.type;

    // Warehouse/fulfill GG строится ТОЛЬКО программно (per-fulfill: A→v2, B→v9,
    // C→flowlane; см. set_warehouse / warehouse_zone_weights_for_test) — файловый
    // auto-load для warehouse убран (файлы warehouse_long_corridor_large*.txt
    // удалены). Явный LORR_LOAD_GG (explicit_load) остаётся приоритетом #1 на всех
    // картах как debug-override.
    const bool warehouse_program =
        get_map_type() == MapType::WAREHOUSE && !explicit_load &&
        gg_mode != GraphGuidanceType::DISABLE;

    // Базовый get_gg():
    //   PROGRAM         → программный дефолт GraphGuidance(map_type, map) (set_warehouse/...).
    //   ENABLE+нет файла → тоже программный (авто-режим: файла нет → строим в коде).
    //   warehouse       → всегда программный (warehouse_program, авто-файл не читается).
    //   DISABLE / FILE / ENABLE-с-файлом → нейтральный пустой GG (файл, если режим
    //   его читает, перетрёт ниже через try_load_gg).
    const bool build_programmatic =
        (gg_mode == GraphGuidanceType::PROGRAM) ||
        (gg_mode == GraphGuidanceType::ENABLE && !will_load_from_file) ||
        warehouse_program;
    if (build_programmatic) {
        get_gg() = GraphGuidance(get_map_type(), get_map());
    } else {
        get_gg() = GraphGuidance(static_cast<uint32_t>(env->rows), static_cast<uint32_t>(env->cols));
    }

    auto try_load_gg = [&](const std::string &path, bool required) -> bool {
        std::ifstream lf(path);
        if (!lf) {
            if (required) {
                LOG(BRIDGE, ERROR, "[straple_bridge] LORR_LOAD_GG: failed to open '", path, "'");
                std::exit(1);
            }
            return false;
        }
        std::string line;
        bool found_gg_marker = false;
        while (std::getline(lf, line)) {
            if (line == "GG") {
                found_gg_marker = true;
                break;
            }
        }
        if (!found_gg_marker) {
            if (required) {
                LOG(BRIDGE, ERROR, "[straple_bridge] LORR_LOAD_GG: 'GG' marker not found in '", path, "'");
                std::exit(1);
            }
            return false;
        }
        GraphGuidance loaded;
        lf >> loaded;
        if (loaded.get_rows() != static_cast<uint32_t>(env->rows) ||
            loaded.get_cols() != static_cast<uint32_t>(env->cols)) {
            LOG(BRIDGE, ERROR, "[straple_bridge] GG file dimensions mismatch — file is ",
                loaded.get_rows(), "x", loaded.get_cols(),
                ", map is ", env->rows, "x", env->cols,
                " (path '", path, "')");
            if (required) {
                std::exit(1);
            }
            return false;
        }
        get_gg() = std::move(loaded);
        LOG(BRIDGE, DEBUG, "[straple_bridge] loaded GG from '", path,
            "' (", env->rows, "x", env->cols, ")");
        return true;
    };

    // Авто-файл guidance_graphs/<map>.txt читают только режимы FILE и ENABLE.
    // DISABLE (GG off) и PROGRAM (строим в коде) авто-файл НЕ читают, иначе он бы
    // перетёр нейтральный/программный get_gg(). Явный LORR_LOAD_GG (explicit_load)
    // уважается во ВСЕХ режимах (priority #1) — даже под DISABLE/PROGRAM.
    bool gg_loaded_from_file = false;
    const bool mode_reads_file =
        (gg_mode == GraphGuidanceType::FILE) || (gg_mode == GraphGuidanceType::ENABLE);
    // warehouse_program подавляет auto-file (warehouse строит программный GG);
    // explicit LORR_LOAD_GG остаётся приоритетом #1 и грузится во всех режимах.
    if (will_load_from_file && (explicit_load || (mode_reads_file && !warehouse_program))) {
        gg_loaded_from_file = try_load_gg(resolved_load_path, /*required=*/explicit_load);
    }

    // Статические топологические GG-пассы (contraflow / vertex-delay / bridge /
    // ERS-one-way, env LORR_GG_{CONTRAFLOW_BUMP,VERTEX_DELAY,BRIDGE_BUMP,
    // ONEWAY_ENABLE}) — поверх ЛЮБОГО источника GG (программный/файловый),
    // до LORR_DUMP_GG (пассы видны в дампе/визуализации) и до Graph-build.
    // Все env default-off → вызов no-op → флагман байт-в-байт. Под DISABLE
    // не применяем — «guidance off» остаётся честным off.
    if (gg_mode != GraphGuidanceType::DISABLE) {
        apply_gg_topology_passes(get_gg(), get_map());
    }

    // Поле per-cell множителей приоритета агентов (PRIORITY-блок, слой
    // "agent priority" GG-редактора) — отдельная от GG структура с зеркальными
    // режимами (config.priority_field.type, env LORR_PRIORITY_FIELD):
    //   DISABLE           → поле нейтральное (get()==1.0), байт-в-байт;
    //   ENABLE (default)  → нарисованный guidance_graphs/<map>_priority.txt,
    //                       затем PRIORITY-блок guidance_graphs/<map>.txt (тот
    //                       же файл, что GG; блок ищется независимо от gg_mode);
    //                       нет файла/блока → программный построитель;
    //   FILE              → только блок из файла (те же авто-пути); нет блока →
    //                       нейтрально;
    //   PROGRAM           → только программный построитель (WAREHOUSE:
    //                       перекрёстки туннелей, см. priority_field.cpp),
    //                       файлы игнорируются.
    // Явный LORR_LOAD_PRIORITY_FIELD=<path> уважается во ВСЕХ режимах (как
    // LORR_LOAD_GG) и обязателен к успешной загрузке (иначе exit).
    get_priority_field() = PriorityField{};
    {
        const PriorityFieldType field_mode = get_config().priority_field.type;
        std::string field_path;
        bool field_explicit = false;
        if (const char *field_env = std::getenv("LORR_LOAD_PRIORITY_FIELD");
            field_env != nullptr && *field_env != '\0') {
            field_path = field_env;
            field_explicit = true;
        } else if (field_mode == PriorityFieldType::ENABLE ||
                   field_mode == PriorityFieldType::FILE) {
            const std::string priority_auto_path =
                    std::string("solution/guidance_graphs/") + map_basename + "_priority.txt";
            std::ifstream drawn_probe(priority_auto_path);
            if (drawn_probe) {
                field_path = priority_auto_path;
            } else {
                std::ifstream probe(guidance_auto_path);
                if (probe) {
                    field_path = guidance_auto_path;
                }
            }
        }
        bool field_loaded = false;
        if (!field_path.empty()) {
            std::ifstream field_file(field_path);
            if (field_file) {
                std::string line;
                bool found_marker = false;
                while (std::getline(field_file, line)) {
                    if (line == "PRIORITY") {
                        found_marker = true;
                        break;
                    }
                }
                if (found_marker) {
                    PriorityField loaded;
                    field_file >> loaded;
                    if (loaded.get_rows() == static_cast<uint32_t>(env->rows) &&
                        loaded.get_cols() == static_cast<uint32_t>(env->cols)) {
                        get_priority_field() = std::move(loaded);
                        field_loaded = true;
                        LOG(BRIDGE, DEBUG, "[straple_bridge] loaded agent priority field from '",
                            field_path, "' (", env->rows, "x", env->cols, ")");
                    } else {
                        LOG(BRIDGE, ERROR, "[straple_bridge] priority field dimensions mismatch — file is ",
                            loaded.get_rows(), "x", loaded.get_cols(),
                            ", map is ", env->rows, "x", env->cols,
                            " (path '", field_path, "')");
                        if (field_explicit) {
                            std::exit(1);
                        }
                    }
                }
            }
        }
        if (!field_loaded) {
            if (field_explicit) {
                LOG(BRIDGE, ERROR, "[straple_bridge] LORR_LOAD_PRIORITY_FIELD: no valid PRIORITY block in '",
                    field_path, "'");
                std::exit(1);
            }
            if (field_mode == PriorityFieldType::ENABLE || field_mode == PriorityFieldType::PROGRAM) {
                get_priority_field() = PriorityField(get_map_type(), get_map());
                if (get_priority_field().empty()) {
                    LOG(BRIDGE, DEBUG, "[straple_bridge] priority_field=", field_mode,
                        ": no programmatic builder for map_type=",
                        map_type_to_string(get_map_type()), " — field stays neutral");
                } else {
                    LOG(BRIDGE, DEBUG, "[straple_bridge] priority_field=", field_mode,
                        ": built programmatic field (", env->rows, "x", env->cols, ")");
                }
            } else if (field_mode == PriorityFieldType::FILE) {
                LOG(BRIDGE, DEBUG,
                    "[straple_bridge] priority_field=FILE, but no PRIORITY block found — field stays neutral");
            }
        }
    }

    // Граф компонент (COMPONENT-блок, слой "components" GG-редактора) для
    // COMPONENT_TOPK_HUNGARIAN шедулера. Автопоиск (только при выбранном типе,
    // иначе поле никому не нужно): guidance_graphs/<map>_component.txt, затем
    // COMPONENT-блок guidance_graphs/<map>.txt. Явный
    // LORR_LOAD_COMPONENT_FIELD=<path> уважается всегда и обязателен к успешной
    // загрузке (иначе exit), как LORR_LOAD_GG/LORR_LOAD_PRIORITY_FIELD.
    get_component_field() = ComponentField{};
    {
        std::string component_path;
        bool component_explicit = false;
        if (const char *component_env = std::getenv("LORR_LOAD_COMPONENT_FIELD");
            component_env != nullptr && *component_env != '\0') {
            component_path = component_env;
            component_explicit = true;
        } else if (get_config().scheduler.type == SchedulerType::COMPONENT_TOPK_HUNGARIAN) {
            const std::string component_auto_path =
                    std::string("solution/guidance_graphs/") + map_basename + "_component.txt";
            std::ifstream drawn_probe(component_auto_path);
            if (drawn_probe) {
                component_path = component_auto_path;
            } else {
                std::ifstream probe(guidance_auto_path);
                if (probe) {
                    component_path = guidance_auto_path;
                }
            }
        }
        bool component_loaded = false;
        if (!component_path.empty()) {
            std::ifstream component_file(component_path);
            if (component_file) {
                std::string line;
                bool found_marker = false;
                while (std::getline(component_file, line)) {
                    if (line == "COMPONENT") {
                        found_marker = true;
                        break;
                    }
                }
                if (found_marker) {
                    ComponentField loaded;
                    component_file >> loaded;
                    if (loaded.get_rows() == static_cast<uint32_t>(env->rows) &&
                        loaded.get_cols() == static_cast<uint32_t>(env->cols)) {
                        get_component_field() = std::move(loaded);
                        component_loaded = true;
                        LOG(BRIDGE, DEBUG, "[straple_bridge] loaded component field from '",
                            component_path, "' (", env->rows, "x", env->cols,
                            ", components=", get_component_field().component_count(),
                            ", edges=", get_component_field().edge_count(), ")");
                    } else {
                        LOG(BRIDGE, ERROR, "[straple_bridge] component field dimensions mismatch — file is ",
                            loaded.get_rows(), "x", loaded.get_cols(),
                            ", map is ", env->rows, "x", env->cols,
                            " (path '", component_path, "')");
                        if (component_explicit) {
                            std::exit(1);
                        }
                    }
                }
            }
        }
        if (!component_loaded && component_explicit) {
            LOG(BRIDGE, ERROR, "[straple_bridge] LORR_LOAD_COMPONENT_FIELD: no valid COMPONENT block in '",
                component_path, "'");
            std::exit(1);
        }
        if (!component_loaded && get_config().scheduler.type == SchedulerType::COMPONENT_TOPK_HUNGARIAN) {
            LOG(BRIDGE, WARN,
                "[straple_bridge] scheduler=COMPONENT_TOPK_HUNGARIAN, but no COMPONENT block found — "
                "component penalty inactive, behaves as TOPK_HUNGARIAN_GREEDY");
        }
    }
    if (const char *dump_path = std::getenv("LORR_DUMP_GG"); dump_path != nullptr && *dump_path != '\0') {
        const bool force_enable = std::getenv("LORR_DUMP_GG_FORCE_ENABLE") != nullptr;
        if (force_enable && !gg_loaded_from_file && !build_programmatic) {
            get_gg() = GraphGuidance(get_map_type(), get_map());
        }
        std::ofstream f(dump_path);
        if (!f) {
            LOG(BRIDGE, ERROR, "[straple_bridge] LORR_DUMP_GG: failed to open '", dump_path, "' for writing");
            std::exit(1);
        }
        f << "MAP_TYPE " << map_type_to_string(get_map_type()) << '\n';
        f << "MAP_NAME " << env->map_name << '\n';
        f << "GUIDANCE_ENABLED " << (force_enable || gg_mode != GraphGuidanceType::DISABLE ? 1 : 0) << '\n';
        f << "ROWS " << env->rows << '\n';
        f << "COLS " << env->cols << '\n';
        f << "MAP_GRID\n";
        for (int r = 0; r < env->rows; ++r) {
            for (int c = 0; c < env->cols; ++c) {
                f << ((env->map[r * env->cols + c] == 0) ? '.' : '@');
            }
            f << '\n';
        }
        f << "GG\n";
        f << get_gg();
        f.flush();
        LOG(BRIDGE, DEBUG, "[straple_bridge] LORR_DUMP_GG: dumped GG (", env->rows, "x", env->cols,
            ", map_type=", map_type_to_string(get_map_type()), ", guidance_enabled=",
            (force_enable || gg_mode != GraphGuidanceType::DISABLE),
            ") to '", dump_path, "'");
        std::exit(0);
    }
    // Static congestion-HM (two-pass) BAKE: вшить congestion из накопленного
    // heatmap-профиля (env LORR_HM_CONGESTION_LOAD, дамп прошлого прогона) в
    // GG-веса FORWARD-входа КАЖДОЙ свободной клетки ПЕРЕД построением Graph →
    // congestion попадает в Graph.weight[node][FORWARD] → HM::build_row → статический
    // congestion-HM (рантайм-DHM не нужен, прогон 2 ставит dijkstra_lambda=0).
    // penalty(cell)=round(λ·norm·scale), MAXNORM по profile_max, зажат cap (uint16-
    // safety HM-хранилища). No-op если env не задан или hm_congestion_lambda<=0
    // (flagship байт-в-байт). Bake в preprocess (до worker/scheduler потоков) → нет
    // concurrency-rebuild get_graph()/g_hm.
    {
        const char *cong_tag = std::getenv("LORR_HM_CONGESTION_LOAD");
        const double cong_lambda = get_config().planner.epibtx.hm_congestion_lambda;
        if (cong_tag != nullptr && *cong_tag != '\0' && cong_lambda > 0.0) {
            // env value = tag-basename (см. dump-сторону); путь в серверном /tmp.
            const std::string cong_path = std::string("/tmp/hmprof_") + cong_tag + ".hmprof";
            std::ifstream pf(cong_path);
            if (!pf) {
                LOG(BRIDGE, ERROR, "[straple_bridge] LORR_HM_CONGESTION_LOAD: cannot open '",
                    cong_path, "'");
                std::exit(1);
            }
            std::string marker;
            uint32_t version = 0u, profile_rows = 0u, profile_cols = 0u, profile_size = 0u;
            pf >> marker >> version;
            pf >> profile_rows >> profile_cols >> profile_size;
            std::string tick_tag;
            long dumped_tick = 0;
            pf >> tick_tag >> dumped_tick;
            std::string max_tag;
            double profile_max = 0.0;
            pf >> max_tag >> profile_max;
            const uint32_t map_size = get_map().get_size();
            if (marker != "HM_CONGESTION_PROFILE" || profile_size != map_size
                || profile_rows != get_map().get_rows()
                || profile_cols != get_map().get_cols()) {
                LOG(BRIDGE, ERROR, "[straple_bridge] HM_CONGESTION profile mismatch (file ",
                    profile_rows, "x", profile_cols, " size ", profile_size,
                    ", map ", get_map().get_rows(), "x", get_map().get_cols(),
                    " size ", map_size, ")");
                std::exit(1);
            }
            std::vector<float> profile(map_size, 0.0f);
            for (uint32_t cell = 1u; cell < map_size; cell++) {
                pf >> profile[cell];
            }
            const double cong_scale = get_config().planner.epibtx.hm_congestion_scale;
            const uint32_t cong_cap = get_config().planner.epibtx.hm_congestion_cap;
            uint32_t baked_cells = 0u;
            uint32_t max_penalty = 0u;
            if (profile_max > 1e-6) {
                const double inv_max = 1.0 / profile_max;
                for (uint32_t cell = 1u; cell < map_size; cell++) {
                    if (!get_map().is_free(cell)) {
                        continue;
                    }
                    const double norm = static_cast<double>(profile[cell]) * inv_max;
                    if (norm <= 0.0) {
                        continue;
                    }
                    uint32_t penalty =
                            static_cast<uint32_t>(cong_lambda * norm * cong_scale + 0.5);
                    if (cong_cap > 0u && penalty > cong_cap) {
                        penalty = cong_cap;
                    }
                    if (penalty == 0u) {
                        continue;
                    }
                    for (uint32_t dir = 0u; dir < DIRECTIONS_NUM; dir++) {
                        const Position cell_pos(cell, dir);
                        const uint32_t base_weight = get_gg().get(cell_pos, 0u);
                        if (base_weight == BLOCKED_WEIGHT) {
                            continue;
                        }
                        uint32_t bumped = base_weight + penalty;
                        if (bumped >= BLOCKED_WEIGHT) {
                            bumped = BLOCKED_WEIGHT - 1u;
                        }
                        get_gg().set(cell_pos, 0u, bumped);
                    }
                    if (penalty > max_penalty) {
                        max_penalty = penalty;
                    }
                    baked_cells++;
                }
            }
            LOG(BRIDGE, DEBUG, "[straple_bridge] HM_CONGESTION: baked congestion into GG for ",
                baked_cells, " cells (lambda=", cong_lambda,
                " scale=", cong_scale, " cap=", cong_cap,
                " max_penalty=", max_penalty, " profile_max=", profile_max,
                " dumped_tick=", dumped_tick, ")");
        }
    }
    get_graph() = Graph(get_map(), get_gg());
    // HM init: на момент ensure_backend() env->curr_states ещё пустой
    // (это preprocess-фаза, до Simulator::process_actions). Поэтому
    // hint=0 — pick_landmarks сам найдёт cell в крупнейшей физической
    // компоненте через walls-only BFS (см. find_largest_component_first_cell).
    // Verify агентов/tasks делается отложенно из plan_paths_impl при
    // первом plan-call, когда curr_states уже заполнен.
    init_hm(get_graph(), 0);
    if (planner_is_epibt_family(get_config().planner.type)) {
        // get_config().planner.epibt.depth lazy-резолвит LORR_EPIBT_DEPTH из env (дефолт —
        // get_config().planner.epibt.depth). Вызывается ниже из init_operations() и
        // оседает в `static const` utils/config.hpp::get_config().planner.epibt.depth.
        init_operations();
    }
    backend_ready.store(true, std::memory_order_release);
}

} // namespace

void ensure_backend(SharedEnvironment *env) {
    if (env == nullptr || env->rows <= 0 || env->cols <= 0) {
        return;
    }
    bootstrap_map_type_from_shared_env_once(env);
    // std::call_once сериализует init: конкурентный второй поток блокируется до
    // завершения первого, повторных вызовов init-тела нет. Идемпотентно на всех
    // последующих plan-call'ах (flag уже установлен → лямбда не исполняется).
    static std::once_flag backend_once;
    std::call_once(backend_once, [env]() {
        // Замер одноразового build backend (HM precompute + graph/GG + operations)
        // → planner_backend_build_time_ms → metrics.planner.<type>.backend_build_time_ms.
        const auto backend_build_start = std::chrono::steady_clock::now();
        ensure_backend_impl(env);
        const auto backend_build_end = std::chrono::steady_clock::now();
        planner_backend_build_time_ms() =
                std::chrono::duration<double, std::milli>(backend_build_end - backend_build_start).count();
    });
}

// ---------------------------------------------------------------------------
// HeuristicMatrix target-set refresh
// ---------------------------------------------------------------------------
//
// Collect the union of all pending waypoints from env->task_pool (as 1-based
// map cells, LoRR → Straple indexing) and push them into the global HM via
// sync_targets(). For Kind::Precomputed this is a no-op. For
// Kind::Lazy it builds any missing Dijkstra rows in parallel and evicts
// rows for tasks that no longer exist.
//
// Must be invoked once per planning / scheduling tick BEFORE any code path
// that calls get_hm().get(...) (run_greedy_schedule, fill_robots_from_roll).
//
// `deadline` — крайний срок построения новых Lazy rows. При наступлении
// оставшиеся targets остаются «не построены», их get() вернёт manhattan-оценку
// (manhattan × max_weight_) — планировщик / scheduler получит допустимую нижнюю
// оценку дистанции, но не упадёт и не выйдет за CPU-бюджет вызывающего.
// По умолчанию — без ограничения (для обратной совместимости и режимов,
// где bridge уверен, что sync дёшев: Precomputed, Manhattan).
void sync_hm_targets(const SharedEnvironment *env, TimePoint deadline = TimePoint::max()) {
    if (env == nullptr || backend_straple_stub.load() || !backend_ready.load()) {
        return;
    }
    const size_t map_size = get_map().get_size();

    // Kind::TargetAStar / AgentBall: HM'у нужны ПАРЫ (agent_pos, target), а не только
    // цели — backward-поиск гоняется из цели К агенту. Собираем по curr_task_schedule
    // (agent → task_id) + task next-waypoint + curr_states (позиция агента).
    const HeuristicMatrix::Kind hm_kind = get_hm().kind();
    if (hm_kind == HeuristicMatrix::Kind::TargetAStar
        || hm_kind == HeuristicMatrix::Kind::AgentBall
        || hm_kind == HeuristicMatrix::Kind::GoalRows) {
        // AgentBall/GoalRows: пересчёт (мутация строк) допускаем ТОЛЬКО из planner-
        // контекста на main-потоке. В STEP это делает AsyncStepPlanner::launch (worker
        // idle). А из scheduler-BG-потока recompute НЕЛЬЗЯ — он шёл бы конкурентно с
        // planner-чтением get() = гонка/SEGV. Поэтому здесь пропускаем, если STEP
        // (launch сделает) или если мы в scheduler-BG-потоке.
        if ((hm_kind == HeuristicMatrix::Kind::AgentBall
             || hm_kind == HeuristicMatrix::Kind::GoalRows)
            && (get_config().planner.mode == PlannerMode::STEP
                || hm_scheduler_thread())) {
            return;
        }
        std::vector<std::pair<uint32_t, uint32_t>> pairs;
        pairs.reserve(static_cast<size_t>(env->num_of_agents));
        for (int a = 0; a < env->num_of_agents; a++) {
            if (a >= static_cast<int>(env->curr_task_schedule.size())
                || a >= static_cast<int>(env->curr_states.size())) {
                continue;
            }
            const int task_id = env->curr_task_schedule[a];
            if (task_id < 0) {
                continue;
            }
            const auto it = env->task_pool.find(task_id);
            if (it == env->task_pool.end()) {
                continue;
            }
            const ::Task &task = it->second;
            if (task.idx_next_loc < 0
                || static_cast<size_t>(task.idx_next_loc) >= task.locations.size()) {
                continue;
            }
            const int target_raw = task.locations[static_cast<size_t>(task.idx_next_loc)];
            const int agent_raw = env->curr_states[a].location;
            if (target_raw < 0 || agent_raw < 0) {
                continue;
            }
            const uint32_t target_1based = static_cast<uint32_t>(target_raw) + 1u;
            const uint32_t agent_1based = static_cast<uint32_t>(agent_raw) + 1u;
            if (target_1based >= map_size || agent_1based >= map_size) {
                continue;
            }
            if (!Position(target_1based, 0).is_valid() || !Position(agent_1based, 0).is_valid()) {
                continue;
            }
            pairs.emplace_back(agent_1based, target_1based);
            // At-goal promotion (get_smart_dist_IMPL, hit_tail_mode≥4): агент на своей
            // цели скорится ко второму waypoint'у — GoalRows строит строку и для него.
            if (hm_kind == HeuristicMatrix::Kind::GoalRows && agent_raw == target_raw
                && static_cast<size_t>(task.idx_next_loc) + 1 < task.locations.size()) {
                const int second_raw = task.locations[static_cast<size_t>(task.idx_next_loc) + 1];
                if (second_raw >= 0) {
                    const uint32_t second_1based = static_cast<uint32_t>(second_raw) + 1u;
                    if (second_1based < map_size && Position(second_1based, 0).is_valid()) {
                        pairs.emplace_back(agent_1based, second_1based);
                    }
                }
            }
        }
        if (hm_kind == HeuristicMatrix::Kind::AgentBall) {
            get_hm().recompute_agent_balls(pairs, deadline);
        } else if (hm_kind == HeuristicMatrix::Kind::GoalRows) {
            get_hm().sync_goal_rows(pairs, deadline);
        } else {
            get_hm().sync_targets_astar(pairs, deadline);
        }
        return;
    }

    std::vector<uint32_t> active;
    active.reserve(env->task_pool.size() * 2);
    for (const auto &kv : env->task_pool) {
        const ::Task &t = kv.second;
        if (t.locations.empty()) {
            continue;
        }
        size_t start = 0;
        if (t.idx_next_loc > 0 && static_cast<size_t>(t.idx_next_loc) < t.locations.size()) {
            start = static_cast<size_t>(t.idx_next_loc);
        }
        for (size_t j = start; j < t.locations.size(); j++) {
            const int raw = t.locations[j];
            if (raw < 0) {
                continue;
            }
            const uint32_t target_1based = static_cast<uint32_t>(raw) + 1u;
            if (target_1based == 0 || target_1based >= map_size) {
                continue;
            }
            if (!Position(target_1based, 0).is_valid()) {
                continue;
            }
            active.push_back(target_1based);
        }
    }
    // Dedup to keep sync_targets() input compact.
    std::sort(active.begin(), active.end());
    active.erase(std::unique(active.begin(), active.end()), active.end());
    get_hm().sync_targets(active, deadline);
}

} // namespace straple::bridge::detail

namespace straple {

void init_from_shared_env(SharedEnvironment *env, int preprocess_time_limit_ms) {
    // Все три точки входа (src/MAPFPlanner.cpp::initialize,
    // src/TaskScheduler.cpp::initialize, priority_tpg_executor::initialize_policy)
    // могут вызывать init_from_shared_env КОНКУРЕНТНО (init_td vs main). Сам
    // ensure_backend теперь идемпотентен через std::call_once (повторный
    // init_operations() / OperationsMap-rebuild — тот старый assert "invalid
    // action" — исключён), поэтому дополнительная сериализация здесь не нужна;
    // ensure_backend можно звать из любого потока.
    bridge::detail::ensure_backend(env);
    (void)preprocess_time_limit_ms;
}

void schedule_from_shared_env(int time_limit_ms, std::vector<int> &proposed_schedule, SharedEnvironment *env) {
    bridge::detail::schedule_impl(time_limit_ms, proposed_schedule, env);
}

void plan_paths_from_shared_env(int time_limit_ms, Plan &plan, SharedEnvironment *env) {
    bridge::detail::plan_paths_impl(time_limit_ms, plan, env);
}

void sync_hm_targets_from_shared_env(SharedEnvironment *env) {
    bridge::detail::sync_hm_targets(env);
}

void ensure_test_type_initialized(SharedEnvironment *env) {
    // Идемпотентно: если уже выставлено (≠ UNDEFINED) — no-op.
    if (get_test_type() != TestType::UNDEFINED) {
        return;
    }
    if (env == nullptr) {
        return;
    }
    // Сериализуем инициализацию: planner- и scheduler-init зовут эту функцию из
    // разных потоков параллельно (интерлив логов это подтверждал) → без мьютекса
    // гонка на get_test_type()/reported-логе и двойной apply_test_config_overrides.
    // Double-checked: путь однократный, после init fast-path выше выходит без
    // блокировки (оверхед нулевой на hot-path).
    static std::mutex init_mutex;
    const std::lock_guard<std::mutex> init_lock(init_mutex);
    if (get_test_type() != TestType::UNDEFINED) {
        return;
    }
    // map_type ДОЛЖЕН быть инициализирован до infer_test_type. ensure_backend()
    // (где вызывается bootstrap) мог ещё не отработать: use_straple_* /
    // is_test_disabled зовутся из MAPFPlanner/TaskScheduler::initialize РАНЬШЕ
    // backend'а. Без явной инициализации get_map_type() вернёт дефолт RANDOM
    // (info.cpp), и infer_test_type даст UNDEFINED даже для orz (GAME) →
    // is_test_disabled гейтит стек по apply_to_undefined, а не по флагу теста.
    // Хуже того, при disabled ensure_backend (→bootstrap) уже не вызывается —
    // map_type навсегда остаётся RANDOM (самоподдерживающийся цикл, eval: orz
    // грузился как RANDOM → UNDEFINED → STOP-all → score 0). bootstrap
    // thread-safe (call_once) — безопасно дёрнуть здесь.
    bridge::detail::bootstrap_map_type_from_shared_env_once(env);
    MapType map_type = get_map_type();
    if (env->num_of_agents <= 0) {
        return;
    }
    const uint32_t agents      = static_cast<uint32_t>(env->num_of_agents);
    const uint32_t action_cost = static_cast<uint32_t>(env->max_counter);
    const TestType inferred    = infer_test_type(map_type, agents, action_cost, env->map_name);
    get_test_type() = inferred;

    bridge::detail::apply_test_config_overrides();

    // Отчёт (строка test_type + dump_config с выбранным planner/scheduler/...)
    // — РОВНО ОДИН раз за процесс. Гард выше (test_type != UNDEFINED) НЕ
    // срабатывает на картах, где infer_test_type стабильно даёт UNDEFINED
    // (maze-example_*/room-example_* и прочие не-eval сценарии) → функция
    // зовётся КАЖДЫЙ тик; без
    // once-флага config-дамп (~24 строки на stderr) печатался ~14000×/ячейку
    // (десятки GB logs/runs → disk-full на матрице). Config за процесс не
    // меняется. В submission (LORR_LOG_LEVEL=0) dump_config — no-op (LOG не
    // компилируется), поэтому накладные нулевые и там.
    static bool reported = false;
    if (!reported) {
        reported = true;
        LOG(BRIDGE, DEBUG, "[straple_bridge] test_type initialized: ",
            test_type_to_string(inferred),
            " (map_type=", map_type_to_string(map_type),
            ", agents=", agents,
            ", action_cost=", action_cost, ")");
        dump_config();
    }
}

bool use_straple_planner(SharedEnvironment *env) {
    if (get_config().planner.type == PlannerType::DEFAULT) {
        return false;
    }
    ensure_test_type_initialized(env);
    if (!is_test_enabled()) {
        LOG(BRIDGE, WARN, "[straple_bridge] planner: test_type=", test_type_to_string(get_test_type()),
            " is DISABLED in config.tests — falling back to DEFAULT planner");
        return false;
    }
    return true;
}

bool use_straple_scheduler(SharedEnvironment *env) {
    if (get_config().scheduler.type == SchedulerType::DEFAULT) {
        return false;
    }
    ensure_test_type_initialized(env);
    if (!is_test_enabled()) {
        LOG(BRIDGE, WARN, "[straple_bridge] scheduler: test_type=", test_type_to_string(get_test_type()),
            " is DISABLED in config.tests — falling back to DEFAULT scheduler");
        return false;
    }
    return true;
}

bool is_test_disabled(SharedEnvironment *env) {
    ensure_test_type_initialized(env);
    if (get_test_type() == TestType::UNDEFINED) {
        // test_type ещё UNDEFINED — значит инференс не отработал: env=nullptr
        // или num_of_agents ещё не выставлен (ранний тик). Известная карта с
        // непредвиденным фингерпринтом сюда уже НЕ доходит — infer_test_type
        // делает FAILED_ASSERT. Используем .apply_to_undefined как флаг
        // включения (default true → disabled=false).
        return !is_test_enabled(TestType::UNDEFINED);
    }
    return !is_test_enabled();
}

bool is_test_disabled() {
    if (get_test_type() == TestType::UNDEFINED) {
        return false;  // bez initializacii (env-less) — не считаем «disabled»
    }
    return !is_test_enabled();
}

} // namespace straple

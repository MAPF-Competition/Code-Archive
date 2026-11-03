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

#include <atomic>
#include <mutex>
#include <type_traits>

#include <environment/environment.hpp>
#include <environment/graph.hpp>
#include <environment/graph_guidance.hpp>
#include <environment/guidance_map.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <environment/map.hpp>
#include <environment/action_model.hpp>
#include <environment/position.hpp>
#include <environment/robot.hpp>
#include <planner/causal_pibt/planner.hpp>
#include <planner/tfog_pibt/planner.hpp>
#include <planner/traffic_flow/traffic_flow.hpp>
#include <planner/epibt/epibt.hpp>
#include <planner/epibt/epibt_lns.hpp>
#include <planner/epibtx/epibtx.hpp>
#include <planner/epibtx_lns/epibtx_lns.hpp>
#include <planner/pepibtx/pepibtx_lns2.hpp>
#include <planner/epibtx_tick/epibtx_tick.hpp>
#include <planner/msepibtx/msepibtx.hpp>
#include <planner/msepibtx/msepibtx_tick.hpp>
#include <planner/msepibtx/msepibtx_tick_lns.hpp>
#include <planner/msepibtx/msepibtx_lns.hpp>
#include <planner/msepibtx/msepibtx_lns2.hpp>
#include <planner/msepibtx/msepibtx_lns3.hpp>
#include <planner/msepibtx/pmsepibtx_lns.hpp>
#include <planner/msepibtx/pmsepibtx_lns2.hpp>
#include <planner/msepibtx/pmsepibtx_lns3.hpp>
#include <planner/msepibtx/pmsepibtx_lns4.hpp>
#include <planner/msepibtx/pmsepibtx_lns5.hpp>
#include <planner/msepibtx/pmsepibtx_lns6.hpp>
#include <planner/msepibtx/pmsepibtx_lns7.hpp>
#include <planner/msepibtx/pmsepibtx_lns8.hpp>
#include <planner/msepibtx/pmsepibtx_lns9.hpp>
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
    const char *p = std::getenv(name);
    if (p == nullptr || p[0] == '\0') {
        return false;
    }
    return p[0] != '0' || p[1] != '\0';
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

bool backend_ready = false;
// No Straple graph/heuristics/EPIBT path: Iron Harvest (huge grid), game/orz900 (huge heuristics RAM), wait-only plan.
bool backend_straple_stub = false;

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
        case PlannerType::EPIBTX_TICK:
        case PlannerType::EPIBTX_TICK_LNS:
        case PlannerType::EPIBTX_TICK_MICRO:
        case PlannerType::TICK_DIJKSTRA:
        case PlannerType::TICK_OPPOOL:
        case PlannerType::MSEPIBTX:
        case PlannerType::MSEPIBTX_TICK:
        case PlannerType::MSEPIBTX_TICK_LNS:
        case PlannerType::MSEPIBTX_LNS:
        case PlannerType::MSEPIBTX_LNS2:
        case PlannerType::MSEPIBTX_LNS3:
        case PlannerType::PMSEPIBTX_LNS:
        case PlannerType::PMSEPIBTX_LNS2:
        case PlannerType::PMSEPIBTX_LNS3:
        case PlannerType::PMSEPIBTX_LNS4:
        case PlannerType::PMSEPIBTX_LNS5:
        case PlannerType::PMSEPIBTX_LNS6:
        case PlannerType::PMSEPIBTX_LNS7:
        case PlannerType::PMSEPIBTX_LNS8:
        case PlannerType::PMSEPIBTX_LNS9:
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
        case PlannerType::MSEPIBTX_TICK:
        case PlannerType::MSEPIBTX_TICK_LNS:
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

void ensure_backend(SharedEnvironment *env) {
    if (env == nullptr || env->rows <= 0 || env->cols <= 0) {
        return;
    }
    bootstrap_map_type_from_shared_env_once(env);

    if (backend_ready) {
        return;
    }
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
    const char *explicit_load_env = std::getenv("LORR_LOAD_GG");
    std::string resolved_load_path;
    bool explicit_load = false;
    if (explicit_load_env != nullptr && *explicit_load_env != '\0') {
        resolved_load_path = explicit_load_env;
        explicit_load = true;
    } else {
        std::string basename = env->map_name;
        const auto slash_pos = basename.find_last_of("/\\");
        if (slash_pos != std::string::npos) {
            basename = basename.substr(slash_pos + 1);
        }
        const auto dot_pos = basename.find_last_of('.');
        if (dot_pos != std::string::npos) {
            basename = basename.substr(0, dot_pos);
        }
        const std::string auto_path = std::string("solution/guidance_graphs/") + basename + ".txt";
        std::ifstream probe(auto_path);
        if (probe) {
            resolved_load_path = auto_path;
        }
    }
    const bool will_load_from_file = !resolved_load_path.empty();

    if (get_config().guidance.type == GraphGuidanceType::ENABLE && !will_load_from_file) {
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

    bool gg_loaded_from_file = false;
    if (will_load_from_file) {
        gg_loaded_from_file = try_load_gg(resolved_load_path, /*required=*/explicit_load);
    }
    if (const char *dump_path = std::getenv("LORR_DUMP_GG"); dump_path != nullptr && *dump_path != '\0') {
        const bool force_enable = std::getenv("LORR_DUMP_GG_FORCE_ENABLE") != nullptr;
        if (force_enable && !gg_loaded_from_file && get_config().guidance.type != GraphGuidanceType::ENABLE) {
            get_gg() = GraphGuidance(get_map_type(), get_map());
        }
        std::ofstream f(dump_path);
        if (!f) {
            LOG(BRIDGE, ERROR, "[straple_bridge] LORR_DUMP_GG: failed to open '", dump_path, "' for writing");
            std::exit(1);
        }
        f << "MAP_TYPE " << map_type_to_string(get_map_type()) << '\n';
        f << "MAP_NAME " << env->map_name << '\n';
        f << "GUIDANCE_ENABLED " << (force_enable || get_config().guidance.type == GraphGuidanceType::ENABLE ? 1 : 0) << '\n';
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
            (force_enable || get_config().guidance.type == GraphGuidanceType::ENABLE),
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
    backend_ready = true;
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
    if (env == nullptr || backend_straple_stub || !backend_ready) {
        return;
    }
    const size_t map_size = get_map().get_size();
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
    // Idempotency guard: гарантируем ровно один проход ensure_backend за
    // процесс. Это защищает от повторного init_operations() / OperationsMap
    // rebuild на EPIBT-семействе — при повторе наблюдался assert
    // "invalid action" в graph::get_to_node (внутренний backend_ready
    // в ensure_backend по каким-то причинам не блокирует).
    //
    // Все три точки входа (src/MAPFPlanner.cpp::initialize,
    // src/TaskScheduler.cpp::initialize, priority_tpg_executor::initialize_policy)
    // могут вызывать init_from_shared_env — guard здесь покрывает все.
    static bool init_called = false;
    if (init_called) {
        return;
    }
    init_called = true;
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

bool use_straple_planner() {
    // Backward-compatible: без env per-test fallback не работает (test_type
    // может быть ещё UNDEFINED). Если test_type уже выставлен (например,
    // bridge::detail::ensure_backend выполнился ранее), проверяем флаг.
    if (get_config().planner.type == PlannerType::DEFAULT) {
        return false;
    }
    if (get_test_type() != TestType::UNDEFINED && !is_test_enabled()) {
        return false;
    }
    return true;
}

bool use_straple_scheduler() {
    if (get_config().scheduler.type == SchedulerType::DEFAULT) {
        return false;
    }
    if (get_test_type() != TestType::UNDEFINED && !is_test_enabled()) {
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

#pragma once

// =====================================================================
// КОНФИГУРАЦИЯ САБМИТА — единая точка истины для всех runtime-параметров.
// =====================================================================
//
// Дефолты сабмита сидят в `kDefaults` ниже. На evaluation-сервере env vars
// (LORR_PLANNER / LORR_SCHEDULER / LORR_GUIDANCE / LORR_EXECUTOR /
// LORR_EPIBT_DEPTH / ...) не выставляются, поэтому бинарник стартует
// именно с этими значениями.
//
// Локально для экспериментов без пересборки можно переопределить любое
// поле через одноимённый env (см. config.cpp::build_from_env()):
//   LORR_PLANNER=EPIBTX LORR_EPIBT_DEPTH=4 ./build/lifelong --inputFile ...
//   scripts/benchmark.py --planners EPIBTX(4) EPIBT(5) ...  (env per cell)
//
// Структура конфига иерархическая — каждый бэкенд (planner/scheduler/...)
// — это struct с `type` и опциональными суб-конфигами для каждого
// конкретного алгоритма этого слоя:
//
//   get_config().planner.type                          → PlannerType
//   get_config().planner.epibt.depth                   → глубина EPIBT*
//   get_config().scheduler.type                        → SchedulerType
//   get_config().scheduler.greedy.source_weight        → вес GREEDY
//   get_config().guidance.type                         → GraphGuidanceType
//   get_config().executor.type                         → ExecutorType
//   get_config().heuristic_matrix.threshold_gib        → порог Lazy HM
//   get_config().heuristic_matrix.manhattan_fallback_cells → порог Manhattan
//
// Доступные значения для enum-полей `*.type` (полный список —
// solution/src/environment/info.hpp):
//   PlannerType:        DEFAULT PIBT CAUSAL_PIBT PIBT_TF EPIBT EPIBT_LNS
//                       PEPIBT_LNS EPIBTX EPIBTX_LNS PEPIBTX_LNS2
//                       PEPIBTX_LNS PEPIBTX MSEPIBTX ...
//   SchedulerType:      DEFAULT GREEDY
//   GraphGuidanceType:  DISABLE ENABLE
//   ExecutorType:       DEFAULT ROLLING CHAIN_PUSH SMART
//
// Описание каждого — solution/readme/tooling/build_and_docker.md.

#include <cstdint>
#include <limits>
#include <ostream>

#include <environment/info.hpp>


namespace straple {

namespace config {

// --- Способ агрегации GG-весов в MSEPIBTX op_weight-добавке.
//   SUM        — Σ_d w_d (текущая, baseline λ-sweep).
//   AVG        — (Σ_d w_d) / depth — нормализация на длину operation.
//   MAX        — max_d w_d — наказывать op-ы с одним «плохим» действием.
//   FIRST      — w_0 — только первое действие (executor выполняет его сразу).
//   LAST       — w_{depth-1} — куда op приведёт.
//   DISCOUNTED — Σ_d γ^d w_d (γ ∈ (0,1], настраивается через op_weight_gamma).
// ---
enum class OpWeightAggType : uint8_t {
    SUM,
    AVG,
    MAX,
    FIRST,
    LAST,
    DISCOUNTED,

    NUM
};

// --- Mode для traffic-based congestion penalty в MSEPIBTX.
//   HEADON — penalty за вход в cell против counter-flow (там часто
//            встречные агенты).
//   TRAIL  — penalty за вход в cell, где уже идёт «свой» flow
//            (паровозик за паровозиком).
//   BOTH   — сумма HEADON + TRAIL.
// ---
enum class TrafficMode : uint8_t {
    HEADON,
    TRAIL,
    BOTH,

    NUM
};

// Потоковый вывод config-enum'ов печатает имя значения (для LOG(...)/dump_config).
inline std::ostream &operator<<(std::ostream &output, OpWeightAggType value) {
    switch (value) {
    case OpWeightAggType::SUM:
        return output << "SUM";
    case OpWeightAggType::AVG:
        return output << "AVG";
    case OpWeightAggType::MAX:
        return output << "MAX";
    case OpWeightAggType::FIRST:
        return output << "FIRST";
    case OpWeightAggType::LAST:
        return output << "LAST";
    case OpWeightAggType::DISCOUNTED:
        return output << "DISCOUNTED";
    case OpWeightAggType::NUM:
        return output << "NUM";
    }
    return output << "?";
}

inline std::ostream &operator<<(std::ostream &output, TrafficMode value) {
    switch (value) {
    case TrafficMode::HEADON:
        return output << "HEADON";
    case TrafficMode::TRAIL:
        return output << "TRAIL";
    case TrafficMode::BOTH:
        return output << "BOTH";
    case TrafficMode::NUM:
        return output << "NUM";
    }
    return output << "?";
}

// --- Параметры EPIBT-семейства планеров (живёт внутри PlannerConfig). ---
struct EpibtConfig {
    // Глубина макро-операций (длина Operation/Path-векторов, lookahead солверов).
    // Применяется до init_operations(); влияет на размеры used_pos / used_edge
    // всех планеров EPIBT-семейства. Корректные значения — целое >= 1
    // (типично 3..6). Env: `LORR_EPIBT_DEPTH=<N>`. На бенче передаётся через
    // `--planners EPIBT(4) EPIBTX(5) ...`.
    uint32_t depth;

    // Верхняя граница количества повторных посещений одной вершины при
    // LNS-ресэмплинге в EPIBT-семействе. Чем больше — тем дольше LNS-цикл,
    // но шире покрытие зависимостей. Env: `LORR_EPIBT_REVISIT=<N>`.
    uint32_t revisit;

    // MSEPIBTX-специфичный множитель для добавки GG-весов в smart_dist
    // (sort priority operation'а внутри prepare_step / init_seed_desires).
    // Базовая формула в get_smart_dist_IMPL:
    //   dist = HM(end_of_op, target) + depth   (или d, если op проходит через target)
    // С этим множителем добавляется компонент по сумме GG-весов действий
    // operation:
    //   dist += op_weight_lambda * Σ get_graph().get_weight(node_d, op[d])
    // 0.0 — выключить (поведение базового MSEPIBTX). Положительное значение
    // — приоритизировать operations с low-weight actions (соответствуют
    // GG snake-flow). На warehouse SOFT_PENALTY=90 vs SOFT_OK=20 даёт diff
    // ~210 на 3-хтэшной operation; типичный HM=50..200; разумный диапазон
    // λ ∈ [0.1, 4.0]. Sweep'ать. Env: `LORR_MSEPIBTX_OP_WEIGHT_LAMBDA=<F>`.
    double op_weight_lambda;

    // MSEPIBTX op_weight aggregation type. См. enum OpWeightAggType ниже.
    // Env: `LORR_MSEPIBTX_OP_WEIGHT_AGG ∈ {SUM, AVG, MAX, FIRST, LAST, DISCOUNTED}`.
    OpWeightAggType op_weight_agg;

    // Discount-фактор для DISCOUNTED-агрегации:
    //   Σ_{d=0..depth-1} γ^d × get_weight(prev_node_d, op[d])
    // γ ∈ (0, 1]. γ=1.0 эквивалентно SUM, γ→0 → только первое действие.
    // Env: `LORR_MSEPIBTX_OP_WEIGHT_GAMMA=<F>`. Sweep: {0.3, 0.5, 0.7, 0.9}.
    double op_weight_gamma;

    // MSEPIBTX traffic-based congestion penalty.
    // Логика: считаем "trail" от actual moves всех агентов с
    // экспоненциальным decay по тикам, штрафуем operations за вход в
    // зоны с высоким traffic'ом (HEADON: counter-flow на cell, TRAIL:
    // тот же flow на cell, BOTH: оба).
    // dist += traffic_lambda × Σ_d traffic_penalty(pos_d, dir_d, op[d])
    // 0.0 — выключить (поведение без traffic).
    // Env: `LORR_MSEPIBTX_TRAFFIC_LAMBDA=<F>`. Sweep: {0, 0.25, 0.5, 1.0, 2.0}.
    double traffic_lambda;

    // Per-tick decay для traffic-counter (lazy decay при чтении).
    // Env: `LORR_MSEPIBTX_TRAFFIC_DECAY=<F>`. Sweep: {0.9, 0.99, 0.995}.
    double traffic_decay;

    // Mode для traffic penalty. См. enum TrafficMode.
    // Env: `LORR_MSEPIBTX_TRAFFIC_MODE ∈ {HEADON, TRAIL, BOTH}`.
    TrafficMode traffic_mode;

    // Traffic-Flow alignment (TFLOW): перед основным MSEPIBTX-solve строим
    // bandwidth-аware пути для всех агентов через iterated best-response
    // (`N_agents × tflow_iter_multiplier` итераций A*-search с edge-cost =
    // 1 + tflow_congestion_weight × current_traffic[next_cell]). Полученные
    // префиксы используются в get_smart_dist_IMPL как hint: operation,
    // первая клетка которой попадает на путь агента, получает bonus.
    //
    // dist -= tflow_lambda * alignment_bonus
    // 0.0 — выключить (поведение без TFLOW). Активно при `> 0`.
    // Env: `LORR_MSEPIBTX_TFLOW_LAMBDA=<F>`. Sweep: {0, 0.5, 1.0, 2.0}.
    double tflow_lambda;

    // Длина префикса пути (cells) на агента в TrafficFlow. Меньше — быстрее
    // compute, но bonus только на ближайшие шаги. 0 — auto (=50).
    // Env: `LORR_MSEPIBTX_TFLOW_PREFIX=<U>`.
    uint32_t tflow_prefix;

    // Множитель итераций iterated best-response: total = N_agents × multiplier.
    // 0 → 1×, 1 → 1×, 3 → 3×. Sweep: {1, 2, 3, 5}.
    // Env: `LORR_MSEPIBTX_TFLOW_ITER_MULTIPLIER=<U>`.
    uint32_t tflow_iter_multiplier;

    // Вес congestion в edge cost при A*: `1 + congestion_weight × traffic[pos]`.
    // 0 — пути выбираются без учёта congestion (== AON / shortest path).
    // Sweep: {1, 5, 10, 20, 50}.
    // Env: `LORR_MSEPIBTX_TFLOW_CONGESTION_WEIGHT=<U>`.
    uint32_t tflow_congestion_weight;

    // Edge-aware (directed) congestion: A* edge_cost += edge_cw × traffic_in[npos][opposite_dir].
    // Штраф за вход в cell где много встречного потока — резолвит headon
    // конфликты на уровне TFLOW path planning. 0 — выключить (только vertex
    // congestion). Idea 6 из tflow_review.md, confidence 7/10.
    // Sweep: {0, 5, 10, 20}.
    // Env: `LORR_MSEPIBTX_TFLOW_EDGE_CONGESTION_WEIGHT=<U>`.
    uint32_t tflow_edge_congestion_weight;

    // Использовать HM (BlockPDB/Precomputed) как heuristic в TFLOW A*.
    // true: h = max(Manhattan, get_hm()) — direction-aware дистанция с
    //       учётом rotation cost, A* почти линейный на iron BlockPDB.
    //       Но даёт **разные** paths vs walls-only (paths включают rotation
    //       overhead), что меняет alignment_score interpretation.
    // false: h = Manhattan — pure walls-only path (default, v3 behavior).
    // Env: `LORR_MSEPIBTX_TFLOW_USE_HM_HEURISTIC=<0|1>`.
    bool tflow_use_hm_heuristic;

    // Multiplicative edge cost в TFLOW A* (DefaultPlanner-style TFO, Chen AAAI'24).
    // true: edge_cost = 1 + (flow[curr][d]+1) × flow[next][opp_d] + vertex/2.
    //       Counter-flow penalty растёт мультипликативно — даёт лучший
    //       user-equilibrium на dense maps.
    // false: edge_cost = 1 + cw_v × traffic_v + cw_e × traffic_in_opp (additive).
    // Env: `LORR_MSEPIBTX_TFLOW_MULTIPLICATIVE_COST=<0|1>`.
    bool tflow_multiplicative_cost;

    // Дедлайн compute в миллисекундах. 0 — без ограничения. Иначе при
    // достижении лимита iterated best-response прерывается, текущие пути
    // используются как есть.
    // Env: `LORR_MSEPIBTX_TFLOW_DEADLINE_MS=<U>`.
    uint32_t tflow_deadline_ms;

    // Перестраивать TFLOW не каждый plan-call, а раз в N (амортизация).
    // 1 — каждый раз (compute может пере-съесть plan budget). N>1 — кэш на
    // (N-1) тиков: agent positions немного "stale" но prefix=50 на ~10 tick
    // window остаётся 70-90% валидным.
    // Env: `LORR_MSEPIBTX_TFLOW_RECOMPUTE_EVERY=<U>`. Default 1.
    uint32_t tflow_recompute_every;

    // Off-path penalty: dist += λ_off × min(manhattan_to_nearest_cell_of_path, cap).
    // Чем дальше op_end_cell от paths_[r], тем выше штраф. Idea 2 из
    // tflow_review.md — даёт agents off-path "тяжесть притяжения" к path.
    // 0.0 — выключить (только alignment_score штрафует regress, off-path = 0).
    // Sweep: {0, 0.25, 0.5, 1.0}. Манхэттен ignores walls — на maze/room
    // даёт false low penalty через стены, лучше для open-карт (rand, warehouse).
    // Env: `LORR_MSEPIBTX_TFLOW_OFF_PATH_LAMBDA=<F>`.
    double tflow_off_path_lambda;

    // Cap для off-path penalty. Манхэттен от op_end_cell до nearest path cell.
    // Если расстояние ≥ cap → штраф = cap (max). Это ограничивает влияние
    // далёких off-path cells. Sweep: {3, 5, 8, 12}.
    // Env: `LORR_MSEPIBTX_TFLOW_OFF_PATH_CAP=<U>`. Default 5.
    uint32_t tflow_off_path_cap;

    // TFLOW «replace HM mode»: вместо аддитивного alignment_bonus / off_path_penalty
    // полностью переопределяем baseline-эвристику get_smart_dist_IMPL как
    // path-aware distance:
    //   dist_via_path(end_cell, r) =
    //       min over i in [0..len(path)): HM(end_cell, path[r][i])
    //                                     + (len − 1 − i)             // hops по path до конца префикса
    //                                     + tail_to_goal[r]           // HM(path[r].back, target)
    // baseline-dist = HM(end_cell, target) — оставляем как fallback,
    // итоговое dist = min(dist_via_path, baseline). Это семантически
    // эквивалентно DefaultPlanner::get_dist_2_path (Chen AAAI'24): вместо
    // прямой HM используется ribbon-distance "через ближайший cell пути".
    // Когда path хорошо коррелирует с TFO equilibrium — даёт сильный bias,
    // когда префикс не помогает (далеко off, путь невыгодный) — min откатывает
    // на обычную HM, не ухудшая baseline.
    //
    // Активируется при LORR_MSEPIBTX_TFLOW_REPLACE_HM=1 (default false).
    // Совместим с tflow_lambda / tflow_off_path_lambda — но рекомендация
    // включать только один из путей (replace_hm ИЛИ alignment+off_path).
    bool tflow_replace_hm;

    // EPIBTX TrafficFlow guide (Phase 0). Аддитивный alignment-bonus поверх
    // baseline HM в EPIBTX::get_smart_dist_IMPL — порт того же механизма, что
    // tflow_lambda даёт в MSEPIBTX. По умолчанию OFF: при tflow_guide=false
    // EPIBTX (и наследники EPIBTX_LNS/...) байт-в-байт совпадают с flagship,
    // а STEP-режим не вызывает get_traffic_flow().compute() вовсе.
    //
    // Когда включён (только на WAREHOUSE-картах, см. warehouse-gate в
    // executor_dispatch.cpp / epibtx.cpp):
    //   dist -= (int64_t)(tflow_guide_lambda * get_alignment_score(r, ...))
    // HM остаётся backbone, bonus аддитивен и ограничен (alignment_score ≤
    // длина op ≤ depth), поэтому не может инвертировать порядок operations.
    //
    // ВНИМАНИЕ: tflow_guide НЕЗАВИСИМ от tflow_lambda. tflow_lambda управляет
    // MSEPIBTX-веткой и триггером compute() в shared_env_bridge (DEFAULT-режим);
    // tflow_guide управляет EPIBTX-веткой и триггером compute() в STEP-режиме
    // (executor_dispatch). Это позволяет честный off-vs-on бенч EPIBTX без
    // влияния MSEPIBTX-настроек.
    //
    // Env: `LORR_EPIBTX_TFLOW_GUIDE=<0|1>` (default false).
    bool tflow_guide;

    // Множитель alignment-bonus в EPIBTX TrafficFlow guide. Активен только при
    // tflow_guide=true. dist -= tflow_guide_lambda * alignment_score.
    // Держать небольшим (bounded): alignment_score ∈ [0, op_len], типичный HM
    // 50..200, поэтому λ ∈ [0.1, 2.0] не инвертирует op-ordering. Sweep.
    // Env: `LORR_EPIBTX_TFLOW_GUIDE_LAMBDA=<F>` (default 0.5).
    double tflow_guide_lambda;

    // Формула потребления TrafficFlow guide в EPIBTX::get_smart_dist_IMPL.
    // Env `LORR_EPIBTX_TFLOW_GUIDE_MODE` (default 0). Активен при tflow_guide=true.
    //   0 = ADDITIVE via-path: dist += λ·(via − HM). HM остаётся backbone.
    //   1 = REPLACE: base = via (ribbon-distance как первичная эвристика, как
    //       DEFAULT get_dist_2_path; PIBT-style следование guide). Fallback на
    //       HM если via невалиден (нет guide для агента).
    //   2 = ALIGNMENT-bonus: dist -= λ·alignment_score (исходный Phase 0, слабый).
    uint32_t tflow_guide_mode;

    // ── EPIBTX follow-the-flow guide (ОТДЕЛЬНЫЙ фоновый TrafficFlow-сервис) ──
    // Независим от tflow_guide/tflow_lambda: свой сервис get_epibtx_tflow() с
    // фоновым потоком, своя точка потребления (reward+penalty в get_smart_dist_IMPL).
    // Интегрируется ТОЛЬКО в EPIBTX/EPIBTX_LNS. Default OFF → флагман байт-в-байт
    // (фоновый поток не стартует). Env: `LORR_EPIBTX_TFLOW_FOLLOW=<0|1>`.
    bool tflow_follow;

    // Поощрение за следование руслу: dist -= reward_lambda · alignment_score
    // (число forward-клеток op'а, совпавших с guide-путём агента от его клетки).
    // Env: `LORR_EPIBTX_TFLOW_REWARD_LAMBDA=<F>` (default 0.0). Sweep 0.25/0.5/1/2.
    double tflow_reward_lambda;

    // Штраф за сход с русла: dist += penalty_lambda · max(0, off − free_radius),
    // off = HM-дистанция от end-cell op'а до ближайшей клетки guide-пути (cap'нута).
    // Env: `LORR_EPIBTX_TFLOW_PENALTY_LAMBDA=<F>` (default 0.0). Sweep 0.25/0.5/1/2.
    double tflow_penalty_lambda;

    // «Радиус прощения» вокруг русла: в пределах free_radius клеток штрафа нет,
    // дальше — линейно до penalty_cap. Env: `LORR_EPIBTX_TFLOW_FREE_RADIUS=<U>`
    // (default 0). Sweep 0/1/2/3.
    uint32_t tflow_free_radius;

    // Насыщение off-path штрафа (cap для HM-дистанции до русла).
    // Env: `LORR_EPIBTX_TFLOW_FOLLOW_PENALTY_CAP=<U>` (default 5).
    uint32_t tflow_follow_penalty_cap;

    // Окно сканирования вдоль guide-пути (клетки). 0 → auto (= tflow_prefix).
    // Env: `LORR_EPIBTX_TFLOW_FOLLOW_LOOKAHEAD=<U>` (default 0).
    uint32_t tflow_follow_lookahead;

    // Строить guide-пути по DHM (если он ready), иначе HM. DHM congestion-aware,
    // но inadmissible как A*-эвристика → путь не гарантированно оптимален (guide,
    // приемлемо). Env: `LORR_EPIBTX_TFLOW_FOLLOW_USE_DHM=<0|1>` (default false).
    bool tflow_follow_use_dhm;

    // Мин. период пересчёта в фоновом потоке (мс), рейт-лимит. 0 — без лимита.
    // Env: `LORR_EPIBTX_TFLOW_FOLLOW_BG_MIN_PERIOD_MS=<U>` (default 0).
    uint32_t tflow_follow_bg_min_period_ms;

    // Масштабировать off-path penalty по «узости» клетки (connectivity): штраф
    // × constrainedness/255 → ~0 на открытых rand-картах (снимает open-коллапс
    // равномерного штрафа — R3: penalty λ=1.0 дал rand −13..−16%), активен в
    // узких maze/tunnel. Env: `LORR_EPIBTX_TFLOW_PENALTY_CONNECTIVITY_SCALE=<0|1>`.
    bool tflow_penalty_connectivity_scale;

    // Радиус окна для оценки «узости» (free-клеток вокруг клетки).
    // Env: `LORR_EPIBTX_TFLOW_CONNECTIVITY_RADIUS=<U>` (default 3).
    uint32_t tflow_connectivity_radius;

    // Локальный congestion-штраф: dist += λ · traffic_at(end_cell) (число guide-
    // путей через клетку). Агенты избегают предсказанно-загруженных клеток
    // (spread → меньше заторов на warehouse). НЕ требует следования руслу, не
    // зависит от per-agent stale. Метрика для fulfill.
    // Env: `LORR_EPIBTX_TFLOW_CONGESTION_PENALTY_LAMBDA=<F>` (default 0.0).
    double tflow_congestion_penalty_lambda;

    // Verification-only трейс follow-rate: доля случаев, когда выбранный ход агента
    // (desires[r]) идёт по TrafficFlow guide-пути (alignment_score>0). Печатает
    // сводку в run-log (LOG INFO), на поведение/счёт НЕ влияет (default OFF →
    // флагман байт-в-байт). Сравнение reward_lambda=0 (snapshot есть, reward не
    // применён) vs >0 показывает, реально ли reward тянет агентов на русло.
    // Env: `LORR_EPIBTX_TFLOW_TRACE=<0|1>` (default false).
    bool tflow_follow_trace;

    // EPIBTX bounded multi-dependency backtracking (порт механизма EPIBT5).
    // По умолчанию OFF — flagship baseline EPIBTX неизменён.
    //
    // Когда operation вытесняет ≥2 уже-зарезервированных агента, baseline
    // EPIBTX молча пропускает её (get_used == -2 → multi_conflict_skip). При
    // multi_conflict=true вместо skip собирается множество всех конфликтующих
    // агентов и они реплонируются совместно (build_multi_conflict), bounded
    // через multi_max_deps (размер множества) и multi_max_attempts (число
    // multi-попыток за один build, защита от рекурсивного взрыва).
    // Env: `LORR_EPIBTX_MULTI_CONFLICT=<0|1>`.
    bool multi_conflict;

    // Максимальный размер dependency-множества в multi_conflict. Если op
    // конфликтует с большим числом различных агентов — overflow → skip (как
    // baseline). Env: `LORR_EPIBTX_MULTI_MAX_DEPS=<U>`. Default 4.
    uint32_t multi_max_deps;

    // Cap на число multi-conflict попыток за один корневой build(). Защищает
    // от экспоненциального ветвления при глубоких train-конфликтах.
    // Env: `LORR_EPIBTX_MULTI_MAX_ATTEMPTS=<U>`. Default 32.
    uint32_t multi_max_attempts;
};

// --- Параметры PEPIBTX_LNS2 (shared-main multi-threaded LNS). ---
struct PepibtxLns2Config {
    // Число worker-потоков LNS, улучшающих одно общее состояние после
    // master EPIBTX::solve(): push-chain в thread-local overlay, commit с
    // валидацией под mutex (см. planner/pepibtx/pepibtx_lns2.hpp).
    // <=1 → ровно single-thread EPIBTX_LNS::solve(). Clamp в [0, 32].
    // Env: `LORR_PEPIBTX_LNS2_THREADS=<N>`. >= 0.
    uint32_t threads;
};

// --- Параметры базового EPIBTX (наследуется EPIBTX_LNS / PEPIBTX_LNS2). ---
struct EpibtxConfig {
    // Обработка in_delay-агентов в EPIBTX:
    //   - primitive_lock_allows запрещает FW для in_delay (forced WAIT),
    //   - init_seed_desires Pass 1 включает delay-агентов в forced-action
    //     ветку (резервируют curr_cell первыми),
    //   - in_primitive FORWARD + in_delay получает спецветку
    //     reserve_stuck_in_primitive_F (одни и те же ресурсы на всех depth),
    //   - cleanup_used_via_prev_paths симметрично чистит stuck-F.
    //
    // Default false: single-run fulfill-A 10000 ticks показал регрессию
    // ~−1.8% net (см. solution/readme/planners/epibtx/epibtx_delay.md).
    // Env: `LORR_EPIBTX_DELAY_HANDLING=0|1`.
    bool enable_delay_handling;

    // idea 1.3 (портировано из EPIBT24/26/29): вогнутая (concave) компрессия
    // backbone-дистанции в get_smart_dist_IMPL.
    //   raw  = base + epibt_depth   (base = HM либо tflow-via в REPLACE-режиме)
    //   dist = dist_compress_scale * f(raw)
    // где f выбирается dist_compress_mode:
    //   0 LINEAR — выключено, dist = raw (байт-в-байт текущий flagship).
    //   1 SQRT   — f = sqrt(raw)            (как EPIBT24).
    //   2 LOG1P  — f = log1p(raw)           (как EPIBT26/27, maze-A/B+room-A/B+rand-A/B/C/D-чемпион).
    //   3 LOG2   — f = log1p(log1p(raw))    (как EPIBT29, documented peak).
    // Под линейной HM дальние агенты доминируют в update_score-диффе и съедают
    // backtracking-бюджет; вогнутая компрессия раздавливает различия между
    // дальними агентами, освобождая бюджет для near-goal ходов в плотном заторе
    // — главный driver maze-A/B+room-A/B+rand-A/B/C/D-выигрыша EPIBT26/27/29 (в EPIBTX отсутствовал).
    // dist_compress_mode = 0 ИЛИ dist_compress_scale <= 0 → linear (flagship).
    // Скейлы под режим: sqrt≈4.0, log1p≈8.0, log2≈12.0. Раннее попадание в target
    // (early-hit dist=d) не компрессируется (целочисленный сигнал).
    // Env: `LORR_EPIBTX_DIST_COMPRESS_MODE=0|1|2|3`,
    //      `LORR_EPIBTX_DIST_COMPRESS_SCALE=<F>`.
    uint32_t dist_compress_mode;
    double dist_compress_scale;

    // Map-type gate для компрессии. true (default) → применять компрессию ТОЛЬКО
    // на MapType::RANDOM (открытые карты, где она даёт +18% на rand-dense), а на
    // узких maze/room держать linear (там компрессия регрессирует −30…−47%).
    // false → компрессия по всем картам (как задано mode/scale).
    // Env: `LORR_EPIBTX_DIST_COMPRESS_RANDOM_ONLY=0|1`.
    bool dist_compress_random_only;

    // idea 2.1 (портировано из EPIBT18/25): early-hit bonus. Flagship
    // early-hit — это flat dist=d при попадании op-path в target на шаге d
    // (epibtx.cpp:622-627): чем раньше доехал, тем меньше dist, но разница
    // между d=0 и d=2 всего «2». EPIBT18/25 усиливают предпочтение РАННЕЙ
    // парковки на цели: dist = d − bonus·(depth − d) (depth−d = «насколько
    // рано» относительно конца горизонта). Снижает near-goal idle/churn —
    // ось роста, которую endorse'ит multi-run LNS.
    // 0.0 (default) → dist = d (байт-в-байт flagship, parse_nonneg ≥ 0 →
    // bonus монотонно-безопасен). Sweep {1, 2, 4} (EPIBT18 ship 2.0).
    // Env: `LORR_EPIBTX_EARLY_HIT_BONUS=<F>`.
    double early_hit_bonus;

    // idea 2.2 (портировано из EPIBT23, epibt23.cpp:120-141): два op-shape
    // knob'а, применяются ПОСЛЕ финального dist*ops_size−desired (как в
    // EPIBT23), чтобы остаться в той же шкале.
    //   idle_tail_penalty: штраф за каждый trailing WAIT в хвосте op (после
    //     последнего FORWARD): dist += idle_tail_penalty·trailing_w. Давит
    //     «припарковался и стоит» в пользу продуктивных ходов.
    //   f_streak_bonus: бонус за непрерывный leading FORWARD в начале op:
    //     dist −= f_streak_bonus·leading_f. Поощряет длинные прямые рывки.
    // op — вектор ActionType длины ровно depth (padding WAIT, см.
    // epibt/operations.cpp:125), поэтому op[d] валиден для d ∈ [0, depth).
    // EPIBTX23 показал +10% simple, +9-12% tunnel — это home turf EPIBTX.
    // Обе 0.0 (default) → байт-в-байт flagship. Sweep idle {1,2,3}, f {0,1,2}.
    // Env: `LORR_EPIBTX_IDLE_TAIL_PENALTY=<F>`, `LORR_EPIBTX_F_STREAK_BONUS=<F>`.
    double idle_tail_penalty;
    double f_streak_bonus;

    // idea 17.3 (cross-tick congestion-EMA, порт из EPIBT15/34): TU-static
    // per-cell аккумулятор клеточных визитов из принятых планов прошлых тиков
    // c экспоненциальным decay. На каждом тике поверх backbone-дистанции
    // (HM либо tflow-via) добавляется λ·congestion[end_cell] ДО concave-
    // компрессии (dist_compress), так что congestion-штраф сжимается вместе с
    // HM — как в EPIBT34 (raw = HM + λ·cong + depth, потом log²). Тем самым
    // HM-greedy выбор автоматически избегает зон высокой нагрузки на dense/
    // congested картах (maze/room/rand), не разваливая ordering далёких агентов.
    //
    // Аккумулятор глобальный (file-static в epibtx.cpp), commit делается ровно
    // ОДИН раз на реальный тик (stamp-gate по g_epibtx_debug_tick): в конце
    // solve() decay'им весь аккумулятор и за каждый принятый план (desires≠WWW)
    // добавляем +1 в каждую посещённую cell.
    //
    //   congestion_lambda: вес congestion-добавки. dist_base += λ·cong[end_cell].
    //     0.0 (default) → read-lift И commit пропускаются → EPIBTX байт-в-байт
    //     flagship (ни чтения, ни накопления). 0.5 — эмпирический оптимум EPIBT15.
    //   congestion_decay: мультипликативное затухание аккумулятора в начале
    //     commit'а. 0.99 (default) — «забываем» примерно за 100 тиков; 1.0 —
    //     без затухания; 0.0 — полный reset каждый тик.
    // Env: `LORR_EPIBTX_CONGESTION_LAMBDA=<F>`, `LORR_EPIBTX_CONGESTION_DECAY=<F>`.
    double congestion_lambda;
    double congestion_decay;

    // ══ Movement/congestion heatmap penalty (per-cell EMA) ════════════════════
    // Отдельный от congestion слой: per-cell поле "насколько плохо в клетке",
    // штрафом в эвристике уводящее агентов в обход. Накопитель — глобальный
    // MovementHeatmap (environment/movement_heatmap.hpp), decay-EMA. Сбор —
    // execution-side на main-потоке (Executor::next_command,
    // collect_movement_heatmap_from_execution) из РЕАЛЬНОГО состояния каждый
    // реальный тик. Read-lift в get_smart_dist_IMPL:
    //   base += λ · f(max(0, heatmap[end_cell] − thr))   (ДО concave-компрессии)
    // Воркер (STEP) читает замороженный snapshot (published_), main копит в
    // badness_ → race-free (publish при idle воркера, async_step_planner::launch).
    //
    // ВКЛЮЧЕНИЕ: достаточно stuck_lambda > 0 (ship-default 3.0 → ВКЛ, см.
    //   kDefaults). При stuck_lambda <= 0 (откат) — ни сбора, ни чтения, ни
    //   аллокации → EPIBTX байт-в-байт flagship.
    //
    // ── ЧТО штрафуем (источник сигнала) ──────────────────────────────────────
    //   stuck_signal_mode: ЧТО копит коллектор за тик на клетку агента.
    //     0 WAIT (default)  — агент исполнил WAIT (loc+ori+counter неизменны,
    //                         не в delay) → «где буксуют». wait_weight. Острее
    //                         DHM на реальных заторах: warehouse +1.3-2.5% vs
    //                         PRESENCE, random нейтрально (planning-10).
    //     1 PRESENCE        — КАЖДЫЙ активный агент (не в delay) → его клетка:
    //                         плотность присутствия (traffic). «Где толпа» →
    //                         уводим в обход. wait_weight как вес присутствия.
    //     2 MOVEMENT        — агент, который СДВИНУЛСЯ за тик → его клетка:
    //                         плотность ПОТОКА (где реально едут). wait_weight.
    //   stuck_wait_weight: вес вклада за событие сигнала (1.0 default). λ и
    //     wait_weight взаимозаменяемы (итоговый множитель λ·weight); крутить λ.
    //   stuck_noprogress_weight: legacy planner-side (collect_mode==0) вклад за
    //     непродуктивный ход. Execution-side НЕ используется (цель недоступна на
    //     exec_env). 0.0 (default).
    //   stuck_streak_scale: эскалация по ДЛИТЕЛЬНОСТИ застревания (WAIT mode 0
    //     only). >0 → вклад = weight·(1 + scale·min(streak−1, streak_cap)), где
    //     streak — сколько тиков подряд агент ждёт в этой клетке. «Давно стоит» →
    //     сильнее штраф. 0.0 (default) → без эскалации (вклад = weight).
    //   stuck_streak_cap: потолок streak−1 в эскалации. 20 (default).
    //   stuck_radius: пространственный разлёт вклада. 0 (default) — только клетка
    //     агента. 1 — плюс 4 ортогональных свободных соседа с весом
    //     weight·radius_falloff (затор = РЕГИОН, не точка).
    //   stuck_radius_falloff: вес соседей при radius=1. 0.5 (default).
    //
    // ── КАК копим ────────────────────────────────────────────────────────────
    //   stuck_decay: затухание поля/тик. 0.99 (default) ≈ память ~100 тиков;
    //     1.0 — без затухания (копит весь прогон); 0.0 — reset каждый тик.
    //   stuck_decay_mode: 0 MULT (default, v*=decay) / 1 LINEAR (v−=(1−decay),
    //     floored 0). LINEAR забывает старые пики линейно, не экспоненциально.
    //   stuck_add_mode: правило накопления в клетке. 0 SUM (default, +=weight) /
    //     1 MAX (=max(cur, weight)) — MAX не растёт от повторов, хранит «худшее».
    //   stuck_cap: насыщение клетки после накопления (v = min(v, cap)). 0.0
    //     (default) — без насыщения. Гасит runaway-горячие клетки.
    //
    // ── КАК штрафуем (apply) ──────────────────────────────────────────────────
    //   stuck_norm_mode: нормировка h перед штрафом (map-robust λ). 0 RAW
    //     / 1 FLEET (h·norm_ref/fleet — поперёк плотностей) / 2 MAXNORM (default)
    //     (h/read_max ∈ [0,1] — относительно текущего пика). base += λ·f(max(0,
    //     norm(h)−thr)).
    //   stuck_norm_ref: референс-флот для FLEET-нормировки. 1000.0 (default).
    //   stuck_threshold: штраф только на h > thr (eff = max(0, norm(h)−thr)).
    //     Фокус на ИСТИННЫХ заторах. 0.0 (default) — штрафуем любую ненулевую.
    //   stuck_apply_mode: f(eff). 0 LINEAR (default) / 1 SQRT / 2 LOG1P — сжать
    //     пики, мягче искажать ordering. base += λ·f(eff).
    //   stuck_path_mode: ПО КАКИМ клеткам op-пути берём h. 0 END (default — только
    //     конечная клетка path.back(), как раньше) / 1 SUM (Σ по всем клеткам
    //     op-пути — штраф за ВЕСЬ маршрут сквозь затор) / 2 MAX (худшая клетка
    //     пути) / 3 MEAN (Σ/len). SUM/MAX усиливают сигнал «этот ход ведёт через
    //     congestion», не только «входит в горячую клетку».
    //   stuck_post_compress: КУДА вливать штраф относительно concave-компрессии.
    //     false — в base ДО компрессии: dist=scale·f(HM+λ·pen+depth) →
    //     на RANDOM (где компрессия ВКЛ, log1p scale12) штраф РАЗДАВЛИВАЕТСЯ
    //     (log1p(100+8)≈log1p(100)), эффект мал для дальних. true (default) — ПОСЛЕ:
    //     dist=scale·f(HM+depth)+λ·pen → штраф равномерный, не сжат компрессией
    //     (сильнее на RANDOM). Для post λ обычно меньше (dist уже сжат в ~0..60).
    //   stuck_random_only: применять штраф ТОЛЬКО на MapType::RANDOM (на узких
    //     maze/tunel обход невозможен → штраф вредит). false (default).
    //
    // ── Источник наполнения ──────────────────────────────────────────────────
    //   stuck_collect_mode: 0 = planner-side (predicted desires в solve(); в STEP
    //     НЕ работает — async-воркер не двигает g_epibtx_debug_tick → поле
    //     пустое; SYNC-only legacy). 1 = execution-side main-thread (рабочий путь
    //     для STEP+SYNC). 1 (default).
    //
    // Env (все LORR_EPIBTX_STUCK_*): _LAMBDA/_DECAY/_WAIT_WEIGHT/_NOPROGRESS_WEIGHT
    //   /_THRESHOLD/_CAP/_RADIUS_FALLOFF/_STREAK_SCALE/_STREAK_CAP/_NORM_REF=<F>;
    //   _RANDOM_ONLY=0|1; _COLLECT_MODE=0|1; _APPLY_MODE/_SIGNAL_MODE/_DECAY_MODE/
    //   _ADD_MODE/_NORM_MODE=<U>; _RADIUS=<U>.
    double stuck_lambda;
    double stuck_decay;
    double stuck_wait_weight;
    double stuck_noprogress_weight;
    bool stuck_random_only;
    uint32_t stuck_collect_mode;
    double stuck_threshold;
    uint32_t stuck_apply_mode;
    uint32_t stuck_signal_mode;
    uint32_t stuck_decay_mode;
    uint32_t stuck_add_mode;
    double stuck_cap;
    uint32_t stuck_radius;
    double stuck_radius_falloff;
    double stuck_streak_scale;
    double stuck_streak_cap;
    uint32_t stuck_norm_mode;
    double stuck_norm_ref;
    uint32_t stuck_path_mode;
    bool stuck_post_compress;
    // Пространственная форма разлёта heat-вклада в emit() (executor-коллектор).
    //   0 ORTHO_FLAT (default): текущий путь — radius=0 центр; radius=1 +4 орто-
    //     соседа весом falloff. Байт-в-байт flagship при дефолтах.
    //   1 ORTHO_RINGS: многокольцевой орто-разлёт до stuck_radius, вес falloff^d
    //     (d = |dr|+|dc| манхэттен). 2 CHEBYSHEV_RINGS: то же, 8-связность (вкл.
    //     диагонали), d = max(|dr|,|dc|). 3 GAUSSIAN: вес exp(-(dr²+dc²)/(2σ²)),
    //     окно ±stuck_radius, 8-связность. 4 BFS_GEODESIC: BFS по СВОБОДНЫМ
    //     клеткам до глубины stuck_radius, вес falloff^depth — heat не течёт
    //     сквозь стену (узкие проходы). Все соседи wall-check (obstacle_map==0).
    //     Env LORR_EPIBTX_STUCK_SPREAD_MODE.
    uint32_t stuck_spread_mode;
    // σ гауссова ядра (mode 3). 1.0 (default). Env LORR_EPIBTX_STUCK_SPREAD_SIGMA.
    double stuck_spread_sigma;
    // Нормировать ядро (Σвесов==1) → суммарная инжектируемая масса на агента не
    // растёт с radius, λ/scale остаются сопоставимы между радиусами. false
    // (default). Env LORR_EPIBTX_STUCK_SPREAD_MASS_NORMALIZE.
    bool stuck_spread_mass_normalize;

    // ── DynamicHeuristicMatrix: congestion-weighted ПЕРЕСТРОЕНИЕ дистанции ──────
    // Не аддитивный штраф за клетку (выше), а полная congestion-Дейкстра от целей
    // (environment/dynamic_heuristic_matrix.{hpp,cpp}, singleton get_dynamic_hm()):
    // cost(forward into cell)=graph_weight+round(λ·norm(heatmap)·scale); dyn(node,
    // target)=кратчайший взвешенный путь. Эвристика САМА уводит агента по менее
    // забитому маршруту на ВСЮ дорогу (а не штрафует клетку приземления). REPLACE
    // base=dyn в get_smart_dist_IMPL, если строка построена; иначе fallback на HM.
    // Считается на worker-потоке ПЕРЕД solve (как TrafficFlow), читает heatmap
    // published_ snapshot, амортизированно (приоритет по importance×staleness,
    // deadline-bounded). ⚠ На IRON_HARVEST ВЫРУБЛЕНО жёстко (3.4M клеток → строка
    // ~54MB, OOM; там admissible BlockPDB) — гейт в async_step_planner/epibtx/collector.
    //   dijkstra_lambda: множитель congestion-штрафа И мастер-switch. 0.0 (default)
    //     → не считается/не аллоцируется → flagship байт-в-байт. При λ=0 поле ==
    //     HM ровно (штраф 0). Требует наполненного heatmap (сбор гейтится на
    //     stuck_lambda>0 || dijkstra_lambda>0).
    //   dijkstra_scale: разрешение штрафа. penalty=round(λ·norm·scale). 4.0 (default).
    //   dijkstra_recompute_every: пересчёт раз в N boundary'ев (амортизация; heatmap
    //     плавный из-за decay). 5 (default).
    //   dijkstra_max_targets: потолок (re)build целей за пересчёт (round-robin;
    //     0 = без лимита, deadline-bounded). На random целей ~= агентов → cap
    //     ограничивает per-boundary стоимость. 0 (default).
    //   dijkstra_random_only: REPLACE ТОЛЬКО на MapType::RANDOM. false (default).
    //   dijkstra_budget_ms: потолок времени одного recompute на worker'е (мс).
    //     0 (default) = remaining/3 (как tflow). >0 = min(remaining/3, budget_ms) —
    //     ограничивает кражу solve-бюджета (recompute дорог на больших картах ~150ms).
    //   dijkstra_recompute_after_solve: КОГДА пересчитывать на worker'е. false
    //     (default) = ПЕРЕД solve. true = ПОСЛЕ solve в post-solve slack для
    //     СЛЕДУЮЩЕГО boundary (ноль кражи у solve). ⚠ EXPERIMENTAL: формальная гонка
    //     на heatmap published_ (нужен private-snapshot до default-on) — Run F
    //     показал нейтральность vs pre. Default-off.
    //   dijkstra_apply_mode: КАК применять dyn в get_smart_dist_IMPL.
    //     0 REPLACE (default): base = dyn (вся дистанция congestion-взвешена, ИДЁТ
    //       через concave-компрессию → на RANDOM congestion раздавливается log1p
    //       для дальних агентов, как pre-compress аддитив — потолок выигрыша).
    //     1 ADDITIVE_EXCESS: base = HM (сжимается как обычная HM), а route-aware
    //       congestion-излишек (dyn−HM ≥ 0) добавляется ПОСЛЕ компрессии (не
    //       раздавлен — как stuck_penalty_post, iter10 находка) с весом
    //       dijkstra_excess_lambda. Гипотеза: расширяет random-выигрыш на loose-
    //       budget (rand-B/D), где REPLACE-сигнал сжат.
    //   dijkstra_excess_lambda: вес ADDITIVE_EXCESS-штрафа. 0 (default) → mode 1
    //     no-op. Свипать на RANDOM {0.5,1,2,4}.
    // Env: LORR_EPIBTX_DIJKSTRA_{LAMBDA,SCALE,RECOMPUTE_EVERY,MAX_TARGETS,RANDOM_ONLY,
    //   BUDGET_MS,RECOMPUTE_AFTER_SOLVE,APPLY_MODE,EXCESS_LAMBDA}.
    double dijkstra_lambda;
    double dijkstra_scale;
    uint32_t dijkstra_recompute_every;
    uint32_t dijkstra_max_targets;
    bool dijkstra_random_only;
    uint32_t dijkstra_budget_ms;
    bool dijkstra_recompute_after_solve;
    uint32_t dijkstra_apply_mode;
    double dijkstra_excess_lambda;
    // dijkstra_warehouse: дополнительно активировать dijkstra-REPLACE на
    // MapType::WAREHOUSE (fulfill). false (default) → off на warehouse. Recompute
    // на worker'е фанится в config.threads потоков (launch_threads, строки
    // независимы) → покрытие тысяч целей за несколько boundary'ев; непокрытые →
    // HM fallback. На warehouse компрессия off → REPLACE даёт полный route-aware
    // congestion-маршрут (обход забитых проходов; параллельные проходы есть).
    // Прогон: --threads 16 --parallel 1. iron остаётся hard-off.
    bool dijkstra_warehouse;
    // dijkstra_partition: вместо cell-DHM (get_dynamic_hm, Дейкстра по 4F cell-узлам)
    // использовать PartitionDynamicHeuristicMatrix — congestion на ГРАФЕ ПАРТИЦИЙ
    // (P≈F/size узлов, строка P×4B). Дёшево по времени/памяти → DHM feasible на
    // больших картах (cell-DHM на iron OOM). get() даёт congestion-EXCESS маршрута,
    // get_smart_dist_IMPL добавляет к HM (base += excess, до компрессии). false
    // (default) → cell-DHM. Env: LORR_EPIBTX_DIJKSTRA_PARTITION.
    bool dijkstra_partition;
    // Размер партиции (клеток) для partition-DHM. Меньше → больше партиций → тоньше
    // congestion-резолюция, но Дейкстра по графу партиций дороже. 16 (default).
    // Env: LORR_EPIBTX_DIJKSTRA_PARTITION_SIZE.
    uint32_t dijkstra_partition_size;
    // DHM-side порог: штрафуем клетку только если norm(heat) > thr (eff=norm−thr,
    // penalty=round(λ·eff·scale)). Отсекает лёгкий/forced-коридорный трафик →
    // защищает узкие карты от REPLACE-инфляции единственного коридора. 0.0
    // (default) → штраф за любой ненулевой heat (как раньше).
    // Env LORR_EPIBTX_DIJKSTRA_THRESHOLD.
    double dijkstra_threshold;
    // Потолок per-cell DHM-штрафа (после round). 0 (default) — без потолка. >0 →
    // pen=min(pen, cap): можно поднять λ·scale ради тонкого градиента в mid-range,
    // не раздувая Dial-ring (cost ∝ max_penalty) и не инфлируя forced-коридоры
    // выше cap. Env LORR_EPIBTX_DIJKSTRA_PENALTY_CAP.
    uint32_t dijkstra_penalty_cap;
    // Anticipatory congestion (TrafficFlow → DHM penalty, Фаза 1). Реактивный
    // DHM штрафует клетки по movement_heatmap (где агенты УЖЕ буксовали).
    // Anticipatory-слой добавляет штраф на клетки ПРЕДСКАЗАННОГО будущего пути
    // агентов — guide-русла из TrafficFlow (traffic_at(cell) = #guide-путей через
    // клетку) — ещё ДО возникновения затора. Лежит ПОВЕРХ реактивного DHM
    // (penalty суммируется в penalty_by_cell перед Дейкстрой; требует
    // dijkstra_lambda>0 — рёбра congestion-поля строит реактивный путь). Сигнал
    // берётся из того же TrafficFlow-инстанса, что tflow_guide; compute() гейтится
    // в async_step_planner, когда anticipatory активен (иначе traffic_ пустой).
    //   dijkstra_anticipatory_lambda: master-switch фичи. 0.0 (default) → штраф не
    //     строится, поле байт-в-байт совпадает с реактивным flagship. >0 — вес.
    //   dijkstra_anticipatory_scale: разрешение штрафа (как dijkstra_scale). 4.0.
    //   dijkstra_anticipatory_radius: geodesic-разлёт штрафа на свободные клетки
    //     вокруг русла (BFS-релаксация по is_free, стена не пропускает, линейное
    //     по глубине затухание, аккумуляция через max). 0 (default) = только
    //     клетки самого русла, без разлёта.
    //   dijkstra_anticipatory_random_only: гейт по типу карты (как
    //     dijkstra_random_only) — anticipatory ТОЛЬКО на RANDOM (+ WAREHOUSE при
    //     dijkstra_warehouse). false (default). Узкие карты (maze/tunnel) могут
    //     регрессить (обход congested-клетки невозможен) → гейт под этот флаг.
    // Env: LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_{LAMBDA,SCALE,RADIUS,RANDOM_ONLY}.
    double dijkstra_anticipatory_lambda;
    double dijkstra_anticipatory_scale;
    uint32_t dijkstra_anticipatory_radius;
    bool dijkstra_anticipatory_random_only;

    // Static congestion-HM (heatmap → GG → один build HM, без рантайм-DHM).
    // Two-pass: прогон 1 (env LORR_HM_CONGESTION_DUMP=path) периодически дампит
    // накопленный movement_heatmap-профиль; прогон 2 (env LORR_HM_CONGESTION_LOAD=path,
    // dijkstra_lambda=0) в preprocess вшивает congestion в GG-веса FORWARD-входа
    // (penalty(cell)=round(λ·norm(profile)·scale), MAXNORM по profile_max, зажат cap),
    // после чего Graph+HM строятся ОДИН РАЗ с congestion (HM::build_row читает
    // get_weight → congestion в backbone) — рантайм-DHM не нужен. Bake в preprocess
    // (до worker/scheduler потоков) → нет concurrency-rebuild. cap обязателен:
    // защищает uint16-хранилище HM от overflow на длинных путях. default-off
    // (lambda=0 → bake no-op даже при заданном LOAD-path → flagship байт-в-байт).
    //   hm_congestion_lambda: вес штрафа (0 = выключено).
    //   hm_congestion_scale:  разрешение штрафа (как dijkstra_scale). 4.0.
    //   hm_congestion_cap:    потолок per-cell штрафа в GG-вес (uint16-safety). 8.
    //   hm_congestion_dump_every: период (boundary) перезаписи dump-файла. 200.
    // Env: LORR_HM_CONGESTION_{LAMBDA,SCALE,CAP,DUMP_EVERY}. DUMP/LOAD — tag-basename
    // БЕЗ слэшей (benchmark.py пихает значение в имя лог-файла); реальный путь
    // /tmp/hmprof_<tag>.hmprof строится в коде (серверный /tmp, вне репо).
    double hm_congestion_lambda;
    double hm_congestion_scale;
    uint32_t hm_congestion_cap;
    uint32_t hm_congestion_dump_every;

    // idea iter8 (robot_power exponent, консенсус 4 файлов + iter7 stir):
    // показатель степени в recompute_order_and_power. Базовая «сырая» сила
    // агента power0 = (max_weight − weight[r]) / max_weight ∈ (0, 1] задаёт
    // приоритет по рангу очереди (1.0 — самый приоритетный, ~0 — самый
    // последний). Раньше она жёстко возводилась в квадрат (power0·power0),
    // что и есть текущий объектив, по которому весь backtracker hill-climb'ит
    // (cur_score += diff·robot_power[r], epibtx.cpp:947). Здесь экспонента
    // вынесена в параметр:
    //   robot_power[r] = power0 ^ robot_power_exponent.
    // Поскольку power0 ∈ (0,1], БОЛЬШАЯ экспонента сильнее «прижимает» хвост
    // очереди к нулю (резче выделяет топ-приоритетных near-goal агентов →
    // throughput на maze-A/B+room-A/B+rand-A/B/C/D), МЕНЬШАЯ — выравнивает к far/stuck агентам
    // (мягче, может помочь simple/tunnel crowns). Гейт — per-agent ранг
    // приоритета, НЕ per-cell density, поэтому структурно обходит A-vs-B
    // density-variance, на которой washился каждый congestion-port.
    // 2.0 (default) → берётся точная ветка power0·power0 (НЕ std::pow, чтобы
    // гарантировать бит-в-бит идентичность flagship). Sweep {1.0,1.5,2.0,3.0}.
    // Env: `LORR_EPIBTX_ROBOT_POWER_EXPONENT=<F>` (>0; 0/neg → fallback 2.0).
    double robot_power_exponent;

    // idea iter9 (score-gated adaptive pass count, консенсус ревью MS1):
    // EPIBTX в step/sync pipeline вызывает solve() РОВНО ДВАЖДЫ (double-pass:
    // executor_dispatch.cpp case EPIBTX, async_step_planner.cpp). Второй проход
    // re-build'ит agents (visited_counter++) поверх reservations первого pass и
    // находит лучшие desires. cur_score — это монотонный hill-climb-объектив
    // бэктрекера (cur_score += diff·robot_power, epibtx.cpp:947); clear() сбрасывает
    // его в 0, а solve() его НЕ сбрасывает → между проходами score только растёт
    // (бэктрекер принимает лишь улучшающие ходы). Triple/quad-pass пробовали
    // «вслепую» — variance/regression (executor_dispatch.cpp коммент). Здесь число
    // проходов вынесено в параметр И добавлен score-improve early-stop: после
    // КАЖДОГО доп-прохода сравниваем get_score() с предыдущим; если прирост
    // <= 1e-9 — больше проходов не делаем (converged). Это даёт дешёвый extra-pass
    // только там, где он реально двигает score (under-converged dense-rand, STEP),
    // и не тратит wall-budget на сошедшихся simple/tunnel.
    //
    //   solve_passes: максимум вызовов solve() за один планировочный тик.
    //     **4 (default, config.hpp init)** — pass1 + до 3 доп-проходов с early-stop
    //     по score (⬆ 2→4 2026-06-14). 2 — pass1 + РОВНО один доп-проход (прежний
    //     double-pass flagship). >=3 — pass1 + до (solve_passes-1) доп-проходов с
    //     early-stop. **1 НЕ даёт single-pass при op_inherit=true** — floor в
    //     epibtx_persistent_round поднимает его до 2 (warm-start нужен unbiased
    //     проход); для истинного single-pass см. single_pass ниже. LNS-путь поле
    //     НЕ читает (solve_passes только в non-LNS multi-pass ветке persistent).
    // Env: `LORR_EPIBTX_SOLVE_PASSES=<N>` (>=1; positive-uint).
    uint32_t solve_passes;

    // single_pass: форсит РОВНО один EPIBTX::solve() (+ unbiased recompute при
    // op_inherit) на STEP/SYNC persistent-пути, в обход op_inherit-floor (который
    // иначе поднимает solve_passes=1 до 2). Default false → байт-в-байт flagship
    // (дефолтный solve_passes=4 >= 2, floor и так не срабатывает). Затрагивает
    // ТОЛЬКО plain EPIBTX (LNS-путь multi-pass-цикл не использует; PlannerMode::
    // DEFAULT и так делает один solve()). Env: `LORR_EPIBTX_SINGLE_PASS=0|1`.
    bool single_pass;

    // Alternating-bargaining anti-ping-pong guard (порт EPIBT20 idea 19.1).
    // В chain-push разрешении конфликтов (build_impl) агент r может вытеснить
    // to_r; без защиты возможен intra-chain ping-pong (r↔to_r перевытесняют друг
    // друга, жгут backtracking-бюджет без прогресса). При bargaining=true ведём
    // per-build concession_balance: если r уже уступал to_r в этом build, НЕ даём
    // r вытеснить to_r дважды подряд (cap ±5). Default false → байт-идентично
    // (map не аллоцируется, ветки no-op). Env: `LORR_EPIBTX_BARGAINING_MODE=0|1`.
    bool bargaining;

    // idea (movement_analysis.md): gait-aware tie-break в get_smart_dist_IMPL.
    // При равной HM-дистанции (на плоских картах таких ничьих масса) flagship
    // ломает выбор арбитражным `−desired` (порядок ИНДЕКСА операции, НЕ качество
    // хода) → берёт rotate-first / leading-wait op → 360°-спины и idle-when-free
    // (подтверждено потиково на simple-1, ноль congestion). При true ничьи
    // разрешаются по качеству движения: leading-FORWARD выигрывает, leading-WAIT
    // и повороты штрафуются; величина ограничена < ops_size, поэтому НИКОГДА не
    // перебивает HM-прогресс — только ничьи. Default false → байт-в-байт flagship.
    // Env: `LORR_EPIBTX_GAIT_TIEBREAK=0|1`.
    bool gait_tiebreak;

    // Operation inheritance / plan inertia для STEP-reuse. set_inherited_seed
    // (перед solve) запоминает план прошлого boundary, сдвинутый на исполненное
    // действие (get_operation_next, по дельте pos/ori; не завершил — не сдвигаем).
    // get_smart_dist_IMPL даёт scoring-bias по длине совпадающего ПРЕФИКСА
    // candidate-op с унаследованной (ABC > AB* > A**) → solve предпочитает
    // продолжить прошлый план. НЕ pre-solve seed (тот резервирует пути наперёд →
    // коллапс −77%) и НЕ post-solve polish (no-op, 90% revert). Default false →
    // байт-в-байт flagship. Env: `LORR_EPIBTX_OP_INHERIT=0|1`.
    bool op_inherit;

    // Сила scoring-bias наследования: dist -= inherit_bonus × len(общий префикс
    // candidate-op с унаследованной op). Чем длиннее общий префикс с прошлым
    // планом — тем сильнее предпочтение (инерция). Активно при op_inherit && >0.
    // HM-единицы (типичный dist 50..200); разумный диапазон 1..8, sweep'ать.
    // Env: `LORR_EPIBTX_INHERIT_BONUS=<F>` (>=0; 0 = off).
    double inherit_bonus;

    // Модель резервирования ресурсов (used_pos / used_edge) в EPIBTX:
    //   0 — per-DEPTH (op-индекс), used_pos(pos, depth), depth ∈ [0, depth).
    //       Текущий flagship: один reservation на всё окно действия.
    //   1 — per-TICK, used_pos(pos, tick), tick ∈ [0, depth × action_cost).
    //       Действие длится action_cost (= max primitive_duration) тиков, и
    //       резервирование раскладывается по тикам → больше параллелизма
    //       (поточное движение нескольких роботов через bottleneck в разные
    //       тики). Семантика портирована из standalone EPIBTX_TICK. Несовместимо
    //       с multi_conflict (depth-индексное журналирование) — при mode==1
    //       multi_conflict/bargaining принудительно выключаются.
    // Default 0 → байт-в-байт flagship (ветки mode==1 не исполняются).
    // Env: `LORR_EPIBTX_RESERVATION_MODE=0|1`.
    uint32_t reservation_mode;

    // Какие из 6 directed-рёбер F-хода (A→B) EPIBTX резервирует — битовая маска,
    // запекается в построение Graph::forward_edges (немаскированные рёбра = 0,
    // hot-path их пропускает). Биты: 0=A→B(сам ход), 1=B→A(swap-защита),
    // 2/3=перпендикулярный въезд в A, 4/5=перпендикулярный выезд из B. C/R
    // резервируют только вершину (рёбра не трогаются). Default 51 (0b110011 =
    // A→B + swap + перп-выезд из B): держать обе перп-пары (mask 63) over-constrain'ит
    // flow — убрана пара въезда в A → +12% малые / +1-3% fulfill, swap критичен
    // (без него head-on дедлоки). 63 = прежняя модель «все 6». Env: `LORR_EPIBTX_F_EDGE_MASK`.
    uint32_t f_edge_mask;

    // Freeze committed (mid-primitive) agents during the solve: после того как
    // forced in-primitive агент размещён в Pass 1 init_seed_desires, помечаем его
    // skipped_init_ → solve() его не пере-оптимизирует, его multi-step резерв
    // стабилен от тика к тику. Свободные агенты планируются вокруг стабильной
    // картины (меньше churn в TICK, где solve идёт каждый тик mid-primitive).
    // Default false → байт-в-байт flagship. Env: `LORR_EPIBTX_FREEZE_COMMITTED`.
    bool freeze_committed_in_primitive;

    // WAIT_RETRY POST-pass (stuck-resolution): после основного solve loop для
    // агентов с финальным desires=0 (WAIT) запустить build() ещё раз с fresh
    // visited_counter (обходит lockup curr_visited из main loop), multi-pass до
    // convergence. ВКЛЮЧЕНО дефолтом (вшитый winning-конфиг tunnel: passes=10,
    // push=2 escalation). Полное описание механизма и env-сweep'ов —
    // solution/readme/planners/epibtx/stuck_resolution.md.
    //
    // wait_retry_cap: cap на число retried-агентов за один pass.
    //   std::numeric_limits<int>::max() (default) — без лимита; 0 — выключить
    //   весь WAIT_RETRY блок (baseline). Env `LORR_EPIBTX_WAIT_RETRY`: =0 выкл,
    //   =1 unlimited (on/off-зонд), =N cap per pass.
    uint32_t wait_retry_cap;

    // wait_retry_passes: сколько раз повторять WAIT_RETRY до convergence (break
    //   если pass не accept'нул ничего или score не вырос). Default 10, sweet
    //   spot 3-10. Env `LORR_EPIBTX_WAIT_RETRY_PASSES=<N>` (>=1).
    uint32_t wait_retry_passes;

    // wait_retry_push_mode: g_force_top_inheritance в retry pass (stuck может
    //   push'нуть ближнего соседа). 0 — PUSH off; 1 — eager (все passes); 2
    //   (default) — escalation (pass 0 без PUSH, включить при score-стагнации).
    //   Env `LORR_EPIBTX_WAIT_RETRY_PUSH=0|1|2`.
    uint32_t wait_retry_push_mode;

    // wait_retry_stuck_sort: true — retry-target'ы в порядке убывания consec_wait
    //   (most-stuck first, через epibtx_deadlock_state). false (default) —
    //   tail-of-order (далёкие от цели первыми). Env
    //   `LORR_EPIBTX_WAIT_RETRY_STUCK_SORT=0|1`.
    bool wait_retry_stuck_sort;

    // BLOCK_PENALTY (get_smart_dist_IMPL): штраф op'у, чей путь входит в клетку
    // под агентом-блокером с priority >= own (как минимум так же stuck). lambda>0
    // включает; min_my_pri — gate (skip если my_pri < threshold); mode 0 linear
    // (depth-d) / 1 quadratic / 2 front-only. Все default → off/байт-в-байт.
    // Env `LORR_EPIBTX_BLOCK_PENALTY_LAMBDA=<F>`, `_MIN_MY_PRI=<U>`, `_MODE=0|1|2`.
    double   block_penalty_lambda;
    uint32_t block_penalty_min_my_pri;
    uint32_t block_penalty_mode;

    // OBJ_* (reshape целевой функции EPIBTX_LNS; OBJ_SPEC.md). Все default-off →
    // байт-в-байт flagship. Env `LORR_EPIBTX_OBJ_*`.
    //   path_progress: per-step HM-reduction бонус (F-F-F ценнее R-R-F при равном
    //     endpoint), gate random_only (узкие maze регрессируют).
    //   follow: convoy-бонус за вход в клетку соседа; samedir (default true) —
    //     только если сосед смотрит в ту же сторону.
    //   arrive_bonus: бонус op'у, чей endpoint реально доводит до цели (HM==0).
    //   uniform_power: вес=1 всем активным (LNS максимизирует ЧИСЛО движущихся);
    //   power_floor: поднять вес хвоста очереди. Гейчены на {SIMPLE,RANDOM,ROOM,MAZE}.
    double   obj_path_progress_lambda;
    bool     obj_path_progress_random_only;
    double   obj_follow_lambda;
    bool     obj_follow_samedir;
    // obj_follow_room_only: сузить convoy-бонус obj_follow до MapType::ROOM. ТЕСТ
    // (planning-20): кажущийся room +3% (2 прогона) ОКАЗАЛСЯ ШУМОМ — 3-й прогон −5.6%,
    // byte-identical maze-контроль (гейт исключает maze) дал +5.73% на ИДЕНТИЧНОМ коде
    // → мелкие single-scenario карты имеют ±5-6% async-шум. WITHIN-NOISE, НЕ шипится.
    // default-off → obj_follow глобальный (как раньше). Оставлен как knob.
    bool     obj_follow_room_only;
    double   obj_arrive_bonus;
    bool     obj_uniform_power;
    // uniform_power_random_only: сузить гейт obj_uniform_power до ОДНОЙ MapType::RANDOM
    // (вместо {SIMPLE,RANDOM,ROOM,MAZE}). flatten хвоста лечит rand sacrificial-lock
    // (+5% rand, вкл. eval rand-A), но ВРЕДИТ тесным maze/room (−14..−16%, там sacrificial
    // плохо); random-only изолирует rand-выигрыш. default-off → гейт прежний (байт-в-байт).
    bool     obj_uniform_power_random_only;
    double   obj_power_floor;
    // lns_anneal_tol (+ random_only): threshold-accepting в EPIBTX_LNS::solve()
    // ПОСЛЕ строгой сходимости — consider() принимает свип, ухудшающий cur_score
    // не более чем на tol. Под uniform-power flatten плато rand окружено sacrificial-
    // ходами (один шаг −diff, затем +diff после прохода хвостов); tol делает escape
    // достижимым, а flatten — выгодным (две мультипликативные ручки). best-incumbent
    // restore гарантирует возврат score ≥ strict-оптимума → худший случай = wasted
    // budget, не худший план. random_only: эффект только на MapType::RANDOM (eval
    // rand-A). tol=0 → off (байт-в-байт; std::max со старым LORR_LNS_ANNEAL_TOL).
    double   lns_anneal_tol;
    bool     lns_anneal_tol_random_only;
    // obj_stuck_flatten_thr (+ random_only): поднять robot_power ЗАСТРЯВШИХ хвостов
    // (consec_wait_per_agent >= thr) до 1.0, сохранив exp3-градиент у прогрессирующих —
    // точечный uniform только для жертв sacrificial-lock'а (vs полный obj_uniform_power,
    // который вредит maze/room). thr=0 → off (байт-в-байт). random_only → только RANDOM.
    uint32_t obj_stuck_flatten_thr;
    bool     obj_stuck_flatten_random_only;
    // neargoal_deprio (RANDOM-only): понизить robot_power агентов с HM-dist до цели <= dist
    // множителем factor (после сорта, только для consider()-objective). Тест: снижает ли вес
    // near-goal БЛОКЕРА сверх uniform throughput (vs пересакрифайс). dist=0 → off (байт-в-байт).
    uint32_t neargoal_deprio_dist;
    double   neargoal_deprio_factor;

    // SCORE_GATE (build_impl): не коммитить net-ухудшающий free-leaf accept
    // (cur_score < old_score). 0 off (default); 1 на всех картах; 2 только
    // WAREHOUSE. GAMEABLE anti-gaming-валидация (задирает one-step score, рушит
    // throughput). Env `LORR_EPIBTX_SCORE_GATE` (→1), `_SCORE_GATE_WAREHOUSE` (→2).
    uint32_t score_gate_mode;

    // CHAIN_DEAD_END (build_impl): propagation chain-block сигнала. 0 off
    // (default); 1 legacy; 2 strict (multi_conflict со всеми blockers в curr_chain
    // тоже считается chain-block). Env `LORR_EPIBTX_CHAIN_DEAD_END=0|1|2`.
    uint32_t chain_dead_end_mode;

    // CHAIN_DEPTH_LIMIT (build_impl): глобальный cap глубины push-chain.
    // std::numeric_limits<uint32_t>::max() (default) — без лимита.
    // Env `LORR_EPIBTX_CHAIN_DEPTH_LIMIT=<K>`.
    uint32_t chain_depth_limit;

    // STUCK_PUSH (build): если consec_wait[r] >= threshold (>0), root
    // inheritance=0 → stuck-агент может push'нуть ближних. 0 off (default).
    // Env `LORR_EPIBTX_STUCK_PUSH_THR=<N>`.
    uint32_t stuck_push_thr;

    // STUCK_TIEBREAK (recompute_order_and_power): агенты с consec_wait >= thr
    // поднимаются в order (tie-break, без изменения priority/power). enabled
    // default false; thr default 50. Env `LORR_EPIBTX_STUCK_TIEBREAK=0|1`,
    // `_STUCK_TIEBREAK_THR=<N>`.
    bool     stuck_tiebreak;
    uint32_t stuck_tiebreak_thr;

    // FORCE_ROTATE_PER_AGENT_THR (solve, Idea-8 deadlock force-rotate): порог
    // consec_wait, после которого планер впрыскивает один symmetry-break ROTATE
    // застрявшему агенту (compute_deadlock_force_rotate, lib-дефолт 100). Снижение
    // ломает entrenched corridor-deadlock'и раньше. 0 → lib-дефолт 100 (байт-в-байт).
    // tight_only → эффект только на MAZE/ROOM/TUNNEL (на rand/simple дефолт 100).
    uint32_t force_rotate_per_agent_thr;
    bool     force_rotate_tight_only;

    // HIGH_PRI_PREPASS (solve): перед main loop запустить build() для K агентов
    // с наибольшим priority value (дальше от цели, накопили stuck). 0 off
    // (default). Env `LORR_EPIBTX_HIGH_PRI_PREPASS_TOPK=<K>`.
    uint32_t prepass_topk;

    // Two-phase / N-phase build (solve): прогрессивная глубина push (Phase i →
    // chain depth i), потом main loop unlimited. 0 off (default). phase0_reverse
    // — Phase 0 обходит order в reverse (stuck дальние первыми). Env
    // `LORR_EPIBTX_NPHASE=<N>` (или `_TWO_PHASE=1` → N=1), `_TWO_PHASE_REVERSE=0|1`.
    uint32_t n_phases;
    bool     phase0_reverse;

    // ── Диагностика (только stderr-логи, поведение не меняют) ──────────────────
    // w_reasons: ловить агентов, финиширующих на WAIT при наличии non-W ops, и
    //   печатать причины (tick_from..tick_to, max логов на round). Env
    //   `LORR_EPIBTX_W_REASONS=0|1`, `_W_REASONS_TICK_FROM/_TICK_TO/_MAX`.
    bool     w_reasons_enabled;
    uint32_t w_reasons_tick_from;
    uint32_t w_reasons_tick_to;
    uint32_t w_reasons_max;
    // trace: полный trace каждого build/push в stderr (огромный лог). Env
    //   `LORR_EPIBTX_TRACE=0|1`, `_TRACE_TICK_FROM/_TICK_TO`.
    bool     trace_enabled;
    uint32_t trace_tick_from;
    uint32_t trace_tick_to;
    // diag_stats / opsel_stats: агрегатная диагностика build/op-select. Env
    //   `LORR_EPIBTX_DIAG_STATS=0|1`, `LORR_STRAPLE_OP_SELECT_STATS=0|1`.
    bool     diag_stats;
    bool     opsel_stats;
    // inherit_log: лог op-inheritance seed/kept. Env `LORR_EPIBTX_INHERIT_LOG=0|1`.
    bool     inherit_log;

    // === EPIBTX2 collision-allowance (читаются ТОЛЬКО планером EPIBTX2; база
    //     EPIBTX их игнорирует → флагман байт-в-байт). ===
    // collide_from_depth: на глубинах horizon-шага depth >= collide_from_depth
    // агент вправе занять ресурс (вершину; ребро — если collide_edges), уже
    // занятый другим, БЕЗ push — вместо этого в score копится телескопический
    // штраф collide_penalty за каждую пару-коллизию на слоте. На глубинах <
    // collide_from_depth — строгий запрет + рекурсивный push (как EPIBTX).
    //   значение  семантика
    //   0         все шаги разрешают коллизии (полностью пермиссивно);
    //   depth-1   только последний шаг (default через sentinel ниже);
    //   >= depth  ни одного шага → EPIBTX2 == EPIBTX.
    // Default = UINT32_MAX (sentinel) → EPIBTX2 трактует как depth-1.
    // Env `LORR_EPIBTX2_COLLIDE_FROM_DEPTH=<K>`.
    uint32_t collide_from_depth;
    // collide_penalty: штраф (в единицах ~одной HM-клетки backbone-прогресса;
    // внутри домножается на |operations|) за КАЖДУЮ пару агентов на одном
    // разрешённом слоте. 0 → коллизии полностью бесплатны. Default 1.0.
    // Env `LORR_EPIBTX2_COLLIDE_PENALTY=<x>`.
    double   collide_penalty;
    // collide_edges: разрешать ли коллизии направленных F-рёбер на разрешённых
    // глубинах (false → рёбра остаются строгими/push даже там, коллизят только
    // вершины). Default true. Env `LORR_EPIBTX2_COLLIDE_EDGES=0|1`.
    bool     collide_edges;
    // collide_emit_safe: EPIBTX2 эмитит в horizon ТОЛЬКО строгий бесколлизионный
    // префикс [0, collide_from_depth) — relaxation на depth>=collide_from_depth
    // помогает поиску (больше закоммиченных движений), но НЕ исполняется (иначе
    // staged хвост-коллизии reject'ятся симулятором → каскад WAIT, см. кампанию).
    // false → эмитим полный горизонт (хвост-коллизии исполняются). Default true.
    // Env `LORR_EPIBTX2_COLLIDE_EMIT_SAFE=0|1`.
    bool     collide_emit_safe;
    // collide_prefer_free: коллизия как ПОСЛЕДНЕЕ средство. build_impl сперва ищет
    // op, свободный И на разрешённых глубинах (или вытесняемый push'ем); коллизионный
    // op принимается, ТОЛЬКО если иначе агент остался бы WAIT (нет free/push). Так
    // штраф реально кусает: коллизятся лишь застрявшие агенты, остальные сохраняют
    // полную EPIBTX-координацию. false → жадный accept-first-fit (коллизит свободно,
    // даже когда есть бесколлизионная альтернатива). Default false.
    // Env `LORR_EPIBTX2_COLLIDE_PREFER_FREE=0|1`.
    bool     collide_prefer_free;
    // collide_vertices: разрешать ли коллизии ВЕРШИН на разрешённых глубинах.
    // false + collide_edges=true → edge-only relaxation (вершины строгие/push, рёбра
    // relaxed) — для тесного следования/конвоев без вершинного вреда. Default true.
    // Env `LORR_EPIBTX2_COLLIDE_VERTICES=0|1`.
    bool     collide_vertices;
    // collide_wait_strict: припаркованный агент (desires==0, op=WAIT) на разрешённой
    // глубине резервирует клетку СТРОГО (single-owner used_pos), а не в count → жёсткий
    // блок, в который другие не планируют (push/обход). Коллизятся лишь хвосты ДВИЖУЩИХСЯ
    // агентов → снимает over-commit к занятым клеткам (главный вред тесных карт).
    // Default false. Env `LORR_EPIBTX2_COLLIDE_WAIT_STRICT=0|1`.
    bool     collide_wait_strict;
    // collide_score_gate: принимать коллизию-fallback ТОЛЬКО если она net-полезна —
    // add_path поднимает cur_score (прогресс хода·robot_power перевешивает штраф
    // collide_penalty). Иначе агент НЕ налезает (останется WAIT). На плотных заторах
    // (tunnel) застрявшие почти не прогрессируют → коллизии давятся → ~как EPIBTX; на
    // открытых картах продуктивные коллизии (большой прогресс) проходят. Default true.
    // Env `LORR_EPIBTX2_COLLIDE_SCORE_GATE=0|1`.
    bool     collide_score_gate;
    // collide_stuck_thr: коллизионный ход (op с relaxed-блокерами) разрешён ТОЛЬКО
    // агентам, застрявшим в WAIT >= порога тиков (consec_wait_per_agent). 0 = off
    // (любой агент может коллизить — текущее поведение). >0 ограничивает коллизии
    // только реально задедлоченными агентами → давит thundering-herd в тесных картах
    // (maze/room/tunnel), где толпа НЕ-застрявших агентов ломится коллайдерами разом.
    // Не-застрявшие ведут себя как EPIBTX (берут free/push-through ходы). Default 0.
    // Env `LORR_EPIBTX2_COLLIDE_STUCK_THR=<N>`.
    uint32_t collide_stuck_thr;

};

struct PlannerConfig {
    PlannerType   type;
    // Mode определяет КОГДА запускается planner: DEFAULT (bridge раз в
    // comm_time), STEP (executor каждые action_cost тиков), TICK (executor
    // каждый тик). Тип алгоритма — `type` выше. См. enum PlannerMode в
    // solution/src/environment/info.hpp.
    PlannerMode   mode;
    EpibtConfig   epibt;
    PepibtxLns2Config pepibtx_lns2;
    EpibtxConfig  epibtx;
};

// --- Параметры greedy-шедулера (живёт внутри SchedulerConfig). ---
struct GreedyConfig {
    // Вес первого сегмента «робот → первый waypoint задачи» в эвристике
    // dist (см. solution/src/scheduler/greedy/greedy_scheduler.cpp::get_dist).
    // 1 = честная сумма makespan'а (как в default scheduler). >1
    // приоритизирует «кто ближе к задаче» за счёт «какой она длинной».
    // На fulfill/orz большой вес ухудшает score из-за погона всех агентов
    // к ближайшему waypoint'у. По экспериментам сабмитов: w=5 best на bos/
    // maze-B/orz/rand-A/room-B; w=2 best на fulfill-C/maze-A/room-A; w=1
    // best на fulfill-A/fulfill-B (см. solution/submission.md).
    // Env: `LORR_GREEDY_SOURCE_WEIGHT=<N>`. Корректные значения — целое >= 1.
    uint32_t source_weight;
};

// --- Параметры multi-task greedy-шедулера (живёт внутри SchedulerConfig). ---
//
// Расширение GREEDY: каждому свободному роботу строит очередь до
// queue_depth задач (вместо одной), оценивая стоимость как суммарный путь
// по очереди от позиции робота через все waypoint'ы. На выход (proposed_schedule)
// идёт только head (первая задача) — tail используется как lookahead для
// более качественного выбора head'а. См. solution/src/scheduler/greedy/multi_task_greedy_scheduler.cpp.
struct MultiGreedyConfig {
    // Максимум задач в очереди на одного робота. Корректные значения — целое >= 1.
    // queue_depth=1 эквивалентно классическому GREEDY (одна задача на робота).
    // queue_depth=2..3 — рекомендуемый диапазон: даёт lookahead-эффект без
    // взрыва времени планирования (sweep алгоритма O(rounds × N · M · log)).
    // Env: `LORR_MULTI_GREEDY_QUEUE_DEPTH=<N>`.
    uint32_t queue_depth;

    // Вес первого сегмента (как в GreedyConfig::source_weight): множитель
    // hm(robot → task.targets[0]) в составе incremental dist. Применяется
    // на каждом round'е (от current tail position).
    // Env: `LORR_MULTI_GREEDY_SOURCE_WEIGHT=<N>`.
    uint32_t source_weight;
};

// --- Параметры congestion-aware greedy-шедулера. ---
//
// --- Параметры hungarian-greedy hybrid scheduler'а. ---
//
// Hungarian + Greedy: на small N (< threshold) решает task assignment через
// Hungarian (Kuhn-Munkres O(N³), глобальный минимум), на больших N — fallback
// на жадный heap (как GREEDY). Идея F из solution/readme/improve_scheduler.md.
struct HungarianGreedyConfig {
    // Множитель источника в эвристике dist (как в GreedyConfig::source_weight).
    // Env: `LORR_HUNGARIAN_GREEDY_SOURCE_WEIGHT=<N>`. Значения >= 1.
    uint32_t source_weight;

    // Threshold N для переключения Hungarian → Greedy. На free_robots.size() < N
    // запускается Hungarian. На room (N=200) и maze (N=50) Hungarian реально
    // влезает в plan_budget; на rand (N=1500) и больше — fallback на greedy.
    // Env: `LORR_HUNGARIAN_GREEDY_THRESHOLD=<N>`. Default 300.
    uint32_t threshold;

    // Бонус за сохранение предыдущего назначения. В cost-матрице для пары
    // (r, t), где t == robots[r].task_id (предыдущий desire с прошлого тика),
    // cost уменьшается на stability_bonus. Hungarian оптимизирует sum(cost),
    // поэтому при положительном bonus он будет предпочитать сохранить старое
    // назначение, если разница с alternative < bonus.
    //
    // Зачем: maze-B (action_cost=5, plan_budget=500ms → ticks_per_call=5)
    // вызывает scheduler каждые 5 тиков simulation. Hungarian минимизирует
    // sum(dist), поэтому при пересчёте может перетасовать пары — robots,
    // едущие к task_a, переключаются на task_b. На медленном переплане
    // (maze-A, ticks_per_call=30) одно решение «работает» долго (3 действия
    // robot за scheduler-tick), потеря не страшна. На быстром переплане
    // (maze-B, ticks_per_call=5) переключение каждые 5 тиков → robots
    // вечно в дороге, не доходят до waypoint'ов → throughput падает.
    //
    // 0 = выкл. Рекомендуемый диапазон: ~ 1 × kUnreachablePenalty (1e6) /
    // (avg dist), либо просто по sweep'у. Env: `LORR_HUNGARIAN_GREEDY_STABILITY_BONUS=<N>`.
    uint32_t stability_bonus;
};

// --- Параметры top-K hungarian-greedy hybrid scheduler'а. ---
//
// На N < threshold решает sparse Hungarian: строит cost-матрицу N × M', где
// M' = |union top-K задач по всем роботам|. Cost для пар вне top-K — kDummyCost.
// На больших N — fallback на жадный heap. Идея: full Hungarian O(N²·M) не
// успевает на N≥1500; top-K сильно ужимает M' на «рассыпанных» задачах.
struct TopkHungarianGreedyConfig {
    uint32_t source_weight;  // sw в dist (kDefaults: 5)
    uint32_t threshold;      // N до которого работает top-K Hungarian (kDefaults: 2000)
    uint32_t k;              // top-K кандидатов на робота (kDefaults: 100)

    // Lookahead-пул: помимо свободных роботов, в матчинг добавляем top-K занятых
    // роботов, ближе всех к завершению текущей задачи, спозиционированных в точке
    // завершения (+ остаток пути как cost-офсет). Они могут «забрать» задачу у
    // свободных роботов; в фреймворк их назначение НЕ пишется (занятый держит
    // текущую задачу) — забранная задача остаётся free и достаётся claimer'у,
    // когда тот освободится. Смысл: свободных ~40/10000, а задач ~5000 —
    // расширяем горизонт назначения за счёт скоро-освобождающихся.
    // 0 = выкл (байт-идентично). Env: `LORR_TOPK_HUNGARIAN_LOOKAHEAD_K=<N>`.
    uint32_t lookahead_k;

    // Адаптивный K как процент от базы (вместо абсолютного lookahead_k). При
    // lookahead_pct>0 → eff_K = lookahead_pct% × base, перекрывая lookahead_k.
    // Так K сам масштабируется под размер карты (на мелких — мало, на fulfill —
    // много). Env: `LORR_TOPK_HUNGARIAN_LOOKAHEAD_PCT=<процент>` (0 = выкл).
    uint32_t lookahead_pct;

    // База для процента: 0 = число свободных задач, 1 = число свободных роботов.
    // Env: `LORR_TOPK_HUNGARIAN_LOOKAHEAD_BASE=<0|1>` (default 0).
    uint32_t lookahead_base;

    // Глубина очереди (multi-task). 1 = текущий joint-Hungarian lookahead (1
    // задача на выбранного агента через матчинг). >=2 = pre-claim режим: каждый
    // выбранный «скоро-освободится» агент жадно резервирует ЦЕПОЧКУ из D задач
    // (каждая следующая — ближайшая от точки завершения предыдущей), убирая их из
    // пула; свободные роботы матчатся по остатку. Резервирует пространственно-
    // связные маршруты. Env: `LORR_TOPK_HUNGARIAN_QUEUE_DEPTH=<D>` (default 1).
    uint32_t lookahead_queue_depth;

    // Вес ожидания (остаток пути lookahead-агента до завершения текущей задачи)
    // в его cost. 1 = текущее. >1 = сильнее штрафуем «ждущих» → они выигрывают
    // задачу только если реально близки к освобождению (защита мелких карт от
    // пере-откладывания). Env: `LORR_TOPK_HUNGARIAN_LOOKAHEAD_OFFSET_WEIGHT=<W>`.
    uint32_t lookahead_offset_weight;

    // Stability-бонус: при reassign=ON неоткрытые задачи переназначаемы, и
    // глобальный Hungarian флипает назначения окно-в-окно (нестабилен) → churn.
    // Бонус ВЫЧИТАЕТСЯ из cost(robot, его_ТЕКУЩАЯ_задача) → робот держит свою
    // задачу, пока другая не лучше более чем на bonus. Гасит flip-flop, оставляя
    // только выгодные переназначения. 0 = выкл (байт-идентично).
    // Env: `LORR_TOPK_HUNGARIAN_STABILITY_BONUS=<N>`.
    uint32_t stability_bonus;

    // ── Congestion-aware cost через scheduler-DHM (DynamicHeuristicMatrix) ──────
    // Отдельный congestion-Дейкстра-инстанс (get_scheduler_dynamic_hm()): цели =
    // ВСЕ waypoint-клетки кандидат-задач, дистанция считается по цепочке сегментов
    // (robot→wp0→wp1→…) с весами, поднятыми там, где исторически буксуют агенты
    // (movement_heatmap). Назначение не гонит задачи через забитые коридоры. Идёт
    // ТОЛЬКО на потоке-владельце (Request::congestion_owner). При недостроенной
    // строке/недостижимости — graceful HM-fallback. Гейт по карте *_RANDOM_ONLY
    // (на узких maze/room/tunnel обход невозможен → штраф навредит); iron hard-off.
    //   dhm_lambda: множитель congestion-штрафа И мастер-switch. 0.0 (default) →
    //     scheduler-DHM не трогается, cost байт-в-байт baseline.
    //   dhm_scale: разрешение штрафа. penalty=round(λ·norm·scale). 4.0 (default).
    //   dhm_recompute_every: пересчёт раз в N вызовов scheduler'а (амортизация;
    //     heatmap плавный → slightly-stale поле приемлемо). 1 (default).
    //   dhm_max_targets: потолок (re)build целей за пересчёт (round-robin по
    //     importance×staleness; 0 = без лимита).
    //   dhm_budget_ms: потолок времени одного recompute (мс). 40 (default).
    //   dhm_random_only: congestion ТОЛЬКО на MapType::RANDOM. true (default).
    // Env: `LORR_TOPK_HUNGARIAN_DHM_{LAMBDA,SCALE,RECOMPUTE_EVERY,MAX_TARGETS,
    //       BUDGET_MS,RANDOM_ONLY}`.
    double   dhm_lambda;
    double   dhm_scale;
    uint32_t dhm_recompute_every;
    uint32_t dhm_max_targets;
    uint32_t dhm_budget_ms;
    bool     dhm_random_only;

    // ── Bounded LNS-style refine-проход после основного назначения ─────────────
    // После того как TOPK закончил матчинг (Hungarian + greedy-fallback),
    // прогоняем ОГРАНИЧЕННЫЙ local-search: берём top-K-worst назначений (по dist)
    // и пробуем swap/replacement-ходы, строго понижающие SUM. Ловит LNS-выигрыш
    // (LNS бьёт TOPK на maze-B +12%), не заменяя флагман. Дешёвый — bound по
    // числу итераций, не по полному бюджету (полный бюджет без abort-on-fresh
    // рушит частоту BACKGROUND-воркера, см. BENCHMARK_BASELINES.md).
    //   refine_iters: число passes refine-прохода. 0 (default) → проход не
    //     вызывается, поведение байт-в-байт baseline.
    //   refine_k: сколько worst-назначений рассматривать за pass. 0 = все.
    // Env: `LORR_TOPK_HUNGARIAN_REFINE_{ITERS,K}`.
    uint32_t refine_iters;
    uint32_t refine_k;

    // Regret-порядок жадного heap-матчинга (solve_greedy_heap, путь на fulfill при
    // free_robots≥threshold). 0 (default) → nearest-first (ключ=дистанция,
    // байт-в-байт baseline). >0 → robots с высоким regret (gap до СЛЕДУЮЩЕЙ опции)
    // назначаются ПЕРВЫМИ — у кого одна хорошая задача, тот не отдаёт её роботу с
    // множеством равнозначных (RMCA-style, фикс жадной миопии). regret O(1) (dp[r]
    // уже отсортирован). Env: `LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER`.
    uint32_t greedy_regret_order;
};

// SSP scheduler config (min-cost-flow successive shortest path).
struct SspGreedyConfig {
    uint32_t source_weight;
    uint32_t threshold;
    uint32_t k;
};

// LNS (Large Neighborhood Search) scheduler config.
//
// Persistent state между вызовами + warm start + smart top-K worst-pair LNS.
struct LnsConfig {
    uint32_t source_weight;
    uint32_t max_iters;                   // потолок passes (default 100000)
    uint32_t swap_fraction;               // K worst-pairs per pass (default 20)
    uint32_t initial_solver;              // 0=GREEDY heap, 1=HUNGARIAN initial
    uint32_t initial_hungarian_threshold; // N до которого Hungarian initial (default 300)
    uint32_t objective_kind;              // 0=SUM, 1=SUM_SQ, 2=P95_SUM
    uint32_t destroy_max_iters;           // 0 = выкл (default), >0 — destroy+repair iters
    bool     full_budget;                 // true → destroy/repair крутится до дедлайна (без раннего выхода на локальном оптимуме)
};

// LNS2 — расширение LNS с Mode (SINGLE/MULTI) и расширенным objective.
// См. solution/src/scheduler/lns/lns2_scheduler.hpp.
struct Lns2Config {
    uint32_t source_weight;
    uint32_t max_iters;                   // потолок passes
    uint32_t swap_fraction;               // K worst per pass (для MULTI это K worst edges)
    uint32_t initial_solver;              // 0=GREEDY heap, 1=HUNGARIAN (только SINGLE)
    uint32_t initial_hungarian_threshold; // N до которого Hungarian initial
    uint32_t objective_kind;              // см. Lns2Objective enum (0..5; 5=SOFT_MAKESPAN)
    uint32_t mode;                        // 0=SINGLE, 1=MULTI
    uint32_t destroy_max_iters;           // 0 = выкл
};

struct SchedulerConfig {
    SchedulerType            type;

    // Где исполняется шедулер. DEFAULT — синхронно в planner-потоке (делит бюджет).
    // BACKGROUND — отдельный фоновый поток считает на снапшоте env без жёсткого TL;
    // верх. уровень публикует снапшот и забирает последнее готовое расписание.
    // Env: `LORR_SCHEDULER_MODE=<DEFAULT|BACKGROUND>`.
    SchedulerMode            mode;

    // TL одной итерации фонового шедулера (мс). Не делится с планнером; даём
    // столько, сколько нужно алгоритму (на rebuild_dp/Hungarian/reassign). 0 =
    // фактически без лимита. Env: `LORR_SCHEDULER_BACKGROUND_TL_MS=<N>`.
    int                      background_time_limit_ms;

    GreedyConfig             greedy;
    MultiGreedyConfig        multi_greedy;
    HungarianGreedyConfig    hungarian_greedy;
    TopkHungarianGreedyConfig topk_hungarian_greedy;
    SspGreedyConfig          ssp_greedy;
    LnsConfig                lns;
    Lns2Config               lns2;

    // Переназначение задач (reassign). true → prepare_robots_and_task_pool уважает
    // политику build_straple_task_pool: задачу можно отдать другому роботу, пока её
    // владелец НЕ прошёл первый waypoint (idx_next_loc==0) И стоит далеко
    // (Manhattan>2). false → каждая owned-задача жёстко пинится за владельцем
    // (историческое поведение, reassign выключен). Env: `LORR_SCHEDULER_REASSIGN`.
    bool enable_reassign;

    // BACKGROUND about-to-open guard (только при reassign=ON). Фоновое расписание
    // стейл; между его применением и validate владелец может «открыть» задачу,
    // которую воркер переназначил → "task opened by other" error. Apply пинит за
    // владельцем НЕоткрытую задачу, если он уже в пределах Manhattan ≤ guard от её
    // первого waypoint'а (по ЖИВЫМ позициям). Душит lag-errors, НЕ трогая дальние
    // (выгодные) переназначения. 0 = выкл. Env: `LORR_SCHEDULER_BG_REASSIGN_GUARD`.
    uint32_t bg_reassign_guard;

    // Тот же about-to-open guard, но ТОЛЬКО для RANDOM-карт (map-split по
    // sanctioned *_RANDOM_ONLY паттерну). >0 И map_type==RANDOM → переопределяет
    // bg_reassign_guard этим (меньшим) значением: на rand-картах reassign
    // агрессивнее (guard=3 → maze-A/B+room-A/B+rand-A/B/C/D Σrand4 +~1.9%, монотонный пик, см. iter6/7), а на
    // warehouse/iron сохраняется консервативный global guard (низкий guard на
    // 10k-агентной fulfill-A даёт −1% + 9× "task opened" sched-errors, iter8). 0 =
    // выкл (global guard везде, байт-в-байт). Env: `LORR_SCHEDULER_BG_REASSIGN_GUARD_RANDOM`.
    uint32_t bg_reassign_guard_random;

    // Cap на число переназначаемых агентов за окно (при reassign=ON). На очень
    // больших картах (fulfill-A, 10k агентов) reassign делает ~весь флот
    // «свободным» → rebuild_dp воркера упирается в бюджет (~1с) КАЖДЫЙ вызов →
    // воркер успевает посчитать расписание лишь раз в ~37 тиков → стейл/мусорный
    // график → коллапс throughput (−80%). Cap оставляет reassignable только N
    // агентов с НАИБОЛЬШИМ Manhattan до waypoint'а (хуже всего назначенных, кому
    // переназначение выгоднее), остальных пинит → rebuild_dp укладывается, воркер
    // успевает. 0 = без cap. Env: `LORR_SCHEDULER_REASSIGN_CAP`.
    uint32_t reassign_cap;

    // STEP-режим: «растягивать» фоновый шедулер как планер. planner.mode==STEP →
    // бюджет воркера = period·action_time (вместо background_time_limit_ms), и
    // executor на boundary ждёт scheduler-worker (не только планер) до общего
    // дедлайна, чтобы быстрый планер не обрывал окно шедулера. false = текущее
    // поведение. Env: `LORR_SCHEDULER_STEP_STRETCH`.
    bool step_stretch;

    // Persist dp между вызовами шедулера: worker переиспользует инстанс → dp[r]
    // переживает итерации, а rebuild_dp обновляет строки ПОСТЕПЕННО oldest-first под
    // суб-бюджетом persist_dp_rebuild_budget_ms; до кого не дошли — остаются stale
    // (как DHM, см. scheduler/dp_reuse.hpp). Ускоряет worker-итерацию → выше частота
    // обновления расписания. Занятые задачи в stale-строке отсеет lazy-skip, новые —
    // глобальный fallback. false = текущее поведение (свежий инстанс, полный rebuild).
    // persist активен, если persist_dp ИЛИ persist_dp_rebuild_budget_ms>0.
    // Env: `LORR_SCHEDULER_PERSIST_DP`.
    bool persist_dp;

    // Суб-бюджет фазы rebuild_dp (мс) при активном persist: rebuild обновляет строки
    // oldest-first не дольше этого, остаток бюджета — solve; необновлённые строки
    // остаются stale. 0 = без кэпа (полный rebuild). >0 АВТОМАТИЧЕСКИ включает persist.
    // Главный тюнинг-рычаг частоты обновления на крупных картах (fulfill/iron).
    // Env: `LORR_SCHEDULER_PERSIST_DP_REBUILD_BUDGET_MS`.
    uint32_t persist_dp_rebuild_budget_ms;
};

struct GuidanceConfig {
    GraphGuidanceType type;
};

// --- Параметры PRIORITY_TPG executor'а (idea B5 в executor/improve.md). ---
//
// Каждый next_command(tick) PRIORITY_TPG пере-собирает таблицу резерваций с
// нуля. Агенты сортируются по приоритету: те, кто ближе к цели и с длинным
// staged-планом, идут раньше. Anti-starvation: agenты, долго стоявшие в STOP
// получают age-bonus.
//
// priority(i) = -dist_weight  * HM(curr_loc(i), goal(i))
//             - staged_weight * staged_actions[i].size()
//             + age_weight    * blocked_count[i]
//             - delay_weight  * (in_delay ? 1 : 0)
//
// Веса задаются ниже. Все 0 → fallback к id-order (наивный baseline).
struct PriorityTpgConfig {
    // Вес дистанции до цели (HM-distance). Default 100. 0 → не учитываем
    // расстояние (агенты обрабатываются в id-order).
    int32_t dist_weight;
    // Вес длины staged-плана. Default 1. Идея: агент с длинным staged-планом
    // «знает куда идёт» и должен быть приоритетнее, чем тот у кого пусто.
    int32_t staged_weight;
    // Anti-starvation age-bonus. Default 10. Стоящему STOP'нутому агенту
    // прибавляется `blocked_count[i] * age_weight` к приоритету.
    int32_t age_weight;
    // Penalty за `state.delay.inDelay`. Default 50. Агент в delay сейчас
    // физически не может двигаться — понижаем его приоритет, чтобы он не
    // занимал слот на reservation.
    int32_t delay_weight;
    // Включить swap-edge detection (запрет head-on). Default false.
    // 3-run sweep на 16 картах (MSEPIBTX(3)+GG, P-track bench): swap=0 даёт
    // total 35209 (+24.85% к DEFAULT) vs swap=1 — 34372 (+21.9%). Wins
    // swap=0 на rand-A (+6%), rand-C (+7.4%); регрессия только maze-B (-9%
    // против swap=1, всё ещё 94.89% от DEFAULT). MSEPIBTX уже строит plan
    // без head-on'ов, наш swap_check лишний — STOP'ит агентов которые могли
    // бы пройти. На delay-heavy сценариях может оказаться полезным —
    // включить через env LORR_PRIORITY_TPG_SWAP_CHECK=1.
    bool enable_swap_check;
    // Максимальное число fixpoint iterations внутри одного next_command/
    // subtick'а. 1 = single-pass (как PIBT). >1 = multi-pass (после accept'ов
    // STOP'нутые retry). Default 2 — компромисс: на rand maps multi-pass
    // распутывает локальные блокировки (+10% к single-pass), на maze
    // слишком много iterations создаёт цепочки конфликтов (regression).
    int32_t max_passes;
    // Использовать HeuristicMatrix вместо Manhattan для priority dist.
    // HM учитывает obstacles → точнее на maze/room.
    //
    // КОГДА HM СТРОИТСЯ: вызовом straple::init_from_shared_env →
    // bridge::ensure_backend → init_hm(get_graph()). Точки входа:
    //  • P/Combined: src/MAPFPlanner.cpp::initialize.
    //  • S-track: src/TaskScheduler.cpp::initialize (planner=DEFAULT, наш scheduler).
    //  • E-track: priority_tpg_executor::initialize_policy (см.
    //    executor_priority_tpg_policy.cpp) — наш bootstrap, потому что на
    //    E-track stock MAPFPlanner.cpp/TaskScheduler.cpp не зовут наш bridge.
    //
    // ИНВАРИАНТ: к моменту первого вызова compute_priorities / get_hm() HM
    // гарантированно построен (через одну из точек входа выше).
    bool use_hm_distance;
    // Chain-following bonus: если агент i хочет FW и cell next_loc(i)
    // занят агентом j с той же ориентацией и FW в staged — добавить
    // chain_bonus к priority(i). Идея: формировать cooperative chains
    // («паровозики») — i обработается сразу после j, как только j
    // освободит cell. На densely-packed maps (rand) может улучшить
    // throughput. Default 0 (выкл) — не подтверждено sweep'ом.
    int32_t chain_bonus;
    // Random tie-break: при равных priority вместо id-order использовать
    // hash(agent_id, system_timestep) для перемешивания. Идея: разорвать
    // симметрию там, где много агентов с одинаковым приоритетом
    // (densely-packed open maps). Default false.
    bool random_tie_break;
};

struct ExecutorConfig {
    ExecutorType type;
    PriorityTpgConfig priority_tpg;

    // EXEC_DIAG submission diagnostic ASSERTs (exit codes 70-79) в
    // executor_dispatch.cpp::exec_diag_checkpoint. По умолчанию OFF — они
    // фолятся даже на корректных прогонах с высоким delay_pct или плотных
    // картах (room-A, simple-7/8 с pDelay шумом), что мешает измерениям.
    // Включай через LORR_EXEC_DIAG_ASSERTS=1 для submission-проверок,
    // когда хочется получить exit code сигнал на сервере.
    bool enable_diag_asserts;
};

// --- Параметры HeuristicMatrix (init_hm в environment/heuristic_matrix.cpp). ---
struct HeuristicMatrixConfig {
    // Порог (в GiB) для автоматического выбора Lazy-реализации HM. Если
    // оценка размера Full-матрицы > порога — переключаемся на Lazy (строки
    // строятся только для активных целей). Env: `LORR_HM_THRESHOLD_GIB=<N>`.
    uint32_t threshold_gib;

    // Верхняя граница числа свободных клеток (F), при которой ещё имеет
    // смысл использовать Lazy HM. Для F > этого порога одна HM-строка
    // занимает слишком много памяти (на iron_harvest F=2.2M → строка
    // ≈ 17.7 MiB u16, 10000 задач → сотни GiB). Переключаемся на ALT/Manhattan.
    // Env: `LORR_HM_MANHATTAN_FALLBACK_CELLS=<N>`.
    uint32_t manhattan_fallback_cells;

    // Количество landmark'ов в `Kind::ALT` (A* with Landmarks). Больше
    // landmark'ов = tighter lower bound, но больше памяти и preprocess time:
    //   K=10  → 10 × 4F × 2B = 178 MiB на iron, 10 BFS-runs ≈ 5s preprocess
    //   K=20  → 355 MiB,           20 BFS ≈ 10s
    //   K=50  → 887 MiB,           50 BFS ≈ 25s (близко к preprocessTimeLimit=30s)
    //
    // Используется только когда `init_hm()` выбирает `Kind::ALT` для карты
    // (сейчас IRON_HARVEST). Env: `LORR_HM_ALT_LANDMARKS=<K>`.
    uint32_t alt_landmarks;

    // BlockPDB: строить блок-матрицу не по walls-only grid-BFS (только ходы),
    // а по rotation-aware графу (forward=1 + поворот=1 + GG-веса) — тогда
    // block_dist_[A][B] ловит и ходы, и повороты, вынужденные стенами. get()
    // докидывает поправку на стартовую ориентацию агента. Резко повышает
    // точность эвристики на iron (повороты — главный систематический разрыв
    // BlockPDB vs точный HM). Память та же (num_blocks² × u16). Default false →
    // прежний grid-BFS BlockPDB. Env: `LORR_HM_BLOCKPDB_ROTATION_AWARE=1`.
    bool blockpdb_rotation_aware;

    // Размер блока ТОЛЬКО для rotation-aware режима (grid берёт configured_block_size()
    // = LORR_HM_BLOCK_SIZE, default 6). Rep-to-rep точна и на крупных блоках → можно
    // больше grid (которому нужен мелкий против min-коллапса): меньше блоков =
    // быстрее build (num_blocks×O(F)) и КРАТНО меньше памяти (num_blocks²·2B). На iron
    // bs12 = 1.15 ГБ vs grid bs6 = 18 ГБ (×16). Env: `LORR_HM_BLOCKPDB_ROTATION_BLOCK_SIZE`.
    uint32_t blockpdb_rotation_block_size;

    // ClusterPDB: разбивать свободные клетки не на ГЕОМЕТРИЧЕСКУЮ сетку блоков,
    // а на КЛАСТЕРЫ — BFS-выращенные компактные регионы достижимых соседних клеток
    // (≤ cluster_size каждый). Кластеры уважают стены (клетки близки по ПУТИ, не
    // геометрически) → min-over-pairs между кластерами осмысленнее, меньше
    // wall-collapse, чем у блоков, прорезающих стену. Структура та же (треугольная
    // матрица расстояний), но cell→cluster через lookup. DEFAULT TRUE (iron-only бэкенд):
    // свип 2026-06-13 показал cluster10=18571 (+4.2% над block bs4 17822) при меньшей
    // памяти. false → геом. блоки (bs4 fallback). Env: `LORR_HM_CLUSTER_PDB=0/1`.
    bool cluster_pdb;
    // Целевой размер кластера (клеток) для ClusterPDB. Меньше → больше кластеров,
    // тоньше эвристика, но матрица растёт как (F/size)². Default 10 (safe sweet spot:
    // ~51GB матрица, ~81GB пик; cluster8=19160 выше но 115GB — нешипабельно).
    // Env: `LORR_HM_CLUSTER_SIZE`.
    uint32_t cluster_size;
    // ClusterPDB: выращивать кластеры КОМПАКТНО — claim'ить клетку фронтира,
    // ближайшую к текущему центроиду кластера (min-heap по dist² до центроида),
    // вместо FIFO BFS. Минимизирует ДИАМЕТР кластера при том же размере →
    // недооценка block_dist ограничена diam(A)+diam(B) → тоньше градиент,
    // меньше ничьих (тот же рычаг finer-MOVES, что дал bs6→bs4 +36%, но при
    // том же N — бесплатно по памяти/hotpath). Default false → FIFO grow.
    // Env: `LORR_HM_CLUSTER_COMPACT_GROW=1`.
    bool cluster_compact_grow;
};

// --- Per-test enable/disable. ---
//
// 11 фиксированных серверных тестов из solution/readme/problem/test_system.md.
// Каждое поле — на/выкл нашей кастомной логики (planner / scheduler / executor /
// guidance / micro_planner) для конкретного теста. Если тест
// отключён, bridge форсит DEFAULT-стек starter-kit'а на всё время прогона
// этой карты — наш код не запускается, никаких крэшей и регрессий.
//
// Зачем нужно:
//   - **iron**: PMSEPIBTX_LNS на iron уходит в `tasks=0` (#12 submission).
//     Удобно отключать только iron, пока не починим.
//   - **fulfill-A**: на щедром budget=5000ms наш код регулярно хуже DEFAULT.
//     Пока не выкатим warehouse-guidance v4 — лучше отдавать DEFAULT.
//   - Проверка гипотезы «наш код помогает только на N карт из 11» — отключи
//     тесты по очереди и сравнивай total.
//
// Все поля по умолчанию `true` (наш код гоняется на всех тестах) — поведение
// не меняется до явного отключения.
//
// `apply_to_undefined` управляет ТОЛЬКО pre-init состоянием, когда test_type
// ещё не определён (env=nullptr / num_of_agents не выставлен на раннем тике):
// при `true` (default) — наш код, при `false` — DEFAULT. ⚠ Известная карта с
// непредвиденным (agents, action_cost) больше НЕ становится UNDEFINED — она
// делает FAILED_ASSERT в infer_test_type (запрос пользователя). Это значит, что
// смок-тесты на нестандартных example_problems (maze-example_*, room-example_*
// и т.п.) теперь падают ассертом, а не уходят в DEFAULT-fallback.
//
// Env-переопределения (для локальных экспериментов):
//   LORR_TEST_FULFILL_A=0|1  ... LORR_TEST_BOS=0|1
//   LORR_TEST_UNDEFINED=0|1  (apply_to_undefined)
//
// Реализация per-test fallback'а — в [`solution/src/utils/config.cpp::is_test_enabled`]
// и точках входа в bridge'е (`use_straple_planner` / `use_straple_scheduler`).
struct TestsConfig {
    bool fulfill_a;
    bool fulfill_b;
    bool fulfill_c;
    bool room_a;
    bool room_b;
    bool room;
    bool rand;
    bool maze_a;
    bool maze_b;
    bool maze;
    bool simple;
    bool tunnel;
    bool iron;
    bool orz;
    bool bos;
    bool apply_to_undefined;
};

// --- Per-test config override (декларативный реестр TestType → правки конфига).
//
// Идея: для каждого теста переопределить нужные поля конфига до его оптимума,
// не разводя if'ы по коду. Поля с sentinel'ом ::NUM = «не трогать» (применяется
// дефолт kDefaults / явный LORR_* env). Применяется bridge'ом ОДИН раз после
// инференса test_type, ДО первого планинга, с уважением к явным LORR_* env
// (env сильнее таблицы). Целиком отключается LORR_TEST_OVERRIDES=0 →
// байт-в-байт flagship (см. shared_env_bridge.cpp::apply_test_config_overrides).
struct TestConfigOverride {
    PlannerMode planner_mode = PlannerMode::NUM;
    // true → занулить EPIBTX congestion-штрафы (dijkstra/stuck/anticipatory
    // lambdas) для этого теста. Делает «DHM off» явной per-test политикой,
    // не зависящей от глобальных *_random_only-гейтов (если их флипнут на
    // false, orz иначе получит DHM назад). Применяется с env-precedence в
    // apply_test_config_overrides (явный LORR_EPIBTX_*_LAMBDA сильнее).
    bool disable_congestion = false;
    // != NUM → переопределить planner.type для этого теста (per-map planner-type).
    // На eval каждая карта = ОТДЕЛЬНЫЙ процесс: тип ставится один раз по test_type
    // ДО первого solve, STEP-воркер (async_step_planner.cpp читает
    // get_config().planner.type свежо и пересоздаёт инстанс при смене типа), так
    // что mid-run переключения нет. Применяется если LORR_PLANNER не задан явно.
    // Назначение: orz/bos/fulfill-C/iron хотят plain EPIBTX (не LNS-флагман).
    PlannerType planner_type = PlannerType::NUM;
};

// Таблица override'ов. [tunnel · simple · rand · maze-A/B/generic · room-A/B/generic]
// → SYNC_STEP: на этих небольших картах async-STEP планирует по
// predicted-состоянию следующего boundary, прогноз промахивается из-за
// симуляторных delays, и синхронный solve на ФАКТИЧЕСКОМ состоянии заметно
// выигрывает по throughput (A/B 2026-06-27: simple +27%, tunnel +10%, maze +7%,
// room +2%, rand +3% на d3; см. solution/readme/planners/depth_mode_matrix_2026-06-27.md).
// ⚠ rand·SYNC валиден ТОЛЬКО на d3 (на d4 коллапсит −53%, см. case RAND).
// orz/bos/fulfill-C → planner_type=EPIBTX (plain, НЕ LNS-флагман: на них plain EPIBTX
// > LNS, см. submission.md). orz вдобавок SYNC + DHM off. fulfill-A/B/iron остаются на
// LNS-флагмане. planner_mode применяется только если planner сейчас в STEP
// (flagship-дефолт) и LORR_PLANNER_MODE не задан; disable_congestion — если
// LORR_EPIBTX_*_LAMBDA не задан; planner_type — если LORR_PLANNER не задан.
constexpr TestConfigOverride test_config_override(TestType test) {
    switch (test) {
        case TestType::TUNNEL:
        case TestType::SIMPLE:
        case TestType::RAND:
        case TestType::MAZE_A:
        case TestType::MAZE_B:
        case TestType::MAZE:
        case TestType::ROOM_A:
        case TestType::ROOM_B:
        case TestType::ROOM:
            // ⚠ rand тоже флипается, НО ТОЛЬКО на d3 (текущий флагман): чистый A/B
            // p16×t4 2026-06-27 (без oversubscribe) → rand·SYNC +3.3% (LNS) / +2.1%
            // (EPIBTX), все 4 rand-сценария SYNC/нейтрал. На d4 rand·SYNC КОЛЛАПСИТ
            // (−53%) — если глубину вернут на 4, убрать RAND из этой группы обратно.
            return TestConfigOverride{.planner_mode = PlannerMode::SYNC_STEP};
        case TestType::ORZ:
            // orz→SYNC + DHM off (2026-06-28, infinity-кампания iter6): коридорная
            // GAME под delays — async-STEP промахивается прогнозом, sync на
            // ФАКТИЧЕСКОМ состоянии +8% (Exp A +8% / Exp G +8.1%, два within-run
            // подтверждения; eval-рекорд #25 EPIBTX+SYNC=12015 = all-time LH).
            // disable_congestion: DHM-штрафы (dijkstra/stuck/anticipatory) на orz
            // рушат throughput −61% (любой λ>0; heatmap-диагностика — congestion
            // уводит scheduler ОТ нужных коридоров); глушим ЯВНО, не полагаясь на
            // *_random_only-гейты. planner_type=EPIBTX: orz хочет plain EPIBTX, не
            // LNS (#25 EPIBTX+SYNC=12015 vs LNS+SYNC ~7900). Гейт по TestType::ORZ,
            // не GAME. Откат: убрать поля или вернуть ORZ в LNS-группу.
            return TestConfigOverride{.planner_mode = PlannerMode::SYNC_STEP,
                                      .disable_congestion = true,
                                      .planner_type = PlannerType::EPIBTX};
        case TestType::BOS:
        case TestType::FULFILL_C:
            // per-map planner-type override (2026-06-29): эти карты хотят plain
            // EPIBTX, НЕ LNS-флагман (submission.md: bos #43=9595 ★, fulfill-C
            // #47=13047 — plain EPIBTX > LNS на них). mode остаётся flagship STEP.
            // ⚠ fulfill-A/B НЕ здесь — warehouse-dense, там LNS лучше (fulfill-B
            // #48=72729 🏆LH vs plain 58877). iron ТОЖЕ НЕ здесь — остаётся на
            // LNS-флагмане (запрос юзера 2026-06-29: gain был мал +0.05, iron
            // fragile по RAM/budget). Применяется если LORR_PLANNER не задан явно.
            return TestConfigOverride{.planner_type = PlannerType::EPIBTX};
        case TestType::FULFILL_A:
        case TestType::FULFILL_B:
        case TestType::IRON:
        case TestType::UNDEFINED:
        case TestType::NUM:
            return TestConfigOverride{};
    }
    return TestConfigOverride{};
}

struct Config {
    PlannerConfig         planner;
    SchedulerConfig       scheduler;
    GuidanceConfig        guidance;
    ExecutorConfig        executor;
    HeuristicMatrixConfig heuristic_matrix;
    TestsConfig           tests;

    uint32_t threads;
};



// Compile-time defaults — то, что пойдёт на evaluation-сервер. На локале
// каждое поле может быть переопределено одноимённым LORR_* env (см.
// build_from_env() в utils/config.cpp). Меняй ЗДЕСЬ — это единственная
// точка правды для значений, с которыми бинарник уезжает на eval.
inline constexpr Config kDefaults = {
        .planner = {
                // Combined-track submission 2026-05-14: EPIBTX(3) в режиме STEP.
                // EPIBTX вызывается из executor каждые action_cost тиков (на
                // каждом step boundary). Bridge::plan_paths_impl возвращает
                // пустой план; staged_actions пишутся через side-channel в
                // Simulator::staged_actions из next_command_step_planner.
                // После backend universal head_conflict_guard (см.
                // solution/src/utils/head_conflict_guard.hpp) блокирует
                // head-on F (counter=0 free F к занятой mid-F клетке).
                //
                // Submission 2026-05-18: PEPIBTX_LNS2(3) в режиме SYNC_STEP.
                // PEPIBTX_LNS2 = EPIBTX::solve() (master baseline) + LNS loop
                // на main потоке до end_time. Multi-threaded portfolio убрана
                // (см. solution/PEPIBTX_LNS2_SHARED_MAIN_DESIGN.md);
                // PEPIBTX_LNS2 сейчас — тонкий wrapper над EPIBTX_LNS.
                //
                // 16-сценарный бенч (2026-05-18, --steps 10000, parallel=10
                // threads=4): simple-1..8 total 1152, maze-A/B+room-A/B+rand-A/B/C/D (maze/room/rand
                // A..D) total 36821. Plain EPIBTX: simple 891, maze-A/B+room-A/B+rand-A/B/C/D 33481 —
                // LNS даёт +29%/+10%.
                //
                // 2026-05-29: ПЕРЕКЛЮЧЕНО на plain EPIBTX(3) — вшитый WAIT_RETRY
                // (stuck-resolution дефолтом) + хороший warehouse GG v9. Plain
                // надёжнее (LNS_MT крашился на iron) и предсказуемее; предпосчёт
                // (smart_dist_dp/HM) многопоточный (config.threads). ⚠ Может
                // просесть на simple/maze-A/B+room-A/B+rand-A/B/C/D vs LNS_MT (+29%/+10% выше — но это ДО
                // WAIT_RETRY); валидировать test-system перед сабмитом.
                // ⬇ 2026-06-10 S-TRACK (scheduler) submission: planner=DEFAULT
                // (stock DefaultPlanner). На S-track сервер перезаписывает
                // MAPFPlanner/Executor/Entry на stock → наш planner и executor
                // отключаются, на eval живёт ТОЛЬКО наш scheduler. Combined-флагман
                // был EPIBTX/STEP (история выше). Откат в combined: type=EPIBTX,
                // mode=STEP, guidance=ENABLE, executor=PRIORITY_TPG (4 поля ниже).
                // ⬆ 2026-06-11 COMBINED-track submission (DynamicHeuristicMatrix):
                // возвращено в EPIBTX/STEP + GG ENABLE + PRIORITY_TPG (4 поля), +
                // dijkstra-REPLACE на всех картах кроме iron (см. .epibtx ниже).
                // ⬆ 2026-06-12 COMBINED-track: planner EPIBTX_LNS + dijkstra
                // (#36-флагман) + **op-inheritance ВКЛ** (op_inherit=true ниже) —
                // LNS destroy/repair + warm-start наследование плана прошлого
                // boundary (epibtx_lns.cpp::solve снимает bias перед LNS-циклом —
                // recompute_objective_unbiased). Тестируем наследование поверх
                // LNS+dijkstra. Откат на non-LNS: =EPIBTX.
                // ⬆ 2026-06-13 submit: EPIBTX_LNS → PEPIBTX_LNS2 (shared-main
                // MT LNS, threads=8 ниже). solve_mt снимает inherit-bias как
                // single-thread путь (recompute_objective_unbiased).
                // ⬇ 2026-06-14: PEPIBTX_LNS2 → EPIBTX (plain single-thread).
                // ⬆ 2026-06-14: EPIBTX → EPIBTX_LNS (single-thread LNS destroy/repair
                //   + op_inherit warm-start, op_inherit=true ниже) — тест в тест-системе.
                // ⬆ 2026-06-16: EPIBTX_LNS → PEPIBTX_LNS (best-of-N portfolio,
                //   config.threads инстансов в STEP async worker; iron-smoke no-OOM
                //   @53GB/125GB) — submit в тест-систему.
                // 2026-06-17: PEPIBTX_LNS → EPIBTX → EPIBTX_LNS — портфель (30
                //   инстансов) под подозрением в iron exit-139 (память/конкурентность);
                //   EPIBTX_LNS = одиночный LNS-solver (как #41-флагман), без портфеля.
                // 2026-06-19: EPIBTX_LNS → PEPIBTX_LNS — возврат к best-of-N портфелю
                //   (config.threads инстансов в STEP async worker).
                // 2026-06-24: PEPIBTX_LNS → EPIBTX — plain single-thread флагман
                //   (запрос пользователя; mode STEP ниже). Откат на портфель: =PEPIBTX_LNS.
                // 2026-06-25: EPIBTX → EPIBTX_LNS — тест в eval-системе (запрос пользователя).
                //   EPIBTX_LNS на дефолтном budget даёт +15-16% над plain EPIBTX на fulfill
                //   (A 22853 vs 19732, B 34908 vs 30185) и +19% на малых. ⚠ LNS budget-bound
                //   (выжигает весь plan-budget каждый call) → на крупнейших eval-картах под
                //   жёстким лимитом времени может не успевать (причина, по которой 2026-06-24
                //   откатывали на plain). Откат: =EPIBTX (plain) либо =PEPIBTX_LNS (портфель).
                // 2026-06-28: EPIBTX → EPIBTX_LNS (запрос пользователя). ⚠ orz-побочка:
                //   на LNS mode SYNC даёт −3% (within-run A/B 10k: STEP 5642 > SYNC 5472),
                //   тогда как на plain EPIBTX SYNC давал +8% → orz→SYNC override в
                //   test_config_override стал контрпродуктивен на LNS (см. case ORZ).
                //   Откат: =EPIBTX (plain).
                .type  = PlannerType::DEFAULT, // ★E-track submit (etrack-1): на E-track сервер форсит stock MAPFPlanner — planner.type игнорируется; DEFAULT для ясности фрейма. Combined-флагман = EPIBTX_LNS.
                // 2026-06-01: пробуем PlannerMode::STEP (async worker) вместо
                // SYNC_STEP. Mode-matrix (delay enable, 10k, см.
                // solution/readme/planners/planner_modes.md): для EPIBTX
                // STEP≈SYNC_STEP на maze-A/B+room-A/B+rand-A/B/C/D (34854 vs 34315) и fulfill
                // (A 15267/15454, B 20883/21546). STEP чуть лучше на maze-A/B+room-A/B+rand-A/B/C/D.
                // STEP — bridge::plan_paths_impl возвращает empty plan; solver
                // зовётся из executor на step-boundary в async worker'е, horizon
                // пишется в staged_actions через side-channel; между boundaries
                // Simulator консумит staged. (SYNC_STEP — то же, но solver
                // синхронно в main thread; см. next_sync_step_clustering.md.)
                // S-track: mode=DEFAULT ОБЯЗАТЕЛЕН при planner=DEFAULT. STEP/TICK
                // гоняют run_micro_solver, который поддерживает только EPIBT-семейство
                // → для DEFAULT возвращает пустой horizon (все агенты W, коллапс).
                // COMBINED-track (2026-06-11): STEP (EPIBTX async worker + dijkstra recompute).
                // ⬆ 2026-06-27: per-test config override (test_config_override в
                // utils/config.hpp, применяется apply_test_config_overrides в
                // shared_env_bridge.cpp). Малые карты tunnel/simple/maze/room
                // флипаются STEP → SYNC_STEP: async predict-mismatch (delays)
                // съедает throughput, sync на ФАКТИЧЕСКОМ состоянии выигрывает
                // (A/B 2026-06-27 EPIBTX(4): simple +27% / tunnel +10% / maze +7% /
                // room +2%). rand НЕ флипаем — на d4 SYNC регрессирует −10.6%.
                // fulfill/iron/orz/bos остаются STEP. Откат: LORR_TEST_OVERRIDES=0.
                .mode  = PlannerMode::DEFAULT, // ★E-track submit (etrack-1): КРИТИЧНО. При STEP/SYNC_STEP Executor::next_command уходит в step/micro-planner и НЕ зовёт executor.type policy → PRIORITY_TPG активен ТОЛЬКО при mode=DEFAULT. Combined-флагман = STEP.
                .epibt = {
                        // ⬇ 2026-06-27: depth 4→3. Depth×mode матрица
                        // (depth_mode_matrix_2026-06-27.md, EPIBTX_LNS, p4×t16 честный):
                        // d4·STEP-выигрыш малых был STEP-специфичен — с per-test override
                        // малые идут SYNC, а на SYNC maze/room предпочитают d3, simple/tunel
                        // d3≈d4 (нетто small d3 ≈ d4). fulfill же ЧЁТКО за d3
                        // (LNS d3 fulfill 69954 vs d4 65855, fulfill-A d3 +19%). Раз fulfill —
                        // главный eval-скор, общий дефолт = d3. Откат на d4: =4.
                        // d5/d6 НЕ брать (small коллапс −9÷95%, d6 риск краша).
                        .depth             = 3,
                        .revisit           = 10,
                        // op_weight_lambda — GG-weight addend в smart_dist
                        // (см. EPIBTX::get_smart_dist_IMPL и MSEPIBTX::get_smart_dist_IMPL).
                        //
                        // На MSEPIBTX V2 sweep дал +41.4% на fulfill-B при
                        // λ=1.5 (REPORT_SWEEP_LAMBDA_V2.md) — но для текущего
                        // submission planner'а (EPIBTX) тот же λ=1.0
                        // катастрофически ломает warehouse:
                        //   fulfill-A: 358 / 10000 agents (vs ≈10000+ baseline)
                        //   fulfill-B: 593 / 5000 agents (vs ≈15000+ baseline)
                        // На maze-A/B+room-A/B+rand-A/B/C/D (random/maze/room) λ=1 даёт +3% throughput,
                        // но регрессия на warehouse -90%+ — недопустимо.
                        // Причина: EPIBTX horizon = 1 step coordination, GG-веса
                        // доминируют над HM в плотном warehouse → агент выбирает
                        // op по min weight = standing/против flow → stuck.
                        // MSEPIBTX multi-step concept solver выходит из локального
                        // минимума, EPIBTX 1-step застревает.
                        //
                        // Default = 0 → feature off, baseline EPIBTX scoring.
                        // Можно sweep'ить через LORR_MSEPIBTX_OP_WEIGHT_LAMBDA.
                        .op_weight_lambda  = 0,
                        // SUM — winner AGG-sweep'а (REPORT_SWEEP_AGG.md)
                        // при λ=1.5: SUM=23 225 ⭐ vs MAX=20 929 (-10%)
                        // vs AVG=18 285 (-21%) vs LAST=17 796 (-23%) vs
                        // FIRST=0 / DISCOUNTED=0 (broken — WAIT-trap, см. отчёт).
                        .op_weight_agg     = OpWeightAggType::SUM,
                        // γ=0.5 — discount-фактор для DISCOUNTED-агрегации.
                        // Не активен (default agg=SUM). При DISCOUNTED:
                        // Σ_d γ^d × weight, γ ∈ (0, 1], γ=1 ≡ SUM.
                        .op_weight_gamma   = 0.5,
                        // traffic_lambda=0.0 — Idea 2 НЕ зашла
                        // (REPORT_SWEEP_TRAFFIC.md): любое >0 регрессирует
                        // (HEADON@0.5: -22%, TRAIL@0.5: -5.6%, всё хуже
                        // baseline 23 362). Дублирует GG-flow guidance,
                        // конкурирует с HM. Оставлено для возможной
                        // активации через env при изменении формулы.
                        .traffic_lambda    = 0.0,
                        .traffic_decay     = 0.99,
                        .traffic_mode      = TrafficMode::HEADON,
                        // Traffic-Flow alignment: default OFF (λ=0 и
                        // tflow_replace_hm=false). Включается через env-флаги
                        // для экспериментов; defaults безопасные.
                        // Подробности про v6/v7 и регрессию #21 — submission.md §21.
                        .tflow_lambda            = 0.0,
                        .tflow_prefix            = 600,
                        .tflow_iter_multiplier   = 3,
                        .tflow_congestion_weight = 10,
                        .tflow_edge_congestion_weight = 0,
                        .tflow_use_hm_heuristic  = false,
                        .tflow_multiplicative_cost = true,
                        .tflow_deadline_ms       = 2000,
                        .tflow_recompute_every   = 1,
                        .tflow_off_path_lambda   = 0.0,
                        .tflow_off_path_cap      = 5,
                        .tflow_replace_hm        = false,
                        // EPIBTX TrafficFlow guide: default OFF — flagship EPIBTX
                        // и STEP-путь байт-в-байт без traffic-flow. Включается
                        // через LORR_EPIBTX_TFLOW_GUIDE=1.
                        // 2026-06-06: ВЫКЛЮЧЕН (был ошибочно =true вопреки своему же
                        // комментарию). Замеры: в STEP async-worker компромиссный
                        // compute() портит dense rand (rand-A −22%); SYNC_STEP/DEFAULT
                        // его не считают и дают выше throughput. См. todo.md —
                        // переразработка качественного TrafficFlow.
                        .tflow_guide             = false,
                        .tflow_guide_lambda      = 0.5,
                        .tflow_guide_mode        = 1,
                        // EPIBTX follow-the-flow guide (фоновый TrafficFlow-сервис).
                        // Default OFF — флагман не запускает фоновый поток.
                        .tflow_follow                  = false,
                        .tflow_reward_lambda           = 0.0,
                        .tflow_penalty_lambda          = 0.0,
                        .tflow_free_radius             = 0,
                        .tflow_follow_penalty_cap      = 5,
                        .tflow_follow_lookahead        = 0,
                        .tflow_follow_use_dhm          = false,
                        .tflow_follow_bg_min_period_ms = 0,
                        .tflow_penalty_connectivity_scale = false,
                        .tflow_connectivity_radius        = 3,
                        .tflow_congestion_penalty_lambda  = 0.0,
                        .tflow_follow_trace               = false,
                        // EPIBTX multi-dependency backtracking (порт EPIBT5).
                        // Default OFF — flagship baseline неизменён.
                        .multi_conflict          = false,
                        .multi_max_deps          = 4,
                        .multi_max_attempts      = 32,
                },
                .pepibtx_lns2 = {
                        // 8 worker'ов по умолчанию. Shared-main модель:
                        // worker'ы НЕ копируют used_pos/used_edge (память
                        // O(K × N) на visited-массивы + overlay ~192KB на
                        // worker). Clamp в solve_mt() в [0, 32].
                        .threads = 8,
                },
                .epibtx = {
                        // Delay handling: forced WAIT + stuck-F спецветка.
                        // Single-run fulfill-A показал регрессию ~−1.8%
                        // net (см. solution/readme/planners/epibtx/epibtx_delay.md).
                        // Default false до 3-run median validation.
                        .enable_delay_handling = false,
                        // SHIP (2026-06-06): concave log1p-компрессия дистанции
                        // ВКЛЮЧЕНА дефолтом, но через random_only гейт — только на
                        // MapType::RANDOM (rand). Валидированный выигрыш maze-A/B+room-A/B+rand-A/B/C/D SYNC
                        // +10.5% / rand +18% (валидировано, см. git-историю). Гейт
                        // держит компрессию OFF на maze/room/simple/tunnel/warehouse
                        // → там байт-в-байт прежний flagship. Откат одной строкой:
                        // dist_compress_mode = 0.
                        .dist_compress_mode  = 2,
                        .dist_compress_scale = 12.0,
                        .dist_compress_random_only = true,
                        // Early-hit bonus (idea 2.1, EPIBT18/25) + idle-tail
                        // penalty / F-streak bonus (idea 2.2, EPIBT23). Все
                        // три 0.0 → flagship байт-в-байт; включаются env-sweep'ом.
                        .early_hit_bonus   = 0.0,
                        .idle_tail_penalty = 0.0,
                        .f_streak_bonus    = 0.0,
                        // Cross-tick congestion-EMA (idea 17.3, порт EPIBT15/34).
                        // λ=0.0 → read-lift и commit пропускаются → байт-в-байт
                        // flagship. Включается env-sweep'ом (decay=0.99 ≈ 100 тиков).
                        .congestion_lambda = 0.0,
                        .congestion_decay  = 0.99,
                        // Movement-heatmap (stuck/badness): λ=0.0 → выключено
                        // целиком (поле не аллоцируется) → байт-в-байт flagship.
                        // Включается env-sweep'ом; wait — основной сигнал,
                        // noprogress — опциональный «плохие действия».
                        // SHIP (dynamic_hm research): movement-heatmap penalty ON.
                        // Победная комбинация (median 6-8, simple/tunel/maze-A/B+room-A/B+rand-A/B/C/D):
                        // PRESENCE-сигнал + MAXNORM + POST-COMPRESS, λ=3 →
                        // TOTAL finished +7.6% (RANDOM +6.6%, SIMPLE +1.2%, ROOM
                        // ~0, MAZE −0.6% шум). Драйвер — random (rand-C +19.5,
                        // rand-A +6.7); единый конфиг, без map-gating. Откат:
                        // stuck_lambda = 0.0. NB: eval-карты (iron/orz/fulfill)
                        // отдельно не валидированы — проверить перед сабмитом.
                        // 2026-06-24 (planning-3): stuck_random_only false→true.
                        // stuck-penalty тюнился на RANDOM/dense, но активен везде
                        // → вредил orz (GAME). A/B (results_orz.md): на orz отключение
                        // stuck+dijkstra даёт LNS-флагману +11.4% (4210→4690);
                        // нейтрально на maze-A/B+room-A/B+rand-A/B/C/D Σ8 (+0.06%), fulfill-B (±0.07%), simple.
                        // random_only=true оставляет penalty ВКЛ на RANDOM (где тюнился),
                        // ВЫКЛ на GAME/orz/maze/room/fulfill/iron. Откат: env=0.
                        .stuck_lambda            = 3.0,
                        .stuck_decay             = 0.99,
                        .stuck_wait_weight       = 1.0,
                        .stuck_noprogress_weight = 0.0,
                        .stuck_random_only       = true,
                        .stuck_collect_mode      = 1u,
                        .stuck_threshold         = 0.0,
                        .stuck_apply_mode        = 0u,
                        .stuck_signal_mode       = 0u,
                        .stuck_decay_mode        = 0u,
                        .stuck_add_mode          = 0u,
                        .stuck_cap               = 0.0,
                        .stuck_radius            = 2u,
                        .stuck_radius_falloff    = 0.5,
                        .stuck_streak_scale      = 0.0,
                        .stuck_streak_cap        = 20.0,
                        .stuck_norm_mode         = 2u,
                        .stuck_norm_ref          = 1000.0,
                        .stuck_path_mode         = 0u,
                        .stuck_post_compress     = true,
                        .stuck_spread_mode            = 2u,
                        .stuck_spread_sigma           = 1.0,
                        .stuck_spread_mass_normalize  = false,
                        // DynamicHeuristicMatrix (congestion-Дейкстра REPLACE).
                        // SHIP (2026-06-11 combined-track submission): λ6, ВКЛ на ВСЕХ
                        // картах КРОМЕ iron (random_only=false → гейт пропускает все;
                        // IRON_HARVEST hard-off в коде: F=2.2M → строка 35MB → ~354GB,
                        // невозможно). Пересчёт многопоточный (config.threads, launch_threads)
                        // → покрытие тысяч целей за неск. boundary'ев; непокрытые → HM fallback.
                        // Память = #активных_целей × 4F × 4B (только активные строки, как
                        // Lazy-HM, НЕ все F как Precomputed): random ~98MB, warehouse ~6GB,
                        // orz ~6GB, bos ~1.5GB — ок на eval. budget_ms=40 (cap), на WAREHOUSE
                        // снят (dijkstra_warehouse → remaining/3). Замеры (clean A/B, threads16):
                        // fulfill-B +24.4%, fulfill-A +12.8%; RANDOM +5.3% (median).
                        // На --threads 1 пересчёт single-thread → меньше покрытие → graceful.
                        // Откат: dijkstra_lambda=0 (поле не аллоцируется, flagship байт-в-байт).
                        .dijkstra_lambda          = 6.0,
                        .dijkstra_scale           = 4.0,
                        .dijkstra_recompute_every = 5u,
                        .dijkstra_max_targets     = 0u,
                        // 2026-06-24 (planning-3): false→true. Gate оставляет dijkstra
                        // ВКЛ на RANDOM+warehouse (fulfill +24% сохраняется), ВЫКЛ на
                        // GAME/orz/maze/room/iron. На orz вредил → часть +11.4% (с stuck).
                        // maze-A/B+room-A/B+rand-A/B/C/D/fulfill нейтрально (results_orz.md). Откат: env _RANDOM_ONLY=0.
                        .dijkstra_random_only     = true,
                        .dijkstra_budget_ms       = 40u,
                        .dijkstra_recompute_after_solve = false,
                        .dijkstra_apply_mode      = 0u,
                        .dijkstra_excess_lambda   = 0.0,
                        // SHIP (fulfill iter18): dijkstra-REPLACE на WAREHOUSE,
                        // пересчёт многопоточный (config.threads). Чистый A/B
                        // (--parallel 1 --threads 16, 10k steps): fulfill-B +24.4%
                        // (29698 vs 23877), fulfill-A +12.8% (18894 vs 16757,
                        // schedErr 413→370). На --threads 1 пересчёт single-thread →
                        // низкое покрытие → graceful (HM fallback). Откат: =false.
                        .dijkstra_warehouse       = true,
                        .dijkstra_partition       = false,
                        .dijkstra_partition_size  = 16u,
                        .dijkstra_threshold       = 0.0,
                        .dijkstra_penalty_cap     = 0u,
                        // Anticipatory congestion (Фаза 1): default-off (lambda=0
                        // → штраф не строится, реактивный DHM байт-в-байт). Свип
                        // env'ом на random/warehouse: LAMBDA {2,4,6}, SCALE {4},
                        // RADIUS {0,1,2}, RANDOM_ONLY=1 для гейта узких карт.
                        .dijkstra_anticipatory_lambda      = 0.0,
                        .dijkstra_anticipatory_scale       = 4.0,
                        .dijkstra_anticipatory_radius      = 0u,
                        .dijkstra_anticipatory_random_only = false,
                        // Static congestion-HM (heatmap→GG→single-HM): default-off
                        // (lambda=0 → bake no-op, flagship байт-в-байт). Two-pass
                        // через LORR_HM_CONGESTION_DUMP/LOAD. cap=8 держит uint16-HM.
                        .hm_congestion_lambda     = 0.0,
                        .hm_congestion_scale      = 4.0,
                        .hm_congestion_cap        = 8u,
                        .hm_congestion_dump_every = 200u,
                        // SHIP (2026-06-06, iter8): robot_power exponent флипнут
                        // 2.0→3.0. Валидированный 3-run median выигрыш на целевых
                        // картах: maze-A/B+room-A/B+rand-A/B/C/D +3.7% (room-A +6.6%, rand-A +5.1%, rand-C
                        // +3.1%), tunnel +1.5%; цена simple −0.5% (шум) + maze-A
                        // −4.4% (мелкий abs). По сумме finished — чистый плюс,
                        // стэкается с компрессией. Откат: =2.0 (точная power·power).
                        .robot_power_exponent = 3.0,
                        // score-gated adaptive pass count (iter9). 2 → double-pass
                        // flagship (#36). 1 → single EPIBTX::solve() в non-LNS пути.
                        // LNS-путь solve_passes НЕ читает; с op_inherit async форсит
                        // ≥2 (warm-start нужен unbiased проход) → при op_inherit=true
                        // значения 1 и 2 эквивалентны. Sweep env'ом {2,3,4,6}.
                        // ⬆ 2→4 (2026-06-14): свип {2,4,6} (parallel16 threads1 maze-A/B+room-A/B+rand-A/B/C/D,
                        // parallel1 threads16 fulfill). maze-A/B+room-A/B+rand-A/B/C/D p4 = +3.9% (rand +3..+5.5%,
                        // все 4 согласны; край плато — p6 не добавляет и роняет maze-B);
                        // fulfill нейтрально (p4 −0.2%, p6 +0.37%); simple +1%. Совпадает с
                        // доками (improvement_backlog: пик 4-6, рекоменд. 4). Откат: =2.
                        .solve_passes = 4,
                        // Force exactly 1 EPIBTX::solve() pass (research lever for
                        // solve_passes=1, bypasses op_inherit floor). Default false
                        // → байт-в-байт. Env LORR_EPIBTX_SINGLE_PASS.
                        .single_pass = false,
                        // Anti-ping-pong bargaining guard (порт EPIBT20 19.1).
                        // Default off → байт-идентично. A/B на maze-A/B+room-A/B+rand-A/B/C/D.
                        .bargaining = false,
                        // gait-aware tie-break (default off → байт-в-байт flagship).
                        // Чинит спины/idle на op-ничьих. См. movement_analysis.md.
                        .gait_tiebreak = false,
                        // op-inheritance (plan inertia): warm-start prefix-scoring-bias
                        // к плану прошлого boundary. ⬆ 2026-06-12 ВКЛ для сабмита #1
                        // (EPIBTX non-LNS + dijkstra + наследование). Откат: =false.
                        .op_inherit = true,
                        .inherit_bonus = 4.0,
                        // Reservation model: 0 = per-depth (flagship), 1 = per-tick.
                        // Default 0 → байт-в-байт flagship. Env LORR_EPIBTX_RESERVATION_MODE.
                        .reservation_mode = 0,
                        // F-ход резервирует A→B + B→A(swap) + перп-выезд из B
                        // (mask 51 = 0b110011): убрана перп-пара въезда в A → +12% throughput
                        // (малые) vs прежняя модель «все 6» (mask 63). Env LORR_EPIBTX_F_EDGE_MASK.
                        .f_edge_mask = 51u,
                        // Freeze committed mid-primitive agents в solve (TICK-churn).
                        // Default false → байт-в-байт flagship. Env LORR_EPIBTX_FREEZE_COMMITTED.
                        .freeze_committed_in_primitive = false,
                        // WAIT_RETRY POST-pass (stuck-resolution). Вшитый winning-конфиг
                        // tunnel: cap=unlimited, passes=10, push=2 escalation. Откат всего
                        // блока — wait_retry_cap=0 (env LORR_EPIBTX_WAIT_RETRY=0).
                        .wait_retry_cap        = static_cast<uint32_t>(std::numeric_limits<int>::max()),
                        .wait_retry_passes     = 10u,
                        .wait_retry_push_mode  = 2u,
                        .wait_retry_stuck_sort = false,
                        // Все нижеследующие OBJ_*/BLOCK_PENALTY/SCORE_GATE/CHAIN_*/
                        // STUCK_*/phase/диагностика — default-off (или unlimited),
                        // т.е. байт-в-байт flagship. Включаются env'ом.
                        .block_penalty_lambda     = 0.0,
                        .block_penalty_min_my_pri = 0u,
                        .block_penalty_mode       = 0u,
                        .obj_path_progress_lambda      = 0.0,
                        .obj_path_progress_random_only = false,
                        .obj_follow_lambda             = 0.0,
                        .obj_follow_samedir            = true,
                        .obj_follow_room_only          = false,
                        .obj_arrive_bonus              = 0.0,
                        .obj_uniform_power             = false,
                        .obj_uniform_power_random_only = false,
                        .obj_power_floor               = 0.0,
                        .lns_anneal_tol                = 0.0,
                        .lns_anneal_tol_random_only    = true,
                        .obj_stuck_flatten_thr         = 0u,
                        .obj_stuck_flatten_random_only = false,
                        .neargoal_deprio_dist          = 0u,
                        .neargoal_deprio_factor        = 1.0,
                        .score_gate_mode    = 0u,
                        .chain_dead_end_mode = 0u,
                        .chain_depth_limit  = std::numeric_limits<uint32_t>::max(),
                        .stuck_push_thr     = 0u,
                        .stuck_tiebreak     = false,
                        .stuck_tiebreak_thr = 50u,
                        .force_rotate_per_agent_thr = 0u,
                        .force_rotate_tight_only    = true,
                        .prepass_topk       = 0u,
                        .n_phases           = 0u,
                        .phase0_reverse     = false,
                        .w_reasons_enabled   = false,
                        .w_reasons_tick_from = 0u,
                        .w_reasons_tick_to   = 2000000000u,
                        .w_reasons_max       = 30u,
                        .trace_enabled       = false,
                        .trace_tick_from     = 0u,
                        .trace_tick_to       = 2000000000u,
                        .diag_stats          = false,
                        .opsel_stats         = false,
                        .inherit_log         = false,
                        // EPIBTX2-only collision-allowance (база EPIBTX игнорирует).
                        // sentinel UINT32_MAX → EPIBTX2 = коллизии только на последнем
                        // шаге (depth-1). Штраф 1 cell-equiv/пара; рёбра коллизят.
                        .collide_from_depth  = std::numeric_limits<uint32_t>::max(),
                        .collide_penalty     = 1.0,
                        .collide_edges       = true,
                        .collide_emit_safe   = true,
                        .collide_prefer_free = false,
                        .collide_vertices    = true,
                        .collide_wait_strict = false,
                        .collide_score_gate  = true,
                        .collide_stuck_thr   = 0,
                },
        },
        .scheduler = {
                // Submission Scheduling Track: TOPK_HUNGARIAN_GREEDY (sw=5, k=100).
                //
                // 3-repeat sweep DEFAULT planner × 8 sc × 10000 steps (median):
                //   GREEDY:                       22856 (baseline)
                //   HUNGARIAN_GREEDY (sw=3):      23284 (+1.87% к GREEDY)
                //   TOPK_HUNGARIAN sw=5 k=200:    24941 (+9.13% к GREEDY, +7.12% к HUN)
                //   TOPK_HUNGARIAN sw=5 k=100:    25409 (+11.2% к GREEDY, +9.13% к HUN) ★
                //
                // Wins: rand-A +12.6%, rand-C +18.2%, room-A +13.5%, room-B +3.5%.
                // Деградация: maze-A -35%, maze-B -10% (но abs tasks малы — total плюс).
                //
                // На N >= threshold (2000) — fallback на GREEDY heap с sw=5;
                // на N=200..2000 — sparse Hungarian на cost-матрице N × M' где
                // M' = |union top-100 by dist|.
                //
                // Submission Scheduling Track выбор:
                //   #13 a48b735 HUNGARIAN_GREEDY  → 6.803
                //   #14 6fffb44 TOPK_HUNGARIAN    → 6.901 (+0.098)
                //   #15 (текущий) LNS            → ? (локально lo=2,sf=10 = 24 922
                //                                  = +1.5% к TOPK locally, +6.9% к
                //                                  HUN, ожидание +0.05..+0.15 на S-track)
                // P-track EPIBTX_MICRO submission: TOPK_HUNGARIAN_GREEDY
                // (sw=5, k=100). На S-track сабмитах #14 дал лучший total
                // (+11.2% к GREEDY, +9.13% к HUN). Wins: rand-A +12.6%,
                // rand-C +18.2%, room-A +13.5%; деградация maze-A -35%.
                // Combined-track submission: scheduler=TOPK_HUNGARIAN_GREEDY
                // (sw=5, k=100, threshold=2000) — best на S-track sweep
                // (+11.2% к GREEDY). Параметры в .topk_hungarian_greedy ниже.
                .type   = SchedulerType::DEFAULT, // ★E-track submit (etrack-1): на E-track сервер форсит stock TaskScheduler — scheduler.type игнорируется; DEFAULT для ясности. Combined-флагман = TOPK_HUNGARIAN_GREEDY.
                // BACKGROUND по умолчанию: scheduler считает на снапшоте в отдельном
                // потоке (не делит бюджет с планнером) → планнер получает полный
                // бюджет И открывается reassignment без budget-блоута. Даёт
                // maze-A/B+room-A/B+rand-A/B/C/D +17% / fulfill-B +28% / fulfill-A +63% (см. scheduler/improve.md §E).
                // DEFAULT (синхронно) — через LORR_SCHEDULER_MODE=DEFAULT.
                .mode   = SchedulerMode::BACKGROUND,
                .background_time_limit_ms = 1000,
                .greedy = {
                        // Sweep на 8 сценариях × MSEPIBTX(3)/(4) (2026-05-03):
                        //   sw=1: total -2.5%, min ratio 79.5% (maze-A) — слаб глобально.
                        //   sw=2: baseline (текущий выбор).
                        //   sw=3: total +1.5%, min ratio 89.6% (rand-C) — slight плюс.
                        //   sw=5: total +6.6%, **min ratio 44.2% (maze-B(3) КАТАСТРОФА)**.
                        // sw=5 кажется «лучшим» по avg, но на одной карте обвал в 2.3x —
                        // НЕЛЬЗЯ как safe default. Оставляем sw=2 как баланс.
                        // Также подтверждено: MULTI_GREEDY qd=1 sw=5 ≠ GREEDY sw=5
                        // (MULTI_GREEDY на maze-B(3) даёт 133.8% от baseline,
                        // GREEDY sw=5 — 44.2%). Реализационные детали (cur_score init,
                        // validation) делают MULTI_GREEDY безопаснее.
                        .source_weight = 1,
                },
                .multi_greedy = {
                        // Sweep на 8 сценариях × MSEPIBTX(3)/(4) (2026-05-03):
                        // qd=1 msw=5 — глобальный optimum, +11.2%/+6.2% к GREEDY(sw=2),
                        // min ratio +0.9%/-1.4% (без деградаций > 5%).
                        // qd=1 эквивалентно «GREEDY с другим source_weight», но через
                        // MULTI_GREEDY-кодовую ветку (round-by-round с queue_depth=1
                        // не строит lookahead). source_weight=5 раздувает первый
                        // сегмент — приоритизирует ближайших роботов к задаче.
                        // На warehouse/orz/iron не проверено — возможно sw=5 деградирует
                        // (как было на DEFAULT planner в submission #2).
                        // 2026-06-28: source_weight 5→1 (запрос юзера «sw=1 везде»). orz
                        // sw-sweep (MULTI_GREEDY+SYNC_STEP, EPIBTX d3): sw=1=6556 номинально
                        // лучший; sw=5=6131/6558 — в ~6% шуме orz. Прежний sw=5-оптимум был
                        // на MSEPIBTX/8-сценариях, на orz/warehouse не валидирован (см. выше).
                        .queue_depth   = 1,
                        .source_weight = 1,
                },
                .hungarian_greedy = {
                        // Sweep на 8 сценариях × MSEPIBTX(3)/(4) (2026-05-03):
                        // sw=3 sb=0 — best для (3): avg +10.8%, geom +9.4%, min +95.3% (нет деградаций > 5%).
                        // sw=5 sb=0 — best для (4): avg +4.4%, geom +4.3%, min +96.8%.
                        // Берём sw=3 как глобальный компромисс — он почти optimal для (3) и
                        // проседает на (4) умеренно. stability_bonus=0 — sweep показал, что
                        // bonus за сохранение prev_task НЕ помогает (исходная гипотеза о
                        // нестабильности на maze-B (action_cost=5) не подтвердилась).
                        // На maze-A/B Hungarian даёт +60%/+60% к GREEDY — главные wins.
                        .source_weight   = 1,
                        .threshold       = 300,
                        .stability_bonus = 0,
                },
                .topk_hungarian_greedy = {
                        // Sweep на 8 сценариях × MSEPIBTX(3)/(4) (2026-05-03):
                        //   sw=5 k=100: total 51825 (+7.5% к GREEDY) — global winner.
                        //   sw=5 k=50:  total 51248 (+6.3%, min ratio 95.6% — без деградаций > 5%).
                        //   sw=5 k=200: total 50551, min 89.1% (deg).
                        //   sw=3 k=*:   слабее.
                        // Берём sw=5 k=100 — best total. На (3) min 93.0% (room-A) — есть
                        // деградация ~7%; на (4) min 97.2% (room-A) — ОК.
                        // threshold=2000: на rand-A (N=1500) Hungarian-mode, на iron — fallback.
                        // 2026-06-29: sw 1→5 — откат регрессного #51 (sw=1 дал
                        // rand-A −20% / total 8.734) к флагману #50 (sw=5, 9.362).
                        .source_weight = 5,
                        .threshold     = 2000,
                        .k             = 100,
                        .lookahead_k   = 0,
                        .lookahead_pct = 0,
                        .lookahead_base = 0,
                        .lookahead_queue_depth = 1,
                        .lookahead_offset_weight = 1,
                        .stability_bonus = 0,
                        // Congestion-DHM выключен дефолтом (dhm_lambda=0 → cost
                        // байт-в-байт baseline, scheduler-DHM не аллоцируется).
                        // Включение: LORR_TOPK_HUNGARIAN_DHM_LAMBDA=<λ> (+ обычно
                        // LORR_SCHEDULER_MODE=DEFAULT для S-track). RANDOM-only.
                        .dhm_lambda          = 0.0,
                        .dhm_scale           = 4.0,
                        .dhm_recompute_every = 1u,
                        .dhm_max_targets     = 0u,
                        .dhm_budget_ms       = 40u,
                        .dhm_random_only     = true,
                        // Refine-проход выключен дефолтом → refine() не зовётся,
                        // байт-в-байт baseline. refine_k=0 = все assigned за pass.
                        .refine_iters = 0u,
                        .refine_k     = 0u,
                        // Regret-порядок жадного матчинга: default-off (nearest-first,
                        // байт-в-байт). Свип LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER=0,1.
                        .greedy_regret_order = 0u,
                },
                .ssp_greedy = {
                        .source_weight = 1,
                        .threshold     = 2000,
                        .k             = 20,
                },
                .lns = {
                        // LNS scheduler. Старый sweep (MSEPIBTX(3) S-track) выбирал
                        // lo=2(P95_SUM)/sf=10/sw=1. Но maze-A/B+room-A/B+rand-A/B/C/D × EPIBTX-флагман (2026-06-18)
                        // показал ИНОЙ оптимум: lo=0(SUM) +6%, source_weight=5 +1.9%,
                        // full_budget(+abort-on-fresh) +1% → Σ8 maze-A/B+room-A/B+rand-A/B/C/D 47578→~51400 (+8%).
                        // P95/sw=1 подбирались под другой планер; для EPIBTX-контекста
                        // берём SUM/full_budget. swap_fraction в шуме (оставлен 10).
                        // ⚠ 2026-06-28: source_weight 5→1 (запрос юзера «sw=1 везде»).
                        // Размен: прежний sw=5 давал +1.9% на maze/room/rand (EPIBTX-контекст,
                        // 2026-06-18) — теряется. LNS не флагман (TOPK), на сабмит не влияет.
                        // Откат: =5.
                        .source_weight               = 1,
                        .max_iters                   = 100000,
                        .swap_fraction               = 10,
                        .initial_solver              = 1,
                        .initial_hungarian_threshold = 300,
                        .objective_kind              = 0,
                        .destroy_max_iters           = 0,
                        .full_budget                 = true,
                },
                .lns2 = {
                        // LNS2 default — sweep best: SINGLE + SOFT_MAKESPAN (l2m=0,l2o=5).
                        // Σ L_r² объектив + O(1) delta + P95-style top-K worst pair LNS.
                        // На 8 сценариях × 2 повтора показал TOTAL=24496..24964
                        // (vs LNS=24644). Best LNS2 SINGLE на момент measurements.
                        // MULTI mode (l2m=1) доступен через env LORR_LNS2_MODE=1
                        // — ниже SINGLE (~21 300 best), полезен только как
                        // лаборатория для будущих экспериментов с queue-aware planner.
                        .source_weight               = 1,
                        .max_iters                   = 100000,
                        .swap_fraction               = 20,
                        .initial_solver              = 1,
                        .initial_hungarian_threshold = 300,
                        .objective_kind              = 5,  // SOFT_MAKESPAN
                        .mode                        = 0,  // SINGLE
                        .destroy_max_iters           = 0,
                },
                // Reassign ВКЛЮЧЁН (в паре с mode=BACKGROUND): задача переназначаема,
                // пока владелец не дошёл до первого waypoint'а → агенты едут к ближним
                // задачам → выше throughput. Budget-блоут (раньше давал −63%) снят:
                // BACKGROUND уводит scheduler с критического пути, а reassign_cap
                // ограничивает rebuild_dp на больших картах. guard=6 гасит lag-errors.
                .enable_reassign = true,
                .bg_reassign_guard = 6,
                // RANDOM-only override (флаг есть, default 0 = off, байт-в-байт). guard=3
                // на rand-картах давал Σrand4 +0.88% (iter9) — но это В ПРЕДЕЛАХ per-cell
                // шума (~1% на rand-C) → НЕ подтверждённый выигрыш, НЕ дефолт. Монотонный
                // тренд iter6 (g3>g6>g9>g12) намекает на реальный мелкий эффект — нужен
                // ≥5-run median, чтобы отличить от нуля. Глобально guard=3 нельзя (fulfill
                // −1% + 9× sched-errors, iter8). Env: LORR_SCHEDULER_BG_REASSIGN_GUARD_RANDOM.
                .bg_reassign_guard_random = 0,
                // cap=3000: > макс. maze-A/B+room-A/B+rand-A/B/C/D-агентов (1500, не биндит maze-A/B+room-A/B+rand-A/B/C/D), < fulfill
                // 5-10k (тушит budget-блоут на fulfill-A: иначе −80% коллапс).
                .reassign_cap = 3000,
                .step_stretch = false,
                .persist_dp = false,
                .persist_dp_rebuild_budget_ms = 0,
        },
        .guidance = {
                // S-track: GG=DISABLE. Наш scheduler (TOPK_HUNGARIAN_GREEDY) читает
                // только HM, GraphGuidance не использует → ENABLE бесполезен и лишь
                // тратит препроцесс/память. Combined-флагман был ENABLE.
                // COMBINED-track (2026-06-11): GG=ENABLE (EPIBTX использует GraphGuidance
                // для priority sort + heuristic lifting; dijkstra build_row тоже GG-aware).
                .type = GraphGuidanceType::DISABLE, // ★E-track submit (etrack-1): GG DISABLE по правилу трека (чистый HM, use_hm_distance=true; HM bootstrap из priority_tpg_executor::initialize_policy). Combined-флагман = ENABLE.
        },
        .executor = {
                // ⚠ Flagman = PlannerMode::STEP → executor-policy НЕ вызывается
                // (фактически executor = NONE). EPIBTX в STEP отдаёт согласованный
                // horizon на depth шагов — Simulator применяет РОВНО его план;
                // единственная activная executor-стадия — head_conflict_guard.
                // Замер (wiki/experiments/executor_in_step_matrix.md): NONE лучший
                // в STEP и SYNC_STEP, любой executor-policy поверх только дублирует
                // координацию хуже и роняет throughput. Делегацию GO/STOP реальному
                // executor'у включает LORR_STEP_USE_EXECUTOR=1 (default OFF).
                //
                // .type ниже — FALLBACK executor для PlannerMode::DEFAULT (там он
                // реально вызывается): PRIORITY_TPG. 3-run bench (MSEPIBTX(3)+GG,
                // 16 maps) +24.85% к DEFAULT executor (executor/improve.md §B5).
                // src/Executor.cpp — заглушка, CMake detect (process_plan_type
                // marker в inc/Executor.h) переключает на executor_dispatch.cpp.
                // S-track: executor=DEFAULT. Свой executor на S-track недоступен —
                // сервер форсит stock src/Executor.cpp (CMake-marker detect не находит
                // process_plan_type). Combined-флагман был PRIORITY_TPG. (Комментарий
                // выше про "Flagman=STEP → executor НЕ вызывается" относится к combined;
                // на S-track mode=DEFAULT → executor исполняет GO/STOP по stock-ветке.)
                // COMBINED-track (2026-06-11): PRIORITY_TPG (fallback для DEFAULT-mode;
                // в STEP executor-policy не вызывается, EPIBTX отдаёт horizon напрямую).
                .type = ExecutorType::PRIORITY_TPG,
                .priority_tpg = {
                        // Эмпирические дефолты (нуждаются в sweep'е). Идея —
                        // dist_weight доминирует (агент близкий к цели —
                        // первый), staged даёт мини-бонус «знающим куда идти»,
                        // age лечит голод задних, delay понижает залипших.
                        .dist_weight       = 100,
                        .staged_weight     = 1,
                        .age_weight        = 10,
                        .delay_weight      = 50,
                        .enable_swap_check = false,
                        // ★E-track submit (etrack-1): max_passes 2→4. Свип на dense
                        // (PRIORITY_TPG, mode=DEFAULT): mp2→mp4 = +7.29% (rand +11.3%,
                        // монотонно, плато на mp4); переносится на DEFAULT/TFOG-планер
                        // (+5.6%: maze +10.4%, tunnel +2.2%); нейтрал на fulfill.
                        // max_passes = глубина fixpoint-резолвинга цепочек contention
                        // (executor_priority_tpg_policy.cpp:1352). Reversible:
                        // env LORR_PRIORITY_TPG_MAX_PASSES. Откат на 2: =2.
                        .max_passes        = 4,
                        // 3-run sweep на 16 картах: Manhattan total=35273
                        // vs HM total=35032 (-0.7%). HM регрессирует на
                        // simple-7 (-46%), maze-B (-11%), rand-A (-5%);
                        // выигрывает только на rand-D (+6%). В priority sort
                        // относительная упорядоченность важнее абсолютной
                        // correctness расстояния — Manhattan стабильнее.
                        .use_hm_distance   = true, // но человек поставил true, так как это выглядит правильнее
                        .chain_bonus       = 0,
                        .random_tie_break  = false,
                },
                // EXEC_DIAG ASSERT'ы (codes 70-79) OFF по умолчанию: они
                // мешают локальным бенчмаркам на плотных/delay-heavy картах
                // (room-A WARN-79 in_delay > 15%, simple-7/8 HIGH-75 при 1-8
                // агентах). Включай через LORR_EXEC_DIAG_ASSERTS=1 для
                // submission-проверок.
                .enable_diag_asserts = false,
        },
        .heuristic_matrix = {
                .threshold_gib            = 2,
                .manhattan_fallback_cells = 500'000,
                .alt_landmarks            = 20,  // K landmark'ов для Kind::ALT
                .blockpdb_rotation_aware  = false,
                .blockpdb_rotation_block_size = 12,
                .cluster_pdb              = true,
                .cluster_size             = 10,
                .cluster_compact_grow     = false,
        },
        .tests = {
                // По умолчанию все 11 тестов включены — то есть наш кастомный
                // planner/scheduler/executor работает на всех серверных картах.
                // Чтобы отключить конкретный тест и форсить DEFAULT-стек на нём,
                // поменяй `true` на `false` здесь либо выставь env
                // `LORR_TEST_<NAME>=0`.
                //
                // 2026-06-06: orz-only диагностика свёрнута — все тесты снова
                // включены (наш стек работает на всех картах; UNDEFINED-карты
                // тоже через apply_to_undefined=true). iron оставлен false из-за
                // документированного heap-fragmentation краша (см. ниже).
                .fulfill_a          = true,
                .fulfill_b          = true,
                .fulfill_c          = true,
                .room_a             = true,
                .room_b             = true,
                .room               = true,
                .rand               = true,
                .maze_a             = true,
                .maze_b             = true,
                .maze               = true,
                .simple             = true,
                .tunnel             = true,
                // iron — карта 1912×1800 = 3.4M cells + 10000 agents, agentCounter=3.
                // Eval-краш (submission 6a05b3c, 2026-05-14, exit 139) ранее
                // приписывали heap-fragmentation/glibc-corruption, НО реальная
                // причина — OOM: eval CPU-инстанс имеет 64 GB RAM (GPU-инстанс
                // 128 GB), flagship упирался в лимит на больших картах. orz
                // крашился по той же причине и уже возвращён в true (см. memory
                // project_eval_oom_rootcause, выяснено 2026-06-06).
                // 2026-06-08: ВКЛЮЧЁН (.iron=true) по аналогии с orz. Память
                // flagship целить в ≤64 GB. Верифицировать прогоном (exit=0, без
                // OOM); если eval упадёт — откат новым коммитом .iron=false.
                // 2026-06-17: ОТКАТ (.iron=false) после eval exit-139 на iron под
                // 7a51b7b — pn=threads EPIBTX_LNS инстансов × вложенный launch_threads
                // в их build (clear→init_*_dp) давали до pn×config.threads потоков на
                // boundary (nested-thread explosion). Затем threads-рефактор (cd10f9e)
                // убрал вложенность: портфельные инстансы строятся с threads=0 (build
                // в своём потоке, параллелизм на уровне launch_threads(pn)). СНОВА
                // ВКЛЮЧЁН (.iron=true) для проверки фикса прогоном (exit=0 + RSS).
                .iron               = true,
                // ОТКЛЮЧЁН: краш на eval (Exit Code 1), локально не
                // воспроизводится (exit 0, 13599 finished). При .orz=false
                // is_test_disabled(env)=true, и в src/MAPFPlanner.cpp эта
                // проверка стоит ПЕРВОЙ (initialize:29 → return, plan:58 →
                // пустые actions) ДО use_straple_planner — поэтому НИ наш
                // EPIBTX, НИ DEFAULT planner не строятся. Executor
                // дополнительно ставит STOP-all (executor_dispatch.cpp
                // 3027/3068/3145). => score=0 на orz (НЕ DEFAULT-fallback).
                // Спасает от runtime-краша (solve / step-boundary heap
                // fragmentation); ensure_backend (HM/GG load) не гейтится, но
                // без plan/solve безвреден. TODO: root-cause + вернуть true.
                //
                // 2026-06-02: ОТКЛЮЧАЛИ (.orz=false) — краш на eval (Exit Code 1)
                // повторялся; жертвовали orz score=0, чтобы не валить весь прогон.
                // 2026-06-04: СНОВА ВКЛЮЧЁН (.orz=true) для сабмита EPIBTX_LNS —
                // ОСОЗНАННЫЙ риск: root-cause eval-краша НЕ найден (локально exit 0,
                // 13599 finished). Если eval опять упадёт Exit Code 1 — откат
                // новым коммитом .orz=false (не history-rewrite). LNS добавляет
                // solve-нагрузку → может усугубить heap-fragmentation на orz.
                .orz                = true,
                .bos                = true,
                .apply_to_undefined = true,
        },
        .threads = 30,
};

} // namespace config

// Единственная точка истины. Резолвит env один раз за процесс при первом
// обращении (через `static const` C++17 — гарантированно один init во всех
// TUs), дальше возвращает const-ссылку. Hot-path читает поле как обычный
// memory load по фиксированному адресу.
[[nodiscard]] const config::Config &get_config();

// Печатает текущий get_config() (planner/scheduler/executor/guidance + ключевые
// числовые параметры + test_type) пачкой LOG(GENERAL, INFO, ...). Вызывать один
// раз при старте (straple_initialize). В submission (LORR_LOG_LEVEL=0) — no-op.
void dump_config();

// Единственная санкционированная мутация конфига после init: per-test
// переключение planner.mode из bridge-инициализации (см.
// apply_test_config_overrides в shared_env_bridge.cpp). Вызывается ровно
// один раз ДО старта планирования; больше нигде не использовать.
void set_planner_mode(PlannerMode mode);

// Per-test глушение DHM-congestion-штрафов EPIBTX: зануляет dijkstra_lambda,
// stuck_lambda и dijkstra_anticipatory_lambda (мастер-switch'и трёх штрафов),
// каждый — ТОЛЬКО если соответствующий LORR_EPIBTX_*_LAMBDA не задан в env
// (явный env сильнее таблицы). Та же дисциплина, что и set_planner_mode:
// ровно один раз из apply_test_config_overrides ДО старта планирования.
void set_epibtx_congestion_disabled();

// Per-test переопределение planner.type (per-map planner-type override): мутирует
// config.planner.type. Та же дисциплина, что set_planner_mode — ровно один раз из
// apply_test_config_overrides ДО первого solve. STEP-воркер читает planner.type
// свежо и пересоздаёт инстанс при смене типа (async_step_planner.cpp).
void set_planner_type(PlannerType type);

// Включена ли наша кастомная логика для текущего теста? Читает
// `get_config().tests.<flag>` по `straple::get_test_type()` (выставляется
// bridge'ом после init'а). Для `TestType::UNDEFINED` — `apply_to_undefined`.
//
// Использование (bridge):
//   if (!is_test_enabled()) {
//       // тест отключён → форсим DEFAULT-стек, наш код не запускается
//       return false;
//   }
[[nodiscard]] bool is_test_enabled();

// То же, но проверяет произвольный TestType (не текущий из get_test_type).
[[nodiscard]] bool is_test_enabled(TestType test);

} // namespace straple

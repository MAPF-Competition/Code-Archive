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

    // ── Presence-heatmap источник congestion для follow-guide A* ──────────────
    // Вместо best-response traffic_ (число guide-путей через клетку) руслостроитель
    // A* избегает клеток с высоким «присутствием агентов»: каждый ТИК поле
    // умножается на tflow_presence_decay, затем позиция каждого агента добавляет
    // tflow_presence_deposit в радиусе tflow_presence_radius (ромб, ×falloff/кольцо).
    // Edge-cost A* для FORWARD: base + round(tflow_presence_weight × presence[next]).
    // Default OFF → congestion-источник = best-response (прежнее поведение).
    // Env: `LORR_EPIBTX_TFLOW_PRESENCE=<0|1>`.
    bool tflow_presence;
    // Множитель затухания поля присутствия за тик (EMA). 0.95 ≈ память ~20 тиков.
    // Env: `LORR_EPIBTX_TFLOW_PRESENCE_DECAY=<F>` (default 0.95).
    double tflow_presence_decay;
    // Радиус разлёта присутствия (ромб/Manhattan): 0 — только клетка агента,
    // 1 — +4 ортогональных соседа, 2 — +их соседи и т.д.
    // Env: `LORR_EPIBTX_TFLOW_PRESENCE_RADIUS=<U>` (default 2).
    uint32_t tflow_presence_radius;
    // Затухание вклада по кольцам: вес кольца k = deposit × falloff^k.
    // Env: `LORR_EPIBTX_TFLOW_PRESENCE_FALLOFF=<F>` (default 0.5).
    double tflow_presence_falloff;
    // Вклад присутствия одного агента в центр ядра (его клетку).
    // Env: `LORR_EPIBTX_TFLOW_PRESENCE_DEPOSIT=<F>` (default 1.0).
    double tflow_presence_deposit;
    // Вес присутствия в edge-cost presence-guide A*: cost = 1 (ход) + round(weight ×
    // presence[next]). Базовая стоимость хода = 1 (согласована с HM-эвристикой),
    // поэтому weight держим МАЛЫМ (иначе presence доминирует и русло переизбыточно
    // обходит congestion вместо кратчайшего к цели). 0 → чистый HM-кратчайший.
    // Env: `LORR_EPIBTX_TFLOW_PRESENCE_WEIGHT=<F>` (default 0.2). Sweep {0.05,0.2,0.5}.
    double tflow_presence_weight;

    // ── TrafficField (будущее): загрузка guide-путей ───────────────────────────
    // Оживить traffic_ в presence-режиме: после A*-барьера агрегировать paths_ →
    // traffic_ (add_path_to_traffic), иначе traffic_.clear() (карта путей стёрта).
    // Env: `LORR_EPIBTX_TFLOW_BUILD_TRAFFIC=<0|1>` (default false).
    bool tflow_build_traffic;
    // Вес TrafficField в edge-cost A*: cost += round(weight × traffic[next]) —
    // guide-пути расталкиваются по загруженным клеткам (Frank-Wolfe равновесие).
    // Env: `LORR_EPIBTX_TFLOW_TRAFFIC_WEIGHT=<F>` (default 0.0).
    double tflow_traffic_weight;
    // Congestion-штраф EPIBTX по TrafficField: dist += λ · traffic_at(end).
    // Env: `LORR_EPIBTX_TFLOW_TRAFFIC_PENALTY_LAMBDA=<F>` (default 0.0).
    double tflow_traffic_penalty_lambda;
    // Итерированный best-response для TrafficField (требует build_traffic): true →
    // tflow_iter_multiplier итераций «A* всех агентов по traffic_ прошлой итерации
    // (с self-exclusion собственного пути own_path) → пересобрать traffic_», агенты
    // расходятся по путям. false → 1 проход. NB: усреднения à la Frank-Wolfe
    // (traffic=(1-α)·old+α·new) НЕТ — каждая итерация пересобирает traffic_ с нуля
    // (α=1, чистый best-response); имя историческое. Env:
    // `LORR_EPIBTX_TFLOW_FRANK_WOLFE=<0|1>` (default false).
    bool tflow_frank_wolfe;

    // ── BadField (прошлое): где агенты ходили плохо (WAIT/stuck) ────────────────
    // EMA-поле «плохого хождения»: каждый тик ×decay, deposit в diamond(radius) по
    // клеткам агентов в WAIT / stuck (soft-deadlock). Копия механики presence.
    // A* и congestion избегают исторически-проблемных зон.
    // Env: `LORR_EPIBTX_TFLOW_BAD=<0|1>` (default false).
    bool tflow_bad;
    double tflow_bad_decay;    // затухание/тик. Env: LORR_EPIBTX_TFLOW_BAD_DECAY (0.95).
    uint32_t tflow_bad_radius; // ромб-радиус разлёта. Env: ..._BAD_RADIUS (2).
    double tflow_bad_falloff;  // вес кольца. Env: ..._BAD_FALLOFF (0.5).
    double tflow_bad_deposit;  // вклад одной плохой клетки. Env: ..._BAD_DEPOSIT (1.0).
    double tflow_bad_weight;   // вес в edge-cost A*. Env: ..._BAD_WEIGHT (0.0).
    // Congestion-штраф EPIBTX по BadField: dist += λ · bad_at(end).
    // Env: `LORR_EPIBTX_TFLOW_BAD_PENALTY_LAMBDA=<F>` (default 0.0).
    double tflow_bad_penalty_lambda;

    // Гейт congestion-штрафа по типу карты: на RANDOM (открытые) congestion вредит
    // (−11%), пропускать. Env: `LORR_EPIBTX_TFLOW_CONGESTION_EXCLUDE_RANDOM=<0|1>`
    // (default false).
    bool tflow_congestion_exclude_random;

    // ── Дамп guide-путей в out.json["guidePaths"] для scripts/viewer.html ─────
    // Локальная визуализация: на КАЖДОМ обновлении guide-снимка (дедуп раз в тик)
    // сохраняются первые ≤10 клеток guide-пути каждого агента в глобальный лог;
    // driver.cpp дописывает их в out.json пост-фактум. Dev-default ON (viewer сразу
    // показывает без env); вся инфра под LORR_STATS → submission (LORR_STATS=OFF) не
    // компилирует её (флагман байт-в-байт). Выключить: `LORR_TFLOW_DUMP=0`. Env:
    // `LORR_TFLOW_DUMP=<0|1>`. Плана планера (plannerOps) дамп БЕЗУСЛОВНЫЙ (без флага).
    bool tflow_dump;

    // Опциональный верхний предел числа перестроек presence-guide за цикл. Агенты
    // сортируются по приоритету (сменившие цель → первыми, иначе — самые «старые» по
    // тику последнего обновления) и перестраиваются сверху, СКОЛЬКО УСПЕВАЕТ ЗА
    // deadline (TL) фонового пересчёта; необработанные (самые свежие) — на след. цикл.
    // 0 (default) → ограничение ТОЛЬКО по TL. >0 → дополнительно кап по числу.
    // Env: LORR_EPIBTX_TFLOW_PRESENCE_REBUILD_CAP (default 0).
    uint32_t tflow_presence_rebuild_cap;
    // Дампить всё поле присутствия (весь traffic flow) в out.json["trafficFlow"] как
    // потиковую sparse-heatmap (клетки с ненулевым присутствием). Требует tflow_dump.
    // Дамп на КАЖДОМ обновлении поля. Env: LORR_TFLOW_DUMP_FIELD=<0|1> (default true).
    bool tflow_dump_field;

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
    // 0 (default) → унаследовать глобальный config.threads (resolve в
    // load_config_from_env; единый источник для persistent- и raw-путей
    // диспатча — до 2026-07-03 raw жёстко брал 8, persistent — config.threads).
    // <=1 после resolve → ровно single-thread EPIBTX_LNS::solve(). Clamp в [0, 32].
    // Env: `LORR_PEPIBTX_LNS2_THREADS=<N>`. >= 0.
    uint32_t threads;

    // ALNS-режим MT-LNS-фазы (см. enum AlnsOperator в pepibtx_lns2.hpp):
    // адаптивный пул destroy-операторов (replace/gap/stuck/hot/cluster,
    // roulette по накопленному ratio «дельта/время»), multi-order set-repair
    // с запретом нового WAIT (LORR_PEPIBTX_ALNS_NO_NEW_WAIT=0 — откат).
    // Шипнут default-on 2026-07-03 (planning-33): vs ALNS-off dense p16t4
    // Σ +1.49%, fulfill-A +1.41%, fulfill-B +0.94%; noop_share 0.997→0.97.
    // Env: `LORR_PEPIBTX_ALNS=0|1`.
    bool alns;

    // ST-CONSTRUCT (шипнут 2026-07-02, planning-28): серийная постройка
    // EPIBTX::solve_multipass() (multi-pass + wait-retry) вместо
    // MT-feasibility-раундов; ВСЕ K воркеров — только на MT-LNS-фазу.
    // 2-run: fulfill-A +8.17% (PEPIBTX_LNS(ST) 24078 > EPIBTX_LNS 23351,
    // +3.1%), fulfill-B −0.45% (шум), dense Σ +0.18% (регрессии нет).
    // Env: `LORR_PEPIBTX_ST_CONSTRUCT=0|1`.
    bool st_construct;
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

    // delay_wait_prefix (X): для агента in_delay ФОРСИМ префикс из X действий WAIT
    // в его операциях — «считаем, что он ещё X тиков простоит». X=0 (default) →
    // in_delay-агент выбирает op свободно (байт-в-байт flagship), фантомно
    // резервируя движение, которого не будет. X>=1 → допустимы только op, чьи
    // первые min(X, depth) действия == WAIT, поэтому агент не резервирует
    // next_cell на первых X шагах (меньше congestion-экстерналии для соседей),
    // но при X>0 в пул добавляются op вида WCF/WRF (снимается verify-фильтр WC),
    // чтобы за время delay агент успевал ДОВЕРНУТЬСЯ к цели, а не терял повороты
    // после delay. Тоньше enable_delay_handling (тот форсит op0==WAIT = X=1 без
    // доворота). Env: `LORR_EPIBTX_DELAY_WAIT_PREFIX=N`.
    uint32_t delay_wait_prefix;

    // delay_wait_prefix_adaptive: ADAPTIVE per-agent версия delay_wait_prefix.
    // Фиксированный X отпускал next_cell даже у агента, чей delay вот-вот
    // закончится → сосед хватал клетку → агент застревал на resume (регрессия
    // −29/−55% fulfill-C heavy delay). Adaptive чинит это: EPIBTX копит
    // running-статистику длительностей delay (см. epibtx.hpp: delay_entry_tick_/
    // delay_duration_*), для каждого in_delay-агента оценивает ОСТАВШИЙСЯ delay
    // (avg_duration − streak) и переводит его в per-agent X = ceil(remaining/
    // action_cost), клампя к epibt.depth. Свежий delay → БОЛЬШОЙ X (не резервируем
    // движение, которого ещё долго не будет); delay на исходе → X=0 (резервируем
    // движение, чтобы поехать сразу на resume). Пока delay_wait_prefix_adaptive
    // ВКЛ, WC-фильтр в verify_operation снят (как при fixed X>0) → в пуле есть
    // WCF/WRF для доворота. До накопления статистики (count==0) X=0 для всех →
    // байт-в-байт baseline. Работает только при enable_delay_handling=false
    // (тот форсит op0==WAIT раньше). Default false → флагман байт-в-байт.
    // Env: `LORR_EPIBTX_DELAY_WAIT_PREFIX_ADAPTIVE=0|1`.
    bool delay_wait_prefix_adaptive;

    // Research-нож: при true снять «trailing-turn» фильтр (правило 1) в
    // verify_operation → в пул добавляются операции со «спекулятивными» поворотами
    // в конце (CWW/CCW/RRW/FRR/FCW: довернуться под следующий тик, не двигаясь).
    // WC-фильтр остаётся → поворот ПОСЛЕ wait (FWC/FWR) по-прежнему запрещён.
    // Расширяет пул → меняет tie-break scaling и стоимость build. Default false →
    // байт-в-байт flagship. Env: `LORR_EPIBTX_ALLOW_TRAILING_TURNS=0|1`.
    bool allow_trailing_turns;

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

    // planning-39, корень «холостых кручений» (target-trace simple-1): при
    // target ПОД НОГАМИ early-hit даёт dist=0 всем op с неподвижным первым
    // шагом, и −desired-тай-брейк выбирает движение-тяжёлый спекулятивный
    // разворот (RFF/CFF), чьё направление флипает от валидности хвоста при
    // смене ориентации → холостая пара R↔C на каждом errand'е. Режим оценки
    // post-arrival хвоста hit-op'ов: 0 = off (flagship: −desired, спины);
    // 1 = SPIN-PENALTY (+1 HM-юнит хвостам с поворотом после прибытия;
    // A/B: simple +9.3 / maze +3.9 / rand −0.2, но парковка джамит узкие
    // коридоры — tunnel-26 −60%); 2 = NEXT-WP-AWARE (±1 HM по знаку прогресса
    // хвоста к robots[r].targets[1]; ❌ reward −1 = score-инфляция, maze −12.7);
    // 3 = NEXT-WP PENALTY-ONLY (только +1 за retreat-хвост; dense 2-run Σ +1.47%,
    // все семейства в плюсе); 4 = 3 + AT-GOAL PROMOTION (цель под ногами → скорим
    // сразу к targets[1], не теряя boundary на ожидание переключения target;
    // errand завершается в любом случае — location меняется в конце primitive).
    // Env: `LORR_EPIBTX_HIT_TAIL_MODE=0|1|2|3|4`.
    uint32_t hit_tail_mode;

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
    // dijkstra_city / dijkstra_city_lambda / dijkstra_warehouse / dijkstra_random_only
    // — ВХОДЫ политики dijkstra_lambda_for_map() (единственный потребитель; гейты
    // сами их НЕ читают). dijkstra_city: активировать DHM на MapType::CITY (bos),
    // как dijkstra_warehouse для WAREHOUSE. true (default 2026-07-04, bos DHM-ресёрч):
    // DHM на bos +6% (плато djl≈16-30, EPIBTX3 +6.67%, флагман PEPIBTX_LNS +5.92%;
    // readme/heuristics/dhm_where/). CITY хочет СИЛЬНЕЕ warehouse (djl=6 на bos =
    // только +4.4%) → отдельная dijkstra_city_lambda. На eval единственная CITY =
    // bos; maze/room/game НЕ затронуты. Откат: dijkstra_city=false (env
    // LORR_EPIBTX_DIJKSTRA_CITY=0) или dijkstra_city_lambda=0.
    bool dijkstra_city;
    // dijkstra_city_lambda: reactive-λ DHM ТОЛЬКО для CITY (bos). 20.0 (default) —
    // оптимум bos-ресёрча (плато 16-30, +6-7%). Env: LORR_EPIBTX_DIJKSTRA_CITY_LAMBDA.
    double dijkstra_city_lambda;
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
    //   dijkstra_anticipatory_source: ОТКУДА берётся per-cell поле для anticipatory-
    //     штрафа DHM (все нормируются MAXNORM по своему max, ×λ·scale, geodesic-разлёт).
    //     0 TRAFFIC (default): best-response traffic_ инлайн-инстанса get_traffic_flow()
    //       (предсказанное guide-русло; прежнее поведение, требует inline TF compute).
    //     1 PRESENCE: AgentField (плотность агентов) из снимка get_epibtx_tflow() —
    //       фоновый presence-сервис. «Вместо пути через TrafficFlow строим дистанции»:
    //       DHM-Дейкстра уводит от плотных зон на ВСЮ дорогу.
    //     2 BAD: BadField (история WAIT/без-прогресса) из того же снимка.
    //     3 PRESENCE+BAD: сумма нормированных presence и bad.
    //     Источники 1-3 требуют запущенного presence-сервиса (tflow_follow=1 +
    //     tflow_presence=1; +tflow_bad=1 для BadField) — снимок публикует поле, если
    //     anticipatory_source его запрашивает (иначе поле пустое → штраф 0 → HM
    //     fallback). Env LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_SOURCE.
    double dijkstra_anticipatory_lambda;
    double dijkstra_anticipatory_scale;
    uint32_t dijkstra_anticipatory_radius;
    bool dijkstra_anticipatory_random_only;
    uint32_t dijkstra_anticipatory_source;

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

    // Dynamic Graph Guidance (LTM-style, arXiv:2603.07891 + TFOG contraflow).
    // НАПРАВЛЕННЫЙ живой слой поверх статического GG: executor копит executed-поток
    // per (клетка, направление) (EMA-decay, double-buffer как movement_heatmap),
    // worker перед solve пересобирает penalty-таблицу penalty[cell][dir] и
    // get_smart_dist_IMPL добавляет её сумму по FORWARD-шагам op'а (после
    // компрессии, шкала op_weight). В отличие от скалярного DHM/stuck (дистанция/
    // клетка) штрафуется именно НАПРАВЛЕНИЕ движения — встречный поток дороже.
    //   dyn_gg_usage_lambda:  вес usage-члена (LTM): штраф ∝ норм. потоку ПО этому
    //     же направлению — растаскивает трафик с занятых рёбер. 0.0 (default) = off.
    //   dyn_gg_contra_lambda: вес contraflow-члена (TFOG f_uv·f_vu-принцип): штраф
    //     ∝ норм. ВСТРЕЧНОМУ потоку ребра — не ехать в лоб руслу. 0.0 (default) = off.
    //   dyn_gg_anticipatory_lambda: вес предсказанного встречного потока из
    //     TrafficFlow traffic_in_ (guide-русла, ДО материализации затора). 0.0 = off.
    //   dyn_gg_scale: разрешение штрафа, penalty=round(scale·Σλ·norm). 8.0.
    //   dyn_gg_decay: EMA-затухание flow-аккумулятора за тик (как stuck_decay). 0.98.
    //   dyn_gg_cap: потолок per-(cell,dir) штрафа после round. 0 = без потолка.
    //   dyn_gg_recompute_every: пересборка penalty-таблицы раз в N boundary'ев. 1.
    //   dyn_gg_random_only: гейт по карте (как dijkstra_random_only) — литература
    //     (Online-GGO): динамика тащит на open/random, 0 на maze/game. true (default).
    //   dyn_gg_warehouse: дополнительно включить на WAREHOUSE (как dijkstra_warehouse).
    //     false (default).
    // Мастер-switch = любой из трёх λ > 0. Все 0 → сбор/пересборка/чтение не
    // вызываются, аллокаций нет → flagship байт-в-байт. IRON_HARVEST hard-off.
    // Env: LORR_EPIBTX_DYN_GG_{USAGE_LAMBDA,CONTRA_LAMBDA,ANTICIPATORY_LAMBDA,
    //   SCALE,DECAY,CAP,RECOMPUTE_EVERY,RANDOM_ONLY,WAREHOUSE}.
    double dyn_gg_usage_lambda;
    double dyn_gg_contra_lambda;
    double dyn_gg_anticipatory_lambda;
    double dyn_gg_scale;
    double dyn_gg_decay;
    uint32_t dyn_gg_cap;
    uint32_t dyn_gg_recompute_every;
    bool dyn_gg_random_only;
    bool dyn_gg_warehouse;
    // dijkstra_use_dyn_gg: направленный dyn-GG-штраф ДОБАВЛЯЕТСЯ к edge-cost
    // FORWARD-рёбер внутри DHM-Дейкстры (build_row) — congestion-поле становится
    // direction-aware (Online-GGO-механика: reroute вокруг встречного русла, а не
    // только вокруг горячих клеток). Требует активного dyn-GG (λ>0) И активного
    // DHM (dijkstra_lambda>0 / anticipatory). false (default) → DHM байт-в-байт.
    // Env: LORR_EPIBTX_DIJKSTRA_USE_DYN_GG.
    bool dijkstra_use_dyn_gg;
    // Heat-priority (динамический PriorityField из movement_heatmap): агент,
    // СТОЯЩИЙ в горячей клетке, получает robot_power × (1 + λ·norm(heat)) в
    // recompute_order_and_power — строится раньше «паровозика», пробка
    // рассасывается с головы. O(1) на агента, без пересчёта Дейкстр. Требует
    // наполненного heatmap (сбор гейтится и на этот λ). 0.0 (default) = off.
    //   heat_priority_random_only: гейт по карте. true (default).
    // Env: LORR_EPIBTX_HEAT_PRIORITY_{LAMBDA,RANDOM_ONLY}.
    double heat_priority_lambda;
    bool heat_priority_random_only;
    // Decay-хвост PriorityField: буст размеченной клетки не обрывается при
    // сходе с неё, а затухает экспоненциально (persistent per-agent q в
    // AgentPriority): q(r) = max(field[pos(r)], decay^dt · q(r)) —
    // мгновенный пик на клетке + хвост ~1/(1−decay) тиков после прохода,
    // чтобы прошедший перекрёсток агент продолжал строиться раньше
    // «паровозика» и освобождал зону. 0.5 (default, planning-34: fulfill-A
    // +2.6% при ix=100, короткий хвост ~2 тика; 0.8-0.95 вредят — размазанный
    // буст стирает контраст поля). 0.0 → ветка не исполняется, точный путь
    // robot_power × field[pos]. Активен только при непустом PriorityField
    // (LORR_PRIORITY_FIELD != DISABLE) → для флагмана (DISABLE) инертен.
    //   priority_field_boost_ema: режим обновления q. false (default) = PEAK
    //   (мгновенный пик + хвост), true = EMA-аккумуляция q = a·q + (1−a)·field
    //   (приоритет ∝ времени в размеченных клетках, анти-голодание на
    //   перекрёстках).
    // Env: LORR_EPIBTX_PRIORITY_FIELD_{DECAY,BOOST_EMA}.
    double priority_field_decay;
    bool priority_field_boost_ema;
    // priority_field_turners_only (task 33 CORE-11): boost перекрёстка ТОЛЬКО агентам,
    // которым нужен ПОВОРОТ (forward-ход НЕ уменьшает HM к цели) — прямопроходящий
    // «паровоз» арбитража не требует, его не трогаем. Признак поворота — по HM текущего
    // тика (forward_node HM >= current HM), robot_desires ещё не построен. default false →
    // boost всем в размеченной клетке (байт-в-байт). Env `LORR_EPIBTX_PRIORITY_FIELD_TURNERS_ONLY`.
    bool priority_field_turners_only;
    // Базовая функция приоритета (Agent::priority, bridge_state_convert):
    // false (default) = дистанция до ПОЛНОГО выполнения задачи (HM до
    // следующего waypoint'а + сумма оставшихся плеч, SJF-подобно); true =
    // только до следующего waypoint'а (агент у pickup'а с длинной доставкой
    // ранжится высоко — быстро освободит точку). Влияет на build-order всей
    // EPIBT/EPIBTX family и LNS inheritance-гейты.
    // Env: LORR_EPIBTX_PRIORITY_BASE_NEXT_WP.
    bool priority_base_next_wp;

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

    // Research-нож: при true убрать арбитражный `−desired` из финальной формулы
    // smart_dist (dist·|ops| − desired → dist·|ops|). При равном dist операции
    // получают равный smart_dist → ничьи решает порядок сортировки robot_desires,
    // а не индекс пула операций (больший индекс = forward-heavy op). Default false
    // → байт-в-байт flagship. Env: `LORR_EPIBTX_DROP_DESIRED_TIEBREAK=0|1`.
    bool drop_desired_tiebreak;

    // Research-нож (planning-39): при true генератор операций НЕ сортирует пул по
    // get_operation_weight (тип-содержимое хода: FORWARD +/ WAIT −/ ROTATE −) →
    // операции не ранжируются «по тому, что они содержат»; dedup-репрезентанты и
    // арбитражный `−desired` тай-брейк (epibtx_score.cpp) перестают систематически
    // предпочитать движение/повороты WAIT'у (WWW становится равноправным при
    // равной HM-дистанции). Изолирует вклад op-type-веса в throughput. op0=WWW
    // сохраняется (baseline в update_score). Default false → байт-в-байт flagship.
    // Env: `LORR_EPIBTX_OP_TYPE_NEUTRAL=0|1`.
    bool op_type_neutral;

    // Research-нож (planning-39): штраф (в HM-шкале) операциям, чей ПЕРВЫЙ ход —
    // поворот (op[0] ∈ {ROTATE, COUNTER_ROTATE}). Гасит спекулятивные повороты и
    // кросс-тиковую R↔C осцилляцию («кручения туда-сюда», см. actualPaths simple-1):
    // при равной endpoint-дистанции агент предпочтёт стоять/ехать прямо, а не крутиться,
    // но реально едущая op (ниже HM) не перебивается → нет стойла. Малый λ сохраняет
    // ПРОДУКТИВНЫЕ повороты. Default 0.0 → байт-в-байт flagship.
    // Env: `LORR_EPIBTX_LEADING_ROTATE_PENALTY`.
    double leading_rotate_penalty;

    // #3 preorient-to-goal (анти-rotate-lock для trailing-turn пула): штраф в
    // HM-шкале СТОЯЧЕЙ поворотной op (endpoint == старт, первый ход R/C, напр.
    // Rww/Cww), если поворот НЕ ориентирует к цели (forward после op не приближает
    // по HM). Полезная предориентация (разворот К цели) — 0 штрафа; верчение от
    // цели давится → WWW/движение выигрывает. default 0 → off.
    // Env: `LORR_EPIBTX_PREORIENT_PENALTY=<double>`.
    double preorient_penalty;

    // Research-нож (planning-39, КОРНЕВОЙ фикс diagonal axis-tie livelock): при равной
    // endpoint-HM бонус op, которая ЕДЕТ ВПЕРЁД в ТЕКУЩЕМ направлении (op[0]=FORWARD и
    // первый шаг реально снижает HM к цели), а не разворачивается на равно-HM другую ось.
    // Ломает axis-tie детерминированно → агент проходит ось до конца (чистый L-путь), не
    // осциллирует R↔C. Условие «forward снижает HM»: на непродуктивном направлении бонуса
    // нет → разворот-reroute свободен (НЕ давим нужные повороты). Bounded (HM-шкала, мал <1)
    // → не перебивает реальную HM-разницу. Default 0.0 → байт-в-байт flagship.
    // Env: `LORR_EPIBTX_MOMENTUM_BONUS`.
    double momentum_bonus;

    // Research-нож (planning-39, КОРНЕВОЙ фикс diagonal axis-tie livelock): бонус op,
    // ЗАВЕРШАЮЩЕЙ ход лицом К ЦЕЛИ по ДОМИНИРУЮЩЕЙ оси (|dr|≥|dc| → вертикаль; ничья →
    // вертикаль ДЕТЕРМИНИРОВАННО). Ломает axis-tie однозначно: агент коммитится на одну
    // ось до конца ((0,0)→юг→(2,0)→восток→(2,2), чистый L), а не осциллирует R↔C между
    // равно-HM осями. Отличие от momentum: тянет ДОВОРАЧИВАТЬСЯ к цели (работает и когда
    // агент смотрит не туда), а не «ехать если уже смотришь туда». Bounded (×ops_count =
    // доля HM-клетки) → не перебивает HM/congestion. Default 0.0 → байт-в-байт flagship.
    // Env: `LORR_EPIBTX_TERMINAL_FACING_BONUS`.
    double terminal_facing_bonus;

    // Research (planning-39 exp-2): PROFILE-комбайнеры поверх Δ-массива прогресса
    // Δ[k] = HM(до шага k) − HM(после шага k), интегрированы В base (НЕ bypass:
    // compression/inherit/тай-брейки применяются дальше как обычно; discounted-bypass
    // exp-1 рефутирован — front-load myopic, rand проваливался на обходе compression).
    // mode: 0=off (base = endpoint-HM, старый путь), 1=first-step-bonus
    // (base −= β·[Δ1>0] — op с немедленным реальным прогрессом выигрывает
    // endpoint-ничьи → axis-commit на диагоналях без штрафа поворотов),
    // 2=penalize-backward (base += κ·Σ max(0,−Δ[k]) — детуры от цели дороже),
    // 3=оба. Default 0 → байт-в-байт flagship. Env: `LORR_EPIBTX_OBJ_PROFILE_MODE`.
    uint32_t obj_profile_mode;
    // β (mode 1/3) и κ (mode 2/3) — ЦЕЛЫЕ HM-клетки: дробные значения в int64-шкале
    // base обрезались бы в 0 (урок leading_rotate λ=0.5), а bounded ÷ops_count
    // тай-брейки до выбора op не доходят (урок momentum/terminal_facing).
    // ⚠ β ≥ 2 инвертирует hit/non-hit ordering (non-hit raw может стать < hit
    // dist) — в свипах держать β=1.
    // Env: `LORR_EPIBTX_OBJ_PROFILE_BETA` / `LORR_EPIBTX_OBJ_PROFILE_KAPPA`.
    uint32_t obj_profile_beta;
    uint32_t obj_profile_kappa;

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
    //   1 — per-TICK legacy uniform-Δ, used_pos(pos, tick), tick ∈ [0, depth ×
    //       action_cost). ВСЕ действия (включая W) квантуются единым
    //       Δ = action_cost (= max primitive_duration) тиков. Семантика
    //       портирована из standalone EPIBTX_TICK. Нейтрал на dense (iter1
    //       2026-06-21, 3-run median ±0.7%).
    //   2 — TICK-TRUE (planning-42): время таблицы ≈ реальному времени
    //       симулятора. Честные длительности (W = 1 тик — Simulator потребляет
    //       staged-W за один move; F/R/C = action_cost), первый оп mid-primitive
    //       робота = остаток (duration − progress), tail-hold финальной клетки
    //       до time_slots. Лечит фикцию mode 0/1: конфликт-чек в реальных тиках
    //       вместо depth-сетки / uniform-Δ.
    // При mode != 0 multi_conflict/bargaining принудительно выключаются
    // (depth-индексное журналирование), PEPIBTX_LNS2 solve_mt падает в
    // single-thread fallback. Default 0 → байт-в-байт flagship.
    // Env: `LORR_EPIBTX_RESERVATION_MODE=0|1|2`.
    uint32_t reservation_mode;

    // Release-lag для tick-true (reservation_mode 2): покидаемая F-ходом клетка
    // держится ещё L тиков ПОСЛЕ модельного освобождения — запас прочности
    // против исполнительских слипов (pDelay-стойлы, ActionModel-downgrade,
    // head-guard hold сдвигают реальность на тики относительно плана; впритык-
    // интерливы при этом каскадно рушатся — смоук: livelock на tunnel). 0 =
    // честная модель без запаса; ~action_cost = почти mode-0 сериализация при
    // сохранении фазовой правды. Клампится к action_cost при инициализации.
    // Env: `LORR_EPIBTX_TICKTRUE_RELEASE_LAG=<L>`.
    uint32_t ticktrue_release_lag;

    // Длина tail-hold tick-true (mode 2) в единицах action_cost: после конца
    // опа финальная клетка держится ещё round(K × action_cost) тиков (клип по
    // горизонту). Огромный K (default) = держать до конца горизонта — честно
    // («я стою тут»), но пессимистично: паркующийся агент стеной перекрывает
    // клетку на весь горизонт → взаимный паралич встречных потоков в коридорах
    // (no-delay смоук: tunnel −20% при нуле ошибок). K≈1 покрывает реально
    // исполняемое окно (~1 boundary до ре-солва), дальше — оптимизм как в
    // mode 0. Env: `LORR_EPIBTX_TICKTRUE_TAIL_AC=<K>`.
    double ticktrue_tail_ac;

    // Длительность ВЕДУЩИХ W-опов в tick-true (mode 2), в тиках: 1 = правда
    // (Simulator потребляет staged-W за один move) — но тогда «подожди окно и
    // поезжай» невыразимо (пул даёт максимум depth−1 ведущих W = 2-3 тика, а
    // пропуск разворачивающегося встречного в коридоре требует ~2×action_cost);
    // action_cost = оконное ожидание как в mode 0. Горизонт исполнения
    // синхронизирован: каждый ведущий W разворачивается в leadw_ticks staged-W
    // (get_action_horizon). Кламп к action_cost. Env:
    // `LORR_EPIBTX_TICKTRUE_LEADW_TICKS=<N>`.
    uint32_t ticktrue_leadw_ticks;

    // Source-hold F-хода в tick-true (mode 2): true = честно держать покидаемую
    // клетку на окне выезда [t, t_end−1) — но это тюрьмит хэндоффы: dest-claim
    // соседа на мою клетку блокирует мой же F-выход (мой source-hold конфликтует
    // с его dest) → взаимные вечные заморозки конвоев (rand-C: цепочки 850+
    // тиков). false = как mode 0, op резервирует только назначения (+рёбра/
    // R-C-W-холды/tail) — перекрытия транзита ≤ac тиков поглощает штатный
    // амортизатор ActionModel (mid-primitive W-пауза). Env:
    // `LORR_EPIBTX_TICKTRUE_SRC_HOLD=0|1`.
    bool ticktrue_src_hold;

    // Какие из 6 directed-рёбер F-хода (A→B) EPIBTX резервирует — битовая маска,
    // запекается в построение Graph::forward_edges (немаскированные рёбра = 0,
    // hot-path их пропускает). Биты: 0=A→B(сам ход), 1=B→A(swap-защита),
    // 2/3=перпендикулярный въезд в A, 4/5=перпендикулярный выезд из B. C/R
    // резервируют только вершину (рёбра не трогаются). Default 51 (0b110011 =
    // A→B + swap + перп-выезд из B): держать обе перп-пары (mask 63) over-constrain'ит
    // flow — убрана пара въезда в A → +12% малые / +1-3% fulfill, swap критичен
    // (без него head-on дедлоки). 63 = прежняя модель «все 6». Env: `LORR_EPIBTX_F_EDGE_MASK`.
    uint32_t f_edge_mask;

    // f_edge_mask_junction (task 28 топологический вариант): отдельная маска для
    // JUNCTION-клеток (>= 3 свободных ортогональных соседей) — на перекрёстках можно
    // ВЕРНУТЬ перп-защиту (mask 63) против crossing-коллизий, сохранив parallel-flow
    // (mask 51) в открытых/коридорных клетках. Пекётся per-node в Graph::forward_edges.
    // Default = f_edge_mask (51) → junction и open одинаковы → байт-в-байт. Env:
    // `LORR_EPIBTX_F_EDGE_MASK_JUNCTION`.
    uint32_t f_edge_mask_junction;

    // f_edge_mask_dense: map-gated маска для МАЛЫХ/ПЛОТНЫХ типов {SIMPLE,ROOM,MAZE,RANDOM}
    // (санкционированный map-split, паттерн *_random_only). mask 15 (drop B-exit перп вместо
    // A-entry) даёт dense EPIBTX_LNS +1.86% (все 5 групп +, tunnel +9.7%), НО танкает открытый
    // WAREHOUSE −21% (fulfill) → применяем 15 ТОЛЬКО на dense-типах, warehouse/game/city/iron
    // остаются f_edge_mask (51). Пекётся per-scenario в Graph::forward_edges (get_map_type
    // выставлен до build). Default = f_edge_mask (51) → байт-в-байт. Env:
    // `LORR_EPIBTX_F_EDGE_MASK_DENSE`.
    uint32_t f_edge_mask_dense;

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

    // === PLANNER-THROTTLE (disabling agents на Combined, planner-side; задача
    // 26/35). Альтернатива scheduler-side парковке (-1): шедулер назначает всем,
    // а ПЛАНЕР держит активными только ceil(throttle_fraction·N) агентов,
    // БЛИЖАЙШИХ к своим целям (HM node→target); остальных «выключает» подменой
    // цели: target := своя клетка (throttle_retreat=false — стоит на месте,
    // desired=WAIT, уступает push-chain'ом и возвращается) либо target :=
    // ближайшая парковка ParkingField (throttle_retreat=true — уходит в
    // угол/тупик, не в проход). Выключаются ТОЛЬКО агенты с непочатой задачей
    // (!robot.task_opened — ни один waypoint не пройден; у задач с 3+
    // waypoint'ами targets.size()>=2 держится и после открытия, поэтому
    // размер targets сигналом не является); открывшие pickup довозят.
    // throttle_power_scale дополнительно умножает robot_power выключенных
    // (0.0 = нулевой вес в objective/LNS; 1.0 default = не трогать — target-
    // подмена уже делает их ходы бесполезными для score). Подмена происходит в
    // recompute_order_and_power ДО init_smart_dist_dp → dp/desires считаются к
    // новой цели. ⚠ Несовместимо с MSEPIBTX (concept_target строится из targets
    // в ctor). throttle_fraction >= 1.0 (default) → OFF, байт-в-байт.
    // Env: `LORR_EPIBTX_THROTTLE_{FRACTION,POWER_SCALE,RETREAT}`.
    double throttle_fraction;
    double throttle_power_scale;
    bool   throttle_retreat;

    // BLOCK_PENALTY (get_smart_dist_IMPL): штраф op'у, чей путь входит в клетку
    // под агентом-блокером с priority >= own (как минимум так же stuck). lambda>0
    // включает; min_my_pri — gate (skip если my_pri < threshold); mode 0 linear
    // (depth-d) / 1 quadratic / 2 front-only. Все default → off/байт-в-байт.
    // Env `LORR_EPIBTX_BLOCK_PENALTY_LAMBDA=<F>`, `_MIN_MY_PRI=<U>`, `_MODE=0|1|2`.
    double   block_penalty_lambda;
    uint32_t block_penalty_min_my_pri;
    uint32_t block_penalty_mode;

    // HINDRANCE (get_smart_dist_IMPL): PIBT preference construction — hindrance
    // tiebreak (arXiv:2505.12623, Algorithm 2). Штраф FORWARD-op'у, чья первая клетка
    // u «направлена в цель соседа»: считаем соседей j (агентов на клетках, смежных с
    // текущей клеткой r), для которых dist(u, g_j) < dist(pos(r), g_j) и u ≠ клетка j;
    // dist += lambda·|{такие j}| (HM-шкала, как block_penalty). lambda = 0 (default) →
    // блок пропущен → off/байт-в-байт. Env `LORR_EPIBTX_HINDRANCE_LAMBDA=<F>`.
    // ⚠ Аддитивная форма = НЕГАТИВ (iter1, dense grand −25..−46%): давит forward-прогресс.
    double   hindrance_lambda;
    // hindrance_tiebreak: та же hindrance, но ЧИСТЫЙ tiebreak порядка кандидатов
    // (init_robot_desires), objective/score НЕ трогает. Сорт по ⟨endpoint_HM(v,g_i),
    // hindrance, smart_dist⟩ вместо ⟨smart_dist⟩ — статья 2505.12623 применяет hindrance
    // именно как вторичный ключ preference, а не как стоимость. default false → байт-в-
    // байт (сорт остаётся по smart_dist). Env `LORR_EPIBTX_HINDRANCE_TIEBREAK`.
    bool     hindrance_tiebreak;

    // ADMISSION queue-metering (task 37: orz-коридорный gridlock — рычаг «КОГДА входить»,
    // не «КУДА»; reroute измеренно вреден −61%). Для FORWARD-op в 1-широком КОРИДОРЕ (оба
    // перпендикуляра — стены/край) считаем длину СПЛОШНОЙ очереди занятых клеток впереди
    // (до window). Если очередь >= thr → dist += lambda·(queue−thr+1): агент предпочитает
    // WAIT/поворот вместо въезда в затор (metering у входа, а не reroute). Гейт «коридор»
    // авто-исключает открытый rand (перпендикуляры свободны → не срабатывает). lambda = 0
    // (default) → блок пропущен → off/байт-в-байт. Env `LORR_EPIBTX_ADMISSION_LAMBDA=<F>`,
    // `_ADMISSION_THR=<U>` (default 3), `_ADMISSION_WINDOW=<U>` (default 8).
    double   admission_lambda;
    uint32_t admission_thr;
    uint32_t admission_window;
    // admission_stuck_thr: flow-aware гейт (task 37 — различать ДВИЖУЩИЙСЯ конвой от
    // ЗАСТРЯВШЕГО затора). >0 → metering срабатывает ТОЛЬКО если max stuck-heat
    // (MovementHeatmap) клеток очереди >= thr (коридор реально СТОИТ, не течёт).
    // 0 (default) → без гейта (чистый occupancy-metering, как iter1). Env
    // `LORR_EPIBTX_ADMISSION_STUCK_THR=<F>`.
    double   admission_stuck_thr;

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
    // osc_boost_thr / osc_boost_power («пчёлы», идея юзера): агент, который ДВИГАЛСЯ, но
    // HM до цели не снизилась osc_boost_thr раундов подряд (consec_noprogress_per_agent),
    // получает robot_power = max(power, osc_boost_power) → выигрывает push-конфликт и
    // вырывается из кружения. Аналог obj_stuck_flatten, но по ОСЦИЛЛЯЦИИ: ловит
    // движущихся пчёл, у которых consec_wait=0. thr=0 → off (байт-в-байт flagship).
    // Env LORR_EPIBTX_OSC_BOOST_{THR,POWER}.
    uint32_t osc_boost_thr;
    double   osc_boost_power;
    // neargoal_deprio (RANDOM-only): понизить robot_power агентов с HM-dist до цели <= dist
    // множителем factor (после сорта, только для consider()-objective). Тест: снижает ли вес
    // near-goal БЛОКЕРА сверх uniform throughput (vs пересакрифайс). dist=0 → off (байт-в-байт).
    uint32_t neargoal_deprio_dist;
    double   neargoal_deprio_factor;

    // AGENT_WEIGHT_MODEL (задача 24): выделенная persistent-структура, наблюдающая
    // качество движения агента (EMA нормированного HM-dist прогресса за окно) и
    // выдающая множитель robot_power в ОДНОЙ точке (recompute_order_and_power, рядом
    // с PriorityField). Формула: g(r) = clamp(base^(gamma·(0.5 − ema_progress)),
    // cap_lo, cap_hi). gamma=0 → observe/factor не зовутся, вектора пусты → байт-в-байт.
    // ЗНАК gamma — ось эксперимента: >0 «вытащить застрявшего» (плохо идущий тяжелеет),
    // <0 «уступи потоку» (плохо идущий легчает). alpha — EMA-сглаживание; base —
    // амплитуда; cap — анти-feedback. Env LORR_EPIBTX_AWM_{GAMMA,ALPHA,BASE,CAP_LO,CAP_HI}.
    double   awm_gamma;
    double   awm_alpha;
    double   awm_base;
    double   awm_cap_lo;
    double   awm_cap_hi;

    // AGENT_PRIORITY history-boost (delay-based приоритет, литература AD-DRESS /
    // LET-priority). Аккумулирует per-agent историю в AgentWeightModel и множит
    // robot_power в recompute_order_and_power (после AWM). Boost = 1 + Σ λ_i·min(1,
    // signal_i/scale_i). Сигналы: delay_accum (Σ отставания на задаче ≈ len−shortest),
    // elapsed_no_prog (LET aging: тиков без приближения к цели), stuck (consec_wait).
    // Выше boost = хуже ходил → раньше в greedy-order + весомее в LNS-objective. Все
    // λ=0 (default) → observe/boost не зовутся → байт-в-байт flagship. Гейт — те же
    // семейства {SIMPLE,RANDOM,ROOM,MAZE}, что robot_power_exponent (dense-only, не
    // трогает warehouse/iron/eval). Env LORR_EPIBTX_AP_{DELAY,LET,STUCK}_{LAMBDA,SCALE}.
    double   ap_delay_lambda;
    double   ap_delay_scale;
    double   ap_let_lambda;
    double   ap_let_scale;
    double   ap_stuck_lambda;
    double   ap_stuck_scale;

    // AGENT_PRIORITY (опциональный источник robot_power вместо rank-градиента + AWM +
    // history-boost; default OFF — eval #77/#78: fulfill-C −28%, fulfill-A/orz/room-A
    // регресс). Раздаёт priority = dist_lambda·dist_score + stuck_lambda·
    // min(1, LET/stuck_scale). dist_score нормируется по max-HM среди активных:
    // near_high → ближе к завершению = выше; иначе дальше = выше. full_task →
    // расстояние до полного выполнения задачи (сумма оставшихся waypoint-ног),
    // иначе только до текущего таргета. enable=false → откат на прежний
    // robot_power-цикл (A/B). Env LORR_EPIBTX_AGENT_PRIORITY_{ENABLE,DIST_LAMBDA,
    // NEAR_HIGH,FULL_TASK,STUCK_LAMBDA,STUCK_SCALE}.
    bool     agent_priority_enable;
    double   agent_priority_dist_lambda;
    bool     agent_priority_near_high;
    bool     agent_priority_full_task;
    double   agent_priority_stuck_lambda;
    uint32_t agent_priority_stuck_thr;
    double   agent_priority_stuck_scale;

    // TASK 60 (planning-52): multi-component формула веса ПОРЯДКА — аддитивные
    // компоненты ПОВЕРХ rank-градиента (robots[].priority = full-task HM-дистанция →
    // rank уже кодирует близость; новое — анти-старвейшн aging и поле как компонента).
    //   order_stuck_lambda: robot_power += λ·min(1, max(0, consec_wait − thr)/scale) —
    //     застрявший поднимается в порядке НЕПРЕРЫВНО (vs бинарный stuck_flatten=1.0),
    //     rank-градиент прогрессирующих не трогается. λ=0 → off.
    //   order_field_lambda: PriorityField как ПЕРВОКЛАССНАЯ КОМПОНЕНТА формулы
    //     (флаг юзера, задача 60): robot_power += λ·(multiplier − 1) ВМЕСТО
    //     post-множителя apply() (одно место, без двойного счёта). Аддитивная форма
    //     не обнуляется у дальних агентов (у которых rank^exp ≈ 0, а множитель ×100
    //     давал лишь 0.1). PROGRAM-множители большие (intersection default 100) →
    //     λ ~ 0.01-0.1. Режимы decay/EMA/turners_only сохраняются. λ=0 → off
    //     (прежний множитель, байт-в-байт).
    // Env LORR_EPIBTX_ORDER_STUCK_{LAMBDA,THR,SCALE}, LORR_EPIBTX_ORDER_FIELD_LAMBDA.
    double   order_stuck_lambda;
    uint32_t order_stuck_thr;
    double   order_stuck_scale;
    double   order_field_lambda;

    // TASK 60 (planning-52): развязка веса ПОРЯДКА (robot_power — сорты build-order)
    // от веса OBJECTIVE (objective_power — update_score, MT-LNS chain-дельта,
    // weighted_gap destroy-выбора, collide_score_gate). Любая правка приоритета,
    // помогающая порядку, раньше автоматически меняла LNS-цель — так регрессировали
    // AWM/history-boost/AgentPriority (#77 fulfill-C −28%). mode: 0 = objective_power
    // ≡ robot_power (default, байт-в-байт); 1 = uniform 1.0 всем активным (LNS
    // максимизирует ЧИСЛО продвигающихся, порядок остаётся rank-градиентом);
    // 2 = floor max(robot_power, objective_power_floor) — дальнее поле не
    // обнуляется в LNS-цели (гипотеза задачи 58 про dmax-старвейшн). Env
    // LORR_EPIBTX_OBJECTIVE_POWER_{MODE,FLOOR}.
    uint32_t objective_power_mode;
    double   objective_power_floor;

    // TASK 60 (planning-52): multi-component LNS-метрика — взаимные члены по
    // статичному снапшоту pos_to_robot_ ВНУТРИ get_smart_dist_IMPL (post-scale,
    // λ в долях HM-клетки, как momentum/terminal_facing) → телескопируются точно
    // (член — часть значения smart_dist_dp) и ВИДИМЫ MT-LNS-дельте — в отличие от
    // obj_follow/obj_arrive из update_score, до chain_add_path не доходивших.
    //   follow: бонус за вход в клетку same-dir соседа (convoy/«паровозик»);
    //   headon: штраф за вход в клетку ВСТРЕЧНОГО соседа (soft-лобовое, мимо
    //     hard-edge модели);
    //   congestion: штраф за занятые 4-соседи входимых клеток (локальная плотность);
    //   yield: бонус op[0]=FORWARD, освобождающей стартовую клетку, в которую
    //     «хочет» сосед (его forward-клетка = моя стартовая и снижает его HM);
    //   arrive: бонус op, чей endpoint реально доводит до цели (порт OBJ_ARRIVE
    //     в точку, видимую LNS).
    // Все λ=0 (default) → блоки пропущены → байт-в-байт. Env
    // LORR_EPIBTX_MOBJ_{FOLLOW,HEADON,CONGESTION,YIELD,ARRIVE}_LAMBDA.
    double   mobj_follow_lambda;
    double   mobj_headon_lambda;
    double   mobj_congestion_lambda;
    double   mobj_yield_lambda;
    double   mobj_arrive_lambda;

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

// ЕДИНЫЙ ИСТОЧНИК политики «reactive-DHM на этой карте и с какой λ». Возвращает
// эффективную reactive-λ: 0 = DHM выключен на карте, >0 = активен с этой λ (λ
// бакается в heatmap при recompute). Все три гейта DHM зовут ТОЛЬКО эту функцию,
// НЕ инлайнят map-условия — политику меняешь ЗДЕСЬ, не хантишь по коду:
//   - epibtx_score.cpp   (применение dyn при solve),
//   - async_step_planner.cpp (recompute-гейт + bake λ),
//   - executor_dispatch.cpp  (сбор movement-heatmap = вход DHM).
// Гейты сверху добавляют только hard-guard реализации: (partition || !IRON) —
// cell-DHM на iron = OOM (3.4M клеток), допустим лишь partition-DHM.
// Политика (2026-07-04): master-kill dijkstra_lambda<=0 (--dhm DISABLE) → 0
// везде; CITY (bos) → city_lambda (=20, город хочет сильнее warehouse-λ=6:
// bos-ресёрч +6% на djl≈20 vs +4.4% на 6); random_only=false → base-λ на всех
// картах; иначе RANDOM/WAREHOUSE(если warehouse) → base-λ, прочие → 0.
[[nodiscard]] inline double dijkstra_lambda_for_map(const EpibtxConfig &e, MapType map) {
    if (e.dijkstra_lambda <= 0.0) {
        return 0.0;  // глобальный master-kill (--dhm DISABLE / LORR_..._LAMBDA=0)
    }
    if (map == MapType::CITY) {
        return e.dijkstra_city ? e.dijkstra_city_lambda : 0.0;
    }
    if (!e.dijkstra_random_only) {
        return e.dijkstra_lambda;  // явное «DHM на всех картах» (кроме iron-guard в гейте)
    }
    if (map == MapType::RANDOM) {
        return e.dijkstra_lambda;
    }
    if (map == MapType::WAREHOUSE) {
        return e.dijkstra_warehouse ? e.dijkstra_lambda : 0.0;
    }
    return 0.0;  // maze/room/game/bos-без-city/iron: DHM выключен
}

struct PlannerConfig {
    PlannerType   type;
    // Mode определяет КОГДА запускается planner: DEFAULT (bridge раз в
    // comm_time), STEP (executor каждые action_cost тиков), TICK (executor
    // каждый тик). Тип алгоритма — `type` выше. См. enum PlannerMode в
    // solution/src/environment/info.hpp.
    PlannerMode   mode;
    // Lead-time X для PlannerMode::LEAD_STEP: async worker стартует за X тиков
    // до boundary и предсказывает ровно на X вперёд (см. step_lead_ticks в
    // executor_dispatch.cpp; clamp в [0, action_cost]). -1 (default) — не задан →
    // X = action_cost (≡ STEP). В config, а не только env, потому что eval env
    // не передаёт — сабмит LEAD(X) конфигурируется здесь. Env: LORR_STEP_LEAD_TICKS
    // (сильнее kDefaults).
    int           step_lead_ticks;
    EpibtConfig   epibt;
    PepibtxLns2Config pepibtx_lns2;
    EpibtxConfig  epibtx;

    // Phase 3 (задача 59): на обоих planner-swap-сайтах (next_command_micro_planner,
    // launch_async_step_solve_after_guard) перед fill_robots_from_roll поднять стейл
    // idx_next_loc свопнутого снапшота ВВЕРХ до World.crossed_idx (свежий пройденный
    // waypoint), чтобы planner целил ещё не пройденный waypoint (dropoff), а не уже
    // пройденный pickup. Общий helper apply_world_fresh_idx (тот же loop, что Phase-2
    // scheduler.continuous_hard_commit). Автоматически включает world.observe (post-parse
    // dependency в config.cpp). false (default) → helper не зовётся → байт-в-байт flagship.
    // Env: `LORR_PLANNER_FRESH_GOALS`.
    bool fresh_goals;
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

    // Min-over-4-dirs в task_metric-цепочке multi-stop задач: вместо hardcoded
    // dir=0 у источника сегмента брать минимум по 4 ориентациям (dyn_or_hm_from_cell).
    // Убирает систематический перекос стоимости цепочки. Single-stop задачи не
    // задеты (пустая цепочка). 0 (default) = старое поведение, байт-в-байт.
    // Env: `LORR_TOPK_HUNGARIAN_TASK_METRIC_MIN_DIRS`.
    uint32_t task_metric_min_dirs;

    // SJF-вес (occupancy-aware cost, гипотеза №1 strack_research_2026-07-03 §3):
    // get_dist = d2p·source_weight + task_metric·task_metric_weight. Вес >1
    // штрафует ДЛИНУ задачи (плечо pickup→delivery оккупирует агента на весь
    // makespan) → матчер предпочитает короткие задачи → выше оборот пула
    // (surplus reveal=1.5N позволяет выбирать). Разброс длин задач ×6
    // (orz p10=138 / медиана 437 / p90 816). 1 (default) = честный makespan,
    // байт-в-байт. Env: `LORR_TOPK_HUNGARIAN_TASK_METRIC_WEIGHT`.
    uint32_t task_metric_weight;

    // ── Endpoint-load congestion-поле (heatmap-free, S-track-viable) ────────────
    // Per-zone счётчик направленного трафика: в конце update() штампуются все
    // оставшиеся waypoint'ы занятых (is_taken) задач; get_dist добавляет
    // sched_cong_weight·load[zone(первый waypoint кандидата)] к цене пары.
    // Действует в ОБЕИХ ветках (Hungarian и greedy) — единственный congestion-
    // сигнал для инкрементальных назначений (по одному за тик друг друга не
    // видят). 0.0 (default) → поле не строится, cost байт-в-байт.
    // Env: `LORR_TOPK_HUNGARIAN_SCHED_CONG_{WEIGHT,ZONE}`.
    double   sched_cong_weight;
    uint32_t sched_cong_zone;

    // ── Within-solve zone-load (дисперсия mass-assign, greedy-ветка) ────────────
    // solve_greedy_heap после каждого назначения штампует зоны вдоль реального
    // маршрута (HM-gradient walk от робота к первому waypoint'у, шаги ≤ step_cap)
    // и лениво переоценивает кучу (re-push с base + weight·load). Разводит
    // стартовую волну (tick-0 mass-assign) от общих коридоров. Активен только при
    // nearest-first порядке (greedy_regret_order=0). 0.0 (default) = байт-в-байт.
    // Env: `LORR_TOPK_HUNGARIAN_GREEDY_ZONE_{WEIGHT,SIZE,STEP_CAP}`.
    double   greedy_zone_weight;
    uint32_t greedy_zone_size;
    uint32_t greedy_zone_step_cap;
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

    // Congestion-aware objective: к Σ dist добавляется λ·Σ_b block_load[b]², где
    // block_load[b] = число назначений, чей примерный маршрут (block-A* по сетке
    // congestion_block×congestion_block от агента через все waypoints) проходит блок b.
    // Квадрат штрафует скучивание маршрутов → LNS разводит потоки. 0.0 = выкл
    // (байт-в-байт baseline, block-A* не строится). λ>0 форсит sequential lns_loop.
    double   congestion_weight;           // λ (default 0.0 = off)
    uint32_t congestion_block;            // сторона блока в клетках (default 4)
    bool     force_sequential;            // true → всегда sequential lns_loop (для чистого A/B congestion при threads>1)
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

    // One-shot throttle-эксперимент (S-track, задача 49): раздать задачи ВСЕМ
    // free-роботам на ПЕРВОМ solve (без throttle), дальше scheduler ничего не
    // назначает и не реассайнит (update() возвращается сразу) — доделавшие агенты
    // простаивают. Гипотеза: меньше churn/congestion в узких коридорах orz.
    // false (default) → обычное поведение, байт-в-байт. Env: `LORR_SCHEDULER_ONESHOT`.
    bool oneshot = false;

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

    // Anti-thrash гистерезис: минимальный «возраст» задачи (в системных тиках), в
    // течение которого её НЕЛЬЗЯ переназначить у текущего владельца. Это порог на
    // ПРИМЕНЕНИЕ смены (в apply-pass BACKGROUND), а НЕ cost-discount как
    // stability_bonus (тот вычитается из cost всей задачи и монотонно душит
    // throughput вместе с churn — bench6 dense-8 refuted). Задача, полученная
    // < min_hold тиков назад, пинится за владельцем как «слишком молодая» → цель
    // не «дрожит» окно-в-окно (агент успевает поехать к ней, а не разворачиваться).
    // Возраст трекается на main-thread (reassign_thrash_tracker по сменам
    // env->curr_task_schedule). Ортогонален guard (Manhattan-пин близких) и cap
    // (лимит числа reassignable): ловит ДАЛЬНИХ молодых, которых guard пропускает.
    // 0 = выкл (флагман байт-в-байт). Env: `LORR_SCHEDULER_REASSIGN_MIN_HOLD_TICKS`.
    uint32_t reassign_min_hold_ticks;

    // Anti-thrash switch-margin: применять смену задачи, только если новая цель БЛИЖЕ
    // к агенту (по HM, реальный путь) хотя бы на N% чем текущая. Малополезные смены
    // (< N% выигрыша по дистанции) отклоняются — reassign не дёргает агента ради
    // копеечного улучшения. Порог на ПРИМЕНЕНИЕ по величине выигрыша, относительный
    // (масштаб-инвариантный) — НЕ cost-discount в матрице воркера (тот = refuted
    // stability_bonus). Считается на main-thread в apply-pass: HM(agent→cur_wp) vs
    // HM(agent→new_wp) предложенной воркером задачи. 0 = выкл. Разумный диапазон 1-10.
    // Env: `LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT`.
    uint32_t reassign_switch_margin_pct;

    // Warehouse-специфичный switch-margin (map-split по get_map_type()==WAREHOUSE, как
    // *_RANDOM_ONLY наоборот — только крупные warehouse-карты). На WAREHOUSE (fulfill-A/B/C)
    // применяется ЭТО значение вместо общего reassign_switch_margin_pct; на прочих картах
    // gate неактивен → общее поле (0, флагман байт-в-байт). Серверный A/B 2026-07-12
    // (задача 47): fulfill-A +3.5%, fulfill-B +0.9%, thrash −62%, sched_err 326→20, dense
    // нейтрален; margin=5 — максимум на fulfill. 0 → откат к общему полю (reversible).
    // Env: `LORR_SCHEDULER_REASSIGN_SWITCH_MARGIN_PCT_WAREHOUSE`.
    uint32_t reassign_switch_margin_pct_warehouse;

    // Anti-thrash ping-pong guard: не возвращать агента на задачу, которую он держал
    // НЕПОСРЕДСТВЕННО перед текущей (ловит осцилляцию T1→T2→T1, которую margin/min-hold
    // могут пропустить, если T1 реально ближе). false = выкл (байт-в-байт).
    // Env: `LORR_SCHEDULER_REASSIGN_PINGPONG_GUARD`.
    bool reassign_pingpong_guard;

    // Anti-thrash частотный лимит: не более N смен цели за окно
    // reassign_switch_window_ticks тиков на агента (жёсткая страховка от разгона
    // thrash сверх margin+hold). Агент, исчерпавший лимит, замораживается на текущей
    // задаче до конца окна. 0 = выкл. Env: `LORR_SCHEDULER_REASSIGN_MAX_SWITCHES_PER_WINDOW`.
    uint32_t reassign_max_switches_per_window;

    // Окно (системных тиков) для reassign_max_switches_per_window. Активно только при
    // max_switches_per_window>0. Env: `LORR_SCHEDULER_REASSIGN_SWITCH_WINDOW_TICKS`.
    uint32_t reassign_switch_window_ticks;

    // STEP-режим: «растягивать» фоновый шедулер как планер. planner.mode==STEP →
    // бюджет воркера = period·action_time (вместо background_time_limit_ms), и
    // executor на boundary ждёт scheduler-worker (не только планер) до общего
    // дедлайна, чтобы быстрый планер не обрывал окно шедулера. false = текущее
    // поведение. Env: `LORR_SCHEDULER_STEP_STRETCH`.
    bool step_stretch;

    // BACKGROUND continuous: executor на КАЖДОМ boundary (раз в action_cost тиков)
    // публикует свежий снапшот (свежие позиции + task-кэш) фоновому scheduler-воркеру,
    // а schedule_impl (раз в plan-cycle) снапшот НЕ публикует — только забирает latest.
    // Воркер крутится непрерывно на свежих данных → «fps воркера» = 1/solve_time, и к
    // boundary у него готово расписание меньшего лага (вместо ~1 окна). false = текущее
    // (submit раз в cycle из schedule_impl). Env: `LORR_SCHEDULER_CONTINUOUS`.
    bool continuous;

    // continuous v2 (inferred releases): при continuous executor в публикуемом снапшоте
    // помечает освобождёнными (schedule=-1) агентов, чья СВЕЖАЯ позиция == последний
    // waypoint их задачи (завершили мид-окно). Так воркер видит освобождения напрямую,
    // не дожидаясь planner-sync раз в cycle → назначает новую задачу раньше. Требует
    // continuous=true. false = только свежие позиции (v1). Env:
    // `LORR_SCHEDULER_CONTINUOUS_RELEASES`.
    bool continuous_releases;

    // continuous hard-commit (задача 59, Phase 2): в том же continuous-снапшоте (стейл
    // task-кэш) правит idx_next_loc задач агентов, которые по СВЕЖИМ позициям (World-
    // трекер) уже прошли первый waypoint (hard-commit), ВВЕРХ до пройденного индекса.
    // Тогда СУЩЕСТВУЮЩИЙ guard `idx_next_loc>0 → is_taken` (build_straple_task_pool +
    // prepare_robots_and_task_pool) пинит задачу за владельцем → воркер не дёргает уже
    // закоммиченного агента (harness его и так пинит validate_task_assignment — эффект
    // избыточен; меряем остаточную worker-solve-нестабильность / reassign_cap-давление).
    // Значим только при continuous=true И enable_reassign=true (иначе owned-задача уже
    // taken → no-op). Автоматически включает world.observe (post-parse dependency в
    // config.cpp), т.к. коррекция читает World. false (default) → блок не входится,
    // World-хук не зовётся → байт-в-байт flagship. Env: `LORR_SCHEDULER_CONTINUOUS_HARD_COMMIT`.
    bool continuous_hard_commit;

    // Bounded scheduler-wait: executor на boundary ждёт фоновый scheduler-worker до N мс
    // (аналог planner-wait, но для scheduler и с ФИКСИРОВАННЫМ лимитом, не полным окном
    // как step_stretch). Даёт шедулеру доработать на свежем снапшоте → свежее расписание
    // к следующему compute, ценой максимум ~1 потерянного тика (N ≈ action_time). 0 = выкл.
    // Env: `LORR_SCHEDULER_WAIT_MS`.
    int scheduler_wait_ms;

    // BACKGROUND fresh-wait: после submit свежего снапшота ЖДАТЬ (до N мс, но не
    // дольше остатка plan-бюджета минус резерв) завершения воркера, чтобы применить
    // расписание, посчитанное на ЭТОМ снапшоте, а не last-ready с прошлого окна.
    // Убирает структурный лаг BACKGROUND в целое окно (finish задачи → новая цель
    // у планера через ~2.5 окна вместо ~1.5): агент, освободившийся в прошлом окне,
    // получает задачу уже в ТЕКУЩЕМ compute. Плата — блокировка main-потока на
    // ~background_time_limit_ms внутри scheduler->plan(); в STEP/SYNC_STEP планер
    // main-потока no-op (солвы в executor), бюджет окна свободен. Если воркер не
    // успевает к дедлайну — деградация в прежний last-ready (без потери
    // корректности). 0 = выкл (байт-в-байт last-ready).
    // Env: `LORR_SCHEDULER_BG_FRESH_WAIT_MS`.
    int bg_fresh_wait_ms;

    // Бюджет фазы rebuild_dp (мс). Инстанс шедулера персистентен (build-once), dp[r]
    // переживает тики; rebuild_dp каждый тик обновляет строки oldest-first (по
    // timestep_updated) в несколько потоков не дольше этого бюджета — остаток
    // BACKGROUND-бюджета достаётся solve'у; недошедшие строки держат dp прошлого тика
    // (занятые задачи отсеет lazy-skip, новые — глобальный fallback). 300 (default):
    // на крупных картах (fulfill/iron, 10k агентов) rebuild не съедает весь бюджет →
    // solve не голодает (иначе hung_share=0 → метастабильный death-spiral). Где rebuild
    // влезает (< бюджета: orz 150ms) — no-op, все строки пересобраны. 0 = без кэпа.
    // Env: `LORR_SCHEDULER_PERSIST_DP_REBUILD_BUDGET_MS`.
    uint32_t persist_dp_rebuild_budget_ms;

    // Fleet-throttle («disabling agents», Pikachu/WPPL SoCS-2024): держать с
    // задачами не больше ceil(active_fraction·N) роботов; сверх бюджета solve
    // оставляет proposed_schedule=-1 (planner паркует агента без цели). Жадный
    // nearest-first порядок → паркуются самые дальние от задач. Применяется в
    // TOPK_HUNGARIAN_GREEDY (обе ветки + fallback). 1.0 (default) = no-op.
    // ⚠ scheduling-16: механика budget−fixed_taken опровергнута (no-op под
    // reassign, обвал под reassign-off) — см. active_nearest_fraction ниже.
    // Env: `LORR_SCHEDULER_ACTIVE_FRACTION`.
    double active_fraction;

    // Fleet-throttle v2 (nearest-active-set): активный флот ≤ ceil(f·N), причём
    // состав отбирается ЯВНО — (1) владельцы taken-задач (открытые/guard, снять
    // нельзя) и lookahead всегда активны; (2) владельцы reassignable-задач
    // сохраняют активность (anti-flap: парковка = снятие задачи = goal-churn у
    // stock-планера); (3) остаток квоты — БЛИЖАЙШИЕ к задачам новички по
    // dp[r][0] (min cost = d2p·sw + task_metric·tmw). Остальные free-роботы
    // получают -1 и исключаются из матчинга и fallback. Меньше агентов в
    // движении → меньше интерференции в коридорах, планер лучше ведёт
    // оставшихся (Pikachu держал ~2500/4000 на game). Судьба -1-агента зависит
    // от планера: stock (S-track) ведёт его к СТАРТОВОЙ клетке tick-0
    // (dummy_goals), наш EPIBTX (Combined) — target=своя клетка → стоит и
    // уступает push-chain'ом. Отличие от отвергнутой active_fraction: явный
    // отбор по близости + стабильный состав (ротация только по завершению
    // задач), а не срез очереди новых назначений. 1.0 (default) = no-op,
    // байт-в-байт. Env: `LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION`.
    double active_nearest_fraction;

    // Динамический fleet-throttle по stuck-зонам (scheduler-side, S+Combined):
    // шедулер персистентен и трекает стагнацию позиций между вызовами; зона
    // (квадрат throttle_stuck_zone × zone клеток) «плохая», если агентов со
    // стагнацией ≥ throttle_stuck_ticks в ней ≥ throttle_stuck_min. Свободным
    // агентам в плохой зоне задачи НЕ выдаются (парковка -1: на S-track stock-
    // планер уводит их к tick-0 старту — из затора; на Combined наш планер
    // ставит target=своя клетка либо парковка при throttle.parking_retreat).
    // throttle_stuck_park_owners=true дополнительно паркует владельцев
    // reassignable-задач в плохой зоне (их задача уходит другим — «отвести
    // задачи от затора»; работает только при enable_reassign). Работает
    // независимо от active_nearest_fraction и совместно с ним.
    // throttle_stuck_zone=0 (default) → OFF, байт-в-байт.
    // Env: `LORR_SCHEDULER_THROTTLE_STUCK_{ZONE,TICKS,MIN,PARK_OWNERS}`.
    uint32_t throttle_stuck_zone;
    uint32_t throttle_stuck_ticks;
    uint32_t throttle_stuck_min;
    bool     throttle_stuck_park_owners;

    // Spatial-spread active set (throttle-квота active_nearest_fraction<1.0):
    // при выборе, кого из новичков оставить активным сверх owners/lookahead,
    // вместо F·N БЛИЖАЙШИХ (nearest cost) — держать РАЗНЕСЁННЫЙ набор:
    // новички бакетятся по зонам (квадрат spread_active_zone клеток), активными
    // берутся round-robin по зонам (внутри зоны — дешёвые к задаче первыми).
    // Мотив (orz S-track): корридоры безальтернативны, но их МНОГО и параллельны;
    // nearest-квота кучкует активных в немногих коридорах → gridlock. Разнос по
    // зонам загружает разные корридоры параллельно → выше Σ throughput при том же
    // ANF. spread_active_zone=0 (default) → OFF, байт-в-байт (nearest-квота).
    // Env: `LORR_SCHEDULER_SPREAD_ACTIVE_ZONE`.
    uint32_t spread_active_zone;

    // Ключ бакетизации для spatial-spread (действует при spread_active_zone>0):
    // 0 (default) = по зоне ПОЗИЦИИ агента (source); 1 = по зоне ЦЕЛИ ближайшей
    // задачи (destination, task_target[dp[r][0]]); 2 = по паре (source,dest).
    // Мотив: congestion на orz у НАЗНАЧЕНИЙ (congestion_share≈0.98) — разнос active
    // COUNT по коридорам-целям (не cost, как в мёртвом sched_cong) — untried рычаг.
    // Env: `LORR_SCHEDULER_SPREAD_KEY`.
    uint32_t spread_key;

    // Capacity-weighted spatial-spread (при spread_active_zone>0, spread_key=0):
    // квота активных слотов на зону ∝ числу СВОБОДНЫХ клеток зоны (широкие
    // коридоры держат больше активных, wall-зоны ~0). Без веса round-robin даёт
    // равную квоту зонам-стенам и открытым — на orz (9.9% free) это over-allocate
    // в стены. weighted_rank = rank / free_cells[zone] → зона с 2× free-клеток
    // берёт ~2× активных. 1 (on) / 0 (default off, uniform round-robin).
    // Env: `LORR_SCHEDULER_SPREAD_CAPACITY`.
    uint32_t spread_capacity;

    // Corridor-capacity route-load admission (throttle-квота active_nearest_
    // fraction<1.0): при выборе, кого из новичков оставить активным, балансировать
    // нагрузку по КОРРИДОРАМ-сегментам (мосты — UNAVOIDABLE single-lane рёбра,
    // topology::bridge_edges). Каждая клетка размечается id связного сегмента
    // bridge-рёбер; прокси-маршрут новичка (HM-градиент от позиции к цели ближайшей
    // задачи) пересекает набор сегментов. Новичок активируется, только если КАЖДЫЙ
    // сегмент его маршрута нагружен < corridor_cap активными маршрутами (иначе
    // паркуется). Квота та же (ceil(ANF·N)); балансируется лишь ВЫБОР активных.
    // Мотив (orz S-track): spatial-spread разносит по SOURCE-зонам, но агенты из
    // разных зон всё равно воронкой сходятся в один trunk-коридор → gridlock;
    // per-коридорный кап грузит single-lane рёбра равномерно. corridor_cap=0
    // (default) → OFF, байт-в-байт (nearest/spread-квота). Precedence: при
    // corridor_cap>0 ветка вытесняет spread_active_zone.
    // Env: `LORR_SCHEDULER_CORRIDOR_CAP`.
    uint32_t corridor_cap;

    // Вес component-штрафа в get_dist шедулера COMPONENT_TOPK_HUNGARIAN
    // (LORR_SCHEDULER=COMPONENT_TOPK_HUNGARIAN): кандидат (агент, задача)
    // получает + lambda · Σ load(e)/capacity(e) по рёбрам предсказанного пути
    // на нарисованном графе компонент (ComponentField, слой "components"
    // GG-редактора; загрузка поля — shared_env_bridge). load(e) — сколько
    // закоммиченных маршрутов агент+задача проходит через ребро, capacity(e) —
    // ширина контакта компонент в клеточных парах. 0.0 (default) → штраф
    // выключен, COMPONENT_TOPK_HUNGARIAN байт-в-байт TOPK_HUNGARIAN_GREEDY.
    // Env: `LORR_SCHEDULER_COMPONENT_LAMBDA`.
    double component_lambda;

    // Анти-head-on вес COMPONENT_TOPK_HUNGARIAN: нагрузка рёбер графа компонент
    // считается по НАПРАВЛЕНИЯМ; кандидат, чей путь идёт ПРОТИВ закоммиченного
    // потока по ребру, платит component_headon_lambda·load_opp/capacity вместо
    // component_lambda (на single-lane контактах maze встречка = лобовые).
    // 0.0 (default) = off: оба направления по component_lambda (ненаправленная
    // сумма, прежнее поведение). Env: `LORR_SCHEDULER_COMPONENT_HEADON_LAMBDA`.
    double component_headon_lambda;

    // Временные ETA-бакеты COMPONENT_TOPK_HUNGARIAN: нагрузка биннится по хопам
    // пути от текущей позиции агента (бакет = hop/H) — кандидат платит только за
    // нагрузку СВОЕГО бакета («затор будет там и тогда»), а не всю накопленную.
    // 0 (default) = off (один бакет = прежнее поведение).
    // Env: `LORR_SCHEDULER_COMPONENT_TIME_HOPS`.
    uint32_t component_time_hops;

    // Weighted-пути по графу компонент: маршрут кандидата восстанавливается
    // Дейкстрой по графу дверей с РЕАЛЬНЫМИ HM-дистанциями (walls-aware) вместо
    // BFS-хопов. Критично на НЕ-деревьях (room: 16 циклов, обходные пути —
    // планер выбирает по дистанциям); на дереве (maze) путь единственный и
    // совпадает с BFS. true (default). Env: `LORR_SCHEDULER_COMPONENT_WEIGHTED_PATHS`.
    bool component_weighted_paths;

    // S-track per-map профиль scheduler'а (measured best-of-each eval #35 vs #14):
    // fulfill-A/B/C + iron → sync + reassign-off (+ topk sw 1/1/2 на fulfill),
    // остальные карты → BACKGROUND + reassign-on. Таблица —
    // strack_scheduler_override ниже; применение с env-precedence —
    // apply_test_config_overrides (shared_env_bridge.cpp). false (default) =
    // профиль не применяется, combined-track байт-в-байт.
    // Env: `LORR_SCHEDULER_STRACK_PROFILE`.
    bool strack_profile;
};

struct GuidanceConfig {
    GraphGuidanceType type;
};

// Поле per-cell множителей приоритета агентов (PriorityField) — отдельная от
// GraphGuidance структура с зеркальными режимами (env `LORR_PRIORITY_FIELD`,
// benchmark.py `--priority-fields`). ENABLE/FILE читают нарисованный
// guidance_graphs/<map>_priority.txt, затем PRIORITY-блок из ТОГО ЖЕ
// guidance_graphs/<map>.txt (рисуется в GG-редакторе, слой "agent priority");
// явный путь — env LORR_LOAD_PRIORITY_FIELD (уважается во всех режимах, как
// LORR_LOAD_GG). Агент, стоящий в размеченной клетке, получает
// robot_power × multiplier (EPIBTX::recompute_order_and_power → AgentPriority).
// ENABLE (default, 2026-07-10) — файл если нарисован (сейчас только maze),
// иначе программный построитель (= прежний PROGRAM-default): размечает ТОЛЬКО
// WAREHOUSE (fulfill: перекрёстки ×100; флагман A +7.7%/B нейтрал); прочие
// карты — поле пустое, эквивалент DISABLE (флагман там байт-в-байт).
struct PriorityFieldConfig {
    PriorityFieldType type;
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

    // === Flow-gate (idea #1): смягчение priority-reorder в УЗКИХ структурных
    // зонах (warehouse aisle / коридоры), где near-goal-first порядок ломает
    // traffic-flow стокового планера и клогает проходы. Сигнал observable, НЕ
    // map-name: degree(cell) ≤ flow_gate_degree (узкий проход — чистая функция
    // карты) И локальная плотность агентов. В таких зонах dist-член priority
    // ослабляется на flow_gate_strength% → порядок сдвигается к plan/id-order
    // (как starter-FIFO), сохраняя TFOG-flow. На open (degree высокий) — no-op.
    //
    // flow_gate_strength = 0 → ФИЧА ВЫКЛЮЧЕНА (byte-identical). env:
    // LORR_PRIORITY_TPG_FLOW_GATE (strength), _FLOW_DEGREE, _FLOW_RADIUS,
    // _FLOW_OCC_CAP.
    int32_t flow_gate_strength;   // 0 = OFF; 1..100 = % ослабления dist
    int32_t flow_gate_degree;     // degree(cell) ≤ это → "узкий проход"
    int32_t flow_gate_radius;     // радиус occupancy-окна (клетки)
    int32_t flow_gate_occ_cap;    // нормировка локальной плотности

    // === Conditional flow (idea #2): pass-through вне конфликта. Если агент
    // хочет FW и его next_loc СВОБОДЕН (никто там не стоит и он единственный
    // претендент) — dist-член ослабляется на conditional_flow_strength% →
    // агент идёт в plan-order, не near-goal-first. Priority-reorder остаётся
    // в силе только в точках реального затора. conditional_flow_strength = 0 →
    // ВЫКЛ (byte-identical). env: LORR_PRIORITY_TPG_COND_FLOW.
    int32_t conditional_flow_strength; // 0 = OFF; 1..100 = % ослабления dist

    // === EXEC-16: cap для blocked_count в age-члене priority (анти-инфляция:
    // долго-стоящий агент не должен раздувать приоритет неограниченно). При
    // cap>0 используется min(blocked_count, cap). 0 = OFF (unbounded,
    // byte-identical). env LORR_PRIORITY_TPG_BLOCKED_CAP.
    int32_t blocked_cap;
    // === EXEC-17: бонус к priority, если orientation агента указывает в сторону
    // цели (по доминантной оси). Помогает агентам «лицом к цели» проходить
    // раньше в узких местах. 0 = OFF (byte-identical). env
    // LORR_PRIORITY_TPG_ORIENT_BONUS.
    int32_t orient_bonus;
    // === EXEC-37: применять delay-penalty ТОЛЬКО если next_loc агента занят
    // (delayed агент со свободной клеткой впереди не штрафуется — он сможет
    // поехать). false = OFF (штрафуем всегда, byte-identical). env
    // LORR_PRIORITY_TPG_COND_DELAY.
    bool conditional_delay_penalty;

    // === BT-2/3: адаптивный max_passes. Если доля агентов в узких клетках
    // (degree ≤ flow_gate_degree) ≥ adaptive_passes_threshold%, добавляем
    // adaptive_passes_bonus к max_passes на этот тик (больше распутывания
    // локальных блокировок в заторе, без глобального бампа который регрессил
    // fulfill-B). bonus=0 = OFF. env LORR_PRIORITY_TPG_ADAPTIVE_PASSES,
    // LORR_PRIORITY_TPG_ADAPTIVE_THRESH.
    int32_t adaptive_passes_bonus;
    int32_t adaptive_passes_threshold; // %
    // === L4: degree-gated swap-check. Head-on swap-detection ТОЛЬКО на узких
    // клетках (degree ≤ swap_check_degree), где head-on реально вреден; на open
    // выкл (global swap_check там давал −3%). Композится с enable_swap_check
    // (OR). 0 = OFF. env LORR_PRIORITY_TPG_SWAP_DEGREE.
    int32_t swap_check_degree;

    // === completion-proximity bonus: агентам у самой цели (dist ≤ near_goal_dist)
    // даём резкий бонус приоритета — быстрее доставляют задачу → выше throughput.
    // 0 = OFF (byte-identical). env LORR_PRIORITY_TPG_NEAR_GOAL_BONUS,
    // LORR_PRIORITY_TPG_NEAR_GOAL_DIST.
    int32_t near_goal_bonus;
    int32_t near_goal_dist;
    // === EXEC-20: между fixpoint-проходами поднимать ещё-не-обработанных
    // (STOP'нутых в этом проходе) агентов в начало order → второй шанс
    // голодающим раньше. false = OFF (byte-identical). env
    // LORR_PRIORITY_TPG_REPROMOTE.
    bool repromote_stopped;

    // === L3: per-agent congestion window. Агенты в узких клетках (degree ≤
    // flow_gate_degree) стейджат не более congestion_window НОВЫХ действий за
    // раунд (меньше стейла, замороженного в проходах; больше реактивности там,
    // где flow критичен). На open — полный window. 0 = OFF (byte-identical). env
    // LORR_PRIORITY_TPG_CONGESTION_WINDOW.
    int32_t congestion_window;

    // === density-adaptive softening (глобальный сигнал, в отличие от локального
    // flow-gate): если плотность агентов (n·1000/map_cells) ≥ density_threshold
    // (промилле), ослабляем dist-член ВСЕМ агентам на density_soften% — на
    // тотально-плотных картах near-goal-first вреден (orz/bos-класс). 0 = OFF
    // (byte-identical). env LORR_PRIORITY_TPG_DENSITY_SOFTEN,
    // LORR_PRIORITY_TPG_DENSITY_THRESH.
    int32_t density_soften;    // 0 = OFF; 1..100 = % ослабления dist
    int32_t density_threshold; // промилле (n·1000/map_cells)

    // === momentum bonus: агенты «в потоке» (blocked==0 и хотят FW) получают
    // бонус приоритета — поддержать непрерывность движения, меньше stop-start.
    // Антагонист age-члена (тот поднимает застрявших). 0 = OFF (byte-identical).
    // env LORR_PRIORITY_TPG_MOMENTUM_BONUS.
    int32_t momentum_bonus;

    // === jam-avoidance: если впереди агента (его next_loc по front-FW) стоит
    // ЗАСТРЯВШИЙ агент (blocked ≥ jam_avoid_threshold), понижаем приоритет на
    // jam_avoid_penalty — не лезть в затор, дать ему рассосаться (anticipatory
    // congestion avoidance). 0 = OFF (byte-identical). env
    // LORR_PRIORITY_TPG_JAM_AVOID, LORR_PRIORITY_TPG_JAM_THRESH.
    int32_t jam_avoid_penalty;
    int32_t jam_avoid_threshold;

    // === dead-end avoidance: вход FW в тупик/шпору (degree ≤ 1), не являющуюся
    // целью агента → penalty (не загонять себя в угол, где придётся разворот).
    // 0 = OFF (byte-identical). env LORR_PRIORITY_TPG_DEADEND.
    int32_t deadend_penalty;
    // === lookahead-occupancy: penalty пропорционально числу агентов в
    // lookahead_cells клетках впереди по направлению движения (анти-затор-
    // впереди — шире, чем jam-avoidance, который смотрит только на 1 next_loc).
    // 0 = OFF (byte-identical). env LORR_PRIORITY_TPG_LOOKAHEAD_PEN,
    // LORR_PRIORITY_TPG_LOOKAHEAD_CELLS.
    int32_t lookahead_penalty; // penalty за каждого агента впереди
    int32_t lookahead_cells;   // сколько клеток вперёд смотреть

    // === conditional-flow degree-gate (рефайн #2 по семантической верификации):
    // применять conditional pass-through (#2) ТОЛЬКО в узких клетках (degree ≤
    // conditional_flow_degree) — иначе на open next_loc обычно свободен и #2
    // ослабляет near-goal широко → rand-регресс. 0 = без гейта (текущее
    // поведение #2, byte-identical). env LORR_PRIORITY_TPG_COND_FLOW_DEGREE.
    int32_t conditional_flow_degree;

    // === anti-oscillation (#21): если агент вернулся в клетку, где был 2 тика
    // назад (A→B→A ping-pong) — большой priority-penalty, чтобы он уступил и
    // livelock-цикл разорвался. 0 = OFF (byte-identical). env
    // LORR_PRIORITY_TPG_OSC_PENALTY.
    int32_t oscillation_penalty;

    // === disabling-agents на E-track (задача 35): динамическая парковка по
    // stuck-зонам. Executor целей агентов НЕ видит (exec_env без task-info) →
    // единственный доступный сигнал — стагнация позиций: агент «застрял», если
    // location не менялся ≥ park_stuck_ticks тиков; зона (квадрат
    // park_stuck_zone × park_stuck_zone клеток) «плохая», если застрявших в ней
    // ≥ park_stuck_min. Forced STOP получают ТОЛЬКО застрявшие агенты плохой
    // зоны с staged-FW, стоящие вне чужих путей: wanted_cells строится из
    // staged-FW ВСЕХ агентов (не только GO — в плотном заторе wanter сам STOP
    // из-за parked, yield по одним GO давал all-STOP фикспойнт и вечную
    // заморозку карты), не-FW staged (повороты/W) не паркуются (поворот
    // плотности не добавляет, его запрет блокирует объезды). mid-primitive /
    // committed_in_flight не трогаем (тормозить нельзя).
    // park_stuck_zone=0 (default) → OFF, byte-identical.
    // env LORR_PRIORITY_TPG_PARK_STUCK_{ZONE,TICKS,MIN}.
    uint32_t park_stuck_zone;
    uint32_t park_stuck_ticks;
    uint32_t park_stuck_min;

    // === disabling-agents на E-track, вариант «квота по близости к финишу»:
    // каждый тик агенты ранжируются по остаточной дистанции до выполнения
    // задачи (HM-дистанция до первого waypoint env->goal_locations +
    // манхэттен по цепочке остальных; в mode=DEFAULT executor работает на
    // общем SharedEnv и цели ВИДИТ — «exec_env без task-info» относится
    // только к async-STEP), топ ceil(f·N) ближайших ходят, остальные получают
    // forced STOP. Исключения как у park_stuck: committed_in_flight и не-FW
    // staged front не трогаем; плюс транзитивное «толкают — уступи»: цепочка
    // staged-FW от активных сквозь запаркованных размораживается (иначе
    // конвой parked → livelock, урок M5). All-STOP фикспойнт невозможен по
    // построению (активные не паркуются). >= 1.0 (default) → OFF,
    // byte-identical. env LORR_PRIORITY_TPG_PARK_TOP_FRACTION.
    //
    // park_top_hold — пульс живости квоты: parked не дольше hold тиков
    // подряд, затем принудительное окно свободы той же длины (страховка от
    // абсорбирующего фриза: первый orz-свип без транзитивного wanted дал
    // 100% stuck за 500 тиков). 0 (default) = без пульса.
    // env LORR_PRIORITY_TPG_PARK_TOP_HOLD.
    //
    // park_top_stuck — гейт квоты по стагнации: паркуются только агенты
    // bottom-квоты, чья позиция не менялась ≥ park_top_stuck тиков
    // (подавление бесплодных retry; чистая квота ломала координированные
    // потоки stock-планера — orz v2 −43% даже на f=0.9). 0 (default) =
    // чистая квота без гейта. env LORR_PRIORITY_TPG_PARK_TOP_STUCK.
    double park_top_fraction;
    uint32_t park_top_hold;
    uint32_t park_top_stuck;

    // Aisle admission metering (E-track spacing-клапан, задача execution-5):
    // агент, стоящий на ШИРОКОЙ junction-клетке (degree > flow_gate_degree) и
    // собирающийся войти FW в УЗКИЙ aisle (degree <= flow_gate_degree), чей
    // forward-сегмент узких клеток насыщен стоящими телами, получает forced
    // STOP — держится ПОЗАДИ затора на валидной широкой клетке (не парит тело
    // в трубе/на чужой goal, в отличие от park_top_fraction). Локальный
    // наблюдаемый триггер (occupancy сегмента), не глобальный ранг → само-
    // затухает при спаде плотности. aisle_meter_saturation=0 (default) = OFF,
    // byte-identical. env LORR_PRIORITY_TPG_AISLE_METER.
    int32_t aisle_meter_saturation;
    // Сколько узких клеток сканировать вперёд (ёмкость сегмента). env
    // LORR_PRIORITY_TPG_AISLE_METER_LOOKAHEAD.
    int32_t aisle_meter_lookahead;
    // Пульс живости: не держать агента дольше H тиков подряд, затем окно
    // свободы той же длины (0 = без пульса). env
    // LORR_PRIORITY_TPG_AISLE_METER_HOLD.
    int32_t aisle_meter_hold;
    // Глобальный cap: не удерживать больше cap% флота за тик (0 = без капа,
    // анти-cascade). env LORR_PRIORITY_TPG_AISLE_METER_CAP_PCT.
    int32_t aisle_meter_cap_pct;

    // Low-density inverted softening (Рычаг 1, execution-5): на РАЗРЕЖЕННЫХ
    // structured картах (permille агентов <= density_low_thresh) софтить
    // near-goal-first (dist_weight) на density_low_soften%, сдвигая порядок
    // разрешения contention к plan/id-order планера — зеркало density_soften,
    // который бьёт по ВЫСОКОЙ плотности (rand, где near-goal — наш edge).
    // Дефолт 50 = E-track улучшение (2026-07-18: room-A +8.7%, bos +3.2%, orz
    // +1..3.8%, edge rand защищён гейтом 366‰>150, iron no-op). Во флагмане
    // STEP-режим не зовёт executor-policy → no-op там. 0 = OFF byte-identical.
    // env LORR_PRIORITY_TPG_DENSITY_LOW_SOFTEN / _DENSITY_LOW_THRESH.
    int32_t density_low_soften;
    int32_t density_low_thresh;

    // Finalizer priority-order (Рычаг 2, execution-5): predict_resolve финализатор
    // резолвит swept-collision конфликты в порядке приоритета (committed-in-flight,
    // затем near-goal desc) вместо id-order — near-goal агенты выигрывают
    // остаточные конфликты (тот же приоритет, что cell-fixpoint). Результат
    // collision-free при любом порядке (0 новых Invalid). false (default) = id-order
    // byte-identical. env LORR_PRIORITY_TPG_FINALIZER_PRIORITY_ORDER.
    bool finalizer_priority_order;

    // Flow-order precedence gate (Рычаг 3, execution-5): в УЗКИХ клетках
    // (degree <= flow_order_degree) FW разрешён только plan-order-front агенту
    // (кто по плану входит в клетку раньше), как в stock DEFAULT-executor
    // (tpg[next].front()==i) — сохраняет traffic-flow планера в aisle вместо
    // near-goal-reorder-клога. Precedence строится из staged_actions каждый тик.
    // Anti-deadlock: агент, застрявший (blocked) >= flow_order_age тиков, обходит
    // гейт (head-of-line не вечен). flow_order_degree=0 (default) = OFF,
    // byte-identical. env LORR_PRIORITY_TPG_FLOW_ORDER_DEGREE / _FLOW_ORDER_AGE.
    int32_t flow_order_degree;
    int32_t flow_order_age;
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

    // Kind::AgentBall: радиус (в ходах) точной окрестности вокруг агента, которую
    // покрывает backward-Dijkstra от цели. get() внутри шара — точная dist (wall/
    // one-way-aware), вне — Manhattan × max_weight. Радиус должен покрывать горизонт
    // планировщика (op глубины depth=3 + развороты), иначе op-end-кандидаты выпадут
    // из точной зоны и вернётся Manhattan → неконсистентный градиент (корень провала
    // TargetAStar, см. readme/heuristics/results.md §0b). Default 16 (щедрый запас над
    // depth). Больше R → шире точная зона, но дороже Dijkstra (диск ~ dist(agent,target)
    // вокруг цели) и больше памяти на строку. Env: `LORR_HM_AGENT_BALL_RADIUS=<N>`.
    uint32_t agent_ball_radius;

    // Kind::AgentBall: fallback вне шара — BlockPDB-пришивка вместо Manhattan × max_weight.
    // Конструктор AgentBall доп. строит block_dist_ (как Kind::BlockPDB), и get() вне
    // покрытого шара (или из scheduler-BG) возвращает max(manhattan, block_dist) —
    // wall-aware far-field вместо wall-blind Manhattan. Мотивация: на iron near-field шар
    // чинит one-way-танец точной directed-дистанцией, а far-field остаётся точным (block),
    // а не рыхлым (Manhattan). Строит block_dist_ → память как у BlockPDB (~51 GB на iron).
    // Default off (прежнее поведение — Manhattan fallback). Env: `LORR_HM_AGENT_BALL_PDB=1`.
    bool agent_ball_block_fallback;

    // Kind::GoalRows (задача 40, iron-only): точный НАПРАВЛЕННЫЙ per-goal HM.
    // На каждую активную цель агентов — полная per-cell строка ((F+1) × u16 ≈
    // 4.4 МБ на iron): backward-BFS от цели по FW-рёбрам Graph (уважает GG
    // one-way), без ориентации (чистые move-дистанции). Активных целей ≤ числа
    // агентов → ≤44 ГБ строк на iron (RSS ~59 ГБ). Scheduler при этом Kind
    // работает на Manhattan (hm_scheduler_thread guard). DEFAULT TRUE на iron
    // (2026-07-10, planning-40): DISABLE +15.7%, user-GG +19.2% над ClusterPDB.
    // Env: `LORR_HM_GOAL_ROWS=0` — откат на ClusterPDB;
    // `LORR_HM_GOAL_ROWS_FORCE=1` — форс на любой карте (env-only, отладка).
    bool goal_rows;
    // Жёсткий cap числа строк GoalRows (страховка памяти: 16384 × 4.44 МБ ≈ 73 ГБ
    // на iron). Лишние цели одного sync остаются без строки (get() → Manhattan).
    // Env: `LORR_HM_GOAL_ROWS_MAX`.
    uint32_t goal_rows_max;
    // Бюджет (мс) построения новых строк за ОДИН sync_goal_rows — sync идёт на
    // main-потоке внутри AsyncStepPlanner::launch и делит tick-budget с солвером.
    // Не успевшие цели достраиваются следующими sync'ами (ramp-up первых
    // boundary). 0 = без ограничения (только deadline вызывающего).
    // Env: `LORR_HM_GOAL_ROWS_BUILD_MS`.
    uint32_t goal_rows_build_ms;

    // GoalRows-DHM: congestion-режим ВНУТРИ GoalRows (единственная матрица —
    // отдельный DynamicHeuristicMatrix на iron не включается, лишней HM нет).
    // λ>0 → build строк идёт взвешенной Dial-Дейкстрой: cost(FW в клетку c) =
    // 1 + penalty(c), penalty(c) = round(λ · norm(heatmap[c]) · scale), norm =
    // MAXNORM (сигнал/field_max ∈ [0,1]) — та же формула, что у cell-DHM.
    // Активные строки перестраиваются на worker'е батчами (см. refresh_batch),
    // поле следует за заторами. 0 = off → чистый unit-BFS (прежний GoalRows).
    // Env: `LORR_HM_GOAL_ROWS_DHM_LAMBDA`.
    double goal_rows_dhm_lambda;
    // Масштаб penalty (max penalty = round(λ·scale)). Держать λ·scale ≤ ~10:
    // дистанции хранятся в uint16 (max_dist ≈ diameter·(1+λ·scale) должен быть
    // < 65535; на iron diameter ~3.7k → потолок λ·scale ≈ 16; выше — насыщение
    // хвостов). Env: `LORR_HM_GOAL_ROWS_DHM_SCALE`.
    double goal_rows_dhm_scale;
    // Сколько УЖЕ построенных строк пере-строить за один prepare (круговой
    // курсор по активным целям; свежие цели всегда приоритетнее рефреша).
    // Полный цикл обновления поля ≈ rows/batch boundary'ев. 0 = не рефрешить
    // (penalty вшивается только при первом build строки).
    // Env: `LORR_HM_GOAL_ROWS_REFRESH_BATCH`.
    uint32_t goal_rows_refresh_batch;
    // GoalRows-GG: направленный статический режим — build строк идёт взвешенной
    // Dial-Дейкстрой, где cost(FW-ребра сосед→клетка по dir) = вес этого ребра
    // в GG (graph[pos][dir][FORWARD]), а не unit и не congestion. Позволяет
    // МЯГКОЙ направленной GG-разметке (напр. решётка one-way с штрафом 2/3 за ход
    // против полосы) влиять на HM-дистанции на iron, где HM = GoalRows (unit-BFS
    // слеп к весам рёбер). Взаимоисключающ с DHM-режимом (при обоих побеждает GG).
    // Веса рёбер предвычисляются один раз в конструкторе (matrix_size × 4 × u16).
    // Активен только если разметка нетривиальна (max вес ребра > 1). 0 = off.
    // Env: `LORR_HM_GOAL_ROWS_GG_WEIGHTS`.
    bool goal_rows_gg_weights;

    // GoalRows на GAME (orz900d), а не только IRON_HARVEST. Мотивация — память:
    // Precomputed на orz = (F+1)×stride×2B ≈ 74.7 ГБ (F=96603, stride=4F+1) НЕ
    // влезает в 64 ГБ eval-RAM. GoalRows держит per-cell строки только под
    // активные цели (orz 4000 агентов × (F+1)×2B ≈ 193 КБ = ~0.77 ГБ строк) —
    // та же компактная матрица расстояний, что на iron, точная направленная.
    // Гейт в init_hm: goal_rows_game && mt==GAME. DEFAULT TRUE. Откат на
    // Precomputed для A/B (влезает на 128 ГБ сервере): `LORR_HM_GOAL_ROWS_GAME=0`.
    bool goal_rows_game;

    // GoalRows direction-aware (per-node) строки вместо per-cell move-only.
    // Строка = build_row(target) длины stride (4F+1) вместо (F+1): точная
    // НАПРАВЛЕННАЯ ВЗВЕШЕННАЯ дистанция (повороты + GG-веса), как Precomputed,
    // но лениво по активным целям. Нужно orz — game-горлышки, где ориентация
    // критична: per-cell unit-GoalRows дал −93% (555 vs Precomputed 8114), т.к.
    // snake-flow веса + ROTATE-штрафы set_game() выпадают. Гейт по GAME в
    // конструкторе: на iron per-node = stride 8.87M × 2B × 10k ≈ 177 ГБ (НЕ
    // включать!); orz = stride 386K × 2B × 4000 ≈ 3 ГБ. Строится через готовый
    // build_row (backward Dijkstra, one-way/веса-aware). Env:
    // `LORR_HM_GOAL_ROWS_DIRECTED=0/1`.
    bool goal_rows_directed;

    // GoalRows half-решётка (iron, eval-RAM 64 ГБ): per-cell строка хранит
    // дистанции только клеток с чётным (r+c) — память строк ×2 меньше (iron
    // 44 → 22 ГБ, пик RSS ~78 → ~56 ГБ). Сетка двудольна: у нечётной клетки
    // все FW-соседи чётные, её дистанция восстанавливается в get() ТОЧНО
    // (Беллман: min по рёбрам cost + dist соседа, ≤4 загрузки вместо 1).
    // Действует только в per-cell режиме (iron; orz-directed не трогает) и
    // только при goal_rows_dhm_lambda == 0 (penalty-снапшот build'а недоступен
    // lookup'у). DEFAULT TRUE — iron без него = OOM на 64 ГБ eval (сабмит
    // 2026-07-20 упал на 9-м инстансе). Откат/A/B: `LORR_HM_GOAL_ROWS_HALF=0`.
    bool goal_rows_half;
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

// --- Delay-стратегия World::predict(): сколько W-prefix тиков предсказывать
// delayed-агенту (точный остаток delay в рантайме принципиально неизвестен —
// State несёт только бракет [minDelay, maxDelay] + inDelay).
//   PESSIMISTIC — агент стоит дольше горизонта (delay_left = action_cost+1);
//                 прежний дефолт LORR_PREDICT_DELAY_PREFIX=-1.
//   OPTIMISTIC  — delay немедленно снимается (delay_left = 0), агент сразу
//                 доигрывает staged; прежний LORR_PREDICT_DELAY_PREFIX=0.
//   SMART       — условное E[remaining | age]: total~uniform{minDelay..maxDelay},
//                 age = сколько тиков агент УЖЕ в delay (step_delay_age);
//                 прежний LORR_PREDICT_DELAY_PREFIX=-3 (planning-44/#73).
// ---
enum class PredictDelayModel : uint8_t {
    PESSIMISTIC,
    OPTIMISTIC,
    SMART,

    NUM
};

inline std::ostream &operator<<(std::ostream &output, PredictDelayModel value) {
    switch (value) {
    case PredictDelayModel::PESSIMISTIC:
        return output << "PESSIMISTIC";
    case PredictDelayModel::OPTIMISTIC:
        return output << "OPTIMISTIC";
    case PredictDelayModel::SMART:
        return output << "SMART";
    case PredictDelayModel::NUM:
        return output << "NUM";
    }
    return output << "?";
}

// World observe-only трекер (задача 59, Phase 1). observe=true включает per-tick
// наблюдение связки агент↔задача в Executor::next_command (metrics.world для
// офлайн-валидации vs harness js["events"]); default false → байт-в-байт flagship
// (функция не зовётся). Env: LORR_WORLD_OBSERVE.
// full_state=true — дополнительно снимать ПОЛНЫЙ per-tick снимок WorldState (физика
// каждого агента + остаток staged-плана + delay-модель + привязка/waypoint'ы задач;
// substrate предиктора Phase 4, шагается World::predict). Дороже observe
// (копия states+staged на тик) → отдельный гейт; требует observe (форсится в
// config.cpp). Env: LORR_WORLD_FULL_STATE.
//
// Ручки предиктора World::predict() (единый forward-шаг STEP/LEAD_STEP):
//   predict_delay       — delay-стратегия (enum выше). Env: LORR_PREDICT_DELAY_MODEL
//                         (легаси-алиас LORR_PREDICT_DELAY_PREFIX маппится в config.cpp).
//   predict_guard       — реплика head_conflict_guard на КАЖДОМ предсказанном тике
//                         (реальный Executor::next_command гоняет guard каждый тик —
//                         предикт обязан стопать head-on так же). Env: LORR_PREDICT_GUARD.
//   predict_stale_flush — реплика per-tick STALE_FLUSH: отвергнутый оракулом non-W
//                         front → W → съедается, агент идёт дальше по плану.
//                         Env: LORR_PREDICT_STALE_FLUSH.
//   validate            — World::validate() на КАЖДОМ изменении World: вход
//                         предикта + каждый предсказанный тик (World::predict) +
//                         full-state капчер реального тика (observe_tick: свежие
//                         состояния агентов И новые/обновлённые задачи). Проверки:
//                         физика (нет двух агентов в клетке / box-overlap /
//                         head-on-F пар) + задачи (симметрия связки агент↔задача,
//                         crossed_idx/флаги, waypoint'ы в карте). Нарушение →
//                         capped WARN-лог + счётчик metrics.world.validate_failures
//                         (observe-сторона). Env: LORR_WORLD_VALIDATE.
struct WorldConfig {
    bool observe = false;
    bool full_state = false;
    // Дефолт SMART (planning-54, запрос пользователя 2026-07-20): единая delay-стратегия
    // для forward-roll STEP/LEAD_STEP. SMART оценивает остаток delay из бракета
    // [delay_min,delay_max]+age (predict_smart_delay_left) — адаптивно, в отличие от
    // фикс PESSIMISTIC (ac+1) / OPTIMISTIC (0). ⚠ SMART морозит delayed mid-primitive
    // (freeze=true при !=PESSIMISTIC, executor_dispatch.cpp:4557); PESSIMISTIC доигрывал
    // примитив. Прежде откатывался на PESSIMISTIC (#73 fulfill-A/B −3.3%, #78 заморозка
    // −0.177) — валидировать fulfill-A/rand-A (STEP-карты) на регресс. Env
    // LORR_PREDICT_DELAY_MODEL сильнее.
    PredictDelayModel predict_delay = PredictDelayModel::SMART;
    bool predict_guard = true;
    bool predict_stale_flush = true;
    bool validate = true;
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
    // >= 0 → переопределить planner.step_lead_ticks (lead-time X для LEAD_STEP) для
    // этого теста (per-map X). -1 (default) = без override → X из kDefaults (=3).
    // Применяется если LORR_STEP_LEAD_TICKS не задан явно, вместе с planner_mode=
    // LEAD_STEP (кросс-мап свип planning-54: iron/fulfill-B X=2, bos X=1 — STEP-
    // эндпоинт стохастически мёрзнет, mid-X LEAD стабилен; readme/planners/
    // baselines_modes_depth.md). Кламп [0, action_cost] — step_lead_ticks в
    // executor_dispatch.cpp.
    int step_lead_ticks = -1;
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
    // С 2026-07-04 ось не используется ни одним кейсом (orz/bos/fulfill-C
    // сняты) — оставлена как механизм для будущих per-map решений.
    PlannerType planner_type = PlannerType::NUM;
    // >= 0 → переопределить scheduler.active_nearest_fraction для этого теста
    // (fleet-throttle «disabling agents», v2 nearest-active-set). < 0 (default) =
    // без override. Применяется если LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION не
    // задан явно. Per-map: orz (S-track, GAME, 4000 агентов, congestion-bound)
    // хочет 0.35 — держать ≈35% флота активным даёт +50% finished (3358 vs 2228,
    // замер 2026-07-05, orz_throttle_experiments.md). На прочих картах throttle off.
    double active_nearest_fraction = -1.0;
    // > 0 → переопределить planner.epibt.depth для этого теста (per-map depth).
    // 0 (default) = без override. Применяется если LORR_EPIBT_DEPTH не задан явно,
    // ДО ensure_backend→init_operations (operations строятся по этой глубине).
    // rand: d4 (в STEP d4>d3; d5+ коллапс).
    uint32_t epibt_depth = 0;
    // >= 0 → переопределить epibtx.robot_power_exponent (крутизна rank-приоритета).
    // < 0 (default) = без override. Применяется если LORR_EPIBTX_ROBOT_POWER_EXPONENT
    // не задан явно. rand: 1.0 (плоский order, поверх uniform_power).
    double robot_power_exponent = -1.0;
    // >= 0 → переопределить epibtx.inherit_bonus (план-инерция: бонус за prefix-match
    // с унаследованным планом → меньше churn). < 0 (default) = без override.
    // Применяется если LORR_EPIBTX_INHERIT_BONUS не задан явно. room: 24 (см. ниже,
    // 2026-07-13 planning-47: d4+inherit24 на room = room-A +2-4% / room-B +3.5%,
    // 2 прогона; inherit стабилизирует d4 на room-B). maze не выигрывает (деф 4).
    double inherit_bonus = -1.0;
    // 0/1 → переопределить epibtx.obj_uniform_power (вес=1 всем активным →
    // LNS максимизирует ЧИСЛО движущихся). < 0 (default) = без override.
    // Применяется если LORR_EPIBTX_OBJ_UNIFORM_POWER не задан явно. rand: 1.
    int obj_uniform_power = -1;
    // >= 0 → переопределить epibtx.heat_priority_lambda (congestion-aware порядок
    // обработки). < 0 (default) = без override. Применяется если
    // LORR_EPIBTX_HEAT_PRIORITY_LAMBDA не задан явно. rand: 4.0.
    double heat_priority_lambda = -1.0;
    // >= 0 → переопределить epibtx.dist_compress_scale (масштаб log1p-компрессии
    // дистанции). < 0 (default) = без override. Применяется если
    // LORR_EPIBTX_DIST_COMPRESS_SCALE не задан явно. rand: 16.0 (пик, +2.6% vs 12).
    double dist_compress_scale = -1.0;
    // >= 0 → переопределить epibtx.ap_{delay,let,stuck}_lambda (AgentPriority history-
    // boost, delay-based приоритет). < 0 (default) = без override. Применяется если
    // соответствующий LORR_EPIBTX_AP_*_LAMBDA не задан явно. Per-map гейтинг живёт
    // ЗДЕСЬ (планер типа карты не знает): включать на dense-семействах, не на
    // warehouse/iron. 0.0 = член off явно. iter1 (delay) = no-go, пока не включён.
    double ap_delay_lambda = -1.0;
    double ap_let_lambda = -1.0;
    double ap_stuck_lambda = -1.0;
    // > 0 → переопределить scheduler.spread_active_zone для этого теста (spatial-
    // spread active set поверх fleet-throttle). 0 (default) = без override (off).
    // Применяется под track==SCHEDULER если LORR_SCHEDULER_SPREAD_ACTIVE_ZONE не
    // задан явно. Per-map: orz (S-track) хочет 48 — держать активный флот
    // разнесённым по зонам вместо F·N ближайших даёт +9-10% finished (3520→3850,
    // 2-run 2026-07-11, loop_ideas/strack_orz/results.md). Прочие карты — off.
    uint32_t spread_active_zone = 0u;
    // >= 0 → включить TrafficFlow congestion-presence канал для этого теста
    // (presence-density штраф на клетки: избегать реальных скоплений агентов).
    // Ставит tflow_presence+tflow_follow=on и congestion_penalty_lambda=value
    // (reward/penalty=0 — только congestion). maze: 0.25 (2-run maze-A +9.2% /
    // maze-B +12.1%, per-scenario разбор loop_ideas/tflow_fulfill). -1 = не трогать
    // (config-дефолт off). Env LORR_EPIBTX_TFLOW_CONGESTION_PENALTY_LAMBDA сильнее.
    double tflow_congestion_lambda = -1.0;
    // >= 0 → переопределить scheduler.component_lambda (вес component-штрафа
    // COMPONENT_TOPK_HUNGARIAN; no-op при других типах шедулера — дефолты
    // байт-в-байт). < 0 (default) = без override. Применяется если
    // LORR_SCHEDULER_COMPONENT_LAMBDA не задан явно. maze-A/B: 10 (свип
    // maze-ab-sys @eval-ticks+delay20, 2026-07-17: λ-кривая пик λ=10 Σ +1.15%
    // vs 9-sample TOPK-полоса ±0.45%; эффект в maze-B семье +1.6%, maze-A ≈ 0;
    // λ>=60 — ноль/минус: на N=50 большой штраф перебивает дистанцию).
    double component_lambda = -1.0;
    // != NUM → переопределить scheduler.type для этого теста. NUM (default) =
    // без override. Применяется если LORR_SCHEDULER не задан явно. maze-семейство:
    // COMPONENT_TOPK_HUNGARIAN (флаг юзера 2026-07-17) — на картах без
    // нарисованного COMPONENT-поля этот шедулер байт-в-байт TOPK, так что
    // фактическая разница только на maze (поле maze-32-32-2 нарисовано).
    SchedulerType scheduler_type = SchedulerType::NUM;
    // TASK 60 (planning-52): per-map override arrive-бонуса multi-component
    // LNS-метрики (mobj_arrive_lambda — op, чей endpoint реально доводит до цели,
    // получает +λ HM-клеток в smart_dist → LNS ценит ЗАВЕРШЕНИЯ). ⚠ 2026-07-17:
    // λ=0.5 покрыл ВСЕ eval-карты (fulfill-A +5.4%, orz/bos/iron/fulfill-B/dense
    // паритет) → шипнут ГЛОБАЛЬНЫМ дефолтом kDefaults, per-map override здесь
    // избыточен и НЕ ставится. -1 = не трогать. Env LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA
    // сильнее (=0 отключает глобально).
    double mobj_arrive_lambda = -1.0;
};

// Таблица override'ов. [tunnel · simple · maze-A/B/generic · room-A/B/generic]
// → SYNC_STEP: на этих небольших картах async-STEP планирует по
// predicted-состоянию следующего boundary, прогноз промахивается из-за
// симуляторных delays, и синхронный solve на ФАКТИЧЕСКОМ состоянии заметно
// выигрывает по throughput (A/B 2026-06-27: simple +27%, tunnel +10%, maze +7%,
// room +2% на d3; см. solution/readme/planners/depth_mode_matrix_2026-06-27.md).
// rand — ОТДЕЛЬНЫЙ профиль (2026-07-06, см. case RAND): d4 STEP + agent-priority
// knobs (uniform_power/exp1/heat/dist_compress) — не SYNC (на d4 STEP≫SYNC).
// Все крупные карты (orz/bos/fulfill-A/B/C/iron) — на LNS-флагмане БЕЗ override
// (fulfill-C, bos и orz сняты 2026-07-04, см. коммент в default-case; в таблице
// осталась только SYNC-группа малых). planner_mode применяется только если
// planner сейчас в STEP (flagship-дефолт) и LORR_PLANNER_MODE не задан;
// disable_congestion — если LORR_EPIBTX_*_LAMBDA не задан; planner_type — если
// LORR_PLANNER не задан.
constexpr TestConfigOverride test_config_override(TestType test) {
    switch (test) {
        case TestType::TUNNEL:
        case TestType::SIMPLE:
            // simple/tunnel: SYNC_STEP + depth 4. A/B на флагмане PEPIBTX_LNS
            // (2026-07-08, results.md): d4 даёт simple +6.7% / tunnel +11.6% над d3,
            // при том же SYNC. ⚠ d4 НЕ распространять на maze/room — там d4 регрессит
            // (−7.4/−4.6% на LNS, planner-зависимо) → они остаются d3 ниже.
            return TestConfigOverride{.planner_mode = PlannerMode::SYNC_STEP,
                                      .epibt_depth = 4};
        case TestType::MAZE:
            // Generic maze (dev maze-N). COMPONENT-шедулер (λ=300) ВЫРУБЛЕН 2026-07-18
            // (scheduling-23): dev-суита давала Σ +5.68%, но на eval #80 эффект НЕ
            // отделим от шума малых карт + одновременного arrive λ0.5 (maze-A/B
            // −17/−19%), а dev-плюс на eval-плотности N=50 микроскопичен (комментарий
            // MAZE_A/B ниже: Σ +1.15% vs TOPK-полоса ±0.45%) → откат к дефолтному TOPK.
            // Механизм COMPONENT_TOPK_HUNGARIAN остаётся в коде (default-off,
            // env LORR_SCHEDULER=COMPONENT_TOPK_HUNGARIAN включает вручную).
            return TestConfigOverride{.planner_mode = PlannerMode::SYNC_STEP};
        case TestType::ROOM:
            // planner_mode SYNC_STEP (Combined, mode==STEP), depth d3 (дефолт). d4 на
            // флагмане PEPIBTX_LNS регрессит maze/room (−7.4/−4.6%, results.md
            // 2026-07-08) → depth НЕ оверрайдим. Generic room (не A/B S-track
            // сценарии) — S-track throttle off (нет submission-данных).
            return TestConfigOverride{.planner_mode = PlannerMode::SYNC_STEP};
        // S-track fleet-throttle per-map (лучший F из submission-свипа #57–#66,
        // strack_uniform_throttle_sweep.md «наш MAX @F»; гейт track==SCHEDULER).
        // 2026-07-11: гибрид-сабмит — каждой карте её оптимум uniform-F. maze/room —
        // числа крошечные (100–750, 1-сэмпл шумит), impact на Total мал, но выставлен
        // submission-best как запрошено. planner_mode SYNC_STEP сохранён (Combined).
        case TestType::MAZE_A:
            // TrafficFlow congestion-presence λ=1 ТОЛЬКО maze-A: eval-подтверждён #77
            // (192→206 +7.3%, забрали LH). maze-B λ1 убран 2026-07-16 — eval противоречив
            // (#76 −7.8% vs #77 +0.8%); dev maze-N и rand не трогаем (там вредит).
            // COMPONENT-шедулер (λ=10) ВЫРУБЛЕН 2026-07-18 (scheduling-23): eval #80
            // maze-A −17% — не отделим от шума малой карты; откат к дефолтному TOPK.
            return TestConfigOverride{.planner_mode = PlannerMode::SYNC_STEP,
                                      .active_nearest_fraction = 0.8,
                                      .tflow_congestion_lambda = 1.0};
        case TestType::MAZE_B:
            // COMPONENT-шедулер (λ=10) ВЫРУБЛЕН 2026-07-18 (scheduling-23): eval #80
            // maze-B −19% — не отделим от шума малой карты; откат к дефолтному TOPK.
            return TestConfigOverride{.planner_mode = PlannerMode::SYNC_STEP,
                                      .active_nearest_fraction = 0.9};
        case TestType::ROOM_A:
            // 2026-07-13 (planning-47): depth 4 + inherit_bonus 24 на eval-match room
            // = room-A +2-4% / room-B +3.5% (2 прогона, confirm; inherit стабилизирует
            // d4 на room-B). depth4 регрессил room-B в одиночку (−4%), с inherit24 = +3.9%.
            // Гейт: LORR_EPIBT_DEPTH / LORR_EPIBTX_INHERIT_BONUS сильнее (env override).
            // ⚠ SUBMISSION-кандидат, ждёт eval-подтверждения. Откат: убрать 2 поля.
            // TrafficFlow congestion λ2 (dev +9.8% 2-run) убран 2026-07-16: eval #77
            // room-A −11.8% (981→865) — dev-свип не перенёсся.
            // COMPONENT-шедулер (λ=10) ВЫРУБЛЕН 2026-07-18 (scheduling-23): eval #80
            // room-A +4.9% (в шуме малой карты, но room-B −9% на том же рычаге) →
            // вырубаем всё семейство разом для чистого сигнала; откат к дефолтному TOPK.
            return TestConfigOverride{.planner_mode = PlannerMode::SYNC_STEP,
                                      .active_nearest_fraction = 0.8,
                                      .epibt_depth = 4,
                                      .inherit_bonus = 24.0};
        case TestType::ROOM_B:
            // depth4 + inherit_bonus 24 (как room-A). TrafficFlow congestion НЕ ставим:
            // dev-свип показал room-B congestion ВРЕДИТ (λ2 −19%, λ1 −6%, монотонно вниз),
            // в отличие от room-A (+9.8%). Убран 2026-07-15.
            // COMPONENT-шедулер (λ=10) ВЫРУБЛЕН 2026-07-18 (scheduling-23): eval #80
            // room-B −9% — не отделим от шума малой карты; откат к дефолтному TOPK.
            return TestConfigOverride{.planner_mode = PlannerMode::SYNC_STEP,
                                      .active_nearest_fraction = 0.4,
                                      .epibt_depth = 4,
                                      .inherit_bonus = 24.0};
        case TestType::RAND:
            // 2026-07-06 (rand-A свип planner×mode×depth + agent-priority, rand-A{,-2,-3,-4}
            // 10k budget 250 p16t4): флагман PEPIBTX_LNS в STEP на d4 + uniform_power
            // (вес=1) + плоский robot_power_exponent=1 + heat_priority=4 +
            // dist_compress_scale=16 = ~19409 vs прежний d3-SYNC-override 16224 (+19.6%).
            // Знак mode перевернулся: на d4 STEP≫SYNC (SYNC·d4 коллапсит −28%), на d3
            // STEP≈SYNC → уходим на STEP (planner_mode не оверрайдим, flagship STEP).
            // Приоритетные knobs точечно на rand через override (uniform +6.7%, exp1
            // +0.5%, heat +0.7%, dist_compress 12→16 +2.6%); прочие карты не тронуты,
            // LORR_TEST_OVERRIDES=0 → полный откат. Разбор: readme/planners/results.md
            // (rand-A agent-priority), loop_ideas/rand_a_priority/. EPIBTX_LNS был бы
            // +1.45% над PEPIBTX_LNS, но держим единый флагман (no hybrid по map_type).
            // S-track fleet-throttle (гейт track==SCHEDULER). 2026-07-11: submission-
            // best rand-A = 0.8 (uniform-свип #60, 9369 = пик; strack_uniform_throttle_
            // sweep.md). Откат прежнего −5пп-эксперимента (0.55): eval-кривая гладкая,
            // локальные обрывы — артефакт. На S-track применяется только throttle
            // (agent-priority knobs ниже — для Combined-планера, на S-track no-op).
            // arrive λ0.5 (глобал task60) ГЕЙЧЕН НА 0 для rand 2026-07-18 (planning-53):
            // eval #80/#81 rand-A 2 сабмита подряд ~18.5k (18515/18503) при коридоре
            // #74–#79 = 19700–20022; dev RANDOM +0.10% (паритет) на eval НЕ перенёсся →
            // arrive-бонус подозреваем в −7%. mobj_arrive_lambda=0 = откат к до-arrive
            // (ожидание возврат ~19900). Reversible: убрать строку (вернётся глобал 0.5).
            // 2026-07-20 (planning-54, запрос юзера): planner_mode LEAD_STEP + X=4.
            // rand-A ac=5 → X=4 = ближний к STEP лид. Свип SMART (rand-A_2026-07-19):
            // X=4=19377 ≈ X=5 STEP 19048 (budget-bound, паритет в шуме); low-X регрессит
            // (X=1=13848/X=2=12100/X=3=13342, −30%). LEAD X=4 = STEP-эквивалент (не хуже),
            // freeze нет (rand-A не мёрз даже до deadline-фикса). Откат: убрать 2 строки.
            return TestConfigOverride{.planner_mode = PlannerMode::LEAD_STEP,
                                      .step_lead_ticks = 4,
                                      .active_nearest_fraction = 0.8,
                                      .epibt_depth = 4,
                                      .robot_power_exponent = 1.0,
                                      .obj_uniform_power = 1,
                                      .heat_priority_lambda = 4.0,
                                      .dist_compress_scale = 16.0,
                                      .mobj_arrive_lambda = 0.0};
        case TestType::ORZ:
            // S-track fleet-throttle («disabling agents»): держать активным ≈35%
            // флота (остальным free-роботам scheduler выдаёт -1 → stock-планер
            // ведёт их к стартовой клетке, из заторов). orz — GAME-карта, 4000
            // агентов, congestion-bound: свип active_nearest_fraction 2026-07-05
            // (orz_throttle_experiments.md) → пик плато 0.25–0.35 (~3600 finished),
            // override-подтверждение 0.35=3358 vs baseline 1.0=2228 (+50%; single-run
            // на orz шумит ~±10%). Плато широкое → 0.35 надёжен. Свой per-map
            // throttle есть и у fulfill-A (см. ниже); прочие карты — off (не проверено).
            // Явный LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION сильнее override.
            // 2026-07-06: эксперимент −5пп (0.35→0.30, запрос юзера) — в плато 0.25–0.35.
            // 2026-07-11: + spatial-spread active set (spread_active_zone=48): держать
            // активный флот РАЗНЕСЁННЫМ по зонам (round-robin), а не F·N ближайших
            // (кучкуются в немногих коридорах) → грузят разные ПАРАЛЛЕЛЬНЫЕ коридоры
            // безальтернативной game-карты → +9-10% finished (baseline ~3520 → ~3850,
            // 2-run, loop_ideas/strack_orz/results.md; scheduling-21). ЕДИНСТВЕННЫЙ
            // рычаг сверх throttle-потолка (reroute/confinement мертвы — нет объезда).
            // 2026-07-11: throttle 0.30→0.4 (submission-best, uniform-свип пик 5884@0.4;
            // 0.4 в плато 0.25–0.4, spread валидирован на 0.30/0.35 — держится в плато).
            // 2026-07-13: + planner_mode SYNC_STEP (запрос пользователя). ⚠ Ставка:
            // на plain-EPIBTX SYNC давал orz-плюс (#25 SYNC 12015 LH; #31→#32 A/B
            // 8290→8435 +1.7% в шуме; #52 plain+SYNC 11579), НО на LNS-флагмане
            // within-run SYNC был −3% (STEP 5642 > SYNC 5472, 2026-06-28), а на
            // lane-GG mode вообще НЕ мерян (#56 STEP+lane-GG=20899 — рекорд/LH).
            // Наследует flagship PEPIBTX_LNS (planner_type не форсим) → в SYNC бюджет
            // короткий, MT-LNS-луп почти не крутится (как fulfill-C). Требует
            // eval / within-run A/B (STEP vs SYNC на текущем стеке). Откат: убрать
            // planner_mode-строку ниже (orz вернётся на flagship STEP).
            // arrive λ0.5 (глобал task60) ГЕЙЧЕН НА 0 для orz 2026-07-18 (planning-53,
            // гипотеза юзера что arrive вредит orz). ⚠ данные вреда НЕ показывают:
            // task60 dev orz −0.13% (паритет), eval #79→#80 (arrive добавлен) orz +2.5%
            // (19602→20101); просадка #81 orz 17757 = шум отката (orz-конфиг байт-в-байт
            // #80). arrive=паритет → гейт=0 нейтрален (страховка, ~0 потерь). Reversible.
            // 2026-07-20 (planning-54, запрос юзера): SYNC_STEP → LEAD_STEP + X=1.
            // ⚠ Свип SMART (orz_2026-07-20, СТАРАЯ budget-модель): SYNC=8006, X=1=7598
            // (−5% шум), X=2=8326 (+4%), STEP(X=3) мёрз 2225.
            // 2026-07-21 (planning-55, mode/X-свип на deadline-модели): LEAD X=1 ОТКАТАН —
            // на новой модели STEP здоров и лучший (STEP=8270, SYNC=8117 паритет,
            // X=1=7360 −11% vs STEP — худший из здоровых; X=2 = catch-up-класс коллапса,
            // 529 до фикса). Валидация 87a08c00-оверрайдов входила в кампанию с
            // условием «откатить, если не подтвердятся» → флагман STEP (без
            // planner_mode-override).
            return TestConfigOverride{.active_nearest_fraction = 0.4,
                                      .spread_active_zone = 48u,
                                      .mobj_arrive_lambda = 0.0};
        case TestType::FULFILL_A:
            // S-track fleet-throttle: fulfill-A (WAREHOUSE, ~10k агентов) под сток-
            // планером тоже congestion-bound. Свип 2026-07-05
            // (fulfillA_throttle_experiments.md, 2 сэмпла): 0.5 = 6038/6291 vs
            // baseline 1.0=4530 (+36%). ⚠ response-поверхность хаотична: 0.4=516
            // (gridlock −89%), 0.6=2478/4804 (бимодально); 0.5 самосогласован, но
            // knife-edge над обрывом — выбран агрессивный вариант (запрос юзера).
            // Явный LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION сильнее override.
            // 2026-07-11: submission-best 0.6 (uniform-свип пик 12604@0.6, гладкая
            // eval-кривая БЕЗ обрыва: 0.5=12172/0.7=12390).
            // 2026-07-11 (scheduling-22, С КАПОМ rebuild_dp=300): локальный throttle-свип
            // при стабильном шедулере → пик 0.45–0.5 (~6200), монотонный спад к 0.6=5742
            // (Exp1/Exp2). Кап убрал метастабильный коллапс (943), разблокировав
            // безопасный агрессивный throttle. → 0.5 (пик-плато). spread/SJF negative
            // на fulfill-A (open warehouse, assignment уже оптимален). loop_ideas/strack_fulfill/.
            // rebuild_dp cap 300ms — глобальный дефолт (kDefaults); fulfill-A (10k агентов)
            // без него метастабильно коллапсит (943/2928/6106), с ним стабильно ~5960.
            // TrafficFlow congestion-presence λ4 был дефолтом fulfill-A, УБРАН 2026-07-15:
            // +4.3% мерился на бывшем файловом GG + plain EPIBTX (не тот фрейм — флагман
            // теперь программный v2-GG + PEPIBTX_LNS), причём λ4-абсолют оказался ниже
            // TF-off anchor. fulfill-A забанчен на 1.0 (27314) → congestion-риск без
            // апсайда. Держим чистый throttle. Env LORR_..._CONGESTION_LAMBDA сильнее.
            // TASK 60 (2026-07-17): mobj_arrive λ=0.5 (arrive-бонус в LNS-цели,
            // fulfill-A +5.4%) переехал в ГЛОБАЛЬНЫЙ дефолт kDefaults — паритет на
            // всех прочих eval-картах, per-map override здесь стал избыточен.
            return TestConfigOverride{.active_nearest_fraction = 0.5};
        case TestType::FULFILL_B:
            // S-track fleet-throttle: fulfill-B (WAREHOUSE) — как A, congestion-bound
            // под сток-планером. Свип 2026-07-05 (fulfillB_throttle_experiments.md):
            // гладкое плато 0.6–0.8 (~11720–11780) vs baseline 1.0=10037 (+17%),
            // БЕЗ обрыва (0.45=10779 мягкий спад, не gridlock как на A). 0.65 —
            // робастный центр плато. Явный LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION
            // сильнее override. 2026-07-11: submission-best 0.8 (uniform-свип пик
            // 26832@0.8; гладкое плато 0.6–0.8 без обрыва). Откат −5пп (0.60).
            // 2026-07-20 (planning-54): LEAD_STEP X=2 воркараунд STEP-freeze СНЯТ —
            // корень (budget-vs-окно + MT-циклы без deadline-чеков) вылечен
            // deadline-моделью (planning-54/step-deadline-model): STEP ×3 сэмпла
            // 36456/36379/36551, freeze 0/3, block p95≤83ms. Флагман STEP.
            return TestConfigOverride{.active_nearest_fraction = 0.8};
        case TestType::FULFILL_C:
            // Planner: PEPIBTX_LNS (флагман) + SYNC_STEP (per-map, 2026-07-13). Eval A/B
            // #71/#72 (менялся только mode): STEP 9678 → SYNC 11368 (+17.5%). Локальный
            // faithful-стенд (задача 51) воспроизводит знак ТОЛЬКО на distance-based
            // задачах (клоны D1H/D2H: SYNC/STEP 1.14/1.20 при random-контроле 1.06;
            // eval 1.17) → eval fulfill-C = Distance-based task distribution, и SYNC
            // (решение из ФАКТА каждые 10 тиков) бьёт STEP (слепое 10-тиковое окно из
            // предсказания) на быстром обороте errands. 2026-07-13 (запрос
            // пользователя «везде флагманский планер»): planner_type-форс plain
            // EPIBTX СНЯТ — fulfill-C теперь на флагманском PEPIBTX_LNS в SYNC_STEP.
            // ⚠ В SYNC бюджет ~80ms main-thread → MT-LNS-луп почти не крутится:
            // портфель работает как best-of-N постройка + SYNC (прежние +17.5% =
            // 11368 мерян на plain-EPIBTX-SYNC; PEPIBTX_LNS-SYNC на C ещё НЕ мерян —
            // нужен eval, что не хуже 11368). Откат plain-форса: вернуть
            // .planner_type = PlannerType::EPIBTX в return ниже.
            // Env-пины LORR_PLANNER / LORR_PLANNER_MODE сильнее (см. apply_test_config_overrides).
            // См. solution/loop_ideas/fulfill_c_delay/2026-07-13_taskdist_stand.md.
            //
            // S-track fleet-throttle: fulfill-C (WAREHOUSE, plan_budget 3000ms). Свип
            // 2026-07-05 (other_maps_throttle_experiments.md): пик 0.65=3281 /
            // 0.6=3217-3447 vs baseline 1.0=1885 (+74%). ⚠ РЕЗКИЙ обрыв: 0.55=146
            // (gridlock −92%). 0.65 выбран как пик с запасом (0.6 ещё жив, обрыв
            // только на 0.55). Явный LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION сильнее.
            // 2026-07-11: submission-best 0.5 (uniform-свип пик 8979@0.5; eval-кривая
            // ГЛАДКАЯ 0.5=8979/0.6=8960 — локальный «0.55=146 обрыв» = НЕ single-sample
            // артефакт, а метастабильный rebuild-death-spiral: fulfill-C = 10000 агентов
            // на ТОЙ ЖЕ warehouse-карте, что fulfill-A → тот же коллапс (rebuild_dp
            // съедает весь 1000ms-бюджет → hung_share=0 → 943-класс). rebuild_dp cap
            // 300ms — глобальный дефолт (kDefaults) → solve ≥700ms → стабильно (убирает
            // «обрыв»). Throttle 0.5 = submission-best (8979@0.5, оптимум 0.5-0.6).
            //
            // 2026-07-17: SYNC_STEP + throttle 0.5 → LEAD_STEP(X=3), throttle СНЯТ.
            // Probe-свип ветки fulfill-C (readme/problem/fulfill_c_probe_results.md,
            // exit≈finished/100): plain EPIBTX X-свип пик X=3 ≈ 19200; флагман
            // PEPIBTX_LNS + LEAD_STEP свип — пик X=3 ≈ 20800 (+75.8% vs SYNC-флагман
            // #75 = 11829, +8.3% vs plain X=3). LNS проваливался на малом окне
            // (X=1 коллапс, X=2 −8.7%), но при lead≥3 портфель успевает построиться
            // и обгоняет plain. LEAD-режим глобально NEGATIVE → включается ТОЛЬКО
            // здесь, per-test на C. X=3 берётся из kDefaults.planner.step_lead_ticks.
            // Throttle убран: лучший probe-конфиг (20800) мерян БЕЗ throttle.
            // Откат: return {.planner_mode = SYNC_STEP, .active_nearest_fraction = 0.5}.
            return TestConfigOverride{.planner_mode = PlannerMode::LEAD_STEP};
        case TestType::IRON:
            // S-track fleet-throttle: iron (IRON_HARVEST). Свип 2026-07-05
            // (other_maps_throttle_experiments.md): гладкое плато 0.5–0.6
            // (6124/6121) vs baseline 1.0=3903 (+57%), монотонный рост от 0.8, БЕЗ
            // обрыва. 0.6 = измеренный пик с запасом. Явный
            // LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION сильнее override.
            // 2026-07-11: submission-best 0.5 (uniform-свип пик 20159@0.5; плато 0.5–0.6).
            // Откат −5пп (0.55) — в том же плато.
            // 2026-07-20 (planning-54): LEAD_STEP X=2 воркараунд STEP-freeze СНЯТ —
            // корень вылечен deadline-моделью (см. FULFILL_B); iron STEP валидирован
            // на стенде (freeze 0/2). Флагман STEP.
            return TestConfigOverride{.active_nearest_fraction = 0.5};
        case TestType::BOS:
            // S-track fleet-throttle: bos (CITY). Свип 2026-07-05
            // (other_maps_throttle_experiments.md): гладкий пик 0.9=10097 vs
            // baseline 1.0=8875 (+13.8%), мягкий спад к 0.5. City менее
            // congestion-чувствительна (мягкий throttle). Явный
            // LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION сильнее override.
            // 2026-07-06: эксперимент −5пп (0.9→0.85, запрос юзера) — мягкий спад.
            // 2026-07-15: + TrafficFlow congestion-presence λ=1 (cross-map свип: bos +1.9%
            // 2-run вне шума; λ2 пик +2.3% но 1-run; loop_ideas/tflow_field_sweep/cross_map_results.md).
            // 2026-07-20 (planning-54): deadline-модель вылечила STEP-freeze (bos STEP
            // ×2 = 16711/16658, freeze 0/2). Флагман STEP был восстановлен, затем по
            // запросу юзера возвращён LEAD_STEP + X=2 (по данным СТАРОЙ budget-модели:
            // X=1=16730 ≈ X=2=16672 ≈ STEP ~16.7k).
            // 2026-07-20 (planning-55, mode/X-свип на deadline-модели): LEAD X=2 ОТКАТАН —
            // X=period−1 на deadline-модели систематически коллапсит на больших картах
            // (bos 10997, dead_frac=1/3 — dead-тик каждый период — vs STEP-якоря 16.7k;
            // тот же коллапс fulfill-B X=2 17986). X=1=16742 = паритет со STEP (+0.3%,
            // шум) — оснований для override нет → флагман STEP.
            return TestConfigOverride{.active_nearest_fraction = 0.85,
                                      .tflow_congestion_lambda = 1.0};
        case TestType::UNDEFINED:
        case TestType::NUM:
            // Без override — kDefaults-флагман (PEPIBTX_LNS+ALNS, STEP).
            // FULFILL_C снят 2026-07-04 (запрос юзера): «plain > LNS на C» был
            // артефактом ошибочной атрибуции («#47=13047» на деле #44 при
            // SYNC-гейте той эпохи); замер planner×mode при DHM on:
            // PEPIBTX_LNS+ALNS STEP 12277 > plain 11280 (+8.8%). [⚠ вывод
            // «SYNC_STEP на C не добавлять» ОПРОВЕРГНУТ eval #71/#72 (+17.5%)
            // и faithful-стендом (distance-based задачи, задача 51) —
            // FULFILL_C-override возвращён 2026-07-13, см. case FULFILL_C;
            // замеры 2026-07-04 были на random-задачах = не тот тест.]
            // BOS снят 2026-07-04 (запрос юзера): plain-vs-
            // флагман для bos на новом коде НЕ мерился (⚠ прежний LH #54
            // bos=13057 взят на plain-override; основание «plain +11%» — eval
            // #50→#52 против СТАРОГО флагмана EPIBTX_LNS d3). ORZ снят
            // 2026-07-04 (запрос юзера) — ⚠ САМОЕ РИСКОВОЕ снятие: у orz-
            // override были прямые замеры (SYNC +8% vs STEP 2026-06-28; plain
            // #25=12015 🏆LH vs LNS~7900; #50→#52 orz 7928→11579 +46%), все —
            // против старого флагмана; на новом (PEPIBTX_LNS+ALNS) orz не
            // мерился. DHM на orz по-прежнему off по map-гейтам
            // (dijkstra=RANDOM+WAREHOUSE, stuck=RANDOM; orz=GAME), но явной
            // страховки disable_congestion больше нет — при флипе гейтов orz
            // получит DHM (−61% в замерах 2026-06-28). fulfill-A/B/iron на
            // флагмане всегда (fulfill-B #48=72729 🏆LH vs plain 58877; iron —
            // запрос юзера 2026-06-29). См. readme/planners/results.md,
            // секции 2026-07-04 fulfill-C.
            return TestConfigOverride{};
    }
    return TestConfigOverride{};
}

// --- S-track per-map профиль scheduler'а (гейт: scheduler.strack_profile).
//
// Measured-основа — eval #35 (BG+reassign) vs #14 (sync, reassign-off), 2026-06-11:
// BG+reassign лучше на 7 картах (orz +13%, bos/rand-A/room/maze +3..6%), хуже на
// всех трёх fulfill (−14/−26/−21%: reassign-churn целей, который stock fixed-goal
// PIBT не переваривает); iron flat. source_weight: 2026-07-11 kDefaults=1 на всех
// картах (запрос юзера «sw=1 везде»); прежние per-map override'ы (fulfill-A/B=1,
// fulfill-C=2) сняты. Сентинелы «не трогать»: mode=NUM,
// reassign=-1, topk_source_weight=0. Применение с env-precedence (явные
// LORR_SCHEDULER_MODE / LORR_SCHEDULER_REASSIGN / LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT
// сильнее профиля) — shared_env_bridge.cpp::apply_test_config_overrides.
struct StrackSchedulerOverride {
    SchedulerMode mode = SchedulerMode::NUM;
    int8_t reassign = -1;
    uint32_t topk_source_weight = 0;
};

constexpr StrackSchedulerOverride strack_scheduler_override(TestType test) {
    switch (test) {
        case TestType::FULFILL_A:
        case TestType::FULFILL_B:
        case TestType::FULFILL_C:
            return StrackSchedulerOverride{.mode = SchedulerMode::DEFAULT, .reassign = 0};
        case TestType::IRON:
            return StrackSchedulerOverride{.mode = SchedulerMode::DEFAULT, .reassign = 0};
        case TestType::ORZ:
        case TestType::BOS:
        case TestType::RAND:
        case TestType::ROOM_A:
        case TestType::ROOM_B:
        case TestType::ROOM:
        case TestType::MAZE_A:
        case TestType::MAZE_B:
        case TestType::MAZE:
        case TestType::SIMPLE:
        case TestType::TUNNEL:
            return StrackSchedulerOverride{.mode = SchedulerMode::BACKGROUND, .reassign = 1};
        case TestType::UNDEFINED:
        case TestType::NUM:
            return StrackSchedulerOverride{};
    }
    return StrackSchedulerOverride{};
}

// --- Общие ручки disabling-agents (задачи 26/35), разделяемые треками. ---
// Per-track механика — в своих секциях: scheduler.active_nearest_fraction /
// scheduler.throttle_stuck_* (S+Combined, парковка через -1),
// planner.epibtx.throttle_* (Combined planner-side, подмена цели),
// executor.priority_tpg.park_stuck_* (E-track, forced STOP + yield).
struct ThrottleConfig {
    // Минимальный parking-score клетки для ParkingField (environment/
    // parking_field.hpp): 3 — только тупики; 2 (default) — тупики + углы;
    // 1 — также клетки у стен в открытых местах (orz-комнаты).
    // Env: `LORR_THROTTLE_PARKING_MIN_SCORE`.
    uint32_t parking_min_score;

    // Retreat-цель для агентов БЕЗ задачи в НАШИХ планерах (bridge
    // fill_robots_from_roll): вместо target=своя клетка (стоит на месте)
    // target=ближайшая парковка ParkingField (уходит в угол/тупик, не в
    // проход). Влияет на Combined при scheduler-side парковке (-1) и на
    // любых беззадачных агентов. false (default) → target=своя клетка,
    // байт-в-байт. Env: `LORR_THROTTLE_PARKING_RETREAT`.
    bool parking_retreat;
};

// Соревновательный трек, под который собран бинарник. Определяет, какие
// подсистемы «наши», а какие сервер форсит stock'ом, и переключает связку
// planner/scheduler/executor/guidance одним значением (см. apply_track_profile):
//   COMBINED  — наш полный пайплайн (kDefaults-флагман: planner PEPIBTX_LNS/STEP,
//               scheduler TOPK BACKGROUND+reassign, executor PRIORITY_TPG, GG ENABLE).
//   SCHEDULER — S-track: сервер форсит stock planner/executor/Entry, живёт только
//               наш scheduler. Профиль: planner/mode DEFAULT, guidance DISABLE,
//               executor DEFAULT; scheduler остаётся наш + per-map fleet-throttle
//               (active_nearest_fraction из test_config_override).
//   EXECUTOR  — E-track: сервер форсит stock planner/scheduler, живёт только наш
//               executor. Профиль: planner/mode DEFAULT, scheduler DEFAULT,
//               guidance DISABLE, executor PRIORITY_TPG.
// Дефолт — COMBINED. Собирая S-/E-track сабмит: ставь track здесь (или env
// LORR_TRACK=SCHEDULER|EXECUTOR локально). Явные LORR_PLANNER/LORR_SCHEDULER/…
// сильнее профиля (парсятся после apply_track_profile).
enum class Track : uint8_t { COMBINED = 0, SCHEDULER = 1, EXECUTOR = 2 };

[[nodiscard]] inline const char *track_to_string(Track track) {
    switch (track) {
        case Track::COMBINED: {
            return "COMBINED";
        }
        case Track::SCHEDULER: {
            return "SCHEDULER";
        }
        case Track::EXECUTOR: {
            return "EXECUTOR";
        }
    }
    return "COMBINED";
}

[[nodiscard]] inline Track string_to_track(const std::string &value) {
    if (value == "SCHEDULER") {
        return Track::SCHEDULER;
    }
    if (value == "EXECUTOR") {
        return Track::EXECUTOR;
    }
    return Track::COMBINED;
}

struct Config {
    PlannerConfig         planner;
    SchedulerConfig       scheduler;
    GuidanceConfig        guidance;
    PriorityFieldConfig   priority_field;
    ExecutorConfig        executor;
    HeuristicMatrixConfig heuristic_matrix;
    ThrottleConfig        throttle;
    TestsConfig           tests;
    WorldConfig           world;

    // Соревновательный трек (см. enum Track выше). Переключает связку
    // planner/scheduler/executor/guidance через apply_track_profile и гейтит
    // S-track fleet-throttle (active_nearest_fraction применяется только при
    // track==SCHEDULER). Дефолт COMBINED. Env: `LORR_TRACK`.
    Track track;

    uint32_t threads;
};

// Применяет профиль трека к config: переводит planner/scheduler/executor/guidance
// в связку выбранного трека (см. enum Track). Вызывается в build_from_env сразу
// после `cfg = kDefaults` и до парсинга индивидуальных LORR_* — поэтому явный env
// (LORR_PLANNER и т.п.) переопределяет профиль. COMBINED — no-op (kDefaults уже
// флагман).
inline void apply_track_profile(Config &cfg) {
    switch (cfg.track) {
        case Track::COMBINED: {
            break;
        }
        case Track::SCHEDULER: {
            cfg.planner.type  = PlannerType::DEFAULT;
            cfg.planner.mode  = PlannerMode::DEFAULT;
            cfg.guidance.type = GraphGuidanceType::DISABLE;
            cfg.executor.type = ExecutorType::DEFAULT;
            break;
        }
        case Track::EXECUTOR: {
            cfg.planner.type   = PlannerType::DEFAULT;
            cfg.planner.mode   = PlannerMode::DEFAULT;
            cfg.scheduler.type = SchedulerType::DEFAULT;
            cfg.scheduler.mode = SchedulerMode::DEFAULT;
            cfg.guidance.type  = GraphGuidanceType::DISABLE;
            cfg.executor.type  = ExecutorType::PRIORITY_TPG;
            break;
        }
    }
}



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
                // 2026-07-03: EPIBTX_LNS → PEPIBTX_LNS (planning-33, запрос пользователя):
                //   ST-construct + MT-LNS воркеры с ALNS-операторами (pepibtx_lns2.alns).
                //   vs EPIBTX_LNS same-run: dense p16t4 Σ +1.53% (102362→103928, все
                //   группы + кроме room −1% шум); vs same-build ALNS-off: fulfill-A
                //   +1.41%, fulfill-B +0.94%. При threads<=1 сам падает в EPIBTX_LNS.
                //   ⚠ iron/orz с MT-LNS не бенчены (RAM-модель безопасна: overlay без
                //   копий used-таблиц). Откат: =EPIBTX_LNS.
                // 2026-07-12: PEPIBTX_LNS → EPIBTX (plain, #71 submit), затем на ветке
                //   planning-38 ВЕРНУТ PEPIBTX_LNS (LNS +4.16% на orz). 2026-07-13 при
                //   merge planning-38→main оставлен PLAIN EPIBTX (#71 submit) по решению
                //   пользователя — planning-38 внёс только TrafficFlow-viz (default-off),
                //   флип флагмана откачен. Откат в LNS: =PEPIBTX_LNS.
                // 2026-07-13: EPIBTX → PEPIBTX_LNS — возврат флагманского портфеля
                //   best-of-N + MT-LNS на ВСЕ карты (запрос пользователя: «везде
                //   флагманский планер», вкл. fulfill-C — planner_type-форс plain
                //   на C снят, см. case FULFILL_C). Откат в plain: =EPIBTX.
                .type  = PlannerType::PEPIBTX_LNS,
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
                .mode  = PlannerMode::STEP,
                // LEAD_STEP lead X: -1 = не задан → action_cost (≡ STEP). Актуален
                // только при mode/override = LEAD_STEP (см. поле в PlannerConfig).
                // 2026-07-17: X=3 — задаёт lead для FULFILL_C (единственная карта с
                // LEAD_STEP override, см. test_config_override). Прочие карты в
                // STEP/SYNC_STEP/DEFAULT это поле не читают → глобальный =3 их не
                // затрагивает. Пик probe-свипа (fulfill_c_probe_results.md, X=3 ≈
                // 20800). env LORR_STEP_LEAD_TICKS сильнее (на eval env нет → пин здесь).
                .step_lead_ticks = 3,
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
                        .tflow_presence          = false,
                        .tflow_presence_decay    = 0.95,
                        .tflow_presence_radius   = 2,
                        .tflow_presence_falloff  = 0.5,
                        .tflow_presence_deposit  = 1.0,
                        .tflow_presence_weight   = 0.2,
                        .tflow_build_traffic           = false,
                        .tflow_traffic_weight          = 0.0,
                        .tflow_traffic_penalty_lambda  = 0.0,
                        .tflow_frank_wolfe             = false,
                        .tflow_bad                     = false,
                        .tflow_bad_decay               = 0.95,
                        .tflow_bad_radius              = 2,
                        .tflow_bad_falloff             = 0.5,
                        .tflow_bad_deposit             = 1.0,
                        .tflow_bad_weight              = 0.0,
                        .tflow_bad_penalty_lambda      = 0.0,
                        .tflow_congestion_exclude_random = false,
                        .tflow_dump              = true,
                        .tflow_presence_rebuild_cap = 0,
                        .tflow_dump_field        = true,
                        // EPIBTX multi-dependency backtracking (порт EPIBT5).
                        // Default OFF — flagship baseline неизменён.
                        .multi_conflict          = false,
                        .multi_max_deps          = 4,
                        .multi_max_attempts      = 32,
                },
                .pepibtx_lns2 = {
                        // 0 = унаследовать config.threads (см. докстроку поля).
                        // Shared-main модель: worker'ы НЕ копируют
                        // used_pos/used_edge (память O(K × N) на
                        // visited-массивы + overlay ~192KB на worker).
                        // Капа воркеров нет (K = threads_; ≤1 → single-thread).
                        .threads = 0,
                        .alns = true,
                        .st_construct = true,
                },
                .epibtx = {
                        // Delay handling: forced WAIT + stuck-F спецветка.
                        // Single-run fulfill-A показал регрессию ~−1.8%
                        // net (см. solution/readme/planners/epibtx/epibtx_delay.md).
                        // Default false до 3-run median validation.
                        .enable_delay_handling = false,
                        // delay_wait_prefix X=0 → байт-в-байт flagship (in_delay
                        // агент планирует движение свободно). X>=1 форсит W-префикс
                        // + добавляет WCF/WRF для доворота (см. декларацию).
                        .delay_wait_prefix = 0,
                        // Adaptive per-agent delay W-prefix (см. декларацию поля).
                        // Default false → флагман байт-в-байт.
                        .delay_wait_prefix_adaptive = false,
                        // Research: разрешить trailing-turn операции (CWW/CCW/RRW/FRR/
                        // FCW) — снять правило 1 в verify_operation. Default false →
                        // байт-в-байт flagship. Env LORR_EPIBTX_ALLOW_TRAILING_TURNS.
                        .allow_trailing_turns = false,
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
                        // planning-39: hit-tail оценка — исследуемый дефолт ветки =
                        // 4 (next-wp penalty-only + at-goal promotion). Флагман
                        // PEPIBTX_LNS dense 5-run avg +0.92%, simple-1 +16%, big
                        // нейтрал; mode2-reward давал score-инфляцию (maze −12.7).
                        // A/B через LORR_EPIBTX_HIT_TAIL_MODE (0 = старый flagship).
                        .hit_tail_mode     = 4u,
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
                        // bos DHM-ресёрч 2026-07-04 (readme/heuristics/dhm_where/):
                        // DHM на CITY (bos) +6% на флагмане PEPIBTX_LNS (16039 vs
                        // 15142). CITY хочет λ=20 (плато 16-30), не warehouse-λ=6.
                        // Гейт CITY-only → maze/room/game не затронуты. Откат: city=false.
                        .dijkstra_city            = true,
                        .dijkstra_city_lambda     = 20.0,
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
                        .dijkstra_anticipatory_source      = 0u,
                        // Static congestion-HM (heatmap→GG→single-HM): default-off
                        // (lambda=0 → bake no-op, flagship байт-в-байт). Two-pass
                        // через LORR_HM_CONGESTION_DUMP/LOAD. cap=8 держит uint16-HM.
                        .hm_congestion_lambda     = 0.0,
                        .hm_congestion_scale      = 4.0,
                        .hm_congestion_cap        = 8u,
                        .hm_congestion_dump_every = 200u,
                        // Dynamic GG (направленный LTM/TFOG-слой): default-off (все
                        // λ=0 → сбор/пересборка/чтение не зовутся, flagship
                        // байт-в-байт). Свип env'ом на random: USAGE {0.5,1,2},
                        // CONTRA {1,2,4}, ANTICIPATORY {1,2}, SCALE 8, CAP {0,16}.
                        .dyn_gg_usage_lambda        = 0.0,
                        .dyn_gg_contra_lambda       = 0.0,
                        .dyn_gg_anticipatory_lambda = 0.0,
                        .dyn_gg_scale               = 8.0,
                        .dyn_gg_decay               = 0.98,
                        .dyn_gg_cap                 = 0u,
                        .dyn_gg_recompute_every     = 1u,
                        .dyn_gg_random_only         = true,
                        .dyn_gg_warehouse           = false,
                        .dijkstra_use_dyn_gg        = false,
                        // Heat-priority (динамический приоритет из heatmap):
                        // default-off (λ=0 → ветка не исполняется).
                        .heat_priority_lambda       = 0.0,
                        .heat_priority_random_only  = true,
                        // planning-34: mult 100 + decay 0.5 — валидировано на
                        // fulfill-A/B (A +3.3%, B +0.9% vs mult 10); инертно при
                        // priority_field=DISABLE (флагман байт-в-байт).
                        .priority_field_decay       = 0.5,
                        .priority_field_boost_ema   = false,
                        .priority_field_turners_only = false,
                        .priority_base_next_wp      = false,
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
                        // Research: убрать `−desired` тай-брейк из smart_dist. Default
                        // false → байт-в-байт flagship. Env LORR_EPIBTX_DROP_DESIRED_TIEBREAK.
                        .drop_desired_tiebreak = false,
                        // planning-39: op-type-neutral ordering операций (research).
                        // Default off → байт-в-байт flagship. Env LORR_EPIBTX_OP_TYPE_NEUTRAL.
                        .op_type_neutral = false,
                        // planning-39: штраф leading-rotate ops (анти-осцилляция).
                        // Default 0 → байт-в-байт flagship. Env LORR_EPIBTX_LEADING_ROTATE_PENALTY.
                        .leading_rotate_penalty = 0.0,
                        // #3 preorient-to-goal: штраф стоячему повороту НЕ к цели.
                        // Default 0 → off. Env LORR_EPIBTX_PREORIENT_PENALTY.
                        .preorient_penalty = 0.0,
                        // planning-39: momentum-бонус forward-в-текущем-направлении (корневой
                        // фикс axis-tie). Default 0 → байт-в-байт. Env LORR_EPIBTX_MOMENTUM_BONUS.
                        .momentum_bonus = 0.0,
                        // planning-39: terminal-facing бонус (детерм. axis-commit по доминирующей
                        // оси). Default 0 → байт-в-байт. Env LORR_EPIBTX_TERMINAL_FACING_BONUS.
                        .terminal_facing_bonus = 0.0,
                        // planning-39 exp-2: profile-комбайнеры в base (Δ-массив прогресса).
                        // Default off → байт-в-байт. Env LORR_EPIBTX_OBJ_PROFILE_MODE/BETA/KAPPA.
                        .obj_profile_mode = 0u,
                        .obj_profile_beta = 1u,
                        .obj_profile_kappa = 1u,
                        // op-inheritance (plan inertia): warm-start prefix-scoring-bias
                        // к плану прошлого boundary. ⬆ 2026-06-12 ВКЛ для сабмита #1
                        // (EPIBTX non-LNS + dijkstra + наследование). Откат: =false.
                        .op_inherit = true,
                        // 2026-07-13 (planning-47): 4 → 24 ГЛОБАЛЬНЫЙ дефолт. inherit_bonus 24
                        // (сильнее план-инерция → меньше churn) помог на PEPIBTX_LNS: room-A +4.9%/
                        // room-B +2.5% (2 прогона, + d4), maze-A +3.7%, fulfill-A +2.9% (1-run каждый).
                        // ⚠ крупные карты (orz/iron/bos/fulfill-C/rand) с 24 НЕ перемеряны — при
                        // регрессе там вернуть 4 глобально + оставить per-map override. Откат: =4.0.
                        .inherit_bonus = 24.0,
                        // Reservation model: 0 = per-depth (flagship), 1 = per-tick
                        // uniform-Δ (legacy), 2 = tick-true (W=1 тик, фаза, tail-hold).
                        // Default 0 → байт-в-байт flagship. Env LORR_EPIBTX_RESERVATION_MODE.
                        .reservation_mode = 0,
                        // Запас прочности tick-true: клетка держится +L тиков после
                        // ухода (см. декларацию). Env LORR_EPIBTX_TICKTRUE_RELEASE_LAG.
                        .ticktrue_release_lag = 0,
                        // Tail-hold в единицах action_cost; huge = до конца горизонта.
                        // Env LORR_EPIBTX_TICKTRUE_TAIL_AC.
                        .ticktrue_tail_ac = 1e9,
                        // Ведущие W tick-true: 1 = правда, action_cost = оконное
                        // ожидание. Env LORR_EPIBTX_TICKTRUE_LEADW_TICKS.
                        .ticktrue_leadw_ticks = 1,
                        // Source-hold F-хода: true = честный (тюрьмит хэндоффы),
                        // false = только назначения (амортизатор ActionModel
                        // поглощает перекрытия). Env LORR_EPIBTX_TICKTRUE_SRC_HOLD.
                        .ticktrue_src_hold = true,
                        // F-ход резервирует A→B + B→A(swap) + перп-выезд из B
                        // (mask 51 = 0b110011): убрана перп-пара въезда в A → +12% throughput
                        // (малые) vs прежняя модель «все 6» (mask 63). Env LORR_EPIBTX_F_EDGE_MASK.
                        .f_edge_mask = 51u,
                        .f_edge_mask_junction = 51u,
                        .f_edge_mask_dense = 51u,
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
                        // PLANNER-THROTTLE (Combined planner-side disabling
                        // agents): 1.0 = OFF байт-в-байт. Свип fraction
                        // {1.0,0.9,0.8,0.7,0.5} × retreat {0,1} × scale {1.0,0.0}.
                        .throttle_fraction     = 1.0,
                        .throttle_power_scale  = 1.0,
                        .throttle_retreat      = false,
                        // Все нижеследующие OBJ_*/BLOCK_PENALTY/SCORE_GATE/CHAIN_*/
                        // STUCK_*/phase/диагностика — default-off (или unlimited),
                        // т.е. байт-в-байт flagship. Включаются env'ом.
                        .block_penalty_lambda     = 0.0,
                        .block_penalty_min_my_pri = 0u,
                        .block_penalty_mode       = 0u,
                        .hindrance_lambda         = 0.0,
                        .hindrance_tiebreak       = false,
                        .admission_lambda         = 0.0,
                        .admission_thr            = 3u,
                        .admission_window         = 8u,
                        .admission_stuck_thr      = 0.0,
                        .obj_path_progress_lambda      = 0.0,
                        .obj_path_progress_random_only = false,
                        .obj_follow_lambda             = 0.0,
                        .obj_follow_samedir            = true,
                        .obj_follow_room_only          = false,
                        .obj_arrive_bonus              = 0.0,
                        .obj_uniform_power             = false,
                        .obj_uniform_power_random_only = false,
                        .obj_power_floor               = 0.0,
                        // infinity-кампания 2026-07-10: anneal-свипы шли при
                        // random_only=true (нож действовал ТОЛЬКО на rand: там
                        // +0.14/+0.41% = шум; не-rand дельты свипов — межармовый
                        // разброс байт-идентичных конфигов). Не тестирован глобально;
                        // для ретеста сначала LORR_EPIBTX_LNS_ANNEAL_TOL_RANDOM_ONLY=0.
                        .lns_anneal_tol                = 0.0,
                        .lns_anneal_tol_random_only    = true,
                        .obj_stuck_flatten_thr         = 0u,
                        .obj_stuck_flatten_random_only = false,
                        .osc_boost_thr                 = 0u,
                        .osc_boost_power               = 1.0,
                        .neargoal_deprio_dist          = 0u,
                        .neargoal_deprio_factor        = 1.0,
                        .awm_gamma                     = 0.0,
                        .awm_alpha                     = 0.2,
                        .awm_base                      = 4.0,
                        .awm_cap_lo                    = 0.25,
                        .awm_cap_hi                    = 4.0,
                        .ap_delay_lambda               = 0.0,
                        .ap_delay_scale                = 100.0,
                        .ap_let_lambda                 = 0.0,
                        .ap_let_scale                  = 50.0,
                        .ap_stuck_lambda               = 0.0,
                        .ap_stuck_scale                = 30.0,
                        .agent_priority_enable         = false,
                        .agent_priority_dist_lambda    = 1.0,
                        .agent_priority_near_high       = true,
                        .agent_priority_full_task       = false,
                        .agent_priority_stuck_lambda    = 0.0,
                        .agent_priority_stuck_thr       = 5u,
                        .agent_priority_stuck_scale     = 10.0,
                        .order_stuck_lambda             = 0.0,
                        .order_stuck_thr                = 5u,
                        .order_stuck_scale              = 20.0,
                        .order_field_lambda             = 0.0,
                        .objective_power_mode           = 0u,
                        .objective_power_floor          = 0.2,
                        .mobj_follow_lambda             = 0.0,
                        .mobj_headon_lambda             = 0.0,
                        .mobj_congestion_lambda         = 0.0,
                        .mobj_yield_lambda              = 0.0,
                        // TASK 60 (planning-52, 2026-07-17): arrive-бонус ГЛОБАЛЬНЫМ
                        // дефолтом. Полное покрытие eval-карт (флагман PEPIBTX_LNS,
                        // env-свип 0 vs 0.5): fulfill-A +5.4% (3 замера, вне шума),
                        // dense +0.4% (MAZE +3.1%), fulfill-B −0.16%, orz −0.13%,
                        // bos +0.23%, iron +0.10% — плюс на warehouse, паритет везде,
                        // регрессий нет. fulfill-C локально не гоняем (протокол) —
                        // warehouse-родня A/B, ожидание нейтрал+; риск-заметка в PR.
                        // Env LORR_EPIBTX_MOBJ_ARRIVE_LAMBDA сильнее (=0 отключает).
                        .mobj_arrive_lambda             = 0.5,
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
                // Phase-3 fresh-goals коррекция стейл-idx на planner-сайтах (задача 59).
                // default-off → apply_world_fresh_idx не зовётся, world.observe остаётся
                // off → байт-в-байт flagship. Env: LORR_PLANNER_FRESH_GOALS.
                .fresh_goals = false,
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
                .type   = SchedulerType::TOPK_HUNGARIAN_GREEDY,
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
                        // 2026-07-11: sw 5→1 (запрос юзера) → eval #69 ПОДТВЕРДИЛ
                        // регресс (−6996 tasks / −0.114 vs #68, 0 LH; sw=1 ≡ #51).
                        // 2026-07-13: sw 1→5 — возврат к флагману #68 (собираем самое
                        // мощное; sw=1 дважды регресс #51/#69). Откат: =1.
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
                        // Congestion/дисперсия-рычаги S-track ресёрча 2026-07-02 —
                        // все default-off (0 → байт-в-байт baseline).
                        .task_metric_min_dirs = 0u,
                        // SJF-вес длины задачи (occupancy-aware). 1 = честный
                        // makespan, байт-в-байт. Свип {1,2,4,8}.
                        .task_metric_weight   = 1u,
                        .sched_cong_weight    = 0.0,
                        .sched_cong_zone      = 16u,
                        .greedy_zone_weight   = 0.0,
                        .greedy_zone_size     = 8u,
                        .greedy_zone_step_cap = 64u,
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
                        .congestion_weight           = 0.0,
                        .congestion_block            = 4,
                        .force_sequential            = false,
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
                // Anti-thrash рычаги (задача 47) — все OFF байт-в-байт, свипаемые:
                //   min_hold {5,10,20,30} — cooldown по времени;
                //   switch_margin_pct {1,2,3,5} — порог на выигрыш смены (HM %);
                //   pingpong_guard — блок возврата на предыдущую задачу;
                //   max_switches_per_window/window {0}/{50} — частотный лимит смен.
                .reassign_min_hold_ticks = 0u,
                .reassign_switch_margin_pct = 0u,
                .reassign_switch_margin_pct_warehouse = 5u,
                .reassign_pingpong_guard = false,
                .reassign_max_switches_per_window = 0u,
                .reassign_switch_window_ticks = 50u,
                .step_stretch = false,
                .continuous = true,
                .continuous_releases = false,
                // Phase-2 hard-commit коррекция стейл-idx (задача 59). default-off →
                // блок не входится, world.observe остаётся off → байт-в-байт flagship.
                .continuous_hard_commit = false,
                .scheduler_wait_ms = 0,
                .bg_fresh_wait_ms = 0,
                // Глобальный бюджет rebuild_dp = 300ms. rebuild_dp обновляет dp[r]
                // самых давно-обновлённых агентов (сортировка по timestep_updated) в
                // несколько потоков; недошедшие строки держат dp с прошлого тика
                // (инстанс шедулера персистентен). Бюджет режет дедлайн rebuild, чтобы
                // остаток BACKGROUND-бюджета (1000ms) достался solve'у. Где rebuild
                // влезает (< 300ms: orz 150 / fulfill-B 76 / bos 10) — no-op,
                // все строки всё равно пересобраны. Где не влезает (fulfill-A/C, 10k
                // агентов) — solve не голодает → нет метастабильного death-spiral
                // (943 → стабильно ~6000). 0 = без капа (rebuild может съесть весь
                // бюджет → solve стартует с get_now()>=end_time → hung_share=0).
                .persist_dp_rebuild_budget_ms = 300,
                // Fleet-throttle и S-track профиль — default-off (no-op).
                .active_fraction = 1.0,
                // Fleet-throttle v2 (nearest-active-set). 1.0 = no-op байт-в-байт.
                // Свип {1.0, 0.9, 0.8, 0.7, 0.625, 0.5} на orz/room/maze первым.
                .active_nearest_fraction = 1.0,
                // Динамический throttle по stuck-зонам. zone=0 = OFF байт-в-байт.
                // Свип zone {8,16} × ticks {6,12} × min {4,8} на orz.
                .throttle_stuck_zone = 0u,
                .throttle_stuck_ticks = 8u,
                .throttle_stuck_min = 6u,
                .throttle_stuck_park_owners = false,
                // Spatial-spread active set. zone=0 = OFF байт-в-байт (nearest-квота).
                .spread_active_zone = 0u,
                .spread_key = 0u,
                .spread_capacity = 0u,
                // Corridor-capacity route-load admission. cap=0 = OFF байт-в-байт.
                // Свип cap {1,2,3,4} на orz поверх ANF-throttle (spread выключить).
                .corridor_cap = 0u,
                // Component-штраф COMPONENT_TOPK_HUNGARIAN. 0.0 = OFF байт-в-байт.
                .component_lambda = 0.0,
                .component_headon_lambda = 0.0,
                .component_time_hops = 0u,
                .component_weighted_paths = true,
                .strack_profile = false,
        },
        .guidance = {
                // S-track: GG=DISABLE. Наш scheduler (TOPK_HUNGARIAN_GREEDY) читает
                // только HM, GraphGuidance не использует → ENABLE бесполезен и лишь
                // тратит препроцесс/память. Combined-флагман был ENABLE.
                // COMBINED-track (2026-06-11): GG=ENABLE (EPIBTX использует GraphGuidance
                // для priority sort + heuristic lifting; dijkstra build_row тоже GG-aware).
                .type = GraphGuidanceType::ENABLE,
        },
        .priority_field = {
                // ENABLE (2026-07-10): нарисованный guidance_graphs/<map>_priority.txt
                // если есть (сейчас только maze: 30 клеток ×10, на dev в пределах
                // шума — см. todo/48, проверить на тест-системе), иначе программный
                // построитель = прежний PROGRAM-default (planning-34): разметка
                // ТОЛЬКО WAREHOUSE (перекрёстки ×100 + зонные T-junctions ×100
                // с 2026-07-10 решением пользователя (2 прогона = шум, финал за
                // eval) + AgentPriority decay 0.5, флагман PEPIBTX_LNS fulfill-A
                // +7.7%, B нейтрал; vstrip/link/tunnel/near мерены и выключены —
                // см. priority_field.cpp); прочие карты — поле пустое ≡ DISABLE.
                .type = PriorityFieldType::ENABLE,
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
                        // ⚠ ОТКАЧЕНО 2→4→2 (2026-06-30, ПО EVAL-ДАННЫМ). Локально mp4
                        // давал +7.29% на dense (MSEPIBTX+TOPK+GG ENABLE, mode=DEFAULT),
                        // НО на E-track eval #53(mp4)=4.243 vs #42(mp2)=4.351 = РЕГРЕСС
                        // −1136 tasks/−0.11. Не перенёсся: dev-фрейм (MSEPIBTX/TOPK/GG-ON,
                        // фикс. window) ≠ E-track (stock TFOG/scheduler, GG OFF, per-map
                        // window 4-11). На коротко-window fulfill-B (window=4) mp4 = −6.6%.
                        // Источник истины = eval-данные → дефолт = 2 (#42). Свипать только
                        // в РЕАЛЬНОМ E-track-фрейме. env LORR_PRIORITY_TPG_MAX_PASSES.
                        .max_passes        = 2,
                        // 3-run sweep на 16 картах: Manhattan total=35273
                        // vs HM total=35032 (-0.7%). HM регрессирует на
                        // simple-7 (-46%), maze-B (-11%), rand-A (-5%);
                        // выигрывает только на rand-D (+6%). В priority sort
                        // относительная упорядоченность важнее абсолютной
                        // correctness расстояния — Manhattan стабильнее.
                        .use_hm_distance   = true, // но человек поставил true, так как это выглядит правильнее
                        .chain_bonus       = 0,
                        .random_tie_break  = false,
                        // Idea #1 flow-gate: OFF (strength=0 → byte-identical).
                        .flow_gate_strength        = 0,
                        .flow_gate_degree          = 2,
                        .flow_gate_radius          = 1,
                        .flow_gate_occ_cap         = 4,
                        // Idea #2 conditional flow: OFF (strength=0).
                        .conditional_flow_strength = 0,
                        // EXEC-16/17/37 priority-term рычаги: все OFF.
                        .blocked_cap               = 0,
                        .orient_bonus              = 0,
                        .conditional_delay_penalty = false,
                        // BT-2/3 adaptive passes + L4 degree-swap: все OFF.
                        .adaptive_passes_bonus      = 0,
                        .adaptive_passes_threshold  = 40,
                        .swap_check_degree          = 0,
                        // near-goal bonus + EXEC-20 re-promote: все OFF.
                        .near_goal_bonus            = 0,
                        .near_goal_dist             = 3,
                        .repromote_stopped          = false,
                        // L3 congestion window: OFF.
                        .congestion_window          = 0,
                        // density-adaptive softening: OFF.
                        .density_soften             = 0,
                        .density_threshold          = 100,
                        // momentum bonus: OFF.
                        .momentum_bonus             = 0,
                        // jam-avoidance: OFF.
                        .jam_avoid_penalty          = 0,
                        .jam_avoid_threshold        = 5,
                        // dead-end + lookahead-occupancy: OFF.
                        .deadend_penalty            = 0,
                        .lookahead_penalty          = 0,
                        .lookahead_cells            = 3,
                        // conditional-flow degree-gate: 0 = без гейта.
                        .conditional_flow_degree    = 0,
                        // anti-oscillation: OFF.
                        .oscillation_penalty        = 0,
                        // E-track disabling agents (park по stuck-зонам):
                        // zone=0 = OFF байт-в-байт. Свип zone {8,16} ×
                        // ticks {6,12} × min {4,8}.
                        .park_stuck_zone            = 0u,
                        .park_stuck_ticks           = 8u,
                        .park_stuck_min             = 6u,
                        // E-track disabling agents (квота по близости к
                        // финишу): 1.0 = OFF байт-в-байт; hold=0 = без
                        // пульса живости.
                        .park_top_fraction          = 1.0,
                        .park_top_hold              = 0u,
                        .park_top_stuck             = 0u,
                        .aisle_meter_saturation     = 0,
                        .aisle_meter_lookahead      = 6,
                        .aisle_meter_hold           = 0,
                        .aisle_meter_cap_pct        = 0,
                        .density_low_soften         = 50,
                        .density_low_thresh         = 150,
                        .finalizer_priority_order   = false,
                        .flow_order_degree          = 0,
                        .flow_order_age             = 8,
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
                .agent_ball_radius        = 16,
                .agent_ball_block_fallback = false,
                // ДЕФОЛТ iron с 2026-07-10 (planning-40, решение юзера): точный
                // направленный per-goal HM вместо ClusterPDB. Матрица: DISABLE
                // +15.7% (21181 vs 18312), user-GG +19.2% (21837), one-way
                // полосы ×28. Гейт iron-only в init_hm; прочие карты не затронуты.
                // Откат: LORR_HM_GOAL_ROWS=0 → ClusterPDB c10 как раньше.
                .goal_rows                = true,
                .goal_rows_max            = 16384,
                .goal_rows_build_ms       = 1500,
                .goal_rows_dhm_lambda     = 0.0,
                .goal_rows_dhm_scale      = 1.0,
                .goal_rows_refresh_batch  = 64,
                .goal_rows_gg_weights     = false,
                // orz900d: GoalRows вместо Precomputed (74.7 ГБ → ~3 ГБ строк),
                // не влезает в 64 ГБ eval-RAM. Откат: LORR_HM_GOAL_ROWS_GAME=0.
                .goal_rows_game           = true,
                // orz900d: per-node direction-aware строки (гейт GAME в ctor;
                // iron остаётся per-cell). Откат: LORR_HM_GOAL_ROWS_DIRECTED=0.
                .goal_rows_directed       = true,
                // iron: половинные строки (чётные (r+c) клетки + точное Беллман-
                // восстановление) — 44 → 22 ГБ строк под 64 ГБ eval-RAM (сабмит
                // 2026-07-20 OOM). Гейт per-cell && dhm_lambda==0 в ctor — orz
                // (directed) не затронут. Откат: LORR_HM_GOAL_ROWS_HALF=0.
                .goal_rows_half           = true,
        },
        .throttle = {
                // ParkingField: 2 = тупики + углы; retreat OFF → беззадачные
                // стоят на своей клетке (прежнее поведение, байт-в-байт).
                .parking_min_score = 2u,
                .parking_retreat   = false,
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
        // World observe-only трекер (задача 59, Phase 1): default OFF → байт-в-байт
        // flagship. Включается LORR_WORLD_OBSERVE=1 для валидационных прогонов.
        .world = {
                .observe = false,
                .full_state = false,
        },
        // COMBINED = наш полный пайплайн (kDefaults planner=PEPIBTX_LNS). Для
        // S-track сабмита ставь Track::SCHEDULER (профиль переведёт planner→DEFAULT
        // и включит per-map throttle); для E-track — Track::EXECUTOR. См. enum Track.
        .track = Track::COMBINED,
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

// Per-test переопределение planner.epibt.depth (per-map depth override): мутирует
// config.planner.epibt.depth ДО ensure_backend→init_operations (operations строятся
// по этой глубине). Та же дисциплина — ровно один раз из apply_test_config_overrides.
void set_epibt_depth(uint32_t depth);
void set_step_lead_ticks(int ticks);
void set_epibtx_inherit_bonus(double bonus);

// Per-test переопределение приоритетных/objective knobs EPIBTX (per-map tuning):
// мутируют config.planner.epibtx.* ДО первого solve; читаются solver'ом каждый solve.
// Та же дисциплина — ровно один раз из apply_test_config_overrides; env-precedence на
// вызывающей стороне (явный LORR_EPIBTX_* сильнее таблицы).
void set_epibtx_robot_power_exponent(double exponent);
void set_epibtx_obj_uniform_power(bool enable);
void set_epibtx_heat_priority_lambda(double lambda);
void set_epibtx_dist_compress_scale(double scale);
void set_epibtx_ap_delay_lambda(double lambda);
void set_epibtx_ap_let_lambda(double lambda);
void set_epibtx_ap_stuck_lambda(double lambda);
void set_epibtx_tflow_congestion(double lambda);
void set_epibtx_mobj_arrive_lambda(double lambda);

// S-track per-map профиль scheduler'а (см. config::strack_scheduler_override):
// правки mode / enable_reassign / topk source_weight по test_type. Та же
// дисциплина, что set_planner_mode — ровно один раз из apply_test_config_overrides
// ДО первого scheduler-вызова; env-precedence — на вызывающей стороне.
void set_scheduler_mode(SchedulerMode mode);
void set_scheduler_reassign(bool enable);
void set_topk_source_weight(uint32_t source_weight);
// Per-map fleet-throttle («disabling agents»): override scheduler.active_nearest_
// fraction по test_type (см. config::test_config_override, case ORZ). Та же
// дисциплина — ровно один раз из apply_test_config_overrides; env-precedence на
// вызывающей стороне (LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION сильнее).
void set_scheduler_active_nearest_fraction(double fraction);

// Per-map spatial-spread active set: override scheduler.spread_active_zone по
// test_type (см. config::test_config_override, case ORZ). Env-precedence на
// вызывающей стороне (LORR_SCHEDULER_SPREAD_ACTIVE_ZONE сильнее).
void set_scheduler_spread_active_zone(uint32_t zone);
void set_scheduler_component_lambda(double lambda);
void set_scheduler_type(SchedulerType type);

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

#include <planner/epibtx/epibtx_internal.hpp>

namespace straple {

int64_t EPIBTX::get_smart_dist_IMPL(uint32_t r, uint32_t desired) const {
    if (robots[r].is_disable()) {
        return desired;
    }

    const auto &path = op_nodes_path(r, desired);

    const uint32_t target = robots[r].target;
    const auto &cfg_epibt = get_config().planner.epibt;
    const auto &cfg_epibtx = get_config().planner.epibtx;
    const uint32_t depth = cfg_epibt.depth;

    const uint32_t dist_hm = get_hm().get(path.back(), target);

    // ── TrafficFlow guide ────────────────────────────────────────────────
    // Универсальный env-тумблер `tflow_guide` (default OFF → байт-в-байт
    // flagship; единый flagship на все карты, без map-type диспатча). compute()
    // триггерится в async_step_planner перед EPIBTX::solve → читаем через
    // is_ready(). Формула — `tflow_guide_mode` (env LORR_EPIBTX_TFLOW_GUIDE_MODE):
    //   0 ADDITIVE:  dist += λ·(via − HM) — штраф за удаление от guide-ribbon, HM backbone.
    //   1 REPLACE:   base = via — ribbon-distance первичная эвристика (как DEFAULT
    //                get_dist_2_path: PIBT идёт по guide). Fallback HM если via невалиден.
    //   2 ALIGNMENT: dist -= λ·alignment_score (слабый, bounded op-len).
    // via = get_dist_via_path: min "войти в end_node, затем к target вдоль
    // paths_[r]" (via >= HM). Замена HM на via — это #21-механизм, под env-sweep.
    const bool tflow_on = cfg_epibt.tflow_guide && get_traffic_flow().is_ready();
    const uint32_t tflow_mode = cfg_epibt.tflow_guide_mode;
    uint32_t tflow_via = HeuristicMatrix::kInvalidDist;
    if (tflow_on && (tflow_mode == 0u || tflow_mode == 1u)) {
        tflow_via = get_traffic_flow().get_dist_via_path(r, path.back(), target);
    }

    int64_t base = static_cast<int64_t>(dist_hm);
    if (tflow_on && tflow_mode == 1u && tflow_via != HeuristicMatrix::kInvalidDist) {
        base = static_cast<int64_t>(tflow_via);  // REPLACE: ribbon как первичная эвристика
    }
    // ── DynamicHeuristicMatrix (congestion-Дейкстра) ─────────────────────────
    // dyn = congestion-взвешенная дистанция end-node → target (Дейкстра по heatmap,
    // считается на worker'е). Применение по dijkstra_apply_mode:
    //   0 REPLACE (default): base = dyn (ИДЁТ через concave-компрессию ниже → на
    //     RANDOM congestion раздавливается log1p для дальних — потолок выигрыша).
    //   1 ADDITIVE_EXCESS: base остаётся HM, а route-aware излишек (dyn−HM ≥ 0)
    //     вливается ПОСЛЕ компрессии (dijkstra_excess_post) — не раздавлен, как
    //     stuck_penalty_post (iter10). Гипотеза: расширяет random-выигрыш.
    // Если строка цели не построена / end-node недостижим — HM сохраняется
    // (graceful). dijkstra_lambda<=0 (default) → блок пропущен → flagship байт-в-байт.
    // iron вырублен жёстко (см. recompute-гейт).
    int64_t dijkstra_excess_post = 0;
    const bool reactive_dhm_on = cfg_epibtx.dijkstra_lambda > 0.0
        && (cfg_epibtx.dijkstra_partition || get_map_type() != MapType::IRON_HARVEST)
        && (!cfg_epibtx.dijkstra_random_only || get_map_type() == MapType::RANDOM
            || (cfg_epibtx.dijkstra_warehouse && get_map_type() == MapType::WAREHOUSE));
    // Anticipatory может питать cell-DHM в одиночку (dijkstra_lambda=0) → читаем dyn
    // и при anticipatory-only. Собственный гейт (cell-only, не iron, свой random_only).
    const bool anticipatory_dhm_on = cfg_epibtx.dijkstra_anticipatory_lambda > 0.0
        && !cfg_epibtx.dijkstra_partition
        && get_map_type() != MapType::IRON_HARVEST
        && (!cfg_epibtx.dijkstra_anticipatory_random_only || get_map_type() == MapType::RANDOM
            || (cfg_epibtx.dijkstra_warehouse && get_map_type() == MapType::WAREHOUSE));
    if (reactive_dhm_on || anticipatory_dhm_on) {
        if (cfg_epibtx.dijkstra_partition) {
            // Partition-DHM: get() = congestion-EXCESS маршрута (≥0, cong−base по
            // графу партиций). Добавляем к ТОЧНОЙ HM-дистанции base ДО компрессии
            // ниже (как EPIBT34 raw=HM+λ·cong) — fine-градиент даёт HM, грубую
            // congestion-маршрутизацию — это поле. Не построено → HM сохраняется.
            if (get_partition_dynamic_hm().ready()) {
                const uint32_t excess = get_partition_dynamic_hm().get(path.back(), target);
                if (excess != HeuristicMatrix::kInvalidDist) {
                    base += static_cast<int64_t>(excess);
                }
            }
        } else if (get_dynamic_hm().ready()) {
            const uint32_t dyn = get_dynamic_hm().get(path.back(), target);
            if (dyn != HeuristicMatrix::kInvalidDist) {
                // mode 0 REPLACE: base=dyn. 1 ADDITIVE_EXCESS: base=HM + излишек post.
                // 2 STACKED: base=dyn И излишек post (REPLACE даёт reroute на tight
                // rand-A/C; post-compress излишек добавляет сигнал на loose rand-B/D,
                // где base-congestion раздавлен компрессией).
                if (cfg_epibtx.dijkstra_apply_mode != 1u) {
                    base = static_cast<int64_t>(dyn);  // 0 или 2: REPLACE base
                }
                if (cfg_epibtx.dijkstra_apply_mode >= 1u && dyn > dist_hm) {
                    dijkstra_excess_post = static_cast<int64_t>(  // 1 или 2: post-compress излишек
                            cfg_epibtx.dijkstra_excess_lambda
                            * static_cast<double>(dyn - dist_hm));
                }
            }
        }
    }
    // ── Cross-tick congestion-EMA lift (idea 17.3, порт EPIBT15/34) ──────────
    // Поверх finalized base (HM либо tflow-via) добавляем λ·congestion[end_cell]
    // ДО concave-компрессии ниже, поэтому congestion-штраф сжимается вместе с
    // HM (как в EPIBT34: raw = HM + λ·cong + depth, потом log²) — bounded и не
    // инвертирует ordering далёких агентов. end_cell — клетка конца op-пути,
    // выводится тем же паттерном, что и end_pos в tflow mode-3 ниже
    // (get_graph().get_pos(path.back()).get_pos()). При congestion_lambda <= 0
    // (default) блок пропускается → байт-в-байт flagship.
    if (cfg_epibtx.congestion_lambda > 0.0) {
        const uint32_t end_cell = get_graph().get_pos(path.back()).get_pos();
        if (end_cell < g_epibtx_congestion.size()) {
            base += static_cast<int64_t>(cfg_epibtx.congestion_lambda
                    * static_cast<double>(g_epibtx_congestion[end_cell]));
        }
    }
    // ── Per-step forward HM-reduction (OBJ_PATH_PROGRESS, multi-step прогресс) ──
    // Бонус за op, реально продвигающий по КЛЕТКАМ к цели на каждом шаге (не только
    // endpoint): F-F-F (3 клетки) ценится выше R-R-F (1 клетка) при равном endpoint.
    // Вычитается из base (меньше dist → выше score-diff). Clamp base≥0. WAIT→0,
    // backward-FORWARD→0 (gate-safe, не штрафует sacrificial). default 0 → байт-в-байт.
    const double obj_path_progress_lambda = cfg_epibtx.obj_path_progress_lambda;
    // RANDOM-only gate: per-step прогресс устойчиво +1..2.5% на open RANDOM
    // (rand-A/B/C, 2 прогона), но вредит узким maze (−3..−11%, multi-step заводит
    // в тупики). Паттерн dist_compress_random_only. default off → все карты.
    const bool obj_path_progress_random_only = cfg_epibtx.obj_path_progress_random_only;
    if (obj_path_progress_lambda > 0.0 && target != 0
        && (!obj_path_progress_random_only || get_map_type() == MapType::RANDOM)) {
        const auto &progress_op = get_operations()[desired];
        uint32_t prev_node = robots[r].node;
        double progress = 0.0;
        for (uint32_t d = 0; d < depth; d++) {
            const uint32_t cur_node = path[d];
            if (cur_node != 0u && progress_op[d] == ActionType::FORWARD) {
                const uint32_t h_prev = get_hm().get(prev_node, target);
                const uint32_t h_cur = get_hm().get(cur_node, target);
                if (h_prev != HeuristicMatrix::kInvalidDist
                    && h_cur != HeuristicMatrix::kInvalidDist
                    && h_prev > h_cur) {
                    progress += static_cast<double>(h_prev - h_cur);
                }
            }
            if (cur_node != 0u) {
                prev_node = cur_node;
            }
        }
        int64_t progress_bonus = static_cast<int64_t>(obj_path_progress_lambda * progress);
        if (progress_bonus > base) {
            progress_bonus = base;
        }
        base -= progress_bonus;
    }
    // ── Movement-heatmap (stuck/badness) lift ────────────────────────────────
    // Штраф за вход в end-cell, где агенты исторически буксуют (WWW-не-на-цели
    // и/или непродуктивные ходы; commit — в конце solve()). Аддитивно поверх
    // base ДО compress, как congestion. Map-gate stuck_random_only: на узких
    // maze/room обход застойной клетки часто невозможен → штраф навредит,
    // применяем только на RANDOM. stuck_lambda <= 0 (default) → блок пропущен,
    // поле не читается → flagship байт-в-байт.
    int64_t stuck_penalty_post = 0;  // штраф для post-compress (stuck_post_compress)
    if (cfg_epibtx.stuck_lambda > 0.0
        && (!cfg_epibtx.stuck_random_only || get_map_type() == MapType::RANDOM)) {
        const MovementHeatmap &heatmap = get_movement_heatmap();
        const Graph &graph = get_graph();
        // По каким клеткам op-пути берём «плохость» (stuck_path_mode):
        //   0 END (default): только конечная клетка хода.
        //   1 SUM / 2 MAX / 3 MEAN: агрегат по ВСЕМ клеткам op-пути — штраф за
        //   маршрут сквозь congestion, не только за вход в горячую клетку.
        double stuck_h;
        if (cfg_epibtx.stuck_path_mode == 0u) {
            stuck_h = static_cast<double>(heatmap.get(graph.get_pos(path.back()).get_pos()));
        } else {
            double sum = 0.0;
            double maximum = 0.0;
            for (const uint32_t node : path) {
                const double cell_h =
                        static_cast<double>(heatmap.get(graph.get_pos(node).get_pos()));
                sum += cell_h;
                if (cell_h > maximum) {
                    maximum = cell_h;
                }
            }
            if (cfg_epibtx.stuck_path_mode == 2u) {
                stuck_h = maximum;                                  // MAX
            } else if (cfg_epibtx.stuck_path_mode == 3u) {
                stuck_h = path.empty() ? 0.0 : sum / static_cast<double>(path.size());  // MEAN
            } else {
                stuck_h = sum;                                      // SUM (1)
            }
        }
        // Нормировка (map-robust λ) ДО threshold.
        if (cfg_epibtx.stuck_norm_mode == 1u) {
            const double fleet = static_cast<double>(
                    std::max<uint32_t>(1u, static_cast<uint32_t>(robots.size())));
            stuck_h *= cfg_epibtx.stuck_norm_ref / fleet;  // FLEET
        } else if (cfg_epibtx.stuck_norm_mode == 2u) {
            const double field_max = static_cast<double>(get_movement_heatmap().read_max());
            if (field_max > 1e-6) {
                stuck_h /= field_max;  // MAXNORM → [0,1]
            }
        }
        if (cfg_epibtx.stuck_threshold > 0.0) {
            stuck_h -= cfg_epibtx.stuck_threshold;  // штраф только на h > thr
        }
        if (stuck_h > 0.0) {
            double stuck_f = stuck_h;
            switch (cfg_epibtx.stuck_apply_mode) {
                case 1u: stuck_f = std::sqrt(stuck_h); break;
                case 2u: stuck_f = std::log1p(stuck_h); break;
                default: stuck_f = stuck_h; break;  // 0 = LINEAR
            }
            const int64_t stuck_penalty =
                    static_cast<int64_t>(cfg_epibtx.stuck_lambda * stuck_f);
            if (cfg_epibtx.stuck_post_compress) {
                stuck_penalty_post = stuck_penalty;  // вольём ПОСЛЕ компрессии
            } else {
                base += stuck_penalty;               // ДО компрессии (раздавится)
            }
        }
    }
    // ── Concave-компрессия backbone-дистанции (idea 1.3, портировано из
    //    EPIBT24/26/29) ─────────────────────────────────────────────────────
    // raw = base + depth (base = HM либо tflow-via в REPLACE). Под линейной HM
    // дальние агенты доминируют в update_score-диффе (smart_dist(0)−smart_dist
    // (desired)) × robot_power и съедают backtracking-бюджет, протаскивая
    // длинные маршруты через спорные клетки и стопоря near-goal агентов. Вогнутая
    // f(raw) раздавливает различия между дальними агентами (log1p(100)−log1p(90)
    // ≈ 0.1 vs linear 10), сохраняя near-goal разрешение — освобождает бюджет
    // для коротких продуктивных ходов в плотном заторе. Это единственный driver
    // maze-A/B+room-A/B+rand-A/B/C/D-выигрыша EPIBT26/27/29 над линейным base; в EPIBTX отсутствовал.
    //   dist_compress_mode: 0 LINEAR (off) / 1 SQRT (EPIBT24) /
    //                       2 LOG1P (EPIBT26/27) / 3 LOG2=log1p∘log1p (EPIBT29).
    // Default mode 0 → байт-в-байт текущий flagship. Скейлы: sqrt≈4, log1p≈8, log2≈12.
    int64_t dist;
    {
        const int64_t raw = base + static_cast<int64_t>(depth);
        const uint32_t compress_mode = cfg_epibtx.dist_compress_mode;
        const double compress_scale = cfg_epibtx.dist_compress_scale;
        // Map-type gate: компрессия — подтверждённый выигрыш на RANDOM/открытых
        // картах (rand +18% maze-A/B+room-A/B+rand-A/B/C/D), но регрессирует на узких maze/room
        // (−30…−47%). dist_compress_random_only → применять ТОЛЬКО на
        // MapType::RANDOM, иначе linear (снимает регрессию, сохраняет выигрыш).
        const bool gate_ok = !cfg_epibtx.dist_compress_random_only
                || get_map_type() == MapType::RANDOM;
        if (compress_mode == 0u || compress_scale <= 0.0 || !gate_ok) {
            dist = raw;
        } else {
            const double raw_nonneg = static_cast<double>(std::max<int64_t>(0, raw));
            double compressed = raw_nonneg;
            switch (compress_mode) {
                case 1u: { // SQRT (EPIBT24)
                    compressed = std::sqrt(raw_nonneg);
                    break;
                }
                case 2u: { // LOG1P (EPIBT26/27, maze-A/B+room-A/B+rand-A/B/C/D-чемпион)
                    compressed = std::log1p(raw_nonneg);
                    break;
                }
                case 3u: { // LOG2 = log1p∘log1p (EPIBT29, documented peak)
                    compressed = std::log1p(std::log1p(raw_nonneg));
                    break;
                }
                default: { // неизвестный режим → linear fallback
                    compressed = raw_nonneg;
                    break;
                }
            }
            dist = static_cast<int64_t>(compress_scale * compressed);
        }
    }
    // Movement-heatmap штраф ПОСЛЕ компрессии (stuck_post_compress): равномерный,
    // не сжатый log1p'ом (в отличие от вливания в base выше). 0, если фича выкл
    // или post_compress==false. Идёт ДО early-hit override (на target-hit штраф
    // не нужен — агент паркуется).
    dist += stuck_penalty_post;
    // Congestion-Дейкстра ADDITIVE_EXCESS (apply_mode==1): route-aware излишек
    // λ·(dyn−HM) ПОСЛЕ компрессии (равномерный, не раздавлен log1p). 0 при mode 0
    // (REPLACE) или excess_lambda==0. Идёт ДО early-hit (на target-hit перекрыт).
    dist += dijkstra_excess_post;
    // Early-hit отсечка остаётся целочисленным сигналом d ∈ [0, depth) — НЕ
    // компрессируется (как в EPIBT26), перекрывает backbone при попадании в target.
    // idea 2.1 (EPIBT18/25): early_hit_bonus усиливает предпочтение РАННЕЙ
    // парковки — dist = d − bonus·(depth − d). bonus = 0.0 (default) →
    // static_cast<int64_t>(0.0·...) == 0 → dist = d (байт-в-байт flagship).
    const double early_hit_bonus = cfg_epibtx.early_hit_bonus;
    for (uint32_t d = 0; d < depth; d++) {
        if (get_graph().get_pos(path[d]).get_pos() == target) {
            dist = static_cast<int64_t>(d)
                    - static_cast<int64_t>(early_hit_bonus
                            * static_cast<double>(depth - d));
            break;
        }
    }

    if (tflow_on && tflow_mode == 0u
        && tflow_via != HeuristicMatrix::kInvalidDist && tflow_via >= dist_hm) {
        dist += static_cast<int64_t>(cfg_epibt.tflow_guide_lambda
                * static_cast<double>(tflow_via - dist_hm));  // ADDITIVE via-path
    }
    if (tflow_on && tflow_mode == 2u) {
        const uint32_t start_cell = get_graph().get_pos(robots[r].node).get_pos();
        const auto &poses_path = op_poses_path(r, desired);
        const uint32_t lookahead = cfg_epibt.tflow_prefix == 0u ? 50u : cfg_epibt.tflow_prefix;
        dist -= static_cast<int64_t>(cfg_epibt.tflow_guide_lambda
                * static_cast<double>(get_traffic_flow().get_alignment_score(
                        r, start_cell, poses_path, lookahead)));  // ALIGNMENT-bonus
    }
    if (tflow_on && tflow_mode == 3u) {
        // LOCAL congestion: штраф за вход в загруженную end-cell (без ribbon-
        // следования → не загоняет EPIBTX в detour-stuck, как mode 0/1).
        const uint32_t end_pos = get_graph().get_pos(path.back()).get_pos();
        dist += static_cast<int64_t>(cfg_epibt.tflow_guide_lambda
                * static_cast<double>(get_traffic_flow().traffic_at(end_pos)));
    }
    if (tflow_on && tflow_mode == 4u) {
        // LOCAL congestion, DENSITY-NORMALIZED: traffic_at растёт линейно с
        // числом агентов (больше guide-путей), поэтому фиксированный λ
        // пере-штрафует плотные карты (fulfill-A 10k vs B 5k). Делим на размер
        // флота (× 5000 = референс) → λ становится map-robust поперёк плотностей.
        const uint32_t end_pos = get_graph().get_pos(path.back()).get_pos();
        // norm ТОЛЬКО down-scale больших флотов (fulfill 5-10k); cap 1.0 чтобы
        // НЕ раздувать penalty на малых картах (maze 50 агентов → 5000/50=100
        // взрывало λ_eff до 200 → collapse, R15). Warehouse не меняется (норм ≤1).
        const double norm = std::min(1.0, 5000.0 / static_cast<double>(std::max<size_t>(1, robots.size())));
        dist += static_cast<int64_t>(cfg_epibt.tflow_guide_lambda
                * static_cast<double>(get_traffic_flow().traffic_at(end_pos)) * norm);
    }

    // ── TrafficFlow follow-the-flow (отдельный фоновый сервис) ───────────────
    // Метрики (все аддитивны поверх HM, bounded → не инвертируют op-ordering;
    // tflow_follow=false → snap==nullptr → блок не исполняется, флагман байт-в-байт):
    //   A. congestion-штраф: dist += λ·traffic_at(end) — избегать предсказанно-
    //      загруженных клеток (spread, меньше заторов на warehouse). ГЛОБАЛЬНОЕ
    //      поле, не зависит от per-agent goal → ВНЕ stale-guard.
    //   B. reward: dist −= λ·alignment_score — поощрение за движение по руслу.
    //   C. penalty: dist += λ·max(0, off−free_radius)·[connectivity] — штраф за сход.
    //      B/C используют per-agent guide-путь → нужен stale-guard (last_targets[r]).
    if (tflow_follow_snap_) {
        const TflowSnapshot &snap = *tflow_follow_snap_;
        if (cfg_epibt.tflow_congestion_penalty_lambda > 0.0) {
            const uint32_t end_pos = get_graph().get_pos(path.back()).get_pos();
            dist += static_cast<int64_t>(cfg_epibt.tflow_congestion_penalty_lambda
                    * static_cast<double>(snap.traffic_at(end_pos)));
        }
        if (r < snap.last_targets.size() && snap.last_targets[r] == target) {
            const uint32_t follow_lookahead =
                    cfg_epibt.tflow_follow_lookahead != 0u
                            ? cfg_epibt.tflow_follow_lookahead
                            : (cfg_epibt.tflow_prefix == 0u ? 50u : cfg_epibt.tflow_prefix);
            if (cfg_epibt.tflow_reward_lambda > 0.0) {
                const uint32_t start_cell =
                        get_graph().get_pos(robots[r].node).get_pos();
                const auto &poses_path =
                        op_poses_path(r, desired);
                const int32_t align =
                        snap.alignment_score(r, start_cell, poses_path, follow_lookahead);
                dist -= static_cast<int64_t>(cfg_epibt.tflow_reward_lambda
                        * static_cast<double>(align));
            }
            if (cfg_epibt.tflow_penalty_lambda > 0.0) {
                const uint32_t end_cell = get_graph().get_pos(path.back()).get_pos();
                uint32_t off;
                if (r < tflow_off_path_cache_.size()) {
                    auto &cache = tflow_off_path_cache_[r];
                    const auto it = cache.find(end_cell);
                    if (it != cache.end()) {
                        off = it->second;
                    } else {
                        off = snap.off_path_penalty(r, end_cell, follow_lookahead,
                                                    cfg_epibt.tflow_follow_penalty_cap);
                        cache.emplace(end_cell, off);
                    }
                } else {
                    off = snap.off_path_penalty(r, end_cell, follow_lookahead,
                                                cfg_epibt.tflow_follow_penalty_cap);
                }
                const uint32_t free_radius = cfg_epibt.tflow_free_radius;
                const uint32_t pen = off > free_radius ? (off - free_radius) : 0u;
                double pen_scaled = static_cast<double>(pen);
                if (cfg_epibt.tflow_penalty_connectivity_scale) {
                    const auto &constrainedness =
                            get_cell_constrainedness(cfg_epibt.tflow_connectivity_radius);
                    const double cscale =
                            end_cell < constrainedness.size()
                                    ? static_cast<double>(constrainedness[end_cell]) / 255.0
                                    : 0.0;
                    pen_scaled *= cscale;
                }
                dist += static_cast<int64_t>(cfg_epibt.tflow_penalty_lambda * pen_scaled);
            }
        }
    }

    // GG-weighted addend: учитывает вес действий operation, чтобы
    // приоритизировать ходы по snake-flow GG. Агрегатор управляется
    // op_weight_agg (SUM/AVG/MAX/FIRST/LAST/DISCOUNTED). Активно при
    // op_weight_lambda > 0; при λ = 0 поведение совпадает с baseline.
    // Скопировано из MSEPIBTX::get_smart_dist_IMPL — там это даёт +X% на
    // snake-flow GG картах (warehouse fulfill-C); поведение совпадает.
    const double op_weight_lambda = cfg_epibt.op_weight_lambda;
    if (op_weight_lambda > 0.0) {
        const auto &op = get_operations()[desired];
        const config::OpWeightAggType agg = cfg_epibt.op_weight_agg;
        const uint32_t loop_len = std::min<uint32_t>(depth, static_cast<uint32_t>(op.size()));

        double weight_agg = 0.0;
        uint32_t prev_node = robots[r].node;

        switch (agg) {
            case config::OpWeightAggType::SUM:
            case config::OpWeightAggType::AVG: {
                int64_t sum = 0;
                for (uint32_t d = 0; d < loop_len; d++) {
                    sum += static_cast<int64_t>(get_graph().get_weight(
                            prev_node, static_cast<uint32_t>(op[d])));
                    prev_node = path[d];
                }
                weight_agg = static_cast<double>(sum);
                if (agg == config::OpWeightAggType::AVG && loop_len > 0) {
                    weight_agg /= static_cast<double>(loop_len);
                }
                break;
            }
            case config::OpWeightAggType::MAX: {
                uint32_t max_w = 0;
                for (uint32_t d = 0; d < loop_len; d++) {
                    const uint32_t w = get_graph().get_weight(
                            prev_node, static_cast<uint32_t>(op[d]));
                    if (w > max_w) {
                        max_w = w;
                    }
                    prev_node = path[d];
                }
                weight_agg = static_cast<double>(max_w);
                break;
            }
            case config::OpWeightAggType::FIRST: {
                if (loop_len > 0) {
                    weight_agg = static_cast<double>(get_graph().get_weight(
                            prev_node, static_cast<uint32_t>(op[0])));
                }
                break;
            }
            case config::OpWeightAggType::LAST: {
                for (uint32_t d = 0; d < loop_len; d++) {
                    if (d + 1 == loop_len) {
                        weight_agg = static_cast<double>(get_graph().get_weight(
                                prev_node, static_cast<uint32_t>(op[d])));
                    }
                    prev_node = path[d];
                }
                break;
            }
            case config::OpWeightAggType::DISCOUNTED: {
                const double gamma = cfg_epibt.op_weight_gamma;
                double gamma_pow = 1.0;
                double sum = 0.0;
                for (uint32_t d = 0; d < loop_len; d++) {
                    const uint32_t w = get_graph().get_weight(
                            prev_node, static_cast<uint32_t>(op[d]));
                    sum += gamma_pow * static_cast<double>(w);
                    gamma_pow *= gamma;
                    prev_node = path[d];
                }
                weight_agg = sum;
                break;
            }
            default: {
                break;
            }
        }
        dist += static_cast<int64_t>(op_weight_lambda * weight_agg);
    }

    // Fix C: blocker-aware penalty. Если op path заходит на cell где сейчас
    // сидит другой агент, и blocker имеет ≥ priority value (= equal or further
    // from goal, т.е. как минимум так же "stuck" как мы) — штрафуем this op.
    // Идея: side-step ops в свободные cells получают преимущество против
    // "лезущих в очередь" ops, когда мы сами в stuck-зоне.
    //
    // Env vars:
    //   LORR_EPIBTX_BLOCK_PENALTY_LAMBDA       (double, default 0.0 → off)
    //   LORR_EPIBTX_BLOCK_PENALTY_MIN_MY_PRI   (uint, default 0 → активно всегда)
    //                                          — gate: если my_pri < threshold,
    //                                            skip (мы близко к цели — нет
    //                                            stuck-риска, не уводим себя
    //                                            вбок от main flow).
    //   LORR_EPIBTX_BLOCK_PENALTY_MODE         (0=linear (depth-d),
    //                                           1=quadratic (depth-d)^2,
    //                                           2=front-only (только d=0))
    //                                          default 0.
    //
    // Tweaks вокруг наивной "blocker.priority >= my_pri":
    //   - skip blocker, который точно двинется в depth=0 (mid-primitive F):
    //     ActionModel автоматически продолжает F → его cell освободится.
    //   - boost blocker, который точно НЕ двинется (in_delay, disable): cell
    //     заблочена на ВСЁМ горизонте, ставим штраф ×2.
    //   - early-exit если path[d] == target: мы у цели, никакой penalty
    //     (мы получаем reward за достижение, op уже выиграл).
    //   - use poses_path (уже посчитан в operations_map), не повторно
    //     вычислять get_pos(path[d]).
    const double block_penalty_lambda = cfg_epibtx.block_penalty_lambda;
    const uint32_t block_penalty_min_my_pri = cfg_epibtx.block_penalty_min_my_pri;
    const int block_penalty_mode = static_cast<int>(cfg_epibtx.block_penalty_mode);
    if (block_penalty_lambda > 0.0 && depth > 0 && !pos_to_robot_.empty()) {
        const uint32_t my_pri = robots[r].priority;
        // Gate: близкие к цели агенты skip penalty (нет stuck-риска, мы не
        // должны уводить себя вбок ради "side-step" ритма).
        if (my_pri == static_cast<uint32_t>(-1) || my_pri >= block_penalty_min_my_pri) {
            const auto &poses_path = op_poses_path(r, desired);
            int64_t blocker_penalty = 0;
            for (uint32_t d = 0; d < depth; d++) {
                const uint32_t to_pos = poses_path[d];
                if (to_pos == 0 || to_pos >= pos_to_robot_.size()) {
                    continue;
                }
                // Early-exit: если op-path попадает в target раньше depth-1,
                // мы — winner; penalty иррелевантна.
                if (to_pos == target) {
                    break;
                }
                const uint32_t occ = pos_to_robot_[to_pos];
                if (occ == static_cast<uint32_t>(-1) || occ == r) {
                    continue;
                }
                // Skip blocker который точно двинется в depth=0 (ActionModel
                // automatic). Mid-primitive F → next cell на d=1, current cell
                // освободится. Для d>0 — ничего не предполагаем (после F он
                // free, мог уйти куда угодно).
                if (d == 0 && robots[occ].in_forward_primitive() &&
                    !robots[occ].in_delay) {
                    continue;
                }
                // Условие "blocker hard to evict": equal or further from goal.
                // (lower priority value = closer to goal = доминирует в order
                // = успеет уйти первым; не штрафуем.)
                if (robots[occ].priority < my_pri) {
                    continue;
                }
                // Boost для guaranteed-stuck blockers (cell заблочена на всём
                // горизонте, чего бы мы ни делали).
                const bool hard_block = robots[occ].is_disable() ||
                                        robots[occ].in_delay;
                int64_t weight_d = 0;
                switch (block_penalty_mode) {
                    case 1: { // quadratic
                        const int64_t k = static_cast<int64_t>(depth - d);
                        weight_d = k * k;
                        break;
                    }
                    case 2: { // front-only
                        weight_d = (d == 0) ? static_cast<int64_t>(depth) : 0;
                        break;
                    }
                    default: { // linear
                        weight_d = static_cast<int64_t>(depth - d);
                        break;
                    }
                }
                if (hard_block) {
                    weight_d *= 2;
                }
                blocker_penalty += weight_d;
            }
            dist += static_cast<int64_t>(block_penalty_lambda * blocker_penalty);
        }
    }

    // Operation inheritance (plan inertia): тянем solve к унаследованной op (план
    // прошлого boundary, set_inherited_seed) — бонус по длине совпадающего ПРЕФИКСА
    // candidate-op с унаследованной op (ABC > AB* > A**): solve предпочитает
    // продолжить прошлый план настолько, насколько candidate совпадает с ним по
    // префиксу. Так десинхрон лечится мягко — если полную op нельзя, выгоден более
    // длинный общий префикс. БЕЗ upfront-резервации (в отличие от seed, −77%).
    // movement-seed только (≠0). Сила — inherit_bonus (env; 0 = off → flagship).
    if (inherit_bias_active_ && cfg_epibtx.inherit_bonus > 0.0 &&
            r < inherited_seed_.size() && inherited_seed_[r] != 0) {
        const auto &inherited_op = get_operations()[inherited_seed_[r]];
        const auto &candidate_op = get_operations()[desired];
        uint32_t prefix_match = 0;
        for (uint32_t d = 0; d < depth && candidate_op[d] == inherited_op[d]; d++) {
            prefix_match++;
        }
        dist -= static_cast<int64_t>(cfg_epibtx.inherit_bonus *
                                     static_cast<double>(prefix_match));
    }

    if (cfg_epibtx.gait_tiebreak) {
        // Gait-aware tie-break: при равной HM-дистанции выбираем op с лучшей
        // походкой (leading-FORWARD, без leading-WAIT и лишних поворотов).
        // gait_bucket ∈ [0, kGaitLevels); после dist*ops*kGaitLevels добавка
        // −gait_bucket*ops живёт строго внутри одного HM-уровня и НИКОГДА не
        // перебивает HM-прогресс, а −desired остаётся детерминированным
        // под-tie-break'ом. Чинит спины/idle на op-ничьих (movement_analysis.md).
        const auto &operations = get_operations();
        const auto &op = operations[desired];
        int64_t leading_forward = 0;
        for (uint32_t d = 0; d < depth && op[d] == ActionType::FORWARD; d++) {
            leading_forward++;
        }
        int64_t leading_wait = 0;
        for (uint32_t d = 0; d < depth && op[d] == ActionType::WAIT; d++) {
            leading_wait++;
        }
        int64_t rotation_count = 0;
        for (uint32_t d = 0; d < depth; d++) {
            if (op[d] == ActionType::ROTATE || op[d] == ActionType::COUNTER_ROTATE) {
                rotation_count++;
            }
        }
        constexpr int64_t kGaitLevels = 32;
        constexpr int64_t kGaitOffset = 16;
        int64_t gait_bucket = kGaitOffset + 4 * leading_forward
                - 4 * leading_wait - rotation_count;
        if (gait_bucket < 0) {
            gait_bucket = 0;
        }
        if (gait_bucket >= kGaitLevels) {
            gait_bucket = kGaitLevels - 1;
        }
        const int64_t ops_count = static_cast<int64_t>(operations.size());
        dist = dist * ops_count * kGaitLevels - gait_bucket * ops_count - desired;
    } else {
        dist = dist * static_cast<int64_t>(get_operations().size()) - desired;
    }

    // idea 2.2 (портировано из EPIBT23, epibt23.cpp:120-141): op-shape knob'и,
    // применяются ПОСЛЕ финального dist*ops_size−desired (как в EPIBT23), чтобы
    // остаться в той же шкале. op — вектор ActionType длины ровно depth (padding
    // WAIT, см. epibt/operations.cpp:125), поэтому op[d] валиден ∀ d ∈ [0, depth).
    // Обе λ = 0.0 (default) → static_cast<int64_t>(0.0·...) == 0 → байт-в-байт.
    const double idle_tail_penalty = cfg_epibtx.idle_tail_penalty;
    const double f_streak_bonus = cfg_epibtx.f_streak_bonus;
    if (idle_tail_penalty > 0.0 || f_streak_bonus > 0.0) {
        const auto &op = get_operations()[desired];
        // Penalty за idle-tail (trailing WAIT после последнего FORWARD).
        uint32_t trailing_w = 0;
        for (int32_t d = static_cast<int32_t>(depth) - 1;
                d >= 0 && op[d] == ActionType::WAIT; d--) {
            trailing_w++;
        }
        dist += static_cast<int64_t>(idle_tail_penalty
                * static_cast<double>(trailing_w));
        // Bonus за непрерывный leading FORWARD в начале op.
        uint32_t leading_f = 0;
        for (uint32_t d = 0; d < depth && op[d] == ActionType::FORWARD; d++) {
            leading_f++;
        }
        dist -= static_cast<int64_t>(f_streak_bonus
                * static_cast<double>(leading_f));
    }

    return dist;
}

int64_t EPIBTX::get_smart_dist(uint32_t r, uint32_t desired) const {
    return smart_dist_dp[r][desired];
}

// Warm-start (operation inheritance): снимаем prefix-bias и ПЕРЕ-СЧИТЫВАЕМ objective
// (smart_dist_dp + сортировку robot_desires) БЕЗ него. desires/used_pos/used_edge
// (состояние pass 1, похожее на прошлый план) НЕ трогаем — основные проходы solve()
// дорешивают чистый objective, стартуя из этого решения. init_smart_dist_dp должен
// идти ПЕРЕД init_robot_desires (последний сортирует по get_smart_dist).
void EPIBTX::recompute_objective_unbiased() {
    inherit_bias_active_ = false;
    init_smart_dist_dp();
    init_robot_desires();
}

void EPIBTX::update_score(uint32_t r, uint32_t desired, int sign) {
    const int64_t diff = get_smart_dist(r, 0) - get_smart_dist(r, desired);
    cur_score += sign * diff * robot_power[r];

    // OBJ_FOLLOW: convoy / follow-the-leader (член ВЗАИМНОГО движения агентов).
    // Бонус, если op входит в клетку, где СЕЙЧАС физически стоит сосед
    // (pos_to_robot_ — статичный pre-solve снапшот, КОНСТАНТЕН весь build+LNS →
    // follow(r) идентичен при add(+1)/remove(−1) → telescopes точно → cur_score
    // byte-exact на rollback). follow_samedir: только если сосед смотрит в ту же
    // сторону (истинный convoy, не перпендикулярный пересекающий). default λ=0 →
    // блок пропущен → байт-в-байт. WAIT→0 (gate-safe, нельзя накрутить дропом хода).
    const auto &cfg_epibtx = get_config().planner.epibtx;
    const double obj_follow_lambda = cfg_epibtx.obj_follow_lambda;
    // obj_follow_room_only: convoy-бонус только на MapType::ROOM (room +3% A/B; защищает
    // maze/rand/fulfill). default-off → глобально как раньше. lambda=0 → блок пропущен.
    const bool obj_follow_active =
            obj_follow_lambda > 0.0 &&
            (!cfg_epibtx.obj_follow_room_only || get_map_type() == MapType::ROOM);
    if (obj_follow_active && !pos_to_robot_.empty()) {
        const bool follow_samedir = cfg_epibtx.obj_follow_samedir;
        const uint32_t depth = get_config().planner.epibt.depth;
        const auto &nodes = op_nodes_path(r, desired);
        const auto &poses = op_poses_path(r, desired);
        double follow = 0.0;
        for (uint32_t d = 0; d < depth; d++) {
            const uint32_t cell = poses[d];
            const uint32_t node_d = nodes[d];
            if (cell == 0 || node_d == 0) {
                continue;
            }
            const uint32_t prev_cell = (d == 0)
                    ? get_graph().get_pos(robots[r].node).get_pos()
                    : poses[d - 1];
            if (cell == prev_cell) {
                continue;
            }
            if (cell >= pos_to_robot_.size()) {
                continue;
            }
            const uint32_t occ = pos_to_robot_[cell];
            if (occ == static_cast<uint32_t>(-1) || occ == r) {
                continue;
            }
            bool dir_ok = true;
            if (follow_samedir) {
                const uint32_t my_dir = get_graph().get_pos(node_d).get_dir();
                const uint32_t nb_dir = robots[occ].pos.get_dir();
                dir_ok = (my_dir == nb_dir);
            }
            if (dir_ok) {
                follow += 1.0;
            }
        }
        cur_score += sign * obj_follow_lambda * follow * robot_power[r];
    }

    // OBJ_ARRIVE (A2): бонус за op, чей endpoint РЕАЛЬНО доводит агента до цели
    // (HM endpoint→target == 0 — та же arrival-семантика, что base в
    // get_smart_dist_IMPL:603). Throughput = ЗАВЕРШЕНИЯ задач: под чистым
    // distance-reduction агент, замерший в 1 клетке от цели, по score почти не
    // отличим от завершившего, хотя только завершивший генерит новую задачу.
    // Явный бонус выравнивает score с throughput. Масштаб ops·kGaitLevels =
    // «одна HM-клетка прогресса» (см. dist·ops_count·kGaitLevels на 1138), чтобы
    // λ~O(1) был соизмерим с базовым диффом. Гард not_at_goal_now: НЕ награждать
    // стояние на уже-достигнутой цели (иначе WAIT-на-цели накручивает score).
    // target / HM / позиции статичны весь build+LNS → arrive(r,desired) — чистая
    // функция (r,desired) → telescopes на add(+1)/remove(−1) → cur_score
    // byte-exact на rollback. default λ=0 → блок пропущен → байт-в-байт flagship.
    const double obj_arrive_bonus = cfg_epibtx.obj_arrive_bonus;
    if (obj_arrive_bonus > 0.0 && robot_power[r] > 0.0) {
        const uint32_t arrive_target = robots[r].target;
        const auto &arrive_path = op_nodes_path(r, desired);
        const bool not_at_goal_now = get_hm().get(robots[r].node, arrive_target) > 0;
        if (not_at_goal_now && get_hm().get(arrive_path.back(), arrive_target) == 0) {
            const double arrive_scale = static_cast<double>(get_operations().size()) * 32.0;
            cur_score += sign * obj_arrive_bonus * arrive_scale * robot_power[r];
        }
    }
}


} // namespace straple

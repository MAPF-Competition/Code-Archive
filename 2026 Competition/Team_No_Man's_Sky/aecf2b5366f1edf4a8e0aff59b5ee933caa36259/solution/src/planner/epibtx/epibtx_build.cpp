#include <planner/epibtx/epibtx_internal.hpp>

namespace straple {

EPIBTX::ConflictSet EPIBTX::collect_conflicts(uint32_t r) const {
    ConflictSet conflicts;
    const uint32_t no_owner = static_cast<uint32_t>(-1);

    const auto &op = get_operations()[desires[r]];
    const auto &nodes_path = op_nodes_path(r, desires[r]);
    const auto &poses_path = op_poses_path(r, desires[r]);
    uint32_t prev_node = robots[r].node;
    const uint32_t total_depth = get_config().planner.epibt.depth;

    const auto register_conflict = [&](uint32_t occ) -> bool {
        // true → продолжать; false → overflow, прервать сбор.
        if (occ == no_owner || occ == r) {
            return true;
        }
        if (std::find(conflicts.agents.begin(), conflicts.agents.end(), occ) !=
            conflicts.agents.end()) {
            return true;
        }
        if (conflicts.agents.size() >= multi_max_deps_) {
            conflicts.overflow = true;
            return false;
        }
        if (occ < skipped_init_.size() && skipped_init_[occ]) {
            conflicts.has_skipped_blocker = true;
        }
        conflicts.agents.push_back(occ);
        return true;
    };

    for (uint32_t depth = 0; depth < total_depth; depth++) {
        const uint32_t to_pos = poses_path[depth];
        const uint32_t to_node = nodes_path[depth];
        if (to_pos != 0 && used_pos(to_pos, depth) != no_owner) {
            if (!register_conflict(used_pos(to_pos, depth))) {
                return conflicts;
            }
        }
        if (op[depth] == ActionType::FORWARD) {
            const std::array<uint32_t, 6> &dir_edges = get_graph().get_forward_edges(prev_node);
            for (const uint32_t edge_id: dir_edges) {
                if (edge_id == 0) {
                    continue;
                }
                if (used_edge(edge_id, depth) != no_owner) {
                    if (!register_conflict(used_edge(edge_id, depth))) {
                        return conflicts;
                    }
                }
            }
        }
        prev_node = to_node;
    }

    std::stable_sort(conflicts.agents.begin(), conflicts.agents.end(),
            [&](uint32_t lhs, uint32_t rhs) {
                return std::tie(robot_power[lhs], lhs) > std::tie(robot_power[rhs], rhs);
            });
    return conflicts;
}

// Все блокеры вытесняемы? Зеркалит single-conflict gate build_impl (line ~976):
// curr_chain / revisit / priority. Дополнительно: ни один не skipped_init_
// (их частичная резервация не поддерживает remove_path → ASSERT 321/323).
bool EPIBTX::can_inherit_all(const std::vector<uint32_t> &blockers) const {
    for (const uint32_t to_r: blockers) {
        ASSERT(to_r < robots.size(), 328, "invalid to_r: " + std::to_string(to_r));
        if (to_r < skipped_init_.size() && skipped_init_[to_r]) {
            return false;
        }
        if (curr_visited[to_r] == visited_counter ||
            (visited[to_r] == visited_counter && visited_num[to_r] >= get_config().planner.epibt.revisit) ||
            robots[to_r].priority <= inheritance_priority) {
            return false;
        }
    }
    return true;
}

// Транзакционная multi-попытка (порт EPIBT5::build_multi_conflict). Снимаем
// все блокеры, ставим r, рекурсивно реплонируем каждый блокер. При любом
// провале — reverse-LIFO откат журнала до checkpoint + восстановление
// cur_score: состояние слотов идентично pre-checkpoint (== full
// restore_snapshot EPIBT5). Вложенные build_multi_conflict кладут более
// глубокие checkpoint'ы в тот же журнал — корректно под LIFO.
//
// Вызывается ТОЛЬКО при multi_conflict_enabled_. Сама ставит in_multi_txn_=true
// на всю транзакцию, поэтому все мутации add_path/remove_path/build_impl
// (включая рекурсивные для блокеров) журналируются.
EPIBTX::RetType EPIBTX::build_multi_conflict(uint32_t r, const std::vector<uint32_t> &blockers) {
    const std::size_t checkpoint = multi_undo_log_.size();
    const double score_ckpt = cur_score;
    // Активируем журналирование на всю транзакцию (включая рекурсивные
    // build_impl блокеров). Save/restore поддерживает вложенность: внешняя
    // транзакция оставляет in_multi_txn_ true, верхнеуровневая возвращает false.
    const bool prev_in_txn = in_multi_txn_;
    in_multi_txn_ = true;

    for (const uint32_t to_r: blockers) {
        remove_path(to_r);
    }
    add_path(r);

    RetType result = RetType::ACCEPTED;
    for (const uint32_t to_r: blockers) {
        recursion_counter++;
        recursion_total_++;
        const RetType res = build_impl(to_r);
        if (res == RetType::ACCEPTED) {
            continue;
        }
        result = res;
        break;
    }

    if (result != RetType::ACCEPTED) {
        // Откат: reverse-LIFO replay до checkpoint восстанавливает ТОЧНОЕ
        // pre-checkpoint состояние слотов (== full restore_snapshot EPIBT5),
        // плюс cur_score и truncate журнала.
        rollback_multi_undo(checkpoint);
        cur_score = score_ckpt;
        in_multi_txn_ = prev_in_txn;
        return result;
    }

    in_multi_txn_ = prev_in_txn;
    op_multi_conflict_resolved_run_++;
    return RetType::ACCEPTED;
}

EPIBTX::RetType EPIBTX::build_impl(uint32_t r) {
    if (recursion_counter % 4 == 0 && planner_deadline_reached(end_time)) {
        if (g_epibtx_debug_trace) {
            LOG(PLAN, DEBUG, "[epibtx t=", g_epibtx_debug_tick, "] build_impl r=", r, ": TIMEOUT");
        }
        build_timed_out_ = true;
        return RetType::REJECTED;
    }

    // EPIBTX2: модель списков + рекурсия push-first (строгие 0..K-1 ≤1 блокер, на K.. —
    // вытолкнуть всех и поставить op всегда). Флагман (collide_enabled_=false) идёт
    // по исходному single-blocker пути ниже.
    if (collide_enabled_) {
        return build_impl_collide(r);
    }

    const auto &cfg_epibtx = get_config().planner.epibtx;

    if (visited[r] != visited_counter) {
        journal_visited_num(r);
        visited_num[r] = 0;
    }
    journal_visited_num(r);
    visited_num[r]++;
    journal_visited(r);
    visited[r] = visited_counter;
    journal_curr_visited(r);
    curr_visited[r] = visited_counter;

    if (g_epibtx_debug_trace) {
        LOG(PLAN, DEBUG, "[epibtx t=", g_epibtx_debug_tick, "] build_impl r=", r, " ENTER visited_num=", visited_num[r], " inheritance_priority=", inheritance_priority, " robot_desires_size=", robot_desires[r].size(), " target=", robots[r].target, " node_pos=", get_graph().get_pos(robots[r].node).get_pos());
    }

    const uint32_t old_desired = desires[r];
    // Score-gated accept (порт LNS consider() в жадный build_impl, LORR_EPIBTX_SCORE_GATE
    // = на всех картах / LORR_EPIBTX_SCORE_GATE_WAREHOUSE = только warehouse). При ON
    // не коммитим net-ухудшающую chain'у (cur_score < old_score) — снимает минус
    // fulfill-A у базового PIBT. Гейтим ТОЛЬКО free-leaf accept (как LNS try_build);
    // push-accept гейтить нельзя (двойной add_path → ASSERT 315). Default 0 → байт-в-байт.
    // ВНИМАНИЕ: это GAMEABLE-конфиг для anti-gaming валидации метрик стенда — он
    // задирает one-step score, но рушит throughput (forbids sacrificial backward).
    const uint32_t score_gate_mode = cfg_epibtx.score_gate_mode;
    const bool score_gate_active = score_gate_mode == 1u ||
            (score_gate_mode == 2u && get_map_type() == MapType::WAREHOUSE);
    // Fix B: track whether r had any non-chain-blocked alternative. If ALL
    // skipped ops были именно in_curr_chain — это значит наш caller выбрал
    // op который заблокировал нас целиком, нужен backtrack ancestor'а.
    bool saw_non_chain_alternative = false;
    bool any_op_seen = false;
    for (const uint32_t desired: build_candidates(r)) {
        any_op_seen = true;
        op_considered_run_++;
        journal_desires(r);
        desires[r] = desired;
        const uint32_t to_r = get_used(r);
        if (to_r == static_cast<uint32_t>(-1)) {
            op_accepted_run_++;
            LORR_STAT(if (desired < op_accept_histogram_per_op_run_.size()) {
                op_accept_histogram_per_op_run_[desired]++;
            });
            if (g_epibtx_debug_trace) {
                LOG(PLAN, DEBUG, "[epibtx t=", g_epibtx_debug_tick, "] build_impl r=", r, ": ACCEPT op=", op_to_string(desired), " (idx=", desired, ")");
            }
            wbuf_push(desired, 0, static_cast<uint32_t>(-1));
            add_path(r);
            if (score_gate_active && cur_score + 1e-6 < old_score) {
                remove_path(r);
                journal_desires(r);
                desires[r] = old_desired;
                continue;
            }
            return RetType::ACCEPTED;
        } else if (to_r == static_cast<uint32_t>(-2)) {
            // Multi-dependency backtracking (порт EPIBT5), env-gated, default OFF.
            // При OFF этот блок не исполняется — поведение байт-в-байт baseline
            // (сразу op_multi_conflict_skip_run_++ ниже).
            //
            // При ON: собираем все блокеры (bounded multi_max_deps_), если все
            // вытесняемы (can_inherit_all) — пытаемся реплонировать их совместно
            // build_multi_conflict (bounded multi_max_attempts_). ACCEPTED →
            // return как обычный accept; REJECTED → return (timeout/ancestor
            // backtrack, как single-conflict push). Иначе (FAILED / overflow /
            // !can_inherit / skipped-blocker / лимит попыток) — проваливаемся в
            // существующий skip-путь (как baseline). Single-conflict push-chain
            // и WAIT_RETRY ветка ниже не затрагиваются.
            if (multi_conflict_enabled_) {
                const ConflictSet conflicts = collect_conflicts(r);
                if (conflicts.overflow) {
                    op_multi_conflict_overflow_skip_run_++;
                } else if (conflicts.has_skipped_blocker || conflicts.agents.size() < 2 ||
                           !can_inherit_all(conflicts.agents)) {
                    // <2: get_used вернул -2 (≥2 различных), но collect_conflicts
                    // мог сжать дубликаты до 1 — тогда отдаём single-push ветке
                    // нечего, идём в skip (редкий край; baseline тоже skip'ал).
                    // skipped/!inherit — multi невозможен, skip.
                } else if (multi_attempts_build_ >= multi_max_attempts_) {
                    op_multi_conflict_attempt_limit_skip_run_++;
                } else {
                    multi_attempts_build_++;
                    op_multi_conflict_attempt_run_++;
                    const RetType res = build_multi_conflict(r, conflicts.agents);
                    if (res == RetType::ACCEPTED) {
                        LORR_STAT(if (desired < op_accept_histogram_per_op_run_.size()) {
                            op_accept_histogram_per_op_run_[desired]++;
                        });
                        // Accept через совместный replan блокеров — диагностически
                        // это "accept via chain" (вытеснение), не skip.
                        build_chain_used_ = true;
                        wbuf_push(desired, 1, static_cast<uint32_t>(-1));
                        return res;
                    }
                    if (res == RetType::REJECTED) {
                        // build_multi_conflict откатил used_pos/used_edge/score
                        // до pre-attempt. Но desires[r]=desired был записан ВЫШЕ
                        // checkpoint'а (в цикле до входа в multi), поэтому rollback
                        // его не трогает. Восстанавливаем явно, как single-conflict
                        // REJECTED ветка и как EPIBT5::build_impl (timeout/ancestor
                        // backtrack): прерываем этот build_impl.
                        desires[r] = old_desired;
                        return res;
                    }
                    // FAILED → fall through в skip-путь (как baseline).
                }
            }
            op_multi_conflict_skip_run_++;
            // Fix B strict (mode=2): scan blockers — если все в curr_chain,
            // это distributed chain block, не альтернатива.
            bool multi_is_alternative = true;
            if (chain_dead_end_strict()) {
                multi_is_alternative = false;
                const auto &op_sc = get_operations()[desired];
                const auto &nodes_sc = op_nodes_path(r, desired);
                const auto &poses_sc = op_poses_path(r, desired);
                uint32_t pn_sc = robots[r].node;
                const uint32_t total_d_sc = get_config().planner.epibt.depth;
                for (uint32_t d = 0; d < total_d_sc && !multi_is_alternative; d++) {
                    const uint32_t to_pos_sc = poses_sc[d];
                    if (to_pos_sc != 0) {
                        const uint32_t bk = used_pos(to_pos_sc, d);
                        if (bk != static_cast<uint32_t>(-1) && bk != r &&
                            (bk >= robots.size() || curr_visited[bk] != visited_counter)) {
                            multi_is_alternative = true;
                        }
                    }
                    if (!multi_is_alternative && op_sc[d] == ActionType::FORWARD) {
                        const auto &de_sc = get_graph().get_forward_edges(pn_sc);
                        for (const uint32_t eid : de_sc) {
                            if (eid == 0) continue;
                            const uint32_t bk = used_edge(eid, d);
                            if (bk != static_cast<uint32_t>(-1) && bk != r &&
                                (bk >= robots.size() || curr_visited[bk] != visited_counter)) {
                                multi_is_alternative = true;
                                break;
                            }
                        }
                    }
                    pn_sc = nodes_sc[d];
                }
            }
            if (multi_is_alternative) {
                saw_non_chain_alternative = true;
            }
            if (g_epibtx_debug_trace) {
                LOG(PLAN, DEBUG, "[epibtx t=", g_epibtx_debug_tick, "] build_impl r=", r, ": SKIP op=", op_to_string(desired), " multi-conflict");
            }
            if (g_wbuf_active) {
                std::vector<std::tuple<uint8_t, uint8_t, uint32_t, uint32_t>> blockers;
                const auto &op_diag = get_operations()[desired];
                const auto &nodes_path_diag = op_nodes_path(r, desired);
                const auto &poses_path_diag = op_poses_path(r, desired);
                uint32_t prev_node_diag = robots[r].node;
                const uint32_t total_depth = get_config().planner.epibt.depth;
                for (uint32_t d = 0; d < total_depth; d++) {
                    const uint32_t to_pos_diag = poses_path_diag[d];
                    if (to_pos_diag != 0 && used_pos(to_pos_diag, d) != static_cast<uint32_t>(-1)) {
                        blockers.emplace_back(static_cast<uint8_t>(d), uint8_t{0},
                                              to_pos_diag, used_pos(to_pos_diag, d));
                    }
                    if (op_diag[d] == ActionType::FORWARD) {
                        const auto &dir_edges_diag = get_graph().get_forward_edges(prev_node_diag);
                        for (const uint32_t edge_id_diag: dir_edges_diag) {
                            if (edge_id_diag == 0) continue;
                            if (used_edge(edge_id_diag, d) != static_cast<uint32_t>(-1)) {
                                blockers.emplace_back(static_cast<uint8_t>(d), uint8_t{1},
                                                      edge_id_diag, used_edge(edge_id_diag, d));
                            }
                        }
                    }
                    prev_node_diag = nodes_path_diag[d];
                }
                wbuf_push_multi(desired, std::move(blockers));
            }
        } else {
            ASSERT(to_r < robots.size(), 324, "invalid to_r: " + std::to_string(to_r));

            // Skipped agents имеют partial reservation (vertex only, no edges).
            // remove_path для них упадёт на ASSERT 323 (edge not owned by r).
            // К тому же skipped агенты forced-locked на свою primitive — push'ить
            // их некуда. Просто пропускаем эту desire, пробуем следующую.
            if (to_r < skipped_init_.size() && skipped_init_[to_r]) {
                saw_non_chain_alternative = true;  // skipped_init ≠ chain block.
                wbuf_push(desired, 6, to_r);
                continue;
            }

            if (curr_visited[to_r] == visited_counter ||
                (visited[to_r] == visited_counter && visited_num[to_r] >= get_config().planner.epibt.revisit) ||
                robots[to_r].priority <= inheritance_priority) {
                if (g_epibtx_debug_trace) {
                    const char *reason = "?";
                    if (curr_visited[to_r] == visited_counter) reason = "in_curr_chain";
                    else if (visited[to_r] == visited_counter && visited_num[to_r] >= get_config().planner.epibt.revisit) reason = "revisit_exceeded";
                    else reason = "priority_too_high";
                    LOG(PLAN, DEBUG, "[epibtx t=", g_epibtx_debug_tick, "] build_impl r=", r, ": SKIP op=", op_to_string(desired), " push-to-", to_r, " blocked (", reason, ", to_r.priority=", robots[to_r].priority, " inheritance=", inheritance_priority, ")");
                }
                uint8_t out = (curr_visited[to_r] == visited_counter) ? 5 :
                              (visited[to_r] == visited_counter) ? 4 : 3;
                // Fix B: ONLY in_curr_chain — chain block. Остальные two — есть
                // потенциальная альтернатива в caller'е (priority может вырасти,
                // revisit_count может reset'нуться на следующей попытке).
                if (out != 5) {
                    saw_non_chain_alternative = true;
                }
                wbuf_push(desired, out, to_r);
                continue;
            }
            // Fix I (two-phase) / N-phase / CHAIN_DEPTH_LIMIT: ограничение
            // глубины push. cur_push_chain_depth_ — текущая глубина (0 на root).
            // Если >= g_max_chain_depth — skip push.
            if (cur_push_chain_depth_ >= g_max_chain_depth) {
                saw_non_chain_alternative = true;
                continue;
            }
            // Дополнительно: LORR_EPIBTX_CHAIN_DEPTH_LIMIT=K — глобальный cap.
            if (cur_push_chain_depth_ >= cfg_epibtx.chain_depth_limit) {
                saw_non_chain_alternative = true;
                continue;
            }

            if (g_epibtx_debug_trace) {
                LOG(PLAN, DEBUG, "[epibtx t=", g_epibtx_debug_tick, "] build_impl r=", r, ": PUSH op=", op_to_string(desired), " displace r=", to_r, " (conflict)");
            }

            // idea 19.1 alternating-bargaining anti-ping-pong guard (порт EPIBT20,
            // gated bargaining_enabled_). Если r уже уступал to_r в этом build
            // (balance[(r<<32)|to_r]>0) — не даём r вытеснить to_r дважды подряд
            // (режет intra-chain re-eviction thrash). find() (не [] — не вставляем
            // 0-записи в hot-path). Трактуем как non-chain alternative (баланс
            // очистится в следующем build → push возможен позже), как priority/revisit skip.
            if (bargaining_enabled_) {
                const auto bal_it = concession_balance_.find(
                        (static_cast<uint64_t>(r) << 32) | static_cast<uint64_t>(to_r));
                if (bal_it != concession_balance_.end() && bal_it->second > 0) {
                    saw_non_chain_alternative = true;
                    continue;
                }
            }

            remove_path(to_r);
            add_path(r);

            recursion_counter++;
            recursion_total_++;  // диагностика (epibtx_series.hpp), не влияет на алгоритм
            cur_push_chain_depth_++;
            if (cur_push_chain_depth_ > cur_build_max_chain_depth_) {
                cur_build_max_chain_depth_ = cur_push_chain_depth_;
            }
            if (cur_push_chain_depth_ > max_push_chain_depth_run_) {
                max_push_chain_depth_run_ = cur_push_chain_depth_;
            }
            build_chain_used_ = true;
            const RetType res = build_impl(to_r);
            cur_push_chain_depth_--;
            if (res == RetType::ACCEPTED) {
                LORR_STAT(if (desired < op_accept_histogram_per_op_run_.size()) {
                    op_accept_histogram_per_op_run_[desired]++;
                });
                if (g_epibtx_debug_trace) {
                    LOG(PLAN, DEBUG, "[epibtx t=", g_epibtx_debug_tick, "] build_impl r=", r, ": ACCEPT op=", op_to_string(desired), " (via chain push to ", to_r, ")");
                }
                // idea 19.1: to_r уступил r через chain-push — фиксируем «to_r
                // giver, r receiver»: balance[(to_r<<32)|r]++ (cap +5 от wind-up).
                // Следующая попытка to_r вытеснить r в этом build будет заблокирована.
                if (bargaining_enabled_) {
                    int8_t &bal = concession_balance_[
                            (static_cast<uint64_t>(to_r) << 32) | static_cast<uint64_t>(r)];
                    if (bal < 5) {
                        bal++;
                    }
                }
                wbuf_push(desired, 1, to_r);
                return res;
            } else if (res == RetType::REJECTED) {
                remove_path(r);
                add_path(to_r);
                journal_desires(r);
                desires[r] = old_desired;
                if (g_epibtx_debug_trace) {
                    LOG(PLAN, DEBUG, "[epibtx t=", g_epibtx_debug_tick, "] build_impl r=", r, ": REJECTED (chain push to ", to_r, " rolled back)");
                }
                wbuf_push(desired, 8, to_r);
                return res;
            }

            // Fix B: FAILED от child — мы реально pushed (alternative exists).
            // CHAIN_DEAD_END от child — child тоже только chain-block видел,
            // НЕ помечаем saw_non_chain_alternative (propagate cascade up).
            if (res == RetType::FAILED) {
                saw_non_chain_alternative = true;
            }

            if (g_epibtx_debug_trace) {
                LOG(PLAN, DEBUG, "[epibtx t=", g_epibtx_debug_tick, "] build_impl r=", r, ": PUSH-FAILED to=", to_r, " (sub-build returned ", res == RetType::CHAIN_DEAD_END ? "CHAIN_DEAD_END" : "FAILED", ", trying next op)");
            }
            wbuf_push(desired, 7, to_r);
            remove_path(r);
            add_path(to_r);
        }
    }

    journal_desires(r);
    desires[r] = old_desired;
    journal_curr_visited(r);
    curr_visited[r] = 0;
    if (g_epibtx_debug_trace) {
        LOG(PLAN, DEBUG, "[epibtx t=", g_epibtx_debug_tick, "] build_impl r=", r, ": FAILED (all ops exhausted, restore desires=", old_desired, ")");
    }
    // Fix B: если все мои ops либо in_curr_chain blocks, либо CHAIN_DEAD_END
    // от push'нутых child'ей — сигналим caller'у backtrack. Иначе FAILED.
    if (chain_dead_end_enabled() && any_op_seen && !saw_non_chain_alternative) {
        return RetType::CHAIN_DEAD_END;
    }
    return RetType::FAILED;
}

// EPIBTX2 модель списков (рекурсия по запросу пользователя): для op агента r —
// строгие глубины [0, collide_from_depth) допускают до multi_max_deps_ блокеров (ВСЕХ
// пытаемся вытолкнуть — все обязаны перестроиться, иначе откат, skip op); на разрешённых
// [collide_from_depth, depth) — перебираем ВСЕХ блокеров, пытаемся вытолкнуть (неважно,
// вышло ли), затем СТАВИМ op (оставшиеся налезают коллайдерами).
//
// Откат — журнальный (как build_multi_conflict): in_multi_txn_=true на всю транзакцию,
// checkpoint+score_ckpt на каждый op; провал перестройки строгих → rollback_multi_undo
// атомарно откатывает ВСЮ рекурсивную цепочку (used_pos/edge + collide-списки + desires +
// visited), cur_score ← score_ckpt. Это снимает конфаунд «слабого солвера»: одиночный
// строгий блокер раньше скипал multi-blocker op (нет multi_conflict) → проседал на плотных
// картах. REJECTED (timeout) пропагируется вверх как в build_impl.
EPIBTX::RetType EPIBTX::build_impl_collide(uint32_t r) {
    if (recursion_counter % 4 == 0 && planner_deadline_reached(end_time)) {
        build_timed_out_ = true;
        return RetType::REJECTED;
    }

    const bool prev_in_txn = in_multi_txn_;
    in_multi_txn_ = true;

    if (visited[r] != visited_counter) {
        journal_visited_num(r);
        visited_num[r] = 0;
    }
    journal_visited_num(r);
    visited_num[r]++;
    journal_visited(r);
    visited[r] = visited_counter;
    journal_curr_visited(r);
    curr_visited[r] = visited_counter;

    const uint32_t old_desired = desires[r];
    const uint32_t revisit_cap = get_config().planner.epibt.revisit;
    const uint32_t chain_limit = get_config().planner.epibtx.chain_depth_limit;
    const auto &consec_wait = epibtx_deadlock_state().consec_wait_per_agent;
    const auto evictable = [&](uint32_t b) -> bool {
        return !(b < skipped_init_.size() && skipped_init_[b]) &&
               curr_visited[b] != visited_counter &&
               !(visited[b] == visited_counter && visited_num[b] >= revisit_cap) &&
               robots[b].priority > inheritance_priority;
    };

    std::vector<uint32_t> strict_b;
    std::vector<uint32_t> relaxed_b;
    for (const uint32_t desired: build_candidates(r)) {
        op_considered_run_++;
        const std::size_t checkpoint = multi_undo_log_.size();
        const double score_ckpt = cur_score;
        journal_desires(r);
        desires[r] = desired;

        const auto reject_op = [&]() {
            rollback_multi_undo(checkpoint);
            cur_score = score_ckpt;
        };

        if (!collect_collide_blockers(r, strict_b, relaxed_b)) {
            reject_op();
            continue;  // > multi_max_deps_ строгих блокеров → op нельзя
        }
        // Все строгие блокеры должны быть вытесняемы + не упереться в chain-cap.
        bool strict_pushable = true;
        for (const uint32_t b: strict_b) {
            if (!evictable(b)) {
                strict_pushable = false;
                break;
            }
        }
        if (!strict_pushable ||
            (!strict_b.empty() && (cur_push_chain_depth_ >= g_max_chain_depth ||
                                   cur_push_chain_depth_ >= chain_limit))) {
            reject_op();
            continue;  // строгого блокера не вытолкнуть → skip op
        }

        // STUCK-GATE: коллизию инициируют ТОЛЬКО агенты, застрявшие в WAIT >= порога
        // (collide_stuck_thr_). default 0 → off (любой коллизит). >0 → не-застрявшие
        // ведут себя как EPIBTX (берут free/push-ходы), давя thundering-herd в тесных
        // картах, где толпа НЕ-застрявших ломится коллайдерами разом.
        if (collide_stuck_thr_ > 0 && !relaxed_b.empty() &&
            (r >= consec_wait.size() || consec_wait[r] < collide_stuck_thr_)) {
            reject_op();
            continue;
        }

        // SCORE-GATE против over-commit'а: коллизия имеет смысл, только если прогресс
        // хода (diff·power, тот же член что в update_score) перевешивает штраф за
        // коллизии (worst-case: ни один relaxed-блокер не вытолкнется). Иначе
        // пропускаем op — берём следующий (free / дешевле), а не топим затор. На
        // tunnel «ставим всегда» без гейта = −99% (толпа застрявших ломится разом).
        if (collide_score_gate_ && !relaxed_b.empty()) {
            const int64_t progress = get_smart_dist(r, 0) - get_smart_dist(r, desired);
            const double op_value = static_cast<double>(progress) * objective_power[r];
            if (op_value <= collide_penalty_scaled_ * static_cast<double>(relaxed_b.size())) {
                reject_op();
                continue;
            }
        }

        // Транзакция: убираем ВСЕХ строгих блокеров, ставим r (владеет их слотами,
        // налезает коллайдером в relaxed-списки). Журнал + score_ckpt дают атомарный
        // откат всей рекурсивной цепочки при провале любого строгого блокера.
        for (const uint32_t b: strict_b) {
            remove_path(b);
        }
        add_path(r);

        // Каждый строгий блокер ОБЯЗАН перестроиться; иначе откат всей транзакции.
        RetType strict_result = RetType::ACCEPTED;
        for (const uint32_t b: strict_b) {
            recursion_counter++;
            recursion_total_++;
            cur_push_chain_depth_++;
            build_chain_used_ = true;
            const RetType res = build_impl_collide(b);
            cur_push_chain_depth_--;
            if (res != RetType::ACCEPTED) {
                strict_result = res;
                break;
            }
        }
        if (strict_result != RetType::ACCEPTED) {
            reject_op();
            if (strict_result == RetType::REJECTED) {
                in_multi_txn_ = prev_in_txn;
                return RetType::REJECTED;  // timeout — пропагируем вверх (как build_impl)
            }
            continue;  // FAILED/CHAIN_DEAD_END → следующий op
        }

        // Разрешённые блокеры: КАЖДОГО пытаемся вытолкнуть (remove → re-plan); не ушёл —
        // возвращаем на место (налезает коллайдером на r). op уже стоит в любом случае.
        for (const uint32_t b: relaxed_b) {
            if (!evictable(b) || cur_push_chain_depth_ >= g_max_chain_depth) {
                continue;  // не выталкиваем — b остаётся, коллизит с r
            }
            remove_path(b);
            recursion_counter++;
            recursion_total_++;
            cur_push_chain_depth_++;
            const RetType res = build_impl_collide(b);
            cur_push_chain_depth_--;
            if (res != RetType::ACCEPTED) {
                add_path(b);  // b не ушёл → коллизит с r
            }
        }

        op_accepted_run_++;
        in_multi_txn_ = prev_in_txn;
        return RetType::ACCEPTED;
    }

    journal_desires(r);
    desires[r] = old_desired;
    journal_curr_visited(r);
    curr_visited[r] = 0;
    in_multi_txn_ = prev_in_txn;
    return RetType::FAILED;
}

void EPIBTX::build(uint32_t r) {
    recursion_counter = 0;
    // Inheritance selection:
    // 1. WAIT_RETRY_PUSH: g_force_top_inheritance=true → 0.
    // 2. STUCK_PUSH: если consec_wait[r] >= LORR_EPIBTX_STUCK_PUSH_THR (default
    //    off/0), root inheritance = 0 → stuck-агент может push'нуть ближних.
    //    Применяется в main loop, не только retry. Адресует stuck без adaptive
    //    переключения целого режима — только конкретные stuck'и получают
    //    push override.
    // 3. Default: own priority.
    const int stuck_push_thr = static_cast<int>(get_config().planner.epibtx.stuck_push_thr);
    bool top_inherit = g_force_top_inheritance;
    if (!top_inherit && stuck_push_thr > 0) {
        const auto &stuck = epibtx_deadlock_state().consec_wait_per_agent;
        if (r < stuck.size() && stuck[r] >= stuck_push_thr) {
            top_inherit = true;
        }
    }
    inheritance_priority = top_inherit ? 0u : robots[r].priority;
    old_score = cur_score;
    cur_push_chain_depth_ = 0;
    cur_build_max_chain_depth_ = 0;
    build_chain_used_ = false;
    build_timed_out_ = false;
    // Multi-conflict per-build state. Журнал очищаем здесь (in_multi_txn_
    // гарантированно false вне build_multi_conflict), счётчик попыток сбрасываем
    // на каждый корневой build (как EPIBT5::build).
    multi_attempts_build_ = 0;
    in_multi_txn_ = false;
    multi_undo_log_.clear();
    // Alternating-bargaining: concession_balance — per-build scope. Чистим здесь
    // (НЕ per-solve: flagship делает несколько build() за solve, в т.ч. WAIT_RETRY-
    // цикл — per-solve scope протёк бы stale-балансом и заблокировал escape-эвикции).
    if (bargaining_enabled_) {
        concession_balance_.clear();
    }

    init_w_reasons();
    const auto &wrf = w_reasons();
    const bool tick_in_range = (g_epibtx_debug_tick >= wrf.tick_from &&
                                  g_epibtx_debug_tick <= wrf.tick_to);
    const bool wr_active = wrf.enabled && tick_in_range &&
                            g_wbuf_round_logs < wrf.max_per_round;
    g_wbuf_active = wr_active;
    if (wr_active) g_wbuf_attempts.clear();

    remove_path(r);
    const RetType outcome = build_impl(r);
    if (outcome != RetType::ACCEPTED) {
        add_path(r);
    }

    if (wr_active) {
        g_wbuf_active = false;
        const uint32_t final_d = desires[r];
        const bool is_w = (final_d == 0);
        // Check: agent had non-W ops available in robot_desires?
        bool had_non_w = false;
        for (uint32_t d : robot_desires[r]) {
            if (d != 0) { had_non_w = true; break; }
        }
        if (is_w && had_non_w) {
            // Aggregate outcome counts.
            int counts[9] = {0};
            for (const auto &a : g_wbuf_attempts) {
                if (a.outcome < 9) counts[a.outcome]++;
            }
            // Decode agent's current cell + target waypoint (если task targets есть).
            const uint32_t my_node = robots[r].node;
            const auto my_pos = get_graph().get_pos(my_node);
            const uint32_t my_cell_1based = my_pos.get_pos();
            const uint32_t cols_u = get_map().get_cols();
            const uint32_t my_row = (my_cell_1based > 0) ? ((my_cell_1based - 1) / cols_u) : 0;
            const uint32_t my_col = (my_cell_1based > 0) ? ((my_cell_1based - 1) % cols_u) : 0;
            const uint32_t my_dir = my_pos.get_dir();
            LOG(PLAN, DEBUG, "[w_reasons t=", g_epibtx_debug_tick, " agent=", r, "] got W. pos=(", my_row, ",", my_col, ",dir=", my_dir, ") priority=", robots[r].priority, " inherit=", inheritance_priority, " outcome=",
                (outcome == RetType::ACCEPTED) ? "ACCEPTED" :
                (outcome == RetType::REJECTED) ? "REJECTED" : "FAILED",
                " robot_desires.size=", robot_desires[r].size());
            LOG(PLAN, DEBUG, "  summary: attempts=", g_wbuf_attempts.size(), ", multi_conf=", counts[2], ", push_blocked={prio=", counts[3], ",revisit=", counts[4], ",in_chain=", counts[5], ",skipped=", counts[6], "}, ",
                "push_chain={accepted=", counts[1], ",failed=", counts[7], ",rejected=", counts[8], "}");
            const size_t cap = std::min<size_t>(g_wbuf_attempts.size(), 12);
            for (size_t i = 0; i < cap; i++) {
                const auto &a = g_wbuf_attempts[i];
                // Decode op's first target cell (after op[0] action).
                std::string target_str = "?";
                if (a.op_idx < get_operations().size()) {
                    const auto &poses_path = oneshot_poses_path(my_node, a.op_idx);
                    if (!poses_path.empty()) {
                        const uint32_t tcell_1b = poses_path[0];
                        if (tcell_1b > 0) {
                            const uint32_t tr = (tcell_1b - 1) / cols_u;
                            const uint32_t tc = (tcell_1b - 1) % cols_u;
                            target_str = "(" + std::to_string(tr) + "," + std::to_string(tc) + ")";
                        }
                    }
                }
                if (a.blocker == static_cast<uint32_t>(-1)) {
                    LOG(PLAN, DEBUG, "    op=", a.op_idx, "(", op_to_string(a.op_idx), ") target_d1=", target_str, " → ", outcome_str(a.outcome));
                    if (a.outcome == 2 && !a.multi_blockers.empty()) {
                        // Print up to first 6 unique blockers for multi_conflict.
                        std::vector<uint32_t> uniq;
                        for (const auto &t : a.multi_blockers) {
                            const uint32_t bid = std::get<3>(t);
                            if (std::find(uniq.begin(), uniq.end(), bid) == uniq.end()) {
                                uniq.push_back(bid);
                            }
                        }
                        const size_t bcap = std::min<size_t>(a.multi_blockers.size(), 8);
                        for (size_t k = 0; k < bcap; k++) {
                            const auto &t = a.multi_blockers[k];
                            const uint32_t d_blk = std::get<0>(t);
                            const uint32_t ty_blk = std::get<1>(t);
                            const uint32_t id_blk = std::get<2>(t);
                            const uint32_t bid = std::get<3>(t);
                            std::string b_pos = "?";
                            uint32_t b_dir = 0, b_pri = 0;
                            if (bid < robots.size()) {
                                const uint32_t bn = robots[bid].node;
                                const auto bpp = get_graph().get_pos(bn);
                                const uint32_t bc = bpp.get_pos();
                                if (bc > 0) {
                                    const uint32_t bbr = (bc - 1) / cols_u;
                                    const uint32_t bbc = (bc - 1) % cols_u;
                                    b_pos = "(" + std::to_string(bbr) + "," + std::to_string(bbc) + ")";
                                    b_dir = bpp.get_dir();
                                }
                                b_pri = robots[bid].priority;
                            }
                            std::string slot;
                            if (ty_blk == 0) {
                                const uint32_t cr = (id_blk > 0) ? (id_blk - 1) / cols_u : 0;
                                const uint32_t cc = (id_blk > 0) ? (id_blk - 1) % cols_u : 0;
                                slot = "v=(" + std::to_string(cr) + "," + std::to_string(cc) + ")";
                            } else {
                                slot = "e=#" + std::to_string(id_blk);
                            }
                            LOG(PLAN, DEBUG, "        d=", d_blk, " ", slot, " by a", bid, "@", b_pos, ",dir=", b_dir, " prio=", b_pri);
                        }
                        if (a.multi_blockers.size() > bcap) {
                            LOG(PLAN, DEBUG, "        ... (", a.multi_blockers.size() - bcap, " more reservations not shown)");
                        }
                        LOG(PLAN, DEBUG, "        unique_blockers=", uniq.size());
                    }
                } else {
                    // Decode blocker's current position too.
                    std::string blocker_pos = "?";
                    if (a.blocker < robots.size()) {
                        const uint32_t bnode = robots[a.blocker].node;
                        const auto bp = get_graph().get_pos(bnode);
                        const uint32_t bcell = bp.get_pos();
                        if (bcell > 0) {
                            const uint32_t br = (bcell - 1) / cols_u;
                            const uint32_t bc = (bcell - 1) % cols_u;
                            blocker_pos = "(" + std::to_string(br) + "," + std::to_string(bc) +
                                          ",dir=" + std::to_string(bp.get_dir()) + ")";
                        }
                    }
                    LOG(PLAN, DEBUG, "    op=", a.op_idx, "(", op_to_string(a.op_idx), ") target_d1=", target_str, " → ", outcome_str(a.outcome), " blocker=a", a.blocker, "@", blocker_pos, " prio=",
                                  a.blocker < robots.size() ? robots[a.blocker].priority : 0u);
                }
            }
            if (g_wbuf_attempts.size() > cap) {
                LOG(PLAN, DEBUG, "    ... (", g_wbuf_attempts.size() - cap, " more attempts not shown)");
            }
            g_wbuf_round_logs++;
        }
    }

    build_total_run_++;
    if (build_chain_used_) {
        push_chain_count_run_++;
        push_chain_depths_sum_run_ += cur_build_max_chain_depth_;
        push_chain_depth_buckets_run_[push_chain_bucket_index(cur_build_max_chain_depth_)]++;
    }
    if (outcome == RetType::ACCEPTED) {
        if (build_chain_used_) {
            build_accept_via_chain_run_++;
        } else {
            build_accept_first_try_run_++;
        }
    } else if (build_timed_out_) {
        build_timeout_run_++;
    } else {
        build_rejected_run_++;
    }
}


} // namespace straple

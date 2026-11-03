# Говнокод

Тут везде показаны примеры и возможно еще то во что их превратить. Нужно не только тут искать, но и вообще в целом везде смотреть по всему коду искать похожую херню

## 0

mutable очень плохо юзать

## 1

[[nodiscard]] inline uint32_t push_chain_bucket_index(uint32_t depth) {
if (depth == 0) {
return 0;
}
if (depth == 1) {
return 1;
}
if (depth == 2) {
return 2;
}
if (depth == 3) {
return 3;
}
if (depth <= 5) {
return 4;
}
if (depth <= 10) {
return 5;
}
if (depth <= 20) {
return 6;
}
return 7;
}

## 2

Вот эти все геттеры

// Диагностика рекурсии EPIBTX::build за окно (см. epibtx_series.hpp).
void reset_recursion_total() { recursion_total_ = 0; }
[[nodiscard]] uint64_t get_recursion_total() const { return recursion_total_; }

// Глубина push-chain рекурсии за окно (см. epibtx_series.hpp, под LORR_STATS).
[[nodiscard]] uint32_t get_max_push_chain_depth() const { return max_push_chain_depth_run_; }
[[nodiscard]] uint64_t get_push_chain_depths_sum() const { return push_chain_depths_sum_run_; }
[[nodiscard]] uint64_t get_push_chain_count() const { return push_chain_count_run_; }

// Диагностика солвера за окно (под LORR_STATS, иначе StatCounter→0). Эти поля
// УЖЕ накапливаются в build()/solve() (epibtx_build.cpp / epibtx_solve.cpp),
// но раньше уходили только в log-only DiagDumpInput. Getter'ы поднимают их в
// EpibtxCallStat → metrics.planner.epibtx.* / .series.* (кривые «как решал
// планер»). Все StatCounter: в submission компилируются в 0, нулевой overhead.
[[nodiscard]] uint64_t get_build_total() const { return build_total_run_; }
[[nodiscard]] uint64_t get_build_accept_first_try() const { return build_accept_first_try_run_; }
[[nodiscard]] uint64_t get_build_accept_via_chain() const { return build_accept_via_chain_run_; }
[[nodiscard]] uint64_t get_build_rejected() const { return build_rejected_run_; }
[[nodiscard]] uint64_t get_build_timeout() const { return build_timeout_run_; }
[[nodiscard]] uint64_t get_op_considered() const { return op_considered_run_; }
[[nodiscard]] uint64_t get_op_accepted() const { return op_accepted_run_; }
[[nodiscard]] uint64_t get_agents_wait_final() const { return agents_with_wait_final_; }
[[nodiscard]] uint64_t get_agents_move_final() const { return agents_with_movement_final_; }
// Агентов, которых солвер пропустил на init (forced-F не зарезервировался — edges6
// collided): per-boundary всплеск = локальный gridlock, который планер бросил.
[[nodiscard]] uint64_t get_agents_skipped_init_final() const { return agents_skipped_init_final_; }
// Фазовые тайминги solve (мкс): пик solve_ms = build-bound vs solve-loop-bound
// vs cleanup-bound. LORR_STAT-gated chrono, считаются раз на solve (не на агента).
[[nodiscard]] uint64_t get_phase_solve_loop_us() const { return phase_solve_loop_us_; }
[[nodiscard]] uint64_t get_phase_cleanup_us() const { return phase_cleanup_us_; }
[[nodiscard]] uint64_t get_phase_preprocess_us() const { return phase_preprocess_us_; }
[[nodiscard]] uint64_t get_phase_init_smart_dist_us() const { return phase_init_smart_dist_us_; }

## 3
Вот эти все StatCounter перенести в отдельную структуру, которая как раз хранит информацию о статистике: EPIBTXInfo

StatCounter<uint64_t> op_considered_run_ = 0;
StatCounter<uint64_t> op_accepted_run_ = 0;
StatCounter<uint64_t> op_multi_conflict_skip_run_ = 0;
// Multi-conflict backtracking диагностика (порт EPIBT5). Активны только
// при config.planner.epibt.multi_conflict; при OFF остаются нулевыми.
StatCounter<uint64_t> op_multi_conflict_attempt_run_ = 0;
StatCounter<uint64_t> op_multi_conflict_resolved_run_ = 0;
StatCounter<uint64_t> op_multi_conflict_overflow_skip_run_ = 0;
StatCounter<uint64_t> op_multi_conflict_attempt_limit_skip_run_ = 0;

## 4

AgentPriority почему-то лежит в epibtx папке, хотя это вообще отдельная штука

## 5

не нужно писать реализацию кода в .hpp файле, реализация должна быть в .cpp файле

## 6

В папке pepibtx почему-то лежат во первых два разных планера, а во вторых вообще не PEPIBTX. Должно быть все грамотно по папкам разбито, а не вот эта херня

## 7

убрать signal_backtrace.cpp

## 8

папку с большим колво файлов .cpp, .hpp разбить на папки, например environment

## 9

большие файлы разбивать на более мелкие, сгруппированные по логике


#include <planner/epibtx_lns/epibtx_lns.hpp>

#include <environment/graph.hpp>
#include <environment/heuristic_matrix.hpp>
#include <environment/info.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/log.hpp>
#include <utils/stats.hpp>
#include <utils/time.hpp>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <vector>


namespace straple {

namespace {

[[nodiscard]] bool env_flag(const char *name) {
    const char *p = std::getenv(name);
    return (p != nullptr && p[0] != '\0' && (p[0] != '0' || p[1] != '\0'));
}

// Ablation gates (для локализации root cause провала LNS на тесных картах).
[[nodiscard]] bool lns_no_shuffle() {
    static const bool v = env_flag("LORR_LNS_NO_SHUFFLE");
    return v;
}
[[nodiscard]] bool lns_strict_consider() {
    static const bool v = env_flag("LORR_LNS_STRICT_CONSIDER");
    return v;
}
[[nodiscard]] bool lns_best_incumbent() {
    static const bool v = env_flag("LORR_LNS_BEST_INCUMBENT");
    return v;
}
[[nodiscard]] bool lns_skip_loop() {
    static const bool v = env_flag("LORR_LNS_SKIP_LOOP");
    return v;
}
[[nodiscard]] bool lns_double_base() {
    static const bool v = env_flag("LORR_LNS_DOUBLE_BASE");
    return v;
}
[[nodiscard]] bool lns_priority_gate() {
    static const bool v = env_flag("LORR_LNS_PRIORITY_GATE");
    return v;
}
// LNS-02 skip-on-best (задача 29) для single-thread EPIBTX_LNS::solve() sweep:
// агент уже на лучшем op (desires[r]==robot_desires[r][0]) → try_build(r) =
// гарантированный no-op (снять путь → best всё ещё feasible → вернуть тот же op).
// Пропуск экономит sweep-бюджет → больше эффективных свипов там, где LNS реально
// двигает (dense/rand +10-24% vs plain). default off → байт-в-байт.
[[nodiscard]] bool lns_skip_on_best() {
    static const bool v = env_flag("LORR_EPIBTX_LNS_SKIP_ON_BEST");
    return v;
}

// B1: рандомизированный revisit-лимит per portfolio-instance.
// LORR_EPIBTX_LNS_RAND_REVISIT=lo:hi (lo>=1, hi>=lo) → каждый solve() семплит
// revisit ∈ [lo,hi] из своего rnd. Не задан / некорректен → disabled → инстанс
// использует config-дефолт (байт-в-байт прежний LNS). Разделитель ':' (не ','),
// чтобы значение проходило через benchmark.py --env-sweep (он split'ит по ',').
struct RandRevisitCfg {
    bool enabled = false;
    uint32_t lo = 0;
    uint32_t hi = 0;
};
[[nodiscard]] const RandRevisitCfg &rand_revisit_cfg() {
    static const RandRevisitCfg cfg = []() {
        RandRevisitCfg c;
        const char *p = std::getenv("LORR_EPIBTX_LNS_RAND_REVISIT");
        if (p != nullptr && p[0] != '\0') {
            int lo = 0;
            int hi = 0;
            if (std::sscanf(p, "%d:%d", &lo, &hi) == 2 && lo >= 1 && hi >= lo) {
                c.enabled = true;
                c.lo = static_cast<uint32_t>(lo);
                c.hi = static_cast<uint32_t>(hi);
            }
        }
        return c;
    }();
    return cfg;
}

// B2: стохастический prune push-chain (LORR_EPIBTX_LNS_PRUNE_PROB=p, p∈(0,1)).
// С шансом p пропустить вытеснение блокера (continue на следующий op) — дешевле
// обход, больше LNS-итераций за бюджет, разные инстансы рубят разные ветки →
// разнообразие best-of-N. p<=0 / не задан / вне (0,1) → disabled (rnd не трогается
// → байт-в-байт прежний LNS).
[[nodiscard]] double lns_prune_prob() {
    static const double v = []() {
        const char *p = std::getenv("LORR_EPIBTX_LNS_PRUNE_PROB");
        if (p == nullptr || p[0] == '\0') {
            return 0.0;
        }
        const double x = std::atof(p);
        return (x > 0.0 && x < 1.0) ? x : 0.0;
    }();
    return v;
}

// Threshold-accepting: допуск ухудшения cur_score за один accept (см.
// EPIBTX_LNS::anneal_tol_). LORR_LNS_ANNEAL_TOL=<double>, <=0 / не задан → 0
// (строгий hill-climb, байт-в-байт прежний LNS).
[[nodiscard]] double lns_anneal_tol() {
    static const double v = []() {
        const char *p = std::getenv("LORR_LNS_ANNEAL_TOL");
        if (p == nullptr || p[0] == '\0') {
            return 0.0;
        }
        const double x = std::atof(p);
        return x > 0.0 ? x : 0.0;
    }();
    return v;
}

// Рандомизация порядка перебора операций в рекурсии try_build
// (LORR_LNS_RAND_OP_ORDER=p, p∈(0,1]): с шансом p начать перебор robot_desires[r]
// со случайного смещения (rotate) вместо sorted best-first. Каждый инстанс
// portfolio (свой rnd) исследует разные цепочки вытеснения → разнообразие
// best-of-N. Порог в миллионных долях для сравнения с rnd.get(1,1000000).
// p<=0 / не задан / вне (0,1] → 0 (sorted, байт-в-байт прежний LNS).
[[nodiscard]] int64_t lns_rand_op_order_threshold() {
    static const int64_t v = []() {
        const char *p = std::getenv("LORR_LNS_RAND_OP_ORDER");
        if (p == nullptr || p[0] == '\0') {
            return int64_t{0};
        }
        const double x = std::atof(p);
        return (x > 0.0 && x <= 1.0) ? static_cast<int64_t>(x * 1000000.0) : int64_t{0};
    }();
    return v;
}

// Multi-conflict в LNS-рекурсии (LORR_LNS_MULTI_CONFLICT=1): при to_r==-2 (op
// заблокирован ≥2 агентами) разрешать коллизию через conflict-граф
// (collect_conflicts → build_multi_conflict), consider()-гейт + откат. Default
// off → ветка не входит, байт-в-байт прежний LNS (skip multi-blocker).
[[nodiscard]] bool lns_multi_conflict_enabled() {
    static const bool v = env_flag("LORR_LNS_MULTI_CONFLICT");
    return v;
}

// Лимит multi-conflict попыток за solve() (бюджет на рекурсивное разрешение —
// аккуратное ограничение, чтобы рекурсия не работала слишком долго).
[[nodiscard]] uint32_t lns_multi_max_attempts() {
    static const uint32_t v = []() {
        const char *p = std::getenv("LORR_LNS_MULTI_MAX_ATTEMPTS");
        if (p == nullptr || p[0] == '\0') {
            return uint32_t{100000};
        }
        const long parsed = std::atol(p);
        return parsed > 0 ? static_cast<uint32_t>(parsed) : uint32_t{100000};
    }();
    return v;
}

// Spatial-cluster destroy оператор (default-off). См. EPIBTX_LNS::try_cluster_destroy.
[[nodiscard]] bool lns_cluster_destroy() {
    static const bool v = env_flag("LORR_LNS_CLUSTER_DESTROY");
    return v;
}
// Размер кластера K (r + до K-1 соседей). default 3, clamp >= 2.
[[nodiscard]] uint32_t lns_cluster_k() {
    static const uint32_t v = []() {
        const char *p = std::getenv("LORR_LNS_CLUSTER_K");
        if (p == nullptr || p[0] == '\0') {
            return uint32_t{3};
        }
        const long x = std::atol(p);
        return x >= 2 ? static_cast<uint32_t>(x) : uint32_t{3};
    }();
    return v;
}
// Chebyshev-радиус соседства (по клеткам). default 2, clamp >= 1.
[[nodiscard]] uint32_t lns_cluster_radius() {
    static const uint32_t v = []() {
        const char *p = std::getenv("LORR_LNS_CLUSTER_RADIUS");
        if (p == nullptr || p[0] == '\0') {
            return uint32_t{2};
        }
        const long x = std::atol(p);
        return x >= 1 ? static_cast<uint32_t>(x) : uint32_t{2};
    }();
    return v;
}

// Path-walk destroy оператор (MAPF-LNS2-style, infinity-кампания): random walk
// HM-спуском от клетки WAIT-stuck seed-агента к его цели, собирая агентов,
// физически сидящих на маршруте (pos_to_robot_ снапшот) → joint destroy +
// repair seed-first. См. EPIBTX_LNS::try_pathwalk_destroy. default-off.
[[nodiscard]] bool lns_pathwalk_destroy() {
    static const bool v = env_flag("LORR_LNS_PATHWALK_DESTROY");
    return v;
}
// Длина прогулки (клеток HM-спуска). default 8, clamp >= 2.
[[nodiscard]] uint32_t lns_pathwalk_len() {
    static const uint32_t v = []() {
        const char *p = std::getenv("LORR_LNS_PATHWALK_LEN");
        if (p == nullptr || p[0] == '\0') {
            return uint32_t{8};
        }
        const long x = std::atol(p);
        return x >= 2 ? static_cast<uint32_t>(x) : uint32_t{8};
    }();
    return v;
}
// Cap набора (seed + блокеры). default 6, clamp >= 2.
[[nodiscard]] uint32_t lns_pathwalk_k() {
    static const uint32_t v = []() {
        const char *p = std::getenv("LORR_LNS_PATHWALK_K");
        if (p == nullptr || p[0] == '\0') {
            return uint32_t{6};
        }
        const long x = std::atol(p);
        return x >= 2 ? static_cast<uint32_t>(x) : uint32_t{6};
    }();
    return v;
}

} // namespace

bool EPIBTX_LNS::consider() {
    if (lns_strict_consider()) {
        return old_score <= cur_score;
    }
    return old_score - anneal_tol_ - 1e-6 <= cur_score;
}

EPIBTX_LNS::RetType EPIBTX_LNS::try_build(uint32_t r, uint32_t &counter) {
    if (counter % 4 == 0 && planner_deadline_reached(end_time)) {
        return RetType::REJECTED;
    }

    if (visited[r] != visited_counter) {
        visited_num[r] = 0;
    }
    visited_num[r]++;
    visited[r] = visited_counter;
    curr_visited[r] = visited_counter;

    const double prune_prob = lns_prune_prob();
    const int64_t prune_threshold = static_cast<int64_t>(prune_prob * 1000000.0);
    const uint32_t old_desired = desires[r];
    const std::vector<uint32_t> &candidate_ops = robot_desires[r];
    const uint32_t op_count = static_cast<uint32_t>(candidate_ops.size());
    uint32_t op_start = 0;
    const int64_t rand_op_threshold = lns_rand_op_order_threshold();
    if (rand_op_threshold > 0 && op_count > 1 &&
        rnd.get(1, 1000000) <= rand_op_threshold) {
        op_start = static_cast<uint32_t>(rnd.get(0, op_count - 1));
    }
    for (uint32_t op_k = 0; op_k < op_count; op_k++) {
        const uint32_t desired = candidate_ops[(op_start + op_k) % op_count];
        desires[r] = desired;
        const uint32_t to_r = get_used(r);
        if (to_r == static_cast<uint32_t>(-1)) {
            add_path(r);
            if (consider()) {
                return RetType::ACCEPTED;
            } else {
                remove_path(r);
                desires[r] = old_desired;
                return RetType::REJECTED;
            }
        } else if (to_r != static_cast<uint32_t>(-2)) {
            ASSERT(to_r < robots.size(), 350, "invalid to_r");

            // Skipped agents имеют partial reservation (force-or-skip) — часть
            // slots может быть owned кем-то другим. remove_path(to_r) упадёт
            // на ASSERT 321/323. Это та же защита, что EPIBTX::build_impl
            // делает на skipped_init_ перед push в conflict chain.
            if (to_r < skipped_init_.size() && skipped_init_[to_r]) {
                continue;
            }

            const uint32_t revisit_limit = effective_revisit_ != 0
                    ? effective_revisit_
                    : get_config().planner.epibt.revisit;
            if (curr_visited[to_r] == visited_counter ||
                (visited[to_r] == visited_counter && visited_num[to_r] >= revisit_limit) ||
                (lns_priority_gate() && robots[to_r].priority <= inheritance_priority)) {
                continue;
            }

            if (prune_prob > 0.0 && rnd.get(1, 1000000) <= prune_threshold) {
                continue;
            }

            remove_path(to_r);
            add_path(r);

            const RetType res = try_build(to_r, ++counter);
            if (res == RetType::ACCEPTED) {
                return res;
            } else if (res == RetType::REJECTED) {
                remove_path(r);
                add_path(to_r);
                desires[r] = old_desired;
                return res;
            }

            remove_path(r);
            add_path(to_r);
        } else if (lns_multi_conflict_enabled() &&
                   lns_multi_attempts_ < lns_multi_max_attempts()) {
            // to_r == -2: op заблокирован ≥2 различными агентами. Разрешаем
            // коллизию через conflict-граф (порт base build_multi_conflict в
            // LNS-рекурсию): собрать блокеров (bounded multi_max_deps_), если все
            // вытесняемы — транзакционно снять их, поставить r, реплонировать
            // совместно; принять только если consider() не ухудшил score, иначе
            // откатить (rollback_multi_undo). Default off → ветка не входит.
            const auto conflicts = collect_conflicts(r);
            if (!conflicts.overflow && !conflicts.has_skipped_blocker &&
                conflicts.agents.size() >= 2 && can_inherit_all(conflicts.agents)) {
                lns_multi_attempts_++;
                const std::size_t multi_checkpoint = multi_undo_log_.size();
                const double score_before_multi = cur_score;
                const RetType res = build_multi_conflict(r, conflicts.agents);
                if (res == RetType::ACCEPTED) {
                    if (consider()) {
                        return RetType::ACCEPTED;
                    }
                    rollback_multi_undo(multi_checkpoint);
                    cur_score = score_before_multi;
                } else if (res == RetType::REJECTED) {
                    desires[r] = old_desired;
                    return RetType::REJECTED;
                }
            }
        }
    }

    desires[r] = old_desired;
    curr_visited[r] = 0;
    return RetType::FAILED;
}

void EPIBTX_LNS::try_build(uint32_t r) {
    old_score = cur_score;
    if (lns_priority_gate()) {
        inheritance_priority = robots[r].priority;
    }
    remove_path(r);
    uint32_t counter = 0;
    if (try_build(r, counter) != RetType::ACCEPTED) {
        add_path(r);
    }
}

void EPIBTX_LNS::try_cluster_destroy(uint32_t r) {
    const uint32_t cluster_k = lns_cluster_k();
    const uint32_t radius = lns_cluster_radius();
    const Position pr = get_graph().get_pos(robots[r].node);

    // Кластер: r + до K-1 ближайших (Chebyshev radius по клеткам) не-skipped агентов.
    // order даёт power-desc порядок → кластер собирается и переразмещается по приоритету.
    std::vector<uint32_t> cluster;
    cluster.push_back(r);
    for (const uint32_t a : order) {
        if (cluster.size() >= cluster_k) {
            break;
        }
        if (a == r) {
            continue;
        }
        if (a < skipped_init_.size() && skipped_init_[a]) {
            continue;
        }
        const Position pa = get_graph().get_pos(robots[a].node);
        const uint32_t dr = pr.get_row() >= pa.get_row() ? pr.get_row() - pa.get_row()
                                                         : pa.get_row() - pr.get_row();
        const uint32_t dc = pr.get_col() >= pa.get_col() ? pr.get_col() - pa.get_col()
                                                         : pa.get_col() - pr.get_col();
        if (std::max(dr, dc) <= radius) {
            cluster.push_back(a);
        }
    }
    if (cluster.size() < 2) {
        return;
    }

    const double score_before = cur_score;
    std::vector<uint32_t> saved_desires;
    saved_desires.reserve(cluster.size());
    for (const uint32_t a : cluster) {
        saved_desires.push_back(desires[a]);
    }

    // Destroy: снять все пути кластера (их клетки освобождаются друг для друга).
    for (const uint32_t a : cluster) {
        remove_path(a);
    }

    // Repair: жадно переразместить (best-first op, иначе WAIT-op 0).
    std::vector<uint32_t> placed;
    placed.reserve(cluster.size());
    bool ok = true;
    for (const uint32_t a : cluster) {
        bool done = false;
        for (const uint32_t cand : robot_desires[a]) {
            desires[a] = cand;
            if (get_used(a) == static_cast<uint32_t>(-1)) {
                add_path(a);
                placed.push_back(a);
                done = true;
                break;
            }
        }
        if (!done) {
            desires[a] = 0;
            if (get_used(a) == static_cast<uint32_t>(-1)) {
                add_path(a);
                placed.push_back(a);
                done = true;
            }
        }
        if (!done) {
            ok = false;
            break;
        }
    }

    if (ok && cur_score >= score_before - 1e-6) {
        for (const uint32_t a : cluster) {
            visited[a] = visited_counter;
        }
        return;
    }

    // Откат к снапшоту: снять размещённые, восстановить desires, добавить все
    // (сохранённое состояние валидно — кластер сосуществовал с не-кластером).
    for (const uint32_t a : placed) {
        remove_path(a);
    }
    for (uint32_t i = 0; i < cluster.size(); i++) {
        desires[cluster[i]] = saved_desires[i];
    }
    for (const uint32_t a : cluster) {
        add_path(a);
    }
}

void EPIBTX_LNS::try_pathwalk_destroy(uint32_t r) {
    const uint32_t walk_len = lns_pathwalk_len();
    const uint32_t set_cap = lns_pathwalk_k();
    const uint32_t target = robots[r].target;
    if (target == 0 || pos_to_robot_.empty()) {
        return;
    }

    // Random walk HM-спуском: из текущей клетки seed'а к его цели, каждый шаг —
    // случайный сосед, СНИЖАЮЩИЙ HM (facing-agnostic, узел dir=0). Агенты,
    // сидящие на клетках маршрута (pre-solve снапшот pos_to_robot_), попадают
    // в destroy-набор — это физические блокеры будущего пути seed'а.
    std::vector<uint32_t> walk_set;
    walk_set.push_back(r);
    Position walk_pos = get_graph().get_pos(robots[r].node);
    for (uint32_t step = 0; step < walk_len && walk_set.size() < set_cap; step++) {
        const uint32_t cur_node =
                get_graph().get_node(Position(walk_pos.get_row(), walk_pos.get_col(), 0));
        const uint32_t cur_h = get_hm().get(cur_node, target);
        if (cur_h == HeuristicMatrix::kInvalidDist || cur_h == 0) {
            break;
        }
        Position descent_options[4];
        uint32_t descent_count = 0;
        for (uint32_t dir = 0; dir < 4; dir++) {
            const Position neighbor =
                    Position(walk_pos.get_row(), walk_pos.get_col(), dir).move_forward();
            if (!neighbor.is_valid()) {
                continue;
            }
            const uint32_t neighbor_node =
                    get_graph().get_node(Position(neighbor.get_row(), neighbor.get_col(), 0));
            if (neighbor_node == 0) {
                continue;
            }
            const uint32_t neighbor_h = get_hm().get(neighbor_node, target);
            if (neighbor_h == HeuristicMatrix::kInvalidDist || neighbor_h >= cur_h) {
                continue;
            }
            descent_options[descent_count] = neighbor;
            descent_count++;
        }
        if (descent_count == 0) {
            break;
        }
        walk_pos = descent_options[descent_count == 1
                                           ? 0
                                           : rnd.get(0, descent_count - 1)];
        const uint32_t walk_cell = walk_pos.get_pos();
        if (walk_cell < pos_to_robot_.size()) {
            const uint32_t occupant = pos_to_robot_[walk_cell];
            if (occupant != static_cast<uint32_t>(-1) && occupant != r
                && !(occupant < skipped_init_.size() && skipped_init_[occupant])
                && std::find(walk_set.begin(), walk_set.end(), occupant)
                           == walk_set.end()) {
                walk_set.push_back(occupant);
            }
        }
    }
    if (walk_set.size() < 2) {
        return;
    }

    // Destroy + repair seed-first (тот же скелет, что try_cluster_destroy):
    // отнять клетки у блокеров в пользу застрявшего, откат при ухудшении score.
    const double score_before = cur_score;
    std::vector<uint32_t> saved_desires;
    saved_desires.reserve(walk_set.size());
    for (const uint32_t a : walk_set) {
        saved_desires.push_back(desires[a]);
    }
    for (const uint32_t a : walk_set) {
        remove_path(a);
    }
    std::vector<uint32_t> placed;
    placed.reserve(walk_set.size());
    bool ok = true;
    for (const uint32_t a : walk_set) {
        bool done = false;
        for (const uint32_t cand : robot_desires[a]) {
            desires[a] = cand;
            if (get_used(a) == static_cast<uint32_t>(-1)) {
                add_path(a);
                placed.push_back(a);
                done = true;
                break;
            }
        }
        if (!done) {
            desires[a] = 0;
            if (get_used(a) == static_cast<uint32_t>(-1)) {
                add_path(a);
                placed.push_back(a);
                done = true;
            }
        }
        if (!done) {
            ok = false;
            break;
        }
    }
    if (ok && cur_score >= score_before - 1e-6) {
        for (const uint32_t a : walk_set) {
            visited[a] = visited_counter;
        }
        return;
    }
    for (const uint32_t a : placed) {
        remove_path(a);
    }
    for (uint32_t i = 0; i < walk_set.size(); i++) {
        desires[walk_set[i]] = saved_desires[i];
    }
    for (const uint32_t a : walk_set) {
        add_path(a);
    }
}

EPIBTX_LNS::EPIBTX_LNS(World &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                       uint32_t threads)
    : EPIBTX(robots, end_time, operations, threads) {
}

EPIBTX_LNS::EPIBTX_LNS(World &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                       uint32_t threads, bool collide_enabled)
    : EPIBTX(robots, end_time, operations, threads, collide_enabled) {
}

EPIBTX_LNS::EPIBTX_LNS(World &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                       const std::vector<std::vector<int64_t>> &shared_smart_dist_dp,
                       const std::vector<std::vector<uint32_t>> &shared_robot_desires,
                       uint32_t threads)
    : EPIBTX(robots, end_time, operations, shared_smart_dist_dp, shared_robot_desires, threads) {
}

void EPIBTX_LNS::solve(uint64_t seed) {
    reset_recursion_total();
    rnd = Randomizer(seed);
    lns_multi_attempts_ = 0;
    const RandRevisitCfg &rr = rand_revisit_cfg();
    effective_revisit_ = rr.enabled ? static_cast<uint32_t>(rnd.get(rr.lo, rr.hi)) : 0u;
    EPIBTX::solve();
    if (lns_double_base()) {
        EPIBTX::solve();
    }

    // Operation inheritance (warm-start): baseline EPIBTX::solve() выше построил
    // решение, ПОХОЖЕЕ на план прошлого boundary — objective смещён prefix-bias
    // (inherit_bias_active_ выставлен в async_step_planner перед clear(), clear()
    // его не сбрасывает). Снимаем bias и пере-считываем ЧИСТЫЙ objective
    // (smart_dist_dp + сортировку robot_desires), СОХРАНИВ desires/резервации
    // pass 1 — дальше LNS destroy/repair крутит true objective, стартуя из
    // inherited-like решения, а не WWW. Зеркало multi-pass ветки в
    // async_step_planner.cpp::worker_loop. op_inherit=false ИЛИ cold-start
    // (bias не активен) → no-op → байт-в-байт прежний LNS.
    if (get_config().planner.epibtx.op_inherit && inherit_bias_active_) {
        recompute_objective_unbiased();
    }

    lns_sweeps_ = 0;
    lns_sweeps_accepted_ = 0;
    lns_recursion_ = 0;
    lns_solve_time_ms_ = 0.0;

    const bool cluster_on = lns_cluster_destroy();
    const bool pathwalk_on = lns_pathwalk_destroy();
    const bool skip_on_best = lns_skip_on_best();
    const uint32_t cluster_cap = static_cast<uint32_t>(robots.size()) / 8 + 1;
    auto call_epibtx = [&]() {
        visited_counter++;
        uint32_t cluster_attempts = 0;
        uint32_t pathwalk_attempts = 0;
        for (const uint32_t r: order) {
            if (planner_deadline_reached(end_time)) {
                break;
            }
            // Skipped agents имеют partial reservation; try_build начинается
            // с remove_path(r) который упадёт на ASSERT 321 (см. EPIBTX::solve
            // skipped guard на line 1254).
            if (r < skipped_init_.size() && skipped_init_[r]) {
                continue;
            }
            // LNS-02 skip-on-best: агент на лучшем op → try_build = no-op, пропускаем
            // ДО дорогого remove/rebuild. desires[r]==0 (WAIT-stuck) НЕ пропускаем —
            // best≠0 у движимых, а WAIT-агенты нужны cluster-destroy ниже.
            if (skip_on_best && !robot_desires[r].empty()
                && desires[r] == robot_desires[r][0]) {
                continue;
            }
            if (visited[r] != visited_counter) {
                try_build(r);
                // Cluster-destroy (default-off): r не сдвинулся (остался WAIT) →
                // single-agent repair застрял в локальном оптимуме; пробуем снять
                // и переразместить spatial-кластер. Cap на свип ограничивает бюджет.
                if (cluster_on && desires[r] == 0 && cluster_attempts < cluster_cap) {
                    try_cluster_destroy(r);
                    cluster_attempts++;
                }
                // Path-walk destroy (default-off, infinity-кампания): для
                // WAIT-stuck агента снять его + агентов на его HM-маршруте и
                // переразместить seed-first (обычные свипы после конвергенции
                // всё равно жгут бюджет впустую — accept_rate 0.0-0.17).
                if (pathwalk_on && desires[r] == 0
                    && pathwalk_attempts < cluster_cap) {
                    try_pathwalk_destroy(r);
                    pathwalk_attempts++;
                }
            }
        }
    };

    const bool no_shuffle = lns_no_shuffle();
    // C1: config-backed threshold-accepting с RANDOM-гейтом поверх legacy env.
    // tol=0 (default) → cfg_anneal_eff=0 → saved_anneal_tol=max(0,0)=0 → байт-в-байт.
    const auto &cfg_epibtx = get_config().planner.epibtx;
    const bool cfg_anneal_active =
            cfg_epibtx.lns_anneal_tol > 0.0 &&
            (!cfg_epibtx.lns_anneal_tol_random_only || get_map_type() == MapType::RANDOM);
    const double cfg_anneal_eff = cfg_anneal_active ? cfg_epibtx.lns_anneal_tol : 0.0;
    const double saved_anneal_tol = std::max(lns_anneal_tol(), cfg_anneal_eff);
    const bool best_incumbent = lns_best_incumbent() || saved_anneal_tol > 0.0;
    const bool skip_loop = lns_skip_loop();

    double best_score = cur_score;
    std::vector<uint32_t> best_desires = desires;

    bool strict_converged = false;
    double prev_sweep_score = cur_score;
    LORR_STAT(Timer lns_timer);
    LORR_STAT(const uint64_t lns_recursion_before = get_recursion_total());
    while (!skip_loop && !planner_deadline_reached(end_time)) {
        // Строгая фаза (anneal_tol_=0) = поведение baseline: свипы пока улучшают.
        // Когда строгий свип перестал улучшать (плато) — best_score уже захватил
        // baseline-оптимум, поэтому restore гарантирует score >= baseline; дальше
        // оставшийся (иначе впустую жгомый) бюджет идёт на annealing-escape, а
        // per-instance shuffle сохраняет разнообразие портфеля.
        anneal_tol_ = strict_converged ? saved_anneal_tol : 0.0;
        if (!no_shuffle) {
            std::shuffle(order.begin(), order.end(), rnd.generator);
        }
        call_epibtx();
        lns_sweeps_++;
        if (cur_score > prev_sweep_score + 1e-6) {
            lns_sweeps_accepted_++;
        }
        if (best_incumbent && cur_score > best_score) {
            best_score = cur_score;
            best_desires = desires;
        }
        if (!strict_converged && cur_score <= prev_sweep_score + 1e-6) {
            strict_converged = true;
        }
        prev_sweep_score = cur_score;
    }
    LORR_STAT(lns_solve_time_ms_ = static_cast<double>(lns_timer.get_ns()) / 1e6);
    LORR_STAT(lns_recursion_ = get_recursion_total() - lns_recursion_before);
    anneal_tol_ = 0.0;

    if (best_incumbent && best_score > cur_score) {
        // Restore снапшота должен пересобрать used_pos / used_edge под
        // best_desires, иначе таблицы остаются от последнего LNS-состояния и
        // persistent reuse (clear() → cleanup_used_via_prev_paths по desires)
        // падает на ASSERT владения слотом. Двухфазно: сначала снять ВСЕ
        // отличающиеся пути, затем добавить лучшие — пути разных агентов
        // могут пересекаться между состояниями.
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (r < skipped_init_.size() && skipped_init_[r]) {
                continue;
            }
            if (desires[r] != best_desires[r]) {
                remove_path(r);
            }
        }
        for (uint32_t r = 0; r < robots.size(); r++) {
            if (r < skipped_init_.size() && skipped_init_[r]) {
                continue;
            }
            if (desires[r] != best_desires[r]) {
                desires[r] = best_desires[r];
                add_path(r);
            }
        }
        cur_score = best_score;
    }

}

void EPIBTX_LNS::parallel_solve(uint64_t seed) {
    rnd = Randomizer(seed);
    lns_multi_attempts_ = 0;
    const RandRevisitCfg &rr = rand_revisit_cfg();
    effective_revisit_ = rr.enabled ? static_cast<uint32_t>(rnd.get(rr.lo, rr.hi)) : 0u;
    while (!planner_deadline_reached(end_time) && lns_step < robots.size() * 10) {
        const uint32_t r = rnd.get(0, robots.size() - 1);
        if (r < skipped_init_.size() && skipped_init_[r]) {
            lns_step++;
            continue;
        }
        try_build(r);
        lns_step++;
    }
}

uint32_t EPIBTX_LNS::get_lns_steps() const {
    return lns_step;
}

} // namespace straple

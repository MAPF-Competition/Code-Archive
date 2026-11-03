#pragma once

#include <planner/epibtx/epibtx.hpp>
#include <utils/randomizer.hpp>

namespace straple {

// EPIBTX + Large Neighborhood Search.
// LNS-надстройка над EPIBTX (см. solution/src/planner/epibtx/epibtx.hpp):
// после первичного solve() в случайно перемешанном порядке заново строит
// каждого робота через try_build, принимая лишь те перестроения, которые
// не ухудшают cur_score (consider()). Цикл выполняется до истечения
// end_time. parallel_solve — упрощённый stripped вариант для PEPIBT-инфры.
class EPIBTX_LNS : public EPIBTX {

    uint32_t lns_step = 0;

    // Число LNS-свипов (полных проходов call_epibtx по всем агентам) за один
    // solve() — главная метрика «успел ли LNS покрутиться и сколько». Под
    // LORR_STATS (StatCounter): submission не платит ни такта. Сбрасывается в
    // начале solve(), читается через get_lns_sweeps() (см. epibtx_series.hpp).
    StatCounter<uint64_t> lns_sweeps_ = 0;

    // Число LNS-свипов, улучшивших cur_score («удачных») за solve() — accept_rate =
    // accepted/sweeps. Под LORR_STATS. Сбрасывается в начале solve(), читается через
    // get_lns_sweeps_accepted() (см. epibtx_series.hpp::EpibtxLnsInfo).
    StatCounter<uint64_t> lns_sweeps_accepted_ = 0;

    // Рекурсивных push в build() за LNS-фазу (delta base recursion_total вокруг
    // свип-цикла) и wall-время самой LNS-фазы (мс). Под LORR_STATS. Читаются
    // get_lns_recursion() / get_lns_solve_time_ms().
    uint64_t lns_recursion_ = 0;
    double lns_solve_time_ms_ = 0.0;

    // Счётчик multi-conflict попыток за текущий solve() (bounded
    // LORR_LNS_MULTI_MAX_ATTEMPTS) — ограничивает бюджет на разрешение коллизий
    // ≥2 агентов в рекурсии. Сбрасывается в начале solve().
    uint32_t lns_multi_attempts_ = 0;

    // Per-instance revisit-лимит для push-chain (B1, LORR_EPIBTX_LNS_RAND_REVISIT).
    // 0 = не задан → try_build падает на config-дефолт (байт-в-байт). Иначе каждый
    // инстанс portfolio (свой seed) семплит revisit ∈ [lo,hi] → разные глубины
    // распутки заторов → разнообразие best-of-N.
    uint32_t effective_revisit_ = 0;

    // Threshold-accepting допуск (LORR_LNS_ANNEAL_TOL): consider() принимает
    // перестроение, ухудшающее cur_score не более чем на anneal_tol_ → LNS-свип
    // может выйти из плато (после первого строгого свипа), best-incumbent restore
    // возвращает лучшее. 0 = строгий hill-climb (байт-в-байт прежний LNS).
    double anneal_tol_ = 0.0;

    Randomizer rnd;

    bool consider();

    RetType try_build(uint32_t r, uint32_t &counter);

    void try_build(uint32_t r);

    // Spatial-cluster destroy (LORR_LNS_CLUSTER_DESTROY, default-off): новый
    // multi-agent destroy-оператор. Когда single-agent try_build(r) не сдвинул r
    // (остался desires[r]==0), снимаем r + до K-1 ближайших агентов (Chebyshev
    // radius R по клеткам) и жадно переразмещаем кластер с чистого листа (агенты
    // могут занять освобождённые клетки друг друга), принимая только если
    // cur_score не ухудшился; иначе откат к снапшоту. Переиспользует
    // get_used/add_path/remove_path; default-off → байт-в-байт прежний LNS.
    void try_cluster_destroy(uint32_t r);

    // Path-walk destroy (LORR_LNS_PATHWALK_DESTROY, default-off, MAPF-LNS2-style):
    // для WAIT-stuck агента random walk HM-спуском от его клетки к цели
    // (LORR_LNS_PATHWALK_LEN шагов) собирает агентов, физически сидящих на
    // маршруте (pos_to_robot_, cap LORR_LNS_PATHWALK_K), затем joint destroy +
    // greedy repair seed-first («отнять клетки у блокеров в пользу застрявшего»),
    // принимая только не-ухудшение cur_score; иначе откат. default-off →
    // байт-в-байт прежний LNS.
    void try_pathwalk_destroy(uint32_t r);

public:
    EPIBTX_LNS(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
               uint32_t threads = 0);

    // collide_enabled-вариант для EPIBTX2_LNS: пробрасывает флаг коллизий в базу
    // EPIBTX (non-shared ctor). Оба явных аргумента без дефолтов → нет неоднозначности
    // с 4-арг ctor выше. LNS-цикл (try_build/consider по cur_score) collision-agnostic:
    // телескопический штраф коллизий уже в cur_score → LNS оптимизирует и его.
    EPIBTX_LNS(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
               uint32_t threads, bool collide_enabled);

    EPIBTX_LNS(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
               const std::vector<std::vector<int64_t>> &shared_smart_dist_dp,
               const std::vector<std::vector<uint32_t>> &shared_robot_desires,
               uint32_t threads = 0);

    void solve(uint64_t seed);

    void parallel_solve(uint64_t seed);

    [[nodiscard]] uint32_t get_lns_steps() const;

    // Число LNS-свипов последнего solve() (0 если LNS не успел ни одного прохода).
    [[nodiscard]] uint64_t get_lns_sweeps() const { return lns_sweeps_; }

    // Число «удачных» LNS-свипов (улучшивших cur_score) последнего solve().
    [[nodiscard]] uint64_t get_lns_sweeps_accepted() const { return lns_sweeps_accepted_; }

    // Рекурсия build() и wall-время LNS-фазы последнего solve().
    [[nodiscard]] uint64_t get_lns_recursion() const { return lns_recursion_; }
    [[nodiscard]] double get_lns_solve_time_ms() const { return lns_solve_time_ms_; }
};

} // namespace straple

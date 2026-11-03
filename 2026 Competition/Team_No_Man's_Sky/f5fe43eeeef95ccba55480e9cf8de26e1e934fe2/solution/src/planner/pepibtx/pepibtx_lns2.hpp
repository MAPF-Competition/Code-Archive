#pragma once

#include <executor/epibtx_series.hpp>
#include <planner/epibtx_lns/epibtx_lns.hpp>
#include <utils/randomizer.hpp>

#include <array>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>


namespace straple {

// EPIBTX + многопоточная ПОСТРОЙКА + (опц.) многопоточный LNS.
//
// solve_mt() НЕ зовёт однопоточный EPIBTX::solve(). Постройка идёт K воркерами
// кооперативно из SEED-состояния (clear()/ctor: forced размещены, free=WAIT)
// раундами по priority-порядку order: общий atomic-курсор раздаёт агентов,
// каждый воркер делает run_chain. Раунд = один проход по order; стоп по
// СХОДИМОСТИ — полный раунд с 0 строго-улучшающих коммитов (детерминированное
// условие останова, НЕ bit-identical план: MT недетерминирован run-to-run).
// end_time — жёсткий safety-cap. do_lns_phase_=true (PEPIBTX_LNS) → после
// сходимости те же K воркеров крутят LNS-улучшения (worker_loop_mt) до end_time.
//
// Общий optimistic-протокол улучшения (используется и постройкой, и LNS):
//
//   1. Worker берёт случайного агента r и захватывает его claim
//      (agent_claims_[r], CAS FREE → worker_id). Агенты, чьи пути трогает
//      push-chain, захватываются по мере роста цепочки; занятый claim
//      пропускается как visited-guard. Только try-claim, без ожиданий —
//      deadlock невозможен.
//   2. Push-chain (зеркало EPIBTX_LNS::try_build) исполняется не на общих
//      таблицах, а на thread-local ChainOverlay: каждое чтение слота —
//      сначала overlay, затем atomic load из общей таблицы с фиксацией
//      base-значения первого касания; каждая запись — только в overlay.
//      Общее состояние во время исследования не мутируется — другие
//      worker'ы всегда видят консистентный committed-state.
//   3. Accept — по локальной дельте score (зеркало consider()).
//   4. Commit под commit_mutex_: для каждого изменённого слота проверяется,
//      что base-значение всё ещё в общей таблице (vacant-слоты могла занять
//      соседняя цепочка), затем overlay применяется atomic store'ами и
//      дельта добавляется к cur_score. Провал валидации — цепочка
//      выбрасывается целиком.
//
// Слоты захваченных агентов не могут измениться под цепочкой: любой commit
// мутирует слоты агента только под его claim, а release claim'а (store
// release) синхронизирован с захватом (CAS acquire) — новый владелец видит
// все commit-записи предыдущего. Валидация реально отлавливает только гонки
// за vacant-слоты между цепочками.
//
// Память: O(K × N) на per-worker visited-массивы + фиксированные overlay
// таблицы (~192KB на worker). Полных копий used_pos / used_edge нет —
// прежняя portfolio-версия падала на iron именно из-за них.
//
// K_threads <= 1 (или reservation_mode != 0, per-tick/tick-true) → fallback на
// single-thread: EPIBTX_LNS::solve() при do_lns_phase_, иначе EPIBTX::solve()
// (только постройка).
class PEPIBTX_LNS2 : public EPIBTX_LNS {

    static constexpr uint32_t kClaimFree = static_cast<uint32_t>(-1);
    static constexpr uint32_t kSlotKindPos = 0;
    static constexpr uint32_t kSlotKindEdge = 1;
    static constexpr uint32_t kSlotKindDesires = 2;

    // ALNS-режим MT-LNS-фазы (LORR_PEPIBTX_ALNS, default off): вместо
    // uniform-random re-place воркер на каждой итерации roulette'ой выбирает
    // destroy-оператор по адаптивным per-worker весам (накопленная за solve
    // закоммиченная дельта оператора на микросекунду его суммарной стоимости;
    // warm-up-минимум попыток + eps-greedy exploration):
    //   kAlnsReplace   — прежний одиночный re-place случайного агента;
    //   kAlnsGapTarget — re-place агента из gap-ранжированного списка
    //                    (наибольшая взвешенная потеря против его лучшего op);
    //   kAlnsStuckChain— WAIT-агент + владельцы ресурсов его лучших op'ов
    //                    (блокеры) перестраиваются совместно;
    //   kAlnsHotspot   — совместная перестройка агентов вокруг горячей клетки
    //                    (congestion-EMA, фоллбэк — окно вокруг WAIT-агента);
    //   kAlnsCluster   — совместная перестройка Chebyshev-окна вокруг
    //                    gap-агента (все depth-слои, не только depth-0).
    // Совместные операторы чинят через multi-order repair: V вариантов порядка
    // вставки в overlay (push-chain'ы разрешены), коммитится лучший по дельте.
    enum AlnsOperator : uint32_t {
        kAlnsReplace = 0,
        kAlnsGapTarget = 1,
        kAlnsStuckChain = 2,
        kAlnsHotspot = 3,
        kAlnsCluster = 4,
    };
    static constexpr uint32_t kAlnsOperatorCount = 5;

    struct AlnsOutcome {
        bool committed = false;
        bool wrote = false;
        double delta = 0.0;
    };

    class ChainOverlay {
    public:
        struct Entry {
            uint64_t key;
            uint64_t epoch;
            uint32_t base_value;
            uint32_t cur_value;
        };

    private:
        static constexpr uint32_t kCapacity = 8192;
        static constexpr uint32_t kMaxTouched = 6144;

        std::vector<Entry> table_;
        std::vector<uint32_t> touched_;
        uint64_t epoch_ = 0;
        bool overflowed_ = false;

    public:
        ChainOverlay();

        void begin_chain();

        [[nodiscard]] bool overflowed() const;

        // Entry для key; при первом касании в этой цепочке создаётся с
        // base = cur = base_loader(). nullptr при переполнении таблицы.
        template<typename BaseLoader_t>
        Entry *touch(uint64_t key, BaseLoader_t &&base_loader);

        [[nodiscard]] const std::vector<uint32_t> &touched_indices() const;

        [[nodiscard]] const Entry &entry_at(uint32_t index) const;
    };

    struct WorkerContext {
        uint32_t worker_id = 0;
        ChainOverlay overlay;
        std::vector<uint32_t> visited;
        std::vector<uint32_t> visited_num;
        std::vector<uint32_t> curr_visited;
        uint32_t visited_counter = 0;
        uint32_t inheritance_priority = 0;
        double score_delta = 0.0;
        std::vector<uint32_t> claimed_agents;
        Randomizer rnd;

        uint64_t iterations = 0;
        uint64_t chains_accepted = 0;
        uint64_t commits_ok = 0;
        uint64_t commits_failed = 0;
        uint64_t commits_noop = 0;
        uint64_t claim_busy = 0;
        uint64_t overlay_overflows = 0;
        uint64_t stale_aborts = 0;
        uint64_t cluster_attempts = 0;
        uint64_t cluster_commits = 0;
        double committed_delta = 0.0;

        // ALNS: per-worker acceptance-толеранс (лестница температур: часть
        // воркеров strict, часть принимает спуски до -accept_tol) и
        // per-operator статистика. op_weight — кэш последних roulette-весов
        // (delta/time ratio), пересчитывается в pick_alns_operator.
        double accept_tol = 0.0;
        std::array<double, kAlnsOperatorCount> op_weight{};
        std::array<uint64_t, kAlnsOperatorCount> op_attempts{};
        std::array<uint64_t, kAlnsOperatorCount> op_wrote{};
        std::array<double, kAlnsOperatorCount> op_delta{};
        std::array<double, kAlnsOperatorCount> op_time_us{};
        std::vector<uint32_t> set_agents;
        std::vector<uint32_t> set_order;
        std::vector<uint32_t> best_order;
        std::vector<uint32_t> blockers;
        // Совместная вставка внутри run_set_chain: промежуточная дельта после
        // remove всего набора глубоко отрицательна, per-insert consider отверг
        // бы любой вариант — accept набора решается один раз целиком.
        bool suppress_consider = false;
        // Записал ли последний commit_chain хоть один слот (cur!=base). Сигнал
        // прогресса раунда в фазе постройки: re-place в тот же op → false.
        bool last_commit_wrote = false;
        // Каскад LNS-фазы (LORR_PEPIBTX_LNS_FOLLOWUP): агенты, вытесненные
        // последней закоммиченной цепочкой, — горячие кандидаты на следующий
        // run_chain этого воркера (их desires только что ухудшили).
        std::vector<uint32_t> follow_up;
    };

    std::unique_ptr<std::atomic<uint32_t>[]> agent_claims_;
    uint32_t agent_claims_size_ = 0;
    std::vector<std::unique_ptr<WorkerContext>> worker_contexts_;
    std::mutex commit_mutex_;

    uint32_t *shared_used_pos_ = nullptr;
    std::size_t used_pos_cols_ = 0;
    uint32_t *shared_used_edge_ = nullptr;
    std::size_t used_edge_cols_ = 0;
    uint32_t *shared_desires_ = nullptr;

    // Режим движка (выставляется set_mt_mode каждый round диспатчем):
    //   do_lns_phase_=false (PlannerType::PEPIBTX)     — только MT-постройка раундами
    //     до сходимости (0 строго-улучшающих коммитов за полный priority-проход).
    //   do_lns_phase_=true  (PlannerType::PEPIBTX_LNS) — MT-постройка + MT-LNS до end_time.
    bool do_lns_phase_ = true;
    // true ТОЛЬКО во время фазы постройки: run_chain коммитит лишь строгие улучшения
    // (score_delta>eps) и инкрементит round_progress_. В LNS-фазе false → run_chain
    // байт-в-байт прежний (коммит любого ACCEPTED).
    bool construction_active_ = false;
    // Раздача агентов воркерам в фазе постройки: общий atomic-курсор по order
    // (priority). Раунд = пройти order целиком. round_progress_ — число строго-
    // улучшающих коммитов за раунд (0 ⇒ сошлись). round_count_ — диагностика.
    std::atomic<uint32_t> round_cursor_{0};
    std::atomic<uint64_t> round_progress_{0};
    uint32_t round_count_ = 0;

    // Тайминги фаз последнего solve_mt (мс) — в EpibtxMtInfo (get_mt_diag).
    double mt_construct_time_ms_ = 0.0;
    double mt_lns_time_ms_ = 0.0;

    // Best-incumbent для anneal-acceptance (LORR_PEPIBTX_LNS_ANNEAL_TOL > 0):
    // threshold-accept пускает ухудшения до -tol → нужен снапшот лучшего
    // committed-состояния (desires + score) и восстановление после LNS-джойна,
    // если финал хуже пика. Снапшот — под commit_mutex_ (состояние согласовано),
    // throttled по времени.
    std::vector<uint32_t> best_desires_;
    double best_score_ = 0.0;
    bool best_valid_ = false;
    int64_t next_best_snapshot_us_ = 0;

    void snapshot_best_if_due_locked();

    void restore_best_after_lns();

    // MT-cluster-destroy (LORR_PEPIBTX_MT_CLUSTER_PROB > 0): якорь + соседи по
    // Chebyshev-окну (читаются из used_pos depth-0 — O(окна) атомарных чтений
    // вместо O(N)-прохода), совместный destroy + greedy-repair в ОДНОМ
    // chain-оверлее, accept по суммарной дельте (chain_consider).
    void run_cluster_chain(WorkerContext &ctx, uint32_t anchor);

    // LNS-03 wake-queue (LORR_PEPIBTX_LNS_WAKE_QUEUE): после записавшей коммит
    // цепочки кладёт в ctx.follow_up depth-0 occupant'ов клеток, соседних с
    // освобождёнными (POS-слот overlay: base был агентом, cur изменился). Сырое
    // atomic-чтение shared used_pos (вне commit_mutex_) — хинты, не состояние.
    void enqueue_wake_neighbors(WorkerContext &ctx);

    // Regret-селектор LNS-фазы (LORR_PEPIBTX_LNS_SELECTOR): кандидаты =
    // агенты НЕ на своём лучшем op (desires[r] != robot_desires[r][0]) —
    // только у них цепочка может улучшить score. Воркеры тянут общий
    // атомарный курсор; на исчерпании один воркер пересобирает список
    // (try_lock + cooldown), остальные в этот момент берут random.
    // Хранилище — пре-аллоцированный массив atomic'ов (НЕ vector): rebuild
    // перезаписывает элементы, пока другие воркеры читают по старому курсору —
    // гонка даёт старое-или-новое валидное agent id, без UB/реаллокаций.
    std::unique_ptr<std::atomic<uint32_t>[]> lns_candidates_;
    uint32_t lns_candidates_capacity_ = 0;
    std::atomic<uint32_t> candidates_count_{0};
    std::atomic<uint32_t> candidate_cursor_{0};
    std::atomic<int64_t> next_rebuild_allowed_us_{0};
    std::mutex candidates_rebuild_mutex_;

    void rebuild_lns_candidates();

    [[nodiscard]] uint32_t next_lns_agent();

    // ALNS-инфраструктура (LORR_PEPIBTX_ALNS). Кандидатные списки живут в тех
    // же atomic-массивах, что и regret-селектор (lns_candidates_ = gap-sorted),
    // плюс отдельный WAIT-список для stuck/hotspot-операторов. Hotspot-клетки
    // собираются один раз перед LNS-фазой (single-thread, воркеры читают const).
    std::unique_ptr<std::atomic<uint32_t>[]> wait_candidates_;
    uint32_t wait_candidates_capacity_ = 0;
    std::atomic<uint32_t> wait_count_{0};
    std::vector<uint32_t> hotspot_cells_;
    std::vector<std::pair<int64_t, uint32_t>> gap_scratch_;

    void rebuild_alns_candidates();

    void collect_hotspot_cells();

    [[nodiscard]] uint32_t next_wait_agent(WorkerContext &ctx) const;

    void collect_blockers_shared(uint32_t r, uint32_t desired, std::vector<uint32_t> &out,
                                 uint32_t cap) const;

    void collect_window_agents(WorkerContext &ctx, uint32_t center_row, uint32_t center_col,
                               uint32_t radius, uint32_t cap);

    [[nodiscard]] uint32_t pick_alns_operator(WorkerContext &ctx) const;

    [[nodiscard]] AlnsOutcome outcome_after_commit(const WorkerContext &ctx,
                                                   uint64_t commits_ok_before) const;

    AlnsOutcome alns_run_replace(WorkerContext &ctx, bool targeted);

    AlnsOutcome alns_run_stuck_chain(WorkerContext &ctx);

    AlnsOutcome alns_run_hotspot(WorkerContext &ctx);

    AlnsOutcome alns_run_cluster(WorkerContext &ctx);

    bool build_set_variant(WorkerContext &ctx, const std::vector<uint32_t> &order_agents);

    AlnsOutcome run_set_chain(WorkerContext &ctx);

    void worker_loop_alns(WorkerContext &ctx);

    void construct_worker_loop(WorkerContext &ctx, bool wait_retry_round);

    void ensure_worker_infra(uint32_t worker_count);

    [[nodiscard]] uint32_t shared_slot_load(uint32_t kind, uint64_t linear_index) const;

    [[nodiscard]] uint32_t chain_slot_load(WorkerContext &ctx, uint32_t kind, uint64_t linear_index);

    bool chain_slot_store(WorkerContext &ctx, uint32_t kind, uint64_t linear_index,
                          uint32_t expected_value, uint32_t new_value);

    [[nodiscard]] uint32_t chain_load_desires(WorkerContext &ctx, uint32_t r);

    bool chain_store_desires(WorkerContext &ctx, uint32_t r, uint32_t desired);

    [[nodiscard]] uint32_t chain_get_used(WorkerContext &ctx, uint32_t r);

    bool chain_add_path(WorkerContext &ctx, uint32_t r);

    bool chain_remove_path(WorkerContext &ctx, uint32_t r);

    [[nodiscard]] bool chain_consider(const WorkerContext &ctx) const;

    bool try_claim_agent(WorkerContext &ctx, uint32_t r);

    void release_claimed_agents(WorkerContext &ctx);

    RetType try_build_chain(WorkerContext &ctx, uint32_t r, uint32_t &counter);

    void run_chain(WorkerContext &ctx, uint32_t r);

    bool commit_chain(WorkerContext &ctx);

    void worker_loop_mt(WorkerContext &ctx);

    // Диагностика (env LORR_PEPIBTX_LNS2_VERIFY, default-off): после join'а
    // воркеров single-thread проверяет, что committed-состояние feasible — путь
    // desires[r] каждого активного агента целиком зарезервирован за r в
    // used_pos / used_edge. Ловит и orphan-резервации, и двойную занятость
    // клетки/ребра (у второго агента проверка != r срабатывает). Печатает число
    // расхождений в stderr. Не меняет состояние.
    void verify_consistency() const;

public:
    using EPIBTX_LNS::EPIBTX_LNS;

    // Число worker'ов берётся из threads_ (конструктор). threads_ ≤ 1 → single solve.
    void solve_mt();

    // Выбрать режим движка для текущего round. do_lns_phase=false → только
    // MT-постройка до сходимости (PlannerType::PEPIBTX); true → постройка + MT-LNS
    // до end_time (PlannerType::PEPIBTX_LNS). Выставляется диспатчем каждый round.
    void set_mt_mode(bool do_lns_phase) {
        do_lns_phase_ = do_lns_phase;
    }

    // Диагностика MT за последний solve_mt(): суммирует per-worker счётчики
    // (ensure_worker_infra сбрасывает их на каждый solve_mt → значения per-solve).
    // Дёшево — проход по ≤32 воркерам. Все нули, если solve_mt не запускался
    // (worker_contexts_ пуст: single-thread fallback). См. epibtx_series.hpp.
    void get_mt_diag(EpibtxMtInfo &out) const {
        out = EpibtxMtInfo{};
        for (const auto &ctx : worker_contexts_) {
            if (ctx == nullptr) {
                continue;
            }
            out.iterations += static_cast<long long>(ctx->iterations);
            out.chains_accepted += static_cast<long long>(ctx->chains_accepted);
            out.commits_ok += static_cast<long long>(ctx->commits_ok);
            out.commits_failed += static_cast<long long>(ctx->commits_failed);
            out.commits_noop += static_cast<long long>(ctx->commits_noop);
            out.claim_busy += static_cast<long long>(ctx->claim_busy);
            out.overlay_overflows += static_cast<long long>(ctx->overlay_overflows);
            out.stale_aborts += static_cast<long long>(ctx->stale_aborts);
            out.cluster_attempts += static_cast<long long>(ctx->cluster_attempts);
            out.cluster_commits += static_cast<long long>(ctx->cluster_commits);
            out.committed_delta += ctx->committed_delta;
            for (uint32_t op = 0; op < kAlnsOperatorCount; op++) {
                out.alns_attempts[op] += static_cast<long long>(ctx->op_attempts[op]);
                out.alns_wrote[op] += static_cast<long long>(ctx->op_wrote[op]);
                out.alns_delta[op] += ctx->op_delta[op];
                out.alns_time_ms[op] += ctx->op_time_us[op] / 1000.0;
            }
            out.workers++;
        }
        if (out.workers > 0) {
            out.rounds = static_cast<long long>(round_count_);
            out.construct_time_ms = mt_construct_time_ms_;
            out.lns_time_ms = mt_lns_time_ms_;
        }
    }
};

} // namespace straple

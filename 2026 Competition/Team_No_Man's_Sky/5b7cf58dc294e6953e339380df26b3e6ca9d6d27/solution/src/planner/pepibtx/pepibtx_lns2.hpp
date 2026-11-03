#pragma once

#include <planner/epibtx_lns/epibtx_lns.hpp>
#include <utils/randomizer.hpp>

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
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
// K_threads <= 1 (или reservation_mode==1) → fallback на single-thread:
// EPIBTX_LNS::solve() при do_lns_phase_, иначе EPIBTX::solve() (только постройка).
class PEPIBTX_LNS2 : public EPIBTX_LNS {

    static constexpr uint32_t kMaxWorkerThreads = 32;
    static constexpr uint32_t kClaimFree = static_cast<uint32_t>(-1);
    static constexpr uint32_t kSlotKindPos = 0;
    static constexpr uint32_t kSlotKindEdge = 1;
    static constexpr uint32_t kSlotKindDesires = 2;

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
        uint64_t claim_busy = 0;
        uint64_t overlay_overflows = 0;
        uint64_t stale_aborts = 0;
        double committed_delta = 0.0;
        // Записал ли последний commit_chain хоть один слот (cur!=base). Сигнал
        // прогресса раунда в фазе постройки: re-place в тот же op → false.
        bool last_commit_wrote = false;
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

    void construct_worker_loop(WorkerContext &ctx);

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

    // Диагностика MT-LNS за последний solve_mt(): суммирует per-worker счётчики
    // (всегда накапливаются в worker_loop_mt). Дёшево — проход по ≤32 воркерам.
    // 0/0/0 если solve_mt не запускался (worker_contexts_ пуст). См. epibtx_series.hpp.
    void get_mt_diag(uint64_t &iterations, uint64_t &chains_accepted,
                     double &committed_delta) const {
        iterations = 0;
        chains_accepted = 0;
        committed_delta = 0.0;
        for (const auto &ctx : worker_contexts_) {
            if (ctx == nullptr) {
                continue;
            }
            iterations += ctx->iterations;
            chains_accepted += ctx->chains_accepted;
            committed_delta += ctx->committed_delta;
        }
    }
};

} // namespace straple

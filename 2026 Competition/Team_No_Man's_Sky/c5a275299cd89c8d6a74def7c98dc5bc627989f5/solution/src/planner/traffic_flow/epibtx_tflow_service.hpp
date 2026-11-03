#pragma once

#include <planner/traffic_flow/traffic_flow.hpp>

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>


namespace straple {

// Immutable-снимок результата TrafficFlow для follow-the-flow guide. Публикуется
// фоновым потоком атомарной заменой shared_ptr; читается солвером (EPIBTX) без
// мутаций → thread-safe для concurrent чтения из любого числа solve-потоков.
//   paths[r]        — guide-путь агента r (cells, 1-based), пустой если нет.
//   last_targets[r] — цель, под которую построен paths[r] (для stale-проверки:
//                     если текущая цель агента != last_targets[r] — путь устарел,
//                     reward/penalty пропускается).
//   traffic[cell]   — загрузка клетки (число guide-путей через неё).
struct TflowSnapshot {
    std::vector<std::vector<uint32_t>> paths;
    std::vector<uint32_t> last_targets;
    std::vector<uint32_t> traffic;
    // Поле присутствия (AgentField, вся плотность агентов). Заполняется в
    // presence-режиме, когда его кто-то потребляет: congestion-presence score-канал
    // (tflow_congestion_penalty_lambda>0), field-DHM (dijkstra_anticipatory_source
    // ∈{1,3}) или дамп в out.json["trafficFlow"] (LORR_STATS); иначе пусто.
    std::vector<float> presence;
    // BadField (история плохого хождения). Копируется когда congestion по bad активен.
    std::vector<float> bad;

    // Сколько consecutive forward-клеток op'а (начиная от op_start_cell) совпали
    // с paths[r]. Op вдоль русла → высокий score (поощрение). Off-path → 0.
    [[nodiscard]] int32_t alignment_score(uint32_t r,
                                          uint32_t op_start_cell,
                                          const std::vector<uint32_t> &op_cells,
                                          uint32_t lookahead) const;

    // HM-дистанция от end_cell до ближайшей клетки paths[r] (в окне lookahead),
    // capped at `cap`. 0 — end_cell на руслe; cap — далеко/нет пути. Live HM
    // (без кэша — снимок immutable, шарится между потоками).
    [[nodiscard]] uint32_t off_path_penalty(uint32_t r,
                                            uint32_t end_cell,
                                            uint32_t lookahead,
                                            uint32_t cap) const;

    [[nodiscard]] uint32_t traffic_at(uint32_t cell) const {
        return cell < traffic.size() ? traffic[cell] : 0u;
    }

    // Присутствие агентов в клетке (затухающее поле реальной плотности). В
    // presence-режиме traffic_ пуст (best-response не строится) → congestion-
    // штраф EPIBTX читает это поле вместо traffic_at. Вне per-agent goal и
    // stale-guard → всегда актуален (density-spread сигнал, недоступный GG).
    [[nodiscard]] float presence_at(uint32_t cell) const {
        return cell < presence.size() ? presence[cell] : 0.0f;
    }

    [[nodiscard]] float bad_at(uint32_t cell) const {
        return cell < bad.size() ? bad[cell] : 0.0f;
    }
};

// Фоновый сервис TrafficFlow для EPIBTX/EPIBTX_LNS follow-the-flow guide.
// Отдельный поток непрерывно пересчитывает guide-пути по последнему
// опубликованному снимку позиций/целей агентов (incremental dirty-rebuild) и
// публикует immutable TflowSnapshot. Solve не блокируется и не тратит boundary-
// бюджет на compute — читает последний готовый снимок через active().
//
// Изолирован от глобального get_traffic_flow() (MSEPIBTX-ветка) — свой движок,
// своя точка потребления. Default-off: пока tflow_follow=false фоновый поток не
// стартует (ensure_running не зовётся) → флагман байт-в-байт.
class EpibtxTrafficFlowService {
public:
    EpibtxTrafficFlowService() = default;
    ~EpibtxTrafficFlowService();

    EpibtxTrafficFlowService(const EpibtxTrafficFlowService &) = delete;
    EpibtxTrafficFlowService &operator=(const EpibtxTrafficFlowService &) = delete;

    // Лениво стартует фоновый поток (idempotent). Зовётся из STEP-воркера, когда
    // tflow_follow включён.
    void ensure_running();

    // Останавливает фоновый поток (join). Зовётся в деструкторе.
    void stop();

    // Публикует свежий снимок позиций/целей агентов (1-based cells; target==0 →
    // disabled). Non-blocking: фоновый поток подхватит на следующей итерации.
    void publish_input(std::vector<uint32_t> start_cells,
                       std::vector<uint32_t> target_cells,
                       int tick = -1);

    // Последний готовый снимок guide-путей (или nullptr, если ещё не построен).
    // Брать ОДИН раз на solve (держать shared_ptr весь solve) — далее читать
    // методы снимка lock-free.
    [[nodiscard]] std::shared_ptr<const TflowSnapshot> active() const;

private:
    void service_loop();

    TrafficFlow engine_;  // считается ТОЛЬКО фоновым потоком (single-writer)

    std::thread worker_;
    std::atomic<bool> running_{false};
    std::atomic<bool> stop_{false};

    // Вход: последний опубликованный снимок позиций/целей.
    std::mutex in_mtx_;
    std::condition_variable in_cv_;
    std::vector<uint32_t> in_starts_;
    std::vector<uint32_t> in_targets_;
    int in_tick_ = -1;
    uint64_t in_version_ = 0;
    uint64_t consumed_version_ = 0;

    // Выход: опубликованный immutable снимок guide-путей.
    mutable std::mutex out_mtx_;
    std::shared_ptr<const TflowSnapshot> snapshot_;
};

[[nodiscard]] EpibtxTrafficFlowService &get_epibtx_tflow();

} // namespace straple

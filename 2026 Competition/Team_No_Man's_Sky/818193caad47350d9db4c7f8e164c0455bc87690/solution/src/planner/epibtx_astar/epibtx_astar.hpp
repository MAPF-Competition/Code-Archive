#pragma once

// EPIBTX_ASTAR — это ПРЯМ EPIBTX: вся рекурсия build_impl (push-chain, priority
// inheritance, backtracking, used_pos/used_edge резервации) наследуется ПОД КОПИРКУ.
// Единственное отличие — ИСТОЧНИК кандидат-операций, которые перебирает рекурсия:
// вместо статического пула robot_desires[r] (предпосчитан до solve, сортировка по
// smart_dist) кандидаты генерятся A*-поиском ВНУТРИ рекурсии, который ВИДИТ текущую
// таблицу резерваций (used_pos/used_edge, уже заполненную более приоритетными
// агентами на момент, когда планируется r).
//
// Механизм: EPIBTX::build_impl зовёт виртуальный build_candidates(r) (база →
// robot_desires[r]). Здесь он переопределён: перебирает валидные операции
// (validate_path + primitive_lock_allows, как init_robot_desires) и ранжирует их
// A*-ключом (conflict_rank, DHM-расстояние эндпойнта до цели):
//   1) сначала операции БЕЗ конфликта с резервациями (get_used == -1),
//   2) потом single-conflict (триггерят push-chain в рекурсии),
//   3) потом multi-conflict;
//   внутри каждой группы — по возрастанию DHM-дистанции до цели (ближе к цели —
//   раньше). Это и есть «перебор путей через A* в рекурсии»: порядок, в котором
//   build_impl пробует пути, определяется поиском, видящим резервации, а не
//   заранее посчитанным пулом.
//
// Кандидаты считаются ОДИН раз на робота за solve (lazy-кэш cand_buf_) — стабильный
// const-ref переживает рекурсивные re-entry (push-chain) без перевычисления. Объект
// конструируется свежим на каждый planner-call (raw dispatch), поэтому кэш чистый.
//
// Header-only — без правок CMake. Запуск: LORR_PLANNER=EPIBTX_ASTAR (STEP по
// умолчанию или DEFAULT). Флагман EPIBTX не трогает (build_candidates база — пул).

#include <planner/epibtx/epibtx.hpp>
#include <planner/epibt/operations.hpp>
#include <planner/epibt/operations_map.hpp>
#include <environment/heuristic_matrix.hpp>

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <tuple>
#include <utility>
#include <vector>

namespace straple {

class EPIBTX_AstarOps : public EPIBTX {
public:
    EPIBTX_AstarOps(Robots &robots, TimePoint end_time,
                    const std::vector<uint32_t> &seed, uint32_t threads)
        : EPIBTX(robots, end_time, seed, threads) {}

    // Сбросить per-solve кэш кандидатов. На persistent-инстансе (warm-start reuse)
    // объект переживает тики/passes, поэтому cand_done_ надо обнулять перед КАЖДЫМ
    // solve() — иначе build_candidates вернёт устаревший список с прошлого solve.
    // (Свежий raw-инстанс этого не требует — там кэш чист по построению.)
    void reset_candidate_cache() override {
        std::fill(cand_done_.begin(), cand_done_.end(), uint8_t{0});
    }

protected:
    [[nodiscard]] const std::vector<uint32_t> &build_candidates(uint32_t r) override {
        if (cand_buf_.size() != robots.size()) {
            cand_buf_.assign(robots.size(), {});
            cand_done_.assign(robots.size(), 0u);
        }
        std::vector<uint32_t> &out = cand_buf_[r];
        if (cand_done_[r] != 0u) {
            return out;  // уже сгенерировано в этом solve — стабильный ref для рекурсии
        }
        cand_done_[r] = 1u;
        out.clear();

        static const uint32_t rank_mode = read_rank_mode();
        const uint32_t ops_size = static_cast<uint32_t>(get_operations().size());
        const uint32_t saved_desire = desires[r];

        // A*-ключ (smart_dist, tie, op). ПЕРВИЧНО всегда — get_smart_dist(r,op)
        // (= smart_dist_dp, congestion-aware эвристика пула: DHM + BLOCK_PENALTY +
        // traffic): без неё A* предлагал «протолкнуться к цели» ops, рекурсия уходила
        // в глубокий push-chain и проваливалась → WAIT. Push-chain — главная сила
        // EPIBTX, поэтому близость к цели держим первичной всегда.
        //
        // ВТОРИЧНЫЙ ключ `tie` зависит от rank_mode (LORR_EPIBTX_ASTAR_RANK) — это и
        // есть «A* видит live-резервации, чего статичный пул не знает»:
        //   0 — нет (tie=0): чистый (smart_dist, op) == пул EPIBTX (паритет-эталон);
        //   1 — conflict_rank: 0 free / 1 single / 2 multi-conflict с ТЕКУЩИМИ
        //       used_pos/used_edge (committed более приоритетными). Среди равных по
        //       smart_dist выбираем менее конфликтную;
        //   2 — push-friendly: free(0) и single-conflict(0) равны (single → push-chain,
        //       его НЕ штрафуем), только multi-conflict(1) демотируем (≥2 блокеров —
        //       push-chain почти наверняка провалится, тратит recursion budget).
        std::vector<std::tuple<int64_t, uint8_t, uint32_t>> ranked;
        ranked.reserve(ops_size);
        for (uint32_t op = 1; op < ops_size; op++) {
            if (!validate_path(r, op)) {
                continue;
            }
            if (!primitive_lock_allows(robots[r], op)) {
                continue;
            }
            uint8_t tie = 0;
            if (rank_mode != 0) {
                desires[r] = op;  // get_used читает desires[r]; восстановим ниже
                const uint32_t used = get_used(r);
                const bool free = (used == static_cast<uint32_t>(-1));
                const bool multi = (used == static_cast<uint32_t>(-2));
                if (rank_mode == 1) {
                    tie = free ? uint8_t{0} : multi ? uint8_t{2} : uint8_t{1};
                } else {
                    tie = multi ? uint8_t{1} : uint8_t{0};  // push-friendly: single==free
                }
            }
            const int64_t sd = get_smart_dist(r, op);
            ranked.emplace_back(sd, tie, op);
        }
        if (rank_mode != 0) {
            desires[r] = saved_desire;  // восстановить shared-состояние
        }

        std::stable_sort(ranked.begin(), ranked.end());
        out.reserve(ranked.size());
        for (const auto &t: ranked) {
            out.push_back(std::get<2>(t));
        }
        if (out.empty()) {
            out.push_back(0);  // fallback WWW (как init_robot_desires для forced-агентов)
        }
        return out;
    }

private:
    static uint32_t read_rank_mode() {
        const char *raw = std::getenv("LORR_EPIBTX_ASTAR_RANK");
        if (raw == nullptr) {
            // default 1 = conflict_rank tie-break (canonical «A* видит live-резервации»).
            // На rand-C режимы 0/1/2 неразличимы в пределах шума (~1-2%, все ≈ EPIBTX);
            // 1 выбран как смысл планера + стабильнее в 2-run (см. epibtx_astar.md).
            return 1u;
        }
        const int parsed = std::atoi(raw);
        return parsed < 0 ? 0u : static_cast<uint32_t>(parsed);
    }

    std::vector<std::vector<uint32_t>> cand_buf_;  // per-r упорядоченные A*-кандидаты
    std::vector<uint8_t> cand_done_;               // сгенерировано в текущем solve?
};

} // namespace straple

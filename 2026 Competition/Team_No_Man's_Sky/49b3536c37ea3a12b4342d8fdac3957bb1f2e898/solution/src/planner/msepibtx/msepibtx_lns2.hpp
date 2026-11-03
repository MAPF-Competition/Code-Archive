#pragma once

#include <planner/msepibtx/msepibtx.hpp>
#include <utils/randomizer.hpp>


namespace straple {

// MSEPIBTX_LNS2 — Post-Solve Single/Multi-Window Destroy/Repair LNS поверх MSEPIBTX.
//
// АРХИТЕКТУРА (HYBRID, iter 3 + multi-agent iter 4)
//
// После полного MSEPIBTX::solve() (build-phase + tail-phase для всех step)
// каждый агент держит ровно ОДНО окно резерваций на agent_active_step[r]
// (типично = min_plan_steps - 1, но может быть < last_step при off-graph
// агенте — таких агентов LNS2 пропускает).
//
// Размер neighborhood управляется env LORR_LNS2_K (default 1):
//   K==1 — single-agent destroy/repair (pre-iter4 behavior).
//   K>=2 — atomic multi-agent destroy: pick K разных агентов, snimaem
//          ALL K окон, repair в порядке pick'а через try_build_lns2; ANY
//          FAILED/REJECTED → rollback всего пакета. Это расширяет search
//          space недостижимый single-agent (например, swap'ы где двух
//          агентам нужно одновременно поменять direction — single-agent
//          repair не пропускает первого, потому что второй блокирует).
//
// Каждая LNS-итерация (K==1):
//   1. pick_agent: UNIFORM или WORST (env LORR_LNS2_PICK).
//   2. repair_agent_single(r):
//        a. Skip если concept_node[r][last_step]==0 (off-graph) или
//           agent_active_step[r] != last_step (рассинхрон с last_step).
//        b. old_score = cur_score; remove_path(r, last_step).
//        c. try_build_lns2(r, last_step) — рекурсивный destroy/repair с
//           cascade и consider()-проверкой.
//        d. На FAILED/REJECTED → add_path(r, last_step) восстанавливает
//           старое окно. Score возвращается к old_score через симметричное
//           update_score в add_path.
//
// Каждая LNS-итерация (K>=2):
//   1. pick K агентов через pick_agent (с tabu-обновлением для каждого).
//      Skip итерацию, если набралось < K синхронизированных агентов
//      (concept_node==0 или agent_active_step!=last_step).
//   2. Сохранить snapshot: для каждого r_i — old_desired = desired_op[r_i][last_step].
//      concept_node[r_i][last_step] не мутируется в repair (он set'ился в base
//      tail-phase), снимать его в snapshot не нужно.
//   3. old_score = cur_score; ATOMIC remove_path(r_i, last_step) для всех K.
//   4. Repair: для каждого r_i по порядку try_build_lns2(r_i, last_step).
//      Если ANY возвращает FAILED/REJECTED → ROLLBACK:
//        - для всех уже успешно перевязанных r_j (j < i) и нашего r_i
//          (если try_build не успел восстановить через симметричный undo —
//          в нашем коде try_build_lns2 ВОЗВРАЩАЕТ desired_op в old при
//          FAILED/REJECTED, поэтому мы можем безопасно снять/добавить).
//        - Восстановить старые окна всех K через add_path(r_i, last_step)
//          с восстановленным desired_op.
//      Если ALL K → ACCEPTED: проверить consider(), при reject — ROLLBACK
//      аналогично (снять K новых окон, добавить K старых).
//
// КОРРЕКТНОСТЬ ОТКАТА (multi-agent)
//
// Атомарность destroy/repair гарантируется тем, что:
//   1. Перед remove_path всех K сохраняем old_desired_i и текущие cur_score
//      (через old_score) — concept_node[r_i][last_step] не меняется в
//      try_build, его сохранять не нужно.
//   2. После try_build_lns2 успехом, desired_op[r_i][last_step] и
//      agent_horizon[r_i][last_step..last_step+L-1] поменялись на новые,
//      use-tables/score обновлены через add_path внутри try_build.
//   3. На rollback: для каждого r_i, у которого try_build_lns2 поставил
//      новое окно (т.е. ACCEPTED + i < failure_index ИЛИ все ACCEPTED но
//      consider rejected) — снимаем НОВОЕ окно через remove_path с НОВЫМ
//      desired_op, восстанавливаем desired_op[r_i] = old_desired_i, ставим
//      СТАРОЕ окно через add_path. Симметричный update_score возвращает
//      cur_score к old_score.
//
// Никаких ручных snapshot'ов use-tables / agent_horizon / smart_dist_dp
// не требуется.
class MSEPIBTX_LNS2 : public MSEPIBTX {
public:
    enum class PickPolicy {
        UNIFORM,
        WORST,
    };

private:
    Randomizer rnd;

    PickPolicy pick_policy = PickPolicy::UNIFORM;

    uint32_t neighborhood_size = 1;

    uint32_t lns_iterations = 0;
    uint32_t lns_accepted = 0;

    // Активные (не-disabled) роботы — заполняется один раз в solve(),
    // используется для UNIFORM pick без отбраковки is_disable() в hot-path.
    std::vector<uint32_t> active_robot_indices;

    // Tabu для WORST (C#3): tabu_reset_period = max(5, |active|/5).
    std::vector<uint8_t> recently_picked;
    uint32_t tabu_reset_period = 5;
    uint32_t iters_since_tabu_reset = 0;

    // old_score для consider() — фиксируется перед remove_path.
    double old_score = 0;

    struct MultiDestroyEntry {
        uint32_t robot_id;
        uint32_t old_desired;
    };

    // Per-iteration state: набор K агентов и их snapshot. Заполняется и
    // переиспользуется в repair_multi_agents для избегания аллокаций.
    std::vector<MultiDestroyEntry> destroy_entries;

    // Локальный per-iteration tabu для multi-agent pick: чтобы не
    // выбрать одного и того же r дважды в одной итерации (recently_picked
    // глобальный для multiple iterations, тут нужен per-iter scratch).
    std::vector<uint8_t> in_current_iteration;

    [[nodiscard]] uint32_t pick_agent();

    [[nodiscard]] bool consider() const;

    // Адаптация EPIBTX_LNS::try_build под последний step MSEPIBTX окна.
    // Принимает step как параметр (always last_step в LNS2). Дополнительная
    // проверка agent_active_step[to_r] == step при cascade — критична для
    // post-solve безопасности.
    RetType try_build_lns2(uint32_t r, uint32_t step, uint32_t &counter);

    // Repair одного агента r: destroy окна + try_build_lns2 + accept/reject.
    bool repair_agent_single(uint32_t r);

    // Multi-agent destroy: pick K разных агентов, atomic destroy, sequential
    // try_build, accept/reject с rollback всего пакета. Возвращает true
    // если consider() принял улучшение.
    bool repair_multi_agents(uint32_t k);

public:
    MSEPIBTX_LNS2(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations,
                  uint32_t min_plan_steps);

    void solve(uint64_t seed);

    // Программные сеттеры (overrides env defaults).
    void set_neighborhood_size(uint32_t k) { neighborhood_size = k; }
};

} // namespace straple

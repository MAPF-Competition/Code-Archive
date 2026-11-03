#pragma once

#include <planner/epibtx/epibtx.hpp>

#include <cstdint>
#include <vector>


namespace straple {

// EPIBTX_MICRO — вариант EPIBTX для per-tick режима с inheritance of operations
// между тиками (warm-start, разрешённый только для per-tick context).
//
// Идея:
//   - Между двумя соседними тиками (~100ms) реальное состояние мира меняется
//     минимально (counter+1 у одного-нескольких агентов, 0-1 actions completed).
//   - desires из прошлого тика почти всегда остаются валидным near-optimal seed.
//   - Если агент завершил action между тиками (location/orientation изменились) —
//     shift desire через get_operation_next (FFF → FFW).
//   - Если desire всё ещё невалидно (path сломан / primitive_lock fails) —
//     fallback на default seed=0 (WWW).
//
// Класс — тонкая обёртка вокруг EPIBTX: единственная разница в том, что в
// конструкторе мы строим `effective_seed` из inherited_desires (с shift'ом и
// валидацией) и передаём его в EPIBTX как seed. EPIBTX::init_seed_desires
// (Pass 2 для free agents) попробует этот seed первым перед стандартными
// alternatives.
class EPIBTX_MICRO : public EPIBTX {
protected:
    // Inherited desires после shift+validation. Сохраняются для post-init
    // warm-up через try_apply_inherited(). Empty если inheritance ctor не
    // использовался.
    std::vector<uint32_t> inherited_effective_;

private:
    // Helper для конструктора с inheritance: строит effective_seed из
    // inherited_desires (с shift'ом если action завершился, и валидацией
    // primitive_lock + path existence). Static — вызывается до базового ctor'а
    // как аргумент `operations`. Доступ к protected EPIBTX::primitive_lock_allows
    // через friend-наследование (этот метод — член EPIBTX_MICRO).
    static std::vector<uint32_t> compute_effective_seed(
            const Robots &robots,
            const std::vector<uint32_t> &fallback_seed,
            const std::vector<uint32_t> &inherited_desires,
            const std::vector<int> &prev_loc,
            const std::vector<int> &prev_ori);

public:
    // Стандартный конструктор без inheritance (тождественен EPIBTX, но с
    // отдельным типом — позволяет diff'ом в bench отличить от EPIBTX baseline).
    EPIBTX_MICRO(Robots &robots, TimePoint end_time, const std::vector<uint32_t> &operations);

    // Конструктор с inheritance: принимает desires из прошлого тика и
    // location/orientation snapshot прошлого тика для shift detection.
    //
    // Параметры:
    //   - operations: стандартный seed (обычно vector(N, 0) = все WAIT-ops).
    //     Используется как fallback для агентов с невалидным inherited.
    //   - inherited_desires: desires solver'а с прошлого тика. Размер должен
    //     быть == robots.size(); если 0 — inheritance отключается (fallback на
    //     стандартный EPIBTX path).
    //   - prev_loc, prev_ori: snapshot location/orientation каждого агента на
    //     прошлом тике. Используются для detect'а завершения action: если
    //     prev_loc[r] != robots[r].pos.cell или prev_ori[r] != robots[r].pos.dir —
    //     desire shifts через get_operation_next.
    EPIBTX_MICRO(Robots &robots, TimePoint end_time,
                 const std::vector<uint32_t> &operations,
                 const std::vector<uint32_t> &inherited_desires,
                 const std::vector<int> &prev_loc,
                 const std::vector<int> &prev_ori);

    // Shared-init вариант для PEPIBTX_MICRO_LNS — переиспользует
    // smart_dist_dp + robot_desires вычисленные master'ом. Пропускает
    // O(N × |ops|) init на каждом worker'е.
    EPIBTX_MICRO(Robots &robots, TimePoint end_time,
                 const std::vector<uint32_t> &operations,
                 const std::vector<std::vector<int64_t>> &shared_smart_dist_dp,
                 const std::vector<std::vector<uint32_t>> &shared_robot_desires);

    // Clone solved state from another EPIBTX_MICRO instance. Использется
    // в PEPIBTX_MICRO_LNS: master делает full EPIBTX::solve(), потом
    // каждый thread импортирует master's solved state (used_pos, used_edge,
    // desires, score, skipped_init_, visited_*) и делает LNS только на
    // оставшийся budget. Это даёт threads больше LNS-времени чем в v4
    // (где каждый thread дублирует EPIBTX::solve).
    //
    // ВАЖНО: this->robots ссылается на собственную (thread-local) копию
    // Robots, отличную от source. Чтобы used_pos/used_edge были
    // консистентны, обе Robots должны быть deep copies одной outer
    // Robots (которая стабильна на время per-tick call).
    void clone_state_from(const EPIBTX_MICRO &source);

    // Post-init inheritance warm-up. Iterates по всем agents (в priority
    // order), для каждого пробует переключить desires[r] на
    // inherited_effective_[r]. Принимает только если score не уменьшается.
    //
    // Вызывается после EPIBTX::solve() — добавляет inheritance bias
    // без ломания baseline. В отличие от inheritance via init seed
    // (который ломал init Pass 2 → skipped_init_ trap), этот approach
    // безопасен.
    //
    // Если inherited_effective_ empty (no inheritance ctor used) —
    // no-op.
    void try_apply_inherited();
};

} // namespace straple

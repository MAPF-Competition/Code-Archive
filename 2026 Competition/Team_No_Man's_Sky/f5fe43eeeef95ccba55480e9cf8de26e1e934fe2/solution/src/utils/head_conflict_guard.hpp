#pragma once

#include <algorithm>
#include <unordered_map>
#include <vector>

#include "SharedEnv.h"
#include "States.h"

namespace straple {

// Head-conflict guard — пост-валидация плана от ЛЮБОГО executor'а,
// защита от head conflict (он же head-on F → permanent deadlock).
//
// "Head conflict": два (или больше) агента собираются войти в одну клетку,
// и оба собираются выполнить F. Если оба успеют стартовать F одновременно
// и попадут в IN-FORWARD primitive (counter > 0, current_action == FW),
// ActionModel заметит directed physical-dependency cycle, отвергнет F обоим,
// counters застрянут — permanent stuck, агенты больше никогда ничего не
// сделают. Этот guard предотвращает формирование такого состояния, блокируя
// старт F (counter=0 → counter=1) до того, как агенты вошли в primitive.
//
// Сам ASSERT, который ловит уже сформированный deadlock — в
// solution/src/utils/head_on_f_deadlock.hpp.
//
// Запускается в Executor::next_command ПОСЛЕ того, как backend (DEFAULT,
// ROLLING, SMART, MICRO, PRIORITY_TPG, step_planner, ...) заполнил
// agent_command (GO/STOP). Сканирует env->system_states + env->staged_actions,
// детектит head conflict и переписывает agent_command[i] = STOP — Simulator
// выполнит W вместо staged_actions[i].front().
//
// Логика блокировки:
// 1. Mid-F agents (counter > 0, current_action == FW) — это «owners» своих
//    target-клеток D (loc + moves[ori]).
// 2. Free-F planners (counter == 0, planned action == FW) — если их target
//    D совпадает с D у mid-F owner → блокируем (head-on или perpendicular
//    приближение к занятой клетке).
// 3. Если 2+ free-F planners идут в одну D → оставляем первого по id
//    (deterministic), остальных блокируем.
//
// Planned action для агента i вычисляется как:
//   - если agent_command[i] == STOP → W
//   - если delay.inDelay → W (Simulator всё равно поставит W)
//   - если staged_actions[i] пуст → W
//   - иначе staged_actions[i].front()
//
// Guard НЕ меняет staged_actions — только agent_command. Это сохраняет
// prefix-invariant (см. src/Simulator.cpp::validate_staged_actions_prefix).
//
// `sim_staged_ptr` (optional) — указатель на Simulator's actual staged_actions
// (side-channel из STEP/TICK pipeline). Когда не-nullptr, guard ДОПОЛНИТЕЛЬНО
// пишет W в sim_staged.front() для блокированного агента. Это заставляет
// Simulator's consume rule (staged.front()==W && action==W → erase) удалить
// первый op горизонта → на следующем тике агент видит следующий op, не
// застревает на старом F. Без write-through агент остаётся с F на front'е
// и блокируется каждый тик повторно → throughput хуже.
//
// Возвращает количество заблокированных агентов на этом тике.
//
// ЯДРО env-независимо (guard_core): принимает states/staged/commands + геометрию
// явно — им пользуются и env-обёртка ниже (реальный путь Executor::next_command),
// и World::predict (гард на ПРЕДСКАЗАННОМ состоянии, без env-workspace).
inline int apply_head_conflict_guard_core(
        const std::vector<State>& system_states,
        std::vector<std::vector<::Action>>& staged_actions,
        std::vector<ExecutionCommand>& agent_command,
        int num_of_agents,
        int rows,
        int cols,
        std::vector<std::vector<::Action>>* sim_staged_ptr = nullptr)
{
    const int n = num_of_agents;
    if (n <= 0) {
        return 0;
    }
    if (rows <= 0 || cols <= 0) {
        return 0;
    }
    if (static_cast<int>(system_states.size()) < n) {
        return 0;
    }
    if (static_cast<int>(agent_command.size()) < n) {
        return 0;
    }

    auto forwardDest = [rows, cols](int loc, int ori) -> int {
        if (loc < 0) {
            return -1;
        }
        const int row = loc / cols;
        const int col = loc % cols;
        switch (ori) {
            case 0: return (col + 1 < cols) ? loc + 1 : -1;
            case 1: return (row + 1 < rows) ? loc + cols : -1;
            case 2: return (col - 1 >= 0) ? loc - 1 : -1;
            case 3: return (row - 1 >= 0) ? loc - cols : -1;
            default: return -1;
        }
    };

    auto plannedAction = [&](int i) -> Action {
        if (agent_command[i] != ExecutionCommand::GO) {
            return Action::W;
        }
        // НЕ проверяем delay.inDelay! system_states.delay это snapshot
        // в момент sync_shared_env_executor (ДО Simulator::move::simulate_delay).
        // Simulator::move вызывает simulate_delay() ПОСЛЕ executor->next_command,
        // т.е. ПОСЛЕ guard. Реальное значение delay в action assignment может
        // отличаться. Stale view приводила к bug: agent в delay по env (planned=W),
        // delay снимается simulate_delay() → action=F → counter 0→1, guard
        // не блокировал. Pessimistic: считаем что delay-агент тоже может
        // start F → over-block безвреден.
        if (i >= static_cast<int>(staged_actions.size())) {
            return Action::W;
        }
        if (staged_actions[i].empty()) {
            return Action::W;
        }
        return staged_actions[i].front();
    };

    // Pass 1: mid-F owners. Агент в IN-FORWARD primitive занимает D.
    std::unordered_map<int, int> midForwardOwner;
    midForwardOwner.reserve(static_cast<size_t>(n) * 2 + 1);
    for (int i = 0; i < n; i++) {
        const State& s = system_states[i];
        if (s.counter.count <= 0) {
            continue;
        }
        if (s.counter.count >= s.counter.maxCount) {
            continue;
        }
        if (s.current_action != Action::FW) {
            continue;
        }
        const int dest = forwardDest(s.location, s.orientation);
        if (dest < 0) {
            continue;
        }
        midForwardOwner.emplace(dest, i);
    }

    // Pass 2: free-F planners. Counter == 0, planned action == F.
    std::unordered_map<int, std::vector<int>> freeForwardPlans;
    freeForwardPlans.reserve(static_cast<size_t>(n) * 2 + 1);
    for (int i = 0; i < n; i++) {
        const State& s = system_states[i];
        if (s.counter.count != 0) {
            continue;
        }
        if (plannedAction(i) != Action::FW) {
            continue;
        }
        const int dest = forwardDest(s.location, s.orientation);
        if (dest < 0) {
            continue;
        }
        freeForwardPlans[dest].push_back(i);
    }

    // Pass 3: hybrid стратегия.
    //   - case 1 (есть mid-F owner к D): блокируем ВСЕХ free-F к D
    //     (mid-F уже занят, второму нельзя пытаться войти).
    //   - case 2 (2+ free-F к D, нет mid-F): keep first by id, block rest.
    //     Deterministic tie-break — первый по id проходит, остальные ждут.
    //     На следующем тике он будет mid-F → case 1 блокирует остальных.
    //
    // Главный fix этого guard'а — НЕ в Pass 3, а в plannedAction (выше):
    // убран stale delay.inDelay check. Старая версия делала Pass 2 skip
    // для агентов в delay → их планирование F-к-D не видно guard'у. Затем
    // Simulator::move::simulate_delay() мог снять delay → action=F →
    // counter 0→1 без guard's блока. Это создавало race с одновременным
    // start F двумя агентами к одной D (opposite ori → head-on deadlock).
    // Helper: block agent — agent_command=STOP + write W в staged.front()
    // (через side-channel в Simulator's actual staged). Запись W заставляет
    // Simulator's consume rule (staged.front()==W && action==W) удалить
    // первый элемент → на следующем тике agent видит следующий op горизонта,
    // не застревает на старом F. Аналог поведения старого internal watchdog
    // в step_planner pipeline (commit bafc095) до универсализации guard'а.
    //
    // Безопасно для prefix-validation: W normalize'ится наружу (см.
    // src/Simulator.cpp::normalize_plan_actions), validate сравнивает только
    // не-W actions → prefix остаётся валиден.
    auto blockAgent = [&](int i) {
        if (agent_command[i] != ExecutionCommand::GO) {
            return false;
        }
        agent_command[i] = ExecutionCommand::STOP;
        // Зеркальное обновление staged_actions (наша read-сторона):
        if (i < static_cast<int>(staged_actions.size()) &&
                !staged_actions[i].empty()) {
            staged_actions[i].front() = Action::W;
        }
        // Запись в Simulator's actual staged через side-channel (если есть).
        if (sim_staged_ptr != nullptr &&
                i < static_cast<int>(sim_staged_ptr->size()) &&
                !(*sim_staged_ptr)[i].empty()) {
            (*sim_staged_ptr)[i].front() = Action::W;
        }
        return true;
    };

    int blockedCount = 0;
    for (auto& kv : freeForwardPlans) {
        const int dest = kv.first;
        std::vector<int>& candidates = kv.second;
        if (candidates.empty()) {
            continue;
        }
        const bool hasMidForward = midForwardOwner.count(dest) > 0;
        if (hasMidForward) {
            for (int agent_id : candidates) {
                if (blockAgent(agent_id)) {
                    blockedCount++;
                }
            }
        } else if (candidates.size() >= 2) {
            // Sort: non-delayed first (по id), затем delayed (по id).
            // Keep first → keeps non-delayed if exists (он реально движется).
            // Иначе keeps первого delayed (он всё равно W из-за delay).
            // Это compensates за inclusion delayed agents в Pass 2: они
            // нужны чтобы guard не пропускал race с simulate_delay(), но
            // в tie-break мы prefer productive non-delayed.
            std::sort(candidates.begin(), candidates.end(),
                    [&](int a, int b) {
                        const bool da = system_states[a].delay.inDelay;
                        const bool db = system_states[b].delay.inDelay;
                        if (da != db) return !da;  // non-delayed first
                        return a < b;
                    });
            for (size_t k = 1; k < candidates.size(); k++) {
                if (blockAgent(candidates[k])) {
                    blockedCount++;
                }
            }
        }
    }

    return blockedCount;
}

// env-обёртка для реального пути (Executor::next_command): гард на живых
// env->system_states / env->staged_actions. Вся логика — в ядре выше.
inline int apply_head_conflict_guard(
        SharedEnvironment* env,
        std::vector<ExecutionCommand>& agent_command,
        std::vector<std::vector<::Action>>* sim_staged_ptr = nullptr)
{
    if (env == nullptr) {
        return 0;
    }
    return apply_head_conflict_guard_core(env->system_states, env->staged_actions,
                                          agent_command, env->num_of_agents,
                                          env->rows, env->cols, sim_staged_ptr);
}

} // namespace straple

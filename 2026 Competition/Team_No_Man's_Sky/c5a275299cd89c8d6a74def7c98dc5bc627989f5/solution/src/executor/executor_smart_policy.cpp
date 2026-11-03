#include "executor_smart_policy.hpp"

#include "executor_rolling_policy.hpp"
#include "executor_trace.hpp"

#include <environment/info.hpp>
#include <utils/config.hpp>


// SMART executor policy implementation — чистый порт
// default_planner/default_executor.cpp:27-279, перебазированный на members
// starter-kit class Executor (executor->tpg, executor->predicted_states,
// executor->previous_locations, executor->window_size). См.
// executor_smart_policy.hpp для мотивации + diagnostics/
// rolling_already_used_bug.md для истории багов, которые закрывает этот
// executor (EPIBT::add_path assert 31 "already used" при multi-step plans).

#include <utils/assert.hpp>

#include <algorithm>
#include <limits>
#include <numeric>


namespace straple {
namespace smart_executor {

namespace {

[[nodiscard]] bool smart_edge_reservations_enabled() {
    // Default OFF: на 8-сценарийном sweep'е (MSEPIBTX(3)+GG, sim=10000)
    // SMART+edge_res дал +0.5% total vs SMART pure +2.6% baseline — фича
    // регрессировала на 2.1%. Гипотеза: SMART через TPG-invariant уже
    // устраняет head-on (j не попадёт на front[next_loc] если i зарезервировал),
    // forced-STOP нашего pre-pass'а просто блокирует валидно-движение.
    // Оставляем как env-флаг для experimentation на других setup'ах.
    static const bool cached = rolling_executor::env_bool("LORR_EXECUTOR_EDGE_RESERVATIONS", false);
    return cached;
}

[[nodiscard]] bool smart_blocked_priority_enabled() {
    // Default OFF: на 8-сценарийном sweep'е (MSEPIBTX(3)+GG, sim=10000) включение
    // дало -0.1% total с regression -6.1% на rand-D. SMART использует strict
    // TPG invariant + чёткий FIFO-order id'ов; sort может ломать MCP-symmetry,
    // которую default planner ждёт. Через env=1 включается для experimentation.
    static const bool cached = rolling_executor::env_bool("LORR_EXECUTOR_BLOCKED_PRIORITY", false);
    return cached;
}

[[nodiscard]] bool smart_staging_cap_enabled() {
    // Default OFF (для baseline). Если ON — staging в process_new_plan не
    // добавляет более window_size новых actions per agent (защита от
    // backlog'а stale-plan'а).
    static const bool cached = rolling_executor::env_bool("LORR_EXECUTOR_STAGING_CAP", false);
    return cached;
}

[[nodiscard]] int smart_window_override() {
    // -1 = no override (use default formula). >=1 = forced window_size.
    // Default no-override: на baseline run'е window_size = min_comm/(action_time*max_counter)+1.
    // Эксперимент: на rand-A trace показал, что MCP-trim в process_new_plan
    // обнуляет staged для 30-37% агентов в steady-state. Гипотеза: window=2
    // вместо window=3 даст менее aggressive trim → меньше staged_empty.
    static const int cached = []() {
        const char *p = std::getenv("LORR_EXECUTOR_WINDOW_OVERRIDE");
        if (p == nullptr || p[0] == '\0') {
            return -1;
        }
        try {
            const int v = std::stoi(p);
            return v >= 1 ? v : -1;
        } catch (...) {
            return -1;
        }
    }();
    return cached;
}

// Adaptive window — расширяет default-formula window в зависимости от N.
// Идея: на больших N (1000+) MCP отбрасывает много агентов до empty staged
// (см. trace на rand-A: 30-37% empty per round). Длиннее window даёт MCP
// больше subtick'ов чтобы chain'ы продвинулись. На малых N (≤200) chain'ы
// короткие, default window достаточен → не bump.
//
// Default OFF (не меняет flagship поведение).
//
// Schema:
//   N < 500   → window = default
//   500-1499  → window = max(default, 3)
//   1500-4999 → window = max(default, 5)
//   N >= 5000 → window = max(default, 7)
[[nodiscard]] int smart_adaptive_window(int default_window, int num_agents) {
    static const bool enabled = []() {
        if (rolling_executor::env_bool("LORR_EXECUTOR_ADAPTIVE_WINDOW", false)) {
            return true;
        }
        const straple::ExecutorType et = straple::get_config().executor.type;
        return et == straple::ExecutorType::SMART_ADAPT
                || et == straple::ExecutorType::SMART_BEST;
    }();
    if (!enabled) {
        return default_window;
    }
    int target = default_window;
    if (num_agents >= 5000) {
        target = std::max(target, 7);
    } else if (num_agents >= 1500) {
        target = std::max(target, 5);
    } else if (num_agents >= 500) {
        target = std::max(target, 3);
    }
    return target;
}

// Сохранять старый staged-prefix если MCP не успел его отыграть. Default OFF
// для SMART (в отличие от PRIORITY_TPG, где default ON).
//
// SMART использует persistent TPG: после process_new_plan executor->tpg
// содержит только reservations, которые подтвердил MCP. Если мы сохраним
// staged action которое MCP не валидировал, в next_command mcp_dispatch
// увидит tpg[next_loc].empty() ⇒ GO. Это безопасно когда никто другой не
// планирует тот же next_loc, но при collision в этом тике ActionModel
// downgrade'ит до W (numPlannerErrors++). Поэтому SMART здесь default OFF —
// нужен sweep чтобы понять trade-off.
//
// На PRIORITY_TPG предохранитель из predict_resolve в next_command уже
// блокирует sweep-collision'ы, поэтому keep_prev там безопаснее по умолчанию.
[[nodiscard]] bool smart_keep_prev_staged_enabled() {
    static const bool cached = rolling_executor::env_bool("LORR_EXECUTOR_KEEP_PREV_STAGED", false);
    return cached;
}

[[nodiscard]] bool smart_chain_mcp_enabled() {
    // Default OFF для type=SMART. Default ON для type=SMART_CHAIN (новый
    // executor type, специально для chain-MCP экспериментов на E-track).
    //
    // Chain-MCP fix (2026-05-05): двух-проходный update temp_tpg в outer loop
    // (init seeds → move-adds) вместо single-pass. Это устраняет race
    // condition где low-id агент уходящий из cell Y оказывается ПОЗАДИ
    // high-id агента входящего в Y (assert 424 в next_command). Подробно:
    // executor_smart_policy.cpp:389-440. Ранее crash'ило по assert 411/415/424
    // на E-track (DEFAULT planner с simulated delay).
    static const bool cached = []() {
        if (rolling_executor::env_bool("LORR_EXECUTOR_CHAIN_MCP", false)) {
            return true;
        }
        const straple::ExecutorType et = straple::get_config().executor.type;
        return et == straple::ExecutorType::SMART_CHAIN
                || et == straple::ExecutorType::SMART_BEST;
    }();
    return cached;
}

} // namespace


std::vector<int> &SmartExecutor::blocked_counters(int n) {
    if (static_cast<int>(blocked_counters_storage.size()) != n) {
        blocked_counters_storage.assign(n, 0);
    }
    return blocked_counters_storage;
}

std::vector<char> &SmartExecutor::swap_blocked_state(int n) {
    if (static_cast<int>(swap_blocked_storage.size()) != n) {
        swap_blocked_storage.assign(n, 0);
    }
    return swap_blocked_storage;
}


void SmartExecutor::initialize(::Executor *host, int /*preprocess_time_limit*/) {
    ::Executor *executor = host;
    // Те же вычисления, что у default_executor.cpp:29 и
    // rolling_policy_common.cpp:168-187. window_size определяет сколько
    // simulator-тиков mcp-симуляция прогоняет staged_actions.
    //
    //   window_size = min_comm_time / (action_time * max_counter) + 1
    //
    // Для random64 (min_comm=27, action_time=1, max_counter=3): window_size=10,
    // что совпадает с min_plan_steps у bridge.
    executor->tpg.resize(executor->env->map.size());
    executor->previous_locations.resize(executor->env->num_of_agents, -1);
    executor->window_size = executor->env->min_planner_communication_time /
            (executor->env->action_time * executor->env->max_counter) +
            1;
    if (executor->window_size < 1) {
        executor->window_size = 1;
    }
    // Adaptive window first (may bump default), then explicit override beats it.
    executor->window_size = smart_adaptive_window(executor->window_size,
            executor->env->num_of_agents);
    {
        const int override = smart_window_override();
        if (override >= 1) {
            executor->window_size = override;
        }
    }

    if (exec_trace::enabled()) {
        const SharedEnvironment *env = executor->env;
        exec_trace::log_init("SMART", env->num_of_agents, env->rows, env->cols,
                env->max_counter, env->action_time,
                env->min_planner_communication_time, executor->window_size);
    }
}


std::vector<State> SmartExecutor::process_new_plan(
        ::Executor *host,
        int /*sync_time_limit*/,
        Plan &plan_struct,
        std::vector<std::vector<Action>> &staged_actions) {
    ::Executor *executor = host;
    SharedEnvironment *env = executor->env;

    ASSERT(static_cast<int>(env->curr_states.size()) >= env->num_of_agents, 400,
            "smart::process_new_plan: curr_states.size() < num_of_agents");
    ASSERT(static_cast<int>(env->system_states.size()) >= env->num_of_agents, 401,
            "smart::process_new_plan: system_states.size() < num_of_agents");
    ASSERT(static_cast<int>(staged_actions.size()) >= env->num_of_agents, 402,
            "smart::process_new_plan: staged_actions.size() < num_of_agents");
    ASSERT(static_cast<int>(plan_struct.actions.size()) >= env->num_of_agents, 403,
            "smart::process_new_plan: plan.size() < num_of_agents");

    if (static_cast<int>(executor->previous_locations.size()) < env->num_of_agents) {
        executor->previous_locations.resize(env->num_of_agents, -1);
    }

    // Resolve window_size fallback — initialize_policy мог не вызваться,
    // если Executor сконструирован через кастомный путь.
    if (executor->window_size <= 0) {
        executor->window_size = env->min_planner_communication_time /
                (env->action_time * env->max_counter) + 1;
        if (executor->window_size <= 0) {
            executor->window_size = 1;
        }
        executor->window_size = smart_adaptive_window(executor->window_size, env->num_of_agents);
    }
    {
        const int override = smart_window_override();
        if (override >= 1 && executor->window_size != override) {
            executor->window_size = override;
        }
    }

    if (static_cast<int>(executor->predicted_states.size()) != env->num_of_agents) {
        executor->predicted_states = env->system_states;
    }

    // Seed TPG on первый tick симулятора — default:58-68.
    // После этого invariant `tpg[sys_loc[i]].front() == i` должен держаться
    // самими mcp-проходами и next_command'ом.
    if (env->system_timestep == 0) {
        for (int i = 0; i < env->num_of_agents; i++) {
            const int loc = env->curr_states[i].location;
            if (loc >= 0 && loc < static_cast<int>(executor->tpg.size())) {
                executor->tpg[loc].push_back(i);
            }
        }
    }

    for (int i = 0; i < env->num_of_agents; i++) {
        executor->previous_locations[i] = env->system_states[i].location;
    }

    const auto moves = straple::exec::orientation_moves(env);
    const std::vector<std::vector<Action>> &plan = plan_struct.actions;
    if (plan.empty()) {
        return executor->predicted_states;
    }

    // Optional staging cap: limit staged_actions size to ~window_size, чтобы
    // избежать backlog'а stale-plan'а (когда MCP в next round не успевает их
    // обнулить, и planner получает stale predicted). Default OFF — cap = INT_MAX.
    const bool cap_enabled = smart_staging_cap_enabled();
    const int cap_limit = cap_enabled
            ? std::max(1, executor->window_size)
            : std::numeric_limits<int>::max();

    // Сохраняем размер staged ДО append'а нового плана. Используется ниже
    // в trim-этапе, чтобы не выбрасывать старый план если MCP-симуляция
    // не успела дойти до его конца (опционально, см. smart_keep_prev_staged_enabled).
    const bool keep_prev_staged = smart_keep_prev_staged_enabled();
    std::vector<int> prev_staged_size;
    if (keep_prev_staged) {
        prev_staged_size.assign(env->num_of_agents, 0);
        for (int i = 0; i < env->num_of_agents; i++) {
            prev_staged_size[i] = static_cast<int>(staged_actions[i].size());
        }
    }

    // =============================================================
    // First pass: staged_actions += plan; tpg += FW-reservations.
    //
    // curr_states advance'ится локально (1 F = 1 cell) только для того,
    // чтобы получить "правильный адрес" следующего tpg.push_back'а — это
    // не physical prediction. Фактический predicted_states установится
    // во втором (mcp) проходе.
    // =============================================================
    std::vector<State> curr_states = executor->predicted_states;

    for (int timestep = 0;
            timestep < static_cast<int>(plan[0].size()) && timestep < executor->window_size;
            timestep++) {
        for (int i = 0; i < env->num_of_agents; i++) {
            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;
            const Action act = plan[i][timestep];

            if (act == Action::FW) {
                new_location = new_location + moves[curr_states[i].orientation];
                if (new_location >= 0 &&
                        new_location < static_cast<int>(executor->tpg.size())) {
                    executor->tpg[new_location].push_back(i);
                }
            } else if (act == Action::CR) {
                new_orientation = (curr_states[i].orientation + 1) % 4;
            } else if (act == Action::CCR) {
                new_orientation = (curr_states[i].orientation - 1) % 4;
                if (new_orientation == -1) {
                    new_orientation = 3;
                }
            }
            curr_states[i].location = new_location;
            curr_states[i].orientation = new_orientation;
            curr_states[i].timestep += 1;

            if (act != Action::NA && act != Action::W) {
                if (static_cast<int>(staged_actions[i].size()) < cap_limit) {
                    staged_actions[i].push_back(act);
                }
            }
        }
    }

    // =============================================================
    // Second pass (mcp): conflict-resolved simulation.
    //
    // Стартуем от env->system_states (ground truth). Прогоняем через
    // window_size тиков:
    //   - Для каждого агента пытаемся исполнить staged_actions[i][action_index[i]].
    //   - Для FW: валидируем tpg[next].front() == i. Если нет — агент
    //     остаётся на месте (action_index не продвигаем, попробуем на
    //     следующем subticke mcp).
    //   - На успешном move — pop tpg[pre_loc] и push temp_tpg[new_loc].
    //   - На t==0 — seed temp_tpg всеми pre_states[i].location (default:
    //     177-183, гарантирует инвариант в temp_tpg до вызова мcp у
    //     следующего plan-цикла).
    // =============================================================
    std::vector<int> action_index(env->num_of_agents, 0);
    curr_states = env->system_states;
    std::vector<std::list<int>> temp_tpg(executor->tpg.size());

    const bool chain_mcp = smart_chain_mcp_enabled();
    const int chain_max_iter = chain_mcp ? env->num_of_agents : 1;

    for (int t = 0; t < executor->window_size; t++) {
        std::vector<State> pre_states = curr_states;
        std::vector<char> done_this_subtick(env->num_of_agents, 0);
        std::vector<char> popped_in_inner(env->num_of_agents, 0);

        // Fixed-point loop: repeat through agents until no progress (chain
        // drain в одном subtick'е). Без chain_mcp = max_iter=1 (legacy).
        bool changed = true;
        int iter = 0;
        while (changed && iter < chain_max_iter) {
            changed = false;
            iter++;
            for (int i = 0; i < env->num_of_agents; i++) {
                if (done_this_subtick[i]) {
                    continue;
                }
                if (static_cast<int>(staged_actions[i].size()) <= action_index[i]) {
                    // Нет staged action для этого агента — его "pseudo-wait".
                    curr_states[i].timestep++;
                    done_this_subtick[i] = 1;
                    continue;
                }

                const Action curr_action = staged_actions[i][action_index[i]];
                const int curr_location = curr_states[i].location;
                const int curr_orientation = curr_states[i].orientation;
                int new_location = curr_location;
                int new_orientation = curr_orientation;

                // Инвариант tpg[curr_loc].front()==i держится в DEFAULT-pipeline.
                // В STEP (per-tick reseed + остаток-горизонт) он может нарушиться —
                // graceful-skip агента (стоит этот subtick) вместо abort.
                if (curr_location < 0 || curr_location >= static_cast<int>(executor->tpg.size()) ||
                        executor->tpg[curr_location].empty() ||
                        executor->tpg[curr_location].front() != i) {
                    done_this_subtick[i] = 1;
                    continue;
                }

                bool acted = false;
                if (curr_action == Action::FW) {
                    new_location = curr_location + moves[curr_orientation];
                    if (new_location < 0 ||
                            new_location >= static_cast<int>(executor->tpg.size())) {
                        // STEP: остаток-горизонт может дать FW за границу — skip.
                        done_this_subtick[i] = 1;
                        continue;
                    }
                    if (executor->tpg[new_location].empty() ||
                            executor->tpg[new_location].front() == i) {
                        action_index[i]++;
                        acted = true;
                    } else {
                        // Кто-то другой впереди в очереди — стоим на месте.
                        new_location = curr_location;
                    }
                } else if (curr_action == Action::CR) {
                    new_orientation = (curr_orientation + 1) % 4;
                    action_index[i]++;
                    acted = true;
                } else if (curr_action == Action::CCR) {
                    new_orientation = (curr_orientation - 1) % 4;
                    if (new_orientation == -1) {
                        new_orientation = 3;
                    }
                    action_index[i]++;
                    acted = true;
                }

                curr_states[i].location = new_location;
                curr_states[i].orientation = new_orientation;

                if (acted) {
                    done_this_subtick[i] = 1;
                    changed = true;
                    // Chain pop (FW): if i moved, pop tpg[curr_location] now
                    // so subsequent iterations see the cell as freed.
                    if (chain_mcp && curr_action == Action::FW &&
                            new_location != curr_location) {
                        if (!executor->tpg[curr_location].empty() &&
                                executor->tpg[curr_location].front() == i) {
                            executor->tpg[curr_location].pop_front();
                            popped_in_inner[i] = 1;
                        }
                    }
                }
            }
        }

        // Обновление temp_tpg по результатам этого sub-tick'а — default:177-193.
        //
        // ВАЖНО: разделяем на ДВА прохода (init-seed и move-add).
        // С chain-MCP в одном subtick'е низко-id агент может уйти из cell Y, а
        // высоко-id агент — зайти в Y. Если делать оба действия в одной
        // итерации `for (i)`, то для high-id i (mover INTO Y) move-add
        // выполнится РАНЬШЕ, чем для low-id j (init-seed Y) пройдёт init-seed
        // того же j. Тогда temp_tpg[Y] = [i, j] (mover впереди current
        // resident), и assert 424 в next_command падает когда j физически
        // ещё на Y mid-action: tpg[Y].front()==i ≠ j.
        //
        // Правильный порядок: init-seed для всех current residents (по их id),
        // затем move-add для всех движущихся (тоже по id). Тогда temp_tpg[Y] =
        // [j, i] — current resident впереди mover'а. Это инвариант для
        // legacy MCP (в нём такого пересечения нет, поэтому single-pass
        // работал) и обязателен для chain-MCP.

        // Pass 1: init-seed temp_tpg всеми pre_states[i].location при t==0.
        if (t == 0) {
            for (int i = 0; i < env->num_of_agents; i++) {
                const int pre_loc = pre_states[i].location;
                if (pre_loc >= 0 && pre_loc < static_cast<int>(temp_tpg.size())) {
                    temp_tpg[pre_loc].push_back(i);
                }
            }
        }

        // Pass 2: для каждого move'нувшегося агента — pop executor->tpg
        // (если не popped в inner) + push на new_loc в temp_tpg.
        for (int i = 0; i < env->num_of_agents; i++) {
            if (pre_states[i].location != curr_states[i].location) {
                const int pre_loc = pre_states[i].location;
                const bool pre_in_range = pre_loc >= 0 &&
                        pre_loc < static_cast<int>(executor->tpg.size());
                // Skip pop if chain-mcp already popped in inner loop. Инвариант
                // tpg[pre_loc].front()==i держится в DEFAULT; в STEP graceful.
                if (!popped_in_inner[i] && pre_in_range &&
                        !executor->tpg[pre_loc].empty() &&
                        executor->tpg[pre_loc].front() == i) {
                    executor->tpg[pre_loc].pop_front();
                }
                const int new_loc = curr_states[i].location;
                if (new_loc >= 0 && new_loc < static_cast<int>(temp_tpg.size())) {
                    temp_tpg[new_loc].push_back(i);
                }
            }
        }
    }

    // Обрезаем staged до действительно отыгранных действий — default:195-201.
    // next_command будет видеть только те actions, которые mcp-симуляция
    // сочла выполнимыми в окне window_size. Это поддерживает invariant
    // `tpg[sys_loc[i]].front() == i` на всех последующих вызовах
    // next_command'а — иначе assert 424 начинает падать.
    //
    // Если keep_prev_staged ON (env-opt-in для SMART), И MCP не отыграл
    // вообще ни одного действия (action_index==0), сохраняем prev_staged_size
    // — т.е. старый staged-префикс не выбрасывается даже если MCP его
    // не валидировал. Conservative-вариант: только при action_index==0,
    // чтобы не плодить «лишних» kept actions, конфликтующих с persistent
    // TPG SMART'а (см. smart_keep_prev_staged_enabled() для рисков).
    for (int i = 0; i < env->num_of_agents; i++) {
        int target = action_index[i];
        if (keep_prev_staged && action_index[i] == 0 &&
                i < static_cast<int>(prev_staged_size.size())) {
            target = prev_staged_size[i];
        }
        if (target < static_cast<int>(staged_actions[i].size())) {
            staged_actions[i].resize(target);
        }
    }

    // Reset per-tick bookkeeping — default:203-208. Нужно чтобы EPIBT и
    // другие планеры на следующем цикле не видели "остатки" in-flight
    // movement'а в env->curr_states.
    for (int i = 0; i < env->num_of_agents; i++) {
        straple::exec::clear_transient(curr_states[i]);
    }

    executor->predicted_states = std::move(curr_states);
    executor->tpg = std::move(temp_tpg);

    if (exec_trace::enabled()) {
        int max_plan_length = 0;
        int empty_plan_count = 0;
        for (int i = 0; i < env->num_of_agents; i++) {
            const int len = static_cast<int>(plan[i].size());
            if (len > max_plan_length) {
                max_plan_length = len;
            }
            if (len == 0) {
                empty_plan_count++;
            }
        }
        int empty_staged = 0;
        for (int i = 0; i < env->num_of_agents; i++) {
            if (staged_actions[i].empty()) {
                empty_staged++;
            }
        }
        exec_trace::log_plan(env->system_timestep, env->num_of_agents,
                max_plan_length, executor->window_size,
                executor->window_size /*mcp_iters*/, empty_staged, empty_plan_count);
    }

    return executor->predicted_states;
}


void SmartExecutor::next_command(
        ::Executor *host,
        int /*exec_time_limit*/,
        std::vector<ExecutionCommand> &agent_command) {
    ::Executor *executor = host;
    SharedEnvironment *env = executor->env;

    ASSERT(static_cast<int>(env->system_states.size()) >= env->num_of_agents, 420,
            "smart::next_command: system_states.size() < num_of_agents");
    ASSERT(static_cast<int>(executor->previous_locations.size()) >= env->num_of_agents, 421,
            "smart::next_command: previous_locations.size() < num_of_agents");
    ASSERT(static_cast<int>(agent_command.size()) >= env->num_of_agents, 422,
            "smart::next_command: agent_command.size() < num_of_agents");

    const int n = env->num_of_agents;

    // Обновление tpg по фактическим physical-move'ам прошлого тика —
    // default:219-232. Инвариант: если агент моved, он был на front'е
    // tpg[prev_location]; pop его оттуда и сдвигаем previous_locations.
    auto &blocked = blocked_counters(n);
    for (int i = 0; i < n; i++) {
        const int prev_location = executor->previous_locations[i];
        const int curr_location = env->system_states[i].location;
        // Инвариант tpg[prev].front()==i держится в DEFAULT; в STEP (per-tick
        // reseed + остаток-горизонт) может нарушиться — graceful вместо abort.
        const bool prev_in_range = prev_location >= 0 &&
                prev_location < static_cast<int>(executor->tpg.size());
        const bool moved = (prev_location != curr_location);
        if (prev_in_range && !executor->tpg[prev_location].empty() &&
                executor->tpg[prev_location].front() == i) {
            if (moved) {
                executor->tpg[prev_location].pop_front();
                executor->previous_locations[i] = curr_location;
            }
        } else if (moved) {
            executor->previous_locations[i] = curr_location;
        }
        // Update blocked counter: increment if agent had FW staged but didn't move.
        if (i < static_cast<int>(env->staged_actions.size()) &&
                !env->staged_actions[i].empty() &&
                env->staged_actions[i].front() == Action::FW) {
            if (moved) {
                blocked[i] = 0;
            } else {
                if (blocked[i] < std::numeric_limits<int>::max() / 2) {
                    blocked[i]++;
                }
            }
        } else {
            blocked[i] = 0;
        }
    }

    // ---- Edge-reservation pre-pass: head-on swap detection ---------------
    // TPG invariant guard'ит "очередь на cell", но не ребро. Если i хочет FW
    // в cell, занятую агентом j с opposite orientation и FW staged → head-on.
    // Tiebreak по id (lower wins). Higher-id агент получает forced STOP в
    // mcp_dispatch (через swap_blocked[i]=1), TPG invariant остаётся (мы
    // только дополнительно STOP, не GO).
    auto &swap_blocked = swap_blocked_state(n);
    std::fill(swap_blocked.begin(), swap_blocked.end(), 0);
    if (smart_edge_reservations_enabled()) {
        const auto moves = straple::exec::orientation_moves(env);
        const int map_size = static_cast<int>(executor->tpg.size());
        std::vector<int> cell_occupant(map_size, -1);
        for (int i = 0; i < n; i++) {
            const int loc = env->system_states[i].location;
            if (loc >= 0 && loc < map_size && cell_occupant[loc] == -1) {
                cell_occupant[loc] = i;
            }
        }
        for (int i = 0; i < n; i++) {
            if (env->staged_actions[i].empty() ||
                    env->staged_actions[i].front() != Action::FW) {
                continue;
            }
            const int loc_i = env->system_states[i].location;
            const int ori_i = env->system_states[i].orientation;
            if (ori_i < 0 || ori_i >= 4) {
                continue;
            }
            const int next_i = loc_i + moves[ori_i];
            if (next_i < 0 || next_i >= map_size) {
                continue;
            }
            const int j = cell_occupant[next_i];
            if (j < 0 || j == i || j >= n) {
                continue;
            }
            const int ori_j = env->system_states[j].orientation;
            if (ori_j < 0 || ori_j >= 4) {
                continue;
            }
            if ((ori_i + 2) % 4 != ori_j) {
                continue;
            }
            if (env->staged_actions[j].empty() ||
                    env->staged_actions[j].front() != Action::FW) {
                continue;
            }
            // Confirmed head-on. Lower id wins.
            if (i > j) {
                swap_blocked[i] = 1;
            }
        }
    }

    // Order агентов: по убыванию blocked_count (давно ждущие — первыми).
    // Это лечит «низкоиндексированные сидят на reservation первыми просто
    // потому что их id < N»: при чистой for-loop по id agent 0 всегда
    // приоритетнее agent N-1, что неестественно. После sort'а пары agent0/agentN-1
    // конкурирующие за cell разруливаются в пользу того, кто давно ждёт.
    std::vector<int> order(n);
    std::iota(order.begin(), order.end(), 0);
    if (smart_blocked_priority_enabled()) {
        std::stable_sort(order.begin(), order.end(), [&](int lhs, int rhs) {
            if (blocked[lhs] != blocked[rhs]) {
                return blocked[lhs] > blocked[rhs];
            }
            return lhs < rhs;
        });
    }

    std::vector<bool> curr_decision(n, false);
    for (int i : order) {
        this->mcp(executor, i, curr_decision, agent_command);
    }

    if (exec_trace::enabled()) {
        const auto moves = straple::exec::orientation_moves(env);
        const int map_size = static_cast<int>(executor->tpg.size());
        // Build cell_occupant by physical system_states (not predicted) — даёт
        // картину "кто реально стоит в next_loc". Используется и в swap_blocked
        // pre-pass и теперь в trace для STOP reason'ов.
        std::vector<int> cell_occupant(map_size, -1);
        for (int i = 0; i < n; i++) {
            const int loc = env->system_states[i].location;
            if (loc >= 0 && loc < map_size && cell_occupant[loc] == -1) {
                cell_occupant[loc] = i;
            }
        }

        int go_count = 0;
        int stop_count = 0;
        int fw_blocked = 0;
        int swap_detected_count = 0;
        int empty_staged_count = 0;
        const int tick = env->system_timestep;

        for (int i = 0; i < n; i++) {
            const int loc = env->system_states[i].location;
            const int ori = env->system_states[i].orientation;
            const bool has_staged = i < static_cast<int>(env->staged_actions.size())
                    && !env->staged_actions[i].empty();
            const int staged_size = (i < static_cast<int>(env->staged_actions.size()))
                    ? static_cast<int>(env->staged_actions[i].size())
                    : 0;
            const int action_req_v = has_staged
                    ? static_cast<int>(env->staged_actions[i].front())
                    : static_cast<int>(Action::NA);

            int next_loc = -1;
            int tpg_front = -2;
            int occupant = -1;
            const char *command_str = "STOP";
            const char *reason = "unknown";

            if (agent_command[i] == ExecutionCommand::GO) {
                go_count++;
                command_str = "GO";
                if (!has_staged) {
                    reason = "go_empty";
                } else if (env->staged_actions[i].front() == Action::FW) {
                    reason = "go_fw";
                    if (ori >= 0 && ori < 4) {
                        next_loc = loc + moves[ori];
                        if (next_loc >= 0 && next_loc < map_size) {
                            tpg_front = executor->tpg[next_loc].empty()
                                    ? -1
                                    : executor->tpg[next_loc].front();
                            occupant = cell_occupant[next_loc];
                        }
                    }
                } else if (env->staged_actions[i].front() == Action::W) {
                    reason = "go_wait";
                } else {
                    reason = "go_rotation";
                }
            } else {
                stop_count++;
                command_str = "STOP";
                if (!has_staged) {
                    reason = "staged_empty";
                    empty_staged_count++;
                } else if (i < static_cast<int>(swap_blocked.size()) && swap_blocked[i]) {
                    reason = "swap_blocked";
                    fw_blocked++;
                    swap_detected_count++;
                    if (ori >= 0 && ori < 4) {
                        next_loc = loc + moves[ori];
                        if (next_loc >= 0 && next_loc < map_size) {
                            tpg_front = executor->tpg[next_loc].empty()
                                    ? -1
                                    : executor->tpg[next_loc].front();
                            occupant = cell_occupant[next_loc];
                        }
                    }
                } else if (env->staged_actions[i].front() == Action::FW) {
                    fw_blocked++;
                    if (ori < 0 || ori >= 4) {
                        reason = "rotation_invalid";
                    } else {
                        next_loc = loc + moves[ori];
                        if (next_loc < 0 || next_loc >= map_size) {
                            reason = "out_of_bounds";
                        } else {
                            tpg_front = executor->tpg[next_loc].empty()
                                    ? -1
                                    : executor->tpg[next_loc].front();
                            occupant = cell_occupant[next_loc];
                            if (tpg_front == -1) {
                                reason = "tpg_empty";
                            } else if (tpg_front == i) {
                                // Should not normally STOP here — but record edge case.
                                reason = "tpg_front_self_stop";
                            } else {
                                reason = "tpg_front_mismatch";
                            }
                        }
                    }
                } else {
                    reason = "rotation_stopped";
                }
            }

            exec_trace::log_robot(tick, i, loc, ori, action_req_v,
                    command_str, reason, blocked[i], staged_size,
                    next_loc, tpg_front, occupant);
        }

        exec_trace::log_tick(tick, n, go_count, stop_count,
                fw_blocked, swap_detected_count, empty_staged_count);
    }
}


bool SmartExecutor::mcp(
        ::Executor *host,
        int agent_id,
        std::vector<bool> & /*curr_decision*/,
        std::vector<ExecutionCommand> &agent_command) {
    ::Executor *executor = host;
    SharedEnvironment *env = executor->env;

    if (env->staged_actions[agent_id].empty()) {
        agent_command[agent_id] = ExecutionCommand::STOP;
        return false;
    }
    if (env->staged_actions[agent_id].front() != Action::FW) {
        // Rotation / wait — всегда GO, тpg не задействуется.
        agent_command[agent_id] = ExecutionCommand::GO;
        return true;
    }

    // Head-on swap blocker (заполняется в next_command pre-pass'е).
    // Если higher-id в head-on паре — STOP, чтобы lower-id мог пройти.
    {
        const int n = env->num_of_agents;
        const auto &swap_blocked = swap_blocked_state(n);
        if (agent_id >= 0 && agent_id < static_cast<int>(swap_blocked.size()) &&
                swap_blocked[agent_id]) {
            agent_command[agent_id] = ExecutionCommand::STOP;
            return false;
        }
    }

    const auto moves = straple::exec::orientation_moves(env);
    const int curr_location = env->system_states[agent_id].location;
    const int curr_orientation = env->system_states[agent_id].orientation;
    if (curr_orientation < 0 || curr_orientation >= 4) {
        agent_command[agent_id] = ExecutionCommand::STOP;
        return false;
    }
    const int next_location = curr_location + moves[curr_orientation];
    if (next_location < 0 || next_location >= static_cast<int>(executor->tpg.size())) {
        agent_command[agent_id] = ExecutionCommand::STOP;
        return false;
    }

    // Note: chain-push (give GO если blocker сам move'ится) несовместим с
    // нашим strict tpg invariant. Blocker move'ится, но если он НЕ на
    // front'е tpg[next_of_blocker] — invariant после move'а сломан,
    // assert 424 fires on next tick. Default executor такой же — без
    // chain-push'а. Если нужен chain-push, это требует релаксации
    // invariant'а и отдельной работы.
    if (executor->tpg[next_location].empty() ||
            executor->tpg[next_location].front() == agent_id) {
        agent_command[agent_id] = ExecutionCommand::GO;
        return true;
    }

    agent_command[agent_id] = ExecutionCommand::STOP;
    return false;
}

} // namespace smart_executor
} // namespace straple

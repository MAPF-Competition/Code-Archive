#include <bridge/world.hpp>

#include <bridge/shared_env_bridge_internal.hpp>

#include "SharedEnv.h"
#include "States.h"
#include "Tasks.h"

#include <environment/graph.hpp>
#include <utils/assert.hpp>
#include <utils/config.hpp>
#include <utils/tools.hpp>

#include <algorithm>
#include <istream>
#include <mutex>
#include <string>
#include <vector>

namespace straple::bridge::detail {

std::istream &operator>>(std::istream &input, World &world) {
    ASSERT(input, 196, "invalid input");
    std::string line;
    std::getline(input, line);
    ASSERT(line == "agent id,row,col", 197, "invalid header");
    uint32_t expected_id = 0;
    while (std::getline(input, line)) {
        auto strs = split(line, ',');
        ASSERT(strs.size() == 3, 198, "invalid csv line");
        const uint32_t id = static_cast<uint32_t>(std::stoll(strs[0]));
        const uint32_t row = static_cast<uint32_t>(std::stoll(strs[1]));
        const uint32_t col = static_cast<uint32_t>(std::stoll(strs[2]));
        ASSERT(id == expected_id, 199, "invalid id");
        Agent agent;
        agent.pos = Position(row, col, 0);
        agent.node = get_graph().get_node(agent.pos);
        world.agents.push_back(agent);
        expected_id++;
    }
    return input;
}

void build_world_agents_from_env(World &world, const SharedEnvironment &env,
                                 const std::vector<std::vector<::Action>> &staged,
                                 const std::vector<int> &delay_age) {
    const int agent_count = env.num_of_agents;
    const int state_count = static_cast<int>(env.system_states.size());
    const int staged_count = static_cast<int>(staged.size());
    const int age_count = static_cast<int>(delay_age.size());
    world.tick = env.system_timestep;
    if (state_count > 0) {
        const ::State &first_state = env.system_states[0];
        world.action_cost = first_state.counter.maxCount;
        world.delay_min = first_state.delay.minDelay;
        world.delay_max = first_state.delay.maxDelay;
    }
    world.agents.resize(static_cast<size_t>(agent_count));
    for (int agent = 0; agent < agent_count; agent++) {
        Agent &world_agent = world.agents[static_cast<size_t>(agent)];
        if (agent < state_count) {
            const ::State &st = env.system_states[static_cast<size_t>(agent)];
            world_agent.location = st.location;
            world_agent.orientation = st.orientation;
            world_agent.current_action = st.current_action;
            world_agent.counter_count = st.counter.count;
            world_agent.in_delay = st.delay.inDelay;
        } else {
            world_agent.location = -1;
            world_agent.orientation = -1;
            world_agent.current_action = ::Action::NA;
            world_agent.counter_count = 0;
            world_agent.in_delay = false;
        }
        if (agent < staged_count) {
            world_agent.staged = staged[static_cast<size_t>(agent)];
        } else {
            world_agent.staged.clear();
        }
        world_agent.delay_age = agent < age_count
                ? delay_age[static_cast<size_t>(agent)]
                : 0;
        world_agent.delay_left = -1;
        world_agent.stop = false;
        world_agent.task_id = -1;
        world_agent.task_index = -1;
    }
}

void WorldTracker::reset_baseline(int agent_count, int now) {
    std::lock_guard<std::mutex> lock(mutex_);
    bound_task_id_.assign(static_cast<size_t>(agent_count), -1);
    last_idx_.assign(static_cast<size_t>(agent_count), 0);
    hard_commit_emitted_.assign(static_cast<size_t>(agent_count), 0);
    done_emitted_.assign(static_cast<size_t>(agent_count), 0);
    last_system_tick_ = now;
    initialized_ = true;
}

void WorldTracker::push_event(int tick, int agent, int task_id, int seq, int kind) {
#ifdef LORR_STATS
    metrics_.event_tick.push_back(tick);
    metrics_.event_agent.push_back(agent);
    metrics_.event_task_id.push_back(task_id);
    metrics_.event_seq.push_back(seq);
    metrics_.event_kind.push_back(kind);
#else
    (void) tick;
    (void) agent;
    (void) task_id;
    (void) seq;
    (void) kind;
#endif
}

void WorldTracker::observe_tick(const SharedEnvironment &env, const std::vector<int> &delay_age,
                                bool capture_full) {
    const int agent_count = env.num_of_agents;
    if (agent_count <= 0) {
        return;
    }
    const int now = env.system_timestep;
    if (!initialized_ || static_cast<int>(bound_task_id_.size()) != agent_count) {
        reset_baseline(agent_count, now);
        return;  // первый (или agent-count-changed) тик: только seed baseline, детекции нет
    }
    if (now <= last_system_tick_) {
        return;  // тот же реальный тик (повторный next_command) — без двойного счёта
    }
    last_system_tick_ = now;

    std::lock_guard<std::mutex> lock(mutex_);
    metrics_.observed_ticks++;

    const int state_count = static_cast<int>(env.system_states.size());
    const int age_count = static_cast<int>(delay_age.size());

    // Полный снимок мира этого тика (world.full_state): per-agent физика из РЕАЛЬНЫХ
    // system_states + остаток staged-плана + delay-age. Задачи (Task: маршрут /
    // crossed_idx / hard_committed / done) заполняются ниже в цикле — после детекции,
    // из СВЕЖЕГО last_idx_. Agent.delay_left сбрасывается в -1 — его лениво строит
    // первый тик World::predict (бракет-модель). resize реюзает capacity буферов
    // (включая вложенные staged/locations) — без per-tick heap-чурна сверх копий.
    if (capture_full) {
        build_world_agents_from_env(world_, env, env.staged_actions, delay_age);
        world_.tasks.clear();
    }

    // TaskDataCache читается под своим mutex; порядок mutex_ ⊃ task_data_cache_mutex()
    // — единственный в проекте (никто не берёт World::mutex_ под cache-mutex) → без
    // lock-order-цикла. Continuous-блок уже держит этот mutex per-tick под deep-copy
    // task_pool, наш O(N) READ дешевле; наблюдатель ничего не мутирует.
    std::lock_guard<std::mutex> cache_lock(task_data_cache_mutex());
    const TaskDataCache &cache = get_task_data_cache();
    const bool cache_ready = cache.valid;
    const int sched_count = static_cast<int>(cache.curr_task_schedule.size());

    for (int agent = 0; agent < agent_count; agent++) {
        if (cache_ready) {
            const int task_id = agent < sched_count
                    ? cache.curr_task_schedule[static_cast<size_t>(agent)]
                    : -1;
            if (task_id < 0) {
                bound_task_id_[static_cast<size_t>(agent)] = -1;
            } else {
                const auto task_it = cache.task_pool.find(task_id);
                if (task_it != cache.task_pool.end()) {
                    const ::Task &task = task_it->second;
                    const int waypoint_count = static_cast<int>(task.locations.size());
                    if (task_id != bound_task_id_[static_cast<size_t>(agent)]) {
                        int seed_idx = task.idx_next_loc;
                        if (seed_idx < 0) {
                            seed_idx = 0;
                        }
                        if (seed_idx > waypoint_count) {
                            seed_idx = waypoint_count;
                        }
                        bound_task_id_[static_cast<size_t>(agent)] = task_id;
                        last_idx_[static_cast<size_t>(agent)] = seed_idx;
                        hard_commit_emitted_[static_cast<size_t>(agent)] =
                                seed_idx >= 1 ? 1 : 0;
                        done_emitted_[static_cast<size_t>(agent)] =
                                seed_idx >= waypoint_count ? 1 : 0;
                    }
                    const int k = last_idx_[static_cast<size_t>(agent)];
                    if (k < waypoint_count && agent < state_count
                            && env.system_states[static_cast<size_t>(agent)].location
                                    == task.locations[static_cast<size_t>(k)]) {
                        const int seq = k + 1;
                        last_idx_[static_cast<size_t>(agent)] = seq;
                        if (k == 0 && hard_commit_emitted_[static_cast<size_t>(agent)] == 0) {
                            hard_commit_emitted_[static_cast<size_t>(agent)] = 1;
                            metrics_.hard_commit_total++;
                            push_event(now, agent, task_id, seq, kWorldEventHardCommit);
                        }
                        if (seq == waypoint_count && done_emitted_[static_cast<size_t>(agent)] == 0) {
                            done_emitted_[static_cast<size_t>(agent)] = 1;
                            metrics_.done_total++;
                            push_event(now, agent, task_id, seq, kWorldEventDone);
                        }
                    }
                }
            }
        }
        if (agent < state_count) {
            const ::State &st = env.system_states[static_cast<size_t>(agent)];
            if (st.delay.inDelay) {
                metrics_.agents_in_delay_ticks++;
                if (st.delay.maxDelay > metrics_.max_delay_bracket) {
                    metrics_.max_delay_bracket = st.delay.maxDelay;
                }
            }
            const int age = agent < age_count
                    ? delay_age[static_cast<size_t>(agent)]
                    : 0;
            if (age > metrics_.max_delay_age) {
                metrics_.max_delay_age = age;
            }
        }
    }

    // Задачи мира: ВЕСЬ пул из TaskDataCache (привязанные И свободные — шедулеру нужен
    // свободный пул), детерминированно отсортирован по task_id. Прогресс привязанных
    // задач поднимается до СВЕЖЕГО last_idx_ (детекция выше по реальным позициям);
    // связка агент↔задача — по авторитетному curr_task_schedule (Agent.task_index).
    if (capture_full && cache_ready) {
        world_.tasks.reserve(cache.task_pool.size());
        std::vector<int> sorted_task_ids;
        sorted_task_ids.reserve(cache.task_pool.size());
        for (const auto &pool_entry : cache.task_pool) {
            sorted_task_ids.push_back(pool_entry.first);
        }
        std::sort(sorted_task_ids.begin(), sorted_task_ids.end());
        for (const int pool_task_id : sorted_task_ids) {
            const ::Task &pool_task = cache.task_pool.at(pool_task_id);
            const int waypoint_count = static_cast<int>(pool_task.locations.size());
            Task world_task;
            world_task.task_id = pool_task_id;
            world_task.agent_id = -1;
            world_task.locations.assign(pool_task.locations.begin(),
                                        pool_task.locations.end());
            int seed_idx = pool_task.idx_next_loc;
            if (seed_idx < 0) {
                seed_idx = 0;
            }
            if (seed_idx > waypoint_count) {
                seed_idx = waypoint_count;
            }
            world_task.crossed_idx = seed_idx;
            world_task.hard_committed = seed_idx >= 1;
            world_task.done = seed_idx >= waypoint_count;
            world_.tasks.push_back(std::move(world_task));
        }
        for (int agent = 0; agent < agent_count; agent++) {
            const int task_id = agent < sched_count
                    ? cache.curr_task_schedule[static_cast<size_t>(agent)]
                    : -1;
            if (task_id < 0) {
                continue;
            }
            const auto task_it = std::lower_bound(
                    world_.tasks.begin(), world_.tasks.end(), task_id,
                    [](const Task &world_task, int id) {
                        return world_task.task_id < id;
                    });
            if (task_it == world_.tasks.end() || task_it->task_id != task_id) {
                continue;
            }
            task_it->agent_id = agent;
            if (bound_task_id_[static_cast<size_t>(agent)] == task_id) {
                const int fresh_crossed = std::min(
                        last_idx_[static_cast<size_t>(agent)],
                        static_cast<int>(task_it->locations.size()));
                if (fresh_crossed > task_it->crossed_idx) {
                    task_it->crossed_idx = fresh_crossed;
                    task_it->hard_committed = task_it->crossed_idx >= 1;
                    task_it->done = task_it->crossed_idx
                            >= static_cast<int>(task_it->locations.size());
                }
            }
            world_.agents[static_cast<size_t>(agent)].task_id = task_id;
            world_.agents[static_cast<size_t>(agent)].task_index =
                    static_cast<int>(task_it - world_.tasks.begin());
        }
    }

    // World изменился (свежие состояния агентов + новые/обновлённые задачи) →
    // валидируем снимок целиком: физика + связка агент↔задача (гейт world.validate).
    // Провал — capped WARN внутри validate() + счётчик в metrics.world.
    if (capture_full && straple::get_config().world.validate) {
        if (!world_.validate()) {
            metrics_.validate_failures++;
        }
    }
}

WorldObserveMetrics WorldTracker::snapshot() {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_;
}

WorldCommitView WorldTracker::commit_view() {
    std::lock_guard<std::mutex> lock(mutex_);
    WorldCommitView view;
    if (!initialized_) {
        return view;  // world.observe OFF / первый тик → пусто → вызывающий no-op
    }
    view.bound_task_id = bound_task_id_;
    view.crossed_idx = last_idx_;
    return view;
}

void WorldTracker::add_fresh_goal_idx_bumps(long long count) {
    std::lock_guard<std::mutex> lock(mutex_);
    metrics_.fresh_goal_idx_bumps += count;
}

World WorldTracker::current_world() {
    std::lock_guard<std::mutex> lock(mutex_);
    return world_;
}

WorldTracker &get_world_tracker() {
    static WorldTracker tracker;
    return tracker;
}

void world_observe_tick(const SharedEnvironment &env, const std::vector<int> &delay_age,
                        bool capture_full) {
    get_world_tracker().observe_tick(env, delay_age, capture_full);
}

WorldObserveMetrics active_world_metrics() {
    return get_world_tracker().snapshot();
}

WorldCommitView world_commit_view() {
    return get_world_tracker().commit_view();
}

World current_world() {
    return get_world_tracker().current_world();
}

void apply_world_fresh_idx(SharedEnvironment &env) {
    const WorldCommitView commit = world_commit_view();
    const int agent_count = env.num_of_agents;
    long long bumped = 0;
    for (int agent = 0; agent < agent_count
            && agent < static_cast<int>(env.curr_task_schedule.size())
            && agent < static_cast<int>(commit.bound_task_id.size())
            && agent < static_cast<int>(commit.crossed_idx.size()); agent++) {
        const int task_id = env.curr_task_schedule[static_cast<size_t>(agent)];
        if (task_id < 0) {
            continue;  // unassigned ИЛИ только что освобождён releases → skip
        }
        if (commit.bound_task_id[static_cast<size_t>(agent)] != task_id) {
            continue;  // World привязан к другой задаче (стейл/rebind) → не правим
        }
        const int crossed = commit.crossed_idx[static_cast<size_t>(agent)];
        if (crossed < 1) {
            continue;  // не hard-committed (первый waypoint не пройден)
        }
        const auto task_it = env.task_pool.find(task_id);
        if (task_it == env.task_pool.end()) {
            continue;  // задачи нет в снапшот-пуле
        }
        const int waypoint_count = static_cast<int>(task_it->second.locations.size());
        if (crossed >= waypoint_count) {
            continue;  // done → не пиним, оставляем releases / следующий gate
        }
        const int previous_idx = task_it->second.idx_next_loc;
        task_it->second.idx_next_loc = std::max(previous_idx, crossed);
        if (task_it->second.idx_next_loc > previous_idx) {
            bumped++;
        }
    }
    if (bumped > 0) {
        get_world_tracker().add_fresh_goal_idx_bumps(bumped);
    }
}

} // namespace straple::bridge::detail

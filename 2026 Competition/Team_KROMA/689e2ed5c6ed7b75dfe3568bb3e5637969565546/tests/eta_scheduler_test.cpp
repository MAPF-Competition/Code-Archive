#include <algorithm>
#include <initializer_list>
#include <iostream>
#include <string>
#include <vector>

#include "scheduler.h"
#include "Tasks.h"

namespace {

int failures = 0;

void check(bool condition, const std::string& message)
{
    if (!condition)
    {
        std::cerr << message << std::endl;
        failures++;
    }
}

int loc(int row, int col, int cols)
{
    return row * cols + col;
}

Task make_task(int task_id, std::initializer_list<int> locations, int idx_next_loc = 0)
{
    Task task;
    task.task_id = task_id;
    task.t_revealed = 0;
    task.agent_assigned = -1;
    task.locations.assign(locations.begin(), locations.end());
    task.idx_next_loc = idx_next_loc;
    return task;
}

SharedEnvironment make_env(int rows, int cols, const std::vector<State>& states)
{
    SharedEnvironment env;
    env.rows = rows;
    env.cols = cols;
    env.num_of_agents = static_cast<int>(states.size());
    env.map.assign(rows * cols, 0);
    env.curr_timestep = 0;
    env.system_timestep = 0;
    env.max_counter = 1;
    env.curr_states = states;
    env.start_states = states;
    env.curr_task_schedule.assign(env.num_of_agents, -1);
    env.goal_locations.resize(env.num_of_agents);
    return env;
}

int count_task(const std::vector<int>& schedule, int task_id)
{
    return static_cast<int>(std::count(schedule.begin(), schedule.end(), task_id));
}

void test_idle_agent_takes_visible_task_before_busy_future_reservation()
{
    const int cols = 16;
    SharedEnvironment env = make_env(
        1,
        cols,
        {
            State(loc(0, 0, cols), 0, 0, 1),
            State(loc(0, 12, cols), 0, 0, 1),
        });

    env.curr_task_schedule = {100, -1};
    env.task_pool[100] = make_task(100, {loc(0, 2, cols)});
    env.task_pool[1] = make_task(1, {loc(0, 3, cols)});
    env.new_tasks = {1};
    env.new_freeagents = {1};

    DefaultPlanner::schedule_initialize(1000, &env);

    std::vector<int> schedule = env.curr_task_schedule;
    DefaultPlanner::schedule_plan(1000, schedule, &env);

    check(schedule.size() == 2, "expected two-agent schedule");
    check(schedule[0] == 100, "busy agent must keep its current task exposed");
    check(schedule[1] == 1, "idle agent must get a visible task before busy-agent future reservation");
    check(count_task(schedule, 1) == 1, "visible task must still appear at most once");
}

void test_multiple_hidden_reservations_preserve_fifo_order()
{
    const int cols = 16;
    SharedEnvironment env = make_env(
        1,
        cols,
        {
            State(loc(0, 0, cols), 0, 0, 1),
        });

    env.curr_task_schedule = {100};
    env.task_pool[100] = make_task(100, {loc(0, 1, cols)});
    env.task_pool[1] = make_task(1, {loc(0, 2, cols)});
    env.task_pool[2] = make_task(2, {loc(0, 3, cols)});
    env.new_tasks = {1, 2};

    DefaultPlanner::schedule_initialize(1000, &env);

    std::vector<int> schedule = env.curr_task_schedule;
    DefaultPlanner::schedule_plan(1000, schedule, &env);

    check(schedule.size() == 1, "expected one-agent schedule");
    check(schedule[0] == 100, "current task must stay exposed");
    check(count_task(schedule, 1) == 0, "first future task must be hidden while busy");
    check(count_task(schedule, 2) == 0, "second future task must be hidden while busy");

    env.curr_task_schedule = {-1};
    env.curr_states[0].location = loc(0, 1, cols);
    env.task_pool.erase(100);
    env.new_tasks.clear();
    env.new_freeagents = {0};

    schedule = env.curr_task_schedule;
    DefaultPlanner::schedule_plan(1000, schedule, &env);
    check(schedule[0] == 1, "first hidden reservation must be exposed first");

    env.curr_task_schedule = {-1};
    env.curr_states[0].location = loc(0, 2, cols);
    env.task_pool.erase(1);
    env.new_freeagents = {0};

    schedule = env.curr_task_schedule;
    DefaultPlanner::schedule_plan(1000, schedule, &env);
    check(schedule[0] == 2, "second hidden reservation must remain after first finishes");
}

void test_single_visible_task_is_claimed_once_by_first_idle_agent()
{
    const int cols = 8;
    SharedEnvironment env = make_env(
        1,
        cols,
        {
            State(loc(0, 0, cols), 0, 0, 1),
            State(loc(0, 1, cols), 0, 0, 1),
            State(loc(0, 2, cols), 0, 0, 1),
        });

    env.task_pool[7] = make_task(7, {loc(0, 2, cols)});
    env.new_tasks = {7};
    env.new_freeagents = {0, 1, 2};

    DefaultPlanner::schedule_initialize(1000, &env);

    std::vector<int> schedule = env.curr_task_schedule;
    DefaultPlanner::schedule_plan(1000, schedule, &env);

    check(schedule.size() == 3, "expected three-agent schedule");
    check(count_task(schedule, 7) == 1, "task id must appear at most once in proposed_schedule");
    check(schedule[0] == 7, "first idle agent must claim the only visible task once");
}

void test_agent_id_tie_break_is_deterministic()
{
    const int cols = 8;
    SharedEnvironment env = make_env(
        1,
        cols,
        {
            State(loc(0, 0, cols), 0, 0, 1),
            State(loc(0, 2, cols), 0, 0, 1),
        });

    env.task_pool[1] = make_task(1, {loc(0, 1, cols)});
    env.new_tasks = {1};
    env.new_freeagents = {0, 1};

    DefaultPlanner::schedule_initialize(1000, &env);

    std::vector<int> schedule = env.curr_task_schedule;
    DefaultPlanner::schedule_plan(1000, schedule, &env);

    check(schedule.size() == 2, "expected two-agent schedule");
    check(schedule[0] == 1, "lower agent id must win exact ETA and queue-length tie");
    check(schedule[1] == -1, "higher agent id must lose exact tie");
}

void test_idx_next_loc_is_used_when_rebuilding_current_task_eta()
{
    const int cols = 10;
    SharedEnvironment env = make_env(
        1,
        cols,
        {
            State(loc(0, 4, cols), 0, 0, 1),
            State(loc(0, 3, cols), 0, 0, 1),
        });

    env.curr_task_schedule = {100, -1};
    env.task_pool[100] = make_task(100, {loc(0, 2, cols), loc(0, 5, cols)}, 1);
    env.task_pool[1] = make_task(1, {loc(0, 6, cols)});
    env.new_tasks = {1};
    env.new_freeagents = {1};

    DefaultPlanner::schedule_initialize(1000, &env);

    std::vector<int> schedule = env.curr_task_schedule;
    DefaultPlanner::schedule_plan(1000, schedule, &env);

    check(schedule.size() == 2, "expected two-agent schedule");
    check(schedule[0] == 100, "partially progressed agent must keep current task");
    check(schedule[1] == 1, "idle agent must get visible task even when busy ETA tail is shorter");
    check(count_task(schedule, 1) == 1, "task must be exposed to idle agent only once");
}

void test_invalid_hidden_reservation_is_removed_before_exposure()
{
    const int cols = 16;
    SharedEnvironment env = make_env(
        1,
        cols,
        {
            State(loc(0, 0, cols), 0, 0, 1),
        });

    env.curr_task_schedule = {100};
    env.task_pool[100] = make_task(100, {loc(0, 1, cols)});
    env.task_pool[1] = make_task(1, {loc(0, 2, cols)});
    env.new_tasks = {1};

    DefaultPlanner::schedule_initialize(1000, &env);

    std::vector<int> schedule = env.curr_task_schedule;
    DefaultPlanner::schedule_plan(1000, schedule, &env);
    check(schedule[0] == 100, "current task must stay exposed before cleanup scenario");

    env.curr_task_schedule = {-1};
    env.curr_states[0].location = loc(0, 1, cols);
    env.task_pool.erase(100);
    env.task_pool.erase(1);
    env.task_pool[2] = make_task(2, {loc(0, 3, cols)});
    env.new_tasks = {2};
    env.new_freeagents = {0};

    schedule = env.curr_task_schedule;
    DefaultPlanner::schedule_plan(1000, schedule, &env);

    check(schedule[0] == 2, "stale hidden reservation must be skipped before assigning valid task");
    check(count_task(schedule, 1) == 0, "finished hidden task must not reappear");
}

} // namespace

int main()
{
    test_idle_agent_takes_visible_task_before_busy_future_reservation();
    test_multiple_hidden_reservations_preserve_fifo_order();
    test_single_visible_task_is_claimed_once_by_first_idle_agent();
    test_agent_id_tie_break_is_deterministic();
    test_idx_next_loc_is_used_when_rebuilding_current_task_eta();
    test_invalid_hidden_reservation_is_removed_before_exposure();

    if (failures != 0)
    {
        return 1;
    }

    std::cout << "eta_scheduler_test passed" << std::endl;
    return 0;
}

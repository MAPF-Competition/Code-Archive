#include <cstdlib>
#include <initializer_list>
#include <iostream>
#include <list>
#include <stdexcept>
#include <string>
#include <vector>

#include "Logger.h"
#include "TaskManager.h"

namespace {

Task make_task(int task_id, std::initializer_list<int> locations, int revealed = 0)
{
    std::list<int> path(locations.begin(), locations.end());
    return Task(task_id, path, revealed);
}

Logger& shared_logger()
{
    static Logger logger("");
    return logger;
}

std::vector<State> make_states(int num_agents)
{
    return std::vector<State>(num_agents, State());
}

void expect_true(bool condition, const std::string& message)
{
    if (!condition)
    {
        throw std::runtime_error(message);
    }
}

void test_invalid_schedule_size_is_rejected()
{
    std::vector<std::list<int>> tasks = {
        std::list<int>({1}),
        std::list<int>({7}),
    };

    TaskManager manager(tasks, 2);
    manager.set_logger(&shared_logger());
    manager.curr_timestep = 0;
    manager.set_num_tasks_reveal(1);
    manager.reveal_tasks(0);

    std::vector<int> assignment = {0};
    const bool valid = manager.validate_task_assignment(assignment);

    expect_true(!valid, "schedule size mismatch should be rejected");
    expect_true(manager.get_number_errors() == 1, "schedule size mismatch should record one legality error");
}

void test_nonexistent_and_finished_tasks_are_cleared()
{
    std::vector<std::list<int>> tasks = {
        std::list<int>({1}),
    };

    TaskManager manager(tasks, 1);
    manager.set_logger(&shared_logger());
    manager.curr_timestep = 0;
    manager.set_num_tasks_reveal(1);
    manager.reveal_tasks(0);

    std::vector<int> nonexistent_assignment = {99};
    const bool nonexistent_valid = manager.validate_task_assignment(nonexistent_assignment);
    expect_true(nonexistent_valid, "nonexistent task should be sanitized rather than rejecting the whole schedule");
    expect_true(nonexistent_assignment[0] == -1, "nonexistent task should be cleared to -1");

    std::vector<int> legal_assignment = {0};
    manager.curr_timestep = 0;
    const bool set_ok = manager.set_task_assignment(legal_assignment, 0);
    expect_true(set_ok, "initial legal task assignment should succeed");

    auto states = make_states(1);
    states[0] = State(1, 0, 0, 5);
    manager.curr_timestep = 1;
    manager.check_finished_tasks(states, 1);

    std::vector<int> finished_assignment = {0};
    const bool finished_valid = manager.validate_task_assignment(finished_assignment);
    expect_true(finished_valid, "finished task should be sanitized rather than rejecting the whole schedule");
    expect_true(finished_assignment[0] == -1, "finished task should be cleared to -1");
    expect_true(manager.get_number_errors() >= 2, "nonexistent and finished task cases should both be recorded");
}

void test_duplicate_assignment_clears_later_claimant()
{
    std::vector<std::list<int>> tasks = {
        std::list<int>({1}),
        std::list<int>({7}),
    };

    TaskManager manager(tasks, 2);
    manager.set_logger(&shared_logger());
    manager.curr_timestep = 0;
    manager.set_num_tasks_reveal(1);
    manager.reveal_tasks(0);

    std::vector<int> duplicate_assignment = {0, 0};
    const bool valid = manager.validate_task_assignment(duplicate_assignment);

    expect_true(valid, "duplicate task assignment should be sanitized");
    expect_true(duplicate_assignment[0] == 0, "first claimant should keep the task");
    expect_true(duplicate_assignment[1] == -1, "later claimant should be cleared");
}

void test_opened_task_protections_hold()
{
    std::vector<std::list<int>> tasks = {
        std::list<int>({1, 2}),
        std::list<int>({7}),
    };

    TaskManager manager(tasks, 2);
    manager.set_logger(&shared_logger());
    manager.curr_timestep = 0;
    manager.set_num_tasks_reveal(1);
    manager.reveal_tasks(0);

    std::vector<int> initial_assignment = {-1, 0};
    const bool set_ok = manager.set_task_assignment(initial_assignment, 0);
    expect_true(set_ok, "initial assignment should open the task on agent 1");

    auto states = make_states(2);
    states[0] = State(8, 0, 2, 5);
    states[1] = State(1, 0, 0, 5);
    manager.curr_timestep = 1;
    manager.check_finished_tasks(states, 1);

    std::vector<int> incumbent_switch = {-1, 1};
    const bool incumbent_valid = manager.validate_task_assignment(incumbent_switch);
    expect_true(incumbent_valid, "opened incumbent reassignment should be sanitized");
    expect_true(incumbent_switch[1] == 0, "opened incumbent must keep the current task");

    std::vector<int> steal_opened_task = {0, 0};
    const bool steal_valid = manager.validate_task_assignment(steal_opened_task);
    expect_true(steal_valid, "steal attempt should be sanitized");
    expect_true(steal_opened_task[0] == -1, "other agent must not steal an opened task");
    expect_true(steal_opened_task[1] == 0, "opened incumbent must keep the opened task");
}

} // namespace

int main()
{
    try
    {
        test_invalid_schedule_size_is_rejected();
        test_nonexistent_and_finished_tasks_are_cleared();
        test_duplicate_assignment_clears_later_claimant();
        test_opened_task_protections_hold();
    }
    catch (const std::exception& error)
    {
        std::cerr << "task_manager_assignment_legality test failed: " << error.what() << std::endl;
        return EXIT_FAILURE;
    }

    std::cout << "task_manager_assignment_legality test passed" << std::endl;
    return EXIT_SUCCESS;
}

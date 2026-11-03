#pragma once

#include <vector>

#include "Plan.h"
#include "SharedEnv.h"
#include "runtime.h"

namespace sillm {

bool onlineEnabled();

bool onlinePlannerInitialize(SharedEnvironment* env, int preprocess_time_limit);
bool onlinePlan(SharedEnvironment* env, int time_limit, Plan& plan);

bool onlineSchedulerInitialize(SharedEnvironment* env, int preprocess_time_limit);
bool onlineSchedule(SharedEnvironment* env, int time_limit, std::vector<int>& proposed_schedule);

bool onlineExecutorInitialize(SharedEnvironment* env, int preprocess_time_limit);
bool onlineProcessNewPlan(SharedEnvironment* env, int sync_time_limit, Plan& plan, std::vector<std::vector<Action>>& staged_actions, std::vector<State>& predicted_states);
bool onlineNextCommand(SharedEnvironment* env, int exec_time_limit, std::vector<ExecutionCommand>& agent_command);

// Test-visible validation helper: true iff tid is a revealed, unopen, unclosed task that is not already used.
bool isValidNewTaskForSchedule(const SharedEnvironment& env, int tid, const std::vector<int>& schedule_prefix);

double guidanceTaskCostForTest(const SharedEnvironment& env, int agent, int task_id, GuidanceMode mode);

} // namespace sillm

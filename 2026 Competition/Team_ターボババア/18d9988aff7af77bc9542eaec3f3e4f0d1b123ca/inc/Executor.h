#pragma once
#include "ActionModel.h"
#include "SharedEnv.h"
#include "Plan.h"
#include <memory>

enum ProcessPlanType {APPEND_ONE, APPEND_ALL, APPEND_WINDOW};

// Opaque forward declaration for g-TRE internal context (pImpl).
// Defined in src/Executor.cpp. Keeps this header minimal and stable.
struct TREContext;

class Executor
{
public:

    SharedEnvironment* env;
    Executor(SharedEnvironment* env);
    Executor();
    virtual ~Executor();

    // Public API — signatures fixed by the competition.
    virtual void initialize(int preprocess_time_limit);
    virtual vector<State> process_new_plan(int sync_time_limit, Plan & plan, vector<vector<Action>> & staged_actions);
    virtual void next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command);

    // Legacy scaffolding retained for API-compat with 3.1.0 upstream.
    // Phase 1 TRE uses its own private storage inside tre_; these fields are
    // unused on the TRE execution path.
    vector<list<int>> tpg;
    vector<int> previous_locations;
    vector<State> predicted_states;

    ProcessPlanType process_plan_type = APPEND_WINDOW;
    int window_size;

private:
    std::unique_ptr<TREContext> tre_;

    // Phase 1 TRE helpers (internal).
    vector<State> tre_process_new_plan_impl(Plan& plan, vector<vector<Action>>& staged_actions);
    void tre_next_command_impl(std::vector<ExecutionCommand>& agent_command);
    bool tre_mcp(int agent_id, std::vector<ExecutionCommand>& cmd, int depth);
};

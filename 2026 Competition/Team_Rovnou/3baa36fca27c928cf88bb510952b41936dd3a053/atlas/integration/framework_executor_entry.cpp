// atlas::integration -- framework Executor entry for the atlas-only build.
//
// Companion to framework_planner_entry.cpp / framework_scheduler_entry.cpp: in
// the `lifelong-atlas` profile this TU DEFINES the framework Executor methods by
// delegating to the Atlas bridge free functions. No runtime arm gate, and no
// incumbent/other solver symbol is referenced.
//
// controller_initialize is idempotent, so calling it here as well as from the
// planner/scheduler initialize() entries is safe.
//
// process_new_plan returns the predicted next planning-start states; the bridge
// writes them into the out-parameter and this method forwards them by value to
// match the protected Executor.h signature.
//
// mcp() is a member the protected framework declares but never calls on the
// Atlas execution path (Atlas issues GO/STOP through next_command); it is defined
// here as an inert stub so the class has no undefined member.
//
// File name matches integration/framework_*_entry.cpp so the framework-free
// library build excludes it and the dependency scanner exempts its includes.
#include "Executor.h"

#include "integration/framework_bridge_entry.h"

void Executor::initialize(int preprocess_time_limit) {
    atlas::integration::controller_initialize(env, preprocess_time_limit);
}

std::vector<State> Executor::process_new_plan(
    int sync_time_limit, Plan& plan,
    std::vector<std::vector<Action>>& staged_actions) {
    std::vector<State> predicted;
    atlas::integration::controller_process_new_plan(env, sync_time_limit, plan,
                                                    staged_actions, predicted);
    return predicted;
}

void Executor::next_command(int exec_time_limit,
                            std::vector<ExecutionCommand>& agent_command) {
    atlas::integration::controller_next_command(env, exec_time_limit,
                                                agent_command);
}

bool Executor::mcp(int /*agent_id*/,
                   std::vector<ExecutionCommand>& /*agent_command*/) {
    return false;  // Atlas does not use the mcp path
}

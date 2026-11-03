#pragma once
// Switchable-TPG executor (GExec).
//
// Keeps the default MCP Temporal Dependency Graph (TPG) as the deadlock-free
// backbone, but relaxes its conservative ordering: when a robot is blocked at a
// contested cell whose planned predecessor is currently DELAYED (and therefore
// cannot move this tick), a ready successor is allowed to pass first, as long as
// the move is collision-free (target cell empty and not otherwise reserved this
// tick). The TPG is rebuilt every planning window from a fresh collision-free
// plan, so any bypass only affects the current short window and cannot create a
// permanent deadlock.
//
// Reference: Su, Veerapaneni & Li, "Bidirectional Temporal Plan Graph: Improving
// Flexibility of Execution for MAPF", AAAI 2024; and Ma, Kumar & Koenig, "MAPF
// with delay probabilities", AAAI 2017 (the MCP backbone).
//
// Gated by env LORR_EXEC: unset/"default" => behaves exactly like default MCP
// executor; "switch"/"btpg" => enable the bypass.
#include "Types.h"

namespace GExec {

void execute_initialize(int preprocess_time_limit, SharedEnvironment* env);
std::vector<State> execute_process_new_plan(int sync_time_limit, Plan& plan,
        std::vector<std::vector<Action>>& staged_actions, SharedEnvironment* env);
void execute_next_command(int exec_time_limit,
        std::vector<ExecutionCommand>& agent_command, SharedEnvironment* env);

// returns true if the switchable executor is enabled (env LORR_EXEC)
bool enabled();

}

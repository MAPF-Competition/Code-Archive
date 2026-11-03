#include "random/executor.hpp"
#include "default_executor.h"

namespace random_map {
void execute_initialize(int t,SharedEnvironment* env){DefaultPlanner::execute_initialize(t,env);}
std::vector<State> execute_process_new_plan(int t,Plan& p,std::vector<std::vector<Action>>& sa,SharedEnvironment* env){return DefaultPlanner::execute_process_new_plan(t,p,sa,env);}
void execute_next_command(int t,std::vector<ExecutionCommand>& c,SharedEnvironment* env){DefaultPlanner::execute_next_command(t,c,env);}
}

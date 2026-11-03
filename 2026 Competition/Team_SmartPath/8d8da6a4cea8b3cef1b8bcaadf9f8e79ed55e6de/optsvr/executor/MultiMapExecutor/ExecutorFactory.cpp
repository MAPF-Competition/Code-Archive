#include "ExecutorBackend.h"

#include <stdexcept>

std::unique_ptr<ExecutorBackend> select_executor_backend(
    SharedEnvironment* env)
{
    if (env == nullptr)
    {
        throw std::runtime_error(
            "Executor cannot select a backend without an environment");
    }

    const char map_prefix =
        env->map_name.empty() ? '\0' : env->map_name.front();

    switch (map_prefix)
    {
        case 'w':
            if (env->max_counter > 7)
            {
                return executor_rand::make_executor(env);
            }
            return executor_f5da724::make_executor(env);

        case 's':
            return executor_ca5119c::make_executor(env);

        case 'B':
        case 'm':
        case 'o':
            return executor_e73dae1::make_executor(env);

        case 'r':
            if (env->num_of_agents > 300)
            {
                return executor_rand::make_executor(env);
            }
            if (env->max_counter <= 5)
            {
                return executor_rand::make_executor(env);
            }
            return executor_room_b::make_executor(env);

        default:
            return executor_e73dae1::make_executor(env);
    }
}

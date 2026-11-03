#include "maze_corridor_control.h"

#include <algorithm>
#include <array>

namespace DefaultPlanner {
namespace {

struct MazeCorridorPhaseState
{
    std::vector<int> phase_dir;
    std::vector<int> phase_until;
    std::vector<int> last_switch_time;
    std::vector<std::array<int, 4>> starvation;
};

MazeCorridorPhaseState phase_state;
MazeCorridorControlSnapshot control_snapshot;

std::array<int, 4> zero_direction_counts()
{
    return std::array<int, 4>{0, 0, 0, 0};
}

int movement_direction(const SharedEnvironment* env, int from, int to)
{
    if (env == nullptr || from == to)
        return -1;
    const int diff = to - from;
    if (diff == 1)
        return 0;
    if (diff == env->cols)
        return 1;
    if (diff == -1)
        return 2;
    if (diff == -env->cols)
        return 3;
    return -1;
}

void ensure_phase_state_size(int corridor_count)
{
    if (static_cast<int>(phase_state.phase_dir.size()) == corridor_count)
        return;

    phase_state.phase_dir.assign(corridor_count, -1);
    phase_state.phase_until.assign(corridor_count, 0);
    phase_state.last_switch_time.assign(corridor_count, -1);
    phase_state.starvation.assign(corridor_count, zero_direction_counts());
}

int corridor_phase_window(const SharedEnvironment* env)
{
    return std::max(6, env->max_counter);
}

int corridor_starvation_limit(const SharedEnvironment* env)
{
    return std::max(18, corridor_phase_window(env) * 3);
}

int strongest_direction(const std::array<int, 4>& values, int preferred_direction)
{
    int best_direction = preferred_direction >= 0 ? preferred_direction : 0;
    int best_value = preferred_direction >= 0 ? values[preferred_direction] : values[0];
    for (int direction = 0; direction < 4; direction++)
    {
        if (values[direction] > best_value)
        {
            best_value = values[direction];
            best_direction = direction;
        }
    }
    return best_value > 0 ? best_direction : -1;
}

int total_direction_pressure(const std::array<int, 4>& values)
{
    return values[0] + values[1] + values[2] + values[3];
}

int corridor_shadow_price_from_state(const SharedEnvironment* env,
                                     int corridor,
                                     int phase,
                                     const std::array<int, 4>& entry_queue,
                                     const std::array<int, 4>& inside_flow,
                                     const std::array<int, 4>& weighted_pressure)
{
    const int inside_total = total_direction_pressure(inside_flow);
    const int queue_total = total_direction_pressure(entry_queue);
    int opposite_pressure = 0;
    int starvation_pressure = 0;

    for (int direction = 0; direction < 4; direction++)
    {
        if (phase >= 0 && direction != phase)
            opposite_pressure = std::max(opposite_pressure, weighted_pressure[direction]);
        starvation_pressure = std::max(
            starvation_pressure,
            phase_state.starvation[corridor][direction] / 3);
    }

    int price = queue_total * 10 + inside_total * 6 + opposite_pressure * 4;
    if (phase >= 0)
        price += opposite_pressure * 2;
    price += starvation_pressure;
    if (phase >= 0 && queue_total > 0 && inside_total == 0)
        price += corridor_phase_window(env);
    return price;
}

} // namespace

void reset_maze_corridor_control()
{
    phase_state = MazeCorridorPhaseState();
    control_snapshot = MazeCorridorControlSnapshot();
}

void update_maze_corridor_control(
    const SharedEnvironment* env,
    const MazeTrafficContext& traffic_context,
    const std::vector<int>& next_guide_location,
    const std::vector<char>& active_goal)
{
    if (env == nullptr || !traffic_context.initialized)
    {
        reset_maze_corridor_control();
        return;
    }

    const int corridor_count = static_cast<int>(traffic_context.corridor_size.size());
    ensure_phase_state_size(corridor_count);

    std::vector<std::array<int, 4>> entry_queue(
        corridor_count, zero_direction_counts());
    std::vector<std::array<int, 4>> inside_flow(
        corridor_count, zero_direction_counts());
    std::vector<int> phase_pressure(corridor_count, 0);
    std::vector<int> shadow_price(corridor_count, 0);
    std::vector<int> phase_dir(corridor_count, -1);

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        if (agent >= static_cast<int>(env->start_states.size()) ||
            agent >= static_cast<int>(next_guide_location.size()))
        {
            continue;
        }

        const int from = env->start_states[agent].location;
        const int to = next_guide_location[agent];
        const int direction = movement_direction(env, from, to);
        if (direction < 0)
            continue;

        int from_corridor = -1;
        if (from >= 0 &&
            from < static_cast<int>(traffic_context.corridor_id.size()) &&
            traffic_context.corridor_id[from] >= 0)
        {
            from_corridor = traffic_context.corridor_id[from];
        }

        int to_corridor = -1;
        if (to >= 0 &&
            to < static_cast<int>(traffic_context.corridor_id.size()) &&
            traffic_context.corridor_id[to] >= 0)
        {
            to_corridor = traffic_context.corridor_id[to];
        }

        if (from_corridor >= 0 && from_corridor < corridor_count)
        {
            inside_flow[from_corridor][direction]++;
            phase_pressure[from_corridor]++;
        }

        if (agent < static_cast<int>(active_goal.size()) &&
            active_goal[agent] &&
            to_corridor >= 0 && to_corridor < corridor_count &&
            from_corridor != to_corridor)
        {
            entry_queue[to_corridor][direction]++;
            phase_pressure[to_corridor]++;
        }
    }

    for (int corridor = 0; corridor < corridor_count; corridor++)
    {
        int current_phase = phase_state.phase_dir[corridor];
        const int phase_window = corridor_phase_window(env);
        const int starvation_limit = corridor_starvation_limit(env);
        const int now = env->curr_timestep;

        for (int direction = 0; direction < 4; direction++)
        {
            if (entry_queue[corridor][direction] > 0 &&
                current_phase >= 0 &&
                direction != current_phase)
            {
                phase_state.starvation[corridor][direction] =
                    std::min(starvation_limit * 2,
                             phase_state.starvation[corridor][direction] + 1);
            }
            else if (direction == current_phase ||
                     entry_queue[corridor][direction] == 0)
            {
                phase_state.starvation[corridor][direction] = 0;
            }
        }

        std::array<int, 4> weighted_pressure = zero_direction_counts();
        for (int direction = 0; direction < 4; direction++)
        {
            weighted_pressure[direction] =
                inside_flow[corridor][direction] * 3 +
                entry_queue[corridor][direction] * 2 +
                phase_state.starvation[corridor][direction] / 4;
        }

        const int inside_total = total_direction_pressure(inside_flow[corridor]);
        const int queue_total = total_direction_pressure(entry_queue[corridor]);
        const int dominant_inside =
            strongest_direction(inside_flow[corridor], current_phase);
        const int dominant_pressure =
            strongest_direction(weighted_pressure, current_phase);

        int next_phase = current_phase;
        if (inside_total == 0 && queue_total == 0)
        {
            next_phase = -1;
        }
        else if (current_phase >= 0 &&
                 inside_flow[corridor][current_phase] > 0)
        {
            next_phase = current_phase;
        }
        else if (inside_total > 0 && dominant_inside >= 0)
        {
            next_phase = dominant_inside;
        }
        else if (current_phase >= 0 &&
                 now < phase_state.phase_until[corridor] &&
                 entry_queue[corridor][current_phase] > 0)
        {
            next_phase = current_phase;
        }
        else if (dominant_pressure >= 0)
        {
            const int current_pressure =
                current_phase >= 0 ? weighted_pressure[current_phase] : 0;
            const bool current_has_pressure =
                current_phase >= 0 && current_pressure > 0;
            const bool opposite_starved =
                phase_state.starvation[corridor][dominant_pressure] >= starvation_limit;
            if (!current_has_pressure ||
                dominant_pressure == current_phase ||
                opposite_starved ||
                weighted_pressure[dominant_pressure] >= current_pressure + 3)
            {
                next_phase = dominant_pressure;
            }
        }

        if (next_phase != current_phase)
        {
            phase_state.last_switch_time[corridor] = now;
            phase_state.phase_until[corridor] =
                next_phase >= 0 ? now + phase_window : now;
            if (next_phase >= 0)
                phase_state.starvation[corridor][next_phase] = 0;
        }

        phase_state.phase_dir[corridor] = next_phase;
        phase_dir[corridor] = next_phase;
        shadow_price[corridor] = corridor_shadow_price_from_state(
            env, corridor, next_phase,
            entry_queue[corridor], inside_flow[corridor], weighted_pressure);
    }

    control_snapshot.active = true;
    control_snapshot.phase_dir = std::move(phase_dir);
    control_snapshot.phase_pressure = std::move(phase_pressure);
    control_snapshot.corridor_shadow_price = std::move(shadow_price);
}

const MazeCorridorControlSnapshot& maze_corridor_control_snapshot()
{
    return control_snapshot;
}

void apply_maze_corridor_control_snapshot(MazeTrafficContext& context)
{
    if (!context.initialized)
        return;

    const int corridor_count = static_cast<int>(context.corridor_size.size());
    context.corridor_phase_dir.assign(corridor_count, -1);
    context.corridor_shadow_price.assign(corridor_count, 0);

    if (!control_snapshot.active ||
        static_cast<int>(control_snapshot.phase_dir.size()) != corridor_count ||
        static_cast<int>(control_snapshot.corridor_shadow_price.size()) != corridor_count)
    {
        return;
    }

    context.corridor_phase_dir = control_snapshot.phase_dir;
    context.corridor_shadow_price = control_snapshot.corridor_shadow_price;
}

} // namespace DefaultPlanner

#include "Executor.h"
#include <cmath>
#include <iterator>

namespace
{
// Geometry aligned with ActionModel.cpp (same formulas; symbols there are file-local, so duplicated here).

struct BoxMotion
{
    float x0 = 0.0f;
    float y0 = 0.0f;
    float x1 = 0.0f;
    float y1 = 0.0f;
    float size = 0.0f;
};

struct Rect
{
    float min_x = 0.0f;
    float min_y = 0.0f;
    float max_x = 0.0f;
    float max_y = 0.0f;
};

Rect make_swept_rect(const BoxMotion& m)
{
    Rect r;
    r.min_x = std::min(m.x0, m.x1);
    r.min_y = std::min(m.y0, m.y1);
    r.max_x = std::max(m.x0, m.x1) + m.size;
    r.max_y = std::max(m.y0, m.y1) + m.size;
    return r;
}

bool rects_overlap(const Rect& a, const Rect& b)
{
    return (a.min_x < b.max_x && a.max_x > b.min_x && a.min_y < b.max_y && a.max_y > b.min_y);
}

bool intersect_open_linear_interval(float d0, float dv, float lower, float upper, float& out_t0, float& out_t1)
{
    const float eps = 1e-6f;
    if (dv > -eps && dv < eps)
    {
        if (d0 > lower + eps && d0 < upper - eps)
        {
            out_t0 = 0.0f;
            out_t1 = 1.0f;
            return true;
        }
        return false;
    }

    float t0 = (lower - d0) / dv;
    float t1 = (upper - d0) / dv;
    if (t0 > t1)
        std::swap(t0, t1);

    const float teps = eps / std::fabs(dv);
    t0 += teps;
    t1 -= teps;

    out_t0 = std::max(0.0f, t0);
    out_t1 = std::min(1.0f, t1);
    return out_t0 <= out_t1;
}

bool moving_boxes_collide(const BoxMotion& a, const BoxMotion& b)
{
    const Rect ra = make_swept_rect(a);
    const Rect rb = make_swept_rect(b);
    if (!rects_overlap(ra, rb))
        return false;
    return true;
    // const float d0x = a.x0 - b.x0;
    // const float d0y = a.y0 - b.y0;
    // const float dvx = (a.x1 - a.x0) - (b.x1 - b.x0);
    // const float dvy = (a.y1 - a.y0) - (b.y1 - b.y0);

    // float tx0 = 0.0f, tx1 = 1.0f;
    // float ty0 = 0.0f, ty1 = 1.0f;
    // if (!intersect_open_linear_interval(d0x, dvx, -a.size, b.size, tx0, tx1))
    //     return false;
    // if (!intersect_open_linear_interval(d0y, dvy, -a.size, b.size, ty0, ty1))
    //     return false;

    // return std::max(tx0, ty0) <= std::min(tx1, ty1);
}

State result_state_like(const State& prev, Action action, const int moves[4])
{
    int new_location = prev.location;
    int new_orientation = prev.orientation;
    State next = prev;
    next.timestep = prev.timestep + 1;
    if (action == Action::FW)
    {
        if (next.counter.tick())
        {
            new_location += moves[prev.orientation];
            next.moveType = State::None;
        }
        else
        {
            next.moveType = State::Transition;
        }
    }
    else if (action == Action::CR)
    {
        if (next.counter.tick())
        {
            new_orientation = (prev.orientation + 1) % 4;
            next.moveType = State::None;
        }
        else
        {
            next.moveType = State::Rotation;
        }
    }
    else if (action == Action::CCR)
    {
        if (next.counter.tick())
        {
            new_orientation = prev.orientation - 1;
            if (new_orientation == -1)
                new_orientation = 3;
            next.moveType = State::None;
        }
        else
        {
            next.moveType = State::Rotation;
        }
    }
    next.location = new_location;
    next.orientation = new_orientation;
    return next;
}

void real_xy(float& out_x, float& out_y, const State& s, int cols)
{
    const int row = s.location / cols;
    const int col = s.location % cols;
    out_x = static_cast<float>(col);
    out_y = static_cast<float>(row);
    if (s.moveType == State::Transition && s.counter.maxCount > 0 && s.counter.count > 0)
    {
        const float frac = static_cast<float>(s.counter.count) / static_cast<float>(s.counter.maxCount);
        switch (s.orientation)
        {
            case 0: out_x += frac; break;
            case 1: out_y += frac; break;
            case 2: out_x -= frac; break;
            case 3: out_y -= frac; break;
            default: break;
        }
    }
}

BoxMotion make_motion(const State& prev, Action action, const int moves[4], int cols, float agent_size)
{
    // State nxt = result_state_like(prev, action, moves);
    float ax, ay;
    real_xy(ax, ay, prev, cols);
    float bx = ax, by = ay;
    // if(action != Action::FW)
    // {
    //     return BoxMotion{ax, ay, bx, by, agent_size};
    // }
    const float step_size = 1 / static_cast<float>(prev.counter.maxCount);
    switch (prev.orientation) {
    case 0: bx += step_size; break;
    case 1: by += step_size; break;
    case 2: bx -= step_size; break;
    case 3: by -= step_size; break;
    default: break;
    }

    return BoxMotion{ax, ay, bx, by, agent_size};
}
} // namespace

bool Executor::geometric_second_may_fw(int self_id, int head_id, Action head_act) const
{
    if (env == nullptr || self_id < 0 || head_id < 0 ||
        self_id >= static_cast<int>(env->system_states.size()) ||
        head_id >= static_cast<int>(env->system_states.size()))
        return false;

    // if (head_act == Action::NA)
    head_act = Action::W;

    const int cols = env->cols;
    const int rows = env->rows;
    int moves[4] = {1, cols, -1, -cols};

    const State& self_prev = env->system_states[static_cast<size_t>(self_id)];
    const State& head_prev = env->system_states[static_cast<size_t>(head_id)];

    const BoxMotion self_m = make_motion(self_prev, Action::FW, moves, cols, agent_size);
    const BoxMotion head_m = make_motion(head_prev, head_act, moves, cols, agent_size);

    return !moving_boxes_collide(self_m, head_m);
}

void Executor::initialize(int preprocess_time_limit)
{
    tpg.resize(env->map.size());
    previous_locations.resize(env->num_of_agents, -1);
    fw_in_progress_dest_location.assign(env->num_of_agents, -1);
    if (process_plan_type == APPEND_WINDOW)
    {
        window_size = env->min_planner_communication_time / (env->action_time*env->max_counter); //calculate the window size based on the communication time limit and action execution time
        if (window_size < 1)
            window_size = 1;
    }
    else if (process_plan_type == APPEND_ONE)
    {
        window_size = 1;
    }
    else
    {
        window_size = INT_MAX;
    }
    // cout<<"executor initialized with window size: "<<window_size<<endl;
}

vector<State> Executor::process_new_plan(int sync_time_limit, Plan& plan_struct, vector<vector<Action>> & staged_actions)
{
    // Default implementation: always append, update the predicted states based on moves
    if (predicted_states.size() != env->num_of_agents)
    {
        predicted_states = env->system_states;
    }

    auto curr_states = predicted_states;

    if (env->system_timestep == 0)
    {
        //insert start locations to tpg
        for (int i = 0; i < env->num_of_agents; i++)
        {
            tpg[env->curr_states[i].location].push_back(i);
            previous_locations[i] = env->system_states[i].location;
        }
    }

    int moves[4] = {1, env->cols, -1, -env->cols};
    // Truncate plan horizon to half (floor): only first half of timesteps are staged / rolled into predicted_states.
    if (!plan_struct.actions.empty() && !plan_struct.actions[0].empty())
    {
        const size_t half_len = plan_struct.actions[0].size() / 2;
        for (auto& row : plan_struct.actions)
        {
            if (row.size() > half_len)
                row.resize(half_len);
        }
    }
    std::vector<std::vector<Action>> plan = plan_struct.actions;

    // //check how many actions we need to insert to ensure agents have enough actions to execute within the communication time limit.
    // int current_left_action_size = INT_MAX;
    // for (int i = 0; i < env->num_of_agents; i++)
    // {
    //     current_left_action_size = min(current_left_action_size, (int)staged_actions[i].size());
    // }
    // int num_insert_timesteps = window_size - current_left_action_size;

    // cout<<"current_left_action_size: "<<current_left_action_size<<endl;
    // cout<<"num_insert_timesteps: "<<num_insert_timesteps<<endl;

    //apppend actions to window size
    for (int timestep = 0; timestep < plan[0].size(); timestep++)
    {
        for (int i = 0; i < plan.size(); i++)
        {
            int new_location = curr_states[i].location;
            int new_orientation = curr_states[i].orientation;
            if (plan[i][timestep] == Action::FW)
            {
                new_location = new_location + moves[curr_states[i].orientation];
                tpg[new_location].push_back(i);
                // cout<<"insert "<<i<<" to tpg at "<<new_location<<endl;
            }
            else if (plan[i][timestep] == Action::CR)
            {
                new_orientation = (curr_states[i].orientation + 1) % 4;
            }
            else if (plan[i][timestep] == Action::CCR)
            {
                new_orientation = (curr_states[i].orientation - 1) % 4;
                if (new_orientation == -1)
                    new_orientation = 3;
            }
            // cout<<"agent "<<i<<" current prediceted state location from last iteration "<<predicted_states[i].location<<" orientation "<<predicted_states[i].orientation<<endl;
            // cout<<"agent "<<i<<" action "<<(plan[i][timestep] == Action::FW ? "FW" : (plan[i][timestep] == Action::CR ? "CR" : (plan[i][timestep] == Action::CCR ? "CCR" : (plan[i][timestep] == Action::NA ? "NA" : "W"))))<<" new prediceted state location "<<new_location<<" orientation "<<new_orientation<<endl;
            predicted_states[i].location = new_location;
            predicted_states[i].orientation = new_orientation;
            predicted_states[i].timestep+=1;
            curr_states[i] = predicted_states[i];
            // cout<<"agent "<<i<<" predicted state location "<<predicted_states[i].location<<" orientation "<<predicted_states[i].orientation<<" timestep "<<predicted_states[i].timestep<<endl;
            if (plan[i][timestep] != Action::NA && plan[i][timestep] != Action::W)
            {
                staged_actions[i].push_back(plan[i][timestep]);
            }
            //cout<<" t "<<timestep<<" agent "<<i<<" current location "<<curr_states[i].location<<" predict location "<<predicted_states[i].location<<endl;
        }
    }
    return predicted_states;
}

void Executor::next_command(int exec_time_limit, std::vector<ExecutionCommand> & agent_command)
{
    // cout<<"executor next_command with exec_time_limit: "<<exec_time_limit<<endl;
    // // //always go if there are staged actions
    // for (int i = 0; i < env->curr_states.size(); i++)
    // {
    //     if (!env->staged_actions[i].empty())
    //     {
    //         agent_command[i] = ExecutionCommand::GO;
    //     }
    //     else
    //     {
    //         agent_command[i] = ExecutionCommand::STOP;
    //     }
    // }
    // return;

    //update the tpg based on the current system states from last tick
    for (int i = 0; i < env->system_states.size(); i++)
    {
        int prev_location = previous_locations[i];
        int curr_location = env->system_states[i].location;
        // cout<<"tpg for agent "<<i<<" prev loc "<< prev_location<<" tpg first "<<tpg[prev_location].front()<<endl;
        assert(tpg[prev_location].front() == i);
        if (prev_location != curr_location && tpg[prev_location].front() == i)
        {
            //remove the agent from the previous location in tpg
            // cout<<"pop agent "<<i<<" from location "<< prev_location<<" current at "<<curr_location<<endl;
            tpg[prev_location].pop_front();
            previous_locations[i] = curr_location;
        }
    }
    vector<bool> decided(env->num_of_agents, false);
    //temp_tpg = tpg; //copy the tpg to temp_tpg for current timestep processing, we will update temp_tpg during mcp but keep tpg unchanged
    for (int i = 0; i < env->system_states.size(); i++)
    {
        // always try to go and clear orders because we don't know the current delay
        if (!decided[i])
            mcp(i, decided, agent_command);
    }
    
}

bool Executor::mcp(int agent_id, vector<bool> & curr_decision, std::vector<ExecutionCommand> & agent_command)
{
    // cout<<"mcp for "<<agent_id<<endl;
    if (env->staged_actions[agent_id].empty())
    {
        //no action, just stop and wait for the next plan, no tpg order clear
        agent_command[agent_id] = ExecutionCommand::STOP;
        curr_decision[agent_id] = true;
        return false;
    }
    else if (env->staged_actions[agent_id].front() != Action::FW) 
    {
        //try to go but still stay at current location because it's not move forward, no tpg order clear
        agent_command[agent_id] = ExecutionCommand::GO;
        curr_decision[agent_id] = true;
        return false;
    }
    else
    {
        int moves[4] = {1, env->cols, -1, -env->cols};
        int curr_location = env->system_states[agent_id].location;
        int curr_orientation = env->system_states[agent_id].orientation;
        int next_location = curr_location + moves[curr_orientation];

        if (tpg[next_location].empty() || tpg[next_location].front() == agent_id)
        {
            //try to go and can go, clear the tpg order
            agent_command[agent_id] = ExecutionCommand::GO;
            // if (!tpg[curr_location].empty())
            //     tpg[curr_location].pop_front();

            curr_decision[agent_id] = true;
            // cout<<"mcp true, agent "<<agent_id<<" decided to move to "<<next_location<<endl;
            return true;
        }
        else
        {
            const list<int>& q = tpg[next_location];
            if (q.size() >= 2)
            {
                auto it = q.begin();
                const int head_id = *it;
                const int second_id = *std::next(it);
                if (second_id == agent_id && env->system_states[head_id].location == next_location)
                {
                    Action head_act = Action::W;
                    if (!env->staged_actions[static_cast<size_t>(head_id)].empty())
                        head_act = env->staged_actions[static_cast<size_t>(head_id)].front();
                    if (geometric_second_may_fw(agent_id, head_id, head_act))
                    {
                        agent_command[agent_id] = ExecutionCommand::GO;
                        curr_decision[agent_id] = true;
                        return true;
                    }
                }
            }
            agent_command[agent_id] = ExecutionCommand::STOP;
            curr_decision[agent_id] = true;
            return false;
        }
    }
    
}

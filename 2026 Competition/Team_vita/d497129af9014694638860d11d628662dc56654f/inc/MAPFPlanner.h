#pragma once
#include <ctime>
#include <random>
#include <tuple>
#include "SharedEnv.h"
#include "ActionModel.h"
#include "Plan.h"
#include "TrajLNS.h"


class MAPFPlanner
{
private:

    std::string path_planning_method = "default_planner";
    // std::string path_planning_method = "room_c_tfo_down_priority";
    // std::string path_planning_method = "room_c_tfo_fixed_tidal_priority";
    // std::string path_planning_method = "room_c_tfo_periodic_vote_tidal_priority";
    // std::string path_planning_method = "pure_pibt";
    // std::string path_planning_method = "kei18_lacam0_config_search";
    // std::string path_planning_method = "orz_tidal_priority";
    // std::string path_planning_method = "build_orz_bottlenack_hignway";
    // std::string path_planning_method = "orz_region_idle_parking";
    // std::string path_planning_method = "room_region_idle_parking";
    // std::string path_planning_method = "build_row_column_highway";
    // std::string path_planning_method = "build_bottleneck_lane_highway";
    // std::string path_planning_method = "orz_tidal_highway";


    std::vector<int> decision;
    std::vector<int> prev_decision;
    std::vector<double> priorities;
    std::vector<State> prev_states;
    std::vector<State> next_states;
    std::vector<int> ids;
    std::vector<double> initial_priorities;
    std::vector<bool> occupied;
    std::vector<DefaultPlanner::DCR> decided;
    std::vector<bool> checked;
    std::vector<bool> require_guide_path;
    std::vector<int> dummy_goals;
    DefaultPlanner::TrajLNS trajLNS;
    std::mt19937 mt1;
    std::vector<std::vector<int>> grid;
    std::vector<std::vector<int>> extra_weights;
    std::vector<int> orz_planner_region_id;
    bool orz_planner_region_id_ready = false;
    std::vector<std::vector<int>> orz_region_idle_parking_cells;
    bool orz_region_idle_parking_ready = false;
    std::vector<int> room_planner_region_id;
    bool room_planner_region_id_ready = false;
    std::vector<std::vector<int>> room_region_idle_parking_cells;
    bool room_region_idle_parking_ready = false;
    std::vector<std::vector<double>> pibt_priority_debug_by_timestep;
    std::vector<int> room_c_direction_debug_by_timestep;
    std::vector<int> room_c_down_vote_debug_by_timestep;
    std::vector<int> room_c_up_vote_debug_by_timestep;
    std::vector<std::vector<int>> room_c_agent_vote_debug_by_timestep;
    std::vector<std::vector<int>> room_c_agent_vote_loc_debug_by_timestep;
    std::vector<int> room_a_direction_debug_by_timestep;
    std::vector<int> room_a_right_vote_debug_by_timestep;
    std::vector<int> room_a_left_vote_debug_by_timestep;
    std::vector<std::vector<int>> room_a_agent_vote_debug_by_timestep;
    std::vector<std::vector<int>> room_a_agent_vote_loc_debug_by_timestep;
    std::vector<std::vector<std::pair<int, std::vector<int>>>> guide_path_debug_timeline;
    std::vector<std::vector<int>> last_guide_path_debug;
    nlohmann::ordered_json pibt_decision_trace = nlohmann::ordered_json::array();
    int pibt_priority_debug_timestep_override = -1;
    int pibt_decision_trace_agent_id = 86;
    int room_c_priority_period = 80;
    mutable int room_c_priority_phase_start = -1;
    mutable int room_c_preferred_direction = 0;
    mutable int room_c_locked_down_vote_count = 0;
    mutable int room_c_locked_up_vote_count = 0;
    mutable std::vector<int> room_c_locked_agent_votes;
    mutable std::vector<int> room_c_locked_agent_vote_locs;
    mutable int room_a_priority_phase_start = -1;
    mutable int room_a_preferred_direction = 0;
    mutable int room_a_locked_right_vote_count = 0;
    mutable int room_a_locked_left_vote_count = 0;
    mutable std::vector<int> room_a_locked_agent_votes;
    mutable std::vector<int> room_a_locked_agent_vote_locs;

    struct TidalBottleneck
    {
        int min_row = 0;
        int max_row = 0;
        int min_col = 0;
        int max_col = 0;
        double mean_row = 0.0;
        double mean_col = 0.0;
        double dir_row = 0.0;
        double dir_col = 1.0;
        int active_sign = 1;
        int phase_start_timestep = 0;
        std::vector<int> cells;
    };

    std::vector<TidalBottleneck> tidal_bottlenecks;
    int tidal_highway_penalty = 40;
    int bottleneck_highway_penalty = 40;
    int orz_tidal_priority_period = 40;
    double orz_tidal_priority_delta = 20.0;
    int last_orz_tidal_priority_log_timestep = -1;
    int tidal_min_phase_steps = 30;
    int tidal_max_phase_steps = 90;

    static std::tuple<int, int, int> find_longest_zeros(const std::vector<int>& vec);
    bool is_warehouse_map() const;
    bool is_orz_map() const;
    bool is_room_map() const;
    bool is_single_lane_bridge_sandbox_map() const;
    bool uses_extra_weighted_highway() const;
    void initialize_extra_weights();
    void build_row_column_highway();
    void build_bottleneck_lane_highway();
    void build_orz_bottlenack_hignway();
    void build_orz_tidal_highway();
    void update_orz_tidal_highway();
    void apply_tidal_bottleneck_weight(const TidalBottleneck& bottleneck);
    int get_orz_tidal_priority_area(int loc) const;
    int get_orz_tidal_priority_chain_index(int area) const;
    void apply_orz_tidal_priority(std::vector<double>& pibt_priority);
    void build_orz_planner_region_id();
    void build_orz_region_idle_parking();
    int get_orz_planner_region_id(int loc) const;
    int get_orz_region_idle_parking_goal(int agent_id) const;
    void build_room_region_idle_parking();
    int get_room_planner_region_id(int loc) const;
    int get_room_region_idle_parking_goal(int agent_id) const;
    State rollout_next_state_for_my_plan(const State& state, Action action) const;
    void initialize_dummy_goals_if_needed_for_my_plan();
    void setup_multistep_episode_state_for_my_plan(TimePoint flow_end_time,
                                                   std::vector<double>& local_priority);
    void update_guide_paths_once_for_my_plan(TimePoint flow_end_time);
    void refresh_multistep_step_state_for_my_plan(std::vector<double>& local_priority);
    void run_multistep_pibt_once_for_my_plan(std::vector<double>& local_priority,
                                             std::vector<Action>& one_step_actions);
    bool single_lane_left_flow_active() const;
    bool single_lane_left_priority_forbids_move(int agent_id, int from_loc, int to_loc) const;
    bool room_door_left_flow_active() const;
    bool room_door_left_priority_forbids_move(int agent_id, int from_loc, int to_loc) const;
    bool room_door_down_flow_active() const;
    bool room_door_down_priority_forbids_move(int agent_id, int from_loc, int to_loc) const;
    int room_c_down_priority_direction(int agent_id) const;
    int room_c_down_priority_direction_for_locs(int curr_loc, int goal_loc) const;
    int room_c_preferred_direction_for_snapshot(const std::vector<State>& states,
                                                const std::vector<int>& task_schedule,
                                                const TaskPool& task_pool) const;
    int room_c_fixed_preferred_direction_at(int timestep) const;
    int room_c_periodic_preferred_direction() const;
    int room_a_right_priority_direction(int agent_id) const;
    int room_a_periodic_preferred_direction() const;
    bool room_a_right_flow_active() const;
    bool room_a_right_priority_forbids_move(int agent_id, int from_loc, int to_loc) const;
    bool room_c_down_flow_active() const;
    bool room_c_down_priority_forbids_move(int agent_id, int from_loc, int to_loc) const;
    bool causal_pibt_with_room_c_down_priority(int curr_id, int higher_id,
                                               std::vector<State>& prev_states,
                                               std::vector<State>& next_states,
                                               std::vector<int>& prev_decision,
                                               std::vector<int>& decision,
                                               std::vector<bool>& occupied,
                                               DefaultPlanner::TrajLNS& lns);
    bool causal_pibt_with_single_lane_left_priority(int curr_id, int higher_id,
                                                    std::vector<State>& prev_states,
                                                    std::vector<State>& next_states,
                                                    std::vector<int>& prev_decision,
                                                    std::vector<int>& decision,
                                                    std::vector<bool>& occupied,
                                                    DefaultPlanner::TrajLNS& lns);
    void run_single_lane_left_priority_pibt_once(std::vector<double>& local_priority,
                                                 std::vector<Action>& one_step_actions);
    void run_room_door_left_priority_pibt_once(std::vector<double>& local_priority,
                                               std::vector<Action>& one_step_actions);
    void run_room_door_down_priority_pibt_once(std::vector<double>& local_priority,
                                               std::vector<Action>& one_step_actions);
    void run_room_c_periodic_vote_tidal_priority_pibt_once(std::vector<double>& local_priority,
                                                std::vector<Action>& one_step_actions);
    void append_actions_and_rollout_states_for_my_plan(std::vector<std::vector<Action>>& actions,
                                                       const std::vector<Action>& one_step_actions);
    void record_pibt_priority_debug(const std::vector<double>& pibt_priority);
    void record_room_c_direction_debug(int preferred_direction);

public:
    SharedEnvironment* env;

	MAPFPlanner(SharedEnvironment* env): env(env){};
    MAPFPlanner(){env = new SharedEnvironment();};
	virtual ~MAPFPlanner(){delete env;};


    virtual void initialize(int preprocess_time_limit);

    // return next states for all agents
    virtual void plan(int time_limit, Plan & plan);
    nlohmann::ordered_json pibt_priority_debug_to_json() const;
    nlohmann::ordered_json pibt_priority_debug_to_json(int ticks_to_write) const;
    nlohmann::ordered_json debug_overlays_to_json() const;
    nlohmann::ordered_json debug_directions_to_json(int ticks_to_write) const;
    nlohmann::ordered_json guide_path_debug_to_json(int ticks_to_write) const;
    nlohmann::ordered_json pibt_decision_trace_to_json(int ticks_to_write) const;
    void record_effective_priority_debug(int timestep,
                                         const std::vector<State>& states,
                                         const std::vector<int>& task_schedule,
                                         const TaskPool& task_pool);
    void set_path_planning_method(const std::string& method) { path_planning_method = method; }
    const std::string& get_path_planning_method() const { return path_planning_method; }
    void my_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps);
    void pure_pibt_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps);
    void single_lane_left_priority_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps);
    void room_door_left_priority_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps);
    void room_door_down_priority_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps);
    void room_c_tfo_periodic_vote_tidal_priority_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps);
    void room_c_pure_pibt_down_priority_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps);
    void kei18_lacam0_config_search_plan(int time_limit, std::vector<std::vector<Action>>& actions, int num_steps);

};

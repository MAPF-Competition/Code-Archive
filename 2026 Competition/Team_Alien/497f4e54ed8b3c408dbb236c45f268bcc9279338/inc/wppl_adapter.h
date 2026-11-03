// C-linkage shim to call WPPL LaCAM2 from our framework code without exposing
// wppl:: namespace types (which would collide with our framework files).
#pragma once
#ifdef __cplusplus
extern "C" {
#endif

int  wppl_adapter_init(int rows, int cols, int num_agents,
                       const int* map_data, const char* map_name);

int  wppl_adapter_plan(int curr_timestep, int system_timestep,
                       const int* curr_locations, const int* curr_orientations,
                       const int* sys_locations,  const int* sys_orientations,
                       const int* goal_locs,
                       int* out_path_lengths, int* out_path_locs,
                       int max_steps_per_agent);

void wppl_adapter_set_skip_replan(int skip);

#ifdef __cplusplus
}
#endif

#include <cuda_runtime.h>
#include <cooperative_groups.h>

#include <limits.h>

namespace cg = cooperative_groups;

__global__ void combined_track_noop_kernel(int* scratch, int horizon, int map_cells)
{
    int tid = blockIdx.x * blockDim.x + threadIdx.x;
    if (tid == 0)
    {
        scratch[0] = horizon + map_cells;
    }
}

namespace CombinedTrackCuda {

__device__ int combined_track_manhattan(int lhs, int rhs, int cols)
{
    int lhs_row = lhs / cols;
    int lhs_col = lhs % cols;
    int rhs_row = rhs / cols;
    int rhs_col = rhs % cols;
    int row_diff = lhs_row - rhs_row;
    int col_diff = lhs_col - rhs_col;
    if (row_diff < 0)
        row_diff = -row_diff;
    if (col_diff < 0)
        col_diff = -col_diff;
    return row_diff + col_diff;
}

__global__ void combined_track_scheduler_kernel(
    const int* agent_to_target_costs,
    int num_agents,
    int num_targets,
    const int* task_target_index,
    const int* task_suffix_costs,
    int num_tasks,
    int* lower_bounds)
{
    int pair_id = blockIdx.x * blockDim.x + threadIdx.x;
    int total_pairs = num_agents * num_tasks;
    if (pair_id >= total_pairs)
        return;

    int agent_index = pair_id / num_tasks;
    int task_index = pair_id % num_tasks;
    int target_index = task_target_index[task_index];
    if (target_index < 0 || target_index >= num_targets)
    {
        lower_bounds[pair_id] = INT_MAX / 4;
        return;
    }

    int first_leg = agent_to_target_costs[agent_index * num_targets + target_index];
    lower_bounds[pair_id] = first_leg + task_suffix_costs[task_index];
}

__global__ void combined_track_planner_goal_kernel(
    const int* agent_locations,
    const int* goal_locations,
    int num_agents,
    int cols,
    int* lower_bounds)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= num_agents)
        return;

    lower_bounds[idx] = combined_track_manhattan(agent_locations[idx], goal_locations[idx], cols);
}

__global__ void combined_track_batched_bfs_frontier_init_kernel(
    const int* map_cells,
    const int* goal_locations,
    int num_goals,
    int num_cells,
    int* dist,
    int* frontier_current)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    int total = num_goals * num_cells;
    if (idx >= total)
        return;

    int goal_index = idx / num_cells;
    int cell = idx % num_cells;
    int value = INT_MAX / 4;
    if (map_cells[cell] == 0 && cell == goal_locations[goal_index])
    {
        value = 0;
    }

    dist[idx] = value;
    if (cell == goal_locations[goal_index] && map_cells[cell] == 0)
    {
        frontier_current[goal_index] = idx;
    }
}

__global__ void combined_track_batched_bfs_expand_kernel(
    const int* map_cells,
    int rows,
    int cols,
    const int* frontier_current,
    int frontier_size,
    int num_cells,
    int* dist,
    int* frontier_next,
    int* next_frontier_size)
{
    int frontier_index = blockIdx.x * blockDim.x + threadIdx.x;
    if (frontier_index >= frontier_size)
        return;

    const int state = frontier_current[frontier_index];
    const int goal_index = state / num_cells;
    const int cell = state % num_cells;
    const int base = goal_index * num_cells;
    const int distance = dist[state];
    const int row = cell / cols;
    const int col = cell % cols;
    const int deltas[4] = {-cols, cols, -1, 1};

    for (int direction = 0; direction < 4; ++direction)
    {
        const int delta = deltas[direction];
        const int neighbor = cell + delta;

        if (direction == 0 && row == 0)
            continue;
        if (direction == 1 && row + 1 >= rows)
            continue;
        if (direction == 2 && col == 0)
            continue;
        if (direction == 3 && col + 1 >= cols)
            continue;
        if (map_cells[neighbor] != 0)
            continue;

        const int neighbor_state = base + neighbor;
        if (atomicCAS(&dist[neighbor_state], INT_MAX / 4, distance + 1) == INT_MAX / 4)
        {
            const int write_index = atomicAdd(next_frontier_size, 1);
            frontier_next[write_index] = neighbor_state;
        }
    }
}

__global__ void combined_track_extract_planner_paths_kernel(
    const int* map_cells,
    int rows,
    int cols,
    const int* agent_locations,
    const int* agent_goal_indices,
    int num_agents,
    int num_cells,
    const int* dist_final,
    int* agent_distances,
    int* agent_next_locations)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= num_agents)
        return;

    int location = agent_locations[idx];
    int goal_index = agent_goal_indices[idx];
    int base = goal_index * num_cells;
    int current = dist_final[base + location];
    agent_distances[idx] = current;

    if (current <= 0 || current >= INT_MAX / 8)
    {
        agent_next_locations[idx] = location;
        return;
    }

    int best_next = location;
    int best_distance = current;
    const int row = location / cols;
    const int col = location % cols;
    const int deltas[4] = {-cols, cols, -1, 1};

    for (int direction = 0; direction < 4; ++direction)
    {
        const int delta = deltas[direction];
        const int neighbor = location + delta;

        if (direction == 0 && row == 0)
            continue;
        if (direction == 1 && row + 1 >= rows)
            continue;
        if (direction == 2 && col == 0)
            continue;
        if (direction == 3 && col + 1 >= cols)
            continue;
        if (map_cells[neighbor] != 0)
            continue;

        const int neighbor_distance = dist_final[base + neighbor];
        if (neighbor_distance < best_distance ||
            (neighbor_distance == best_distance && neighbor < best_next))
        {
            best_distance = neighbor_distance;
            best_next = neighbor;
        }
    }

    agent_next_locations[idx] = best_next;
}

__global__ void combined_track_guided_scheduler_init_kernel(
    const int* map_cells,
    const int* target_locations,
    int num_targets,
    int num_cells,
    int* dist)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    int total = num_targets * num_cells;
    if (idx >= total)
        return;

    int target_index = idx / num_cells;
    int cell = idx % num_cells;
    int value = INT_MAX / 4;
    if (map_cells[cell] == 0 && cell == target_locations[target_index])
    {
        value = 0;
    }
    dist[idx] = value;
}

__global__ void combined_track_guided_scheduler_relax_kernel(
    const int* map_cells,
    const int* directional_penalties,
    int rows,
    int cols,
    int num_targets,
    int num_cells,
    const int* dist_prev,
    int* dist_next,
    int* changed_flag)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    int total = num_targets * num_cells;
    if (idx >= total)
        return;

    int target_index = idx / num_cells;
    int cell = idx % num_cells;
    if (map_cells[cell] != 0)
    {
        dist_next[idx] = INT_MAX / 4;
        return;
    }

    int base = target_index * num_cells;
    int best = dist_prev[idx];
    int row = cell / cols;
    int col = cell % cols;
    const int deltas[4] = {-cols, cols, -1, 1};
    for (int direction = 0; direction < 4; ++direction)
    {
        int next = cell + deltas[direction];
        if (direction == 0 && row == 0)
            continue;
        if (direction == 1 && row + 1 >= rows)
            continue;
        if (direction == 2 && col == 0)
            continue;
        if (direction == 3 && col + 1 >= cols)
            continue;
        if (map_cells[next] != 0)
            continue;

        int neighbor_distance = dist_prev[base + next];
        if (neighbor_distance >= INT_MAX / 8)
            continue;

        int edge_cost = 1 + directional_penalties[cell * 4 + direction];
        int candidate = neighbor_distance + edge_cost;
        if (candidate < best)
        {
            best = candidate;
        }
    }

    dist_next[idx] = best;
    if (best != dist_prev[idx])
    {
        atomicExch(changed_flag, 1);
    }
}

__global__ void combined_track_guided_scheduler_relax_fused_kernel(
    const int* map_cells,
    const int* directional_penalties,
    int rows,
    int cols,
    int num_targets,
    int num_cells,
    int* dist_a,
    int* dist_b,
    int* state,
    int max_iters)
{
    cg::grid_group grid = cg::this_grid();
    const int tid = blockIdx.x * blockDim.x + threadIdx.x;
    const int stride = blockDim.x * gridDim.x;
    const int total = num_targets * num_cells;

    for (int iter = 0; iter < max_iters; ++iter)
    {
        if (tid == 0)
        {
            state[0] = 0;
        }
        grid.sync();

        const int* dist_prev = (iter % 2 == 0) ? dist_a : dist_b;
        int* dist_next = (iter % 2 == 0) ? dist_b : dist_a;

        for (int idx = tid; idx < total; idx += stride)
        {
            int target_index = idx / num_cells;
            int cell = idx % num_cells;
            if (map_cells[cell] != 0)
            {
                dist_next[idx] = INT_MAX / 4;
                continue;
            }

            int base = target_index * num_cells;
            int best = dist_prev[idx];
            int row = cell / cols;
            int col = cell % cols;
            const int deltas[4] = {-cols, cols, -1, 1};
            for (int direction = 0; direction < 4; ++direction)
            {
                int next = cell + deltas[direction];
                if (direction == 0 && row == 0)
                    continue;
                if (direction == 1 && row + 1 >= rows)
                    continue;
                if (direction == 2 && col == 0)
                    continue;
                if (direction == 3 && col + 1 >= cols)
                    continue;
                if (map_cells[next] != 0)
                    continue;

                int neighbor_distance = dist_prev[base + next];
                if (neighbor_distance >= INT_MAX / 8)
                    continue;

                int edge_cost = 1 + directional_penalties[cell * 4 + direction];
                int candidate = neighbor_distance + edge_cost;
                if (candidate < best)
                {
                    best = candidate;
                }
            }

            dist_next[idx] = best;
            if (best != dist_prev[idx])
            {
                atomicExch(&state[0], 1);
            }
        }

        grid.sync();
    }

    if (tid == 0)
    {
        state[1] = max_iters;
    }
}

__global__ void combined_track_guided_scheduler_extract_kernel(
    const int* agent_locations,
    int num_agents,
    int num_targets,
    int num_cells,
    const int* dist_final,
    int* agent_to_target_costs)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    int total = num_agents * num_targets;
    if (idx >= total)
        return;

    int agent_index = idx / num_targets;
    int target_index = idx % num_targets;
    int location = agent_locations[agent_index];
    agent_to_target_costs[idx] = dist_final[target_index * num_cells + location];
}

__global__ void combined_track_guided_planner_extract_kernel(
    const int* map_cells,
    const int* directional_penalties,
    int rows,
    int cols,
    const int* agent_locations,
    const int* agent_goal_indices,
    int num_agents,
    int num_cells,
    const int* dist_final,
    int* agent_distances,
    int* agent_next_locations)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= num_agents)
        return;

    int location = agent_locations[idx];
    int goal_index = agent_goal_indices[idx];
    int base = goal_index * num_cells;
    int current = dist_final[base + location];
    agent_distances[idx] = current;

    if (current <= 0 || current >= INT_MAX / 8)
    {
        agent_next_locations[idx] = location;
        return;
    }

    int best_next = location;
    int best_total = current;
    int row = location / cols;
    int col = location % cols;
    const int deltas[4] = {-cols, cols, -1, 1};

    for (int direction = 0; direction < 4; ++direction)
    {
        int neighbor = location + deltas[direction];
        if (direction == 0 && row == 0)
            continue;
        if (direction == 1 && row + 1 >= rows)
            continue;
        if (direction == 2 && col == 0)
            continue;
        if (direction == 3 && col + 1 >= cols)
            continue;
        if (map_cells[neighbor] != 0)
            continue;

        int neighbor_distance = dist_final[base + neighbor];
        if (neighbor_distance >= INT_MAX / 8)
            continue;

        int step_cost = 1 + directional_penalties[location * 4 + direction];
        int total_cost = step_cost + neighbor_distance;
        if (total_cost < best_total || (total_cost == best_total && neighbor < best_next))
        {
            best_total = total_cost;
            best_next = neighbor;
        }
    }

    agent_next_locations[idx] = best_next;
}

void launch_combined_track_noop_kernel(int* scratch, int agents, int horizon, int map_cells)
{
    int blocks = agents > 0 ? 1 : 1;
    combined_track_noop_kernel<<<blocks, 32>>>(scratch, horizon, map_cells);
}

void launch_combined_track_scheduler_kernel(
    const int* agent_to_target_costs,
    int num_agents,
    int num_targets,
    const int* task_target_index,
    const int* task_suffix_costs,
    int num_tasks,
    int* lower_bounds)
{
    int total_pairs = num_agents * num_tasks;
    int threads = 256;
    int blocks = (total_pairs + threads - 1) / threads;
    combined_track_scheduler_kernel<<<blocks, threads>>>(
        agent_to_target_costs,
        num_agents,
        num_targets,
        task_target_index,
        task_suffix_costs,
        num_tasks,
        lower_bounds);
}

void launch_combined_track_planner_goal_kernel(
    const int* agent_locations,
    const int* goal_locations,
    int num_agents,
    int cols,
    int* lower_bounds)
{
    int threads = 256;
    int blocks = (num_agents + threads - 1) / threads;
    combined_track_planner_goal_kernel<<<blocks, threads>>>(
        agent_locations,
        goal_locations,
        num_agents,
        cols,
        lower_bounds);
}

void launch_combined_track_batched_bfs_frontier_init_kernel(
    const int* map_cells,
    const int* goal_locations,
    int num_goals,
    int num_cells,
    int* dist,
    int* frontier_current)
{
    int total = num_goals * num_cells;
    int threads = 256;
    int blocks = (total + threads - 1) / threads;
    combined_track_batched_bfs_frontier_init_kernel<<<blocks, threads>>>(
        map_cells, goal_locations, num_goals, num_cells, dist, frontier_current);
}

void launch_combined_track_batched_bfs_expand_kernel(
    const int* map_cells,
    int rows,
    int cols,
    const int* frontier_current,
    int frontier_size,
    int num_cells,
    int* dist,
    int* frontier_next,
    int* next_frontier_size)
{
    int threads = 256;
    int blocks = (frontier_size + threads - 1) / threads;
    combined_track_batched_bfs_expand_kernel<<<blocks, threads>>>(
        map_cells,
        rows,
        cols,
        frontier_current,
        frontier_size,
        num_cells,
        dist,
        frontier_next,
        next_frontier_size);
}

void launch_combined_track_extract_planner_paths_kernel(
    const int* map_cells,
    int rows,
    int cols,
    const int* agent_locations,
    const int* agent_goal_indices,
    int num_agents,
    int num_cells,
    const int* dist_final,
    int* agent_distances,
    int* agent_next_locations)
{
    int threads = 256;
    int blocks = (num_agents + threads - 1) / threads;
    combined_track_extract_planner_paths_kernel<<<blocks, threads>>>(
        map_cells,
        rows,
        cols,
        agent_locations,
        agent_goal_indices,
        num_agents,
        num_cells,
        dist_final,
        agent_distances,
        agent_next_locations);
}

void launch_combined_track_guided_scheduler_init_kernel(
    const int* map_cells,
    const int* target_locations,
    int num_targets,
    int num_cells,
    int* dist)
{
    int total = num_targets * num_cells;
    int threads = 256;
    int blocks = (total + threads - 1) / threads;
    combined_track_guided_scheduler_init_kernel<<<blocks, threads>>>(
        map_cells, target_locations, num_targets, num_cells, dist);
}

void launch_combined_track_guided_scheduler_relax_kernel(
    const int* map_cells,
    const int* directional_penalties,
    int rows,
    int cols,
    int num_targets,
    int num_cells,
    const int* dist_prev,
    int* dist_next,
    int* changed_flag)
{
    int total = num_targets * num_cells;
    int threads = 256;
    int blocks = (total + threads - 1) / threads;
    combined_track_guided_scheduler_relax_kernel<<<blocks, threads>>>(
        map_cells,
        directional_penalties,
        rows,
        cols,
        num_targets,
        num_cells,
        dist_prev,
        dist_next,
        changed_flag);
}

bool launch_combined_track_guided_scheduler_relax_fused_kernel(
    const int* map_cells,
    const int* directional_penalties,
    int rows,
    int cols,
    int num_targets,
    int num_cells,
    int* dist_a,
    int* dist_b,
    int* state,
    int max_iters)
{
    int device = 0;
    cudaError_t device_status = cudaGetDevice(&device);
    if (device_status != cudaSuccess)
        return false;

    int coop_supported = 0;
    if (cudaDeviceGetAttribute(&coop_supported, cudaDevAttrCooperativeLaunch, device) != cudaSuccess ||
        coop_supported == 0)
    {
        return false;
    }

    const int total = num_targets * num_cells;
    const int threads = 256;
    const int blocks_needed = (total + threads - 1) / threads;

    int sm_count = 0;
    int max_blocks_per_sm = 0;
    if (cudaDeviceGetAttribute(&sm_count, cudaDevAttrMultiProcessorCount, device) != cudaSuccess ||
        cudaOccupancyMaxActiveBlocksPerMultiprocessor(
            &max_blocks_per_sm,
            combined_track_guided_scheduler_relax_fused_kernel,
            threads,
            0) != cudaSuccess)
    {
        return false;
    }

    const int max_coop_blocks = sm_count * max_blocks_per_sm;
    if (max_coop_blocks <= 0 || blocks_needed > max_coop_blocks)
        return false;
    const int blocks = blocks_needed;

    void* args[] = {
        &map_cells,
        &directional_penalties,
        &rows,
        &cols,
        &num_targets,
        &num_cells,
        &dist_a,
        &dist_b,
        &state,
        &max_iters,
    };
    return cudaLaunchCooperativeKernel(
               reinterpret_cast<void*>(combined_track_guided_scheduler_relax_fused_kernel),
               blocks,
               threads,
               args) == cudaSuccess;
}

int combined_track_guided_scheduler_relax_fused_max_targets(int num_cells)
{
    if (num_cells <= 0)
        return 0;

    int device = 0;
    cudaError_t device_status = cudaGetDevice(&device);
    if (device_status != cudaSuccess)
        return 0;

    int coop_supported = 0;
    if (cudaDeviceGetAttribute(&coop_supported, cudaDevAttrCooperativeLaunch, device) != cudaSuccess ||
        coop_supported == 0)
    {
        return 0;
    }

    const int threads = 256;
    int sm_count = 0;
    int max_blocks_per_sm = 0;
    if (cudaDeviceGetAttribute(&sm_count, cudaDevAttrMultiProcessorCount, device) != cudaSuccess ||
        cudaOccupancyMaxActiveBlocksPerMultiprocessor(
            &max_blocks_per_sm,
            combined_track_guided_scheduler_relax_fused_kernel,
            threads,
            0) != cudaSuccess)
    {
        return 0;
    }

    const int max_coop_blocks = sm_count * max_blocks_per_sm;
    if (max_coop_blocks <= 0)
        return 0;

    const int max_states = max_coop_blocks * threads;
    if (max_states < num_cells)
        return 0;

    return max_states / num_cells;
}

void launch_combined_track_guided_scheduler_extract_kernel(
    const int* agent_locations,
    int num_agents,
    int num_targets,
    int num_cells,
    const int* dist_final,
    int* agent_to_target_costs)
{
    int total = num_agents * num_targets;
    int threads = 256;
    int blocks = (total + threads - 1) / threads;
    combined_track_guided_scheduler_extract_kernel<<<blocks, threads>>>(
        agent_locations,
        num_agents,
        num_targets,
        num_cells,
        dist_final,
        agent_to_target_costs);
}

void launch_combined_track_guided_planner_extract_kernel(
    const int* map_cells,
    const int* directional_penalties,
    int rows,
    int cols,
    const int* agent_locations,
    const int* agent_goal_indices,
    int num_agents,
    int num_cells,
    const int* dist_final,
    int* agent_distances,
    int* agent_next_locations)
{
    int threads = 256;
    int blocks = (num_agents + threads - 1) / threads;
    combined_track_guided_planner_extract_kernel<<<blocks, threads>>>(
        map_cells,
        directional_penalties,
        rows,
        cols,
        agent_locations,
        agent_goal_indices,
        num_agents,
        num_cells,
        dist_final,
        agent_distances,
        agent_next_locations);
}

__global__ void combined_track_final_leg_repair_score_kernel(
    const int* map_cells,
    int rows,
    int cols,
    const int* current_locations,
    const int* target_locations,
    int num_candidates,
    const int* proposal_next_locations,
    const int* proposal_candidate_indices,
    int num_proposals,
    int local_window_radius,
    int* scores,
    int* distance_deltas)
{
    int idx = blockIdx.x * blockDim.x + threadIdx.x;
    if (idx >= num_proposals)
        return;

    const int candidate_index = proposal_candidate_indices[idx];
    if (candidate_index < 0 || candidate_index >= num_candidates)
    {
        scores[idx] = INT_MIN / 4;
        distance_deltas[idx] = 0;
        return;
    }

    const int current = current_locations[candidate_index];
    const int target = target_locations[candidate_index];
    const int next = proposal_next_locations[idx];
    const int num_cells = rows * cols;
    if (current < 0 || current >= num_cells ||
        target < 0 || target >= num_cells ||
        next < 0 || next >= num_cells ||
        map_cells[current] != 0 ||
        map_cells[target] != 0 ||
        map_cells[next] != 0)
    {
        scores[idx] = INT_MIN / 4;
        distance_deltas[idx] = 0;
        return;
    }

    const int current_distance = combined_track_manhattan(current, target, cols);
    const int next_distance = combined_track_manhattan(next, target, cols);
    const int local_step = combined_track_manhattan(current, next, cols);
    if (local_step > 1 ||
        (local_window_radius >= 0 && current_distance > local_window_radius))
    {
        scores[idx] = INT_MIN / 4;
        distance_deltas[idx] = current_distance - next_distance;
        return;
    }

    const int delta = current_distance - next_distance;
    distance_deltas[idx] = delta;
    scores[idx] = delta * 100 - next_distance;
}

void launch_combined_track_final_leg_repair_score_kernel(
    const int* map_cells,
    int rows,
    int cols,
    const int* current_locations,
    const int* target_locations,
    int num_candidates,
    const int* proposal_next_locations,
    const int* proposal_candidate_indices,
    int num_proposals,
    int local_window_radius,
    int* scores,
    int* distance_deltas)
{
    const int block = 256;
    const int grid = (num_proposals + block - 1) / block;
    combined_track_final_leg_repair_score_kernel<<<grid, block>>>(
        map_cells,
        rows,
        cols,
        current_locations,
        target_locations,
        num_candidates,
        proposal_next_locations,
        proposal_candidate_indices,
        num_proposals,
        local_window_radius,
        scores,
        distance_deltas);
}

} // namespace CombinedTrackCuda

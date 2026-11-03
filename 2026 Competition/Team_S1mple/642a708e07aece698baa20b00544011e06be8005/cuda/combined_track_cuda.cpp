#include "combined_track_cuda.h"
#include "combined_track_guidance.h"
#include "Profile.h"

#include <algorithm>
#include <atomic>
#include <climits>
#include <cstdint>
#include <cuda_runtime.h>

#include <cstdlib>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace CombinedTrackCuda {

void launch_combined_track_noop_kernel(int* scratch, int agents, int horizon, int map_cells);
void launch_combined_track_scheduler_kernel(
    const int* agent_to_target_costs,
    int num_agents,
    int num_targets,
    const int* task_target_index,
    const int* task_suffix_costs,
    int num_tasks,
    int* lower_bounds);
void launch_combined_track_planner_goal_kernel(
    const int* agent_locations,
    const int* goal_locations,
    int num_agents,
    int cols,
    int* lower_bounds);
void launch_combined_track_batched_bfs_frontier_init_kernel(
    const int* map_cells,
    const int* goal_locations,
    int num_goals,
    int num_cells,
    int* dist,
    int* frontier_current);
void launch_combined_track_batched_bfs_expand_kernel(
    const int* map_cells,
    int rows,
    int cols,
    const int* frontier_current,
    int frontier_size,
    int num_cells,
    int* dist,
    int* frontier_next,
    int* next_frontier_size);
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
    int* agent_next_locations);
void launch_combined_track_guided_scheduler_init_kernel(
    const int* map_cells,
    const int* target_locations,
    int num_targets,
    int num_cells,
    int* dist);
void launch_combined_track_guided_scheduler_relax_kernel(
    const int* map_cells,
    const int* directional_penalties,
    int rows,
    int cols,
    int num_targets,
    int num_cells,
    const int* dist_prev,
    int* dist_next,
    int* changed_flag);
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
    int max_iters);
int combined_track_guided_scheduler_relax_fused_max_targets(int num_cells);
void launch_combined_track_guided_scheduler_extract_kernel(
    const int* agent_locations,
    int num_agents,
    int num_targets,
    int num_cells,
    const int* dist_final,
    int* agent_to_target_costs);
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
    int* agent_next_locations);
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
    int* distance_deltas);

namespace {

struct DeviceIntBuffer
{
    int* ptr = nullptr;
    std::size_t capacity = 0;
};

struct RuntimeBuffers
{
    DeviceIntBuffer noop_scratch;
    DeviceIntBuffer map_cells;
    DeviceIntBuffer guidance_directional_penalties;

    DeviceIntBuffer scheduler_agent_to_target;
    DeviceIntBuffer scheduler_task_target_index;
    DeviceIntBuffer scheduler_task_suffix_costs;
    DeviceIntBuffer scheduler_lower_bounds;

    DeviceIntBuffer planner_agent_locations;
    DeviceIntBuffer planner_goal_locations;
    DeviceIntBuffer planner_agent_goal_indices;
    DeviceIntBuffer planner_distances;
    DeviceIntBuffer planner_frontier_current;
    DeviceIntBuffer planner_frontier_next;
    DeviceIntBuffer planner_lower_bounds;
    DeviceIntBuffer planner_next_locations;
    DeviceIntBuffer planner_frontier_count;

    DeviceIntBuffer repair_current_locations;
    DeviceIntBuffer repair_target_locations;
    DeviceIntBuffer repair_proposal_next_locations;
    DeviceIntBuffer repair_proposal_candidate_indices;
    DeviceIntBuffer repair_scores;
    DeviceIntBuffer repair_distance_deltas;
};

RuntimeBuffers runtime_buffers;
bool runtime_cleanup_registered = false;
std::size_t resident_map_cells = 0;
std::uint64_t resident_map_hash = 0;
std::size_t resident_guidance_penalty_count = 0;
std::uint64_t resident_guidance_hash = 0;

struct CachedPlannerPathBatch
{
    bool valid = false;
    std::size_t map_cells = 0;
    std::uint64_t map_hash = 0;
    std::size_t guidance_penalty_count = 0;
    std::uint64_t guidance_hash = 0;
    std::size_t num_agents = 0;
    std::size_t num_goals = 0;
    std::uint64_t agent_hash = 0;
    std::uint64_t goal_hash = 0;
    std::uint64_t goal_index_hash = 0;
    std::vector<int> exact_distances;
    std::vector<int> next_locations;
};

constexpr std::size_t PLANNER_PATH_CACHE_CAPACITY = 4;
std::vector<CachedPlannerPathBatch> cached_planner_path_batches;
std::vector<CachedPlannerPathBatch> cached_static_path_batches;

struct RelaxDiagnosticsTotals
{
    std::atomic<std::int64_t> fused_chunks{0};
    std::atomic<std::int64_t> fallback_chunks{0};
    std::atomic<std::int64_t> fused_kernel_launches{0};
    std::atomic<std::int64_t> fallback_kernel_launches{0};
    std::atomic<std::int64_t> fused_target_batch_hits{0};
    std::atomic<std::int64_t> fused_target_batch_sum{0};
    std::atomic<std::int64_t> fused_target_batch_max{0};
};

RelaxDiagnosticsTotals relax_diagnostics_totals;
std::recursive_mutex runtime_mutex;

constexpr int CUDA_PATH_INF = INT_MAX / 4;

std::int64_t profile_size_value(std::size_t value)
{
    constexpr std::size_t limit =
        static_cast<std::size_t>(std::numeric_limits<std::int64_t>::max());
    return value > limit
        ? std::numeric_limits<std::int64_t>::max()
        : static_cast<std::int64_t>(value);
}

std::size_t saturated_product(std::size_t lhs, std::size_t rhs)
{
    if (lhs != 0 && rhs > std::numeric_limits<std::size_t>::max() / lhs)
        return std::numeric_limits<std::size_t>::max();
    return lhs * rhs;
}

void profile_add_metric(
    const std::string& base,
    const char* suffix,
    std::size_t value)
{
    RuntimeProfile::add_value((base + suffix).c_str(), profile_size_value(value));
}

void profile_cuda_batch_shape(
    const char* batch_name,
    std::size_t agents,
    std::size_t goals,
    std::size_t tasks,
    std::size_t cells,
    std::size_t output_items,
    std::size_t matrix_items)
{
    const std::string base = std::string("combined.cuda.batch.") + batch_name;
    RuntimeProfile::add_counter((base + ".calls").c_str(), 1);
    profile_add_metric(base, ".agents", agents);
    profile_add_metric(base, ".goals", goals);
    profile_add_metric(base, ".tasks", tasks);
    profile_add_metric(base, ".cells", cells);
    profile_add_metric(base, ".output_items", output_items);
    profile_add_metric(base, ".matrix_items", matrix_items);
}

int guided_relax_chunk_iterations()
{
    static const int chunk = []() {
        const char* value = std::getenv("LORR_CUDA_RELAX_CHUNK_ITERS");
        if (value == nullptr || value[0] == '\0')
            return 8;
        int parsed = std::atoi(value);
        return std::max(1, std::min(parsed, 64));
    }();
    return chunk;
}

bool guided_relax_use_fused()
{
    static const bool enabled = []() {
        const char* value = std::getenv("LORR_CUDA_RELAX_USE_FUSED");
        if (value == nullptr || value[0] == '\0')
            return true;
        return std::atoi(value) != 0;
    }();
    return enabled;
}

bool cuda_debug_markers_enabled()
{
    static const bool enabled = []() {
        const char* value = std::getenv("LORR_DEBUG_DIAGNOSTICS");
        if (value != nullptr && value[0] != '\0')
            return std::atoi(value) != 0;
        value = std::getenv("LORR_CUDA_DEBUG_MARKERS");
        if (value == nullptr || value[0] == '\0')
            return false;
        return std::atoi(value) != 0;
    }();
    return enabled;
}

void cuda_debug_marker(const char* stage)
{
    if (!cuda_debug_markers_enabled())
        return;
    std::cerr << "[LORR_CUDA_MARK] " << stage << std::endl;
}

int guided_relax_min_fused_target_batch()
{
    static const int min_batch = []() {
        const char* value = std::getenv("LORR_CUDA_RELAX_FUSED_MIN_TARGET_BATCH");
        if (value == nullptr || value[0] == '\0')
            return 4;
        int parsed = std::atoi(value);
        return std::max(1, parsed);
    }();
    return min_batch;
}

bool guided_relax_should_use_fused(
    int num_targets,
    int fused_target_batch,
    int relax_chunk,
    int& estimated_fused_launches)
{
    estimated_fused_launches = 0;
    if (num_targets <= 0 || fused_target_batch <= 0 || relax_chunk <= 1)
        return false;

    if (fused_target_batch < guided_relax_min_fused_target_batch())
        return false;

    estimated_fused_launches = (num_targets + fused_target_batch - 1) / fused_target_batch;
    return estimated_fused_launches < relax_chunk;
}

std::size_t max_distance_matrix_ints()
{
    static const std::size_t value = []() {
        const char* raw = std::getenv("LORR_CUDA_MAX_DISTANCE_MATRIX_INTS");
        if (raw != nullptr && raw[0] != '\0')
        {
            char* end = nullptr;
            unsigned long long parsed = std::strtoull(raw, &end, 10);
            if (end != raw && parsed > 0)
                return static_cast<std::size_t>(parsed);
        }
        return static_cast<std::size_t>(512) * 1024 * 1024;
    }();
    return value;
}

bool distance_matrix_exceeds_budget(
    std::size_t num_targets,
    std::size_t num_cells,
    int workspace_matrices,
    const char* context)
{
    if (num_targets == 0 || num_cells == 0)
        return false;
    const std::size_t max_size = std::numeric_limits<std::size_t>::max();
    if (num_targets > max_size / num_cells)
    {
        LORR_PROFILE_COUNT("combined.cuda.distance_matrix_skip_overflow");
        std::cerr << "[LORR_CUDA_DISTANCE_MATRIX_SKIP] context=" << context
                  << " reason=overflow"
                  << " targets=" << num_targets
                  << " cells=" << num_cells << std::endl;
        return true;
    }

    const std::size_t matrix_ints = num_targets * num_cells;
    if (matrix_ints > max_distance_matrix_ints())
    {
        LORR_PROFILE_COUNT("combined.cuda.distance_matrix_skip_cap");
        std::cerr << "[LORR_CUDA_DISTANCE_MATRIX_SKIP] context=" << context
                  << " reason=cap"
                  << " targets=" << num_targets
                  << " cells=" << num_cells
                  << " matrix_ints=" << matrix_ints
                  << " cap_ints=" << max_distance_matrix_ints() << std::endl;
        return true;
    }

    const std::size_t matrices = static_cast<std::size_t>(std::max(1, workspace_matrices));
    if (matrix_ints > max_size / sizeof(int) ||
        matrix_ints * sizeof(int) > max_size / matrices)
    {
        LORR_PROFILE_COUNT("combined.cuda.distance_matrix_skip_byte_overflow");
        std::cerr << "[LORR_CUDA_DISTANCE_MATRIX_SKIP] context=" << context
                  << " reason=byte_overflow"
                  << " targets=" << num_targets
                  << " cells=" << num_cells
                  << " matrix_ints=" << matrix_ints
                  << " matrices=" << matrices << std::endl;
        return true;
    }

    std::size_t free_bytes = 0;
    std::size_t total_bytes = 0;
    if (cudaMemGetInfo(&free_bytes, &total_bytes) == cudaSuccess && free_bytes > 0)
    {
        const std::size_t required_bytes = matrix_ints * sizeof(int) * matrices;
        const std::size_t usable_bytes = free_bytes - (free_bytes / 4);
        if (required_bytes > usable_bytes)
        {
            LORR_PROFILE_COUNT("combined.cuda.distance_matrix_skip_device_memory");
            std::cerr << "[LORR_CUDA_DISTANCE_MATRIX_SKIP] context=" << context
                      << " reason=device_memory"
                      << " targets=" << num_targets
                      << " cells=" << num_cells
                      << " matrix_ints=" << matrix_ints
                      << " required_bytes=" << required_bytes
                      << " free_bytes=" << free_bytes
                      << " total_bytes=" << total_bytes << std::endl;
            return true;
        }
    }

    return false;
}

SearchConfig make_config(const SharedEnvironment& env, int horizon)
{
    SearchConfig config;
    config.num_agents = env.num_of_agents;
    config.horizon = horizon;
    config.map_cells = static_cast<int>(env.map.size());
    return config;
}

void require_device()
{
    if (!runtime_available())
    {
        throw std::runtime_error(
            "Combined track requires a CUDA device at runtime for search acceleration.");
    }
}

void require_success(cudaError_t status, const char* context)
{
    if (status != cudaSuccess)
    {
        throw std::runtime_error(std::string(context) + ": " + cudaGetErrorString(status));
    }
}

void release_buffer(DeviceIntBuffer& buffer)
{
    if (buffer.ptr != nullptr)
    {
        cudaFree(buffer.ptr);
        buffer.ptr = nullptr;
        buffer.capacity = 0;
    }
}

void cleanup_runtime_buffers()
{
    release_buffer(runtime_buffers.noop_scratch);
    release_buffer(runtime_buffers.map_cells);
    release_buffer(runtime_buffers.guidance_directional_penalties);
    release_buffer(runtime_buffers.scheduler_agent_to_target);
    release_buffer(runtime_buffers.scheduler_task_target_index);
    release_buffer(runtime_buffers.scheduler_task_suffix_costs);
    release_buffer(runtime_buffers.scheduler_lower_bounds);
    release_buffer(runtime_buffers.planner_agent_locations);
    release_buffer(runtime_buffers.planner_goal_locations);
    release_buffer(runtime_buffers.planner_agent_goal_indices);
    release_buffer(runtime_buffers.planner_distances);
    release_buffer(runtime_buffers.planner_frontier_current);
    release_buffer(runtime_buffers.planner_frontier_next);
    release_buffer(runtime_buffers.planner_lower_bounds);
    release_buffer(runtime_buffers.planner_next_locations);
    release_buffer(runtime_buffers.planner_frontier_count);
    release_buffer(runtime_buffers.repair_current_locations);
    release_buffer(runtime_buffers.repair_target_locations);
    release_buffer(runtime_buffers.repair_proposal_next_locations);
    release_buffer(runtime_buffers.repair_proposal_candidate_indices);
    release_buffer(runtime_buffers.repair_scores);
    release_buffer(runtime_buffers.repair_distance_deltas);
    resident_map_cells = 0;
    resident_map_hash = 0;
    resident_guidance_penalty_count = 0;
    resident_guidance_hash = 0;
    cached_planner_path_batches.clear();
    cached_static_path_batches.clear();
    relax_diagnostics_totals.fused_chunks.store(0);
    relax_diagnostics_totals.fallback_chunks.store(0);
    relax_diagnostics_totals.fused_kernel_launches.store(0);
    relax_diagnostics_totals.fallback_kernel_launches.store(0);
    relax_diagnostics_totals.fused_target_batch_hits.store(0);
    relax_diagnostics_totals.fused_target_batch_sum.store(0);
    relax_diagnostics_totals.fused_target_batch_max.store(0);
}

void record_relax_diagnostics(const RelaxDiagnostics& diagnostics)
{
    relax_diagnostics_totals.fused_chunks.fetch_add(diagnostics.fused_chunks);
    relax_diagnostics_totals.fallback_chunks.fetch_add(diagnostics.fallback_chunks);
    relax_diagnostics_totals.fused_kernel_launches.fetch_add(diagnostics.fused_kernel_launches);
    relax_diagnostics_totals.fallback_kernel_launches.fetch_add(
        diagnostics.fallback_kernel_launches);
    relax_diagnostics_totals.fused_target_batch_hits.fetch_add(
        diagnostics.fused_target_batch_hits);
    relax_diagnostics_totals.fused_target_batch_sum.fetch_add(
        diagnostics.fused_target_batch_sum);

    std::int64_t current_max = relax_diagnostics_totals.fused_target_batch_max.load();
    while (current_max < diagnostics.fused_target_batch_max &&
           !relax_diagnostics_totals.fused_target_batch_max.compare_exchange_weak(
               current_max, diagnostics.fused_target_batch_max))
    {
    }
}

void register_runtime_cleanup()
{
    if (!runtime_cleanup_registered)
    {
        std::atexit(cleanup_runtime_buffers);
        runtime_cleanup_registered = true;
    }
}

void ensure_capacity(DeviceIntBuffer& buffer, std::size_t required, const char* context)
{
    if (required == 0 || buffer.capacity >= required)
        return;

    std::size_t new_capacity = std::max(required, std::max<std::size_t>(1, buffer.capacity * 2));
    if (buffer.ptr != nullptr)
    {
        require_success(cudaFree(buffer.ptr), "cudaFree stale device buffer");
    }
    require_success(cudaMalloc(&buffer.ptr, sizeof(int) * new_capacity), context);
    buffer.capacity = new_capacity;
    LORR_PROFILE_COUNT("combined.cuda.device_reallocs");
    LORR_PROFILE_ADD(
        "combined.cuda.device_reserved_ints", static_cast<std::int64_t>(new_capacity));
}

std::uint64_t hash_map_cells(const std::vector<int>& map_cells)
{
    std::uint64_t hash = 1469598103934665603ull;
    for (int cell : map_cells)
    {
        hash ^= static_cast<std::uint64_t>(cell + 3);
        hash *= 1099511628211ull;
    }
    return hash;
}

std::uint64_t hash_int_vector(const std::vector<int>& values)
{
    std::uint64_t hash = 1469598103934665603ull;
    for (int value : values)
    {
        hash ^= static_cast<std::uint64_t>(value + 3);
        hash *= 1099511628211ull;
    }
    return hash;
}

bool try_get_cached_guided_path_batch_unlocked(
    const std::vector<int>& agent_locations,
    const std::vector<int>& goal_locations,
    const std::vector<int>& agent_goal_indices,
    std::size_t map_cells,
    std::uint64_t map_hash,
    std::size_t guidance_penalty_count,
    std::uint64_t guidance_hash,
    PlannerPathBatch& batch)
{
    const std::uint64_t agent_hash = hash_int_vector(agent_locations);
    const std::uint64_t goal_hash = hash_int_vector(goal_locations);
    const std::uint64_t goal_index_hash = hash_int_vector(agent_goal_indices);

    for (std::size_t index = 0; index < cached_planner_path_batches.size(); ++index)
    {
        const CachedPlannerPathBatch& cached = cached_planner_path_batches[index];
        if (!cached.valid ||
            cached.map_cells != map_cells ||
            cached.map_hash != map_hash ||
            cached.guidance_penalty_count != guidance_penalty_count ||
            cached.guidance_hash != guidance_hash ||
            cached.num_agents != agent_locations.size() ||
            cached.num_goals != goal_locations.size() ||
            cached.agent_hash != agent_hash ||
            cached.goal_hash != goal_hash ||
            cached.goal_index_hash != goal_index_hash)
        {
            continue;
        }

        batch.num_agents = cached.num_agents;
        batch.num_goals = cached.num_goals;
        batch.exact_distances = cached.exact_distances;
        batch.next_locations = cached.next_locations;
        if (index > 0)
        {
            CachedPlannerPathBatch hit = std::move(cached_planner_path_batches[index]);
            cached_planner_path_batches.erase(cached_planner_path_batches.begin() + index);
            cached_planner_path_batches.insert(
                cached_planner_path_batches.begin(), std::move(hit));
        }
        return true;
    }
    return false;
}

bool try_get_cached_path_batch_unlocked(
    std::vector<CachedPlannerPathBatch>& cache,
    const std::vector<int>& agent_locations,
    const std::vector<int>& goal_locations,
    const std::vector<int>& agent_goal_indices,
    std::size_t map_cells,
    std::uint64_t map_hash,
    std::size_t guidance_penalty_count,
    std::uint64_t guidance_hash,
    PlannerPathBatch& batch)
{
    const std::uint64_t agent_hash = hash_int_vector(agent_locations);
    const std::uint64_t goal_hash = hash_int_vector(goal_locations);
    const std::uint64_t goal_index_hash = hash_int_vector(agent_goal_indices);

    for (std::size_t index = 0; index < cache.size(); ++index)
    {
        const CachedPlannerPathBatch& cached = cache[index];
        if (!cached.valid ||
            cached.map_cells != map_cells ||
            cached.map_hash != map_hash ||
            cached.guidance_penalty_count != guidance_penalty_count ||
            cached.guidance_hash != guidance_hash ||
            cached.num_agents != agent_locations.size() ||
            cached.num_goals != goal_locations.size() ||
            cached.agent_hash != agent_hash ||
            cached.goal_hash != goal_hash ||
            cached.goal_index_hash != goal_index_hash)
        {
            continue;
        }

        batch.num_agents = cached.num_agents;
        batch.num_goals = cached.num_goals;
        batch.exact_distances = cached.exact_distances;
        batch.next_locations = cached.next_locations;
        if (index > 0)
        {
            CachedPlannerPathBatch hit = std::move(cache[index]);
            cache.erase(cache.begin() + index);
            cache.insert(cache.begin(), std::move(hit));
        }
        return true;
    }
    return false;
}

void remember_path_batch_unlocked(
    std::vector<CachedPlannerPathBatch>& cache,
    const std::vector<int>& agent_locations,
    const std::vector<int>& goal_locations,
    const std::vector<int>& agent_goal_indices,
    const PlannerPathBatch& batch,
    std::size_t map_cells,
    std::uint64_t map_hash,
    std::size_t guidance_penalty_count,
    std::uint64_t guidance_hash)
{
    CachedPlannerPathBatch cached;
    cached.valid = true;
    cached.map_cells = map_cells;
    cached.map_hash = map_hash;
    cached.guidance_penalty_count = guidance_penalty_count;
    cached.guidance_hash = guidance_hash;
    cached.num_agents = batch.num_agents;
    cached.num_goals = batch.num_goals;
    cached.agent_hash = hash_int_vector(agent_locations);
    cached.goal_hash = hash_int_vector(goal_locations);
    cached.goal_index_hash = hash_int_vector(agent_goal_indices);
    cached.exact_distances = batch.exact_distances;
    cached.next_locations = batch.next_locations;

    cache.erase(
        std::remove_if(
            cache.begin(),
            cache.end(),
            [&](const CachedPlannerPathBatch& existing) {
                return existing.valid &&
                       existing.map_cells == cached.map_cells &&
                       existing.map_hash == cached.map_hash &&
                       existing.guidance_penalty_count ==
                           cached.guidance_penalty_count &&
                       existing.guidance_hash == cached.guidance_hash &&
                       existing.num_agents == cached.num_agents &&
                       existing.num_goals == cached.num_goals &&
                       existing.agent_hash == cached.agent_hash &&
                       existing.goal_hash == cached.goal_hash &&
                       existing.goal_index_hash == cached.goal_index_hash;
            }),
        cache.end());
    cache.insert(cache.begin(), std::move(cached));
    if (cache.size() > PLANNER_PATH_CACHE_CAPACITY)
        cache.resize(PLANNER_PATH_CACHE_CAPACITY);
}

void remember_guided_path_batch_unlocked(
    const std::vector<int>& agent_locations,
    const std::vector<int>& goal_locations,
    const std::vector<int>& agent_goal_indices,
    const PlannerPathBatch& batch)
{
    remember_path_batch_unlocked(
        cached_planner_path_batches,
        agent_locations,
        goal_locations,
        agent_goal_indices,
        batch,
        resident_map_cells,
        resident_map_hash,
        resident_guidance_penalty_count,
        resident_guidance_hash);
}

void upload_map_if_needed(const SharedEnvironment& env)
{
    const std::uint64_t map_hash = hash_map_cells(env.map);
    if (resident_map_cells == env.map.size() && resident_map_hash == map_hash)
        return;

    ensure_capacity(runtime_buffers.map_cells, env.map.size(), "cudaMalloc map cells");
    require_success(
        cudaMemcpy(
            runtime_buffers.map_cells.ptr,
            env.map.data(),
            sizeof(int) * env.map.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy map cells");
    resident_map_cells = env.map.size();
    resident_map_hash = map_hash;
    LORR_PROFILE_ADD("combined.cuda.h2d_ints", static_cast<std::int64_t>(env.map.size()));
}

void upload_guidance_if_needed(const SharedEnvironment& env)
{
    cuda_debug_marker("upload_guidance_if_needed.begin");
    CombinedTrackGuidance::initialize(env);
    cuda_debug_marker("upload_guidance_if_needed.after_initialize");
    const std::vector<int> directional_penalties =
        CombinedTrackGuidance::export_directional_penalties();
    cuda_debug_marker("upload_guidance_if_needed.after_export");
    const std::uint64_t guidance_hash = hash_int_vector(directional_penalties);
    if (resident_guidance_penalty_count == directional_penalties.size() &&
        resident_guidance_hash == guidance_hash)
    {
        cuda_debug_marker("upload_guidance_if_needed.cache_hit");
        return;
    }

    ensure_capacity(
        runtime_buffers.guidance_directional_penalties,
        directional_penalties.size(),
        "cudaMalloc guidance directional penalties");
    cuda_debug_marker("upload_guidance_if_needed.after_capacity");
    require_success(
        cudaMemcpy(
            runtime_buffers.guidance_directional_penalties.ptr,
            directional_penalties.data(),
            sizeof(int) * directional_penalties.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy guidance directional penalties");
    cuda_debug_marker("upload_guidance_if_needed.after_memcpy");
    resident_guidance_penalty_count = directional_penalties.size();
    resident_guidance_hash = guidance_hash;
    LORR_PROFILE_ADD(
        "combined.cuda.h2d_ints", static_cast<std::int64_t>(directional_penalties.size()));
    cuda_debug_marker("upload_guidance_if_needed.complete");
}

void reserve_runtime_buffers(const SharedEnvironment& env)
{
    LORR_PROFILE_SCOPE("combined.cuda.reserve_runtime_buffers");
    register_runtime_cleanup();

    const std::size_t max_agents = std::max(1, env.num_of_agents);
    const std::size_t scheduler_pairs = max_agents * max_agents;
    const std::size_t map_cells = std::max<std::size_t>(1, env.map.size());

    ensure_capacity(runtime_buffers.noop_scratch, 1, "cudaMalloc noop scratch");
    ensure_capacity(runtime_buffers.map_cells, map_cells, "cudaMalloc map cells");
    ensure_capacity(
        runtime_buffers.guidance_directional_penalties,
        map_cells * 4,
        "cudaMalloc guidance directional penalties");
    ensure_capacity(
        runtime_buffers.scheduler_agent_to_target,
        scheduler_pairs,
        "cudaMalloc scheduler agent-to-target buffer");
    ensure_capacity(
        runtime_buffers.scheduler_task_target_index,
        max_agents,
        "cudaMalloc scheduler task target buffer");
    ensure_capacity(
        runtime_buffers.scheduler_task_suffix_costs,
        max_agents,
        "cudaMalloc scheduler task suffix buffer");
    ensure_capacity(
        runtime_buffers.scheduler_lower_bounds,
        scheduler_pairs,
        "cudaMalloc scheduler lower-bound buffer");
    ensure_capacity(
        runtime_buffers.planner_agent_locations,
        max_agents,
        "cudaMalloc planner agent-location buffer");
    ensure_capacity(
        runtime_buffers.planner_goal_locations,
        max_agents,
        "cudaMalloc planner goal-location buffer");
    ensure_capacity(
        runtime_buffers.planner_agent_goal_indices,
        max_agents,
        "cudaMalloc planner goal-index buffer");
    // Planner distance/frontier matrices are sized by unique targets, not total
    // agents. Preallocating agents * map_cells aborts on huge maps such as
    // iron-harvest before the planner can fail closed.
    ensure_capacity(
        runtime_buffers.planner_lower_bounds,
        max_agents,
        "cudaMalloc planner lower-bound buffer");
    ensure_capacity(
        runtime_buffers.planner_next_locations,
        max_agents,
        "cudaMalloc planner next-location buffer");
    ensure_capacity(
        runtime_buffers.planner_frontier_count,
        2,
        "cudaMalloc planner frontier-count buffer");
    ensure_capacity(
        runtime_buffers.repair_current_locations,
        max_agents,
        "cudaMalloc repair current locations");
    ensure_capacity(
        runtime_buffers.repair_target_locations,
        max_agents,
        "cudaMalloc repair target locations");
    ensure_capacity(
        runtime_buffers.repair_proposal_next_locations,
        max_agents * 5,
        "cudaMalloc repair proposal next locations");
    ensure_capacity(
        runtime_buffers.repair_proposal_candidate_indices,
        max_agents * 5,
        "cudaMalloc repair proposal candidate indices");
    ensure_capacity(
        runtime_buffers.repair_scores,
        max_agents * 5,
        "cudaMalloc repair proposal scores");
    ensure_capacity(
        runtime_buffers.repair_distance_deltas,
        max_agents * 5,
        "cudaMalloc repair proposal distance deltas");
}

void launch_noop(const SearchConfig& config)
{
    ensure_capacity(runtime_buffers.noop_scratch, 1, "cudaMalloc noop scratch");
    launch_combined_track_noop_kernel(
        runtime_buffers.noop_scratch.ptr,
        config.num_agents,
        config.horizon,
        config.map_cells);
    require_success(cudaDeviceSynchronize(), "combined track noop synchronize");
}

void run_guided_relaxation(
    const SharedEnvironment& env,
    int num_targets,
    int num_cells,
    int*& dist_prev,
    int*& dist_next)
{
    profile_cuda_batch_shape(
        "guided_relaxation",
        0,
        static_cast<std::size_t>(std::max(0, num_targets)),
        0,
        static_cast<std::size_t>(std::max(0, num_cells)),
        0,
        saturated_product(
            static_cast<std::size_t>(std::max(0, num_targets)),
            static_cast<std::size_t>(std::max(0, num_cells))));
    RelaxDiagnostics local_diagnostics;
    int changed = 1;
    const int relax_chunk = guided_relax_chunk_iterations();
    int fused_state[2] = {0, 0};
    while (changed != 0)
    {
        bool used_fused = false;
        int iterations_completed = 0;
        if (relax_chunk > 1 && guided_relax_use_fused())
        {
            const int fused_target_batch =
                combined_track_guided_scheduler_relax_fused_max_targets(num_cells);
            int estimated_fused_launches = 0;
            if (guided_relax_should_use_fused(
                    num_targets, fused_target_batch, relax_chunk, estimated_fused_launches))
            {
                used_fused = true;
                changed = 0;
                iterations_completed = relax_chunk;
                int fused_launches = 0;
                LORR_PROFILE_ADD(
                    "combined.cuda.guided_relax_fused_target_batch",
                    fused_target_batch);
                LORR_PROFILE_ADD(
                    "combined.cuda.guided_relax_fused_estimated_launches",
                    estimated_fused_launches);
                {
                    LORR_PROFILE_SCOPE("combined.cuda.guided_relax_fused");
                    for (int target_offset = 0; target_offset < num_targets;
                         target_offset += fused_target_batch)
                    {
                        const int batch_targets =
                            std::min(fused_target_batch, num_targets - target_offset);
                        const int cell_offset = target_offset * num_cells;

                        require_success(
                            cudaMemset(
                                runtime_buffers.planner_frontier_count.ptr,
                                0,
                                sizeof(fused_state)),
                            "cudaMemset guided relax fused state");
                        if (!launch_combined_track_guided_scheduler_relax_fused_kernel(
                                runtime_buffers.map_cells.ptr,
                                runtime_buffers.guidance_directional_penalties.ptr,
                                env.rows,
                                env.cols,
                                batch_targets,
                                num_cells,
                                dist_prev + cell_offset,
                                dist_next + cell_offset,
                                runtime_buffers.planner_frontier_count.ptr,
                                relax_chunk))
                        {
                            throw std::runtime_error(
                                "guided relax fused launch failed after capability probe");
                        }
                        require_success(cudaGetLastError(), "guided relax fused launch");
                        require_success(
                            cudaDeviceSynchronize(), "guided relax fused synchronize");
                        require_success(
                            cudaMemcpy(
                                fused_state,
                                runtime_buffers.planner_frontier_count.ptr,
                                sizeof(fused_state),
                                cudaMemcpyDeviceToHost),
                            "cudaMemcpy guided relax fused state");
                        changed = std::max(changed, fused_state[0]);
                        fused_launches += 1;
                        local_diagnostics.fused_target_batch_hits += 1;
                        local_diagnostics.fused_target_batch_sum += batch_targets;
                        local_diagnostics.fused_target_batch_max =
                            std::max<std::int64_t>(
                                local_diagnostics.fused_target_batch_max, batch_targets);
                    }
                }

                LORR_PROFILE_ADD(
                    "combined.cuda.guided_relax_fused_batch_launches",
                    fused_launches);
                LORR_PROFILE_ADD(
                    "combined.cuda.guided_relax_fused_targets_total",
                    num_targets);
                local_diagnostics.fused_chunks += 1;
                local_diagnostics.fused_kernel_launches += fused_launches;
                if ((iterations_completed & 1) != 0)
                {
                    std::swap(dist_prev, dist_next);
                }
            }
            else
            {
                if (fused_target_batch > 0 &&
                    fused_target_batch < guided_relax_min_fused_target_batch())
                {
                    LORR_PROFILE_COUNT("combined.cuda.guided_relax_fused_skip_small_batch");
                }
                else if (estimated_fused_launches >= relax_chunk && estimated_fused_launches > 0)
                {
                    LORR_PROFILE_COUNT(
                        "combined.cuda.guided_relax_fused_skip_launch_advantage");
                }
                else
                {
                    LORR_PROFILE_COUNT("combined.cuda.guided_relax_fused_skip_unavailable");
                }
            }
        }

        if (!used_fused)
        {
            require_success(
                cudaMemset(runtime_buffers.planner_frontier_count.ptr, 0, sizeof(int)),
                "cudaMemset guided relax changed flag");

            {
                LORR_PROFILE_SCOPE("combined.cuda.guided_relax_chunk");
                for (; iterations_completed < relax_chunk; ++iterations_completed)
                {
                    launch_combined_track_guided_scheduler_relax_kernel(
                        runtime_buffers.map_cells.ptr,
                        runtime_buffers.guidance_directional_penalties.ptr,
                        env.rows,
                        env.cols,
                        num_targets,
                        num_cells,
                        dist_prev,
                        dist_next,
                        runtime_buffers.planner_frontier_count.ptr);
                    require_success(cudaGetLastError(), "guided relax launch");
                    std::swap(dist_prev, dist_next);
                }
            }

            LORR_PROFILE_COUNT("combined.cuda.guided_relax_fallback_launches");
            local_diagnostics.fallback_chunks += 1;
            local_diagnostics.fallback_kernel_launches += iterations_completed;
            require_success(cudaDeviceSynchronize(), "guided relax synchronize");
            require_success(
                cudaMemcpy(
                    &changed,
                    runtime_buffers.planner_frontier_count.ptr,
                    sizeof(int),
                    cudaMemcpyDeviceToHost),
                "cudaMemcpy guided relax changed flag");
        }

        LORR_PROFILE_ADD("combined.cuda.guided_relax_iters_total", iterations_completed);
        LORR_PROFILE_COUNT("combined.cuda.guided_relax_chunks");
    }
    record_relax_diagnostics(local_diagnostics);
}

} // namespace

bool runtime_available()
{
    int device_count = 0;
    cudaError_t status = cudaGetDeviceCount(&device_count);
    return status == cudaSuccess && device_count > 0;
}

void initialize_runtime(const SharedEnvironment& env)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    LORR_PROFILE_SCOPE("combined.cuda.initialize_runtime");
    cuda_debug_marker("initialize_runtime.begin");
    require_device();
    cuda_debug_marker("initialize_runtime.after_require_device");
    reserve_runtime_buffers(env);
    cuda_debug_marker("initialize_runtime.after_reserve");
    upload_map_if_needed(env);
    cuda_debug_marker("initialize_runtime.after_upload_map");
    upload_guidance_if_needed(env);
    cuda_debug_marker("initialize_runtime.after_upload_guidance");
    launch_noop(make_config(env, 1));
    cuda_debug_marker("initialize_runtime.after_noop");
}

void score_scheduler_frontier(const SharedEnvironment& env, int time_limit)
{
    LORR_PROFILE_SCOPE("combined.cuda.score_scheduler_frontier_noop");
    require_device();
    launch_noop(make_config(env, time_limit));
}

SchedulerFrontierScores batch_score_scheduler_frontier(
    const std::vector<int>& agent_to_target_costs,
    std::size_t num_agents,
    std::size_t num_targets,
    const std::vector<int>& task_first_target_index,
    const std::vector<int>& task_suffix_costs)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    LORR_PROFILE_SCOPE("combined.cuda.batch_score_scheduler_frontier");
    require_device();

    SchedulerFrontierScores scores;
    scores.num_agents = num_agents;
    scores.num_tasks = task_first_target_index.size();
    profile_cuda_batch_shape(
        "scheduler_frontier",
        scores.num_agents,
        num_targets,
        scores.num_tasks,
        0,
        saturated_product(scores.num_agents, scores.num_tasks),
        saturated_product(scores.num_agents, num_targets));
    if (scores.num_agents == 0 || scores.num_tasks == 0)
        return scores;

    scores.lower_bounds.resize(scores.num_agents * scores.num_tasks, 0);
    ensure_capacity(
        runtime_buffers.scheduler_agent_to_target,
        agent_to_target_costs.size(),
        "cudaMalloc agent-to-target costs");
    ensure_capacity(
        runtime_buffers.scheduler_task_target_index,
        task_first_target_index.size(),
        "cudaMalloc task target indices");
    ensure_capacity(
        runtime_buffers.scheduler_task_suffix_costs,
        task_suffix_costs.size(),
        "cudaMalloc task suffix costs");
    ensure_capacity(
        runtime_buffers.scheduler_lower_bounds,
        scores.lower_bounds.size(),
        "cudaMalloc lower bounds");

    require_success(
        cudaMemcpy(
            runtime_buffers.scheduler_agent_to_target.ptr,
            agent_to_target_costs.data(),
            sizeof(int) * agent_to_target_costs.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy agent-to-target costs");
    LORR_PROFILE_ADD("combined.cuda.h2d_ints", static_cast<std::int64_t>(agent_to_target_costs.size()));
    require_success(
        cudaMemcpy(
            runtime_buffers.scheduler_task_target_index.ptr,
            task_first_target_index.data(),
            sizeof(int) * task_first_target_index.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy task target indices");
    LORR_PROFILE_ADD("combined.cuda.h2d_ints", static_cast<std::int64_t>(task_first_target_index.size()));
    require_success(
        cudaMemcpy(
            runtime_buffers.scheduler_task_suffix_costs.ptr,
            task_suffix_costs.data(),
            sizeof(int) * task_suffix_costs.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy task suffix costs");
    LORR_PROFILE_ADD("combined.cuda.h2d_ints", static_cast<std::int64_t>(task_suffix_costs.size()));

    {
        LORR_PROFILE_SCOPE("combined.cuda.scheduler_kernel");
        launch_combined_track_scheduler_kernel(
            runtime_buffers.scheduler_agent_to_target.ptr,
            static_cast<int>(scores.num_agents),
            static_cast<int>(num_targets),
            runtime_buffers.scheduler_task_target_index.ptr,
            runtime_buffers.scheduler_task_suffix_costs.ptr,
            static_cast<int>(scores.num_tasks),
            runtime_buffers.scheduler_lower_bounds.ptr);

        require_success(cudaGetLastError(), "combined scheduler kernel launch");
        require_success(cudaDeviceSynchronize(), "combined scheduler synchronize");
    }
    require_success(
        cudaMemcpy(
            scores.lower_bounds.data(),
            runtime_buffers.scheduler_lower_bounds.ptr,
            sizeof(int) * scores.lower_bounds.size(),
            cudaMemcpyDeviceToHost),
        "cudaMemcpy lower bounds");
    LORR_PROFILE_ADD("combined.cuda.d2h_ints", static_cast<std::int64_t>(scores.lower_bounds.size()));
    return scores;
}

SchedulerTargetCosts batch_plan_scheduler_targets_guided(
    const SharedEnvironment& env,
    const std::vector<int>& agent_locations,
    const std::vector<int>& target_locations)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    LORR_PROFILE_SCOPE("combined.cuda.batch_plan_scheduler_targets_guided");
    require_device();

    SchedulerTargetCosts batch;
    batch.num_agents = agent_locations.size();
    batch.num_targets = target_locations.size();
    profile_cuda_batch_shape(
        "guided_scheduler_targets",
        batch.num_agents,
        batch.num_targets,
        0,
        env.map.size(),
        saturated_product(batch.num_agents, batch.num_targets),
        saturated_product(batch.num_targets, env.map.size()));
    if (batch.num_agents == 0 || batch.num_targets == 0)
        return batch;

    const std::size_t distance_matrix = batch.num_targets * env.map.size();
    const std::size_t output_matrix = batch.num_agents * batch.num_targets;
    batch.costs.resize(output_matrix, CUDA_PATH_INF);
    if (distance_matrix_exceeds_budget(
            batch.num_targets,
            env.map.size(),
            2,
            "guided_scheduler_targets"))
    {
        return batch;
    }

    upload_map_if_needed(env);
    upload_guidance_if_needed(env);

    ensure_capacity(
        runtime_buffers.planner_agent_locations,
        agent_locations.size(),
        "cudaMalloc guided scheduler agent locations");
    ensure_capacity(
        runtime_buffers.planner_goal_locations,
        target_locations.size(),
        "cudaMalloc guided scheduler target locations");
    ensure_capacity(
        runtime_buffers.planner_distances,
        distance_matrix,
        "cudaMalloc guided scheduler dist prev");
    ensure_capacity(
        runtime_buffers.planner_frontier_current,
        distance_matrix,
        "cudaMalloc guided scheduler dist next");
    ensure_capacity(
        runtime_buffers.scheduler_agent_to_target,
        output_matrix,
        "cudaMalloc guided scheduler output matrix");
    ensure_capacity(
        runtime_buffers.planner_frontier_count,
        2,
        "cudaMalloc guided scheduler changed flag");

    require_success(
        cudaMemcpy(
            runtime_buffers.planner_agent_locations.ptr,
            agent_locations.data(),
            sizeof(int) * agent_locations.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy guided scheduler agent locations");
    require_success(
        cudaMemcpy(
            runtime_buffers.planner_goal_locations.ptr,
            target_locations.data(),
            sizeof(int) * target_locations.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy guided scheduler target locations");
    LORR_PROFILE_ADD(
        "combined.cuda.h2d_ints",
        static_cast<std::int64_t>(agent_locations.size() + target_locations.size()));

    {
        LORR_PROFILE_SCOPE("combined.cuda.guided_scheduler_init");
        launch_combined_track_guided_scheduler_init_kernel(
            runtime_buffers.map_cells.ptr,
            runtime_buffers.planner_goal_locations.ptr,
            static_cast<int>(batch.num_targets),
            static_cast<int>(env.map.size()),
            runtime_buffers.planner_distances.ptr);
        require_success(cudaGetLastError(), "guided scheduler init launch");
        require_success(cudaDeviceSynchronize(), "guided scheduler init synchronize");
    }

    int* dist_prev = runtime_buffers.planner_distances.ptr;
    int* dist_next = runtime_buffers.planner_frontier_current.ptr;
    {
        LORR_PROFILE_SCOPE("combined.cuda.guided_scheduler_relax");
        run_guided_relaxation(
            env,
            static_cast<int>(batch.num_targets),
            static_cast<int>(env.map.size()),
            dist_prev,
            dist_next);
    }

    {
        LORR_PROFILE_SCOPE("combined.cuda.guided_scheduler_extract");
        launch_combined_track_guided_scheduler_extract_kernel(
            runtime_buffers.planner_agent_locations.ptr,
            static_cast<int>(batch.num_agents),
            static_cast<int>(batch.num_targets),
            static_cast<int>(env.map.size()),
            dist_prev,
            runtime_buffers.scheduler_agent_to_target.ptr);
        require_success(cudaGetLastError(), "guided scheduler extract launch");
        require_success(cudaDeviceSynchronize(), "guided scheduler extract synchronize");
    }

    require_success(
        cudaMemcpy(
            batch.costs.data(),
            runtime_buffers.scheduler_agent_to_target.ptr,
            sizeof(int) * batch.costs.size(),
            cudaMemcpyDeviceToHost),
        "cudaMemcpy guided scheduler costs");
    LORR_PROFILE_ADD("combined.cuda.d2h_ints", static_cast<std::int64_t>(batch.costs.size() + 1));
    return batch;
}

PlannerGoalScores batch_score_planner_goals(
    const std::vector<int>& agent_locations,
    const std::vector<int>& goal_locations,
    int cols)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    LORR_PROFILE_SCOPE("combined.cuda.batch_score_planner_goals");
    require_device();

    PlannerGoalScores scores;
    scores.num_agents = agent_locations.size();
    profile_cuda_batch_shape(
        "planner_goals",
        scores.num_agents,
        goal_locations.size(),
        0,
        0,
        scores.num_agents,
        saturated_product(scores.num_agents, goal_locations.size()));
    if (scores.num_agents == 0)
        return scores;

    if (agent_locations.size() != goal_locations.size())
    {
        throw std::runtime_error("planner goal batching requires one goal per agent location");
    }

    scores.lower_bounds.resize(scores.num_agents, 0);
    ensure_capacity(
        runtime_buffers.planner_agent_locations,
        agent_locations.size(),
        "cudaMalloc planner agent locations");
    ensure_capacity(
        runtime_buffers.planner_goal_locations,
        goal_locations.size(),
        "cudaMalloc planner goal locations");
    ensure_capacity(
        runtime_buffers.planner_lower_bounds,
        scores.lower_bounds.size(),
        "cudaMalloc planner lower bounds");

    require_success(
        cudaMemcpy(
            runtime_buffers.planner_agent_locations.ptr,
            agent_locations.data(),
            sizeof(int) * agent_locations.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy planner agent locations");
    require_success(
        cudaMemcpy(
            runtime_buffers.planner_goal_locations.ptr,
            goal_locations.data(),
            sizeof(int) * goal_locations.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy planner goal locations");
    LORR_PROFILE_ADD("combined.cuda.h2d_ints", static_cast<std::int64_t>(agent_locations.size() + goal_locations.size()));

    {
        LORR_PROFILE_SCOPE("combined.cuda.planner_goal_kernel");
        launch_combined_track_planner_goal_kernel(
            runtime_buffers.planner_agent_locations.ptr,
            runtime_buffers.planner_goal_locations.ptr,
            static_cast<int>(scores.num_agents),
            cols,
            runtime_buffers.planner_lower_bounds.ptr);
        require_success(cudaGetLastError(), "combined planner goal kernel launch");
        require_success(cudaDeviceSynchronize(), "combined planner goal synchronize");
    }

    require_success(
        cudaMemcpy(
            scores.lower_bounds.data(),
            runtime_buffers.planner_lower_bounds.ptr,
            sizeof(int) * scores.lower_bounds.size(),
            cudaMemcpyDeviceToHost),
        "cudaMemcpy planner lower bounds");
    LORR_PROFILE_ADD("combined.cuda.d2h_ints", static_cast<std::int64_t>(scores.lower_bounds.size()));
    return scores;
}

PlannerPathBatch batch_plan_static_paths(
    const SharedEnvironment& env,
    const std::vector<int>& agent_locations,
    const std::vector<int>& goal_locations,
    const std::vector<int>& agent_goal_indices)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    LORR_PROFILE_SCOPE("combined.cuda.batch_plan_static_paths");
    require_device();

    PlannerPathBatch batch;
    batch.num_agents = agent_locations.size();
    batch.num_goals = goal_locations.size();
    profile_cuda_batch_shape(
        "static_paths",
        batch.num_agents,
        batch.num_goals,
        0,
        env.map.size(),
        saturated_product(batch.num_agents, 2),
        saturated_product(batch.num_goals, env.map.size()));
    if (batch.num_agents == 0 || batch.num_goals == 0)
        return batch;

    if (agent_goal_indices.size() != batch.num_agents)
    {
        throw std::runtime_error("planner path batching requires one goal index per agent");
    }

    const std::size_t planner_matrix = batch.num_goals * env.map.size();
    batch.exact_distances.resize(batch.num_agents, CUDA_PATH_INF);
    batch.next_locations.resize(batch.num_agents, -1);
    if (distance_matrix_exceeds_budget(
            batch.num_goals,
            env.map.size(),
            3,
            "static_planner_paths"))
    {
        return batch;
    }

    upload_map_if_needed(env);
    if (try_get_cached_path_batch_unlocked(
            cached_static_path_batches,
            agent_locations,
            goal_locations,
            agent_goal_indices,
            resident_map_cells,
            resident_map_hash,
            0,
            0,
            batch))
    {
        LORR_PROFILE_COUNT("combined.cuda.static_planner_cache_hits");
        return batch;
    }
    LORR_PROFILE_COUNT("combined.cuda.static_planner_cache_misses");

    ensure_capacity(
        runtime_buffers.planner_agent_locations,
        agent_locations.size(),
        "cudaMalloc planner agent locations");
    ensure_capacity(
        runtime_buffers.planner_goal_locations,
        goal_locations.size(),
        "cudaMalloc planner goal locations");
    ensure_capacity(
        runtime_buffers.planner_agent_goal_indices,
        agent_goal_indices.size(),
        "cudaMalloc planner goal indices");
    ensure_capacity(
        runtime_buffers.planner_distances,
        planner_matrix,
        "cudaMalloc planner distances");
    ensure_capacity(
        runtime_buffers.planner_frontier_current,
        planner_matrix,
        "cudaMalloc planner frontier current");
    ensure_capacity(
        runtime_buffers.planner_frontier_next,
        planner_matrix,
        "cudaMalloc planner frontier next");
    ensure_capacity(
        runtime_buffers.planner_lower_bounds,
        batch.num_agents,
        "cudaMalloc planner agent distances");
    ensure_capacity(
        runtime_buffers.planner_next_locations,
        batch.num_agents,
        "cudaMalloc planner next locations");
    ensure_capacity(
        runtime_buffers.planner_frontier_count,
        1,
        "cudaMalloc planner frontier count");

    require_success(
        cudaMemcpy(
            runtime_buffers.planner_agent_locations.ptr,
            agent_locations.data(),
            sizeof(int) * agent_locations.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy planner batched agent locations");
    require_success(
        cudaMemcpy(
            runtime_buffers.planner_goal_locations.ptr,
            goal_locations.data(),
            sizeof(int) * goal_locations.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy planner batched goal locations");
    require_success(
        cudaMemcpy(
            runtime_buffers.planner_agent_goal_indices.ptr,
            agent_goal_indices.data(),
            sizeof(int) * agent_goal_indices.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy planner batched goal indices");
    LORR_PROFILE_ADD(
        "combined.cuda.h2d_ints",
        static_cast<std::int64_t>(
            agent_locations.size() + goal_locations.size() + agent_goal_indices.size()));

    {
        LORR_PROFILE_SCOPE("combined.cuda.static_path_frontier_init");
        launch_combined_track_batched_bfs_frontier_init_kernel(
            runtime_buffers.map_cells.ptr,
            runtime_buffers.planner_goal_locations.ptr,
            static_cast<int>(batch.num_goals),
            static_cast<int>(env.map.size()),
            runtime_buffers.planner_distances.ptr,
            runtime_buffers.planner_frontier_current.ptr);
        require_success(cudaGetLastError(), "combined static path frontier init launch");
        require_success(cudaDeviceSynchronize(), "combined static path frontier init synchronize");
    }

    int frontier_size = static_cast<int>(batch.num_goals);
    int frontier_iterations = 0;
    std::size_t frontier_item_sum = 0;
    int frontier_peak = frontier_size;
    int* frontier_current = runtime_buffers.planner_frontier_current.ptr;
    int* frontier_next = runtime_buffers.planner_frontier_next.ptr;
    while (frontier_size > 0)
    {
        require_success(
            cudaMemset(runtime_buffers.planner_frontier_count.ptr, 0, sizeof(int)),
            "cudaMemset planner frontier count");

        {
            LORR_PROFILE_SCOPE("combined.cuda.static_path_frontier_expand");
            launch_combined_track_batched_bfs_expand_kernel(
                runtime_buffers.map_cells.ptr,
                env.rows,
                env.cols,
                frontier_current,
                frontier_size,
                static_cast<int>(env.map.size()),
                runtime_buffers.planner_distances.ptr,
                frontier_next,
                runtime_buffers.planner_frontier_count.ptr);
            require_success(cudaGetLastError(), "combined static path frontier expand launch");
            require_success(
                cudaDeviceSynchronize(), "combined static path frontier expand synchronize");
        }

        int next_frontier_size = 0;
        require_success(
            cudaMemcpy(
                &next_frontier_size,
                runtime_buffers.planner_frontier_count.ptr,
                sizeof(int),
                cudaMemcpyDeviceToHost),
            "cudaMemcpy planner frontier count");
        LORR_PROFILE_COUNT("combined.cuda.static_path_frontier_iters");
        LORR_PROFILE_ADD("combined.cuda.static_path_frontier_items", frontier_size);
        frontier_iterations += 1;
        frontier_item_sum += static_cast<std::size_t>(frontier_size);
        frontier_size = next_frontier_size;
        frontier_peak = std::max(frontier_peak, frontier_size);
        std::swap(frontier_current, frontier_next);
    }
    LORR_PROFILE_ADD(
        "combined.cuda.batch.static_paths.frontier_iterations",
        frontier_iterations);
    LORR_PROFILE_ADD(
        "combined.cuda.batch.static_paths.frontier_items",
        profile_size_value(frontier_item_sum));
    LORR_PROFILE_ADD(
        "combined.cuda.batch.static_paths.frontier_peak",
        frontier_peak);

    {
        LORR_PROFILE_SCOPE("combined.cuda.static_path_extract");
        launch_combined_track_extract_planner_paths_kernel(
            runtime_buffers.map_cells.ptr,
            env.rows,
            env.cols,
            runtime_buffers.planner_agent_locations.ptr,
            runtime_buffers.planner_agent_goal_indices.ptr,
            static_cast<int>(batch.num_agents),
            static_cast<int>(env.map.size()),
            runtime_buffers.planner_distances.ptr,
            runtime_buffers.planner_lower_bounds.ptr,
            runtime_buffers.planner_next_locations.ptr);
        require_success(cudaGetLastError(), "combined static path extract launch");
        require_success(cudaDeviceSynchronize(), "combined static path extract synchronize");
    }

    require_success(
        cudaMemcpy(
            batch.exact_distances.data(),
            runtime_buffers.planner_lower_bounds.ptr,
            sizeof(int) * batch.exact_distances.size(),
            cudaMemcpyDeviceToHost),
        "cudaMemcpy planner exact distances");
    require_success(
        cudaMemcpy(
            batch.next_locations.data(),
            runtime_buffers.planner_next_locations.ptr,
            sizeof(int) * batch.next_locations.size(),
            cudaMemcpyDeviceToHost),
        "cudaMemcpy planner next locations");
    LORR_PROFILE_ADD(
        "combined.cuda.d2h_ints",
        static_cast<std::int64_t>(
            batch.exact_distances.size() + batch.next_locations.size() + 1));
    remember_path_batch_unlocked(
        cached_static_path_batches,
        agent_locations,
        goal_locations,
        agent_goal_indices,
        batch,
        resident_map_cells,
        resident_map_hash,
        0,
        0);
    return batch;
}

PlannerPathBatch batch_plan_guided_paths(
    const SharedEnvironment& env,
    const std::vector<int>& agent_locations,
    const std::vector<int>& goal_locations,
    const std::vector<int>& agent_goal_indices)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    LORR_PROFILE_SCOPE("combined.cuda.batch_plan_guided_paths");
    cuda_debug_marker("batch_plan_guided_paths.begin");
    require_device();

    PlannerPathBatch batch;
    batch.num_agents = agent_locations.size();
    batch.num_goals = goal_locations.size();
    profile_cuda_batch_shape(
        "guided_paths",
        batch.num_agents,
        batch.num_goals,
        0,
        env.map.size(),
        saturated_product(batch.num_agents, 2),
        saturated_product(batch.num_goals, env.map.size()));
    if (batch.num_agents == 0 || batch.num_goals == 0)
        return batch;

    if (agent_goal_indices.size() != batch.num_agents)
    {
        throw std::runtime_error("guided planner batching requires one goal index per agent");
    }

    upload_map_if_needed(env);
    cuda_debug_marker("batch_plan_guided_paths.after_upload_map");
    upload_guidance_if_needed(env);
    cuda_debug_marker("batch_plan_guided_paths.after_upload_guidance");

    if (try_get_cached_guided_path_batch_unlocked(
            agent_locations,
            goal_locations,
            agent_goal_indices,
            resident_map_cells,
            resident_map_hash,
            resident_guidance_penalty_count,
            resident_guidance_hash,
            batch))
    {
        LORR_PROFILE_COUNT("combined.cuda.guided_planner_cache_hits");
        cuda_debug_marker("batch_plan_guided_paths.cache_hit");
        return batch;
    }
    LORR_PROFILE_COUNT("combined.cuda.guided_planner_cache_misses");

    const std::size_t distance_matrix = batch.num_goals * env.map.size();
    batch.exact_distances.resize(batch.num_agents, CUDA_PATH_INF);
    batch.next_locations.resize(batch.num_agents, -1);
    if (distance_matrix_exceeds_budget(
            batch.num_goals,
            env.map.size(),
            2,
            "guided_planner_paths"))
    {
        cuda_debug_marker("batch_plan_guided_paths.skip_distance_matrix_budget");
        return batch;
    }

    ensure_capacity(
        runtime_buffers.planner_agent_locations,
        agent_locations.size(),
        "cudaMalloc guided planner agent locations");
    ensure_capacity(
        runtime_buffers.planner_goal_locations,
        goal_locations.size(),
        "cudaMalloc guided planner goal locations");
    ensure_capacity(
        runtime_buffers.planner_agent_goal_indices,
        agent_goal_indices.size(),
        "cudaMalloc guided planner goal indices");
    ensure_capacity(
        runtime_buffers.planner_distances,
        distance_matrix,
        "cudaMalloc guided planner dist prev");
    ensure_capacity(
        runtime_buffers.planner_frontier_current,
        distance_matrix,
        "cudaMalloc guided planner dist next");
    ensure_capacity(
        runtime_buffers.planner_lower_bounds,
        batch.num_agents,
        "cudaMalloc guided planner distances");
    ensure_capacity(
        runtime_buffers.planner_next_locations,
        batch.num_agents,
        "cudaMalloc guided planner next locations");
    ensure_capacity(
        runtime_buffers.planner_frontier_count,
        2,
        "cudaMalloc guided planner changed flag");

    require_success(
        cudaMemcpy(
            runtime_buffers.planner_agent_locations.ptr,
            agent_locations.data(),
            sizeof(int) * agent_locations.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy guided planner agent locations");
    require_success(
        cudaMemcpy(
            runtime_buffers.planner_goal_locations.ptr,
            goal_locations.data(),
            sizeof(int) * goal_locations.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy guided planner goal locations");
    require_success(
        cudaMemcpy(
            runtime_buffers.planner_agent_goal_indices.ptr,
            agent_goal_indices.data(),
            sizeof(int) * agent_goal_indices.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy guided planner goal indices");
    LORR_PROFILE_ADD(
        "combined.cuda.h2d_ints",
        static_cast<std::int64_t>(
            agent_locations.size() + goal_locations.size() + agent_goal_indices.size()));

    {
        LORR_PROFILE_SCOPE("combined.cuda.guided_planner_init");
        cuda_debug_marker("batch_plan_guided_paths.before_init_kernel");
        launch_combined_track_guided_scheduler_init_kernel(
            runtime_buffers.map_cells.ptr,
            runtime_buffers.planner_goal_locations.ptr,
            static_cast<int>(batch.num_goals),
            static_cast<int>(env.map.size()),
            runtime_buffers.planner_distances.ptr);
        require_success(cudaGetLastError(), "guided planner init launch");
        require_success(cudaDeviceSynchronize(), "guided planner init synchronize");
        cuda_debug_marker("batch_plan_guided_paths.after_init_kernel");
    }

    int* dist_prev = runtime_buffers.planner_distances.ptr;
    int* dist_next = runtime_buffers.planner_frontier_current.ptr;
    {
        LORR_PROFILE_SCOPE("combined.cuda.guided_planner_relax");
        cuda_debug_marker("batch_plan_guided_paths.before_relax");
        run_guided_relaxation(
            env,
            static_cast<int>(batch.num_goals),
            static_cast<int>(env.map.size()),
            dist_prev,
            dist_next);
        cuda_debug_marker("batch_plan_guided_paths.after_relax");
    }

    {
        LORR_PROFILE_SCOPE("combined.cuda.guided_planner_extract");
        cuda_debug_marker("batch_plan_guided_paths.before_extract");
        launch_combined_track_guided_planner_extract_kernel(
            runtime_buffers.map_cells.ptr,
            runtime_buffers.guidance_directional_penalties.ptr,
            env.rows,
            env.cols,
            runtime_buffers.planner_agent_locations.ptr,
            runtime_buffers.planner_agent_goal_indices.ptr,
            static_cast<int>(batch.num_agents),
            static_cast<int>(env.map.size()),
            dist_prev,
            runtime_buffers.planner_lower_bounds.ptr,
            runtime_buffers.planner_next_locations.ptr);
        require_success(cudaGetLastError(), "guided planner extract launch");
        require_success(cudaDeviceSynchronize(), "guided planner extract synchronize");
        cuda_debug_marker("batch_plan_guided_paths.after_extract");
    }

    require_success(
        cudaMemcpy(
            batch.exact_distances.data(),
            runtime_buffers.planner_lower_bounds.ptr,
            sizeof(int) * batch.exact_distances.size(),
            cudaMemcpyDeviceToHost),
        "cudaMemcpy guided planner distances");
    require_success(
        cudaMemcpy(
            batch.next_locations.data(),
            runtime_buffers.planner_next_locations.ptr,
            sizeof(int) * batch.next_locations.size(),
            cudaMemcpyDeviceToHost),
        "cudaMemcpy guided planner next locations");
    LORR_PROFILE_ADD(
        "combined.cuda.d2h_ints",
        static_cast<std::int64_t>(
            batch.exact_distances.size() + batch.next_locations.size() + 1));

    remember_guided_path_batch_unlocked(
        agent_locations, goal_locations, agent_goal_indices, batch);
    cuda_debug_marker("batch_plan_guided_paths.complete");
    return batch;
}

FinalLegRepairProposalScores batch_score_final_leg_repair_proposals(
    const SharedEnvironment& env,
    const std::vector<int>& current_locations,
    const std::vector<int>& target_locations,
    const std::vector<int>& proposal_next_locations,
    const std::vector<int>& proposal_candidate_indices,
    int local_window_radius)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    LORR_PROFILE_SCOPE("combined.cuda.batch_score_final_leg_repair_proposals");
    cuda_debug_marker("batch_score_final_leg_repair_proposals.begin");
    require_device();

    FinalLegRepairProposalScores scores;
    scores.num_candidates = current_locations.size();
    scores.num_proposals = proposal_next_locations.size();
    profile_cuda_batch_shape(
        "final_leg_repair_proposals",
        scores.num_candidates,
        0,
        0,
        env.map.size(),
        saturated_product(scores.num_proposals, 2),
        scores.num_proposals);

    if (target_locations.size() != scores.num_candidates)
    {
        throw std::runtime_error(
            "final-leg repair scoring requires one target per candidate");
    }
    if (proposal_candidate_indices.size() != scores.num_proposals)
    {
        throw std::runtime_error(
            "final-leg repair scoring requires one candidate index per proposal");
    }

    scores.scores.assign(scores.num_proposals, INT_MIN / 4);
    scores.distance_deltas.assign(scores.num_proposals, 0);
    if (scores.num_candidates == 0 || scores.num_proposals == 0)
        return scores;

    upload_map_if_needed(env);
    cuda_debug_marker("batch_score_final_leg_repair_proposals.after_upload_map");

    ensure_capacity(
        runtime_buffers.repair_current_locations,
        current_locations.size(),
        "cudaMalloc repair current locations");
    ensure_capacity(
        runtime_buffers.repair_target_locations,
        target_locations.size(),
        "cudaMalloc repair target locations");
    ensure_capacity(
        runtime_buffers.repair_proposal_next_locations,
        proposal_next_locations.size(),
        "cudaMalloc repair proposal next locations");
    ensure_capacity(
        runtime_buffers.repair_proposal_candidate_indices,
        proposal_candidate_indices.size(),
        "cudaMalloc repair proposal candidate indices");
    ensure_capacity(
        runtime_buffers.repair_scores,
        scores.scores.size(),
        "cudaMalloc repair proposal scores");
    ensure_capacity(
        runtime_buffers.repair_distance_deltas,
        scores.distance_deltas.size(),
        "cudaMalloc repair proposal distance deltas");

    require_success(
        cudaMemcpy(
            runtime_buffers.repair_current_locations.ptr,
            current_locations.data(),
            sizeof(int) * current_locations.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy repair current locations");
    require_success(
        cudaMemcpy(
            runtime_buffers.repair_target_locations.ptr,
            target_locations.data(),
            sizeof(int) * target_locations.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy repair target locations");
    require_success(
        cudaMemcpy(
            runtime_buffers.repair_proposal_next_locations.ptr,
            proposal_next_locations.data(),
            sizeof(int) * proposal_next_locations.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy repair proposal next locations");
    require_success(
        cudaMemcpy(
            runtime_buffers.repair_proposal_candidate_indices.ptr,
            proposal_candidate_indices.data(),
            sizeof(int) * proposal_candidate_indices.size(),
            cudaMemcpyHostToDevice),
        "cudaMemcpy repair proposal candidate indices");
    LORR_PROFILE_ADD(
        "combined.cuda.h2d_ints",
        static_cast<std::int64_t>(
            current_locations.size() + target_locations.size() +
            proposal_next_locations.size() + proposal_candidate_indices.size()));

    {
        LORR_PROFILE_SCOPE("combined.cuda.final_leg_repair_score_kernel");
        cuda_debug_marker("batch_score_final_leg_repair_proposals.before_kernel");
        launch_combined_track_final_leg_repair_score_kernel(
            runtime_buffers.map_cells.ptr,
            env.rows,
            env.cols,
            runtime_buffers.repair_current_locations.ptr,
            runtime_buffers.repair_target_locations.ptr,
            static_cast<int>(scores.num_candidates),
            runtime_buffers.repair_proposal_next_locations.ptr,
            runtime_buffers.repair_proposal_candidate_indices.ptr,
            static_cast<int>(scores.num_proposals),
            local_window_radius,
            runtime_buffers.repair_scores.ptr,
            runtime_buffers.repair_distance_deltas.ptr);
        require_success(cudaGetLastError(), "final-leg repair scoring launch");
        require_success(
            cudaDeviceSynchronize(),
            "final-leg repair scoring synchronize");
        cuda_debug_marker("batch_score_final_leg_repair_proposals.after_kernel");
    }

    require_success(
        cudaMemcpy(
            scores.scores.data(),
            runtime_buffers.repair_scores.ptr,
            sizeof(int) * scores.scores.size(),
            cudaMemcpyDeviceToHost),
        "cudaMemcpy repair proposal scores");
    require_success(
        cudaMemcpy(
            scores.distance_deltas.data(),
            runtime_buffers.repair_distance_deltas.ptr,
            sizeof(int) * scores.distance_deltas.size(),
            cudaMemcpyDeviceToHost),
        "cudaMemcpy repair proposal distance deltas");
    LORR_PROFILE_ADD(
        "combined.cuda.d2h_ints",
        static_cast<std::int64_t>(
            scores.scores.size() + scores.distance_deltas.size()));

    int valid_scores = 0;
    int positive_deltas = 0;
    for (std::size_t i = 0; i < scores.scores.size(); ++i)
    {
        if (scores.scores[i] > INT_MIN / 8)
            valid_scores += 1;
        if (scores.distance_deltas[i] > 0)
            positive_deltas += 1;
    }
    LORR_PROFILE_ADD(
        "combined.cuda.final_leg_repair_candidates",
        static_cast<std::int64_t>(scores.num_candidates));
    LORR_PROFILE_ADD(
        "combined.cuda.final_leg_repair_proposals",
        static_cast<std::int64_t>(scores.num_proposals));
    LORR_PROFILE_ADD(
        "combined.cuda.final_leg_repair_valid_scores",
        valid_scores);
    LORR_PROFILE_ADD(
        "combined.cuda.final_leg_repair_positive_deltas",
        positive_deltas);
    cuda_debug_marker("batch_score_final_leg_repair_proposals.complete");
    return scores;
}

bool get_cached_guided_path_batch(
    const std::vector<int>& agent_locations,
    const std::vector<int>& goal_locations,
    const std::vector<int>& agent_goal_indices,
    PlannerPathBatch& batch)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    if (resident_map_cells == 0 || resident_guidance_penalty_count == 0)
        return false;
    return try_get_cached_guided_path_batch_unlocked(
        agent_locations,
        goal_locations,
        agent_goal_indices,
        resident_map_cells,
        resident_map_hash,
        resident_guidance_penalty_count,
        resident_guidance_hash,
        batch);
}

RelaxDiagnostics take_relax_diagnostics_delta()
{
    RelaxDiagnostics diagnostics;
    diagnostics.fused_chunks = relax_diagnostics_totals.fused_chunks.exchange(0);
    diagnostics.fallback_chunks = relax_diagnostics_totals.fallback_chunks.exchange(0);
    diagnostics.fused_kernel_launches =
        relax_diagnostics_totals.fused_kernel_launches.exchange(0);
    diagnostics.fallback_kernel_launches =
        relax_diagnostics_totals.fallback_kernel_launches.exchange(0);
    diagnostics.fused_target_batch_hits =
        relax_diagnostics_totals.fused_target_batch_hits.exchange(0);
    diagnostics.fused_target_batch_sum =
        relax_diagnostics_totals.fused_target_batch_sum.exchange(0);
    diagnostics.fused_target_batch_max =
        relax_diagnostics_totals.fused_target_batch_max.exchange(0);
    return diagnostics;
}

void score_planner_frontier(const SharedEnvironment& env, int time_limit, int min_plan_steps)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    LORR_PROFILE_SCOPE("combined.cuda.score_planner_frontier");
    cuda_debug_marker("score_planner_frontier.begin");
    require_device();
    if (time_limit <= 0)
        return;

    std::vector<int> agent_locations;
    std::vector<int> goal_locations;
    std::vector<int> agent_goal_indices;
    std::unordered_map<int, int> goal_to_index;

    agent_locations.reserve(env.num_of_agents);
    goal_locations.reserve(env.num_of_agents);
    agent_goal_indices.reserve(env.num_of_agents);
    goal_to_index.reserve(env.num_of_agents);

    for (int agent_id = 0; agent_id < env.num_of_agents; ++agent_id)
    {
        if (agent_id >= static_cast<int>(env.goal_locations.size()) ||
            env.goal_locations[agent_id].empty())
        {
            continue;
        }

        const int goal_location = env.goal_locations[agent_id].front().first;
        auto [it, inserted] =
            goal_to_index.emplace(goal_location, static_cast<int>(goal_locations.size()));
        if (inserted)
        {
            goal_locations.push_back(goal_location);
        }
        agent_locations.push_back(env.curr_states.at(agent_id).location);
        agent_goal_indices.push_back(it->second);
    }

    LORR_PROFILE_ADD(
        "combined.cuda.score_planner_frontier_agents",
        static_cast<std::int64_t>(agent_locations.size()));
    LORR_PROFILE_ADD(
        "combined.cuda.score_planner_frontier_unique_goals",
        static_cast<std::int64_t>(goal_locations.size()));
    if (agent_locations.empty() || goal_locations.empty())
        return;

    PlannerPathBatch cached_batch;
    if (get_cached_guided_path_batch(agent_locations, goal_locations, agent_goal_indices, cached_batch))
    {
        LORR_PROFILE_COUNT("combined.cuda.score_planner_frontier_cache_hits");
        cuda_debug_marker("score_planner_frontier.cache_hit");
        return;
    }

    LORR_PROFILE_COUNT("combined.cuda.score_planner_frontier_cache_misses");
    (void) min_plan_steps;
    cuda_debug_marker("score_planner_frontier.before_batch");
    (void) batch_plan_guided_paths(env, agent_locations, goal_locations, agent_goal_indices);
    cuda_debug_marker("score_planner_frontier.after_batch");
}

void score_executor_frontier(const SharedEnvironment& env, int window_size)
{
    std::lock_guard<std::recursive_mutex> lock(runtime_mutex);
    LORR_PROFILE_SCOPE("combined.cuda.score_executor_frontier_noop");
    require_device();
    launch_noop(make_config(env, std::max(1, window_size)));
}

} // namespace CombinedTrackCuda

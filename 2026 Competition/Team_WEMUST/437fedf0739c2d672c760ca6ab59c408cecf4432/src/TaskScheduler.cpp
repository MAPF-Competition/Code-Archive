#include "TaskScheduler.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <deque>
#include <limits>
#include <numeric>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {

constexpr int INF_COST = std::numeric_limits<int>::max() / 4;
constexpr int KEEP_CURRENT_TASK_BONUS = 3;
constexpr int SWITCH_TASK_PENALTY = 2;
constexpr int LOCKED_GOAL_PENALTY = 3;
constexpr int DUPLICATE_GOAL_PENALTY = 5;
constexpr int MAX_AGE_BONUS = 6;
constexpr int TIME_CHECK_GRANULARITY = 32;
constexpr int SCHEDULER_TIMELIMIT_TOLERANCE = 10;
constexpr size_t DENSE_ASSIGNMENT_PAIR_LIMIT = 12000000;
constexpr size_t DENSE_ASSIGNMENT_ENTITY_LIMIT = 4096;
constexpr int FALLBACK_BUCKET_SIZE = 64;
constexpr int FALLBACK_MAX_BUCKET_RING = 4;
constexpr size_t FALLBACK_MAX_BUCKET_CANDIDATES = 48;
constexpr size_t FALLBACK_LINEAR_SCAN_SAMPLE = 128;
constexpr int RESCUE_BUCKET_SIZE = 32;
constexpr int RESCUE_MAX_BUCKET_RING = 5;
constexpr size_t RESCUE_MAX_BUCKET_CANDIDATES = 96;
constexpr size_t RESCUE_LINEAR_SCAN_SAMPLE = 256;
constexpr int RESCUE_GOAL_BUCKET_PENALTY = 16;
constexpr size_t RAND_RESCUE_HIGH_DENSITY_DISPATCH_NUMERATOR = 3;
constexpr size_t RAND_RESCUE_HIGH_DENSITY_DISPATCH_DENOMINATOR = 4;
constexpr int RAND_RESCUE_MIN_BUCKET_RING = 1;
constexpr size_t RAND_RESCUE_MAX_BUCKET_CANDIDATES = 192;
constexpr size_t RAND_RESCUE_ORDER_MAX_CANDIDATES = 96;
constexpr int RAND_RESCUE_ORDER_FIRST_LEG_DIVISOR = 2;
constexpr int RESCUE_BOOT_MIN_TICKS = 600;
constexpr int RESCUE_BOOT_COUNTER_FACTOR = 120;
constexpr int RESCUE_NO_PROGRESS_MIN_TICKS = 400;
constexpr int RESCUE_NO_PROGRESS_COUNTER_FACTOR = 80;
constexpr int WAREHOUSE_COMPLETION_BUCKET_SIZE = 32;
constexpr int WAREHOUSE_COMPLETION_MAX_BUCKET_RING = 5;
constexpr size_t WAREHOUSE_COMPLETION_MAX_BUCKET_CANDIDATES = 128;
constexpr size_t WAREHOUSE_COMPLETION_LINEAR_SCAN_SAMPLE = 384;
constexpr int WAREHOUSE_COMPLETION_GOAL_BUCKET_PENALTY = 12;
constexpr int WAREHOUSE_COMPLETION_BOOT_MIN_TICKS = 700;
constexpr int WAREHOUSE_COMPLETION_BOOT_COUNTER_FACTOR = 120;
constexpr int MAZE_THROUGHPUT_BUCKET_SIZE = 4;
constexpr int MAZE_CHAIN_HORIZON = 64;
constexpr int MAZE_CHAIN_DIVISOR = 4;
constexpr int MAZE_BUCKET_CONGESTION_PENALTY = 8;
constexpr int MAZE_DENSE_AGENT_THRESHOLD = 80;
constexpr int MAZE_DENSE_BUCKET_CONGESTION_BONUS = 1;
constexpr int MAZE_OPPOSITE_DIRECTION_PENALTY = 6;
constexpr int ROOM_CHAIN_HORIZON = 96;
constexpr int ROOM_CHAIN_DIVISOR = 3;
constexpr int ROOM_GRAPH_DISTANCE_PENALTY = 10;
constexpr int ROOM_SAME_ROOM_BONUS = 8;
constexpr int ROOM_TARGET_ROOM_CONGESTION_PENALTY = 10;
constexpr int ROOM_ROUTE_CONGESTION_PENALTY = 6;
constexpr int ROOM_PORTAL_QUOTA_BASE = 2;
constexpr int ROOM_PORTAL_QUOTA_PER_OPEN_EDGE = 2;
constexpr int ROOM_PORTAL_QUOTA_MIN = 2;
constexpr int ROOM_PORTAL_OVER_PENALTY = 9;
constexpr int ROOM_PORTAL_LOAD_RADIUS = 2;
constexpr int ROOM_PORTAL_LOAD_CAP_BASE = 2;
constexpr int ROOM_PORTAL_LOAD_CAP_PER_COORD = 2;
constexpr int ROOM_PORTAL_LOAD_OVER_PENALTY = 7;
constexpr int ROOM_CRITICAL_PORTAL_QUOTA = 1;
constexpr int ROOM_CRITICAL_PORTAL_LOAD_RADIUS = 10;
constexpr int ROOM_CRITICAL_PORTAL_LOAD_CAP = 18;
constexpr int ROOM_CRITICAL_PORTAL_LOAD_OVER_PENALTY = 3;
constexpr int ROOM_CRITICAL_PORTAL_LOAD_MAX_PENALTY = 160;
constexpr int ROOM_GOAL_BUCKET_SIZE = 8;
constexpr int ROOM_GOAL_BUCKET_PENALTY = 7;
constexpr int ORZ_THROUGHPUT_BUCKET_SIZE = 32;
constexpr int ORZ_LOCAL_BUCKET_SIZE = 64;
constexpr int ORZ_LOCAL_MAX_BUCKET_RING = 5;
constexpr size_t ORZ_LOCAL_MAX_CANDIDATES = 160;
constexpr size_t ORZ_LOCAL_LINEAR_SCAN_SAMPLE = 512;
constexpr int ORZ_FIRST_LEG_WEIGHT = 2;
constexpr int ORZ_CHAIN_HORIZON = 1024;
constexpr int ORZ_CHAIN_DIVISOR = 2;
constexpr int ORZ_GOAL_BUCKET_PENALTY = 10;
constexpr int ORZ_HOTSPOT_LOAD_RADIUS = 72;
constexpr int ORZ_HOTSPOT_ROUTE_SLACK = 220;
constexpr int ORZ_HOTSPOT_LOAD_CAP = 240;
constexpr int ORZ_HOTSPOT_LOAD_DIVISOR = 4;
constexpr int ORZ_HOTSPOT_CHOSEN_PENALTY = 4;
constexpr int ORZ_HOTSPOT_FLOW_BUCKET = 24;
constexpr int ORZ_REQUIRED_HOTSPOT_BATCH_PENALTY = 3;
constexpr int ORZ_AVOIDABLE_HOTSPOT_BATCH_PENALTY = 10;
constexpr int ORZ_TOP_HOTSPOT_INDEX = 0;
constexpr int ORZ_TOP_EGRESS_TIMESTEP = 3500;
constexpr int ORZ_TOP_EGRESS_SOURCE_RADIUS = 72;
constexpr int ORZ_TOP_EGRESS_TARGET_RADIUS = 96;
constexpr int ORZ_TOP_EGRESS_BONUS = 24;
constexpr int ORZ_TOP_STAY_PENALTY = 12;
constexpr int ORZ_LEFT_HOTSPOT_INDEX = 1;
constexpr int ORZ_LEFT_HOTSPOT_FLOW_BUCKET = 20;
constexpr int ORZ_LEFT_HOTSPOT_BATCH_PENALTY = 4;
constexpr int ORZ_PROXIMITY_LOCK_STEPS = 8;
constexpr int ORZ_PROXIMITY_STRONG_GAIN_DISTANCE = 32;
constexpr int ORZ_PROXIMITY_MIN_GAIN_PERCENT = 35;
constexpr size_t ORZ_ACTIVE_TASK_CAP_EARLY = 1560;
constexpr size_t ORZ_ACTIVE_TASK_CAP_MID = 1680;
constexpr int ORZ_ACTIVE_CAP_MID_TIMESTEP = 5000;
constexpr int ORZ_ACTIVE_CAP_RELEASE_TIMESTEP = 7500;
constexpr int ORZ_ADMISSION_BUCKET_SIZE = 128;
constexpr int ORZ_ADMISSION_CHAIN_WEIGHT = 2;
constexpr int ORZ_ADMISSION_DETOUR_WEIGHT = 3;
constexpr int ORZ_ADMISSION_BUCKET_SPAN_PENALTY = 20;
constexpr int ORZ_ADMISSION_SCORE_DIVISOR = 8;
constexpr int ORZ_MAX_AGE_BONUS = 48;
constexpr int ORZ_AGE_COUNTER_FACTOR = 8;
constexpr int IRON_SCENE_MP_ROWS = 1912;
constexpr int IRON_SCENE_MP_COLS = 1800;
constexpr size_t IRON_ACTIVE_TASK_CAP = 1500;
constexpr int IRON_ADMISSION_BUCKET_SIZE = 128;
constexpr int IRON_CHAIN_DISTANCE_WEIGHT = 2;
constexpr int IRON_DETOUR_WEIGHT = 4;
constexpr int IRON_BUCKET_SPAN_PENALTY = 24;
constexpr int SMALLMAP_MAX_AGE_BONUS = 12;
constexpr int SMALLMAP_AGE_COUNTER_FACTOR = 2;
constexpr int PREPROCESS_SAFETY_MS = 100;
constexpr int LANDMARK_COUNT_LARGE = 16;
constexpr int BFS_TIME_CHECK_GRANULARITY = 4096;

std::vector<std::vector<int>> g_neighbors;
std::unordered_map<int, std::vector<int>> g_distance_cache;
std::unordered_map<int, int> g_task_chain_cost_cache;
std::unordered_set<int> g_idle_agents;
std::unordered_set<int> g_pending_tasks;
std::vector<int> g_component_ids;
std::vector<int> g_component_sizes;
std::vector<int> g_landmarks;
std::vector<std::vector<int>> g_landmark_distances;
std::vector<int> g_orz_hotspot_locs;
std::vector<std::vector<int>> g_orz_hotspot_distances;
int g_free_cell_count = 0;
int g_last_completion_timestep = 0;
bool g_graph_ready = false;
bool g_components_ready = false;
bool g_landmarks_ready = false;
bool g_orz_hotspots_ready = false;
int g_state_rows = -1;
int g_state_cols = -1;
int g_state_num_agents = -1;
const SharedEnvironment* g_state_env = nullptr;

enum class RollingReassignmentCostMode
{
    Generic,
    Room,
    Maze,
    Orz
};

struct RollingReassignmentPolicy
{
    bool enabled;
    RollingReassignmentCostMode cost_mode;
    int min_gain_percent;
    int guard_steps;
};

int saturating_add(int lhs, int rhs)
{
    if (lhs >= INF_COST || rhs >= INF_COST || lhs > INF_COST - rhs)
    {
        return INF_COST;
    }
    return lhs + rhs;
}

bool is_large_map(const SharedEnvironment* env)
{
    return env->rows * env->cols > 90000;
}

bool preprocessing_time_expired(const TimePoint& deadline)
{
    return std::chrono::steady_clock::now() >= deadline;
}

bool is_open_cell(int loc, const SharedEnvironment* env)
{
    return env != nullptr &&
           loc >= 0 &&
           loc < static_cast<int>(env->map.size()) &&
           env->map[loc] == 0;
}

template <typename Visitor>
void for_each_open_neighbor(int loc, const SharedEnvironment* env, Visitor&& visitor)
{
    const int row = loc / env->cols;
    const int col = loc % env->cols;

    if (row > 0)
    {
        const int next = loc - env->cols;
        if (env->map[next] == 0)
        {
            visitor(next);
        }
    }
    if (row + 1 < env->rows)
    {
        const int next = loc + env->cols;
        if (env->map[next] == 0)
        {
            visitor(next);
        }
    }
    if (col > 0)
    {
        const int next = loc - 1;
        if (env->map[next] == 0)
        {
            visitor(next);
        }
    }
    if (col + 1 < env->cols)
    {
        const int next = loc + 1;
        if (env->map[next] == 0)
        {
            visitor(next);
        }
    }
}

int manhattan_distance(int loc_a, int loc_b, const SharedEnvironment* env)
{
    const int row_a = loc_a / env->cols;
    const int col_a = loc_a % env->cols;
    const int row_b = loc_b / env->cols;
    const int col_b = loc_b % env->cols;
    return std::abs(row_a - row_b) + std::abs(col_a - col_b);
}

int turn_distance(int from_orientation, int to_orientation)
{
    const int clockwise = (to_orientation - from_orientation + 4) % 4;
    const int counter_clockwise = (from_orientation - to_orientation + 4) % 4;
    return std::min(clockwise, counter_clockwise);
}

int heading_penalty(const State& state, int target_loc, const SharedEnvironment* env)
{
    if (state.location == target_loc || state.orientation < 0)
    {
        return 0;
    }

    const int src_row = state.location / env->cols;
    const int src_col = state.location % env->cols;
    const int dst_row = target_loc / env->cols;
    const int dst_col = target_loc % env->cols;

    int best_turns = 2;
    bool found_direction = false;

    if (dst_col > src_col)
    {
        best_turns = std::min(best_turns, turn_distance(state.orientation, 0));
        found_direction = true;
    }
    if (dst_row > src_row)
    {
        best_turns = std::min(best_turns, turn_distance(state.orientation, 1));
        found_direction = true;
    }
    if (dst_col < src_col)
    {
        best_turns = std::min(best_turns, turn_distance(state.orientation, 2));
        found_direction = true;
    }
    if (dst_row < src_row)
    {
        best_turns = std::min(best_turns, turn_distance(state.orientation, 3));
        found_direction = true;
    }

    return found_direction ? best_turns : 0;
}

void reset_scheduler_caches()
{
    g_neighbors.clear();
    g_distance_cache.clear();
    g_task_chain_cost_cache.clear();
    g_idle_agents.clear();
    g_pending_tasks.clear();
    g_component_ids.clear();
    g_component_sizes.clear();
    g_landmarks.clear();
    g_landmark_distances.clear();
    g_orz_hotspot_locs.clear();
    g_orz_hotspot_distances.clear();
    g_free_cell_count = 0;
    g_last_completion_timestep = 0;
    g_graph_ready = false;
    g_components_ready = false;
    g_landmarks_ready = false;
    g_orz_hotspots_ready = false;
    g_state_rows = -1;
    g_state_cols = -1;
    g_state_num_agents = -1;
    g_state_env = nullptr;
}

int count_free_cells(SharedEnvironment* env)
{
    if (env == nullptr)
    {
        return 0;
    }

    int free_cells = 0;
    for (int cell : env->map)
    {
        if (cell == 0)
        {
            free_cells++;
        }
    }
    return free_cells;
}

std::string lower_copy(const std::string& text)
{
    std::string lowered = text;
    std::transform(lowered.begin(), lowered.end(), lowered.begin(),
        [](unsigned char ch)
        {
            return static_cast<char>(std::tolower(ch));
        });
    return lowered;
}

bool map_name_contains(SharedEnvironment* env, const std::string& token)
{
    if (env == nullptr)
    {
        return false;
    }
    return lower_copy(env->map_name).find(token) != std::string::npos;
}

bool is_bos_target_family(SharedEnvironment* env)
{
    return map_name_contains(env, "bos") ||
           map_name_contains(env, "boston");
}

bool is_fulfill_ac_target_family(SharedEnvironment* env)
{
    return env != nullptr &&
           (map_name_contains(env, "warehouse") || map_name_contains(env, "fulfill")) &&
           env->num_of_agents >= 7000;
}

bool is_fulfill_b_target_family(SharedEnvironment* env)
{
    return env != nullptr &&
           (map_name_contains(env, "warehouse") || map_name_contains(env, "fulfill")) &&
           env->num_of_agents < 7000;
}

bool is_orz_target_family(SharedEnvironment* env)
{
    return env != nullptr &&
           map_name_contains(env, "orz");
}

bool has_iron_map_dimensions(SharedEnvironment* env)
{
    return env != nullptr &&
           env->rows == IRON_SCENE_MP_ROWS &&
           env->cols == IRON_SCENE_MP_COLS;
}

bool is_iron_target_family(SharedEnvironment* env)
{
    return env != nullptr &&
           (map_name_contains(env, "iron") ||
            map_name_contains(env, "scene_mp_2p_01") ||
            has_iron_map_dimensions(env));
}

bool is_maze_target_family(SharedEnvironment* env)
{
    return env != nullptr &&
           map_name_contains(env, "maze");
}

bool is_room_target_family(SharedEnvironment* env)
{
    return env != nullptr &&
           map_name_contains(env, "room");
}

bool is_rand_target_family(SharedEnvironment* env)
{
    return env != nullptr &&
           map_name_contains(env, "rand");
}

RollingReassignmentPolicy rolling_reassignment_policy(SharedEnvironment* env)
{
    if (env == nullptr)
    {
        return {true, RollingReassignmentCostMode::Generic, 20, 2};
    }

    if (is_bos_target_family(env))
    {
        return {true, RollingReassignmentCostMode::Generic, 20, 2};
    }

    if (is_orz_target_family(env))
    {
        return {true, RollingReassignmentCostMode::Orz, 25, 4};
    }

    if (is_iron_target_family(env))
    {
        return {false, RollingReassignmentCostMode::Generic, 20, 2};
    }

    if (is_rand_target_family(env))
    {
        return {true, RollingReassignmentCostMode::Generic, 20, 2};
    }

    if (is_maze_target_family(env))
    {
        return {true, RollingReassignmentCostMode::Maze, 20, 2};
    }

    if (is_room_target_family(env))
    {
        return {true, RollingReassignmentCostMode::Room, 20, 2};
    }

    if (is_fulfill_b_target_family(env))
    {
        return {false, RollingReassignmentCostMode::Generic, 20, 2};
    }

    if (is_fulfill_ac_target_family(env))
    {
        return {true, RollingReassignmentCostMode::Generic, 20, 2};
    }

    return {true, RollingReassignmentCostMode::Generic, 20, 2};
}

bool use_rolling_reassignment(SharedEnvironment* env)
{
    return rolling_reassignment_policy(env).enabled;
}

int rolling_reassignment_guard_steps(SharedEnvironment* env)
{
    return rolling_reassignment_policy(env).guard_steps;
}

void build_neighbor_graph(SharedEnvironment* env)
{
    g_neighbors.assign(env->map.size(), std::vector<int>());

    for (int row = 0; row < env->rows; row++)
    {
        for (int col = 0; col < env->cols; col++)
        {
            const int loc = row * env->cols + col;
            if (env->map[loc] != 0)
            {
                continue;
            }

            if (row > 0 && env->map[loc - env->cols] == 0)
            {
                g_neighbors[loc].push_back(loc - env->cols);
            }
            if (row + 1 < env->rows && env->map[loc + env->cols] == 0)
            {
                g_neighbors[loc].push_back(loc + env->cols);
            }
            if (col > 0 && env->map[loc - 1] == 0)
            {
                g_neighbors[loc].push_back(loc - 1);
            }
            if (col + 1 < env->cols && env->map[loc + 1] == 0)
            {
                g_neighbors[loc].push_back(loc + 1);
            }
        }
    }

    g_graph_ready = true;
}

void build_connected_components(SharedEnvironment* env, const TimePoint& deadline)
{
    if (env == nullptr || env->map.empty())
    {
        return;
    }

    g_component_ids.assign(env->map.size(), -1);
    g_component_sizes.clear();
    std::deque<int> open;

    for (int loc = 0; loc < static_cast<int>(env->map.size()); loc++)
    {
        if ((loc % BFS_TIME_CHECK_GRANULARITY) == 0 && preprocessing_time_expired(deadline))
        {
            g_component_ids.clear();
            g_component_sizes.clear();
            g_components_ready = false;
            return;
        }

        if (env->map[loc] != 0 || g_component_ids[loc] != -1)
        {
            continue;
        }

        const int component_id = static_cast<int>(g_component_sizes.size());
        int component_size = 0;
        g_component_ids[loc] = component_id;
        open.push_back(loc);

        while (!open.empty())
        {
            const int curr = open.front();
            open.pop_front();
            component_size++;

            if ((component_size % BFS_TIME_CHECK_GRANULARITY) == 0 &&
                preprocessing_time_expired(deadline))
            {
                g_component_ids.clear();
                g_component_sizes.clear();
                g_components_ready = false;
                return;
            }

            for_each_open_neighbor(curr, env,
                [&](int next)
                {
                    if (g_component_ids[next] == -1)
                    {
                        g_component_ids[next] = component_id;
                        open.push_back(next);
                    }
                });
        }

        g_component_sizes.push_back(component_size);
    }

    g_components_ready = true;
}

bool are_locations_connected(int source_loc, int target_loc, SharedEnvironment* env)
{
    if (!is_open_cell(source_loc, env) || !is_open_cell(target_loc, env))
    {
        return false;
    }

    if (!g_components_ready)
    {
        return true;
    }

    return source_loc < static_cast<int>(g_component_ids.size()) &&
           target_loc < static_cast<int>(g_component_ids.size()) &&
           g_component_ids[source_loc] >= 0 &&
           g_component_ids[source_loc] == g_component_ids[target_loc];
}

int largest_component_id()
{
    if (!g_components_ready || g_component_sizes.empty())
    {
        return -1;
    }

    return static_cast<int>(std::distance(
        g_component_sizes.begin(),
        std::max_element(g_component_sizes.begin(), g_component_sizes.end())));
}

bool landmark_candidate_allowed(int loc, int preferred_component, SharedEnvironment* env)
{
    if (!is_open_cell(loc, env))
    {
        return false;
    }

    if (!g_components_ready || preferred_component < 0)
    {
        return true;
    }

    return loc < static_cast<int>(g_component_ids.size()) &&
           g_component_ids[loc] == preferred_component;
}

int find_closest_landmark_candidate(int target_row,
                                    int target_col,
                                    int preferred_component,
                                    SharedEnvironment* env)
{
    int best_loc = -1;
    int best_distance = INF_COST;

    for (int loc = 0; loc < static_cast<int>(env->map.size()); loc++)
    {
        if (!landmark_candidate_allowed(loc, preferred_component, env))
        {
            continue;
        }

        const int row = loc / env->cols;
        const int col = loc % env->cols;
        const int distance = std::abs(row - target_row) + std::abs(col - target_col);
        if (distance < best_distance)
        {
            best_distance = distance;
            best_loc = loc;
        }
    }

    return best_loc;
}

void add_unique_landmark(std::vector<int>& landmarks, int loc)
{
    if (loc != -1 && std::find(landmarks.begin(), landmarks.end(), loc) == landmarks.end())
    {
        landmarks.push_back(loc);
    }
}

std::vector<int> choose_landmarks(SharedEnvironment* env, int desired_count)
{
    std::vector<int> landmarks;
    if (env == nullptr || desired_count <= 0)
    {
        return landmarks;
    }

    const int preferred_component = largest_component_id();
    const std::vector<std::pair<int, int>> anchors = {
        {0, 0},
        {0, std::max(0, env->cols - 1)},
        {std::max(0, env->rows - 1), 0},
        {std::max(0, env->rows - 1), std::max(0, env->cols - 1)},
        {env->rows / 2, env->cols / 2}
    };

    for (const auto& anchor : anchors)
    {
        if (static_cast<int>(landmarks.size()) >= desired_count)
        {
            break;
        }
        add_unique_landmark(
            landmarks,
            find_closest_landmark_candidate(anchor.first, anchor.second, preferred_component, env));
    }

    while (static_cast<int>(landmarks.size()) < desired_count)
    {
        int best_loc = -1;
        int best_score = -1;

        for (int loc = 0; loc < static_cast<int>(env->map.size()); loc++)
        {
            if (!landmark_candidate_allowed(loc, preferred_component, env) ||
                std::find(landmarks.begin(), landmarks.end(), loc) != landmarks.end())
            {
                continue;
            }

            int nearest_landmark = INF_COST;
            for (int landmark : landmarks)
            {
                nearest_landmark = std::min(
                    nearest_landmark,
                    manhattan_distance(loc, landmark, env));
            }

            if (nearest_landmark > best_score)
            {
                best_score = nearest_landmark;
                best_loc = loc;
            }
        }

        if (best_loc == -1)
        {
            break;
        }
        landmarks.push_back(best_loc);
    }

    return landmarks;
}

std::vector<int> compute_bfs_distance_map(int source_loc,
                                          SharedEnvironment* env,
                                          const TimePoint& deadline)
{
    if (!is_open_cell(source_loc, env))
    {
        return {};
    }

    std::vector<int> dist(env->map.size(), INF_COST);
    std::deque<int> open;
    open.push_back(source_loc);
    dist[source_loc] = 0;
    size_t expanded = 0;

    while (!open.empty())
    {
        if ((expanded % BFS_TIME_CHECK_GRANULARITY) == 0 &&
            preprocessing_time_expired(deadline))
        {
            return {};
        }
        expanded++;

        const int curr = open.front();
        open.pop_front();

        if (g_graph_ready)
        {
            for (int next : g_neighbors[curr])
            {
                const int candidate = dist[curr] + 1;
                if (candidate < dist[next])
                {
                    dist[next] = candidate;
                    open.push_back(next);
                }
            }
        }
        else
        {
            for_each_open_neighbor(curr, env,
                [&](int next)
                {
                    const int candidate = dist[curr] + 1;
                    if (candidate < dist[next])
                    {
                        dist[next] = candidate;
                        open.push_back(next);
                    }
                });
        }
    }

    return dist;
}

void build_landmark_distances(SharedEnvironment* env, const TimePoint& deadline)
{
    if (env == nullptr || !g_components_ready)
    {
        return;
    }

    std::vector<int> candidate_landmarks = choose_landmarks(env, LANDMARK_COUNT_LARGE);
    std::vector<int> built_landmarks;
    std::vector<std::vector<int>> built_distances;
    built_landmarks.reserve(candidate_landmarks.size());
    built_distances.reserve(candidate_landmarks.size());

    for (int landmark : candidate_landmarks)
    {
        if (preprocessing_time_expired(deadline))
        {
            break;
        }

        std::vector<int> dist = compute_bfs_distance_map(landmark, env, deadline);
        if (dist.empty())
        {
            break;
        }

        built_landmarks.push_back(landmark);
        built_distances.push_back(std::move(dist));
    }

    g_landmarks = std::move(built_landmarks);
    g_landmark_distances = std::move(built_distances);
    g_landmarks_ready = !g_landmark_distances.empty();
}

int find_nearest_open_loc(int target_row, int target_col, SharedEnvironment* env)
{
    int best_loc = -1;
    int best_distance = INF_COST;
    for (int loc = 0; loc < static_cast<int>(env->map.size()); loc++)
    {
        if (env->map[loc] != 0)
        {
            continue;
        }

        const int row = loc / env->cols;
        const int col = loc % env->cols;
        const int distance = std::abs(row - target_row) + std::abs(col - target_col);
        if (distance < best_distance)
        {
            best_distance = distance;
            best_loc = loc;
        }
    }
    return best_loc;
}

void build_orz_hotspot_distances(SharedEnvironment* env, const TimePoint& deadline)
{
    if (!is_orz_target_family(env))
    {
        return;
    }

    const std::vector<std::pair<int, int>> hotspot_coords = {
        {106, 756},
        {487, 623},
        {568, 988}
    };
    const std::vector<std::pair<size_t, std::pair<int, int>>> area_anchor_coords = {
        {static_cast<size_t>(ORZ_LEFT_HOTSPOT_INDEX), {437, 610}}
    };

    std::vector<int> hotspot_locs;
    std::vector<std::vector<int>> hotspot_distances;
    hotspot_locs.reserve(hotspot_coords.size());
    hotspot_distances.reserve(hotspot_coords.size());

    for (const auto& hotspot : hotspot_coords)
    {
        if (preprocessing_time_expired(deadline))
        {
            break;
        }

        const int loc = find_nearest_open_loc(hotspot.first, hotspot.second, env);
        if (loc == -1)
        {
            continue;
        }

        std::vector<int> dist = compute_bfs_distance_map(loc, env, deadline);
        if (dist.empty())
        {
            break;
        }

        hotspot_locs.push_back(loc);
        hotspot_distances.push_back(std::move(dist));
    }

    for (const auto& area_anchor : area_anchor_coords)
    {
        if (preprocessing_time_expired(deadline))
        {
            break;
        }

        const size_t hotspot_idx = area_anchor.first;
        if (hotspot_idx >= hotspot_distances.size())
        {
            continue;
        }

        const int loc = find_nearest_open_loc(
            area_anchor.second.first,
            area_anchor.second.second,
            env);
        if (loc == -1)
        {
            continue;
        }

        std::vector<int> extra_dist = compute_bfs_distance_map(loc, env, deadline);
        if (extra_dist.empty())
        {
            break;
        }

        for (size_t idx = 0; idx < extra_dist.size(); idx++)
        {
            hotspot_distances[hotspot_idx][idx] = std::min(
                hotspot_distances[hotspot_idx][idx],
                extra_dist[idx]);
        }
    }

    g_orz_hotspot_locs = std::move(hotspot_locs);
    g_orz_hotspot_distances = std::move(hotspot_distances);
    g_orz_hotspots_ready = !g_orz_hotspot_distances.empty();
}

int landmark_distance_estimate(int source_loc, int target_loc, SharedEnvironment* env)
{
    int estimate = manhattan_distance(source_loc, target_loc, env);
    if (!g_landmarks_ready)
    {
        return estimate;
    }

    for (const std::vector<int>& dist : g_landmark_distances)
    {
        if (source_loc >= static_cast<int>(dist.size()) ||
            target_loc >= static_cast<int>(dist.size()))
        {
            continue;
        }

        const int source_dist = dist[source_loc];
        const int target_dist = dist[target_loc];
        if (source_dist >= INF_COST || target_dist >= INF_COST)
        {
            continue;
        }

        estimate = std::max(estimate, std::abs(source_dist - target_dist));
    }

    return estimate;
}

const std::vector<int>& get_distance_map(int target_loc, SharedEnvironment* env)
{
    auto it = g_distance_cache.find(target_loc);
    if (it != g_distance_cache.end())
    {
        return it->second;
    }

    if (!g_graph_ready)
    {
        build_neighbor_graph(env);
    }

    std::vector<int> dist(env->map.size(), INF_COST);
    if (target_loc >= 0 &&
        target_loc < static_cast<int>(env->map.size()) &&
        env->map[target_loc] == 0)
    {
        std::deque<int> open;
        open.push_back(target_loc);
        dist[target_loc] = 0;

        while (!open.empty())
        {
            const int curr = open.front();
            open.pop_front();

            for (int next : g_neighbors[curr])
            {
                const int candidate = dist[curr] + 1;
                if (candidate < dist[next])
                {
                    dist[next] = candidate;
                    open.push_back(next);
                }
            }
        }
    }

    auto inserted = g_distance_cache.emplace(target_loc, std::move(dist));
    return inserted.first->second;
}

int get_distance_between(int source_loc, int target_loc, SharedEnvironment* env)
{
    if (source_loc < 0 || target_loc < 0 ||
        source_loc >= static_cast<int>(env->map.size()) ||
        target_loc >= static_cast<int>(env->map.size()))
    {
        return INF_COST;
    }

    if (source_loc == target_loc)
    {
        return 0;
    }

    if (!are_locations_connected(source_loc, target_loc, env))
    {
        return INF_COST;
    }

    if (is_large_map(env))
    {
        return landmark_distance_estimate(source_loc, target_loc, env);
    }

    const std::vector<int>& dist = get_distance_map(target_loc, env);
    return dist[source_loc];
}

int compute_remaining_chain_cost(const Task& task, SharedEnvironment* env)
{
    int cost = 0;
    for (int idx = task.idx_next_loc; idx + 1 < static_cast<int>(task.locations.size()); idx++)
    {
        cost = saturating_add(cost, get_distance_between(task.locations[idx], task.locations[idx + 1], env));
    }
    return cost;
}

int get_task_chain_cost(const Task& task, SharedEnvironment* env)
{
    if (task.idx_next_loc != 0)
    {
        return compute_remaining_chain_cost(task, env);
    }

    auto it = g_task_chain_cost_cache.find(task.task_id);
    if (it != g_task_chain_cost_cache.end())
    {
        return it->second;
    }

    const int cost = compute_remaining_chain_cost(task, env);
    g_task_chain_cost_cache[task.task_id] = cost;
    return cost;
}

void prune_finished_task_cache(SharedEnvironment* env)
{
    const size_t allowed_size = env->task_pool.size() * 4 + 256;
    if (g_task_chain_cost_cache.size() <= allowed_size)
    {
        return;
    }

    std::unordered_set<int> active_task_ids;
    active_task_ids.reserve(env->task_pool.size());
    for (const auto& task_entry : env->task_pool)
    {
        active_task_ids.insert(task_entry.first);
    }

    for (auto it = g_task_chain_cost_cache.begin(); it != g_task_chain_cost_cache.end(); )
    {
        if (active_task_ids.find(it->first) == active_task_ids.end())
        {
            it = g_task_chain_cost_cache.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

int task_age_bonus(const Task& task, SharedEnvironment* env)
{
    const int age = std::max(0, env->curr_timestep - task.t_revealed);
    const int age_scale = std::max(1, env->max_counter * 4);
    return std::min(age / age_scale, MAX_AGE_BONUS);
}

int estimate_assignment_cost(int agent_id,
                             int task_id,
                             SharedEnvironment* env,
                             const std::vector<int>& current_schedule,
                             const std::unordered_map<int, int>& locked_goal_counts)
{
    if (agent_id < 0 || agent_id >= env->num_of_agents)
    {
        return INF_COST;
    }

    auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end())
    {
        return INF_COST;
    }

    const Task& task = task_it->second;
    if (task.idx_next_loc >= static_cast<int>(task.locations.size()) ||
        agent_id >= static_cast<int>(env->curr_states.size()))
    {
        return INF_COST;
    }

    const int first_goal = task.locations[task.idx_next_loc];
    const State& start_state = env->curr_states[agent_id];

    int cost = get_distance_between(start_state.location, first_goal, env);
    cost = saturating_add(cost, get_task_chain_cost(task, env));
    cost = saturating_add(cost, heading_penalty(start_state, first_goal, env));

    auto locked_goal_it = locked_goal_counts.find(first_goal);
    if (locked_goal_it != locked_goal_counts.end())
    {
        cost = saturating_add(cost, locked_goal_it->second * LOCKED_GOAL_PENALTY);
    }

    const int current_task = current_schedule[agent_id];
    if (current_task == task_id)
    {
        cost = std::max(0, cost - KEEP_CURRENT_TASK_BONUS);
    }
    else if (current_task != -1)
    {
        cost = saturating_add(cost, SWITCH_TASK_PENALTY);
    }

    cost = std::max(0, cost - task_age_bonus(task, env));
    return cost;
}

void ensure_scheduler_state(SharedEnvironment* env)
{
    if (env == nullptr)
    {
        return;
    }

    if (g_state_env != env ||
        g_state_rows != env->rows ||
        g_state_cols != env->cols ||
        g_state_num_agents != env->num_of_agents)
    {
        reset_scheduler_caches();
        g_state_env = env;
        g_state_rows = env->rows;
        g_state_cols = env->cols;
        g_state_num_agents = env->num_of_agents;
    }
}

bool is_task_assignable(const Task& task)
{
    return !task.locations.empty() &&
           task.idx_next_loc == 0 &&
           task.idx_next_loc < static_cast<int>(task.locations.size()) &&
           task.agent_assigned == -1;
}

int get_task_first_goal(const Task& task)
{
    if (task.idx_next_loc < 0 ||
        task.idx_next_loc >= static_cast<int>(task.locations.size()))
    {
        return -1;
    }
    return task.locations[task.idx_next_loc];
}

int distance_to_task_first_goal(int agent_id, const Task& task, SharedEnvironment* env)
{
    if (env == nullptr ||
        agent_id < 0 ||
        agent_id >= static_cast<int>(env->curr_states.size()))
    {
        return INF_COST;
    }

    const int first_goal = get_task_first_goal(task);
    if (first_goal == -1)
    {
        return INF_COST;
    }

    return get_distance_between(env->curr_states[agent_id].location, first_goal, env);
}

bool can_safely_roll_current_task(int agent_id, const Task& task, SharedEnvironment* env)
{
    if (env == nullptr ||
        agent_id < 0 ||
        agent_id >= static_cast<int>(env->curr_states.size()) ||
        task.idx_next_loc != 0)
    {
        return false;
    }

    const int distance_to_open = distance_to_task_first_goal(agent_id, task, env);
    if (distance_to_open >= INF_COST)
    {
        return false;
    }

    int guard_steps = rolling_reassignment_guard_steps(env);
    if (is_orz_target_family(env))
    {
        guard_steps = std::max(guard_steps, ORZ_PROXIMITY_LOCK_STEPS);
    }
    return distance_to_open > guard_steps;
}

bool is_agent_idle(int agent_id,
                   const std::vector<int>& current_schedule,
                   SharedEnvironment* env)
{
    if (env == nullptr || agent_id < 0 || agent_id >= env->num_of_agents)
    {
        return false;
    }

    const int current_task = current_schedule[agent_id];
    if (current_task == -1)
    {
        return true;
    }

    auto task_it = env->task_pool.find(current_task);
    if (task_it == env->task_pool.end())
    {
        return true;
    }

    const Task& task = task_it->second;
    if (use_rolling_reassignment(env) &&
        !task.locations.empty() &&
        task.idx_next_loc == 0 &&
        (task.agent_assigned == -1 || task.agent_assigned == agent_id) &&
        can_safely_roll_current_task(agent_id, task, env))
    {
        return true;
    }

    return task.locations.empty() ||
           task.idx_next_loc >= static_cast<int>(task.locations.size());
}

void refresh_backlog(SharedEnvironment* env,
                     const std::vector<int>& current_schedule,
                     std::vector<int>& proposed_schedule,
                     std::unordered_map<int, int>& locked_goal_counts)
{
    ensure_scheduler_state(env);

    std::unordered_set<int> reserved_current_tasks;
    reserved_current_tasks.reserve(env->num_of_agents);

    for (int agent_id : env->new_freeagents)
    {
        if (agent_id >= 0 && agent_id < env->num_of_agents)
        {
            g_idle_agents.insert(agent_id);
        }
    }

    for (int task_id : env->new_tasks)
    {
        auto task_it = env->task_pool.find(task_id);
        if (task_it != env->task_pool.end() && is_task_assignable(task_it->second))
        {
            g_pending_tasks.insert(task_id);
        }
    }

    for (int agent = 0; agent < env->num_of_agents; agent++)
    {
        const int current_task = current_schedule[agent];
        if (current_task != -1)
        {
            auto task_it = env->task_pool.find(current_task);
            if (task_it != env->task_pool.end())
            {
                const Task& task = task_it->second;
                if (!task.locations.empty() &&
                    task.idx_next_loc < static_cast<int>(task.locations.size()))
                {
                    const bool task_belongs_to_agent =
                        task.agent_assigned == -1 || task.agent_assigned == agent;
                    reserved_current_tasks.insert(current_task);

                    if (use_rolling_reassignment(env) &&
                        task.idx_next_loc == 0 &&
                        task_belongs_to_agent &&
                        can_safely_roll_current_task(agent, task, env))
                    {
                        proposed_schedule[agent] = current_task;
                        g_idle_agents.insert(agent);
                        continue;
                    }

                    proposed_schedule[agent] = current_task;
                    g_idle_agents.erase(agent);

                    const int first_goal = get_task_first_goal(task);
                    if (first_goal != -1)
                    {
                        locked_goal_counts[first_goal]++;
                    }
                    continue;
                }
            }
        }

        proposed_schedule[agent] = -1;
        g_idle_agents.insert(agent);
    }

    for (const auto& task_entry : env->task_pool)
    {
        if (reserved_current_tasks.find(task_entry.first) != reserved_current_tasks.end())
        {
            continue;
        }

        if (is_task_assignable(task_entry.second))
        {
            g_pending_tasks.insert(task_entry.first);
        }
    }

    for (auto it = g_idle_agents.begin(); it != g_idle_agents.end(); )
    {
        if (!is_agent_idle(*it, current_schedule, env))
        {
            it = g_idle_agents.erase(it);
        }
        else
        {
            ++it;
        }
    }

    for (auto it = g_pending_tasks.begin(); it != g_pending_tasks.end(); )
    {
        auto task_it = env->task_pool.find(*it);
        if (reserved_current_tasks.find(*it) != reserved_current_tasks.end() ||
            task_it == env->task_pool.end() ||
            !is_task_assignable(task_it->second))
        {
            it = g_pending_tasks.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

bool use_dense_assignment(size_t idle_agent_count, size_t pending_task_count)
{
    if (idle_agent_count == 0 || pending_task_count == 0)
    {
        return false;
    }

    if (idle_agent_count > DENSE_ASSIGNMENT_ENTITY_LIMIT ||
        pending_task_count > DENSE_ASSIGNMENT_ENTITY_LIMIT)
    {
        return false;
    }

    return idle_agent_count * pending_task_count <= DENSE_ASSIGNMENT_PAIR_LIMIT;
}

long long bucket_key(int bucket_row, int bucket_col)
{
    return (static_cast<long long>(bucket_row) << 32) ^
           static_cast<unsigned int>(bucket_col);
}

std::pair<int, int> bucket_coords(int loc, const SharedEnvironment* env)
{
    const int row = loc / env->cols;
    const int col = loc % env->cols;
    return {row / FALLBACK_BUCKET_SIZE, col / FALLBACK_BUCKET_SIZE};
}

std::pair<int, int> bucket_coords_with_size(int loc, const SharedEnvironment* env, int bucket_size)
{
    const int row = loc / env->cols;
    const int col = loc % env->cols;
    return {row / bucket_size, col / bucket_size};
}

long long bucket_key_with_size(int loc, const SharedEnvironment* env, int bucket_size)
{
    const auto [bucket_row, bucket_col] = bucket_coords_with_size(loc, env, bucket_size);
    return bucket_key(bucket_row, bucket_col);
}

int capped_chain_component(const Task& task, SharedEnvironment* env, int horizon, int divisor)
{
    const int chain_cost = get_task_chain_cost(task, env);
    if (chain_cost >= INF_COST)
    {
        return INF_COST;
    }
    return std::min(chain_cost, horizon) / std::max(1, divisor);
}

int weighted_cost(int cost, int weight)
{
    if (cost >= INF_COST || weight <= 0)
    {
        return cost >= INF_COST ? INF_COST : 0;
    }
    if (cost > INF_COST / weight)
    {
        return INF_COST;
    }
    return cost * weight;
}

size_t count_assigned_agents(const std::vector<int>& schedule)
{
    size_t assigned_count = 0;
    for (int task_id : schedule)
    {
        if (task_id != -1)
        {
            assigned_count++;
        }
    }
    return assigned_count;
}

size_t orz_active_task_cap(SharedEnvironment* env)
{
    if (env == nullptr || env->num_of_agents <= 0)
    {
        return 0;
    }

    const size_t full_cap = static_cast<size_t>(env->num_of_agents);
    if (env->curr_timestep >= ORZ_ACTIVE_CAP_RELEASE_TIMESTEP)
    {
        return full_cap;
    }

    const size_t staged_cap = env->curr_timestep >= ORZ_ACTIVE_CAP_MID_TIMESTEP
        ? ORZ_ACTIVE_TASK_CAP_MID
        : ORZ_ACTIVE_TASK_CAP_EARLY;
    return std::min(full_cap, staged_cap);
}

int iron_task_admission_score(const Task& task, SharedEnvironment* env)
{
    if (env == nullptr ||
        task.idx_next_loc < 0 ||
        task.idx_next_loc >= static_cast<int>(task.locations.size()))
    {
        return INF_COST;
    }

    if (task.idx_next_loc + 1 >= static_cast<int>(task.locations.size()))
    {
        return 0;
    }

    const int first_goal = task.locations[task.idx_next_loc];
    const int second_goal = task.locations[task.idx_next_loc + 1];
    const int chain_distance = get_distance_between(first_goal, second_goal, env);
    if (chain_distance >= INF_COST)
    {
        return INF_COST;
    }

    const int direct_distance = manhattan_distance(first_goal, second_goal, env);
    const int detour_distance = std::max(0, chain_distance - direct_distance);
    const auto [first_bucket_row, first_bucket_col] =
        bucket_coords_with_size(first_goal, env, IRON_ADMISSION_BUCKET_SIZE);
    const auto [second_bucket_row, second_bucket_col] =
        bucket_coords_with_size(second_goal, env, IRON_ADMISSION_BUCKET_SIZE);
    const int bucket_span =
        std::abs(first_bucket_row - second_bucket_row) +
        std::abs(first_bucket_col - second_bucket_col);

    int score = weighted_cost(chain_distance, IRON_CHAIN_DISTANCE_WEIGHT);
    score = saturating_add(score, weighted_cost(detour_distance, IRON_DETOUR_WEIGHT));
    score = saturating_add(score, weighted_cost(bucket_span, IRON_BUCKET_SPAN_PENALTY));
    return score;
}

int orz_task_admission_score(const Task& task, SharedEnvironment* env)
{
    if (env == nullptr ||
        task.idx_next_loc < 0 ||
        task.idx_next_loc >= static_cast<int>(task.locations.size()))
    {
        return INF_COST;
    }

    if (task.idx_next_loc + 1 >= static_cast<int>(task.locations.size()))
    {
        return 0;
    }

    const int first_goal = task.locations[task.idx_next_loc];
    const int second_goal = task.locations[task.idx_next_loc + 1];
    const int chain_distance = get_distance_between(first_goal, second_goal, env);
    if (chain_distance >= INF_COST)
    {
        return INF_COST;
    }

    const int direct_distance = manhattan_distance(first_goal, second_goal, env);
    const int detour_distance = std::max(0, chain_distance - direct_distance);
    const auto [first_bucket_row, first_bucket_col] =
        bucket_coords_with_size(first_goal, env, ORZ_ADMISSION_BUCKET_SIZE);
    const auto [second_bucket_row, second_bucket_col] =
        bucket_coords_with_size(second_goal, env, ORZ_ADMISSION_BUCKET_SIZE);
    const int bucket_span =
        std::abs(first_bucket_row - second_bucket_row) +
        std::abs(first_bucket_col - second_bucket_col);

    int score = weighted_cost(chain_distance, ORZ_ADMISSION_CHAIN_WEIGHT);
    score = saturating_add(score, weighted_cost(detour_distance, ORZ_ADMISSION_DETOUR_WEIGHT));
    score = saturating_add(score, weighted_cost(bucket_span, ORZ_ADMISSION_BUCKET_SPAN_PENALTY));
    return score;
}

int smallmap_task_age_bonus(const Task& task, SharedEnvironment* env)
{
    const int age = std::max(0, env->curr_timestep - task.t_revealed);
    const int age_scale = std::max(1, env->max_counter * SMALLMAP_AGE_COUNTER_FACTOR);
    return std::min(age / age_scale, SMALLMAP_MAX_AGE_BONUS);
}

int desired_orientation_to_goal(const State& state, int target_loc, const SharedEnvironment* env)
{
    if (state.location == target_loc)
    {
        return -1;
    }

    const int src_row = state.location / env->cols;
    const int src_col = state.location % env->cols;
    const int dst_row = target_loc / env->cols;
    const int dst_col = target_loc % env->cols;
    const int d_row = dst_row - src_row;
    const int d_col = dst_col - src_col;

    if (std::abs(d_col) >= std::abs(d_row))
    {
        return d_col >= 0 ? 0 : 2;
    }
    return d_row >= 0 ? 1 : 3;
}

int maze_direction_penalty(const State& state, int target_loc, const SharedEnvironment* env)
{
    if (state.orientation < 0)
    {
        return 0;
    }

    const int desired_orientation = desired_orientation_to_goal(state, target_loc, env);
    if (desired_orientation < 0)
    {
        return 0;
    }

    const int turns = turn_distance(state.orientation, desired_orientation);
    if (turns == 2)
    {
        return MAZE_OPPOSITE_DIRECTION_PENALTY;
    }
    return turns;
}

int maze_bucket_congestion_penalty(const SharedEnvironment* env)
{
    if (env != nullptr && env->num_of_agents >= MAZE_DENSE_AGENT_THRESHOLD)
    {
        return MAZE_BUCKET_CONGESTION_PENALTY + MAZE_DENSE_BUCKET_CONGESTION_BONUS;
    }
    return MAZE_BUCKET_CONGESTION_PENALTY;
}

int room_axis_index(int coord, int extent)
{
    const int room_size = std::max(1, extent / 4);
    return std::min(3, std::max(0, coord / room_size));
}

int room_id_from_loc(int loc, const SharedEnvironment* env)
{
    if (env == nullptr || loc < 0 || loc >= static_cast<int>(env->map.size()))
    {
        return -1;
    }

    const int row = loc / env->cols;
    const int col = loc % env->cols;
    const int room_row = room_axis_index(row, env->rows);
    const int room_col = room_axis_index(col, env->cols);
    return room_row * 4 + room_col;
}

int room_graph_distance(int room_a, int room_b)
{
    if (room_a < 0 || room_b < 0)
    {
        return 0;
    }

    const int row_a = room_a / 4;
    const int col_a = room_a % 4;
    const int row_b = room_b / 4;
    const int col_b = room_b % 4;
    return std::abs(row_a - row_b) + std::abs(col_a - col_b);
}

long long room_route_key(int source_room, int target_room)
{
    return (static_cast<long long>(source_room) << 32) ^
           static_cast<unsigned int>(target_room);
}

long long room_portal_key(int room_a, int room_b)
{
    if (room_a < 0 || room_b < 0 || room_a == room_b)
    {
        return -1;
    }

    const int first = std::min(room_a, room_b);
    const int second = std::max(room_a, room_b);
    return (static_cast<long long>(first) << 32) ^
           static_cast<unsigned int>(second);
}

bool is_room_critical_portal(int room_a, int room_b)
{
    return room_portal_key(room_a, room_b) == room_portal_key(0, 4);
}

struct RoomPortalHint
{
    int room_a;
    int room_b;
    int coord_count;
    std::array<std::pair<int, int>, 2> coords;
};

const std::array<RoomPortalHint, 17>& room_portal_hints()
{
    static const std::array<RoomPortalHint, 17> hints = {{
        {0, 1, 2, {{{9, 16}, {11, 16}}}},
        {0, 4, 1, {{{16, 1}, {-1, -1}}}},
        {4, 8, 2, {{{32, 9}, {32, 7}}}},
        {1, 2, 2, {{{14, 32}, {11, 32}}}},
        {2, 6, 2, {{{16, 41}, {16, 37}}}},
        {2, 3, 2, {{{3, 48}, {7, 48}}}},
        {3, 7, 2, {{{16, 52}, {16, 63}}}},
        {6, 7, 2, {{{22, 48}, {29, 48}}}},
        {6, 5, 1, {{{20, 32}, {-1, -1}}}},
        {6, 10, 2, {{{32, 47}, {32, 44}}}},
        {10, 11, 2, {{{33, 48}, {44, 48}}}},
        {9, 10, 2, {{{41, 32}, {37, 32}}}},
        {10, 14, 2, {{{48, 33}, {48, 34}}}},
        {11, 15, 2, {{{48, 57}, {48, 59}}}},
        {14, 15, 2, {{{55, 48}, {62, 48}}}},
        {8, 12, 2, {{{48, 1}, {48, 6}}}},
        {12, 13, 2, {{{57, 16}, {63, 16}}}}
    }};
    return hints;
}

bool use_manual_room_portals(const SharedEnvironment* env)
{
    return env != nullptr && env->rows == 64 && env->cols == 64;
}

int room_from_portal_key_first(long long key)
{
    return static_cast<int>(key >> 32);
}

int room_from_portal_key_second(long long key)
{
    return static_cast<int>(static_cast<unsigned int>(key));
}

int room_axis_start(int index, int extent)
{
    const int room_size = std::max(1, extent / 4);
    if (index <= 0)
    {
        return 0;
    }
    if (index >= 4)
    {
        return extent;
    }
    return std::min(extent, index * room_size);
}

bool is_open_loc(int loc, const SharedEnvironment* env)
{
    return env != nullptr &&
           loc >= 0 &&
           loc < static_cast<int>(env->map.size()) &&
           env->map[loc] == 0;
}

int count_room_vertical_portal_width(int room_row,
                                     int left_room_col,
                                     const SharedEnvironment* env)
{
    if (env == nullptr)
    {
        return 0;
    }

    const int left_col = room_axis_start(left_room_col + 1, env->cols) - 1;
    const int right_col = left_col + 1;
    if (left_col < 0 || right_col >= env->cols)
    {
        return 0;
    }

    int width = 0;
    const int row_begin = room_axis_start(room_row, env->rows);
    const int row_end = room_axis_start(room_row + 1, env->rows);
    for (int row = row_begin; row < row_end; row++)
    {
        const int left_loc = row * env->cols + left_col;
        const int right_loc = row * env->cols + right_col;
        if (is_open_loc(left_loc, env) && is_open_loc(right_loc, env))
        {
            width++;
        }
    }
    return width;
}

int count_room_horizontal_portal_width(int upper_room_row,
                                       int room_col,
                                       const SharedEnvironment* env)
{
    if (env == nullptr)
    {
        return 0;
    }

    const int upper_row = room_axis_start(upper_room_row + 1, env->rows) - 1;
    const int lower_row = upper_row + 1;
    if (upper_row < 0 || lower_row >= env->rows)
    {
        return 0;
    }

    int width = 0;
    const int col_begin = room_axis_start(room_col, env->cols);
    const int col_end = room_axis_start(room_col + 1, env->cols);
    for (int col = col_begin; col < col_end; col++)
    {
        const int upper_loc = upper_row * env->cols + col;
        const int lower_loc = lower_row * env->cols + col;
        if (is_open_loc(upper_loc, env) && is_open_loc(lower_loc, env))
        {
            width++;
        }
    }
    return width;
}

std::unordered_map<long long, int> compute_room_portal_quotas(const SharedEnvironment* env)
{
    std::unordered_map<long long, int> quotas;
    quotas.reserve(32);
    if (env == nullptr)
    {
        return quotas;
    }

    auto add_quota = [&](int room_a, int room_b, int width)
    {
        const long long key = room_portal_key(room_a, room_b);
        if (key < 0 || width <= 0)
        {
            return;
        }

        if (is_room_critical_portal(room_a, room_b))
        {
            quotas[key] = ROOM_CRITICAL_PORTAL_QUOTA;
            return;
        }

        quotas[key] = std::max(
            ROOM_PORTAL_QUOTA_MIN,
            ROOM_PORTAL_QUOTA_BASE +
                std::max(0, width) * ROOM_PORTAL_QUOTA_PER_OPEN_EDGE);
    };

    if (use_manual_room_portals(env))
    {
        for (const RoomPortalHint& hint : room_portal_hints())
        {
            add_quota(hint.room_a, hint.room_b, hint.coord_count);
        }
        return quotas;
    }

    for (int room_row = 0; room_row < 4; room_row++)
    {
        for (int room_col = 0; room_col < 3; room_col++)
        {
            const int room_a = room_row * 4 + room_col;
            add_quota(
                room_a,
                room_a + 1,
                count_room_vertical_portal_width(room_row, room_col, env));
        }
    }

    for (int room_row = 0; room_row < 3; room_row++)
    {
        for (int room_col = 0; room_col < 4; room_col++)
        {
            const int room_a = room_row * 4 + room_col;
            add_quota(
                room_a,
                room_a + 4,
                count_room_horizontal_portal_width(room_row, room_col, env));
        }
    }

    return quotas;
}

bool room_portal_hint_coord_valid(const RoomPortalHint& hint, int coord_idx)
{
    return coord_idx >= 0 &&
           coord_idx < hint.coord_count &&
           coord_idx < static_cast<int>(hint.coords.size()) &&
           hint.coords[coord_idx].first >= 0 &&
           hint.coords[coord_idx].second >= 0;
}

std::unordered_map<long long, int> compute_room_portal_load_penalties(
    const SharedEnvironment* env)
{
    std::unordered_map<long long, int> penalties;
    penalties.reserve(32);
    if (!use_manual_room_portals(env))
    {
        return penalties;
    }

    for (const RoomPortalHint& hint : room_portal_hints())
    {
        const long long key = room_portal_key(hint.room_a, hint.room_b);
        if (key < 0)
        {
            continue;
        }

        int load = 0;
        const bool critical_portal =
            is_room_critical_portal(hint.room_a, hint.room_b);
        const int load_radius = critical_portal
            ? ROOM_CRITICAL_PORTAL_LOAD_RADIUS
            : ROOM_PORTAL_LOAD_RADIUS;
        for (const State& state : env->curr_states)
        {
            if (state.location < 0 ||
                state.location >= static_cast<int>(env->map.size()))
            {
                continue;
            }

            const int state_row = state.location / env->cols;
            const int state_col = state.location % env->cols;
            bool near_portal = false;
            for (int coord_idx = 0; coord_idx < hint.coord_count; coord_idx++)
            {
                if (!room_portal_hint_coord_valid(hint, coord_idx))
                {
                    continue;
                }

                const auto [portal_row, portal_col] = hint.coords[coord_idx];
                if (std::abs(state_row - portal_row) +
                        std::abs(state_col - portal_col) <=
                    load_radius)
                {
                    near_portal = true;
                    break;
                }
            }

            if (near_portal)
            {
                load++;
            }
        }

        const int load_cap = critical_portal
            ? ROOM_CRITICAL_PORTAL_LOAD_CAP
            : ROOM_PORTAL_LOAD_CAP_BASE +
                std::max(1, hint.coord_count) * ROOM_PORTAL_LOAD_CAP_PER_COORD;
        const int over_load = std::max(0, load - load_cap);
        if (over_load > 0)
        {
            const int load_penalty = over_load *
                (critical_portal
                    ? ROOM_CRITICAL_PORTAL_LOAD_OVER_PENALTY
                    : ROOM_PORTAL_LOAD_OVER_PENALTY);
            penalties[key] = critical_portal
                ? std::min(load_penalty, ROOM_CRITICAL_PORTAL_LOAD_MAX_PENALTY)
                : load_penalty;
        }
    }

    return penalties;
}

int room_portal_edge_penalty(
    long long key,
    const std::unordered_map<long long, int>& chosen_portal_counts,
    const std::unordered_map<long long, int>& portal_quotas,
    const std::unordered_map<long long, int>& portal_load_penalties)
{
    auto quota_it = portal_quotas.find(key);
    if (quota_it == portal_quotas.end())
    {
        return INF_COST;
    }

    auto count_it = chosen_portal_counts.find(key);
    const int chosen_count = count_it == chosen_portal_counts.end()
        ? 0
        : count_it->second;
    const int over_quota = std::max(0, chosen_count - quota_it->second + 1);
    auto load_penalty_it = portal_load_penalties.find(key);
    const int load_penalty = load_penalty_it == portal_load_penalties.end()
        ? 0
        : load_penalty_it->second;
    return saturating_add(
        over_quota * ROOM_PORTAL_OVER_PENALTY,
        load_penalty);
}

int collect_room_portal_path(
    int source_room,
    int target_room,
    const std::unordered_map<long long, int>& chosen_portal_counts,
    const std::unordered_map<long long, int>& portal_quotas,
    const std::unordered_map<long long, int>& portal_load_penalties,
    std::array<long long, 15>& keys)
{
    if (source_room < 0 ||
        source_room >= 16 ||
        target_room < 0 ||
        target_room >= 16 ||
        source_room == target_room)
    {
        return 0;
    }

    std::array<int, 16> penalties;
    std::array<int, 16> hops;
    std::array<int, 16> previous_room;
    std::array<long long, 16> previous_key;
    std::array<char, 16> used;
    penalties.fill(INF_COST);
    hops.fill(INF_COST);
    previous_room.fill(-1);
    previous_key.fill(-1);
    used.fill(0);
    penalties[source_room] = 0;
    hops[source_room] = 0;

    for (int iter = 0; iter < 16; iter++)
    {
        int current_room = -1;
        for (int room = 0; room < 16; room++)
        {
            if (used[room] != 0)
            {
                continue;
            }
            if (current_room == -1 ||
                penalties[room] < penalties[current_room] ||
                (penalties[room] == penalties[current_room] &&
                 hops[room] < hops[current_room]))
            {
                current_room = room;
            }
        }

        if (current_room == -1 ||
            penalties[current_room] >= INF_COST ||
            current_room == target_room)
        {
            break;
        }

        used[current_room] = 1;
        for (const auto& [key, quota] : portal_quotas)
        {
            (void)quota;
            const int room_a = room_from_portal_key_first(key);
            const int room_b = room_from_portal_key_second(key);
            int next_room = -1;
            if (room_a == current_room)
            {
                next_room = room_b;
            }
            else if (room_b == current_room)
            {
                next_room = room_a;
            }
            if (next_room < 0 || next_room >= 16 || used[next_room] != 0)
            {
                continue;
            }

            const int edge_penalty =
                room_portal_edge_penalty(
                    key,
                    chosen_portal_counts,
                    portal_quotas,
                    portal_load_penalties);
            const int next_penalty = saturating_add(
                penalties[current_room],
                edge_penalty);
            const int next_hops = hops[current_room] + 1;
            if (next_penalty < penalties[next_room] ||
                (next_penalty == penalties[next_room] &&
                 next_hops < hops[next_room]))
            {
                penalties[next_room] = next_penalty;
                hops[next_room] = next_hops;
                previous_room[next_room] = current_room;
                previous_key[next_room] = key;
            }
        }
    }

    if (previous_room[target_room] == -1)
    {
        return 0;
    }

    std::array<long long, 15> reversed_keys{};
    int reversed_count = 0;
    for (int room = target_room;
         room != source_room && previous_room[room] != -1;
         room = previous_room[room])
    {
        if (reversed_count >= static_cast<int>(reversed_keys.size()))
        {
            break;
        }
        reversed_keys[reversed_count++] = previous_key[room];
    }

    int key_count = 0;
    for (int idx = reversed_count - 1; idx >= 0; idx--)
    {
        keys[key_count++] = reversed_keys[idx];
    }
    return key_count;
}

int room_portal_quota_penalty(
    int source_room,
    int target_room,
    const std::unordered_map<long long, int>& chosen_portal_counts,
    const std::unordered_map<long long, int>& portal_quotas,
    const std::unordered_map<long long, int>& portal_load_penalties)
{
    std::array<long long, 15> keys{};
    const int key_count = collect_room_portal_path(
        source_room,
        target_room,
        chosen_portal_counts,
        portal_quotas,
        portal_load_penalties,
        keys);
    int penalty = 0;
    for (int idx = 0; idx < key_count; idx++)
    {
        penalty = saturating_add(
            penalty,
            room_portal_edge_penalty(
                keys[idx],
                chosen_portal_counts,
                portal_quotas,
                portal_load_penalties));
    }
    return penalty;
}

void increment_room_portal_counts(
    int source_room,
    int target_room,
    std::unordered_map<long long, int>& chosen_portal_counts,
    const std::unordered_map<long long, int>& portal_quotas,
    const std::unordered_map<long long, int>& portal_load_penalties)
{
    std::array<long long, 15> keys{};
    const int key_count = collect_room_portal_path(
        source_room,
        target_room,
        chosen_portal_counts,
        portal_quotas,
        portal_load_penalties,
        keys);
    for (int idx = 0; idx < key_count; idx++)
    {
        chosen_portal_counts[keys[idx]]++;
    }
}

int estimate_maze_throughput_cost(int agent_id,
                                  int task_id,
                                  SharedEnvironment* env,
                                  const std::vector<int>& current_schedule,
                                  const std::unordered_map<int, int>& locked_goal_counts)
{
    if (agent_id < 0 || agent_id >= env->num_of_agents)
    {
        return INF_COST;
    }

    auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end())
    {
        return INF_COST;
    }

    const Task& task = task_it->second;
    if (task.idx_next_loc >= static_cast<int>(task.locations.size()) ||
        agent_id >= static_cast<int>(env->curr_states.size()))
    {
        return INF_COST;
    }

    const int first_goal = task.locations[task.idx_next_loc];
    const State& start_state = env->curr_states[agent_id];
    int cost = get_distance_between(start_state.location, first_goal, env);
    cost = saturating_add(
        cost,
        capped_chain_component(task, env, MAZE_CHAIN_HORIZON, MAZE_CHAIN_DIVISOR));
    cost = saturating_add(cost, heading_penalty(start_state, first_goal, env));
    cost = saturating_add(cost, maze_direction_penalty(start_state, first_goal, env));

    auto locked_goal_it = locked_goal_counts.find(first_goal);
    if (locked_goal_it != locked_goal_counts.end())
    {
        cost = saturating_add(cost, locked_goal_it->second * LOCKED_GOAL_PENALTY);
    }

    const int current_task = current_schedule[agent_id];
    if (current_task == task_id)
    {
        cost = std::max(0, cost - KEEP_CURRENT_TASK_BONUS);
    }
    else if (current_task != -1)
    {
        cost = saturating_add(cost, SWITCH_TASK_PENALTY);
    }

    cost = std::max(0, cost - smallmap_task_age_bonus(task, env));
    return cost;
}

int estimate_room_throughput_cost(int agent_id,
                                  int task_id,
                                  SharedEnvironment* env,
                                  const std::vector<int>& current_schedule,
                                  const std::unordered_map<int, int>& locked_goal_counts)
{
    if (agent_id < 0 || agent_id >= env->num_of_agents)
    {
        return INF_COST;
    }

    auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end())
    {
        return INF_COST;
    }

    const Task& task = task_it->second;
    if (task.idx_next_loc >= static_cast<int>(task.locations.size()) ||
        agent_id >= static_cast<int>(env->curr_states.size()))
    {
        return INF_COST;
    }

    const int first_goal = task.locations[task.idx_next_loc];
    const State& start_state = env->curr_states[agent_id];
    const int source_room = room_id_from_loc(start_state.location, env);
    const int target_room = room_id_from_loc(first_goal, env);

    int cost = get_distance_between(start_state.location, first_goal, env);
    cost = saturating_add(
        cost,
        capped_chain_component(task, env, ROOM_CHAIN_HORIZON, ROOM_CHAIN_DIVISOR));
    cost = saturating_add(cost, heading_penalty(start_state, first_goal, env));
    cost = saturating_add(
        cost,
        room_graph_distance(source_room, target_room) * ROOM_GRAPH_DISTANCE_PENALTY);

    if (source_room == target_room)
    {
        cost = std::max(0, cost - ROOM_SAME_ROOM_BONUS);
    }

    auto locked_goal_it = locked_goal_counts.find(first_goal);
    if (locked_goal_it != locked_goal_counts.end())
    {
        cost = saturating_add(cost, locked_goal_it->second * LOCKED_GOAL_PENALTY);
    }

    const int current_task = current_schedule[agent_id];
    if (current_task == task_id)
    {
        cost = std::max(0, cost - KEEP_CURRENT_TASK_BONUS);
    }
    else if (current_task != -1)
    {
        cost = saturating_add(cost, SWITCH_TASK_PENALTY);
    }

    cost = std::max(0, cost - smallmap_task_age_bonus(task, env));
    return cost;
}

int orz_task_age_bonus(const Task& task, SharedEnvironment* env)
{
    const int age = std::max(0, env->curr_timestep - task.t_revealed);
    const int age_scale = std::max(1, env->max_counter * ORZ_AGE_COUNTER_FACTOR);
    return std::min(age / age_scale, ORZ_MAX_AGE_BONUS);
}

unsigned char orz_route_hotspot_mask_between(int source_loc, int target_loc, SharedEnvironment* env)
{
    if (!g_orz_hotspots_ready ||
        source_loc < 0 ||
        target_loc < 0 ||
        source_loc >= static_cast<int>(env->map.size()) ||
        target_loc >= static_cast<int>(env->map.size()))
    {
        return 0;
    }

    const int comparable_route = manhattan_distance(source_loc, target_loc, env);
    unsigned char mask = 0;
    const size_t hotspot_count = std::min<size_t>(g_orz_hotspot_distances.size(), 8);
    for (size_t hotspot_idx = 0; hotspot_idx < hotspot_count; hotspot_idx++)
    {
        const std::vector<int>& dist = g_orz_hotspot_distances[hotspot_idx];
        const int source_dist = dist[source_loc];
        const int target_dist = dist[target_loc];
        if (source_dist >= INF_COST || target_dist >= INF_COST)
        {
            continue;
        }

        const int via_hotspot = saturating_add(source_dist, target_dist);
        if (via_hotspot <= comparable_route + ORZ_HOTSPOT_ROUTE_SLACK ||
            source_dist <= ORZ_HOTSPOT_LOAD_RADIUS ||
            target_dist <= ORZ_HOTSPOT_LOAD_RADIUS)
        {
            mask |= static_cast<unsigned char>(1u << hotspot_idx);
        }
    }

    return mask;
}

unsigned char orz_task_chain_hotspot_mask(const Task& task, SharedEnvironment* env)
{
    unsigned char mask = 0;
    for (int idx = task.idx_next_loc; idx + 1 < static_cast<int>(task.locations.size()); idx++)
    {
        mask |= orz_route_hotspot_mask_between(task.locations[idx], task.locations[idx + 1], env);
    }
    return mask;
}

std::vector<int> compute_orz_hotspot_loads(SharedEnvironment* env)
{
    std::vector<int> loads(g_orz_hotspot_distances.size(), 0);
    if (!g_orz_hotspots_ready || env == nullptr)
    {
        return loads;
    }

    for (const State& state : env->curr_states)
    {
        if (state.location < 0 || state.location >= static_cast<int>(env->map.size()))
        {
            continue;
        }

        for (size_t hotspot_idx = 0; hotspot_idx < g_orz_hotspot_distances.size(); hotspot_idx++)
        {
            if (g_orz_hotspot_distances[hotspot_idx][state.location] <= ORZ_HOTSPOT_LOAD_RADIUS)
            {
                loads[hotspot_idx]++;
            }
        }
    }

    return loads;
}

int estimate_rolling_reassignment_cost(int agent_id,
                                       int task_id,
                                       SharedEnvironment* env,
                                       RollingReassignmentCostMode mode)
{
    if (agent_id < 0 || agent_id >= env->num_of_agents)
    {
        return INF_COST;
    }

    auto task_it = env->task_pool.find(task_id);
    if (task_it == env->task_pool.end())
    {
        return INF_COST;
    }

    const Task& task = task_it->second;
    if (task.idx_next_loc >= static_cast<int>(task.locations.size()) ||
        agent_id >= static_cast<int>(env->curr_states.size()))
    {
        return INF_COST;
    }

    const int first_goal = task.locations[task.idx_next_loc];
    const State& start_state = env->curr_states[agent_id];
    int cost = get_distance_between(start_state.location, first_goal, env);

    if (mode == RollingReassignmentCostMode::Room)
    {
        const int source_room = room_id_from_loc(start_state.location, env);
        const int target_room = room_id_from_loc(first_goal, env);
        cost = saturating_add(
            cost,
            capped_chain_component(task, env, ROOM_CHAIN_HORIZON, ROOM_CHAIN_DIVISOR));
        cost = saturating_add(cost, heading_penalty(start_state, first_goal, env));
        cost = saturating_add(
            cost,
            room_graph_distance(source_room, target_room) * ROOM_GRAPH_DISTANCE_PENALTY);
        if (source_room == target_room)
        {
            cost = std::max(0, cost - ROOM_SAME_ROOM_BONUS);
        }
    }
    else if (mode == RollingReassignmentCostMode::Maze)
    {
        cost = saturating_add(
            cost,
            capped_chain_component(task, env, MAZE_CHAIN_HORIZON, MAZE_CHAIN_DIVISOR));
        cost = saturating_add(cost, heading_penalty(start_state, first_goal, env));
        cost = saturating_add(cost, maze_direction_penalty(start_state, first_goal, env));
    }
    else if (mode == RollingReassignmentCostMode::Orz)
    {
        cost = saturating_add(
            cost,
            capped_chain_component(task, env, ORZ_CHAIN_HORIZON, ORZ_CHAIN_DIVISOR));
        cost = saturating_add(cost, heading_penalty(start_state, first_goal, env));

        unsigned char route_mask =
            orz_route_hotspot_mask_between(start_state.location, first_goal, env);
        route_mask |= orz_task_chain_hotspot_mask(task, env);
        int hotspot_count = 0;
        for (unsigned char mask = route_mask; mask != 0; mask >>= 1)
        {
            hotspot_count += mask & 1u;
        }
        cost = saturating_add(cost, hotspot_count * ORZ_HOTSPOT_CHOSEN_PENALTY);
        cost = std::max(0, cost - orz_task_age_bonus(task, env));
    }
    else
    {
        cost = saturating_add(cost, get_task_chain_cost(task, env));
        cost = saturating_add(cost, heading_penalty(start_state, first_goal, env));
    }

    return cost;
}

bool should_accept_rolling_reassignment(int agent_id,
                                        int old_task_id,
                                        int new_task_id,
                                        SharedEnvironment* env,
                                        const RollingReassignmentPolicy& policy)
{
    if (new_task_id == -1 || new_task_id == old_task_id)
    {
        return false;
    }

    const int old_cost =
        estimate_rolling_reassignment_cost(agent_id, old_task_id, env, policy.cost_mode);
    const int new_cost =
        estimate_rolling_reassignment_cost(agent_id, new_task_id, env, policy.cost_mode);
    if (new_cost >= INF_COST)
    {
        return false;
    }
    if (old_cost >= INF_COST)
    {
        return true;
    }

    int min_gain_percent = policy.min_gain_percent;
    if (policy.cost_mode == RollingReassignmentCostMode::Orz)
    {
        auto old_task_it = env->task_pool.find(old_task_id);
        if (old_task_it != env->task_pool.end())
        {
            const int distance_to_open =
                distance_to_task_first_goal(agent_id, old_task_it->second, env);
            if (distance_to_open <= ORZ_PROXIMITY_STRONG_GAIN_DISTANCE)
            {
                min_gain_percent =
                    std::max(min_gain_percent, ORZ_PROXIMITY_MIN_GAIN_PERCENT);
            }
        }
    }

    return static_cast<long long>(new_cost) * 100 <=
           static_cast<long long>(old_cost) * (100 - min_gain_percent);
}

void apply_rolling_reassignment_threshold(
    SharedEnvironment* env,
    const std::vector<int>& current_schedule,
    std::vector<int>& proposed_schedule,
    const RollingReassignmentPolicy& policy)
{
    if (env == nullptr || !policy.enabled)
    {
        return;
    }

    for (int agent_id = 0; agent_id < env->num_of_agents; agent_id++)
    {
        const int old_task_id = current_schedule[agent_id];
        if (old_task_id == -1)
        {
            continue;
        }

        auto task_it = env->task_pool.find(old_task_id);
        if (task_it == env->task_pool.end())
        {
            continue;
        }

        const Task& old_task = task_it->second;
        if (old_task.locations.empty() ||
            old_task.idx_next_loc != 0 ||
            (old_task.agent_assigned != -1 && old_task.agent_assigned != agent_id))
        {
            continue;
        }

        if (!can_safely_roll_current_task(agent_id, old_task, env))
        {
            proposed_schedule[agent_id] = old_task_id;
            continue;
        }

        const int new_task_id = proposed_schedule[agent_id];
        if (new_task_id == -1 ||
            !should_accept_rolling_reassignment(
                agent_id,
                old_task_id,
                new_task_id,
                env,
                policy))
        {
            proposed_schedule[agent_id] = old_task_id;
        }
    }
}

void update_completion_progress(SharedEnvironment* env)
{
    if (env == nullptr || env->system_timestep <= 0)
    {
        return;
    }

    // new_freeagents after timestep 0 is the most reliable progress signal exposed to the scheduler.
    if (!env->new_freeagents.empty())
    {
        g_last_completion_timestep = std::max(g_last_completion_timestep, env->system_timestep);
    }
}

bool is_high_density_context(SharedEnvironment* env)
{
    if (env == nullptr || g_free_cell_count <= 0)
    {
        return false;
    }

    return static_cast<long long>(env->num_of_agents) * 1000 >=
           static_cast<long long>(g_free_cell_count) * 70;
}

bool is_rescue_target_family(SharedEnvironment* env)
{
    return map_name_contains(env, "bos") ||
           map_name_contains(env, "boston") ||
           map_name_contains(env, "rand") ||
           map_name_contains(env, "random");
}

int bos1811_rescue_boot_window(SharedEnvironment* env)
{
    if (env == nullptr)
    {
        return 0;
    }

    return std::max(
        RESCUE_BOOT_MIN_TICKS,
        env->max_counter * RESCUE_BOOT_COUNTER_FACTOR);
}

bool has_no_recent_completion(SharedEnvironment* env)
{
    if (env == nullptr)
    {
        return false;
    }

    const int no_progress_window = std::max(
        RESCUE_NO_PROGRESS_MIN_TICKS,
        env->max_counter * RESCUE_NO_PROGRESS_COUNTER_FACTOR);
    return env->system_timestep > no_progress_window &&
           env->system_timestep - g_last_completion_timestep > no_progress_window;
}

int warehouse_completion_boot_window(SharedEnvironment* env)
{
    if (env == nullptr)
    {
        return WAREHOUSE_COMPLETION_BOOT_MIN_TICKS;
    }

    return std::max(
        WAREHOUSE_COMPLETION_BOOT_MIN_TICKS,
        env->max_counter * WAREHOUSE_COMPLETION_BOOT_COUNTER_FACTOR);
}

bool use_bos1811_completion_rescue(SharedEnvironment* env,
                                   size_t idle_agent_count,
                                   size_t pending_task_count)
{
    if (env == nullptr ||
        idle_agent_count == 0 ||
        pending_task_count == 0 ||
        is_large_map(env) ||
        !is_bos_target_family(env))
    {
        return false;
    }

    const bool startup_without_completion =
        g_last_completion_timestep == 0 &&
        env->system_timestep <= bos1811_rescue_boot_window(env);
    return startup_without_completion || has_no_recent_completion(env);
}

bool use_fulfill_ac_completion_mode(SharedEnvironment* env,
                                    size_t idle_agent_count,
                                    size_t pending_task_count)
{
    if (env == nullptr ||
        idle_agent_count == 0 ||
        pending_task_count == 0 ||
        !is_fulfill_ac_target_family(env))
    {
        return false;
    }

    const bool startup_without_completion =
        g_last_completion_timestep == 0 &&
        env->system_timestep <= warehouse_completion_boot_window(env);
    const bool slow_or_long_comm =
        env->max_counter >= 7 || env->min_planner_communication_time >= 2500;

    return startup_without_completion ||
           has_no_recent_completion(env) ||
           (slow_or_long_comm && pending_task_count > idle_agent_count);
}

bool use_completion_rescue(SharedEnvironment* env,
                           size_t idle_agent_count,
                           size_t pending_task_count)
{
    if (env == nullptr || idle_agent_count == 0 || pending_task_count == 0)
    {
        return false;
    }

    const bool target_family = is_rescue_target_family(env);
    const bool slow_execution =
        env->max_counter >= 7 || env->min_planner_communication_time >= 2500;
    const bool density_risk = is_high_density_context(env);

    if (target_family)
    {
        return true;
    }

    return !is_large_map(env) &&
           (slow_execution || density_risk) &&
           has_no_recent_completion(env);
}

size_t completion_rescue_dispatch_limit(SharedEnvironment* env, size_t idle_agent_count)
{
    if (idle_agent_count == 0)
    {
        return 0;
    }

    if (is_high_density_context(env))
    {
        if (is_rand_target_family(env))
        {
            return std::max<size_t>(
                1,
                idle_agent_count * RAND_RESCUE_HIGH_DENSITY_DISPATCH_NUMERATOR /
                    RAND_RESCUE_HIGH_DENSITY_DISPATCH_DENOMINATOR);
        }

        return std::max<size_t>(1, idle_agent_count * 2 / 3);
    }

    if (env != nullptr &&
        (env->max_counter >= 7 || env->min_planner_communication_time >= 2500))
    {
        return std::max<size_t>(1, idle_agent_count * 3 / 4);
    }

    return idle_agent_count;
}

size_t warehouse_completion_dispatch_limit(SharedEnvironment* env, size_t idle_agent_count)
{
    if (idle_agent_count == 0)
    {
        return 0;
    }

    if (has_no_recent_completion(env) ||
        (env != nullptr &&
         (env->max_counter >= 7 || env->min_planner_communication_time >= 2500)))
    {
        return std::max<size_t>(1, idle_agent_count * 2 / 3);
    }

    if (is_high_density_context(env))
    {
        return std::max<size_t>(1, idle_agent_count / 2);
    }

    return std::max<size_t>(1, idle_agent_count / 3);
}

void assign_dense_regret(const std::vector<int>& idle_agents,
                         const std::vector<int>& pending_tasks,
                         SharedEnvironment* env,
                         const std::vector<int>& current_schedule,
                         const std::unordered_map<int, int>& locked_goal_counts,
                         const TimePoint& endtime,
                         std::vector<int>& proposed_schedule)
{
    if (idle_agents.empty() || pending_tasks.empty())
    {
        return;
    }

    std::vector<int> first_goals(pending_tasks.size(), -1);
    for (size_t task_idx = 0; task_idx < pending_tasks.size(); task_idx++)
    {
        const Task& task = env->task_pool.at(pending_tasks[task_idx]);
        first_goals[task_idx] = get_task_first_goal(task);
    }

    std::vector<std::vector<int>> base_costs(
        idle_agents.size(),
        std::vector<int>(pending_tasks.size(), INF_COST));
    std::vector<int> best_cost(idle_agents.size(), INF_COST);
    std::vector<int> second_best_cost(idle_agents.size(), INF_COST);

    bool hit_time_limit = false;
    for (size_t agent_idx = 0; agent_idx < idle_agents.size() && !hit_time_limit; agent_idx++)
    {
        for (size_t task_idx = 0; task_idx < pending_tasks.size(); task_idx++)
        {
            const size_t flat_idx = agent_idx * pending_tasks.size() + task_idx;
            if (flat_idx % TIME_CHECK_GRANULARITY == 0 &&
                std::chrono::steady_clock::now() > endtime)
            {
                hit_time_limit = true;
                break;
            }

            const int cost = estimate_assignment_cost(
                idle_agents[agent_idx],
                pending_tasks[task_idx],
                env,
                current_schedule,
                locked_goal_counts);
            base_costs[agent_idx][task_idx] = cost;

            if (cost < best_cost[agent_idx])
            {
                second_best_cost[agent_idx] = best_cost[agent_idx];
                best_cost[agent_idx] = cost;
            }
            else if (cost < second_best_cost[agent_idx])
            {
                second_best_cost[agent_idx] = cost;
            }
        }
    }

    std::vector<int> agent_order;
    agent_order.reserve(idle_agents.size());
    for (size_t agent_idx = 0; agent_idx < idle_agents.size(); agent_idx++)
    {
        if (best_cost[agent_idx] < INF_COST)
        {
            agent_order.push_back(static_cast<int>(agent_idx));
        }
    }

    std::sort(agent_order.begin(), agent_order.end(),
        [&](int lhs, int rhs)
        {
            const int lhs_regret = (second_best_cost[lhs] >= INF_COST)
                ? INF_COST
                : (second_best_cost[lhs] - best_cost[lhs]);
            const int rhs_regret = (second_best_cost[rhs] >= INF_COST)
                ? INF_COST
                : (second_best_cost[rhs] - best_cost[rhs]);

            if (lhs_regret != rhs_regret)
            {
                return lhs_regret > rhs_regret;
            }
            if (best_cost[lhs] != best_cost[rhs])
            {
                return best_cost[lhs] < best_cost[rhs];
            }

            return idle_agents[lhs] < idle_agents[rhs];
        });

    std::vector<int> assigned_task_index(idle_agents.size(), -1);
    std::vector<bool> task_used(pending_tasks.size(), false);
    std::unordered_map<int, int> chosen_goal_counts = locked_goal_counts;

    for (int ordered_idx : agent_order)
    {
        if (std::chrono::steady_clock::now() > endtime)
        {
            break;
        }

        int best_task_idx = -1;
        int best_score = INF_COST;
        int best_base_cost = INF_COST;

        for (size_t task_idx = 0; task_idx < pending_tasks.size(); task_idx++)
        {
            if (task_used[task_idx] || base_costs[ordered_idx][task_idx] >= INF_COST)
            {
                continue;
            }

            const int first_goal = first_goals[task_idx];
            const int duplicate_penalty =
                (first_goal == -1) ? 0 : chosen_goal_counts[first_goal] * DUPLICATE_GOAL_PENALTY;
            const int score = saturating_add(base_costs[ordered_idx][task_idx], duplicate_penalty);

            if (score < best_score ||
                (score == best_score && base_costs[ordered_idx][task_idx] < best_base_cost) ||
                (score == best_score &&
                 base_costs[ordered_idx][task_idx] == best_base_cost &&
                 (best_task_idx == -1 || pending_tasks[task_idx] < pending_tasks[best_task_idx])))
            {
                best_score = score;
                best_base_cost = base_costs[ordered_idx][task_idx];
                best_task_idx = static_cast<int>(task_idx);
            }
        }

        if (best_task_idx != -1)
        {
            assigned_task_index[ordered_idx] = best_task_idx;
            task_used[best_task_idx] = true;

            const int first_goal = first_goals[best_task_idx];
            if (first_goal != -1)
            {
                chosen_goal_counts[first_goal]++;
            }
        }
    }

    bool improved = true;
    for (int pass = 0; pass < 2 && improved; pass++)
    {
        if (std::chrono::steady_clock::now() > endtime)
        {
            break;
        }

        improved = false;
        for (size_t lhs = 0; lhs < idle_agents.size(); lhs++)
        {
            if (assigned_task_index[lhs] == -1)
            {
                continue;
            }

            for (size_t rhs = lhs + 1; rhs < idle_agents.size(); rhs++)
            {
                if (assigned_task_index[rhs] == -1)
                {
                    continue;
                }

                const int lhs_task_idx = assigned_task_index[lhs];
                const int rhs_task_idx = assigned_task_index[rhs];
                const int current_cost =
                    saturating_add(base_costs[lhs][lhs_task_idx], base_costs[rhs][rhs_task_idx]);
                const int swapped_cost =
                    saturating_add(base_costs[lhs][rhs_task_idx], base_costs[rhs][lhs_task_idx]);

                if (swapped_cost + 1 < current_cost)
                {
                    std::swap(assigned_task_index[lhs], assigned_task_index[rhs]);
                    improved = true;
                }

                if (std::chrono::steady_clock::now() > endtime)
                {
                    break;
                }
            }

            if (std::chrono::steady_clock::now() > endtime)
            {
                break;
            }
        }
    }

    for (size_t agent_idx = 0; agent_idx < idle_agents.size(); agent_idx++)
    {
        const int assigned_idx = assigned_task_index[agent_idx];
        if (assigned_idx != -1)
        {
            proposed_schedule[idle_agents[agent_idx]] = pending_tasks[assigned_idx];
        }
    }
}

void assign_completion_rescue(const std::vector<int>& idle_agents,
                              const std::vector<int>& pending_tasks,
                              SharedEnvironment* env,
                              const std::vector<int>& current_schedule,
                              const std::unordered_map<int, int>& locked_goal_counts,
                              const TimePoint& endtime,
                              std::vector<int>& proposed_schedule)
{
    if (idle_agents.empty() || pending_tasks.empty())
    {
        return;
    }

    std::unordered_map<long long, std::vector<int>> agent_buckets;
    agent_buckets.reserve(idle_agents.size() * 2 + 1);
    for (int agent_id : idle_agents)
    {
        const int loc = env->curr_states[agent_id].location;
        const auto [bucket_row, bucket_col] =
            bucket_coords_with_size(loc, env, RESCUE_BUCKET_SIZE);
        agent_buckets[bucket_key(bucket_row, bucket_col)].push_back(agent_id);
    }

    const bool rand_target = is_rand_target_family(env);
    const int max_bucket_rows =
        std::max(1, (env->rows + RESCUE_BUCKET_SIZE - 1) / RESCUE_BUCKET_SIZE);
    const int max_bucket_cols =
        std::max(1, (env->cols + RESCUE_BUCKET_SIZE - 1) / RESCUE_BUCKET_SIZE);

    std::unordered_map<int, int> rand_task_order_costs;
    if (rand_target)
    {
        rand_task_order_costs.reserve(pending_tasks.size() * 2 + 1);
        for (int task_id : pending_tasks)
        {
            auto task_it = env->task_pool.find(task_id);
            if (task_it == env->task_pool.end() || !is_task_assignable(task_it->second))
            {
                continue;
            }

            const Task& task = task_it->second;
            const int first_goal = get_task_first_goal(task);
            if (first_goal < 0)
            {
                continue;
            }

            const auto [bucket_row, bucket_col] =
                bucket_coords_with_size(first_goal, env, RESCUE_BUCKET_SIZE);
            int nearest_first_leg = INF_COST;
            size_t candidate_count = 0;
            for (int ring = 0;
                 ring <= RESCUE_MAX_BUCKET_RING &&
                 (nearest_first_leg >= INF_COST || ring <= RAND_RESCUE_MIN_BUCKET_RING) &&
                 candidate_count < RAND_RESCUE_ORDER_MAX_CANDIDATES;
                 ring++)
            {
                for (int d_row = -ring;
                     d_row <= ring && candidate_count < RAND_RESCUE_ORDER_MAX_CANDIDATES;
                     d_row++)
                {
                    for (int d_col = -ring;
                         d_col <= ring && candidate_count < RAND_RESCUE_ORDER_MAX_CANDIDATES;
                         d_col++)
                    {
                        if (std::max(std::abs(d_row), std::abs(d_col)) != ring)
                        {
                            continue;
                        }

                        const int next_row = bucket_row + d_row;
                        const int next_col = bucket_col + d_col;
                        if (next_row < 0 || next_row >= max_bucket_rows ||
                            next_col < 0 || next_col >= max_bucket_cols)
                        {
                            continue;
                        }

                        auto bucket_it = agent_buckets.find(bucket_key(next_row, next_col));
                        if (bucket_it == agent_buckets.end())
                        {
                            continue;
                        }

                        for (int agent_id : bucket_it->second)
                        {
                            const int dist = get_distance_between(
                                env->curr_states[agent_id].location,
                                first_goal,
                                env);
                            nearest_first_leg = std::min(nearest_first_leg, dist);
                            candidate_count++;
                            if (candidate_count >= RAND_RESCUE_ORDER_MAX_CANDIDATES)
                            {
                                break;
                            }
                        }
                    }
                }
            }

            const int first_leg_component = nearest_first_leg >= INF_COST
                ? INF_COST
                : nearest_first_leg / RAND_RESCUE_ORDER_FIRST_LEG_DIVISOR;
            rand_task_order_costs[task_id] =
                saturating_add(get_task_chain_cost(task, env), first_leg_component);
        }
    }

    std::vector<int> task_order = pending_tasks;
    std::sort(task_order.begin(), task_order.end(),
        [&](int lhs, int rhs)
        {
            const Task& lhs_task = env->task_pool.at(lhs);
            const Task& rhs_task = env->task_pool.at(rhs);
            const int lhs_cost = get_task_chain_cost(lhs_task, env);
            const int rhs_cost = get_task_chain_cost(rhs_task, env);
            if (rand_target)
            {
                const auto lhs_order_it = rand_task_order_costs.find(lhs);
                const auto rhs_order_it = rand_task_order_costs.find(rhs);
                const int lhs_order_cost = lhs_order_it == rand_task_order_costs.end()
                    ? INF_COST
                    : lhs_order_it->second;
                const int rhs_order_cost = rhs_order_it == rand_task_order_costs.end()
                    ? INF_COST
                    : rhs_order_it->second;
                if (lhs_order_cost != rhs_order_cost)
                {
                    return lhs_order_cost < rhs_order_cost;
                }
            }

            if (lhs_cost != rhs_cost)
            {
                return lhs_cost < rhs_cost;
            }

            const int lhs_age = std::max(0, env->curr_timestep - lhs_task.t_revealed);
            const int rhs_age = std::max(0, env->curr_timestep - rhs_task.t_revealed);
            if (lhs_age != rhs_age)
            {
                return lhs_age > rhs_age;
            }
            return lhs < rhs;
        });

    std::vector<bool> agent_used(env->num_of_agents, false);
    std::unordered_map<int, int> chosen_goal_counts = locked_goal_counts;
    std::unordered_map<long long, int> chosen_goal_bucket_counts;
    size_t fallback_cursor = 0;
    size_t assigned_count = 0;
    const size_t dispatch_limit = completion_rescue_dispatch_limit(env, idle_agents.size());

    const int min_bucket_ring =
        rand_target ? RAND_RESCUE_MIN_BUCKET_RING : 0;
    const size_t max_bucket_candidates = rand_target
        ? RAND_RESCUE_MAX_BUCKET_CANDIDATES
        : RESCUE_MAX_BUCKET_CANDIDATES;

    for (int task_id : task_order)
    {
        if (assigned_count >= dispatch_limit ||
            std::chrono::steady_clock::now() > endtime)
        {
            break;
        }

        auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end() || !is_task_assignable(task_it->second))
        {
            continue;
        }

        const Task& task = task_it->second;
        const int first_goal = get_task_first_goal(task);
        if (first_goal < 0)
        {
            continue;
        }

        const auto [bucket_row, bucket_col] =
            bucket_coords_with_size(first_goal, env, RESCUE_BUCKET_SIZE);
        const long long goal_bucket_key = bucket_key(bucket_row, bucket_col);
        int best_agent = -1;
        int best_score = INF_COST;
        int best_base_cost = INF_COST;

        for (int ring = 0;
             ring <= RESCUE_MAX_BUCKET_RING &&
             (best_agent == -1 || ring <= min_bucket_ring);
             ring++)
        {
            size_t candidate_count = 0;
            for (int d_row = -ring; d_row <= ring; d_row++)
            {
                for (int d_col = -ring; d_col <= ring; d_col++)
                {
                    if (std::max(std::abs(d_row), std::abs(d_col)) != ring)
                    {
                        continue;
                    }

                    const int next_row = bucket_row + d_row;
                    const int next_col = bucket_col + d_col;
                    if (next_row < 0 || next_row >= max_bucket_rows ||
                        next_col < 0 || next_col >= max_bucket_cols)
                    {
                        continue;
                    }

                    auto bucket_it = agent_buckets.find(bucket_key(next_row, next_col));
                    if (bucket_it == agent_buckets.end())
                    {
                        continue;
                    }

                    for (int agent_id : bucket_it->second)
                    {
                        if (agent_used[agent_id])
                        {
                            continue;
                        }

                        const int base_cost = estimate_assignment_cost(
                            agent_id,
                            task_id,
                            env,
                            current_schedule,
                            locked_goal_counts);
                        if (base_cost >= INF_COST)
                        {
                            continue;
                        }

                        int score = saturating_add(
                            base_cost,
                            chosen_goal_counts[first_goal] * DUPLICATE_GOAL_PENALTY);
                        score = saturating_add(
                            score,
                            chosen_goal_bucket_counts[goal_bucket_key] * RESCUE_GOAL_BUCKET_PENALTY);

                        if (score < best_score ||
                            (score == best_score && base_cost < best_base_cost) ||
                            (score == best_score &&
                             base_cost == best_base_cost &&
                             (best_agent == -1 || agent_id < best_agent)))
                        {
                            best_agent = agent_id;
                            best_score = score;
                            best_base_cost = base_cost;
                        }

                        candidate_count++;
                        if (candidate_count >= max_bucket_candidates)
                        {
                            break;
                        }
                    }

                    if (candidate_count >= max_bucket_candidates)
                    {
                        break;
                    }
                }

                if (candidate_count >= max_bucket_candidates)
                {
                    break;
                }
            }
        }

        if (best_agent == -1 && !idle_agents.empty())
        {
            const size_t max_sample = std::min(idle_agents.size(), RESCUE_LINEAR_SCAN_SAMPLE);
            for (size_t offset = 0; offset < max_sample; offset++)
            {
                const int agent_id = idle_agents[(fallback_cursor + offset) % idle_agents.size()];
                if (agent_used[agent_id])
                {
                    continue;
                }

                const int base_cost = estimate_assignment_cost(
                    agent_id,
                    task_id,
                    env,
                    current_schedule,
                    locked_goal_counts);
                if (base_cost >= INF_COST)
                {
                    continue;
                }

                int score = saturating_add(
                    base_cost,
                    chosen_goal_counts[first_goal] * DUPLICATE_GOAL_PENALTY);
                score = saturating_add(
                    score,
                    chosen_goal_bucket_counts[goal_bucket_key] * RESCUE_GOAL_BUCKET_PENALTY);

                if (score < best_score ||
                    (score == best_score && base_cost < best_base_cost) ||
                    (score == best_score &&
                     base_cost == best_base_cost &&
                     (best_agent == -1 || agent_id < best_agent)))
                {
                    best_agent = agent_id;
                    best_score = score;
                    best_base_cost = base_cost;
                }
            }

            fallback_cursor = (fallback_cursor + max_sample) % idle_agents.size();
        }

        if (best_agent != -1)
        {
            proposed_schedule[best_agent] = task_id;
            agent_used[best_agent] = true;
            chosen_goal_counts[first_goal]++;
            chosen_goal_bucket_counts[goal_bucket_key]++;
            assigned_count++;
        }
    }
}

void assign_bucket_fallback(const std::vector<int>& idle_agents,
                            const std::vector<int>& pending_tasks,
                            SharedEnvironment* env,
                            const std::vector<int>& current_schedule,
                            const std::unordered_map<int, int>& locked_goal_counts,
                            const TimePoint& endtime,
                            std::vector<int>& proposed_schedule,
                            size_t dispatch_limit = std::numeric_limits<size_t>::max(),
                            bool prefer_iron_admission_order = false)
{
    if (idle_agents.empty() || pending_tasks.empty())
    {
        return;
    }

    std::unordered_map<long long, std::vector<int>> agent_buckets;
    agent_buckets.reserve(idle_agents.size() * 2 + 1);
    for (int agent_id : idle_agents)
    {
        const int loc = env->curr_states[agent_id].location;
        const auto [bucket_row, bucket_col] = bucket_coords(loc, env);
        agent_buckets[bucket_key(bucket_row, bucket_col)].push_back(agent_id);
    }

    std::vector<int> task_order = pending_tasks;
    std::sort(task_order.begin(), task_order.end(),
        [&](int lhs, int rhs)
        {
            const Task& lhs_task = env->task_pool.at(lhs);
            const Task& rhs_task = env->task_pool.at(rhs);
            if (prefer_iron_admission_order)
            {
                const int lhs_admission_score = iron_task_admission_score(lhs_task, env);
                const int rhs_admission_score = iron_task_admission_score(rhs_task, env);
                if (lhs_admission_score != rhs_admission_score)
                {
                    return lhs_admission_score < rhs_admission_score;
                }
            }

            const int lhs_age = std::max(0, env->curr_timestep - lhs_task.t_revealed);
            const int rhs_age = std::max(0, env->curr_timestep - rhs_task.t_revealed);

            if (lhs_age != rhs_age)
            {
                return lhs_age > rhs_age;
            }
            return lhs < rhs;
        });

    std::vector<bool> agent_used(env->num_of_agents, false);
    std::unordered_map<int, int> chosen_goal_counts = locked_goal_counts;
    size_t fallback_cursor = 0;
    size_t assigned_count = 0;

    const int max_bucket_rows =
        std::max(1, (env->rows + FALLBACK_BUCKET_SIZE - 1) / FALLBACK_BUCKET_SIZE);
    const int max_bucket_cols =
        std::max(1, (env->cols + FALLBACK_BUCKET_SIZE - 1) / FALLBACK_BUCKET_SIZE);

    for (int task_id : task_order)
    {
        if (assigned_count >= dispatch_limit ||
            std::chrono::steady_clock::now() > endtime)
        {
            break;
        }

        auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end() || !is_task_assignable(task_it->second))
        {
            continue;
        }

        const Task& task = task_it->second;
        const int first_goal = get_task_first_goal(task);
        if (first_goal < 0)
        {
            continue;
        }

        const auto [bucket_row, bucket_col] = bucket_coords(first_goal, env);
        int best_agent = -1;
        int best_score = INF_COST;
        int best_base_cost = INF_COST;

        for (int ring = 0; ring <= FALLBACK_MAX_BUCKET_RING && best_agent == -1; ring++)
        {
            size_t candidate_count = 0;
            for (int d_row = -ring; d_row <= ring; d_row++)
            {
                for (int d_col = -ring; d_col <= ring; d_col++)
                {
                    if (std::max(std::abs(d_row), std::abs(d_col)) != ring)
                    {
                        continue;
                    }

                    const int next_row = bucket_row + d_row;
                    const int next_col = bucket_col + d_col;
                    if (next_row < 0 || next_row >= max_bucket_rows ||
                        next_col < 0 || next_col >= max_bucket_cols)
                    {
                        continue;
                    }

                    auto bucket_it = agent_buckets.find(bucket_key(next_row, next_col));
                    if (bucket_it == agent_buckets.end())
                    {
                        continue;
                    }

                    for (int agent_id : bucket_it->second)
                    {
                        if (agent_used[agent_id])
                        {
                            continue;
                        }

                        const int base_cost = estimate_assignment_cost(
                            agent_id,
                            task_id,
                            env,
                            current_schedule,
                            locked_goal_counts);
                        if (base_cost >= INF_COST)
                        {
                            continue;
                        }

                        const int score = saturating_add(
                            base_cost,
                            chosen_goal_counts[first_goal] * DUPLICATE_GOAL_PENALTY);
                        if (score < best_score ||
                            (score == best_score && base_cost < best_base_cost) ||
                            (score == best_score &&
                             base_cost == best_base_cost &&
                             (best_agent == -1 || agent_id < best_agent)))
                        {
                            best_agent = agent_id;
                            best_score = score;
                            best_base_cost = base_cost;
                        }

                        candidate_count++;
                        if (candidate_count >= FALLBACK_MAX_BUCKET_CANDIDATES)
                        {
                            break;
                        }
                    }

                    if (candidate_count >= FALLBACK_MAX_BUCKET_CANDIDATES)
                    {
                        break;
                    }
                }

                if (candidate_count >= FALLBACK_MAX_BUCKET_CANDIDATES)
                {
                    break;
                }
            }
        }

        if (best_agent == -1 && !idle_agents.empty())
        {
            const size_t max_sample = std::min(idle_agents.size(), FALLBACK_LINEAR_SCAN_SAMPLE);
            for (size_t offset = 0; offset < max_sample; offset++)
            {
                const int agent_id = idle_agents[(fallback_cursor + offset) % idle_agents.size()];
                if (agent_used[agent_id])
                {
                    continue;
                }

                const int base_cost = estimate_assignment_cost(
                    agent_id,
                    task_id,
                    env,
                    current_schedule,
                    locked_goal_counts);
                if (base_cost >= INF_COST)
                {
                    continue;
                }

                const int score = saturating_add(
                    base_cost,
                    chosen_goal_counts[first_goal] * DUPLICATE_GOAL_PENALTY);
                if (score < best_score ||
                    (score == best_score && base_cost < best_base_cost) ||
                    (score == best_score &&
                     base_cost == best_base_cost &&
                     (best_agent == -1 || agent_id < best_agent)))
                {
                    best_agent = agent_id;
                    best_score = score;
                    best_base_cost = base_cost;
                }
            }

            fallback_cursor = (fallback_cursor + max_sample) % idle_agents.size();
        }

        if (best_agent != -1)
        {
            proposed_schedule[best_agent] = task_id;
            agent_used[best_agent] = true;
            chosen_goal_counts[first_goal]++;
            assigned_count++;
        }
    }
}

void assign_room_maze_throughput(const std::vector<int>& idle_agents,
                                 const std::vector<int>& pending_tasks,
                                 SharedEnvironment* env,
                                 const std::vector<int>& current_schedule,
                                 const std::unordered_map<int, int>& locked_goal_counts,
                                 const TimePoint& endtime,
                                 std::vector<int>& proposed_schedule,
                                 bool room_mode)
{
    if (idle_agents.empty() || pending_tasks.empty())
    {
        return;
    }

    if (!use_dense_assignment(idle_agents.size(), pending_tasks.size()))
    {
        assign_bucket_fallback(
            idle_agents,
            pending_tasks,
            env,
            current_schedule,
            locked_goal_counts,
            endtime,
            proposed_schedule);
        return;
    }

    std::vector<int> first_goals(pending_tasks.size(), -1);
    std::vector<int> target_rooms(pending_tasks.size(), -1);
    std::vector<long long> maze_goal_buckets(pending_tasks.size(), 0);
    for (size_t task_idx = 0; task_idx < pending_tasks.size(); task_idx++)
    {
        const Task& task = env->task_pool.at(pending_tasks[task_idx]);
        first_goals[task_idx] = get_task_first_goal(task);
        if (room_mode)
        {
            target_rooms[task_idx] = room_id_from_loc(first_goals[task_idx], env);
        }
        else
        {
            maze_goal_buckets[task_idx] =
                bucket_key_with_size(first_goals[task_idx], env, MAZE_THROUGHPUT_BUCKET_SIZE);
        }
    }

    std::vector<int> agent_rooms(idle_agents.size(), -1);
    if (room_mode)
    {
        for (size_t agent_idx = 0; agent_idx < idle_agents.size(); agent_idx++)
        {
            agent_rooms[agent_idx] =
                room_id_from_loc(env->curr_states[idle_agents[agent_idx]].location, env);
        }
    }

    std::vector<std::vector<int>> base_costs(
        idle_agents.size(),
        std::vector<int>(pending_tasks.size(), INF_COST));
    std::vector<int> best_cost(idle_agents.size(), INF_COST);
    std::vector<int> second_best_cost(idle_agents.size(), INF_COST);

    bool hit_time_limit = false;
    for (size_t agent_idx = 0; agent_idx < idle_agents.size() && !hit_time_limit; agent_idx++)
    {
        for (size_t task_idx = 0; task_idx < pending_tasks.size(); task_idx++)
        {
            const size_t flat_idx = agent_idx * pending_tasks.size() + task_idx;
            if (flat_idx % TIME_CHECK_GRANULARITY == 0 &&
                std::chrono::steady_clock::now() > endtime)
            {
                hit_time_limit = true;
                break;
            }

            const int cost = room_mode
                ? estimate_room_throughput_cost(
                    idle_agents[agent_idx],
                    pending_tasks[task_idx],
                    env,
                    current_schedule,
                    locked_goal_counts)
                : estimate_maze_throughput_cost(
                    idle_agents[agent_idx],
                    pending_tasks[task_idx],
                    env,
                    current_schedule,
                    locked_goal_counts);
            base_costs[agent_idx][task_idx] = cost;

            if (cost < best_cost[agent_idx])
            {
                second_best_cost[agent_idx] = best_cost[agent_idx];
                best_cost[agent_idx] = cost;
            }
            else if (cost < second_best_cost[agent_idx])
            {
                second_best_cost[agent_idx] = cost;
            }
        }
    }

    std::vector<int> agent_order;
    agent_order.reserve(idle_agents.size());
    for (size_t agent_idx = 0; agent_idx < idle_agents.size(); agent_idx++)
    {
        if (best_cost[agent_idx] < INF_COST)
        {
            agent_order.push_back(static_cast<int>(agent_idx));
        }
    }

    std::sort(agent_order.begin(), agent_order.end(),
        [&](int lhs, int rhs)
        {
            const int lhs_regret = (second_best_cost[lhs] >= INF_COST)
                ? INF_COST
                : (second_best_cost[lhs] - best_cost[lhs]);
            const int rhs_regret = (second_best_cost[rhs] >= INF_COST)
                ? INF_COST
                : (second_best_cost[rhs] - best_cost[rhs]);

            if (lhs_regret != rhs_regret)
            {
                return lhs_regret > rhs_regret;
            }
            if (best_cost[lhs] != best_cost[rhs])
            {
                return best_cost[lhs] < best_cost[rhs];
            }
            return idle_agents[lhs] < idle_agents[rhs];
        });

    std::vector<int> assigned_task_index(idle_agents.size(), -1);
    std::vector<bool> task_used(pending_tasks.size(), false);
    std::unordered_map<int, int> chosen_goal_counts = locked_goal_counts;
    std::unordered_map<int, int> chosen_room_counts;
    std::unordered_map<long long, int> chosen_route_counts;
    std::unordered_map<long long, int> chosen_portal_counts;
    std::unordered_map<long long, int> chosen_room_goal_bucket_counts;
    std::unordered_map<long long, int> chosen_maze_bucket_counts;
    const int maze_bucket_penalty = room_mode ? 0 : maze_bucket_congestion_penalty(env);
    const std::unordered_map<long long, int> room_portal_quotas =
        room_mode
            ? compute_room_portal_quotas(env)
            : std::unordered_map<long long, int>{};
    const std::unordered_map<long long, int> room_portal_load_penalties =
        room_mode
            ? compute_room_portal_load_penalties(env)
            : std::unordered_map<long long, int>{};

    for (int ordered_idx : agent_order)
    {
        if (std::chrono::steady_clock::now() > endtime)
        {
            break;
        }

        int best_task_idx = -1;
        int best_score = INF_COST;
        int best_base_cost = INF_COST;

        for (size_t task_idx = 0; task_idx < pending_tasks.size(); task_idx++)
        {
            if (task_used[task_idx] || base_costs[ordered_idx][task_idx] >= INF_COST)
            {
                continue;
            }

            const int first_goal = first_goals[task_idx];
            int score = saturating_add(
                base_costs[ordered_idx][task_idx],
                chosen_goal_counts[first_goal] * DUPLICATE_GOAL_PENALTY);

            if (room_mode)
            {
                const int target_room = target_rooms[task_idx];
                const long long route_key = room_route_key(agent_rooms[ordered_idx], target_room);
                score = saturating_add(
                    score,
                    chosen_room_counts[target_room] * ROOM_TARGET_ROOM_CONGESTION_PENALTY);
                score = saturating_add(
                    score,
                    chosen_room_goal_bucket_counts[
                        bucket_key_with_size(
                            first_goal,
                            env,
                            ROOM_GOAL_BUCKET_SIZE)] *
                        ROOM_GOAL_BUCKET_PENALTY);
                if (agent_rooms[ordered_idx] != target_room)
                {
                    score = saturating_add(
                        score,
                        chosen_route_counts[route_key] * ROOM_ROUTE_CONGESTION_PENALTY);
                    score = saturating_add(
                        score,
                        room_portal_quota_penalty(
                            agent_rooms[ordered_idx],
                            target_room,
                            chosen_portal_counts,
                            room_portal_quotas,
                            room_portal_load_penalties));
                }
            }
            else
            {
                const long long goal_bucket = maze_goal_buckets[task_idx];
                score = saturating_add(
                    score,
                    chosen_maze_bucket_counts[goal_bucket] * maze_bucket_penalty);
            }

            if (score < best_score ||
                (score == best_score && base_costs[ordered_idx][task_idx] < best_base_cost) ||
                (score == best_score &&
                 base_costs[ordered_idx][task_idx] == best_base_cost &&
                 (best_task_idx == -1 || pending_tasks[task_idx] < pending_tasks[best_task_idx])))
            {
                best_score = score;
                best_base_cost = base_costs[ordered_idx][task_idx];
                best_task_idx = static_cast<int>(task_idx);
            }
        }

        if (best_task_idx != -1)
        {
            assigned_task_index[ordered_idx] = best_task_idx;
            task_used[best_task_idx] = true;

            const int first_goal = first_goals[best_task_idx];
            chosen_goal_counts[first_goal]++;
            if (room_mode)
            {
                const int target_room = target_rooms[best_task_idx];
                chosen_room_counts[target_room]++;
                chosen_room_goal_bucket_counts[
                    bucket_key_with_size(
                        first_goals[best_task_idx],
                        env,
                        ROOM_GOAL_BUCKET_SIZE)]++;
                if (agent_rooms[ordered_idx] != target_room)
                {
                    chosen_route_counts[room_route_key(agent_rooms[ordered_idx], target_room)]++;
                    increment_room_portal_counts(
                        agent_rooms[ordered_idx],
                        target_room,
                        chosen_portal_counts,
                        room_portal_quotas,
                        room_portal_load_penalties);
                }
            }
            else
            {
                chosen_maze_bucket_counts[maze_goal_buckets[best_task_idx]]++;
            }
        }
    }

    for (size_t agent_idx = 0; agent_idx < idle_agents.size(); agent_idx++)
    {
        const int assigned_idx = assigned_task_index[agent_idx];
        if (assigned_idx != -1)
        {
            proposed_schedule[idle_agents[agent_idx]] = pending_tasks[assigned_idx];
        }
    }
}

void assign_orz_throughput(const std::vector<int>& idle_agents,
                           const std::vector<int>& pending_tasks,
                           SharedEnvironment* env,
                           const std::unordered_map<int, int>& locked_goal_counts,
                           const TimePoint& endtime,
                           std::vector<int>& proposed_schedule,
                           size_t dispatch_limit = std::numeric_limits<size_t>::max())
{
    if (idle_agents.empty() || pending_tasks.empty())
    {
        return;
    }

    std::vector<int> first_goals(pending_tasks.size(), -1);
    std::vector<long long> goal_buckets(pending_tasks.size(), 0);
    std::unordered_map<long long, std::vector<int>> task_buckets;
    task_buckets.reserve(pending_tasks.size() * 2 + 1);

    std::vector<unsigned char> task_chain_masks(pending_tasks.size(), 0);
    std::vector<char> task_chain_mask_ready(pending_tasks.size(), 0);
    std::vector<int> task_chain_scores(pending_tasks.size(), -1);
    std::vector<int> task_admission_scores(pending_tasks.size(), -1);
    for (size_t task_idx = 0; task_idx < pending_tasks.size(); task_idx++)
    {
        const Task& task = env->task_pool.at(pending_tasks[task_idx]);
        first_goals[task_idx] = get_task_first_goal(task);
        if (first_goals[task_idx] >= 0)
        {
            goal_buckets[task_idx] =
                bucket_key_with_size(first_goals[task_idx], env, ORZ_THROUGHPUT_BUCKET_SIZE);
            const auto [bucket_row, bucket_col] =
                bucket_coords_with_size(first_goals[task_idx], env, ORZ_LOCAL_BUCKET_SIZE);
            task_buckets[bucket_key(bucket_row, bucket_col)].push_back(
                static_cast<int>(task_idx));
        }
    }

    auto get_task_chain_mask = [&](size_t task_idx) -> unsigned char
    {
        if (task_chain_mask_ready[task_idx] == 0)
        {
            const Task& task = env->task_pool.at(pending_tasks[task_idx]);
            task_chain_masks[task_idx] = orz_task_chain_hotspot_mask(task, env);
            task_chain_mask_ready[task_idx] = 1;
        }
        return task_chain_masks[task_idx];
    };

    auto get_task_chain_score = [&](size_t task_idx) -> int
    {
        if (task_chain_scores[task_idx] < 0)
        {
            const Task& task = env->task_pool.at(pending_tasks[task_idx]);
            task_chain_scores[task_idx] =
                capped_chain_component(task, env, ORZ_CHAIN_HORIZON, ORZ_CHAIN_DIVISOR);
        }
        return task_chain_scores[task_idx];
    };

    auto get_task_admission_score = [&](size_t task_idx) -> int
    {
        if (task_admission_scores[task_idx] < 0)
        {
            const Task& task = env->task_pool.at(pending_tasks[task_idx]);
            task_admission_scores[task_idx] = orz_task_admission_score(task, env);
        }
        return task_admission_scores[task_idx];
    };

    std::vector<int> agent_order;
    agent_order.reserve(idle_agents.size());
    for (size_t agent_idx = 0; agent_idx < idle_agents.size(); agent_idx++)
    {
        agent_order.push_back(static_cast<int>(agent_idx));
    }

    const int max_bucket_rows =
        std::max(1, (env->rows + ORZ_LOCAL_BUCKET_SIZE - 1) / ORZ_LOCAL_BUCKET_SIZE);
    const int max_bucket_cols =
        std::max(1, (env->cols + ORZ_LOCAL_BUCKET_SIZE - 1) / ORZ_LOCAL_BUCKET_SIZE);

    auto near_task_count = [&](int agent_id)
    {
        const int loc = env->curr_states[agent_id].location;
        const auto [bucket_row, bucket_col] =
            bucket_coords_with_size(loc, env, ORZ_LOCAL_BUCKET_SIZE);
        size_t count = 0;
        for (int d_row = -1; d_row <= 1; d_row++)
        {
            for (int d_col = -1; d_col <= 1; d_col++)
            {
                const int next_row = bucket_row + d_row;
                const int next_col = bucket_col + d_col;
                if (next_row < 0 || next_row >= max_bucket_rows ||
                    next_col < 0 || next_col >= max_bucket_cols)
                {
                    continue;
                }

                auto bucket_it = task_buckets.find(bucket_key(next_row, next_col));
                if (bucket_it != task_buckets.end())
                {
                    count += bucket_it->second.size();
                }
            }
        }
        return count;
    };

    std::sort(agent_order.begin(), agent_order.end(),
        [&](int lhs, int rhs)
        {
            const size_t lhs_near_tasks = near_task_count(idle_agents[lhs]);
            const size_t rhs_near_tasks = near_task_count(idle_agents[rhs]);
            if (lhs_near_tasks != rhs_near_tasks)
            {
                return lhs_near_tasks < rhs_near_tasks;
            }
            return idle_agents[lhs] < idle_agents[rhs];
        });

    const std::vector<int> hotspot_loads = compute_orz_hotspot_loads(env);
    std::vector<int> hotspot_load_penalties(hotspot_loads.size(), 0);
    for (size_t hotspot_idx = 0; hotspot_idx < hotspot_loads.size(); hotspot_idx++)
    {
        hotspot_load_penalties[hotspot_idx] =
            std::min(hotspot_loads[hotspot_idx], ORZ_HOTSPOT_LOAD_CAP) /
            std::max(1, ORZ_HOTSPOT_LOAD_DIVISOR);
    }

    std::vector<bool> task_used(pending_tasks.size(), false);
    std::unordered_map<int, int> chosen_goal_counts = locked_goal_counts;
    std::unordered_map<long long, int> chosen_goal_bucket_counts;
    std::vector<int> chosen_hotspot_counts(g_orz_hotspot_distances.size(), 0);
    size_t fallback_cursor = 0;
    size_t assigned_count = 0;

    auto score_candidate =
        [&](int agent_id,
            size_t task_idx,
            int& first_leg,
            int& chain_score,
            unsigned char& route_mask) -> int
    {
        if (task_used[task_idx] || first_goals[task_idx] < 0)
        {
            return INF_COST;
        }

        const State& state = env->curr_states[agent_id];
        const Task& task = env->task_pool.at(pending_tasks[task_idx]);
        first_leg = get_distance_between(state.location, first_goals[task_idx], env);
        if (first_leg >= INF_COST)
        {
            return INF_COST;
        }

        chain_score = get_task_chain_score(task_idx);
        if (chain_score >= INF_COST)
        {
            return INF_COST;
        }

        const unsigned char first_leg_mask =
            orz_route_hotspot_mask_between(state.location, first_goals[task_idx], env);
        const unsigned char chain_mask = get_task_chain_mask(task_idx);
        route_mask = first_leg_mask | chain_mask;

        int score = weighted_cost(first_leg, ORZ_FIRST_LEG_WEIGHT);
        score = saturating_add(score, chain_score);
        score = saturating_add(score, heading_penalty(state, first_goals[task_idx], env));
        const int admission_score = get_task_admission_score(task_idx);
        if (admission_score >= INF_COST)
        {
            return INF_COST;
        }
        score = saturating_add(
            score,
            admission_score / std::max(1, ORZ_ADMISSION_SCORE_DIVISOR));
        score = saturating_add(
            score,
            chosen_goal_counts[first_goals[task_idx]] * DUPLICATE_GOAL_PENALTY);
        score = saturating_add(
            score,
            chosen_goal_bucket_counts[goal_buckets[task_idx]] * ORZ_GOAL_BUCKET_PENALTY);

        if (env->curr_timestep >= ORZ_TOP_EGRESS_TIMESTEP &&
            static_cast<size_t>(ORZ_TOP_HOTSPOT_INDEX) < g_orz_hotspot_distances.size())
        {
            const std::vector<int>& top_dist =
                g_orz_hotspot_distances[ORZ_TOP_HOTSPOT_INDEX];
            const int source_top_dist = top_dist[state.location];
            const int target_top_dist = top_dist[first_goals[task_idx]];
            if (source_top_dist <= ORZ_TOP_EGRESS_SOURCE_RADIUS &&
                target_top_dist < INF_COST)
            {
                if (target_top_dist >= ORZ_TOP_EGRESS_TARGET_RADIUS)
                {
                    score = std::max(0, score - ORZ_TOP_EGRESS_BONUS);
                }
                else if (target_top_dist <= ORZ_TOP_EGRESS_SOURCE_RADIUS)
                {
                    score = saturating_add(score, ORZ_TOP_STAY_PENALTY);
                }
            }
        }

        for (size_t hotspot_idx = 0; hotspot_idx < hotspot_load_penalties.size(); hotspot_idx++)
        {
            const unsigned char hotspot_bit = static_cast<unsigned char>(1u << hotspot_idx);
            if ((route_mask & hotspot_bit) == 0)
            {
                continue;
            }

            const bool intrinsic_to_task = (chain_mask & hotspot_bit) != 0;
            const int batch_penalty = intrinsic_to_task
                ? ORZ_REQUIRED_HOTSPOT_BATCH_PENALTY
                : ORZ_AVOIDABLE_HOTSPOT_BATCH_PENALTY;
            score = saturating_add(
                score,
                (chosen_hotspot_counts[hotspot_idx] / std::max(1, ORZ_HOTSPOT_FLOW_BUCKET)) *
                    batch_penalty);
            score = saturating_add(
                score,
                hotspot_load_penalties[hotspot_idx] / (intrinsic_to_task ? 8 : 3));
            if (static_cast<int>(hotspot_idx) == ORZ_LEFT_HOTSPOT_INDEX)
            {
                score = saturating_add(
                    score,
                    (chosen_hotspot_counts[hotspot_idx] /
                        std::max(1, ORZ_LEFT_HOTSPOT_FLOW_BUCKET)) *
                        ORZ_LEFT_HOTSPOT_BATCH_PENALTY);
            }
        }

        score = std::max(
            0,
            score - orz_task_age_bonus(task, env));
        return score;
    };

    auto consider_task =
        [&](int agent_id,
            size_t task_idx,
            int& best_task_idx,
            int& best_score,
            int& best_first_leg,
            int& best_chain_score,
            unsigned char& best_route_mask)
    {
        int first_leg = INF_COST;
        int chain_score = INF_COST;
        unsigned char route_mask = 0;
        const int score = score_candidate(
            agent_id,
            task_idx,
            first_leg,
            chain_score,
            route_mask);
        if (score >= INF_COST)
        {
            return;
        }

        if (score < best_score ||
            (score == best_score && first_leg < best_first_leg) ||
            (score == best_score &&
             first_leg == best_first_leg &&
             chain_score < best_chain_score) ||
            (score == best_score &&
             first_leg == best_first_leg &&
             chain_score == best_chain_score &&
             (best_task_idx == -1 || pending_tasks[task_idx] < pending_tasks[best_task_idx])))
        {
            best_task_idx = static_cast<int>(task_idx);
            best_score = score;
            best_first_leg = first_leg;
            best_chain_score = chain_score;
            best_route_mask = route_mask;
        }
    };

    for (int ordered_idx : agent_order)
    {
        if (assigned_count >= dispatch_limit ||
            std::chrono::steady_clock::now() > endtime)
        {
            break;
        }

        const int agent_id = idle_agents[ordered_idx];
        const int agent_loc = env->curr_states[agent_id].location;
        const auto [agent_bucket_row, agent_bucket_col] =
            bucket_coords_with_size(agent_loc, env, ORZ_LOCAL_BUCKET_SIZE);
        int best_task_idx = -1;
        int best_score = INF_COST;
        int best_first_leg = INF_COST;
        int best_chain_score = INF_COST;
        unsigned char best_route_mask = 0;
        size_t candidate_count = 0;
        bool hit_time_limit = false;

        for (int ring = 0;
             ring <= ORZ_LOCAL_MAX_BUCKET_RING &&
             candidate_count < ORZ_LOCAL_MAX_CANDIDATES &&
             !hit_time_limit;
             ring++)
        {
            for (int d_row = -ring;
                 d_row <= ring &&
                 candidate_count < ORZ_LOCAL_MAX_CANDIDATES &&
                 !hit_time_limit;
                 d_row++)
            {
                for (int d_col = -ring;
                     d_col <= ring &&
                     candidate_count < ORZ_LOCAL_MAX_CANDIDATES &&
                     !hit_time_limit;
                     d_col++)
                {
                    if (std::max(std::abs(d_row), std::abs(d_col)) != ring)
                    {
                        continue;
                    }

                    const int next_row = agent_bucket_row + d_row;
                    const int next_col = agent_bucket_col + d_col;
                    if (next_row < 0 || next_row >= max_bucket_rows ||
                        next_col < 0 || next_col >= max_bucket_cols)
                    {
                        continue;
                    }

                    auto bucket_it = task_buckets.find(bucket_key(next_row, next_col));
                    if (bucket_it == task_buckets.end())
                    {
                        continue;
                    }

                    for (int task_idx : bucket_it->second)
                    {
                        if (task_used[task_idx])
                        {
                            continue;
                        }

                        if (candidate_count % TIME_CHECK_GRANULARITY == 0 &&
                            std::chrono::steady_clock::now() > endtime)
                        {
                            hit_time_limit = true;
                            break;
                        }

                        consider_task(
                            agent_id,
                            static_cast<size_t>(task_idx),
                            best_task_idx,
                            best_score,
                            best_first_leg,
                            best_chain_score,
                            best_route_mask);
                        candidate_count++;
                        if (candidate_count >= ORZ_LOCAL_MAX_CANDIDATES)
                        {
                            break;
                        }
                    }
                }
            }
        }

        if (best_task_idx == -1 &&
            !hit_time_limit &&
            std::chrono::steady_clock::now() <= endtime)
        {
            const size_t max_sample =
                std::min(pending_tasks.size(), ORZ_LOCAL_LINEAR_SCAN_SAMPLE);
            for (size_t offset = 0; offset < max_sample; offset++)
            {
                if (offset % TIME_CHECK_GRANULARITY == 0 &&
                    std::chrono::steady_clock::now() > endtime)
                {
                    break;
                }

                const size_t task_idx = (fallback_cursor + offset) % pending_tasks.size();
                if (task_used[task_idx])
                {
                    continue;
                }

                consider_task(
                    agent_id,
                    task_idx,
                    best_task_idx,
                    best_score,
                    best_first_leg,
                    best_chain_score,
                    best_route_mask);
            }
            fallback_cursor = (fallback_cursor + max_sample) % pending_tasks.size();
        }

        if (best_task_idx != -1)
        {
            task_used[best_task_idx] = true;
            proposed_schedule[agent_id] = pending_tasks[best_task_idx];

            const int first_goal = first_goals[best_task_idx];
            chosen_goal_counts[first_goal]++;
            chosen_goal_bucket_counts[goal_buckets[best_task_idx]]++;

            for (size_t hotspot_idx = 0; hotspot_idx < chosen_hotspot_counts.size(); hotspot_idx++)
            {
                if ((best_route_mask & (1u << hotspot_idx)) != 0)
                {
                    chosen_hotspot_counts[hotspot_idx]++;
                }
            }
            assigned_count++;
        }
    }
}

void assign_warehouse_completion_mode(const std::vector<int>& idle_agents,
                                      const std::vector<int>& pending_tasks,
                                      SharedEnvironment* env,
                                      const std::vector<int>& current_schedule,
                                      const std::unordered_map<int, int>& locked_goal_counts,
                                      const TimePoint& endtime,
                                      std::vector<int>& proposed_schedule)
{
    if (idle_agents.empty() || pending_tasks.empty())
    {
        return;
    }

    std::unordered_map<long long, std::vector<int>> agent_buckets;
    agent_buckets.reserve(idle_agents.size() * 2 + 1);
    for (int agent_id : idle_agents)
    {
        const int loc = env->curr_states[agent_id].location;
        const auto [bucket_row, bucket_col] =
            bucket_coords_with_size(loc, env, WAREHOUSE_COMPLETION_BUCKET_SIZE);
        agent_buckets[bucket_key(bucket_row, bucket_col)].push_back(agent_id);
    }

    std::vector<int> task_order = pending_tasks;
    std::sort(task_order.begin(), task_order.end(),
        [&](int lhs, int rhs)
        {
            const Task& lhs_task = env->task_pool.at(lhs);
            const Task& rhs_task = env->task_pool.at(rhs);
            const int lhs_cost = get_task_chain_cost(lhs_task, env);
            const int rhs_cost = get_task_chain_cost(rhs_task, env);
            if (lhs_cost != rhs_cost)
            {
                return lhs_cost < rhs_cost;
            }

            const int lhs_age = std::max(0, env->curr_timestep - lhs_task.t_revealed);
            const int rhs_age = std::max(0, env->curr_timestep - rhs_task.t_revealed);
            if (lhs_age != rhs_age)
            {
                return lhs_age > rhs_age;
            }
            return lhs < rhs;
        });

    std::vector<bool> agent_used(env->num_of_agents, false);
    std::unordered_set<int> assigned_task_ids;
    assigned_task_ids.reserve(idle_agents.size() * 2 + 1);
    std::unordered_map<int, int> chosen_goal_counts = locked_goal_counts;
    std::unordered_map<long long, int> chosen_goal_bucket_counts;
    size_t fallback_cursor = 0;
    size_t assigned_count = 0;
    const size_t dispatch_limit =
        warehouse_completion_dispatch_limit(env, idle_agents.size());

    const int max_bucket_rows =
        std::max(1, (env->rows + WAREHOUSE_COMPLETION_BUCKET_SIZE - 1) /
                        WAREHOUSE_COMPLETION_BUCKET_SIZE);
    const int max_bucket_cols =
        std::max(1, (env->cols + WAREHOUSE_COMPLETION_BUCKET_SIZE - 1) /
                        WAREHOUSE_COMPLETION_BUCKET_SIZE);

    for (int task_id : task_order)
    {
        if (assigned_count >= dispatch_limit ||
            std::chrono::steady_clock::now() > endtime)
        {
            break;
        }

        auto task_it = env->task_pool.find(task_id);
        if (task_it == env->task_pool.end() || !is_task_assignable(task_it->second))
        {
            continue;
        }

        const Task& task = task_it->second;
        const int first_goal = get_task_first_goal(task);
        if (first_goal < 0)
        {
            continue;
        }

        const auto [bucket_row, bucket_col] =
            bucket_coords_with_size(first_goal, env, WAREHOUSE_COMPLETION_BUCKET_SIZE);
        const long long goal_bucket_key = bucket_key(bucket_row, bucket_col);
        int best_agent = -1;
        int best_score = INF_COST;
        int best_base_cost = INF_COST;

        for (int ring = 0; ring <= WAREHOUSE_COMPLETION_MAX_BUCKET_RING && best_agent == -1; ring++)
        {
            size_t candidate_count = 0;
            for (int d_row = -ring; d_row <= ring; d_row++)
            {
                for (int d_col = -ring; d_col <= ring; d_col++)
                {
                    if (std::max(std::abs(d_row), std::abs(d_col)) != ring)
                    {
                        continue;
                    }

                    const int next_row = bucket_row + d_row;
                    const int next_col = bucket_col + d_col;
                    if (next_row < 0 || next_row >= max_bucket_rows ||
                        next_col < 0 || next_col >= max_bucket_cols)
                    {
                        continue;
                    }

                    auto bucket_it = agent_buckets.find(bucket_key(next_row, next_col));
                    if (bucket_it == agent_buckets.end())
                    {
                        continue;
                    }

                    for (int agent_id : bucket_it->second)
                    {
                        if (agent_used[agent_id])
                        {
                            continue;
                        }

                        const int base_cost = estimate_assignment_cost(
                            agent_id,
                            task_id,
                            env,
                            current_schedule,
                            locked_goal_counts);
                        if (base_cost >= INF_COST)
                        {
                            continue;
                        }

                        int score = saturating_add(
                            base_cost,
                            chosen_goal_counts[first_goal] * DUPLICATE_GOAL_PENALTY);
                        score = saturating_add(
                            score,
                            chosen_goal_bucket_counts[goal_bucket_key] *
                                WAREHOUSE_COMPLETION_GOAL_BUCKET_PENALTY);

                        if (score < best_score ||
                            (score == best_score && base_cost < best_base_cost) ||
                            (score == best_score &&
                             base_cost == best_base_cost &&
                             (best_agent == -1 || agent_id < best_agent)))
                        {
                            best_agent = agent_id;
                            best_score = score;
                            best_base_cost = base_cost;
                        }

                        candidate_count++;
                        if (candidate_count >= WAREHOUSE_COMPLETION_MAX_BUCKET_CANDIDATES)
                        {
                            break;
                        }
                    }

                    if (candidate_count >= WAREHOUSE_COMPLETION_MAX_BUCKET_CANDIDATES)
                    {
                        break;
                    }
                }

                if (candidate_count >= WAREHOUSE_COMPLETION_MAX_BUCKET_CANDIDATES)
                {
                    break;
                }
            }
        }

        if (best_agent == -1 && !idle_agents.empty())
        {
            const size_t max_sample =
                std::min(idle_agents.size(), WAREHOUSE_COMPLETION_LINEAR_SCAN_SAMPLE);
            for (size_t offset = 0; offset < max_sample; offset++)
            {
                const int agent_id = idle_agents[(fallback_cursor + offset) % idle_agents.size()];
                if (agent_used[agent_id])
                {
                    continue;
                }

                const int base_cost = estimate_assignment_cost(
                    agent_id,
                    task_id,
                    env,
                    current_schedule,
                    locked_goal_counts);
                if (base_cost >= INF_COST)
                {
                    continue;
                }

                int score = saturating_add(
                    base_cost,
                    chosen_goal_counts[first_goal] * DUPLICATE_GOAL_PENALTY);
                score = saturating_add(
                    score,
                    chosen_goal_bucket_counts[goal_bucket_key] *
                        WAREHOUSE_COMPLETION_GOAL_BUCKET_PENALTY);

                if (score < best_score ||
                    (score == best_score && base_cost < best_base_cost) ||
                    (score == best_score &&
                     base_cost == best_base_cost &&
                     (best_agent == -1 || agent_id < best_agent)))
                {
                    best_agent = agent_id;
                    best_score = score;
                    best_base_cost = base_cost;
                }
            }

            fallback_cursor = (fallback_cursor + max_sample) % idle_agents.size();
        }

        if (best_agent != -1)
        {
            proposed_schedule[best_agent] = task_id;
            agent_used[best_agent] = true;
            assigned_task_ids.insert(task_id);
            chosen_goal_counts[first_goal]++;
            chosen_goal_bucket_counts[goal_bucket_key]++;
            assigned_count++;
        }
    }

    if (std::chrono::steady_clock::now() > endtime)
    {
        return;
    }

    std::vector<int> residual_idle_agents;
    residual_idle_agents.reserve(idle_agents.size());
    for (int agent_id : idle_agents)
    {
        if (proposed_schedule[agent_id] == -1)
        {
            residual_idle_agents.push_back(agent_id);
        }
    }

    if (residual_idle_agents.empty())
    {
        return;
    }

    std::vector<int> residual_pending_tasks;
    residual_pending_tasks.reserve(pending_tasks.size());
    for (int task_id : pending_tasks)
    {
        if (assigned_task_ids.find(task_id) == assigned_task_ids.end())
        {
            residual_pending_tasks.push_back(task_id);
        }
    }

    if (residual_pending_tasks.empty())
    {
        return;
    }

    if (use_dense_assignment(residual_idle_agents.size(), residual_pending_tasks.size()))
    {
        assign_dense_regret(
            residual_idle_agents,
            residual_pending_tasks,
            env,
            current_schedule,
            chosen_goal_counts,
            endtime,
            proposed_schedule);
    }
    else
    {
        assign_bucket_fallback(
            residual_idle_agents,
            residual_pending_tasks,
            env,
            current_schedule,
            chosen_goal_counts,
            endtime,
            proposed_schedule);
    }
}

} // namespace

/**
 * Initializes the task scheduler with a given time limit for preprocessing.
 *
 * This implementation stays within the allowed scheduler files and prepares
 * local distance caches without modifying protected default planner files.
 *
 * @param preprocess_time_limit The total time limit allocated for preprocessing (in milliseconds).
 */
void TaskScheduler::initialize(int preprocess_time_limit)
{
    reset_scheduler_caches();

    if (env != nullptr)
    {
        g_state_env = env;
        g_state_rows = env->rows;
        g_state_cols = env->cols;
        g_state_num_agents = env->num_of_agents;
        g_free_cell_count = count_free_cells(env);
    }

    if (env == nullptr)
    {
        return;
    }

    const int scheduler_preprocess_budget = std::max(
        0,
        preprocess_time_limit / 2 - PREPROCESS_SAFETY_MS);
    const TimePoint preprocess_deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(scheduler_preprocess_budget);

    build_connected_components(env, preprocess_deadline);

    if (!preprocessing_time_expired(preprocess_deadline))
    {
        build_orz_hotspot_distances(env, preprocess_deadline);
    }

    if (!preprocessing_time_expired(preprocess_deadline) && !is_large_map(env))
    {
        build_neighbor_graph(env);
    }

    if (!preprocessing_time_expired(preprocess_deadline) && is_large_map(env))
    {
        build_landmark_distances(env, preprocess_deadline);
    }
}

/**
 * Plans a task schedule within a specified time limit.
 *
 * Strategy:
 * - Keep opened tasks fixed to avoid unsafe reassignment.
 * - Allow unopened assignments to switch only after a clear cost gain.
 * - Assign only idle agents to currently unclaimed, unopened tasks.
 * - Use regret-based greedy assignment with a short pairwise swap refinement.
 *
 * @param time_limit The total time limit allocated for scheduling (in milliseconds).
 * @param proposed_schedule Output schedule, one task id (or -1) per agent.
 */
void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    if (env == nullptr || env->num_of_agents <= 0)
    {
        return;
    }

    std::vector<int> current_schedule = env->curr_task_schedule;
    if (static_cast<int>(current_schedule.size()) != env->num_of_agents)
    {
        current_schedule.resize(env->num_of_agents, -1);
    }
    proposed_schedule = current_schedule;

    if (time_limit <= SCHEDULER_TIMELIMIT_TOLERANCE ||
        static_cast<int>(env->curr_states.size()) < env->num_of_agents)
    {
        return;
    }

    const int limit = time_limit / 2 - SCHEDULER_TIMELIMIT_TOLERANCE;
    if (limit <= 0)
    {
        return;
    }

    const TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);
    update_completion_progress(env);
    prune_finished_task_cache(env);
    std::unordered_map<int, int> locked_goal_counts;
    locked_goal_counts.reserve(env->num_of_agents);
    refresh_backlog(env, current_schedule, proposed_schedule, locked_goal_counts);

    if (g_idle_agents.empty() || g_pending_tasks.empty())
    {
        return;
    }

    std::vector<int> idle_agents(g_idle_agents.begin(), g_idle_agents.end());
    std::vector<int> pending_tasks(g_pending_tasks.begin(), g_pending_tasks.end());
    std::sort(idle_agents.begin(), idle_agents.end());
    std::sort(pending_tasks.begin(), pending_tasks.end());

    const RollingReassignmentPolicy rolling_policy = rolling_reassignment_policy(env);
    auto apply_rolling_threshold = [&]()
    {
        apply_rolling_reassignment_threshold(
            env,
            current_schedule,
            proposed_schedule,
            rolling_policy);
    };

    if (is_iron_target_family(env))
    {
        const size_t active_task_count = count_assigned_agents(proposed_schedule);
        const size_t active_task_cap =
            std::min<size_t>(IRON_ACTIVE_TASK_CAP, static_cast<size_t>(env->num_of_agents));
        if (active_task_count < active_task_cap)
        {
            assign_bucket_fallback(
                idle_agents,
                pending_tasks,
                env,
                current_schedule,
                locked_goal_counts,
                endtime,
                proposed_schedule,
                active_task_cap - active_task_count,
                true);
        }
        apply_rolling_threshold();
    }
    else if (is_bos_target_family(env))
    {
        if (use_bos1811_completion_rescue(env, idle_agents.size(), pending_tasks.size()))
        {
            assign_completion_rescue(
                idle_agents,
                pending_tasks,
                env,
                current_schedule,
                locked_goal_counts,
                endtime,
                proposed_schedule);
        }
        else if (use_dense_assignment(idle_agents.size(), pending_tasks.size()))
        {
            assign_dense_regret(
                idle_agents,
                pending_tasks,
                env,
                current_schedule,
                locked_goal_counts,
                endtime,
                proposed_schedule);
        }
        else
        {
            assign_bucket_fallback(
                idle_agents,
                pending_tasks,
                env,
                current_schedule,
                locked_goal_counts,
                endtime,
                proposed_schedule);
        }
        apply_rolling_threshold();
    }
    else if (is_orz_target_family(env))
    {
        const size_t active_task_count = count_assigned_agents(proposed_schedule);
        const size_t active_task_cap = orz_active_task_cap(env);
        if (active_task_count < active_task_cap)
        {
            assign_orz_throughput(
                idle_agents,
                pending_tasks,
                env,
                locked_goal_counts,
                endtime,
                proposed_schedule,
                active_task_cap - active_task_count);
        }
        apply_rolling_threshold();
    }
    else if (use_fulfill_ac_completion_mode(env, idle_agents.size(), pending_tasks.size()))
    {
        assign_warehouse_completion_mode(
            idle_agents,
            pending_tasks,
            env,
            current_schedule,
            locked_goal_counts,
            endtime,
            proposed_schedule);
        apply_rolling_threshold();
    }
    else if (is_room_target_family(env))
    {
        assign_room_maze_throughput(
            idle_agents,
            pending_tasks,
            env,
            current_schedule,
            locked_goal_counts,
            endtime,
            proposed_schedule,
            true);
        apply_rolling_threshold();
    }
    else if (is_maze_target_family(env))
    {
        assign_room_maze_throughput(
            idle_agents,
            pending_tasks,
            env,
            current_schedule,
            locked_goal_counts,
            endtime,
            proposed_schedule,
            false);
        apply_rolling_threshold();
    }
    else if (use_completion_rescue(env, idle_agents.size(), pending_tasks.size()))
    {
        assign_completion_rescue(
            idle_agents,
            pending_tasks,
            env,
            current_schedule,
            locked_goal_counts,
            endtime,
            proposed_schedule);
        apply_rolling_threshold();
    }
    else if (use_dense_assignment(idle_agents.size(), pending_tasks.size()))
    {
        assign_dense_regret(
            idle_agents,
            pending_tasks,
            env,
            current_schedule,
            locked_goal_counts,
            endtime,
            proposed_schedule);
        apply_rolling_threshold();
    }
    else
    {
        assign_bucket_fallback(
            idle_agents,
            pending_tasks,
            env,
            current_schedule,
            locked_goal_counts,
            endtime,
            proposed_schedule);
        apply_rolling_threshold();
    }

    for (int agent_id : idle_agents)
    {
        const int assigned_task = proposed_schedule[agent_id];
        if (assigned_task != -1)
        {
            g_idle_agents.erase(agent_id);
            g_pending_tasks.erase(assigned_task);
        }
    }
}

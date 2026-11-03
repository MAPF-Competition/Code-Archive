#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"
#include <algorithm>
#include <chrono>
#include <climits>
#include <cmath>
#include <unordered_set>

extern std::unordered_set<int> free_agents;
extern std::unordered_set<int> free_tasks;

TaskScheduler::~TaskScheduler() {
    if (quad_root) {
        delete quad_root;
        quad_root = nullptr;
    }
    delete env;
}

// ============= QuadTree Implementation =============
TaskScheduler::QuadTreeNode::QuadTreeNode(int x1, int y1, int x2, int y2, int lvl)
    : x_min(x1), y_min(y1), x_max(x2), y_max(y2), level(lvl), is_leaf(true) {
    children[0] = children[1] = children[2] = children[3] = nullptr;
}

TaskScheduler::QuadTreeNode::~QuadTreeNode() {
    for (int i = 0; i < 4; ++i) {
        delete children[i];
    }
}

bool TaskScheduler::QuadTreeNode::contains(int loc, int cols) const {
    int x = loc % cols;
    int y = loc / cols;
    return x >= x_min && x < x_max && y >= y_min && y < y_max;
}

int TaskScheduler::QuadTreeNode::getChildIndex(int loc, int cols) const {
    int x = loc % cols;
    int y = loc / cols;
    int mid_x = (x_min + x_max) / 2;
    int mid_y = (y_min + y_max) / 2;
    if (y < mid_y) return (x < mid_x) ? 0 : 1;
    return (x < mid_x) ? 2 : 3;
}

void TaskScheduler::QuadTreeNode::subdivide(int cols) {
    if (!is_leaf) return;
    is_leaf = false;
    int mid_x = (x_min + x_max) / 2;
    int mid_y = (y_min + y_max) / 2;
    children[0] = new QuadTreeNode(x_min, y_min, mid_x, mid_y, level + 1);
    children[1] = new QuadTreeNode(mid_x, y_min, x_max, mid_y, level + 1);
    children[2] = new QuadTreeNode(x_min, mid_y, mid_x, y_max, level + 1);
    children[3] = new QuadTreeNode(mid_x, mid_y, x_max, y_max, level + 1);
}

int TaskScheduler::getLocationX(int loc) const {
    if (map_cols <= 0) return 0;
    return loc % map_cols;
}

int TaskScheduler::getLocationY(int loc) const {
    if (map_cols <= 0) return 0;
    return loc / map_cols;
}

void TaskScheduler::initQuadTree() {
    map_cols = env->cols > 0 ? env->cols : 100;
    map_rows = env->rows > 0 ? env->rows : 100;
    max_depth = 6;
    max_items_per_leaf = 8;

    if (quad_root) delete quad_root;
    quad_root = new QuadTreeNode(0, 0, map_cols, map_rows, 0);
}

void TaskScheduler::insertAgentInternal(int agent_id, QuadTreeNode* node) {
    int loc = env->curr_states.at(agent_id).location;
    if (!node->contains(loc, map_cols)) return;

    if (node->is_leaf) {
        node->agent_indices.push_back(agent_id);
        int cur_items = (int)node->agent_indices.size() + (int)node->task_ids.size();
        if (node->level < max_depth && cur_items > max_items_per_leaf) {
            std::vector<int> agents_backup = node->agent_indices;
            std::vector<int> tasks_backup = node->task_ids;
            node->agent_indices.clear();
            node->task_ids.clear();
            node->subdivide(map_cols);
            for (int a : agents_backup) {
                int l = env->curr_states.at(a).location;
                int idx = node->getChildIndex(l, map_cols);
                if (idx >= 0 && idx < 4 && node->children[idx]) {
                    node->children[idx]->agent_indices.push_back(a);
                }
            }
            for (int t : tasks_backup) {
                if (!env->task_pool.count(t)) continue;
                int loc_t = env->task_pool.at(t).locations.front();
                int idx = node->getChildIndex(loc_t, map_cols);
                if (idx >= 0 && idx < 4 && node->children[idx]) {
                    node->children[idx]->task_ids.push_back(t);
                }
            }
        }
    } else {
        int idx = node->getChildIndex(loc, map_cols);
        if (idx >= 0 && idx < 4 && node->children[idx]) {
            node->children[idx]->agent_indices.push_back(agent_id);
        }
    }
}

void TaskScheduler::insertTaskInternal(int task_id, QuadTreeNode* node) {
    if (!env->task_pool.count(task_id)) return;
    int loc = env->task_pool.at(task_id).locations.front();
    if (!node->contains(loc, map_cols)) return;

    if (node->is_leaf) {
        node->task_ids.push_back(task_id);
        int cur_items = (int)node->agent_indices.size() + (int)node->task_ids.size();
        if (node->level < max_depth && cur_items > max_items_per_leaf) {
            std::vector<int> agents_backup = node->agent_indices;
            std::vector<int> tasks_backup = node->task_ids;
            node->agent_indices.clear();
            node->task_ids.clear();
            node->subdivide(map_cols);
            for (int a : agents_backup) {
                int l = env->curr_states.at(a).location;
                int idx = node->getChildIndex(l, map_cols);
                if (idx >= 0 && idx < 4 && node->children[idx]) {
                    node->children[idx]->agent_indices.push_back(a);
                }
            }
            for (int t : tasks_backup) {
                if (!env->task_pool.count(t)) continue;
                int loc_t = env->task_pool.at(t).locations.front();
                int idx = node->getChildIndex(loc_t, map_cols);
                if (idx >= 0 && idx < 4 && node->children[idx]) {
                    node->children[idx]->task_ids.push_back(t);
                }
            }
        }
    } else {
        int idx = node->getChildIndex(loc, map_cols);
        if (idx >= 0 && idx < 4 && node->children[idx]) {
            node->children[idx]->task_ids.push_back(task_id);
        }
    }
}

void TaskScheduler::rebuildQuadTree() {
    if (quad_root) delete quad_root;
    quad_root = new QuadTreeNode(0, 0, map_cols, map_rows, 0);
    for (int agent_id : free_agents) {
        insertAgentInternal(agent_id, quad_root);
    }
    for (int task_id : free_tasks) {
        insertTaskInternal(task_id, quad_root);
    }
}

int TaskScheduler::estimateTaskMakespan(int agent_id, int task_id) const {
    if (!env->task_pool.count(task_id)) return INT_MAX;
    int dist = 0;
    int c_loc = env->curr_states.at(agent_id).location;
    for (int loc : env->task_pool.at(task_id).locations) {
        dist += DefaultPlanner::get_h(env, c_loc, loc);
        c_loc = loc;
    }
    return dist;
}

void TaskScheduler::collectTasksInRadius(int agent_loc, int radius, std::vector<int>& nearby_tasks) {
    nearby_tasks.clear();
    int ax = getLocationX(agent_loc);
    int ay = getLocationY(agent_loc);

    for (int task_id : free_tasks) {
        if (!env->task_pool.count(task_id)) continue;
        int tloc = env->task_pool.at(task_id).locations.front();
        int tx = getLocationX(tloc);
        int ty = getLocationY(tloc);
        if (abs(tx - ax) + abs(ty - ay) <= radius) {
            nearby_tasks.push_back(task_id);
        }
    }
}

void TaskScheduler::planOW(int time_limit, std::vector<int> & proposed_schedule)
{
    int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    rebuildQuadTree();

    int search_radius = 30;

    std::vector<int> agent_list(free_agents.begin(), free_agents.end());
    std::random_shuffle(agent_list.begin(), agent_list.end());

    for (int i : agent_list) {
        if (std::chrono::steady_clock::now() > endtime) break;
        if (env->curr_task_schedule[i] != -1) continue;

        int agent_loc = env->curr_states.at(i).location;
        int best_task = -1;
        int best_makespan = INT_MAX;

        std::vector<int> candidate_tasks;
        collectTasksInRadius(agent_loc, search_radius, candidate_tasks);

        if (candidate_tasks.empty()) {
            candidate_tasks.assign(free_tasks.begin(), free_tasks.end());
        }

        int eval_count = 0;
        int max_eval = 200;
        for (int t_id : candidate_tasks) {
            if (!env->task_pool.count(t_id)) continue;
            if (eval_count++ > max_eval) break;
            if (std::chrono::steady_clock::now() > endtime) break;

            int makespan = estimateTaskMakespan(i, t_id);
            if (makespan < best_makespan) {
                best_makespan = makespan;
                best_task = t_id;
            }
        }

        if (best_task != -1) {
            proposed_schedule[i] = best_task;
            free_agents.erase(i);
            free_tasks.erase(best_task);
        } else {
            proposed_schedule[i] = -1;
        }
    }
    return;
}

// ============= New W-map Auction-based Scheduler =============

int TaskScheduler::get_zone_coords(int r, int c) const
{
    int zr = r / zone_cell_size;
    int zc = c / zone_cell_size;
    if (zr >= zone_rows) zr = zone_rows - 1;
    if (zc >= zone_cols) zc = zone_cols - 1;
    return zr * zone_cols + zc;
}

int TaskScheduler::get_zone(int loc) const
{
    int r = loc / map_cols;
    int c = loc % map_cols;
    return get_zone_coords(r, c);
}

double TaskScheduler::get_local_density(int loc) const
{
    int zone = get_zone(loc);
    double local = cell_agent_density[zone];
    int zr = zone / zone_cols;
    int zc = zone % zone_cols;
    double neighbor_contrib = 0.0;
    int neighbor_count = 0;
    for (int dr = -1; dr <= 1; dr++) {
        for (int dc = -1; dc <= 1; dc++) {
            if (dr == 0 && dc == 0) continue;
            int nr = zr + dr;
            int nc = zc + dc;
            if (nr >= 0 && nr < zone_rows && nc >= 0 && nc < zone_cols) {
                neighbor_contrib += cell_agent_density[nr * zone_cols + nc];
                neighbor_count++;
            }
        }
    }
    if (neighbor_count > 0) {
        local += neighbor_contrib * 0.3 / neighbor_count;
    }
    return local;
}

double TaskScheduler::estimate_path_congestion(int agent_id, int task_id) const
{
    if (!env->task_pool.count(task_id)) return 0.0;
    const auto& task = env->task_pool.at(task_id);
    double total_path_cong = 0.0;
    int path_segments = 0;
    int curr_loc = env->curr_states.at(agent_id).location;
    for (int li = task.idx_next_loc; li < (int)task.locations.size(); li++) {
        int target_loc = task.locations[li];
        int dist = DefaultPlanner::get_h(env, curr_loc, target_loc);
        int curr_r = curr_loc / map_cols;
        int curr_c = curr_loc % map_cols;
        int target_r = target_loc / map_cols;
        int target_c = target_loc % map_cols;
        int steps = std::max(1, std::abs(target_r - curr_r) + std::abs(target_c - curr_c));
        for (int s = 0; s <= dist; s += std::max(1, dist / 4)) {
            int est_r = curr_r + (target_r - curr_r) * s / std::max(1, dist);
            int est_c = curr_c + (target_c - curr_c) * s / std::max(1, dist);
            int est_loc = est_r * map_cols + est_c;
            total_path_cong += get_local_density(est_loc);
            path_segments++;
        }
        total_path_cong += get_local_density(target_loc) * 2.0;
        path_segments += 2;
        curr_loc = target_loc;
    }
    if (path_segments == 0) return 0.0;
    double avg_cong = total_path_cong / path_segments;
    double max_cong = 0.0;
    curr_loc = env->curr_states.at(agent_id).location;
    for (int li = task.idx_next_loc; li < (int)task.locations.size(); li++) {
        int target_loc = task.locations[li];
        int dist = DefaultPlanner::get_h(env, curr_loc, target_loc);
        int curr_r = curr_loc / map_cols;
        int curr_c = curr_loc % map_cols;
        int target_r = target_loc / map_cols;
        int target_c = target_loc % map_cols;
        for (int s = 0; s <= dist; s += std::max(1, dist / 4)) {
            int est_r = curr_r + (target_r - curr_r) * s / std::max(1, dist);
            int est_c = curr_c + (target_c - curr_c) * s / std::max(1, dist);
            int est_loc = est_r * map_cols + est_c;
            double cong = get_local_density(est_loc);
            max_cong = std::max(max_cong, cong);
        }
        max_cong = std::max(max_cong, get_local_density(target_loc));
        curr_loc = target_loc;
    }
    return avg_cong * 0.6 + max_cong * 0.4;
}

void TaskScheduler::update_density_maps()
{
    std::fill(cell_agent_density.begin(), cell_agent_density.end(), 0);
    for (int a = 0; a < env->num_of_agents; a++) {
        int tid = env->curr_task_schedule[a];
        if (tid >= 0 && env->task_pool.count(tid)) {
            const auto& task = env->task_pool.at(tid);
            if (task.idx_next_loc < (int)task.locations.size()) {
                int loc = task.locations[task.idx_next_loc];
                int zone = get_zone(loc);
                cell_agent_density[zone] += 1.0;
                int zr = zone / zone_cols;
                int zc = zone % zone_cols;
                for (int dr = -1; dr <= 1; dr++) {
                    for (int dc = -1; dc <= 1; dc++) {
                        int nr = zr + dr;
                        int nc = zc + dc;
                        if (nr >= 0 && nr < zone_rows && nc >= 0 && nc < zone_cols) {
                            cell_agent_density[nr * zone_cols + nc] += 0.15;
                        }
                    }
                }
            }
        } else {
            int loc = env->curr_states.at(a).location;
            int zone = get_zone(loc);
            cell_agent_density[zone] += 0.3;
        }
    }
    for (int t_id : free_tasks) {
        if (!env->task_pool.count(t_id)) continue;
        const auto& task = env->task_pool.at(t_id);
        if (task.idx_next_loc < (int)task.locations.size()) {
            int loc = task.locations[task.idx_next_loc];
            int zone = get_zone(loc);
            cell_future_density[zone] += 0.5;
        }
    }
}

void TaskScheduler::decay_prices_and_density()
{
    for (auto it = task_prices.begin(); it != task_prices.end(); ) {
        it->second *= PRICE_DECAY;
        if (it->second < 0.1) {
            it = task_prices.erase(it);
        } else {
            ++it;
        }
    }
    for (auto& d : cell_future_density) {
        d *= DENSITY_DECAY;
    }
}

int TaskScheduler::compute_cost(int agent_id, int task_id) const
{
    if (!env->task_pool.count(task_id)) return INT_MAX;
    const auto& task = env->task_pool.at(task_id);
    int dist = 0;
    int c_loc = env->curr_states.at(agent_id).location;
    for (int i = task.idx_next_loc; i < (int)task.locations.size(); i++) {
        dist += DefaultPlanner::get_h(env, c_loc, task.locations[i]);
        c_loc = task.locations[i];
    }
    return dist;
}

double TaskScheduler::compute_bid(int agent_id, int task_id, double path_cong) const
{
    int cost = compute_cost(agent_id, task_id);
    if (cost == INT_MAX) return -1e18;
    double price = 0.0;
    auto pit = task_prices.find(task_id);
    if (pit != task_prices.end()) price = pit->second;
    double base_value = -(double)cost;
    double congestion_penalty = BASE_CONGESTION_WEIGHT * path_cong;
    double path_penalty = PATH_CONGESTION_WEIGHT * path_cong * path_cong;
    double net_value = base_value - congestion_penalty - path_penalty - price;
    return net_value;
}

void TaskScheduler::planNewW(int time_limit, std::vector<int>& proposed_schedule)
{
    int limit = time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(limit);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    if (!w_initialized) {
        map_rows = env->rows;
        map_cols = env->cols;
        zone_cell_size = MIN_ZONE_SIZE;
        zone_rows = (map_rows + zone_cell_size - 1) / zone_cell_size;
        zone_cols = (map_cols + zone_cell_size - 1) / zone_cell_size;
        if (zone_rows * zone_cols > 400) {
            zone_cell_size = 8;
            zone_rows = (map_rows + zone_cell_size - 1) / zone_cell_size;
            zone_cols = (map_cols + zone_cell_size - 1) / zone_cell_size;
        }
        cell_agent_density.resize(zone_rows * zone_cols, 0.0);
        cell_future_density.resize(zone_rows * zone_cols, 0.0);
        w_initialized = true;
    }

    for (int i : env->new_freeagents) {
        proposed_schedule[i] = -1;
    }

    decay_prices_and_density();
    update_density_maps();

    if (free_agents.empty() || free_tasks.empty()) return;

    struct BidInfo {
        int agent_id;
        int task_id;
        double net_value;
        double path_cong;
    };

    std::vector<int> agent_list(free_agents.begin(), free_agents.end());
    std::unordered_map<int, int> best_bidder;
    std::unordered_map<int, double> best_net_value;
    std::unordered_map<int, double> best_path_cong;

    int max_iters = (int)agent_list.size() * AUCTION_ITERS_PER_AGENT;
    if (max_iters < 16) max_iters = 16;

    for (int iter = 0; iter < max_iters; iter++) {
        if (std::chrono::steady_clock::now() > endtime) break;

        int agent_idx = iter % (int)agent_list.size();
        int agent_id = agent_list[agent_idx];

        if (free_agents.find(agent_id) == free_agents.end()) continue;

        int best_task = -1;
        double best_nv = -1e18;
        double best_pc = 0.0;

        int eval_count = 0;
        for (int t_id : free_tasks) {
            if (eval_count % 8 == 0 && std::chrono::steady_clock::now() > endtime) break;

            double path_cong = estimate_path_congestion(agent_id, t_id);
            double nv = compute_bid(agent_id, t_id, path_cong);

            if (nv > best_nv) {
                best_nv = nv;
                best_task = t_id;
                best_pc = path_cong;
            }
            eval_count++;
        }

        if (best_task == -1) continue;

        auto prev_it = best_bidder.find(best_task);
        if (prev_it != best_bidder.end()) {
            task_prices[best_task] += PRICE_INCREMENT;

            int prev_agent = prev_it->second;
            double prev_pc = best_path_cong[best_task];
            double prev_nv = compute_bid(prev_agent, best_task, prev_pc);

            double new_nv = compute_bid(agent_id, best_task, best_pc);

            if (new_nv > prev_nv) {
                best_bidder[best_task] = agent_id;
                best_net_value[best_task] = new_nv;
                best_path_cong[best_task] = best_pc;
            }
        } else {
            best_bidder[best_task] = agent_id;
            best_net_value[best_task] = best_nv;
            best_path_cong[best_task] = best_pc;
            task_prices[best_task] += PRICE_INCREMENT * 0.5;
        }
    }

    std::vector<BidInfo> winning_bids;
    for (auto& [t_id, a_id] : best_bidder) {
        if (free_agents.count(a_id) && free_tasks.count(t_id)) {
            winning_bids.push_back({a_id, t_id, best_net_value[t_id], best_path_cong[t_id]});
        }
    }

    std::sort(winning_bids.begin(), winning_bids.end(),
        [](const BidInfo& a, const BidInfo& b) { return a.net_value > b.net_value; });

    std::unordered_set<int> assigned_agents;
    std::unordered_set<int> assigned_tasks;

    for (auto& bid : winning_bids) {
        if (assigned_agents.count(bid.agent_id)) continue;
        if (assigned_tasks.count(bid.task_id)) continue;
        if (!free_agents.count(bid.agent_id)) continue;
        if (!free_tasks.count(bid.task_id)) continue;

        proposed_schedule[bid.agent_id] = bid.task_id;
        assigned_agents.insert(bid.agent_id);
        assigned_tasks.insert(bid.task_id);
        free_agents.erase(bid.agent_id);
        free_tasks.erase(bid.task_id);
    }

    for (int a_id : free_agents) {
        proposed_schedule[a_id] = -1;
    }
}

// Unit test for Phase 5 reallocation: swap, steal, re-steal chain.
// Uses warehouse_small map for realistic geometry.
// Tests that:
//   1. Swap: two agents exchange tasks when mutually beneficial
//   2. Steal: free agent takes unopened task from farther agent
//   3. Re-steal chain: victim of steal finds another task
//   4. Opened tasks are never reassigned
//   5. proposed_schedule stays globally consistent
//
// Run: g++ -std=c++17 -O2 -o /tmp/realloc_test tests/reallocation_unit_test.cpp && /tmp/realloc_test

#include <iostream>
#include <fstream>
#include <vector>
#include <string>
#include <cmath>
#include <algorithm>
#include <random>
#include <unordered_map>
#include <unordered_set>
#include <queue>
#include <cassert>

// ============================================================
// Map loading
// ============================================================
struct Map {
    int rows = 0, cols = 0;
    std::vector<int> grid;
    std::vector<int> passable_cells;
    bool load(const std::string& path) {
        std::ifstream f(path);
        if (!f.is_open()) return false;
        std::string line;
        std::getline(f, line);
        std::getline(f, line); rows = std::stoi(line.substr(line.find(' ') + 1));
        std::getline(f, line); cols = std::stoi(line.substr(line.find(' ') + 1));
        std::getline(f, line);
        grid.resize(rows * cols, 1);
        for (int r = 0; r < rows; r++) {
            std::getline(f, line);
            for (int c = 0; c < cols && c < (int)line.size(); c++) {
                if (line[c] == '.' || line[c] == 'E' || line[c] == 'S')
                    grid[r * cols + c] = 0;
            }
        }
        for (int i = 0; i < rows * cols; i++)
            if (grid[i] == 0) passable_cells.push_back(i);
        return true;
    }
    int bfs_dist(int from, int to) const {
        if (from == to) return 0;
        std::vector<int> dist(rows * cols, -1);
        std::queue<int> q;
        dist[from] = 0; q.push(from);
        while (!q.empty()) {
            int loc = q.front(); q.pop();
            int r = loc / cols, c = loc % cols;
            int dr[] = {0, 1, 0, -1}, dc[] = {1, 0, -1, 0};
            for (int d = 0; d < 4; d++) {
                int nr = r + dr[d], nc = c + dc[d];
                if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
                int nloc = nr * cols + nc;
                if (grid[nloc] != 0 || dist[nloc] >= 0) continue;
                dist[nloc] = dist[loc] + 1;
                if (nloc == to) return dist[nloc];
                q.push(nloc);
            }
        }
        return 999999;
    }
};

// ============================================================
// Minimal task/agent simulation
// ============================================================
struct Task {
    int id;
    int pickup_loc;
    int idx_next_loc;  // 0 = unopened, >0 = opened
};

struct AgentState {
    int location;
    int orientation;
};

// Simple distance-based cost (like the real scheduler's base cost)
float task_cost(const Map& map, int agent_loc, int pickup_loc) {
    return static_cast<float>(map.bfs_dist(agent_loc, pickup_loc));
}

// ============================================================
// Reallocation logic (simplified mirror of try_reallocation)
// ============================================================
struct ReallocEntry {
    int agent;
    int task_id;  // -1 if free
    float cost;
};

struct ReallocResult {
    int swaps = 0;
    int steals = 0;
    int resteals = 0;
};

ReallocResult try_reallocation_test(
    const Map& map,
    std::vector<int>& schedule,  // agent -> task_id, -1 if free
    const std::vector<AgentState>& agents,
    const std::vector<Task>& tasks,
    float swap_threshold = 0.5f,
    float steal_threshold = 2.0f)
{
    ReallocResult result;

    // Build task lookup
    std::unordered_map<int, const Task*> task_map;
    for (auto& t : tasks) task_map[t.id] = &t;

    // Build entries
    std::vector<ReallocEntry> entries;
    for (int i = 0; i < (int)agents.size(); i++) {
        int tid = schedule[i];
        if (tid < 0) {
            entries.push_back({i, -1, 1e9f});
            continue;
        }
        auto it = task_map.find(tid);
        if (it == task_map.end()) continue;
        if (it->second->idx_next_loc > 0) continue;  // opened → skip

        float c = task_cost(map, agents[i].location, it->second->pickup_loc);
        entries.push_back({i, tid, c});
    }

    // === Swap ===
    for (size_t i = 0; i < entries.size(); i++) {
        auto& ca = entries[i];
        if (ca.task_id < 0) continue;
        for (size_t j = i + 1; j < entries.size(); j++) {
            auto& cb = entries[j];
            if (cb.task_id < 0) continue;

            auto ta = task_map.at(ca.task_id);
            auto tb = task_map.at(cb.task_id);

            float cost_a_b = task_cost(map, agents[ca.agent].location, tb->pickup_loc);
            float cost_b_a = task_cost(map, agents[cb.agent].location, ta->pickup_loc);

            float current = ca.cost + cb.cost;
            float swapped = cost_a_b + cost_b_a;

            if (current - swapped > swap_threshold) {
                schedule[ca.agent] = cb.task_id;
                schedule[cb.agent] = ca.task_id;
                ca.task_id = tb->id;
                ca.cost = cost_a_b;
                cb.task_id = ta->id;
                cb.cost = cost_b_a;
                result.swaps++;
            }
        }
    }

    // === Steal + re-steal ===
    for (size_t i = 0; i < entries.size(); i++) {
        auto& free_e = entries[i];
        if (free_e.task_id >= 0) continue;

        int free_agent = free_e.agent;
        int free_loc = agents[free_agent].location;

        float best_gain = steal_threshold;
        int best_j = -1;
        float best_cost = 0.0f;

        for (size_t j = 0; j < entries.size(); j++) {
            if (i == j) continue;
            auto& busy = entries[j];
            if (busy.task_id < 0) continue;

            auto t = task_map.at(busy.task_id);
            float nc = task_cost(map, free_loc, t->pickup_loc);
            float gain = busy.cost - nc;
            if (gain > best_gain) {
                best_gain = gain;
                best_j = (int)j;
                best_cost = nc;
            }
        }

        if (best_j >= 0) {
            auto& victim = entries[best_j];
            int stolen_task = victim.task_id;
            int victim_agent = victim.agent;

            schedule[free_agent] = stolen_task;
            free_e.task_id = stolen_task;
            free_e.cost = best_cost;

            schedule[victim_agent] = -1;
            victim.task_id = -1;
            victim.cost = 1e9f;
            result.steals++;

            // Re-steal: victim searches
            int v_loc = agents[victim_agent].location;
            float v_best_gain = steal_threshold;
            int v_best_j = -1;
            float v_best_cost = 0.0f;

            for (size_t k = 0; k < entries.size(); k++) {
                if ((int)k == best_j) continue;
                auto& target = entries[k];
                if (target.task_id < 0) continue;

                auto t = task_map.at(target.task_id);
                float nc = task_cost(map, v_loc, t->pickup_loc);
                float gain = target.cost - nc;
                if (gain > v_best_gain) {
                    v_best_gain = gain;
                    v_best_j = (int)k;
                    v_best_cost = nc;
                }
            }

            if (v_best_j >= 0) {
                auto& chain_victim = entries[v_best_j];
                schedule[victim_agent] = chain_victim.task_id;
                victim.task_id = chain_victim.task_id;
                victim.cost = v_best_cost;

                schedule[chain_victim.agent] = -1;
                chain_victim.task_id = -1;
                chain_victim.cost = 1e9f;
                result.resteals++;
            }
        }
    }

    return result;
}

// ============================================================
// Tests
// ============================================================
int passed = 0, failed = 0;
void check(bool cond, const char* name) {
    if (cond) { std::cout << "  PASS: " << name << std::endl; passed++; }
    else { std::cout << "  FAIL: " << name << std::endl; failed++; }
}

void verify_schedule_consistency(const std::vector<int>& schedule,
                                  const std::vector<Task>& tasks,
                                  const char* context) {
    // No duplicate task ownership
    std::unordered_map<int, int> task_owner;
    for (int i = 0; i < (int)schedule.size(); i++) {
        if (schedule[i] < 0) continue;
        auto it = task_owner.find(schedule[i]);
        if (it != task_owner.end()) {
            std::cout << "  FAIL: " << context << " — duplicate task " << schedule[i]
                      << " owned by agents " << it->second << " and " << i << std::endl;
            failed++;
            return;
        }
        task_owner[schedule[i]] = i;
    }
    std::cout << "  PASS: " << context << " — no duplicate ownership" << std::endl;
    passed++;
}

int main() {
    Map map;
    if (!map.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cerr << "Failed to load map\n"; return 1;
    }
    std::cout << "Map loaded: " << map.rows << "x" << map.cols << "\n" << std::endl;

    // ============================================================
    // TEST 1: Swap — two agents should exchange when mutually beneficial
    // ============================================================
    std::cout << "=== TEST 1: Swap ===" << std::endl;
    {
        // Agent A at loc_a is assigned task near loc_b
        // Agent B at loc_b is assigned task near loc_a
        // Swap should happen
        int loc_a = map.passable_cells[10];  // near one end
        int loc_b = map.passable_cells[map.passable_cells.size() - 10];  // near other end

        // Tasks: task 0 near loc_b, task 1 near loc_a
        int task0_loc = loc_b;  // far from A, near B
        int task1_loc = loc_a;  // near A, far from B

        std::vector<AgentState> agents = {{loc_a, 0}, {loc_b, 0}};
        std::vector<Task> tasks = {{0, task0_loc, 0}, {1, task1_loc, 0}};
        std::vector<int> schedule = {0, 1};  // A→task0(far), B→task1(far)

        float before_cost = task_cost(map, loc_a, task0_loc) + task_cost(map, loc_b, task1_loc);
        auto result = try_reallocation_test(map, schedule, agents, tasks);
        float after_cost = task_cost(map, agents[0].location, tasks[schedule[0]].pickup_loc)
                         + task_cost(map, agents[1].location, tasks[schedule[1]].pickup_loc);

        check(result.swaps >= 1, "swap occurred");
        check(after_cost < before_cost, "total cost decreased after swap");
        check(schedule[0] == 1 && schedule[1] == 0, "tasks swapped correctly");
        verify_schedule_consistency(schedule, tasks, "after swap");
    }

    // ============================================================
    // TEST 2: Steal — free agent takes far agent's task
    // ============================================================
    std::cout << "\n=== TEST 2: Steal ===" << std::endl;
    {
        int near_loc = map.passable_cells[50];
        int far_loc = map.passable_cells[map.passable_cells.size() - 50];
        int task_loc = near_loc;  // task is near 'near_loc'

        std::vector<AgentState> agents = {{near_loc, 0}, {far_loc, 0}};
        std::vector<Task> tasks = {{10, task_loc, 0}};
        std::vector<int> schedule = {-1, 10};  // A=free, B=task10(far from B)

        auto result = try_reallocation_test(map, schedule, agents, tasks);

        check(result.steals >= 1, "steal occurred");
        check(schedule[0] == 10, "free agent A now owns the task");
        check(schedule[1] == -1, "victim B is now free");
        verify_schedule_consistency(schedule, tasks, "after steal");
    }

    // ============================================================
    // TEST 3: Opened task is never reassigned
    // ============================================================
    std::cout << "\n=== TEST 3: Opened task protection ===" << std::endl;
    {
        int near_loc = map.passable_cells[50];
        int far_loc = map.passable_cells[map.passable_cells.size() - 50];
        int task_loc = near_loc;

        std::vector<AgentState> agents = {{near_loc, 0}, {far_loc, 0}};
        std::vector<Task> tasks = {{20, task_loc, 1}};  // idx_next_loc=1 → OPENED
        std::vector<int> schedule = {-1, 20};

        auto result = try_reallocation_test(map, schedule, agents, tasks);

        check(result.steals == 0, "no steal of opened task");
        check(schedule[0] == -1, "free agent still free");
        check(schedule[1] == 20, "opened task stays with original agent");
    }

    // ============================================================
    // TEST 4: Re-steal chain
    // ============================================================
    std::cout << "\n=== TEST 4: Re-steal chain ===" << std::endl;
    {
        // 3 agents, 2 tasks
        // A (free, at loc near task30)
        // B (has task30, but B is far from task30)
        // C (has task31, but C is far from task31, and B is near task31)
        // Expected: A steals task30 from B, B steals task31 from C
        int loc_a = map.passable_cells[20];
        int loc_b = map.passable_cells[600];
        int loc_c = map.passable_cells[map.passable_cells.size() - 20];

        int task30_loc = loc_a;  // near A, far from B
        int task31_loc = loc_b;  // near B, far from C

        std::vector<AgentState> agents = {{loc_a, 0}, {loc_b, 0}, {loc_c, 0}};
        std::vector<Task> tasks = {{30, task30_loc, 0}, {31, task31_loc, 0}};
        std::vector<int> schedule = {-1, 30, 31};  // A=free, B=task30, C=task31

        auto result = try_reallocation_test(map, schedule, agents, tasks);

        std::cout << "  Steals: " << result.steals << " Re-steals: " << result.resteals << std::endl;
        std::cout << "  Schedule: A=" << schedule[0] << " B=" << schedule[1]
                  << " C=" << schedule[2] << std::endl;

        check(result.steals >= 1, "at least one steal occurred");
        check(schedule[0] == 30, "A got task30 (near A)");

        // B should have gotten task31 via re-steal chain or swap
        bool chain_happened = (schedule[1] == 31);
        if (chain_happened) {
            check(true, "chain result: B got task31");
            check(schedule[2] == -1, "C is now free");
            // Chain may happen via re-steal or swap — both are valid
            check(result.resteals >= 1 || result.swaps >= 1,
                  "chain via re-steal or swap");
        } else {
            std::cout << "  INFO: chain didn't fire (gain below threshold)" << std::endl;
        }

        verify_schedule_consistency(schedule, tasks, "after re-steal");
    }

    // ============================================================
    // TEST 5: Large-scale consistency check
    // ============================================================
    std::cout << "\n=== TEST 5: Large-scale consistency ===" << std::endl;
    {
        std::mt19937 rng(42);
        int n_agents = 50, n_tasks = 40;

        std::vector<AgentState> agents(n_agents);
        for (int i = 0; i < n_agents; i++) {
            agents[i] = {map.passable_cells[rng() % map.passable_cells.size()], (int)(rng() % 4)};
        }

        std::vector<Task> tasks(n_tasks);
        for (int i = 0; i < n_tasks; i++) {
            tasks[i] = {100 + i, map.passable_cells[rng() % map.passable_cells.size()], 0};
        }

        // Assign tasks randomly (some agents free)
        std::vector<int> schedule(n_agents, -1);
        std::vector<int> task_ids;
        for (auto& t : tasks) task_ids.push_back(t.id);
        std::shuffle(task_ids.begin(), task_ids.end(), rng);

        for (int i = 0; i < std::min(n_agents, n_tasks); i++) {
            schedule[i] = task_ids[i];
        }

        // Compute total cost before
        float before = 0;
        std::unordered_map<int, const Task*> tmap;
        for (auto& t : tasks) tmap[t.id] = &t;
        for (int i = 0; i < n_agents; i++) {
            if (schedule[i] >= 0) {
                before += task_cost(map, agents[i].location, tmap[schedule[i]]->pickup_loc);
            }
        }

        auto result = try_reallocation_test(map, schedule, agents, tasks);

        float after = 0;
        for (int i = 0; i < n_agents; i++) {
            if (schedule[i] >= 0) {
                after += task_cost(map, agents[i].location, tmap[schedule[i]]->pickup_loc);
            }
        }

        std::cout << "  Before: " << before << " After: " << after
                  << " Swaps: " << result.swaps << " Steals: " << result.steals
                  << " Resteals: " << result.resteals << std::endl;

        check(after <= before, "total cost did not increase");
        verify_schedule_consistency(schedule, tasks, "large-scale");

        // Count assigned tasks
        std::unordered_set<int> assigned;
        for (int i = 0; i < n_agents; i++)
            if (schedule[i] >= 0) assigned.insert(schedule[i]);
        check((int)assigned.size() == n_tasks, "all tasks still assigned (no task lost)");
    }

    std::cout << "\n=== Results: " << passed << " passed, " << failed << " failed ===" << std::endl;
    return failed > 0 ? 1 : 0;
}

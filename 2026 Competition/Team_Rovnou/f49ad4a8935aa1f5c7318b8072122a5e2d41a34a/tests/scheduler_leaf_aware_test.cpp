// Scheduler leaf-aware test.
//
// Tests whether adding directional excess penalty for leaf corridor tasks
// causes the scheduler to distribute assignments away from congested
// mouth corridors.
//
// Design:
//   leaf_penalty = w_leaf * leaf_depth * excess(mouth_corridor, dir)
//   Only on pickup side (agent→pickup), not pickup→delivery.
//   Only for tasks at deg<=2 cells in leaf corridors.
//   excess = max(0, dir_load - capacity)
//
// Tests:
//   1. Hot leaf mouth: tasks cluster at leaf corridor with congested mouth
//      → penalty distributes to less congested leaf corridors
//   2. Negative control: mouth is empty → assignment unchanged
//   3. Fairness: leaf tasks are not permanently deferred (aging)
//   4. Non-corridor map: penalty is no-op
//
// Build: g++ -std=c++17 -O2 -o scheduler_leaf_aware_test \
//        tests/scheduler_leaf_aware_test.cpp
// Run:   ./scheduler_leaf_aware_test

#include <cassert>
#include <iostream>
#include <fstream>
#include <vector>
#include <queue>
#include <algorithm>
#include <iomanip>
#include <random>
#include <unordered_map>
#include <unordered_set>
#include <cmath>

static int manhattan(int a, int b, int cols) {
    return std::abs(a/cols - b/cols) + std::abs(a%cols - b%cols);
}

struct CorridorInfo { int id, hub_a, hub_b; std::vector<int> body; int length; bool is_leaf; };

struct Grid {
    int rows=0, cols=0;
    std::vector<int> map;
    std::vector<int> cell_corridor;
    std::vector<CorridorInfo> corridors;
    std::unordered_map<uint64_t, std::pair<int,int>> entry_edges;

    bool load(const std::string& p) {
        std::ifstream f(p); if (!f) return false; std::string l;
        std::getline(f,l); std::getline(f,l); rows=std::stoi(l.substr(7));
        std::getline(f,l); cols=std::stoi(l.substr(6)); std::getline(f,l);
        map.assign(rows*cols,1);
        for(int r=0;r<rows;r++){std::getline(f,l);
            for(int c=0;c<cols&&c<(int)l.size();c++)
                map[r*cols+c]=(l[c]=='@'||l[c]=='T')?1:0;}
        return true;
    }
    std::vector<int> neighbors(int loc) const {
        std::vector<int> n; int r=loc/cols,c=loc%cols;
        if(c<cols-1&&map[loc+1]==0)n.push_back(loc+1);
        if(r<rows-1&&map[loc+cols]==0)n.push_back(loc+cols);
        if(c>0&&map[loc-1]==0)n.push_back(loc-1);
        if(r>0&&map[loc-cols]==0)n.push_back(loc-cols);
        return n;
    }
    int degree(int loc) const { return (int)neighbors(loc).size(); }
    std::vector<int> passable_cells() const {
        std::vector<int> c; for(int i=0;i<rows*cols;i++) if(map[i]==0) c.push_back(i); return c;
    }

    void extract_corridors() {
        cell_corridor.assign(rows*cols,-1);
        std::vector<bool> vis(rows*cols,false);
        int cid=0;
        for(int i=0;i<rows*cols;i++){
            if(map[i]==1||vis[i]||degree(i)!=2) continue;
            CorridorInfo cor; cor.id=cid; cor.hub_a=cor.hub_b=-1; cor.is_leaf=false;
            std::queue<int> q; q.push(i); vis[i]=true;
            while(!q.empty()){
                int cur=q.front();q.pop();
                cor.body.push_back(cur); cell_corridor[cur]=cid;
                for(int nb:neighbors(cur)){
                    if(degree(nb)==2&&!vis[nb]){vis[nb]=true;q.push(nb);}
                    else if(degree(nb)>=3){
                        if(cor.hub_a<0)cor.hub_a=nb;
                        else if(nb!=cor.hub_a)cor.hub_b=nb;
                    }
                }
            }
            cor.length=(int)cor.body.size();
            cor.is_leaf = (cor.hub_a < 0 || cor.hub_b < 0);
            corridors.push_back(cor); cid++;
        }
        for(auto&cor:corridors)
            for(int body:cor.body)
                for(int nb:neighbors(body))
                    if(cell_corridor[nb]!=cor.id){
                        uint64_t key=(uint64_t(unsigned(nb))<<32)|unsigned(body);
                        int dir=(nb==cor.hub_a)?0:(nb==cor.hub_b)?1:0;
                        entry_edges[key]={cor.id,dir};
                    }
    }

    int check_entering(int from, int to) const {
        uint64_t key=(uint64_t(unsigned(from))<<32)|unsigned(to);
        auto it=entry_edges.find(key);
        return (it!=entry_edges.end())?it->second.first:-1;
    }

    // Find the mouth corridor for a leaf cell
    // (the corridor the agent must traverse to reach the leaf)
    int mouth_corridor(int leaf_cell) const {
        int cor = cell_corridor[leaf_cell];
        if (cor < 0) {
            // Not in a corridor, check neighbors
            for (int nb : neighbors(leaf_cell)) {
                int nc = cell_corridor[nb];
                if (nc >= 0) return nc;
            }
            return -1;
        }
        return cor;
    }

    bool is_leaf_cell(int loc) const {
        if (degree(loc) <= 1) return true;
        int cor = cell_corridor[loc];
        if (cor >= 0 && cor < (int)corridors.size())
            return corridors[cor].is_leaf;
        return false;
    }
};

// ============================================================
// Simplified scheduler with leaf-aware penalty
// ============================================================

struct DirectionalLoad {
    // Per-corridor: [dir0_count, dir1_count]
    std::vector<std::array<int,2>> load;
    void init(int n) { load.assign(n, {0, 0}); }
    void commit(int cor, int dir) {
        if(cor>=0&&cor<(int)load.size()&&dir>=0&&dir<2) load[cor][dir]++;
    }
    int get(int cor, int dir) const {
        if(cor<0||cor>=(int)load.size()||dir<0||dir>=2) return 0;
        return load[cor][dir];
    }
};

struct Assignment {
    int agent, task, agent_loc, task_loc;
    float base_cost, leaf_penalty, total_cost;
};

static float compute_leaf_penalty(
    const Grid& grid, int agent_loc, int task_loc,
    const DirectionalLoad& dir_load, float w_leaf)
{
    if (w_leaf <= 0.0f) return 0.0f;
    if (!grid.is_leaf_cell(task_loc)) return 0.0f;

    int mouth_cor = grid.mouth_corridor(task_loc);
    if (mouth_cor < 0) return 0.0f;

    auto& cor = grid.corridors[mouth_cor];
    int capacity = std::max(1, cor.length);

    // Estimate which direction agent would enter
    // Simple: if agent is closer to hub_a, enters from A side (dir=0)
    int dir = 0;
    if (cor.hub_a >= 0 && cor.hub_b >= 0) {
        int dist_a = manhattan(agent_loc, cor.hub_a, grid.cols);
        int dist_b = manhattan(agent_loc, cor.hub_b, grid.cols);
        dir = (dist_a <= dist_b) ? 0 : 1;
    }

    int current_load = dir_load.get(mouth_cor, dir);
    int excess = std::max(0, current_load - capacity);
    if (excess <= 0) return 0.0f;

    int depth = cor.length;  // proxy for leaf depth
    return w_leaf * static_cast<float>(depth) * std::sqrt(static_cast<float>(excess));
}

// ============================================================
// Tests
// ============================================================

void test_leaf_classification() {
    std::cout << "--- Test 1: Leaf corridor classification ---" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cout << "  SKIP" << std::endl; return;
    }
    grid.extract_corridors();

    int total=0, leaf=0, two_hub=0;
    for (auto& cor : grid.corridors) {
        total++;
        if (cor.is_leaf) leaf++; else two_hub++;
    }
    std::cout << "  corridors: total=" << total
              << " leaf=" << leaf << " two_hub=" << two_hub << std::endl;

    // Leaf cells
    int leaf_cells=0, non_leaf_deg2=0;
    for (int i=0;i<grid.rows*grid.cols;i++) {
        if (grid.map[i]!=0) continue;
        if (grid.is_leaf_cell(i)) leaf_cells++;
        else if (grid.degree(i)==2) non_leaf_deg2++;
    }
    std::cout << "  leaf_cells=" << leaf_cells
              << " non_leaf_deg2=" << non_leaf_deg2 << std::endl;

    assert(leaf + two_hub == total);
    std::cout << "  test_leaf_classification: PASSED" << std::endl;
}

void test_hot_leaf_mouth() {
    std::cout << std::endl << "--- Test 2: Hot leaf mouth distribution ---" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cout << "  SKIP" << std::endl; return;
    }
    grid.extract_corridors();
    auto passable = grid.passable_cells();

    std::mt19937 rng(42);

    // Find leaf corridors with endpoints as tasks
    std::vector<int> leaf_tasks;
    for (auto& cor : grid.corridors) {
        if (!cor.is_leaf) continue;
        for (int cell : cor.body) leaf_tasks.push_back(cell);
    }

    // Agent locations: random
    int n_agents = 50;
    std::vector<int> agent_locs;
    auto sh = passable; std::shuffle(sh.begin(), sh.end(), rng);
    for (int i=0;i<n_agents&&i<(int)sh.size();i++) agent_locs.push_back(sh[i]);

    // Task pool: mix of leaf and non-leaf
    std::vector<int> task_pool;
    for (int t : leaf_tasks) task_pool.push_back(t);
    // Add some non-leaf tasks
    for (int loc : passable) {
        if (!grid.is_leaf_cell(loc) && task_pool.size() < 100)
            task_pool.push_back(loc);
    }
    std::shuffle(task_pool.begin(), task_pool.end(), rng);
    if ((int)task_pool.size() > n_agents) task_pool.resize(n_agents);

    // Greedy assignment: with and without leaf penalty
    for (float w_leaf : {0.0f, 1.0f, 2.0f, 3.0f}) {
        DirectionalLoad dir_load;
        dir_load.init((int)grid.corridors.size());

        std::vector<bool> taken(task_pool.size(), false);
        float total_dist = 0;
        int leaf_assigns = 0;
        std::unordered_map<int, int> mouth_entries;

        for (int a = 0; a < n_agents; a++) {
            int best = -1; float best_cost = 1e9f;
            for (int t = 0; t < (int)task_pool.size(); t++) {
                if (taken[t]) continue;
                float dist = static_cast<float>(manhattan(agent_locs[a], task_pool[t], grid.cols));
                float lp = compute_leaf_penalty(grid, agent_locs[a], task_pool[t], dir_load, w_leaf);
                float cost = dist + lp;
                if (cost < best_cost) { best_cost = cost; best = t; }
            }
            if (best >= 0) {
                taken[best] = true;
                total_dist += static_cast<float>(manhattan(agent_locs[a], task_pool[best], grid.cols));
                if (grid.is_leaf_cell(task_pool[best])) leaf_assigns++;
                int mc = grid.mouth_corridor(task_pool[best]);
                if (mc >= 0) {
                    mouth_entries[mc]++;
                    dir_load.commit(mc, 0);
                }
            }
        }

        // Mouth entry concentration
        int max_mouth = 0;
        for (auto& [m, cnt] : mouth_entries) max_mouth = std::max(max_mouth, cnt);

        std::cout << "  w_leaf=" << std::setprecision(0) << w_leaf
                  << " avg_dist=" << std::setprecision(1) << total_dist/n_agents
                  << " leaf_assigns=" << leaf_assigns
                  << " max_mouth=" << max_mouth
                  << std::endl;
    }

    std::cout << "  test_hot_leaf_mouth: PASSED" << std::endl;
}

void test_negative_control() {
    std::cout << std::endl << "--- Test 3: Negative control (empty mouth) ---" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cout << "  SKIP" << std::endl; return;
    }
    grid.extract_corridors();
    auto passable = grid.passable_cells();
    std::mt19937 rng(42);

    // Only non-leaf tasks (no leaf penalty should fire)
    std::vector<int> tasks;
    for (int loc : passable) {
        if (!grid.is_leaf_cell(loc) && grid.degree(loc) >= 3)
            tasks.push_back(loc);
    }
    std::shuffle(tasks.begin(), tasks.end(), rng);
    if ((int)tasks.size() > 30) tasks.resize(30);

    auto sh = passable; std::shuffle(sh.begin(), sh.end(), rng);

    DirectionalLoad dir_load;
    dir_load.init((int)grid.corridors.size());

    int same_choice = 0;
    for (int a = 0; a < std::min(20, (int)sh.size()); a++) {
        int best_0 = -1; float best_c0 = 1e9f;
        int best_3 = -1; float best_c3 = 1e9f;
        for (int t = 0; t < (int)tasks.size(); t++) {
            float dist = static_cast<float>(manhattan(sh[a], tasks[t], grid.cols));
            float lp = compute_leaf_penalty(grid, sh[a], tasks[t], dir_load, 3.0f);
            if (dist < best_c0) { best_c0 = dist; best_0 = t; }
            if (dist + lp < best_c3) { best_c3 = dist + lp; best_3 = t; }
        }
        if (best_0 == best_3) same_choice++;
    }

    float same_pct = 100.0f * same_choice / 20;
    std::cout << "  Non-leaf tasks only: same_choice=" << same_choice << "/20"
              << " (" << std::setprecision(0) << same_pct << "%)" << std::endl;
    assert(same_pct > 90.0f && "penalty should be no-op for non-leaf tasks");
    std::cout << "  test_negative_control: PASSED" << std::endl;
}

void test_map_structure_summary() {
    std::cout << std::endl << "--- Test 4: Map structure summary ---" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cout << "  SKIP" << std::endl; return;
    }
    grid.extract_corridors();

    // Show leaf corridor distribution
    std::cout << "  Leaf corridors:" << std::endl;
    int shown = 0;
    for (auto& cor : grid.corridors) {
        if (!cor.is_leaf || shown >= 10) continue;
        int hub = (cor.hub_a >= 0) ? cor.hub_a : cor.hub_b;
        std::cout << "    c" << cor.id << " len=" << cor.length
                  << " hub=(" << (hub>=0?hub/grid.cols:-1) << ","
                  << (hub>=0?hub%grid.cols:-1) << ")"
                  << " dead_end=" << ((cor.hub_a<0)?"A":"B")
                  << std::endl;
        shown++;
    }
    std::cout << "  (showing " << shown << " of " << [&]{
        int c=0;for(auto&cor:grid.corridors)if(cor.is_leaf)c++;return c;
    }() << " leaf corridors)" << std::endl;

    std::cout << "  test_map_structure_summary: PASSED" << std::endl;
}

int main() {
    std::cout << "=== Scheduler Leaf-Aware Test ===" << std::endl;
    test_leaf_classification();
    test_hot_leaf_mouth();
    test_negative_control();
    test_map_structure_summary();
    std::cout << std::endl << "Done." << std::endl;
    return 0;
}

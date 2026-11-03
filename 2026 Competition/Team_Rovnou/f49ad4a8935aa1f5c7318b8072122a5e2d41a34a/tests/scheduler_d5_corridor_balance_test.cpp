// D5: Two-hub corridor directional balance test.
//
// Tests whether adding same-direction excess penalty to task assignment
// distributes agents across corridors and reduces hot corridor concentration.
//
// Design:
//   For agent→pickup path, estimate which corridors are used.
//   For each corridor: penalty = weight * sqrt(max(0, same_dir_load - capacity))
//   capacity = corridor_length (1 agent per cell)
//   Only fires when excess > 0 (distance-preserving).
//
// Tests:
//   1. Fixed task set: hot corridor detection + penalty distribution
//   2. Negative control: no excess → no penalty
//   3. Multi-seed: stable improvement
//   4. Metric: hot_corridor_entries, same_dir_excess, avg_dist
//
// Build: g++ -std=c++17 -O2 -o scheduler_d5_corridor_balance_test \
//        tests/scheduler_d5_corridor_balance_test.cpp
// Run:   ./scheduler_d5_corridor_balance_test

#include <cassert>
#include <iostream>
#include <fstream>
#include <vector>
#include <queue>
#include <algorithm>
#include <iomanip>
#include <random>
#include <unordered_map>
#include <cmath>

static int manhattan(int a, int b, int cols) {
    return std::abs(a/cols - b/cols) + std::abs(a%cols - b%cols);
}

struct CorridorInfo { int id, hub_a, hub_b; std::vector<int> body; int length; };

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
            CorridorInfo cor; cor.id=cid; cor.hub_a=cor.hub_b=-1;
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
    int entry_direction(int from, int to) const {
        uint64_t key=(uint64_t(unsigned(from))<<32)|unsigned(to);
        auto it=entry_edges.find(key);
        return (it!=entry_edges.end())?it->second.second:-1;
    }
};

// ============================================================
// Directional corridor load tracker
// ============================================================

struct DirCorridorLoad {
    std::vector<std::array<int,2>> load;  // [cor][dir]
    void init(int n) { load.assign(n, {0,0}); }
    void reset() { for(auto&l:load) l={0,0}; }
    void commit(int cor, int dir) {
        if(cor>=0&&cor<(int)load.size()&&dir>=0&&dir<2) load[cor][dir]++;
    }
    int get(int cor, int dir) const {
        if(cor<0||cor>=(int)load.size()) return 0;
        return load[cor][dir>=0&&dir<2?dir:0];
    }
    int excess(int cor, int dir, int capacity) const {
        return std::max(0, get(cor, dir) - capacity);
    }
};

// D5 penalty: same-direction excess on corridors near pickup.
// Finds corridors adjacent to pickup by checking cell_corridor of neighbors.
static float d5_corridor_balance_cost(
    const Grid& grid, int agent_loc, int pickup_loc,
    const DirCorridorLoad& dir_load, float weight)
{
    if (weight <= 0.0f) return 0.0f;

    // Find corridors adjacent to pickup by scanning neighbors
    std::vector<int> nearby_cors;
    // Check pickup itself
    if (grid.cell_corridor[pickup_loc] >= 0)
        nearby_cors.push_back(grid.cell_corridor[pickup_loc]);
    // Check neighbors
    for (int nb : grid.neighbors(pickup_loc)) {
        int cor = grid.cell_corridor[nb];
        if (cor >= 0) {
            bool dup = false;
            for (int c : nearby_cors) if (c == cor) { dup = true; break; }
            if (!dup) nearby_cors.push_back(cor);
        }
    }

    if (nearby_cors.empty()) return 0.0f;

    float penalty = 0.0f;
    for (int cor : nearby_cors) {
        if (cor >= (int)grid.corridors.size()) continue;
        int capacity = std::max(1, grid.corridors[cor].length);

        // Estimate direction: agent approaches from hub closer to agent_loc
        int dir = 0;
        auto& ci = grid.corridors[cor];
        if (ci.hub_a >= 0 && ci.hub_b >= 0) {
            int da = manhattan(agent_loc, ci.hub_a, grid.cols);
            int db = manhattan(agent_loc, ci.hub_b, grid.cols);
            dir = (da <= db) ? 0 : 1;
        }

        int exc = dir_load.excess(cor, dir, capacity);
        if (exc > 0) {
            penalty += std::sqrt(static_cast<float>(exc));
        }
    }

    return weight * penalty;
}

// ============================================================
// Greedy scheduler with D5
// ============================================================

struct Assignment { int agent, task; float dist, penalty, total; };

static void run_assignment(
    const Grid& grid,
    const std::vector<int>& agent_locs,
    const std::vector<int>& task_locs,
    float d5_weight,
    // outputs
    float& avg_dist, float& avg_penalty,
    int& max_corridor_load, float& same_dir_excess_sum,
    std::unordered_map<int,int>& corridor_entry_count)
{
    DirCorridorLoad dir_load;
    dir_load.init((int)grid.corridors.size());
    corridor_entry_count.clear();

    int n = std::min((int)agent_locs.size(), (int)task_locs.size());
    std::vector<bool> taken(task_locs.size(), false);
    float total_dist = 0, total_pen = 0;

    for (int a = 0; a < n; a++) {
        int best = -1; float best_cost = 1e9f;
        float best_dist = 0, best_pen = 0;
        for (int t = 0; t < (int)task_locs.size(); t++) {
            if (taken[t]) continue;
            float dist = static_cast<float>(manhattan(agent_locs[a], task_locs[t], grid.cols));
            float pen = d5_corridor_balance_cost(grid, agent_locs[a], task_locs[t], dir_load, d5_weight);
            float cost = dist + pen;
            if (cost < best_cost) { best_cost=cost; best=t; best_dist=dist; best_pen=pen; }
        }
        if (best >= 0) {
            taken[best] = true;
            total_dist += best_dist;
            total_pen += best_pen;
            // Commit directional load: corridors near the assigned task
            std::vector<int> nearby;
            if (grid.cell_corridor[task_locs[best]] >= 0)
                nearby.push_back(grid.cell_corridor[task_locs[best]]);
            for (int nb : grid.neighbors(task_locs[best])) {
                int cor = grid.cell_corridor[nb];
                if (cor >= 0) {
                    bool dup=false; for(int c:nearby)if(c==cor){dup=true;break;}
                    if(!dup) nearby.push_back(cor);
                }
            }
            for (int cor : nearby) {
                if (cor >= (int)grid.corridors.size()) continue;
                auto& ci = grid.corridors[cor];
                int dir = 0;
                if (ci.hub_a >= 0 && ci.hub_b >= 0) {
                    int da = manhattan(agent_locs[a], ci.hub_a, grid.cols);
                    int db = manhattan(agent_locs[a], ci.hub_b, grid.cols);
                    dir = (da <= db) ? 0 : 1;
                }
                dir_load.commit(cor, dir);
                corridor_entry_count[cor]++;
            }
        }
    }

    avg_dist = total_dist / std::max(1, n);
    avg_penalty = total_pen / std::max(1, n);

    // Compute metrics
    max_corridor_load = 0;
    same_dir_excess_sum = 0;
    for (int c = 0; c < (int)grid.corridors.size(); c++) {
        int cap = std::max(1, grid.corridors[c].length);
        for (int d = 0; d < 2; d++) {
            int load = dir_load.get(c, d);
            if (load > max_corridor_load) max_corridor_load = load;
            int exc = std::max(0, load - cap);
            same_dir_excess_sum += static_cast<float>(exc);
        }
    }
}

// ============================================================
// Tests
// ============================================================

int main() {
    std::cout << "=== D5 Corridor Balance Test ===" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cerr << "Failed to load map" << std::endl; return 1;
    }
    grid.extract_corridors();
    auto passable = grid.passable_cells();

    // ---- Test 1: Weight sweep on fixed task set ----
    std::cout << std::endl << "--- Test 1: D5 weight sweep (100 agents, fixed tasks) ---" << std::endl;

    std::mt19937 rng(42);

    // Separate agent locations (aisle cells, deg>=3) from task locations (endpoints)
    std::vector<int> aisle_cells, endpoints;
    for (int i=0;i<grid.rows*grid.cols;i++){
        if(grid.map[i]!=0) continue;
        if(grid.degree(i)>=3) aisle_cells.push_back(i);
        // Endpoint: adjacent to wall (check all 4 dirs, including walls)
        int r=i/grid.cols, c=i%grid.cols;
        bool adj_wall=false;
        if(r>0&&grid.map[(r-1)*grid.cols+c]==1) adj_wall=true;
        if(r<grid.rows-1&&grid.map[(r+1)*grid.cols+c]==1) adj_wall=true;
        if(c>0&&grid.map[r*grid.cols+c-1]==1) adj_wall=true;
        if(c<grid.cols-1&&grid.map[r*grid.cols+c+1]==1) adj_wall=true;
        if(adj_wall) endpoints.push_back(i);
    }
    std::shuffle(aisle_cells.begin(), aisle_cells.end(), rng);
    std::shuffle(endpoints.begin(), endpoints.end(), rng);

    // Use MORE agents than unique tasks to force corridor concentration.
    // Real scenario: 200 agents compete for endpoints in same area.
    int n_agents = std::min(200, (int)aisle_cells.size());
    int n_tasks = 50;  // fewer tasks → multiple agents target same area
    std::vector<int> agent_locs(aisle_cells.begin(), aisle_cells.begin() + n_agents);
    // Repeat tasks to simulate multiple agents targeting same endpoints
    std::vector<int> task_locs;
    for (int i = 0; i < n_agents; i++)
        task_locs.push_back(endpoints[i % n_tasks]);

    std::cout << "  agents=" << n_agents << " tasks=" << task_locs.size()
              << " unique_tasks=" << n_tasks << " (concentrated)" << std::endl;

    std::cout << std::setw(8) << "Weight"
              << std::setw(10) << "AvgDist"
              << std::setw(10) << "AvgPen"
              << std::setw(10) << "MaxLoad"
              << std::setw(12) << "DirExcess"
              << std::setw(12) << "HotCor" << std::endl;
    std::cout << std::string(62,'-') << std::endl;

    for (float w : {0.0f, 1.0f, 2.0f, 3.0f, 5.0f}) {
        float avg_d, avg_p, dir_exc;
        int max_l;
        std::unordered_map<int,int> entries;
        run_assignment(grid, agent_locs, task_locs, w, avg_d, avg_p, max_l, dir_exc, entries);

        int hot = 0;
        for (auto& [c,cnt] : entries) if (cnt > 3) hot++;

        std::cout << std::setw(8) << std::fixed << std::setprecision(0) << w
                  << std::setw(10) << std::setprecision(1) << avg_d
                  << std::setw(10) << std::setprecision(1) << avg_p
                  << std::setw(10) << max_l
                  << std::setw(12) << std::setprecision(0) << dir_exc
                  << std::setw(12) << hot << std::endl;
    }

    // ---- Test 2: Negative control (no excess) ----
    std::cout << std::endl << "--- Test 2: Negative control (5 agents, no excess) ---" << std::endl;
    {
        std::vector<int> few_agents(aisle_cells.begin(), aisle_cells.begin() + 5);
        std::vector<int> few_tasks(endpoints.begin(), endpoints.begin() + 5);
        float d0, p0, d3, p3, exc0, exc3;
        int ml0, ml3;
        std::unordered_map<int,int> e0, e3;
        run_assignment(grid, few_agents, few_tasks, 0.0f, d0, p0, ml0, exc0, e0);
        run_assignment(grid, few_agents, few_tasks, 3.0f, d3, p3, ml3, exc3, e3);
        std::cout << "  w=0: avg_dist=" << std::setprecision(1) << d0
                  << " excess=" << exc0 << std::endl;
        std::cout << "  w=3: avg_dist=" << std::setprecision(1) << d3
                  << " excess=" << exc3 << std::endl;
        float diff = std::abs(d3 - d0);
        std::cout << "  dist_diff=" << std::setprecision(2) << diff
                  << " (should be ~0 with no excess)" << std::endl;
        assert(diff < 1.0f && "no excess → penalty should be ~0");
        std::cout << "  test_negative_control: PASSED" << std::endl;
    }

    // ---- Test 3: Multi-seed ----
    std::cout << std::endl << "--- Test 3: Multi-seed (w=2, 100 agents) ---" << std::endl;
    float sum_exc_0=0, sum_exc_w=0, sum_dist_0=0, sum_dist_w=0;
    int n_seeds=5;
    for (int seed : {42,123,456,789,1000}) {
        std::mt19937 gen(seed);
        auto s = passable; std::shuffle(s.begin(), s.end(), gen);
        std::vector<int> alocs(s.begin(), s.begin()+std::min(100,(int)s.size()));
        auto ep = endpoints; std::shuffle(ep.begin(), ep.end(), gen);
        std::vector<int> tlocs(ep.begin(), ep.begin()+std::min(100,(int)ep.size()));

        float d0,p0,dw,pw,exc0,excw; int ml0,mlw;
        std::unordered_map<int,int> e0,ew;
        run_assignment(grid, alocs, tlocs, 0.0f, d0, p0, ml0, exc0, e0);
        run_assignment(grid, alocs, tlocs, 2.0f, dw, pw, mlw, excw, ew);
        sum_exc_0+=exc0; sum_exc_w+=excw;
        sum_dist_0+=d0; sum_dist_w+=dw;
    }

    float exc_red = sum_exc_0>0 ? 100.f*(1.f-sum_exc_w/sum_exc_0) : 0;
    float dist_inc = sum_dist_0>0 ? 100.f*(sum_dist_w-sum_dist_0)/sum_dist_0 : 0;

    std::cout << "  Excess reduction: " << std::setprecision(0) << exc_red << "%" << std::endl;
    std::cout << "  Distance increase: " << std::setprecision(1) << dist_inc << "%" << std::endl;
    std::cout << "  (excess_red > 0 && dist_inc < 10% → good)" << std::endl;

    std::cout << std::endl << "Done." << std::endl;
    return 0;
}

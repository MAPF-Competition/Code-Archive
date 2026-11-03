// Chain-aware evacuation test.
//
// Implements the corridor-unit evacuation strategy:
//   1. Detect corridor chain stuck (consecutive agents in deg-2 cells)
//   2. Find refuge cells at corridor endpoints (intersections)
//   3. Select MINIMUM blockers to evacuate (not all agents)
//   4. Assign temporary refuge goals only to selected blockers
//   5. Block new entry into saturated corridors
//
// Build: g++ -std=c++17 -O2 -o chain_aware_evacuation_test \
//        tests/chain_aware_evacuation_test.cpp
// Run:   ./chain_aware_evacuation_test

#include <cassert>
#include <iostream>
#include <fstream>
#include <vector>
#include <algorithm>
#include <numeric>
#include <iomanip>
#include <random>
#include <deque>
#include <unordered_set>

static int manhattan(int a, int b, int cols) {
    return std::abs(a/cols - b/cols) + std::abs(a%cols - b%cols);
}

struct Grid {
    int rows=0, cols=0;
    std::vector<int> map;
    bool load(const std::string& p) {
        std::ifstream f(p); if (!f) return false; std::string l;
        std::getline(f,l); std::getline(f,l); rows=std::stoi(l.substr(7));
        std::getline(f,l); cols=std::stoi(l.substr(6)); std::getline(f,l);
        map.assign(rows*cols,1);
        for (int r=0;r<rows;r++){std::getline(f,l);
            for (int c=0;c<cols&&c<(int)l.size();c++)
                map[r*cols+c]=(l[c]=='@'||l[c]=='T')?1:0;}
        return true;
    }
    std::vector<int> neighbors(int loc) const {
        std::vector<int> n; int r=loc/cols,c=loc%cols;
        if(c<cols-1&&map[loc+1]==0) n.push_back(loc+1);
        if(r<rows-1&&map[loc+cols]==0) n.push_back(loc+cols);
        if(c>0&&map[loc-1]==0) n.push_back(loc-1);
        if(r>0&&map[loc-cols]==0) n.push_back(loc-cols);
        return n;
    }
    int degree(int loc) const { return (int)neighbors(loc).size(); }
};

// ============================================================
// Chain detector: find stuck chains in corridors
// ============================================================

struct ChainInfo {
    std::vector<int> agents;      // agent IDs in the chain (front → back)
    std::vector<int> cells;       // cells they occupy
    int front_cell;               // cell at front of chain
    int back_cell;                // cell at back of chain
    std::vector<int> refuges;     // nearby cells with deg >= 3 (escape routes)
    int min_evacuations;          // minimum agents to move to unblock
};

struct Agent {
    int id, location, orientation, goal, active_goal;
    double priority;
    int stuck_ticks=0, total_stuck=0, total_go=0;
};

static std::vector<ChainInfo> detect_chains(
    const Grid& grid, const std::vector<Agent>& agents,
    const std::vector<int>& occ, int min_chain_len = 2, int min_stuck = 3)
{
    std::vector<ChainInfo> chains;
    std::unordered_set<int> visited;

    for (const auto& a : agents) {
        if (a.stuck_ticks < min_stuck) continue;
        if (grid.degree(a.location) != 2) continue;
        if (visited.count(a.id)) continue;

        // BFS along deg-2 cells to find the full chain
        ChainInfo chain;
        std::deque<int> q;
        q.push_back(a.id);
        visited.insert(a.id);

        while (!q.empty()) {
            int aid = q.front(); q.pop_front();
            chain.agents.push_back(aid);
            chain.cells.push_back(agents[aid].location);

            // Expand to neighboring deg-2 cells with stuck agents
            for (int nb : grid.neighbors(agents[aid].location)) {
                int nb_occ = occ[nb];
                if (nb_occ < 0 || visited.count(nb_occ)) continue;
                if (agents[nb_occ].stuck_ticks >= min_stuck) {
                    visited.insert(nb_occ);
                    q.push_back(nb_occ);
                }
            }
        }

        if ((int)chain.agents.size() < min_chain_len) continue;

        // Find refuges: deg >= 3 cells adjacent to chain endpoints
        for (int cell : chain.cells) {
            for (int nb : grid.neighbors(cell)) {
                if (grid.degree(nb) >= 3 && occ[nb] < 0) {
                    bool dup = false;
                    for (int r : chain.refuges) if (r == nb) { dup = true; break; }
                    if (!dup) chain.refuges.push_back(nb);
                }
            }
        }

        chain.front_cell = chain.cells.front();
        chain.back_cell = chain.cells.back();
        chain.min_evacuations = std::min((int)chain.refuges.size(),
                                         (int)chain.agents.size());

        chains.push_back(chain);
    }
    return chains;
}

// ============================================================
// PIBT simulator with chain-aware evacuation
// ============================================================

enum class Mode { NONE, PRI_ONLY, CHAIN_EVAC };

struct Sim {
    const Grid& grid;
    std::vector<Agent> agents;
    std::vector<int> occ;
    Mode mode = Mode::NONE;
    std::mt19937 rng{42};
    int rd = 0;

    // Chain evacuation state
    std::vector<int> temp_refuge_goal;  // -1 = no temporary goal
    int chains_detected = 0;
    int evacuations_assigned = 0;

    Sim(const Grid& g) : grid(g), occ(g.rows*g.cols, -1) {}

    void add(int id, int loc, int ori, int goal, double pri) {
        if (occ[loc]>=0) return;
        agents.push_back({id,loc,ori,goal,goal,pri,0,0,0});
        occ[loc]=id;
        temp_refuge_goal.push_back(-1);
    }

    void tick() {
        int n=(int)agents.size();

        // Chain-aware evacuation: detect and assign refuges
        if (mode == Mode::CHAIN_EVAC) {
            auto chains = detect_chains(grid, agents, occ, 2, 3);
            chains_detected += (int)chains.size();

            for (auto& chain : chains) {
                if (chain.refuges.empty()) continue;

                // Select minimum blockers: front agent(s) of chain
                int to_evac = std::min((int)chain.refuges.size(),
                                       std::max(1, (int)chain.agents.size() / 3));
                for (int i = 0; i < to_evac && i < (int)chain.agents.size(); i++) {
                    int aid = chain.agents[i];
                    int refuge = chain.refuges[i % chain.refuges.size()];
                    temp_refuge_goal[aid] = refuge;
                    evacuations_assigned++;
                }
            }
        }

        // Update active goals and priorities
        for (int i = 0; i < n; i++) {
            auto& a = agents[i];
            a.priority += 1.0;
            a.active_goal = a.goal;

            // Priority reduction for goal-sitting agents
            if ((mode == Mode::PRI_ONLY || mode == Mode::CHAIN_EVAC) &&
                a.location == a.goal) {
                a.priority -= 5.0;
            }

            // Apply temporary refuge goal
            if (mode == Mode::CHAIN_EVAC && temp_refuge_goal[i] >= 0) {
                a.active_goal = temp_refuge_goal[i];
                // Clear refuge once reached
                if (a.location == temp_refuge_goal[i]) {
                    temp_refuge_goal[i] = -1;
                }
            }
        }

        std::vector<int> order(n); std::iota(order.begin(),order.end(),0);
        std::sort(order.begin(),order.end(),[&](int a,int b){
            return agents[a].priority>agents[b].priority;});
        std::vector<bool> dec(n,false); std::vector<int> ch(n,-1);
        for (int i:order) { if (!dec[i]) { rd=0; resolve(i,-1,dec,ch); } }

        for (int i=0;i<n;i++) {
            int t=(ch[i]>=0)?ch[i]:agents[i].location;
            if (t!=agents[i].location) {
                occ[agents[i].location]=-1; agents[i].location=t; occ[t]=i;
                agents[i].stuck_ticks=0; agents[i].total_go++;
            } else { agents[i].stuck_ticks++; agents[i].total_stuck++; }
        }
    }

    bool resolve(int i,int h,std::vector<bool>&d,std::vector<int>&c) {
        if (rd>20){d[i]=true;c[i]=agents[i].location;return false;}
        rd++; d[i]=true;
        struct C{int l;int s;};
        std::vector<C> cs;
        for (int nb:grid.neighbors(agents[i].location))
            cs.push_back({nb,manhattan(nb,agents[i].active_goal,grid.cols)});
        cs.push_back({agents[i].location,
            manhattan(agents[i].location,agents[i].active_goal,grid.cols)});
        std::sort(cs.begin(),cs.end(),[](const C&a,const C&b){
            return a.s!=b.s?a.s<b.s:a.l<b.l;});
        for (auto&x:cs) {
            int o=occ[x.l];
            if (o>=0&&o!=i&&x.l!=agents[i].location) {
                if (c[o]>=0) continue;
                if (h>=0&&o==h) continue;
                if (!d[o]){if (!resolve(o,i,d,c)) continue;} else continue;
            }
            c[i]=x.l; rd--; return true;
        }
        c[i]=agents[i].location; rd--; return false;
    }

    struct R{int ts,tg,mx,g10,g30; int chains,evacs;};
    R run(int t) {
        for (int i=0;i<t;i++) tick();
        R r{0,0,0,0,0,chains_detected,evacuations_assigned};
        for (auto&a:agents){
            r.ts+=a.total_stuck; r.tg+=a.total_go;
            if (a.stuck_ticks>r.mx) r.mx=a.stuck_ticks;
            if (a.stuck_ticks>10) r.g10++;
            if (a.stuck_ticks>30) r.g30++;
        }
        return r;
    }
};

// ============================================================
// Tests
// ============================================================

void test_corridor_chain_10agents() {
    std::cout << "--- Test: 10 agents in 1x15 corridor ---" << std::endl;

    // 1x15 corridor with bypass at cell 7 (3x1 alcove)
    // . . . . . . . . . . . . . . .   row 0 (main corridor)
    // X X X X X X X . X X X X X X X   row 1 (wall except cell 7)
    // X X X X X X X . X X X X X X X   row 2 (wall except cell 7)
    Grid g; g.rows=3; g.cols=15; g.map.assign(45, 1);
    for (int c=0;c<15;c++) g.map[0*15+c] = 0;  // row 0 open
    g.map[1*15+7] = 0;  // alcove at (1,7)
    g.map[2*15+7] = 0;  // alcove at (2,7)

    Mode ms[]={Mode::NONE, Mode::PRI_ONLY, Mode::CHAIN_EVAC};
    const char*ns[]={"NONE", "PRI_ONLY", "CHAIN_EVAC"};

    for (int m=0;m<3;m++) {
        Sim s(g); s.mode=ms[m]; s.rng.seed(42);
        // 10 agents heading East, agent at cell 10 is at goal
        for (int i=0;i<10;i++) {
            int loc = 0*15+i;
            int goal = (i==9) ? loc : 0*15+14;  // a9 at goal (blocker)
            s.add(i, loc, 0, goal, static_cast<double>(10-i));
        }
        auto r=s.run(50);
        std::cout << "  " << std::setw(12) << ns[m]
                  << " stuck=" << std::setw(5) << r.ts
                  << " go=" << std::setw(5) << r.tg
                  << " max=" << std::setw(3) << r.mx
                  << " chains=" << r.chains
                  << " evacs=" << r.evacs << std::endl;
    }
}

void test_warehouse_corridor_chain() {
    std::cout << std::endl << "--- Test: Real warehouse corridor chain ---" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cout << "  SKIP" << std::endl; return;
    }

    // Find a real corridor (deg-2 cells) and place agents there
    std::vector<int> corridor_cells;
    for (int i=0;i<grid.rows*grid.cols;i++) {
        if (grid.map[i]==0 && grid.degree(i)==2)
            corridor_cells.push_back(i);
    }

    // Find a cluster of adjacent deg-2 cells (a real corridor)
    std::vector<std::vector<int>> corridor_groups;
    std::vector<bool> visited(grid.rows*grid.cols, false);
    for (int cell : corridor_cells) {
        if (visited[cell]) continue;
        std::vector<int> group;
        std::deque<int> q; q.push_back(cell); visited[cell]=true;
        while (!q.empty()) {
            int c = q.front(); q.pop_front();
            group.push_back(c);
            for (int nb : grid.neighbors(c)) {
                if (!visited[nb] && grid.degree(nb)==2) {
                    visited[nb]=true; q.push_back(nb);
                }
            }
        }
        if (group.size() >= 3) corridor_groups.push_back(group);
    }

    if (corridor_groups.empty()) {
        std::cout << "  SKIP: no corridor of length >= 3" << std::endl;
        return;
    }

    // Use the longest corridor
    std::sort(corridor_groups.begin(), corridor_groups.end(),
              [](auto& a, auto& b) { return a.size() > b.size(); });
    auto& corr = corridor_groups[0];

    std::cout << "  Corridor: " << corr.size() << " cells, starting at ("
              << corr[0]/grid.cols << "," << corr[0]%grid.cols << ")" << std::endl;

    // Find adjacent intersection (refuge)
    std::vector<int> refuges;
    for (int cell : corr) {
        for (int nb : grid.neighbors(cell)) {
            if (grid.degree(nb) >= 3) {
                bool dup = false;
                for (int r : refuges) if (r == nb) { dup = true; break; }
                if (!dup) refuges.push_back(nb);
            }
        }
    }
    std::cout << "  Refuges: " << refuges.size() << std::endl;

    int n_agents = std::min(6, (int)corr.size());

    Mode ms[]={Mode::NONE, Mode::PRI_ONLY, Mode::CHAIN_EVAC};
    const char*ns[]={"NONE", "PRI_ONLY", "CHAIN_EVAC"};

    for (int m=0;m<3;m++) {
        Sim s(grid); s.mode=ms[m]; s.rng.seed(42);
        for (int i=0;i<n_agents;i++) {
            // Front agent at goal, rest heading to far goal
            int goal = (i==0) ? corr[i] : 1*grid.cols+47;
            s.add(i, corr[i], 0, goal, static_cast<double>(n_agents-i));
        }
        auto r=s.run(40);
        std::cout << "  " << std::setw(12) << ns[m]
                  << " stuck=" << std::setw(5) << r.ts
                  << " go=" << std::setw(5) << r.tg
                  << " max=" << std::setw(3) << r.mx
                  << " chains=" << r.chains
                  << " evacs=" << r.evacs << std::endl;
    }
}

void test_dense_warehouse() {
    std::cout << std::endl << "--- Test: Dense warehouse (80 agents, 80 ticks) ---" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cout << "  SKIP" << std::endl; return;
    }

    std::vector<int> passable;
    for (int i=0;i<grid.rows*grid.cols;i++) if (grid.map[i]==0) passable.push_back(i);

    Mode ms[]={Mode::NONE, Mode::PRI_ONLY, Mode::CHAIN_EVAC};
    const char*ns[]={"NONE", "PRI_ONLY", "CHAIN_EVAC"};

    int base_stuck = 0;
    for (int m=0;m<3;m++) {
        int ts=0,tg=0,mx=0,g10=0,g30=0,chains=0,evacs=0;
        int n_seeds=5;
        for (int seed : {42,123,456,789,1000}) {
            std::mt19937 gen(seed);
            auto sh = passable;
            std::shuffle(sh.begin(), sh.end(), gen);

            Sim s(grid); s.mode=ms[m]; s.rng.seed(seed);
            int n=80;
            for (int i=0;i<n&&i<(int)sh.size();i++) {
                bool at_goal = (gen()%5==0);
                int goal = at_goal ? sh[i] : sh[(n+gen()%(int)(sh.size()-n))%sh.size()];
                s.add(i, sh[i], gen()%4, goal, static_cast<double>(n-i));
            }
            auto r=s.run(80);
            ts+=r.ts; tg+=r.tg; mx=std::max(mx,r.mx);
            g10+=r.g10; g30+=r.g30;
            chains+=r.chains; evacs+=r.evacs;
        }
        if (m==0) base_stuck=ts/n_seeds;
        float pct=base_stuck>0?100.f*(1.f-float(ts/n_seeds)/float(base_stuck)):0;
        std::cout << "  " << std::setw(12) << ns[m]
                  << " stuck=" << std::setw(5) << ts/n_seeds
                  << " go=" << std::setw(5) << tg/n_seeds
                  << " max=" << std::setw(3) << mx
                  << " >30=" << std::setw(3) << g30/n_seeds
                  << " chains=" << chains/n_seeds
                  << " evacs=" << evacs/n_seeds
                  << " (" << std::showpos << std::setprecision(1) << pct
                  << std::noshowpos << "%)" << std::endl;
    }
}

int main() {
    std::cout << "=== Chain-Aware Evacuation Test ===" << std::endl;
    test_corridor_chain_10agents();
    test_warehouse_corridor_chain();
    test_dense_warehouse();
    std::cout << std::endl << "Done." << std::endl;
    return 0;
}

// Chain evacuation edge case test.
// Q: When agents are ALREADY in a corridor chain, does ACTIVE_EVAC help?
// Q: Should each agent get a DIFFERENT evacuation target?
//
// Scenarios:
//   A: 4 agents in corridor, leader at goal → can ACTIVE_EVAC unblock the chain?
//   B: 4 agents in corridor, ALL at their goals → need individual evacuation?
//   C: 6 agents in 2D grid around intersection, multiple at goal
//   D: Real warehouse map, pre-positioned chain stuck
//
// Build: g++ -std=c++17 -O2 -o chain_evacuation_test \
//        tests/chain_evacuation_test.cpp
// Run:   ./chain_evacuation_test

#include <cassert>
#include <iostream>
#include <fstream>
#include <vector>
#include <algorithm>
#include <numeric>
#include <iomanip>
#include <random>

static int manhattan(int a, int b, int cols) {
    return std::abs(a/cols - b/cols) + std::abs(a%cols - b%cols);
}

struct Grid {
    int rows = 0, cols = 0;
    std::vector<int> map;
    bool load(const std::string& p) {
        std::ifstream f(p); if (!f) return false; std::string l;
        std::getline(f, l);
        std::getline(f, l); rows = std::stoi(l.substr(7));
        std::getline(f, l); cols = std::stoi(l.substr(6));
        std::getline(f, l);
        map.assign(rows * cols, 1);
        for (int r = 0; r < rows; r++) {
            std::getline(f, l);
            for (int c = 0; c < cols && c < static_cast<int>(l.size()); c++)
                map[r*cols+c] = (l[c]=='@'||l[c]=='T') ? 1 : 0;
        }
        return true;
    }
    std::vector<int> neighbors(int loc) const {
        std::vector<int> n;
        int r=loc/cols, c=loc%cols;
        if (c<cols-1 && map[loc+1]==0) n.push_back(loc+1);
        if (r<rows-1 && map[loc+cols]==0) n.push_back(loc+cols);
        if (c>0 && map[loc-1]==0) n.push_back(loc-1);
        if (r>0 && map[loc-cols]==0) n.push_back(loc-cols);
        return n;
    }
    int degree(int loc) const { return static_cast<int>(neighbors(loc).size()); }
};

enum class Mode { NONE, PRI_ONLY, ACTIVE, BOTH };

struct Agent {
    int id, location, orientation, goal, active_goal;
    double priority;
    int stuck_ticks=0, total_stuck=0, total_go=0;
};

struct Sim {
    const Grid& grid;
    std::vector<Agent> agents;
    std::vector<int> occ;
    Mode mode = Mode::NONE;
    std::mt19937 rng{42};
    int rd = 0;

    Sim(const Grid& g) : grid(g), occ(g.rows*g.cols, -1) {}

    void add(int id, int loc, int ori, int goal, double pri) {
        if (occ[loc]>=0) return;
        agents.push_back({id,loc,ori,goal,goal,pri,0,0,0});
        occ[loc]=id;
    }

    int find_evac(int idx) {
        int best=-1; int bd=0;
        for (int nb : grid.neighbors(agents[idx].location)) {
            if (occ[nb]>=0) continue;
            int d=grid.degree(nb);
            if (d>bd) { bd=d; best=nb; }
        }
        return best;
    }

    bool is_blocking(int idx) {
        for (int nb : grid.neighbors(agents[idx].location)) {
            int o=occ[nb]; if (o<0||o==idx) continue;
            if (agents[o].active_goal!=nb) return true;
        }
        return false;
    }

    void tick() {
        int n=static_cast<int>(agents.size());
        for (auto& a : agents) {
            a.priority += 1.0;
            a.active_goal = a.goal;
            if (a.location==a.goal) {
                if (mode==Mode::PRI_ONLY||mode==Mode::BOTH) a.priority-=5.0;
                if (mode==Mode::ACTIVE||mode==Mode::BOTH) {
                    int ev=find_evac(static_cast<int>(&a-&agents[0]));
                    if (ev>=0 && is_blocking(static_cast<int>(&a-&agents[0])))
                        a.active_goal=ev;
                }
            }
        }
        std::vector<int> order(n); std::iota(order.begin(),order.end(),0);
        std::sort(order.begin(),order.end(),[&](int a,int b){return agents[a].priority>agents[b].priority;});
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
        cs.push_back({agents[i].location,manhattan(agents[i].location,agents[i].active_goal,grid.cols)});
        std::sort(cs.begin(),cs.end(),[](const C&a,const C&b){return a.s!=b.s?a.s<b.s:a.l<b.l;});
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

    struct R{int ts,tg,mx,g10,g30;};
    R run(int t) {
        for (int i=0;i<t;i++) tick();
        R r{0,0,0,0,0};
        for (auto&a:agents){
            r.ts+=a.total_stuck;r.tg+=a.total_go;
            if (a.stuck_ticks>r.mx)r.mx=a.stuck_ticks;
            if (a.stuck_ticks>10)r.g10++;
            if (a.stuck_ticks>30)r.g30++;
        }
        return r;
    }
};

// ============================================================
// Scenario A: Leader at goal, 3 followers in corridor
// ============================================================

void test_leader_at_goal() {
    std::cout << "--- A: Leader at goal, 3 followers in corridor ---" << std::endl;
    // 1x8: a3@5(goal=5), a2@4→8, a1@3→8, a0@2→8
    Grid g; g.rows=1; g.cols=8; g.map.assign(8,0);

    Mode ms[]={Mode::NONE,Mode::PRI_ONLY,Mode::ACTIVE,Mode::BOTH};
    const char*ns[]={"NONE","PRI","ACTIVE","BOTH"};
    for (int m=0;m<4;m++) {
        Sim s(g); s.mode=ms[m]; s.rng.seed(42);
        s.add(0,2,0,7,3.0); s.add(1,3,0,7,5.0); s.add(2,4,0,7,7.0);
        s.add(3,5,0,5,100.0);  // at goal
        auto r=s.run(30);
        std::cout << "  " << std::setw(8) << ns[m]
                  << " stuck=" << std::setw(4) << r.ts
                  << " go=" << std::setw(4) << r.tg
                  << " max=" << r.mx << std::endl;
    }
}

// ============================================================
// Scenario B: ALL 4 agents at their goals (blocking each other)
// ============================================================

void test_all_at_goal() {
    std::cout << std::endl << "--- B: All at goal in corridor (mutual block) ---" << std::endl;
    // 1x6: a0@1(goal=1), a1@2(goal=2), a2@3(goal=3), a3@4(goal=4)
    // + a4@0→5 needs to pass through all of them
    Grid g; g.rows=1; g.cols=6; g.map.assign(6,0);

    Mode ms[]={Mode::NONE,Mode::PRI_ONLY,Mode::ACTIVE,Mode::BOTH};
    const char*ns[]={"NONE","PRI","ACTIVE","BOTH"};
    for (int m=0;m<4;m++) {
        Sim s(g); s.mode=ms[m]; s.rng.seed(42);
        s.add(0,1,0,1,50.0); s.add(1,2,0,2,50.0);
        s.add(2,3,0,3,50.0); s.add(3,4,0,4,50.0);
        s.add(4,0,0,5,3.0);  // needs to pass through
        auto r=s.run(30);
        // How far did a4 get?
        int a4_loc = s.agents[4].location;
        std::cout << "  " << std::setw(8) << ns[m]
                  << " a4_stuck=" << s.agents[4].total_stuck
                  << " a4_go=" << s.agents[4].total_go
                  << " a4@" << a4_loc
                  << (a4_loc==5?" REACHED":"")
                  << " total_stuck=" << r.ts << std::endl;
    }
}

// ============================================================
// Scenario C: 2D intersection with corridor chain
// ============================================================

void test_2d_intersection_chain() {
    std::cout << std::endl << "--- C: 2D intersection chain (3x5) ---" << std::endl;
    // . . . . .
    // . @ . @ .
    // . . . . .
    Grid g; g.rows=3; g.cols=5; g.map={0,0,0,0,0, 0,1,0,1,0, 0,0,0,0,0};

    Mode ms[]={Mode::NONE,Mode::PRI_ONLY,Mode::ACTIVE,Mode::BOTH};
    const char*ns[]={"NONE","PRI","ACTIVE","BOTH"};
    for (int m=0;m<4;m++) {
        Sim s(g); s.mode=ms[m]; s.rng.seed(42);
        // Corridor at (1,2): deg2
        s.add(0, 0*5+0, 0, 2*5+4, 8.0);  // top-left → bottom-right
        s.add(1, 0*5+2, 1, 2*5+2, 50.0);  // at intersection goal (blocker)
        s.add(2, 1*5+2, 1, 2*5+2, 7.0);   // in corridor → same goal as a1
        s.add(3, 2*5+4, 2, 0*5+0, 6.0);   // opposite direction
        s.add(4, 2*5+2, 3, 0*5+2, 5.0);   // going up through corridor
        auto r=s.run(30);
        std::cout << "  " << std::setw(8) << ns[m]
                  << " stuck=" << std::setw(4) << r.ts
                  << " go=" << std::setw(4) << r.tg
                  << " max=" << r.mx << std::endl;
    }
}

// ============================================================
// Scenario D: Real warehouse with pre-positioned chain
// ============================================================

void test_realmap_chain() {
    std::cout << std::endl << "--- D: Real warehouse, pre-positioned stuck chain ---" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cout << "  SKIP" << std::endl; return;
    }

    // From diagnostic: corridor at col=24 row=22 (deg2)
    // Place chain: 4 agents in corridor + 1 at intersection (goal)
    // (22,24)=deg2, (22,23)=deg4 intersection
    int cor1 = 22*grid.cols+24;  // deg2
    int cor2 = 22*grid.cols+25;  // next cell
    int inter = 22*grid.cols+23; // intersection
    int inter2 = 22*grid.cols+22;

    if (grid.map[cor1]!=0 || grid.map[inter]!=0) {
        std::cout << "  SKIP: cells not passable" << std::endl; return;
    }

    Mode ms[]={Mode::NONE,Mode::PRI_ONLY,Mode::ACTIVE,Mode::BOTH};
    const char*ns[]={"NONE","PRI","ACTIVE","BOTH"};
    for (int m=0;m<4;m++) {
        Sim s(grid); s.mode=ms[m]; s.rng.seed(42);
        // Blocker at intersection, at goal
        s.add(0, inter, 0, inter, 100.0);
        // Chain in corridor heading towards intersection
        s.add(1, cor1, 2, 1*grid.cols+47, 10.0);  // wants to go through inter
        if (grid.map[cor2]==0) s.add(2, cor2, 2, 1*grid.cols+47, 8.0);
        // Agent from other side of intersection
        if (grid.map[inter2]==0) s.add(3, inter2, 0, 30*grid.cols+30, 6.0);
        auto r=s.run(30);
        std::cout << "  " << std::setw(8) << ns[m]
                  << " stuck=" << std::setw(4) << r.ts
                  << " go=" << std::setw(4) << r.tg
                  << " max=" << r.mx
                  << " a0@" << s.agents[0].location << "(goal=" << s.agents[0].goal << ")"
                  << " moved=" << (s.agents[0].location!=inter?"YES":"NO")
                  << std::endl;
    }
}

int main() {
    std::cout << "=== Chain Evacuation Edge Case Test ===" << std::endl;
    test_leader_at_goal();
    test_all_at_goal();
    test_2d_intersection_chain();
    test_realmap_chain();
    std::cout << std::endl << "Done." << std::endl;
    return 0;
}

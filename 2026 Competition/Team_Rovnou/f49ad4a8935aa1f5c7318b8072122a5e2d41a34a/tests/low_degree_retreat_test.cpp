// Low-degree immediate retreat test.
//
// Key insight: at deg-1/deg-2 cells, waiting is ALWAYS worse than retreating.
// - deg-1: only 1 exit. If blocked, push or retreat is the ONLY option.
// - deg-2: 2 exits. If forward is blocked, backward leads to an intersection
//   where agent can find alternative routes. Waiting just wastes ticks.
//
// Current retreat threshold = 5 cycles ≈ 50 ticks. Much too slow for deg-2.
// This test measures: what if deg-1/deg-2 agents retreat after just 1-2 cycles?
//
// Build: g++ -std=c++17 -O2 -o low_degree_retreat_test \
//        tests/low_degree_retreat_test.cpp
// Run:   ./low_degree_retreat_test

#include <cassert>
#include <iostream>
#include <fstream>
#include <vector>
#include <queue>
#include <algorithm>
#include <numeric>
#include <iomanip>
#include <random>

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

    int nearest_intersection(int start) const {
        if (degree(start)>=3) return start;
        std::vector<bool> vis(rows*cols,false);
        std::queue<int> q; q.push(start); vis[start]=true;
        while(!q.empty()){
            int cur=q.front();q.pop();
            if(degree(cur)>=3) return cur;
            for(int nb:neighbors(cur))
                if(!vis[nb]){vis[nb]=true;q.push(nb);}
        }
        return start;
    }
    std::vector<int> passable_cells() const {
        std::vector<int> c;
        for(int i=0;i<rows*cols;i++) if(map[i]==0) c.push_back(i);
        return c;
    }
};

struct Agent {
    int id, location, orientation, goal;
    int active_goal;
    double priority;
    int stuck_ticks=0, total_stuck=0, total_go=0;
    int stuck_cycles=0, last_loc=-1;
    bool retreating=false;
};

struct Sim {
    const Grid& grid;
    std::vector<Agent> agents;
    std::vector<int> occ;
    std::mt19937 rng{42};
    int rd=0;

    // Retreat config
    int retreat_threshold_deg12 = 5;  // cycles before retreat for deg-1/2
    int retreat_threshold_other = 5;  // cycles before retreat for deg-3+
    int retreat_count = 0;

    Sim(const Grid& g) : grid(g), occ(g.rows*g.cols,-1) {}

    void add(int id, int loc, int ori, int goal, double pri) {
        if(occ[loc]>=0) return;
        agents.push_back({id,loc,ori,goal,goal,pri,0,0,0,0,loc,false});
        occ[loc]=id;
    }

    void tick() {
        int n=(int)agents.size();

        // Track stuck and retreat
        for (auto& a : agents) {
            if (a.location == a.last_loc) a.stuck_cycles++;
            else {
                a.stuck_cycles = 0;
                if (a.retreating && grid.degree(a.location) >= 3) {
                    a.active_goal = a.goal;
                    a.retreating = false;
                }
            }
            a.last_loc = a.location;

            // Degree-aware retreat
            int deg = grid.degree(a.location);
            int threshold = (deg <= 2) ? retreat_threshold_deg12 : retreat_threshold_other;

            if (!a.retreating && a.stuck_cycles >= threshold && a.location != a.goal) {
                int retreat_target = grid.nearest_intersection(a.location);
                if (retreat_target != a.location) {
                    a.active_goal = retreat_target;
                    a.retreating = true;
                    retreat_count++;
                }
            }

            // Priority
            a.priority += 1.0;
            if (a.location == a.goal) a.priority -= 5.0;
            // Deg-1 boost (existing)
            if (deg == 1 && a.location != a.goal) a.priority += 10.0;
        }

        std::vector<int> order(n); std::iota(order.begin(),order.end(),0);
        std::sort(order.begin(),order.end(),[&](int a,int b){
            return agents[a].priority>agents[b].priority;});
        std::vector<bool> dec(n,false); std::vector<int> ch(n,-1);
        for(int i:order){if(!dec[i]){rd=0;resolve(i,-1,dec,ch);}}
        for(int i=0;i<n;i++){
            int t=(ch[i]>=0)?ch[i]:agents[i].location;
            if(t!=agents[i].location){
                occ[agents[i].location]=-1; agents[i].location=t; occ[t]=i;
                agents[i].stuck_ticks=0; agents[i].total_go++;
            } else { agents[i].stuck_ticks++; agents[i].total_stuck++; }
        }
    }

    bool resolve(int i,int h,std::vector<bool>&d,std::vector<int>&c){
        if(rd>20){d[i]=true;c[i]=agents[i].location;return false;}
        rd++;d[i]=true;
        struct C{int l;int s;};
        std::vector<C> cs;
        for(int nb:grid.neighbors(agents[i].location))
            cs.push_back({nb,manhattan(nb,agents[i].active_goal,grid.cols)});
        cs.push_back({agents[i].location,
            manhattan(agents[i].location,agents[i].active_goal,grid.cols)});
        std::sort(cs.begin(),cs.end(),[](const C&a,const C&b){
            return a.s!=b.s?a.s<b.s:a.l<b.l;});
        for(auto&x:cs){
            int o=occ[x.l];
            if(o>=0&&o!=i&&x.l!=agents[i].location){
                if(c[o]>=0)continue;if(h>=0&&o==h)continue;
                if(!d[o]){if(!resolve(o,i,d,c))continue;}else continue;
            }
            c[i]=x.l;rd--;return true;
        }
        c[i]=agents[i].location;rd--;return false;
    }

    struct R{int ts,tg,mx,g30,g100,retreats;};
    R run(int t){
        for(int i=0;i<t;i++)tick();
        R r{0,0,0,0,0,retreat_count};
        for(auto&a:agents){
            r.ts+=a.total_stuck;r.tg+=a.total_go;
            if(a.stuck_ticks>r.mx)r.mx=a.stuck_ticks;
            if(a.stuck_ticks>30)r.g30++;
            if(a.stuck_ticks>100)r.g100++;
        }
        return r;
    }
};

int main() {
    std::cout << "=== Low-Degree Retreat Test ===" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cerr << "Failed to load map" << std::endl; return 1;
    }
    auto passable = grid.passable_cells();

    // Count deg distribution
    int d1=0,d2=0,d3=0,d4=0;
    for(int loc:passable){
        int d=grid.degree(loc);
        if(d==1)d1++;else if(d==2)d2++;else if(d==3)d3++;else d4++;
    }
    std::cout << "Map: deg1=" << d1 << " deg2=" << d2
              << " deg3=" << d3 << " deg4=" << d4 << std::endl;

    // Test: vary retreat threshold for deg-1/2
    std::cout << std::endl
              << std::setw(10) << "deg12_th"
              << std::setw(10) << "other_th"
              << std::setw(10) << "stuck"
              << std::setw(8) << "go"
              << std::setw(8) << "max"
              << std::setw(6) << ">30"
              << std::setw(6) << ">100"
              << std::setw(10) << "retreats"
              << std::setw(10) << "vs base" << std::endl;
    std::cout << std::string(78,'-') << std::endl;

    int base_stuck = 0;
    struct Config { int deg12; int other; const char* name; };
    Config configs[] = {
        {999, 999, "NO_RETREAT"},  // no retreat at all
        {5, 5, "ALL=5"},          // current
        {2, 5, "d12=2"},          // fast retreat for deg-1/2
        {1, 5, "d12=1"},          // immediate retreat for deg-1/2
        {1, 3, "d12=1,o=3"},      // fast for both
        {1, 2, "d12=1,o=2"},      // very fast for both
    };

    int n_agents=100, ticks=200, n_seeds=5;

    for (auto& cfg : configs) {
        int ts=0,tg=0,mx=0,g30=0,g100=0,retreats=0;
        for(int seed:{42,123,456,789,1000}){
            std::mt19937 gen(seed);
            auto sh=passable; std::shuffle(sh.begin(),sh.end(),gen);
            Sim sim(grid); sim.rng.seed(seed);
            sim.retreat_threshold_deg12 = cfg.deg12;
            sim.retreat_threshold_other = cfg.other;
            for(int i=0;i<n_agents&&i<(int)sh.size();i++){
                bool at_goal=(gen()%5==0);
                int goal=at_goal?sh[i]:sh[(n_agents+gen()%(int)(sh.size()-n_agents))%sh.size()];
                sim.add(i,sh[i],gen()%4,goal,double(n_agents-i));
            }
            auto r=sim.run(ticks);
            ts+=r.ts;tg+=r.tg;mx=std::max(mx,r.mx);
            g30+=r.g30;g100+=r.g100;retreats+=r.retreats;
        }
        if(cfg.deg12==999) base_stuck=ts/n_seeds;
        float pct=base_stuck>0?100.f*(1.f-float(ts/n_seeds)/float(base_stuck)):0;
        std::cout << std::setw(10) << cfg.name
                  << std::setw(10) << cfg.other
                  << std::setw(10) << ts/n_seeds
                  << std::setw(8) << tg/n_seeds
                  << std::setw(8) << mx
                  << std::setw(6) << g30/n_seeds
                  << std::setw(6) << g100/n_seeds
                  << std::setw(10) << retreats/n_seeds
                  << std::setw(9) << std::showpos << std::setprecision(1) << pct
                  << std::noshowpos << "%" << std::endl;
    }

    std::cout << std::endl << "Done." << std::endl;
    return 0;
}

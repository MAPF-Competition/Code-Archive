// Two-hub corridor body retreat comparison test.
// Compares retreat conditions on real warehouse map:
//   A: NO_RETREAT (baseline)
//   B: deg<=2 raw (previous — risks random regression)
//   C: two_hub corridor body only (new — warehouse-specific)
//   D: two_hub corridor body + dist_to_hub >= 2 (stricter)
//
// Build: g++ -std=c++17 -O2 -o corridor_body_retreat_test \
//        tests/corridor_body_retreat_test.cpp
// Run:   ./corridor_body_retreat_test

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

struct CorridorInfo { int id, hub_a, hub_b; std::vector<int> body; int length; };

struct Grid {
    int rows=0, cols=0;
    std::vector<int> map;
    std::vector<int> cell_corridor;
    std::vector<CorridorInfo> corridors;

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
    }

    int nearest_intersection(int start) const {
        if(degree(start)>=3) return start;
        std::vector<bool> vis(rows*cols,false);
        std::queue<int> q; q.push(start); vis[start]=true;
        while(!q.empty()){
            int cur=q.front();q.pop();
            if(degree(cur)>=3) return cur;
            for(int nb:neighbors(cur)) if(!vis[nb]){vis[nb]=true;q.push(nb);}
        }
        return start;
    }

    // BFS distance from loc to nearest hub of its corridor
    int dist_to_nearest_hub(int loc) const {
        int cor = cell_corridor[loc];
        if (cor < 0 || cor >= (int)corridors.size()) return 999;
        auto& ci = corridors[cor];
        int d = 999;
        if (ci.hub_a >= 0) d = std::min(d, manhattan(loc, ci.hub_a, cols));
        if (ci.hub_b >= 0) d = std::min(d, manhattan(loc, ci.hub_b, cols));
        return d;
    }
};

enum class RetreatMode { NONE, DEG2_RAW, CORRIDOR_BODY, CORRIDOR_BODY_DIST2 };

struct Agent {
    int id, location, orientation, goal, active_goal;
    double priority;
    int stuck_ticks=0, total_stuck=0, total_go=0;
    int stuck_cycles=0, last_loc=-1;
    bool retreating=false;
};

struct Sim {
    const Grid& grid;
    std::vector<Agent> agents;
    std::vector<int> occ;
    RetreatMode mode = RetreatMode::NONE;
    std::mt19937 rng{42};
    int rd=0, retreat_count=0;

    Sim(const Grid& g) : grid(g), occ(g.rows*g.cols,-1) {}
    void add(int id, int loc, int ori, int goal, double pri) {
        if(occ[loc]>=0) return;
        agents.push_back({id,loc,ori,goal,goal,pri,0,0,0,0,loc,false});
        occ[loc]=id;
    }

    bool should_fast_retreat(int loc) const {
        switch (mode) {
            case RetreatMode::NONE: return false;
            case RetreatMode::DEG2_RAW:
                return grid.degree(loc) <= 2;
            case RetreatMode::CORRIDOR_BODY: {
                if (grid.degree(loc) > 2) return false;
                int cor = grid.cell_corridor[loc];
                if (cor < 0 || cor >= (int)grid.corridors.size()) return false;
                auto& ci = grid.corridors[cor];
                return (ci.hub_a >= 0 && ci.hub_b >= 0);
            }
            case RetreatMode::CORRIDOR_BODY_DIST2: {
                if (grid.degree(loc) > 2) return false;
                int cor = grid.cell_corridor[loc];
                if (cor < 0 || cor >= (int)grid.corridors.size()) return false;
                auto& ci = grid.corridors[cor];
                if (ci.hub_a < 0 || ci.hub_b < 0) return false;
                return grid.dist_to_nearest_hub(loc) >= 2;
            }
        }
        return false;
    }

    void tick() {
        int n=(int)agents.size();
        for(auto&a:agents){
            if(a.location==a.last_loc) a.stuck_cycles++;
            else {
                a.stuck_cycles=0;
                if(a.retreating && grid.degree(a.location)>=3){
                    a.active_goal=a.goal; a.retreating=false;
                }
            }
            a.last_loc=a.location;
            int thresh = should_fast_retreat(a.location) ? 1 : 5;
            if(!a.retreating && a.stuck_cycles>=thresh && a.location!=a.goal){
                int rt = grid.nearest_intersection(a.location);
                if(rt!=a.location){a.active_goal=rt;a.retreating=true;retreat_count++;}
            }
            a.priority+=1.0;
            if(a.location==a.goal) a.priority-=5.0;
            if(grid.degree(a.location)==1&&a.location!=a.goal) a.priority+=10.0;
        }
        std::vector<int> order(n); std::iota(order.begin(),order.end(),0);
        std::sort(order.begin(),order.end(),[&](int a,int b){return agents[a].priority>agents[b].priority;});
        std::vector<bool> dec(n,false); std::vector<int> ch(n,-1);
        for(int i:order){if(!dec[i]){rd=0;resolve(i,-1,dec,ch);}}
        for(int i=0;i<n;i++){
            int t=(ch[i]>=0)?ch[i]:agents[i].location;
            if(t!=agents[i].location){occ[agents[i].location]=-1;agents[i].location=t;occ[t]=i;agents[i].stuck_ticks=0;agents[i].total_go++;}
            else{agents[i].stuck_ticks++;agents[i].total_stuck++;}
        }
    }
    bool resolve(int i,int h,std::vector<bool>&d,std::vector<int>&c){
        if(rd>20){d[i]=true;c[i]=agents[i].location;return false;}
        rd++;d[i]=true;
        struct C{int l;int s;};
        std::vector<C> cs;
        for(int nb:grid.neighbors(agents[i].location))
            cs.push_back({nb,manhattan(nb,agents[i].active_goal,grid.cols)});
        cs.push_back({agents[i].location,manhattan(agents[i].location,agents[i].active_goal,grid.cols)});
        std::sort(cs.begin(),cs.end(),[](const C&a,const C&b){return a.s!=b.s?a.s<b.s:a.l<b.l;});
        for(auto&x:cs){int o=occ[x.l];
            if(o>=0&&o!=i&&x.l!=agents[i].location){if(c[o]>=0)continue;if(h>=0&&o==h)continue;
                if(!d[o]){if(!resolve(o,i,d,c))continue;}else continue;}
            c[i]=x.l;rd--;return true;}
        c[i]=agents[i].location;rd--;return false;
    }
    struct R{int ts,tg,mx,g30,g100;int retreats;};
    R run(int t){for(int i=0;i<t;i++)tick();
        R r{0,0,0,0,0,retreat_count};
        for(auto&a:agents){r.ts+=a.total_stuck;r.tg+=a.total_go;
            if(a.stuck_ticks>r.mx)r.mx=a.stuck_ticks;
            if(a.stuck_ticks>30)r.g30++;if(a.stuck_ticks>100)r.g100++;}
        return r;}
};

int main() {
    std::cout << "=== Corridor Body Retreat Comparison ===" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cerr << "Failed" << std::endl; return 1;
    }
    grid.extract_corridors();
    auto passable = grid.passable_cells();

    // Count cells per condition
    int n_deg2_raw=0, n_cor_body=0, n_cor_body_d2=0;
    for (int loc : passable) {
        if (grid.degree(loc)<=2) n_deg2_raw++;
        int cor=grid.cell_corridor[loc];
        if (cor>=0 && cor<(int)grid.corridors.size() && grid.degree(loc)<=2) {
            auto&ci=grid.corridors[cor];
            if (ci.hub_a>=0 && ci.hub_b>=0) {
                n_cor_body++;
                if (grid.dist_to_nearest_hub(loc)>=2) n_cor_body_d2++;
            }
        }
    }
    std::cout << "Applicable cells: deg2_raw=" << n_deg2_raw
              << " cor_body=" << n_cor_body
              << " cor_body_d2=" << n_cor_body_d2 << std::endl;

    RetreatMode modes[] = {RetreatMode::NONE, RetreatMode::DEG2_RAW,
                           RetreatMode::CORRIDOR_BODY, RetreatMode::CORRIDOR_BODY_DIST2};
    const char* names[] = {"NONE", "DEG2_RAW", "COR_BODY", "COR_BODY_D2"};

    int n_agents=100, ticks=200, n_seeds=5;

    std::cout << std::setw(14) << "Mode"
              << std::setw(10) << "stuck"
              << std::setw(8) << "go"
              << std::setw(8) << "max"
              << std::setw(6) << ">30"
              << std::setw(6) << ">100"
              << std::setw(10) << "retreats"
              << std::setw(10) << "vs base" << std::endl;
    std::cout << std::string(72,'-') << std::endl;

    int base=0;
    for(int m=0;m<4;m++){
        int ts=0,tg=0,mx=0,g30=0,g100=0,retreats=0;
        for(int seed:{42,123,456,789,1000}){
            std::mt19937 gen(seed);
            auto sh=passable;std::shuffle(sh.begin(),sh.end(),gen);
            Sim sim(grid);sim.mode=modes[m];sim.rng.seed(seed);
            for(int i=0;i<n_agents&&i<(int)sh.size();i++){
                bool at_goal=(gen()%5==0);
                int goal=at_goal?sh[i]:sh[(n_agents+gen()%(int)(sh.size()-n_agents))%sh.size()];
                sim.add(i,sh[i],gen()%4,goal,double(n_agents-i));
            }
            auto r=sim.run(ticks);
            ts+=r.ts;tg+=r.tg;mx=std::max(mx,r.mx);g30+=r.g30;g100+=r.g100;retreats+=r.retreats;
        }
        if(m==0)base=ts/n_seeds;
        float pct=base>0?100.f*(1.f-float(ts/n_seeds)/float(base)):0;
        std::cout << std::setw(14) << names[m]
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

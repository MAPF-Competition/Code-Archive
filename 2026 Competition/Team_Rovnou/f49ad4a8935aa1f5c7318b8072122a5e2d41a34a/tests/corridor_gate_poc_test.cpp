// Layer C POC: Corridor gate test on REAL warehouse map.
//
// Tests the corridor gate concept using warehouse_small.map:
//   - Detect actual corridors with check_entering()
//   - Block opposite-direction entry at plan-to-staging boundary
//   - Measure stuck reduction and throughput impact
//
// Success: max_streak reduced, throughput regression <= 2%
//
// Build: g++ -std=c++17 -O2 -o corridor_gate_poc_test \
//        tests/corridor_gate_poc_test.cpp
// Run:   ./corridor_gate_poc_test

#include <cassert>
#include <iostream>
#include <fstream>
#include <vector>
#include <deque>
#include <queue>
#include <algorithm>
#include <numeric>
#include <iomanip>
#include <random>
#include <unordered_map>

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
// Corridor gate state
// ============================================================

struct CorridorState {
    enum Dir { IDLE, A_TO_B, B_TO_A };
    Dir direction = IDLE;
    int occupant_count = 0;
    int hold_ticks = 0;
    static constexpr int MAX_HOLD = 15;
};

struct CorridorGate {
    std::vector<CorridorState> states;
    void init(int n) { states.assign(n, CorridorState{}); }

    bool allow_entry(int cor, int dir) const {
        if(cor<0||cor>=(int)states.size()) return true;
        auto&s=states[cor];
        if(s.direction==CorridorState::IDLE) return true;
        if((dir==0&&s.direction==CorridorState::A_TO_B)||
           (dir==1&&s.direction==CorridorState::B_TO_A)) return true;
        if(s.hold_ticks>=CorridorState::MAX_HOLD&&s.occupant_count==0) return true;
        return false;
    }
    void enter(int cor, int dir) {
        if(cor<0||cor>=(int)states.size()) return;
        auto&s=states[cor];
        if(s.direction==CorridorState::IDLE)
            s.direction=(dir==0)?CorridorState::A_TO_B:CorridorState::B_TO_A;
        s.occupant_count++;
    }
    void exit_corridor(int cor) {
        if(cor<0||cor>=(int)states.size()) return;
        auto&s=states[cor];
        s.occupant_count=std::max(0,s.occupant_count-1);
        if(s.occupant_count==0){s.direction=CorridorState::IDLE;s.hold_ticks=0;}
    }
    void tick_all() {
        for(auto&s:states)
            if(s.direction!=CorridorState::IDLE) s.hold_ticks++;
    }
};

// ============================================================
// Simplified PIBT + corridor gate
// ============================================================

struct Agent {
    int id, location, orientation, goal;
    double priority;
    int stuck_ticks=0, total_stuck=0, total_go=0;
};

struct Sim {
    const Grid& grid;
    std::vector<Agent> agents;
    std::vector<int> occ;
    CorridorGate gate;
    bool use_gate = false;
    std::mt19937 rng{42};
    int rd=0, gate_denials=0;

    Sim(const Grid& g) : grid(g), occ(g.rows*g.cols,-1) {}

    void add(int id, int loc, int ori, int goal, double pri) {
        if(occ[loc]>=0) return;
        agents.push_back({id,loc,ori,goal,pri,0,0,0});
        occ[loc]=id;
    }

    void tick() {
        int n=(int)agents.size();

        // Track corridor exits
        if (use_gate) {
            for (auto&a:agents) {
                // Simple: if agent moved out of corridor, exit
                // (tracked by checking if previous corridor != current)
            }
        }

        for(auto&a:agents) {
            a.priority+=1.0;
            if(a.location==a.goal) a.priority-=5.0; // PRI_ONLY
        }

        std::vector<int> order(n); std::iota(order.begin(),order.end(),0);
        std::sort(order.begin(),order.end(),[&](int a,int b){
            return agents[a].priority>agents[b].priority;});
        std::vector<bool> dec(n,false); std::vector<int> ch(n,-1);
        for(int i:order){if(!dec[i]){rd=0;resolve(i,-1,dec,ch);}}

        for(int i=0;i<n;i++){
            int t=(ch[i]>=0)?ch[i]:agents[i].location;
            if(t!=agents[i].location){
                // Gate check on actual movement
                if(use_gate){
                    int cor=grid.check_entering(agents[i].location,t);
                    if(cor>=0){
                        int dir=grid.entry_direction(agents[i].location,t);
                        if(!gate.allow_entry(cor,dir)){
                            gate_denials++;
                            t=agents[i].location; // denied: stay
                        } else {
                            gate.enter(cor,dir);
                        }
                    }
                    // Exit tracking
                    int old_cor=grid.cell_corridor[agents[i].location];
                    int new_cor=grid.cell_corridor[t];
                    if(old_cor>=0&&new_cor!=old_cor) gate.exit_corridor(old_cor);
                }
                occ[agents[i].location]=-1;
                agents[i].location=t;
                occ[t]=i;
                agents[i].stuck_ticks=0; agents[i].total_go++;
            } else {
                agents[i].stuck_ticks++; agents[i].total_stuck++;
            }
        }
        if(use_gate) gate.tick_all();
    }

    bool resolve(int i,int h,std::vector<bool>&d,std::vector<int>&c){
        if(rd>20){d[i]=true;c[i]=agents[i].location;return false;}
        rd++;d[i]=true;
        struct C{int l;int s;};
        std::vector<C> cs;
        for(int nb:grid.neighbors(agents[i].location))
            cs.push_back({nb,manhattan(nb,agents[i].goal,grid.cols)});
        cs.push_back({agents[i].location,manhattan(agents[i].location,agents[i].goal,grid.cols)});
        std::sort(cs.begin(),cs.end(),[](const C&a,const C&b){return a.s!=b.s?a.s<b.s:a.l<b.l;});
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

    struct R{int ts,tg,mx,g30,g100;int denials;};
    R run(int t){
        for(int i=0;i<t;i++)tick();
        R r{0,0,0,0,0,gate_denials};
        for(auto&a:agents){
            r.ts+=a.total_stuck;r.tg+=a.total_go;
            if(a.stuck_ticks>r.mx)r.mx=a.stuck_ticks;
            if(a.stuck_ticks>30)r.g30++;
            if(a.stuck_ticks>100)r.g100++;
        }
        return r;
    }
};

// ============================================================
// Tests on real warehouse map
// ============================================================

int main() {
    std::cout << "=== Corridor Gate POC Test (Real Warehouse) ===" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cerr << "Failed to load map" << std::endl; return 1;
    }
    grid.extract_corridors();

    std::vector<int> passable;
    for(int i=0;i<grid.rows*grid.cols;i++) if(grid.map[i]==0) passable.push_back(i);

    std::cout << "Map: " << grid.rows << "x" << grid.cols
              << " corridors=" << grid.corridors.size()
              << " entry_edges=" << grid.entry_edges.size() << std::endl;

    // ============================================================
    // Test 1: Long duration (300 ticks) — measure max_streak properly
    // ============================================================
    std::cout << std::endl << "--- Test 1: 80 agents, 300 ticks, 7 seeds ---" << std::endl;

    int n_agents=80, ticks=300, n_seeds=7;

    std::cout << std::setw(10) << "Mode"
              << std::setw(10) << "stuck"
              << std::setw(8) << "go"
              << std::setw(8) << "max"
              << std::setw(6) << ">30"
              << std::setw(6) << ">100"
              << std::setw(6) << ">200"
              << std::setw(10) << "denials"
              << std::setw(10) << "vs base" << std::endl;
    std::cout << std::string(74,'-') << std::endl;

    int base_stuck=0;
    for (bool use_gate : {false, true}) {
        int ts=0,tg=0,mx=0,g30=0,g100=0,g200=0,denials=0;
        for(int seed:{42,123,456,789,1000,2025,3000}){
            std::mt19937 gen(seed);
            auto sh=passable; std::shuffle(sh.begin(),sh.end(),gen);
            Sim sim(grid); sim.use_gate=use_gate; sim.rng.seed(seed);
            if(use_gate) sim.gate.init((int)grid.corridors.size());
            for(int i=0;i<n_agents&&i<(int)sh.size();i++){
                bool at_goal=(gen()%5==0);
                int goal=at_goal?sh[i]:sh[(n_agents+gen()%((int)sh.size()-n_agents))%sh.size()];
                sim.add(i,sh[i],gen()%4,goal,double(n_agents-i));
            }
            auto r=sim.run(ticks);
            ts+=r.ts;tg+=r.tg;mx=std::max(mx,r.mx);
            g30+=r.g30;g100+=r.g100;denials+=r.denials;
            for(auto&a:sim.agents) if(a.stuck_ticks>200) g200++;
        }
        if(!use_gate) base_stuck=ts/n_seeds;
        float pct=base_stuck>0?100.f*(1.f-float(ts/n_seeds)/float(base_stuck)):0;
        std::cout << std::setw(10) << (use_gate?"GATE":"NONE")
                  << std::setw(10) << ts/n_seeds
                  << std::setw(8) << tg/n_seeds
                  << std::setw(8) << mx
                  << std::setw(6) << g30/n_seeds
                  << std::setw(6) << g100/n_seeds
                  << std::setw(6) << g200/n_seeds
                  << std::setw(10) << denials/n_seeds
                  << std::setw(9) << std::showpos << std::setprecision(1) << pct
                  << std::noshowpos << "%" << std::endl;
    }

    // ============================================================
    // Test 2: Adversarial — heavy one-way + minority reverse
    // ============================================================
    std::cout << std::endl << "--- Test 2: Adversarial (heavy one-way + minority reverse) ---" << std::endl;

    // Find a corridor with 2 hubs
    int test_cor = -1;
    for(auto&cor:grid.corridors)
        if(cor.hub_a>=0&&cor.hub_b>=0&&cor.length>=2){test_cor=cor.id;break;}

    if (test_cor >= 0) {
        auto& cor = grid.corridors[test_cor];
        std::cout << "  corridor " << test_cor << ": hubs ("
                  << cor.hub_a/grid.cols << "," << cor.hub_a%grid.cols << ")-("
                  << cor.hub_b/grid.cols << "," << cor.hub_b%grid.cols
                  << ") len=" << cor.length << std::endl;

        // Place 6 agents heading A→B, 2 heading B→A
        // Measure if minority (B→A) gets starved
        for (bool use_gate : {false, true}) {
            Sim sim(grid); sim.use_gate=use_gate; sim.rng.seed(42);
            if(use_gate) sim.gate.init((int)grid.corridors.size());

            // Find cells near hub_a and hub_b
            auto nbs_a = grid.neighbors(cor.hub_a);
            auto nbs_b = grid.neighbors(cor.hub_b);

            // Majority: near hub_a, going to hub_b side
            int placed=0;
            for(int nb:nbs_a){
                if(grid.cell_corridor[nb]<0 && placed<6){
                    sim.add(placed, nb, 0, cor.hub_b, double(10-placed));
                    placed++;
                }
            }
            // Also use hub_a itself
            if(placed<6){sim.add(placed,cor.hub_a,0,cor.hub_b,double(10-placed));placed++;}

            // Minority: near hub_b, going to hub_a side
            for(int nb:nbs_b){
                if(grid.cell_corridor[nb]<0 && placed<8){
                    sim.add(placed, nb, 2, cor.hub_a, double(10-placed));
                    placed++;
                }
            }

            auto r=sim.run(100);
            // Count majority vs minority stuck
            int maj_stuck=0, min_stuck=0, maj_go=0, min_go=0;
            for(auto&a:sim.agents){
                if(a.goal==cor.hub_b){maj_stuck+=a.total_stuck;maj_go+=a.total_go;}
                else{min_stuck+=a.total_stuck;min_go+=a.total_go;}
            }
            std::cout << "  gate=" << (use_gate?"ON ":"OFF")
                      << " maj_stuck=" << maj_stuck << " maj_go=" << maj_go
                      << " min_stuck=" << min_stuck << " min_go=" << min_go
                      << " denials=" << r.denials
                      << " max=" << r.mx << std::endl;
        }
    } else {
        std::cout << "  SKIP: no corridor with 2 hubs" << std::endl;
    }

    // ============================================================
    // Test 3: Direction switch count
    // ============================================================
    std::cout << std::endl << "--- Test 3: Gate direction switches ---" << std::endl;
    {
        Sim sim(grid); sim.use_gate=true; sim.rng.seed(42);
        sim.gate.init((int)grid.corridors.size());
        std::mt19937 gen(42);
        auto sh=passable; std::shuffle(sh.begin(),sh.end(),gen);
        for(int i=0;i<80&&i<(int)sh.size();i++){
            int goal=sh[(80+gen()%((int)sh.size()-80))%sh.size()];
            sim.add(i,sh[i],gen()%4,goal,double(80-i));
        }
        // Track direction switches
        std::vector<int> prev_dir(grid.corridors.size(), -1);
        int switches=0;
        for(int t=0;t<200;t++){
            sim.tick();
            for(int c=0;c<(int)grid.corridors.size();c++){
                int cur=(int)sim.gate.states[c].direction;
                if(prev_dir[c]>=0 && cur!=prev_dir[c] && cur!=0/*IDLE*/) switches++;
                prev_dir[c]=cur;
            }
        }
        std::cout << "  direction_switches=" << switches
                  << " over 200 ticks, " << grid.corridors.size() << " corridors" << std::endl;
        std::cout << "  avg=" << std::setprecision(2)
                  << float(switches)/200.f << "/tick" << std::endl;
    }

    std::cout << std::endl << "Done." << std::endl;
    return 0;
}

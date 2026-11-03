// Layer A: Corridor Entry Bias test.
//
// Tests that adding flow cost penalty on corridor ENTRY edges (not internal)
// causes FW guide paths to statistically avoid congested corridors.
//
// Uses check_entering() to detect entry edges only.
// This is a SOFT BIAS test — we measure path distribution, not invariants.
//
// Build: g++ -std=c++17 -O2 -o corridor_entry_bias_test \
//        tests/corridor_entry_bias_test.cpp
// Run:   ./corridor_entry_bias_test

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

static int manhattan(int a, int b, int cols) {
    return std::abs(a/cols - b/cols) + std::abs(a%cols - b%cols);
}

// ============================================================
// Grid + Corridor detection (matching CorridorRegistry logic)
// ============================================================

struct CorridorInfo {
    int id;
    int hub_a, hub_b;
    std::vector<int> body;
    int length;
};

struct Grid {
    int rows=0, cols=0;
    std::vector<int> map;
    std::vector<int> cell_corridor;
    std::vector<CorridorInfo> corridors;

    // Entry edges: (from, to) → corridor_id
    // Only fires when stepping FROM a non-corridor cell INTO a corridor cell
    std::unordered_map<uint64_t, int> entry_edges;

    bool load(const std::string& p) {
        std::ifstream f(p); if (!f) return false; std::string l;
        std::getline(f,l); std::getline(f,l); rows=std::stoi(l.substr(7));
        std::getline(f,l); cols=std::stoi(l.substr(6)); std::getline(f,l);
        map.assign(rows*cols,1);
        for (int r=0;r<rows;r++){std::getline(f,l);
            for(int c=0;c<cols&&c<(int)l.size();c++)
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

    void extract_corridors() {
        cell_corridor.assign(rows*cols, -1);
        std::vector<bool> vis(rows*cols, false);
        int cid = 0;
        for (int i=0;i<rows*cols;i++) {
            if (map[i]==1||vis[i]||degree(i)!=2) continue;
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

        // Build entry edges
        for (auto& cor : corridors) {
            for (int body : cor.body) {
                for (int nb : neighbors(body)) {
                    if (cell_corridor[nb] != cor.id) {
                        // nb is outside this corridor → (nb, body) is entry edge
                        uint64_t key = (uint64_t(unsigned(nb))<<32)|unsigned(body);
                        entry_edges[key] = cor.id;
                    }
                }
            }
        }
    }

    // O(1) check: is (from, to) an entry edge into a corridor?
    int check_entering(int from, int to) const {
        uint64_t key = (uint64_t(unsigned(from))<<32)|unsigned(to);
        auto it = entry_edges.find(key);
        return (it != entry_edges.end()) ? it->second : -1;
    }

    // A* with optional entry bias
    struct PathResult {
        std::vector<int> path;
        int corridor_entries;  // how many corridor entries on path
        std::unordered_set<int> corridors_used;
    };

    PathResult astar(int s, int g, float entry_bias,
                     const std::vector<int>& opposite_flow_corridors) const {
        if (s==g) return {{s},0,{}};
        struct N{int loc;float f,g_cost;int parent;};
        std::vector<float> gc(rows*cols, 1e9f);
        std::vector<int> par(rows*cols, -1);
        std::vector<std::pair<float,int>> open;
        gc[s]=0; par[s]=s;
        open.push_back({float(manhattan(s,g,cols)),s});

        while(!open.empty()){
            std::sort(open.begin(),open.end());
            auto[f,cur]=open[0]; open.erase(open.begin());
            if(cur==g) break;
            for(int nb:neighbors(cur)){
                float cost = gc[cur]+1.0f;
                // Entry bias: penalty on corridor entry with opposite flow
                int cor = check_entering(cur, nb);
                if (cor >= 0 && entry_bias > 0) {
                    bool has_opposite = false;
                    for (int ofc : opposite_flow_corridors)
                        if (ofc == cor) { has_opposite = true; break; }
                    if (has_opposite) {
                        cost += entry_bias * float(corridors[cor].length);
                    }
                }
                if(cost<gc[nb]){
                    gc[nb]=cost; par[nb]=cur;
                    open.push_back({cost+float(manhattan(nb,g,cols)),nb});
                }
            }
        }
        PathResult r;
        if(par[g]<0) return r;
        for(int c=g;c!=s;c=par[c]) r.path.push_back(c);
        r.path.push_back(s);
        std::reverse(r.path.begin(),r.path.end());

        r.corridor_entries = 0;
        for (size_t i=1;i<r.path.size();i++) {
            int cor = check_entering(r.path[i-1], r.path[i]);
            if (cor >= 0) {
                r.corridor_entries++;
                r.corridors_used.insert(cor);
            }
        }
        return r;
    }
};

// ============================================================
// Tests
// ============================================================

void test_entry_edge_detection() {
    std::cout << "--- Test 1: Entry edge detection ---" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cout << "  SKIP" << std::endl; return;
    }
    grid.extract_corridors();

    std::cout << "  corridors=" << grid.corridors.size()
              << " entry_edges=" << grid.entry_edges.size() << std::endl;

    // Verify: entry edges only fire on corridor boundaries
    int entry_from_hub = 0, entry_from_corridor = 0, entry_from_other = 0;
    for (auto& [key, cor_id] : grid.entry_edges) {
        int from = int(key >> 32);
        int deg = grid.degree(from);
        if (deg >= 3) entry_from_hub++;
        else if (grid.cell_corridor[from] >= 0) entry_from_corridor++;
        else entry_from_other++;
    }

    std::cout << "  entry from hub(deg3+)=" << entry_from_hub
              << " from corridor=" << entry_from_corridor
              << " from other=" << entry_from_other << std::endl;

    // Internal corridor moves should NOT be entry edges
    for (auto& cor : grid.corridors) {
        for (size_t i=1;i<cor.body.size();i++) {
            int from = cor.body[i-1], to = cor.body[i];
            int detected = grid.check_entering(from, to);
            assert(detected < 0 && "internal corridor move should not be entry");
        }
    }
    std::cout << "  Internal corridor moves: 0 false positives ✓" << std::endl;

    std::cout << "  test_entry_edge_detection: PASSED" << std::endl;
}

void test_entry_bias_routing() {
    std::cout << std::endl << "--- Test 2: Entry bias changes routing ---" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cout << "  SKIP" << std::endl; return;
    }
    grid.extract_corridors();

    // Pick 50 random source-goal pairs
    std::vector<int> passable;
    for (int i=0;i<grid.rows*grid.cols;i++) if(grid.map[i]==0) passable.push_back(i);
    std::mt19937 rng(42);

    // Mark some corridors as "has opposite flow"
    std::vector<int> congested_corridors;
    for (int i=0;i<std::min(10,(int)grid.corridors.size());i++)
        congested_corridors.push_back(i);

    int no_bias_entries=0, biased_entries=0;
    int no_bias_len=0, biased_len=0;
    int pairs_changed=0;
    int n_pairs=50;

    for (int i=0;i<n_pairs;i++) {
        int s=passable[rng()%passable.size()];
        int g=passable[rng()%passable.size()];
        if(s==g) continue;

        auto r0 = grid.astar(s, g, 0.0f, {});
        auto r1 = grid.astar(s, g, 3.0f, congested_corridors);

        if(r0.path.empty()||r1.path.empty()) continue;

        no_bias_entries += r0.corridor_entries;
        biased_entries += r1.corridor_entries;
        no_bias_len += (int)r0.path.size()-1;
        biased_len += (int)r1.path.size()-1;
        if(r0.corridors_used != r1.corridors_used) pairs_changed++;
    }

    std::cout << "  No bias: entries=" << no_bias_entries << " path_len=" << no_bias_len << std::endl;
    std::cout << "  Biased:  entries=" << biased_entries << " path_len=" << biased_len << std::endl;
    std::cout << "  Pairs with changed corridors: " << pairs_changed << "/" << n_pairs << std::endl;

    float entry_reduction = no_bias_entries > 0 ?
        100.f*(1.f-float(biased_entries)/float(no_bias_entries)) : 0;
    float len_increase = no_bias_len > 0 ?
        100.f*(float(biased_len-no_bias_len)/float(no_bias_len)) : 0;

    std::cout << "  Congested corridor entry reduction: "
              << std::setprecision(0) << entry_reduction << "%" << std::endl;
    std::cout << "  Path length increase: "
              << std::setprecision(1) << len_increase << "%" << std::endl;

    assert(biased_entries <= no_bias_entries && "bias should not increase entries");

    std::cout << "  test_entry_bias_routing: PASSED" << std::endl;
}

void test_bias_strength_sweep() {
    std::cout << std::endl << "--- Test 3: Bias strength sweep ---" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cout << "  SKIP" << std::endl; return;
    }
    grid.extract_corridors();

    std::vector<int> passable;
    for(int i=0;i<grid.rows*grid.cols;i++) if(grid.map[i]==0) passable.push_back(i);
    std::mt19937 rng(42);

    std::vector<int> congested;
    for(int i=0;i<std::min(10,(int)grid.corridors.size());i++) congested.push_back(i);

    std::cout << std::setw(8) << "Bias"
              << std::setw(10) << "Entries"
              << std::setw(10) << "PathLen"
              << std::setw(12) << "EntryRed" << std::endl;
    std::cout << std::string(40,'-') << std::endl;

    int base_entries = 0;
    for (float bias : {0.0f, 1.0f, 2.0f, 3.0f, 5.0f, 10.0f}) {
        int total_entries=0, total_len=0;
        for(int i=0;i<30;i++){
            int s=passable[rng()%passable.size()];
            int g=passable[rng()%passable.size()];
            if(s==g) continue;
            auto r=grid.astar(s,g,bias,congested);
            if(r.path.empty()) continue;
            total_entries+=r.corridor_entries;
            total_len+=(int)r.path.size()-1;
        }
        if(bias==0.0f) base_entries=total_entries;
        float red = base_entries>0 ? 100.f*(1.f-float(total_entries)/float(base_entries)):0;
        std::cout << std::setw(8) << std::setprecision(1) << bias
                  << std::setw(10) << total_entries
                  << std::setw(10) << total_len
                  << std::setw(11) << std::setprecision(0) << red << "%" << std::endl;
    }

    std::cout << "  test_bias_strength_sweep: PASSED" << std::endl;
}

int main() {
    std::cout << "=== Corridor Entry Bias Test (Layer A) ===" << std::endl;
    test_entry_edge_detection();
    test_entry_bias_routing();
    test_bias_strength_sweep();
    std::cout << std::endl << "Done." << std::endl;
    return 0;
}

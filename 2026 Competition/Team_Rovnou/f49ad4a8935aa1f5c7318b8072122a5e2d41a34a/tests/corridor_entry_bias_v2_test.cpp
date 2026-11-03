// Corridor Entry Bias v2 test.
// Fixes from review:
//   1. Baseline run to find HIGH-TRAFFIC corridors (not arbitrary IDs)
//   2. Same OD pairs for all bias levels (fixed comparison)
//   3. Separate metrics: target corridor entries, total path cost, detour ratio
//   4. Multiple seeds with mean/variance
//
// Build: g++ -std=c++17 -O2 -o corridor_entry_bias_v2_test \
//        tests/corridor_entry_bias_v2_test.cpp
// Run:   ./corridor_entry_bias_v2_test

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

struct CorridorInfo { int id, hub_a, hub_b; std::vector<int> body; int length; };

struct Grid {
    int rows=0, cols=0;
    std::vector<int> map;
    std::vector<int> cell_corridor;
    std::vector<CorridorInfo> corridors;
    std::unordered_map<uint64_t, int> entry_edges;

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
        for(auto&cor:corridors){
            for(int body:cor.body){
                for(int nb:neighbors(body)){
                    if(cell_corridor[nb]!=cor.id){
                        uint64_t key=(uint64_t(unsigned(nb))<<32)|unsigned(body);
                        entry_edges[key]=cor.id;
                    }
                }
            }
        }
    }

    int check_entering(int from, int to) const {
        uint64_t key=(uint64_t(unsigned(from))<<32)|unsigned(to);
        auto it=entry_edges.find(key);
        return (it!=entry_edges.end())?it->second:-1;
    }

    // BFS shortest path
    std::vector<int> bfs_path(int s, int g) const {
        if(s==g) return {s};
        std::vector<int> par(rows*cols,-1);
        std::queue<int> q; q.push(s); par[s]=s;
        while(!q.empty()){
            int cur=q.front();q.pop();
            if(cur==g) break;
            for(int nb:neighbors(cur))
                if(par[nb]<0){par[nb]=cur;q.push(nb);}
        }
        if(par[g]<0) return {};
        std::vector<int> path;
        for(int c=g;c!=s;c=par[c]) path.push_back(c);
        path.push_back(s);
        std::reverse(path.begin(),path.end());
        return path;
    }

    // A* with entry bias on specific target corridors
    std::vector<int> astar_biased(int s, int g, float bias,
                                   const std::unordered_set<int>& target_cors) const {
        if(s==g) return {s};
        std::vector<float> gc(rows*cols, 1e9f);
        std::vector<int> par(rows*cols,-1);
        // Priority queue: (f, loc)
        std::vector<std::pair<float,int>> open;
        gc[s]=0; par[s]=s;
        open.push_back({float(manhattan(s,g,cols)),s});
        while(!open.empty()){
            // Find min f
            int best_idx=0;
            for(int i=1;i<(int)open.size();i++)
                if(open[i].first<open[best_idx].first) best_idx=i;
            auto[f,cur]=open[best_idx];
            open[best_idx]=open.back(); open.pop_back();
            if(cur==g) break;
            if(gc[cur]+float(manhattan(cur,g,cols))>f+0.01f) continue; // stale
            for(int nb:neighbors(cur)){
                float cost=gc[cur]+1.0f;
                int cor=check_entering(cur,nb);
                if(cor>=0 && bias>0.0f && target_cors.count(cor)){
                    cost += bias * float(corridors[cor].length);
                }
                if(cost<gc[nb]){
                    gc[nb]=cost; par[nb]=cur;
                    open.push_back({cost+float(manhattan(nb,g,cols)),nb});
                }
            }
        }
        if(par[g]<0) return {};
        std::vector<int> path;
        for(int c=g;c!=s;c=par[c]) path.push_back(c);
        path.push_back(s);
        std::reverse(path.begin(),path.end());
        return path;
    }
};

// Count entries into target corridors on a path
static int count_target_entries(const Grid& grid, const std::vector<int>& path,
                                 const std::unordered_set<int>& targets) {
    int count=0;
    for(size_t i=1;i<path.size();i++){
        int cor=grid.check_entering(path[i-1],path[i]);
        if(cor>=0 && targets.count(cor)) count++;
    }
    return count;
}

// ============================================================
// Main test
// ============================================================

int main() {
    std::cout << "=== Corridor Entry Bias v2 Test ===" << std::endl;

    Grid grid;
    if (!grid.load("example_problems/warehouse.domain/maps/warehouse_small.map")) {
        std::cerr << "Failed to load map" << std::endl; return 1;
    }
    grid.extract_corridors();

    std::vector<int> passable;
    for(int i=0;i<grid.rows*grid.cols;i++) if(grid.map[i]==0) passable.push_back(i);

    // ============================================================
    // Phase 1: Find high-traffic corridors from baseline
    // ============================================================
    std::cout << std::endl << "--- Phase 1: Identify high-traffic corridors ---" << std::endl;

    int n_pairs = 200;
    std::vector<std::pair<int,int>> od_pairs;
    std::mt19937 rng(42);
    for(int i=0;i<n_pairs;i++){
        int s=passable[rng()%passable.size()];
        int g=passable[rng()%passable.size()];
        if(s!=g) od_pairs.push_back({s,g});
    }

    // Baseline: BFS paths, count corridor entry frequency
    std::unordered_map<int,int> corridor_entry_freq;
    for(auto&[s,g]:od_pairs){
        auto path=grid.bfs_path(s,g);
        for(size_t i=1;i<path.size();i++){
            int cor=grid.check_entering(path[i-1],path[i]);
            if(cor>=0) corridor_entry_freq[cor]++;
        }
    }

    // Sort by frequency
    std::vector<std::pair<int,int>> sorted_freq(corridor_entry_freq.begin(),
                                                 corridor_entry_freq.end());
    std::sort(sorted_freq.begin(),sorted_freq.end(),
              [](auto&a,auto&b){return a.second>b.second;});

    std::cout << "  Top 15 corridors by BFS entry frequency:" << std::endl;
    for(int i=0;i<std::min(15,(int)sorted_freq.size());i++){
        auto&cor=grid.corridors[sorted_freq[i].first];
        std::cout << "    c" << sorted_freq[i].first
                  << " freq=" << sorted_freq[i].second
                  << " len=" << cor.length
                  << " hubs=(" << cor.hub_a/grid.cols << "," << cor.hub_a%grid.cols
                  << ")-(" << (cor.hub_b>=0?cor.hub_b/grid.cols:-1) << ","
                  << (cor.hub_b>=0?cor.hub_b%grid.cols:-1) << ")" << std::endl;
    }

    // Select top K corridors as targets
    int K = 10;
    std::unordered_set<int> target_corridors;
    for(int i=0;i<std::min(K,(int)sorted_freq.size());i++)
        target_corridors.insert(sorted_freq[i].first);

    int total_baseline_target_entries = 0;
    for(auto&[s,g]:od_pairs){
        auto path=grid.bfs_path(s,g);
        total_baseline_target_entries += count_target_entries(grid,path,target_corridors);
    }
    std::cout << "  Target corridors: " << target_corridors.size()
              << " Baseline target entries: " << total_baseline_target_entries << std::endl;

    // ============================================================
    // Phase 2: Fixed OD comparison across bias levels
    // ============================================================
    std::cout << std::endl << "--- Phase 2: Fixed OD comparison ---" << std::endl;

    float biases[] = {0.0f, 1.0f, 2.0f, 3.0f, 5.0f, 8.0f, 10.0f, 15.0f};

    std::cout << std::setw(8) << "Bias"
              << std::setw(12) << "TgtEntries"
              << std::setw(12) << "TotalCost"
              << std::setw(12) << "DetourRatio"
              << std::setw(12) << "TgtReduc" << std::endl;
    std::cout << std::string(56,'-') << std::endl;

    int baseline_cost = 0;
    int baseline_entries = 0;

    for(float bias : biases){
        int total_target_entries = 0;
        int total_cost = 0;
        int total_bfs_cost = 0;

        for(auto&[s,g]:od_pairs){
            auto path = grid.astar_biased(s, g, bias, target_corridors);
            auto bfs = grid.bfs_path(s, g);
            if(path.empty()||bfs.empty()) continue;

            total_target_entries += count_target_entries(grid,path,target_corridors);
            total_cost += (int)path.size()-1;
            total_bfs_cost += (int)bfs.size()-1;
        }

        if(bias==0.0f){
            baseline_cost=total_cost;
            baseline_entries=total_target_entries;
        }

        float detour = total_bfs_cost>0 ?
            float(total_cost-total_bfs_cost)/float(total_bfs_cost)*100.f : 0;
        float entry_red = baseline_entries>0 ?
            100.f*(1.f-float(total_target_entries)/float(baseline_entries)) : 0;

        std::cout << std::setw(8) << std::setprecision(0) << bias
                  << std::setw(12) << total_target_entries
                  << std::setw(12) << total_cost
                  << std::setw(11) << std::setprecision(1) << detour << "%"
                  << std::setw(11) << std::setprecision(0) << entry_red << "%" << std::endl;
    }

    // ============================================================
    // Phase 3: Multi-seed validation
    // ============================================================
    std::cout << std::endl << "--- Phase 3: Multi-seed validation (bias=3) ---" << std::endl;

    float test_bias = 3.0f;
    int seeds[] = {42, 123, 456, 789, 1000, 2025, 3000};
    int n_seeds = 7;

    std::vector<float> entry_reductions;
    std::vector<float> detour_ratios;

    for(int seed : seeds){
        std::mt19937 gen(seed);
        std::vector<std::pair<int,int>> pairs;
        for(int i=0;i<200;i++){
            int s=passable[gen()%passable.size()];
            int g=passable[gen()%passable.size()];
            if(s!=g) pairs.push_back({s,g});
        }

        // Find top corridors for this seed's OD set
        std::unordered_map<int,int> freq;
        for(auto&[s,g]:pairs){
            auto path=grid.bfs_path(s,g);
            for(size_t i=1;i<path.size();i++){
                int cor=grid.check_entering(path[i-1],path[i]);
                if(cor>=0) freq[cor]++;
            }
        }
        std::vector<std::pair<int,int>> sf(freq.begin(),freq.end());
        std::sort(sf.begin(),sf.end(),[](auto&a,auto&b){return a.second>b.second;});
        std::unordered_set<int> tgt;
        for(int i=0;i<std::min(K,(int)sf.size());i++) tgt.insert(sf[i].first);

        // Compare bias=0 vs bias=test_bias on same pairs
        int entries_0=0, entries_b=0, cost_0=0, cost_b=0, bfs_cost=0;
        for(auto&[s,g]:pairs){
            auto p0=grid.astar_biased(s,g,0.0f,tgt);
            auto pb=grid.astar_biased(s,g,test_bias,tgt);
            auto bfs=grid.bfs_path(s,g);
            if(p0.empty()||pb.empty()||bfs.empty()) continue;
            entries_0+=count_target_entries(grid,p0,tgt);
            entries_b+=count_target_entries(grid,pb,tgt);
            cost_0+=(int)p0.size()-1;
            cost_b+=(int)pb.size()-1;
            bfs_cost+=(int)bfs.size()-1;
        }

        float er = entries_0>0 ? 100.f*(1.f-float(entries_b)/float(entries_0)) : 0;
        float dr = bfs_cost>0 ? 100.f*(float(cost_b-bfs_cost)/float(bfs_cost)) : 0;
        entry_reductions.push_back(er);
        detour_ratios.push_back(dr);

        std::cout << "  seed=" << seed
                  << " entries: " << entries_0 << "→" << entries_b
                  << " (" << std::showpos << std::setprecision(0) << er << std::noshowpos << "%)"
                  << " detour: " << std::setprecision(1) << dr << "%"
                  << std::endl;
    }

    // Mean and stddev
    float mean_er=0, mean_dr=0;
    for(auto v:entry_reductions) mean_er+=v;
    for(auto v:detour_ratios) mean_dr+=v;
    mean_er/=n_seeds; mean_dr/=n_seeds;

    float std_er=0, std_dr=0;
    for(auto v:entry_reductions) std_er+=(v-mean_er)*(v-mean_er);
    for(auto v:detour_ratios) std_dr+=(v-mean_dr)*(v-mean_dr);
    std_er=std::sqrt(std_er/n_seeds);
    std_dr=std::sqrt(std_dr/n_seeds);

    std::cout << std::endl;
    std::cout << "  Entry reduction: mean=" << std::setprecision(1) << mean_er
              << "% std=" << std_er << "%" << std::endl;
    std::cout << "  Detour ratio: mean=" << std::setprecision(1) << mean_dr
              << "% std=" << std_dr << "%" << std::endl;

    // ============================================================
    // Decision criteria
    // ============================================================
    std::cout << std::endl << "=== DECISION ===" << std::endl;
    bool entries_stable = (mean_er > 5.0f && std_er < mean_er);
    bool cost_acceptable = (mean_dr < 10.0f);

    std::cout << "  Target entries reduced stably? "
              << (entries_stable ? "YES" : "NO")
              << " (mean=" << std::setprecision(1) << mean_er
              << "% std=" << std_er << "%)" << std::endl;
    std::cout << "  Cost increase acceptable (<10%)? "
              << (cost_acceptable ? "YES" : "NO")
              << " (mean=" << mean_dr << "%)" << std::endl;

    if (entries_stable && cost_acceptable) {
        std::cout << "  → PROCEED with Layer A implementation (bias="
                  << test_bias << ")" << std::endl;
    } else {
        std::cout << "  → HOLD Layer A. Focus on Layer B (Selective Retreat)." << std::endl;
    }

    return 0;
}

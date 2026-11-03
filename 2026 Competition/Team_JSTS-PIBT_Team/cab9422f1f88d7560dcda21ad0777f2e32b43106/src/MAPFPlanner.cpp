#include <Entry.h>
#include "planner.h"
#include "const.h"
#include "heuristics.h"
#include "TrajLNS.h"
#include <queue>
#include <chrono>
#include <iostream>
#include <vector>
#include <algorithm>
#include <numeric>
#include <unordered_map>

namespace DefaultPlanner {
    extern std::unordered_map<int, HeuristicTable> global_heuristictable;
    extern Neighbors global_neighbors;
    extern std::vector<double> p;
}

static int g_rows,g_cols,g_map_size;
static const std::vector<int>*g_map=nullptr;

static void precompute_bfs(int goal,SharedEnvironment*env){
    if(goal<0||goal>=(int)env->map.size()||env->map[goal]!=0)return;
    auto it=DefaultPlanner::global_heuristictable.find(goal);
    if(it!=DefaultPlanner::global_heuristictable.end()&&!it->second.htable.empty())return;
    if((int)DefaultPlanner::global_neighbors.size()<(int)env->map.size())return;
    DefaultPlanner::HeuristicTable ht;
    std::queue<int>q;
    ht.htable[goal]=0;q.push(goal);
    while(!q.empty()){
        int cur=q.front();q.pop();
        int d=ht.htable[cur];
        for(int nb:DefaultPlanner::global_neighbors[cur])
            if(ht.htable.find(nb)==ht.htable.end()){
                ht.htable[nb]=d+1;q.push(nb);
            }
    }
    DefaultPlanner::global_heuristictable[goal]=std::move(ht);
}

static int bfs_dist(int from,int to){
    if(from==to)return 0;
    auto it=DefaultPlanner::global_heuristictable.find(to);
    if(it==DefaultPlanner::global_heuristictable.end())return 999999;
    auto it2=it->second.htable.find(from);
    if(it2==it->second.htable.end())return 999999;
    return it2->second;
}

static std::vector<int> g_delay_count;
static std::vector<int> g_prev_dist;
static long long total_us=0, bfs_us=0;
static int calls=0;

void MAPFPlanner::initialize(int preprocess_time_limit){
    int limit=preprocess_time_limit
        -std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now()-env->plan_start_time).count()
        -DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::initialize(limit,env);
    g_rows=env->rows;g_cols=env->cols;
    g_map_size=g_rows*g_cols;
    g_map=&env->map;
    g_delay_count.assign(env->num_of_agents,0);
    g_prev_dist.assign(env->num_of_agents,0);
    std::cerr<<"[INIT] PIBT-D initialized, agents="<<env->num_of_agents<<std::endl;
}

void MAPFPlanner::plan(int time_limit,Plan&plan){
    auto t0=std::chrono::steady_clock::now();
    int n=env->num_of_agents;

    if((int)g_delay_count.size()!=n){
        g_delay_count.assign(n,0);
        g_prev_dist.assign(n,0);
    }

    // BFS precompute
    auto bfs_start=std::chrono::steady_clock::now();
    int bfs_computed=0;
    for(int i=0;i<n;i++){
        if(!env->goal_locations[i].empty()){
            int goal=env->goal_locations[i].front().first;
            auto it=DefaultPlanner::global_heuristictable.find(goal);
            bool was_empty=(it==DefaultPlanner::global_heuristictable.end()||it->second.htable.empty());
            precompute_bfs(goal,env);
            if(was_empty)bfs_computed++;
        }
    }
    bfs_us+=std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now()-bfs_start).count();

    // Update delays
    int delays_increased=0,delays_decreased=0;
    for(int i=0;i<n;i++){
        if(!env->goal_locations[i].empty()){
            int goal=env->goal_locations[i].front().first;
            int curr_dist=bfs_dist(env->curr_states[i].location,goal);
            if(curr_dist>=g_prev_dist[i]&&g_prev_dist[i]>0){
                g_delay_count[i]++;
                delays_increased++;
            } else if(g_delay_count[i]>0){
                g_delay_count[i]--;
                delays_decreased++;
            }
            if(env->curr_states[i].location==goal) g_delay_count[i]=0;
            g_prev_dist[i]=curr_dist;
        }
    }

    // Inject priorities
    int priorities_set=0;
    if((int)DefaultPlanner::p.size()==n){
        int max_delay=*std::max_element(g_delay_count.begin(),g_delay_count.end());
        for(int i=0;i<n;i++){
            int goal_dist=0;
            if(!env->goal_locations[i].empty())
                goal_dist=bfs_dist(env->curr_states[i].location,
                                   env->goal_locations[i].front().first);
            DefaultPlanner::p[i]=(double)(max_delay-g_delay_count[i])*10000.0+goal_dist;
            priorities_set++;
        }
    }

    // Call DefaultPlanner
    int min_plan_steps=(int)(env->min_planner_communication_time/
                        (env->action_time*env->max_counter))+1;
    int pibt_only_budget=DefaultPlanner::MIN_PIBT_TIME+
                         DefaultPlanner::PIBT_RUNTIME_PER_100_AGENTS*(n/100)*min_plan_steps+
                         DefaultPlanner::TRAFFIC_FLOW_ASSIGNMENT_END_TIME_TOLERANCE+
                         DefaultPlanner::PLANNER_TIMELIMIT_TOLERANCE+10;

    auto planner_start=std::chrono::steady_clock::now();
    DefaultPlanner::plan(pibt_only_budget,plan.actions,env,min_plan_steps);
    auto planner_elapsed=std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now()-planner_start).count();

    long long us=std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now()-t0).count();
    total_us+=us;calls++;

    if(calls==1||calls==2){
        std::cerr<<"[VERIFY-"<<calls<<"] Diagnostics:\n"
                 <<"  BFS computed: "<<bfs_computed
                 <<" | Delays +:"<<delays_increased<<" -:"<<delays_decreased
                 <<" | Priorities: "<<priorities_set
                 <<" | Budget: "<<pibt_only_budget<<"ms"
                 <<" | DefaultPlanner: "<<planner_elapsed<<"us"
                 <<" | Total: "<<us<<"us\n";
        
        // Show some delay counts
        std::cerr<<"  Sample delays: [";
        for(int i=0;i<std::min(10,n);i++)
            std::cerr<<g_delay_count[i]<<(i<9?",":"");
        std::cerr<<"...]\n";
    }

    if(calls%100==0){
        double avg=(double)total_us/calls;
        std::cerr<<"[BENCH] calls="<<calls
                 <<" avg="<<(int)avg<<"us"
                 <<" per_agent="<<avg/n<<"us"
                 <<" bfs="<<(int)((double)bfs_us/calls)<<"us"<<std::endl;
    }
}

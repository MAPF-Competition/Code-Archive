


#include "search.h"
#include <algorithm>
#include "RuntimeConfig.h"
#include "HeuristicMatrix.h"
#include "IronOpenGridConstraints.h"
#include "iron_highway.h"
#include "../../schedule/GameBalanceOpt/PibtLock.h"

namespace IronFlowDecayPlan{
std::chrono::nanoseconds t;

// 将存储的 flow 值除以 scale 并四舍五入，还原到正常量级
static inline int unscale_flow(int raw) {
    int s = optsvr::cfg().flow_decay_scale;
    if (s <= 1) return raw;
    return (raw + s / 2) / s;
}

// 统一 h 值计算（A* guide path 专用）
// 注意：A* 的状态空间是 location-only。turn_aware 矩阵的 min(4方向) >= location_only_dist
// （途中转弯使得即使最优朝向也比纯位置距离大），会过估计导致 re-expansion。
// 因此 A* 只用 location-only 矩阵查询，turn_aware 模式下回退到 lazy BFS / Manhattan。
static inline int compute_h(SharedEnvironment* env, int loc, int goal,
                            HeuristicTable& ht, Neighbors* ns) {
    auto& hm = optsvr::heuristic_matrix();
    if (hm.is_ready() && !hm.is_turn_aware()) {
        // location-only 矩阵可直接用
        uint16_t d = hm.get(loc, goal);
        if (d != optsvr::DIST_UNREACHABLE) return static_cast<int>(d);
    }
    // turn_aware 模式或矩阵未就绪：回退到原始逻辑
    if (is_large_map(env)) {
        return manhattanDistance(loc, goal, env);
    }
    if (ht.empty()) {
        return manhattanDistance(loc, goal, env);
    }
    return get_heuristic(ht, env, loc, ns);
}

//a astar minimized the opposide traffic flow with existing traffic flow

s_node astar(SharedEnvironment* env, std::vector<Int4>& flow,
    HeuristicTable& ht, Traj& traj,
    MemoryPool& mem, int start, int goal, Neighbors* ns, const TimePoint* deadline,
    const std::vector<std::vector<int>>* extra_weights,
    std::vector<Int4>* flow_opp, int max_path_steps)
{
    mem.reset();

    int expanded=0;
    int generated=0;
    int h = compute_h(env, start, goal, ht, ns);

    
    s_node* root = mem.generate_node(start,0, h,0,0,0);

    if (start == goal){
        traj.clear();
        traj.push_back(start);
        return *root;
    }

    pqueue_min_of open;
    re_of re;

    open.push(root);

    int  diff, d, cost, op_flow, total_cross, all_vertex_flow,vertex_flow, depth,p_diff, p_d;
    int next_d1, next_d2, next_d1_loc, next_d2_loc;
    int temp_op, temp_vertex;
    double tie_breaker, decay_factor;

    s_node* goal_node = nullptr;
    s_node* best_partial = root;
    int neighbors[4];
    int next_neighbors[4];



    while (open.size() > 0){
        if (deadline != nullptr && std::chrono::steady_clock::now() >= *deadline){
            if (max_path_steps > 0 && best_partial != nullptr && best_partial->depth > 0) {
                goal_node = best_partial;
                break;
            }
            return s_node();
        }
        s_node* curr = open.pop();
        curr->close();

        if (curr->h < best_partial->h ||
            (curr->h == best_partial->h && curr->depth > best_partial->depth)) {
            best_partial = curr;
        }

        if (curr->id == goal){
            goal_node = curr;
            break;
        }
        if (max_path_steps > 0 && curr->depth >= max_path_steps) {
            goal_node = curr;
            break;
        }
        expanded++;
        getNeighborLocs(ns,neighbors,curr->id);
        
        for (int i=0; i<4; i++){
            int next = neighbors[i];
            if (next == -1){
                continue;
            }

            cost = curr->g+1;

            assert(next >= 0 && next < env->map.size());
            depth = curr->depth + 1;

            //moving direction
            //flow
            op_flow = 0;
            all_vertex_flow = 0;

            h = compute_h(env, next, goal, ht, ns);

            diff = next - curr->id;
            d = get_d(diff,env);

            // Genuine hard constraints are graph constraints: do not generate
            // the forbidden edge. A large cost is reserved for soft bias only.
            const uint8_t manual_forbid =
                IronHighway::get_forbid_mask(curr->id);
            const uint8_t grid_forbid =
                optsvr::iron_open_grid_forbid_mask(env, curr->id);
            if (optsvr::iron_forbid_mask_blocks_direction(manual_forbid, d) ||
                (optsvr::cfg().iron_open_grid_hard_enabled &&
                 optsvr::iron_forbid_mask_blocks_direction(grid_forbid, d))) {
                continue;
            }

            // Inject extra_weights direction penalty
            if (extra_weights != nullptr &&
                curr->id >= 0 && curr->id < static_cast<int>(extra_weights->size()) &&
                d >= 0 && d < static_cast<int>((*extra_weights)[curr->id].size())) {
                cost += (*extra_weights)[curr->id][d];
            }

            if (curr->parent != nullptr){
                p_diff = curr->id - curr->parent->id;
                p_d = get_d(p_diff,env);
                if (p_d!=d)
                    tie_breaker = 0.1;
                else
                    tie_breaker = 0;
                //tie breaking on prefering moving forward
            }


            int flow_same = unscale_flow(flow[curr->id].d[d]) + 1;
            // Use flow_opp grid for opposite traffic (slower decay = longer-range awareness)
            int flow_opposite = (flow_opp != nullptr)
                ? unscale_flow((*flow_opp)[next].d[(d+2)%4])
                : unscale_flow(flow[next].d[(d+2)%4]);
            temp_op = flow_same * flow_opposite;
            int same_w = optsvr::cfg().guide_flow_same_w;
            int opp_w  = optsvr::cfg().guide_flow_opposite_w;
            if (same_w > 0) {
                int reward = std::min(flow_same * same_w, temp_op);
                temp_op -= reward;
            }
            if (opp_w != 1) temp_op *= opp_w;

            //all vertex flow
            //the sum of all out going edge flow is the same as the total number of vertex visiting.
            temp_vertex = 1;
            for (int j=0; j<4; j++){
                temp_vertex += unscale_flow(flow[next].d[j]);
            }

            op_flow += temp_op;
        
            all_vertex_flow+= (temp_vertex-1) /2;

            p_diff = 0;
            if (curr->parent != nullptr){
                p_diff = curr->id - curr->parent->id;
            }

            op_flow += curr->op_flow; //op_flow is contra flow
            all_vertex_flow += curr->all_vertex_flow;

            s_node temp_node(next,cost,h,op_flow, depth);
            temp_node.tie_breaker = tie_breaker;
            temp_node.set_all_flow(op_flow,  all_vertex_flow);

            if (!mem.has_node(next)){
                s_node* next_node = mem.generate_node(next,cost,h,op_flow, depth,all_vertex_flow);
                next_node->parent = curr;
                next_node->tie_breaker = tie_breaker;
                open.push(next_node);
                generated++;
            }
            else{ 
                s_node* existing = mem.get_node(next);

                if (!existing->is_closed()){
                    if (re(temp_node,*existing)){
                        existing->g = cost;
                        existing->parent = curr;
                        existing->depth = depth;
                        existing->tie_breaker = tie_breaker;
                        existing->set_all_flow(op_flow,  all_vertex_flow);
                        open.decrease_key(existing);
                    }
                }
                else{

                    if (re(temp_node,*existing)){ 
                        std::cout << "error in astar: re-expansion" << std::endl;
                        assert(false);
                        exit(1);
                    }

                } 
            }
        }
            

          
    }


    if (goal_node == nullptr && max_path_steps > 0 &&
        best_partial != nullptr && best_partial->depth > 0) {
        goal_node = best_partial;
    }
    if (goal_node == nullptr){
        return s_node();
    }

    traj.resize(goal_node->depth+1);
    s_node* curr = goal_node;
    for (int i=goal_node->depth; i>=0; i--){
        traj[i] = curr->id;
        curr = curr->parent;
    }

    return *goal_node;
}

}

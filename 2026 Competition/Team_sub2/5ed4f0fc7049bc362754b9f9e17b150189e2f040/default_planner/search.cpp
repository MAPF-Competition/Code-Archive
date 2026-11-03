


#include "search.h"
#include "lanes.h"


namespace DefaultPlanner{

// Session 8: direction-aware A* heuristic.
// When per-cell preferred-direction data is loaded (warehouse maps), bias
// the guide-path search away from edges that travel against the corridor
// flow. Penalty is added into op_flow, which is summed into the priority
// key alongside f and all_vertex_flow (see search_node.h cmp_less_of).
//
// Direction code mapping:
//   get_d():        0=E(+1)  1=S(+cols)  2=W(-1)  3=N(-cols)
//   lanes::DIR_*:   1=E      2=S         3=W      4=N        (0=NONE)
// So lanes_dir = d + 1, and the move is wrong-way iff
//   preferred_dir(next) - 1 == (d + 2) % 4.
//
// Penalty tuning on warehouse fulfill-2500 / 2000 ticks (baseline ~2962):
//   pen=0   2869              (noise of baseline; sanity check)
//   pen=4   3091, 3137        mean 3114   (+5.1%)
//   pen=8   3179                          (+7.3%)
//   pen=16  3208                          (+8.3%)
//   pen=32  3239, 3232  mean 3236   (+9.2%)   ← chosen
//   pen=64  3221                          (+8.7%)
// Monotonic up to 32, slight rolloff at 64 — stronger steer crowds out
// the dynamic-traffic term and the search starts ignoring local
// contention. 32 is comfortably in the plateau.
static constexpr int DIR_WRONGWAY_PENALTY = 32;


std::chrono::nanoseconds t;
//a astar minimized the opposide traffic flow with existing traffic flow

s_node astar(SharedEnvironment* env, std::vector<Int4>& flow,
    HeuristicTable& ht, Traj& traj,
    MemoryPool& mem, int start, int goal, Neighbors* ns, const TimePoint* deadline)
{
    mem.reset();

    int expanded=0;
    int generated=0;
    int h;

    // Guide-path h MUST be consistent w.r.t. this search's edge costs.
    // The priority key is g + op_flow + all_vertex_flow + h, i.e. A* with
    // edge cost c = 1 + (nonneg flow penalties) >= 1. This search never
    // re-opens a closed node (see the closed branch below — it asserts
    // re-expansion can't happen), which is sound ONLY if h is consistent.
    // Manhattan changes by exactly 1 per step and c >= 1, so
    // h(n) <= 1 + h(n') <= c + h(n') — consistent.
    // Tried get_h here = max(Manhattan, ALT, regions::h): regions::h resets
    // at region boundaries so it can jump >1 between adjacent cells -->
    // inconsistent --> breaks the no-re-expansion invariant (can silently
    // drop a lower-congestion path to a closed node). 3-way 4-seed orz900d
    // sweep: base 904, manhattan 918, get_h 914 -- statistically tied
    // (sigma_sum ~= 15), so get_h buys nothing while costing ~80 scattered
    // uint16 landmark loads per node and theoretical soundness. Keep
    // Manhattan: provably consistent, cheapest, no measured downside.
    if (is_large_map(env)){
        h = manhattanDistance(start,goal,env);
    }
    else{
        if(ht.empty())
            h = manhattanDistance(start,goal,env);
        else
            h = get_heuristic(ht,env, start, ns);
    }
    

    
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
    int neighbors[4];
    int next_neighbors[4];



    while (open.size() > 0){
        if (deadline != nullptr && std::chrono::steady_clock::now() >= *deadline){
            return s_node();
        }
        s_node* curr = open.pop();
        curr->close();

        if (curr->id == goal){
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

            diff = next - curr->id;
            d = get_d(diff,env);
            tie_breaker = 0;   // was uninitialized for root expansions
            if (curr->parent != nullptr){
                p_diff = curr->id - curr->parent->id;
                p_d = get_d(p_diff,env);
                if (p_d!=d)
                    tie_breaker = 0.1;
                else
                    tie_breaker = 0;
                //tie breaking on prefering moving forward
            }


            temp_op = ( (flow[curr->id].d[d]+1) * flow[next].d[(d+2)%4]);///( ( (flow[curr->id].d[d]+1) + flow[next].d[(d+2)%4]));

            // Session 8: wrong-way penalty against the static corridor flow.
            // Static (data-driven) preference, separate from dynamic traffic.
            // Session 9: tried distance-decayed gate (h >= proximity) at
            // proximity={8, 20}; prox=8 was noise, prox=20 cost -1.7%.
            // Always-on wins — agents tolerate the few wrong-way cells
            // needed to leave a corridor for an off-corridor goal.
            if (lanes::dirs_available()){
                int pdir = lanes::preferred_dir(next);
                if (pdir != 0 && (pdir - 1) == ((d + 2) % 4)){
                    temp_op += DIR_WRONGWAY_PENALTY;
                }
            }

            //all vertex flow
            //the sum of all out going edge flow is the same as the total number of vertex visiting.
            temp_vertex = 1;
            for (int j=0; j<4; j++){
                temp_vertex += flow[next].d[j];                
            }

            op_flow += temp_op;
        
            all_vertex_flow+= (temp_vertex-1) /2;

            p_diff = 0;
            if (curr->parent != nullptr){
                p_diff = curr->id - curr->parent->id;
            }

            op_flow += curr->op_flow; //op_flow is contra flow
            all_vertex_flow += curr->all_vertex_flow;

            if (!mem.has_node(next)){
                // h computed only for newly generated nodes; re-touched
                // nodes reuse their stored h (same value — h depends only
                // on the location), saving repeated landmark/HT queries.
                if(is_large_map(env)){
                    h = manhattanDistance(next,goal,env);
                }
                else{
                    if(ht.empty())
                        h = manhattanDistance(next,goal,env);
                    else
                        h = get_heuristic(ht,env, next, ns);
                }
                s_node* next_node = mem.generate_node(next,cost,h,op_flow, depth,all_vertex_flow);
                next_node->parent = curr;
                next_node->tie_breaker = tie_breaker;
                open.push(next_node);
                generated++;
            }
            else{
                s_node* existing = mem.get_node(next);
                s_node temp_node(next,cost,existing->h,op_flow, depth);
                temp_node.tie_breaker = tie_breaker;
                temp_node.set_all_flow(op_flow,  all_vertex_flow);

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
                    // Provably unreachable: the open-list priority
                    // (g+h+op_flow+all_vertex_flow) is monotone along edges
                    // (penalties are non-negative and edge-additive, h is
                    // consistent), so a closed node can never be reached
                    // with a smaller key. Keep the check in debug builds
                    // but never kill the contest process over it.
                    assert(!re(temp_node,*existing));
                }
            }
        }
            

          
    }


    if (goal_node == nullptr){
        // Unreachable goal (or exhausted search). Fail gracefully — the
        // caller (update_traj) already handles failure by keeping the old
        // trajectory. exit(1) here would kill the whole contest process.
        assert(false);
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

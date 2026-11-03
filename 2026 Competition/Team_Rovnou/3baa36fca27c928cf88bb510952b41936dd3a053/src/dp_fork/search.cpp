


#include "search.h"
#include <cstdint>
#include "delay_state.h"
#include "dist_oracle.h"
#include "guidance.h"
#include "lane_field.h"
#include "ltm_field.h"
#include "occupancy_field.h"
#include "orient_h.h"
#include "oriented_guide_search.h"
#include "oriented_route_frontier.h"
#include "static_guidance.h"
#include "turn_penalty.h"
#include "SolverStats.h"


namespace DPFork{
std::chrono::nanoseconds t;

// Deterministic per-cell tie jitter in [0, 0.05). The guide-path A*
// comparator cmp_less_of (default_planner/search_node.h) falls to
// `rand() % 2` when two open nodes tie on (op_flow+all_vertex_flow+f), f,
// g AND tie_breaker. The base tie_breaker is binary (0 straight / 0.1 turn),
// so 4-way ties are frequent -> rand() makes the path non-deterministic AND
// is a data race when parallel_guide.h runs astar on multiple threads
// (concurrent process-global rand() = UB). Adding a tiny, deterministic,
// per-destination-cell jitter strictly smaller than the 0.1 straight-vs-turn
// gap gives every distinct cell a distinct tie_breaker, so cmp_less_of never
// reaches rand(): the search is reproducible and thread-safe. Pure function
// of the cell id (splitmix64 hash) -- no rand(), no mutable state, no clock.
static inline double det_cell_jitter(int cell){
    uint64_t z = (uint64_t)(uint32_t)cell + 0x9e3779b97f4a7c15ULL;
    z = (z ^ (z>>30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z>>27)) * 0x94d049bb133111ebULL;
    z =  z ^ (z>>31);
    return 0.05 * ((double)(z & 0xffffffffULL) / 4294967296.0); // [0,0.05)
}

// LORR_PERAGENT_TIE per-AGENT tie-break: mixes the agent's start cell so
// different agents get DIFFERENT equal-cost orderings -> they spread across
// equal-cost doors (the spread that the GLOBAL occ-pref herded on, -3.74%).
// det_cell_jitter is per-cell (same for all agents = coherent but non-spreading);
// this is per-(start,cell), still deterministic (no rand), same [0,0.05) range.
//
// ⚠️ MEASURED NULL 2026-06-27 (room A/B 8 seeds, --local): -0.15% (4/8 wins) --
// a wash. The spread is REAL (different agents take different doors) but the
// coherence LOSS exactly offsets it: room's throughput is NOT door-spread-
// limited, it is coherence-limited, so the per-cell det_cell_jitter (+7.3%) is
// already optimal. Closes the tie-break lever space: coherence (det_jitter)
// +7.3% > spread (per-agent) ~0% > occ-pref (OCC_TIE) -3.7%. Documented
// dead-end, env-gated OFF (default path = per-cell det_cell_jitter, unchanged).
static inline double det_cell_jitter2(int start, int cell){
    uint64_t z = ((uint64_t)(uint32_t)start << 32) ^ (uint64_t)(uint32_t)cell;
    z = (z ^ (z>>30)) * 0xbf58476d1ce4e5b9ULL;
    z = (z ^ (z>>27)) * 0x94d049bb133111ebULL;
    z =  z ^ (z>>31);
    return 0.05 * ((double)(z & 0xffffffffULL) / 4294967296.0); // [0,0.05)
}

static bool peragent_tie_enabled() {
    static const bool enabled = [] {
        const char* value = std::getenv("LORR_PERAGENT_TIE");
        return value != nullptr &&
               (std::strcmp(value, "on") == 0 ||
                std::strcmp(value, "1") == 0);
    }();
    return enabled;
}

struct GuideSearchFeatures {
    bool lanes = false;
    bool ltm = false;
    bool occupancy = false;
    bool occupancy_tie = false;
    bool peragent_tie = false;
    double occupancy_tie_weight = 0.0;
    int occupancy_tie_scale = 1;
    int start = -1;
};

static GuideSearchFeatures resolve_guide_features(int start) {
    GuideSearchFeatures result;
    result.lanes = LaneField::enabled() && LaneField::instance().built();
    result.ltm = LtmField::enabled() && LtmField::instance().built();
    result.occupancy =
        OccupancyField::enabled() && OccupancyField::instance().built();
    result.occupancy_tie = OccupancyField::tie_enabled() &&
                           OccupancyField::instance().built();
    result.peragent_tie = peragent_tie_enabled();
    result.occupancy_tie_weight = result.occupancy_tie
        ? OccupancyField::tie_weight_cfg() : 0.0;
    result.occupancy_tie_scale = result.occupancy_tie
        ? OccupancyField::scale_cfg() : 1;
    result.start = start;
    return result;
}

static int guide_move_cost(int from, int to, int direction,
                           const GuideSearchFeatures& features) {
    int result = 1;
    if (features.lanes) {
        result = StaticGuide::saturating_add_int(
            result, LaneField::instance().weight(from, direction) - 1);
    }
    if (features.ltm) {
        result = StaticGuide::saturating_add_int(
            result, LtmField::instance().penalty(from, direction));
    }
    if (features.occupancy) {
        result = StaticGuide::saturating_add_int(
            result, OccupancyField::instance().penalty(to));
    }
    return result;
}

static int guide_op_flow_cost(
        const SharedEnvironment* env, const std::vector<Int4>& flow,
        const std::vector<Int4>* base_flow, int from, int to, int direction,
        FlowReadTracker* flow_reads, const FlowOverlay* overlay) {
    const int opposite = (direction + 2) % 4;
    if (flow_reads != nullptr) {
        flow_reads->record(from, direction);
        flow_reads->record(to, opposite);
    }
    int out_flow = StaticGuide::flow_at(flow, base_flow, from, direction);
    int in_flow = StaticGuide::flow_at(flow, base_flow, to, opposite);
    if (overlay != nullptr) {
        out_flow = StaticGuide::saturating_add_int(
            out_flow, overlay->at(from, direction));
        in_flow = StaticGuide::saturating_add_int(
            in_flow, overlay->at(to, opposite));
    }
    int result = StaticGuide::saturating_mul_int(
        StaticGuide::saturating_add_int(out_flow, 1), in_flow);
    result = StaticGuide::saturating_add_int(
        result, Guidance::edge_penalty(env, from, direction));
    return StaticGuide::saturating_add_int(
        result, DelayState::penalty_at(to));
}

static int guide_vertex_flow_cost(const std::vector<Int4>& flow,
                                  const std::vector<Int4>* base_flow,
                                  int to,
                                  FlowReadTracker* flow_reads,
                                  const FlowOverlay* overlay) {
    int visits = 1;
    for (int direction = 0; direction < 4; ++direction) {
        if (flow_reads != nullptr) flow_reads->record(to, direction);
        int f = StaticGuide::flow_at(flow, base_flow, to, direction);
        if (overlay != nullptr)
            f = StaticGuide::saturating_add_int(f, overlay->at(to, direction));
        visits = StaticGuide::saturating_add_int(visits, f);
    }
    return (visits - 1) / 2;
}

static double guide_tie_breaker(int to,
                                const GuideSearchFeatures& features) {
    if (features.occupancy_tie) {
        return OccupancyField::tie_value(
                   OccupancyField::instance().penalty(to),
                   features.occupancy_tie_scale,
                   features.occupancy_tie_weight) +
               0.1 * det_cell_jitter(to);
    }
    if (features.peragent_tie)
        return det_cell_jitter2(features.start, to);
    return det_cell_jitter(to);
}

static OrientedGuideSearch::ForwardCost guide_forward_cost(
        const SharedEnvironment* env, const std::vector<Int4>& flow,
        const std::vector<Int4>* base_flow, int from, int to, int direction,
        const GuideSearchFeatures& features,
        FlowReadTracker* flow_reads, const FlowOverlay* overlay) {
    return {guide_move_cost(from, to, direction, features),
            guide_op_flow_cost(env, flow, base_flow, from, to, direction,
                               flow_reads, overlay),
            guide_vertex_flow_cost(flow, base_flow, to, flow_reads, overlay),
            guide_tie_breaker(to, features)};
}

struct OrientedThreadState {
    const int* map_data = nullptr;
    int rows = 0;
    int cols = 0;
    OrientedGuideSearch::Grid grid;
    OrientedGuideSearch::Scratch scratch;
    OrientedRouteFrontier::Scratch frontier_scratch;

    const OrientedGuideSearch::Grid& grid_for(const SharedEnvironment* env) {
        if (map_data == env->map.data() && rows == env->rows &&
            cols == env->cols) return grid;
        rows = env->rows;
        cols = env->cols;
        map_data = env->map.data();
        std::vector<std::uint8_t> walkable(env->map.size(), 0);
        for (std::size_t i = 0; i < env->map.size(); ++i)
            walkable[i] = env->map[i] == 0;
        grid = {rows, cols, std::move(walkable)};
        return grid;
    }
};

struct OrientedAttempt {
    bool engaged = false;
    s_node node;
};

static int fit_search_int(long long value) {
    return static_cast<int>(std::max<long long>(
        std::numeric_limits<int>::min(),
        std::min<long long>(std::numeric_limits<int>::max(), value)));
}

static OrientedAttempt run_oriented_astar(
        SharedEnvironment* env, std::vector<Int4>& flow, Traj& traj,
        int start, int start_orientation, int goal,
        const TimePoint* deadline, const std::vector<Int4>* base_flow,
        const GuideSearchFeatures& features,
        FlowReadTracker* flow_reads, const FlowOverlay* overlay) {
    const std::vector<std::uint16_t>* distance_table =
        DistOracle::goal_table(env, goal);
    static thread_local OrientedThreadState state;
    const auto& grid = state.grid_for(env);
    const auto forward_cost = [&](int from, int to, int direction) {
        return guide_forward_cost(
            env, flow, base_flow, from, to, direction, features, flow_reads,
            overlay);
    };
    const auto deadline_reached = [&] {
        return deadline != nullptr &&
               std::chrono::steady_clock::now() >= *deadline;
    };
    const auto incumbent = OrientedGuideSearch::find_path(
        grid, start, start_orientation, goal, state.scratch,
        forward_cost,
        [&](int cell, int orientation) {
            (void)orientation;
            const int distance =
                DistOracle::table_lookup(distance_table, cell);
            return distance >= 0
                ? distance
                : manhattanDistance(cell, goal, env);
        },
        deadline_reached);
    const auto result = OrientedRouteFrontier::refine_path(
        grid, start, start_orientation, goal, incumbent,
        state.frontier_scratch, forward_cost, deadline_reached);
    OrientedAttempt attempt;
    attempt.engaged = true;
    if (!result.found) {
        if (!result.deadline_hit)
            SolverStats::inc(SolverStats::kAstarNoPath);
        return attempt;
    }
    traj = result.path;
    attempt.node = s_node(
        goal, fit_search_int(result.move_cost), 0,
        fit_search_int(result.op_flow), result.forward);
    attempt.node.set_all_flow(
        fit_search_int(result.op_flow), fit_search_int(result.vertex_flow));
    return attempt;
}

//a astar minimized the opposide traffic flow with existing traffic flow

s_node astar(SharedEnvironment* env, std::vector<Int4>& flow,
    HeuristicTable& ht, Traj& traj,
    MemoryPool& mem, int start, int goal, Neighbors* ns,
    const TimePoint* deadline,
    const std::vector<Int4>* base_flow,
    int agent_id,
    int start_orientation,
    FlowReadTracker* flow_reads,
    const guide_astar_quantum::Control* quantum_control,
    std::optional<guide_astar_quantum::AttemptReceipt>* attempt_receipt,
    const FlowOverlay* flow_overlay)
{
    mem.reset();

    const GuideSearchFeatures guide_features = resolve_guide_features(start);
    if (OrientH::guide_search_enabled() && start_orientation >= 0 &&
        start_orientation < 4) {
        const OrientedAttempt attempt = run_oriented_astar(
            env, flow, traj, start, start_orientation, goal, deadline,
            base_flow, guide_features, flow_reads, flow_overlay);
        if (attempt.engaged) return attempt.node;
    }

    int expanded=0;
    int generated=0;
    int h;

    //P0a: on large maps fetch the exact per-goal table once per search
    //(orz ~0.3ms / iron ~7ms build, then O(1) lookups). Manhattan here
    //expanded 31-85% of all walkable cells per search on orz and up to
    //591k nodes on iron.
    const std::vector<uint16_t>* oracle_tab = nullptr;
    const uint16_t* ap_row = nullptr;
    bool use_alt = false;
    if (is_large_map(env)){
        if (DistOracle::enabled()) {
            ap_row = DistOracle::ap_row(goal);  // shipped artifact: O(1)
            if (ap_row == nullptr) {
                oracle_tab = DistOracle::goal_table(env, goal);
                use_alt = (oracle_tab == nullptr) &&
                          DistOracle::alt_queries_enabled();
            }
        }
        int od = ap_row != nullptr ? DistOracle::row_lookup(ap_row, start)
                                   : DistOracle::table_lookup(oracle_tab, start);
        h = od >= 0 ? od
            : (use_alt ? DistOracle::alt_h_agent(env, agent_id, start, goal)
                       : manhattanDistance(start,goal,env));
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
        if (attempt_receipt != nullptr) {
            attempt_receipt->emplace(
                guide_astar_quantum::AttemptReceipt::completed(0, 0));
        }
        return *root;
    }

    pqueue_min_of open;
    re_of re;

    open.push(root);

    int diff, d, cost, op_flow, all_vertex_flow, depth, p_diff, p_d;
    double tie_breaker;

    s_node* goal_node = nullptr;
    int neighbors[4];

    // Forward move/flow/vertex/tie terms are resolved by the common helper
    // used by both the legacy cell search and the oriented state search.
    //LORR_TURN_W (default 0 = OFF): per-turn g-cost so the guide path itself
    //prefers straighter routes (turns are otherwise free in g, only a 0.1
    //tie_breaker). Hoisted once; 0 => the guard below is never taken (identity).
    const int turn_w = TurnPenalty::weight();



    while (open.size() > 0){
        if (deadline != nullptr && std::chrono::steady_clock::now() >= *deadline){
            if (attempt_receipt != nullptr) {
                attempt_receipt->emplace(
                    guide_astar_quantum::AttemptReceipt::aborted(
                        guide_astar_quantum::AbortReason::global_deadline,
                        static_cast<std::size_t>(expanded),
                        static_cast<std::size_t>(generated)));
            }
            return s_node();
        }
        if (quantum_control != nullptr &&
            quantum_control->reached(static_cast<std::size_t>(expanded))) {
            if (attempt_receipt != nullptr) {
                attempt_receipt->emplace(
                    guide_astar_quantum::AttemptReceipt::aborted(
                        guide_astar_quantum::AbortReason::expansion_quantum,
                        static_cast<std::size_t>(expanded),
                        static_cast<std::size_t>(generated)));
            }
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

            assert(next >= 0 && next < env->map.size());
            depth = curr->depth + 1;

            //moving direction
            //flow
            op_flow = 0;
            all_vertex_flow = 0;

            if(is_large_map(env)){
                int od = ap_row != nullptr
                    ? DistOracle::row_lookup(ap_row, next)
                    : DistOracle::table_lookup(oracle_tab, next);
                h = od >= 0 ? od
                    : (use_alt ? DistOracle::alt_h_agent(env, agent_id, next, goal)
                               : manhattanDistance(next,goal,env));
            }
            else{
                if(ht.empty())
                    h = manhattanDistance(next,goal,env);
                else
                    h = get_heuristic(ht,env, next, ns);
            }

            diff = next - curr->id;
            d = get_d(diff,env);
            const OrientedGuideSearch::ForwardCost edge = guide_forward_cost(
                env, flow, base_flow, curr->id, next, d, guide_features,
                flow_reads, flow_overlay);
            cost = StaticGuide::saturating_add_int(curr->g, edge.move);
            if (curr->parent != nullptr){
                p_diff = curr->id - curr->parent->id;
                p_d = get_d(p_diff,env);
                if (p_d!=d){
                    tie_breaker = 0.1;
                    //LORR_TURN_W: real g-cost for a guide-path turn (vs the
                    //zero-cost 0.1 tie_breaker), so f bends the path straight.
                    //h ignores orientation => stays an underestimate (admissible).
                    if (turn_w > 0) cost += turn_w;
                }
                else
                    tie_breaker = 0;
                //tie breaking on prefering moving forward
            }
            else{
                tie_breaker = 0;
            }
            tie_breaker += edge.tie_breaker;
            op_flow = StaticGuide::saturating_add_int(
                curr->op_flow, edge.op_flow);
            all_vertex_flow = StaticGuide::saturating_add_int(
                curr->all_vertex_flow, edge.vertex_flow);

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


    if (goal_node == nullptr){
        //Baseline exit(1) here killed entire runs: under heavy planner
        //timeouts the executor's never-resynced predicted_states can
        //phantom-walk into a wall, and an A* started from a wall cell
        //exhausts its open list without reaching the goal. Fail the single
        //replan gracefully instead (same contract as the deadline abort at
        //the top of the loop): the caller keeps the previous trajectory.
        SolverStats::inc(SolverStats::kAstarNoPath);
        if (attempt_receipt != nullptr) {
            attempt_receipt->emplace(
                guide_astar_quantum::AttemptReceipt::no_path(
                    static_cast<std::size_t>(expanded),
                    static_cast<std::size_t>(generated)));
        }
        return s_node();
    }

    traj.resize(goal_node->depth+1);
    s_node* curr = goal_node;
    for (int i=goal_node->depth; i>=0; i--){
        traj[i] = curr->id;
        curr = curr->parent;
    }

    if (attempt_receipt != nullptr) {
        attempt_receipt->emplace(
            guide_astar_quantum::AttemptReceipt::completed(
                static_cast<std::size_t>(expanded),
                static_cast<std::size_t>(generated)));
    }
    return *goal_node;
}
}

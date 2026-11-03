// FORK of default_planner/search.cpp (utils/fork_tfog.py) — namespace TFOG, ours to modify.



#include "tfog_search.h"
#include "lane_field.h"
#include <unordered_map>
#include <array>


namespace TFOG{
std::chrono::nanoseconds t;
//a astar minimized the opposide traffic flow with existing traffic flow

// LORR_TFOG_TURNW: real turning cost in the guide-path search. The sealed
// search prices a direction change only as a 0.1 tie-breaker (deep in the open
// comparator), so the guide path is effectively orientation-blind and the
// staircase routes it returns burn rotations in execution (maze/room ~17% of
// capacity). A rotation costs max_counter ticks in the action model = one
// forward move, so a 90 deg turn priced at ~1 (180 deg at 2) is the true cost.
// Added to g so it enters the primary open-list key (g+h+flow). 0 = baseline.
static int g_turn_w = []{ const char* v = getenv("LORR_TFOG_TURNW"); return v ? atoi(v) : 0; }();
void set_turnw(int w) { g_turn_w = w; }

// LORR_TFOG_ONEWAY (directional lanes, the DIRECTED-ORACLE interpretation):
// the lane field (LaneField, embedded lanes_<map>.h via LORR_GEO_LANES or a text
// field via LORR_LANE_FILE) marks wrong-way moves into narrow-corridor lane
// cells. Here we treat a wrong-way move as a HARD WALL in the guide search — the
// edge is simply not expanded — so the guide PATH itself is lane-compliant and
// agents are routed along the correct lane from the start. This is the routing-
// level "directed oracle" the gauntlet asked for, NOT the refuted soft step-
// penalty (E53: cost += penalty was monotonic harm). Safe because the field is
// emitted only when HARD directed strong connectivity holds (gen_lane_field.py
// refuses otherwise) — a legal directed path always exists, so astar never
// fails. g_oneway_wmax caps which widths are laned (default 4). 0 = off
// (byte-identical baseline). LaneField::ensure() is single-threaded in
// update_phys_density(); the gate below is read-only in the parallel astar.
static int g_oneway = []{ const char* v = getenv("LORR_TFOG_ONEWAY"); return v ? atoi(v) : 0; }();
static int g_oneway_wmax = []{ const char* v = getenv("LORR_TFOG_ONEWAY_WMAX"); return v ? atoi(v) : 4; }();
void set_oneway(int w) { g_oneway = w; }

// LORR_TFOG_OPW / LORR_TFOG_VFW: relative weight of the two traffic terms in the
// guide-path cost. op_flow = directional CONTRAFLOW f[d]*f_opp (head-on pressure);
// all_vertex_flow = total cell occupancy (cross/co-directional congestion). The
// user's lane intuition = soft on co-directional, HARD on opposing => raise OPW
// above VFW so the guide routes around head-on contention (e.g. width-1 room
// doorways where opposing flow gridlocks) while tolerating dense same-way lanes.
// Both default 1 = byte-identical to baseline.
static int g_opw = []{ const char* v = getenv("LORR_TFOG_OPW"); return v ? atoi(v) : 1; }();
static int g_vfw = []{ const char* v = getenv("LORR_TFOG_VFW"); return v ? atoi(v) : 1; }();
void set_opw(int w) { g_opw = w; }

// Physical-occupancy field (LORR_TFOG_DENSW): instantaneous agents-per-tile,
// rebuilt once per round by update_phys_density(). Penalises routing INTO a
// dense tile (an over-full room) so the guide steers around a forming jam.
static int g_densw  = []{ const char* v = getenv("LORR_TFOG_DENSW"); return v ? atoi(v) : 0; }();
void set_densw(int w) { g_densw = w; }
static int g_dens_t = []{ const char* v = getenv("LORR_TFOG_DENST"); return v ? atoi(v) : 16; }();
// LORR_TFOG_ROOMCAP: HARD per-tile occupancy cap (user's "close the doors" idea).
// In the guide search, a move that ENTERS a tile (room) already at/over the cap is
// treated as a WALL — UNLESS that tile contains the agent's goal (it must still be
// able to reach its own task). So a congested room's doorways close to pass-through
// transit; the room drains via its exits and can't over-fill. 0 = off.
static int g_roomcap = []{ const char* v = getenv("LORR_TFOG_ROOMCAP"); return v ? atoi(v) : 0; }();
static int g_dens_thr = []{ const char* v = getenv("LORR_TFOG_DENSTHR"); return v ? atoi(v) : 8; }(); // ignore tiles below this count
static std::vector<int> g_phys_dens;   // per-tile live agent count (or stuck count)
static int g_dens_cols = 0;
// LORR_TFOG_DENSSTUCK=1 (idea 8: "blocked agents as walls"): count only STUCK agents
// (location unchanged since last planning round) into the density field, not all
// agents. A flowing-but-full room then reads ~0 (fine); only a genuinely jammed/
// churning blob accumulates mass and gets repelled. This is the vortex signal.
static int g_dens_stuck = []{ const char* v = getenv("LORR_TFOG_DENSSTUCK"); return v ? atoi(v) : 0; }();
void set_dens_stuck(int v) { g_dens_stuck = v; }
static std::vector<int> g_prev_loc;    // per-agent location at previous round
static std::vector<int> g_stuck_rounds;

// LORR_TFOG_WAITW: telemetry-learned DELAY FIELD. The flow terms price *planned*
// traffic and DENSW prices *instantaneous* tile density — neither integrates
// history, so persistent queueing hotspots (cells where agents demonstrably lose
// time round after round) look no worse than a transient crossing. This field
// learns where delay actually happens: each planning round every agent whose
// location is UNCHANGED since the last round deposits WAIT_K into its cell, and
// the whole field decays by 1/WAITDEC per round (exponential window, half-life
// ~0.7*WAITDEC rounds). Uniform background (random forced delays) stays low
// everywhere; only sustained pile-ups accumulate. The guide then pays
// waitw * field/WAIT_K per cell — a self-clocking congestion price: zero early,
// hot exactly where and when jams live. Aimed at delay-dominated open maps (bos:
// forced_delay 28% + blocked 23%, no chokepoint for structural levers to grab).
// 0 = off (byte-identical baseline).
static int g_waitw   = []{ const char* v = getenv("LORR_TFOG_WAITW");   return v ? atoi(v) : 0; }();
static int g_waitdec = []{ const char* v = getenv("LORR_TFOG_WAITDEC"); return v ? atoi(v) : 32; }();
void set_waitw(int w)   { g_waitw = w; }
void set_waitdec(int d) { if (d > 1) g_waitdec = d; }
static const int WAIT_K = 256;               // fixed-point deposit per stuck round
static std::vector<int> g_wait_field;        // per-cell decayed stuck mass
static std::vector<int> g_wait_prev;         // per-agent location at prev round

static void update_wait_field(SharedEnvironment* env)
{
    const size_t ncell = env->map.size();
    if (g_wait_field.size() != ncell) g_wait_field.assign(ncell, 0);
    const int n = env->num_of_agents;
    if ((int)g_wait_prev.size() != n) g_wait_prev.assign(n, -1);
    for (auto& f : g_wait_field)
        f -= f / g_waitdec;
    for (int i = 0; i < n; i++) {
        const int loc = env->curr_states[i].location;
        if (loc >= 0 && loc == g_wait_prev[i])
            g_wait_field[loc] += WAIT_K;
        if (loc >= 0) g_wait_prev[i] = loc;
    }
}

// LORR_TFOG_LANES (warehouse directional aisles, the Kiva one-way fix): a 1-wide
// vertical aisle (free cell whose E and W neighbours are both blocked) carries
// heavy head-on contention because two opposed agents cannot pass. We designate
// each such aisle ONE-WAY by alternating ordinal (even = southbound, odd =
// northbound) and add a flat guide-cost penalty (= g_lanes cells) to any move
// that traverses an aisle cell AGAINST its assigned direction. The guide then
// routes wrong-way trips through the NEXT aisle over (+ a horizontal pick-strip
// hop), giving emergent one-way lanes without a hard wall (so an agent whose own
// errand sits in a wrong-way aisle can still pay the toll and enter). 0 = off
// (byte-identical baseline). Built once per episode in update_phys_density
// (single-threaded), read-only in the parallel astar region.
static int g_lanes = []{ const char* v = getenv("LORR_TFOG_LANES"); return v ? atoi(v) : 0; }();
static std::vector<signed char> g_lane_dir;  // +1 southbound, -1 northbound, 0 = not a lane cell
static bool g_lane_built = false;

static void build_lanes(SharedEnvironment* env)
{
    const int R = env->rows, C = env->cols;
    g_lane_dir.assign((size_t)R * C, 0);
    // count 1-wide vertical aisle cells per column
    std::vector<int> colcnt(C, 0);
    for (int r = 0; r < R; r++)
        for (int c = 0; c < C; c++) {
            const int loc = r * C + c;
            if (env->map[loc] != 0) continue;            // not free
            const bool wblk = (c == 0)     || env->map[loc - 1] != 0;
            const bool eblk = (c == C - 1) || env->map[loc + 1] != 0;
            if (wblk && eblk) colcnt[c]++;
        }
    // a column is an aisle if most of its height is 1-wide vertical corridor
    std::vector<int> aisle_cols;
    for (int c = 0; c < C; c++)
        if (colcnt[c] > R / 2) aisle_cols.push_back(c);
    int ord = 0;
    for (int c : aisle_cols) {
        const signed char dir = (ord++ % 2 == 0) ? +1 : -1;
        for (int r = 0; r < R; r++) {
            const int loc = r * C + c;
            if (env->map[loc] != 0) continue;
            const bool wblk = (c == 0)     || env->map[loc - 1] != 0;
            const bool eblk = (c == C - 1) || env->map[loc + 1] != 0;
            if (wblk && eblk) g_lane_dir[loc] = dir;
        }
    }
    g_lane_built = true;
    if (getenv("LORR_TFOG_PROF") || getenv("SCHED_TIMING"))
        fprintf(stderr, "[lanes] aisle_cols=%d penalty=%d\n", (int)aisle_cols.size(), g_lanes);
}

void update_phys_density(SharedEnvironment* env)
{
    if (g_lanes > 0 && !g_lane_built) build_lanes(env);   // one-time, single-threaded
    if (g_oneway > 0) LaneField::ensure(env);             // one-time, single-threaded
    if (g_waitw > 0) update_wait_field(env);              // per-round, single-threaded
    if (g_densw <= 0 && g_roomcap <= 0) return;
    const int cols = env->cols, rows = env->rows;
    g_dens_cols = (cols + g_dens_t - 1) / g_dens_t;
    const int trows = (rows + g_dens_t - 1) / g_dens_t;
    g_phys_dens.assign((size_t)g_dens_cols * trows, 0);
    const int n = env->num_of_agents;
    if (g_dens_stuck) {
        if ((int)g_prev_loc.size() != n) { g_prev_loc.assign(n, -1); g_stuck_rounds.assign(n, 0); }
    }
    for (int i = 0; i < n; i++) {
        const int loc = env->curr_states[i].location;
        if (loc < 0) continue;
        if (g_dens_stuck) {
            g_stuck_rounds[i] = (loc == g_prev_loc[i]) ? g_stuck_rounds[i] + 1 : 0;
            g_prev_loc[i] = loc;
            if (g_stuck_rounds[i] < 1) continue;   // only count agents that didn't move
        }
        const int tr = (loc / cols) / g_dens_t, tc = (loc % cols) / g_dens_t;
        g_phys_dens[(size_t)tr * g_dens_cols + tc]++;
    }
}

s_node astar(SharedEnvironment* env, std::vector<Int4>& flow,
    HeuristicTable& ht, Traj& traj,
    MemoryPool& mem, int start, int goal, Neighbors* ns, const TimePoint* deadline,
    bool subtract_self)
{
    mem.reset();

    int expanded=0;
    int generated=0;
    int h;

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

    // E58: self-footprint for the remove-self-only relaxation. `traj` still holds
    // this agent's OLD path here (it is overwritten with the new path only at the
    // end). Tally its per-edge flow contribution so the cost below can read the
    // shared flow as (global − self), keeping every OTHER agent's path visible.
    std::unordered_map<int,std::array<int,4>> self_d;
    if (subtract_self && traj.size() > 1){
        for (size_t j = 1; j < traj.size(); j++){
            int pl = traj[j-1];
            int dd = get_d(traj[j] - pl, env);
            self_d[pl][dd]++;
        }
    }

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
        // Expand the guide trajectory over the DIRECTIONAL graph so the guide itself
        // respects one-way gaps (a directed oracle). The heuristic (get_heuristic with
        // ns) stays UNDIRECTED/admissible above, so A* still finds the optimal
        // one-way-respecting path. Identical to ns when no one-way is active (no-op).
        getNeighborLocs(&global_neighbors_fwd,neighbors,curr->id);

        for (int i=0; i<4; i++){
            int next = neighbors[i];
            if (next == -1){
                continue;
            }

            // Directional-lane hard gate (LORR_TFOG_ONEWAY): a wrong-way move
            // INTO a lane cell is treated as a wall, so the guide path stays
            // lane-compliant (directed oracle). Strong connectivity is
            // guaranteed by the field generator, so a legal path always exists.
            if (g_oneway && LaneField::wrong_way(next, get_d(next - curr->id, env), g_oneway_wmax))
                continue;

            cost = curr->g+1;

            // Near-hard room cap (LORR_TFOG_ROOMCAP): entering a full non-goal tile
            // costs a STEEP penalty (not an infinite wall — that would disconnect the
            // graph and crash astar when a full room is the only route). Pass-through
            // transit routes around a full room, so it drains and can't over-fill;
            // the goal tile is exempt (the agent must still reach its own task). A
            // ~10k penalty dwarfs any real detour yet stays a valid last-resort path.
            if (g_roomcap > 0 && !g_phys_dens.empty()){
                const int nt_r=(next/env->cols)/g_dens_t, nt_c=(next%env->cols)/g_dens_t;
                const int ct_r=(curr->id/env->cols)/g_dens_t, ct_c=(curr->id%env->cols)/g_dens_t;
                const int gt_r=(goal/env->cols)/g_dens_t, gt_c=(goal%env->cols)/g_dens_t;
                if ((nt_r!=ct_r || nt_c!=ct_c) && !(nt_r==gt_r && nt_c==gt_c) &&
                    g_phys_dens[(size_t)nt_r*g_dens_cols+nt_c] >= g_roomcap)
                    cost += 10000;  // doorway into a full non-goal room: near-wall
            }

            // physical-occupancy tax: routing INTO an over-full tile costs extra
            // "distance" so the guide curves around a forming jam (the room clutch).
            // EXEMPT the agent's own goal tile — an agent whose task is in the dense
            // room must still enter; we only divert PASS-THROUGH transit (the bulk of
            // the clutch is agents trapped en route, not agents goaled there).
            if (g_densw > 0 && !g_phys_dens.empty()){
                const int tr = (next / env->cols) / g_dens_t;
                const int tc = (next % env->cols) / g_dens_t;
                const int gtr = (goal / env->cols) / g_dens_t;
                const int gtc = (goal % env->cols) / g_dens_t;
                if (!(tr == gtr && tc == gtc)) {
                    const int dn = g_phys_dens[(size_t)tr * g_dens_cols + tc];
                    if (dn > g_dens_thr)
                        cost += g_densw * (dn - g_dens_thr) / 8;
                }
            }

            assert(next >= 0 && next < env->map.size());
            depth = curr->depth + 1;

            //moving direction
            //flow
            op_flow = 0;
            all_vertex_flow = 0;

            if(is_large_map(env)){
                h = manhattanDistance(next,goal,env);
            }
            else{
                if(ht.empty())
                    h = manhattanDistance(next,goal,env);
                else
                    h = get_heuristic(ht,env, next, ns);
            }

            diff = next - curr->id;
            d = get_d(diff,env);
            if (curr->parent != nullptr){
                p_diff = curr->id - curr->parent->id;
                p_d = get_d(p_diff,env);
                if (p_d!=d)
                    tie_breaker = 0.1;
                else
                    tie_breaker = 0;
                //tie breaking on prefering moving forward
                // real turning cost (LORR_TFOG_TURNW): a 90 deg turn = 1 rotation
                // = max_counter ticks = one move; 180 deg = 2. Priced into g so
                // the guide prefers straighter paths (fewer execution rotations).
                if (g_turn_w > 0 && p_d != d)
                    cost += g_turn_w * (((d - p_d + 4) % 4 == 2) ? 2 : 1);
            }

            // Directional aisle toll (LORR_TFOG_LANES): d=1 is south(+1), d=3 is
            // north(-1); a vertical move through a one-way aisle cell against its
            // assigned direction costs g_lanes extra cells.
            if (g_lanes > 0) {
                const signed char ld = g_lane_dir[next];
                if (ld != 0) {
                    const int movedir = (d == 1) ? +1 : (d == 3) ? -1 : 0;
                    if (movedir != 0 && movedir != ld)
                        cost += g_lanes;
                }
            }

            // E58: subtract this agent's own old-path contribution so it doesn't
            // see itself as traffic (the shared flow still contains it; others stay).
            const std::array<int,4>* sc = nullptr;
            const std::array<int,4>* sn = nullptr;
            if (subtract_self){
                auto ic = self_d.find(curr->id); if (ic != self_d.end()) sc = &ic->second;
                auto in = self_d.find(next);      if (in != self_d.end()) sn = &in->second;
            }
            int fc_d   = flow[curr->id].d[d]        - (sc ? (*sc)[d]        : 0);
            int fn_opp = flow[next].d[(d+2)%4]      - (sn ? (*sn)[(d+2)%4]  : 0);

            temp_op = ( (fc_d+1) * fn_opp );///( ( (flow[curr->id].d[d]+1) + flow[next].d[(d+2)%4]));

            //all vertex flow
            //the sum of all out going edge flow is the same as the total number of vertex visiting.
            temp_vertex = 1;
            for (int j=0; j<4; j++){
                temp_vertex += flow[next].d[j] - (sn ? (*sn)[j] : 0);
            }

            op_flow += g_opw * temp_op;

            all_vertex_flow+= g_vfw * ((temp_vertex-1) /2);

            // learned delay field: pay where agents have been LOSING time
            if (g_waitw > 0 && !g_wait_field.empty())
                all_vertex_flow += g_waitw * g_wait_field[next] / WAIT_K;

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


    if (goal_node == nullptr){
        std::cout << "error in astar: no path found "<< start<<","<<goal << std::endl;
        assert(false);
        exit(1);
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

#include "my_scheduler.h"
#include "block_oracle.h"
#include "lever_config.h"
#include <algorithm>
#include <numeric>
#include <climits>
#include <cassert>
#include <random>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <cstring>
#include <queue>
#include <unordered_map>
#include <map>

// FW flow accessors (src=2/3). Forward-declared to avoid pulling TFOG headers.
namespace TFOG { int cell_flow(int loc); int cell_contraflow(int loc); int opposing_flow(int from, int to); }

namespace MyScheduler {

static std::unordered_set<int> free_agents;
static std::unordered_set<int> free_tasks;

// Spatial bucket parameters
static int bucket_rows = 0;
static int bucket_cols = 0;
static int band_h = 1;
static int band_w = 1;

// Assignment-slack control (huge maps with the O(1) oracle only).
// Draining the whole task pool is a trap: with zero pooled tasks, every
// newly-freed agent must take the next task to appear ANYWHERE on the map,
// so deadhead approaches half the map diameter and throughput collapses
// (iron 5000t fell to 915 vs 1820 when the oracle made full assignment
// possible). Keeping a matching buffer is worth far more than keeping every
// agent busy: only matches with cost <= tau are taken, distant tasks stay
// pooled for a closer agent, and a starvation override prevents deadlock
// when the local supply genuinely dries up.
static int assign_tau = INT_MAX;          // computed at initialize
// Dense-map fleet throttle: cap how many agents hold tasks simultaneously
// (LORR_ACTIVE_CAP, 0 = off). On oversaturated maps (fulfill-dense 25.9%)
// activating the whole fleet adds collisions, not throughput — the slow
// get_h trickle was winning BECAUSE it kept ~45% of agents parked (E23).
static int active_cap = 0;
static int g_rematch_budget = -1;  // -1 unset; env LORR_REMATCH overrides
static int tau_k = 3;                     // LORR_TAU_K knob (farm-tuned 06-11: K1 2034, K2 2043, K3 2156, K4 2092, K6 2134)
static int starve_rounds = 20;            // LORR_STARVE_W knob (farm-tuned 06-11)
static std::vector<int> agent_starve;     // rounds an agent went unassigned

// per-round assignment stats for SCHED_TIMING
static long long dbg_sum_cost = 0, dbg_sum_dh = 0;
static int dbg_assigned = 0;

// Compute the cost (makespan) for an agent to complete a task.
// On huge maps the preprocess-built APSP oracle answers in O(1); get_h would
// trigger a lazy full-map BFS (~tens of ms on 3.4M cells) per NEW candidate
// goal — and the scheduler evaluates many candidates per assignment, so those
// storms ate the planning window and starved both scheduler and planner.
// Returns INT_MAX if the task is provably unreachable for this agent.
// deadhead (optional out): agent -> first errand distance only. Ranking uses
// the TOTAL (shortest-job-first, E7/E8-validated); the tau slack gate must
// use the DEADHEAD only — totals embed the intrinsic task length, which is
// hundreds of cells on huge maps and would gate out every match.
// LORR_SCHED_GETH=1 forces get_h ranking even with the oracle built (the 9e
// scheduler behavior) — A/B discriminator for hop-approx adverse selection.
static int sched_force_geth = -1;

// Door-crossing assignment penalty (room map). g_doorpen = extra cost per doorway
// the DEADHEAD crosses; room_door_hops (defined after the room graph) returns that
// hop count (0 if the graph isn't built or same room). LORR_ROOM_DOORPEN.
static int g_doorpen = []{ const char* v=getenv("LORR_ROOM_DOORPEN"); return v?atoi(v):0; }();
static int room_door_hops(SharedEnvironment* env, int a_loc, int pickup_loc);
static bool g_room_active = false;   // set by enable_room_defaults; gates the runtime door regime switch

static int compute_task_cost(SharedEnvironment* env, int agent_id, int task_id,
                             int* deadhead = nullptr)
{
    if (sched_force_geth < 0) {
        const char* v = std::getenv("LORR_SCHED_GETH");
        sched_force_geth = (v && std::atoi(v) != 0) ? 1 : 0;
    }
    int dist = 0;
    int c_loc = env->curr_states.at(agent_id).location;
    const int a_loc0 = c_loc;                       // agent's start cell (for door-hop penalty)
    const bool use_oracle = !sched_force_geth && BlockOracle::apsp_ready();
    bool first_leg = true;
    for (int loc : env->task_pool[task_id].locations) {
        int d;
        if (use_oracle) {
            bool reach = true;
            d = BlockOracle::h_direct(c_loc, loc, reach);
            if (!reach)
                return INT_MAX;  // never assign tasks the agent cannot finish
        } else {
            d = DefaultPlanner::get_h(env, c_loc, loc);
        }
        dist += d;
        if (first_leg) {
            if (deadhead) *deadhead = d;
            first_leg = false;
        }
        c_loc = loc;
    }
    // DOOR-CROSSING assignment penalty (LORR_ROOM_DOORPEN, room map only): make the
    // scheduler prefer tasks in the agent's OWN room over ones reached by walking
    // through (contended) doorways. The DEADHEAD's room-hop count IS the number of
    // doors crossed to pick up; penalising it diverts agents off unnecessary door
    // traffic so doorways carry only crossings that genuinely must happen.
    if (g_doorpen > 0 && !env->task_pool[task_id].locations.empty())
        dist += g_doorpen * room_door_hops(env, a_loc0, env->task_pool[task_id].locations.front());
    return dist;
}

// ---- Narrow-corridor route-load penalty (LORR_NARROW_*) -------------------
// User hypothesis: orz collapses because narrow connections (width <=3..5) get
// oversubscribed and jam over time. There are no graph BRIDGES carrying the
// traffic (orz bridges are <=17-cell dead-end nooks, 675/80k errands) — the
// chokes are emergent on the 2-wide corridor MESH. So we don't enumerate
// gates: we track, per block-component node, how many in-flight agents' routes
// cross it, and make a candidate assignment more expensive (soft) or illegal
// (sharp) when its route piles onto already-booked NARROW nodes (width<=T).
// Load comes from the oracle's APSP route reconstruction; default OFF so every
// other map/arm is byte-identical to baseline.
static int narrow_pen  = -1;  // LORR_NARROW_PEN: penalty cells per unit overflow (-1 unset)
static int narrow_cap  = 0;   // LORR_NARROW_CAP: sharp cap multiplier (0 = soft only)
static int narrow_T    = 5;   // LORR_NARROW_T:   width threshold (cells)
static int narrow_capk = 1;   // LORR_NARROW_CAPK: soft capacity = capk * width
static int narrow_src  = 0;   // LORR_NARROW_SRC: 0 = booked-route count (static,
                              //   hot from t=0), 1 = PHYSICAL occupancy (agents
                              //   currently in each node — ~0 early, high only
                              //   once traffic actually forms = the timing fix)
static int narrow_p    = 1;   // LORR_NARROW_P: overflow exponent. p=2 is convex:
                              //   ~free below capacity, bites hard above it
                              //   ("soft early, hard when detected").
static int narrow_stuckS = 2; // LORR_NARROW_STUCKS: # consecutive rounds an agent
                              //   must be stationary to count as STUCK (src=4).
static int narrow_hard = 0;   // LORR_NARROW_HARD: 1 = a route over the sharp cap is
                              //   a REAL block (agent left unassigned this round, so
                              //   we stop feeding the jam) instead of least-bad fallback.
static int narrow_close = 0;  // LORR_NARROW_CLOSE: N. When a narrow node holds >=N
                              //   stuck agents it is CLOSED: any route crossing it is
                              //   hard-blocked (no task assigned through it) until it
                              //   drains. 0 = off. Strongest form of the user's idea.
static int narrow_close_clr = 0; // LORR_NARROW_CLOSE_CLR: reopen threshold (hysteresis;
                              //   0 => auto = max(1, N/2)). Stays closed between N and clr.
static std::vector<int>  g_narrow_load;         // per-node load (route or occupancy)
static std::vector<char> g_node_closed;         // latched closure per node (region gate)
// Density diversion (src=5, iron-class OPEN maps): the narrow/width machinery is
// inert on iron (open cells -> node_width huge -> capacity never exceeded, the
// T99 test gave pen_sum=0). Density uses raw occupancy / node free-area with NO
// width filter, so a candidate route that crosses an over-dense block is taxed,
// steering free agents AROUND the forming clutch and toward underserved regions
// (the 4059 never-assigned tasks). LORR_DENS_PCT = block-occupancy % that counts
// as saturated. Complements the planner potential field (it diverts WHICH task
// is taken; the field diverts the PATH).
static int dens_pct = 40;                        // LORR_DENS_PCT: saturated at this block occupancy %
static std::vector<int> g_node_cells;            // free cells per oracle node (lazy)
static std::vector<int> g_prev_loc;             // last-round location per agent (stuck detect)
static std::vector<int> g_stuck_rounds;         // consecutive stationary rounds per agent
static long long dbg_narrow_pen_sum = 0; static int dbg_narrow_blocked = 0;

// ---- Per-room WIP cap (LORR_ROOM_WIP) -------------------------------------
// User idea: never let too many agents be working into one room. Discourage
// assigning a task whose DESTINATION sits in an already-crowded tile (=a room
// at the 16-cell default) by adding a soft penalty to that (agent,task) cost in
// the Hungarian matrix, steering the fleet off the forming clutch at assignment
// time. Note: assignment is NOT the room bottleneck (idle ~1%), so this is a
// spreading lever, not a feeder fix. 0 = off (byte-identical baseline).
static int room_wip_w   = []{ const char* v=getenv("LORR_ROOM_WIP");  return v?atoi(v):0; }();
static int room_wip_cap = []{ const char* v=getenv("LORR_ROOM_CAP");  return v?atoi(v):12; }();
static int room_wip_tile= []{ const char* v=getenv("LORR_ROOM_TILE"); return v?atoi(v):16; }();
static std::vector<int> g_room_occ; static int g_room_cols=0;
static void update_room_occ(SharedEnvironment* env){
    if (room_wip_w<=0) return;
    const int cols=env->cols, rows=env->rows;
    g_room_cols=(cols+room_wip_tile-1)/room_wip_tile;
    const int trows=(rows+room_wip_tile-1)/room_wip_tile;
    g_room_occ.assign((size_t)g_room_cols*trows,0);
    for (int i=0;i<env->num_of_agents;i++){
        const int loc=env->curr_states[i].location; if(loc<0)continue;
        g_room_occ[(size_t)((loc/cols)/room_wip_tile)*g_room_cols+((loc%cols)/room_wip_tile)]++;
    }
}
static int room_wip_penalty(SharedEnvironment* env,int task_id){
    if (room_wip_w<=0||g_room_occ.empty())return 0;
    auto it=env->task_pool.find(task_id); if(it==env->task_pool.end())return 0;
    const int loc=it->second.locations[0];
    const int occ=g_room_occ[(size_t)((loc/env->cols)/room_wip_tile)*g_room_cols+((loc%env->cols)/room_wip_tile)];
    return occ>room_wip_cap ? room_wip_w*(occ-room_wip_cap) : 0;
}

// ---- Spatial fleet zoning by TASK SPAN (LORR_ZONE_G) — user's "math solution" Q9
// Split the map into two regions A / B (a vertical cut at LORR_ZONE_SPLIT% of the
// columns). Classify each TASK by the regions its waypoints touch:
//   class A    = every waypoint in A      (an A->A job, never leaves A)
//   class B    = every waypoint in B      (a B->B job, never leaves B)
//   class X    = touches both A and B     (a crossing job)
// Give each agent ONE frozen role and let it serve ONLY that task class:
//   role A serves only class-A, role B only class-B, role X only class-X jobs.
// So the A-locals and B-locals NEVER cross the boundary — they stay in their half
// and cannot feed the cross-map transit vortex that builds the corner clutch. Only
// the role-X minority traverses the boundary; being few, their pile (if any) is
// bounded and can be dispersed without touching the local majority. Role counts are
// auto-proportional to task-class volume (uniform tasks => |A|^2 : |B|^2 : 2|A||B|),
// the normalization the user described. PURE SCHEDULER change (Scheduler-track safe).
// Restriction is a steep soft penalty (stays feasible if a role's pool is dry).
// 0 = off.
// GRAPH-PARTITION ZONING (verified: in room-64-64-16 the 4x4 room graph has ZERO
// direct A<->B doorways — region A is a peninsula off room (0,0), region B hangs off
// (0,1), so the 2 top-left X rooms are the SOLE A<->B bridge). Lock the fleet to 3
// hard roles by TASK SPAN over the room-label grid:
//   A : task entirely inside A-rooms      -> only A-role agents (never traverse)
//   B : task entirely inside B-rooms      -> only B-role agents (never traverse)
//   X : everything else (A<->B crossings, corner, X-touching) -> only X-role agents
// A/B locals thus never touch the X bottleneck, so they cannot feed the top-left
// vortex; only the X minority funnels through it. Role counts come out proportional
// to task-class volume (the user's 16:100:72 ~ |A|^2:|B|^2:cross). PURE scheduler.
// LORR_ZONE_G>0 = on. Grid is row-major; default = the verified room-64-64-16 layout.
//   X X B B
//   A B B B
//   A B B B
//   A A B B
static int zone_g = []{ const char* v=getenv("LORR_ZONE_G"); return v?atoi(v):0; }();
static int g_zone_xcap = []{ const char* v=getenv("LORR_ZONE_XCAP"); return v?atoi(v):0; }(); // park excess X (scheduler-track room lever)
static int zone_gdim = []{ const char* v=getenv("LORR_ZONE_GDIM"); return v?atoi(v):4; }(); // rooms per side
static const char* zone_grid(){
    static std::string g = []{ std::string v = lever_config::get_str("LORR_ZONE_GRID");
        return v.empty() ? std::string("XXBBABBBABBBAABB") : v; }();   // row-major, gdim*gdim chars
    return g.c_str();
}
static std::vector<int> g_agent_role;   // 0=A,1=B,2=X (frozen)

// LORR_ZONE_FILE: a real per-cell A/B/X partition (0=A 1=B 2=X), replacing the
// coarse zone_gdim grid. Format "rows cols\n r c label\n..." (only free cells
// need a line; unlabeled free cells read as X). Built by viz/tools/zonespec.py
// from the room/corridor partition: A=west super-region, B=east, X=the spine
// corridors that cross between them. Lets the EXISTING A/B/X specialist machinery
// (zone_capture_home/zone_forbidden/xcap) run on an irregular map like orz where
// a uniform grid is meaningless. Empty (env unset) => fall back to the grid.
static std::vector<int8_t> g_zone_cell;
static bool g_zone_file_tried = false;
static void load_zone_file(SharedEnvironment* env){
    if (g_zone_file_tried) return;
    g_zone_file_tried = true;
    std::string zpath = lever_config::get_str("LORR_ZONE_FILE");
    if (zpath.empty()) return;
    const char* path = zpath.c_str();
    std::FILE* f = std::fopen(path, "r");
    if (!f) return;
    int rows=0, cols=0;
    if (std::fscanf(f,"%d %d",&rows,&cols)!=2 || rows!=env->rows || cols!=env->cols){
        std::fclose(f); return;
    }
    g_zone_cell.assign((size_t)rows*cols, -1);
    int r,c,lb,n=0;
    while (std::fscanf(f,"%d %d %d",&r,&c,&lb)==3)
        if (r>=0&&r<rows&&c>=0&&c<cols){ g_zone_cell[(size_t)r*cols+c]=(int8_t)lb; n++; }
    std::fclose(f);
    std::fprintf(stderr,"[zone] loaded %d cell labels from %s\n", n, path);
}
static inline int zone_label(SharedEnvironment* env,int loc){   // 0=A,1=B,2=X
    if (!g_zone_cell.empty()){
        const int z = (loc>=0 && loc<(int)g_zone_cell.size()) ? g_zone_cell[loc] : -1;
        return z<0 ? 2 : z;        // unlabeled free cell -> X (crossing)
    }
    const int rr = (loc/env->cols) * zone_gdim / env->rows;
    const int rc = (loc%env->cols) * zone_gdim / env->cols;
    const char ch = zone_grid()[rr*zone_gdim+rc];
    return ch=='A'?0 : ch=='B'?1 : 2;
}
static int zone_task_class(SharedEnvironment* env,const Task& tk){  // 0=A,1=B,2=X
    bool inA=false,inB=false,inX=false;
    for (int loc : tk.locations){ int g=zone_label(env,loc); if(g==0)inA=true; else if(g==1)inB=true; else inX=true; }
    if (inX) return 2;            // touches the X bridge/corner -> X
    if (inA&&inB) return 2;        // spans A and B -> must cross -> X
    return inA ? 0 : 1;            // pure A or pure B
}
static void zone_capture_home(SharedEnvironment* env){
    if (zone_g<=0) return;
    const int n=env->num_of_agents;
    if ((int)g_agent_role.size()==n) return;
    // target role counts proportional to task-class VOLUME (uniform tasks => |A|^2,
    // |B|^2, cross) — auto-reproduces the user's 16:100:72 normalization.
    long long c[3]={1,1,1};
    for (auto& kv : env->task_pool) c[zone_task_class(env,kv.second)]++;
    const long long tot=c[0]+c[1]+c[2];
    const int nA=(int)(n*c[0]/tot), nB=(int)(n*c[1]/tot);
    // Assign by START region with overflow to X, so A/B-locals begin AT home (their
    // first job needs no traversal) and X is filled by corridor-starters + overflow.
    g_agent_role.assign(n,-1);
    int cntA=0,cntB=0;
    // pass 1: home-region locals up to quota
    for (int i=0;i<n;i++){
        int home=zone_label(env,env->curr_states[i].location);
        if (home==0 && cntA<nA){ g_agent_role[i]=0; cntA++; }
        else if (home==1 && cntB<nB){ g_agent_role[i]=1; cntB++; }
    }
    // pass 2: everyone else -> X (corridor-starters + local overflow)
    for (int i=0;i<n;i++) if (g_agent_role[i]<0) g_agent_role[i]=2;
    // LORR_ZONE_XCAP: park excess X-role agents (role 3 = never assigned a task).
    // The residual clutch lives in the X corner bottleneck; capping ACTIVE X agents
    // drains it (the activation-cap lever applied ONLY to the cross specialists,
    // leaving the A/B locals untouched — user's idea). Parked agents idle at their
    // start (dispersed), out of the corner. 0/absent = no X parking.
    const int xcap = g_zone_xcap;
    if (xcap>0){ int seen=0; for(int i=0;i<n;i++) if(g_agent_role[i]==2){ if(++seen>xcap) g_agent_role[i]=3; } }
    if (getenv("LORR_ZONE_DUMP")){
        int ra=0,rb=0,rx=0; for(int i=0;i<n;i++){ if(g_agent_role[i]==0)ra++; else if(g_agent_role[i]==1)rb++; else rx++; }
        std::fprintf(stderr,"[zone] roles A=%d B=%d X=%d (target nA=%d nB=%d nX=%d)\n",ra,rb,rx,nA,nB,n-nA-nB);
        FILE* f=std::fopen("local_exp/zone_roles.txt","w");
        if(f){ for(int i=0;i<n;i++) std::fprintf(f,"%d %d\n",i,g_agent_role[i]); std::fclose(f); }
    }
}
// HARD: returns true iff this agent is FORBIDDEN this task (wrong class).
static bool zone_forbidden(SharedEnvironment* env,int agent_id,int task_id){
    if (zone_g<=0||agent_id>=(int)g_agent_role.size()) return false;
    auto it=env->task_pool.find(task_id); if(it==env->task_pool.end()) return false;
    return zone_task_class(env,it->second)!=g_agent_role[agent_id];
}

// ===== Room-set specialists (LORR_SPEC) — single-room + double-room pools =====
// Finer than the A/B/X zoning above. Every agent is a specialist for exactly ONE
// task CLASS, where a class is the SET of rooms a task touches: a SINGLE room R
// (all waypoints in R) or a DOUBLE pair (R1,R2) (spans exactly two). A class's
// tasks may be served ONLY by its pool, and a specialist takes ONLY its class
// (HARD exclusive — no generalists). Per-cell room ids + per-class agent quotas
// are computed offline from the FULL task file (viz/tools/specplan.py) so every
// class is known + staffed even though tasks reveal over time (a round-1-only
// census would leave rare pairs permanently unservable):
//   LORR_SPEC_FILE  = "rows cols\n r c roomid\n..."  (roomid 1..K, 0 = none)
//   LORR_SPEC_QUOTA = "key quota\n..."  (key = lo*1000+hi; lo==hi => single room)
// Default off; no-op unless LORR_SPEC>0 and both files load.
static int spec_on = []{ const char* v=getenv("LORR_SPEC"); return v?atoi(v):0; }();
// SOFT specialist mode: out-of-class tasks are PENALIZED (cost units), not forbidden,
// so the greedy keeps its nearest-available load-balancing freedom and only PREFERS
// in-class. 0 = HARD exclusive (legacy spec_forbidden). g_spec_rings = how many extra
// radius rings to keep gathering after the first non-empty one (lets a slightly-farther
// in-class task out-bid a near out-of-class one within a bounded neighborhood).
static int g_spec_soft  = []{ const char* v=getenv("LORR_SPEC_SOFT");  return v?atoi(v):0; }();
static int g_spec_rings = []{ const char* v=getenv("LORR_SPEC_RINGS"); return v?atoi(v):0; }();
static std::vector<int16_t> g_room_cell;          // per-cell room id (1..K, 0 none)
static std::unordered_map<int,int> g_key2class;   // class key -> dense class id
static std::vector<int> g_class_quota;            // class id -> agent quota
static std::vector<int> g_agent_class;            // agent -> class id (-1 none)
static bool g_spec_loaded=false, g_spec_assigned=false;

static inline int spec_room(int loc){
    return (loc>=0 && loc<(int)g_room_cell.size()) ? g_room_cell[loc] : 0;
}
static int spec_key_of(SharedEnvironment*,const Task& tk){   // min..max room; -1 none
    int lo=INT_MAX, hi=INT_MIN;
    for (int loc : tk.locations){ int r=spec_room(loc); if(r>0){ if(r<lo)lo=r; if(r>hi)hi=r; } }
    return lo==INT_MAX ? -1 : lo*1000+hi;
}
static int spec_class_of_task(SharedEnvironment* env,int task_id){
    auto it=env->task_pool.find(task_id); if(it==env->task_pool.end()) return -1;
    int key=spec_key_of(env,it->second); if(key<0) return -1;
    auto c=g_key2class.find(key); return c==g_key2class.end()? -1 : c->second;
}
static void spec_load(SharedEnvironment* env){
    if (g_spec_loaded) return; g_spec_loaded=true;
    if (!spec_on) return;
    std::string rfs=lever_config::get_str("LORR_SPEC_FILE");
    std::string qfs=lever_config::get_str("LORR_SPEC_QUOTA");
    if(rfs.empty()||qfs.empty()) return;
    const char* rf=rfs.c_str();
    const char* qf=qfs.c_str();
    if (std::FILE* f=std::fopen(rf,"r")){
        int rows=0,cols=0;
        if(std::fscanf(f,"%d %d",&rows,&cols)==2 && rows==env->rows && cols==env->cols){
            g_room_cell.assign((size_t)rows*cols,0);
            int r,c,id;
            while(std::fscanf(f,"%d %d %d",&r,&c,&id)==3)
                if(r>=0&&r<rows&&c>=0&&c<cols) g_room_cell[(size_t)r*cols+c]=(int16_t)id;
        }
        std::fclose(f);
    }
    if (std::FILE* f=std::fopen(qf,"r")){
        int key,q;
        while(std::fscanf(f,"%d %d",&key,&q)==2){
            g_key2class[key]=(int)g_class_quota.size(); g_class_quota.push_back(q);
        }
        std::fclose(f);
    }
    std::fprintf(stderr,"[spec] loaded %d room cells, %d classes (quota sum %d)\n",
        (int)g_room_cell.size(), (int)g_class_quota.size(),
        std::accumulate(g_class_quota.begin(),g_class_quota.end(),0));
}
static void spec_assign(SharedEnvironment* env){
    if (!spec_on || g_spec_assigned) return;
    if (g_room_cell.empty() || g_class_quota.empty()) return;
    g_spec_assigned=true;
    const int n=env->num_of_agents, K=(int)g_class_quota.size();
    g_agent_class.assign(n,-1);
    std::vector<int> filled(K,0), clo(K), chi(K);
    for (auto& kv : g_key2class){ clo[kv.second]=kv.first/1000; chi[kv.second]=kv.first%1000; }
    // pass 1: agent's START room matches a class room AND class under quota; take
    // the largest such pool so big pools staff near their own rooms (locality).
    for (int i=0;i<n;i++){
        int sr=spec_room(env->curr_states[i].location); if(sr<=0) continue;
        int best=-1,bestq=-1;
        for (int c=0;c<K;c++) if(filled[c]<g_class_quota[c] && (clo[c]==sr||chi[c]==sr) && g_class_quota[c]>bestq)
            { bestq=g_class_quota[c]; best=c; }
        if(best>=0){ g_agent_class[i]=best; filled[best]++; }
    }
    // pass 2: leftover agents -> the class with the largest remaining gap.
    for (int i=0;i<n;i++){
        if(g_agent_class[i]>=0) continue;
        int best=-1,bestgap=0;
        for(int c=0;c<K;c++){ int gap=g_class_quota[c]-filled[c]; if(gap>bestgap){bestgap=gap;best=c;} }
        if(best<0) best=0;                    // all quotas met: park in class 0
        g_agent_class[i]=best; filled[best]++;
    }
    if (getenv("LORR_SPEC_DUMP")){
        int a=0; for(int i=0;i<n;i++) if(g_agent_class[i]>=0) a++;
        std::fprintf(stderr,"[spec] assigned %d/%d agents over %d classes\n",a,n,K);
    }
}
// HARD exclusive: agent may take ONLY tasks of its own class.
static bool spec_forbidden(SharedEnvironment* env,int agent_id,int task_id){
    if(!spec_on || g_spec_soft>0 || agent_id>=(int)g_agent_class.size()) return false; // soft: never forbid
    return spec_class_of_task(env,task_id) != g_agent_class[agent_id];
}
// SOFT bias: extra cost for taking an out-of-class task (0 when off / in-class / hard).
static inline int spec_penalty(SharedEnvironment* env,int agent_id,int task_id){
    if(!spec_on || g_spec_soft<=0 || agent_id>=(int)g_agent_class.size()) return 0;
    return spec_class_of_task(env,task_id) != g_agent_class[agent_id] ? g_spec_soft : 0;
}

// ---- Iron EAST-POCKET specialists (LORR_SCHED_POCKET = pct) ----------------
// Mirrors the room ZONE fix for iron's clutch. The east pocket (closed N&W by
// obstacle blocks + the right wall, open S) is reachable from the main map only
// via the 1-wide breach (~r1047) — so every agent serving a pocket task funnels
// through the breach = the clot. Fix: a task with ANY errand inside the pocket
// is RESERVED to a small specialist minority (pct% of agents, by id); the other
// (100-pct)% are HARD-forbidden it, so they never cross the breach to reach it.
// Specialists live east (or enter from the south) and absorb the pocket demand.
// Pocket box found from the map: r930-1170, c1628-1706. 0/absent = off.
static int pocket_pct = []{ const char* v=getenv("LORR_SCHED_POCKET"); return v?atoi(v):0; }();
// Pocket box = the whole eastern strip BEHIND the breach wall (closed N by the
// obstacle blocks ~r928, W by the wall c~1621, E by the map wall c1712, open S).
// Bounds default to the full iron map but are env-overridable (LORR_POCKET_R0/C0/C1)
// so the crop testbed — which has the same pocket at shifted coords — can exercise
// the SAME reservation. No-op on the full map when the envs are unset.
static int pkt_r0 = []{ const char* v=getenv("LORR_POCKET_R0"); return v?atoi(v):928;  }();
static int pkt_c0 = []{ const char* v=getenv("LORR_POCKET_C0"); return v?atoi(v):1622; }();
static int pkt_c1 = []{ const char* v=getenv("LORR_POCKET_C1"); return v?atoi(v):1711; }();
static inline bool in_pocket(int loc,int cols){
    const int r=loc/cols, c=loc%cols;
    return r>=pkt_r0 && c>=pkt_c0 && c<=pkt_c1;
}
static inline bool is_pocket_specialist(int agent_id){
    const int stride = pocket_pct>0 ? std::max(1,100/pocket_pct) : 1;
    return (agent_id % stride)==0;        // pct% of agents
}
static bool pocket_forbidden(SharedEnvironment* env,int agent_id,int task_id){
    if (pocket_pct<=0) return false;
    if (is_pocket_specialist(agent_id)) return false;       // specialists may take anything
    auto it=env->task_pool.find(task_id); if(it==env->task_pool.end()) return false;
    for (int loc : it->second.locations) if (in_pocket(loc,env->cols)) return true;
    return false;                                           // non-specialist: only non-pocket tasks
}

// ---- Bridge SEMAPHORE for the A<->B cross (LORR_XSEM_N) — user's idea Q9b.
// Throttles the BINDING resource: the number of agents whose NEXT leg traverses
// the A<->B bridge. The crossing task is assigned and worked normally — an agent
// with a task A->A->B does the A->A legs FREELY (those don't touch the bridge);
// it needs a ticket only when its next goal-errand sits on the opposite side of
// the bridge from where it stands. With <N tickets free it gets one and crosses
// (holding it through the X corridor until it lands on the far side, then
// releasing); otherwise it WAITS IN PLACE on its own side this step (goal cleared
// -> dummy-goal wait; task untouched) and retries next step. So crossers queue on
// their home side instead of piling into the corner. 0/absent = off.
static int xsem_n = []{ const char* v=getenv("LORR_XSEM_N"); return v?atoi(v):0; }();
static std::vector<char> g_xticket;   // 1 = agent currently holds a crossing ticket
// side of an agent's next goal errand: 0=A,1=B,2=X,-1=no goal
static inline int zone_goal_side(SharedEnvironment* env,int a){
    if (env->goal_locations[a].empty()) return -1;
    return zone_label(env, env->goal_locations[a].front().first);
}
void apply_bridge_semaphore(SharedEnvironment* env){
    if (zone_g<=0 || xsem_n<=0) return;
    const int n = env->num_of_agents;
    if ((int)g_xticket.size()!=n) g_xticket.assign(n,0);
    // 1) release tickets that have finished crossing (arrived on the goal's side,
    //    or lost their cross goal); count those still mid-crossing.
    int active=0;
    for (int a=0;a<n;a++){
        if (!g_xticket[a]) continue;
        int sg=zone_goal_side(env,a);
        int sc=zone_label(env, env->curr_states[a].location);
        if (sg<0 || (sg!=0&&sg!=1) || sc==sg) g_xticket[a]=0;   // done crossing -> release
        else active++;                                          // still in transit
    }
    // 2) grant/deny new crossings for X-role agents whose next leg crosses.
    for (int a=0;a<n;a++){
        if (g_xticket[a]) continue;                                   // already crossing
        if (a>=(int)g_agent_role.size() || g_agent_role[a]!=2) continue; // only X cross
        int sg=zone_goal_side(env,a);
        if (sg!=0 && sg!=1) continue;                                 // goal not on a real side
        int sc=zone_label(env, env->curr_states[a].location);
        if (sc!=0 && sc!=1) continue;                                 // not standing on a real side
        if (sc==sg) continue;                                         // same side -> local leg, free
        if (active < xsem_n){ g_xticket[a]=1; active++; }             // grant ticket, cross now
        else { env->goal_locations[a].clear(); }                      // deny -> wait in place
    }
    if (getenv("LORR_XSEM_LOG"))
        std::fprintf(stderr,"[xsem] active_crossings=%d / N=%d\n",active,xsem_n);
}

// ---- Target-ROOM occupancy semaphore (LORR_ROOMSEM_ROOM / _N) — user's idea Q9c.
// Generalises the bridge semaphore to a single congested downstream room (room 5 =
// the B-room below the corner, the first landing room off the bridge; 5<->6 is one
// corridor so traffic re-piles there once the corner is metered). At most _N agents
// may have a GOAL inside the target room at once; an agent whose next errand is in
// that room waits in place (goal cleared) until a slot frees, then enters. Ticket
// held until the agent is inside the room (or its goal moves on). 0/absent = off.
static int roomsem_room = []{ const char* v=getenv("LORR_ROOMSEM_ROOM"); return v?atoi(v):-1; }();
static int roomsem_n    = []{ const char* v=getenv("LORR_ROOMSEM_N");    return v?atoi(v):0;  }();
static std::vector<char> g_roomticket;
static inline int zone_room_id(SharedEnvironment* env,int loc){
    const int rr=(loc/env->cols)*zone_gdim/env->rows;
    const int rc=(loc%env->cols)*zone_gdim/env->cols;
    return rr*zone_gdim+rc;
}
// Multi-room flaky gate: LORR_ROOMSEM="2:14,5:10" caps how many agents may have a
// GOAL in each listed room (per-room cap). An agent whose next errand is in a gated
// room waits in place (goal cleared -> disperses well, unlike the hard region gate)
// until a slot frees. Back-compat: LORR_ROOMSEM_ROOM/_N = single room.
static std::vector<std::pair<int,int>> g_roomsem;   // (room, cap)
static bool g_roomsem_parsed=false;
static std::vector<int> g_roomtkt;                  // per-agent: gated room it holds a ticket for, -1=none
static void roomsem_parse(){
    g_roomsem_parsed=true;
    std::string rsv=lever_config::get_str("LORR_ROOMSEM");
    const char* v=rsv.empty()?nullptr:rsv.c_str();
    if(v&&*v){
        std::string s(v); size_t i=0;
        while(i<s.size()){ size_t comma=s.find(',',i);
            std::string ent=s.substr(i,comma==std::string::npos?std::string::npos:comma-i);
            size_t col=ent.find(':');
            if(col!=std::string::npos){ int rm=atoi(ent.substr(0,col).c_str()), cp=atoi(ent.substr(col+1).c_str());
                if(cp>0) g_roomsem.push_back({rm,cp}); }
            if(comma==std::string::npos) break; i=comma+1; }
    } else if(roomsem_room>=0 && roomsem_n>0){
        g_roomsem.push_back({roomsem_room,roomsem_n});
    }
}
void apply_room_semaphore(SharedEnvironment* env){
    if(!g_roomsem_parsed) roomsem_parse();
    if(g_roomsem.empty()) return;
    const int n=env->num_of_agents;
    if((int)g_roomtkt.size()!=n) g_roomtkt.assign(n,-1);
    auto goalroom=[&](int a)->int{
        return env->goal_locations[a].empty()?-1:zone_room_id(env,env->goal_locations[a].front().first); };
    auto capof=[&](int rm)->int{ for(auto&p:g_roomsem) if(p.first==rm) return p.second; return -1; };
    // release stale tickets; count active per gated room
    std::unordered_map<int,int> active; for(auto&p:g_roomsem) active[p.first]=0;
    for(int a=0;a<n;a++){
        if(g_roomtkt[a]<0) continue;
        int held=g_roomtkt[a], gr=goalroom(a), cr=zone_room_id(env,env->curr_states[a].location);
        if(gr!=held || cr==held) g_roomtkt[a]=-1;   // arrived or goal moved on -> release
        else active[held]++;
    }
    // grant/deny: an agent whose next errand is in a gated room it is not yet inside
    for(int a=0;a<n;a++){
        if(g_roomtkt[a]>=0) continue;
        int gr=goalroom(a); if(gr<0) continue;
        int cap=capof(gr); if(cap<0) continue;
        if(zone_room_id(env,env->curr_states[a].location)==gr) continue;  // already inside
        if(active[gr]<cap){ g_roomtkt[a]=gr; active[gr]++; }
        else env->goal_locations[a].clear();         // wait until a slot frees
    }
    if(getenv("LORR_XSEM_LOG")){ for(auto&p:g_roomsem)
        std::fprintf(stderr,"[roomsem] room=%d active=%d / cap=%d\n",p.first,active[p.first],p.second); }
}

// ============================================================================
// CORRECT region-occupancy semaphores (LORR_SEM) — the un-flaky version.
// A bottleneck is a REGION of rooms (e.g. the corner {0,1}, or {5}). We cap how
// many agents may OCCUPY it at once. The room graph is a tree, so the path
// between any two rooms is unique and precomputable; an agent will occupy region
// S iff it is already inside S, or the unique room-path from its current room to
// its goal room passes through S. We count current occupants and BLOCK ENTRY
// (clear goal -> wait in place) once occupancy hits the cap — agents already
// inside are never blocked (so the region can always drain). This catches
// crossers, pass-through traffic AND region-local work alike (no leak), unlike
// the goal-keyed / cross-start gates above.
//
// Config: LORR_SEM="0+1:16,5:10"  -> region {0,1} cap 16, region {5} cap 10.
// ----------------------------------------------------------------------------
struct SemRegion { uint32_t mask; int cap; };
static std::vector<SemRegion> g_sem_regions;
static bool g_sem_parsed=false;
static int g_nrooms=0;
static std::vector<uint32_t> g_room_path;   // g_room_path[i*nr+j] = bitmask of rooms on path i->j
static std::vector<int> g_room_hop;         // g_room_hop[i*nr+j] = hop distance i->j
// Only gate agents within this many room-hops of the region (imminent entrants),
// NOT every agent whose long-range path transits it (that froze the whole map and
// blocked corridors -> gridlock). 0 = gate only agents already at the boundary.
static int sem_radius = []{ const char* v=getenv("LORR_SEM_RADIUS"); return v?atoi(v):1; }();
// Engage the region caps only from this tick onward (0 = always). The corner cap
// HELPS the long room-B horizon (peak forms ~t3270) but HURTS the short room-A run
// (it throttles the early surge); same map, so gate by time: room-A ends at 3000 and
// never sees it, room-B gets it for the late game. LORR_SEM_TICK overrides.
static int sem_tick = []{ const char* v=getenv("LORR_SEM_TICK"); return v?atoi(v):0; }();
static int g_room_edges=-1;   // # edges in the 4x4 room-doorway graph (tree~nr-1)
static void sem_build_room_graph(SharedEnvironment* env){
    const int gd=zone_gdim, nr=gd*gd; g_nrooms=nr;
    std::vector<std::vector<char>> adj(nr,std::vector<char>(nr,0));
    for(int loc=0;loc<(int)env->map.size();++loc){
        if(env->map[loc]!=0) continue;
        int r=loc/env->cols, c=loc%env->cols, ri=zone_room_id(env,loc);
        int nb[2]={ (c+1<env->cols)?loc+1:-1, (r+1<env->rows)?loc+env->cols:-1 };
        for(int k=0;k<2;k++){ int m=nb[k]; if(m<0||env->map[m]!=0) continue;
            int rj=zone_room_id(env,m); if(ri!=rj){ adj[ri][rj]=adj[rj][ri]=1; } }
    }
    g_room_edges=0; for(int i=0;i<nr;i++) for(int j=i+1;j<nr;j++) if(adj[i][j]) g_room_edges++;
    g_room_path.assign((size_t)nr*nr,0);
    g_room_hop.assign((size_t)nr*nr,1<<29);
    for(int s=0;s<nr;s++){
        std::vector<int> par(nr,-2),dep(nr,0); std::queue<int> q; q.push(s); par[s]=-1;
        while(!q.empty()){ int u=q.front(); q.pop();
            for(int v=0;v<nr;v++) if(adj[u][v]&&par[v]==-2){ par[v]=u; dep[v]=dep[u]+1; q.push(v);} }
        for(int t=0;t<nr;t++){ uint32_t mm=0; int x=t;
            while(x>=0){ mm|=(1u<<x); if(x==s) break; x=par[x]; }
            g_room_path[(size_t)s*nr+t]=mm;
            g_room_hop[(size_t)s*nr+t]=(par[t]==-2 && t!=s)?(1<<29):dep[t]; }
    }
}
static void sem_parse_config(){
    g_sem_parsed=true;
    std::string sv=lever_config::get_str("LORR_SEM"); if(sv.empty()) return;
    std::string s(sv);
    size_t i=0;
    while(i<s.size()){
        size_t comma=s.find(',',i); std::string ent=s.substr(i,comma==std::string::npos?std::string::npos:comma-i);
        size_t colon=ent.find(':');
        if(colon!=std::string::npos){
            uint32_t mask=0; std::string rooms=ent.substr(0,colon);
            size_t j=0; while(j<rooms.size()){ size_t plus=rooms.find('+',j);
                std::string rid=rooms.substr(j,plus==std::string::npos?std::string::npos:plus-j);
                if(!rid.empty()) mask|=(1u<<atoi(rid.c_str()));
                if(plus==std::string::npos) break; j=plus+1; }
            int cap=atoi(ent.substr(colon+1).c_str());
            if(mask&&cap>0) g_sem_regions.push_back({mask,cap});
        }
        if(comma==std::string::npos) break; i=comma+1;
    }
}
void apply_region_semaphores(SharedEnvironment* env){
    if(!g_sem_parsed) sem_parse_config();
    if(g_sem_regions.empty()) return;
    // late-game only (room-B, not room-A). MUST read system_timestep: this runs on
    // the Entry/scheduler path where env->curr_timestep is planner-internal scratch,
    // permanently 0 (same clock bug the door-sem port fixed) — with curr_timestep the
    // tick-3000 gate never opened and the corner cap was dead code.
    if(env->system_timestep < sem_tick) return;
    if(g_nrooms==0) sem_build_room_graph(env);
    const int n=env->num_of_agents, nr=g_nrooms;
    bool logit=getenv("LORR_XSEM_LOG");
    for(const auto& reg : g_sem_regions){
        // count current occupants of the region
        int occ=0;
        for(int a=0;a<n;a++)
            if(reg.mask & (1u<<zone_room_id(env,env->curr_states[a].location))) occ++;
        // block IMMINENT entrants beyond the cap. Only agents within sem_radius hops
        // of the region are gated (so distant agents keep flowing and don't freeze
        // mid-corridor); admits are budgeted per step (cap - occupants) so occupancy
        // converges to the cap without a thundering-herd overshoot.
        int denied=0;
        for(int a=0;a<n;a++){
            int rc=zone_room_id(env,env->curr_states[a].location);
            if(reg.mask & (1u<<rc)) continue;                 // already inside -> never block
            if(env->goal_locations[a].empty()) continue;
            int rg=zone_room_id(env,env->goal_locations[a].front().first);
            if(!(g_room_path[(size_t)rc*nr+rg] & reg.mask)) continue;  // path won't enter region
            // distance to the region: only gate agents at/near the boundary
            int hop=1<<29; for(int j=0;j<nr;j++) if(reg.mask&(1u<<j)){ int h=g_room_hop[(size_t)rc*nr+j]; if(h<hop)hop=h; }
            if(hop>sem_radius) continue;                      // too far -> let it approach
            if(occ < reg.cap){ occ++; }                       // admit (consume a slot)
            else { env->goal_locations[a].clear(); denied++; } // full -> wait at the boundary
        }
        if(logit) std::fprintf(stderr,"[sem] mask=%u cap=%d occ=%d denied=%d\n",reg.mask,reg.cap,occ,denied);
    }
}

// True iff this is an OPEN SMALL map whose 4x4 room-doorway graph is a sparse TREE
// (room-64-64-16). Keys on map STRUCTURE, not the eval config: excludes
// random-64-64-10 (dense room graph ~24 edges, 0.90 free) and maze-32-32-2 (0.65
// free). Used to auto-engage the room semaphores ONLY where they make sense.
bool is_room_tree(SharedEnvironment* env){
    int trav=0; for(int v:env->map) if(v==0) trav++;
    double free_frac=(double)trav/std::max<size_t>(1,env->map.size());
    if(free_frac<=0.80) return false;                 // maze (corridors) excluded
    if(g_nrooms==0) sem_build_room_graph(env);
    return g_room_edges>=0 && g_room_edges<=g_nrooms+2; // tree ~nr-1 (room 15); random ~24
}
// Bake the validated room-64-64-16 semaphore config (env knobs still override).
// Single config for both eval horizons: park 0.55, bridge gate, room-5 gate, and a
// corner occupancy cap that engages only from tick 3000 (helps long room-B, never
// touches the short room-A run). Local: room-B ~1158, room-A ~573.
// Apply every scheduler SCALAR lever from the loaded per-map config (lever_config).
// String-list levers (LORR_ZONE_GRID / ZONE_FILE / ROOMSEM / SEM / SPEC_FILE /
// SPEC_QUOTA) are read on demand by their parse functions via lever_config::get_str.
// Called from MyScheduler::initialize (sched track) and re-called from
// MAPFPlanner::initialize (combined track, overriding) — replaces the old
// set_active_cap / set_rematch / set_orz_closure_defaults / enable_room_defaults bakes.
void apply_config(){
    namespace LC = lever_config;
    tau_k            = LC::get_int("LORR_TAU_K");
    starve_rounds    = LC::get_int("LORR_STARVE_W");
    active_cap       = LC::get_int("LORR_ACTIVE_CAP");
    pocket_pct       = LC::get_int("LORR_SCHED_POCKET");  // iron east-pocket specialists (geometry-gated)
    g_rematch_budget = LC::get_int("LORR_REMATCH");
    sched_force_geth = LC::get_int("LORR_SCHED_GETH");
    narrow_pen       = LC::get_int("LORR_NARROW_PEN");
    narrow_cap       = LC::get_int("LORR_NARROW_CAP");
    narrow_T         = LC::get_int("LORR_NARROW_T");
    narrow_capk      = LC::get_int("LORR_NARROW_CAPK");
    narrow_src       = LC::get_int("LORR_NARROW_SRC");
    narrow_p         = LC::get_int("LORR_NARROW_P");
    narrow_stuckS    = LC::get_int("LORR_NARROW_STUCKS");
    narrow_hard      = LC::get_int("LORR_NARROW_HARD");
    narrow_close     = LC::get_int("LORR_NARROW_CLOSE");
    narrow_close_clr = LC::get_int("LORR_NARROW_CLOSE_CLR");
    dens_pct         = LC::get_int("LORR_DENS_PCT");
    room_wip_w       = LC::get_int("LORR_ROOM_WIP");
    room_wip_cap     = LC::get_int("LORR_ROOM_CAP");
    room_wip_tile    = LC::get_int("LORR_ROOM_TILE");
    zone_g           = LC::get_int("LORR_ZONE_G");
    g_zone_xcap      = LC::get_int("LORR_ZONE_XCAP");
    zone_gdim        = LC::get_int("LORR_ZONE_GDIM");
    spec_on          = LC::get_int("LORR_SPEC");
    g_spec_soft      = LC::get_int("LORR_SPEC_SOFT");
    g_spec_rings     = LC::get_int("LORR_SPEC_RINGS");
    pocket_pct       = LC::get_int("LORR_SCHED_POCKET");
    pkt_r0           = LC::get_int("LORR_POCKET_R0");
    pkt_c0           = LC::get_int("LORR_POCKET_C0");
    pkt_c1           = LC::get_int("LORR_POCKET_C1");
    xsem_n           = LC::get_int("LORR_XSEM_N");
    roomsem_room     = LC::get_int("LORR_ROOMSEM_ROOM");
    roomsem_n        = LC::get_int("LORR_ROOMSEM_N");
    sem_radius       = LC::get_int("LORR_SEM_RADIUS");
    sem_tick         = LC::get_int("LORR_SEM_TICK");
    // re-parse the string-list semaphores from the (possibly new) config next use.
    g_roomsem.clear();      g_roomsem_parsed = false;
    g_sem_regions.clear();  g_sem_parsed     = false;
}

// ============================================================================
// DIRECTIONAL DOOR SEMAPHORE (LORR_DOORSEM) — the contraflow fix.
// A 1-wide gap sustains flow only ONE way at a time: opposing traffic deadlocks
// head-on (util pinned low, wait-ticks pile at the mouth). Fix = a single-lane-
// bridge TRAFFIC LIGHT per contended door: permit one direction, flip after a
// (adaptive) green so the other side gets its turn. SELF-GATING: a door holds
// only when BOTH directions have imminent demand, so it is inert on the many
// one-way doors and bites only the contraflow pinches (the cut-vertices). Hold =
// clear the agent's goal (it waits in its own room, dispersed) UNLESS it is
// within 1 cell of the door (committed crosser -> mouth never frozen). Reuses the
// room graph (g_room_hop) + the goal-clear hold path. All knobs default off.
static int doorsem_on   = []{ const char* v=getenv("LORR_DOORSEM");       return v?atoi(v):0; }();
static int doorsem_green= []{ const char* v=getenv("LORR_DOORSEM_GREEN"); return v?atoi(v):12; }();
static int doorsem_adapt= []{ const char* v=getenv("LORR_DOORSEM_ADAPT"); return v?atoi(v):0; }();
static bool g_door_built=false;
static std::vector<std::pair<int,int>> g_door_edge;   // (x,y) room ids, x<y
static std::vector<std::vector<int>>   g_door_cells;  // boundary cells straddling the door
static std::vector<signed char> g_door_dir;           // 0 = permit x->y, 1 = permit y->x
static std::vector<int> g_door_flip_ts;               // last flip timestep
static std::unordered_map<long long,int> g_door_idx;  // x*nr+y -> edge index
static std::vector<int> g_door_mx, g_door_my;         // a mouth cell in room x / room y
static void door_build(SharedEnvironment* env){
    if(g_nrooms==0) sem_build_room_graph(env);
    const int nr=g_nrooms;
    g_door_edge.clear(); g_door_cells.clear(); g_door_idx.clear();
    std::map<std::pair<int,int>,std::vector<int>> tmp;
    for(int loc=0;loc<(int)env->map.size();++loc){
        if(env->map[loc]!=0) continue;
        int c=loc%env->cols, ri=zone_room_id(env,loc);
        int nb[2]={ (c+1<env->cols)?loc+1:-1,
                    (loc/env->cols+1<env->rows)?loc+env->cols:-1 };
        for(int k=0;k<2;k++){ int m=nb[k]; if(m<0||env->map[m]!=0) continue;
            int rj=zone_room_id(env,m); if(ri==rj) continue;
            int x=std::min(ri,rj), y=std::max(ri,rj);
            auto& v=tmp[{x,y}]; v.push_back(loc); v.push_back(m); }
    }
    for(auto& kv:tmp){ int idx=(int)g_door_edge.size();
        g_door_edge.push_back(kv.first); g_door_cells.push_back(kv.second);
        g_door_idx[(long long)kv.first.first*nr+kv.first.second]=idx; }
    g_door_dir.assign(g_door_edge.size(),0);
    g_door_flip_ts.assign(g_door_edge.size(),-1000000);
    const int E=(int)g_door_edge.size();
    g_door_mx.assign(E,-1); g_door_my.assign(E,-1);
    for(int e=0;e<E;e++){
        auto& cells=g_door_cells[e]; if(cells.size()<2) continue;
        int x=g_door_edge[e].first, y=g_door_edge[e].second;
        int p=((int)cells.size()/2)&~1;
        int a=cells[p], b=cells[p+1];
        if(zone_room_id(env,a)==x){ g_door_mx[e]=a; g_door_my[e]=b; }
        else                      { g_door_mx[e]=b; g_door_my[e]=a; }
    }
    g_door_built=true;
}
void apply_door_semaphore(SharedEnvironment* env){
    if(doorsem_on<=0) return;
    if(!g_door_built) door_build(env);
    const int nr=g_nrooms, n=env->num_of_agents, E=(int)g_door_edge.size();
    if(E==0) return;
    // 1. each agent's NEXT door + crossing direction, and per-door demand.
    std::vector<int> dem0(E,0), dem1(E,0);
    std::vector<int> ag_edge(n,-1); std::vector<signed char> ag_dir(n,-1);
    for(int a=0;a<n;a++){
        if(env->goal_locations[a].empty()) continue;
        int cr=zone_room_id(env,env->curr_states[a].location);
        int gr=zone_room_id(env,env->goal_locations[a].front().first);
        if(cr==gr) continue;
        int H=g_room_hop[(size_t)cr*nr+gr]; if(H>=(1<<28)) continue;
        int nb=-1;                                   // next room toward the goal
        for(int j=0;j<nr;j++)
            if(g_room_hop[(size_t)cr*nr+j]==1 && g_room_hop[(size_t)j*nr+gr]==H-1){ nb=j; break; }
        if(nb<0) continue;
        int x=std::min(cr,nb), y=std::max(cr,nb);
        auto it=g_door_idx.find((long long)x*nr+y); if(it==g_door_idx.end()) continue;
        int e=it->second; signed char d=(cr==x)?0:1;
        (d==0?dem0:dem1)[e]++; ag_edge[a]=e; ag_dir[a]=d;
    }
    // 2. update each contended door's light. SCHEDULER must read system_timestep
    // (env->curr_timestep is planner-internal scratch, stale 0 when scheduler runs).
    const int ts=env->system_timestep;
    // ADAPTIVE green (LORR_DOORSEM_ADAPT): hold green until the OTHER side has more
    // waiting than this (still-draining) side -> serve the bigger queue, bounded by
    // [green, maxgreen] so a steady stream can't starve the other side.
    // doorsem_adapt is file-scope: the SHORT-regime gate in plan_impl sets it.
    const int adapt    = doorsem_adapt;
    static int maxgreen= []{ const char* v=getenv("LORR_DOORSEM_MAXGREEN"); return v?atoi(v):48; }();
    for(int e=0;e<E;e++){
        int cur=g_door_dir[e], cd=(cur==0?dem0:dem1)[e], od=(cur==0?dem1:dem0)[e];
        if(cd==0 && od==0) continue;                 // idle
        if(cd==0 || od==0){                          // one-way -> point light at it, no holds
            if(od>0 && cd==0){ g_door_dir[e]=(signed char)(cur^1); g_door_flip_ts[e]=ts; }
            continue;
        }
        const int elapsed = ts - g_door_flip_ts[e];
        bool flip;
        if(adapt)
            flip = (elapsed >= doorsem_green && od > cd) || elapsed >= maxgreen;
        else
            flip = elapsed >= doorsem_green;
        if(flip){ g_door_dir[e]=(signed char)(cur^1); g_door_flip_ts[e]=ts; }
    }
    // 3. hold against-direction crossers, EXCEPT committed crossers (<=1 cell from
    //    the door) so the mouth is never frozen. Hold only within the staging band.
    static int stage = []{ const char* v=getenv("LORR_DOORSEM_STAGE"); return v?atoi(v):5; }();
    auto door_dist=[&](int a,int e)->int{
        int r=env->curr_states[a].location/env->cols, c=env->curr_states[a].location%env->cols;
        int best=1<<29;
        for(int dc:g_door_cells[e]){ int dr=dc/env->cols, kc=dc%env->cols;
            int d=std::abs(dr-r)+std::abs(kc-c); if(d<best) best=d; }
        return best; };
    int held=0;
    for(int a=0;a<n;a++){
        int e=ag_edge[a]; if(e<0) continue;
        if(!(dem0[e]>0 && dem1[e]>0)) continue;            // only contended doors hold
        if(ag_dir[a]==g_door_dir[e]) continue;             // with-green -> flow
        int d=door_dist(a,e);
        if(d<2 || d>stage) continue;  // committed crosser (d<=1) flows; far (d>stage) keeps approaching
        env->goal_locations[a].clear(); held++;            // against-green in the band -> wait in room
    }
    if(getenv("LORR_DOORSEM_LOG")){
        for(int e=0;e<E;e++) if(dem0[e]>0 && dem1[e]>0)
            std::fprintf(stderr,"[doorsem t%d] rooms %d<->%d dir=%d dem=%d/%d\n",
                ts,g_door_edge[e].first,g_door_edge[e].second,g_door_dir[e],dem0[e],dem1[e]);
        std::fprintf(stderr,"[doorsem t%d] held=%d\n",ts,held);
    }
}

// Doorways crossed by the deadhead leg (agent start room -> pickup room) on the
// room-tree path = g_room_hop. 0 if the graph isn't built yet or same room.
static int room_door_hops(SharedEnvironment* env, int a_loc, int pickup_loc){
    if(g_nrooms<=0 || g_room_hop.empty()) return 0;
    const int nr=g_nrooms;
    int ar=zone_room_id(env,a_loc), pr=zone_room_id(env,pickup_loc);
    int hops=g_room_hop[(size_t)ar*nr+pr];
    return (hops>0 && hops<(1<<28)) ? hops : 0;
}

// Latched TRIP-DISTANCE regime for the room map. The eval gives room-A (short
// trips) and room-B (long trips) on the SAME map; they want OPPOSITE door levers:
//   SHORT -> door semaphore ON (the light bites only contraflow pinches: + tput)
//   LONG  -> door semaphore OFF (every door is bidirectional, the light over-
//            throttles). Discriminate by mean errand->errand Manhattan over the
//            task pool, latched once the pool is populated. LORR_ROOM_MAXTRIP gate.
static int g_room_regime = -1;   // -1 unknown, 0 long, 1 short
int room_trip_regime(SharedEnvironment* env){
    if(g_room_regime>=0) return g_room_regime;
    // maxtrip=32 separates eval room-A (short tasks, mean errand-errand ~21-26; farm
    // short32 proxy 21.1) from room-B (long tasks ~42; farm room_200 proxy 42.4). The
    // DOORPEN win is +9.5% on room-A short trips; on room-B long trips it is ~neutral-
    // to-slightly-negative (every task crosses many doors regardless), so gate it off.
    static int maxtrip = []{ const char* v=getenv("LORR_ROOM_MAXTRIP"); return v?atoi(v):32; }();
    long long sum=0; int cnt=0;
    for(auto& kv: env->task_pool){
        const auto& L=kv.second.locations;
        if(L.size()<2) continue;
        int a=L[0], b=L[1];
        sum += std::abs(a/env->cols-b/env->cols)+std::abs(a%env->cols-b%env->cols);
        if(++cnt>=200) break;
    }
    if(cnt<20) return -1;                          // pool not ready -> don't latch yet
    double avg=(double)sum/cnt;
    g_room_regime = (avg < maxtrip) ? 1 : 0;
    if(getenv("LORR_DOORSEM_LOG"))
        std::fprintf(stderr,"[room regime] avg_trip=%.1f -> %s\n", avg, g_room_regime?"SHORT":"LONG");
    return g_room_regime;
}

static inline bool narrow_active()
{
    return (narrow_pen > 0 || narrow_cap > 0) && BlockOracle::apsp_ready();
}

// Physical-occupancy load: how many agents are CURRENTLY located in each narrow
// node, straight from curr_states. Unlike booked routes this is low early (fleet
// spread out and moving) and rises only where bodies actually pile up — so an
// overflow penalty built on it stays out of the way until congestion is real.
static void narrow_build_occupancy(SharedEnvironment* env)
{
    std::fill(g_narrow_load.begin(), g_narrow_load.end(), 0);
    const int total = static_cast<int>(env->curr_states.size());
    for (int a = 0; a < total; a++) {
        const int nd = BlockOracle::node_of_cell(env->curr_states[a].location);
        if (nd >= 0 && nd < (int)g_narrow_load.size() &&
            BlockOracle::node_width(nd) <= narrow_T)
            g_narrow_load[nd]++;
    }
}

// Frank-Wolfe CONTRAFLOW load (src=2): the planner's OWN two-way-congestion
// measurement (Chen et al. 2024 GPsvc; tfog_search.cpp:111). Each narrow node
// takes the PEAK contraflow f[v->nbr]*f[nbr->v] among its cells — the exact
// term that explodes when opposing guide flows collide on a 1-2-wide corridor.
// Directional (a busy one-way corridor scores ~0) and live (recomputed each
// plan), so it fixes BOTH the aggregation and the timing the static proxy got
// wrong; and it's the same currency the planner optimises, so it extends FW's
// objective up to the assignment step instead of fighting it.
static void narrow_build_fwflow(SharedEnvironment* env)
{
    std::fill(g_narrow_load.begin(), g_narrow_load.end(), 0);
    const int ncell = static_cast<int>(env->map.size());
    for (int cell = 0; cell < ncell; cell++) {
        if (env->map[cell] != 0) continue;
        const int nd = BlockOracle::node_of_cell(cell);
        if (nd < 0 || nd >= (int)g_narrow_load.size()) continue;
        if (BlockOracle::node_width(nd) > narrow_T) continue;
        const int cf = TFOG::cell_contraflow(cell);
        if (cf > g_narrow_load[nd]) g_narrow_load[nd] = cf;  // peak = worst link
    }
}

// STUCK load (src=4): "crowded AND not draining". Each round we diff every
// agent's location against last round and grow a per-agent stationary counter
// (reset the moment it moves). A narrow node's load = how many agents sitting in
// it have been stationary for >= narrow_stuckS rounds. A busy but FLOWING
// corridor scores ~0 (its agents keep moving, counters reset); only a genuinely
// frozen pile registers — which is exactly the jam we must stop feeding. This is
// the signal occupancy/contraflow lacked: it sees movement, not just presence.
static void narrow_build_stuck(SharedEnvironment* env)
{
    std::fill(g_narrow_load.begin(), g_narrow_load.end(), 0);
    const int total = static_cast<int>(env->curr_states.size());
    if ((int)g_prev_loc.size() != total) {
        g_prev_loc.assign(total, -1);
        g_stuck_rounds.assign(total, 0);
    }
    for (int a = 0; a < total; a++) {
        const int loc = env->curr_states[a].location;
        if (loc == g_prev_loc[a]) g_stuck_rounds[a]++;
        else                      g_stuck_rounds[a] = 0;
        g_prev_loc[a] = loc;
        if (g_stuck_rounds[a] < narrow_stuckS) continue;   // still draining
        const int nd = BlockOracle::node_of_cell(loc);
        if (nd >= 0 && nd < (int)g_narrow_load.size() &&
            BlockOracle::node_width(nd) <= narrow_T)
            g_narrow_load[nd]++;
    }
    // Region closure latch (hysteresis): a node with >=narrow_close stuck agents
    // is CLOSED and stays closed until it drains below the clear threshold, so a
    // chokepoint flickering around the threshold doesn't reopen mid-jam.
    if (narrow_close > 0) {
        const int clr = narrow_close_clr > 0 ? narrow_close_clr
                                             : std::max(1, narrow_close / 2);
        if ((int)g_node_closed.size() != (int)g_narrow_load.size())
            g_node_closed.assign(g_narrow_load.size(), 0);
        for (int nd = 0; nd < (int)g_narrow_load.size(); nd++) {
            if (g_narrow_load[nd] >= narrow_close)      g_node_closed[nd] = 1;
            else if (g_narrow_load[nd] <  clr)          g_node_closed[nd] = 0;
        }
    }
}

// Count free cells per oracle node (once). Lets density normalize occupancy by
// the actual size of each (variable-size) block-component node.
static void ensure_node_cells(SharedEnvironment* env)
{
    if (!g_node_cells.empty()) return;
    g_node_cells.assign(BlockOracle::num_nodes(), 0);
    const int ncell = static_cast<int>(env->map.size());
    for (int c = 0; c < ncell; c++) {
        if (env->map[c] != 0) continue;
        const int nd = BlockOracle::node_of_cell(c);
        if (nd >= 0 && nd < (int)g_node_cells.size()) g_node_cells[nd]++;
    }
}

// Density load (src=5): agents currently in each node, NO width filter. Open
// blocks register too — exactly what iron needs (the clutch sits in open space).
static void narrow_build_density(SharedEnvironment* env)
{
    ensure_node_cells(env);
    std::fill(g_narrow_load.begin(), g_narrow_load.end(), 0);
    const int total = static_cast<int>(env->curr_states.size());
    for (int a = 0; a < total; a++) {
        const int nd = BlockOracle::node_of_cell(env->curr_states[a].location);
        if (nd >= 0 && nd < (int)g_narrow_load.size()) g_narrow_load[nd]++;
    }
}

// Walk an agent's full remaining route (curr loc -> remaining errands) over the
// component graph and add `delta` to the load of every NARROW node it crosses.
static void narrow_route_load(SharedEnvironment* env, int agent_id, int task_id,
                              int delta, std::vector<int>& buf)
{
    if (g_narrow_load.empty()) return;
    int from = env->curr_states[agent_id].location;
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end()) return;
    const auto& locs = it->second.locations;
    int start = it->second.idx_next_loc; if (start < 0) start = 0;
    for (int i = start; i < (int)locs.size(); i++) {
        if (BlockOracle::route_nodes(from, locs[i], buf) >= 0)
            for (int nd : buf)
                if (BlockOracle::node_width(nd) <= narrow_T &&
                    nd < (int)g_narrow_load.size())
                    g_narrow_load[nd] += delta;
        from = locs[i];
    }
}

// Trace a cell-level route start->goal by greedy descent on the obstacle-aware
// oracle distance (won't wander into dead-end nooks). Approximate but corridor-
// faithful on orz (forced 1-2-wide passages). Bounded by `cap` steps; avoids
// immediate backtracking. Used only by the pure-FW cell-route penalty (src=3).
static bool trace_cells(SharedEnvironment* env, int start, int goal,
                        std::vector<int>& out, int cap)
{
    out.clear();
    const int cols = env->cols, rows = env->rows;
    const int dr[4] = {0, 1, 0, -1}, dc[4] = {1, 0, -1, 0};
    int cur = start, prev = -1;
    out.push_back(cur);
    for (int step = 0; step < cap && cur != goal; step++) {
        const int rr = cur / cols, cc = cur % cols;
        int best = -1, besth = INT_MAX, bestfb = -1, bestfbh = INT_MAX;
        for (int k = 0; k < 4; k++) {
            const int nr = rr + dr[k], nc = cc + dc[k];
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
            const int nb = nr * cols + nc;
            if (env->map[nb] != 0) continue;       // obstacle
            bool reach = true;
            const int h = BlockOracle::h_direct(nb, goal, reach);
            if (!reach) continue;
            if (nb == prev) { if (h < bestfbh) { bestfbh = h; bestfb = nb; } continue; }
            if (h < besth) { besth = h; best = nb; }
        }
        if (best < 0) best = bestfb;                // only backtrack if forced
        if (best < 0) return false;                 // dead end
        prev = cur; cur = best; out.push_back(cur);
    }
    return cur == goal;
}

// Pure-FW cell-route penalty (src=3): trace the candidate's actual route and sum
// the OPPOSING FW flow it would fight head-on at each step (Chen2024 contraflow,
// directional, self-selecting — no width filter, no block-nodes). Reads last
// round's live flow field via TFOG.
static long long narrow_cellroute_penalty(SharedEnvironment* env, int agent_id,
                                          int task_id, std::vector<int>& cbuf,
                                          bool* blocked)
{
    if (blocked) *blocked = false;
    long long pen = 0;
    int from = env->curr_states[agent_id].location;
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end()) return 0;
    const auto& locs = it->second.locations;
    int start = it->second.idx_next_loc; if (start < 0) start = 0;
    for (int i = start; i < (int)locs.size(); i++) {
        // near-field trace (partial path OK): the contention the agent would hit
        // entering its route is what matters for throttling; far pinches get
        // re-evaluated as it approaches. Bounded for the per-round budget.
        trace_cells(env, from, locs[i], cbuf, 96);
        for (size_t j = 1; j < cbuf.size(); j++) {
            const int opp = TFOG::opposing_flow(cbuf[j - 1], cbuf[j]);
            if (opp <= 0) continue;
            if (narrow_cap > 0 && opp >= narrow_cap && blocked) *blocked = true;
            pen += (long long)narrow_pen *
                   (narrow_p >= 2 ? (long long)opp * opp : opp);
        }
        from = locs[i];
    }
    return pen;
}

// Congestion penalty (cells) a candidate route would incur given current load.
// Sets *blocked if any narrow node on the route is at/over the sharp cap.
static long long narrow_route_penalty(SharedEnvironment* env, int agent_id,
                                      int task_id, std::vector<int>& buf,
                                      bool* blocked)
{
    if (narrow_src == 3)
        return narrow_cellroute_penalty(env, agent_id, task_id, buf, blocked);
    if (blocked) *blocked = false;
    if (g_narrow_load.empty()) return 0;
    long long pen = 0;
    int from = env->curr_states[agent_id].location;
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end()) return 0;
    const auto& locs = it->second.locations;
    int start = it->second.idx_next_loc; if (start < 0) start = 0;
    for (int i = start; i < (int)locs.size(); i++) {
        if (BlockOracle::route_nodes(from, locs[i], buf) >= 0) {
            // src=5: density diversion, no width filter. Capacity = dens_pct% of
            // the node's free cells; routes over a saturated open block are taxed.
            if (narrow_src == 5) {
                for (int nd : buf) {
                    if (nd >= (int)g_narrow_load.size()) continue;
                    const int cells = nd < (int)g_node_cells.size() ? g_node_cells[nd] : 0;
                    const int cap = std::max(1, dens_pct * cells / 100);
                    const int load = g_narrow_load[nd];
                    if (narrow_cap > 0 && load >= narrow_cap * cap && blocked)
                        *blocked = true;
                    const int over = load - cap;
                    if (over > 0)
                        pen += (long long)narrow_pen *
                               (narrow_p >= 2 ? (long long)over * over : over);
                }
                from = locs[i];
                continue;
            }
            for (int nd : buf) {
                const int w = BlockOracle::node_width(nd);
                if (w > narrow_T || nd >= (int)g_narrow_load.size()) continue;
                // region closure: route crosses a CLOSED chokepoint -> hard block,
                // no task assigned through it until it drains (the user's mechanism)
                if (narrow_close > 0 && nd < (int)g_node_closed.size() &&
                    g_node_closed[nd] && blocked) {
                    *blocked = true;
                    pen += (long long)narrow_pen * 1000;  // dominate the score too
                }
                const int load = g_narrow_load[nd];
                if (narrow_cap > 0 && load >= narrow_cap * w && blocked)
                    *blocked = true;
                const int over = load - std::max(1, narrow_capk * w);
                if (over > 0)
                    pen += (long long)narrow_pen * (narrow_p >= 2 ? (long long)over * over : over);
            }
        }
        from = locs[i];
    }
    return pen;
}

// Get spatial bucket index for a map location
static int get_bucket(int loc, int cols)
{
    int row = loc / cols;
    int col = loc % cols;
    return (row / band_h) * bucket_cols + (col / band_w);
}

// Get neighboring bucket indices (3x3 neighborhood, expanding to 5x5 if needed)
static void get_nearby_buckets(int bucket, std::vector<int>& result, int radius = 1)
{
    result.clear();
    int br = bucket / bucket_cols;
    int bc = bucket % bucket_cols;
    for (int dr = -radius; dr <= radius; dr++) {
        for (int dc = -radius; dc <= radius; dc++) {
            int nr = br + dr;
            int nc = bc + dc;
            if (nr >= 0 && nr < bucket_rows && nc >= 0 && nc < bucket_cols) {
                result.push_back(nr * bucket_cols + nc);
            }
        }
    }
}

// Hungarian algorithm (Jonker-Volgenant / Kuhn-Munkres)
static std::vector<int> hungarian(const std::vector<std::vector<int>>& cost, int n_agents, int n_tasks)
{
    int n = std::max(n_agents, n_tasks);
    const int INF = 1e9;

    std::vector<int> u(n + 1, 0), v(n + 1, 0);
    std::vector<int> p(n + 1, 0);
    std::vector<int> way(n + 1, 0);

    for (int i = 1; i <= n_agents; i++) {
        p[0] = i;
        int j0 = 0;
        std::vector<int> minv(n + 1, INF);
        std::vector<bool> used(n + 1, false);

        do {
            used[j0] = true;
            int i0 = p[j0], delta = INF, j1 = -1;

            for (int j = 1; j <= n; j++) {
                if (!used[j]) {
                    int cur;
                    if (i0 <= n_agents && j <= n_tasks) {
                        cur = cost[i0 - 1][j - 1] - u[i0] - v[j];
                    } else {
                        cur = INF - u[i0] - v[j];
                    }
                    if (cur < minv[j]) {
                        minv[j] = cur;
                        way[j] = j0;
                    }
                    if (minv[j] < delta) {
                        delta = minv[j];
                        j1 = j;
                    }
                }
            }

            for (int j = 0; j <= n; j++) {
                if (used[j]) {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }

            j0 = j1;
        } while (p[j0] != 0);

        do {
            int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0);
    }

    std::vector<int> assignment(n_agents, -1);
    for (int j = 1; j <= n; j++) {
        if (p[j] > 0 && p[j] <= n_agents && j <= n_tasks) {
            assignment[p[j] - 1] = j - 1;
        }
    }
    return assignment;
}

// Pick the best nearby task for an agent. Expands the bucket radius until at
// least one reachable candidate is found, then (when the narrow penalty is
// active) evaluates the route-load penalty only for the K cheapest-by-distance
// candidates — bounding the expensive APSP route reconstruction to O(K) per
// agent regardless of pool size. The sharp cap re-ranks within those K and
// falls back to the least-bad if all are blocked, so blocking never triggers
// unbounded radius growth or idles an agent that has work nearby.
static int pick_best_task(SharedEnvironment* env, int agent_id,
                          std::unordered_map<int, std::vector<int>>& task_buckets,
                          bool narrow, int& out_cost, int& out_dh,
                          long long& out_score)
{
    struct Cand { int task; int cost; int dh; int pen; };
    static std::vector<int> nearby2;
    static std::vector<Cand> cands;
    cands.clear();
    const int a_loc = env->curr_states[agent_id].location;
    const int a_bucket = get_bucket(a_loc, env->cols);
    // soft specialists keep gathering for g_spec_rings extra rings so a slightly-
    // farther in-class task can out-bid a near out-of-class one (load-balanced).
    const int extra_rings = (spec_on && g_spec_soft > 0) ? g_spec_rings : 0;
    int first_hit = -1;
    for (int radius = 1; radius <= std::max(bucket_rows, bucket_cols); radius++) {
        get_nearby_buckets(a_bucket, nearby2, radius);
        for (int nb : nearby2) {
            auto it = task_buckets.find(nb);
            if (it == task_buckets.end()) continue;
            for (int t_id : it->second) {
                if (pocket_forbidden(env, agent_id, t_id)) continue;  // east-pocket reservation
                if (zone_forbidden(env, agent_id, t_id)) continue;    // A/B/X specialist zoning
                if (spec_forbidden(env, agent_id, t_id)) continue;    // room-set specialists (hard exclusive)
                int dh = INT_MAX;
                int cost = compute_task_cost(env, agent_id, t_id, &dh);
                if (cost == INT_MAX) continue;  // unreachable
                cands.push_back({t_id, cost, dh, spec_penalty(env, agent_id, t_id)});
            }
        }
        if (!cands.empty()) {                       // found candidates at this radius
            if (first_hit < 0) first_hit = radius;
            if (radius >= first_hit + extra_rings) break;
        }
    }
    if (cands.empty()) return -1;

    if (!narrow) {
        int bi = 0;                                 // select by cost+pen; report RAW cost
        for (int i = 1; i < (int)cands.size(); i++)
            if (cands[i].cost + cands[i].pen < cands[bi].cost + cands[bi].pen) bi = i;
        out_cost = cands[bi].cost; out_dh = cands[bi].dh;
        out_score = cands[bi].cost + cands[bi].pen;
        return cands[bi].task;
    }

    // narrow active: evaluate the penalty only on the K cheapest candidates
    static std::vector<int> rbuf2;
    const int K = 6;
    if ((int)cands.size() > K) {
        std::nth_element(cands.begin(), cands.begin() + K, cands.end(),
            [](const Cand& a, const Cand& b) { return a.cost < b.cost; });
        cands.resize(K);
    }
    int best = -1, bcost = 0, bdh = 0;          long long bscore = LLONG_MAX;
    int ubest = -1, ucost = 0, udh = 0;         long long uscore = LLONG_MAX;
    for (const auto& c : cands) {
        bool blocked = false;
        long long sc = (long long)c.cost + c.pen +
                       narrow_route_penalty(env, agent_id, c.task, rbuf2, &blocked);
        if (sc < bscore) { bscore = sc; best = c.task; bcost = c.cost; bdh = c.dh; }
        if (!blocked && sc < uscore) { uscore = sc; ubest = c.task; ucost = c.cost; udh = c.dh; }
    }
    if (ubest >= 0) { out_cost = ucost; out_dh = udh; out_score = uscore; return ubest; }
    dbg_narrow_blocked++;  // every nearby option was over the sharp cap
    // HARD block: all nearby tasks route through a stuck-saturated chokepoint.
    // Don't feed the jam — leave the agent unassigned this round (it stays in
    // free_agents and retries next round, when the node may have drained). The
    // soft path (narrow_hard==0) keeps the old least-bad fallback.
    if (narrow_hard) return -1;
    out_cost = bcost; out_dh = bdh; out_score = bscore;
    return best;
}

// Spatial-bucket sorted greedy: fast, good-quality assignment for large instances
static void spatial_greedy(
    std::vector<int>& proposed_schedule,
    SharedEnvironment* env,
    std::chrono::steady_clock::time_point endtime)
{
    // Build spatial hash of free tasks
    std::unordered_map<int, std::vector<int>> task_buckets;
    for (int t_id : free_tasks) {
        int loc = env->task_pool.at(t_id).locations[0]; // first waypoint
        int bucket = get_bucket(loc, env->cols);
        task_buckets[bucket].push_back(t_id);
    }

    // For each agent, find best task from nearby buckets
    struct Assignment {
        int agent_id;
        int task_id;
        int cost;       // raw makespan (used for tau gating + stats)
        int deadhead;
        long long score; // cost + narrow-corridor congestion penalty
    };
    std::vector<Assignment> candidates;
    candidates.reserve(free_agents.size());

    std::vector<int> nearby;
    std::vector<int> rbuf;              // route-node scratch (narrow penalty)
    std::unordered_set<int> task_taken; // track tasks already assigned

    // Build the narrow-corridor load field from the in-flight fleet: every
    // agent already holding a task books its full remaining route. A free
    // agent's candidate is then penalised for piling onto narrow nodes the
    // working fleet has already booked.
    const bool narrow = narrow_active();
    dbg_narrow_pen_sum = 0; dbg_narrow_blocked = 0;
    if (narrow && narrow_src != 3) {   // src=3 reads TFOG flow live per candidate
        g_narrow_load.assign(BlockOracle::num_nodes(), 0);
        if (narrow_src == 5) {
            // density: agents per open block, no width filter (iron clutch)
            narrow_build_density(env);
        } else if (narrow_src == 4) {
            // "crowded and not draining": stationary-agent pile in narrow nodes
            narrow_build_stuck(env);
        } else if (narrow_src == 2) {
            // Frank-Wolfe flow: the planner's own congestion field (predictive)
            narrow_build_fwflow(env);
        } else if (narrow_src == 1) {
            // physical occupancy: where bodies actually are right now
            narrow_build_occupancy(env);
        } else {
            // booked-route count: every in-flight agent's remaining route
            const int total = static_cast<int>(proposed_schedule.size());
            for (int a = 0; a < total; a++)
                if (proposed_schedule[a] >= 0)
                    narrow_route_load(env, a, proposed_schedule[a], +1, rbuf);
        }
    } else if (!g_narrow_load.empty()) {
        g_narrow_load.clear();
    }

    for (int agent_id : free_agents) {
        if (std::chrono::steady_clock::now() > endtime)
            break;
        int best_cost = INT_MAX, best_dh = INT_MAX;
        long long best_score = LLONG_MAX;
        int best_task = pick_best_task(env, agent_id, task_buckets, narrow,
                                       best_cost, best_dh, best_score);
        if (best_task != -1)
            candidates.push_back({agent_id, best_task, best_cost, best_dh, best_score});
    }

    // Sort by penalty-adjusted score: cheap, uncongested routes first
    std::sort(candidates.begin(), candidates.end(),
        [](const Assignment& a, const Assignment& b) { return a.score < b.score; });

    // Assign greedily from cheapest, but keep matching slack: a match beyond
    // tau is only taken once the agent has starved long enough. Skipped
    // agents simply stay in free_agents for the next round.
    if (agent_starve.size() != proposed_schedule.size())
        agent_starve.assign(proposed_schedule.size(), 0);
    const int total_agents = static_cast<int>(proposed_schedule.size());
    for (const auto& c : candidates) {
        if (active_cap > 0 && total_agents - static_cast<int>(free_agents.size()) >= active_cap)
            break;  // fleet throttle: leave the rest parked this round
        if (task_taken.count(c.task_id)) continue; // task already assigned
        if (proposed_schedule[c.agent_id] != -1) continue; // agent already assigned
        if (c.deadhead > assign_tau && agent_starve[c.agent_id] < starve_rounds) {
            agent_starve[c.agent_id]++;
            continue;
        }

        proposed_schedule[c.agent_id] = c.task_id;
        agent_starve[c.agent_id] = 0;
        dbg_sum_cost += c.cost; dbg_sum_dh += c.deadhead; dbg_assigned++;
        dbg_narrow_pen_sum += (c.score - c.cost);
        task_taken.insert(c.task_id);
        free_agents.erase(c.agent_id);
        free_tasks.erase(c.task_id);
        if (narrow && narrow_src == 0)  // book route so later picks avoid it too
            narrow_route_load(env, c.agent_id, c.task_id, +1, rbuf);
    }

    // Second pass for agents whose preferred task was taken — find next best
    if (!free_agents.empty() && !free_tasks.empty()) {
        // Rebuild buckets with remaining tasks
        task_buckets.clear();
        for (int t_id : free_tasks) {
            int loc = env->task_pool.at(t_id).locations[0];
            int bucket = get_bucket(loc, env->cols);
            task_buckets[bucket].push_back(t_id);
        }

        auto it = free_agents.begin();
        while (it != free_agents.end()) {
            if (std::chrono::steady_clock::now() > endtime) break;
            if (active_cap > 0 &&
                static_cast<int>(proposed_schedule.size()) - static_cast<int>(free_agents.size()) >= active_cap)
                break;

            int agent_id = *it;
            int best_cost = INT_MAX, best_dh = INT_MAX;
            long long best_score = LLONG_MAX;
            int best_task = pick_best_task(env, agent_id, task_buckets, narrow,
                                           best_cost, best_dh, best_score);

            if (best_task != -1 &&
                (best_dh <= assign_tau || agent_starve[agent_id] >= starve_rounds)) {
                proposed_schedule[agent_id] = best_task;
                agent_starve[agent_id] = 0;
                dbg_sum_cost += best_cost; dbg_sum_dh += best_dh; dbg_assigned++;
                dbg_narrow_pen_sum += (best_score - best_cost);
                if (narrow && narrow_src == 0)
                    narrow_route_load(env, agent_id, best_task, +1, rbuf);
                // Remove from bucket
                auto& bvec = task_buckets[get_bucket(env->task_pool.at(best_task).locations[0], env->cols)];
                bvec.erase(std::remove(bvec.begin(), bvec.end(), best_task), bvec.end());
                it = free_agents.erase(it);
                free_tasks.erase(best_task);
            } else {
                // starve counting happens in the first pass only
                ++it;
            }
        }
    }

    // LORR_REMATCH: revisit soft-assigned agents. The system permits
    // reassignment until the task is OPENED (TaskManager.cpp:46 rejects only
    // when idx_next_loc > 0); our scheduler is sticky and never exercises
    // that window. This extends the tau philosophy past the assignment
    // moment: a soft-assigned agent is matched on REMAINING cost exactly
    // like a free one — the incumbent has no sunk value, and geometry gives
    // natural stability (walking toward the task keeps lowering its cost, so
    // swaps fire mainly when a new task reveals nearby). Guards that remain
    // are physical, not preference: (a) manhattan margin — an agent that can
    // reach its first errand this round may open the task mid-swap and the
    // schedule would be rejected; (b) epsilon = turn-around cost — h_direct
    // is orientation-blind and a committed agent faces its target, so a swap
    // must beat ~2 rotations' worth of cells (LORR_REMATCH_EPS, default 4);
    // (c) swap-only, never release to idle; (d) eval budget, rotating start.
    // env->task_pool is deep-copied from TaskManager every round
    // (sync_shared_env), so idx_next_loc is current.
    if (g_rematch_budget < 0) {
        const char* v = std::getenv("LORR_REMATCH");
        g_rematch_budget = v ? std::atoi(v) : 0;
    }
    const int knob_rematch = g_rematch_budget;
    if (knob_rematch && BlockOracle::apsp_ready() && !free_tasks.empty()) {
        // knob value > 1 = evaluation budget; 1 = default 20000 (oracle costs
        // are O(1), ~us each — the real limiter is churn, capped below)
        const int mps = (int)(env->min_planner_communication_time /
                              (env->action_time * env->max_counter)) + 1;
        const int safe_margin = 2 * mps + 2;  // cells; manhattan lower-bounds
                                              // moves, 1 cell per max_counter
        task_buckets.clear();
        for (int t_id : free_tasks) {
            int loc = env->task_pool.at(t_id).locations[0];
            task_buckets[get_bucket(loc, env->cols)].push_back(t_id);
        }
        const int total = static_cast<int>(proposed_schedule.size());
        static int rr_start = 0;
        int budget = knob_rematch > 1 ? knob_rematch : 20000;
        const int max_swaps = 512;
        int swaps = 0;
        for (int k = 0; k < total && budget > 0 && swaps < max_swaps; k++) {
            if (std::chrono::steady_clock::now() > endtime) break;
            const int agent_id = (rr_start + k) % total;
            const int t_cur = proposed_schedule[agent_id];
            if (t_cur < 0) continue;
            auto tit = env->task_pool.find(t_cur);
            if (tit == env->task_pool.end()) continue;
            const Task& tk = tit->second;
            if (tk.idx_next_loc != 0) continue;  // opened: system-locked
            const int a_loc = env->curr_states[agent_id].location;
            const int f_loc = tk.locations[0];
            const int man = std::abs(a_loc / env->cols - f_loc / env->cols) +
                            std::abs(a_loc % env->cols - f_loc % env->cols);
            if (man <= safe_margin) continue;
            const int incumbent = compute_task_cost(env, agent_id, t_cur);
            if (incumbent == INT_MAX) continue;
            int best_task = -1, best_cost = INT_MAX;
            const int a_bucket = get_bucket(a_loc, env->cols);
            for (int radius = 1; radius <= 2; radius++) {  // local search only
                get_nearby_buckets(a_bucket, nearby, radius);
                for (int nb : nearby) {
                    auto bit = task_buckets.find(nb);
                    if (bit == task_buckets.end()) continue;
                    for (int t_id : bit->second) {
                        if (--budget < 0) break;
                        if (pocket_forbidden(env, agent_id, t_id)) continue;  // east-pocket reservation
                        const int cost = compute_task_cost(env, agent_id, t_id);
                        if (cost < best_cost) { best_cost = cost; best_task = t_id; }
                    }
                }
                if (best_task != -1) break;
            }
            static int eps = -1;
            if (eps < 0) {
                const char* v = std::getenv("LORR_REMATCH_EPS");
                eps = v ? std::atoi(v) : 4;
            }
            if (best_task != -1 && best_cost + eps < incumbent) {
                proposed_schedule[agent_id] = best_task;
                free_tasks.erase(best_task);
                free_tasks.insert(t_cur);
                auto& bvec = task_buckets[get_bucket(
                    env->task_pool.at(best_task).locations[0], env->cols)];
                bvec.erase(std::remove(bvec.begin(), bvec.end(), best_task),
                           bvec.end());
                task_buckets[get_bucket(f_loc, env->cols)].push_back(t_cur);
                swaps++;
            }
        }
        rr_start = (rr_start + 9973) % std::max(total, 1);

        // Task-centric repair: the event that breaks matching optimality is
        // a TASK ARRIVAL — a task spawning next to an agent mid-haul should
        // steal that agent immediately, however long its current trip. The
        // rotating agent sweep above only reconsiders each agent every ~N/
        // budget rounds and misses exactly that moment. New tasks are few
        // (~completions per round), so scanning agents NEAR each one is
        // near-free and has no coverage gap.
        int steals = 0;
        if (!env->new_tasks.empty()) {
            // spatial index of agents (location bucket -> agent ids)
            std::unordered_map<int, std::vector<int>> agent_buckets;
            for (int a = 0; a < total; a++)
                agent_buckets[get_bucket(env->curr_states[a].location,
                                         env->cols)].push_back(a);
            for (int t_id : env->new_tasks) {
                if (!free_tasks.count(t_id)) continue;  // taken in main pass
                auto tit = env->task_pool.find(t_id);
                if (tit == env->task_pool.end()) continue;
                const int t_loc = tit->second.locations[0];
                const int t_bucket = get_bucket(t_loc, env->cols);
                int best_a = -1, best_gain = 0, best_cost = INT_MAX;
                bool best_free = false;
                for (int radius = 1; radius <= 2 && best_a < 0; radius++) {
                    get_nearby_buckets(t_bucket, nearby, radius);
                    for (int nb : nearby) {
                        auto ait = agent_buckets.find(nb);
                        if (ait == agent_buckets.end()) continue;
                        for (int a : ait->second) {
                            if (pocket_forbidden(env, a, t_id)) continue;  // east-pocket reservation
                            const int t_cur = proposed_schedule[a];
                            int dh = INT_MAX;
                            const int cost =
                                compute_task_cost(env, a, t_id, &dh);
                            if (cost == INT_MAX) continue;
                            if (t_cur < 0) {
                                // free (tau-skipped) agent: a task this close
                                // passes any sane gate
                                if (free_agents.count(a) && dh <= assign_tau &&
                                    cost < best_cost) {
                                    best_a = a; best_cost = cost;
                                    best_free = true; best_gain = 0;
                                }
                                continue;
                            }
                            auto cit = env->task_pool.find(t_cur);
                            if (cit == env->task_pool.end()) continue;
                            if (cit->second.idx_next_loc != 0) continue;
                            const int c_loc = cit->second.locations[0];
                            const int a_loc = env->curr_states[a].location;
                            const int man =
                                std::abs(a_loc / env->cols - c_loc / env->cols) +
                                std::abs(a_loc % env->cols - c_loc % env->cols);
                            const int mps =
                                (int)(env->min_planner_communication_time /
                                      (env->action_time * env->max_counter)) + 1;
                            if (man <= 2 * mps + 2) continue;  // opening race
                            const int incumbent =
                                compute_task_cost(env, a, t_cur);
                            const int gain = incumbent - cost;
                            if (gain > best_gain ||
                                (gain == best_gain && cost < best_cost)) {
                                best_a = a; best_gain = gain;
                                best_cost = cost; best_free = false;
                            }
                        }
                    }
                }
                static int eps2 = -1;
                if (eps2 < 0) {
                    const char* v = std::getenv("LORR_REMATCH_EPS");
                    eps2 = v ? std::atoi(v) : 4;
                }
                if (best_a < 0) continue;
                if (best_free) {
                    if (active_cap > 0 &&
                        total - static_cast<int>(free_agents.size()) >=
                            active_cap)
                        continue;  // throttle holds
                    proposed_schedule[best_a] = t_id;
                    agent_starve[best_a] = 0;
                    free_agents.erase(best_a);
                    free_tasks.erase(t_id);
                    steals++;
                } else if (best_gain > eps2) {
                    const int old_t = proposed_schedule[best_a];
                    proposed_schedule[best_a] = t_id;
                    free_tasks.erase(t_id);
                    free_tasks.insert(old_t);
                    steals++;
                }
            }
        }
        if (getenv("SCHED_TIMING") && (swaps || steals))
            fprintf(stderr, "[rematch] swaps=%d steals=%d budget_left=%d\n",
                    swaps, steals, budget);
    }
}

// LORR_NOOP=1 (per-map config): single-map eval isolation. The scheduler assigns
// nothing and MAPFPlanner returns all-wait, so a non-target map scores 0 and
// finishes near-instantly — an eval sub then reads ONE map in ~its own runtime
// (iron ~2h) instead of the full ~5.5h. Default 0 (default.json); a *-only sub
// branch sets 1 in every map json except the target's. Track-independent.
bool noop_mode(SharedEnvironment* env)
{
    static int cached = -1;
    if (cached < 0) {
        int traversable = 0;
        for (int v : env->map) if (v == 0) traversable++;
        lever_config::load(env->map_name, env->num_of_agents, traversable, "sched");
        cached = (lever_config::has("LORR_NOOP") &&
                  lever_config::get_int("LORR_NOOP")) ? 1 : 0;
    }
    return cached != 0;
}

void initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    if (noop_mode(env)) return;  // LORR_NOOP: skip ALL preprocessing
    DefaultPlanner::init_heuristics(env);

    // Setup spatial bucket parameters based on map size
    // Target: ~20x20 cells per bucket for good spatial locality
    band_h = std::max(1, env->rows / 15);
    band_w = std::max(1, env->cols / 15);
    bucket_rows = (env->rows + band_h - 1) / band_h;
    bucket_cols = (env->cols + band_w - 1) / band_w;

    // BAKED 2026-06-16 (ship-for-test): iron east-pocket specialists. On the iron
    // map only, reserve the eastern strip behind the 1-wide breach to 2% of agents
    // so the other 98% never get an east task and never cross the breach — the one
    // mechanism that REDUCES the clot (−32% @10k at 5%) rather than relocating it
    // (the one-way gate just moved the pile to its boundary / the far wall). Iron-
    // gated by exact geometry so no other map is affected; env LORR_SCHED_POCKET overrides.
    // Pocket reservation OFF by default. The fixed directional one-way (one-way-aware
    // node formation in block_oracle) is THE iron lever: +28% @60k farm. The pocket
    // specialist reservation REGRESSES on top of it (47.6k->42.2k, -11%; it benches
    // ~20% of the fleet). Kept available via env LORR_SCHED_POCKET for experiments.
    // (superseded the old baked pocket_pct=2.)

    // All scheduler levers come from config/maps/<map>.json. This is the SCHEDULING
    // track resolution (orz cap 0.40N, room zone+xpark33+0.60N, rand/maze 0.75N, orz
    // closure 4/1/1/6). On COMBINED, our MAPFPlanner::initialize runs AFTER this and
    // re-loads the combined-track config + re-applies (overriding to 0.30N / the room
    // semaphore stack). The two-phase override replaces the old reset dance. env wins.
    int traversable = 0;
    for (int v : env->map) if (v == 0) traversable++;
    lever_config::load(env->map_name, env->num_of_agents, traversable, "sched");
    apply_config();

    // STRUCTURAL (not a tunable lever): the orz stuck-region closure needs the
    // block-component oracle. The SCHEDULING track runs the stock planner (no oracle),
    // so bootstrap it here for the orz "HUGE sub-2M corridor mesh" band. Idempotent:
    // BlockOracle::build early-returns if MAPFPlanner already built it (COMBINED).
    const long long area = static_cast<long long>(env->rows) * env->cols;
    if (area > 200000 && area < 2000000 && env->num_of_agents > 2000
        && !BlockOracle::apsp_ready()) {
        BlockOracle::build(env->map, env->rows, env->cols, 4);
        BlockOracle::build_apsp();
        BlockOracle::mark_widths(env->map);
    }

    // Room map: arm the per-round DOORPEN trip-regime switch in plan_impl (both
    // tracks; the zone/xpark/cap levers themselves come from config/maps).
    if (area <= 5000 && is_room_tree(env))
        g_room_active = true;
}

static void plan_impl(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env)
{
    typedef std::chrono::steady_clock::time_point TimePoint;
    TimePoint endtime = std::chrono::steady_clock::now() + std::chrono::milliseconds(time_limit);

    // tau gating exists only where the O(1) oracle makes pool-draining
    // possible (huge maps) AND the instance reveals no natural task buffer
    // (numTasksReveal ~ 1.0, inferred from the round-1 pool: iron 1.0 vs
    // orz 1.5 — orz keeps a 900-task surplus on its own and gating there
    // only adds idling). Computed lazily because the planner builds the
    // oracle after our initialize.
    static bool tau_decided = false;
    if (!tau_decided && BlockOracle::apsp_ready()) {
        tau_decided = true;
        // task_pool holds every revealed unfinished task (assigned or not);
        // at round 1 its size is exactly numTasksReveal * teamSize
        const double reveal_ratio =
            static_cast<double>(env->task_pool.size()) /
            std::max(env->num_of_agents, 1);
        if (reveal_ratio < 1.15) {
            int traversable = 0;
            for (int v : env->map) if (v == 0) traversable++;
            assign_tau = static_cast<int>(
                tau_k * std::sqrt(static_cast<double>(std::max(traversable, 1)) /
                                  std::max(env->num_of_agents, 1)));
        }
    }

    // ROOM trip-distance gate. enable_room_defaults / the scheduler-track bootstrap run
    // at init with an empty task_pool, so the SHORT(room-A)-vs-LONG(room-B) DOORPEN
    // decision is made here, per round, once tasks are revealed. SHORT -> door-crossing
    // assignment penalty ON (validated +9.5% on room-A short trips); LONG -> off (room-B
    // crosses many doors per task regardless; DOORPEN is ~neutral-to-slightly-negative).
    // Env-overridable: forcing LORR_ROOM_DOORPEN pins the value and bypasses the gate.
    if (g_room_active) {
        int regime = room_trip_regime(env);   // -1 until the pool is populated
        if (regime >= 0 && !std::getenv("LORR_ROOM_DOORPEN"))
            g_doorpen = (regime == 1) ? 30 : 0;   // SHORT (room-A) -> DOORPEN on; LONG (room-B) -> off
        // Door-sem auto-enable, SHORT regime only (2026-07-02 farm, short32 n>=2:
        // doorpen ~750 -> +doorsem+adapt {767,792} -> +ensemble {823,800} = +22%
        // over baseline; on LONG trips the light throttles every crossing and
        // regresses room-B ~40%, hence the regime gate). Env LORR_DOORSEM pins.
        if (regime >= 0 && !std::getenv("LORR_DOORSEM")){
            doorsem_on = (regime == 1) ? 1 : 0;
            if (!std::getenv("LORR_DOORSEM_ADAPT")) doorsem_adapt = (regime == 1) ? 1 : 0;
        }
    }

    // Track free agents and tasks across timesteps
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    if (free_agents.empty() || free_tasks.empty())
        return;

    // At the activation cap nothing can be assigned this round — return the
    // slice instead of re-evaluating thousands of parked agents (observed:
    // 200 ms/round for <=21 assignments; the planner gets the time back).
    if (active_cap > 0 &&
        static_cast<int>(proposed_schedule.size()) -
        static_cast<int>(free_agents.size()) >= active_cap)
        return;

    int na = (int)free_agents.size();
    int nt = (int)free_tasks.size();

    // Specialist zoning (LORR_ZONE_G): load the real partition + freeze per-agent
    // home roles BEFORE either assignment path, so the >400 spatial greedy (orz)
    // honours zones too — not just the <=400 Hungarian path (room). No-op unless
    // LORR_ZONE_G>0.
    load_zone_file(env);
    zone_capture_home(env);
    spec_load(env);        // room-set specialists (LORR_SPEC): per-cell rooms + quotas
    spec_assign(env);      // freeze per-agent class; no-op unless LORR_SPEC>0

    // For small instances: use Hungarian (optimal assignment)
    if (na <= 400 && nt <= 400) {
        update_room_occ(env);   // live per-room occupancy for LORR_ROOM_WIP cap
        zone_capture_home(env);  // freeze per-agent home zone for LORR_ZONE_G
        std::vector<int> agents_vec(free_agents.begin(), free_agents.end());
        std::vector<int> tasks_vec(free_tasks.begin(), free_tasks.end());

        std::vector<std::vector<int>> cost_matrix(na, std::vector<int>(nt, 0));

        // PARTIAL-HUNGARIAN timeout handling (ported from sched-v6, eval-
        // proven): a matrix build that outgrows the slice used to discard
        // everything and fall to greedy with zero time left — on a slow box
        // that repeats every round into a permanent zero-assignment livelock
        // (proven at -t500 room-B: 0/300 tasks in 10k ticks). Build rows to
        // the deadline, run the Hungarian on the finished prefix; rotate row
        // order per round so tail agents can't starve. Full-budget rounds
        // are byte-identical.
        static long long ph_round = 0;
        ph_round++;
        if (na > 1)
            std::rotate(agents_vec.begin(),
                        agents_vec.begin() + (int)(ph_round % na),
                        agents_vec.end());
        int nrows = na;
        bool timed_out = false;
        for (int i = 0; i < na && !timed_out; i++) {
            for (int j = 0; j < nt; j++) {
                if (j % 50 == 0 && std::chrono::steady_clock::now() > endtime) {
                    timed_out = true;
                    nrows = i;   // row i is partial — exclude it
                    break;
                }
                // clamp unreachable to a large finite cost (Hungarian arithmetic)
                long long base = (long long)compute_task_cost(env, agents_vec[i], tasks_vec[j])
                                 + room_wip_penalty(env, tasks_vec[j]);
                if (zone_forbidden(env, agents_vec[i], tasks_vec[j]))
                    base = 100000000LL;   // wrong zone-class: unreachable to Hungarian
                if (pocket_forbidden(env, agents_vec[i], tasks_vec[j]))
                    base = 100000000LL;   // east-pocket reservation (was MISSING here:
                                          // non-specialists leaked pocket tasks via Hungarian)
                cost_matrix[i][j] = std::min(base, 100000000LL);
            }
        }

        if (nrows >= 1) {
            if (nrows < na)
                cost_matrix.resize(nrows);   // drop unbuilt/partial rows
            std::vector<int> assignment = hungarian(cost_matrix, nrows, nt);
            for (int i = 0; i < nrows; i++) {
                if (assignment[i] >= 0 && assignment[i] < nt) {
                    int agent_id = agents_vec[i];
                    int task_id = tasks_vec[assignment[i]];
                    // HARD zoning: never take a wrong-class task — leave idle this
                    // round (Hungarian only paired it because the role's pool was dry).
                    if (zone_forbidden(env, agent_id, task_id)) continue;
                    if (pocket_forbidden(env, agent_id, task_id)) continue;  // east-pocket reservation
                    proposed_schedule[agent_id] = task_id;
                    free_agents.erase(agent_id);
                    free_tasks.erase(task_id);
                }
            }
            if (!timed_out)
                return;
            // partial round: unmatched agents fall through to greedy with
            // whatever slice remains (usually ~none — progress was made above)
        }
        // Fall through to spatial greedy on timeout
    }

    // For large instances: spatial-bucket sorted greedy
    spatial_greedy(proposed_schedule, env, endtime);
}

static std::vector<int> g_free_task_cells;

const std::vector<int>& free_task_first_errands() { return g_free_task_cells; }


void plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env)
{
    if (noop_mode(env)) return;  // LORR_NOOP: assign nothing (map scores 0)
    static int round_no = 0;
    round_no++;
    const bool timing = std::getenv("SCHED_TIMING") != nullptr;
    const auto t0 = std::chrono::steady_clock::now();
    dbg_sum_cost = 0; dbg_sum_dh = 0; dbg_assigned = 0;
    plan_impl(time_limit, proposed_schedule, env);
    g_free_task_cells.clear();
    for (int t_id : free_tasks)
        g_free_task_cells.push_back(env->task_pool.at(t_id).locations[0]);
    const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();
    if (timing && round_no % 10 == 0) {
        std::fprintf(stderr, "[sched r%d] %.1f ms (limit %d) cap=%d free_agents_left=%zu free_tasks=%zu assigned=%d mean_est=%lld mean_dh=%lld narrow pen/cap/T/capk/src/p=%d/%d/%d/%d/%d/%d stuckS/hard/close=%d/%d/%d pen_sum=%lld blocked=%d closed_nodes=%d\n",
                     round_no, ms, time_limit, active_cap, free_agents.size(), free_tasks.size(),
                     dbg_assigned,
                     dbg_assigned ? dbg_sum_cost / dbg_assigned : 0,
                     dbg_assigned ? dbg_sum_dh / dbg_assigned : 0,
                     narrow_pen, narrow_cap, narrow_T, narrow_capk, narrow_src, narrow_p,
                     narrow_stuckS, narrow_hard, narrow_close,
                     dbg_narrow_pen_sum, dbg_narrow_blocked,
                     (int)std::count(g_node_closed.begin(), g_node_closed.end(), (char)1));
    }
    // LORR_SCHED_LOG=<path> -> per-round CSV for utils/analyze_run.py.
    // free_tasks = pooled (revealed-but-unassigned) tasks; mean_dh = mean
    // deadhead of the matches made this round. Eval-safe: unset = no-op.
    static const char* sched_log = std::getenv("LORR_SCHED_LOG");
    if (sched_log) {
        static FILE* sf = std::fopen(sched_log, "w");
        if (sf) {
            if (round_no == 1)
                std::fprintf(sf, "round,timestep,sched_ms,limit,active_cap,free_agents_left,free_tasks_pooled,assigned,mean_est,mean_dh\n");
            std::fprintf(sf, "%d,%d,%.2f,%d,%d,%zu,%zu,%d,%lld,%lld\n",
                         round_no, env->curr_timestep, ms, time_limit, active_cap,
                         free_agents.size(), free_tasks.size(), dbg_assigned,
                         dbg_assigned ? dbg_sum_cost / dbg_assigned : 0LL,
                         dbg_assigned ? dbg_sum_dh / dbg_assigned : 0LL);
            std::fflush(sf);
        }
    }
}

} // namespace MyScheduler

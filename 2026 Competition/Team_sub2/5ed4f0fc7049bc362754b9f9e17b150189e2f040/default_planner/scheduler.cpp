// Task scheduler — spatial-grid screening + min-cost matching.
//
// Diagnostic: the contest result (a11ce20: 5.066 → 4.78) demonstrated that
// our previous sparse top-K matching, while theoretically sound, regressed
// on dense contest instances. The root cause wasn't the matching algorithm
// — it was that at 10000-agent scale we can't compute enough of the cost
// matrix in 250ms to do good matching. get_h is ~1µs per call; a 10000 ×
// 50000 cost matrix is 500 seconds. We timed out on a fragment, then the
// "matching" was operating on noise.
//
// This scheduler decouples the two problems:
//   (1) Use Manhattan distance + a coarse spatial grid to cheaply find each
//       agent's top-K spatial-neighbour tasks. Manhattan is ~10ns, and the
//       grid limits us to ~9 buckets per agent. Cost: O(N · K_local) which
//       fits in budget at any N.
//   (2) Use get_h only on those top-K candidates to get accurate costs.
//       Cost: O(N · K) which also fits.
//   (3) Run sparse min-cost matching on the accurate-cost edge list.
//
// Mathematically: instead of trying to match within a 10000 × 50000 cost
// matrix we can't afford to compute, we match within a 10000 × K matrix
// where K is bounded and the entries are accurate.
//
// For small / sparse maps this degenerates gracefully — the spatial grid
// returns most/all tasks within a few buckets and behaviour matches the
// previous min-cost matcher.

#include "scheduler.h"

#include <algorithm>
#include <climits>
#include <cstdlib>
#include <deque>
#include <unordered_map>
#include <vector>

namespace DefaultPlanner{

std::mt19937 mt;
std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

void schedule_initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    mt.seed(0);
    return;
}

namespace {

// Bucket side length in cells. Bigger = fewer buckets, more tasks per
// bucket. Smaller = more buckets, fewer tasks per bucket but more buckets
// to visit. 16 is a reasonable middle for warehouse-scale (140×500 → ~280
// buckets, ~180 tasks/bucket on a 50K-task instance).
// Session 73: BUCKET_SIDE runtime-tunable for sweep, default 16.
static int BUCKET_SIDE = 16;

// Search radius in buckets when looking for spatial neighbours of an
// agent. 1 = 3×3 = 9 buckets. 2 = 5×5 = 25. Tuning lever: bigger gives
// more candidates per agent (better matching at higher cost).
// Session 72: BUCKET_RADIUS runtime-tunable for sweep, default 2.
static int BUCKET_RADIUS = 2;

// Top-K candidates per agent to keep after Manhattan screening.
// Session 70-71: TOP_K runtime tunable. Was constexpr 8 from s1-era.
// Cross-map paired test (6 samples each in same bg session):
//   iron      K=8: 947.7  K=32: 1042.7  +10.0% ✓
//   orz       K=8: 536.2  K=32:  577.3  +7.7%  ✓
//   warehouse K=8: 2225   K=32:  2265   +1.8%  ✓
//   city      K=8: 688.2  K=32:  675.7  -1.8%  REGRESS
//   maze/random/room: noise (room uses schedule_plan_regret, not this).
// Default flipped to 32. city kept at 8 via map-name dispatch below.
static int TOP_K = 32;

inline int manhattan(int loc_a, int loc_b, int cols) {
    int ra = loc_a / cols, ca = loc_a % cols;
    int rb = loc_b / cols, cb = loc_b % cols;
    return std::abs(ra - rb) + std::abs(ca - cb);
}

inline int manhattan_task(int agent_loc, const std::vector<int>& errands, int cols) {
    int dist = 0;
    int c_loc = agent_loc;
    for (int loc : errands) {
        dist += manhattan(c_loc, loc, cols);
        c_loc = loc;
    }
    return dist;
}

inline int task_cost_exact(SharedEnvironment* env, int agent_id, int t_id)
{
    int dist = 0;
    int c_loc = env->curr_states.at(agent_id).location;
    for (int loc : env->task_pool[t_id].locations) {
        dist += DefaultPlanner::get_h(env, c_loc, loc);
        c_loc = loc;
    }
    return dist;
}

struct Edge {
    int cost;
    int agent;
    int task;
};

}  // namespace

// Session 29: Bertsekas auction-based matching as alternative to greedy.
// Tested SCHED_AUCTION=1 on 3 maps:
//   warehouse  3217, 3265, 3200  mean 3227   ~= baseline 3244  noise
//   orz         385,  364,  378  mean 376    vs baseline 393   -4%
//   iron        388,  375,  372  mean 378    vs HEAD 458       -17%  (too slow at 10K agents)
// Auction's bid-iteration overhead matches or loses to greedy on sparse
// top-K=8 edges. The theoretical advantage (better assignment quality)
// doesn't materialise because greedy is already near-optimal when
// candidate sets are spatially local. Code gated behind env var; defaults
// off. Kept for potential future use with smaller agent counts.
static bool sched_use_auction() {
    static int cached = -1;
    if (cached < 0) {
        const char* s = std::getenv("SCHED_AUCTION");
        cached = (s && std::atoi(s) > 0) ? 1 : 0;
    }
    return cached != 0;
}

// Forward declaration of the previous regret-greedy scheduler.
// Kept for per-map dispatch on narrow-corridor maps where the spatial
// scheduler's Manhattan screening is misled by obstacles.
static void schedule_plan_regret(int time_limit, std::vector<int>& proposed_schedule,
                                  SharedEnvironment* env);

// Session 13b: spatial+regret hybrid regressed on orz/iron when get_h
// returned Manhattan only. Session 14 retested with ALT landmarks loaded
// — still regressed iron at -35% (worse than pre-ALT -32%). The issue
// isn't distance accuracy; it's that iron's 8-candidate top-K sets
// overlap heavily across agents, so regret-ordering concentrates
// competition where pure cost-ascending implicitly spreads load. Revert
// to single spatial path on all non-room maps. Landmarks STILL HELP via
// get_h's max(manhattan, landmark_h) — iron +2.5% from that alone.

void schedule_plan(int time_limit, std::vector<int> & proposed_schedule,  SharedEnvironment* env)
{
    // Per-map dispatch. Narrow-corridor maps (room) showed -11% with the
    // spatial scheduler because Manhattan distance + bucketed neighbours
    // mis-rank tasks that look close but require a long detour. Stick
    // with the regret-greedy on those.
    const std::string& mn = env->map_name;
    // Session 77: room now uses spatial path by default. retested after
    // K became per-map tunable: regret mean 193 vs spatial K=32 mean 212
    // (+9.7% over regret). originally room used regret because spatial
    // K=8 + Manhattan-only h regressed; both of those are different now
    // (default K=32, h includes landmark/region when loaded).
    // SCHED_ROOM_REGRET=1 forces the old behaviour for ablation.
    if (mn.find("room") != std::string::npos) {
        bool force_regret = false;
        if (const char* s = std::getenv("SCHED_ROOM_REGRET")) {
            if (std::atoi(s) > 0) force_regret = true;
        }
        if (force_regret) {
            schedule_plan_regret(time_limit, proposed_schedule, env);
            return;
        }
        // fall through to spatial path
    }

    // Session 70/71/75: TOP_K per-map dispatch.
    //   default          K=32 (s71 cross-map win)
    //   city (Boston)    K=8  (only regression at K=32)
    //   iron ("scene")   K=48 (marginal +15 tasks vs K=32; tighter std)
    //   orz / warehouse  K=32 (plateau / peak at 32)
    // env-var override still wins over both.
    static int top_k_inited = 0;
    if (!top_k_inited) {
        top_k_inited = 1;
        if (mn.find("Boston") != std::string::npos ||
            mn.find("bos") != std::string::npos) {
            TOP_K = 8;
        } else if (mn.find("scene") != std::string::npos) {
            TOP_K = 48;
        }
        // Session 79: REVERTED s76 maze=K16 dispatch.
        // local 1500-tick test (6 samples) showed K=16 mean 146.8 with
        // extreme tightness (std 0.75) vs K=32 mean 141.0 (-4%). flipped
        // maze to K=16. but contest evaluation on ef293a7 (K=32 default,
        // before s76 dispatch was added) showed maze-A jumping 0.27 →
        // 0.368 and maze-B 0.519 → 0.602 — combined +0.18 contest score
        // gain at K=32. local test does NOT model contest scenarios.
        // contest is the ground truth — let maze stay at K=32 default.
        if (const char* s = std::getenv("SCHED_TOP_K")) {
            int v = std::atoi(s);
            if (v > 0 && v <= 64) TOP_K = v;
        }
        if (const char* s = std::getenv("SCHED_BUCKET_RADIUS")) {
            int v = std::atoi(s);
            if (v > 0 && v <= 16) BUCKET_RADIUS = v;
        }
        if (const char* s = std::getenv("SCHED_BUCKET_SIDE")) {
            int v = std::atoi(s);
            if (v > 0 && v <= 256) BUCKET_SIDE = v;
        }
    }

    const auto start = std::chrono::steady_clock::now();
    const TimePoint endtime    = start + std::chrono::milliseconds(time_limit);
    const TimePoint phase1_end = start + std::chrono::milliseconds(time_limit / 2);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    const int cols = env->cols;
    const int rows = (int)env->map.size() / cols;
    const int b_cols = (cols + BUCKET_SIDE - 1) / BUCKET_SIDE;
    const int b_rows = (rows + BUCKET_SIDE - 1) / BUCKET_SIDE;
    const int n_buckets = b_rows * b_cols;

    // Phase 0 — build the bucket index of free tasks by their FIRST errand
    // location. (First errand is what the agent moves to first; later
    // errands matter less for the spatial decision.)
    std::vector<std::vector<int>> task_bucket(n_buckets);
    for (int t_id : free_tasks) {
        if (env->task_pool[t_id].locations.empty()) continue;
        int loc = env->task_pool[t_id].locations[0];
        int r = (loc / cols) / BUCKET_SIDE;
        int c = (loc % cols) / BUCKET_SIDE;
        task_bucket[r * b_cols + c].push_back(t_id);
    }

    // Phase 1 — for each free agent, look at its bucket and the (2·BUCKET
    // _RADIUS+1)^2 neighbours; keep the top-K candidates by Manhattan, then
    // refine those K with the exact get_h cost.
    std::vector<Edge> edges;
    edges.reserve(free_agents.size() * TOP_K);

    auto cmp_max = [](const std::pair<int,int>& a, const std::pair<int,int>& b) {
        return a.first < b.first;
    };

    for (int agent : free_agents) {
        if (std::chrono::steady_clock::now() > phase1_end) break;

        int aloc = env->curr_states.at(agent).location;
        int ar = (aloc / cols) / BUCKET_SIDE;
        int ac = (aloc % cols) / BUCKET_SIDE;

        // Max-heap by Manhattan cost; top is worst of current top-K.
        std::vector<std::pair<int,int>> heap;
        heap.reserve(TOP_K);

        // Spiral outward in bucket radius until we have enough candidates
        // or we've exhausted the BUCKET_RADIUS budget. This caps work at
        // (2*BUCKET_RADIUS+1)^2 buckets per agent.
        for (int dr = -BUCKET_RADIUS; dr <= BUCKET_RADIUS; ++dr) {
            int br = ar + dr;
            if (br < 0 || br >= b_rows) continue;
            for (int dc = -BUCKET_RADIUS; dc <= BUCKET_RADIUS; ++dc) {
                int bc = ac + dc;
                if (bc < 0 || bc >= b_cols) continue;
                for (int t_id : task_bucket[br * b_cols + bc]) {
                    int mcost = manhattan_task(
                        aloc, env->task_pool[t_id].locations, cols);
                    if ((int)heap.size() < TOP_K) {
                        heap.push_back({mcost, t_id});
                        std::push_heap(heap.begin(), heap.end(), cmp_max);
                    } else if (mcost < heap.front().first) {
                        std::pop_heap(heap.begin(), heap.end(), cmp_max);
                        heap.back() = {mcost, t_id};
                        std::push_heap(heap.begin(), heap.end(), cmp_max);
                    }
                }
            }
        }

        // Refine the top-K candidates with exact get_h cost. The Manhattan
        // ordering will mostly survive — refinement just corrects for
        // obstacles the agent must route around.
        for (const auto& p : heap) {
            int exact = task_cost_exact(env, agent, p.second);
            edges.push_back({exact, agent, p.second});
        }
    }

    if (sched_use_auction()) {
        // Session 29: auction-based matching. Per-agent edge lists.
        std::unordered_map<int, std::vector<std::pair<int,int>>> agent_edges;
        for (const Edge& e : edges) agent_edges[e.agent].emplace_back(e.cost, e.task);

        std::unordered_map<int, double> prices;     // task -> price
        std::unordered_map<int, int>    task_owner; // task -> agent
        std::unordered_map<int, int>    agent_task; // agent -> task

        std::deque<int> unassigned;
        for (const auto& kv : agent_edges) unassigned.push_back(kv.first);
        const double EPSILON = 1.0;
        const int MAX_ITER = (int)agent_edges.size() * TOP_K * 2;
        int iter = 0;
        while (!unassigned.empty() && iter++ < MAX_ITER) {
            if ((iter & 0xFF) == 0 && std::chrono::steady_clock::now() > endtime) break;
            int a = unassigned.front(); unassigned.pop_front();
            double best = -1e18, second_best = -1e18;
            int best_task = -1;
            for (const auto& e : agent_edges[a]) {
                if (free_tasks.count(e.second) == 0) continue;
                auto pit = prices.find(e.second);
                double price = (pit != prices.end()) ? pit->second : 0.0;
                double value = -(double)e.first - price;
                if (value > best) {
                    second_best = best;
                    best = value;
                    best_task = e.second;
                } else if (value > second_best) {
                    second_best = value;
                }
            }
            if (best_task < 0) continue;
            auto oit = task_owner.find(best_task);
            if (oit != task_owner.end() && oit->second != a) {
                int prev = oit->second;
                agent_task.erase(prev);
                unassigned.push_back(prev);
            }
            task_owner[best_task] = a;
            agent_task[a] = best_task;
            double bid_increment = (second_best <= -1e17) ? EPSILON : (best - second_best + EPSILON);
            prices[best_task] = (prices.count(best_task) ? prices[best_task] : 0.0) + bid_increment;
        }
        for (const auto& kv : agent_task) {
            proposed_schedule[kv.first] = kv.second;
            free_agents.erase(kv.first);
            free_tasks.erase(kv.second);
        }
    } else {
        // Phase 2 — sort all edges by exact cost ascending.
        std::sort(edges.begin(), edges.end(),
                  [](const Edge& a, const Edge& b) { return a.cost < b.cost; });

        // Phase 3 — greedy min-cost matching on the sparse edge list.
        for (const Edge& e : edges) {
            if (std::chrono::steady_clock::now() > endtime) break;
            if (free_agents.count(e.agent) == 0) continue;
            if (free_tasks.count(e.task) == 0) continue;
            proposed_schedule[e.agent] = e.task;
            free_agents.erase(e.agent);
            free_tasks.erase(e.task);
        }
    }

    // Phase 4 — fallback for any agent whose top-K was all contended.
    // We can't afford a full free_tasks scan here at 10000-agent scale, so
    // we widen the bucket radius and retry Manhattan-only matching. This
    // is geographically myopic but bounded in time.
    auto it = free_agents.begin();
    while (it != free_agents.end()) {
        if (std::chrono::steady_clock::now() > endtime) break;
        int agent = *it;
        int aloc = env->curr_states.at(agent).location;
        int ar = (aloc / cols) / BUCKET_SIDE;
        int ac = (aloc % cols) / BUCKET_SIDE;

        // Keep the few Manhattan-nearest leftover tasks, then refine with the
        // exact get_h cost. Manhattan is only a lower bound on grid travel
        // (true distance >= Manhattan), so the Manhattan-min can be an
        // obstacle-detour while a slightly-further-by-Manhattan task is
        // genuinely closer to reach. Refining the handful of best candidates
        // sends these fallthrough agents to the truly nearest task at a cost
        // of at most FB_REFINE extra get_h calls per agent. The main matching
        // (Phase 3) is untouched, so its implicit load-spreading is preserved.
        constexpr int FB_REFINE = 4;
        int cand_t[FB_REFINE];
        int cand_m[FB_REFINE];
        int n_cand = 0;
        for (int dr = -BUCKET_RADIUS * 2; dr <= BUCKET_RADIUS * 2; ++dr) {
            int br = ar + dr;
            if (br < 0 || br >= b_rows) continue;
            for (int dc = -BUCKET_RADIUS * 2; dc <= BUCKET_RADIUS * 2; ++dc) {
                int bc = ac + dc;
                if (bc < 0 || bc >= b_cols) continue;
                for (int t_id : task_bucket[br * b_cols + bc]) {
                    if (free_tasks.count(t_id) == 0) continue;
                    int mcost = manhattan_task(
                        aloc, env->task_pool[t_id].locations, cols);
                    if (n_cand < FB_REFINE) {
                        cand_t[n_cand] = t_id; cand_m[n_cand] = mcost; ++n_cand;
                    } else {
                        // Replace the current worst-by-Manhattan candidate.
                        int wi = 0;
                        for (int j = 1; j < FB_REFINE; ++j)
                            if (cand_m[j] > cand_m[wi]) wi = j;
                        if (mcost < cand_m[wi]) { cand_m[wi] = mcost; cand_t[wi] = t_id; }
                    }
                }
            }
        }

        int best_t = -1;
        long long best_c = LLONG_MAX;
        for (int j = 0; j < n_cand; ++j) {
            long long exact = task_cost_exact(env, agent, cand_t[j]);
            if (exact < best_c) { best_c = exact; best_t = cand_t[j]; }
        }

        if (best_t != -1) {
            proposed_schedule[agent] = best_t;
            it = free_agents.erase(it);
            free_tasks.erase(best_t);
        } else {
            proposed_schedule[agent] = -1;
            ++it;
        }
    }

    for (int agent : free_agents) {
        proposed_schedule[agent] = -1;
    }
}

// ----------------------------------------------------------------------------
// Regret-greedy scheduler (previous implementation). Kept for per-map dispatch
// on narrow-corridor maps where spatial+Manhattan is misled by obstacles.

namespace {
struct AgentInfoRegret {
    int agent;
    int best_task;
    int second_task;
    int regret;
};
}  // namespace

static void schedule_plan_regret(int time_limit, std::vector<int>& proposed_schedule,
                                  SharedEnvironment* env)
{
    const auto start = std::chrono::steady_clock::now();
    const TimePoint endtime    = start + std::chrono::milliseconds(time_limit);
    const TimePoint phase1_end = start + std::chrono::milliseconds(time_limit / 2);

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    std::vector<AgentInfoRegret> infos;
    infos.reserve(free_agents.size());

    for (int agent : free_agents) {
        if (std::chrono::steady_clock::now() > phase1_end) break;

        int best = INT_MAX, second = INT_MAX;
        int best_t = -1, second_t = -1;
        int count = 0;
        for (int t_id : free_tasks) {
            if (count % 10 == 0 && std::chrono::steady_clock::now() > phase1_end) break;
            ++count;
            int cost = task_cost_exact(env, agent, t_id);
            if (cost < best) {
                second = best;   second_t = best_t;
                best   = cost;   best_t   = t_id;
            } else if (cost < second) {
                second = cost;   second_t = t_id;
            }
        }
        if (best_t != -1) {
            int regret = (second == INT_MAX) ? 0 : (second - best);
            infos.push_back({agent, best_t, second_t, regret});
        }
    }

    std::sort(infos.begin(), infos.end(),
              [](const AgentInfoRegret& a, const AgentInfoRegret& b) {
                  return a.regret > b.regret;
              });

    for (const AgentInfoRegret& info : infos) {
        if (std::chrono::steady_clock::now() > endtime) break;
        if (free_agents.count(info.agent) == 0) continue;

        int chosen = -1;
        if (free_tasks.count(info.best_task) > 0) {
            chosen = info.best_task;
        } else if (info.second_task != -1 && free_tasks.count(info.second_task) > 0) {
            chosen = info.second_task;
        }

        if (chosen != -1) {
            proposed_schedule[info.agent] = chosen;
            free_agents.erase(info.agent);
            free_tasks.erase(chosen);
        }
    }

    auto it = free_agents.begin();
    while (it != free_agents.end()) {
        if (std::chrono::steady_clock::now() > endtime) break;
        int agent = *it;

        int best = INT_MAX, best_t = -1;
        int count = 0;
        for (int t_id : free_tasks) {
            if (count % 10 == 0 && std::chrono::steady_clock::now() > endtime) break;
            ++count;
            int cost = task_cost_exact(env, agent, t_id);
            if (cost < best) { best = cost; best_t = t_id; }
        }

        if (best_t != -1) {
            proposed_schedule[agent] = best_t;
            it = free_agents.erase(it);
            free_tasks.erase(best_t);
        } else {
            proposed_schedule[agent] = -1;
            ++it;
        }
    }

    for (int agent : free_agents) {
        proposed_schedule[agent] = -1;
    }
}

}

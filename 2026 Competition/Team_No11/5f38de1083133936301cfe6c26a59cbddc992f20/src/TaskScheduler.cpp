#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"
#include "heuristics.h"
#include "utils.h"

// Defined at namespace scope in default_planner/heuristics.cpp (external
// linkage, just never declared in a header). We only ever read it to ask
// "is this (source, target) pair already expanded?" -- a warm pair is one
// hash lookup; a cold one is answered from the ALT bound instead of letting
// get_h grow a BFS table in the middle of the candidate build.
namespace DefaultPlanner
{
    extern std::unordered_map<int, HeuristicTable> global_heuristictable;
}

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <limits>
#include <new>
#include <queue>
#include <set>
#include <stdexcept>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

// Sparse optimal task assignment, replacing the default scheduler's greedy
// per-agent nearest-task matching.
//
// Pipeline per plan() call, under a strict deadline ladder:
//   1. [<=55% budget] candidate generation: spatial buckets over task first
//      errands; for each free agent, gather a pool of tasks by Manhattan
//      distance from an expanding ring, re-rank them by the wall-aware pickup
//      estimate, and keep K_NEAREST. On ALT-equipped maps the pickup
//      estimate is alt_h (wall-aware) over a widened ALT_GATHER pool; without
//      ALT it stays Manhattan over a pool == K. Edge costs are the real get_h
//      chain. Chain tails are computed on demand, under their own 30%
//      sub-deadline. Small instances (tiny task set, or a small map under the
//      dense pair cap) skip the k-NN machinery and cost every pair exactly --
//      Manhattan ranking is only trustworthy where it tracks BFS distance,
//      which corridor and door maps specifically defeat.
//   2. [<=85% budget] exact min-cost matching on that sparse graph: LAPJV-style
//      row-reduction pre-pass settles every uncontested row in O(edges), then
//      successive shortest augmenting paths (Dijkstra with Johnson potentials)
//      resolve the contested remainder. Same optimum, far fewer Dijkstras.
//   3. [tail] greedy nearest-task sweep for whatever 1-2 left uncovered,
//      mirroring DefaultPlanner::schedule_plan -- the quality floor.
//   4. [leftover] warm-up: grow the get_h tables for pairs the build had to
//      answer with ALT landmark bounds (see h_est), so they read exact from
//      the next call on. On BFS-mode maps get_h expands lazily per target,
//      and paying those expansions inside the build is what used to idle
//      whole cold cycles.
//
// History, so the shape of this file makes sense: a dense Hungarian over all
// free_agents x free_tasks won +4..11% on small maps but starved permanently
// on warehouse-2500 (the O(n*m) cost-matrix build alone outran the budget, so
// the solver never matched anyone: 0 tasks vs greedy's 2612). An op-capped
// dense batch + greedy fallback fixed the starvation (+3.9% over greedy), but
// ~58% of assignments still came from the fallback. The sparse graph is what
// lets the exact matcher cover *all* agents: candidate work scales n*k, not
// n*m, and the solver only walks edges that exist.
//
// LORR_SCHEDULER=greedy switches to DefaultPlanner::schedule_plan for an
// apples-to-apples baseline from the same binary; LORR_SCHED_TRACE=1 prints
// one SCHEDTRACE line per plan() call to stderr.

namespace
{
    using Clock = std::chrono::steady_clock;

    // Scheduler preprocessing phases share one absolute window measured from
    // env->plan_start_time (Entry hands scheduler and planner a single
    // preprocessing budget). Each phase's cutoff is a percent of
    // preprocess_time_limit. ALT must leave the locked planner its reserved
    // share of the initialization window.
    const int PLANNER_RESERVED_PCT = 55;
    const int ALT_BUDGET_PCT      = 25;
    static_assert(ALT_BUDGET_PCT <= 100 - PLANNER_RESERVED_PCT,
                  "scheduler preprocessing must leave the planner its reserved share");

    // One parser for the LORR_* experimental-layer switches, so the accepted
    // spellings cannot drift between layers. UNSET keeps the compiled
    // default; any recognized value maps to its mode and unrecognized text
    // reads as OFF (the same contract the per-layer chains implemented).
    enum class EnvMode { UNSET, OFF, SHADOW, AUTO, ON };
    EnvMode read_env_mode(const char * name, const char * alias = nullptr)
    {
        const char * value = std::getenv(name);
        if (value == nullptr && alias != nullptr)
            value = std::getenv(alias);
        if (value == nullptr)
            return EnvMode::UNSET;
        if (std::strcmp(value, "1") == 0 || std::strcmp(value, "on") == 0)
            return EnvMode::ON;
        if (std::strcmp(value, "shadow") == 0)
            return EnvMode::SHADOW;
        if (std::strcmp(value, "auto") == 0)
            return EnvMode::AUTO;
        return EnvMode::OFF;
    }

    const long long SOLVER_INF = std::numeric_limits<long long>::max() / 4;
    // get_h returns MAX_TIMESTEP (== INT_MAX/2) for an unreachable target, and
    // summing two of those overflows int into a negative -- i.e. maximally
    // attractive -- cost. Accumulate in long long and collapse any unreachable
    // errand to this sentinel; candidate edges at or above it are simply not
    // added to the graph.
    const long long UNREACHABLE_COST = 1000000000000LL;

    // Candidates per agent. Large enough that contested tasks leave
    // alternatives (SSP resolves contention through augmenting paths), small
    // enough that n*k edge-cost evaluations stay trivial next to the budget.
    // 96 comes from the game-1800 sweep: sat (Hall violations on the sparse
    // graph) fell 924 -> 194 -> 0 across k=24/48/96, and k=96 was also the
    // *fastest* config because zero saturated rows means zero failed Dijkstras
    // and zero O(m) fallback sweeps. Overridable with LORR_K for benchmark
    // sweeps; the grading run (env var unset) always gets the default.
    int K_NEAREST = 96;

    // How many tasks the ring gathers before re-ranking down to K_NEAREST.
    // Deliberately equal to K_NEAREST, which disables the re-rank: the same
    // sweep showed pool > k LOSES at every k (sat 924->1258 at k=24,
    // 194->878 at k=48, 0->129 at k=96). Ranking the pool by Manhattan +
    // chain tail concentrates every agent onto the same short-chain tasks --
    // the tail is agent-independent -- so candidate sets overlap and the
    // matcher runs out of alternatives. Selection must stay geometric
    // (per-agent Manhattan spread); the tail still counts where it belongs,
    // inside the get_h edge cost. Overridable with LORR_POOL.
    int POOL_SIZE = 96;

    // Gather width on maps where the ALT tables exist (below is_large_map's
    // threshold: city, warehouse, plus opt-in sparse large maps). There the
    // re-rank key is alt_h(agent,pickup), not Manhattan and never chain tail.
    // The pool>k homogenization above does not apply: alt_h is per-agent and
    // wall-aware, so a wider pool
    // ranked by it keeps candidate sets diverse. The width exists to fix
    // warehouse-like topologies (71% of its free cells are corridor cells),
    // where the Manhattan-nearest 96 pickups routinely exclude the truly
    // nearest ones -- the same failure that sank room under k-NN, on a map too
    // big for the dense-exact escape (70k cells x 2500 agents). Setting
    // LORR_GATHER=96 (== K) reproduces the old behavior exactly, since a pool
    // of exactly K keeps everything regardless of rank order.
    int ALT_GATHER = 256;

    // Cap on the warm-up queue (cold pairs waiting for their get_h
    // expansion). The warm loop drains at most 512 a call, so a backlog past
    // ~16 calls is stale by the time it would drain -- the agents that asked
    // have moved on -- and the queue must not become one more unbounded map
    // while it waits. Nothing is lost, only deferred: a still-relevant pair
    // gets re-queried and re-queued once earlier entries drain.
    const int WARM_WANT_CAP = 8192;

    // Ceiling on (source,target) entries in DefaultPlanner's shared get_h
    // table before the scheduler stops feeding it. The warm-up loop is the
    // only scheduler-side path that grows that table -- a warm h_est hit is a
    // pure lookup, a cold one is answered from the ALT bound -- so past the
    // budget the scheduler trades edge-cost exactness for a bounded
    // footprint instead of an OOM kill (the warehouse exit -9, see
    // notes/devlog.md). At ~40 bytes per entry the default sits near 12 GB:
    // sized for the 128 GB grading box, NOT for a small local VM -- override
    // with LORR_GHT_BUDGET locally. The default *planner* grows the same
    // table on its own and is locked code, so this bounds our contribution,
    // not the total. Keep the default near 40M pairs: the local container has
    // about 10 GB RAM and the old 300M target was killed at 263M pairs.
    long long GHT_PAIR_BUDGET = 40000000LL;

    // Task sets this small skip the k-NN machinery entirely: every task is a
    // candidate, which also makes the matching exactly as strong as the old
    // dense solver on the small maps where that solver fit its budget.
    const int SMALL_TASKSET = 64;

    // Dense-exact gate for small maps. Manhattan ranking breaks down exactly
    // where the map is corridor- or door-shaped: on room-64 the BFS distance
    // through a doorway runs several times the Manhattan distance, so culling
    // ~76 free tasks to K_NEAREST=24 by Manhattan regularly dropped the truly
    // nearest task, and an optimal matcher on those candidates lost ~7%
    // throughput to plain greedy (which scans every task with real get_h).
    // On maps this small a cold get_h BFS table is at most DENSE_MAP_CELLS
    // cells, so costing every (agent, task) pair exactly is affordable; the
    // pair cap keeps a task flood from turning the build quadratic anyway.
    // LORR_DENSE_CELLS overrides the map bound (0 disables the dense path
    // beyond the m <= SMALL_TASKSET case).
    int DENSE_MAP_CELLS = 16384;
    const long long DENSE_PAIR_CAP = 250000;

    // Per-worker cap on recorded cold pairs (ParScratch) during the parallel
    // candidate build; merged into warm_want -- itself capped at
    // WARM_WANT_CAP -- after the worker threads join.
    const int PAR_COLD_CAP = 8192;

    // Row-count floor to bother spawning build worker threads at all: below
    // this, thread spawn/join overhead is not obviously smaller than the work
    // it would parallelize (steady-state churn is a handful of free agents).
    const int PAR_MIN_ROWS = 64;

    // Spatial bucket cell size for the k-NN queries, in grid cells.
    const int BUCKET_CELL = 32;

    // task_cost / task_tail moved to TaskScheduler members: they now route
    // every hop through h_est, which needs the ALT tables and warm bookkeeping.

    // Why a row left the solver unmatched. The counts are disjoint and sum to
    // the number of unmatched rows, which is what lets a benchmark tell "the
    // solver ran out of runway" apart from "the solver was optimal on a bad
    // candidate graph" -- two symptoms with opposite fixes.
    struct SolveStats
    {
        int pre_matched = 0; // rows assigned by the row-reduction pre-pass: their
                             // cheapest column was still free, no Dijkstra needed
        int empty_rows = 0; // no candidate edge at all: build never reached the
                            // row, or every candidate errand chain was unreachable
        int saturated  = 0; // row reached, no augmenting path existed: every task
                            // in its neighborhood is taken by a row that cannot
                            // shift elsewhere (a Hall violation on the sparse graph)
        int rows_left  = 0; // rows the solver never resolved before its deadline,
                            // counting the row it was working on when it stopped
    };

    // Min-cost bipartite matching on a sparse candidate graph: successive
    // shortest augmenting paths, Dijkstra with Johnson potentials keeping
    // reduced costs nonnegative. adj[i] holds (column, cost) edges of row i.
    // Returns match_row[i] = matched column or -1.
    //
    // Anytime by construction: nothing (matching or potentials) is mutated
    // until a full augmenting path is found, so abandoning a row mid-Dijkstra
    // or stopping between rows leaves a valid partial matching over the rows
    // committed so far. Rows whose candidate neighborhood is saturated (no
    // augmenting path exists) are skipped and left to the greedy sweep.
    std::vector<int> solve_sparse(const std::vector<std::vector<std::pair<int, long long>>> & adj,
                                  int n, int m, Clock::time_point deadline, SolveStats & ss)
    {
        std::vector<long long> u(n, 0), v(m, 0), dist(m);
        std::vector<int> match_row(n, -1), match_col(m, -1), prev(m, -1);
        std::vector<bool> visited(m, false);
        std::vector<int> touched;
        touched.reserve(256);

        typedef std::pair<long long, int> QE; // (distance, column)

        // LAPJV-style opening, phases 1+2, before any Dijkstra runs. Both
        // phases keep the SSP invariant intact -- duals stay feasible and
        // every matched edge tight -- so the Dijkstra phase below starts from
        // a valid extreme matching and the final result is the same optimum
        // as before, just reached with far fewer Dijkstras. Each row settled
        // here is one whole Dijkstra the deadline no longer pays for:
        // iron_harvest's first call (10000 agents x 10000 tasks arriving at
        // once) used to burn its entire solve slice on ~5k of them and leave
        // ~5k rows untried (h_left ~5100).
        //
        // Phase 1, row reduction: u[s] = the row's cheapest edge; take that
        // column if free. On iron this alone settles almost nothing (336 of
        // 10000): edge costs are pickup distance + errand-chain tail, the
        // tail dwarfs the pickup term and is agent-independent, so nearly
        // every agent argmins onto the same few short-chain tasks.
        std::vector<int> pending;
        pending.reserve(n);
        for (int s = 0; s < n; ++s)
        {
            if (adj[s].empty())
            {
                ss.empty_rows++;
                continue;
            }
            long long cmin = SOLVER_INF;
            int jmin = -1;
            for (const auto & e : adj[s])
                if (e.second < cmin)
                {
                    cmin = e.second;
                    jmin = e.first;
                }
            u[s] = cmin;
            if (match_col[jmin] < 0)
            {
                match_col[jmin] = s;
                match_row[s] = jmin;
                ss.pre_matched++;
            }
            else
                pending.push_back(s);
        }

        // Phase 2, augmenting row reduction: a contested row bids its second
        // minimum -- u[s] = m2, the winner column's price drops by the bid gap
        // (v[j1] -= m2 - m1, keeping (s,j1) tight and every other reduced
        // cost >= 0) -- and evicts the current owner, who rejoins the queue
        // to bid on its own next-best. Prices only ever fall, so contention
        // burns off in O(row degree) per eviction instead of a Dijkstra per
        // row. Tie bids (m1 == m2) move no price and can ping-pong, hence the
        // hard op cap; whatever the cap or the deadline leaves unmatched
        // falls through to the exact Dijkstra phase unchanged.
        std::deque<int> bid_q(pending.begin(), pending.end());
        pending.clear();
        {
            long long pops = 0;
            const long long pop_cap = 8LL * std::max(n, 1);
            while (!bid_q.empty())
            {
                if (pops >= pop_cap || ((pops & 127) == 0 && Clock::now() > deadline))
                    break;
                pops++;
                int s = bid_q.front();
                bid_q.pop_front();

                long long m1 = SOLVER_INF, m2 = SOLVER_INF;
                int j1 = -1;
                for (const auto & e : adj[s])
                {
                    long long r = e.second - v[e.first];
                    if (r < m1)
                    {
                        m2 = m1;
                        m1 = r;
                        j1 = e.first;
                    }
                    else if (r < m2)
                        m2 = r;
                }
                u[s] = (m2 < SOLVER_INF) ? m2 : m1;
                if (m1 < m2 && m2 < SOLVER_INF)
                    v[j1] -= (m2 - m1);

                int owner = match_col[j1];
                match_col[j1] = s;
                match_row[s] = j1;
                if (owner >= 0)
                {
                    match_row[owner] = -1;
                    bid_q.push_back(owner);
                }
                else
                    ss.pre_matched++;
            }
            // rows still queued go to the exact phase
            pending.assign(bid_q.begin(), bid_q.end());
        }

        for (int idx = 0; idx < (int)pending.size(); ++idx)
        {
            int s = pending[idx];
            if (Clock::now() > deadline)
            {
                ss.rows_left = (int)pending.size() - idx;
                break;
            }

            std::fill(dist.begin(), dist.end(), SOLVER_INF);
            std::fill(visited.begin(), visited.end(), false);
            touched.clear();
            std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;

            for (const auto & e : adj[s])
            {
                long long rc = e.second - u[s] - v[e.first];
                if (rc < dist[e.first])
                {
                    dist[e.first] = rc;
                    prev[e.first] = -1;
                    pq.push(QE(rc, e.first));
                }
            }

            int sink = -1;
            long long D = 0;
            int pops = 0;
            bool abandoned = false;

            while (!pq.empty())
            {
                QE top = pq.top();
                pq.pop();
                int j = top.second;
                if (visited[j] || top.first > dist[j])
                    continue;
                if (((++pops) & 255) == 0 && Clock::now() > deadline)
                {
                    abandoned = true;
                    break;
                }
                visited[j] = true;
                touched.push_back(j);

                if (match_col[j] < 0)
                {
                    sink = j;
                    D = dist[j];
                    break;
                }

                int i2 = match_col[j];
                for (const auto & e : adj[i2])
                {
                    int j2 = e.first;
                    if (visited[j2])
                        continue;
                    long long nd = dist[j] + e.second - u[i2] - v[j2];
                    if (nd < dist[j2])
                    {
                        dist[j2] = nd;
                        prev[j2] = j;
                        pq.push(QE(nd, j2));
                    }
                }
            }

            if (abandoned)
            {
                ss.rows_left = (int)pending.size() - idx;
                break;
            }
            if (sink < 0)
            {
                ss.saturated++;
                continue; // saturated neighborhood; row stays free
            }

            // Standard potential update over finalized columns keeps every
            // reduced cost nonnegative and matched edges tight.
            u[s] += D;
            for (int j : touched)
            {
                if (j == sink)
                    continue;
                u[match_col[j]] += D - dist[j];
                v[j] -= D - dist[j];
            }

            // Augment: walk the predecessor chain from the sink back to s,
            // shifting each row one column forward. Each column's old row is
            // read before that column is overwritten, so the walk is safe.
            int j = sink;
            while (true)
            {
                int jp = prev[j];
                int i = (jp < 0) ? s : match_col[jp];
                match_col[j] = i;
                match_row[i] = j;
                if (jp < 0)
                    break;
                j = jp;
            }
        }
        return match_row;
    }
}

// One BFS per landmark over the raw grid, landmarks placed by farthest-point
// sampling. Cells no landmark has reached keep min_dist at INT_MAX, so the
// argmax lands the next landmark inside any still-uncovered component --
// disconnected pockets get their own landmark automatically, which is what
// lets alt_h call a genuinely cross-component pair unreachable.
//
// Stock get_h switches to Manhattan solely from rows*cols > 90k.  That is a
// good memory guard for its per-target BFS tables, but a poor distance model
// for a sparse large map: orz/game has a ~978k-cell bounding box yet only
// ~97k traversable cells, and walls make Manhattan underestimate many pickup
// trips by 2-4x.  LORR_ALT_LARGE=1 opts such maps into this compact fixed set
// of landmark tables.  Both a free-cell cap (build time) and a peak-memory cap
// (tables are indexed by raw cell id, obstacles included) reject iron-sized
// maps before any large allocation.
void TaskScheduler::build_alt_tables(int preprocess_time_limit)
{
    const Clock::time_point started = Clock::now();
    const int L = 16;
    const int cells = env->rows * env->cols;
    alt_cells = cells;
    alt_free_cells = 0;

    auto finish_timing = [&]()
    {
        alt_init_ms = std::chrono::duration<double, std::milli>(Clock::now() - started).count();
    };

    // Order matters: the disabled-by-default large-map path must exit before
    // any O(cells) work, so the biggest maps pay nothing here unless
    // LORR_ALT_LARGE opted them in (alt_free_cells then stays 0 in the trace).
    if (map_is_large && !alt_large_enabled)
    {
        alt_fail_code = 1;
        finish_timing();
        return;
    }
    for (int value : env->map)
        if (value == 0)
            ++alt_free_cells;
    if (map_is_large && alt_free_cells > alt_max_free_cells)
    {
        alt_fail_code = 2;
        finish_timing();
        return;
    }
    // Peak includes the L persistent tables, the component labels, min_dist,
    // the BFS table currently being filled, and a conservative full-free-cell
    // queue. Use wide integer arithmetic so the gate itself cannot overflow.
    const long long peak_bytes = (long long)(L + 3) * cells * (long long)sizeof(int)
                               + (long long)alt_free_cells * (long long)sizeof(int);
    const long long cap_bytes = (long long)alt_max_mb * 1024LL * 1024LL;
    if (map_is_large && peak_bytes > cap_bytes)
    {
        alt_fail_code = 3;
        finish_timing();
        return;
    }

    // Absolute cutoff: Entry gives scheduler and planner one shared
    // preprocessing deadline.  A relative now()+budget timer could silently
    // steal time already spent before this function and make Entry time out.
    // The floor keeps a small window even under a tiny --preprocessTimeLimit
    // (the percent formula alone goes to zero at <=80ms, which silently
    // disabled ALT for the whole run); min(1000, limit/2) can never eat the
    // planner's share the way the old unconditional 1s floor could.
    const Clock::time_point init_start = env->plan_start_time.time_since_epoch().count() == 0
        ? started : env->plan_start_time;
    const int alt_budget_ms = std::max(preprocess_time_limit * ALT_BUDGET_PCT / 100 - 20,
                                       std::min(1000, preprocess_time_limit / 2));
    const Clock::time_point deadline = init_start
        + std::chrono::milliseconds(std::max(0, alt_budget_ms));

    int next_landmark = -1;
    for (int i = 0; i < cells; ++i)
        if (env->map[i] == 0) { next_landmark = i; break; }
    if (next_landmark < 0)
    {
        alt_fail_code = 4;
        finish_timing();
        return;
    }

    try
    {
    std::deque<int> q;
    // Label every traversable component independently of the landmark count.
    // Without this table, a same-component pair in a component that did not
    // receive one of the 16 landmarks was incorrectly reported unreachable.
    // The labels make cross-component rejection exact; a same-component pair
    // with no shared landmark safely falls back to Manhattan in alt_h().
    // One flood fill gives ALT a hard same-component reachability mask.
    alt_component_count = SchedulerGrid::label_components(env, alt_component, deadline);
    if (alt_component_count < 0)
    {
        alt_component.clear();
        alt_component_count = 0;
        alt_fail_code = 4;
        finish_timing();
        return;
    }

    alt_dist.clear();
    alt_dist.reserve(L);
    std::vector<int> min_dist(cells, std::numeric_limits<int>::max());
    for (int l = 0; l < L && next_landmark >= 0 && Clock::now() < deadline; ++l)
    {
        std::vector<int> dist(cells, -1);
        dist[next_landmark] = 0;
        q.clear();
        q.push_back(next_landmark);
        int expanded = 0;
        bool timed_out = false;
        while (!q.empty())
        {
            if (((++expanded & 16383) == 0) && Clock::now() >= deadline)
            {
                timed_out = true;
                break;
            }
            int cur = q.front();
            q.pop_front();
            int r = cur / env->cols, c = cur % env->cols;
            const int nb[4] = {cur - env->cols, cur + env->cols, cur - 1, cur + 1};
            const bool ok[4] = {r > 0, r < env->rows - 1, c > 0, c < env->cols - 1};
            for (int k = 0; k < 4; ++k)
                if (ok[k] && env->map[nb[k]] == 0 && dist[nb[k]] < 0)
                {
                    dist[nb[k]] = dist[cur] + 1;
                    q.push_back(nb[k]);
                }
        }
        if (timed_out)
        {
            alt_fail_code = 4;
            break; // never publish a partial BFS table
        }
        alt_dist.push_back(std::move(dist));

        next_landmark = -1;
        int best = 0;
        for (int i = 0; i < cells; ++i)
        {
            if (((i & 65535) == 65535) && Clock::now() >= deadline)
            {
                timed_out = true;
                break;
            }
            if (env->map[i] != 0)
                continue;
            int d = alt_dist.back()[i];
            if (d < 0)
                d = std::numeric_limits<int>::max(); // not reached: candidate for next landmark
            if (d < min_dist[i])
                min_dist[i] = d;
            if (min_dist[i] > best)
            {
                best = min_dist[i];
                next_landmark = i;
            }
        }
        if (timed_out)
        {
            alt_fail_code = 4;
            break;
        }
    }
    }
    catch (const std::bad_alloc &)
    {
        std::vector<std::vector<int>>().swap(alt_dist);
        std::vector<int>().swap(alt_component);
        alt_component_count = 0;
        alt_ready = false;
        alt_fail_code = 5;
        finish_timing();
        return;
    }

    alt_ready = !alt_dist.empty();
    if (!alt_ready)
    {
        std::vector<int>().swap(alt_component);
        alt_component_count = 0;
        alt_fail_code = 4;
    }
    else if ((int)alt_dist.size() == L)
        alt_fail_code = 0;
    finish_timing();
}

// max over landmarks of |d(l,a) - d(l,b)| is an admissible lower bound on the
// true grid distance (triangle inequality), and on corridor/door maps it is
// far tighter than Manhattan, which is the floor it starts from. Component
// labels provide the exact unreachable test.  If a small disconnected pocket
// received no landmark, same-component pairs retain the admissible Manhattan
// floor instead of being falsely rejected.
int TaskScheduler::alt_h(int from, int to) const
{
    if (from < 0 || to < 0 || from >= (int)alt_component.size()
        || to >= (int)alt_component.size())
        return MAX_TIMESTEP;
    int best = std::abs(from / env->cols - to / env->cols)
             + std::abs(from % env->cols - to % env->cols);
    int from_component = alt_component[from];
    int to_component = alt_component[to];
    if (from_component < 0 || to_component < 0 || from_component != to_component)
        return MAX_TIMESTEP;
    for (const auto & d : alt_dist)
    {
        int da = d[from], db = d[to];
        if (da < 0 || db < 0)
            continue;
        int diff = da > db ? da - db : db - da;
        if (diff > best)
            best = diff;
    }
    return best;
}

void TaskScheduler::initialize_congestion()
{
    if (congestion_mode == CongestionMode::OFF)
        return;

    congestion_tile_cols = (env->cols + congestion_tile_size - 1) / congestion_tile_size;
    int tile_rows = (env->rows + congestion_tile_size - 1) / congestion_tile_size;
    congestion_free_cells.assign((size_t)tile_rows * congestion_tile_cols, 0);
    for (int loc = 0; loc < (int)env->map.size(); ++loc)
    {
        if (env->map[loc] != 0)
            continue;
        int r = loc / env->cols, c = loc % env->cols;
        int tile = (r / congestion_tile_size) * congestion_tile_cols
                 + c / congestion_tile_size;
        ++congestion_free_cells[tile];
    }
    congestion_density_now.assign(congestion_free_cells.size(), 0.0);
    assignment_observations.assign(env->num_of_agents, AssignmentObservation());
}

void TaskScheduler::initialize_topology(int preprocess_time_limit)
{
    (void)preprocess_time_limit;
    if (topology_mode == TopologyMode::OFF)
        return;

    const Clock::time_point started = Clock::now();
    topology_tile_rows = (env->rows + topology_tile_size - 1) / topology_tile_size;
    topology_tile_cols = (env->cols + topology_tile_size - 1) / topology_tile_size;
    topology_tile_count = topology_tile_rows * topology_tile_cols;
    if (topology_tile_count <= 0 || topology_tile_count > topology_max_tiles)
        return;

    topology_tile_open.assign(topology_tile_count, 0);
    for (int loc = 0; loc < (int)env->map.size(); ++loc)
    {
        if (env->map[loc] != 0)
            continue;
        int r = loc / env->cols, c = loc % env->cols;
        int tile = (r / topology_tile_size) * topology_tile_cols
                 + c / topology_tile_size;
        topology_tile_open[tile] = 1;
    }

    topology_graph.assign(topology_tile_count, {});
    auto add_edge = [&](int a, int b, int capacity)
    {
        if (capacity <= 0)
            return;
        int id = (int)topology_edge_u.size();
        topology_edge_u.push_back(a);
        topology_edge_v.push_back(b);
        topology_edge_capacity.push_back(capacity);
        topology_graph[a].push_back(TopologyArc{b, id});
        topology_graph[b].push_back(TopologyArc{a, id});
    };

    for (int tr = 0; tr < topology_tile_rows; ++tr)
    {
        int r0 = tr * topology_tile_size;
        int r1 = std::min(env->rows, r0 + topology_tile_size);
        for (int tc = 0; tc < topology_tile_cols; ++tc)
        {
            int tile = tr * topology_tile_cols + tc;
            if (!topology_tile_open[tile])
                continue;
            if (tc + 1 < topology_tile_cols)
            {
                int left_col = std::min(env->cols, (tc + 1) * topology_tile_size) - 1;
                int right_col = left_col + 1;
                int capacity = 0;
                if (right_col < env->cols)
                    for (int r = r0; r < r1; ++r)
                        if (env->map[r * env->cols + left_col] == 0
                            && env->map[r * env->cols + right_col] == 0)
                            ++capacity;
                add_edge(tile, tile + 1, capacity);
            }
            if (tr + 1 < topology_tile_rows)
            {
                int upper_row = std::min(env->rows, (tr + 1) * topology_tile_size) - 1;
                int lower_row = upper_row + 1;
                int c0 = tc * topology_tile_size;
                int c1 = std::min(env->cols, c0 + topology_tile_size);
                int capacity = 0;
                if (lower_row < env->rows)
                    for (int c = c0; c < c1; ++c)
                        if (env->map[upper_row * env->cols + c] == 0
                            && env->map[lower_row * env->cols + c] == 0)
                            ++capacity;
                add_edge(tile, tile + topology_tile_cols, capacity);
            }
        }
    }

    if (topology_edge_u.empty())
        return;

    std::vector<int> open_tiles;
    open_tiles.reserve(topology_tile_count);
    for (int tile = 0; tile < topology_tile_count; ++tile)
        if (topology_tile_open[tile])
            open_tiles.push_back(tile);
    if (open_tiles.size() < 2)
        return;

    // Deterministic sampled shortest-path trees estimate how much all-pairs
    // demand a tile boundary would carry.  Subtree accumulation counts every
    // sampled source->destination route in O(V+E), without tracing each path.
    std::vector<double> demand(topology_edge_u.size(), 0.0);
    std::vector<int> dist(topology_tile_count), parent(topology_tile_count);
    std::vector<int> parent_edge(topology_tile_count), order;
    order.reserve(topology_tile_count);
    int sample_count = std::min(topology_samples, (int)open_tiles.size());
    for (int sample = 0; sample < sample_count; ++sample)
    {
        int source = open_tiles[(long long)sample * open_tiles.size() / sample_count];
        std::fill(dist.begin(), dist.end(), -1);
        std::fill(parent.begin(), parent.end(), -1);
        std::fill(parent_edge.begin(), parent_edge.end(), -1);
        order.clear();
        std::queue<int> q;
        dist[source] = 0;
        q.push(source);
        while (!q.empty())
        {
            int u = q.front(); q.pop();
            order.push_back(u);
            for (const TopologyArc & arc : topology_graph[u])
            {
                int v = arc.to;
                if (dist[v] < 0)
                {
                    dist[v] = dist[u] + 1;
                    parent[v] = u;
                    parent_edge[v] = arc.edge;
                    q.push(v);
                }
                else if (dist[v] == dist[u] + 1 && parent_edge[v] >= 0
                         && topology_edge_capacity[arc.edge]
                            > topology_edge_capacity[parent_edge[v]])
                {
                    parent[v] = u;
                    parent_edge[v] = arc.edge;
                }
            }
        }
        std::vector<int> subtree(topology_tile_count, 0);
        for (int v : order)
            subtree[v] = 1;
        for (auto it = order.rbegin(); it != order.rend(); ++it)
        {
            int v = *it;
            if (v == source || parent[v] < 0)
                continue;
            demand[parent_edge[v]] += subtree[v];
            subtree[parent[v]] += subtree[v];
        }
    }

    std::vector<double> raw(topology_edge_u.size(), 0.0), positive;
    positive.reserve(raw.size());
    for (int edge = 0; edge < (int)raw.size(); ++edge)
    {
        raw[edge] = demand[edge] / std::max(1, topology_edge_capacity[edge]);
        if (raw[edge] > 0.0)
            positive.push_back(raw[edge]);
    }
    if (positive.empty())
        return;
    std::sort(positive.begin(), positive.end());
    double median = positive[positive.size() / 2];
    if (median <= 0.0)
        median = 1.0;
    std::vector<double> normalized;
    normalized.reserve(raw.size());
    topology_edge_price.resize(raw.size());
    for (int edge = 0; edge < (int)raw.size(); ++edge)
    {
        double score = raw[edge] / median;
        normalized.push_back(score);
        topology_edge_price[edge] = std::min(20.0, std::max(0.0, score - 1.0));
    }
    std::sort(normalized.begin(), normalized.end());
    topology_max_score = normalized.back();
    topology_p95_score = normalized[(normalized.size() - 1) * 95 / 100];
    topology_detected = topology_max_score >= 4.0 && topology_p95_score >= 1.5;
    topology_edge_load.assign(topology_edge_u.size(), 0);
    topology_edge_forward_load.assign(topology_edge_u.size(), 0.0);
    topology_edge_reverse_load.assign(topology_edge_u.size(), 0.0);
    topology_edge_forward_delivery_load.assign(topology_edge_u.size(), 0.0);
    topology_edge_reverse_delivery_load.assign(topology_edge_u.size(), 0.0);
    topology_edge_phase.assign(topology_edge_u.size(), 0);
    topology_edge_phase_since.assign(topology_edge_u.size(), env->system_timestep);
    active_task_id.assign(env->num_of_agents, -1);
    active_task_start.assign(env->num_of_agents, env->system_timestep);

    // Canonical coarse shortest paths make edge-cost evaluation cheap and
    // immutable in parallel candidate workers.  Ties favor wider boundaries.
    topology_parent.assign((size_t)topology_tile_count * topology_tile_count, -1);
    for (int source : open_tiles)
    {
        std::fill(dist.begin(), dist.end(), -1);
        std::fill(parent.begin(), parent.end(), -1);
        std::fill(parent_edge.begin(), parent_edge.end(), -1);
        std::queue<int> q;
        dist[source] = 0;
        parent[source] = source;
        q.push(source);
        while (!q.empty())
        {
            int u = q.front(); q.pop();
            for (const TopologyArc & arc : topology_graph[u])
            {
                int v = arc.to;
                if (dist[v] < 0)
                {
                    dist[v] = dist[u] + 1;
                    parent[v] = u;
                    parent_edge[v] = arc.edge;
                    q.push(v);
                }
                else if (dist[v] == dist[u] + 1 && parent_edge[v] >= 0
                         && topology_edge_capacity[arc.edge]
                            > topology_edge_capacity[parent_edge[v]])
                {
                    parent[v] = u;
                    parent_edge[v] = arc.edge;
                }
            }
        }
        int * row = topology_parent.data() + (size_t)source * topology_tile_count;
        std::copy(parent.begin(), parent.end(), row);
    }
    topology_ready = true;
    topology_init_ms = std::chrono::duration<double, std::milli>(Clock::now() - started).count();
}

bool TaskScheduler::topology_cost_enabled() const
{
    return topology_ready && (topology_mode == TopologyMode::ON
           || (topology_mode == TopologyMode::AUTO && topology_detected));
}

int TaskScheduler::topology_tile_of(int location) const
{
    if (!topology_ready || location < 0 || location >= (int)env->map.size())
        return -1;
    int r = location / env->cols, c = location % env->cols;
    return (r / topology_tile_size) * topology_tile_cols + c / topology_tile_size;
}

int TaskScheduler::topology_edge_between(int a, int b) const
{
    if (a < 0 || a >= (int)topology_graph.size())
        return -1;
    for (const TopologyArc & arc : topology_graph[a])
        if (arc.to == b)
            return arc.edge;
    return -1;
}

double TaskScheduler::topology_route_feature(int from, int to) const
{
    int source = topology_tile_of(from), current = topology_tile_of(to);
    if (source < 0 || current < 0 || source == current)
        return 0.0;
    const int * parent = topology_parent.data() + (size_t)source * topology_tile_count;
    double feature = 0.0;
    int guard = 0;
    while (current != source && current >= 0 && guard++ < topology_tile_count)
    {
        int previous = parent[current];
        if (previous < 0 || previous == current)
            return 0.0;
        int edge = topology_edge_between(current, previous);
        if (edge < 0)
            return 0.0;
        double load = topology_edge_load.empty() ? 0.0
                    : (double)topology_edge_load[edge]
                      / std::max(1, topology_edge_capacity[edge]);
        feature += topology_edge_price[edge] + load;
        current = previous;
    }
    return feature;
}

void TaskScheduler::update_topology_load()
{
    if (!topology_ready)
        return;
    std::fill(topology_edge_load.begin(), topology_edge_load.end(), 0);
    std::fill(topology_edge_forward_load.begin(), topology_edge_forward_load.end(), 0.0);
    std::fill(topology_edge_reverse_load.begin(), topology_edge_reverse_load.end(), 0.0);
    std::fill(topology_edge_forward_delivery_load.begin(),
              topology_edge_forward_delivery_load.end(), 0.0);
    std::fill(topology_edge_reverse_delivery_load.begin(),
              topology_edge_reverse_delivery_load.end(), 0.0);
    const std::vector<State> & states = env->system_states.size() == (size_t)env->num_of_agents
        ? env->system_states : env->curr_states;
    int count = std::min((int)states.size(), (int)env->goal_locations.size());
    for (int agent = 0; agent < count; ++agent)
    {
        int task = agent < (int)env->curr_task_schedule.size()
            ? env->curr_task_schedule[agent] : -1;
        if (agent < (int)active_task_id.size() && active_task_id[agent] != task)
        {
            active_task_id[agent] = task;
            active_task_start[agent] = env->system_timestep;
        }
        int age = agent < (int)active_task_start.size() && task >= 0
            ? std::max(0, env->system_timestep - active_task_start[agent]) : 0;
        double age_weight = task < 0 ? 1.0 : 1.0 + std::min(
            directional_age_cap, (double)age / std::max(1, directional_age_scale));
        bool delivering = false;
        auto active_task = env->task_pool.find(task);
        if (active_task != env->task_pool.end())
            delivering = active_task->second.idx_next_loc > 0;
        int from = states[agent].location;
        for (const auto & goal : env->goal_locations[agent])
        {
            int source = topology_tile_of(from), current = topology_tile_of(goal.first);
            if (source >= 0 && current >= 0 && source != current)
            {
                const int * parent = topology_parent.data()
                                   + (size_t)source * topology_tile_count;
                int guard = 0;
                while (current != source && current >= 0 && guard++ < topology_tile_count)
                {
                    int previous = parent[current];
                    if (previous < 0 || previous == current)
                        break;
                    int edge = topology_edge_between(current, previous);
                    if (edge < 0)
                        break;
                    ++topology_edge_load[edge];
                    // The parent walk runs destination -> source, hence the
                    // actual travel direction is previous -> current.
                    if (topology_edge_u[edge] == previous
                        && topology_edge_v[edge] == current)
                    {
                        topology_edge_forward_load[edge] += age_weight;
                        if (delivering)
                            topology_edge_forward_delivery_load[edge] += age_weight;
                    }
                    else
                    {
                        topology_edge_reverse_load[edge] += age_weight;
                        if (delivering)
                            topology_edge_reverse_delivery_load[edge] += age_weight;
                    }
                    current = previous;
                }
            }
            from = goal.first;
        }
    }

    if (traffic_phase_enabled)
    {
        for (int edge = 0; edge < (int)topology_edge_phase.size(); ++edge)
        {
            double forward = topology_edge_forward_load[edge];
            double reverse = topology_edge_reverse_load[edge];
            int desired = forward > reverse ? 1 : reverse > forward ? -1 : 0;
            int phase = topology_edge_phase[edge];
            int elapsed = std::max(0, env->system_timestep
                                      - topology_edge_phase_since[edge]);
            if (phase == 0)
            {
                if (desired != 0 && forward + reverse >= 2.0)
                {
                    topology_edge_phase[edge] = (signed char)desired;
                    topology_edge_phase_since[edge] = env->system_timestep;
                }
                continue;
            }
            double green = phase > 0 ? forward : reverse;
            double red = phase > 0 ? reverse : forward;
            bool pressure_switch = desired == -phase
                && red > traffic_phase_switch_ratio * std::max(1.0, green);
            bool max_red_switch = elapsed >= traffic_phase_max_ticks && red > 0.0;
            if (elapsed >= traffic_phase_min_ticks
                && (pressure_switch || max_red_switch))
            {
                topology_edge_phase[edge] = (signed char)-phase;
                topology_edge_phase_since[edge] = env->system_timestep;
            }
            else if (forward + reverse < 0.5
                     && elapsed >= traffic_phase_min_ticks)
            {
                topology_edge_phase[edge] = 0;
                topology_edge_phase_since[edge] = env->system_timestep;
            }
        }
    }
}

long long TaskScheduler::topology_penalty(int from, const std::vector<int> & locations) const
{
    if (!topology_cost_enabled() || locations.empty())
        return 0;
    double feature = 0.0;
    int previous = from;
    for (int location : locations)
    {
        feature += topology_route_feature(previous, location);
        previous = location;
    }
    return (long long)std::llround(topology_weight * feature);
}

long long TaskScheduler::directional_penalty(
    int from, const std::vector<int> & locations) const
{
    if (!directional_repair_enabled || !topology_ready || locations.empty())
        return 0;
    double feature = 0.0;
    auto mixing_energy = [](double forward, double reverse) -> double
    {
        double total = forward + reverse;
        if (total <= 0.0 || forward <= 0.0 || reverse <= 0.0)
            return 0.0;
        return total * std::log(total)
             - forward * std::log(forward)
             - reverse * std::log(reverse);
    };
    // Only agent -> pickup belongs in an assignment comparison. The remaining
    // pickup -> delivery chain is identical for every candidate agent and
    // charging it made the heap postpone otherwise productive tasks.
    int source = topology_tile_of(from);
    int current = topology_tile_of(locations.front());
    if (source < 0 || current < 0 || source == current)
        return 0;
    const int * parent = topology_parent.data()
                       + (size_t)source * topology_tile_count;
    int guard = 0;
    while (current != source && current >= 0 && guard++ < topology_tile_count)
    {
        int previous = parent[current];
        if (previous < 0 || previous == current)
            break;
        int edge = topology_edge_between(current, previous);
        if (edge < 0)
            break;
        bool forward = topology_edge_u[edge] == previous
                    && topology_edge_v[edge] == current;
        // Only charge the active flow travelling toward this candidate. A
        // same-direction convoy does not create the head-on starvation seen
        // at Boston doors. Cap static price so a detector outlier cannot
        // dominate the ordinary pickup-distance objective by itself.
        double forward_load = topology_edge_forward_load[edge];
        double reverse_load = topology_edge_reverse_load[edge];
        if (portal_delivery_enabled)
        {
            forward_load += portal_delivery_gain
                          * topology_edge_forward_delivery_load[edge];
            reverse_load += portal_delivery_gain
                          * topology_edge_reverse_delivery_load[edge];
        }
        double price = 1.0 + std::min(4.0, topology_edge_price[edge]);
        if (directional_entropy_enabled)
        {
            double before = mixing_energy(forward_load, reverse_load);
            double after = forward
                ? mixing_energy(forward_load + 1.0, reverse_load)
                : mixing_energy(forward_load, reverse_load + 1.0);
            feature += price * std::max(0.0, after - before)
                     / std::max(1, topology_edge_capacity[edge]);
        }
        else
        {
            double opposing = forward ? reverse_load : forward_load;
            feature += price * opposing
                     / std::max(1, topology_edge_capacity[edge]);
        }
        current = previous;
    }
    double weight = directional_entropy_enabled
        ? directional_entropy_weight : directional_repair_weight;
    return (long long)std::llround(weight * feature);
}

long long TaskScheduler::traffic_phase_penalty(
    int from, const std::vector<int> & locations) const
{
    if (!traffic_phase_enabled || !topology_ready || locations.empty())
        return 0;
    int source = topology_tile_of(from);
    int current = topology_tile_of(locations.front());
    if (source < 0 || current < 0 || source == current)
        return 0;
    const int * parent = topology_parent.data()
                       + (size_t)source * topology_tile_count;
    double feature = 0.0;
    int guard = 0;
    while (current != source && current >= 0 && guard++ < topology_tile_count)
    {
        int previous = parent[current];
        if (previous < 0 || previous == current)
            break;
        int edge = topology_edge_between(current, previous);
        if (edge < 0)
            break;
        int direction = topology_edge_u[edge] == previous
                     && topology_edge_v[edge] == current ? 1 : -1;
        int phase = topology_edge_phase[edge];
        if (phase != 0 && direction != phase)
            feature += 1.0 + std::min(4.0, topology_edge_price[edge]);
        current = previous;
    }
    return (long long)std::llround(traffic_phase_weight * feature);
}

double TaskScheduler::topology_delivery_pressure(
    const std::vector<int> & locations) const
{
    if (!dynamic_completion_enabled || !topology_ready || locations.size() < 2)
        return 0.0;
    double pressure = 0.0;
    for (size_t index = 1; index < locations.size(); ++index)
    {
        int source = topology_tile_of(locations[index - 1]);
        int current = topology_tile_of(locations[index]);
        if (source < 0 || current < 0 || source == current)
            continue;
        const int * parent = topology_parent.data()
                           + (size_t)source * topology_tile_count;
        int guard = 0;
        while (current != source && current >= 0 && guard++ < topology_tile_count)
        {
            int previous = parent[current];
            if (previous < 0 || previous == current)
                break;
            int edge = topology_edge_between(current, previous);
            if (edge < 0)
                break;
            double utilization = (double)topology_edge_load[edge]
                               / std::max(1, topology_edge_capacity[edge]);
            pressure = std::max(pressure, utilization);
            current = previous;
        }
    }
    return pressure;
}

double TaskScheduler::effective_delivery_weight(
    const std::vector<int> & locations) const
{
    double pressure = topology_delivery_pressure(locations);
    // Saturating response keeps the multiplier bounded at
    // delivery_weight + dynamic_delivery_gain.
    return delivery_weight + dynamic_delivery_gain * pressure / (1.0 + pressure);
}

long long TaskScheduler::task_aging_bonus(const Task & task) const
{
    if (!task_aging_enabled || task.t_revealed < 0)
        return 0;
    int age = std::max(0, env->system_timestep - task.t_revealed);
    return std::min((long long)task_aging_cap,
                    (long long)std::floor(task_aging_weight * age));
}

bool TaskScheduler::admission_blocked(int agent_id, const Task & task) const
{
    if (!admission_control_enabled || !traffic_phase_enabled
        || task.locations.empty() || agent_id < 0
        || agent_id >= (int)free_agent_wait_since.size())
        return false;
    int since = free_agent_wait_since[agent_id];
    if (since < 0 || env->system_timestep - since >= admission_max_idle_ticks)
        return false;
    long long red = traffic_phase_penalty(
        env->curr_states.at(agent_id).location, task.locations);
    return red >= admission_red_threshold;
}

void TaskScheduler::topology_route_edges(int from, const std::vector<int> & locations,
                                         std::vector<int> & edges) const
{
    edges.clear();
    if (!topology_ready)
        return;
    int previous_location = from;
    for (int location : locations)
    {
        int source = topology_tile_of(previous_location);
        int current = topology_tile_of(location);
        if (source >= 0 && current >= 0 && source != current)
        {
            const int * parent = topology_parent.data()
                               + (size_t)source * topology_tile_count;
            int guard = 0;
            while (current != source && current >= 0 && guard++ < topology_tile_count)
            {
                int previous = parent[current];
                if (previous < 0 || previous == current)
                    break;
                int edge = topology_edge_between(current, previous);
                if (edge < 0)
                    break;
                edges.push_back(edge);
                current = previous;
            }
        }
        previous_location = location;
    }
}

void TaskScheduler::topology_route_steps(
    int from, const std::vector<int> & locations,
    std::vector<int> & signed_edges) const
{
    signed_edges.clear();
    if (!topology_ready)
        return;
    int previous_location = from;
    for (int location : locations)
    {
        int source = topology_tile_of(previous_location);
        int current = topology_tile_of(location);
        if (source >= 0 && current >= 0 && source != current)
        {
            const int * parent = topology_parent.data()
                               + (size_t)source * topology_tile_count;
            int guard = 0;
            while (current != source && current >= 0 && guard++ < topology_tile_count)
            {
                int previous = parent[current];
                if (previous < 0 || previous == current)
                    break;
                int edge = topology_edge_between(current, previous);
                if (edge < 0)
                    break;
                bool forward = topology_edge_u[edge] == previous
                            && topology_edge_v[edge] == current;
                // +/- (edge + 1) avoids losing the sign for edge zero.
                signed_edges.push_back(forward ? edge + 1 : -(edge + 1));
                current = previous;
            }
        }
        previous_location = location;
    }
}

void TaskScheduler::run_local_repair(
    const std::vector<int> & agent_ids,
    std::vector<std::uint8_t> & matched,
    std::vector<int> & proposed_schedule,
    const Clock::time_point & deadline,
    PlanStats & stats)
{
    if (!local_repair_enabled || !topology_ready || Clock::now() >= deadline)
        return;
    const Clock::time_point started = Clock::now();

    // A task may be absent from an unmatched agent's spatially-limited pool.
    // Before 2-opt, try bounded 1-opt moves from a matched agent to an
    // unmatched free agent using the complete current objective. This changes
    // only proposals created in this call; opened assignments remain untouched.
    if (unmatched_repair_enabled)
    {
        int probes = 0;
        for (int to = 0; to < (int)agent_ids.size()
             && probes < unmatched_repair_cap && Clock::now() < deadline; ++to)
        {
            if (matched[to]) continue;
            int to_agent = agent_ids[to];
            for (int from = 0; from < (int)agent_ids.size()
                 && probes < unmatched_repair_cap && Clock::now() < deadline; ++from)
            {
                if (!matched[from]) continue;
                int from_agent = agent_ids[from];
                int task = proposed_schedule[from_agent];
                if (task < 0) continue;
                ++probes;
                long long old_cost = task_cost(from_agent, task, nullptr);
                long long new_cost = task_cost(to_agent, task, nullptr);
                if (new_cost >= old_cost || new_cost >= UNREACHABLE_COST)
                    continue;
                proposed_schedule[from_agent] = -1;
                proposed_schedule[to_agent] = task;
                matched[from] = 0;
                matched[to] = 1;
                free_agents.insert(from_agent);
                free_agents.erase(to_agent);
                ++stats.repair_reassignments;
                break;
            }
        }
    }
    std::vector<int> agents;
    for (int row = 0; row < (int)agent_ids.size(); ++row)
        if (matched[row] && proposed_schedule[agent_ids[row]] >= 0)
            agents.push_back(agent_ids[row]);
    const int effective_min_batch = directional_repair_enabled
        ? 2 : local_repair_min_batch;
    if ((int)agents.size() < effective_min_batch)
        return;

    const int m = (int)agents.size();
    std::vector<int> tasks(m);
    std::vector<long long> base_cost(m, UNREACHABLE_COST);
    std::vector<std::vector<int>> routes(m);
    std::vector<int> load = topology_edge_load;
    std::vector<double> forward_load = topology_edge_forward_load;
    std::vector<double> reverse_load = topology_edge_reverse_load;
    auto objective_without_topology = [&](int agent, int task) -> long long
    {
        auto it = env->task_pool.find(task);
        if (it == env->task_pool.end())
            return UNREACHABLE_COST;
        long long cost = task_cost(agent, task, nullptr);
        if (cost >= UNREACHABLE_COST)
            return cost;
        return cost - topology_penalty(env->curr_states.at(agent).location,
                                       it->second.locations)
                    - directional_penalty(env->curr_states.at(agent).location,
                                          it->second.locations)
                    - traffic_phase_penalty(env->curr_states.at(agent).location,
                                            it->second.locations);
    };
    for (int i = 0; i < m; ++i)
    {
        tasks[i] = proposed_schedule[agents[i]];
        auto task_it = env->task_pool.find(tasks[i]);
        if (task_it == env->task_pool.end())
            return;
        base_cost[i] = objective_without_topology(agents[i], tasks[i]);
        topology_route_steps(env->curr_states.at(agents[i]).location,
                             task_it->second.locations, routes[i]);
        for (int signed_edge : routes[i])
        {
            int edge = std::abs(signed_edge) - 1;
            if (edge >= 0 && edge < (int)load.size())
            {
                ++load[edge];
                if (signed_edge > 0) forward_load[edge] += 1.0;
                else reverse_load[edge] += 1.0;
            }
        }
    }

    auto edge_energy = [&](int edge, int edge_load) -> double
    {
        if (edge < 0 || edge >= (int)topology_edge_price.size())
            return 0.0;
        double price = topology_edge_price[edge];
        if (price <= 0.0)
            return 0.0;
        double x = (double)edge_load;
        return price * x * x / std::max(1, topology_edge_capacity[edge]);
    };

    auto direction_energy = [&](int edge, double forward, double reverse) -> double
    {
        if (!directional_repair_enabled || edge < 0
            || edge >= (int)topology_edge_price.size())
            return 0.0;
        // Same-direction traffic is intentionally free here. Only opposing
        // streams compete for a narrow boundary; old active assignments have
        // larger fixed load, encouraging newly assigned agents to detour.
        double price = 1.0 + topology_edge_price[edge];
        return directional_repair_weight * price * forward * reverse
             / std::max(1, topology_edge_capacity[edge]);
    };

    // Put the agents contributing most to currently-loaded bottlenecks first;
    // partners still range over the complete batch, so a peripheral route can
    // exchange its task with a hotspot route.
    std::vector<int> order(m);
    std::vector<double> contribution(m, 0.0);
    for (int i = 0; i < m; ++i)
    {
        order[i] = i;
        for (int signed_edge : routes[i])
        {
            int edge = std::abs(signed_edge) - 1;
            contribution[i] += topology_edge_price[edge]
                             * load[edge] / std::max(1, topology_edge_capacity[edge]);
            contribution[i] += direction_energy(edge, forward_load[edge], reverse_load[edge]);
        }
    }
    std::sort(order.begin(), order.end(), [&](int a, int b)
    {
        return contribution[a] != contribution[b]
            ? contribution[a] > contribution[b] : agents[a] < agents[b];
    });

    const int focus = std::min(64, m);
    std::vector<int> alt_i, alt_j;
    const int effective_attempt_cap = std::min(
        local_repair_attempt_cap, std::max(32, m * m * 4));
    for (int attempt = 0; attempt < effective_attempt_cap
         && Clock::now() < deadline; ++attempt)
    {
        int i = order[attempt % focus];
        int j = (attempt * 97 + attempt / focus + 17) % m;
        if (i == j)
            j = (j + 1) % m;
        ++stats.repair_attempts;

        auto task_i = env->task_pool.find(tasks[i]);
        auto task_j = env->task_pool.find(tasks[j]);
        if (task_i == env->task_pool.end() || task_j == env->task_pool.end())
            continue;
        long long swapped_i = objective_without_topology(agents[i], tasks[j]);
        long long swapped_j = objective_without_topology(agents[j], tasks[i]);
        if (swapped_i >= UNREACHABLE_COST || swapped_j >= UNREACHABLE_COST)
            continue;
        long long old_base = base_cost[i] + base_cost[j];
        long long new_base = swapped_i + swapped_j;
        long long allowance = std::max(2LL, (long long)std::ceil(
            std::max(0LL, old_base) * local_repair_max_base_pct / 100.0));
        if (new_base > old_base + allowance)
            continue;

        topology_route_steps(env->curr_states.at(agents[i]).location,
                             task_j->second.locations, alt_i);
        topology_route_steps(env->curr_states.at(agents[j]).location,
                             task_i->second.locations, alt_j);
        std::unordered_map<int, int> delta;
        std::unordered_map<int, int> forward_delta, reverse_delta;
        delta.reserve(routes[i].size() + routes[j].size()
                      + alt_i.size() + alt_j.size());
        auto add_delta = [&](const std::vector<int> & route, int amount)
        {
            for (int signed_edge : route)
            {
                int edge = std::abs(signed_edge) - 1;
                delta[edge] += amount;
                if (signed_edge > 0) forward_delta[edge] += amount;
                else reverse_delta[edge] += amount;
            }
        };
        add_delta(routes[i], -1); add_delta(routes[j], -1);
        add_delta(alt_i, 1); add_delta(alt_j, 1);
        double before = 0.0, after = 0.0;
        double direction_before = 0.0, direction_after = 0.0;
        for (const auto & item : delta)
        {
            int edge = item.first;
            before += edge_energy(edge, load[edge]);
            after += edge_energy(edge, load[edge] + item.second);
            direction_before += direction_energy(
                edge, forward_load[edge], reverse_load[edge]);
            direction_after += direction_energy(
                edge, forward_load[edge] + forward_delta[edge],
                reverse_load[edge] + reverse_delta[edge]);
        }
        before += direction_before;
        after += direction_after;
        if (after + 1e-9 >= before)
            continue;

        for (const auto & item : delta)
            load[item.first] += item.second;
        for (const auto & item : forward_delta)
            forward_load[item.first] += item.second;
        for (const auto & item : reverse_delta)
            reverse_load[item.first] += item.second;
        std::swap(tasks[i], tasks[j]);
        proposed_schedule[agents[i]] = tasks[i];
        proposed_schedule[agents[j]] = tasks[j];
        base_cost[i] = swapped_i;
        base_cost[j] = swapped_j;
        routes[i].swap(alt_i);
        routes[j].swap(alt_j);
        ++stats.repair_swaps;
        stats.repair_base_delta += new_base - old_base;
        stats.repair_energy_delta += before - after;
        stats.repair_direction_delta += direction_before - direction_after;
    }
    stats.repair_ms = std::chrono::duration<double, std::milli>(
        Clock::now() - started).count();
}

double TaskScheduler::active_congestion_gamma() const
{
    if (congestion_mode == CongestionMode::OFF)
        return 0.0;
    if (congestion_fixed_gamma >= 0.0)
        return congestion_fixed_gamma;
    return congestion_samples >= congestion_min_samples ? congestion_gamma : 0.0;
}

// One read-only probe of DefaultPlanner's shared get_h table; >= 0 means the
// (from, to) pair is already warm (exact BFS distance available). Shared by
// h_est and observation_h so the "is this pair warm" rule cannot drift
// between the assignment path and the telemetry path.
int TaskScheduler::warm_h_lookup(int from, int to) const
{
    auto ti = DefaultPlanner::global_heuristictable.find(to);
    if (ti != DefaultPlanner::global_heuristictable.end())
    {
        auto si = ti->second.htable.find(from);
        if (si != ti->second.htable.end())
            return si->second;
    }
    return -1;
}

// Side-effect-free counterpart of h_est for post-solve telemetry. It never
// grows a BFS table or mutates warm_want, so SHADOW mode cannot change later
// assignment behavior merely by observing it.
int TaskScheduler::observation_h(int from, int to) const
{
    if (alt_ready)
    {
        if (map_is_large)
            return alt_h(from, to);
        int warm = warm_h_lookup(from, to);
        return warm >= 0 ? warm : alt_h(from, to);
    }

    if (!map_is_large)
    {
        int warm = warm_h_lookup(from, to);
        if (warm >= 0)
            return warm;
    }
    return std::abs(from / env->cols - to / env->cols)
         + std::abs(from % env->cols - to % env->cols);
}

void TaskScheduler::warm_heuristic_pair(int from, int to, long long & pair_count)
{
    auto table = DefaultPlanner::global_heuristictable.find(to);
    long long before = table == DefaultPlanner::global_heuristictable.end()
        ? 0 : (long long)table->second.htable.size();
    DefaultPlanner::get_h(env, from, to);
    table = DefaultPlanner::global_heuristictable.find(to);
    if (table != DefaultPlanner::global_heuristictable.end())
        pair_count += std::max(0LL, (long long)table->second.htable.size() - before);
}

double TaskScheduler::congestion_feature(int pickup_loc, int pickup_distance) const
{
    if (pickup_loc < 0 || pickup_loc >= (int)env->map.size()
        || congestion_density_now.empty() || pickup_distance < 0)
        return 0.0;
    int r = pickup_loc / env->cols, c = pickup_loc % env->cols;
    int tile = (r / congestion_tile_size) * congestion_tile_cols
             + c / congestion_tile_size;
    if (tile < 0 || tile >= (int)congestion_density_now.size())
        return 0.0;
    return congestion_density_now[tile] * pickup_distance;
}

// Dynamic term shared by the real edge cost and candidate re-ranking.
// Congestion is the only ablation-proven online signal retained here.
long long TaskScheduler::dynamic_penalty(int pickup, int pickup_distance) const
{
    if (congestion_mode != CongestionMode::ON)
        return 0;
    return (long long)std::llround(active_congestion_gamma()
                                   * congestion_feature(pickup, pickup_distance));
}

int TaskScheduler::pickup_continuation_feature(
    int from, const std::vector<int> & locations) const
{
    if (continuation_weight <= 0 || locations.size() < 2 || from == locations[0])
        return 0;
    const int pickup = locations[0], next_goal = locations[1];
    const int pr = pickup / env->cols, pc = pickup % env->cols;
    const int dr[4] = {0, 1, 0, -1};
    const int dc[4] = {1, 0, -1, 0};
    int incoming = -1, outgoing = -1;
    int best_in = MAX_TIMESTEP, best_out = MAX_TIMESTEP;
    for (int dir = 0; dir < 4; ++dir)
    {
        int r = pr + dr[dir], c = pc + dc[dir];
        if (r < 0 || r >= env->rows || c < 0 || c >= env->cols)
            continue;
        int neighbor = r * env->cols + c;
        if (env->map[neighbor] != 0)
            continue;
        int to_neighbor = alt_ready ? alt_h(from, neighbor)
                                    : std::abs(from / env->cols - r)
                                    + std::abs(from % env->cols - c);
        if (to_neighbor < best_in)
        {
            best_in = to_neighbor;
            incoming = (dir + 2) % 4; // neighbor -> pickup
        }
        int from_neighbor = alt_ready ? alt_h(neighbor, next_goal)
                                      : std::abs(r - next_goal / env->cols)
                                      + std::abs(c - next_goal % env->cols);
        if (from_neighbor < best_out)
        {
            best_out = from_neighbor;
            outgoing = dir; // pickup -> neighbor
        }
    }
    if (incoming < 0 || outgoing < 0)
        return 0;
    if (incoming == outgoing)
        return 0;
    return (incoming + 2) % 4 == outgoing ? 2 : 1;
}

void TaskScheduler::update_congestion_model()
{
    if (congestion_mode == CongestionMode::OFF)
        return;

    // A proposal becomes an observation only after TaskManager has accepted
    // it and the next SharedEnvironment snapshot echoes the same assignment.
    // This removes one communication window of variable lag from duration.
    for (int agent_id = 0; agent_id < (int)assignment_observations.size(); ++agent_id)
    {
        AssignmentObservation & obs = assignment_observations[agent_id];
        if (!obs.pending || agent_id >= (int)env->curr_task_schedule.size())
            continue;
        int accepted = env->curr_task_schedule[agent_id];
        if (accepted == obs.task_id)
        {
            obs.start_timestep = env->system_timestep;
            obs.pending = false;
        }
        else if (accepted >= 0)
        {
            // Validator/external state chose another task; never attribute its
            // duration to the proposal we recorded.
            obs = AssignmentObservation();
        }
    }

    // A newly free agent has just completed the task recorded when it was
    // assigned. Convert wall ticks to nominal action steps before fitting, so
    // max_counter does not masquerade as congestion.
    for (int agent_id : env->new_freeagents)
    {
        if (agent_id < 0 || agent_id >= (int)assignment_observations.size())
            continue;
        AssignmentObservation & obs = assignment_observations[agent_id];
        if (obs.task_id < 0 || obs.start_timestep < 0)
            continue;
        int elapsed = env->system_timestep - obs.start_timestep;
        if (!obs.pending && elapsed > 0)
        {
            double actual_steps = (double)elapsed / std::max(1, env->max_counter);
            double residual = actual_steps - obs.base_distance;
            // Centered online regression gives an intercept to global delay,
            // rotations, and planner overhead; gamma only explains the part
            // that co-varies with pickup-region density.
            ++congestion_samples;
            double dx = obs.feature - congestion_mean_x;
            congestion_mean_x += dx / congestion_samples;
            double dy = residual - congestion_mean_y;
            congestion_mean_y += dy / congestion_samples;
            congestion_sxx += dx * (obs.feature - congestion_mean_x);
            congestion_sxy += dx * (residual - congestion_mean_y);
            if (congestion_fixed_gamma < 0.0 && congestion_samples >= congestion_min_samples)
            {
                const double ridge = 1.0;
                double fitted = congestion_sxy / (congestion_sxx + ridge);
                congestion_gamma = std::max(0.0, std::min(50.0, fitted));
            }
        }
        obs = AssignmentObservation();
    }

    std::fill(congestion_density_now.begin(), congestion_density_now.end(), 0.0);
    congestion_counts.assign(congestion_density_now.size(), 0);
    std::vector<int> & counts = congestion_counts; // reused member: no per-call alloc
    const std::vector<State> & states = env->system_states.size() == (size_t)env->num_of_agents
        ? env->system_states : env->curr_states;
    for (const State & state : states)
    {
        int loc = state.location;
        if (loc < 0 || loc >= (int)env->map.size())
            continue;
        int r = loc / env->cols, c = loc % env->cols;
        int tile = (r / congestion_tile_size) * congestion_tile_cols
                 + c / congestion_tile_size;
        if (tile >= 0 && tile < (int)counts.size())
            ++counts[tile];
    }
    congestion_density_max_now = 0.0;
    for (int tile = 0; tile < (int)counts.size(); ++tile)
    {
        if (congestion_free_cells[tile] > 0)
            congestion_density_now[tile] = (double)counts[tile] / congestion_free_cells[tile];
        congestion_density_max_now = std::max(congestion_density_max_now,
                                               congestion_density_now[tile]);
    }
}

void TaskScheduler::record_assignment_observation(int agent_id, int task_id,
                                                  long long objective_cost)
{
    if (congestion_mode == CongestionMode::OFF || objective_cost >= UNREACHABLE_COST
        || agent_id < 0 || agent_id >= (int)assignment_observations.size())
        return;
    const TaskPool & task_pool = env->task_pool;
    auto task_it = task_pool.find(task_id);
    if (task_it == task_pool.end() || task_it->second.locations.empty())
        return;
    const State & state = env->curr_states.at(agent_id);
    int from = state.location;
    int pickup = task_it->second.locations.front();
    int pickup_distance = observation_h(from, pickup);
    if (pickup_distance >= MAX_TIMESTEP)
        return;
    double feature = congestion_feature(pickup, pickup_distance);
    // Back out the congestion term task_cost added on top of distance + tail.
    long long applied_penalty = dynamic_penalty(pickup, pickup_distance);
    if (applied_penalty >= UNREACHABLE_COST)
        return;
    long long applied_topology = topology_penalty(from, task_it->second.locations);
    long long applied_direction = directional_penalty(from, task_it->second.locations);
    long long applied_phase = traffic_phase_penalty(from, task_it->second.locations);
    long long applied_aging = task_aging_bonus(task_it->second);
    long long base_tail = task_tail(task_id, nullptr);
    long long delivery_extra = base_tail >= UNREACHABLE_COST ? 0
        : (long long)std::llround(
            (effective_delivery_weight(task_it->second.locations) - 1.0) * base_tail);
    double base = (double)(objective_cost
                - (long long)(pickup_weight - 1) * pickup_distance
                - applied_penalty
                - applied_topology
                - applied_direction
                - applied_phase
                + applied_aging
                - delivery_extra
                - (long long)continuation_weight
                    * pickup_continuation_feature(from, task_it->second.locations));
    AssignmentObservation & obs = assignment_observations[agent_id];
    obs.task_id = task_id;
    obs.start_timestep = env->system_timestep;
    obs.base_distance = std::max(0.0, base);
    obs.feature = feature;
    obs.pending = true;
}

// The exact value when the pair is warm, the ALT bound when it is not. A warm
// pair is one whose get_h table already expanded past `from`: one hash lookup.
// A cold pair used to trigger the expansion right here, inside the build
// budget -- that lazy BFS is what starved the first ~8 cycles on warehouse
// (h_empty ~20k). Now the bound answers immediately and the pair is queued for
// the post-solve warm-up, which pays the same expansion out of leftover time.
// Until it warms, this edge reads slightly cheap next to exact edges; that
// mild bias for a cycle or two beats rows that never get built at all.
int TaskScheduler::h_est(int from, int to, ParScratch * scratch)
{
    // Without ALT tables this is stock get_h. Worker threads only reach this
    // branch on large maps, where get_h is pure Manhattan (no shared table);
    // the parallel phase is gated on (alt_ready || map_is_large) for exactly
    // that reason.
    if (!alt_ready)
        return DefaultPlanner::get_h(env, from, to);

    // On a large map stock get_h never creates a table: it immediately returns
    // Manhattan.  ALT is therefore the final estimate here, not a temporary
    // cold bound, and queueing a warm-up request would just repeat a no-op on
    // every cycle.  This branch is immutable and safe for parallel row builds.
    if (map_is_large)
        return alt_h(from, to);

    int warm = warm_h_lookup(from, to);
    if (warm >= 0)
        return warm;
    if (scratch != nullptr)
    {
        // Worker thread: the shared warm_want/cold_hits members are off
        // limits; record into the per-worker scratch, merged after join.
        if ((int)scratch->cold_pairs.size() < PAR_COLD_CAP)
            scratch->cold_pairs.emplace_back(to, from);
        scratch->cold_hits++;
        return alt_h(from, to);
    }
    // Refresh an already-queued target with the newest source; new targets
    // only enter while the queue is under its cap (see WARM_WANT_CAP).
    auto wi = warm_want.find(to);
    if (wi != warm_want.end())
        wi->second = from;
    else if ((int)warm_want.size() < WARM_WANT_CAP)
        warm_want.emplace(to, from);
    cold_hits++;
    return alt_h(from, to);
}

// Cost of one agent walking the task's errands in order, from its current
// position. pickup_weight=1 mirrors the default makespan formula exactly;
// larger experimental weights favor finishing more short pickup cycles.
long long TaskScheduler::task_cost(int agent_id, int task_id, ParScratch * scratch)
{
    const std::vector<State> & curr_states = env->curr_states;
    const TaskPool & task_pool = env->task_pool;
    const auto & locs = task_pool.at(task_id).locations;
    if (locs.empty())
        return UNREACHABLE_COST;
    int from = curr_states.at(agent_id).location;
    int pickup = locs.front();
    int pickup_distance = h_est(from, pickup, scratch);
    if (pickup_distance >= MAX_TIMESTEP)
        return UNREACHABLE_COST;

    long long dist = (long long)pickup_weight * pickup_distance;
    dist += dynamic_penalty(pickup, pickup_distance);

    // Bucket rows call tail_of_task before task_cost. Reuse that immutable
    // agent-independent value instead of evaluating 1-4 ALT hops again for
    // every kept edge; dense/cold paths simply compute it here as before.
    const auto & cache = scratch != nullptr ? scratch->tail_cache : task_tail_cache;
    auto cached = cache.find(task_id);
    long long tail = cached != cache.end() ? cached->second : task_tail(task_id, scratch);
    if (tail >= UNREACHABLE_COST)
        return UNREACHABLE_COST;
    long long weighted_tail = (long long)std::llround(
        effective_delivery_weight(locs) * tail);
    long long cost = dist + weighted_tail + topology_penalty(from, locs)
                   + directional_penalty(from, locs)
                   + traffic_phase_penalty(from, locs)
                   + (long long)continuation_weight
                     * pickup_continuation_feature(from, locs);
    return std::max(0LL, cost - task_aging_bonus(task_pool.at(task_id)));
}

// The agent-independent part of task_cost: the chain from the first
// errand through the rest. It stays inside the matching edge cost, but not the
// geometric kept-K ranking: putting this agent-independent value in that rank
// homogenizes candidate sets and was measured to cause Hall violations.
long long TaskScheduler::task_tail(int task_id, ParScratch * scratch)
{
    const TaskPool & task_pool = env->task_pool;
    const auto & locs = task_pool.at(task_id).locations;
    long long tail = 0;
    for (size_t idx = 1; idx < locs.size(); ++idx)
    {
        int h = h_est(locs[idx - 1], locs[idx], scratch);
        if (h >= MAX_TIMESTEP)
            return UNREACHABLE_COST;
        tail += h;
    }
    return tail;
}

void TaskScheduler::initialize_task_spatial_index()
{
    task_spatial_index.initialize(env->rows, env->cols, heap_bucket_size);
}

void TaskScheduler::spatial_insert_task(int task_id)
{
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end() || it->second.locations.empty())
        return;
    task_spatial_index.insert(task_id, it->second.locations.front());
}

// Winner-style task allocation: each free agent owns a sorted candidate pool;
// the first candidate of every pool enters one global min-heap. If a popped
// task was already taken, only that agent advances to its next candidate. The
// spatial index prevents pool construction from scanning all free tasks, and
// exhausted overlapping pools are refilled from the now-smaller live index.
void TaskScheduler::plan_heap(int limit, std::vector<int> & proposed_schedule, PlanStats & stats)
{
    const Clock::time_point start = Clock::now();
    const int effective_limit = std::max(0, limit - 2);
    const Clock::time_point endtime = start + std::chrono::milliseconds(effective_limit);
    const Clock::time_point build_deadline = start
        + std::chrono::milliseconds(effective_limit * 70 / 100);

    update_congestion_model();
    update_topology_load();
    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    for (int task_id : env->new_tasks)
    {
        free_tasks.insert(task_id);
        spatial_insert_task(task_id);
    }

    cold_hits = 0;
    warmed_now = 0;
    stats.free_agents = (int)free_agents.size();
    stats.free_tasks = (int)free_tasks.size();
    stats.rows_total = stats.free_agents;
    stats.rows_built = 0;
    stats.edges = 0;
    stats.matched = 0;
    stats.fb_matched = 0;
    stats.pre = 0;
    stats.spatial_tasks = task_spatial_index.size();
    stats.spatial_buckets = task_spatial_index.bucket_count();
    stats.spatial_bytes = task_spatial_index.approximate_bytes();

    struct Candidate
    {
        int task_id = -1;
        long long cost = UNREACHABLE_COST;
    };
    struct PoolBuildResult
    {
        int bucket_scans = 0;
        int task_scans = 0;
        int evaluated = 0;
        int admission_rejected = 0;
    };

    std::vector<int> agent_ids(free_agents.begin(), free_agents.end());
    std::sort(agent_ids.begin(), agent_ids.end());
    std::rotate(agent_ids.begin(),
                std::lower_bound(agent_ids.begin(), agent_ids.end(), rr_cursor),
                agent_ids.end());
    const int n = (int)agent_ids.size();
    std::vector<std::vector<Candidate>> pools(n);
    std::vector<PoolBuildResult> pool_stats(n);

    auto build_pool = [&](int row, ParScratch * scratch,
                          const Clock::time_point & deadline)
    {
        std::vector<Candidate> & pool = pools[row];
        pool.clear();
        SchedulerTaskSpatialIndex::GatherStats gather_stats;
        const int gather_count = std::min((int)free_tasks.size(),
                                          std::max(heap_pool_size, heap_pool_size * 2));
        std::vector<int> gathered = task_spatial_index.gather_nearest(
            env->curr_states.at(agent_ids[row]).location, gather_count,
            free_tasks, deadline, &gather_stats);
        pool_stats[row].bucket_scans += gather_stats.buckets_scanned;
        pool_stats[row].task_scans += gather_stats.tasks_scanned;
        pool.reserve(std::min(heap_pool_size, (int)gathered.size()));
        for (size_t i = 0; i < gathered.size(); ++i)
        {
            if ((i & 63) == 63 && Clock::now() >= deadline)
                break;
            auto task_it = env->task_pool.find(gathered[i]);
            if (task_it != env->task_pool.end()
                && admission_blocked(agent_ids[row], task_it->second))
            {
                ++pool_stats[row].admission_rejected;
                continue;
            }
            long long cost = task_cost(agent_ids[row], gathered[i], scratch);
            ++pool_stats[row].evaluated;
            if (cost < UNREACHABLE_COST)
                pool.push_back(Candidate{gathered[i], cost});
        }
        int keep = std::min(heap_pool_size, (int)pool.size());
        if (keep < (int)pool.size())
        {
            std::partial_sort(pool.begin(), pool.begin() + keep, pool.end(),
                [](const Candidate & a, const Candidate & b)
                {
                    return a.cost != b.cost ? a.cost < b.cost : a.task_id < b.task_id;
                });
            pool.resize(keep);
        }
        else
            std::sort(pool.begin(), pool.end(),
                [](const Candidate & a, const Candidate & b)
                {
                    return a.cost != b.cost ? a.cost < b.cost : a.task_id < b.task_id;
                });
    };

    const bool run_parallel = parallel_enabled && worker_count > 1
                              && n >= PAR_MIN_ROWS && (alt_ready || map_is_large);
    if (!run_parallel)
    {
        for (int row = 0; row < n && Clock::now() < build_deadline; ++row)
        {
            build_pool(row, nullptr, build_deadline);
            ++stats.rows_built;
        }
    }
    else
    {
        const int workers = std::max(1, std::min(worker_count, n));
        std::vector<ParScratch> scratch(workers);
        std::atomic<int> cursor(0), built(0);
        auto worker_loop = [&](int worker)
        {
            try
            {
                for (;;)
                {
                    if (Clock::now() >= build_deadline) break;
                    int row = cursor.fetch_add(1, std::memory_order_relaxed);
                    if (row >= n) break;
                    build_pool(row, &scratch[worker], build_deadline);
                    built.fetch_add(1, std::memory_order_relaxed);
                }
            }
            catch (...)
            {
            }
        };
        std::vector<std::thread> threads;
        threads.reserve(workers - 1);
        for (int worker = 1; worker < workers; ++worker)
            threads.emplace_back(worker_loop, worker);
        worker_loop(0);
        for (std::thread & thread : threads)
            thread.join();
        stats.rows_built = built.load();
        for (const ParScratch & s : scratch)
        {
            cold_hits += s.cold_hits;
            for (const auto & item : s.tail_cache)
                task_tail_cache.emplace(item.first, item.second);
            for (const auto & pair : s.cold_pairs)
            {
                auto it = warm_want.find(pair.first);
                if (it != warm_want.end()) it->second = pair.second;
                else if ((int)warm_want.size() < WARM_WANT_CAP)
                    warm_want.emplace(pair.first, pair.second);
            }
        }
    }

    const Clock::time_point build_end = Clock::now();
    stats.build_ms = std::chrono::duration<double, std::milli>(build_end - start).count();

    typedef std::tuple<long long, int, int, int> HeapNode;
    std::priority_queue<HeapNode, std::vector<HeapNode>, std::greater<HeapNode>> heap;
    std::vector<int> cursor(n, 0), refills(n, 0);
    std::vector<std::uint8_t> matched(n, 0);
    for (int row = 0; row < n; ++row)
        if (!pools[row].empty())
            heap.emplace(pools[row][0].cost, row, 0, pools[row][0].task_id);
    stats.heap_peak = (int)heap.size();

    std::vector<std::tuple<int, int, long long>> pending_observations;
    if (congestion_mode != CongestionMode::OFF)
        pending_observations.reserve(n);

    while (!heap.empty() && !free_tasks.empty() && Clock::now() < endtime)
    {
        HeapNode node = heap.top();
        heap.pop();
        ++stats.heap_pops;
        const long long cost = std::get<0>(node);
        const int row = std::get<1>(node);
        const int position = std::get<2>(node);
        const int task_id = std::get<3>(node);
        if (matched[row] || position != cursor[row])
        {
            ++stats.heap_stale;
            continue;
        }
        if (free_tasks.find(task_id) != free_tasks.end())
        {
            int agent_id = agent_ids[row];
            proposed_schedule[agent_id] = task_id;
            matched[row] = 1;
            free_agents.erase(agent_id);
            free_tasks.erase(task_id);
            task_spatial_index.erase(task_id);
            task_tail_cache.erase(task_id);
            ++stats.matched;
            if (congestion_mode != CongestionMode::OFF)
                pending_observations.emplace_back(agent_id, task_id, cost);
            continue;
        }

        ++stats.heap_stale;
        ++cursor[row];
        while (cursor[row] < (int)pools[row].size()
               && free_tasks.find(pools[row][cursor[row]].task_id) == free_tasks.end())
        {
            ++cursor[row];
            ++stats.heap_stale;
        }
        if (cursor[row] >= (int)pools[row].size()
            && refills[row] < heap_refill_limit && Clock::now() < endtime)
        {
            ++refills[row];
            ++stats.heap_refills;
            build_pool(row, nullptr, endtime);
            cursor[row] = 0;
        }
        if (cursor[row] < (int)pools[row].size())
        {
            const Candidate & next = pools[row][cursor[row]];
            heap.emplace(next.cost, row, cursor[row], next.task_id);
            stats.heap_peak = std::max(stats.heap_peak, (int)heap.size());
        }
    }

    int first_unserved = -1;
    stats.rows_empty = 0;
    for (int row = 0; row < n; ++row)
    {
        if (pools[row].empty()) ++stats.rows_empty;
        if (!matched[row])
        {
            proposed_schedule[agent_ids[row]] = -1;
            if (first_unserved < 0) first_unserved = agent_ids[row];
        }
    }
    const int unserved = n - stats.matched;
    stats.rows_left = !free_tasks.empty() && Clock::now() >= endtime ? unserved : 0;
    stats.sat = !free_tasks.empty() && Clock::now() < endtime
        ? std::max(0, unserved - std::max(0, stats.rows_total - stats.rows_built)) : 0;
    if (first_unserved >= 0)
        rr_cursor = first_unserved;

    if (local_repair_enabled && topology_ready)
    {
        Clock::time_point repair_deadline = std::min(
            endtime - std::chrono::milliseconds(20),
            Clock::now() + std::chrono::milliseconds(local_repair_ms));
        run_local_repair(agent_ids, matched, proposed_schedule,
                         repair_deadline, stats);
        // Matching recorded observations before the final task ids were known.
        // Rebuild them from the repaired schedule so online telemetry never
        // attributes one task's duration/cost to another task.
        if (congestion_mode != CongestionMode::OFF)
        {
            pending_observations.clear();
            for (int row = 0; row < n; ++row)
            {
                if (!matched[row]) continue;
                int agent = agent_ids[row];
                int task = proposed_schedule[agent];
                if (task >= 0)
                    pending_observations.emplace_back(
                        agent, task, task_cost(agent, task, nullptr));
            }
        }
    }

    for (const auto & observation : pending_observations)
    {
        if (Clock::now() >= endtime - std::chrono::milliseconds(2)) break;
        record_assignment_observation(std::get<0>(observation), std::get<1>(observation),
                                      std::get<2>(observation));
    }

    long long pool_capacity = 0;
    for (const std::vector<Candidate> & pool : pools)
        pool_capacity += (long long)pool.capacity();
    for (const PoolBuildResult & item : pool_stats)
    {
        stats.spatial_bucket_scans += item.bucket_scans;
        stats.spatial_task_scans += item.task_scans;
        stats.edges += item.evaluated;
        stats.admission_rejected += item.admission_rejected;
    }
    stats.candidate_bytes = pool_capacity * (long long)sizeof(Candidate)
                          + (long long)stats.heap_peak * (long long)sizeof(HeapNode);
    stats.spatial_tasks = task_spatial_index.size();
    stats.spatial_bytes = task_spatial_index.approximate_bytes();
    stats.solve_ms = std::chrono::duration<double, std::milli>(Clock::now() - build_end).count();

    // HEAP exists to return the scheduler's saved time to the planner. Unlike
    // Hungarian, never let heuristic warming consume the entire remaining
    // scheduler budget; a tiny configurable slice preserves some exact-cost
    // progress without turning a ~40ms assignment back into a ~470ms call.
    if (heap_warm_ms > 0 && alt_ready && !map_is_large && !warm_want.empty())
    {
        long long ght_pairs = 0;
        for (const auto & item : DefaultPlanner::global_heuristictable)
            ght_pairs += (long long)item.second.htable.size();
        const Clock::time_point warm_stop = std::min(
            endtime - std::chrono::milliseconds(20),
            Clock::now() + std::chrono::milliseconds(heap_warm_ms));
        auto it = warm_want.begin();
        while (it != warm_want.end() && warmed_now < 64
               && ght_pairs < GHT_PAIR_BUDGET && Clock::now() < warm_stop)
        {
            warm_heuristic_pair(it->second, it->first, ght_pairs);
            it = warm_want.erase(it);
            ++warmed_now;
        }
    }
    stats.cold = cold_hits;
    stats.warmed = warmed_now;
}

// Last-resort degradation for a throw during preprocessing: drop every
// optional layer and leave the baseline sparse matcher (h_est falls through
// to stock get_h / Manhattan when alt_ready is false). All cleared state is
// scheduler-owned; the locked planner/env are untouched.
void TaskScheduler::disable_optional_layers(const char * why)
{
    std::fprintf(stderr,
                 "SCHEDINIT ERROR (%s): disabling optional scheduler layers, keeping baseline matching\n",
                 why != nullptr ? why : "unknown");
    congestion_mode = CongestionMode::OFF;
    topology_mode = TopologyMode::OFF;
    topology_ready = false;
    parallel_enabled = false;
    alt_ready = false;
    std::vector<std::vector<int>>().swap(alt_dist);
    std::vector<int>().swap(alt_component);
    alt_component_count = 0;
    congestion_free_cells.clear();
    congestion_density_now.clear();
    congestion_counts.clear();
    assignment_observations.clear();
    topology_tile_open.clear();
    topology_graph.clear();
    topology_edge_u.clear();
    topology_edge_v.clear();
    topology_edge_capacity.clear();
    topology_edge_price.clear();
    topology_edge_load.clear();
    topology_edge_forward_load.clear();
    topology_edge_reverse_load.clear();
    topology_edge_forward_delivery_load.clear();
    topology_edge_reverse_delivery_load.clear();
    topology_edge_phase.clear();
    topology_edge_phase_since.clear();
    active_task_id.clear();
    active_task_start.clear();
    topology_parent.clear();
}

void TaskScheduler::initialize(int preprocess_time_limit)
{
    const char * m = std::getenv("LORR_SCHEDULER");
    if (m != nullptr && std::strcmp(m, "greedy") == 0)
        mode = Mode::GREEDY;
    else if (m != nullptr && std::strcmp(m, "heap") == 0)
        mode = Mode::HEAP;
    else
        mode = Mode::HUNGARIAN;

    const char * t = std::getenv("LORR_SCHED_TRACE");
    trace = (t != nullptr && std::strcmp(t, "1") == 0);

    const char * pickup = std::getenv("LORR_PICKUP_WEIGHT");
    if (pickup != nullptr && std::atoi(pickup) >= 1)
        pickup_weight = std::min(20, std::atoi(pickup));

    const char * delivery = std::getenv("LORR_DELIVERY_WEIGHT");
    if (delivery != nullptr)
    {
        char * end = nullptr;
        errno = 0;
        double value = std::strtod(delivery, &end);
        if (errno == 0 && end != delivery && *end == '\0'
            && std::isfinite(value) && value >= 0.25 && value <= 10.0)
            delivery_weight = value;
    }
    const char * dynamic_completion = std::getenv("LORR_DYNAMIC_COMPLETION");
    dynamic_completion_enabled = dynamic_completion != nullptr
        && (std::strcmp(dynamic_completion, "1") == 0
            || std::strcmp(dynamic_completion, "on") == 0);
    const char * dynamic_gain = std::getenv("LORR_DYNAMIC_DELIVERY_GAIN");
    if (dynamic_gain != nullptr)
    {
        char * end = nullptr;
        errno = 0;
        double value = std::strtod(dynamic_gain, &end);
        if (errno == 0 && end != dynamic_gain && *end == '\0'
            && std::isfinite(value) && value >= 0.0 && value <= 5.0)
            dynamic_delivery_gain = value;
    }
    const char * task_aging = std::getenv("LORR_TASK_AGING");
    task_aging_enabled = task_aging != nullptr
        && (std::strcmp(task_aging, "1") == 0
            || std::strcmp(task_aging, "on") == 0);
    const char * task_aging_weight_env = std::getenv("LORR_TASK_AGING_WEIGHT");
    if (task_aging_weight_env != nullptr)
    {
        char * end = nullptr;
        errno = 0;
        double value = std::strtod(task_aging_weight_env, &end);
        if (errno == 0 && end != task_aging_weight_env && *end == '\0'
            && std::isfinite(value) && value >= 0.0 && value <= 10.0)
            task_aging_weight = value;
    }

    const char * continuation = std::getenv("LORR_CONTINUATION_WEIGHT");
    if (continuation != nullptr && std::atoi(continuation) >= 0)
        continuation_weight = std::min(100, std::atoi(continuation));

    const char * heap_pool = std::getenv("LORR_HEAP_POOL");
    if (heap_pool != nullptr && std::atoi(heap_pool) > 0)
        heap_pool_size = std::min(4096, std::atoi(heap_pool));

    const char * heap_bucket = std::getenv("LORR_HEAP_BUCKET");
    if (heap_bucket != nullptr && std::atoi(heap_bucket) >= 2)
        heap_bucket_size = std::min(256, std::atoi(heap_bucket));

    const char * heap_refills = std::getenv("LORR_HEAP_REFILLS");
    if (heap_refills != nullptr && std::atoi(heap_refills) >= 0)
        heap_refill_limit = std::min(64, std::atoi(heap_refills));

    const char * heap_warm = std::getenv("LORR_HEAP_WARM_MS");
    if (heap_warm != nullptr && std::atoi(heap_warm) >= 0)
        heap_warm_ms = std::min(100, std::atoi(heap_warm));

    // Congestion can run in shadow mode to collect observations without
    // changing assignment costs.
    switch (read_env_mode("LORR_CONGESTION"))
    {
        case EnvMode::UNSET:  break;
        case EnvMode::ON:     congestion_mode = CongestionMode::ON; break;
        case EnvMode::SHADOW: congestion_mode = CongestionMode::SHADOW; break;
        default:              congestion_mode = CongestionMode::OFF; break;
    }

    const char * congestion_tile = std::getenv("LORR_CONGESTION_TILE");
    if (congestion_tile != nullptr && std::atoi(congestion_tile) >= 4)
        congestion_tile_size = std::min(64, std::atoi(congestion_tile));

    const char * congestion_min = std::getenv("LORR_CONGESTION_MIN_SAMPLES");
    if (congestion_min != nullptr && std::atoi(congestion_min) >= 1)
        congestion_min_samples = std::min(100000, std::atoi(congestion_min));

    const char * congestion_gamma_env = std::getenv("LORR_CONGESTION_GAMMA");
    if (congestion_gamma_env != nullptr)
    {
        char * end = nullptr;
        errno = 0;
        double value = std::strtod(congestion_gamma_env, &end);
        if (errno == 0 && end != congestion_gamma_env && *end == '\0'
            && std::isfinite(value) && value >= 0.0 && value <= 50.0)
            congestion_fixed_gamma = value;
    }

    switch (read_env_mode("LORR_TOPOLOGY"))
    {
        case EnvMode::ON:     topology_mode = TopologyMode::ON; break;
        case EnvMode::AUTO:   topology_mode = TopologyMode::AUTO; break;
        case EnvMode::SHADOW: topology_mode = TopologyMode::SHADOW; break;
        default:              topology_mode = TopologyMode::OFF; break;
    }
    const char * topology_tile = std::getenv("LORR_TOPOLOGY_TILE");
    if (topology_tile != nullptr && std::atoi(topology_tile) >= 4)
        topology_tile_size = std::min(32, std::atoi(topology_tile));
    const char * topology_max_tiles_env = std::getenv("LORR_TOPOLOGY_MAX_TILES");
    if (topology_max_tiles_env != nullptr && std::atoi(topology_max_tiles_env) >= 256)
        topology_max_tiles = std::min(8192, std::atoi(topology_max_tiles_env));
    const char * topology_weight_env = std::getenv("LORR_TOPOLOGY_WEIGHT");
    if (topology_weight_env != nullptr)
    {
        char * end = nullptr;
        errno = 0;
        double value = std::strtod(topology_weight_env, &end);
        if (errno == 0 && end != topology_weight_env && *end == '\0'
            && std::isfinite(value) && value >= 0.0 && value <= 100.0)
            topology_weight = value;
    }
    const char * repair = std::getenv("LORR_LOCAL_REPAIR");
    local_repair_enabled = repair != nullptr
        && (std::strcmp(repair, "1") == 0 || std::strcmp(repair, "on") == 0);
    const char * repair_ms = std::getenv("LORR_LOCAL_REPAIR_MS");
    if (repair_ms != nullptr && std::atoi(repair_ms) >= 0)
        local_repair_ms = std::min(100, std::atoi(repair_ms));
    const char * repair_attempts = std::getenv("LORR_LOCAL_REPAIR_ATTEMPTS");
    if (repair_attempts != nullptr && std::atoi(repair_attempts) >= 0)
        local_repair_attempt_cap = std::min(100000, std::atoi(repair_attempts));
    const char * repair_pct = std::getenv("LORR_LOCAL_REPAIR_MAX_PCT");
    if (repair_pct != nullptr)
    {
        char * end = nullptr;
        errno = 0;
        double value = std::strtod(repair_pct, &end);
        if (errno == 0 && end != repair_pct && *end == '\0'
            && std::isfinite(value) && value >= 0.0 && value <= 25.0)
            local_repair_max_base_pct = value;
    }
    const char * directional = std::getenv("LORR_DIRECTIONAL_REPAIR");
    directional_repair_enabled = directional != nullptr
        && (std::strcmp(directional, "1") == 0
            || std::strcmp(directional, "on") == 0);
    const char * directional_weight = std::getenv("LORR_DIRECTIONAL_WEIGHT");
    if (directional_weight != nullptr)
    {
        char * end = nullptr;
        errno = 0;
        double value = std::strtod(directional_weight, &end);
        if (errno == 0 && end != directional_weight && *end == '\0'
            && std::isfinite(value) && value >= 0.0 && value <= 100.0)
            directional_repair_weight = value;
    }
    const char * directional_age = std::getenv("LORR_DIRECTIONAL_AGE_SCALE");
    if (directional_age != nullptr && std::atoi(directional_age) >= 1)
        directional_age_scale = std::min(10000, std::atoi(directional_age));
    const char * portal_delivery = std::getenv("LORR_PORTAL_DELIVERY");
    portal_delivery_enabled = portal_delivery != nullptr
        && (std::strcmp(portal_delivery, "1") == 0
            || std::strcmp(portal_delivery, "on") == 0);
    const char * portal_gain = std::getenv("LORR_PORTAL_DELIVERY_GAIN");
    if (portal_gain != nullptr)
    {
        char * end = nullptr;
        errno = 0;
        double value = std::strtod(portal_gain, &end);
        if (errno == 0 && end != portal_gain && *end == '\0'
            && std::isfinite(value) && value >= 0.0 && value <= 20.0)
            portal_delivery_gain = value;
    }
    if (portal_delivery_enabled)
        directional_repair_enabled = true;
    const char * entropy = std::getenv("LORR_DIRECTIONAL_ENTROPY");
    directional_entropy_enabled = entropy != nullptr
        && (std::strcmp(entropy, "1") == 0
            || std::strcmp(entropy, "on") == 0);
    const char * entropy_weight = std::getenv("LORR_ENTROPY_WEIGHT");
    if (entropy_weight != nullptr)
    {
        char * end = nullptr;
        errno = 0;
        double value = std::strtod(entropy_weight, &end);
        if (errno == 0 && end != entropy_weight && *end == '\0'
            && std::isfinite(value) && value >= 0.0 && value <= 100.0)
            directional_entropy_weight = value;
    }
    if (directional_entropy_enabled)
        directional_repair_enabled = true;
    const char * traffic_phase = std::getenv("LORR_TRAFFIC_PHASE");
    traffic_phase_enabled = traffic_phase != nullptr
        && (std::strcmp(traffic_phase, "1") == 0
            || std::strcmp(traffic_phase, "on") == 0);
    const char * traffic_weight = std::getenv("LORR_TRAFFIC_PHASE_WEIGHT");
    if (traffic_weight != nullptr)
    {
        char * end = nullptr;
        errno = 0;
        double value = std::strtod(traffic_weight, &end);
        if (errno == 0 && end != traffic_weight && *end == '\0'
            && std::isfinite(value) && value >= 0.0 && value <= 100.0)
            traffic_phase_weight = value;
    }
    const char * phase_min = std::getenv("LORR_TRAFFIC_PHASE_MIN");
    if (phase_min != nullptr && std::atoi(phase_min) >= 1)
        traffic_phase_min_ticks = std::min(10000, std::atoi(phase_min));
    const char * phase_max = std::getenv("LORR_TRAFFIC_PHASE_MAX");
    if (phase_max != nullptr && std::atoi(phase_max) >= 1)
        traffic_phase_max_ticks = std::max(
            traffic_phase_min_ticks, std::min(10000, std::atoi(phase_max)));
    const char * unmatched_repair = std::getenv("LORR_UNMATCHED_REPAIR");
    unmatched_repair_enabled = unmatched_repair != nullptr
        && (std::strcmp(unmatched_repair, "1") == 0
            || std::strcmp(unmatched_repair, "on") == 0);
    if (unmatched_repair_enabled)
        local_repair_enabled = true;
    const char * admission = std::getenv("LORR_ADMISSION_CONTROL");
    admission_control_enabled = admission != nullptr
        && (std::strcmp(admission, "1") == 0
            || std::strcmp(admission, "on") == 0);
    const char * admission_threshold = std::getenv("LORR_ADMISSION_THRESHOLD");
    if (admission_threshold != nullptr && std::atoll(admission_threshold) >= 0)
        admission_red_threshold = std::min(1000LL, std::atoll(admission_threshold));
    const char * admission_idle = std::getenv("LORR_ADMISSION_MAX_IDLE");
    if (admission_idle != nullptr && std::atoi(admission_idle) >= 0)
        admission_max_idle_ticks = std::min(10000, std::atoi(admission_idle));
    if (admission_control_enabled)
        traffic_phase_enabled = true;
    // Directional routing is a local-repair objective, not a direct matching
    // penalty. Enabling it therefore enables the bounded repair pass too.
    if (directional_repair_enabled)
        local_repair_enabled = true;
    // Repair needs the topology graph as read-only telemetry, but must not
    // silently turn on the rejected direct topology penalty.
    if ((local_repair_enabled || dynamic_completion_enabled || traffic_phase_enabled)
        && topology_mode == TopologyMode::OFF)
        topology_mode = TopologyMode::SHADOW;

    free_agent_wait_since.assign(env->num_of_agents, -1);

    // Keep large-map ALT opt-in until the orz A/B is complete. Small-map ALT
    // remains the established default.  The two caps make `on` safe on a
    // mixed benchmark suite: sparse orz fits; dense iron is rejected before
    // allocating a landmark table.
    const char * alt_large = std::getenv("LORR_ALT_LARGE");
    alt_large_enabled = alt_large != nullptr
        && (std::strcmp(alt_large, "1") == 0 || std::strcmp(alt_large, "on") == 0);

    const char * alt_mb = std::getenv("LORR_ALT_MAX_MB");
    if (alt_mb != nullptr && std::atoi(alt_mb) >= 16)
        alt_max_mb = std::min(1024, std::atoi(alt_mb));

    const char * alt_free = std::getenv("LORR_ALT_MAX_FREE");
    if (alt_free != nullptr && std::atoi(alt_free) > 0)
        alt_max_free_cells = std::min(5000000, std::atoi(alt_free));

    const char * k = std::getenv("LORR_K");
    if (k != nullptr && std::atoi(k) > 0)
        K_NEAREST = std::atoi(k);

    const char * p = std::getenv("LORR_POOL");
    if (p != nullptr && std::atoi(p) > 0)
        POOL_SIZE = std::atoi(p);
    // a pool smaller than K would silently cap the candidate count
    POOL_SIZE = std::max(POOL_SIZE, K_NEAREST);

    const char * g = std::getenv("LORR_GATHER");
    if (g != nullptr && std::atoi(g) > 0)
        ALT_GATHER = std::atoi(g);
    ALT_GATHER = std::max(ALT_GATHER, K_NEAREST);

    const char * d = std::getenv("LORR_DENSE_CELLS");
    if (d != nullptr)
        DENSE_MAP_CELLS = std::atoi(d);

    const char * b = std::getenv("LORR_GHT_BUDGET");
    if (b != nullptr && std::atoll(b) > 0)
        GHT_PAIR_BUDGET = std::atoll(b);

    // Parallel candidate build (see the build loop in plan_hungarian). The
    // worker count is read from the machine, not baked in: the capped local
    // WSL VM reports 8, the grading box 32, and hardware_concurrency()
    // returns 0 when it cannot tell (clamped up to 1). LORR_THREADS pins it
    // for sweeps.
    const char * par = std::getenv("LORR_PARALLEL");
    parallel_enabled = par != nullptr
        && (std::strcmp(par, "1") == 0 || std::strcmp(par, "on") == 0);

    int hw = (int)std::thread::hardware_concurrency();
    worker_count = std::max(1, std::min(hw, 64));
    const char * th = std::getenv("LORR_THREADS");
    if (th != nullptr && std::atoi(th) > 0)
        worker_count = std::min(64, std::atoi(th));

    if (mode == Mode::GREEDY)
    {
        // reproduce the stock baseline exactly, including its share of the budget
        int limit = preprocess_time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        DefaultPlanner::schedule_initialize(limit, env);
    }
    else
    {
        // Entry::initialize (locked) calls this with no try/catch, and the
        // harness runs it inside a packaged_task whose future is never
        // .get() -- a throw here would be silently dropped AND skip the
        // locked planner's own initialize, leaving the run to call an
        // uninitialized planner every tick with "preprocessing success" in
        // the log. Our code must not throw across that boundary: degrade to
        // the baseline matcher (no optional layers) instead.
        try
        {
            initialize_congestion();
            initialize_topology(preprocess_time_limit);
            map_is_large = DefaultPlanner::is_large_map(env);
            if (mode == Mode::HEAP)
                initialize_task_spatial_index();
            build_alt_tables(preprocess_time_limit);
            // map_is_large also gates the parallel build below: either ALT is
            // immutable, or stock get_h is pure Manhattan, before task_cost/h_est
            // may run on worker threads.
        }
        catch (const std::exception & e)
        {
            disable_optional_layers(e.what());
        }
        catch (...)
        {
            disable_optional_layers("unknown exception");
        }

        if (trace)
        {
            std::fprintf(stderr,
                         "ALTTRACE large=%d enabled=%d ready=%d landmarks=%lld cells=%d free=%d "
                         "cap_mb=%d init_ms=%.3f fail=%d\n",
                         map_is_large ? 1 : 0,
                         (!map_is_large || alt_large_enabled) ? 1 : 0,
                         alt_ready ? 1 : 0, (long long)alt_dist.size(),
                         alt_cells, alt_free_cells, alt_max_mb, alt_init_ms, alt_fail_code);
            std::fprintf(stderr, "PARTRACE parallel=%d workers=%d\n",
                          parallel_enabled ? 1 : 0, worker_count);
            std::fprintf(stderr,
                         "TOPOTRACE mode=%s ready=%d detected=%d tile=%d tiles=%d edges=%lld "
                         "weight=%.3f max_score=%.3f p95_score=%.3f init_ms=%.3f\n",
                         topology_mode == TopologyMode::ON ? "on"
                             : topology_mode == TopologyMode::AUTO ? "auto"
                             : topology_mode == TopologyMode::SHADOW ? "shadow" : "off",
                         topology_ready ? 1 : 0, topology_detected ? 1 : 0,
                         topology_tile_size, topology_tile_count,
                         (long long)topology_edge_u.size(), topology_weight,
                         topology_max_score, topology_p95_score, topology_init_ms);
        }
    }
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    // give at most half of the entry time_limit to scheduler, same
    // convention as default: leave the rest for the planner
    int limit = time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;

    int new_agents = (int)env->new_freeagents.size();
    int new_tasks = (int)env->new_tasks.size();
    for (int agent : env->new_freeagents)
        if (agent >= 0 && agent < (int)free_agent_wait_since.size())
            free_agent_wait_since[agent] = env->system_timestep;

    PlanStats stats;
    Clock::time_point t0 = Clock::now();

    // A throw out of plan() would cross Entry::compute into the harness's
    // future.get() with no catch anywhere on that path -- std::terminate,
    // whole simulation gone. Agents matched before the throw keep their
    // assignment (they were written and erased from free_agents as they
    // matched); everyone still in free_agents must read -1, the same
    // invariant the normal end-of-plan sweep maintains.
    try
    {
        if (mode == Mode::GREEDY)
            DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
        else if (mode == Mode::HEAP)
            plan_heap(limit, proposed_schedule, stats);
        else
            plan_hungarian(limit, proposed_schedule, stats);
    }
    catch (const std::exception & e)
    {
        std::fprintf(stderr, "SCHEDPLAN ERROR t=%d: %s\n", env->curr_timestep, e.what());
        for (int agent_id : free_agents)
            if (agent_id >= 0 && agent_id < (int)proposed_schedule.size())
                proposed_schedule[agent_id] = -1;
    }
    catch (...)
    {
        std::fprintf(stderr, "SCHEDPLAN ERROR t=%d: unknown exception\n", env->curr_timestep);
        for (int agent_id : free_agents)
            if (agent_id >= 0 && agent_id < (int)proposed_schedule.size())
                proposed_schedule[agent_id] = -1;
    }

    if (trace)
    {
        double ms = std::chrono::duration<double, std::milli>(Clock::now() - t0).count();

        // Diagnostic only, off the deadline: size of the never-evicted caches,
        // to chase the warehouse exit-9 (OOM suspected -- see notes/devlog.md).
        // ght_* reads DefaultPlanner's own lazy BFS table
        // (default_planner/heuristics.cpp), which every mode feeds through
        // get_h -- greedy included (DefaultPlanner::schedule_plan calls it
        // too), and so does MAPFPlanner's own pathfinding on the same thread.
        // A growing ght_pairs with a flat/small ght_targets means existing
        // targets are getting queried from ever more distinct sources
        // (the incremental-frontier growth get_heuristic does per query),
        // not that more targets are showing up.
        long long ght_targets = (long long)DefaultPlanner::global_heuristictable.size();
        long long ght_pairs = 0;
        for (const auto & kv : DefaultPlanner::global_heuristictable)
            ght_pairs += (long long)kv.second.htable.size();
        int topology_max_load = topology_edge_load.empty() ? 0
            : *std::max_element(topology_edge_load.begin(), topology_edge_load.end());

        // single fprintf so concurrent lines don't interleave: plan() runs on the
        // planner worker thread, not the main thread
        std::fprintf(stderr,
                     "SCHEDTRACE mode=%s t=%d budget_ms=%d k=%d pool=%d pickup_w=%d delivery_w=%.3f "
                     "dynamic_completion=%d task_aging=%d traffic_phase=%d portal_delivery=%d entropy=%d cont_w=%d new_agents=%d new_tasks=%d "
                     "free_agents=%d free_tasks=%d rows_built=%d rows_total=%d edges=%d "
                     "matched=%d pre=%d fb_matched=%d empty=%d sat=%d left=%d cold=%d warmed=%d "
                     "build_ms=%.1f solve_ms=%.1f "
                     "parallel=%d workers=%d "
                     "ms=%.3f ght_targets=%lld ght_pairs=%lld "
                      "tail_cache=%lld warm_want=%lld "
                      "cong_mode=%s cong_gamma=%.4f cong_samples=%d cong_dmax=%.4f "
                      "topo_mode=%s topo_on=%d topo_detected=%d topo_maxload=%d "
                      "repair_on=%d dir_repair=%d repair_attempts=%d repair_swaps=%d repair_1opt=%d repair_ms=%.3f "
                      "repair_base_delta=%lld repair_energy_delta=%.3f repair_dir_delta=%.3f admission_rejected=%d "
                      "heap_pool=%d heap_bucket=%d heap_warm_ms=%d heap_pops=%d heap_stale=%d heap_refills=%d heap_peak=%d "
                     "spatial_tasks=%d spatial_buckets=%d spatial_bucket_scans=%d spatial_task_scans=%d "
                     "candidate_bytes=%lld spatial_bytes=%lld\n",
                     mode == Mode::GREEDY ? "greedy" : mode == Mode::HEAP ? "heap" : "hungarian",
                     env->curr_timestep, limit, K_NEAREST, POOL_SIZE, pickup_weight,
                     delivery_weight, dynamic_completion_enabled ? 1 : 0,
                     task_aging_enabled ? 1 : 0, traffic_phase_enabled ? 1 : 0,
                     portal_delivery_enabled ? 1 : 0,
                     directional_entropy_enabled ? 1 : 0,
                     continuation_weight, new_agents, new_tasks,
                     stats.free_agents, stats.free_tasks,
                     stats.rows_built, stats.rows_total, stats.edges,
                     stats.matched, stats.pre, stats.fb_matched,
                     stats.rows_empty, stats.sat, stats.rows_left,
                     stats.cold, stats.warmed,
                     stats.build_ms, stats.solve_ms,
                     parallel_enabled ? 1 : 0, worker_count,
                     ms, ght_targets, ght_pairs,
                     (long long)task_tail_cache.size(), (long long)warm_want.size(),
                     congestion_mode == CongestionMode::ON ? "on"
                         : congestion_mode == CongestionMode::SHADOW ? "shadow" : "off",
                      active_congestion_gamma(), congestion_samples, congestion_density_max_now,
                      topology_mode == TopologyMode::ON ? "on"
                          : topology_mode == TopologyMode::AUTO ? "auto"
                          : topology_mode == TopologyMode::SHADOW ? "shadow" : "off",
                      topology_cost_enabled() ? 1 : 0, topology_detected ? 1 : 0,
                      topology_max_load,
                      local_repair_enabled ? 1 : 0,
                      directional_repair_enabled ? 1 : 0, stats.repair_attempts,
                      stats.repair_swaps, stats.repair_reassignments, stats.repair_ms,
                      stats.repair_base_delta, stats.repair_energy_delta,
                      stats.repair_direction_delta,
                      stats.admission_rejected,
                      heap_pool_size, heap_bucket_size, heap_warm_ms, stats.heap_pops, stats.heap_stale,
                     stats.heap_refills, stats.heap_peak, stats.spatial_tasks, stats.spatial_buckets,
                     stats.spatial_bucket_scans, stats.spatial_task_scans,
                     stats.candidate_bytes, stats.spatial_bytes);
    }
}

void TaskScheduler::plan_hungarian(int limit, std::vector<int> & proposed_schedule, PlanStats & stats)
{
    // Deadline ladder: warming chain tails may use [0, 30%] of the budget, the
    // candidate/cost build [0, 55%], the sparse matching up to 85%, and the
    // greedy sweep gets the tail. The ladder is what broke the warehouse
    // starvation loop -- no phase can eat a later phase's runway. The tail rung
    // exists because tail warming and candidate generation used to share the
    // 55% rung, and on a cold cache the former spent all of it. When
    // LORR_PARALLEL is on, the build rung is filled by worker threads instead
    // of one, but the rung itself -- and everything downstream -- is unchanged.
    const Clock::time_point start = Clock::now();
    const int effective_limit = std::max(0, limit);
    const Clock::time_point endtime        = start + std::chrono::milliseconds(effective_limit);
    const Clock::time_point tail_deadline  = start + std::chrono::milliseconds(effective_limit * 30 / 100);
    const Clock::time_point build_deadline = start + std::chrono::milliseconds(effective_limit * 55 / 100);
    const Clock::time_point solve_deadline = start + std::chrono::milliseconds(effective_limit * 85 / 100);

    // Immutable views used by worker rows.  The simulator publishes a stable
    // SharedEnvironment snapshot for the duration of plan(); forcing the
    // const container overloads here also makes the read-only concurrency
    // contract explicit instead of calling non-const operator[]/at in workers.
    const std::vector<State> & curr_states = env->curr_states;
    const TaskPool & task_pool = env->task_pool;

    update_congestion_model();
    update_topology_load();

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    cold_hits = 0;
    warmed_now = 0;

    stats.free_agents = (int)free_agents.size();
    stats.free_tasks = (int)free_tasks.size();
    stats.matched = 0;
    stats.fb_matched = 0;
    stats.rows_built = 0;
    stats.rows_total = 0;
    stats.edges = 0;

    std::unordered_set<int> matched_agents;
    // Observation bookkeeping is deliberately deferred until after fallback:
    // matching/free-agent coverage owns the deadline; telemetry never steals
    // its runway. Empty and allocation-free in the default OFF mode.
    std::vector<std::tuple<int, int, long long>> pending_observations;
    if (congestion_mode != CongestionMode::OFF)
        pending_observations.reserve(free_agents.size());

    // No early exit when free_agents is empty: every loop below degrades to a
    // no-op, and a call with nothing to match is exactly the call with the
    // most leftover budget for the warm-up at the bottom.
    std::vector<int> agent_ids(free_agents.begin(), free_agents.end());
    std::vector<int> task_ids(free_tasks.begin(), free_tasks.end());

    // Round-robin over a deterministic order. unordered_set iteration is
    // stable between rehashes, so every deadline truncation below (build cut,
    // solver rows_left, fallback timeout) would otherwise cut the *same* tail
    // of agents call after call -- an agent unlucky with its hash never gets
    // built while its near-tasks go to whoever hashes early. Sort first so
    // the base order means something across calls, then start from where the
    // last truncation bit: rr_cursor holds the id of the first agent a
    // deadline left short, and lower_bound lands on it (or its successor if
    // it got matched meanwhile). The matching optimum itself is
    // order-independent; order only decides who pays when time runs out.
    std::sort(agent_ids.begin(), agent_ids.end());
    std::rotate(agent_ids.begin(),
                std::lower_bound(agent_ids.begin(), agent_ids.end(), rr_cursor),
                agent_ids.end());

    // Hoisted out of the block below so the fallback sweep can reuse the
    // candidate edges (and their already-paid costs) for rows the exact
    // matching left behind.
    std::vector<std::vector<std::pair<int, long long>>> adj;

    if (!task_ids.empty())
    {
        int n = (int)agent_ids.size();
        int m = (int)task_ids.size();
        stats.rows_total = n;

        std::vector<int> task_first_loc(m);
        for (int j = 0; j < m; ++j)
            task_first_loc[j] = task_pool.at(task_ids[j]).locations.front();

        // Spatial buckets over task first errands, so each agent's k nearest
        // candidates come from an expanding ring instead of an O(m) scan.
        const int grid_cols = (env->cols + BUCKET_CELL - 1) / BUCKET_CELL;
        const int grid_rows = (env->rows + BUCKET_CELL - 1) / BUCKET_CELL;
        const bool small_map_exact = (long long)env->rows * env->cols <= DENSE_MAP_CELLS
                                     && (long long)n * m <= DENSE_PAIR_CAP;
        const bool use_buckets = m > SMALL_TASKSET && !small_map_exact;
        std::vector<std::vector<int>> buckets;
        if (use_buckets)
        {
            buckets.resize((size_t)grid_rows * grid_cols);
            for (int j = 0; j < m; ++j)
            {
                int r = task_first_loc[j] / env->cols;
                int c = task_first_loc[j] % env->cols;
                buckets[(size_t)(r / BUCKET_CELL) * grid_cols + (c / BUCKET_CELL)].push_back(j);
            }
        }

        // Chain tail of one task, from the run-long cache (get_h is deterministic
        // and a task's errands never change, so each task pays for its tail once
        // per run, not once per cycle).
        //
        // On a map below is_large_map()'s 90k-cell threshold, get_h is a lazy
        // per-target BFS: the *first* query against a new errand seeds and grows
        // a heuristic table over the map. Computing every task's tail up front
        // therefore front-loads one cold BFS per errand of every free task --
        // 3750 tasks on warehouse-2500 -- which on the first cycles consumed the
        // entire build budget and left rows_built at 0, i.e. the exact matcher
        // never saw a single agent. So tails are pulled on demand, only for the
        // tasks an agent actually gathered, and only while the tail sub-deadline
        // holds. Past it, an uncached tail skips only this early feasibility/
        // cache-priming pass; task_cost still evaluates the full chain before
        // adding an edge, so quality never depends on the shortcut.
        //
        // scratch != nullptr (a worker thread, LORR_PARALLEL) reads/writes
        // its own local tail_cache instead of the shared task_tail_cache: a
        // shared-map-plus-mutex version was tried first and measured to
        // serialize the build almost back to sequential speed (iron: 139ms ->
        // 131ms across 8 threads), because the rerank loop below calls this
        // up to gather_pool times per row and even an uncontended lock/unlock
        // adds up at that call volume. Different workers may independently
        // compute the same task's tail once each; that is cheap (an ALT bound
        // or Manhattan chain, never a cold BFS) and far less costly than a
        // shared lock on the hot path. The main thread folds every worker's
        // tail_cache into the shared one after the build loop joins, so nothing
        // computed this call is wasted next call.
        auto tail_of_task = [&](int task_id, ParScratch * scratch) -> long long
        {
            auto & cache = scratch != nullptr ? scratch->tail_cache : task_tail_cache;
            auto it = cache.find(task_id);
            if (it != cache.end())
                return it->second;
            if (Clock::now() > tail_deadline)
                return 0;
            // Note: with h_est underneath, a cold tail is an ALT bound, not the
            // exact chain -- do not cache it as final or it stays a bound for
            // the whole run. Cache only once every hop was answered warm.
            long long t = task_tail(task_id, scratch);
            // Large-map get_h can never warm (it always returns Manhattan),
            // so large+ALT tails are already final and safe to cache.
            bool all_warm = true;
            if (!map_is_large)
            {
                const auto & locs = task_pool.at(task_id).locations;
                for (size_t idx = 1; idx < locs.size() && all_warm; ++idx)
                {
                    auto ti = DefaultPlanner::global_heuristictable.find(locs[idx]);
                    all_warm = ti != DefaultPlanner::global_heuristictable.end()
                               && ti->second.htable.count(locs[idx - 1]) > 0;
                }
            }
            if (all_warm || !alt_ready)
                cache.emplace(task_id, t);
            return t;
        };

        // Gather width: on ALT-equipped maps the pool is wider than K because
        // the re-rank below can order it by a wall-aware per-agent key; without
        // ALT the pool stays == K, which keeps selection purely geometric (see
        // the POOL_SIZE/ALT_GATHER comments up top for the sweep behind this).
        int gather_pool = alt_ready ? std::max(ALT_GATHER, POOL_SIZE) : POOL_SIZE;
        gather_pool = std::min(gather_pool, m);

        adj.assign(n, std::vector<std::pair<int, long long>>());

        // Build one row (agent i's candidate edges into adj[i]). Runs on
        // whichever thread claims index i -- the calling thread alone when
        // LORR_PARALLEL is off or the problem is too small to bother (see
        // run_parallel below), or one of several worker threads pulling from
        // a shared cursor otherwise. adj[i] is written only by whoever holds
        // index i, so different rows never race; knn/ranked are caller-owned
        // (a priority_queue/vector can't be shared across concurrent rows),
        // and scratch is null on the sequential path, which routes task_cost
        // through h_est's original member-writing branch exactly as before
        // this function knew how to run in parallel at all. Unlike an
        // earlier region-clustered pre-matching design (measured and
        // reverted -- see notes/devlog.md), this keeps one global candidate
        // graph and one global solver. Worker scheduling can still change
        // which row meets a deadline cut and which cold source gets warmed,
        // so equivalence is structural rather than bit-for-bit.
        auto build_row = [&](int i, ParScratch * scratch,
                             std::priority_queue<std::pair<long long, int>> & knn,
                             std::vector<std::pair<long long, int>> & ranked) -> int
        {
            int agent_id = agent_ids[i];
            int a_loc = curr_states.at(agent_id).location;
            int ar = a_loc / env->cols, ac = a_loc % env->cols;

            adj[i].reserve(std::min(m, K_NEAREST));
            if (!use_buckets)
            {
                // Rows here can be DENSE_PAIR_CAP/n wide, so the deadline must
                // be visible mid-row; a cut row just means fewer candidates.
                for (int j = 0; j < m; ++j)
                {
                    if ((j & 255) == 255 && Clock::now() > build_deadline)
                        break;
                    long long c = task_cost(agent_id, task_ids[j], scratch);
                    if (c < UNREACHABLE_COST)
                        adj[i].push_back(std::make_pair(j, c));
                }
            }
            else
            {
                while (!knn.empty()) knn.pop();

                // Gather keyed on Manhattan distance alone. The ring's stopping
                // bound below is a statement about grid geometry, so the key it
                // compares against must be a pure function of that geometry.
                // Folding the chain tail in here (as an earlier revision did)
                // keeps the bound *sound* -- a tail is nonnegative -- but
                // inflates every kept key by hundreds of steps, so the radius
                // that satisfies it exceeds the whole bucket grid and the ring
                // degenerates into the O(m) sweep the buckets exist to avoid.
                // The tail is evaluated after the gather only to reject an
                // impossible chain and prime the edge-cost cache; it never
                // enters the geometric re-ranking key.
                auto scan_cell = [&](int cr, int cc)
                {
                    for (int j : buckets[(size_t)cr * grid_cols + cc])
                    {
                        long long d = std::abs(task_first_loc[j] / env->cols - ar)
                                    + std::abs(task_first_loc[j] % env->cols - ac);
                        if ((int)knn.size() < gather_pool)
                            knn.push(std::make_pair(d, j));
                        else if (d < knn.top().first)
                        {
                            knn.pop();
                            knn.push(std::make_pair(d, j));
                        }
                    }
                };

                int acr = ar / BUCKET_CELL, acc = ac / BUCKET_CELL;
                for (int r = 0;; ++r)
                {
                    int rlo = acr - r, rhi = acr + r, clo = acc - r, chi = acc + r;
                    if (r == 0)
                        scan_cell(acr, acc);
                    else
                    {
                        for (int cc = std::max(clo, 0); cc <= std::min(chi, grid_cols - 1); ++cc)
                        {
                            if (rlo >= 0) scan_cell(rlo, cc);
                            if (rhi < grid_rows) scan_cell(rhi, cc);
                        }
                        for (int cr = std::max(rlo + 1, 0); cr <= std::min(rhi - 1, grid_rows - 1); ++cr)
                        {
                            if (clo >= 0) scan_cell(cr, clo);
                            if (chi < grid_cols) scan_cell(cr, chi);
                        }
                    }
                    // Any task in ring r+1 sits at least r*BUCKET_CELL + 1 cells
                    // away along one axis, so its Manhattan distance is at least
                    // that. Once the pool holds gather_pool keys below that
                    // bound, no farther ring can improve it.
                    if ((int)knn.size() >= gather_pool && (long long)r * BUCKET_CELL + 1 > knn.top().first)
                        break;
                    if (rlo < 0 && clo < 0 && rhi >= grid_rows && chi >= grid_cols)
                        break; // whole grid covered
                }

                // Re-rank the gathered pool. The key must stay agent-dependent:
                // fold the (agent-independent) chain tail in and every agent's
                // kept-K skews toward the same short-chain tasks, candidate
                // sets overlap, and the matcher starves. The optional density
                // term is safe in this respect because it is multiplied by
                // this agent's pickup distance. The
                // k/pool sweep proved that for Manhattan+tail, and the first
                // cut of this ALT path re-proved it the hard way -- alt_h+tail
                // over a 256 pool put sat=230/left=137/fb=367 on a warehouse
                // run where the pool==k build had all three at zero. Tail-aware
                // tail choice happens where it always did: inside the edge
                // costs the matcher optimizes over.
                //
                // With ALT tables the geometric key upgrades from Manhattan to
                // alt_h: an admissible bound that respects walls, so on
                // corridor maps (warehouse: 71% corridor cells) the kept-K cut
                // no longer drops a task whose pickup is near through the map
                // but far across a shelf wall. That upgrade is the entire
                // point of gathering a wider pool on these maps (ALT_GATHER):
                // the Manhattan ring over-collects, alt_h picks the K real
                // neighbors from it. The tail still gates candidacy -- a task
                // whose own chain is impossible can never be a candidate.
                ranked.clear();
                while (!knn.empty())
                {
                    int j = knn.top().second;
                    long long near_key = knn.top().first; // manhattan from the gather
                    knn.pop();
                    long long tail = tail_of_task(task_ids[j], scratch);
                    if (tail >= UNREACHABLE_COST)
                        continue; // chain itself impossible, never a candidate
                    if (alt_ready)
                    {
                        int ah = alt_h(a_loc, task_first_loc[j]);
                        if (ah >= MAX_TIMESTEP)
                            continue; // pickup in another component: never reachable
                        near_key = ah;
                    }
                    // Same dynamic penalty as the real edge cost,
                    // evaluated on the rank-path distance estimate, so ranking
                    // cannot drop a candidate for a cost task_cost won't charge.
                    long long rank_key = (long long)pickup_weight * near_key;
                    long long pens = dynamic_penalty(task_first_loc[j], (int)near_key);
                    if (pens >= UNREACHABLE_COST)
                        continue;
                    rank_key += pens;
                    rank_key += (long long)continuation_weight
                              * pickup_continuation_feature(a_loc,
                                    task_pool.at(task_ids[j]).locations);
                    ranked.push_back(std::make_pair(rank_key, j));
                }

                int keep = std::min((int)ranked.size(), K_NEAREST);
                std::partial_sort(ranked.begin(), ranked.begin() + keep, ranked.end());
                for (int t = 0; t < keep; ++t)
                {
                    long long c = task_cost(agent_id, task_ids[ranked[t].second], scratch);
                    if (c < UNREACHABLE_COST)
                        adj[i].push_back(std::make_pair(ranked[t].second, c));
                }
            }
            return (int)adj[i].size();
        };

        // Parallel-build gate: worth spawning threads for (n large enough,
        // more than one worker configured) and safe to (alt_ready or
        // map_is_large -- see the ParScratch/h_est comments for why those are
        // the only two conditions under which task_cost never touches shared
        // mutable state off the calling thread). Steady-state churn (a
        // handful of free agents) falls under PAR_MIN_ROWS and just takes the
        // sequential path, so the common case pays zero thread-spawn cost.
        const bool run_parallel = parallel_enabled && worker_count > 1
                                  && n >= PAR_MIN_ROWS && (alt_ready || map_is_large);

        if (!run_parallel)
        {
            std::priority_queue<std::pair<long long, int>> knn;
            std::vector<std::pair<long long, int>> ranked;
            ranked.reserve(gather_pool);
            for (int i = 0; i < n; ++i)
            {
                if (Clock::now() > build_deadline)
                    break;
                stats.rows_built = i + 1;
                stats.edges += build_row(i, nullptr, knn, ranked);
            }
        }
        else
        {
            const int workers = std::max(1, std::min(worker_count, n));
            std::vector<ParScratch> scratch(workers);
            std::vector<std::priority_queue<std::pair<long long, int>>> knn_pool(workers);
            std::vector<std::vector<std::pair<long long, int>>> ranked_pool(workers);
            for (auto & r : ranked_pool)
                r.reserve(gather_pool);
            std::atomic<int> cursor(0);
            std::atomic<int> rows_built_count(0);
            std::atomic<long long> edges_count(0);

            // Work-stealing over row indices rather than a fixed split: rows
            // cost wildly different amounts (dense scan vs. ring gather,
            // early-exit vs. full pool), so a static per-thread range would
            // leave fast threads idle while a slow one still has a full
            // share left. rows_built therefore becomes a count of rows
            // completed, not a prefix boundary the way the sequential loop's
            // "i+1" was -- every downstream use only ever compares it to
            // rows_total, never assumes which specific indices landed.
            auto worker_loop = [&](int worker_id)
            {
                // An exception escaping a std::thread is an immediate
                // std::terminate no outer try/catch can intercept. Abandon
                // this worker's remaining rows instead; the greedy sweep
                // covers whatever the build missed, same as a deadline cut.
                try
                {
                    for (;;)
                    {
                        if (Clock::now() > build_deadline)
                            break;
                        int i = cursor.fetch_add(1, std::memory_order_relaxed);
                        if (i >= n)
                            break;
                        int e = build_row(i, &scratch[worker_id], knn_pool[worker_id], ranked_pool[worker_id]);
                        edges_count.fetch_add(e, std::memory_order_relaxed);
                        rows_built_count.fetch_add(1, std::memory_order_relaxed);
                    }
                }
                catch (...)
                {
                }
            };

            std::vector<std::thread> pool;
            pool.reserve(workers - 1);
            for (int w = 1; w < workers; ++w)
                pool.emplace_back(worker_loop, w);
            worker_loop(0);
            for (std::thread & th : pool)
                th.join();

            stats.rows_built = rows_built_count.load();
            stats.edges = (int)edges_count.load();
            // Same merge as the row loop's h_est/tail_of_task would have done
            // directly on the calling thread in sequential mode. task_tail_cache
            // uses emplace (first writer wins), matching every other writer of
            // this cache -- the value is deterministic per task_id regardless
            // of which worker computed it, so it does not matter whose copy lands.
            for (const ParScratch & s : scratch)
            {
                cold_hits += s.cold_hits;
                for (const auto & tc : s.tail_cache)
                    task_tail_cache.emplace(tc.first, tc.second);
                for (const auto & pr : s.cold_pairs)
                {
                    auto wi = warm_want.find(pr.first);
                    if (wi != warm_want.end())
                        wi->second = pr.second;
                    else if ((int)warm_want.size() < WARM_WANT_CAP)
                        warm_want.emplace(pr.first, pr.second);
                }
            }
        }

        const Clock::time_point build_end = Clock::now();
        stats.build_ms = std::chrono::duration<double, std::milli>(build_end - start).count();

        SolveStats ss;
        std::vector<int> match_row = solve_sparse(adj, n, m, solve_deadline, ss);
        stats.solve_ms = std::chrono::duration<double, std::milli>(Clock::now() - build_end).count();
        stats.rows_empty = ss.empty_rows;
        stats.sat        = ss.saturated;
        stats.rows_left  = ss.rows_left;
        stats.pre        = ss.pre_matched;

        for (int i = 0; i < n; ++i)
        {
            int j = match_row[i];
            if (j < 0)
                continue;
            int agent_id = agent_ids[i];
            int task_id = task_ids[j];
            long long objective_cost = UNREACHABLE_COST;
            if (congestion_mode != CongestionMode::OFF)
                for (const auto & edge : adj[i])
                    if (edge.first == j)
                    {
                        objective_cost = edge.second;
                        break;
                    }
            proposed_schedule[agent_id] = task_id;
            matched_agents.insert(agent_id);
            free_agents.erase(agent_id);
            free_tasks.erase(task_id);
            if (congestion_mode != CongestionMode::OFF)
                pending_observations.emplace_back(agent_id, task_id, objective_cost);
            // an assigned id never returns to the pool, so its cached chain
            // tail is dead weight from here on
            task_tail_cache.erase(task_id);
        }
        stats.matched = (int)matched_agents.size();
    }

    // Greedy sweep over whatever the exact matching did not cover (rows the
    // build never reached, saturated candidate neighborhoods, or a matching
    // abandoned at its deadline). Same nearest-task rule and timeout cadence
    // as DefaultPlanner::schedule_plan, so the degenerate case behaves like
    // the baseline instead of idling agents at -1.
    bool fb_timed_out = false;
    int first_fb = -1; // first fallback-served agent, in processing order
    if (!free_tasks.empty())
    {
        int evals = 0;
        for (int i = 0; i < (int)agent_ids.size(); ++i)
        {
            int agent_id = agent_ids[i];
            if (matched_agents.count(agent_id))
                continue;
            if (free_tasks.empty())
                break;
            if (Clock::now() > endtime)
            {
                fb_timed_out = true;
                break;
            }

            int best_task = -1;
            long long best_cost = UNREACHABLE_COST;

            // This row's candidate edges first: their costs were already paid
            // during the build (agent positions cannot change mid-call, so
            // they are still exact), which makes a served row k hash lookups
            // and zero h_est calls. Only a row with every candidate already
            // taken -- or one the build never reached, which has no edges --
            // falls through to rescanning the whole pool. That O(m) rescan
            // used to be every row's price, and it is why the sweep barely
            // got past a handful of agents on the 10k x 10k first call.
            if (i < (int)adj.size())
                for (const auto & e : adj[i])
                    if (e.second < best_cost && free_tasks.count(task_ids[e.first]))
                    {
                        best_cost = e.second;
                        best_task = task_ids[e.first];
                    }

            if (best_task == -1)
                for (int task_id : free_tasks)
                {
                    if ((++evals % 10) == 0 && Clock::now() > endtime)
                    {
                        fb_timed_out = true;
                        break;
                    }
                    long long c = task_cost(agent_id, task_id);
                    if (c < best_cost)
                    {
                        best_cost = c;
                        best_task = task_id;
                    }
                }
            // a scan cut short compared only some tasks; assigning its best so
            // far is still sound (greedy semantics), but only a reachable one
            if (best_task != -1)
            {
                proposed_schedule[agent_id] = best_task;
                matched_agents.insert(agent_id);
                free_agents.erase(agent_id);
                free_tasks.erase(best_task);
                if (congestion_mode != CongestionMode::OFF)
                    pending_observations.emplace_back(agent_id, best_task, best_cost);
                task_tail_cache.erase(best_task);
                stats.fb_matched++;
                if (first_fb < 0)
                    first_fb = agent_id;
            }
            if (fb_timed_out)
                break;
        }
        stats.matched = (int)matched_agents.size();
    }

    // Any agent that was free this round but didn't get matched (no tasks
    // available, or ran out of time) must be explicitly set to -1: it may
    // still hold a stale task id in proposed_schedule from before it became
    // free, and Entry::update_goal_locations copies proposed_schedule
    // wholesale into env->curr_task_schedule every tick.
    int first_unserved = -1;
    for (int agent_id : agent_ids)
        if (!matched_agents.count(agent_id))
        {
            proposed_schedule[agent_id] = -1;
            if (first_unserved < 0)
                first_unserved = agent_id;
        }

    // Round-robin bookkeeping. Priority one: an agent that got nothing at all
    // while a deadline was cutting (build stopped early, or the sweep ran out
    // of clock) starts the next call. Failing that, if the exact matcher left
    // rows to the fallback (rows_left), rotate to the first fallback-served
    // agent, so "gets the optimal matcher" is not a permanent property of
    // sorting early -- otherwise the sorted prefix always gets exact
    // treatment and the same tail always gets greedy. When every phase ran to
    // completion nobody was starved and the cursor stays put.
    if (first_unserved >= 0 && (stats.rows_built < stats.rows_total || fb_timed_out))
        rr_cursor = first_unserved;
    else if (stats.rows_left > 0 && first_fb >= 0)
        rr_cursor = first_fb;

    for (size_t i = 0; i < pending_observations.size(); ++i)
    {
        if ((i & 63) == 63 && Clock::now() >= endtime - std::chrono::milliseconds(2))
            break;
        const auto & observation = pending_observations[i];
        record_assignment_observation(std::get<0>(observation), std::get<1>(observation),
                                      std::get<2>(observation));
    }

    // Whatever runway is left goes to warming: pay the get_h expansions for
    // the pairs the build answered with ALT bounds, so they read exact from
    // the next call on. A single far expansion can cost ~10ms on a 70k-cell
    // map and get_h has no deadline of its own, hence the stop margin.
    if (alt_ready && !map_is_large && !warm_want.empty())
    {
        // Memory guard before quality: every warmed pair is permanent growth
        // in the shared, eviction-free get_h table. Past GHT_PAIR_BUDGET the
        // scheduler stops feeding it and h_est keeps answering those pairs
        // from the ALT bound -- degraded edge costs, bounded footprint. The
        // size scan is O(targets), microseconds against the tables it guards;
        // checked once per call, so a call can overrun by its own <=512
        // expansions, which is noise at the budget's scale.
        long long ght_pairs = 0;
        for (const auto & kv : DefaultPlanner::global_heuristictable)
            ght_pairs += (long long)kv.second.htable.size();

        const Clock::time_point warm_stop = endtime - std::chrono::milliseconds(20);
        auto it = warm_want.begin();
        while (it != warm_want.end() && warmed_now < 512 && ght_pairs < GHT_PAIR_BUDGET
               && Clock::now() < warm_stop)
        {
            warm_heuristic_pair(it->second, it->first, ght_pairs);
            it = warm_want.erase(it);
            warmed_now++;
        }
    }

    stats.cold = cold_hits;
    stats.warmed = warmed_now;
}

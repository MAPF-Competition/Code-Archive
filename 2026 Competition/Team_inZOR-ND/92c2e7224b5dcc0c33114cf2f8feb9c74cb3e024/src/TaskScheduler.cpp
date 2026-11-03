#include "TaskScheduler.h"

#include "scheduler.h"
#include "const.h"
#include "heuristics.h"
#include "utils.h"

#include <fstream>
#include <cstdlib>
#include <chrono>
#include <atomic>
#include <cmath>
#include <numeric>
#include <queue>
#include <random>
#include <thread>
#include <vector>
#include <climits>
#include <unordered_map>
#include <unordered_set>
#include <algorithm>
#include "nlohmann/json.hpp"

void TaskScheduler::load_params()
{
    params_loaded = true;
    const char* env_path = std::getenv("LORR_SCHED_PARAMS");
    std::string path = env_path ? std::string(env_path)
                                : std::string("configs/sched_params.json");
    std::ifstream f(path);
    if (!f.good())
        return;  // missing -> keep defaults (== start-kit baseline)
    try
    {
        nlohmann::json j;
        f >> j;
        if (j.contains("mode"))     params.mode     = j["mode"].get<int>();
        if (j.contains("w_make"))   params.w_make   = j["w_make"].get<double>();
        if (j.contains("w_first"))  params.w_first  = j["w_first"].get<double>();
        if (j.contains("w_age"))    params.w_age    = j["w_age"].get<double>();
        if (j.contains("w_nerr"))   params.w_nerr   = j["w_nerr"].get<double>();
        if (j.contains("age_cap"))  params.age_cap  = j["age_cap"].get<double>();
        if (j.contains("max_cand")) params.max_cand = j["max_cand"].get<int>();
        if (j.contains("gate_pairs")) params.gate_pairs = j["gate_pairs"].get<double>();
        if (j.contains("reassign_gain")) params.reassign_gain = j["reassign_gain"].get<double>();
        if (j.contains("reopt_period"))  params.reopt_period  = j["reopt_period"].get<int>();
        if (j.contains("swap_rounds"))   params.swap_rounds   = j["swap_rounds"].get<int>();
        if (j.contains("w_cong"))        params.w_cong        = j["w_cong"].get<double>();
        if (j.contains("cong_bin"))      params.cong_bin      = j["cong_bin"].get<int>();
        if (j.contains("win_first"))       params.win_first       = j["win_first"].get<double>();
        if (j.contains("win_chain"))       params.win_chain       = j["win_chain"].get<double>();
        if (j.contains("win_turn"))        params.win_turn        = j["win_turn"].get<double>();
        if (j.contains("win_density"))     params.win_density     = j["win_density"].get<double>();
        if (j.contains("win_keep"))        params.win_keep        = j["win_keep"].get<double>();
        if (j.contains("win_reassign"))    params.win_reassign    = j["win_reassign"].get<double>();
        if (j.contains("win_reassign_safety"))
            params.win_reassign_safety = j["win_reassign_safety"].get<int>();
        if (j.contains("win_delay_ema"))   params.win_delay_ema   = j["win_delay_ema"].get<double>();
        if (j.contains("win_candidates"))  params.win_candidates  = j["win_candidates"].get<int>();
        if (j.contains("win_local_iters")) params.win_local_iters = j["win_local_iters"].get<int>();
        if (j.contains("win_threads"))     params.win_threads     = j["win_threads"].get<int>();
        if (j.contains("win_density_bin")) params.win_density_bin = j["win_density_bin"].get<int>();
    }
    catch (...)
    {
        // malformed -> keep defaults, never crash the run
    }
}

void TaskScheduler::initialize(int preprocess_time_limit)
{
    load_params();
    int limit = preprocess_time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
    DefaultPlanner::schedule_initialize(limit, env);
}

double TaskScheduler::task_cost(int a, int t)
{
    int c_loc = env->curr_states.at(a).location;
    Task& task = env->task_pool[t];
    long make = 0;
    int first = 0;
    bool first_set = false;
    for (int loc : task.locations)
    {
        int h = DefaultPlanner::get_h(env, c_loc, loc);
        if (!first_set) { first = h; first_set = true; }
        make += h;
        c_loc = loc;
    }
    double age = (double)(env->curr_timestep - task.t_revealed);
    if (age > params.age_cap) age = params.age_cap;
    double nerr = (double)task.locations.size();
    double cost = params.w_make * (double)make
         + params.w_first * (double)first
         + params.w_age * age
         + params.w_nerr * nerr;
    if (params.w_cong != 0.0 && !dens_grid.empty())
    {
        // penalize sending this agent into an already-crowded destination
        // block (first errand it will head to) -> spreads traffic out
        int first_loc = task.locations[task.idx_next_loc];
        cost += params.w_cong * (double)dens_grid[bin_of(first_loc)];
    }
    return cost;
}

// Count, per cong_bin x cong_bin block, how many robots are currently heading
// into it (their assigned next errand). This is the "traffic demand" map the
// congestion term reads. O(agents); rebuilt once per plan() call.
void TaskScheduler::build_density()
{
    dens_grid.clear();
    if (params.w_cong == 0.0)
        return;
    int b = params.cong_bin < 1 ? 1 : params.cong_bin;
    dens_bins_x = (env->cols + b - 1) / b;
    int bins_y = (env->rows + b - 1) / b;
    dens_grid.assign((size_t)dens_bins_x * bins_y, 0);
    for (int i = 0; i < env->num_of_agents; i++)
    {
        int t = env->curr_task_schedule[i];
        if (t < 0) continue;
        auto it = env->task_pool.find(t);
        if (it == env->task_pool.end()) continue;
        const Task& task = it->second;
        if (task.idx_next_loc >= (int)task.locations.size()) continue;
        int goal = task.locations[task.idx_next_loc];
        dens_grid[bin_of(goal)]++;
    }
}

void TaskScheduler::plan(int time_limit, std::vector<int> & proposed_schedule)
{
    if (!params_loaded) load_params();

    // ---- exact start-kit baseline (mode 0 with default weights) ----------
    // Delegate to the default implementation so mode 0 is byte-for-byte the
    // reference scheduler behaviour.
    if (params.mode == 0 && params.w_make == 1.0 && params.w_first == 0.0
        && params.w_age == 0.0 && params.w_nerr == 0.0)
    {
        int limit = time_limit/2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE;
        DefaultPlanner::schedule_plan(limit, proposed_schedule, env);
        return;
    }

    int limit = std::max(
        0, time_limit / 2 - DefaultPlanner::SCHEDULER_TIMELIMIT_TOLERANCE);
    TimePoint endtime = env->plan_start_time + std::chrono::milliseconds(limit);
    if (std::chrono::steady_clock::now() >= endtime)
    {
        if ((int)proposed_schedule.size() != env->num_of_agents)
            proposed_schedule.assign(env->num_of_agents, -1);
        return;
    }

    // congestion demand map (no-op when w_cong == 0)
    build_density();

    // ---- mode 3: archive-inspired global scheduler ------------------------
    if (params.mode == 3)
    {
        plan_archive(endtime, proposed_schedule);
        return;
    }

    // ---- mode 2: rolling re-optimization ---------------------------------
    if (params.mode == 2)
    {
        plan_reopt(endtime, proposed_schedule);
        return;
    }

    free_agents.insert(env->new_freeagents.begin(), env->new_freeagents.end());
    free_tasks.insert(env->new_tasks.begin(), env->new_tasks.end());

    // best free task for an agent under the tunable cost (nearest = min cost)
    auto best_for = [&](int a, double& out_cost) -> int {
        double best = 1e18; int best_t = -1; int count = 0;
        for (int t : free_tasks)
        {
            if (count % 16 == 0 && std::chrono::steady_clock::now() > endtime) break;
            double c = task_cost(a, t);
            if (c < best) { best = c; best_t = t; }
            count++;
            if (params.max_cand > 0 && count >= params.max_cand) break;
        }
        out_cost = best; return best_t;
    };

    // fast, time-safe incremental greedy (default order, tunable cost). Assigns
    // as it goes so a timeout only reduces how many agents get a task this
    // episode -- it never collapses to zero.
    auto greedy_incremental = [&]() {
        auto it = free_agents.begin();
        while (it != free_agents.end())
        {
            if (std::chrono::steady_clock::now() > endtime) break;
            int a = *it;
            double c; int best_t = best_for(a, c);
            if (best_t != -1)
            {
                proposed_schedule[a] = best_t;
                it = free_agents.erase(it);
                free_tasks.erase(best_t);
            }
            else { proposed_schedule[a] = -1; ++it; }
        }
    };

    bool use_global = (params.mode == 1) &&
        ((double)free_agents.size() * (double)free_tasks.size() <= params.gate_pairs);

    if (!use_global)
    {
        greedy_incremental();
        return;
    }

    // ---- global smallest-cost-first greedy (time-safe) -------------------
    // Precompute each free agent's best task once, then assign in increasing
    // cost order so the cheapest agent-task pairs lock first. Assignment itself
    // is never skipped on timeout (only the O(T) recompute on a taken task is
    // time-gated), so we always commit the work already computed.
    struct Cand { double cost; int agent; int task; };
    struct Cmp { bool operator()(const Cand&a, const Cand&b) const { return a.cost > b.cost; } };
    std::priority_queue<Cand, std::vector<Cand>, Cmp> pq;

    for (int a : free_agents)
    {
        if (std::chrono::steady_clock::now() > endtime) break;
        double c; int t = best_for(a, c);
        if (t != -1) pq.push({c, a, t});
    }

    while (!pq.empty())
    {
        Cand c = pq.top(); pq.pop();
        if (free_agents.find(c.agent) == free_agents.end()) continue; // already assigned
        if (free_tasks.find(c.task) == free_tasks.end())
        {
            // chosen task was taken -> recompute best (time-gated); skip if out of time
            if (std::chrono::steady_clock::now() > endtime) continue;
            double nc; int nt = best_for(c.agent, nc);
            if (nt != -1) pq.push({nc, c.agent, nt});
            continue;
        }
        proposed_schedule[c.agent] = c.task;
        free_agents.erase(c.agent);
        free_tasks.erase(c.task);
    }

    // any agents still free this episode -> no task
    for (int a : free_agents) proposed_schedule[a] = -1;
}

// ---------------------------------------------------------------------------
// mode 3: legal, v3.1-compatible implementation of the strongest transferable
// ideas from the public MIT-licensed 2024 winner:
//   * first-leg-heavy, orientation-aware assignment cost;
//   * repeated rematching of unopened tasks;
//   * parallel candidate-list construction on large maps;
//   * global best-pair matching followed by bounded local improvement.
// It only writes proposed_schedule.  It never mutates task_pool, protected
// planner state, or task ownership fields.
// ---------------------------------------------------------------------------

void TaskScheduler::update_delay_estimate()
{
    double alpha = std::max(0.0, std::min(1.0, params.win_delay_ema));
    for (auto it = task_traces.begin(); it != task_traces.end(); )
    {
        if (env->task_pool.find(it->first) != env->task_pool.end())
        {
            ++it;
            continue;
        }
        double actual = std::max(1, env->curr_timestep - it->second.assigned_t);
        double predicted = std::max(1.0, it->second.predicted);
        double excess_ratio = std::max(0.0, actual - predicted) / predicted;
        observed_delay = (1.0 - alpha) * observed_delay + alpha * excess_ratio;
        it = task_traces.erase(it);
    }
}

void TaskScheduler::build_agent_density()
{
    int b = std::max(1, params.win_density_bin);
    agent_bins_x = (env->cols + b - 1) / b;
    int bins_y = (env->rows + b - 1) / b;
    size_t n_bins = (size_t)agent_bins_x * bins_y;
    agent_dens_grid.assign(n_bins, 0);
    agent_free_grid.assign(n_bins, 0);

    for (int loc = 0; loc < (int)env->map.size(); loc++)
    {
        if (env->map[loc] != 0) continue;
        int r = loc / env->cols, c = loc % env->cols;
        int bin = (r / b) * agent_bins_x + (c / b);
        agent_free_grid[bin]++;
    }
    for (const State& s : env->curr_states)
    {
        if (s.location < 0) continue;
        int r = s.location / env->cols, c = s.location % env->cols;
        int bin = (r / b) * agent_bins_x + (c / b);
        if (bin >= 0 && bin < (int)agent_dens_grid.size())
            agent_dens_grid[bin]++;
    }
}

double TaskScheduler::archive_cost(int agent, int task_id, bool keeping)
{
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end() || it->second.locations.empty())
        return 1e18;
    const Task& task = it->second;
    int current = env->curr_states.at(agent).location;
    int first_loc = task.locations.front();
    int first = DefaultPlanner::get_h(env, current, first_loc);

    long chain = 0;
    auto chain_it = archive_chain_cache.find(task_id);
    if (chain_it != archive_chain_cache.end())
        chain = chain_it->second;

    // Rotation-aware first-leg correction.  The reference heuristic is
    // location-only; this cheaply prices the initial turn that must actually
    // be executed under MAPF-with-rotations.
    int cr = current / env->cols, cc = current % env->cols;
    int tr = first_loc / env->cols, tc = first_loc % env->cols;
    int dr = tr - cr, dc = tc - cc;
    int desired = env->curr_states.at(agent).orientation;
    if (std::abs(dc) >= std::abs(dr) && dc != 0) desired = dc > 0 ? 0 : 2;
    else if (dr != 0) desired = dr > 0 ? 1 : 3;
    int diff = std::abs(desired - env->curr_states.at(agent).orientation) % 4;
    int turns = std::min(diff, 4 - diff);

    double density_penalty = 0.0;
    if (!agent_dens_grid.empty())
    {
        int b = std::max(1, params.win_density_bin);
        int bin = ((first_loc / env->cols) / b) * agent_bins_x
                + ((first_loc % env->cols) / b);
        if (bin >= 0 && bin < (int)agent_dens_grid.size())
        {
            double occupancy = (double)agent_dens_grid[bin]
                             / (double)std::max(1, agent_free_grid[bin]);
            // Delay feedback starts neutral and increases only after observing
            // completed tasks taking longer than their distance prediction.
            density_penalty = params.win_density * (1.0 + observed_delay)
                            * occupancy * std::max(1, first);
        }
    }

    double cost = params.win_first * (double)first
                + params.win_chain * (double)chain
                + params.win_turn * (double)turns
                + density_penalty;
    if (keeping) cost -= params.win_keep;
    return cost;
}

double TaskScheduler::archive_eta(int agent, int task_id)
{
    auto it = env->task_pool.find(task_id);
    if (it == env->task_pool.end() || it->second.locations.empty())
        return 1.0;
    int current = env->curr_states.at(agent).location;
    int target = it->second.locations.front();
    int first = DefaultPlanner::get_h(env, current, target);
    int chain = 0;
    auto chain_it = archive_chain_cache.find(task_id);
    if (chain_it != archive_chain_cache.end()) chain = chain_it->second;

    int cr = current / env->cols, cc = current % env->cols;
    int tr = target / env->cols, tc = target % env->cols;
    int dr = tr - cr, dc = tc - cc;
    int desired = env->curr_states.at(agent).orientation;
    if (std::abs(dc) >= std::abs(dr) && dc != 0) desired = dc > 0 ? 0 : 2;
    else if (dr != 0) desired = dr > 0 ? 1 : 3;
    int diff = std::abs(desired - env->curr_states.at(agent).orientation) % 4;
    int turns = std::min(diff, 4 - diff);
    return std::max(1, first + chain + turns);
}

void TaskScheduler::plan_archive(std::chrono::steady_clock::time_point endtime,
                                 std::vector<int>& proposed_schedule)
{
    const int n = env->num_of_agents;
    if ((int)proposed_schedule.size() != n)
        proposed_schedule.assign(n, -1);
    const auto work_end = endtime - std::chrono::milliseconds(10);
    if (std::chrono::steady_clock::now() >= work_end) return;

    update_delay_estimate();
    build_agent_density();
    if (std::chrono::steady_clock::now() >= work_end) return;

    // Task-internal path lengths are independent of the agent.  Precomputing
    // them once removes repeated heuristic expansions from both sorting and
    // parallel candidate construction.
    archive_chain_cache.clear();
    archive_chain_cache.reserve(env->task_pool.size());
    int task_counter = 0;
    for (const auto& kv : env->task_pool)
    {
        if ((task_counter++ & 31) == 0
            && std::chrono::steady_clock::now() >= work_end)
            return;
        int chain = 0;
        const auto& locations = kv.second.locations;
        for (size_t i = 1; i < locations.size(); i++)
            chain += DefaultPlanner::get_h(env, locations[i - 1], locations[i]);
        archive_chain_cache.emplace(kv.first, chain);
    }

    std::vector<int> free_agents_now;
    std::vector<int> unopened_holders;
    std::unordered_map<int, int> current_of;
    std::unordered_set<int> locked_tasks;

    for (int a = 0; a < n; a++)
    {
        int t = env->curr_task_schedule[a];
        if (t < 0)
        {
            free_agents_now.push_back(a);
            continue;
        }
        auto it = env->task_pool.find(t);
        if (it == env->task_pool.end())
        {
            proposed_schedule[a] = -1;
            free_agents_now.push_back(a);
        }
        else if (it->second.idx_next_loc == 0)
        {
            // The schedule computed now is applied only after the communication
            // interval.  A task that is still unopened in this snapshot may be
            // opened by the already-staged plan before then.  Never reassign a
            // holder close enough to reach its first errand in that interval.
            int ticks_until_apply = std::max(
                1,
                (env->min_planner_communication_time + env->action_time - 1)
                    / std::max(1, env->action_time));
            int first = it->second.locations.empty()
                      ? 0
                      : DefaultPlanner::get_h(
                            env, env->curr_states[a].location,
                            it->second.locations.front());
            int safety = std::max(ticks_until_apply + 1,
                                  params.win_reassign_safety);
            if (first <= safety)
            {
                locked_tasks.insert(t);
            }
            else
            {
                unopened_holders.push_back(a);
                current_of[a] = t;
            }
        }
        else
        {
            locked_tasks.insert(t);
        }
    }

    // Reconsider the most expensive unopened assignments first.  A bounded
    // fraction gives an explicit churn budget instead of relying only on a
    // stickiness weight that can collapse to "never reassign".
    std::vector<std::pair<double, int>> holder_costs;
    holder_costs.reserve(unopened_holders.size());
    for (int a : unopened_holders)
    {
        if (std::chrono::steady_clock::now() >= work_end) return;
        holder_costs.emplace_back(archive_cost(a, current_of.at(a), true), a);
    }
    std::sort(holder_costs.begin(), holder_costs.end(),
              [](const auto& a, const auto& b) { return a.first > b.first; });
    unopened_holders.clear();
    for (const auto& item : holder_costs) unopened_holders.push_back(item.second);
    double fraction = std::max(0.0, std::min(1.0, params.win_reassign));
    size_t reconsider = (size_t)std::ceil(fraction * unopened_holders.size());

    std::vector<int> movable = free_agents_now;
    movable.insert(movable.end(), unopened_holders.begin(),
                   unopened_holders.begin() + reconsider);
    for (size_t i = reconsider; i < unopened_holders.size(); i++)
        locked_tasks.insert(current_of[unopened_holders[i]]);

    std::vector<int> tasks;
    tasks.reserve(env->task_pool.size());
    for (const auto& kv : env->task_pool)
    {
        if (kv.second.idx_next_loc == 0 && !locked_tasks.count(kv.first))
            tasks.push_back(kv.first);
    }
    if (movable.empty() || tasks.empty())
        return;

    for (int a : movable) proposed_schedule[a] = -1;

    using Pair = std::pair<double, int>;
    std::vector<std::vector<Pair>> candidates(movable.size());
    std::atomic<size_t> next_agent{0};
    int requested_threads = params.win_threads > 0
                          ? params.win_threads
                          : (int)std::thread::hardware_concurrency();
    // get_h lazily mutates shared heuristic tables on small maps; keep those
    // sequential.  Large maps use the thread-safe Manhattan fast path.
    int threads = DefaultPlanner::is_large_map(env)
                ? std::max(1, std::min(requested_threads, (int)movable.size()))
                : 1;

    auto build_one = [&]()
    {
        while (true)
        {
            size_t i = next_agent.fetch_add(1);
            if (i >= movable.size()) break;
            if (std::chrono::steady_clock::now() >= work_end) break;
            int a = movable[i];
            auto& out = candidates[i];
            out.reserve(tasks.size());
            int checked = 0;
            for (int t : tasks)
            {
                if ((checked++ & 63) == 0
                    && std::chrono::steady_clock::now() >= work_end)
                    break;
                auto cur = current_of.find(a);
                bool keeping = cur != current_of.end() && cur->second == t;
                out.emplace_back(archive_cost(a, t, keeping), t);
            }
            if (params.win_candidates > 0
                && (int)out.size() > params.win_candidates)
            {
                std::nth_element(out.begin(),
                                 out.begin() + params.win_candidates,
                                 out.end());
                out.resize(params.win_candidates);
            }
            std::sort(out.begin(), out.end());
        }
    };

    std::vector<std::thread> workers;
    workers.reserve(threads);
    for (int i = 0; i < threads; i++) workers.emplace_back(build_one);
    for (auto& worker : workers) worker.join();

    struct Choice { double cost; size_t mi; size_t ci; };
    struct ChoiceCmp
    {
        bool operator()(const Choice& a, const Choice& b) const
        { return a.cost > b.cost; }
    };
    std::priority_queue<Choice, std::vector<Choice>, ChoiceCmp> heap;
    for (size_t i = 0; i < movable.size(); i++)
        if (!candidates[i].empty()) heap.push({candidates[i][0].first, i, 0});

    std::unordered_set<int> used_tasks = locked_tasks;
    std::vector<bool> assigned(movable.size(), false);
    while (!heap.empty())
    {
        Choice c = heap.top();
        heap.pop();
        if (assigned[c.mi]) continue;
        int t = candidates[c.mi][c.ci].second;
        if (used_tasks.count(t))
        {
            size_t ni = c.ci + 1;
            if (ni < candidates[c.mi].size())
                heap.push({candidates[c.mi][ni].first, c.mi, ni});
            continue;
        }
        proposed_schedule[movable[c.mi]] = t;
        used_tasks.insert(t);
        assigned[c.mi] = true;
    }

    // Time-safe restore: an interrupted candidate build never drops a valid
    // unopened assignment.
    for (size_t i = 0; i < movable.size(); i++)
    {
        if (assigned[i]) continue;
        int a = movable[i];
        auto cur = current_of.find(a);
        if (cur != current_of.end() && !used_tasks.count(cur->second))
        {
            proposed_schedule[a] = cur->second;
            used_tasks.insert(cur->second);
            assigned[i] = true;
        }
    }

    // Bounded deterministic 2-exchange improvement.  This is cheap local
    // search on top of global greedy and preserves one-task-per-agent legality.
    std::vector<int> active;
    for (int a : movable) if (proposed_schedule[a] >= 0) active.push_back(a);
    int iterations = 0;
    for (size_t i = 0; i < active.size()
         && iterations < params.win_local_iters
         && std::chrono::steady_clock::now() < work_end; i++)
    {
        for (size_t j = i + 1; j < active.size()
             && iterations < params.win_local_iters
             && std::chrono::steady_clock::now() < work_end; j++, iterations++)
        {
            int a = active[i], b = active[j];
            int ta = proposed_schedule[a], tb = proposed_schedule[b];
            bool a_keep = current_of.count(a) && current_of[a] == ta;
            bool b_keep = current_of.count(b) && current_of[b] == tb;
            bool a_swap_keep = current_of.count(a) && current_of[a] == tb;
            bool b_swap_keep = current_of.count(b) && current_of[b] == ta;
            double before = archive_cost(a, ta, a_keep)
                          + archive_cost(b, tb, b_keep);
            double after = archive_cost(a, tb, a_swap_keep)
                         + archive_cost(b, ta, b_swap_keep);
            if (after + 1e-9 < before)
            {
                proposed_schedule[a] = tb;
                proposed_schedule[b] = ta;
            }
        }
    }

    // Record assignments for online delay calibration.  Reassignment resets
    // the clock so observed excess never charges the wrong agent/prediction.
    for (int a : movable)
    {
        int t = proposed_schedule[a];
        if (t < 0) continue;
        auto trace = task_traces.find(t);
        if (trace == task_traces.end() || trace->second.agent != a)
        {
            task_traces[t] = TaskTrace{
                env->curr_timestep,
                archive_eta(a, t),
                a
            };
        }
    }
}

// ---------------------------------------------------------------------------
// mode 2: rolling re-optimization.
// Every reopt_period episodes, all not-yet-opened tasks are rematched against
// the movable agents via global smallest-cost-first with a stickiness bonus,
// so early greedy mistakes are corrected without thrashing. Opened tasks are
// locked. Time-safe: on timeout, movable holders keep their current task when
// it is still free, and huge instances fall back to a cheap free-only pass.
// ---------------------------------------------------------------------------
void TaskScheduler::plan_reopt(std::chrono::steady_clock::time_point endtime,
                               std::vector<int>& proposed_schedule)
{
    const int n = env->num_of_agents;
    proposed_schedule.assign(n, -1);
    for (int a = 0; a < n; a++)
        proposed_schedule[a] = env->curr_task_schedule[a];

    sched_episode++;
    int period = params.reopt_period < 1 ? 1 : params.reopt_period;
    bool full = (sched_episode % period == 0);

    // reassignable (not-yet-opened) tasks
    std::vector<int> R;
    R.reserve(env->task_pool.size());
    for (auto& kv : env->task_pool)
    {
        const Task& t = kv.second;
        if (t.idx_next_loc != 0) continue;             // opened -> locked
        if (t.agent_assigned == -1 || full) R.push_back(kv.first);
    }

    // movable agents + remember their current (not-yet-opened) task for restore
    std::vector<int> M;
    std::unordered_map<int,int> cur_of;   // movable holder -> its released task
    M.reserve(n);
    for (int a = 0; a < n; a++)
    {
        int ct = env->curr_task_schedule[a];
        if (ct == -1) { M.push_back(a); continue; }
        if (!full) continue;                            // keep current
        auto it = env->task_pool.find(ct);
        if (it != env->task_pool.end() && it->second.idx_next_loc == 0)
        {
            M.push_back(a);
            cur_of[a] = ct;
            proposed_schedule[a] = -1;                  // release for rematch
        }
        // opened / unknown -> locked (keep current)
    }

    if (R.empty() || M.empty()) return;

    auto now = std::chrono::steady_clock::now;

    // cost with stickiness bonus for keeping the current task
    auto eff_cost = [&](int a, int t) -> double {
        double c = task_cost(a, t);
        auto f = cur_of.find(a);
        if (f != cur_of.end() && f->second == t) c -= params.reassign_gain;
        return c;
    };

    // ---- time-safe fallback for huge pair counts -------------------------
    if ((double)M.size() * (double)R.size() > params.gate_pairs)
    {
        std::unordered_set<int> taken;
        for (int a = 0; a < n; a++)
            if (proposed_schedule[a] >= 0) taken.insert(proposed_schedule[a]);
        for (int a : M)
        {
            if (now() > endtime) break;
            double best = 1e18; int bt = -1; int count = 0;
            for (int t : R)
            {
                if (taken.count(t)) continue;
                if (count % 16 == 0 && now() > endtime) break;
                double c = eff_cost(a, t);
                if (c < best) { best = c; bt = t; }
                count++;
                if (params.max_cand > 0 && count >= params.max_cand) break;
            }
            if (bt != -1) { proposed_schedule[a] = bt; taken.insert(bt); }
            else if (cur_of.count(a) && !taken.count(cur_of[a]))
            { proposed_schedule[a] = cur_of[a]; taken.insert(cur_of[a]); }
        }
        return;
    }

    // ---- global smallest-cost-first with hysteresis ----------------------
    std::unordered_set<int> free_a(M.begin(), M.end());
    std::unordered_set<int> free_t(R.begin(), R.end());

    auto best_free = [&](int a, double& out) -> int {
        double best = 1e18; int bt = -1; int count = 0;
        for (int t : free_t)
        {
            if (count % 16 == 0 && now() > endtime) break;
            double c = eff_cost(a, t);
            if (c < best) { best = c; bt = t; }
            count++;
            if (params.max_cand > 0 && count >= params.max_cand) break;
        }
        out = best; return bt;
    };

    struct Cand { double cost; int agent; int task; };
    struct Cmp { bool operator()(const Cand&a,const Cand&b) const { return a.cost>b.cost; } };
    std::priority_queue<Cand, std::vector<Cand>, Cmp> pq;
    for (int a : free_a)
    {
        if (now() > endtime) break;
        double c; int t = best_free(a, c);
        if (t != -1) pq.push({c, a, t});
    }
    while (!pq.empty())
    {
        Cand c = pq.top(); pq.pop();
        if (free_a.find(c.agent) == free_a.end()) continue;
        if (free_t.find(c.task) == free_t.end())
        {
            if (now() > endtime) continue;
            double nc; int nt = best_free(c.agent, nc);
            if (nt != -1) pq.push({nc, c.agent, nt});
            continue;
        }
        proposed_schedule[c.agent] = c.task;
        free_a.erase(c.agent);
        free_t.erase(c.task);
    }

    // restore released holders left unassigned if their task is still free
    for (int a : free_a)
    {
        auto f = cur_of.find(a);
        if (f != cur_of.end() && free_t.count(f->second))
        {
            proposed_schedule[a] = f->second;
            free_t.erase(f->second);
        }
    }

    // ---- optional bounded 2-opt improvement ------------------------------
    if (params.swap_rounds > 0)
    {
        std::vector<int> assigned;
        for (int a : M) if (proposed_schedule[a] >= 0) assigned.push_back(a);
        for (int r = 0; r < params.swap_rounds; r++)
        {
            if (now() > endtime) break;
            bool improved = false;
            for (size_t i = 0; i < assigned.size(); i++)
            {
                if (now() > endtime) break;
                int a1 = assigned[i], t1 = proposed_schedule[a1];
                for (size_t j = i + 1; j < assigned.size(); j++)
                {
                    int a2 = assigned[j], t2 = proposed_schedule[a2];
                    double cur = task_cost(a1, t1) + task_cost(a2, t2);
                    double swp = task_cost(a1, t2) + task_cost(a2, t1);
                    if (swp + 1e-9 < cur)
                    {
                        proposed_schedule[a1] = t2;
                        proposed_schedule[a2] = t1;
                        t1 = t2;
                        improved = true;
                    }
                }
            }
            if (!improved) break;
        }
    }
}

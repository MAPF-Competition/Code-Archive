#include "ExactDist.h"
#include "DistOracle.h"
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <random>
#include <unordered_map>
#include <unordered_set>

namespace ExactDist {

namespace {

constexpr uint16_t UNREACH = 0xFFFF;

bool enabled = false; // SCHED_EXACT=1 on a supported map size
bool ready = false;   // compaction + compact adjacency built
int n_cells = 0;
int n_cols = 0;
int n_rows = 0;
int n_free = 0;

std::vector<int32_t> free_idx;  // cell -> compact free index (-1 = blocked)
std::vector<int32_t> free_cell; // compact free index -> cell
std::vector<int32_t> adj;       // compact: 4 neighbor free-indices (-1 = none)

// lazy field cache: endpoint cell -> uint16 distances over free cells
std::unordered_map<int, std::vector<uint16_t>> fields;

long mem_budget = 4096L << 20; // SCHED_FIELD_MEM_MB
long mem_used = 0;
int builds_per_tick = 100;     // SCHED_FIELD_BUILDS_PER_TICK
int builds_this_tick = 0;
bool mem_warned = false;       // one-shot budget-exhaustion notice
// builds stop past this point of the current plan() slice; the epoch
// default means "no builds" until the first begin_plan() arms it
TimePoint build_deadline{};

// epoch-stamped scratch for bidir_dist: no O(n_free) clearing per call
std::vector<int32_t> bstamp[2];
std::vector<uint16_t> bdist[2];
std::vector<int32_t> bfrontier[2], bnext;
int32_t bepoch = 0;

// free-cell compaction + compact 4-neighbor adjacency, built once per map
void ensure_ready(const SharedEnvironment* env)
{
    if (ready)
        return;
    free_idx.assign(n_cells, -1);
    free_cell.clear();
    for (int c = 0; c < n_cells; c++)
    {
        if (env->map[c] == 0)
        {
            free_idx[c] = (int32_t)free_cell.size();
            free_cell.push_back(c);
        }
    }
    n_free = (int)free_cell.size();
    adj.assign((size_t)n_free * 4, -1);
    for (int i = 0; i < n_free; i++)
    {
        const int c = free_cell[i];
        const int row = c / n_cols, col = c % n_cols;
        const int nbrs[4] = {c + 1, c - 1, c + n_cols, c - n_cols};
        const bool ok[4] = {col + 1 < n_cols, col > 0, row + 1 < n_rows, row > 0};
        for (int j = 0; j < 4; j++)
        {
            if (ok[j] && free_idx[nbrs[j]] >= 0)
                adj[(size_t)i * 4 + j] = free_idx[nbrs[j]];
        }
    }
    ready = true;
}

// one BFS over the compact free graph from `endpoint`, writing into `out`
void build_field(int endpoint, std::vector<uint16_t>& out)
{
    out.assign(n_free, UNREACH);
    std::vector<int32_t> queue;
    queue.reserve(n_free / 4);
    const int32_t s = free_idx[endpoint];
    out[s] = 0;
    queue.push_back(s);
    for (size_t head = 0; head < queue.size(); head++)
    {
        const int32_t c = queue[head];
        const uint16_t d = out[c];
        // saturate: depth 65535 would collide with the UNREACH sentinel and
        // wrap neighbors to (uint16_t)65536 == 0, silently serving tiny
        // "exact" values for the whole far region. Cells past 65534 stay
        // UNREACH instead, so dist() falls back to the oracle for them —
        // the designed degradation for unknown pairs. (int promotion makes
        // the comparison safe.)
        if (d + 1 >= (int)UNREACH)
            continue;
        const int32_t* nb = &adj[(size_t)c * 4];
        for (int j = 0; j < 4; j++)
        {
            if (nb[j] >= 0 && out[nb[j]] == UNREACH)
            {
                out[nb[j]] = d + 1;
                queue.push_back(nb[j]);
            }
        }
    }
}

} // namespace

void initialize(SharedEnvironment* env)
{
    fields.clear();
    mem_used = 0;
    builds_this_tick = 0;
    mem_warned = false;
    build_deadline = TimePoint{};
    ready = false;
    n_cells = env->rows * env->cols;
    n_cols = env->cols;
    n_rows = env->rows;
    // orz-scale only: iron-scale full fields would be hundreds of GB
    enabled = n_cells > 90000 && n_cells < 2000000;
    // sched-v7': ExactDist is DEFAULT OFF (env-only). The prior is_orz bake of
    // ExactDist+fullscan (with time_cap) measured +8-15% at 1800 agents but
    // INVERTS to -21.5% at the server's 4000 agents (behavioural gridlock,
    // idle 0.49->0.81) -- adversarially confirmed. Only the cong_gamma=2 term
    // (SchedCore) is kept baked for orz; the heavy field machinery is reverted.
    if (const char* e = getenv("SCHED_EXACT"))
        enabled = enabled && atoi(e) != 0;
    else
        enabled = false; // default off: bit-identical to pre-recipe path
    if (const char* m = getenv("SCHED_FIELD_MEM_MB"))
        mem_budget = (long)atoi(m) << 20;
    builds_per_tick = 100;
    if (const char* b = getenv("SCHED_FIELD_BUILDS_PER_TICK"))
        builds_per_tick = atoi(b);
    if (enabled)
        ensure_ready(env);
}

bool active()
{
    return enabled;
}

void prepare(SharedEnvironment* env)
{
    ensure_ready(env);
    // pre-size the bidir scratch too: its first-touch allocation is ~27MB
    // on iron and would otherwise land inside the first 20ms tail slice
    for (int s = 0; s < 2; s++)
    {
        if ((int)bstamp[s].size() != n_free)
        {
            bstamp[s].assign(n_free, 0);
            bdist[s].assign(n_free, 0);
        }
    }
}

void begin_plan(TimePoint deadline)
{
    builds_this_tick = 0;
    build_deadline = deadline;
}

int dist(SharedEnvironment* env, int from, int endpoint, bool* exact_out)
{
    if (exact_out)
        *exact_out = false;
    if (enabled)
    {
        auto it = fields.find(endpoint);
        if (it == fields.end() && builds_this_tick < builds_per_tick
            && free_idx[endpoint] >= 0)
        {
            if (mem_used + (long)n_free * 2 > mem_budget)
            {
                // endpoints past the memory budget never get fields, so
                // every A/B from here on mixes exact and ALT metrics — say
                // so once, or a lowered SCHED_FIELD_MEM_MB contaminates
                // experiments silently
                if (!mem_warned)
                {
                    mem_warned = true;
                    fprintf(stderr,
                            "[sched] SCHED_EXACT: field memory budget exhausted "
                            "after %zu fields; remaining endpoints stay on the "
                            "ALT fallback\n",
                            fields.size());
                }
            }
            // deadline gate last: the clock is only read for a first-touch
            // build that is otherwise eligible (at most builds_per_tick
            // times per tick), never on the hot O(1) lookup path. A miss
            // falls through to the ALT fallback and retries next tick —
            // the same semantics as a count-budget miss.
            else if (std::chrono::steady_clock::now() < build_deadline)
            {
                // first touch of this endpoint: pay one BFS, exact forever after
                builds_this_tick++;
                mem_used += (long)n_free * 2;
                it = fields.emplace(endpoint, std::vector<uint16_t>()).first;
                build_field(endpoint, it->second);
            }
        }
        if (it != fields.end())
        {
            const int32_t fi = free_idx[from];
            if (fi >= 0 && it->second[fi] != UNREACH)
            {
                if (exact_out)
                    *exact_out = true;
                return it->second[fi];
            }
            // unreachable pair: the oracle's bound at least ranks it far away
        }
    }
    return DistOracle::dist(env, from, endpoint);
}

int bidir_dist(SharedEnvironment* env, int a, int b, int max_pop, int* approx_out)
{
    if (approx_out)
        *approx_out = -1; // nothing known unless a capped search says more
    ensure_ready(env);
    const int32_t sa = free_idx[a], sb = free_idx[b];
    if (sa < 0 || sb < 0)
        return -1;
    if (sa == sb)
        return 0;
    for (int s = 0; s < 2; s++)
    {
        if ((int)bstamp[s].size() != n_free)
        {
            bstamp[s].assign(n_free, 0);
            bdist[s].assign(n_free, 0);
        }
    }
    bepoch++;
    bfrontier[0].assign(1, sa);
    bfrontier[1].assign(1, sb);
    bstamp[0][sa] = bepoch;
    bdist[0][sa] = 0;
    bstamp[1][sb] = bepoch;
    bdist[1][sb] = 0;
    int level[2] = {0, 0}; // completed BFS depth on each side
    int best = -1;         // cheapest meeting seen so far
    int pops = 0;
    while (!bfrontier[0].empty() && !bfrontier[1].empty())
    {
        // any path not yet discovered is at least level[0]+level[1]+2 long,
        // so a meeting at or below level[0]+level[1]+1 is proven optimal
        if (best >= 0 && best <= level[0] + level[1] + 1)
            return best;
        const int s = bfrontier[0].size() <= bfrontier[1].size() ? 0 : 1;
        const int o = 1 - s;
        // saturate: bdist stores uint16 depth, so past 65534 the write below
        // would wrap; treat it exactly like a cap miss (deterministic, the
        // caller falls back to its bound handling)
        if (level[s] + 1 >= (int)UNREACH)
        {
            if (approx_out)
                *approx_out = best >= 0 ? best : level[0] + level[1] + 2;
            return -1;
        }
        bnext.clear();
        for (int32_t c : bfrontier[s])
        {
            if (++pops > max_pop)
            {
                // cap: an unproven meeting is not returned as exact, but it
                // is still a real path (upper bound); with no meeting the
                // undiscovered remainder is provably longer than the two
                // completed frontiers plus the connecting step
                if (approx_out)
                    *approx_out = best >= 0 ? best : level[0] + level[1] + 2;
                return -1;
            }
            const int32_t* nb = &adj[(size_t)c * 4];
            for (int j = 0; j < 4; j++)
            {
                const int32_t n2 = nb[j];
                if (n2 < 0)
                    continue;
                if (bstamp[o][n2] == bepoch)
                {
                    const int cand = level[s] + 1 + bdist[o][n2];
                    if (best < 0 || cand < best)
                        best = cand;
                }
                if (bstamp[s][n2] != bepoch)
                {
                    bstamp[s][n2] = bepoch;
                    bdist[s][n2] = (uint16_t)(level[s] + 1);
                    bnext.push_back(n2);
                }
            }
        }
        bfrontier[s].swap(bnext);
        level[s]++;
    }
    return best; // a frontier died: best is exact if a meeting exists, else -1
}

void audit(SharedEnvironment* env)
{
    // meaningful only where DistOracle runs in ALT mode; below 90000 cells
    // it delegates to the default planner's exact tables (zero error)
    if ((long)env->rows * env->cols <= 90000)
    {
        fprintf(stderr, "[sched] SCHED_DIST_AUDIT: small map, ALT inactive -- skipped\n");
        return;
    }
    const auto t0 = std::chrono::steady_clock::now();
    ensure_ready(env);

    // distinct free task endpoints, fixed-seed shuffle, ground-truth a dozen
    std::vector<int> eps;
    {
        std::unordered_set<int> seen;
        for (auto& [t_id, task] : env->task_pool)
        {
            (void)t_id;
            for (int loc : task.locations)
            {
                if (free_idx[loc] >= 0 && seen.insert(loc).second)
                    eps.push_back(loc);
            }
        }
    }
    if (eps.empty())
    {
        fprintf(stderr, "[sched] SCHED_DIST_AUDIT: task pool empty -- skipped\n");
        return;
    }
    std::mt19937 rng(12345);
    std::shuffle(eps.begin(), eps.end(), rng);
    // time-box the ground-truth phase (~150ms from entry, ensure_ready
    // included): one BFS field costs tens of ms over iron's 2.2M free
    // cells, and this runs before plan() has even computed its budget —
    // fewer audited endpoints beats blowing the first tick's slice. The
    // first field always completes so the stats below stay defined.
    const auto gt_deadline = t0 + std::chrono::milliseconds(150);
    int n_eps = std::min<int>(12, (int)eps.size());
    std::vector<std::vector<uint16_t>> truth;
    truth.reserve(n_eps);
    for (int i = 0; i < n_eps; i++)
    {
        if (i > 0 && std::chrono::steady_clock::now() > gt_deadline)
            break;
        truth.emplace_back();
        build_field(eps[i], truth.back());
    }
    n_eps = (int)truth.size();

    // per sampled cell: one (truth, ALT) pair per endpoint for the error
    // stats, plus near-tied endpoint pairs for the misranking probe (the
    // cell plays the agent: does ALT order two candidate tasks like truth?)
    constexpr int MAX_SAMPLES = 20000;
    std::uniform_int_distribution<int> pick(0, n_free - 1);
    std::vector<double> rel;
    rel.reserve(MAX_SAMPLES);
    // misrank stats bucketed by truth magnitude (short vs long): the
    // decision-relevant regime is the short one — ring collection only ever
    // compares near candidates — while uniform cell sampling is dominated
    // by cross-map pairs, so a single blended number would overstate ALT's
    // practical harm
    long pair_total[2] = {0, 0}, pair_bad[2] = {0, 0}, pair_tie[2] = {0, 0};
    std::vector<int> tv(n_eps), av(n_eps);
    const int max_cells = MAX_SAMPLES / n_eps + 1;
    for (int s = 0; s < max_cells; s++)
    {
        const int fi = pick(rng);
        const int cell = free_cell[fi];
        for (int i = 0; i < n_eps; i++)
        {
            tv[i] = truth[i][fi] == UNREACH ? -1 : truth[i][fi];
            av[i] = tv[i] < 0 ? -1 : DistOracle::dist(env, cell, eps[i]);
            if (tv[i] > 0)
                rel.push_back((double)(tv[i] - av[i]) / tv[i]);
        }
        if (pair_total[0] + pair_total[1] >= MAX_SAMPLES)
            continue;
        for (int i = 0; i < n_eps; i++)
        {
            for (int j = i + 1; j < n_eps; j++)
            {
                if (tv[i] <= 0 || tv[j] <= 0 || tv[i] == tv[j])
                    continue;
                const int lo = std::min(tv[i], tv[j]);
                if (std::abs(tv[i] - tv[j]) * 100 >= lo * 15)
                    continue; // only near-ties (<15%) are hard to rank
                const int bkt = lo < 64 ? 0 : 1; // 64 = 4 scheduler blocks
                pair_total[bkt]++;
                const int st = tv[i] < tv[j] ? -1 : 1;
                const int sa = av[i] < av[j] ? -1 : (av[i] > av[j] ? 1 : 0);
                if (sa == 0)
                    pair_tie[bkt]++; // scheduler tie-break (cost, task id) is
                                     // geometry-independent: right ~half the time
                else if (sa != st)
                    pair_bad[bkt]++;
            }
        }
    }
    std::sort(rel.begin(), rel.end());
    double mean = 0;
    for (double r : rel)
        mean += r;
    mean = rel.empty() ? 0 : mean / rel.size();
    const double p50 = rel.empty() ? 0 : rel[rel.size() / 2];
    const double p95 = rel.empty() ? 0 : rel[rel.size() * 95 / 100];
    const long ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                        std::chrono::steady_clock::now() - t0)
                        .count();
    fprintf(stderr,
            "[sched] ALT audit: endpoints=%d samples=%zu mean_rel_err=%.4f "
            "p50=%.4f p95=%.4f in %ld ms\n",
            n_eps, rel.size(), mean, p50, p95, ms);
    for (int bkt = 0; bkt < 2; bkt++)
    {
        // eff weights ALT ties at 0.5: the deterministic (cost, task id)
        // tie-break downstream resolves them correctly about half the time,
        // so counting them as full misranks would overstate ALT's harm
        const long tot = pair_total[bkt];
        fprintf(stderr,
                "[sched] ALT audit pairs (truth %s64): misrank=%ld ties=%ld "
                "total=%ld eff=%.2f%%\n",
                bkt ? ">=" : "<", pair_bad[bkt], pair_tie[bkt], tot,
                tot ? 100.0 * (pair_bad[bkt] + 0.5 * pair_tie[bkt]) / tot : 0.0);
    }
}

}

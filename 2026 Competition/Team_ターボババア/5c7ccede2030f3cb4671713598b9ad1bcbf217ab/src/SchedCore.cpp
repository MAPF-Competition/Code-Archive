#include "SchedCore.h"
#include "scheduler.h"
#include "heuristics.h"
#include "DistOracle.h"
#include "ExactDist.h"
#include "JVMatch.h"
#include "const.h"
#include <queue>
#include <algorithm>
#include <cstdint>

namespace SchedCore {

namespace {

std::unordered_set<int> free_agents;
std::unordered_set<int> free_tasks;

// agent-independent task cost: sum of h between consecutive errands
std::unordered_map<int, int> task_tail;

// coarse spatial index over free tasks' first-errand locations
constexpr int BLOCK = 16;
int blocks_per_row = 0;
int block_rows = 0;
std::vector<std::vector<int>> buckets; // block -> task ids (lazily cleaned)

// On the warehouse family (Fulfilment 140x500) optimized global matching
// consistently REDUCES throughput: tighter matching concentrates agents into
// the same shelf corridors (measured: heap+exact -5%, +congestion flat,
// wider candidate rings -11%). The default arbitrary-order greedy acts as a
// natural load balancer there, so we dispatch to it on that geometry.
bool warehouse_mode = false;
// churn-budget regime: where reassignment churn can starve the default
// planner's guide-path capacity (huge maps / big teams / warehouse), swaps
// are margin-gated and budgeted; elsewhere the unrestricted v3 matching is
// strictly better (server-proven +8~97% on small maps).
bool budget_mode = false;
// sched-v7: orz/XL gate (500000 < cells < 2000000 -- see initialize()); read
// by plan() to pick the compiled-default congestion gamma for orz.
bool is_orz = false;

// S1: full-pool candidate scan (SCHED_FULLSCAN, needs SCHED_EXACT active so
// per-task scoring stays O(1)); scan_cursor rotates the agent start index
// across calls so the time-budget break never starves the same agents
bool full_scan_on = false;
int scan_cursor = 0;
// S1b: one-shot ALT accuracy audit (SCHED_DIST_AUDIT), fired on the first
// plan() call because the task pool is still empty at initialize() time
bool audit_pending = false;
// S3: candidate-list size override (SCHED_CAND_K, 0 = per-team-size default)
int cand_k_override = 0;
// S3: SPT tail weight, x100 fixed-point (SCHED_TAIL_W, 100 = current cost)
int tail_w = 100;
// S3: iron-scale exact tails (SCHED_EXACT_TAILS) — full fields are infeasible
// there, so each new task's legs get one capped bidirectional BFS instead
bool exact_tails = false;
constexpr int TAIL_BFS_CAP = 400000; // expansions per leg before oracle fallback
TimePoint tail_bfs_deadline;         // per-tick slice for those BFS (~20ms)
// S3 exact tails: per-leg memo keyed by the unordered endpoint pair, so a
// slice miss only re-runs the missing legs on a later call instead of
// discarding finished BFS work (an uncached multi-leg tail previously
// restarted from leg 0 every tick and could monopolize the whole slice
// without ever completing). Tails are re-summed from this memo — a few hash
// lookups — whenever the task-level cache is not final.
enum : uint8_t {
    LEG_PENDING = 0, // slice miss: ALT stands in, retried while budget allows
    LEG_BOUND = 1,   // cap miss: best deterministic bound, final (see tail_leg)
    LEG_EXACT = 2    // proven bidir distance, final
};
struct LegVal { int d; uint8_t state; };
std::unordered_map<long long, LegVal> leg_cache;

inline long long leg_key(int a, int b)
{
    const int lo = std::min(a, b), hi = std::max(a, b);
    return ((long long)lo << 32) | (unsigned)hi;
}
// S5: hard per-call budget cap (SCHED_TIME_CAP_MS, 0 = current 250ms rule) —
// returning earlier donates the rest of the slice to the anytime planner
int time_cap_ms = 0;
// S6: approach-leg weight, x100 fixed-point (SCHED_APPROACH_W, 100 = current
// cost, bit-identical). The agent->first-errand deadhead is pure loss (no
// errand progress) and its estimate is the least reliable leg (traversed
// through live traffic); the 2024 winners that beat stock on warehouse/game
// maps (verstand/HUST, Team_wonder, Team_hcp) all weighted it 5-8x vs tail.
int approach_w = 100;
// S7: congestion functional form (SCHED_CONG_FORM). 0 = current raw agent
// count in the first-errand 16x16 block. 1 = TSDTATD density-normalized:
// rho = agents_in_block / max(1, free_cells_in_block), penalty = rho * d1,
// kept in integer cost units as (agents * d1 * 16) / free_cells — one agent
// in a fully free 256-cell block costs d1/16, so with gamma=1 the penalty
// grows to approach-distance magnitude as the block saturates.
int cong_form = 0;
std::vector<int> block_free; // free cells per 16x16 block (built for form 1)
// S8: self-calibrating congestion weight (SCHED_GAMMA_AUTO) — verstand's
// jam-coefficient regression: least squares through the origin of realized
// residual (actual - predicted task duration, both in SIMULATOR TICKS)
// against congestion at assignment. Proper through-origin accumulators:
// gamma_hat = clamp(Sum(cong x err) / max(1, Sum(cong^2)), 0, GAMMA_MAX),
// refreshed as tracked assigned tasks complete. Zero-congestion completions
// self-annihilate (cong = 0 adds nothing to either sum) — essential for the
// sparse congestion signals (S11 crossings, S12 path heat), where most
// assignments see cong = 0: a plain ratio-of-sums Sum(err)/Sum(cong) would
// pile those samples' positive tick-scale bias into the numerator against
// a near-empty denominator and rail gamma_hat at GAMMA_MAX, turning "auto"
// into a constant 64. Dense forms (0/1) get the same estimator, now
// congestion-weighted — still a monotone avoid-density coefficient.
// Units: one grid step costs max_counter ticks, so the cell-denominated
// distance prediction is scaled by max_counter at record time — without
// that, every completion's residual is dominated by the tick/cell factor
// and gamma_hat rails at GAMMA_MAX regardless of congestion. Known bias,
// accepted: rotations/waits and the propose->apply->observe pipeline (~2
// comm windows) still make actual exceed predicted even uncongested, and
// a through-origin fit has no intercept to absorb that positive offset, so
// it inflates gamma_hat by roughly bias/weighted-mean-cong — tolerable for
// a monotone avoid-density signal, and the GAMMA_MAX clamp bounds it (64
// stays sane post unit fix: the congestion term then tops out at 64 cost
// units per block agent, the magnitude of a few-hundred-cell approach
// leg). When on, the congestion term uses gamma_hat even if SCHED_GAMMA is
// unset (that is the point: no hand tuning); SCHED_GAMMA stays a fixed
// override when auto is off.
bool gamma_auto = false;
constexpr int GAMMA_MAX = 64;
int gamma_hat = 0;
long long gamma_num = 0; // Sum(cong x err) over confirmed completions
long long gamma_den = 0; // Sum(cong^2)     over confirmed completions
// confirmed: a record is written at PROPOSAL time, but set_task_assignment
// can silently revert the proposal one window later (validate_task_
// assignment); only records whose agent is observed actually holding the
// task on a later snapshot may contribute a sample, or a reverted
// reassignment pairs holder A's realized duration with challenger B's
// prediction — a garbage sample in cumulative sums that never decay.
struct AssignRec { int agent, assign_tick, predicted, cong; bool confirmed;
                   std::vector<int> blocks;     /* S10: block line claimed */
                   std::vector<int> heat_cells; /* S12: heat cells claimed */ };
std::unordered_map<int, AssignRec> assigned_rec; // task -> commit-time record
// S4: exact optimal assignment on small maps (SCHED_JV) — replaces the
// greedy heap (a 2-approximation) with a Jonker-Volgenant optimal matching
// over the full (free agent) x (matchable task) cost matrix. Evidence: team
// JS beats us +34% on room with the same stock planner, and Team_wonder ran
// Hungarian on random whenever free agents < 110 — matching quality on small
// saturated pools is the plausible gap. Small maps only: there
// DistOracle::dist is DefaultPlanner::get_h (exact), so the matrix is exact.
bool jv_on = false;
int jv_max_agents = 800;   // SCHED_JV_MAX_AGENTS
bool jv_verbose = false;   // SCHED_JV_VERBOSE: per-call timing on stderr
constexpr long long JV_MAX_CELLS = 2000000; // cost-matrix entry guard
// S9: anti-starvation aging, x100 (SCHED_AGE_W, 0 = off, bit-identical):
// cost -= age_w * (now - t_revealed) / 100 (Team_hcp/Team_wonder). The rebate
// is a property of the task, identical across all bidding agents, so relative
// agent-vs-agent order per task is untouched; the incumbent hysteresis
// discount below operates on the already-aged cost, which keeps its relative
// (percentage) semantics sane.
int age_w = 0;
// S10: block-capacity admission control (SCHED_ADMIT, default 0 = off,
// bit-identical) — hcp's 2024 chokepoint gate (their GAME-map edge, 7,878 =
// best that year) generalized from hardcoded gate rectangles to our 16x16
// block grid. Every committed assignment claims one unit of committed load
// on each block its agent->errand0 straight line crosses at commit time
// (exact block supercover of the cell-space line, both endpoint blocks
// included), released when the task completes, changes hands, or the
// proposal is reverted — the assigned_rec lifecycle already tracks exactly
// those transitions, so admission keeps records alive even when gamma_auto
// is off. A holder's claimed line is frozen at its assign-time position
// until such a transition (coarse but stable; hcp likewise held gate slots
// for the whole crossing). A candidate whose line crosses any block with
// load > SCHED_ADMIT_PCT% (default 60) of that block's free cells is
// REJECTED for the tick (skipped, not penalized); the admission test skips
// the agent's own standing block — it is common to every candidate the
// agent could bid on, so testing it discriminates nothing and would only
// reject all-or-nothing (self-nullifying for agents inside the congestion
// and permanently pinning incumbents there). Rejections never count toward
// the candidate-collection quota (the ring keeps expanding until enough
// ADMISSIBLE candidates are found or the search caps trip), and if nothing
// admissible was found at all the rejected set stands in wholesale, so an
// agent with candidates is never left unassigned solely by admission
// (deadlock guard); genuine idling arises only from natural pool pressure
// upstream. Gated to maps > 90000 cells (orz/iron scale): small maps keep
// their JV/heap behavior unchanged even with the knob set (S4 JV itself
// only activates at <= 90000 cells, so its penalty-band wiring is
// future-proofing, not a live path).
bool admit_on = false;
int admit_pct = 60;          // SCHED_ADMIT_PCT: block capacity as % of free cells
std::vector<int> admit_load; // per-block committed load (release_claims releases)
// S4xS10: JV prices reachable-but-inadmissible pairs at pair_cost +
// ADMIT_PENALTY — larger than any achievable admissible cost (pair_cost
// clamps to +-MAX_TIMESTEP and admissible costs are far below the clamp in
// practice, including negative age-rebate costs), smaller than the
// unreachable sentinel, so the tier order admissible < inadmissible-
// reachable < unreachable is preserved WITH the true pair_cost ordering
// kept inside the middle band (see jv_assign).
constexpr int ADMIT_PENALTY = MAX_TIMESTEP / 2;
// S12: hcp-style warehouse path-heat congestion (SCHED_HEAT, default 0 =
// off, bit-identical) — the remaining piece of Team_hcp's 2024 warehouse-
// winning recipe (Manhattan tail + wavefront + PATH HEATMAP + no
// reassignment): per-CELL heat counters (hcp used grid size 1 on
// warehouse, not our 16x16 blocks) count committed straight-line traffic;
// candidates pay heat_w x (sum of heat over their approach-line cells) /
// 100 on top of the makespan terms, steering assignments off already-
// claimed corridors. Each committed assignment stamps +1 along the
// agent->errand0 approach line AND the errand0->errand1 first tail leg
// (straight cell-space Bresenham lines — we have no per-task A* paths, so
// the straight line is a documented approximation of the travelled
// corridor; hcp stamped real planned paths), released on completion,
// reassignment, or proposal revert via the same assigned_rec lifecycle as
// the S10 block claims (rec.heat_cells). Gated to the warehouse geometry
// (rows*cols == 70000), the only family where the recipe is evidence-
// backed. NOTE: with SCHED_WAREHOUSE_MODE at its default 1, plan()
// dispatches to the stock greedy before any of this code runs, so
// SCHED_HEAT has no effect there — the knob exists to test heap+heat vs
// plain dispatch, i.e. run it with SCHED_WAREHOUSE_MODE=0. Under
// SCHED_GAMMA_AUTO, congestion() reports the candidate's path heat (see
// there), so the S8 regression self-calibrates a ticks-per-heat-unit
// coefficient on top of the fixed heat_w term. Memory: rows*cols ints =
// 280KB on warehouse, trivial.
bool heat_on = false;
int heat_w = 100;      // SCHED_HEAT_W: heat term weight, x100 fixed-point
std::vector<int> heat; // per-cell committed-line counters (warehouse only)
// diagnostics: per-plan() wall time on stderr (SCHED_VERBOSE=1, default 0);
// with S10/S11 active the line also carries cumulative admission rejections
// and crossing counts so knob engagement is verifiable from the log
bool sched_verbose = false;
long long dbg_admit_rej = 0; // candidates rejected by the admission gate
long long dbg_xings = 0;     // crossings summed over all crossing_count calls
// P1 sign-off diagnostics: one-shot warning when a scored pair is
// disconnected (see pair_cost's sentinel short-circuit)
bool sentinel_seen = false;

int block_of(int loc, const SharedEnvironment* env)
{
    return (loc / env->cols) / BLOCK * blocks_per_row + (loc % env->cols) / BLOCK;
}

// straight-line block walk: EXACT integer block supercover of the cell-space
// segment (a) -> (b) — visits every 16x16 block the true segment passes
// through, both endpoint blocks included, each block at most once, plus a
// deliberate over-inclusion of blocks the segment only touches on a shared
// boundary. Shared by the S10 committed-load lines and the S11 segment index.
//
// Construction: per block COLUMN bc spanned by the segment, clamp the
// segment to the CLOSED column strip x in [max(bc*B, cmin), min(bc*B+B,
// cmax)]; the line's row value y(x) = r0 + dr*(x-c0)/dc is monotone in x, so
// its range over the strip is attained at the clamped edges. Row numerators
// n(x) = r0*|dc| + dr*(x-c0)*sgn(dc) (denominator |dc|) are nonnegative for
// on-map segments, so integer division is floor and the visited block rows
// are exactly floor(nmin/(B*|dc|)) .. floor(nmax/(B*|dc|)).
//
// KEY PROPERTY (replaces the former block-index Bresenham, which could miss
// blocks the true line passes through by up to a full block): two segments
// that cross ALWAYS share at least one visited block. Coordinate argument:
// let (y*, x*) be a crossing point (rational) and (br*, bc*) =
// (floor(y*/B), floor(x*/B)) its containing block under the consistent
// floor convention. For each segment: x* lies in [cmin, cmax], so bc* lies
// in [floor(cmin/B), floor(cmax/B)] and the column loop reaches bc*; x*
// lies inside that column's closed strip [xa, xb] (x* >= bc**B and >= cmin
// gives x* >= xa; x* < (bc*+1)*B by the floor convention and x* <= cmax
// gives x* <= xb); y* = y(x*) then lies within the strip's row range
// [nmin/|dc|, nmax/|dc|], so by monotonicity of floor and the nested-floor
// identity floor(floor(n/|dc|)/B) = floor(n/(B*|dc|)), br* lies in
// [br_lo, br_hi] and (br*, bc*) is visited. A vertical segment (dc == 0)
// visits its single column's full block-row range, which contains
// floor(y*/B) for any on-segment point, so the argument holds there too.
// Both walks therefore visit the crossing point's block, and crossing_count
// pairs the segments there (seg_mark stamp dedup keeps every pair tested at
// most once — over-included boundary blocks only add tests, never counts).
template <class F>
void walk_line_blocks(int a, int b, const SharedEnvironment* env, F&& visit)
{
    const int r0 = a / env->cols, c0 = a % env->cols;
    const int r1 = b / env->cols, c1 = b % env->cols;
    if (c0 == c1)
    {
        // vertical (or single-point) segment: one column, rows min..max
        const int bc = c0 / BLOCK;
        const int br_lo = std::min(r0, r1) / BLOCK;
        const int br_hi = std::max(r0, r1) / BLOCK;
        for (int br = br_lo; br <= br_hi; br++)
            visit(br * blocks_per_row + bc);
        return;
    }
    const int dr = r1 - r0, dc = c1 - c0;
    const int adc = std::abs(dc), sgn = dc > 0 ? 1 : -1;
    const int cmin = std::min(c0, c1), cmax = std::max(c0, c1);
    for (int bc = cmin / BLOCK; bc <= cmax / BLOCK; bc++)
    {
        const int xa = std::max(bc * BLOCK, cmin);
        const int xb = std::min(bc * BLOCK + BLOCK, cmax);
        const long long na = (long long)r0 * adc + (long long)dr * (xa - c0) * sgn;
        const long long nb = (long long)r0 * adc + (long long)dr * (xb - c0) * sgn;
        const long long den = (long long)BLOCK * adc;
        const int br_lo = (int)(std::min(na, nb) / den);
        const int br_hi = (int)(std::max(na, nb) / den);
        for (int br = br_lo; br <= br_hi; br++)
            visit(br * blocks_per_row + bc);
    }
}

// S12: straight-line CELL walk (Bresenham over raw cell coordinates), both
// endpoint cells included, each visited cell exactly once — the heat lines'
// granularity (hcp's warehouse heatmap used grid size 1, not blocks)
template <class F>
void walk_line_cells(int a, int b, const SharedEnvironment* env, F&& visit)
{
    int r0 = a / env->cols, c0 = a % env->cols;
    const int r1 = b / env->cols, c1 = b % env->cols;
    const int dc = std::abs(c1 - c0), dr = -std::abs(r1 - r0);
    const int sc = c0 < c1 ? 1 : -1, sr = r0 < r1 ? 1 : -1;
    int err = dc + dr;
    while (true)
    {
        visit(r0 * env->cols + c0);
        if (r0 == r1 && c0 == c1)
            break;
        const int e2 = 2 * err;
        if (e2 >= dr) { err += dr; c0 += sc; }
        if (e2 <= dc) { err += dc; r0 += sr; }
    }
}

int candidates_k(const SharedEnvironment* env)
{
    if (cand_k_override > 0) return cand_k_override;
    if (env->num_of_agents <= 1000) return 32;
    if (env->num_of_agents <= 4000) return 32;
    return 8;
}

// per-block agent density, rebuilt once per plan() call (Verstand CATS-style:
// O(1) congestion queries, the only congestion metric that scaled to 10k
// agents in LoRR 2024)
std::vector<int> dens;
int cong_gamma = 0;
int detour_beta = 0; // planner-friendly task bias, active on large maps only

// S11 (SCHED_CONG_FORM=2): verstand's CIATAG crossing congestion (+45% on
// GAME vs their own greedy in 2024). Congestion of a candidate = number of
// busy agents whose (position -> next goal) straight segment intersects the
// candidate's (agent -> errand0) segment; pair_cost then charges
// gamma x crossings on top of the makespan terms. O(agents) per candidate is
// unaffordable at 1800 agents x many candidates, so busy segments are
// bucketed once per plan() by the 16x16 blocks of their exact supercover
// trace (O(agents x avg blocks per segment)) and a candidate only tests
// segments registered in the blocks of its own trace; seg_mark dedupes a
// segment spanning several shared blocks. Registration and query use the
// SAME exact block supercover (walk_line_blocks), and crossing segments
// always share the crossing point's block (see the coordinate argument at
// walk_line_blocks), so no crossing is ever missed; boundary over-inclusion
// only adds tests and the stamp dedup guarantees no pair is ever counted
// twice. Cost envelope: rebuild is O(busy agents x trace blocks) and each
// scored candidate tests every segment registered along its trace — fine
// at the GAME/orz scale it targets (<= ~2M cells, <= ~4k agents), ruinous
// on iron (3.4M cells, 10k agents: tens of ms per rebuild plus ~0.1-1ms
// per seeded agent, starving the seeding loop), so initialize() demotes
// form 2 to form 0 outside that envelope with a stderr note.
struct Seg { int from, fr, fc, tr, tc; }; // from = source cell (self test)
std::vector<Seg> segs;                     // busy-agent segments, this tick
std::vector<std::vector<int>> seg_buckets; // block -> segment indices
std::vector<int> seg_mark;                 // per-segment last-query stamp
int seg_query = 0;                         // reset with every rebuild

// exact integer segment intersection (orientation/ccw predicate with
// collinear on-segment handling); endpoint touches count — an agent parked
// on the candidate's line is congestion too
inline long long orient(int ax, int ay, int bx, int by, int cx, int cy)
{
    return (long long)(bx - ax) * (cy - ay) - (long long)(by - ay) * (cx - ax);
}

inline bool on_segment(int ax, int ay, int bx, int by, int px, int py)
{
    return std::min(ax, bx) <= px && px <= std::max(ax, bx)
        && std::min(ay, by) <= py && py <= std::max(ay, by);
}

bool segments_cross(int ar, int ac, int br, int bc,
                    int cr, int cc, int dr, int dc)
{
    const long long o1 = orient(cr, cc, dr, dc, ar, ac);
    const long long o2 = orient(cr, cc, dr, dc, br, bc);
    const long long o3 = orient(ar, ac, br, bc, cr, cc);
    const long long o4 = orient(ar, ac, br, bc, dr, dc);
    if (((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0))
        && ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0)))
        return true;
    if (o1 == 0 && on_segment(cr, cc, dr, dc, ar, ac)) return true;
    if (o2 == 0 && on_segment(cr, cc, dr, dc, br, bc)) return true;
    if (o3 == 0 && on_segment(ar, ac, br, bc, cr, cc)) return true;
    if (o4 == 0 && on_segment(ar, ac, br, bc, dr, dc)) return true;
    return false;
}

// rebuilt once per plan() from the schedule snapshot (same cadence as dens);
// next goal = the assigned task's first unvisited errand
void rebuild_segments(SharedEnvironment* env)
{
    segs.clear();
    if (seg_buckets.size() != buckets.size())
        seg_buckets.assign(buckets.size(), {});
    else
        for (auto& b : seg_buckets)
            b.clear();
    for (int j = 0; j < env->num_of_agents; j++)
    {
        const int t = env->curr_task_schedule[j];
        if (t < 0)
            continue;
        auto it = env->task_pool.find(t);
        if (it == env->task_pool.end() || it->second.is_finished())
            continue; // stale schedule entry: not a live segment
        const int pos = env->curr_states[j].location;
        const int goal = it->second.locations[it->second.idx_next_loc];
        const int idx = (int)segs.size();
        segs.push_back({pos, pos / env->cols, pos % env->cols,
                        goal / env->cols, goal % env->cols});
        walk_line_blocks(pos, goal, env,
                         [&](int b) { seg_buckets[b].push_back(idx); });
    }
    seg_mark.assign(segs.size(), 0);
    seg_query = 0;
}

int crossing_count(int from, int to, const SharedEnvironment* env)
{
    const int ar = from / env->cols, ac = from % env->cols;
    const int br = to / env->cols, bc = to % env->cols;
    ++seg_query;
    int crossings = 0;
    walk_line_blocks(from, to, env, [&](int blk) {
        for (const int si : seg_buckets[blk])
        {
            if (seg_mark[si] == seg_query)
                continue; // already tested via an earlier shared block
            seg_mark[si] = seg_query;
            const Seg& s = segs[si];
            if (s.from == from)
                continue; // the bidding agent's own segment (cells are unique)
            if (segments_cross(ar, ac, br, bc, s.fr, s.fc, s.tr, s.tc))
                crossings++;
        }
    });
    dbg_xings += crossings;
    return crossings;
}

// S10: admission predicate — the candidate's straight approach line must not
// cross any block whose committed load already exceeds admit_pct% of its
// free cells. The agent's own standing (home) block is EXCLUDED from the
// test: it is common to every candidate the agent could bid on, so testing
// it can only reject all-or-nothing — an agent standing in a saturated
// block would reject every candidate unconditionally (self-nullifying the
// gate exactly where it should meter) and an incumbent holder there could
// never rematch or swap for as long as its own block stayed saturated. The
// supercover visits the home block once (skipped by id), and a same-block
// candidate then trivially admits — correct, it routes through nothing
// new. record_assign's CLAIM still counts the home block: the committed
// line is real traffic for OTHER agents' tests, and claim/release symmetry
// via rec.blocks is preserved. Blocks with zero free cells (solid wall
// under the straight line) saturate at any load: committed traffic near
// such a block already owns the detour around it — the conservative
// reading of what hcp's hand-drawn gate rectangles encoded.
bool admit_ok(int aloc, int e1, const SharedEnvironment* env)
{
    const int home = block_of(aloc, env);
    bool ok = true;
    walk_line_blocks(aloc, e1, env, [&](int b) {
        if (b != home
            && (long long)admit_load[b] * 100 > (long long)admit_pct * block_free[b])
            ok = false;
    });
    return ok;
}

// S10+S12: release one record's committed claims — the S10 block line and
// the S12 heat cells (each a no-op while its knob is off: the record then
// carries no blocks / no heat cells)
void release_claims(const AssignRec& rec)
{
    for (const int b : rec.blocks)
        admit_load[b]--;
    for (const int c : rec.heat_cells)
        heat[c]--;
}

// S12: candidate heat = sum of the per-cell heat counters over the
// candidate's straight approach line (same straight-line approximation as
// the claims it reads back)
int path_heat(int from, int to, const SharedEnvironment* env)
{
    long long h = 0;
    walk_line_cells(from, to, env, [&](int c) { h += heat[c]; });
    return (int)std::min(h, (long long)MAX_TIMESTEP);
}

int congestion(int from, int to, int d1, const SharedEnvironment* env)
{
    // S12 (heat mode): the congestion signal IS the candidate's path heat —
    // this keeps the S8 gamma regression unit-consistent in heat mode: the
    // cong sample stored at record time and the gam x congestion term in
    // pair_cost both denominate in heat units (sum of committed lines over
    // the approach cells), so gamma_hat calibrates ticks-per-heat-unit
    if (heat_on)
        return path_heat(from, to, env);
    // S11 (form 2): CIATAG segment-crossing count — the only form that uses
    // the agent side of the pair
    if (cong_form == 2)
        return crossing_count(from, to, env);
    // task-side density only (Verstand: density-around-target was the
    // congestion signal that worked on warehouse maps; path-line sampling
    // measurably hurt open maps)
    (void)from;
    const int tr = to / env->cols, tc = to % env->cols;
    const int b = (tr / BLOCK) * blocks_per_row + tc / BLOCK;
    if (cong_form != 1)
        return dens[b];
    // S7: density-normalized form — rho * d1 in integer math; the x16 scale
    // keeps the value nonzero at low density (see knob comment above)
    return dens[b] * d1 * 16 / std::max(1, block_free[b]);
}

inline int manhattan_guard(const SharedEnvironment* env, int a, int b)
{
    return std::abs(a / env->cols - b / env->cols) + std::abs(a % env->cols - b % env->cols);
}

// S3: one exact-tails leg, memoized in leg_cache. State machine:
//  - LEG_EXACT: proven bidir distance; final.
//  - LEG_BOUND: the bidir RAN and cap-missed (or the pair is unreachable) —
//    a deterministic outcome, so a retry at the same cap can only repeat it
//    at the price of another 400k pops. The cached value is the best
//    deterministic bound instead of raw ALT: the cheapest meeting found is
//    the length of a real path (an upper bound usually within one of
//    optimal), else the proven frontier lower bound, maxed with ALT. Cap
//    misses select exactly the LONGEST legs — where ALT's shortfall is
//    largest — so freezing raw ALT there would systematically favor
//    far-flung-errand tasks over exactly-scored rivals for the whole run.
//  - LEG_PENDING: the per-tick slice was spent before the bidir could run;
//    the ALT lower bound stands in and the leg retries while budget allows.
int tail_leg(int a, int b, SharedEnvironment* env, bool& all_exact)
{
    const long long key = leg_key(a, b);
    auto lit = leg_cache.find(key);
    if (lit != leg_cache.end() && lit->second.state != LEG_PENDING)
    {
        all_exact = all_exact && lit->second.state == LEG_EXACT;
        return lit->second.d;
    }
    if (std::chrono::steady_clock::now() < tail_bfs_deadline)
    {
        int approx = -1;
        const int leg = ExactDist::bidir_dist(env, a, b, TAIL_BFS_CAP, &approx);
        if (leg >= 0)
        {
            leg_cache[key] = {leg, LEG_EXACT};
            return leg;
        }
        const int val = std::max(DistOracle::dist(env, a, b), approx);
        leg_cache[key] = {val, LEG_BOUND};
        all_exact = false;
        return val;
    }
    all_exact = false;
    if (lit == leg_cache.end())
        lit = leg_cache.emplace(key, LegVal{DistOracle::dist(env, a, b),
                                            LEG_PENDING}).first;
    return lit->second.d;
}

int tail_of(int t_id, SharedEnvironment* env)
{
    auto it = task_tail.find(t_id);
    if (it != task_tail.end())
        return it->second;
    const auto& locs = env->task_pool[t_id].locations;
    int d = 0;
    bool cache = true; // the task-level cache is final only when every leg is exact
    for (size_t j = 0; j + 1 < locs.size(); j++)
    {
        if (ExactDist::active())
        {
            // S1: exact per-endpoint field; while a field is unbuilt the ALT
            // fallback answers and the tail stays uncached, so a later call
            // upgrades it once the field exists
            bool exact = false;
            d += ExactDist::dist(env, locs[j], locs[j + 1], &exact);
            cache = cache && exact;
        }
        else if (exact_tails)
        {
            // S3: per-leg memoized bidir BFS — deadline misses cost nothing
            // already paid for, and non-exact tasks re-sum from the memo
            d += tail_leg(locs[j], locs[j + 1], env, cache);
        }
        else
            d += DistOracle::dist(env, locs[j], locs[j + 1]);
    }
    if (cache)
        task_tail.emplace(t_id, d);
    return d;
}

// exact cost of assigning task t to an agent standing at aloc — the single
// scoring expression shared by the heap path (collect_candidates) and the
// S4 JV matrix, so the two paths cannot drift.
// S1 metric consistency: `d1_exact` (optional) reports whether d1 came from
// an exact field, and `force_alt` scores d1 via the ALT oracle even while
// fields are active — collect_candidates uses the pair to keep every
// comparison one agent makes in one tick on a single metric (see there).
// Tails deliberately stay best-available (exact legs where known, ALT
// otherwise): a tail is task-intrinsic, so its residual error is bounded,
// converges as legs upgrade, and never differs between two agents bidding
// on the same task.
int pair_cost(int aloc, int t, SharedEnvironment* env, bool is_incumbent,
              bool* d1_exact = nullptr, bool force_alt = false)
{
    const Task& tk = env->task_pool[t];
    const int e1 = tk.locations.front();
    // S1: exact per-endpoint field when active, ALT oracle otherwise
    int d1;
    if (ExactDist::active() && !force_alt)
    {
        bool ex = false;
        d1 = ExactDist::dist(env, aloc, e1, &ex);
        if (d1_exact)
            *d1_exact = ex;
    }
    else
    {
        d1 = DistOracle::dist(env, aloc, e1);
        if (d1_exact)
            *d1_exact = true; // a uniform-ALT pass is self-consistent
    }
    const int tail = tail_of(t, env);
    // unreachable pairs short-circuit BEFORE any weighting: on small maps
    // get_h returns the MAX_TIMESTEP sentinel (INT_MAX/2) for a
    // disconnected pair, and approach_w * sentinel overflows int (UB) —
    // under wraparound the term becomes -1 and the task an agent can NEVER
    // reach flips from worst-ranked to best-ranked. Returning the raw
    // sentinel restores the legacy unreachable-ranks-last order, keeps JV
    // matrix entries bounded for the solver's shift/duals, and skips the
    // hysteresis multiply (which would also overflow on the sentinel).
    //
    // P1 SIGN-OFF (all-knobs-off bit-identity vs the 4b1d60e baseline):
    // bit-identity is guaranteed only for inputs where every scored
    // (agent, errand0) and consecutive-errand pair is CONNECTED — true for
    // all shipped competition instances. On a map with disconnected
    // free-cell pairs the baseline ranked two unreachable candidates
    // relative to each other by their tails (sentinel + tail_A vs sentinel
    // + tail_B, itself signed-overflow UB in the incumbent-hysteresis
    // multiply), whereas this short-circuit flattens both to one sentinel
    // and the (cost, task) sort breaks the tie by task id instead — a
    // deliberate divergence. The one-shot SCHED_VERBOSE warning below makes
    // any future A/B divergence on such a map immediately attributable.
    if (d1 >= MAX_TIMESTEP || tail >= MAX_TIMESTEP)
    {
        if (sched_verbose && !sentinel_seen)
        {
            sentinel_seen = true;
            fprintf(stderr,
                    "[sched] disconnected pair scored (aloc=%d task=%d): "
                    "baseline bit-identity waived on this map\n", aloc, t);
        }
        return MAX_TIMESTEP;
    }
    // S6: approach weighting (100 = plain d1); S3: tail weighting;
    // S8: auto-calibrated gamma replaces the fixed one when enabled.
    // 64-bit per-term math: at the default x100 weights every division is
    // exact, so this reproduces the legacy unweighted sum bit-for-bit,
    // while no knob combination can wrap int mid-expression; the result is
    // clamped inside the sentinel ceiling. A zero gamma skips the
    // congestion call entirely — same result, and unlike the O(1) density
    // forms the S11 crossing count is not free to evaluate.
    const long long gam = gamma_auto ? gamma_hat : cong_gamma;
    long long cost = (long long)approach_w * d1 / 100
        + (long long)tail_w * tail / 100
        + (gam != 0 ? gam * congestion(aloc, e1, d1, env) : 0);
    if (heat_on)
    {
        // S12: fixed-weight path-heat term (SCHED_HEAT_W x100). Under
        // SCHED_GAMMA_AUTO the gam term above ALSO consumes the path heat
        // (congestion() := path_heat in heat mode), adding a self-
        // calibrated gamma_hat x heat on top of this fixed floor — the
        // second walk_line_cells sweep is a few hundred adds, negligible.
        cost += (long long)heat_w * path_heat(aloc, e1, env) / 100;
    }
    if (detour_beta > 0)
    {
        // planner-friendliness (large maps): the default planner steers
        // by Manhattan-guided search there, so tasks whose true path far
        // exceeds Manhattan get executed badly — prefer low-detour tasks
        cost += (long long)detour_beta
            * std::max(0, d1 - manhattan_guard(env, aloc, e1));
    }
    if (age_w > 0)
    {
        // S9: aging rebate. t_revealed is copied into the scheduler's
        // task-pool snapshot by TaskManager::sync_shared_env and shares
        // the simulator-timestep clock with env->system_timestep; the
        // max() guards a hypothetical unset (-1) reveal tick as age 0.
        cost -= (long long)age_w
            * std::max(0, env->system_timestep - std::max(0, tk.t_revealed))
            / 100;
    }
    if (is_incumbent)
    {
        // hysteresis: the incumbent keeps its task unless a challenger
        // wins by a clear margin (prevents assignment thrashing)
        cost -= std::max(cost * 15 / 100, 8LL);
    }
    return (int)std::clamp(cost, -(long long)MAX_TIMESTEP, (long long)MAX_TIMESTEP);
}

// collect up to k nearest candidate tasks for one agent by expanding block
// rings outward from the agent's block; then exact-score the collected set.
// admit_exempt_task (S10): admission-only exemption for the re-collect path
// — the heap's candidates-exhausted re-collect passes incumbent_task = -1
// on purpose (passing it outright would alter full-scan selection, the
// append below and hysteresis scoring even with SCHED_ADMIT=0), but the
// agent's incumbent must still never be admission-rejected on any
// collection path; the parameter is only ever read under admit_on, so it
// is inert with the knob off.
void collect_candidates(int agent, int k, SharedEnvironment* env,
                        std::vector<std::pair<int, int>>& out /*(cost, task)*/,
                        int incumbent_task = -1, int admit_exempt_task = -1)
{
    out.clear();
    const int aloc = env->curr_states.at(agent).location;

    std::vector<int> collected;
    std::vector<int> rejected; // S10: inadmissible candidates (fallback set)
    bool prefiltered = false;  // ring/linear branches gate during collection
    if (full_scan_on && incumbent_task < 0)
    {
        // S1 full-pool scan, truly-idle agents only: score every free task —
        // the exact fields make each score O(1), so orz-scale pools (~2700
        // tasks) fit the budget; the ring index and the 3k scoring cap below
        // are bypassed. Incumbent holders keep the ring: their rematch value
        // comes from the hysteresis-margined comparison, and after ramp-up
        // the idle set is just each tick's completions — so full-pool work
        // stays proportional to completions instead of the whole fleet.
        // (This also means the incumbent append below never duplicates a
        // full-scanned entry, which used to double-score every holder's
        // incumbent and burn one of its K candidate slots.)
        collected.assign(free_tasks.begin(), free_tasks.end());
    }
    else
    {
        // S10: the admission gate is folded INTO the ring expansion —
        // rejected tasks are routed aside and do not count toward the
        // k-stop, so "no admissible candidate" means "none within the
        // searched horizon" (matching the fullscan branch's semantics up
        // to the bucket cap) instead of "none among the ~k geographically
        // nearest", which silently degenerated the gate to a no-op exactly
        // where the nearest errands sat behind one saturated corridor.
        // admit_tested bounds the extra supercover walks in saturated
        // regions (only admit_ok calls count; 0 with the knob off).
        prefiltered = admit_on;
        const int abr = (aloc / env->cols) / BLOCK;
        const int abc = (aloc % env->cols) / BLOCK;
        const int max_r = std::max(block_rows, blocks_per_row);
        int visited_buckets = 0;
        int admit_tested = 0;
        for (int r = 0; r <= max_r; r++)
        {
            // once we have enough, expand one extra ring to catch cheaper-but-
            // slightly-farther first errands, then stop
            if ((int)collected.size() >= k && r > 0)
                break;
            const int r0 = std::max(0, abr - r), r1 = std::min(block_rows - 1, abr + r);
            const int c0 = std::max(0, abc - r), c1 = std::min(blocks_per_row - 1, abc + r);
            for (int br = r0; br <= r1; br++)
            {
                for (int bc = c0; bc <= c1; bc++)
                {
                    if (r > 0 && br != r0 && br != r1 && bc != c0 && bc != c1)
                        continue; // interior of the ring: already visited
                    auto& bucket = buckets[br * blocks_per_row + bc];
                    visited_buckets++;
                    // lazily drop tasks that are no longer free
                    size_t w = 0;
                    for (size_t j = 0; j < bucket.size(); j++)
                    {
                        if (free_tasks.count(bucket[j]))
                            bucket[w++] = bucket[j];
                    }
                    bucket.resize(w);
                    for (int t : bucket)
                    {
                        if (!admit_on)
                        {
                            collected.push_back(t);
                            continue;
                        }
                        // exemptions: the incumbent (legacy mode keeps it in
                        // free_tasks, so it CAN surface here) and the
                        // re-collect path's admit-exempt task bypass the gate
                        admit_tested++;
                        if (t == incumbent_task || t == admit_exempt_task
                            || admit_ok(aloc, env->task_pool[t].locations.front(), env))
                            collected.push_back(t);
                        else
                        {
                            rejected.push_back(t);
                            dbg_admit_rej++;
                        }
                    }
                }
            }
            if (visited_buckets > 4096 || admit_tested > 3000)
                break;
        }
    }
    if (incumbent_task >= 0)
        collected.push_back(incumbent_task);
    if (collected.empty() && rejected.empty() && !free_tasks.empty())
    {
        // fallback: bounded linear scan (bucket index degenerated). Same
        // S10 split as the ring: only ADMISSIBLE tasks count toward the
        // 4*k cap; a separate total-tested cap bounds the admit walks.
        prefiltered = prefiltered || admit_on;
        int cap = 4 * k;
        int tested_cap = 4096;
        for (int t : free_tasks)
        {
            if (admit_on && t != incumbent_task && t != admit_exempt_task
                && !admit_ok(aloc, env->task_pool[t].locations.front(), env))
            {
                rejected.push_back(t);
                dbg_admit_rej++;
                if (--tested_cap <= 0) break;
                continue;
            }
            collected.push_back(t);
            if (--cap <= 0 || --tested_cap <= 0) break;
        }
    }

    // S10: admission gate for the FULLSCAN branch (ring and linear-scan
    // lists arrive pre-filtered during collection above) — candidates whose
    // straight approach line crosses a saturated block are rejected outright
    // this tick, not just penalized. The incumbent (and the re-collect
    // path's admit-exempt task) is exempt: admission meters NEW commitments,
    // and evicting a holder already en route would create the very churn the
    // gate exists to prevent. If nothing admissible was found on ANY branch,
    // the rejected set stands in wholesale, so an agent with candidates is
    // never left unassigned solely by admission (deadlock guard). Loads move
    // only at commit time, so lists seeded earlier in the tick don't see
    // later commits — the same snapshot semantics as dens (heap re-collects
    // do see them).
    if (admit_on)
    {
        if (!prefiltered && !collected.empty())
        {
            size_t aw = 0;
            for (const int t : collected)
            {
                if (t == incumbent_task || t == admit_exempt_task
                    || admit_ok(aloc, env->task_pool[t].locations.front(), env))
                    collected[aw++] = t;
                else
                {
                    rejected.push_back(t);
                    dbg_admit_rej++;
                }
            }
            collected.resize(aw);
        }
        if (collected.empty())
            collected.swap(rejected);
    }

    if (!full_scan_on && (int)collected.size() > 3 * k)
        collected.resize(3 * k); // cap exact scoring: each fresh task may cost a BFS first-touch
    out.reserve(collected.size());
    // S1 metric consistency: exact field distances and ALT lower bounds must
    // not compete inside one agent's ranking — ALT <= truth, so candidates
    // with unbuilt fields would be systematically favored over exactly-
    // scored near-tied rivals (and an underestimated challenger could beat
    // the incumbent's 15% hysteresis margin, churning assignments). The
    // first pass still triggers field builds (warmup pace unchanged); if any
    // candidate came back inexact, the list is re-scored on the uniform ALT
    // metric — reproducing the SCHED_EXACT=0 ranking for this agent — and
    // the agent flips to exact scoring atomically on the tick every one of
    // its candidates' fields exists.
    bool all_exact = true;
    for (int t : collected)
    {
        bool ex = true;
        out.emplace_back(pair_cost(aloc, t, env, t == incumbent_task, &ex), t);
        all_exact = all_exact && ex;
    }
    if (!all_exact)
    {
        out.clear();
        for (int t : collected)
            out.emplace_back(pair_cost(aloc, t, env, t == incumbent_task,
                                       nullptr, /*force_alt=*/true), t);
    }
    std::sort(out.begin(), out.end());
    if ((int)out.size() > k)
        out.resize(k);
}

// S8: commit-time record for the gamma regression, called wherever a task
// assignment is written into proposed_schedule (greedy commit, budget-mode
// commit, swap commit, S4 JV commit). Components are recomputed here — d1 is
// O(1) (exact field or ALT lookup) and the tail is cached — instead of
// threading them through the proposal heap, so the total work stays
// O(assigned changes). Keyed by task id: re-recording a task that moved to
// another agent simply overwrites (retires) the stale record.
// S10 and S12 double up on the same lifecycle: the record carries the block
// line (S10) and heat cells (S12) claimed at commit, released on every
// retirement (overwrite here, revert/release/completion in the plan() sweep).
void record_assign(int agent, int t, SharedEnvironment* env)
{
    if (!gamma_auto && !admit_on && !heat_on)
        return;
    // S10/S12: reassignment-away — the task's previous record (old holder,
    // or an earlier proposal this tick) releases its committed claims before
    // the overwrite below drops it
    const auto old_it = assigned_rec.find(t);
    if (old_it != assigned_rec.end())
        release_claims(old_it->second);
    const int aloc = env->curr_states.at(agent).location;
    const int e1 = env->task_pool[t].locations.front();
    // S10: claim the new approach line (stays empty while admission is off)
    std::vector<int> line_blocks;
    if (admit_on)
    {
        walk_line_blocks(aloc, e1, env, [&](int b) {
            admit_load[b]++;
            line_blocks.push_back(b);
        });
    }
    // S12: stamp the approach line (agent -> errand0) plus the first tail
    // leg (errand0 -> errand1) into the per-cell heat map — straight-line
    // approximation of the travelled corridor (no per-task A* paths exist
    // at scheduling time). errand0 sits on both lines and is deliberately
    // stamped twice; the stored cell list keeps release exactly symmetric.
    std::vector<int> heat_cells;
    if (heat_on)
    {
        const auto& locs = env->task_pool[t].locations;
        walk_line_cells(aloc, e1, env, [&](int c) {
            heat[c]++;
            heat_cells.push_back(c);
        });
        if (locs.size() >= 2)
            walk_line_cells(locs[0], locs[1], env, [&](int c) {
                heat[c]++;
                heat_cells.push_back(c);
            });
    }
    // best-available d1 here may differ from the metric that ranked this
    // pair during S1 warmup (forced-ALT pass); harmless: a record's
    // prediction is only ever compared against its OWN realized duration,
    // never against another record, so the through-origin fit absorbs the
    // per-sample shortfall like the rotation bias.
    const int d1 = ExactDist::active() ? ExactDist::dist(env, aloc, e1)
                                       : DistOracle::dist(env, aloc, e1);
    // unreachable pair: mirror pair_cost's sentinel short-circuit — the
    // x100 rescale (and cong_form=1's dens*d1*16) would wrap int on
    // MAX_TIMESTEP. Such a task never completes, so the record can never
    // sample; it is still written to retire any stale record for the task.
    const int tail = tail_of(t, env);
    if (d1 >= MAX_TIMESTEP || tail >= MAX_TIMESTEP)
    {
        assigned_rec[t] = {agent, env->system_timestep, MAX_TIMESTEP, 0, false,
                           std::move(line_blocks), std::move(heat_cells)};
        return;
    }
    // predicted deliberately excludes the congestion term: the regression
    // explains the residual (actual - predicted) with congestion alone.
    // Scaled to simulator ticks (one grid step = max_counter ticks) so the
    // residual against the tick-clock duration is congestion + overheads,
    // not the unit mismatch (see the S8 knob comment). 64-bit like
    // pair_cost so no weight knob can wrap the rescale. confirmed starts
    // false: acceptance is only observed on a later pool snapshot.
    const long long pred = ((long long)approach_w * d1 / 100
                            + (long long)tail_w * tail / 100)
        * std::max(1, env->max_counter);
    // cong is only consumed by the gamma regression, so it is skipped in
    // admission/heat-only mode (form 2 and heat make it a real computation,
    // not a lookup); under gamma_auto it stores whatever congestion()
    // returned — with form 2 that is the crossing count, in heat mode the
    // path heat, keeping the regression's units consistent
    assigned_rec[t] = {agent, env->system_timestep,
                       (int)std::min(pred, (long long)MAX_TIMESTEP),
                       gamma_auto ? congestion(aloc, e1, d1, env) : 0, false,
                       std::move(line_blocks), std::move(heat_cells)};
}

// legacy leftovers: an unmatched holder keeps its incumbent unless somebody
// stole it — then it must release (duplicates are invalid). Shared by the
// heap tail and the S4 JV early return so the release semantics cannot drift.
void release_stolen_incumbents(std::vector<int>& proposed_schedule,
                               const std::unordered_map<int, int>& incumbent)
{
    for (int a : free_agents)
    {
        const auto inc_it = incumbent.find(a);
        if (inc_it != incumbent.end())
        {
            if (free_tasks.count(inc_it->second))
                free_tasks.erase(inc_it->second);
            else
                proposed_schedule[a] = -1;
        }
    }
}

// S4: one exact matching pass over the pools derived in plan() — the exact
// same free_tasks/incumbent sets the heap path would match in legacy mode
// (held unopened tasks outside the swap horizon are in the pool, opened and
// about-to-open tasks stay pinned to their holder), with every matrix entry
// scored by pair_cost(), incumbent hysteresis included on the holder's own
// column. Committed pairs go through the same bookkeeping as the heap commit
// (skip no-op rewrites, record_assign only when the task changes hands).
// Returns false — with nothing written — when the matrix guard or the
// deadline trips; the caller then falls through to the heap path untouched.
bool jv_assign(std::vector<int>& proposed_schedule, SharedEnvironment* env,
               const std::unordered_map<int, int>& incumbent,
               TimePoint deadline)
{
    if (free_agents.empty() || free_tasks.empty())
        return true; // trivially optimal: nothing to match
    if ((long long)free_agents.size() * (long long)free_tasks.size()
        > JV_MAX_CELLS)
        return false;

    const TimePoint t0 = std::chrono::steady_clock::now();
    // deterministic row/column order: ascending agent and task ids make the
    // result reproducible; the solver's per-settle tie bias runs toward
    // lower task ids when agents <= tasks and toward lower agent ids under
    // its internal transpose otherwise (determinism only, not a stable
    // (cost, task_id) rule across orientations)
    std::vector<int> agents(free_agents.begin(), free_agents.end());
    std::vector<int> tasks(free_tasks.begin(), free_tasks.end());
    std::sort(agents.begin(), agents.end());
    std::sort(tasks.begin(), tasks.end());
    const int na = (int)agents.size(), nt = (int)tasks.size();
    std::vector<int> cost((size_t)na * nt);
    for (int r = 0; r < na; r++)
    {
        // the build can dominate on a cold tick (every task endpoint pays
        // its get_h BFS first-touch); an abort here only leaves shared
        // caches warmer, which the heap fallback reuses anyway
        if (std::chrono::steady_clock::now() > deadline)
            return false;
        const int aloc = env->curr_states.at(agents[r]).location;
        const auto inc_it = incumbent.find(agents[r]);
        const int inc_t = inc_it == incumbent.end() ? -1 : inc_it->second;
        int* row = &cost[(size_t)r * nt];
        for (int c = 0; c < nt; c++)
        {
            // S10: reachable-but-inadmissible pairs (never the incumbent —
            // same exemption as collect_candidates) keep their true
            // pair_cost ORDER inside a penalty band strictly below the
            // unreachable sentinel: global tier order admissible <
            // inadmissible-reachable < unreachable, the same preference
            // structure as the heap path's rejected-set fallback. (Pricing
            // every inadmissible pair AT the sentinel would erase the
            // ordering — an all-inadmissible row is then constant and the
            // solver matches it to whatever the other rows' duals leave
            // over, possibly a genuinely unreachable task.) Entries stay
            // within int and within the solver's shift/dual bounds. Dead
            // code today — admission gates itself to maps > 90000 cells
            // and JV to <= 90000, mutually exclusive — wired so the
            // mechanisms compose correctly if either gate ever widens.
            if (admit_on && tasks[c] != inc_t
                && !admit_ok(aloc, env->task_pool[tasks[c]].locations.front(),
                             env))
            {
                const int base = pair_cost(aloc, tasks[c], env, false);
                // unreachable keeps the top sentinel tier; reachable-but-
                // inadmissible retains its true ordering in the band below
                row[c] = base >= MAX_TIMESTEP
                    ? MAX_TIMESTEP
                    : (int)std::min((long long)base + ADMIT_PENALTY,
                                    (long long)MAX_TIMESTEP - 1);
                continue;
            }
            row[c] = pair_cost(aloc, tasks[c], env, tasks[c] == inc_t);
        }
    }

    const TimePoint t1 = std::chrono::steady_clock::now();
    std::vector<int> match;
    if (!JVMatch::solve(na, nt, cost, match, deadline))
        return false; // deadline: heap fallback still owns the slice rest
    if (jv_verbose)
    {
        const TimePoint t2 = std::chrono::steady_clock::now();
        auto us = [](TimePoint a, TimePoint b) {
            return (long long)std::chrono::duration_cast<std::chrono::microseconds>(b - a).count();
        };
        fprintf(stderr, "[S4 JV] t=%d %dx%d build=%lldus solve=%lldus\n",
                env->system_timestep, na, nt, us(t0, t1), us(t1, t2));
    }

    for (int r = 0; r < na; r++)
    {
        if (match[r] < 0)
            continue; // more agents than tasks: leftovers handled by caller
        const int a = agents[r], t = tasks[match[r]];
        if (proposed_schedule[a] != t)
        {
            proposed_schedule[a] = t;
            record_assign(a, t, env); // S8: only when the task changes hands
        }
        free_agents.erase(a);
        free_tasks.erase(t);
    }
    return true;
}

} // namespace

void initialize(int preprocess_time_limit, SharedEnvironment* env)
{
    free_agents.clear();
    free_tasks.clear();
    task_tail.clear();
    leg_cache.clear();
    blocks_per_row = (env->cols + BLOCK - 1) / BLOCK;
    block_rows = (env->rows + BLOCK - 1) / BLOCK;
    buckets.assign(blocks_per_row * block_rows, {});
    // warehouse: dispatch to the default scheduler. Local 5k-tick tests said
    // heap+reassignment wins there (+5.2%), but the server disagreed twice —
    // fulfill sat 13-19% BELOW baseline even with the churn budget
    // (submissions 6a51d9b5, 6a52930d). Server evidence wins; the default's
    // arbitrary-order greedy remains the best known warehouse scheduler.
    warehouse_mode = (long)env->rows * env->cols == 70000;
    if (const char* w = getenv("SCHED_WAREHOUSE_MODE"))
        warehouse_mode = atoi(w) != 0;
    const long cells0 = (long)env->rows * env->cols;
    // sched-v7: orz/XL gate. Bench (2026-07-12, benchout/log.md) found a
    // recipe -- gamma=2 + SCHED_EXACT + SCHED_FULLSCAN + builds/tick=150 +
    // SCHED_TIME_CAP_MS=30 (g2x + time-starvation TIME_CAP) -- that lifts
    // orz-example_1800 throughput +8-15% locally, with no evidence it helps
    // (and some evidence it does not) on any other map family. orz
    // (978096 cells) is the only tracked instance in this window: bos
    // 65536, warehouse 70000 (both below) and iron 3441600 (above) all fall
    // outside it, so this narrow band isolates orz without touching them.
    // An explicit env var always overrides (local A/B); the server passes
    // none, so these compiled defaults are what it sees.
    is_orz = cells0 > 500000 && cells0 < 2000000;
    // baked congestion gamma default (plan()'s SCHED_GAMMA read below still
    // overrides every tick if the env var is set, same as before)
    cong_gamma = is_orz ? 2 : 0;
    // detour penalty only where the default planner is Manhattan-guided
    detour_beta = 0; // flat on orz at 600t; knob kept for longer-horizon sweeps
    if (const char* b = getenv("SCHED_DETOUR_BETA"))
        detour_beta = atoi(b);
    budget_mode = cells0 > 2000000 || cells0 == 70000 || env->num_of_agents > 3000;
    if (const char* bm = getenv("SCHED_BUDGET_MODE"))
        budget_mode = atoi(bm) != 0;
    // S3: ALT landmark count (more landmarks = tighter bounds, more RAM and
    // build time; 64 = current behavior)
    int alt_k = 64;
    if (const char* ak = getenv("SCHED_ALT_K"))
        alt_k = atoi(ak);
    // S3: forced candidate-list size (0 = keep the per-team-size defaults)
    cand_k_override = 0;
    if (const char* ck = getenv("SCHED_CAND_K"))
        cand_k_override = atoi(ck);
    // S3: SPT tail weight, x100 (100 = plain d1 + tail, bit-identical)
    tail_w = 100;
    if (const char* tw = getenv("SCHED_TAIL_W"))
        tail_w = atoi(tw);
    // S3: iron-scale exact tails via capped bidirectional BFS per leg
    exact_tails = false;
    if (const char* et = getenv("SCHED_EXACT_TAILS"))
        exact_tails = atoi(et) != 0;
    // S5: optional hard cap on the per-call planning budget. sched-v7': the
    // is_orz?30 bake is REVERTED -- it was part of the -21.5%@4000-agent recipe
    // (confirmed only at 1800 agents). Env-only now.
    time_cap_ms = 0;
    if (const char* tc = getenv("SCHED_TIME_CAP_MS"))
        time_cap_ms = atoi(tc);
    // S6: approach-leg weight, x100 (100 = plain d1, bit-identical)
    approach_w = 100;
    if (const char* aw = getenv("SCHED_APPROACH_W"))
        approach_w = atoi(aw);
    // S7: congestion form; form 2 = S11 CIATAG crossing count (its segment
    // index storage is reset here and rebuilt every plan())
    cong_form = 0;
    if (const char* cf = getenv("SCHED_CONG_FORM"))
        cong_form = atoi(cf);
    // S11 cost envelope: rebuild_segments is O(busy agents x trace blocks)
    // with no deadline check and every scored candidate pays a per-block
    // segment sweep — affordable at the GAME/orz scale form 2 targets,
    // but at iron scale (3.4M cells, 10k agents) seeding cost explodes
    // ~100x and the deadline break would starve un-seeded agents. Mirror
    // the S10 gate pattern: demote to form 0 outside the envelope
    // (thresholds match the existing iron-scale budget_mode boundaries;
    // 1800-agent GAME/orz maps, the documented target, stay enabled).
    if (cong_form == 2
        && (cells0 > 2000000 || env->num_of_agents > 4000))
    {
        fprintf(stderr,
                "[S11 cong] map %ld cells / %d agents beyond the form-2 "
                "envelope (<= 2000000 cells, <= 4000 agents): "
                "falling back to form 0\n",
                cells0, env->num_of_agents);
        cong_form = 0;
    }
    segs.clear();
    seg_buckets.assign(blocks_per_row * block_rows, {});
    seg_mark.clear();
    seg_query = 0;
    // S10: block-capacity admission control, gated to orz/iron-scale maps
    // (> 90000 cells) — small maps keep their JV/heap behavior unchanged
    // even when the knob is set (see the knob comment up top)
    // admission-gate min-cells threshold is tunable (default 90000 = orz/iron
    // scale) so warehouse-scale gridlock (70000 cells, 10k agents) can be probed
    long admit_min_cells = 90000;
    if (const char* mc = getenv("SCHED_ADMIT_MINCELLS"))
        admit_min_cells = atol(mc);
    admit_on = false;
    if (const char* ad = getenv("SCHED_ADMIT"))
    {
        const bool want = atoi(ad) != 0;
        admit_on = want && cells0 > admit_min_cells;
        if (want && !admit_on)
            fprintf(stderr,
                    "[S10 admit] map %ld cells <= %ld: admission gated OFF\n",
                    cells0, admit_min_cells);
    }
    admit_pct = 60;
    if (const char* ap = getenv("SCHED_ADMIT_PCT"))
        admit_pct = atoi(ap);
    admit_load.assign(blocks_per_row * block_rows, 0);
    // per-block free-cell counts (0 = free cell in the map), shared by S7
    // form 1 (density normalization) and S10 (block capacities)
    block_free.clear();
    if (cong_form == 1 || admit_on)
    {
        block_free.assign(blocks_per_row * block_rows, 0);
        const long cells_n = (long)env->rows * env->cols;
        for (long p = 0; p < cells_n; p++)
            if (env->map[p] == 0)
                block_free[block_of((int)p, env)]++;
    }
    // S12: hcp-style warehouse path heat, gated to the warehouse geometry
    // (rows*cols == 70000, the only family the recipe is evidence-backed
    // on); inert behind the default warehouse dispatch — the knob's whole
    // point is heap+heat vs plain dispatch, i.e. SCHED_WAREHOUSE_MODE=0
    heat_on = false;
    if (const char* h = getenv("SCHED_HEAT"))
    {
        const bool want = atoi(h) != 0;
        heat_on = want && cells0 == 70000;
        if (want && !heat_on)
            fprintf(stderr,
                    "[S12 heat] map %ld cells != 70000 (not warehouse): "
                    "heat gated OFF\n", cells0);
        else if (heat_on && warehouse_mode)
            fprintf(stderr,
                    "[S12 heat] warehouse_mode dispatches to the stock "
                    "scheduler: SCHED_HEAT has no effect "
                    "(set SCHED_WAREHOUSE_MODE=0)\n");
    }
    heat_w = 100;
    if (const char* hw = getenv("SCHED_HEAT_W"))
        heat_w = atoi(hw);
    heat.clear();
    if (heat_on)
        heat.assign((size_t)env->rows * env->cols, 0);
    // S8: self-calibrating congestion weight (regression state reset)
    gamma_auto = false;
    if (const char* ga = getenv("SCHED_GAMMA_AUTO"))
        gamma_auto = atoi(ga) != 0;
    assigned_rec.clear();
    gamma_num = gamma_den = 0;
    gamma_hat = 0;
    // S9: anti-starvation aging weight, x100 (0 = off, bit-identical)
    age_w = 0;
    if (const char* gw = getenv("SCHED_AGE_W"))
        age_w = atoi(gw);
    // S4: exact optimal (Jonker-Volgenant) assignment. sched-v8: baked ON for
    // the ROOM cell band (1025 < cells <= 90000). room@200 +8.4% verified clean
    // (perr=0); maze (1024 cells, 50 agents) EXCLUDED -- JV measured -3.2% there
    // (tiny map, guided replan wins). rand (4096 cells, 1500 agents) is in-band
    // but the plan() <=800-agent cap sends it to heap (safe). bos/orz/iron out
    // of band. Deadline-checked (aborts -> heap). SCHED_JV env overrides.
    jv_on = (long)env->rows * env->cols > 1025
            && (long)env->rows * env->cols <= 90000;
    if (const char* jv = getenv("SCHED_JV"))
        jv_on = atoi(jv) != 0;
    jv_max_agents = 800;
    if (const char* jm = getenv("SCHED_JV_MAX_AGENTS"))
        jv_max_agents = atoi(jm);
    jv_verbose = false;
    if (const char* jvv = getenv("SCHED_JV_VERBOSE"))
        jv_verbose = atoi(jvv) != 0;
    // diagnostics: per-plan() wall time on stderr (budget verification)
    sched_verbose = false;
    if (const char* sv = getenv("SCHED_VERBOSE"))
        sched_verbose = atoi(sv) != 0;
    dbg_admit_rej = dbg_xings = 0;
    sentinel_seen = false;
    // S1b: one-shot ALT accuracy audit, deferred to the first plan() call
    audit_pending = false;
    if (const char* da = getenv("SCHED_DIST_AUDIT"))
        audit_pending = atoi(da) != 0;
    DefaultPlanner::schedule_initialize(preprocess_time_limit, env);
    if (!warehouse_mode)
        DistOracle::initialize(env, alt_k); // ALT landmarks on large maps (orz/iron)
    ExactDist::initialize(env); // S1: no-op unless SCHED_EXACT on an orz-scale map
    // S3: on iron-scale maps ExactDist is not active, so its free-cell
    // compaction (+ bidir scratch) would otherwise be built lazily by the
    // FIRST bidir_dist call — ~50-150ms charged inside a single 20ms tail
    // slice. initialize() has the multi-second preprocess budget; pay here.
    // (Must follow ExactDist::initialize, which resets its ready flag.)
    if (exact_tails)
        ExactDist::prepare(env);
    // S1: the full scan is only affordable on top of the exact O(1) fields.
    // sched-v7': the is_orz bake is REVERTED (part of the -21.5%@4000 recipe);
    // with ExactDist default-off, full_scan self-disables anyway. Explicit off.
    full_scan_on = false;
    if (const char* fs = getenv("SCHED_FULLSCAN"))
        full_scan_on = atoi(fs) != 0 && ExactDist::active();
    scan_cursor = 0;
}

void plan(int time_limit, std::vector<int>& proposed_schedule, SharedEnvironment* env)
{
    // diagnostics (SCHED_VERBOSE=1): per-call wall time on stderr; RAII so
    // every exit path (warehouse dispatch, S4 JV early return, heap) reports
    struct VerboseTimer
    {
        int tick;
        TimePoint t0;
        ~VerboseTimer()
        {
            if (!sched_verbose)
                return;
            const long long us =
                std::chrono::duration_cast<std::chrono::microseconds>(
                    std::chrono::steady_clock::now() - t0).count();
            if (admit_on || cong_form == 2)
                fprintf(stderr,
                        "[sched] t=%d plan_us=%lld admit_rej=%lld xings=%lld\n",
                        tick, us, dbg_admit_rej, dbg_xings); // cumulative
            else
                fprintf(stderr, "[sched] t=%d plan_us=%lld\n", tick, us);
        }
    } vtimer{env->system_timestep, std::chrono::steady_clock::now()};

    if (warehouse_mode)
    {
        DefaultPlanner::schedule_plan(time_limit, proposed_schedule, env);
        return;
    }

    // S1b: run the deferred audit now that the task pool holds endpoints
    if (audit_pending)
    {
        audit_pending = false;
        ExactDist::audit(env);
    }
    // S8: completion detection + gamma_hat refresh. A tracked task id absent
    // from the pool has completed since our last call (TaskManager erases a
    // finished task from ongoing_tasks and sync_shared_env copies only those,
    // so pool membership is the completion signal). Cost is O(tracked
    // assigned ids) hash lookups per call — never O(pool).
    // Records confirm here too: this snapshot was taken after
    // set_task_assignment ran on our previous proposal, so agent_assigned
    // tells whether the proposal survived validation. Unconfirmed records
    // whose task shows a different holder were reverted — dropped without
    // sampling (the true holder's assign-time data is unrecoverable); a task
    // that completes before it could ever be confirmed is dropped for the
    // same reason.
    // (S10/S12 share this sweep: every record retirement — revert, release,
    // completion — must also release the block line / heat cells the record
    // claimed, which is why the sweep runs for admit_on/heat_on even
    // without gamma_auto.)
    if ((gamma_auto || admit_on || heat_on) && !assigned_rec.empty())
    {
        bool completed_any = false;
        for (auto it = assigned_rec.begin(); it != assigned_rec.end();)
        {
            const auto pit = env->task_pool.find(it->first);
            if (pit != env->task_pool.end())
            {
                if (!it->second.confirmed)
                {
                    if (pit->second.agent_assigned == it->second.agent)
                        it->second.confirmed = true;
                    else
                    {
                        release_claims(it->second); // S10/S12: revert freed
                        it = assigned_rec.erase(it); // proposal was reverted
                        continue;
                    }
                }
                else if (pit->second.agent_assigned != it->second.agent)
                {
                    // a confirmed holder shed its task without a successor
                    // (legacy rematch releases the old task to the pool when
                    // its holder wins a different one). The record could
                    // never produce a gamma sample anyway — any future
                    // assignment overwrites it unsampled — but its S10/S12
                    // claims must stop holding gate capacity / heat now,
                    // not at the task's eventual reassignment.
                    release_claims(it->second);
                    it = assigned_rec.erase(it);
                    continue;
                }
                ++it;
                continue;
            }
            if (gamma_auto && it->second.confirmed)
            {
                // S8: proper through-origin least squares — cong = 0
                // completions self-annihilate (see the knob comment)
                const long long err =
                    (long long)(env->system_timestep - it->second.assign_tick)
                    - it->second.predicted;
                gamma_num += (long long)it->second.cong * err;
                gamma_den += (long long)it->second.cong * it->second.cong;
                completed_any = true;
            }
            release_claims(it->second); // S10/S12: completed claims freed
            it = assigned_rec.erase(it);
        }
        if (completed_any)
            gamma_hat = (int)std::clamp(gamma_num / std::max(1LL, gamma_den),
                                        0LL, (long long)GAMMA_MAX);
    }

    // hard deadline for the whole scheduling pass: return early so the
    // (anytime) default planner receives nearly the full episode budget
    // (S5: SCHED_TIME_CAP_MS > 0 tightens it further, donating the rest)
    int budget_ms = std::min(time_limit / 2, 250);
    if (time_cap_ms > 0)
        budget_ms = std::min(budget_ms, time_cap_ms);
    const TimePoint now = std::chrono::steady_clock::now();
    const TimePoint endtime = now + std::chrono::milliseconds(budget_ms);
    // S3: per-tick slice for the exact-tail BFS (never past the deadline)
    tail_bfs_deadline = std::min(endtime, now + std::chrono::milliseconds(20));
    // S1: refill the per-tick field build budget and arm its deadline —
    // builds are the only unpreemptible cost inside collect_candidates, so
    // they must respect the slice (the 1ms headroom keeps the last admitted
    // build's straddle within about one build of the cap)
    ExactDist::begin_plan(endtime - std::chrono::milliseconds(1));

    // guard distance (cells) under which a held task counts as about-to-open
    const int steps = (int)env->min_planner_communication_time
        / (env->action_time * std::max(1, env->max_counter)) + 1;
    const int swap_horizon = 2 * steps + 4;

    // M4: derive matching pools fresh each episode from the task pool
    // (TaskManager rebuilds agent_assigned/idx_next_loc every episode, so no
    // persistent bookkeeping is needed). A task stays swappable until its
    // first errand is completed; opened tasks are pinned to their holder.
    free_tasks.clear();
    std::unordered_map<int, int> incumbent;      // agent -> currently held unopened task
    for (auto& [t_id, task] : env->task_pool)
    {
        if (task.is_finished())
            continue;
        if (task.agent_assigned == -1)
            free_tasks.insert(t_id);
        else if (task.idx_next_loc == 0
                 && manhattan_guard(env, env->curr_states[task.agent_assigned].location,
                                    task.locations.front()) > swap_horizon)
        {
            // budget mode: the holder may bid on FREE tasks (swap out,
            // budgeted below) but its held task is never matchable by others.
            // legacy mode: held tasks join the pool (full v3 rematching).
            incumbent[task.agent_assigned] = t_id;
            if (!budget_mode)
                free_tasks.insert(t_id);
        }
        // else: opened or about-to-open tasks stay pinned via the prefilled
        // schedule — never rewritten from this (possibly stale) snapshot
    }
    free_agents.clear();
    for (int i = 0; i < env->num_of_agents; i++)
    {
        if (env->curr_task_schedule[i] == -1 || incumbent.count(i))
            free_agents.insert(i);
    }

    // rebuild the spatial index over matchable tasks
    for (auto& b : buckets)
        b.clear();
    for (int t : free_tasks)
        buckets[block_of(env->task_pool[t].locations.front(), env)].push_back(t);

    // refresh the block density map used by the congestion cost term
    if (const char* g = getenv("SCHED_GAMMA"))
        cong_gamma = atoi(g);
    dens.assign(buckets.size(), 0);
    for (int i = 0; i < env->num_of_agents; i++)
        dens[block_of(env->curr_states[i].location, env)]++;
    // S11 (form 2): refresh the busy-agent segment index for the crossing
    // congestion — same once-per-plan() snapshot cadence as dens above.
    // Skipped when the crossing count is provably never consumed this tick:
    // pair_cost only calls congestion() when its gamma is nonzero and
    // record_assign only computes cong under gamma_auto, so with a zero
    // fixed gamma and auto off the O(busy agents x trace blocks) rebuild
    // would be pure dead work every tick. The || gamma_auto term is
    // required (not gamma_hat != 0): with auto on but gamma_hat still 0,
    // record_assign consumes the crossing count for the regression.
    // cong_gamma was refreshed from SCHED_GAMMA above, and env knobs are
    // static per run, so this gate is constant for the whole run.
    if (cong_form == 2 && (cong_gamma != 0 || gamma_auto))
        rebuild_segments(env);

    // S4: exact optimal matching replaces the greedy heap on small maps.
    // Legacy mode only — budget mode's margin-gated swap churn has no
    // analogue in a one-shot matching (and small maps are never budget mode
    // unless forced). The sub-deadline leaves the heap fallback a usable
    // remainder of the slice; a guard/deadline miss leaves the pools and
    // proposed_schedule untouched, so falling through is safe.
    if (jv_on && !budget_mode && env->num_of_agents <= jv_max_agents
        && (long)env->rows * env->cols <= 90000)
    {
        const TimePoint jv_deadline =
            now + std::chrono::milliseconds(budget_ms * 3 / 4);
        if (jv_assign(proposed_schedule, env, incumbent, jv_deadline))
        {
            release_stolen_incumbents(proposed_schedule, incumbent);
            return;
        }
    }

    const int K = candidates_k(env);

    // per-agent candidate lists + a global min-heap of best proposals
    struct Proposal { int cost, agent, task; };
    struct Cmp { bool operator()(const Proposal& a, const Proposal& b) const { return a.cost > b.cost; } };
    std::priority_queue<Proposal, std::vector<Proposal>, Cmp> heap;
    std::unordered_map<int, std::vector<std::pair<int, int>>> cand; // agent -> sorted (cost, task)
    std::unordered_map<int, size_t> cursor;

    cand.reserve(free_agents.size() * 2);
    // S1 full scan / S11 form 2: visit agents in a rotating sorted order so
    // the deadline break below cannot starve the same trailing agents call
    // after call — the two regimes whose per-agent seeding cost can trip
    // the deadline (full-pool scoring; crossing-count sweeps). NOT applied
    // unconditionally: with all knobs off the sorted order would perturb
    // heap tie-breaking versus the baseline's set order, breaking the P1
    // all-knobs-off bit-identity guarantee.
    const bool rotate_seed = full_scan_on || cong_form == 2;
    std::vector<int> order(free_agents.begin(), free_agents.end());
    if (rotate_seed && !order.empty())
    {
        std::sort(order.begin(), order.end());
        std::rotate(order.begin(), order.begin() + scan_cursor % (int)order.size(),
                    order.end());
    }
    // S1 fullscan: seeding gets a sub-deadline that reserves ~30% of the
    // slice for the commit loop below. Full-pool scans cost ~1ms/agent, so
    // seeding run to the wire would leave the heap only its 64-op grace
    // window — at most ~63 assignment decisions per tick, a ramp-up collapse
    // that discards nearly all the scan work it just paid for.
    const TimePoint seed_end = full_scan_on
        ? now + std::chrono::milliseconds(budget_ms * 7 / 10)
        : endtime;
    int seeded = 0;
    for (int a : order)
    {
        if (std::chrono::steady_clock::now() > seed_end)
            break;
        auto& list = cand[a];
        const auto inc_it = incumbent.find(a);
        collect_candidates(a, K, env, list, inc_it == incumbent.end() ? -1 : inc_it->second);
        cursor[a] = 0;
        if (!list.empty())
            heap.push({list[0].first, a, list[0].second});
        seeded++;
    }
    if (rotate_seed && !order.empty())
        scan_cursor = (scan_cursor + seeded) % (int)order.size();

    struct SwapWish { int gain, agent, task; };
    std::vector<SwapWish> swap_wish;
    std::unordered_set<int> assigned_agents;
    int heap_ops = 0;
    while (!heap.empty())
    {
        if ((++heap_ops & 63) == 0 && std::chrono::steady_clock::now() > endtime)
            break;
        Proposal p = heap.top();
        heap.pop();
        if (assigned_agents.count(p.agent))
            continue;
        if (!free_tasks.count(p.task))
        {
            // task taken: advance this agent's cursor to its next free candidate
            auto& list = cand[p.agent];
            size_t& cur = cursor[p.agent];
            while (++cur < list.size() && !free_tasks.count(list[cur].second)) {}
            if (cur < list.size())
            {
                heap.push({list[cur].first, p.agent, list[cur].second});
            }
            else
            {
                // candidates exhausted: re-collect wider (rare). incumbent
                // stays -1 (passing it would alter selection/hysteresis on
                // this pre-existing path even with knobs off) but S10 must
                // still never admission-reject the agent's own incumbent —
                // hence the admission-only exemption parameter. (The 15%
                // hysteresis stays dropped here — pre-existing behavior,
                // intentionally unchanged.)
                const auto rit = incumbent.find(p.agent);
                collect_candidates(p.agent, 2 * K, env, list, -1,
                                   rit == incumbent.end() ? -1 : rit->second);
                cur = 0;
                if (!list.empty())
                    heap.push({list[0].first, p.agent, list[0].second});
                // S1 fullscan: a re-collect rescanned the whole pool (~1ms),
                // far coarser than the 64-op clock granularity above
                if (full_scan_on && std::chrono::steady_clock::now() > endtime)
                    break;
            }
            continue;
        }
        const auto inc_it = incumbent.find(p.agent);
        if (!budget_mode)
        {
            if (proposed_schedule[p.agent] != p.task)
            {
                proposed_schedule[p.agent] = p.task;
                // S8: record only when the task changes hands — an incumbent
                // keeping its task must not reset its assign_tick
                record_assign(p.agent, p.task, env);
            }
            assigned_agents.insert(p.agent);
            free_agents.erase(p.agent);
            free_tasks.erase(p.task);
            continue;
        }
        if (inc_it != incumbent.end() && p.task != inc_it->second)
        {
            // a swap: defer — every goal change costs the (default) planner a
            // guide-path recompute, and its per-episode capacity shrinks with
            // team and map size; unbounded churn starves it into stale
            // guidance for the whole fleet (the server-scale collapse).
            // Require a clear margin and rank by gain; commit only the top B.
            auto& list = cand[p.agent];
            int inc_cost = -1;
            for (auto& [c, t] : list)
                if (t == inc_it->second) { inc_cost = c; break; }
            if (inc_cost >= 0 && p.cost * 4 <= inc_cost * 3) // >=25% gain
                swap_wish.push_back({inc_cost - p.cost, p.agent, p.task});
            assigned_agents.insert(p.agent); // handled either way this episode
            continue;
        }
        // commit the globally cheapest surviving pair (skip no-op rewrites
        // of the incumbent — fewer stale-snapshot writes, fewer race windows)
        if (proposed_schedule[p.agent] != p.task)
        {
            proposed_schedule[p.agent] = p.task;
            record_assign(p.agent, p.task, env); // S8: commit-time record
        }
        assigned_agents.insert(p.agent);
        free_agents.erase(p.agent);
        free_tasks.erase(p.task);
    }

    // commit the largest-gain swaps up to the churn budget; everyone else
    // keeps their incumbent (prefill already says so). Released tasks return
    // via the fresh pool derivation next episode — no same-episode cascades.
    std::sort(swap_wish.begin(), swap_wish.end(),
              [](const SwapWish& a, const SwapWish& b) { return a.gain > b.gain; });
    const long cells = (long)env->rows * env->cols;
    const int churn_budget = cells > 2000000 ? 8 : cells > 90000 ? 32 : 128;
    int committed = 0;
    for (const auto& w : swap_wish)
    {
        if (committed >= churn_budget)
            break;
        if (!free_tasks.count(w.task))
            continue; // taken by a free agent or an earlier swap
        proposed_schedule[w.agent] = w.task;
        record_assign(w.agent, w.task, env); // S8: reassignment commit
        free_tasks.erase(w.task);
        free_agents.erase(w.agent);
        committed++;
    }

    if (!budget_mode)
        release_stolen_incumbents(proposed_schedule, incumbent);
    // budget mode: unmatched holders keep incumbents via the prefill —
    // held tasks were never matchable, so no release/duplicate paths exist
}

}

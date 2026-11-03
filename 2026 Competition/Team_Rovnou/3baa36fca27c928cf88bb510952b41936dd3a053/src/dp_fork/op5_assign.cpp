// F3 --- implementation of the greedy joint-assignment engine core.
// See op5_assign.h for the design contract and reference map.

#include "op5_assign.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace DPFork {
namespace Op5 {

namespace {

// Deterministic mixing for tie-breaks the ordering key does not resolve (L11:
// seeded splitmix64 only, no rand, no float in any ordering key).
inline std::uint64_t splitmix64(std::uint64_t x) {
    x += 0x9E3779B97F4A7C15ULL;
    x = (x ^ (x >> 30)) * 0xBF58476D1CE4E5B9ULL;
    x = (x ^ (x >> 27)) * 0x94D049BB133111EBULL;
    return x ^ (x >> 31);
}

constexpr double kInitialTemperature = 0.001;
constexpr double kTemperatureDecay = 0.999;
constexpr double kBlockerSkipProbability = 0.2;
constexpr int kStopPollStride = 16;

}  // namespace

JointAssigner::JointAssigner(const GridView& grid, Heuristic h, AssignConfig cfg)
    : grid_(grid), h_(std::move(h)), cfg_(cfg), reservation_(grid) {}

std::vector<std::int64_t> nms_random_robot_power(
        const std::vector<RobotState>& robots) {
    std::vector<int> priority_order(robots.size());
    std::iota(priority_order.begin(), priority_order.end(), 0);
    std::stable_sort(priority_order.begin(), priority_order.end(),
                     [&robots](int left, int right) {
        const RobotState& lhs = robots[static_cast<std::size_t>(left)];
        const RobotState& rhs = robots[static_cast<std::size_t>(right)];
        const std::int64_t lhs_priority = lhs.has_task ? lhs.task_distance : -1;
        const std::int64_t rhs_priority = rhs.has_task ? rhs.task_distance : -1;
        return lhs_priority < rhs_priority;
    });

    const std::int64_t max_weight =
        static_cast<std::int64_t>(robots.size()) + 1;
    std::vector<std::int64_t> power(robots.size(), 0);
    for (std::size_t rank = 0; rank < priority_order.size(); ++rank) {
        const int robot = priority_order[rank];
        if (!robots[static_cast<std::size_t>(robot)].has_task) continue;
        const std::int64_t numerator =
            max_weight - static_cast<std::int64_t>(rank);
        power[static_cast<std::size_t>(robot)] = numerator * numerator;
    }
    return power;
}

Reservation::Node JointAssigner::node_(int r) const {
    const RobotState& s = (*robots_)[static_cast<std::size_t>(r)];
    return Reservation::Node{s.cell, s.ori};
}

std::int64_t JointAssigner::op_key_(int r, OpId opid) const {
    const RobotState& s = (*robots_)[static_cast<std::size_t>(r)];
    const Expansion ex = expand_op(grid_, s.cell, s.ori, opid);
    // Candidates and op0 are always valid at call sites; an invalid op would rank
    // as unreachable (never selected).
    if (!ex.valid) return static_cast<std::int64_t>(1) << 40;
    return smart_dist(grid_, r, s.cell, s.ori, s.goal_cell, h_, opid, ex);
}

std::int64_t JointAssigner::gain_(int r, OpId opid) const {
    // base_key (smart_dist of the hold, op0) minus the op's key. > 0 == progress:
    // a lower smart_dist is a better op, so choosing it raises the objective.
    return base_key_[static_cast<std::size_t>(r)] - op_key_(r, opid);
}

void JointAssigner::score_add_(int r, OpId opid, int sign) {
    cur_score_ += static_cast<std::int64_t>(sign) * gain_(r, opid) *
                  power_[static_cast<std::size_t>(r)];
}

void JointAssigner::reserve_(int r, OpId opid) {
    reservation_.add_op(r, node_(r), opid);
    score_add_(r, opid, +1);
}

void JointAssigner::unreserve_(int r, OpId opid) {
    reservation_.remove_op(r, node_(r), opid);
    score_add_(r, opid, -1);
}

std::uint64_t JointAssigner::next_random_() {
    random_state_ = splitmix64(random_state_);
    return random_state_;
}

double JointAssigner::next_unit_() {
    constexpr double kInverse53 = 1.0 / 9007199254740992.0;
    return static_cast<double>(next_random_() >> 11) * kInverse53;
}

bool JointAssigner::consider_() {
    if (cur_score_ >= old_score_) return true;
    if (!search_mode_ || temperature_ <= 0.0) return false;
    const double scale = static_cast<double>(
        std::max<std::int64_t>(1, std::abs(old_score_)));
    const double relative_loss =
        static_cast<double>(old_score_ - cur_score_) / scale;
    return next_unit_() < std::exp(-relative_loss / temperature_);
}

bool JointAssigner::poll_stop_(bool force) {
    if (stop_requested_ || !should_stop_) return stop_requested_;
    ++stop_poll_work_;
    if (!force && stop_poll_work_ < kStopPollStride) return false;
    stop_poll_work_ = 0;
    stop_requested_ = should_stop_();
    return stop_requested_;
}

const std::vector<OpId>& JointAssigner::candidates_(int r) {
    if (!cand_ready_[static_cast<std::size_t>(r)]) {
        const RobotState& s = (*robots_)[static_cast<std::size_t>(r)];
        // include_wait == false: op0 (WWWWW) is the separate guaranteed hold, so
        // the candidate search ranks only ops 1..128 (reference robot_desires
        // starts at desired = 1).
        cand_[static_cast<std::size_t>(r)] = candidate_order(
            grid_, r, s.cell, s.ori, s.goal_cell, h_, false);
        cand_ready_[static_cast<std::size_t>(r)] = 1;
        // Funnel (counted ONCE per robot, at pool-offer time, so the pipeline is a
        // monotone narrowing generated >= valid >= considered >= accepted):
        //   generated == the raw pool offered this robot BEFORE legality: ids
        //     1..128 (WWWWW/op0 is the separate guaranteed hold, include_wait=false).
        //   valid == those ops that passed wall/action legality (the ranked list).
        // ops_generated must NOT be counted per build_ try (that inverts the funnel
        // below valid and collapses it onto ops_considered -- the L7 receipt goes
        // inert). See tests/op5_assign_test.cpp test_funnel_monotone_and_distinct.
        funnel_.ops_generated += static_cast<long long>(kNumOps - 1);
        funnel_.ops_valid +=
            static_cast<long long>(cand_[static_cast<std::size_t>(r)].size());
    }
    return cand_[static_cast<std::size_t>(r)];
}

// Reference build(r, depth, counter) tri-state, greedy variant:
//   1 = accepted (r left with a reserved op),
//   2 = hard-stop (reconstruction budget exhausted -> complete-or-refuse),
//   0 = exhausted (no candidate placed; nothing reserved for r).
// A consider()-rejected free placement is treated as "try the next candidate"
// (continue), NOT the reference's res==2 abort: that abort is an SA-time pruning
// deferred to F4; F3's greedy is complete -- a robot exhausts its candidate list
// before falling back to op0.
int JointAssigner::build_(int r) {
    if (counter_ >= cfg_.reconstruct_budget) return 2;  // budget -> complete-or-refuse
    visited_[static_cast<std::size_t>(r)] = visited_gen_;
    const OpId old_desired = desires_[static_cast<std::size_t>(r)];

    for (OpId opid : candidates_(r)) {
        if (poll_stop_()) return 2;
        // considered == the ops the greedy joint selection actually RANKED (tried),
        // the L7 acc_pct denominator (accepted/considered = won/tried). Distinct
        // from generated (pool offered, counted in candidates_): a build_ that
        // returns on first acceptance ranks far fewer ops than the pool produced.
        ++funnel_.ops_considered;
        const int blk = reservation_.blocker(r, node_(r), opid);

        if (blk == Reservation::kNone) {
            reserve_(r, opid);
            desires_[static_cast<std::size_t>(r)] = opid;
            if (consider_()) {
                ++funnel_.ops_accepted;
                return 1;
            }
            // Placement lowers the objective: undo and try the next candidate.
            unreserve_(r, opid);
            desires_[static_cast<std::size_t>(r)] = old_desired;
            continue;
        }
        if (blk == Reservation::kMulti) continue;              // >=2 blockers: SKIP
        if (!cfg_.enable_reconstruction) continue;             // killed greedy arm
        if (search_mode_ && next_unit_() < kBlockerSkipProbability) continue;
        if (visited_[static_cast<std::size_t>(blk)] == visited_gen_)
            continue;                                          // in this chain: forbid re-entry

        // Single blocker: detach it (priority inheritance), tentatively place r,
        // recursively rebuild the blocker out of the way.
        const OpId blk_old = desires_[static_cast<std::size_t>(blk)];
        unreserve_(blk, blk_old);
        reserve_(r, opid);
        desires_[static_cast<std::size_t>(r)] = opid;
        ++counter_;
        const int res = build_(blk);
        if (res == 1) {
            ++funnel_.ops_accepted;
            return 1;
        }
        if (res == 2) {
            // Hard-stop propagates: unwind this frame and abort the chain.
            unreserve_(r, opid);
            reserve_(blk, blk_old);
            desires_[static_cast<std::size_t>(r)] = old_desired;
            return 2;
        }
        // res == 0: the blocker could not be rebuilt -> roll back this attempt and
        // try r's next candidate.
        unreserve_(r, opid);
        reserve_(blk, blk_old);
        desires_[static_cast<std::size_t>(r)] = old_desired;
    }

    visited_[static_cast<std::size_t>(r)] = 0;
    desires_[static_cast<std::size_t>(r)] = old_desired;
    return 0;
}

bool JointAssigner::build_top_(int r) {
    ++visited_gen_;
    counter_ = 0;
    old_score_ = cur_score_;
    // Un-reserve r's current op (op0 at this point; op0 gain == 0 so the objective
    // is unchanged) so build_ can search from a clean slate for r.
    unreserve_(r, desires_[static_cast<std::size_t>(r)]);
    const int res = build_(r);
    if (res != 1) {
        // 0 (exhausted) or 2 (budget): restore r's hold. Complete-or-refuse.
        reserve_(r, desires_[static_cast<std::size_t>(r)]);
        return false;
    }
    return true;
}

std::vector<int> JointAssigner::build_order_(
    const std::vector<RobotState>& robots) const {
    const int n = static_cast<int>(robots.size());
    std::vector<int> order(static_cast<std::size_t>(n));
    std::iota(order.begin(), order.end(), 0);

    if (cfg_.nms_random_power) {
        const std::vector<std::int64_t> power =
            nms_random_robot_power(robots);
        std::stable_sort(order.begin(), order.end(),
                         [&power](int left, int right) {
            return std::tie(power[static_cast<std::size_t>(left)], left) >
                   std::tie(power[static_cast<std::size_t>(right)], right);
        });
        return order;
    }

    // robot_power ranking (v1, no per-map exponents): primary key is task
    // distance -- robots FARTHER from goal rank higher (more progress at stake),
    // so they claim paths first and are the ones reconstruction pushes toward.
    // Ties the distance does not break are resolved by a seeded splitmix64 hash of
    // the robot id (deterministic given seed) -- integer only.
    std::stable_sort(
        order.begin(), order.end(), [&](int a, int b) {
            const std::int64_t da =
                h_(a, robots[static_cast<std::size_t>(a)].cell);
            const std::int64_t db =
                h_(b, robots[static_cast<std::size_t>(b)].cell);
            if (da != db) return da > db;  // farther first
            const std::uint64_t ha =
                splitmix64(cfg_.seed ^ static_cast<std::uint64_t>(a));
            const std::uint64_t hb =
                splitmix64(cfg_.seed ^ static_cast<std::uint64_t>(b));
            if (ha != hb) return ha < hb;
            return a < b;
        });
    return order;
}

AssignResult JointAssigner::assign(const std::vector<RobotState>& robots) {
    const int n = static_cast<int>(robots.size());
    robots_ = &robots;
    search_mode_ = false;
    random_state_ = cfg_.seed;
    temperature_ = 0.0;
    stop_poll_work_ = 0;
    stop_requested_ = false;

    // Fresh per-window state. reset() rebinds the (possibly unchanged) grid and
    // hard-clears; clear() alone would leave stale allocations sized wrong if the
    // grid changed, so reset() is the safe per-assign bind for the engine core.
    reservation_.reset(grid_);
    desires_.assign(static_cast<std::size_t>(n), 0);
    power_.assign(static_cast<std::size_t>(n), 0);
    base_key_.assign(static_cast<std::size_t>(n), 0);
    cand_.assign(static_cast<std::size_t>(n), {});
    cand_ready_.assign(static_cast<std::size_t>(n), 0);
    visited_.assign(static_cast<std::size_t>(n), 0);
    visited_gen_ = 0;
    cur_score_ = 0;
    counter_ = 0;
    funnel_.reset();

    // Per-robot power and the op0 baseline key.
    const std::vector<int> order = build_order_(robots);
    if (cfg_.nms_random_power) {
        power_ = nms_random_robot_power(robots);
    } else {
        for (int i = 0; i < n; ++i)
            power_[static_cast<std::size_t>(order[static_cast<std::size_t>(i)])] =
                static_cast<std::int64_t>(n) - i;
    }
    for (int r = 0; r < n; ++r) base_key_[static_cast<std::size_t>(r)] = op_key_(r, 0);

    // Reserve every robot's WWWWW hold. Distinct start cells never share a slot
    // cell, so the all-op0 assignment is always collision-free (op0 gain == 0, so
    // the objective starts at 0).
    for (int r = 0; r < n; ++r) reserve_(r, 0);

    // Greedy build in power order; reconstruction may already have improved a
    // robot before its own turn, in which case it is skipped.
    poll_stop_(true);
    for (int r : order) {
        if (stop_requested_) break;
        if (desires_[static_cast<std::size_t>(r)] != 0) continue;
        build_top_(r);
    }

    // Assemble the complete-or-refuse output + funnel executor-reach proxies.
    long long motions = 0;
    for (int r = 0; r < n; ++r)
        if (desires_[static_cast<std::size_t>(r)] != 0) ++motions;  // op0 is the only all-W op
    funnel_.actions_committed = n;        // F3 proxy: one committed action/robot (F5 owns commit_slots)
    funnel_.committed_from_5slot = n;     // THE MANDATE: every op is a 5-slot op by construction
    funnel_.motions_staged = motions;
    funnel_.outcome =
        motions > 0 ? Outcome::GreedyComplete : Outcome::AllWRefuse;
    return current_result_();
}

AssignResult JointAssigner::current_result_() const {
    AssignResult result;
    result.ops = desires_;
    result.score = cur_score_;
    result.funnel = funnel_;
    return result;
}

SearchResult JointAssigner::search(
        const std::vector<RobotState>& robots, int max_iterations,
        const std::function<bool()>& should_stop) {
    should_stop_ = should_stop;
    SearchResult result;
    result.best = assign(robots);
    if (robots.empty() || max_iterations <= 0 || stop_requested_) {
        should_stop_ = {};
        return result;
    }

    search_mode_ = true;
    random_state_ = splitmix64(cfg_.seed ^ 0x4f50355341554c4cULL);
    temperature_ = kInitialTemperature;
    for (int iteration = 0; iteration < max_iterations; ++iteration) {
        if (poll_stop_(true)) break;
        const int robot = static_cast<int>(
            next_random_() % static_cast<std::uint64_t>(robots.size()));
        const std::int64_t before = cur_score_;
        const bool accepted = build_top_(robot);
        ++result.iterations_run;
        if (accepted) ++result.accepted;
        if (accepted && cur_score_ > before) ++result.improving;
        if (cur_score_ > result.best.score) result.best = current_result_();
        temperature_ *= kTemperatureDecay;
    }
    search_mode_ = false;
    should_stop_ = {};
    result.best.funnel = funnel_;
    return result;
}

}  // namespace Op5
}  // namespace DPFork

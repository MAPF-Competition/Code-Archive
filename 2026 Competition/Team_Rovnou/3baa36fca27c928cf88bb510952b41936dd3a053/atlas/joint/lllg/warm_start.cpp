#include "warm_start.h"

#include <stdexcept>

#include "../../geom/action_tube.h"  // TubeState, next_state

namespace atlas {
namespace {

// One full ACTION of the tube model: counter_max applications of the ONE-TICK transition.
// This mirrors pibt.cpp advance_action deliberately -- the seed was produced by
// pibt_rollout, which advances exactly this way, so replaying it any other way would
// compare the fleet against states the plan never predicted. It is duplicated rather than
// exported because pibt.cpp owns the ranking, and a warm start that had to link the joint
// solver to check a suffix would make every future PIBT edit a warm-start edit.
TubeState advance_slot(const TubeState& s, Act a, int cols) {
    TubeState out = s;
    for (int i = 0; i < s.counter_max; ++i) out = next_state(out, a, cols);
    return out;
}

bool grid_usable(const GridView& g) {
    if (g.map == nullptr || g.rows <= 0 || g.cols <= 0) return false;
    const std::size_t cells =
        static_cast<std::size_t>(g.rows) * static_cast<std::size_t>(g.cols);
    return g.map->size() >= cells;
}

// The number of seed slots the robot has already CONSUMED, or -1 when the robot is not on
// this plan at all.
//
// The tube keeps a robot's cell and orientation at their PRE-action values until the
// counter completes, so a MID-ACTION robot still reports the boundary state its committed
// action started from. That is what makes one matcher serve both cases: a committed robot
// matches at the slot it is currently executing, and is required to be executing THAT
// slot's action -- the suffix then begins with the action already in flight, which is the
// only head the executor can obey.
//
// Ties (a schedule that revisits a state, e.g. through W slots) resolve to the FIRST
// match. Re-offering a wait the executor may already have consumed costs a hold; skipping
// a motion it has not consumed costs a collision.
int consumed_prefix(const std::vector<Act>& schedule, const RobotState& root,
                    const RobotState& now, int cols) {
    const bool committed = now.is_committed();
    const int slots = static_cast<int>(schedule.size());
    TubeState s = root.to_tube_state();
    for (int k = 0; k <= slots; ++k) {
        const bool here = s.location == now.cell() && s.orientation == now.orientation();
        if (here && !committed) return k;
        if (here && committed && k < slots &&
            schedule[static_cast<std::size_t>(k)] == now.current_action()) {
            return k;
        }
        if (k == slots) break;
        s = advance_slot(s, schedule[static_cast<std::size_t>(k)], cols);
    }
    return -1;
}

// Refuse the WHOLE joint seed. Its slots are still COUNTED: a seed thrown away without
// being counted is a seed that never has to explain itself.
WarmStartResult refuse_all(const AcceptedLllgSeed& seed, std::size_t fleet,
                           WarmStartCause cause) {
    WarmStartResult r;
    r.seed.assign(fleet, std::vector<Act>{});
    r.cause.assign(fleet, cause);
    r.slots_considered = seed.slot_count();
    r.slots_invalidated = r.slots_considered;
    return r;
}

// The JOINT gate: the conditions under which the seed as a whole cannot be reconciled
// robot by robot, because the source generation, the profile, or the root snapshot is
// ambiguous. kReused here means only "proceed to the per-robot reconciliation".
WarmStartCause joint_gate(const AcceptedLllgSeed& seed, const std::vector<RobotState>& now,
                          const SmallLllgProfile& profile, const GridView& grid) {
    if (!grid_usable(grid) || profile.guidance_horizon <= 0) {
        return WarmStartCause::kUnsupported;
    }
    if (seed.generation_id < 0) return WarmStartCause::kNoAcceptedSource;
    if (seed.profile_hash != profile.hash()) return WarmStartCause::kProfileChange;
    if (!seed.valid() || seed.root.size() != now.size()) {
        return WarmStartCause::kGenerationMismatch;
    }
    for (std::size_t r = 0; r < now.size(); ++r) {
        if (seed.root[r].robot_id() != now[r].robot_id()) {
            return WarmStartCause::kGenerationMismatch;
        }
    }
    return WarmStartCause::kReused;
}

// The emitted seed for a reusable robot: the unconsumed suffix, capped at the guidance
// window, then extended with terminal HOLDS -- never with invented motions, which the
// certificate would have to veto and the search would have to un-learn. `reused` reports
// how many SEED slots reached the output; everything else the robot's schedule held is
// invalidated by the caller, so no slot escapes the ledger.
std::vector<Act> padded_suffix(const std::vector<Act>& schedule, int consumed, int horizon,
                               long long& reused) {
    const std::size_t window = static_cast<std::size_t>(horizon);
    std::vector<Act> suffix;
    suffix.reserve(window);
    for (std::size_t i = static_cast<std::size_t>(consumed);
         i < schedule.size() && suffix.size() < window; ++i) {
        suffix.push_back(schedule[i]);
    }
    reused = static_cast<long long>(suffix.size());
    suffix.resize(window, Act::W);
    return suffix;
}

// Per robot, the reason this suffix may NOT be reused -- or kReused, with `consumed` set
// to the prefix the executor got through.
WarmStartCause classify(const AcceptedLllgSeed& seed, const std::vector<RobotState>& now,
                        const std::vector<int>& goal_now,
                        const std::vector<std::uint64_t>& residual_now, std::size_t r,
                        int cols, int& consumed) {
    consumed = -1;
    const RobotState& root = seed.root[r];
    if (root.counter_max() <= 0) return WarmStartCause::kUnsupported;
    if (goal_now[r] != seed.goal_cell[r]) return WarmStartCause::kNewTask;
    if (residual_now[r] != seed.residual_digest[r]) {
        return WarmStartCause::kResidualMismatch;
    }
    consumed = consumed_prefix(seed.schedule[r], root, now[r], cols);
    if (consumed < 0) return WarmStartCause::kStateDeviation;
    return WarmStartCause::kReused;
}

}  // namespace

bool AcceptedLllgSeed::valid() const {
    if (generation_id < 0) return false;
    const std::size_t fleet = root.size();
    return schedule.size() == fleet && goal_cell.size() == fleet &&
           residual_digest.size() == fleet;
}

long long AcceptedLllgSeed::slot_count() const {
    long long total = 0;
    for (const std::vector<Act>& s : schedule) {
        total += static_cast<long long>(s.size());
    }
    return total;
}

WarmStartResult warm_start(const AcceptedLllgSeed& seed,
                           const std::vector<RobotState>& now,
                           const std::vector<int>& goal_now,
                           const std::vector<std::uint64_t>& residual_now,
                           const SmallLllgProfile& profile, const GridView& grid) {
    const std::size_t fleet = now.size();
    if (goal_now.size() != fleet || residual_now.size() != fleet) {
        throw std::invalid_argument(
            "warm_start: goal_now/residual_now must cover the fleet exactly");
    }

    const WarmStartCause gate = joint_gate(seed, now, profile, grid);
    if (gate != WarmStartCause::kReused) return refuse_all(seed, fleet, gate);

    WarmStartResult out;
    out.seed.assign(fleet, std::vector<Act>{});
    out.cause.assign(fleet, WarmStartCause::kUnsupported);
    for (std::size_t r = 0; r < fleet; ++r) {
        const long long considered = static_cast<long long>(seed.schedule[r].size());
        out.slots_considered += considered;

        int consumed = -1;
        const WarmStartCause cause =
            classify(seed, now, goal_now, residual_now, r, grid.cols, consumed);
        out.cause[r] = cause;
        if (cause != WarmStartCause::kReused) {
            out.slots_invalidated += considered;
            continue;
        }

        long long reused = 0;
        out.seed[r] = padded_suffix(seed.schedule[r], consumed,
                                    profile.guidance_horizon, reused);
        out.slots_reused += reused;
        out.slots_invalidated += considered - reused;
    }
    return out;
}

}  // namespace atlas

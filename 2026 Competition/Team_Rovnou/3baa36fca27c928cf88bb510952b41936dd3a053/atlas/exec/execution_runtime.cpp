// atlas::ExecutionRuntime translation unit -- the single Atlas owner of execution
// state (recovery defect D3; 4.2/4.3/6.4/7-R3). See execution_runtime.h for the
// contract. Framework-FREE: C++ standard library + atlas headers only.
//
// The nontrivial reconciliation lives here (out-of-line) per IMPLEMENTATION_PLAN
// 3.2; the atlas `unit` rule links this object into every framework-free test, so
// the module is exercised without the header carrying its logic inline.
#include "exec/execution_runtime.h"

#include <chrono>

#include <algorithm>

#include <cstddef>
#include <stdexcept>
#include <utility>
#include <vector>

#include "core/action.h"
#include "core/plan_generation.h"
#include "core/robot_state.h"

namespace atlas {

#ifdef ATLAS_COMMAND_SEAM
// TEST-ONLY (see execution_runtime.h). Not present in any production build.
namespace testing {
namespace {
CommandFleetSeam g_command_fleet_seam = nullptr;
}  // namespace
void set_command_fleet_seam(CommandFleetSeam fn) { g_command_fleet_seam = fn; }
void run_command_fleet_seam(ExecutionRuntime& rt, int robot) {
    if (g_command_fleet_seam != nullptr) g_command_fleet_seam(rt, robot);
}
}  // namespace testing
#endif  // ATLAS_COMMAND_SEAM

namespace {

// The pure spatial (motion) sequence of a queue. The runtime's residual queues are
// motion-only, but this stays motion-aware so a stray staged wait never miscounts.
std::vector<Act> motions_of(const StagedQueue& q) {
    std::vector<Act> out;
    out.reserve(q.size());
    for (const StagedEntry& e : q.entries()) {
        if (e.is_motion()) out.push_back(e.action());
    }
    return out;
}

int motion_count(const StagedQueue& q) {
    int c = 0;
    for (const StagedEntry& e : q.entries()) {
        if (e.is_motion()) ++c;
    }
    return c;
}

// R4 per-robot compose guard (recovery §4.7, §7-R4). `live` is a valid CONTINUATION
// BASE for a fresh prefix iff it is a FRONT-SUFFIX of the residual the planner assumed:
// the robot either stayed put (live == assumed) or drained leading fronts as expected
// (live == a tail of assumed). Any other relation is a divergence (a reassignment
// replaced the actions, or the queue is longer than assumed) and must NOT be composed
// onto. Both sequences are motion-only (the residual queues are motion-only; the planner
// stamps a motion-only assumed residual).
bool is_front_suffix(const std::vector<Act>& live, const std::vector<Act>& assumed) {
    if (live.size() > assumed.size()) return false;
    const std::size_t off = assumed.size() - live.size();
    for (std::size_t i = 0; i < live.size(); ++i) {
        if (live[i] != assumed[off + i]) return false;
    }
    return true;
}

// Validate robot_count BEFORE any member is constructed. robot_count_ is declared
// (and therefore initialized) before executor_/residual_, so throwing here makes
// the documented std::invalid_argument reach the caller instead of the
// std::length_error a negative count would otherwise raise when ExecutorCore casts
// it to std::size_t.
int require_nonneg_count(int robot_count) {
    if (robot_count < 0) {
        throw std::invalid_argument("ExecutionRuntime: negative robot_count");
    }
    return robot_count;
}

}  // namespace

ExecutionRuntime::ExecutionRuntime(GridView grid, AgentSize agent_size,
                                   int robot_count, int certify_max_rounds)
    : grid_(grid),
      agent_size_(agent_size),
      robot_count_(require_nonneg_count(robot_count)),
      executor_(grid, agent_size, robot_count, certify_max_rounds),
      residual_(static_cast<std::size_t>(robot_count)),
      degraded_(static_cast<std::size_t>(robot_count), 0),
      stall_ticks_(static_cast<std::size_t>(robot_count), 0),
      release_latch_(static_cast<std::size_t>(robot_count), 0),
      order_(grid.rows * grid.cols, robot_count),
      order_stopped_(static_cast<std::size_t>(robot_count), 0),
      decision_shapes_(static_cast<std::size_t>(robot_count), 0),
      staged_plan_gen_(static_cast<std::size_t>(robot_count), 0),
      barrier_held_(static_cast<std::size_t>(robot_count), 0) {
    // SEED THE COMMAND-INPUT SLOT, so it is never empty. The executor's first tick can happen
    // before the planner's first publish (the framework tolerates an initial-planning timeout and
    // keeps ticking), and a command path that has to branch on "nothing published yet" is a
    // command path with a second code path nobody tests. The seed is all-zero: generation 0 never
    // outruns a staged plan generation, so it RELEASES the barrier. Fail-open is correct here and
    // only here -- the barrier exists to ADD stops, and a stop invented from a missing snapshot
    // would hold a fleet for a reassignment that never happened.
    {
        auto seed = std::make_shared<CommandInputs>();
        seed->snapshot_id = 0;
        seed->robot_count = robot_count_;
        seed->accepted_asg_gen.assign(static_cast<std::size_t>(robot_count_), 0);
        command_inputs_.publish(std::move(seed));
    }
    // SEED THE STATUS SLOT TOO, for the mirror-image reason: the PLANNER's first window runs
    // CONCURRENTLY with the executor's first ticks, so it can ask for the executor's state before
    // MAIN has published one. An all-zero status is the truth at that point (nothing published,
    // nothing staged, nothing completed) and it carries a digest of 0 for every robot -- the
    // established "no residual identity" sentinel, so a reassignment transaction built before the
    // first tick claims an identity it cannot have, and is refused rather than believed.
    {
        auto seed = std::make_shared<ExecStatus>();
        seed->snapshot_id = 0;
        seed->robot_count = robot_count_;
        seed->residual_digest.assign(static_cast<std::size_t>(robot_count_), 0);
        seed->staged_plan_gen.assign(static_cast<std::size_t>(robot_count_), 0);
        exec_status_.publish(std::move(seed));
    }
    // Declared after the order counters, so sized here rather than in the init list: an
    // out-of-order member init list is a -Wreorder error in this build.
    cut_last_.assign(static_cast<std::size_t>(robot_count), 0);
    retainable_last_.assign(static_cast<std::size_t>(robot_count), 0);
    cut_to_zero_.assign(static_cast<std::size_t>(robot_count), 0);
    starve_origin_.assign(static_cast<std::size_t>(robot_count),
                          static_cast<std::uint8_t>(StarveOrigin::kNoPrefix));
    origin_gen_.assign(static_cast<std::size_t>(robot_count), 0);
    cut_suffix_.assign(static_cast<std::size_t>(robot_count), std::vector<Act>{});
    starve_opportunity_.assign(static_cast<std::size_t>(robot_count),
                               static_cast<std::uint8_t>(StarveOpportunity::kNone));
}

// -----------------------------------------------------------------------------
// generation handoff
// -----------------------------------------------------------------------------
void ExecutionRuntime::publish(std::shared_ptr<const PlanGeneration> generation) {
    mailbox_.publish(std::move(generation));
}

// PLANNER THREAD. The one planner->executor command channel, published whole.
void ExecutionRuntime::publish_command_inputs(
    std::shared_ptr<const CommandInputs> inputs) {
    command_inputs_.publish(std::move(inputs));
}

// MAIN THREAD, ONCE PER TICK, AT THE TOP. Never null (the constructor seeded the slot).
std::shared_ptr<const CommandInputs> ExecutionRuntime::acquire_command_inputs() const {
    return command_inputs_.latest();
}

// MAIN THREAD, at a quiescent commit point. THE MIRROR PUBLISH (see runtime/exec_status.h).
//
// ONE PASS over the residual queues does the work the PLANNER used to do by walking them from
// another thread: counter_in_queue's motion count and every robot's suffix digest come out of the
// same traversal, on the thread that owns the buffers. That is not merely cheaper -- it is the
// entire fix for the use-after-free, because the vectors cannot be reassigned underneath a
// traversal that runs on the only thread that reassigns them.
//
// EVERY FIELD IS SAMPLED AT THIS ONE INSTANT. That is what makes the ledger identities in
// ExecStatus meaningful: `in_queue` is an instantaneous walk and the other five are cumulative
// counters, and the [ATLAS:LEDGER] line asserts an identity ACROSS them. Sampled at six different
// instants of a live tick, that identity can fail -- with a negative residue -- while nothing at
// all was lost, and 25 committed logs did exactly that.
void ExecutionRuntime::publish_exec_status(double fleet_starved_share) {
    auto st = std::make_shared<ExecStatus>();
    st->snapshot_id = ++exec_status_id_;
    st->robot_count = robot_count_;
    st->fleet_starved_share = fleet_starved_share;

    st->published_visits = published_visits_;
    st->rejected_at_adoption = rejected_at_adoption_;
    st->newly_staged = newly_staged_;
    st->completed = completed_;
    st->superseded_unstarted = superseded_unstarted_;

    st->order_truncated = order_truncated_;
    st->order_stops = order_stops_;
    st->order_build_us = order_build_us_;
    st->order_gate_us = order_gate_us_;
    st->cut_oversupply = cut_oversupply_;
    st->cut_contended = cut_contended_;
    st->cut_no_supply = cut_no_supply_;
    st->cut_turning_root = cut_turning_root_;
    st->cut_held_root = cut_held_root_;
    st->cut_unknown = cut_unknown_;
    st->retainable_motions = retainable_motions_;

    st->barrier_stops = barrier_stops_;

    const std::size_t n = static_cast<std::size_t>(robot_count_);
    st->residual_digest.resize(n);
    st->staged_plan_gen.resize(n);
    // The digest is COMPUTED BY robot_residual_digest ITSELF, not re-derived here. Two FNV loops
    // that must agree is a bug with a schedule: the day one of them learns about a new action code
    // and the other does not, the transaction's identity check starts refusing (or, worse,
    // accepting) for a reason nobody can see. There is one definition, and it is the one the
    // adoption path re-verifies against.
    for (std::size_t ri = 0; ri < n; ++ri) {
        st->residual_digest[ri] = robot_residual_digest(static_cast<int>(ri));
        st->staged_plan_gen[ri] = staged_plan_gen_[ri];
    }
    st->in_queue = counter_in_queue();

    exec_status_.publish(std::move(st));
}

// ANY THREAD. Never null (the constructor seeded the slot). The handle keeps the value alive for
// as long as the reader holds it, even while MAIN publishes the next one.
std::shared_ptr<const ExecStatus> ExecutionRuntime::acquire_exec_status() const {
    return exec_status_.latest();
}

AdoptOutcome ExecutionRuntime::adopt_pending(
    const std::vector<RobotState>& states,
    const std::vector<std::vector<Act>>* public_rows) {
    return adopt(mailbox_.latest(), states, public_rows);
}

AdoptOutcome ExecutionRuntime::adopt(std::shared_ptr<const PlanGeneration> generation,
                                     const std::vector<RobotState>& states,
                                     const std::vector<std::vector<Act>>* public_rows) {
    if (!generation) {
        return AdoptOutcome{AdoptStatus::NoPending, last_adopted_gen_id_, 0, 0, 0};
    }
    if (generation->robot_count() != robot_count_ ||
        static_cast<int>(states.size()) != robot_count_) {
        throw std::invalid_argument("ExecutionRuntime::adopt: robot count mismatch");
    }

    const long long id = generation->generation_id();
    const std::vector<Act>& certified = generation->certified_actions();

    // (1) The SAME generation already adopted: a true no-op. Nothing is re-counted
    // (those visits were dispositioned/published when this id was first adopted) and
    // the staged state is untouched.
    if (have_adopted_ && id == last_adopted_gen_id_) {
        return AdoptOutcome{AdoptStatus::AlreadyAdopted, id, 0, 0, 0};
    }

    // The published motion count of the candidate. Every path from here PUBLISHES
    // these visits exactly once (finding 6 independent counter), whether they are
    // accepted, superseded, or rejected -- so published_visits() is derived from the
    // generations offered, not from rejected+newly_staged. For an R4 per-robot
    // generation the OFFERED visits are the fresh multi-action PREFIX motions (what the
    // compose will append or reject), not the one-tick certified head vector.
    int offered_motions = 0;
    if (generation->has_per_robot_continuation()) {
        for (const RobotContinuation& c : generation->continuations()) {
            for (Act a : c.prefix) {
                if (is_motion(a)) ++offered_motions;
            }
        }
    } else {
        for (Act a : certified) {
            if (is_motion(a)) ++offered_motions;
        }
    }
    published_visits_ += offered_motions;

    // (2) A STALE (older) generation: reject WITHOUT touching the staged state.
    if (have_adopted_ && id < last_adopted_gen_id_) {
        rejected_at_adoption_ += offered_motions;
        return AdoptOutcome{AdoptStatus::Stale, id, 0, 0, offered_motions};
    }

    // (3) A DIGEST mismatch: the stored fingerprint disagrees with the actions, or
    // (finding 4) the claimed PUBLIC-PLAN digest disagrees with the Plan rows. When
    // the caller supplies the rows it ACTUALLY received from the framework
    // (production: the bridge's process_new_plan Plan& argument), the claim is
    // verified against those OBSERVED rows -- the external identity binding
    // generation to Plan; a swapped/tampered Plan rejects here. A caller with no
    // observed rows (unit seams) gets the self-consistency check against the rows
    // this generation itself would publish. Reject WITHOUT touching the staged
    // state (a forged/corrupt handoff).
    const bool public_claim_ok =
        !generation->has_public_plan_claim() ||
        (public_rows != nullptr
             ? generation->public_plan_digest() ==
                   plan_public_digest(id, *public_rows)
             : generation->public_plan_digest() ==
                   plan_public_digest(id, public_rows_of(certified)));
    if (plan_digest(id, certified) != generation->digest() || !public_claim_ok) {
        rejected_at_adoption_ += offered_motions;
        return AdoptOutcome{AdoptStatus::DigestMismatch, id, 0, 0, offered_motions};
    }

    // (4a) R4 PER-ROBOT TRANSACTIONAL COMPOSE (recovery §4.7, §7-R4). Each robot carries
    // the residual the planner assumed for IT plus a fresh multi-action prefix. Compose
    // robot-by-robot -- the per-robot refinement of R3's single global digest, which let
    // ANY one robot that advanced invalidate the WHOLE generation. A robot whose LIVE
    // residual is a FRONT-SUFFIX of its assumed residual (it stayed put OR drained
    // leading fronts as expected) gets its prefix APPENDED behind the whole live residual
    // (the committed front, if any, at old[0] is therefore preserved -- never trimmed). A
    // robot whose residual DIVERGED (not a front-suffix) is left UNCHANGED and its prefix
    // rejected -- for THAT robot ONLY; one robot advancing never rejects the others. Every
    // offered prefix motion is dispositioned exactly once (appended => newly_staged, else
    // rejected), so published() == rejected + newly_staged closes as before. Nothing is
    // ever trimmed here, so superseded is 0 on this path.
    if (generation->has_per_robot_continuation()) {
        const std::vector<RobotContinuation>& conts = generation->continuations();
        int staged_delta = 0;
        int rejected_delta = 0;
        std::vector<StagedQueue> next(static_cast<std::size_t>(robot_count_));
        // P10c (finding 3): WHOSE fresh prefix actually got staged. A robot rejected by
        // the stall latch or by a residual divergence stages NOTHING -- so its schedule
        // must claim NOTHING in the order either, or it would STOP other robots on behalf
        // of motions that will never run. The order was being handed every schedule
        // regardless of whether it was adopted.
        std::vector<char> accepted(static_cast<std::size_t>(robot_count_), 1);
        for (int r = 0; r < robot_count_; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            const RobotContinuation& c = conts[ri];
            int prefix_motions = 0;
            for (Act a : c.prefix) {
                if (is_motion(a)) ++prefix_motions;
            }
            // STALL-RELEASE latch (finding 1): a robot released THIS sync cycle must
            // write back an EMPTY queue -- the framework validator only accepts a
            // prefix of (old ++ new), so dropping old AND staging fresh in the same
            // cycle is illegal. Reject this robot's fresh prefix for ONE cycle; the
            // next cycle plans it from physical state onto the now-empty old.
            if (release_latch_[ri] != 0) {
                next[ri] = residual_[ri];  // empty after the release
                rejected_delta += prefix_motions;
                release_latch_[ri] = 0;
                accepted[ri] = 0;
                continue;
            }
            const std::vector<Act> live = motions_of(residual_[ri]);
            if (!is_front_suffix(live, c.assumed_residual)) {
                // Diverged: reject this robot's fresh prefix, leave its queue UNCHANGED.
                next[ri] = residual_[ri];
                rejected_delta += prefix_motions;
                accepted[ri] = 0;
                continue;
            }
            // Compose: append the fresh motion prefix behind the whole live residual.
            std::vector<StagedEntry> built = residual_[ri].entries();
            for (Act a : c.prefix) {
                if (is_motion(a)) {
                    built.push_back(StagedEntry::motion(a));
                    ++staged_delta;
                }
            }
            next[ri] = StagedQueue(std::move(built));
        }
        // P9: the ORDER cuts what it will not permit BEFORE anything is staged. A cut
        // motion is therefore REJECTED, not superseded: superseded means "appended, then
        // trimmed before it started", and these were never appended at all. Booking them
        // as superseded would break staged_closes (newly_staged == completed +
        // superseded + in_queue), because nothing ever entered a queue to be trimmed.
        // Rejected is exactly the right word: published by the planner, refused here.
        std::fill(cut_to_zero_.begin(), cut_to_zero_.end(), 0);
        const int cut = apply_order(states, next, &conts, accepted,
                                    generation->predicted_states());
        residual_ = std::move(next);
        // The generation id must be current BEFORE the origins are stamped: stamp_origin records
        // WHICH generation a cause belongs to, and starve_origin() refuses to report a cause
        // stamped against any other one. Stamping first meant every cause was stamped against the
        // PREVIOUS generation and every read came back UNKNOWN -- the guard catching its author.
        have_adopted_ = true;
        last_adopted_gen_id_ = id;
        classify_empty_queues(accepted);
        newly_staged_ += staged_delta - cut;
        rejected_at_adoption_ += rejected_delta + cut;
        return AdoptOutcome{AdoptStatus::Accepted, id, staged_delta - cut, 0,
                            rejected_delta + cut};
    }

    // (4) R3 TRANSACTIONAL COMPOSE/REJECT (recovery 4.2/7-R3). When the generation
    // claims source identity, the fresh actions are a CONTINUATION planned from the
    // predicted post-residual state, so the intended queue is old-residual ++ fresh.
    if (generation->has_source_identity()) {
        const std::uint64_t current = residual_digest(residual_);
        if (current != generation->source_residual_digest()) {
            // Identity FAILS: the residual is not what the planner assumed, so the
            // fresh continuation cannot be trusted. Reject the WHOLE generation with
            // the queue UNCHANGED -- a true transaction, no partial stage.
            rejected_at_adoption_ += offered_motions;
            return AdoptOutcome{AdoptStatus::ResidualMismatch, id, 0, 0,
                                offered_motions};
        }
        // Identity HOLDS: stage old ++ fresh as ONE transaction. Every fresh motion
        // is APPENDED behind the whole old residual (the committed front, at old[0],
        // is therefore never trimmed). newly_staged counts every appended visit.
        int staged_delta = 0;
        std::vector<StagedQueue> next(static_cast<std::size_t>(robot_count_));
        for (int r = 0; r < robot_count_; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            std::vector<StagedEntry> built;
            const std::vector<StagedEntry>& old_entries = residual_[ri].entries();
            built.reserve(old_entries.size() + 1);
            for (const StagedEntry& e : old_entries) built.push_back(e);
            const Act act = certified[ri];
            if (is_motion(act)) {
                built.push_back(StagedEntry::motion(act));
                ++staged_delta;
            }
            next[ri] = StagedQueue(std::move(built));
        }
        residual_ = std::move(next);
        newly_staged_ += staged_delta;
        have_adopted_ = true;
        last_adopted_gen_id_ = id;
        return AdoptOutcome{AdoptStatus::Accepted, id, staged_delta, 0, 0};
    }

    // (5) SENTINEL (no source-identity claim): the safe extend/trim behaviour.
    // Reconcile each robot's residual against its committed state and the
    // generation's spatial action. This runtime is the single writer; the new
    // residual is built into a fresh vector and swapped in (never mutated in place).
    // Every OFFERED motion is dispositioned as either newly_staged (appended) or
    // rejected (not appended: an inconsistent commit, a divergent unstarted front, a
    // trimmed committed suffix, or a re-offer of an already-staged action) so the
    // conservation invariant published() == rejected + newly_staged holds exactly.
    int staged_delta = 0;
    int superseded_delta = 0;
    int rejected_delta = 0;
    std::vector<StagedQueue> next(static_cast<std::size_t>(robot_count_));

    for (int r = 0; r < robot_count_; ++r) {
        const std::size_t ri = static_cast<std::size_t>(r);
        const StagedQueue& old = residual_[ri];
        const RobotState& s = states[ri];
        const Act act = certified[ri];

        // The retained committed prefix: ONLY a started action is protected. A
        // committed robot whose queue front matches its current_action keeps that
        // one front; a boundary robot has no protected prefix.
        std::vector<Act> retained;
        bool inconsistent_commit = false;
        if (s.is_committed()) {
            if (!old.empty() && old.front().is_motion() &&
                old.front().action() == s.current_action()) {
                retained.push_back(s.current_action());
            } else {
                inconsistent_commit = true;
            }
        }

        bool act_staged = false;  // was THIS generation's offered act appended?

        if (inconsistent_commit) {
            // A committed robot with no matching staged front is an inconsistency we
            // must not reconcile: keep the residual UNCHANGED (a valid prefix of
            // itself) and reject the generation's motion for this robot. The executor
            // will STOP it on the front-mismatch rule -- a safe stall, never a wrong
            // spatial action. We never trim a STARTED action.
            next[ri] = old;
        } else {
            // The fresh generation is authoritative for the NOT-YET-STARTED portion.
            // Target spatial sequence T = retained ++ [act if motion].
            std::vector<Act> target = retained;
            if (is_motion(act)) target.push_back(act);

            const std::vector<Act> old_m = motions_of(old);

            // Is old_m a prefix of T? Then EXTEND: keep all of old and append T's
            // tail. The protected validate_staged_actions_prefix accepts a prefix of
            // old ++ new_plan, and appending to the end of old is exactly that.
            bool old_is_prefix = old_m.size() <= target.size();
            if (old_is_prefix) {
                for (std::size_t i = 0; i < old_m.size(); ++i) {
                    if (old_m[i] != target[i]) {
                        old_is_prefix = false;
                        break;
                    }
                }
            }

            std::vector<StagedEntry> built;
            if (old_is_prefix) {
                built.reserve(old.entries().size() +
                              (target.size() - old_m.size()));
                for (const StagedEntry& e : old.entries()) built.push_back(e);
                for (std::size_t i = old_m.size(); i < target.size(); ++i) {
                    built.push_back(StagedEntry::motion(target[i]));
                    ++staged_delta;
                }
                // The offered act is target's last motion; it was appended iff the
                // old residual did not already cover the full target. If old_m ==
                // target (the offered act is already staged), it is a re-offer, so it
                // was NOT newly staged and is counted as rejected below.
                if (is_motion(act) && old_m.size() < target.size()) act_staged = true;
                next[ri] = StagedQueue(std::move(built));
            } else if (retained.empty()) {
                // FINDING 3: the front is UNSTARTED (the robot is at an action
                // boundary, not committed) and the fresh target diverges from it.
                // Without a source-identity claim we take the safe path: PRESERVE the
                // whole unstarted residual (recovery §4.5 Tier 0). It stays a valid
                // protected prefix, and once the robot executes and drains it the
                // next generation is adopted cleanly. The fresh motion is rejected.
                // (The R3 identity path above APPENDS the fresh suffix instead of
                // rejecting it, which is the depth-cap fix; this branch is only the
                // fallback for a generation that makes no identity claim.)
                built.reserve(old.entries().size());
                for (const StagedEntry& e : old.entries()) built.push_back(e);
                next[ri] = StagedQueue(std::move(built));
            } else {
                // The front is COMMITTED (executing): its predicted completion IS
                // authoritative, so a divergent UNSTARTED suffix is a legitimate
                // replan. Trim to the common prefix -- which always includes the
                // committed front (old_m[0] == target[0] == the retained action), so
                // a started action is never trimmed -- and re-stage the fresh tail
                // next cycle. The offered act is not appended, so it is rejected.
                std::size_t common = 0;
                while (common < old_m.size() && common < target.size() &&
                       old_m[common] == target[common]) {
                    ++common;
                }
                built.reserve(common);
                for (std::size_t i = 0; i < common; ++i) {
                    built.push_back(StagedEntry::motion(old_m[i]));
                }
                superseded_delta += static_cast<int>(old_m.size() - common);
                next[ri] = StagedQueue(std::move(built));
            }
        }

        // Every offered motion that was NOT newly staged is a rejected published
        // visit, so published() == rejected + newly_staged holds exactly.
        if (is_motion(act) && !act_staged) ++rejected_delta;
    }

    // Single-writer commit of the residual and the cumulative counters.
    residual_ = std::move(next);
    newly_staged_ += staged_delta;
    superseded_unstarted_ += superseded_delta;
    rejected_at_adoption_ += rejected_delta;
    have_adopted_ = true;
    last_adopted_gen_id_ = id;

    return AdoptOutcome{AdoptStatus::Accepted, id, staged_delta, superseded_delta,
                        rejected_delta};
}

// -----------------------------------------------------------------------------
// execution tick
// -----------------------------------------------------------------------------
// THE ONE ACQUIRE, for callers with no other use for the snapshot. The handle is held for the
// whole delegated call, so the buffer cannot be freed under the fleet loop even if the planner
// republishes during it.
void ExecutionRuntime::next_command(const std::vector<RobotState>& states,
                                    std::vector<TickCommand>& out) {
    const std::shared_ptr<const CommandInputs> inputs = acquire_command_inputs();
    next_command(states, out, *inputs);
}

void ExecutionRuntime::next_command(const std::vector<RobotState>& states,
                                    std::vector<TickCommand>& out,
                                    const CommandInputs& inputs) {
    // ExecutorCore owns the exact certificate; the runtime does not re-implement it.
    executor_.next_command(states, residual_, out);

    // CAPTURE THE DECISIONS BEFORE THE COUNTERFACTUAL CLOBBERS THEM. probe_starve_opportunity
    // re-enters executor_.next_command on a SHADOW fleet a few lines after this returns, and it
    // overwrites the executor's scratch. A shadow cross-tab reading the scratch afterwards would
    // be recording the decisions of a fleet that never existed. Copy into runtime-owned storage,
    // once per tick, into a vector sized at construction (no allocation on the hot path).
    {
        const std::vector<std::uint8_t>& shapes = executor_.decision_shapes();
        const std::size_t n = std::min(shapes.size(), decision_shapes_.size());
        std::copy(shapes.begin(), shapes.begin() + static_cast<std::ptrdiff_t>(n),
                  decision_shapes_.begin());
    }

    // S0e: THE REASSIGNMENT INGRESS BARRIER. A robot whose ACCEPTED ASSIGNMENT is newer than the
    // PLAN it is holding is holding work for a task it no longer has -- the framework applies the
    // schedule and THEN attempts ingress, and between those two adjacent boundaries the queue is
    // stale in a way no certificate can see. It STOPs at the first UNSTARTED boundary; a committed
    // action completes, because the tube model carries it and aborting it would be unsafe.
    //
    // THE WHOLE FLEET IS JUDGED AGAINST ONE GENERATION: `inputs`, acquired once by the caller at
    // the top of this tick and immutable for its whole duration. There is deliberately NO path
    // from inside this loop back to the mailbox. The accepted generation used to be a member
    // vector the PLANNER wrote live, so a publish landing between two iterations barriered the
    // robots behind it and released the robots ahead of it -- one command vector drawn from two
    // generations, decided by a data race. A per-robot atomic would NOT have fixed that: the
    // defect is a torn SET, not a torn integer.
    std::fill(barrier_held_.begin(), barrier_held_.end(), 0);
    for (int r = 0; r < robot_count_; ++r) {
#ifdef ATLAS_COMMAND_SEAM
        // TEST-ONLY (see execution_runtime.h). Absent from every production build: the macro is
        // defined on exactly one compile line in the tree. This is where the B3 fixture lands a
        // planner publish BETWEEN two robots of one tick, to ask whether the fleet reads one
        // generation or two. It stays here, firing at the top of every iteration, precisely so
        // the fixture keeps ENTERING the interleaving after the fix: the oracle must go green
        // because the publish is not observable mid-tick, never because it stopped happening.
        testing::run_command_fleet_seam(*this, r);
#endif
        const std::size_t ri = static_cast<std::size_t>(r);
        if (inputs.accepted_generation(r) <= staged_plan_gen_[ri]) continue;  // its plan is current
        if (ri < states.size() && states[ri].is_committed()) continue; // mid-action: it completes
        barrier_held_[ri] = 1;
        if (out[ri] == TickCommand::GO) {
            out[ri] = TickCommand::STOP;   // the barrier only ever ADDS a stop
            ++barrier_stops_;
        }
    }
    // P9: THE ORDER GATE. The certificate answers "is this legal RIGHT NOW"; it has no
    // memory of the sentence the joint plan wrote ("A crosses this cell, THEN B"). So
    // when a delay reorders the fleet, B finds A's cell empty -- perfectly safe, and
    // exactly the move that kills the plan. The order remembers, and it only ever ADDS
    // a STOP, so it can never make an unsafe action safe.
    std::fill(order_stopped_.begin(), order_stopped_.end(), 0);
    if (order_enabled_) {
        const auto t0 = std::chrono::steady_clock::now();
        order_.observe(states);
        for (int r = 0; r < robot_count_; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            if (out[ri] != TickCommand::GO) continue;
            if (ri >= states.size() || states[ri].is_committed()) continue;  // started: runs
            if (residual_[ri].empty()) continue;
            // The FRONT is all the gate needs. Copying the robot's whole motion queue
            // here (motions_of) was an allocation per GO candidate per TICK -- on orz it
            // took the executor's worst tick from 3.77 ms to 5.20 ms, and it bought
            // nothing: only the next action can enter a cell.
            const StagedEntry& head = residual_[ri].front();
            if (!head.is_motion() || head.action() != Act::FW) continue;  // rotation: keeps the cell
            const int cell = states[ri].cell();
            const int ori = states[ri].orientation();
            if (!forward_legal(cell, ori, grid_.rows, grid_.cols)) continue;
            const int next_cell = cell + forward_delta(ori, grid_.cols);
            if (!order_.may_enter(r, next_cell)) {
                out[ri] = TickCommand::STOP;   // not your turn
                order_stopped_[ri] = 1;
                ++order_stops_;
            }
        }
        order_gate_us_ += std::chrono::duration_cast<std::chrono::microseconds>(
                              std::chrono::steady_clock::now() - t0).count();
    }
    // FAIL CLOSED (finding 5): a robot degraded by a reconcile anomaly is STOPped
    // regardless of what the certificate would allow -- a safe stall, never a wrong
    // spatial action drawn from a divergent protected queue.
    for (int r = 0; r < robot_count_; ++r) {
        const std::size_t ri = static_cast<std::size_t>(r);
        if (degraded_[ri] != 0) {
            out[ri] = TickCommand::STOP;
        }
        // Stall tracking (finding 1): a robot at an action BOUNDARY (uncommitted,
        // so its whole residual is unstarted) that holds staged work yet is
        // STOPped again accrues a stall tick; anything else resets the count.
        if (r < static_cast<int>(states.size()) && !states[ri].is_committed() &&
            !residual_[ri].empty() && out[ri] == TickCommand::STOP) {
            ++stall_ticks_[ri];
        } else {
            stall_ticks_[ri] = 0;
        }
    }
}

// P9: THE ORDER. Rebuild the window's cell-visiting order from the physical truth and
// the queues we are about to stage, and CUT each queue to what that order will actually
// let the robot run. A staged action the order will never permit is not supply -- it is
// work that will sit in the queue, stall the robot for 24 ticks, and then be destroyed.
// At depth 4 that destruction exceeded execution (277,578 superseded against 134,509
// completed). Cutting it here is the same information, taken 24 ticks earlier and for
// free. Returns the number of motions cut.
int ExecutionRuntime::apply_order(const std::vector<RobotState>& states,
                                  std::vector<StagedQueue>& queues,
                                  const std::vector<RobotContinuation>* conts,
                                  const std::vector<char>& accepted,
                                  const std::vector<RobotState>& predicted) {
    if (!order_enabled_) return 0;
    const auto t0 = std::chrono::steady_clock::now();

    // The order must already know where everyone is standing (its invariant: the robot in
    // a cell is the head of that cell's order).
    order_.ensure_seeded(states);

    std::vector<std::vector<Act>> motions(static_cast<std::size_t>(robot_count_));
    for (int r = 0; r < robot_count_; ++r) {
        motions[static_cast<std::size_t>(r)] =
            motions_of(queues[static_cast<std::size_t>(r)]);
    }

    // (1) DECLARE the fresh plan's claims, at their TRUE temporal slots, on top of the
    // order already in flight. The SCHEDULE carries the planner's waits; the staged queue
    // cannot (the framework normalises W away), and an order derived from the motion queue
    // puts a robot that planned to YIELD first ahead of the robot it was yielding to.
    //
    // THE ANCHOR IS WHERE THE PLANNER PLANNED FROM: the state the robot reaches once its
    // RESIDUAL queue has drained. NOT the generation's predicted_states -- those are the
    // states AFTER the whole rollout has run, so rolling the plan from them declares every
    // claim from a position the robot only reaches at the END of the window. Doing that
    // cut 63% of everything published (28,309 of 44,604 on random) and took the fleet from
    // 444 tasks to 75. The executor owns the residual, so it can and must derive the
    // anchor itself.
    if (conts != nullptr) {
        std::vector<RobotState> anchor = states;
        std::vector<std::vector<Act>> schedules(static_cast<std::size_t>(robot_count_));
        for (int r = 0; r < robot_count_; ++r) {
            const std::size_t ri = static_cast<std::size_t>(r);
            if (ri >= conts->size()) continue;
            schedules[ri] = (*conts)[ri].schedule;
            // Roll this robot through its RESIDUAL -- everything staged ahead of the
            // fresh prefix -- to reach the planner's own starting point.
            const std::size_t fresh = (*conts)[ri].prefix.size();
            const std::size_t total = motions[ri].size();
            const std::size_t resid = total >= fresh ? total - fresh : 0;
            int cell = states[ri].cell();
            int ori = states[ri].orientation();
            for (std::size_t k = 0; k < resid; ++k) {
                const Act a = motions[ri][k];
                if (a == Act::CR) {
                    ori = (ori + 1) % 4;
                } else if (a == Act::CCR) {
                    ori = (ori + 3) % 4;
                } else if (a == Act::FW) {
                    if (!forward_legal(cell, ori, grid_.rows, grid_.cols)) break;
                    cell += forward_delta(ori, grid_.cols);
                }
            }
            anchor[ri] = RobotState(r, cell, ori, Act::NA, 0, states[ri].counter_max(),
                                    0, 0, false, 0);
        }
        order_.append_plan(anchor, schedules, accepted, window_size_, grid_);
    }
    (void)predicted;

    // (2) RUN the window against it, from the PHYSICAL state, over the MOTION-ONLY queues,
    // and cut each queue to what the order will actually permit.
    //
    // M0-cut v2: the ledger is produced BY the simulation, in MOTIONS, with the committed floor
    // INSIDE it. v1 applied the floor here, AFTER the classification, so motions the floor RETAINS
    // were booked as lost -- and it counted cut ROBOT-WINDOWS against an `order_cut` denominated in
    // MOTIONS, which is why it closed to only 52-74% and could not honestly refuse a node.
    const OrderSimulation sim = order_.simulate_window(states, motions, window_size_, grid_);

    int cut = 0;
    for (int r = 0; r < robot_count_; ++r) {
        const std::size_t ri = static_cast<std::size_t>(r);
        const int k = sim.executable[ri];   // the floor is already in here. Do not re-apply it.
        const int have = static_cast<int>(motions[ri].size());
        cut_last_[ri] = 0;
        retainable_last_[ri] = 0;
        cut_suffix_[ri].clear();
        if (k >= have) continue;
        // THE RETAINED FRONT. What a persistent plan store would have kept -- and what the
        // counterfactual probe puts back to ask whether it would have MOVED. Keeping the cause
        // without keeping this is how a bucket's size gets quoted as an opportunity.
        for (int i = k; i < have; ++i) {
            cut_suffix_[ri].push_back(motions[ri][static_cast<std::size_t>(i)]);
        }
        std::vector<StagedEntry> built;
        built.reserve(static_cast<std::size_t>(k));
        for (int i = 0; i < k; ++i) {
            built.push_back(StagedEntry::motion(motions[ri][static_cast<std::size_t>(i)]));
        }
        cut += have - k;
        cut_last_[ri] = 1;
        // THE CUT EMPTIED IT. This robot is not "held by the order" -- the executor will never
        // STOP it, because it has nothing to stop. M0 will book it STARVED and hand the bill to
        // PUBLICATION. Name the cut here, or the order's own damage lands in another owner's
        // column.
        if (k == 0 && have > 0) cut_to_zero_[ri] = 1;
        queues[ri] = StagedQueue(std::move(built));
    }
    order_truncated_ += cut;

    // AXIS 1: every cut motion, attributed to the ROOT of its block chain. The buckets sum to
    // `cut` EXACTLY -- eq3 on the telemetry line asserts it, and a residue voids the decomposition.
    cut_oversupply_ += sim.cut_oversupply;
    cut_contended_ += sim.cut_contended;
    cut_no_supply_ += sim.cut_no_supply;
    cut_turning_root_ += sim.cut_turning_root;
    cut_held_root_ += sim.cut_held_root;
    cut_unknown_ += sim.cut_unknown;
    // AXIS 2: of those motions, how many are still a legal walk from where the robot ends the
    // window -- what a persistent route store would carry forward instead of re-searching.
    retainable_motions_ += sim.retainable_motions;
    order_build_us_ += std::chrono::duration_cast<std::chrono::microseconds>(
                           std::chrono::steady_clock::now() - t0).count();
    return cut;
}

// Every robot with an empty queue names the thing that emptied it. Called once per adopt, AFTER
// the order has cut and the queues are installed -- so `cut_to_zero_` is fresh for this cycle.
void ExecutionRuntime::classify_empty_queues(const std::vector<char>& accepted) {
    for (int r = 0; r < robot_count_; ++r) {
        const std::size_t ri = static_cast<std::size_t>(r);
        if (!residual_[ri].empty()) {
            stamp_origin(ri, StarveOrigin::kNone);
        } else if (cut_to_zero_[ri] != 0) {
            stamp_origin(ri, StarveOrigin::kCutToZero);
        } else if (ri < accepted.size() && accepted[ri] == 0) {
            stamp_origin(ri, StarveOrigin::kNotAdoptedDiverged);
        } else {
            // The planner produced nothing for it. That is NOT starvation -- and whether it is
            // AT ITS ERRAND, has no errand, or has no route is the PLANNER's disposition to say,
            // not this runtime's. It says kNoPrefix and the bridge reconciles it against the
            // disposition, so that a robot standing on its errand never enters the starved column.
            stamp_origin(ri, StarveOrigin::kNoPrefix);
        }
    }
}

// THE COUNTERFACTUAL. Put the retained front back and run it through the two authorities the real
// tick uses -- the EXACT certificate and the ORDER gate -- then throw the answer away. Nothing
// here changes a decision; it only prices the retention.
//
// HONEST LIMIT, stated where it lives: the shadow fleet is the real fleet with the starved robots'
// fronts restored, so the certificate's fixed point may resolve differently for OTHER robots than
// it did in reality. Only this robot's own admissibility is read. That is the right question --
// "in a world where it kept its front, would the certificate have let it go?" -- but it is not a
// claim that the whole fleet would have behaved identically.
void ExecutionRuntime::probe_starve_opportunity(const std::vector<RobotState>& states) {
    std::fill(starve_opportunity_.begin(), starve_opportunity_.end(),
              static_cast<std::uint8_t>(StarveOpportunity::kNone));
    if (!starve_probe_) return;

    std::vector<StagedQueue> shadow = residual_;
    std::vector<char> probed(static_cast<std::size_t>(robot_count_), 0);
    std::vector<int> target(static_cast<std::size_t>(robot_count_), -1);
    bool any = false;

    for (int r = 0; r < robot_count_; ++r) {
        const std::size_t ri = static_cast<std::size_t>(r);
        if (!residual_[ri].empty()) continue;                       // it has work: not starved
        if (ri >= states.size() || states[ri].is_committed()) continue;  // mid-action: it runs
        if (cut_suffix_[ri].empty()) {
            // NOTHING WAS RETAINED. A queue that simply drained has no front to keep, and no
            // order mechanism can give it one -- that is the horizon's problem, and this is
            // exactly the distinction the ledger exists to make.
            starve_opportunity_[ri] =
                static_cast<std::uint8_t>(StarveOpportunity::kNoLegalRetainedFront);
            continue;
        }
        const Act a = cut_suffix_[ri].front();
        int nc = -1;
        if (a == Act::FW) {
            const int cell = states[ri].cell();
            const int ori = states[ri].orientation();
            if (!forward_legal(cell, ori, grid_.rows, grid_.cols)) {
                starve_opportunity_[ri] =
                    static_cast<std::uint8_t>(StarveOpportunity::kNoLegalRetainedFront);
                continue;
            }
            nc = cell + forward_delta(ori, grid_.cols);
            const int cells = grid_.rows * grid_.cols;
            if (nc < 0 || nc >= cells ||
                (*grid_.map)[static_cast<std::size_t>(nc)] == 1) {
                starve_opportunity_[ri] =
                    static_cast<std::uint8_t>(StarveOpportunity::kNoLegalRetainedFront);
                continue;
            }
        }
        shadow[ri] = StagedQueue(std::vector<StagedEntry>{StagedEntry::motion(a)});
        target[ri] = nc;
        probed[ri] = 1;
        any = true;
    }
    if (!any) return;

    // THE EXACT CERTIFICATE, unchanged, on the shadow fleet.
    std::vector<TickCommand> out;
    executor_.next_command(states, shadow, out);

    for (int r = 0; r < robot_count_; ++r) {
        const std::size_t ri = static_cast<std::size_t>(r);
        if (probed[ri] == 0) continue;
        if (ri >= out.size() || out[ri] != TickCommand::GO) {
            starve_opportunity_[ri] =
                static_cast<std::uint8_t>(StarveOpportunity::kBlockedByCertificate);
            continue;
        }
        // THE ORDER GATE, exactly as the real tick applies it: only a FORWARD enters a cell.
        if (target[ri] >= 0 && order_enabled_ && !order_.may_enter(r, target[ri])) {
            starve_opportunity_[ri] =
                static_cast<std::uint8_t>(StarveOpportunity::kBlockedByOrder);
            continue;
        }
        // ** RECOVERABLE. ** The certificate would have allowed it and its turn HAD come. This
        // motion existed, the planner produced it, and the only reason it did not run is that
        // nothing was left in the queue to run.
        starve_opportunity_[ri] =
            static_cast<std::uint8_t>(StarveOpportunity::kRetainedFrontWouldGo);
    }
}

int ExecutionRuntime::release_stalled(const std::vector<RobotState>& states) {
    if (stall_release_ticks_ <= 0) return 0;
    // Leftover latches from a cycle whose adopt never ran (NoPending/Stale) expire
    // here: the framework has already seen the empty queue, so the NEXT staging is
    // legal again.
    std::fill(release_latch_.begin(), release_latch_.end(), 0);
    int released = 0;
    for (int r = 0; r < robot_count_; ++r) {
        const std::size_t ri = static_cast<std::size_t>(r);
        if (stall_ticks_[ri] < stall_release_ticks_) continue;
        if (r < static_cast<int>(states.size()) &&
            states[ri].is_committed()) {
            continue;  // a started front must finish; never touched
        }
        if (residual_[ri].empty()) {
            stall_ticks_[ri] = 0;
            continue;
        }
        // Drop the whole UNSTARTED queue: every dropped motion is SUPERSEDED, so
        // conservation eq1 (published = rejected + staged + superseded) closes
        // unchanged; the next writeback shrinks the framework-visible staged
        // queue to a valid prefix, and the planner replans from PHYSICAL state.
        int motions = 0;
        for (const StagedEntry& e : residual_[ri].entries()) {
            if (e.is_motion()) ++motions;
        }
        superseded_unstarted_ += motions;
        residual_[ri] = StagedQueue{};
        stamp_origin(ri, StarveOrigin::kStallReleased);
        stall_ticks_[ri] = 0;
        release_latch_[ri] = 1;  // suppress fresh staging for THIS sync cycle
        ++stall_releases_;
        ++released;
    }
    return released;
}

std::vector<TickCommand> ExecutionRuntime::next_command(
    const std::vector<RobotState>& states) {
    std::vector<TickCommand> out;
    next_command(states, out);
    return out;
}

void ExecutionRuntime::observe_transition(
    const std::vector<RobotState>& before, const std::vector<RobotState>& after,
    const std::vector<Act>& executed_actions) {
    if (static_cast<int>(before.size()) != robot_count_ ||
        static_cast<int>(after.size()) != robot_count_ ||
        static_cast<int>(executed_actions.size()) != robot_count_) {
        throw std::invalid_argument(
            "ExecutionRuntime::observe_transition: robot count mismatch");
    }
    for (int r = 0; r < robot_count_; ++r) {
        const std::size_t ri = static_cast<std::size_t>(r);
        const StagedQueue& q = residual_[ri];
        const StagedQueue advanced = q.advance_on_completion(
            before[ri].cell(), before[ri].orientation(), after[ri].cell(),
            after[ri].orientation(), executed_actions[ri]);
        // A front was consumed IFF the queue got shorter. Count a completed spatial
        // VISIT only for a motion front (a staged wait is not a spatial visit).
        // advance_on_completion consumes at most one front, so a completion is
        // reconciled exactly once and a drained queue never re-counts.
        if (advanced.size() < q.size() && q.front().is_motion()) {
            ++completed_;
        }
        if (!q.empty() && advanced.empty()) {
            // IT RAN OUT. Whether that is the ORDER's fault or the HORIZON's turns entirely on
            // whether the order shortened the queue it was running down -- and merging the two is
            // how a depth problem gets an order mechanism sent after it.
            stamp_origin(ri, cut_last_[ri] != 0 ? StarveOrigin::kCutThenDrained
                                                : StarveOrigin::kStagedThenDrained);
        }
        residual_[ri] = advanced;
    }
}

void ExecutionRuntime::reconcile_executed(
    const std::vector<StagedQueue>& protected_staged) {
    if (static_cast<int>(protected_staged.size()) != robot_count_) {
        throw std::invalid_argument(
            "ExecutionRuntime::reconcile_executed: robot count mismatch");
    }
    // FINDING 4: the protected truth must be a FRONT-SUFFIX of what this runtime last
    // staged -- the simulator only consumes completed front actions, so the remaining
    // protected motions must equal the residual's tail. Verify the ACTION SEQUENCE,
    // not just the count: [FW] -> [CR] has the same length but is a DIVERGENCE, not a
    // completion, and a count-only check would silently accept it. A clean
    // front-suffix counts exactly the consumed front motions as completed; a
    // non-suffix is a real reconciliation anomaly (the residual and the protected
    // staged diverged -- a bug, since the bridge only ever writes residual->protected)
    // and (FINDING 5) additionally marks the robot DEGRADED so next_command STOPs it,
    // instead of silently trusting the divergent protected queue.
    for (int r = 0; r < robot_count_; ++r) {
        const std::size_t ri = static_cast<std::size_t>(r);
        const std::vector<Act> old_m = motions_of(residual_[ri]);
        const std::vector<Act> new_m = motions_of(protected_staged[ri]);
        if (new_m.size() <= old_m.size()) {
            const std::size_t consumed = old_m.size() - new_m.size();
            bool front_suffix = true;
            for (std::size_t j = 0; j < new_m.size(); ++j) {
                if (old_m[consumed + j] != new_m[j]) {
                    front_suffix = false;
                    break;
                }
            }
            if (front_suffix) {
                completed_ += static_cast<long long>(consumed);
            } else {
                ++reconcile_mismatch_;      // tail diverged: not a clean consumption
                degraded_[ri] = 1;          // fail closed: STOP this robot henceforth
            }
        } else {
            // Protected LONGER than the residual: impossible if the bridge writes
            // residual->protected. A genuine anomaly, never silently absorbed.
            ++reconcile_mismatch_;
            degraded_[ri] = 1;              // fail closed: STOP this robot henceforth
        }
        // THE DRAIN, AND IT HAPPENS HERE. Production reconciles against the PROTECTED staged queue
        // every tick; it never calls observe_transition, which is where the drain stamp first went
        // -- so `cut_then_drained` and `staged_then_drained` were ZERO on all six maps while 35-68%
        // of starved ticks reported origin=NONE, a bucket whose definition is "the queue is NOT
        // empty". The ledger closed arithmetically on a bucket that contradicted itself: `unknown`
        // wearing another name.
        if (!residual_[ri].empty() && protected_staged[ri].empty() && degraded_[ri] == 0) {
            stamp_origin(ri, cut_last_[ri] != 0 ? StarveOrigin::kCutThenDrained
                                                : StarveOrigin::kStagedThenDrained);
        } else if (degraded_[ri] != 0 && protected_staged[ri].empty()) {
            stamp_origin(ri, StarveOrigin::kReconcileDivergence);
        }
        residual_[ri] = protected_staged[ri];  // single-writer reset to the truth
    }
}

std::vector<TickCommand> ExecutionRuntime::emergency_all_stop() {
    std::vector<TickCommand> out;
    executor_.emergency_all_stop(out);
    return out;
}

// -----------------------------------------------------------------------------
// conservation ledger (recovery 6.4)
// -----------------------------------------------------------------------------
ExecutionLedger ExecutionRuntime::conservation_ledger(
    const std::vector<RobotState>& states) const {
    if (static_cast<int>(states.size()) != robot_count_) {
        throw std::invalid_argument(
            "ExecutionRuntime::conservation_ledger: robot count mismatch");
    }
    ExecutionLedger led;
    led.newly_staged = newly_staged_;
    led.superseded_unstarted = superseded_unstarted_;
    led.completed = completed_;
    led.rejected_at_adoption = rejected_at_adoption_;

    long long in_queue = 0;
    long long committed_front = 0;
    for (int r = 0; r < robot_count_; ++r) {
        const std::size_t ri = static_cast<std::size_t>(r);
        const int m = motion_count(residual_[ri]);
        in_queue += m;
        // The resident front is a STARTED action when the robot is committed and its
        // queue front matches the committed action; everything else resident is an
        // unstarted retained-suffix motion.
        if (m > 0 && states[ri].is_committed() && residual_[ri].front().is_motion() &&
            residual_[ri].front().action() == states[ri].current_action()) {
            committed_front += 1;
        }
    }
    led.in_queue = in_queue;
    led.committed_front = committed_front;
    led.retained_suffix = in_queue - committed_front;
    return led;
}

}  // namespace atlas

#pragma once
// C2 telemetry core -- the two conservation LEDGERS and the bounded stream
// vocabulary (A0 sections 6-7; IMPLEMENTATION_PLAN section 8; OFFLINE_RUNTIME
// sections 10.1-10.4). Framework-FREE: stdlib + atlas headers only.
//
// There are TWO ledgers with DIFFERENT UNITS and they must NEVER share a monotone
// inequality, because one spatial motion action requires d successful ticks:
//
//   A. CohortLedger  (VisitCount units, keyed by a stable visit ID)
//         route_visits_generated
//      >= candidate_visits_selected
//      >= plan_visits_adopted
//      >= new_visits_staged            (residual older-gen actions are NOT new)
//      >= staged_cohort_visits_completed
//      Tail trim / route replacement is attributed explicitly (trimmed_visits),
//      not absorbed into the gap. Completing a visit whose generation was never
//      adopted -- or a foreign generation -- is a violation.
//
//   B. TickLedger    (RobotTicks units)
//         staged_front_robot_ticks
//      >= candidate_go_robot_ticks
//      >= certified_go_robot_ticks
//      >= observed_progress_robot_ticks
//      The chain CLOSES only after STOP reasons and delay overrides are
//      accounted: certified == observed + known_delay + new_delay + mismatch.
//
// "observed"/progress is measured ONLY from the next actual simulator
// observation. observe() requires an ObservationToken, and the C++ TYPE SYSTEM --
// not a naming convention -- makes that token un-mintable by planner-side code:
// it has no public constructor and no public factory, and is reachable only
// through an ObservationSource that only the executor observation adapter can
// obtain. So observed_progress can never be incremented from inside the planner.
#include <cstdint>
#include <optional>

#include "telemetry/counters.h"

// The sole production minter of observation capabilities: the executor's
// observation adapter (atlas/integration), the only code that holds the next
// actual system_states. Forward-declared only -- telemetry never includes the
// integration layer, and this declaration adds no dependency on it.
namespace atlas {
namespace integration {
class ExecutorObservationSource;
}  // namespace integration
}  // namespace atlas

namespace atlas::telemetry {

// ============================================================ cohort ledger ====

// A stable spatial-visit identity: (generation, robot, route_action_index). Only
// visits whose generation matches the ledger's cohort count as newly staged.
struct VisitId {
    std::int64_t generation;
    std::int32_t robot;
    std::int32_t route_action_index;
};

// Why an adopted visit left the cohort without being completed. Trim/replacement
// is attributed explicitly instead of hiding in the adopted-vs-staged gap.
enum class TrimReason : int {
    tail_trim = 0,       // suffix dropped to fit the staged prefix
    route_replaced = 1,  // a newer generation superseded this route
    deadline = 2,        // trimmed under the executor deadline
};

// Which cohort invariant a ledger broke (empty when conserved).
struct CohortViolation {
    enum class Kind : int {
        selected_exceeds_generated,
        adopted_exceeds_selected,
        new_staged_exceeds_adopted,
        completed_exceeds_new_staged,
        staged_plus_trimmed_exceeds_adopted,
        completed_before_adoption,
        completed_foreign_generation,
    };
    Kind kind;
};

// The spatial-visit cohort ledger for ONE adopted generation. Immutable identity
// (its generation), monotone-checked counts. VisitCount-typed API: a RobotTicks
// value cannot be passed here, so the two units never mix.
class CohortLedger {
public:
    explicit CohortLedger(std::int64_t generation) : generation_(generation) {}

    std::int64_t generation() const { return generation_; }

    // Upstream -> downstream, in VISIT units.
    void generate(VisitCount n) { generated_ = add(generated_, n); }
    void select(VisitCount n) { selected_ = add(selected_, n); }
    void adopt(VisitCount n) {
        adopted_ = add(adopted_, n);
        was_adopted_ = adopted_ > 0;
    }

    // Staging routes per-visit so the ledger -- not the caller -- decides whether
    // a stage is NEW (this generation) or a residual older-generation action.
    void stage(const VisitId& v) {
        if (v.generation == generation_) {
            new_staged_ = add(new_staged_, VisitCount(1));
        } else {
            residual_ = add(residual_, VisitCount(1));  // residual, NOT new
        }
    }
    void trim(VisitCount n, TrimReason /*reason*/) { trimmed_ = add(trimmed_, n); }

    // Completion is only legitimate for an adopted visit of THIS generation.
    void complete(const VisitId& v) {
        if (!was_adopted_) {
            record(CohortViolation::Kind::completed_before_adoption);
            return;
        }
        if (v.generation != generation_) {
            record(CohortViolation::Kind::completed_foreign_generation);
            return;
        }
        completed_ = add(completed_, VisitCount(1));
    }

    VisitCount route_visits_generated() const { return VisitCount(generated_); }
    VisitCount candidate_visits_selected() const { return VisitCount(selected_); }
    VisitCount plan_visits_adopted() const { return VisitCount(adopted_); }
    VisitCount new_visits_staged() const { return VisitCount(new_staged_); }
    VisitCount residual_visits_restaged() const { return VisitCount(residual_); }
    VisitCount trimmed_visits() const { return VisitCount(trimmed_); }
    VisitCount staged_cohort_visits_completed() const { return VisitCount(completed_); }

    // Monotone chain plus explicit trim attribution plus any sticky record-time
    // violation. All comparisons are VisitCount-vs-VisitCount (same unit).
    bool conserved() const { return !first_violation().has_value(); }
    std::optional<CohortViolation> first_violation() const {
        // A record-time violation (completion before adoption / foreign
        // generation) is sticky and takes precedence: it happened at a call site.
        if (sticky_.has_value()) return sticky_;
        using Kind = CohortViolation::Kind;
        // Monotone chain in VISIT units, checked most-upstream link first.
        if (selected_ > generated_) return CohortViolation{Kind::selected_exceeds_generated};
        if (adopted_ > selected_) return CohortViolation{Kind::adopted_exceeds_selected};
        if (new_staged_ > adopted_) return CohortViolation{Kind::new_staged_exceeds_adopted};
        if (completed_ > new_staged_) return CohortViolation{Kind::completed_exceeds_new_staged};
        // Explicit trim attribution: staged-new + trimmed can never exceed
        // adopted; the adopted-vs-staged gap is accounted, not absorbed.
        if (checked_add(new_staged_, trimmed_) > adopted_) {
            return CohortViolation{Kind::staged_plus_trimmed_exceeds_adopted};
        }
        return std::nullopt;
    }

private:
    static std::int64_t add(std::int64_t cur, VisitCount n) {
        return checked_add(cur, n.raw());
    }
    void record(CohortViolation::Kind kind) {
        if (!sticky_.has_value()) sticky_ = CohortViolation{kind};
    }

    std::int64_t generation_;
    std::int64_t generated_ = 0;
    std::int64_t selected_ = 0;
    std::int64_t adopted_ = 0;
    std::int64_t new_staged_ = 0;
    std::int64_t residual_ = 0;
    std::int64_t trimmed_ = 0;
    std::int64_t completed_ = 0;
    bool was_adopted_ = false;
    std::optional<CohortViolation> sticky_;
};

// ============================================================= tick ledger =====

// ObservationToken is a CAPABILITY enforced by the C++ type system, not by a
// naming convention. It proves a value came from an actual simulator observation.
// It has NO public constructor and NO public factory: the only code that can
// produce one is an ObservationSource (below), which in turn only the executor
// observation adapter can obtain. A planner-side caller -- a different type
// holding only a prediction -- therefore physically cannot mint a token and can
// never increment observed_progress. (An earlier design exposed a public
// from_system_states(uint64_t) factory; because it accepted an arbitrary integer
// from any caller, planner code could forge a token and inflate observed_progress
// with never-executed data. That ungated factory is deliberately removed.)
class ObservationToken {
public:
    // The observation sequence number, carried only for ordering diagnostics.
    std::uint64_t epoch() const { return epoch_; }

private:
    // Reachable ONLY through ObservationSource::mint. There is intentionally no
    // public constructor and no factory taking a raw integer.
    explicit ObservationToken(std::uint64_t epoch) : epoch_(epoch) {}
    friend class ObservationSource;
    std::uint64_t epoch_;
};

// The trusted observation site. Holding an ObservationSource is ITSELF the
// capability: it can only be constructed by the executor observation adapter (the
// sole friend), which is the only code that witnesses the next actual
// system_states. Planner-side code, being a different type, cannot construct one
// and so cannot reach ObservationToken's constructor.
class ObservationSource {
public:
    // Mint a single proof for the observation batch witnessed at `epoch`.
    ObservationToken mint(std::uint64_t epoch) const { return ObservationToken(epoch); }

private:
    // A USER-PROVIDED (bodied, not `= default`) private constructor. `= default`
    // here would leave the class an aggregate in C++17, letting any caller build
    // one via brace aggregate-initialization `ObservationSource{}` and bypass this
    // access control -- reopening the forge. A user-provided ctor makes the class
    // a non-aggregate so brace-init also runs through this private constructor.
    ObservationSource() {}
    friend class ::atlas::integration::ExecutorObservationSource;
};

// What the next actual observation revealed for a batch of certified GO ticks:
// how many made progress, and how the rest are accounted (known delay, newly
// revealed delay, or unexplained model mismatch). All RobotTicks units.
struct TickObservation {
    RobotTicks progress;
    RobotTicks known_delay_override;
    RobotTicks new_delay_override;
    RobotTicks unexplained_model_mismatch;
};

// Which robot-tick invariant broke (empty when conserved).
struct TickViolation {
    enum class Kind : int {
        candidate_exceeds_staged_front,
        certified_exceeds_candidate,
        observed_exceeds_certified,
        accounting_exceeds_certified,  // observed + overrides + mismatch > certified
    };
    Kind kind;
};

// The execution robot-tick ledger. RobotTicks-typed API: a VisitCount cannot be
// passed here. observe() is the ONLY writer of the observed side and it requires
// an ObservationToken.
class TickLedger {
public:
    // Planner/executor side (predicted / certified), never "observed".
    void stage_front(RobotTicks n) { staged_front_ = add(staged_front_, n); }
    void candidate_go(RobotTicks n) { candidate_go_ = add(candidate_go_, n); }
    void certify_go(RobotTicks n) { certified_go_ = add(certified_go_, n); }

    // Observed side: measured ONLY from the next actual simulator observation.
    // The ObservationToken argument makes it impossible to record progress from a
    // prediction. There is deliberately no observe(TickObservation) overload.
    void observe(const ObservationToken& /*proof*/, const TickObservation& obs) {
        observed_progress_ = add(observed_progress_, obs.progress);
        known_delay_ = add(known_delay_, obs.known_delay_override);
        new_delay_ = add(new_delay_, obs.new_delay_override);
        mismatch_ = add(mismatch_, obs.unexplained_model_mismatch);
    }

    RobotTicks staged_front_robot_ticks() const { return RobotTicks(staged_front_); }
    RobotTicks candidate_go_robot_ticks() const { return RobotTicks(candidate_go_); }
    RobotTicks certified_go_robot_ticks() const { return RobotTicks(certified_go_); }
    RobotTicks observed_progress() const { return RobotTicks(observed_progress_); }
    RobotTicks known_delay_override_ticks() const { return RobotTicks(known_delay_); }
    RobotTicks new_delay_override_ticks() const { return RobotTicks(new_delay_); }
    RobotTicks unexplained_model_mismatch_ticks() const { return RobotTicks(mismatch_); }

    // Monotone chain plus a no-over-accounting check. All comparisons are
    // RobotTicks-vs-RobotTicks (same unit).
    bool conserved() const { return !first_violation().has_value(); }
    // The chain is CLOSED when every certified GO tick is fully accounted:
    // certified == observed + known_delay + new_delay + mismatch.
    bool closed() const {
        return !first_violation().has_value() && accounted() == certified_go_;
    }
    std::optional<TickViolation> first_violation() const {
        using Kind = TickViolation::Kind;
        // Monotone chain in ROBOT-TICK units.
        if (candidate_go_ > staged_front_) return TickViolation{Kind::candidate_exceeds_staged_front};
        if (certified_go_ > candidate_go_) return TickViolation{Kind::certified_exceeds_candidate};
        if (observed_progress_ > certified_go_) return TickViolation{Kind::observed_exceeds_certified};
        // Observed progress plus every delay/mismatch override must fit inside
        // what was certified; over-accounting is a violation.
        if (accounted() > certified_go_) return TickViolation{Kind::accounting_exceeds_certified};
        return std::nullopt;
    }

private:
    static std::int64_t add(std::int64_t cur, RobotTicks n) {
        return checked_add(cur, n.raw());
    }
    std::int64_t accounted() const {
        std::int64_t a = checked_add(observed_progress_, known_delay_);
        a = checked_add(a, new_delay_);
        return checked_add(a, mismatch_);
    }

    std::int64_t staged_front_ = 0;
    std::int64_t candidate_go_ = 0;
    std::int64_t certified_go_ = 0;
    std::int64_t observed_progress_ = 0;
    std::int64_t known_delay_ = 0;
    std::int64_t new_delay_ = 0;
    std::int64_t mismatch_ = 0;
};

// =========================================================== stream vocabulary =

// The bounded output streams. Production output is a small fixed number of
// summary lines per stream; there is NO per-tick console stream.
enum class StreamTag : int {
    Config = 0,   // [ATLAS:CONFIG]  once: build/map/hardware/gates
    Call = 1,     // [ATLAS:CALL]    sampled planning-call aggregate
    Exec = 2,     // [ATLAS:EXEC]    sampled executor aggregate
    Episode = 3,  // [ATLAS:EPISODE] once: outcome/conservation/runtime/memory
    Trace = 4,    // [ATLAS:TRACE]   optional deterministic samples
};

// The literal bracketed prefix for a stream. Presentation only, never parsed.
inline const char* stream_tag_name(StreamTag tag) {
    switch (tag) {
        case StreamTag::Config: return "[ATLAS:CONFIG]";
        case StreamTag::Call: return "[ATLAS:CALL]";
        case StreamTag::Exec: return "[ATLAS:EXEC]";
        case StreamTag::Episode: return "[ATLAS:EPISODE]";
        case StreamTag::Trace: return "[ATLAS:TRACE]";
    }
    return "[ATLAS:?]";
}

inline constexpr std::size_t kStreamTagCount = 5;

}  // namespace atlas::telemetry

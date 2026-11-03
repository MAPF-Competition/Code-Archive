// C2 unit test -- boundary-correct telemetry core (A0 section 6 "C2", section 7;
// IMPLEMENTATION_PLAN section 8; OFFLINE_RUNTIME sections 10.1-10.4).
// Framework-FREE: compiles with -I<atlas> only. No ../inc, no boost, no ../src.
//
// This file is the conservation/ledger proof, NOT a formatting-string test. It
// pins the invariants that previously bit this project:
//   * TWO ledgers with DIFFERENT UNITS: each detects a violation of its OWN chain,
//     and comparing a visit count with a GO-tick count is not even expressible
//     (one motion needs d ticks; that cross-unit gate once moved opposite result).
//   * A completed cohort visit for a never-adopted generation is a violation; a
//     residual older-generation re-stage does NOT increment new_visits_staged.
//   * "observed"/progress is measured ONLY from an actual observation: the C++
//     type system makes the ObservationToken un-mintable by planner-side code.
//   * 64-bit counters catch overflow instead of wrapping.
//   * Worker-local shards reduce deterministically (same bytes across arrivals).
//   * The OFF path emits nothing and allocates nothing.
//
// The overridden global operator new below counts heap allocations so the
// OFF-path zero-allocation claim is proven, not asserted by inspection.
#include <cstdio>
#include <cstdlib>
#include <cstdint>
#include <new>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

#include "telemetry/counters.h"
#include "telemetry/schema.h"
#include "telemetry/sink.h"

// ------------------------------------------------------- allocation counter ----
// Replacing global operator new lets the OFF-path test PROVE zero heap traffic.
namespace {
long g_alloc_count = 0;
bool g_count_alloc = false;
}  // namespace

void* operator new(std::size_t n) {
    if (g_count_alloc) ++g_alloc_count;
    void* p = std::malloc(n ? n : 1);
    if (!p) throw std::bad_alloc();
    return p;
}
void* operator new[](std::size_t n) {
    if (g_count_alloc) ++g_alloc_count;
    void* p = std::malloc(n ? n : 1);
    if (!p) throw std::bad_alloc();
    return p;
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

// ------------------------------------------ production token-minter stand-in ----
// In production the executor observation adapter (atlas/integration) is the sole
// friend permitted to obtain an ObservationSource -- the object that mints tokens.
// This framework-free test legitimately plays that role to exercise observe(); a
// planner, a different type, cannot without impersonating the adapter across a
// module boundary (categorically different from the old public integer factory).
// Defined at GLOBAL scope so its identity matches the friend named in schema.h.
namespace atlas {
namespace integration {
class ExecutorObservationSource {
public:
    static atlas::telemetry::ObservationSource open() {
        return atlas::telemetry::ObservationSource{};  // friend access to private ctor
    }
};
}  // namespace integration
}  // namespace atlas

namespace {

int g_checks = 0;

void check(bool ok, const char* what) {
    if (!ok) {
        std::fprintf(stderr, "telemetry_ledger: FAILED: %s\n", what);
        std::abort();
    }
    ++g_checks;
}

using atlas::telemetry::VisitCount;
using atlas::telemetry::RobotTicks;
using atlas::telemetry::CohortLedger;
using atlas::telemetry::TickLedger;
using atlas::telemetry::VisitId;
using atlas::telemetry::TrimReason;
using atlas::telemetry::ObservationToken;
using atlas::telemetry::ObservationSource;
using atlas::telemetry::TickObservation;
using atlas::telemetry::CounterKey;
using atlas::telemetry::Shard;

// --------------------------------------------- cross-unit non-comparability ----
// SFINAE probes: `a >= b` is well-formed only when the operator exists.
template <class A, class B, class = void>
struct has_ge : std::false_type {};
template <class A, class B>
struct has_ge<A, B, std::void_t<decltype(std::declval<A>() >= std::declval<B>())>>
    : std::true_type {};

// SFINAE probe: can observe be called WITHOUT a token?
template <class L, class Obs, class = void>
struct can_observe_without_token : std::false_type {};
template <class L, class Obs>
struct can_observe_without_token<
    L, Obs,
    std::void_t<decltype(std::declval<L&>().observe(std::declval<const Obs&>()))>>
    : std::true_type {};

// SFINAE probe: can observe be called WITH a token + observation?
template <class L, class Tok, class Obs, class = void>
struct can_observe_with_token : std::false_type {};
template <class L, class Tok, class Obs>
struct can_observe_with_token<
    L, Tok, Obs,
    std::void_t<decltype(std::declval<L&>().observe(std::declval<const Tok&>(),
                                                    std::declval<const Obs&>()))>>
    : std::true_type {};

// SFINAE probe: does an ungated public integer factory still exist? It MUST NOT --
// a static factory taking a raw integer is EXACTLY how a planner forged a token;
// this locks that door so a future edit cannot silently reopen it.
template <class T, class = void>
struct has_from_system_states : std::false_type {};
template <class T>
struct has_from_system_states<
    T, std::void_t<decltype(T::from_system_states(std::declval<std::uint64_t>()))>>
    : std::true_type {};

// A same-unit compare exists; a cross-unit compare does not. If anyone ever adds
// a cross-unit operator, this fails to compile HERE.
static_assert(has_ge<VisitCount, VisitCount>::value,
              "same-unit visit comparison must exist");
static_assert(has_ge<RobotTicks, RobotTicks>::value,
              "same-unit tick comparison must exist");
static_assert(!has_ge<VisitCount, RobotTicks>::value,
              "visit-vs-tick comparison must be inexpressible");
static_assert(!has_ge<RobotTicks, VisitCount>::value,
              "tick-vs-visit comparison must be inexpressible");

// The token is a real capability, not a naming convention: a planner-side caller
// -- a different type from the executor observation adapter -- cannot construct
// one by ANY public means. No public default ctor, no integer ctor, no ungated
// integer factory, and no way to obtain the ObservationSource that mints tokens.
static_assert(!std::is_default_constructible<ObservationToken>::value,
              "ObservationToken must not be default-constructible");
static_assert(!std::is_constructible<ObservationToken, std::uint64_t>::value,
              "ObservationToken must not be constructible from a raw integer");
static_assert(!has_from_system_states<ObservationToken>::value,
              "the ungated public integer factory must not exist -- it let a "
              "planner-side prediction forge a token and inflate observed_progress");
static_assert(!std::is_default_constructible<ObservationSource>::value,
              "the token-minting ObservationSource must be un-constructible outside "
              "the executor observation adapter");
// A gated ctor written `= default` stays an AGGREGATE in C++17, so a planner
// could bypass it via brace-init `ObservationSource{}`. is_default_constructible
// does NOT catch that; is_aggregate does. Pin both types as non-aggregates.
static_assert(!std::is_aggregate<ObservationSource>::value,
              "ObservationSource must not be an aggregate, or brace-init would "
              "bypass its private constructor and re-open the token forge");
static_assert(!std::is_aggregate<ObservationToken>::value,
              "ObservationToken must not be an aggregate");

// ================================================================ tests ========

// Each ledger detects a violation of ITS OWN chain.
void cohort_chain_violation_detected() {
    CohortLedger ok(/*generation=*/7);
    ok.generate(VisitCount(10));
    ok.select(VisitCount(8));
    ok.adopt(VisitCount(6));
    check(ok.conserved(), "monotone cohort chain is conserved");
    check(!ok.first_violation().has_value(), "conserved cohort has no violation");

    CohortLedger bad(/*generation=*/7);
    bad.generate(VisitCount(5));
    bad.select(VisitCount(8));  // selected > generated: impossible
    check(!bad.conserved(), "selected > generated is a cohort violation");
    check(bad.first_violation().has_value(), "the cohort violation is reported");
}
void tick_chain_violation_detected() {
    TickLedger ok;
    ok.stage_front(RobotTicks(10));
    ok.candidate_go(RobotTicks(8));
    ok.certify_go(RobotTicks(6));
    check(ok.conserved(), "monotone tick chain is conserved");

    TickLedger bad;
    bad.stage_front(RobotTicks(10));
    bad.candidate_go(RobotTicks(8));
    bad.certify_go(RobotTicks(9));  // certified > candidate: impossible
    check(!bad.conserved(), "certified > candidate is a tick violation");
    check(bad.first_violation().has_value(), "the tick violation is reported");
}

// Crossing the two ledgers is not expressible through the API.
void cross_ledger_comparison_rejected() {
    check(has_ge<VisitCount, VisitCount>::value, "visit>=visit compiles");
    check(has_ge<RobotTicks, RobotTicks>::value, "tick>=tick compiles");
    check(!has_ge<VisitCount, RobotTicks>::value, "visit>=tick is inexpressible");
    check(!has_ge<RobotTicks, VisitCount>::value, "tick>=visit is inexpressible");
}

// A completed cohort visit for a generation that was never adopted is a violation.
void completion_before_adoption_is_a_violation() {
    CohortLedger led(/*generation=*/7);
    led.generate(VisitCount(5));
    led.select(VisitCount(5));
    // Deliberately never adopt.
    led.complete(VisitId{/*generation=*/7, /*robot=*/0, /*route_action_index=*/0});
    check(!led.conserved(), "completing a non-adopted cohort is a violation");
    check(led.first_violation().has_value(), "the non-adoption violation is reported");

    CohortLedger foreign(/*generation=*/7);
    foreign.generate(VisitCount(5));
    foreign.select(VisitCount(5));
    foreign.adopt(VisitCount(5));
    foreign.complete(VisitId{/*generation=*/6, /*robot=*/0, 0});  // wrong gen
    check(!foreign.conserved(), "completing a foreign generation is a violation");
}

// A residual older-generation action re-staged does NOT count as newly staged.
void residual_restage_does_not_count_as_new() {
    CohortLedger led(/*generation=*/7);
    led.generate(VisitCount(5));
    led.select(VisitCount(5));
    led.adopt(VisitCount(5));
    led.stage(VisitId{/*generation=*/7, /*robot=*/1, 0});  // this-gen: NEW
    led.stage(VisitId{/*generation=*/6, /*robot=*/2, 0});  // older gen: residual
    check(led.new_visits_staged().raw() == 1, "only the this-gen stage is new");
    check(led.residual_visits_restaged().raw() == 1, "the older-gen stage is residual");
    check(led.conserved(), "a legitimate residual re-stage is not a violation");
}

// observed_progress cannot be incremented without an observation token.
void observed_progress_requires_a_token() {
    check(!can_observe_without_token<TickLedger, TickObservation>::value,
          "observe(obs) without a token must not exist");
    check((can_observe_with_token<TickLedger, ObservationToken, TickObservation>::value),
          "observe(token, obs) must exist");

    // A token is obtainable ONLY through the executor observation adapter (sole
    // friend of ObservationSource); this test plays that role, a planner cannot.
    const ObservationSource src = atlas::integration::ExecutorObservationSource::open();

    TickLedger led;
    led.stage_front(RobotTicks(9));
    led.candidate_go(RobotTicks(9));
    led.certify_go(RobotTicks(9));
    const ObservationToken tok = src.mint(/*epoch=*/1);
    TickObservation obs;
    obs.progress = RobotTicks(6);
    obs.known_delay_override = RobotTicks(2);
    obs.new_delay_override = RobotTicks(1);
    obs.unexplained_model_mismatch = RobotTicks(0);
    led.observe(tok, obs);
    check(led.observed_progress().raw() == 6, "observed progress recorded via token");
    check(led.conserved(), "6+2+1+0 == 9 certified: the chain conserves");
    check(led.closed(), "the tick ledger closes after delay/mismatch accounting");

    TickLedger over;
    over.stage_front(RobotTicks(9));
    over.candidate_go(RobotTicks(9));
    over.certify_go(RobotTicks(9));
    TickObservation bad;
    bad.progress = RobotTicks(9);
    bad.known_delay_override = RobotTicks(5);  // 9+5 > 9 certified: over-accounted
    over.observe(src.mint(2), bad);
    check(!over.conserved(), "accounting more than certified is a violation");
}

// The planner path physically cannot mint a token: enforced by the type system
// (file-scope static_asserts), re-stated here as a runtime checkpoint. This is the
// invariant the verifier's attack broke -- from_system_states(N) once let planner
// code fabricate observed_progress with never-executed data.
void planner_cannot_mint_observation_token() {
    check(!std::is_default_constructible<ObservationToken>::value,
          "ObservationToken has no public default constructor");
    check(!std::is_constructible<ObservationToken, std::uint64_t>::value,
          "ObservationToken cannot be built from a raw integer");
    check(!has_from_system_states<ObservationToken>::value,
          "the ungated integer factory that let a planner forge a token is gone");
    check(!std::is_default_constructible<ObservationSource>::value,
          "the token-minting source cannot be constructed by planner-side code");
    check(!std::is_aggregate<ObservationSource>::value,
          "the source is not an aggregate, so brace-init cannot bypass its ctor");
}

// 64-bit overflow is caught, not wrapped.
void overflow_is_caught_not_wrapped() {
    const std::int64_t big = INT64_MAX - 3;
    check(atlas::telemetry::checked_add(big, 3) == INT64_MAX, "checked_add exact to max");

    bool threw = false;
    try {
        (void)atlas::telemetry::checked_add(INT64_MAX, 1);
    } catch (const atlas::telemetry::CounterOverflow&) {
        threw = true;
    }
    check(threw, "checked_add throws on overflow rather than wrapping");

    // Saturating add is the other 'not wrapped' answer: clamps, never negative.
    const std::int64_t sat = atlas::telemetry::saturating_add(INT64_MAX, 5);
    check(sat == INT64_MAX, "saturating_add clamps to max, never wraps negative");

    atlas::telemetry::Counter64 c(INT64_MAX - 1);
    c.add(1);
    check(c.value() == INT64_MAX, "Counter64 reaches max exactly");
    bool c_threw = false;
    try {
        c.add(1);
    } catch (const atlas::telemetry::CounterOverflow&) {
        c_threw = true;
    }
    check(c_threw, "Counter64 throws on overflow");
}

// Worker-local shards reduce to identical bytes regardless of arrival order.
void deterministic_shard_reduction() {
    Shard a;
    a.bump(CounterKey::tasks_completed, 3);
    a.bump(CounterKey::certified_go_robot_ticks, 100);
    Shard b;
    b.bump(CounterKey::tasks_completed, 4);
    b.bump(CounterKey::route_visits_generated, 50);
    Shard c;
    c.bump(CounterKey::errands_completed, 9);
    c.bump(CounterKey::certified_go_robot_ticks, 7);

    std::vector<Shard> forward{a, b, c};
    std::vector<Shard> shuffled{c, a, b};
    std::vector<Shard> reversed{c, b, a};

    const std::string s_fwd = atlas::telemetry::serialize(atlas::telemetry::reduce(forward));
    const std::string s_shuf = atlas::telemetry::serialize(atlas::telemetry::reduce(shuffled));
    const std::string s_rev = atlas::telemetry::serialize(atlas::telemetry::reduce(reversed));
    check(s_fwd == s_shuf, "reduction is byte-identical across arrival order (shuffle)");
    check(s_fwd == s_rev, "reduction is byte-identical across arrival order (reverse)");

    const atlas::telemetry::CounterArray r = atlas::telemetry::reduce(forward);
    check(r[static_cast<std::size_t>(CounterKey::tasks_completed)] == 7, "3+4 tasks");
    check(r[static_cast<std::size_t>(CounterKey::certified_go_robot_ticks)] == 107,
          "100+7 certified go ticks");
}

// The OFF path emits nothing and allocates nothing.
void off_path_is_silent_and_allocation_free() {
    std::ostringstream captured;
    atlas::telemetry::BoundedSink off(&captured, /*enabled=*/false, /*max_lines=*/8);

    Shard shard;
    atlas::telemetry::Counter64 counter(0);
    atlas::telemetry::FixedHistogram<4> hist({1, 4, 16, 64});

    g_alloc_count = 0;
    g_count_alloc = true;
    for (int i = 0; i < 1000; ++i) {
        off.emit(atlas::telemetry::StreamTag::Exec, "must-not-be-emitted");
        shard.bump(CounterKey::certified_go_robot_ticks, 1);
        counter.add(1);
        hist.add(i % 80);
    }
    g_count_alloc = false;

    check(g_alloc_count == 0, "OFF path performs zero heap allocations");
    check(captured.str().empty(), "OFF path emits nothing to its stream");

    // ON path actually writes, but stays bounded by max_lines (never per-tick).
    std::ostringstream on_stream;
    atlas::telemetry::BoundedSink on(&on_stream, /*enabled=*/true, /*max_lines=*/3);
    for (int i = 0; i < 100; ++i) {
        on.emit(atlas::telemetry::StreamTag::Episode, "bounded");
    }
    check(on.emitted_lines(atlas::telemetry::StreamTag::Episode) == 3,
          "ON path is bounded to max_lines, never per-tick flooding");
    check(!on_stream.str().empty(), "ON path writes its bounded lines");
}

}  // namespace

int main() {
    cohort_chain_violation_detected();
    tick_chain_violation_detected();
    cross_ledger_comparison_rejected();
    completion_before_adoption_is_a_violation();
    residual_restage_does_not_count_as_new();
    observed_progress_requires_a_token();
    planner_cannot_mint_observation_token();
    overflow_is_caught_not_wrapped();
    deterministic_shard_reduction();
    off_path_is_silent_and_allocation_free();
    std::printf("telemetry_ledger: OK (%d conservation/telemetry checks)\n", g_checks);
    return 0;
}

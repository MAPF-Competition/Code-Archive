#pragma once
// C2 telemetry -- the DEFAULT-OFF sampled detailed trace gate + observe-only line
// formatter (recovery §6 telemetry, §7-R6 deliverables 3 and 4). Framework-FREE:
// C++ standard library only.
//
// WHY this type exists. R6 adds a detailed per-tick/per-robot trace (decisions,
// tiers, repair/reroute events) for offline debugging. It MUST be:
//
//   DEFAULT-OFF     resolved once at init from an env gate (mirroring the
//                   map-conditional-lever four-point discipline: gate + banner
//                   token, unset/on/off resolution, and this framework-free test).
//                   Unset => OFF; a trace never turns itself on.
//
//   ZERO OVERHEAD   when OFF, active() is a single short-circuit branch: it never
//                   formats, never allocates, never writes. The caller guards ALL
//                   trace work behind active(tick), so the OFF hot path pays one
//                   predictable branch. (trace_observer_effect_test proves the
//                   zero-allocation claim with a global-new counter.)
//
//   SAMPLED         when ON, active(tick) is true only every Nth tick, bounding the
//                   trace volume on a long run. A non-positive period clamps to 1
//                   (never a modulo-by-zero).
//
//   OBSERVE-ONLY    the formatter reads by-value scalars and writes into a
//                   caller-owned stack buffer; it holds no state and touches no
//                   decision state, so turning the trace on cannot change a single
//                   decision. The observer-effect A/A test proves trace-ON and
//                   trace-OFF produce byte-identical decisions and ledgers.
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <string>
#include <vector>

namespace atlas::telemetry {

// The gate env vars (four-point item 1). LORR_ATLAS_TRACE=1 turns the detailed
// trace ON (unset/0/anything-else stays OFF); LORR_ATLAS_TRACE_SAMPLE sets the
// every-Nth-tick sampling period.
inline constexpr const char* kTraceGateEnv = "LORR_ATLAS_TRACE";
inline constexpr const char* kTraceSampleEnv = "LORR_ATLAS_TRACE_SAMPLE";

// The default sampling period when ON but no explicit period is given: one sampled
// line per 100 ticks bounds the volume without an explicit knob.
inline constexpr long long kDefaultTraceSample = 100;

// The maximum length of one formatted [ATLAS:TRACE] line, including the NUL. A
// caller stack-allocates char[kTraceLineCap]; neither formatter ever exceeds it.
inline constexpr std::size_t kTraceLineCap = 256;

// The default-OFF sampled trace gate. Copyable value type (held by the bridge state
// after a one-time env resolution); hot paths only call active().
class TraceGate {
public:
    // Default: OFF, period 1 (the safe default a hot path pays nothing for).
    TraceGate() = default;
    // A non-positive period clamps to 1 so active() never does a modulo-by-zero.
    TraceGate(bool enabled, long long sample_period)
        : enabled_(enabled), sample_period_(sample_period > 0 ? sample_period : 1) {}

    bool enabled() const { return enabled_; }
    long long sample_period() const { return sample_period_; }

    // The hot-path predicate. OFF short-circuits BEFORE the modulo, so a disabled
    // gate is a single branch with no arithmetic and no side effect.
    bool active(long long tick) const {
        return enabled_ && (tick % sample_period_ == 0);
    }

private:
    bool enabled_ = false;
    long long sample_period_ = 1;
};

// Pure resolver (no I/O, deterministic, unit-tested): turn the captured gate values
// into a TraceGate. Unset enable => OFF. enable=="1" => ON; anything else => OFF. A
// present, positive, fully-consumed period is honoured; an absent or invalid period
// falls back to kDefaultTraceSample (never modulo-by-zero, never unbounded).
inline TraceGate resolve_trace_gate(std::optional<std::string> enable_raw,
                                    std::optional<std::string> period_raw) {
    const bool enabled = enable_raw.has_value() && *enable_raw == "1";
    long long period = kDefaultTraceSample;
    if (period_raw.has_value() && !period_raw->empty()) {
        try {
            std::size_t pos = 0;
            const long long v = std::stoll(*period_raw, &pos);
            if (pos == period_raw->size() && v > 0) period = v;
        } catch (...) {
            // invalid -> keep the default (already set)
        }
    }
    return TraceGate(enabled, period);
}

// Read the gate env once. Production resolution reads getenv exactly here, at
// initialization; hot paths use the resolved TraceGate instead (never getenv).
inline std::optional<std::string> read_trace_env(const char* name) {
    const char* v = std::getenv(name);
    if (v == nullptr) return std::nullopt;
    return std::string(v);
}

inline TraceGate resolve_trace_gate_from_environment() {
    return resolve_trace_gate(read_trace_env(kTraceGateEnv),
                              read_trace_env(kTraceSampleEnv));
}

// Verifier entry (four-point item 2): the tokens a harness --expect asserts to
// prove the gate reached the binary. Substrings of the [ATLAS:CONFIG] banner.
inline std::vector<std::string> trace_banner_tokens(const TraceGate& gate) {
    return {
        std::string("trace=") + (gate.enabled() ? "1" : "0"),
        std::string("trace_sample=") + std::to_string(gate.sample_period()),
    };
}

// OBSERVE-ONLY formatters. Each writes ONE bounded [ATLAS:TRACE] line into `buf` (at least
// kTraceLineCap) and returns `buf`. They take only by-value scalars, allocate nothing, and hold no
// state -- so invoking them can never alter a decision (the observer-effect invariant). snprintf
// truncates rather than overflows.
//
// THERE ARE TWO OF THEM BECAUSE THERE ARE TWO OWNERS, and there used to be one line carrying both.
// `tick`, `robots`, `go` and `stop` are MAIN's (b.cmd_buf, env->system_timestep); `tier`,
// `repaired`, `reroutes` and `all_w_streak` are the PLANNER's. The single line declared
// `owner=main join=post` and the comment called the join an exemption -- but the owner's rule is
// verbatim and admits none: NEVER MIX VALUES OF DIFFERENT OWNERS IN ONE LINE. Being join-safe makes
// a mixed line correct, not compliant, and the mix survived precisely because the gate that checks
// for mixing was written against a different record.
//
// The two lines are emitted back-to-back from the same sampled cycle, so a reader correlates them by
// adjacency and by the planner's own `cycle` -- never by reading main's clock off the planner's line.
inline const char* format_trace_main(char* buf, std::size_t cap, long long tick, int robots,
                                     int n_go, int n_stop) {
    std::snprintf(buf, cap, "[ATLAS:TRACE] owner=main tick=%lld robots=%d go=%d stop=%d",
                  tick, robots, n_go, n_stop);
    return buf;
}

// join=post: these are the PLANNER's counters, PRINTED by main. It is legal only because the caller
// (controller_process_new_plan) runs after the framework has joined the planner thread -- that join
// is the happens-before, and it is the reason main may read them at all.
// `plan_cycle`, NOT `cycle`: [ATLAS:EXEC] already prints main's `cycle=` (b.exec_cycles), and a
// field->owner registry that has to guess which `cycle` it is looking at cannot enforce anything.
// One name, one owner, one meaning.
inline const char* format_trace_planner(char* buf, std::size_t cap, long long plan_cycle, int tier,
                                        long long repaired, long long reroutes,
                                        long long all_wait_streak) {
    std::snprintf(buf, cap,
                  "[ATLAS:TRACE] owner=planner join=post plan_cycle=%lld tier=%d repaired=%lld "
                  "reroutes=%lld all_w_streak=%lld",
                  plan_cycle, tier, repaired, reroutes, all_wait_streak);
    return buf;
}

}  // namespace atlas::telemetry

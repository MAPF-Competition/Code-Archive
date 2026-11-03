#pragma once
// atlas/runtime/config.h -- the immutable AtlasConfig and the agent_size
// four-point configuration gate (OFFLINE_RUNTIME 9; IMPLEMENTATION_PLAN 11 and
// 1.4; A0 section 3-B0/C1). Framework-FREE: standard library only.
//
// B0 fact (verified against this checkout): src/driver.cpp reads agentSize from
// the instance JSON with default 1.0f and hands it ONLY to the protected action
// model; inc/SharedEnv.h exposes max_counter but NOT agentSize. So the framework
// never publishes agent_size to the Atlas boundary. Rather than silently reading
// an unestablished 1.0, this header records HOW a resolved value was established:
//
//   * As of 2026-07-11 the OWNER has PINNED agent_size to 1.0 as the working
//     submission value; that is the resolved default when the gate is unset. It is
//     an owner decision recorded with provenance (src=owner_pinned:2026-07-11),
//     NOT an organizer written guarantee and NOT a sanctioned source.
//   * AgentSize carries an optional<float> AND a provenance enum. OwnerPinned and
//     SanctionedSource are eval-eligible; both Dev* provenances and the explicit
//     Unresolved state are ineligible, so a hand override or an unestablished size
//     cannot claim final-submission eligibility (an explicit predicate).
//     SanctionedSource stays reserved for a future organizer citation; if the
//     owner pin is withdrawn or superseded, eval eligibility must be revisited.
//   * require_exact() FAILS LOUDLY on Unresolved -- a geometry consumer can never
//     read 1.0 out of an unestablished size. OwnerPinned resolves to a concrete
//     validated 1.0; the "unresolved" keyword remains a hard error, never a silent 1.0.
//
// Four-point contract:
//   1. one gate + banner token: env LORR_ATLAS_AGENT_SIZE, one [ATLAS:CONFIG]
//      line naming the gate's resolved value and provenance;
//   2. verifier entry: expected_banner_tokens() returns the tokens a harness
//      --expect asserts, proving the knob reached the binary;
//   3. benchmark passthrough: the gate env var name is forwarded by the bench
//      harness (owner change; see the node report);
//   4. unset / explicit / invalid guard: config_gate_test.cpp.
//
// Resolution happens ONCE at initialization into an immutable AtlasConfig; hot
// paths read typed fields and never call getenv. An invalid value produces ONE
// bounded error, records a config_error, and fails closed to the dev base
// mechanism (it never selects a legacy planner and never crashes the run).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "runtime/knobs.h"  // S6 four-point knob resolvers (split: no AgentSize clash)

namespace atlas {

// The single gate for this node. Named in the banner and forwarded by the bench.
inline constexpr const char* kAgentSizeGateEnv = "LORR_ATLAS_AGENT_SIZE";

// The dev-profile fixture value. Every provided fixture uses 1.0; that is
// EVIDENCE, not a hidden-instance guarantee. It is the eval-INELIGIBLE fail-closed
// base, never a claim about the hidden instance.
inline constexpr float kDevProfileAgentSize = 1.0f;

// The owner-pinned working value and the date it was pinned. As of 2026-07-11 the
// owner fixed agent_size at 1.0 for the working submission. This is an OWNER
// decision recorded with provenance -- NOT an organizer written guarantee and NOT
// a sanctioned source. It is eval-eligible because the owner accepts it as the
// submission value; SanctionedSource stays reserved for a future organizer
// citation, and if the pin is withdrawn eligibility must be revisited.
inline constexpr float kOwnerPinnedAgentSize = 1.0f;
// Honest banner source string for the owner pin: it carries the pin date so the
// banner never hides WHEN, or on WHOSE authority, 1.0 became the resolved value.
inline constexpr const char* kOwnerPinnedSourceToken = "owner_pinned:2026-07-11";

// Accepted geometry bounds. driver.cpp already rejects agentSize <= 0; we also
// bound above to reject absurd / overflow-prone sizes. Not baked to 1.0.
inline constexpr float kAgentSizeMaxInclusive = 4.0f;

// Provenance of a resolved agent_size. Eligibility is decided by identity in
// AgentSize::eval_eligible(), not by ordering; new values are APPENDED so the
// existing tokens/ordinals stay stable.
enum class AgentSizeSource : int {
    Unresolved = 0,           // no fixed value established (honest B0 state)
    DevProfileDefault = 1,    // eval-ineligible fail-closed base: dev fixtures assume 1.0
    DevExplicitOverride = 2,  // developer-supplied number, for testing sizes
    SanctionedSource = 3,     // organizer/sanctioned fixed value: eval eligible (reserved)
    OwnerPinned = 4,          // owner-pinned working value (2026-07-11): eval eligible
};

inline const char* agent_size_source_token(AgentSizeSource s) {
    switch (s) {
        case AgentSizeSource::Unresolved: return "unresolved";
        case AgentSizeSource::DevProfileDefault: return "dev_profile_default";
        case AgentSizeSource::DevExplicitOverride: return "dev_explicit_override";
        case AgentSizeSource::SanctionedSource: return "sanctioned_source";
        case AgentSizeSource::OwnerPinned: return kOwnerPinnedSourceToken;
    }
    return "unresolved";
}

// Thrown by AgentSize::require_exact() when the size is Unresolved. Failing loud
// is the point: an exact-geometry caller must not receive a fabricated 1.0.
class UnresolvedAgentSizeError : public std::logic_error {
public:
    UnresolvedAgentSizeError()
        : std::logic_error("atlas::AgentSize::require_exact() on an Unresolved size") {}
};

// An immutable agent_size value carrying its provenance. Const members => not
// assignable; copy-constructible so it can be published by value.
class AgentSize {
public:
    static AgentSize unresolved() { return AgentSize(AgentSizeSource::Unresolved, std::nullopt); }
    static AgentSize dev_profile_default() {
        return AgentSize(AgentSizeSource::DevProfileDefault, kDevProfileAgentSize);
    }
    static AgentSize dev_explicit_override(float v) {
        return AgentSize(AgentSizeSource::DevExplicitOverride, v);
    }
    static AgentSize sanctioned(float v) { return AgentSize(AgentSizeSource::SanctionedSource, v); }
    // The owner-pinned working value (2026-07-11). A concrete validated size, not
    // an Unresolved placeholder: require_exact() returns it.
    static AgentSize owner_pinned() {
        return AgentSize(AgentSizeSource::OwnerPinned, kOwnerPinnedAgentSize);
    }

    AgentSizeSource source() const { return source_; }
    const char* source_token() const { return agent_size_source_token(source_); }
    bool is_resolved() const { return source_ != AgentSizeSource::Unresolved; }
    std::optional<float> value() const { return value_; }

    // Eligible for final hidden evaluation through the owner pin (2026-07-11) OR a
    // sanctioned source. The owner pin is an owner decision, not an organizer
    // guarantee (see kOwnerPinnedSourceToken); SanctionedSource stays reserved for
    // that future citation. Dev* and Unresolved remain ineligible: a hand override
    // or an unestablished size can never claim eligibility. A predicate, not a
    // comment -- the build cannot claim eligibility otherwise.
    bool eval_eligible() const {
        return source_ == AgentSizeSource::OwnerPinned ||
               source_ == AgentSizeSource::SanctionedSource;
    }

    // Exact geometry or a loud failure -- never a silent 1.0 for Unresolved.
    float require_exact() const {
        if (!value_.has_value()) throw UnresolvedAgentSizeError();
        return *value_;
    }

    bool operator==(const AgentSize& o) const {
        return source_ == o.source_ && value_ == o.value_;
    }
    bool operator!=(const AgentSize& o) const { return !(*this == o); }

private:
    AgentSize(AgentSizeSource s, std::optional<float> v) : source_(s), value_(v) {}
    const AgentSizeSource source_;
    const std::optional<float> value_;
};

// The immutable resolved configuration. Const members => immutable after
// construction (not copy-assignable); still copy-constructible for publication.
class AtlasConfig {
public:
    AtlasConfig(AgentSize agent_size, long config_error_count)
        : agent_size_(agent_size), config_error_count_(config_error_count) {}

    const AgentSize& agent_size() const { return agent_size_; }
    long config_error_count() const { return config_error_count_; }

    // The build may claim final-submission eligibility only when every gate that
    // governs it is satisfied. Today agent_size is the only such gate.
    bool eval_eligible() const { return agent_size_.eval_eligible(); }

private:
    const AgentSize agent_size_;
    const long config_error_count_;
};

// Resolution output: the immutable config plus, on a bad gate value, ONE bounded
// error line for the initialization banner.
struct ConfigResolution {
    AtlasConfig config;
    std::optional<std::string> error_line;
};

namespace config_detail {

// A finite agent_size strictly inside (0, kAgentSizeMaxInclusive].
inline bool parse_agent_size(const std::string& s, float& out) {
    if (s.empty()) return false;
    try {
        std::size_t pos = 0;
        const float v = std::stof(s, &pos);
        if (pos != s.size()) return false;  // trailing garbage rejected
        if (!std::isfinite(v)) return false;
        if (v <= 0.0f || v > kAgentSizeMaxInclusive) return false;
        out = v;
        return true;
    } catch (...) {
        return false;
    }
}

// Presentation of a resolved size, e.g. 1.0 -> "1.0", 1.5 -> "1.5". Never parsed.
inline std::string format_agent_size(float v) {
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%g", static_cast<double>(v));
    std::string s(buf);
    if (s.find_first_of(".eEnN") == std::string::npos) s += ".0";
    return s;
}

// Keep a diagnostic bounded regardless of how long the offending value was.
inline std::string bounded(const std::string& s, std::size_t max_len) {
    if (s.size() <= max_len) return s;
    return s.substr(0, max_len) + "...";
}

inline ConfigResolution fail_closed(const std::string& raw) {
    std::string line = "[ATLAS:CONFIG] owner=main error: ";
    line += kAgentSizeGateEnv;
    line += " invalid value '" + bounded(raw, 48) + "'; failing closed to dev_profile_default";
    return ConfigResolution{AtlasConfig(AgentSize::dev_profile_default(), 1), line};
}

inline std::string size_token(const AgentSize& a) {
    return a.value().has_value() ? format_agent_size(*a.value()) : std::string("unresolved");
}

}  // namespace config_detail

// Pure resolver: turn a captured gate value into the immutable config. Kept free
// of I/O so it is deterministic and testable without touching the environment.
//
//   nullopt            -> owner_pinned (1.0), eval-ELIGIBLE (owner pin 2026-07-11)
//   "unresolved"       -> Unresolved (no value), eval-ineligible, require_exact throws
//   "sanctioned:<num>" -> SanctionedSource(num), eval-ELIGIBLE (reserved)
//   "<num>"            -> DevExplicitOverride(num), eval-ineligible
//   anything else / bad number / out of range -> ONE error, fail closed (ineligible)
inline ConfigResolution resolve_config(std::optional<std::string> agent_size_gate) {
    if (!agent_size_gate.has_value()) {
        // Gate unset: the owner has pinned 1.0 (2026-07-11) as the working value.
        // A concrete validated value with recorded provenance and eval eligibility
        // -- NOT a silent default, and NOT the Unresolved hard-error state below.
        return ConfigResolution{AtlasConfig(AgentSize::owner_pinned(), 0), std::nullopt};
    }
    const std::string& raw = *agent_size_gate;
    if (raw == "unresolved") {
        return ConfigResolution{AtlasConfig(AgentSize::unresolved(), 0), std::nullopt};
    }
    const std::string sanctioned_prefix = "sanctioned:";
    if (raw.rfind(sanctioned_prefix, 0) == 0) {
        float v = 0.0f;
        if (config_detail::parse_agent_size(raw.substr(sanctioned_prefix.size()), v)) {
            return ConfigResolution{AtlasConfig(AgentSize::sanctioned(v), 0), std::nullopt};
        }
        return config_detail::fail_closed(raw);
    }
    float v = 0.0f;
    if (config_detail::parse_agent_size(raw, v)) {
        return ConfigResolution{AtlasConfig(AgentSize::dev_explicit_override(v), 0), std::nullopt};
    }
    return config_detail::fail_closed(raw);
}

// Read the gate once. Production resolution reads getenv exactly here, at
// initialization; hot paths use the resolved AtlasConfig instead.
inline std::optional<std::string> read_gate_env(const char* name) {
    const char* v = std::getenv(name);
    if (v == nullptr) return std::nullopt;
    return std::string(v);
}

inline ConfigResolution resolve_config_from_environment() {
    return resolve_config(read_gate_env(kAgentSizeGateEnv));
}

// The single bounded [ATLAS:CONFIG] banner line: it NAMES every gate with its
// resolved value, provenance, eligibility, and the config_error count.
inline std::string config_banner_line(const AtlasConfig& c) {
    const AgentSize& a = c.agent_size();
    // owner=main. Resolved once under call_once on MAIN and const thereafter: there is no ownership
    // question here, and the token says so rather than leaving the reader to check.
    std::string line = "[ATLAS:CONFIG] owner=main";
    line += " agent_size=" + config_detail::size_token(a);
    line += " src=";
    line += a.source_token();
    line += " eval_eligible=";
    line += (a.eval_eligible() ? "1" : "0");
    line += " config_error=" + std::to_string(c.config_error_count());
    return line;
}

// Verifier entry (four-point item 2): the tokens a harness --expect asserts to
// prove the gate reached the binary. Each is a substring of the banner line.
inline std::vector<std::string> expected_banner_tokens(const AtlasConfig& c) {
    const AgentSize& a = c.agent_size();
    return {
        std::string("agent_size=") + config_detail::size_token(a),
        std::string("src=") + a.source_token(),
        std::string("eval_eligible=") + (a.eval_eligible() ? "1" : "0"),
    };
}

// The gate env var names the banner accounts for; each is forwarded by the
// bench harness (scripts/bench.sh docker -e passthrough).
inline std::vector<std::string> config_gate_names() {
    return {std::string(kAgentSizeGateEnv)};
}

}  // namespace atlas

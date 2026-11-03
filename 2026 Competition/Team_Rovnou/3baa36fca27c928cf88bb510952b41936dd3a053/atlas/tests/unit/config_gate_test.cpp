// C1 unit guard -- immutable AtlasConfig and the agent_size four-point gate
// (A0 section 6 "C1"; OFFLINE_RUNTIME sections 9 and 10; IMPLEMENTATION_PLAN 11
// and 1.4). Framework-FREE: compiles with -I<atlas> only (no ../inc, no boost,
// no ../src).
//
// This is a compile/guard node, not algorithmic TDD. It pins the B0 contract for
// agent_size after the 2026-07-11 owner pin:
//   * the gate LORR_ATLAS_AGENT_SIZE resolves unset / explicit / sanctioned /
//     invalid / explicit-unresolved into an immutable AtlasConfig;
//   * an UNSET gate now resolves to the owner-pinned working value 1.0 with
//     provenance src=owner_pinned:2026-07-11 and eval_eligible=1 (an owner
//     decision recorded as such, NOT an organizer written guarantee);
//   * an explicit LORR_ATLAS_AGENT_SIZE number is a dev override: eval_eligible=0
//     (a hand override is a dev action, not the owner pin);
//   * a sanctioned:<num> source stays distinct and eval-eligible, reserved for a
//     future organizer citation;
//   * an invalid value fails closed to the dev profile and records ONE
//     config_error (fail-closed, eval-ineligible, not a crash, not a silent 1.0);
//   * an Unresolved size makes require_exact() throw -- a consumer that needs
//     exact geometry can never silently read 1.0 out of an unestablished size;
//   * AtlasConfig / AgentSize are immutable after construction (const members =>
//     not copy-assignable), proven by static_assert plus a runtime const read;
//   * the banner NAMES every gate with its resolved value/provenance, and the
//     verifier entry (expected_banner_tokens) is a subset of the banner line so
//     a harness --expect can assert engagement.
//
// Banner numeric FORMATTING is deliberately NOT asserted char-for-char. We assert
// TOKEN PRESENCE (engagement) -- provenance, eligibility, and the resolved value
// token -- which is a real four-point requirement, never an exact string layout.
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

#include "runtime/config.h"

namespace {

int g_checks = 0;

void check(bool ok, const char* what) {
    if (!ok) {
        std::fprintf(stderr, "config_gate: FAILED: %s\n", what);
        std::abort();
    }
    ++g_checks;
}

using atlas::AgentSize;
using atlas::AgentSizeSource;
using atlas::AtlasConfig;
using atlas::ConfigResolution;

bool banner_has(const AtlasConfig& c, const std::string& token) {
    return atlas::config_banner_line(c).find(token) != std::string::npos;
}

// Identity of the resolved provenance WITHOUT naming a specific enum value, so
// this guard compiles both before and after OwnerPinned is added and shows a
// RUNTIME red (unset still yields dev_profile_default) rather than a compile
// error. The provenance token is the honest published identity.
bool source_token_is(const AtlasConfig& c, const char* token) {
    return std::string(c.agent_size().source_token()) == token;
}

// Drive the process env exactly as the evaluated binary would see it.
void set_gate(const char* value) { ::setenv(atlas::kAgentSizeGateEnv, value, 1); }
void clear_gate() { ::unsetenv(atlas::kAgentSizeGateEnv); }

// ---------------------------------- unset => owner pin (2026-07-11) ------------

void unset_resolves_to_owner_pinned() {
    clear_gate();
    const ConfigResolution r = atlas::resolve_config_from_environment();
    const AgentSize& a = r.config.agent_size();
    // The load-bearing change: an unset gate is the owner-pinned, eval-ELIGIBLE
    // default now that the owner has pinned 1.0 as the working value.
    check(r.config.eval_eligible(), "unset => config eval eligible under owner pin");
    check(a.eval_eligible(), "unset => agent_size eval eligible under owner pin");
    check(source_token_is(r.config, "owner_pinned:2026-07-11"),
          "unset => owner_pinned provenance token carries the pin date");
    check(a.value().has_value() && *a.value() == 1.0f, "owner-pinned value is a concrete 1.0");
    check(a.require_exact() == 1.0f, "require_exact returns the validated owner-pinned 1.0");
    check(r.config.config_error_count() == 0, "unset is not an error");
    check(!r.error_line.has_value(), "unset produces no error line");
    check(banner_has(r.config, "agent_size=1.0"), "banner names the resolved value");
    check(banner_has(r.config, "src=owner_pinned:2026-07-11"), "banner names owner-pin provenance");
    check(banner_has(r.config, "eval_eligible=1"), "banner names eligibility 1");
}

// ------------------------- explicit valid => dev override, ineligible ----------

void explicit_valid_is_dev_override_not_eligible() {
    set_gate("1.5");
    const ConfigResolution r = atlas::resolve_config_from_environment();
    const AgentSize& a = r.config.agent_size();
    check(a.source() == AgentSizeSource::DevExplicitOverride, "explicit number => dev override");
    check(a.value().has_value() && *a.value() == 1.5f, "explicit value parsed");
    check(!a.eval_eligible(), "a hand override is a dev action, NOT eval eligible");
    check(!r.config.eval_eligible(), "config not eval eligible under a dev override");
    check(r.config.config_error_count() == 0, "valid override is not an error");
    check(banner_has(r.config, "src=dev_explicit_override"), "banner override provenance");
    check(banner_has(r.config, "eval_eligible=0"), "banner override eligibility 0");
    clear_gate();
}

// ---------------------- sanctioned => distinct source, eval eligible -----------

void sanctioned_source_stays_distinct_and_eligible() {
    set_gate("sanctioned:1.0");
    const ConfigResolution r = atlas::resolve_config_from_environment();
    const AgentSize& a = r.config.agent_size();
    check(a.source() == AgentSizeSource::SanctionedSource, "sanctioned prefix => sanctioned source");
    check(a.value().has_value() && *a.value() == 1.0f, "sanctioned value parsed");
    check(a.eval_eligible(), "sanctioned source is eval eligible");
    check(r.config.eval_eligible(), "config eval eligible under sanctioned source");
    // Sanctioned stays reserved for a future organizer citation: it is NOT the
    // owner pin and must never collapse into the owner-pin token.
    check(!source_token_is(r.config, "owner_pinned:2026-07-11"),
          "sanctioned is distinct from the owner-pin token");
    check(banner_has(r.config, "src=sanctioned_source"), "banner sanctioned provenance");
    check(banner_has(r.config, "eval_eligible=1"), "banner eligibility 1");
    clear_gate();
}

// --------------------------- invalid => ONE error, fail closed, ineligible -----

void invalid_fails_closed_with_one_error() {
    // The node-required invalid inputs plus adjacent guards. Every one must fail
    // CLOSED: exactly one bounded error, eval-ineligible, never a silent 1.0.
    const char* bad[] = {"", "0", "-1", "abc", "nan", "1e400",
                         "inf", "1e9", "sanctioned:", "sanctioned:xyz", "1.0 2.0"};
    for (const char* v : bad) {
        set_gate(v);
        const ConfigResolution r = atlas::resolve_config_from_environment();
        const AgentSize& a = r.config.agent_size();
        check(a.source() == AgentSizeSource::DevProfileDefault, "invalid fails closed to dev profile");
        check(a.value().has_value() && *a.value() == 1.0f, "fail-closed value is dev profile 1.0");
        check(!a.eval_eligible(), "an invalid gate can NEVER be eval eligible");
        check(!r.config.eval_eligible(), "config not eval eligible on an invalid gate");
        check(r.config.config_error_count() == 1, "invalid records exactly one config_error");
        check(r.error_line.has_value(), "invalid produces one bounded error line");
        check(r.error_line->size() <= 200, "error line is bounded");
        check(banner_has(r.config, "config_error=1"), "banner surfaces the error count");
    }
    clear_gate();
}

// ------------------- Unresolved: require_exact throws, never a silent 1.0 -------

void unresolved_require_exact_throws() {
    // The honest B0 state: no fixed-value contract established. OFFLINE_RUNTIME 9
    // rule preserved -- an Unresolved size must not be silently read as 1.0.
    set_gate("unresolved");
    const ConfigResolution r = atlas::resolve_config_from_environment();
    const AgentSize& a = r.config.agent_size();
    check(a.source() == AgentSizeSource::Unresolved, "explicit unresolved keyword");
    check(!a.value().has_value(), "unresolved carries no float");
    check(!a.eval_eligible(), "unresolved is not eval eligible");
    check(r.config.config_error_count() == 0, "explicit unresolved is not an error");
    check(banner_has(r.config, "agent_size=unresolved"), "banner shows unresolved");
    clear_gate();

    // require_exact() must FAIL LOUDLY, not hand back 1.0.
    bool threw = false;
    try {
        (void)a.require_exact();
    } catch (const atlas::UnresolvedAgentSizeError&) {
        threw = true;
    }
    check(threw, "require_exact on Unresolved throws (no silent 1.0)");

    // The type-level factory path throws too.
    bool threw2 = false;
    try {
        (void)AgentSize::unresolved().require_exact();
    } catch (const atlas::UnresolvedAgentSizeError&) {
        threw2 = true;
    }
    check(threw2, "AgentSize::unresolved().require_exact() throws");
}

// --------------------------- pure resolver drives without the env --------------

void pure_resolver_matches_gate_semantics() {
    // nullopt is now the owner-pinned, eval-ELIGIBLE default.
    const ConfigResolution nul = atlas::resolve_config(std::nullopt);
    check(nul.config.eval_eligible(), "pure: nullopt => eval eligible (owner pin)");
    check(source_token_is(nul.config, "owner_pinned:2026-07-11"),
          "pure: nullopt => owner_pinned token");
    check(atlas::resolve_config(std::optional<std::string>("2.0")).config.agent_size().source() ==
              AgentSizeSource::DevExplicitOverride,
          "pure: number => dev override");
    check(!atlas::resolve_config(std::optional<std::string>("2.0")).config.eval_eligible(),
          "pure: number => ineligible");
    check(atlas::resolve_config(std::optional<std::string>("sanctioned:1.0")).config.eval_eligible(),
          "pure: sanctioned => eligible");
    check(atlas::resolve_config(std::optional<std::string>("junk")).config.config_error_count() == 1,
          "pure: junk => one error");
    check(!atlas::resolve_config(std::optional<std::string>("junk")).config.eval_eligible(),
          "pure: junk => ineligible");
}

// ----------------------------- verifier entry / gate naming --------------------

void verifier_tokens_are_a_subset_of_the_banner() {
    // Include the unset (owner-pin) case so the owner-pin tokens are covered.
    clear_gate();
    {
        const ConfigResolution r = atlas::resolve_config_from_environment();
        const std::string banner = atlas::config_banner_line(r.config);
        const std::vector<std::string> tokens = atlas::expected_banner_tokens(r.config);
        check(!tokens.empty(), "verifier exposes engagement tokens (unset)");
        for (const std::string& t : tokens) {
            check(banner.find(t) != std::string::npos, "every unset verifier token is in the banner");
        }
    }
    for (const char* v : {"1.0", "sanctioned:1.0", "unresolved"}) {
        set_gate(v);
        const ConfigResolution r = atlas::resolve_config_from_environment();
        const std::string banner = atlas::config_banner_line(r.config);
        const std::vector<std::string> tokens = atlas::expected_banner_tokens(r.config);
        check(!tokens.empty(), "verifier exposes engagement tokens");
        for (const std::string& t : tokens) {
            check(banner.find(t) != std::string::npos, "every verifier token is in the banner");
        }
    }
    clear_gate();

    const std::vector<std::string> gates = atlas::config_gate_names();
    bool names_agent_size = false;
    for (const std::string& g : gates) {
        if (g == atlas::kAgentSizeGateEnv) names_agent_size = true;
    }
    check(names_agent_size, "config gate names include the agent_size gate");
}

// ------------------------------- immutability guards ---------------------------

// Compile-fail contract (documented, not executed): AtlasConfig / AgentSize have
// only const private data and no setters, so
//     r.config.agent_size();               // read: OK
//     r.config = other_config;             // WOULD NOT COMPILE (const members)
// The static_asserts below make that a build-time guarantee.
static_assert(!std::is_copy_assignable<AtlasConfig>::value,
              "AtlasConfig must be immutable after construction");
static_assert(!std::is_copy_assignable<AgentSize>::value,
              "AgentSize must be immutable after construction");
static_assert(std::is_copy_constructible<AtlasConfig>::value,
              "AtlasConfig must still be publishable by value");

void config_is_immutable_after_resolve() {
    clear_gate();
    const AtlasConfig cfg = atlas::resolve_config_from_environment().config;
    // Runtime const read: two reads of the same const object agree.
    check(cfg.agent_size().source() == cfg.agent_size().source(), "stable const read (source)");
    check(cfg.config_error_count() == cfg.config_error_count(), "stable const read (error)");
    check(cfg.eval_eligible() == cfg.eval_eligible(), "stable const read (eligible)");
}

// ---- S6 four-point knob resolvers (owner 2nd review finding 8): the mandated
// two-arm (unset / value) semantics for every atlas controller knob, plus the
// fail-closed garbage arm. Pure-function resolvers, no process-env games.
void knob_resolvers_two_arm_semantics() {
    // resolve_int_knob: unset keeps the fallback (the per-map default)...
    check(atlas::resolve_int_knob(nullptr, 32, 0) == 32,
          "int knob: UNSET resolves to the per-map fallback");
    check(atlas::resolve_int_knob("", 32, 0) == 32,
          "int knob: empty resolves to the fallback");
    // ...a value arm overrides...
    check(atlas::resolve_int_knob("16", 32, 0) == 16,
          "int knob: VALUE arm overrides the fallback");
    check(atlas::resolve_int_knob("0", 24, 0) == 0,
          "int knob: 0 is a valid value (disables the stall release)");
    // ...and garbage / below-minimum fails closed to the fallback.
    check(atlas::resolve_int_knob("banana", 32, 0) == 32,
          "int knob: garbage fails closed to the fallback");
    check(atlas::resolve_int_knob("12x", 32, 0) == 32,
          "int knob: trailing garbage fails closed");
    check(atlas::resolve_int_knob("-3", 32, 0) == 32,
          "int knob: below-minimum fails closed");
    check(atlas::resolve_int_knob("0", 1, 1) == 1,
          "int knob: horizon minimum 1 rejects 0");

    // resolve_onoff_knob: unset keeps the per-map resolution, on/off override.
    check(atlas::resolve_onoff_knob(nullptr, true) == true &&
              atlas::resolve_onoff_knob(nullptr, false) == false,
          "onoff knob: UNSET keeps the per-map resolution");
    check(atlas::resolve_onoff_knob("on", false) == true &&
              atlas::resolve_onoff_knob("1", false) == true,
          "onoff knob: on/1 forces ON");
    check(atlas::resolve_onoff_knob("off", true) == false &&
              atlas::resolve_onoff_knob("0", true) == false,
          "onoff knob: off/0 forces OFF");
    check(atlas::resolve_onoff_knob("maybe", true) == true,
          "onoff knob: garbage keeps the fallback");
}

}  // namespace

int main() {
    unset_resolves_to_owner_pinned();
    explicit_valid_is_dev_override_not_eligible();
    sanctioned_source_stays_distinct_and_eligible();
    invalid_fails_closed_with_one_error();
    unresolved_require_exact_throws();
    pure_resolver_matches_gate_semantics();
    verifier_tokens_are_a_subset_of_the_banner();
    config_is_immutable_after_resolve();
    knob_resolvers_two_arm_semantics();
    std::printf("config_gate: OK (%d checks)\n", g_checks);
    return 0;
}

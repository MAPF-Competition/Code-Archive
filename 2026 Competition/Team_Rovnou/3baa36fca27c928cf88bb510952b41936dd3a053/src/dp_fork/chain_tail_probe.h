#pragma once
// ============================================================================
// src/dp_fork/chain_tail_probe.h -- ORZ CHAIN-TAIL COUNTERFACTUAL (probe only)
//
// THE MISPRICING. The scheduler prices a task as
//     cost = apply_task_age(pickup + chain_tail + pickup_bias)
// The PICKUP leg already goes through fast_dist -> ALT on large maps. The CHAIN
// TAIL does not: both tail sites fall back to Manhattan whenever g_precomputed
// is false, and on the big maps it is false for the WHOLE run -- the BFS warm-up
// needs walkable^2 * ~48B and is skipped against the 2048MB budget
// (scheduler_policy.h warmup_covers_all). Hidden orz is 5.4 errands/task at a
// route/Manhattan ratio of 4.4x, and orz is the weakest map in the fleet (.202).
//
// WHY THAT IS NOT YET A REASON TO BUILD THE KERNEL. A wrong currency can only
// change an assignment if it is DIFFERENTIALLY wrong across the candidate set.
// A tail error that is uniform -- even a 4.4x one -- shifts every candidate by
// the same amount and the argmin is untouched (the row-potential law that
// already killed the frozen-agent penalty, sched_extras precedent). The 4.4x
// ratio is therefore a measurement of the CURRENCY, not of the DECISION. And
// the counter-evidence is heavy: orz deadhead is only 5.5% of active ticks, and
// ALT_K / all-pairs / mincost / pickup-cost-shape all measured NULL or worse.
//
// SO THIS HEADER DECIDES, IT DOES NOT STEER. It reports, per assignment, the
// chain cost under both currencies, the regret paid in the TRUE currency, and
// whether the ARGMIN CHANGES. If argmin rarely changes, the portal-distance
// kernel is dead and this node says KILL. Nothing here touches a schedule.
//
// ============================================================================
// WHY A KILL FROM THIS NODE IS EXPENSIVE, AND WHAT GUARDS IT
//
// This node's output is a KILL on a kernel that cannot be revisited cheaply. A
// probe that never ran produces the SAME READING as a probe that ran and found
// nothing: "argmin never moved". Three defects made that false KILL reachable,
// and all three are now structural, not advisory:
//
//   D1 SILENCE IS NOT A PASS. change_rate_pct() used to return 0.0 when
//      decisions == 0, and verdict_trustworthy() checked only engage_mismatch,
//      which is trivially 0 in a Summary that observed nothing. A never-ran
//      probe therefore printed "change_rate=0% trustworthy=yes" -- literally
//      the KILL. Now: the rate is std::optional and is nullopt at zero
//      decisions (the emitter prints "n/a"), and trustworthiness requires a
//      NAMED sample floor (kMinDecisions).
//
//   D2 AN ENGAGEMENT CHECK THAT NEVER RAN IS NOT A PASSING ENGAGEMENT CHECK.
//      note_engagement() used to be a free function uncoupled from observe(),
//      so engage_mismatch == 0 was ambiguous between "checked 1000x, all
//      matched" and "never checked once". The check now lives INSIDE observe()
//      and cannot be skipped, engage_checks counts that it ran, and
//      engage_checks == decisions is a trustworthiness requirement.
//
//   D3 A VERDICT THAT CANNOT NAME ITS SITE IS NOT A VERDICT. There are TWO
//      structurally identical, MUTUALLY EXCLUSIVE decision sites in
//      TaskScheduler.cpp: the BATCH path (taken when free_agents.size() > 100,
//      and it RETURNS) and the NORMAL path. orz teamSize is 1800-6500 and every
//      agent is free at t=0, so on the exact map this node targets the BATCH
//      site is the live one -- a probe wired only to the NORMAL path measures
//      ZERO on orz and, before D1, called that a KILL. Every decision now
//      carries its Site, and the verdict must account for every decision the
//      ENGINE says each site made.
//
// THE ENGAGEMENT RECEIPT IS ENGINE-SIDE, NOT SELF-REPORTED. A counter this
// header increments inside its own accounting proves only that the probe ran;
// it cannot witness its own effect. So the two receipts are both quantities the
// SCHEDULER owns:
//   * note_site_decision() -- the DENOMINATOR. The owner wires it at the
//     assignment point of each site, OUTSIDE the probe's own bookkeeping, so
//     `made` counts decisions the probe failed to see. observe() must never
//     touch made_at: a numerator that writes its own denominator is the exact
//     self-certifying instrument this repair exists to remove.
//   * the shipped task_id -- observe() compares the probe's cheap argmin
//     against the task the scheduler ACTUALLY ASSIGNED. That is the downstream
//     observable that MOVED, not a restatement of the probe's own arithmetic.
//
// FIDELITY (these are what make the verdict trustworthy):
//   * argmin is strict '<', first-wins in scan order -- exactly the shipped
//     rule. A '<=' would invent phantom changes on ties and fabricate the case
//     for a kernel.
//   * priced() reproduces apply_task_age's subtract-then-CLAMP-AT-ZERO
//     (sched_extras.h). The clamp can collapse candidates to a tie and MASK
//     tail regret; a model without it over-reports.
//   * The TOP_K candidate prefilter ranks by Manhattan PICKUP only, so the
//     candidate SET is currency-invariant and the counterfactual is clean: only
//     the ranking WITHIN a fixed set can move.
//   * The pickup term is currency-INVARIANT (fast_dist in both arms) and is
//     carried as `invariant` rather than dropped: it does not cancel across
//     candidates, and it dilutes the tail delta, so dropping it would inflate
//     the change rate.
//
// The core is PURE: fabricated distance functions, no SharedEnvironment.
// DEFAULT-OFF behind a cached LORR_CHAIN_TAIL tri-state gate; OFF is one cached
// branch, zero allocation, zero getenv on any hot path.
// ============================================================================

#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <optional>

namespace DPFork {
namespace ChainTail {

// --- gate ------------------------------------------------------------------
// (copies the src/dp_fork/op5_gate.h:56-78 idiom verbatim in shape)

// Per-map default. 0 = OFF everywhere: this is a diagnostic probe and must
// never be on in a scored run.
inline int& map_default() {
    static int v = 0;
    return v;
}

// PURE, UNCACHED tri-state parse of a LORR_CHAIN_TAIL-shaped string:
//   nullptr/empty/garbage -> 0 (unset / fall through to map default)
//   "on" / "1"            -> +1 (force ON)
//   "off" / "0"           -> -1 (force OFF)
// Uncached so tests can exercise every arm in one process; the cached
// env_override() below delegates to it exactly once.
inline int parse_tristate(const char* p) {
    if (p == nullptr || *p == '\0') return 0;
    if (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0) return 1;
    if (std::strcmp(p, "off") == 0 || std::strcmp(p, "0") == 0) return -1;
    return 0;
}

// PURE resolution: env override wins, else the per-map default.
inline bool resolve(int env_tri, int map_def) {
    return env_tri != 0 ? (env_tri > 0) : map_def > 0;
}

// LORR_CHAIN_TAIL three-state env override, read ONCE (static).
inline int env_override() {
    static const int v = parse_tristate(std::getenv("LORR_CHAIN_TAIL"));
    return v;
}

// THE single gate: env override wins, else the per-map default.
inline bool enabled() { return resolve(env_override(), map_default()); }

// Banner token for the [Knobs] line (the onoff() idiom). Prints the EFFECTIVE
// state so verify_knobs.py can assert engagement. Shape: \w+=\S+ .
// --- THE INTERVENTION (LORR_CHAIN_TAIL_EXACT, default OFF) ------------------
//
// The probe above answers "would the argmin move?" (orz: 44.2% of assignments,
// 1224 decisions, engage_mismatch=0, both sites at 100%). That is NECESSARY and
// NOT SUFFICIENT: a changed argmin is not a better one. Distance-optimal
// assignment has previously clustered agents and ANTI-correlated with
// throughput, so the only thing that settles this is a paired throughput A/B.
//
// This knob prices the errand chain tail with fast_dist (ALT on the large maps)
// instead of manhattan(). It is the intervention the counterfactual licenses --
// nothing more. Separate gate from the probe on purpose: the measurement and
// the treatment must be independently switchable, or an A/B cannot attribute.
// Per-map default for the intervention, set once at scheduler initialize from
// the map signature (the repo's map_default() idiom). PINNED ON for orz:
// ab_bench 8 seeds, +104.12 tasks = +9.02%, 95% CI [+86.50,+121.75], sign
// p=0.0078, 8/8, engagement 16/16, zero schedule/planner errors.
inline int& exact_map_default() {
    static int v = 0;
    return v;
}

// Three-state, so the pin stays explorable: env wins in BOTH directions
// (HARNESS_PLAN 3.9 (ii) -- a pinned knob a later A/B cannot switch off is a
// knob nobody can re-measure).
inline int exact_env_override() {
    static const int v = parse_tristate(std::getenv("LORR_CHAIN_TAIL_EXACT"));
    return v;
}

inline bool exact_enabled() {
    return resolve(exact_env_override(), exact_map_default());
}

inline const char* exact_banner_token() {
    return exact_enabled() ? "chain_tail_exact=on" : "chain_tail_exact=off";
}

inline const char* banner_token() {
    return enabled() ? "chain_tail=on" : "chain_tail=off";
}

// --- decision sites --------------------------------------------------------

// The scheduler has TWO mutually exclusive assignment sites, and they are
// selected by fleet size: the BATCH path runs when free_agents.size() > 100 and
// RETURNS, so the NORMAL path is unreachable in that tick. orz (teamSize
// 1800-6500, all agents free at t=0) therefore assigns through kBatch. A probe
// wired to only one site sees zero decisions on maps that use the other, so
// every decision must name where it came from.
enum class Site { kBatch = 0, kNormal = 1 };
constexpr int kNumSites = 2;

inline int site_index(Site s) { return static_cast<int>(s); }

inline const char* site_name(Site s) {
    return s == Site::kBatch ? "batch" : "normal";
}

// --- pure core -------------------------------------------------------------

// One candidate task, priced in both currencies.
//
// `invariant` is everything the two arms share: the pickup leg (fast_dist/ALT
// in BOTH arms) plus pickup_bias. It differs per candidate, so it does NOT
// cancel -- it is the term that dilutes a tail delta into irrelevance.
struct CandidateCost {
    int task_id = -1;
    long long invariant = 0;    // pickup + bias: same under both currencies
    long long tail_cheap = 0;   // chain tail priced in Manhattan (shipped)
    long long tail_oracle = 0;  // chain tail priced exactly (ALT / BFS truth)
    long long discount = 0;     // task-age discount, subtracted post-sum
};

// Mirrors SchedExtras::apply_task_age: subtract the age discount, then clamp at
// zero. The clamp is load-bearing -- see t8.
inline long long priced(long long invariant, long long tail, long long discount) {
    const long long adjusted = invariant + tail - discount;
    return adjusted < 0 ? 0 : adjusted;
}

// Which currency to price a candidate in.
enum class Currency { kCheap, kOracle };

inline long long cost_of(const CandidateCost& c, Currency cur) {
    return priced(c.invariant,
                  cur == Currency::kCheap ? c.tail_cheap : c.tail_oracle,
                  c.discount);
}

// argmin over the candidate set, strict '<' and first-wins in scan order --
// byte-for-byte the shipped rule. Returns -1 for an empty set. Do NOT relax to
// '<=': ties are common once the age discount saturates, and '<=' would report
// them as argmin changes.
inline int argmin_of(const CandidateCost* c, std::size_t n, Currency cur) {
    int best = -1;
    long long best_cost = 0;
    for (std::size_t i = 0; i < n; ++i) {
        const long long cost = cost_of(c[i], cur);
        if (best < 0 || cost < best_cost) {
            best_cost = cost;
            best = static_cast<int>(i);
        }
    }
    return best;
}

// The per-assignment counterfactual.
struct Verdict {
    int n_candidates = 0;
    int cheap_pick = -1;   // index the SHIPPED (Manhattan-tail) code takes
    int oracle_pick = -1;  // index an exact-tail code would take
    // The TASK IDs behind those indices. cheap_pick_task_id is what the probe
    // PREDICTS the scheduler assigned; observe() checks it against what the
    // scheduler actually did assign. That comparison is the engagement receipt,
    // so the id has to survive out of evaluate() -- an index into a candidate
    // array the Summary never sees would not.
    int cheap_pick_task_id = -1;
    int oracle_pick_task_id = -1;
    bool argmin_changed = false;
    // Regret is paid in the TRUE currency: the oracle-priced cost of the pick
    // we actually take, minus the oracle-priced cost of the best pick. It is
    // >= 0 by construction (oracle_pick is the argmin under that currency) and
    // is exactly 0 when the argmin does not change. THIS is the number the
    // kernel would have to buy back.
    long long regret = 0;
    // How badly the taken pick's own tail was mispriced. Large values here with
    // regret == 0 are the signature of a uniform error -> KILL.
    long long tail_delta_at_cheap_pick = 0;
};

inline Verdict evaluate(const CandidateCost* c, std::size_t n) {
    Verdict v;
    v.n_candidates = static_cast<int>(n);
    if (c == nullptr || n == 0) return v;

    v.cheap_pick = argmin_of(c, n, Currency::kCheap);
    v.oracle_pick = argmin_of(c, n, Currency::kOracle);
    v.cheap_pick_task_id = c[v.cheap_pick].task_id;
    v.oracle_pick_task_id = c[v.oracle_pick].task_id;
    v.argmin_changed = (v.cheap_pick != v.oracle_pick);
    v.tail_delta_at_cheap_pick =
        c[v.cheap_pick].tail_oracle - c[v.cheap_pick].tail_cheap;
    v.regret = cost_of(c[v.cheap_pick], Currency::kOracle) -
               cost_of(c[v.oracle_pick], Currency::kOracle);
    return v;
}

// Sum a task's errand-chain TAIL under two currencies in one pass, mirroring
// the shipped loop shape (`for w = 1..n-1: cost += leg(locs[w-1], locs[w])`).
//
// The PICKUP leg (agent -> locations[0]) is deliberately NOT summed here:
// production prices it with fast_dist in BOTH arms, so it belongs in
// CandidateCost::invariant. Templated on the leg callables so the core stays
// zero-allocation and is testable with fabricated distances.
template <class CheapLegFn, class OracleLegFn>
inline void chain_tail_costs(const int* locs, std::size_t n_locs,
                             CheapLegFn cheap_leg, OracleLegFn oracle_leg,
                             long long& tail_cheap, long long& tail_oracle) {
    tail_cheap = 0;
    tail_oracle = 0;
    if (locs == nullptr || n_locs < 2) return;  // no tail to reprice
    for (std::size_t w = 1; w < n_locs; ++w) {
        tail_cheap += cheap_leg(locs[w - 1], locs[w]);
        tail_oracle += oracle_leg(locs[w - 1], locs[w]);
    }
}

// --- verdict accumulation --------------------------------------------------

// Cap on summary emits, so an accidental ship cannot spam the eval log.
constexpr int kMaxEmits = 8;

// NAMED MINIMUM-SAMPLE FLOOR. Below this many probed decisions the change rate
// is arithmetic, not evidence, and the verdict is VOID rather than KILL.
//
// Calibration: this probe fires once per ASSIGNMENT. orz runs teamSize
// 1800-6500 with every agent free at t=0, so the first batch tick alone offers
// ~1800+ decisions and a correctly wired run clears this floor before tick 1.
// The floor therefore costs a healthy run nothing and only ever catches the
// failure it is aimed at: a probe that barely engaged reporting a KILL. It is
// deliberately far above any tie-noise scale -- at 1000 decisions a single
// argmin change is 0.1%, finer than any bar this verdict would be read against.
constexpr long long kMinDecisions = 1000;

struct Summary {
    long long decisions = 0;    // assignments probed
    long long changed = 0;      // ... where the argmin moved
    long long regret_sum = 0;   // total true-currency regret
    long long regret_max = 0;   // worst single assignment
    long long tail_delta_sum = 0;
    // Times the engagement check RAN. Without this, engage_mismatch == 0 is
    // ambiguous between "checked every decision, all matched" and "never
    // checked" -- the second reads as a clean verdict and is a false KILL.
    // observe() bumps this in lockstep with `decisions`; the invariant
    // engage_checks == decisions is enforced by verdict_void_reason().
    long long engage_checks = 0;
    // Times the probe's cheap argmin did NOT match the task the scheduler
    // actually assigned. See observe(): a live counter, NOT an assert.
    long long engage_mismatch = 0;
    // Decisions where the ORACLE tail actually disagreed with the Manhattan
    // tail. This is the probe's check on its own SECOND ARM, and it is not
    // paranoia: the natural oracle leg is fast_dist(), which returns the ALT
    // bound ONLY when DistOracle::enabled() && alt_queries_enabled(), and
    // otherwise falls through to get_h() -- which on a large map IS Manhattan
    // (utils.cpp is_large_map). Wire the oracle leg with ALT switched off and
    // both arms become the same function: every argmin agrees, every delta is
    // zero, and the probe reports a fully engaged, fully covered, perfectly
    // trustworthy 0% change rate. That is the false KILL again, one level up
    // from D1 -- a comparison against yourself, reported as a finding.
    long long oracle_differed = 0;
    // NUMERATOR, per site: decisions the probe actually observed.
    long long observed_at[kNumSites] = {0, 0};
    // DENOMINATOR, per site: decisions the ENGINE says the site made. Written
    // ONLY by note_site_decision() from the scheduler's own assignment point --
    // never by observe(). This is the one number that can witness the probe's
    // own absence, so the probe must not be allowed to author it.
    long long made_at[kNumSites] = {0, 0};
    int emits = 0;

    // ENGINE-SIDE DENOMINATOR. The owner wires this at the assignment point of
    // BOTH decision sites, outside the probe's own accounting, so that a site
    // the probe never observes still shows up as made > observed and voids the
    // verdict instead of silently shrinking it.
    void note_site_decision(Site s) { made_at[site_index(s)]++; }

    // THE single entry point for a probed decision. The engagement check is
    // INSIDE it and cannot be skipped: that is what makes engage_mismatch == 0
    // mean "checked and matched" rather than "never looked".
    //
    // `shipped_task_id` is the task the SCHEDULER ASSIGNED -- the downstream
    // quantity that moved, not a restatement of the probe's own arithmetic. If
    // the probe's cheap arm does not predict it, the probe is not modelling
    // production and every number here is void.
    //
    // Deliberately NOT assert(): production TUs compile with -DNDEBUG
    // (CMakeLists.txt defaults CMAKE_BUILD_TYPE=RELEASE, the Makefile passes
    // Release) -- which is precisely why every test target in CMakeLists.txt
    // carries an explicit -UNDEBUG. An assert() placed in src/TaskScheduler.cpp
    // is STRIPPED at build time and proves NOTHING, the silently-inert failure
    // this campaign keeps paying for. A counter survives NDEBUG, and it reports
    // rather than aborting a run.
    //
    // Non-zero mismatch also means the g_precomputed PREMISE may be void (the
    // warm-up covered the map, so production priced the tail with fast_dist and
    // the mispricing under study does not exist).
    void observe(const Verdict& v, Site site, int shipped_task_id) {
        if (v.n_candidates == 0) return;
        decisions++;
        observed_at[site_index(site)]++;
        engage_checks++;
        if (v.cheap_pick_task_id != shipped_task_id) engage_mismatch++;
        if (v.tail_delta_at_cheap_pick != 0) oracle_differed++;
        if (v.argmin_changed) changed++;
        regret_sum += v.regret;
        if (v.regret > regret_max) regret_max = v.regret;
        tail_delta_sum += v.tail_delta_at_cheap_pick;
    }

    // True at most kMaxEmits times, ever.
    bool should_emit() {
        if (emits >= kMaxEmits) return false;
        emits++;
        return true;
    }
};

// Every decision the engine reported at a site was also observed by the probe,
// at every site, and at least one site actually ran. An unwired-but-live site
// shows up here as made > observed -> the verdict cannot claim coverage.
inline bool site_coverage_complete(const Summary& s) {
    long long made_total = 0;
    for (int i = 0; i < kNumSites; ++i) {
        if (s.observed_at[i] != s.made_at[i]) return false;
        made_total += s.made_at[i];
    }
    return made_total > 0;
}

// Share of a site's engine-reported decisions that the probe observed.
// UNREADABLE (nullopt) when the engine reported no decisions at that site --
// "0 of 0" is not 100% coverage, it is no information.
inline std::optional<double> coverage_share_pct(const Summary& s, Site site) {
    const int i = site_index(site);
    if (s.made_at[i] <= 0) return std::nullopt;
    return 100.0 * static_cast<double>(s.observed_at[i]) /
           static_cast<double>(s.made_at[i]);
}

// WHY the verdict may not be read, or "" if it may. Single source of truth:
// verdict_trustworthy() is defined as "no reason not to", so the two can never
// drift apart, and the emitter can PRINT the reason instead of a bare "NO".
//
// A KILL from this node is unrecoverable in practice, so every clause below is
// a distinct way of reading nothing as if it were evidence.
inline const char* verdict_void_reason(const Summary& s) {
    // D1: the probe never ran. This is the false KILL this node exists to
    // avoid: zero decisions is silence, and silence is not "argmin never moved".
    if (s.decisions <= 0) return "never-ran: probe observed zero decisions";
    // D1: it ran, but not enough to distinguish a rate from a rounding error.
    if (s.decisions < kMinDecisions) return "under-sampled: decisions < kMinDecisions";
    // D2: engagement was never checked on some decision, so a clean
    // engage_mismatch proves nothing about those decisions.
    if (s.engage_checks != s.decisions)
        return "engagement-uncoupled: engage_checks != decisions";
    // The probe does not reproduce the shipped pick -> it is not modelling
    // production, and a low change rate means "the probe is broken", NOT "the
    // kernel is dead" -- the difference between a KILL and a FALSE KILL.
    if (s.engage_mismatch != 0)
        return "engage-mismatch: probe does not reproduce the shipped pick";
    // The second arm never disagreed with the first, across every probed
    // decision. On orz -- 5.4 errands/task at a 4.4x route/Manhattan ratio --
    // that is not a finding, it is a broken oracle leg (ALT off -> fast_dist
    // degrades to get_h -> Manhattan). The probe compared Manhattan to itself,
    // and 0% change is the arithmetic guarantee of doing so, not evidence.
    if (s.oracle_differed == 0)
        return "degenerate-oracle: oracle tail never differed from cheap tail";
    // D3: a decision site the engine used but the probe never saw. On orz that
    // is the BATCH path, i.e. the whole map.
    if (!site_coverage_complete(s))
        return "site-coverage-incomplete: a live decision site went unprobed";
    return "";
}

// A verdict may only be READ if nothing above disqualifies it.
inline bool verdict_trustworthy(const Summary& s) {
    return verdict_void_reason(s)[0] == '\0';
}

// THE VERDICT NUMBER. Share of probed assignments whose argmin the exact tail
// would have moved. Near zero => the chain-tail currency is a bookkeeping
// error, not a throughput lever => the portal-distance kernel is dead.
//
// UNREADABLE (nullopt) at zero decisions. It must never be 0.0 there: 0.0 is
// indistinguishable from "measured thousands of assignments, the argmin never
// moved", which is exactly the KILL. Silence is not a pass.
inline std::optional<double> change_rate_pct(const Summary& s) {
    if (s.decisions <= 0) return std::nullopt;
    return 100.0 * static_cast<double>(s.changed) /
           static_cast<double>(s.decisions);
}

// Mean true-currency regret per probed assignment. Same rule as
// change_rate_pct: nothing observed => nothing to report, not "no regret".
inline std::optional<double> mean_regret(const Summary& s) {
    if (s.decisions <= 0) return std::nullopt;
    return static_cast<double>(s.regret_sum) / static_cast<double>(s.decisions);
}

// Print an optional metric, or "n/a" when it observed nothing. The emitter must
// never turn an absent measurement into a number a reader can act on.
inline void print_metric(std::ostream& os, const std::optional<double>& v) {
    if (v.has_value()) os << *v;
    else os << "n/a";
}

// THE ARTEFACT A HUMAN ACTUALLY READS. Split out from the gate so it can be
// tested directly: enabled() caches its env read on first call (by design), so
// a test process cannot arm the gate after any other test has touched it. The
// line's content is the thing that has to be right -- it is what a KILL would
// be argued from -- so it must not be reachable only through a one-shot gate.
inline void format_summary(std::ostream& os, const Summary& s, const char* tag) {
    const bool ok = verdict_trustworthy(s);
    os << "[CHAIN_TAIL] " << (tag == nullptr ? "-" : tag)
       << " decisions=" << s.decisions
       << " argmin_changed=" << s.changed
       << " change_rate=";
    print_metric(os, change_rate_pct(s));
    if (change_rate_pct(s).has_value()) os << "%";
    os << " regret_sum=" << s.regret_sum
       << " regret_mean=";
    print_metric(os, mean_regret(s));
    os << " regret_max=" << s.regret_max
       << " tail_delta_sum=" << s.tail_delta_sum
       << " engage_checks=" << s.engage_checks
       << " engage_mismatch=" << s.engage_mismatch
       << " oracle_differed=" << s.oracle_differed;
    // Coverage per site: observed/made, and the share, so the verdict states
    // which of the two mutually exclusive sites it actually speaks for.
    for (int i = 0; i < kNumSites; ++i) {
        const Site site = static_cast<Site>(i);
        os << " " << site_name(site) << "=" << s.observed_at[i] << "/"
           << s.made_at[i] << "(";
        print_metric(os, coverage_share_pct(s, site));
        os << ")";
    }
    // VOID carries its reason: a reader must never have to guess whether "no"
    // meant "the kernel is dead" or "this instrument saw nothing".
    os << " verdict=" << (ok ? "READABLE" : "VOID");
    if (!ok) os << " void_reason=\"" << verdict_void_reason(s) << "\"";
    os << std::endl;
}

// OFF-silent, capped diagnostic line. Emits nothing at all unless the gate is
// on, so the shipped path pays one cached branch.
inline void emit_summary(Summary& s, const char* tag) {
    if (!enabled()) return;
    if (!s.should_emit()) return;
    format_summary(std::cerr, s, tag);
}

}  // namespace ChainTail
}  // namespace DPFork

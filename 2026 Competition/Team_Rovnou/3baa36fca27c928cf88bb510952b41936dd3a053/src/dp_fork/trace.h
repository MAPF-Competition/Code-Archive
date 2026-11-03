#pragma once

// Agent-microscope [TRACE] rails (docs/MICROSCOPE_PLAN.md §2), env-gated
// default-OFF. This header holds the PURE seams (gating, wait taxonomy, blocker
// chain, JSONL emit) so they run in one test binary; planner/pibt emission hooks
// (T0.3) live at the call sites. The OFF path touches no RNG and takes no
// decision branch, so a trace-disabled run is byte-identical to the shipped one.

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <mutex>
#include <ostream>
#include <string>
#include <vector>

namespace DPFork::Trace {

// Exclusive per-(agent,tick) wait-attribution taxonomy (§2.3). FORWARD covers a
// progressing tick so the fleet ledger (§4) sums to total ticks.
enum class WaitCode {
    FORWARD,
    PARKED,
    IDLE,
    DLY_SELF,
    EXEC_STOP,
    HEADON,
    DLY_AMP,
    QUEUE,
    ROT,
    DEADHEAD,
    WAIT_PLAN,   // planner scheduled a hold (action=W): NOT productive motion.
};

// Keep in sync with the enum: sizes the fleet-ledger counters. The assert makes
// "add an enum value, forget to bump the count" a compile error, not a silent
// out-of-bounds ledger write (WAIT_PLAN is the last enumerator).
inline constexpr int kWaitCodeCount = 11;
static_assert(static_cast<int>(WaitCode::WAIT_PLAN) + 1 == kWaitCodeCount,
              "kWaitCodeCount must equal the number of WaitCode enumerators");

// Stable string used by the JSONL emit and the fleet ledger columns.
inline const char* wait_code_name(WaitCode c) {
    switch (c) {
        case WaitCode::FORWARD:   return "FORWARD";
        case WaitCode::PARKED:    return "PARKED";
        case WaitCode::IDLE:      return "IDLE";
        case WaitCode::DLY_SELF:  return "DLY-SELF";
        case WaitCode::EXEC_STOP: return "EXEC-STOP";
        case WaitCode::HEADON:    return "HEADON";
        case WaitCode::DLY_AMP:   return "DLY-AMP";
        case WaitCode::QUEUE:     return "QUEUE";
        case WaitCode::ROT:       return "ROT";
        case WaitCode::DEADHEAD:  return "DEADHEAD";
        case WaitCode::WAIT_PLAN: return "WAIT-PLAN";
    }
    return "?";
}

// Per-(agent,tick) features feeding the classifier; computed at the call sites.
struct WaitFeatures {
    bool progressed = false;
    bool parked = false;      // cap-parked: not scheduler starvation
    bool no_task = false;
    bool self_delayed = false;
    bool exec_stopped = false;
    bool head_on_loser = false;
    bool blocked_by_delayed = false;
    bool in_queue = false;
    bool rotating = false;
    bool detour = false;
    bool planned_wait = false;  // planner chose action=W (a deliberate hold)
};

// Exclusive classifier: a fixed priority so every (agent,tick) maps to exactly
// one code. Order encodes attribution precedence — an exogenous freeze or a
// no-task idle is not "congestion"; a head-on loser is not merely "queued".
// A planned hold (action=W) is a LOSS, not FORWARD: it is the system's largest
// loss channel (5-arm ablation W=61%), so it must never fall through to FORWARD.
inline WaitCode classify_wait(const WaitFeatures& f) {
    if (f.parked)             return WaitCode::PARKED;
    if (f.no_task)            return WaitCode::IDLE;
    if (f.self_delayed)       return WaitCode::DLY_SELF;
    if (f.exec_stopped)       return WaitCode::EXEC_STOP;
    if (f.head_on_loser)      return WaitCode::HEADON;
    if (f.blocked_by_delayed) return WaitCode::DLY_AMP;
    if (f.in_queue)           return WaitCode::QUEUE;
    if (f.rotating)           return WaitCode::ROT;
    if (f.detour)             return WaitCode::DEADHEAD;
    if (f.planned_wait)       return WaitCode::WAIT_PLAN;
    return WaitCode::FORWARD;
}

// Blocker-chain root (§2.2): follow who-blocks-whom to the root cause; a mutual
// block (corridor head-on / deadlock) is reported as a cycle.
struct BlockerRoot {
    int root = -1;
    bool is_cycle = false;
    int depth = 0;
};

// blocker_of[a] = the agent blocking a this tick, or -1 if a is free. Walks with
// a visited set so a cycle terminates instead of looping.
inline BlockerRoot resolve_blocker_root(const std::vector<int>& blocker_of,
                                        int agent) {
    BlockerRoot r;
    const int n = static_cast<int>(blocker_of.size());
    if (agent < 0 || agent >= n) {
        r.root = agent;
        return r;
    }
    std::vector<char> visited(n, 0);
    int cur = agent;
    int depth = 0;
    while (true) {
        if (visited[cur]) {          // returned to a seen node -> mutual block
            r.is_cycle = true;
            r.root = cur;
            break;
        }
        visited[cur] = 1;
        const int nxt = blocker_of[cur];
        if (nxt < 0 || nxt >= n) {    // cur is free (or dangling) -> the root
            r.root = cur;
            break;
        }
        cur = nxt;
        ++depth;
    }
    r.depth = depth;
    return r;
}

// Trace gating config (§2.4 knobs LORR_TRACE_AGENTS/TICKS/OUT/CTX_R).
struct Config {
    bool active = false;
    bool all_agents = false;
    std::vector<int> agents;
    int tick_start = 0;
    int tick_end = -1;  // -1 = open-ended
    int ctx_r = 0;
    std::string out_path;
};

// Parses the LORR_TRACE_* environment once per process. Trace is active when an
// agent set or an output path is given; "auto"/"all" selects the whole fleet.
inline Config config_from_env() {
    Config c;
    const char* agents = std::getenv("LORR_TRACE_AGENTS");
    const char* ticks = std::getenv("LORR_TRACE_TICKS");
    const char* out = std::getenv("LORR_TRACE_OUT");
    const char* ctxr = std::getenv("LORR_TRACE_CTX_R");

    if (agents != nullptr && *agents != '\0') {
        c.active = true;
        const std::string s(agents);
        if (s == "auto" || s == "all") {
            c.all_agents = true;
        } else {
            std::size_t i = 0;
            while (i < s.size()) {
                std::size_t j = s.find(',', i);
                if (j == std::string::npos) j = s.size();
                const std::string tok = s.substr(i, j - i);
                if (!tok.empty()) c.agents.push_back(std::atoi(tok.c_str()));
                i = j + 1;
            }
        }
    }
    if (out != nullptr && *out != '\0') {
        c.active = true;
        c.out_path = out;
    }
    if (ticks != nullptr && *ticks != '\0') {
        const std::string s(ticks);
        const std::size_t colon = s.find(':');
        if (colon == std::string::npos) {
            c.tick_start = std::atoi(s.c_str());
        } else {
            c.tick_start = std::atoi(s.substr(0, colon).c_str());
            const std::string end = s.substr(colon + 1);
            c.tick_end = end.empty() ? -1 : std::atoi(end.c_str());
        }
    }
    if (ctxr != nullptr && *ctxr != '\0') c.ctx_r = std::atoi(ctxr);
    return c;
}

// Pure gate: is this (agent,tick) selected for tracing? OFF => always false, so
// the emission call sites collapse to a single predicate with no side effects.
inline bool should_trace(const Config& c, int agent, int tick) {
    if (!c.active) return false;
    if (tick < c.tick_start) return false;
    if (c.tick_end >= 0 && tick > c.tick_end) return false;
    if (c.all_agents) return true;
    return std::find(c.agents.begin(), c.agents.end(), agent) != c.agents.end();
}

// Pure iron-guide counterfactual: compare the incumbent guide score and a
// Manhattan fallback score over the SAME PIBT candidate cells.  The ordering
// mirrors the default PIBT comparator: lower score, forward on a score tie,
// then the already-generated deterministic tie value.  Exact full ties keep
// the earlier candidate, matching the stable effect of the incumbent list.
struct GuideRankCandidate {
    int location = -1;
    int guide_h = 0;
    int fallback_h = 0;
    bool forward = false;
    int tie_breaker = 0;
};

struct GuideCounterfactual {
    int guide_best_loc = -1;
    int fallback_best_loc = -1;
    bool argmin_changed = false;
};

inline bool guide_rank_less(const GuideRankCandidate& lhs,
                            const GuideRankCandidate& rhs,
                            bool use_fallback) {
    const int lhs_h = use_fallback ? lhs.fallback_h : lhs.guide_h;
    const int rhs_h = use_fallback ? rhs.fallback_h : rhs.guide_h;
    if (lhs_h != rhs_h) return lhs_h < rhs_h;
    if (lhs.forward != rhs.forward) return lhs.forward;
    return lhs.tie_breaker < rhs.tie_breaker;
}

inline int guide_best_location(const std::vector<GuideRankCandidate>& cands,
                               bool use_fallback) {
    if (cands.empty()) return -1;
    std::size_t best = 0;
    for (std::size_t i = 1; i < cands.size(); ++i) {
        if (guide_rank_less(cands[i], cands[best], use_fallback)) best = i;
    }
    return cands[best].location;
}

inline GuideCounterfactual compare_guide_fallback(
        const std::vector<GuideRankCandidate>& cands) {
    const int guide_best = guide_best_location(cands, false);
    const int fallback_best = guide_best_location(cands, true);
    return GuideCounterfactual{
        guide_best,
        fallback_best,
        guide_best >= 0 && fallback_best >= 0 && guide_best != fallback_best};
}

inline std::string guide_counterfactual_data(
        bool guide_valid, const GuideCounterfactual& result) {
    return "\"guide_valid\":" + std::to_string(guide_valid ? 1 : 0) +
           ",\"guide_best_loc\":" + std::to_string(result.guide_best_loc) +
           ",\"fallback_best_loc\":" +
               std::to_string(result.fallback_best_loc) +
           ",\"argmin_changed\":" +
               std::to_string(result.argmin_changed ? 1 : 0);
}

inline bool enabled() { return config_from_env().active; }

// [TRACE] exec-layer data fragment (ExecProbe::trace_tick). Extracted as a
// pure function (docs/ANNEAL_EXEC_PLAN.md R-2) so the goal field the
// oracle-calibration harness needs to reconstruct window-completions from a
// recorded run is unit-testable without a SharedEnvironment fixture. goal is
// the current errand cell; staged_action is the executor queue front. Each is
// -1 when absent.
inline std::string exec_layer_data(int x, int y, int ori, int cmd, int indelay,
                                   int counter, int goal,
                                   int staged_action = -1) {
    return "\"x\":" + std::to_string(x) +
           ",\"y\":" + std::to_string(y) +
           ",\"ori\":" + std::to_string(ori) +
           ",\"cmd\":" + std::to_string(cmd) +
           ",\"indelay\":" + std::to_string(indelay) +
           ",\"counter\":" + std::to_string(counter) +
           ",\"goal\":" + std::to_string(goal) +
           ",\"act\":" + std::to_string(staged_action);
}

// One JSONL record: {"tick":T,"agent":A,"layer":"L","event":"E","data":{...}}.
// data_json is the pre-formatted object body (may be empty).
inline void emit_event(std::ostream& out, int tick, int agent,
                       const char* layer, const char* event,
                       const std::string& data_json = "") {
    out << "{\"tick\":" << tick
        << ",\"agent\":" << agent
        << ",\"layer\":\"" << layer << "\""
        << ",\"event\":\"" << event << "\""
        << ",\"data\":{" << data_json << "}}\n";
}

// Pure sink helper (unit-tested): emit iff this (agent,tick) is selected.
inline bool record(std::ostream& out, const Config& c, int tick, int agent,
                   const char* layer, const char* event,
                   const std::string& data_json = "") {
    if (!should_trace(c, agent, tick)) return false;
    emit_event(out, tick, agent, layer, event, data_json);
    return true;
}

// --- Process-global sink for hot-path call sites (integration path) ---
// The config is parsed once; the sink opens lazily from LORR_TRACE_OUT (else
// stderr). emit() below returns BEFORE touching either global when tracing is
// off, so a trace-disabled run does no I/O, no allocation, and no RNG read ->
// byte-identical to the shipped binary.
namespace detail {

inline const Config& global_config() {
    static const Config c = config_from_env();
    return c;
}

inline std::ostream& global_sink() {
    static std::ofstream file;
    static std::ostream* const sink = [] () -> std::ostream* {
        const Config& c = global_config();
        if (!c.out_path.empty()) {
            file.open(c.out_path, std::ios::out | std::ios::trunc);
            if (file.is_open()) return &file;
        }
        return &std::cerr;
    }();
    return *sink;
}

// The planner emits from worker threads (parallel guide/restart racing), so the
// sink is serialized to keep JSONL records whole. DEV-only, so lock cost is moot.
inline std::mutex& sink_mutex() {
    static std::mutex m;
    return m;
}

// Fleet wait-attribution ledger (MICROSCOPE_PLAN §4): all-agent x all-tick
// WaitCode counters, dumped once at process exit. Lightweight (no per-event
// JSONL) so it can run fleet-wide.
struct LedgerState {
    long long count[kWaitCodeCount] = {0};  // indexed by WaitCode
    long long total = 0;
    void dump(std::ostream& o) const {
        o << "[LEDGER] total=" << total;
        for (int k = 0; k < kWaitCodeCount; ++k) {
            o << ' ' << wait_code_name(static_cast<WaitCode>(k)) << '='
              << count[k];
        }
        // Loss share = every non-FORWARD tick (FORWARD is productive motion).
        const long long loss = total - count[static_cast<int>(WaitCode::FORWARD)];
        o << " loss=" << loss << " loss_pct="
          << (total > 0 ? (100.0 * static_cast<double>(loss) /
                           static_cast<double>(total))
                        : 0.0)
          << "\n";
        o.flush();
    }
    ~LedgerState() {
        if (total > 0) dump(std::cerr);
    }
};

inline LedgerState& ledger() {
    static LedgerState s;
    return s;
}

}  // namespace detail

// LORR_TRACE_LEDGER=on: accumulate the fleet wait-attribution ledger.
inline bool ledger_enabled() {
    static const bool v = [] {
        const char* p = std::getenv("LORR_TRACE_LEDGER");
        return p != nullptr &&
               (std::strcmp(p, "on") == 0 || std::strcmp(p, "1") == 0);
    }();
    return v;
}

inline void ledger_add(WaitCode c) {
    detail::ledger().count[static_cast<int>(c)] += 1;
    detail::ledger().total += 1;
}

// Emit the cumulative ledger. Called periodically from the executor (the
// static-destructor dump is unreliable — stream teardown order — so the final
// periodic line is the authoritative tally in the run log).
inline void ledger_dump(std::ostream& out) { detail::ledger().dump(out); }

// Cheap gate for call sites that build a data payload: guard the payload
// construction so a trace-disabled run never allocates (active flag is checked
// first, so OFF returns immediately).
inline bool selected(int agent, int tick) {
    return should_trace(detail::global_config(), agent, tick);
}

// Hot-path entry point. Safe to call unconditionally from planner/pibt/exec: it
// is a no-op unless (agent,tick) is selected by the LORR_TRACE_* config.
inline void emit(int tick, int agent, const char* layer, const char* event,
                 const std::string& data_json = "") {
    const Config& c = detail::global_config();
    if (!should_trace(c, agent, tick)) return;
    std::lock_guard<std::mutex> lock(detail::sink_mutex());
    std::ostream& sink = detail::global_sink();
    emit_event(sink, tick, agent, layer, event, data_json);
    sink.flush();  // DEV trace: flush per line so a hard exit leaves no torn record
}

}  // namespace DPFork::Trace

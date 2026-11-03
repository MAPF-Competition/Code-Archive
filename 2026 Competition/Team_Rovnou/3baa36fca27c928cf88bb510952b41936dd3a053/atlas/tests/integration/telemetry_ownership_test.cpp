// N2 TELEMETRY OWNERSHIP -- THE RED TEST. It drives the LITERAL production bridge translation
// unit (integration/framework_bridge_entry.cpp) against a fabricated SharedEnvironment, captures
// every record the bridge prints, and refuses the ways today's telemetry lies about WHO OWNS a
// number and WHAT EPISODE it describes.
//
// ============================ THE DEFECT, IN ONE PARAGRAPH ===================================
// B3 linearised the COMMAND plane (CommandInputs) and the reverse EXECUTION plane (ExecStatus).
// It did not touch the BRIDGE'S OWN telemetry ledgers, and the bridge says so in its own header:
// print_plan_summary() runs on the PLANNER thread and reads counters MAIN writes every tick --
// b.m0 (via format_m0_line), b.starve_origin[], b.starve_opportunity[], b.fleet, and the executor
// wall counters (exec_us_max / exec_us_sum / exec_ticks). The consequence is not theoretical. It is
// the measured mechanism behind 25 committed evidence logs whose conservation identities do not
// close (eq2=0 x3, eq5=0 x21, with a NEGATIVE residue -- none > starved on the same printed line),
// and behind two [ATLAS:M0] lines where sum(_n) != ticks while exclusive=1, because exclusive() is
// evaluated at a SINGLE INSTANT inside the ledger and is the weakest detector in the tree.
//
// ============================ WHAT THIS TEST ASSERTS =========================================
//   A1  NO LINE MIXES TWO OWNERS -- ON ANY RECORD, NOT JUST THE ONE I HAPPENED TO NAME. Every
//       [ATLAS:*] record carries an owner= token; every record's tag is KNOWN to the gate; and every
//       field on it is checked against a FIELD -> OWNER REGISTRY. The first version of this check was
//       hard-coded to tag=="WALL" and four field names, and a reviewer walked a MAIN-owned
//       `exec_ticks=12345` onto the PLANNER's [ATLAS:SCHED] line straight past it. A detector that
//       only sees the defect it was written from is a receipt for that defect, not for the rule. So
//       A1 now (a) checks EVERY record, in EVERY phase, (b) refuses an unregistered field ("a field
//       whose owner nobody declared cannot be checked"), and (c) PROVES it can see a mix by running
//       itself against synthetic mutants -- including that exact one -- and failing if any survives.
//   A2  MAIN-OWNED RECORDS ARE PRINTED BY MAIN. M0 / LEDGER / CUT / STARVE / FLEET are MAIN's
//       counters, so MAIN must emit them. They used to be emitted from print_plan_summary, on the
//       PLANNER thread, on the PLANNER's cadence.
//   A3  THE M0 RECORD A READER GETS COVERS THE WHOLE EPISODE. M0's cadence used to be the PLANNER's
//       ((plan_cycles % 32) == 0), so a 300-window run's last [ATLAS:M0] was taken at window 288 --
//       95.67% of the fleet-episode -- and atlas/tools/sweep.sh:94 greps the EXACT literal
//       `\[ATLAS:M0\]` with `tail -1`. Both facts are measured here and both are printed.
//   A4  THE IDENTITIES ARE EVALUATED BY THE OWNER AT ONE INSTANT. sum(the _n buckets) == ticks on
//       EVERY printed M0 line. The binary does NOT make this check: M0Ledger::exclusive() compares
//       the buckets to total_ INSIDE the ledger, so a torn READ of a perfectly consistent ledger
//       passes it.
//   A5  THE EXIT HOOK PRINTS NOTHING IT DOES NOT OWN -- THE R2 BOUNDARY, AS AN ASSERTION.
//       simulate() does NOT join the planner thread (it launches one on its last iteration and
//       returns), so at exit MAIN stands next to a live planner. Any planner-owned record printed
//       there is read through a data race: TSan measured 33/33/31 per run on maze/room/maze_ra when
//       the hook called print_plan_summary behind a `quiesce.wait()` that cannot work (in_flight()==0
//       means "left" AND "not yet arrived", and the un-joined launch is always the second). So: no
//       owner=planner record in the exit phase, and the hook's own receipt must say planner_records=0.
//       A planner-owned record PRINTED BY MAIN anywhere else must carry join=post -- the token names
//       the framework join that makes it legal, and the exit hook is precisely where there isn't one.
//
// ============================ HOW A RECORD IS ATTRIBUTED TO A THREAD =========================
// A2 needs to know WHICH THREAD printed a line, and stderr does not say. So the EPISODE phase drives
// the two production entries in STRICT HANDOFF -- MAIN runs controller_next_command, then hands the
// floor to a REAL second thread which runs controller_plan, then takes it back -- so at most one
// thread is ever inside the bridge. The test brackets each call with its own [TEST:EMITTER
// thread=...] marker on the SAME stream, and every [ATLAS:*] line between two markers was printed
// by the thread the first marker names. That is an exact attribution, not an inference.
//
// THE HANDOFF IS NOT A WEAKENING, AND HERE IS THE HONEST REASON. A1, A2 and A3 are questions about
// the STRUCTURE of a record -- which function emits it, whose fields are on it, what episode it
// covers -- and structure does not need a race to be wrong. Serialising the calls REMOVES the race
// and the defect survives untouched, which is what makes the failure a receipt rather than a
// coincidence. The RACE itself is not this test's verdict to give: `make -C atlas tsan` gives it,
// and summary_thread_ownership_test is the fixture that drives it.
//
// THE TEAR phase exists anyway, and it is genuinely concurrent (planner free-running against MAIN's
// tick loop at a tight budget -- exactly the shape summary_thread_ownership_test measured at ~9/10
// detection), because A4's tear can only appear in an interleaving. A4 is therefore the one
// PROBABILISTIC check in this file: when it does not fire, this test says SAMPLING MISS out loud and
// does not let that be read as a pass. It runs AFTER the exit hook so it cannot contaminate the
// episode A3 measures.
//
// ============================ WHAT THIS TEST IS NOT ==========================================
// It does not add, assert, or snapshot the PLANNER's final record -- that is R2's, and R2 emits it
// only after a bounded framework quiesce/join. MAIN's own final record IS in scope: main owns those
// counters and main runs the exit hook, so main printing its own counters at exit needs no join and
// no snapshot at all.
//
// It edits nothing under src/ or inc/. It is RED on purpose.
#include <unistd.h>  // dup, dup2, close, STDERR_FILENO

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <list>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "Plan.h"       // PRISTINE (vendored v3.1.0; single ActionModel.h)
#include "SharedEnv.h"  // PRISTINE (pristine inc is first on the include path)
#include "ProfTimer.h"  // LorrProf::log_process_summary -- fires the bridge's only exit hook

#include "integration/framework_bridge_entry.h"
#include "telemetry/trace_gate.h"  // the DEFAULT-OFF dev trace: A1 must drive it to check it

// ---- no-op Logger sink (I/O double). The pristine TaskManager is on this test's link line (the
// rule is cloned from literal_bridge_identity) and it pulls Logger in. The SUT is the bridge's
// telemetry, not the log sink.
Logger::Logger(std::string, int) {}
void Logger::log_info(std::string) {}
void Logger::log_info(std::string, int) {}
void Logger::log_fatal(std::string) {}
void Logger::log_fatal(std::string, int) {}
void Logger::log_warning(std::string) {}
void Logger::log_warning(std::string, int) {}
void Logger::flush() {}

using atlas::integration::controller_initialize;
using atlas::integration::controller_next_command;
using atlas::integration::controller_plan;
using atlas::integration::controller_process_new_plan;
using atlas::integration::controller_schedule;

namespace {

constexpr int kRows = 4;
constexpr int kCols = 16;
constexpr int kAgents = 8;

// 300 ticks, ONE planning window per tick -- THE SHAPE OF THE COMMITTED EVIDENCE. The heartbeat
// gate in controller_plan is `(plan_cycles % 32) == 0`, so the last heartbeat of a 300-window run
// lands at window 288 and the run's last 12 windows are never reported on that cadence.
// 288/300 = 95.67%: the exact coverage every committed [ATLAS:M0] share describes, and that none of
// them states.
constexpr int kTicks = 300;
constexpr int kHeartbeatEvery = 32;
constexpr int kLastHeartbeatWindow = (kTicks / kHeartbeatEvery) * kHeartbeatEvery;  // 288
static_assert(kTicks % kHeartbeatEvery != 0,
              "the episode must END PAST a heartbeat boundary, or the artefact this test exists to "
              "name cannot occur");

// M0 books a robot-tick from the NEXT protected observation, so the first call to
// controller_next_command judges nothing and the ledger is exactly one fleet-tick behind. The
// EXPECTED total at the last heartbeat is therefore agents * (window - 1).
constexpr long long kFleetEpisode = static_cast<long long>(kAgents) * kTicks;              // 2400
constexpr long long kLastHeartbeatTicks =
    static_cast<long long>(kAgents) * (kLastHeartbeatWindow - 1);                          // 2296

// The planner budget for the episode phase. Generous: this phase is about the STRUCTURE of the
// record, and a starved window that fail-closes before the summary would print nothing to attribute.
constexpr int kPlanBudgetMs = 50;

// THE TEAR PHASE'S BUDGET IS SMALL ON PURPOSE, and the reason is the detector, not the defect.
// Measured in summary_thread_ownership_test: detection tracks the DENSITY OF EXECUTOR WRITES around
// each planner read, not the number of reads. A short window turns MAIN's tick loop over far more
// times per planner heartbeat, so the ledger is being incremented hard at the instant
// format_m0_line reads it. A production-sized budget makes this phase quiet -- quiet for exactly the
// reason the reverted timed_mutex test was green: it never gives the instrument anything to see.
constexpr int kTearBudgetMs = 2;
constexpr int kTearCycles = 2048;

// ---- the loss classes, in the order format_m0_line prints their _n buckets ------------------
const char* const kLossNames[] = {"productive",    "no_errand",    "no_route", "starved",
                                  "contended",     "stopped_order", "stopped_cert", "delayed",
                                  "turning",       "at_errand"};
constexpr int kLossCount = static_cast<int>(sizeof(kLossNames) / sizeof(kLossNames[0]));

// ---- the records MAIN owns. The owner's ruling, verbatim: M0 / LEDGER / CUT / STARVE are
// MAIN-owned. FLEET is here for the same reason and by the same test: b.fleet (FleetUtilization) is
// written by MAIN inside controller_next_command and read by the planner in print_plan_summary.
//
// EXECWALL and ROUTELEG are here because the fix CREATED them, and a record that exists only because
// this test demanded it must be held to the same bar as the ones that predate it. EXECWALL carries
// b.exec_us_max / b.exec_us_sum / b.exec_ticks (the three MAIN writes in the ScopeTimer at the top
// of controller_next_command, which used to sit on the planner's [ATLAS:WALL] line); ROUTELEG
// carries b.eff_legs / b.eff_sum_shortest / b.eff_sum_forwards (MAIN's errand-leg accumulators,
// which used to sit on the planner's [ATLAS:ROUTE] line beside its pricing counters). A split that
// moved the fields but left the new records on the wrong thread would be no split at all.
//
// "M0:FINAL" stays in this list on purpose. It is no longer emitted -- the final M0 carries the
// plain [ATLAS:M0] token now, so that the readers' `grep '\[ATLAS:M0\]' | tail -1` can reach it --
// and if it ever comes back, A2 catches it on whichever thread prints it rather than skipping it as
// an unknown tag.
const char* const kMainOwnedTags[] = {"M0",       "M0:FINAL",   "LEDGER",   "CUT",
                                      "STARVE_ORIGIN", "STARVE_OPP", "FLEET",
                                      "EXECWALL", "ROUTELEG"};
constexpr int kMainOwnedCount =
    static_cast<int>(sizeof(kMainOwnedTags) / sizeof(kMainOwnedTags[0]));

bool is_main_owned(const std::string& tag) {
    for (int i = 0; i < kMainOwnedCount; ++i) {
        if (tag == kMainOwnedTags[i]) return true;
    }
    return false;
}

// ============================ A1's REGISTRY =====================================================
// THE OWNER OF A COUNTER IS A PROPERTY OF THE COUNTER, NOT OF THE LINE IT LANDS ON. So the gate
// keeps its own table -- derived from the WRITER of each counter in the bridge, not from the record
// that happens to print it -- and every field of every record is checked against it. Move a field to
// another owner's line and the table disagrees with the line: that is the mix, and it is caught
// wherever it happens.

// (i) RECORD-LEVEL METADATA, owned by nobody. These describe the RECORD -- which summary it is, who
// owns it, whether a join makes a cross-owner read legal, what clock it is on. They are not values
// of any counter, so they cannot mix. Listing them is what stops `summary=` or `final=` from being
// mistaken for a main-owned counter when R2 puts a `final=1` on the planner's own record.
const char* const kRecordMeta[] = {"owner", "join", "summary", "final", "scope", "clock"};

// (ii) MAIN'S COUNTERS. Everything controller_next_command / controller_process_new_plan writes on
// the MAIN thread: the M0 ledger, the conservation ledger, the cut decomposition, the two starvation
// ledgers, the fleet gates, the executor's wall clock and its latency digest, the errand-leg
// accumulators, the closure audit, the A-lite cross-tab, and the exit hook's own observations.
const char* const kMainFields[] = {
    // [ATLAS:M0]
    "ticks", "expected", "unobserved_final", "residue", "closes", "exclusive",
    "productive", "no_errand", "no_route", "starved", "contended", "stopped_order", "stopped_cert",
    "delayed", "turning", "at_errand",
    "productive_n", "no_errand_n", "no_route_n", "starved_n", "contended_n", "stopped_order_n",
    "stopped_cert_n", "delayed_n", "turning_n", "at_errand_n",
    // [ATLAS:LEDGER] + [ATLAS:EXEC]
    "published", "rejected", "order_cut", "staged", "completed", "superseded", "in_queue",
    "eq1", "eq2", "order_stops", "barrier_stops", "build_us", "gate_us", "exec_snapshot",
    "cycle", "independent", "ind_ok", "mismatch", "degraded", "identity_rejects", "stall_releases",
    // [ATLAS:CUT]
    "cut_motions", "eq3", "oversupply", "no_supply", "turning_root", "held_root", "unknown",
    "retainable",
    // [ATLAS:STARVE_ORIGIN] / [ATLAS:STARVE_OPP]
    "eq4", "eq5", "probe", "none", "at_errand", "no_prefix", "cut_to_zero", "cut_then_drained",
    "staged_then_drained", "not_adopted_stale", "not_adopted_digest", "not_adopted_residual",
    "not_adopted_diverged", "stall_released", "reconcile_divergence",
    "would_go", "blocked_by_order", "blocked_by_certificate", "no_legal_front",
    // [ATLAS:FLEET]
    "moving", "idle_ticks", "errand_ticks", "starved_ticks", "delayed_ticks", "blocked_order",
    "blocked_cert", "no_progress_max", "moving_n", "idle_n", "errand_n", "blocked_order_n",
    "blocked_cert_n",
    // [ATLAS:EXECWALL] + [ATLAS:PERF] owner=main
    "exec_ms_max", "exec_ms_mean", "exec_ticks",
    "exec_calls", "exec_p50_us", "exec_p95_us", "exec_p99_us", "exec_max_us",
    "ledger_cycles", "ledger_closed", "all_closed", "ever_open", "ind_ok_all",
    // [ATLAS:ROUTELEG]
    "legs", "shortest", "forwards", "detour",
    // [ATLAS:SHADOW] / [ATLAS:SHADOW:CELL] (default-OFF, registered so turning it on cannot
    // introduce an unchecked field)
    "total", "pending_final", "unclassified", "go_motion_protected_empty",
    "go_motion_protected_present", "motion_booked_not_executed_delayed",
    "motion_booked_not_executed_stopped", "decision", "m0", "observed", "n",
    // [ATLAS:TRACE] owner=main
    "tick", "robots", "go", "stop",
    // [ATLAS:QUIESCE] -- main's observations of the framework's un-joined planner thread
    "planner_records", "planner_in_flight", "planner_arrivals", "planner_departures",
};

// (iii) THE PLANNER'S COUNTERS. Everything controller_schedule / controller_plan writes on the
// PLANNER thread. Some of these are PRINTED by main (the [ATLAS:PERF] and [ATLAS:TRACE] planner
// halves, after the framework's join) -- printing is not owning, and `join=post` is what says so.
const char* const kPlannerFields[] = {
    // [ATLAS:PLAN] (both record shapes: the deadline headline and the late-window alarm)
    "cycles", "busy_after_deadline", "late_windows", "late_window", "tier", "latency_ms_max",
    "candidates", "astar_expansions", "cache_hit", "cache_miss", "horizon_depth", "horizon_avg",
    "horizon_robots", "adaptive", "cap",
    // [ATLAS:WALL]
    "budget_ms", "windows", "sched_ms_max", "sched_ms_mean", "plan_ms_mean", "window_ms_max",
    "window_ms_mean", "util_max", "util_mean", "headroom_ms_mean", "threads", "depth_mean",
    "depth_max", "drain_permille_mean", "prio_urgency_mean", "prio_urgency_max", "dead_end_bumps",
    "prio_escalations", "prio_escalation_rate",
    // [ATLAS:SCHED]
    "patch_entries", "applied", "skipped_stale", "skipped_live_dup", "skipped_build", "conserved",
    "skip_no_proposal_n", "skip_already_assigned_n", "skip_task_unavailable_n",
    "skip_duplicate_claim_n", "skip_unknown_n", "ledger_inconsistent_n",
    // [ATLAS:LIVE]
    "repair", "obstacle_permille", "exact_inv", "repaired", "unresolved", "inheritance",
    "all_wait_streak_max", "reroute_attempts", "reroutes_engaged",
    // [ATLAS:PIBT]
    "pushes", "push_failures", "nodes", "max_depth", "certified_motions",
    "demoted_by_certificate", "budget_hits", "deadline_hits", "rot_geometry", "rot_shape",
    "rot_contention",
    // [ATLAS:HOLD]
    "moved", "held_no_errand", "held_at_errand", "held_contended", "held_no_better_cell",
    "fallback_rankings", "guide_rankings",
    // [ATLAS:ROUTESUPPLY]
    "demand", "searched", "found", "cut", "failed", "cut_pct", "failed_pct", "served_pct",
    "route_books", "fb_no_route", "fb_budget", "fb_no_route_pct", "fb_budget_pct", "fb_books",
    "d2p_windows", "d2p_dry_windows", "d2p_dry_pct", "d2p_expansions", "route_price_builds",
    "route_priced_searches", "price_route_epochs", "gs_sweeps",
    // [ATLAS:RESEARCH]
    "cut_lookups", "cut_misses", "cut_expansions", "cut_us", "cut_miss_rate", "other_lookups",
    "other_misses", "other_expansions", "other_us", "other_miss_rate",
    // [ATLAS:ROUTE]
    "price_total", "price_eligible", "price_epochs_started", "price_epochs_published",
    "price_goals_ready", "price_goals_swapped", "price_abandoned", "price_goal_coverage",
    "price_robot_coverage", "price_epoch_age", "epoch_work", "settle_rate", "windows_to_coverage",
    "active_goals", "demand_per_goal", "goal_lifetime_w", "unpriced_paths", "prewarm_expansions",
    "field_bytes_peak",
    // [ATLAS:REASSIGN]
    "eligible", "proposed", "tx", "rej_stale", "rej_opened", "rej_slot", "rej_dup", "rej_owner",
    "rej_suffix",
    // [ATLAS:PERF] owner=planner
    "plan_calls", "plan_p50_us", "plan_p95_us", "plan_p99_us", "plan_max_us", "cache_invalidations",
    "sched_conserved",
    // [ATLAS:TRACE] owner=planner
    "plan_cycle", "reroutes", "all_w_streak",
};

// (iv) THE TAG TABLE. An unknown tag FAILS: a record no gate has ever heard of is a record no gate
// checks, and that is how [ATLAS:TRACE] shipped mixed. PERF and TRACE legitimately appear under BOTH
// owners -- one record each, per owner -- so the table holds the SET of owners a tag may declare.
struct TagOwners {
    const char* tag;
    bool main_ok;
    bool planner_ok;
};
const TagOwners kTagTable[] = {
    {"CONFIG", true, false},        {"M0", true, false},           {"M0:FINAL", true, false},
    {"LEDGER", true, false},        {"CUT", true, false},          {"STARVE_ORIGIN", true, false},
    {"STARVE_OPP", true, false},    {"FLEET", true, false},        {"EXECWALL", true, false},
    {"ROUTELEG", true, false},      {"EXEC", true, false},         {"SHADOW", true, false},
    {"SHADOW:CELL", true, false},   {"QUIESCE", true, false},
    {"PLAN", false, true},          {"WALL", false, true},         {"SCHED", false, true},
    {"LIVE", false, true},          {"PIBT", false, true},         {"HOLD", false, true},
    {"ROUTESUPPLY", false, true},   {"RESEARCH", false, true},     {"ROUTE", false, true},
    {"REASSIGN", false, true},
    {"PERF", true, true},           {"TRACE", true, true},
};
constexpr int kTagCount = static_cast<int>(sizeof(kTagTable) / sizeof(kTagTable[0]));

bool in_list(const char* const* list, int n, const std::string& key) {
    for (int i = 0; i < n; ++i) {
        if (key == list[i]) return true;
    }
    return false;
}
bool is_meta(const std::string& k) {
    return in_list(kRecordMeta, static_cast<int>(sizeof(kRecordMeta) / sizeof(kRecordMeta[0])), k);
}
bool is_main_field(const std::string& k) {
    return in_list(kMainFields, static_cast<int>(sizeof(kMainFields) / sizeof(kMainFields[0])), k);
}
bool is_planner_field(const std::string& k) {
    return in_list(kPlannerFields,
                   static_cast<int>(sizeof(kPlannerFields) / sizeof(kPlannerFields[0])), k);
}

// Every `key=` on the line, in order. A key is [A-Za-z_][A-Za-z0-9_]* immediately followed by '='.
std::vector<std::string> field_keys(const std::string& line) {
    std::vector<std::string> keys;
    for (std::size_t i = 0; i < line.size(); ++i) {
        if (line[i] != '=') continue;
        std::size_t s = i;
        while (s > 0) {
            const char c = line[s - 1];
            const bool word = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                              (c >= '0' && c <= '9') || c == '_';
            if (!word) break;
            --s;
        }
        if (s < i) keys.push_back(line.substr(s, i - s));
    }
    return keys;
}

std::string owner_of(const std::string& line) {
    const std::size_t p = line.find(" owner=");
    if (p == std::string::npos) return "";
    const std::size_t s = p + 7;
    std::size_t e = s;
    while (e < line.size() && line[e] != ' ' && line[e] != '\n') ++e;
    return line.substr(s, e - s);
}

// THE DETECTOR ITSELF, callable on ANY line -- which is what lets the mutation self-test below drive
// the very same code the real records go through. Returns "" if the record is clean, else the reason.
std::string owner_violation(const std::string& tag, const std::string& line) {
    const std::string owner = owner_of(line);
    if (owner.empty()) return "no owner= token: an unattributed record cannot be checked at all";
    if (owner != "main" && owner != "planner") return "owner=" + owner + " is not a thread we know";

    const TagOwners* t = nullptr;
    for (int i = 0; i < kTagCount; ++i) {
        if (tag == kTagTable[i].tag) t = &kTagTable[i];
    }
    if (t == nullptr) {
        return "[ATLAS:" + tag + "] is not in A1's tag table -- an unknown record is an unchecked "
                                 "record, and that is exactly how a mixed line ships";
    }
    if ((owner == "main" && !t->main_ok) || (owner == "planner" && !t->planner_ok)) {
        return "[ATLAS:" + tag + "] may not declare owner=" + owner;
    }

    // THE CONFIG BANNER IS THE ONE FIELD-LEVEL EXEMPTION, AND IT IS NARROW. Its tokens are resolved
    // KNOBS, read from the environment by MAIN at controller_initialize -- before a planner thread
    // exists at all -- and their names churn with every lever anyone lands. Field-checking them would
    // put A1 in the way of work it has nothing to say about. The tag table still pins it to main.
    if (tag == "CONFIG") return "";

    for (const std::string& k : field_keys(line)) {
        if (is_meta(k)) continue;
        const bool m = is_main_field(k);
        const bool p = is_planner_field(k);
        if (m && p) {
            return "field `" + k + "` is registered to BOTH owners -- one name, one owner, or the "
                                   "registry cannot enforce anything";
        }
        if (!m && !p) {
            return "field `" + k + "` on [ATLAS:" + tag + "] is in NO owner's registry. Register it "
                                   "with its writer, or move it: a field whose owner nobody declared "
                                   "is a field nobody checks";
        }
        const std::string field_owner = m ? "main" : "planner";
        if (field_owner != owner) {
            return "field `" + k + "` is " + field_owner + "-owned but sits on an owner=" + owner +
                   " record";
        }
    }
    return "";
}

int g_checks = 0;
int g_fail = 0;

void check(bool ok, const char* what) {
    ++g_checks;
    if (!ok) {
        ++g_fail;
        std::fprintf(stderr, "telemetry_ownership: FAIL: %s\n", what);
    }
}

// ============================ stderr capture ================================================
// dup the real fd 2 aside, freopen stderr onto a file (freopen reuses fd 2, so dup2 of the saved
// descriptor puts the terminal back underneath the same FILE*), and RESTORE before asserting -- an
// assertion whose failure message lands in the captured file is an assertion nobody reads.
class StderrCapture {
public:
    explicit StderrCapture(const char* path) : path_(path) {
        std::fflush(stderr);
        saved_fd_ = ::dup(STDERR_FILENO);
        ok_ = saved_fd_ >= 0 && std::freopen(path_, "w", stderr) != nullptr;
        // LINE buffered. Both threads write records and markers through this ONE FILE*, whose lock
        // serialises them, so the order on disk is the order of the calls and the attribution below
        // is exact. Line buffering additionally guarantees a record is flushed whole and can never
        // be split down the middle by the other thread's record.
        if (ok_) std::setvbuf(stderr, nullptr, _IOLBF, 0);
    }

    void restore() {
        if (restored_ || saved_fd_ < 0) return;
        restored_ = true;
        std::fflush(stderr);
        ::dup2(saved_fd_, STDERR_FILENO);
        ::close(saved_fd_);
        std::clearerr(stderr);
    }

    ~StderrCapture() { restore(); }

    bool ok() const { return ok_; }

private:
    const char* path_;
    int saved_fd_ = -1;
    bool ok_ = false;
    bool restored_ = false;
};

// ============================ the captured records ===========================================
enum class Phase { kEpisode, kExit, kTear };

struct Record {
    std::string tag;      // "M0", "M0:FINAL", "WALL", "LEDGER", ...
    std::string line;     // verbatim
    std::string emitter;  // "main" | "planner" | "unattributable"
    Phase phase = Phase::kEpisode;
};

// A field lookup that cannot confuse ` ticks=` with `exec_ticks=` or `errand_ticks=`: the key
// carries its own leading space, so it only matches at a field boundary.
bool field_ll(const std::string& s, const std::string& key, long long* out) {
    const std::size_t p = s.find(key);
    if (p == std::string::npos) return false;
    const char* start = s.c_str() + p + key.size();
    char* end = nullptr;
    const long long v = std::strtoll(start, &end, 10);
    if (end == start) return false;
    *out = v;
    return true;
}

struct M0Line {
    long long ticks = -1;
    long long expected = -1;
    long long unobserved_final = 0;
    long long residue = -1;
    long long closes = -1;
    long long exclusive = -1;
    long long bucket_sum = 0;
    bool buckets_complete = false;
};

M0Line parse_m0(const std::string& line) {
    M0Line m;
    field_ll(line, " ticks=", &m.ticks);
    field_ll(line, " expected=", &m.expected);
    field_ll(line, " unobserved_final=", &m.unobserved_final);
    field_ll(line, " residue=", &m.residue);
    field_ll(line, " closes=", &m.closes);
    field_ll(line, " exclusive=", &m.exclusive);
    int found = 0;
    for (int i = 0; i < kLossCount; ++i) {
        long long v = 0;
        if (field_ll(line, std::string(" ") + kLossNames[i] + "_n=", &v)) {
            m.bucket_sum += v;
            ++found;
        }
    }
    m.buckets_complete = (found == kLossCount);
    return m;
}

bool is_m0(const std::string& tag) { return tag == "M0" || tag == "M0:FINAL"; }

}  // namespace

int main() {
    // ---- TURN THE DEV TRACE ON, BEFORE INIT. [ATLAS:TRACE] is DEFAULT-OFF and resolved once at
    // controller_initialize, so a test that leaves it off never emits the record -- and A1 cannot
    // check a record that does not exist. That is precisely how the mixed TRACE line survived: the
    // gate could not see it. An env-gated record is still a record.
    ::setenv(atlas::telemetry::kTraceGateEnv, "1", 1);
    ::setenv(atlas::telemetry::kTraceSampleEnv, "64", 1);

    // ---- fabricated framework environment: 4x16 open floor, 8 robots, 8 live errands ---------
    // Open floor and short routes on purpose: the subject is the OWNERSHIP OF THE RECORD, not the
    // planner's difficulty. Every robot carries a live errand, because M0 only books a robot-tick
    // when the fleet ledger is engaged, and an unengaged ledger would let this test go green by
    // measuring nothing.
    SharedEnvironment env;
    env.num_of_agents = kAgents;
    env.rows = kRows;
    env.cols = kCols;
    env.map.assign(static_cast<std::size_t>(kRows * kCols), 0);
    env.max_counter = 3;
    env.action_time = 250;
    env.min_planner_communication_time = 250;
    env.curr_timestep = 0;
    env.system_timestep = 0;

    env.system_states.clear();
    for (int r = 0; r < kAgents; ++r) {
        env.system_states.emplace_back(2 * r, 0, 0, env.max_counter);
    }
    env.curr_states = env.system_states;
    env.start_states = env.system_states;

    for (int r = 0; r < kAgents; ++r) {
        Task t(r, std::list<int>{(kRows - 1) * kCols + 2 * r}, /*t_revealed=*/0);
        t.agent_assigned = -1;
        t.idx_next_loc = 0;
        t.t_completed = -1;
        env.task_pool.emplace(r, t);
    }
    env.curr_task_schedule.assign(kAgents, -1);
    env.staged_actions.assign(kAgents, {});
    env.plan_start_time = std::chrono::steady_clock::now();

    controller_initialize(&env, /*preprocess_limit=*/1000);

    std::vector<int> live(kAgents, -1);
    controller_schedule(&env, /*time_limit=*/1000, live);
    int assigned = 0;
    for (int r = 0; r < kAgents; ++r) {
        if (live[static_cast<std::size_t>(r)] >= 0) {
            env.task_pool.at(live[static_cast<std::size_t>(r)]).agent_assigned = r;
            ++assigned;
        }
    }
    env.curr_task_schedule = live;
    check(assigned > 0,
          "the bridge assigned at least one errand -- with none, M0 books nothing and this test "
          "would be asserting the ownership of an empty ledger");

    // ============================================================================================
    // CAPTURE. Everything the bridge prints between here and restore() is the subject.
    // ============================================================================================
    const char* const kCapturePath = "build/integration/telemetry_ownership_capture.log";
    long long episode_ticks = 0;   // controller_next_command calls MAIN made in the EPISODE phase
    long long episode_cycles = 0;  // controller_plan calls the PLANNER thread made in that phase
    long long tear_reads = 0;      // planner cycles driven in the genuinely concurrent phase
    long long tear_writes = 0;     // executor ticks driven against them

    {
        StderrCapture cap(kCapturePath);
        if (!cap.ok()) {
            std::fprintf(stderr, "telemetry_ownership: could not capture stderr -- ABORT\n");
            return 1;
        }

        // ---- THE EPISODE PHASE: STRICT HANDOFF. Exactly one thread is inside the bridge at a
        // time, so every record is attributable to the thread whose marker precedes it. 300 ticks,
        // 300 planning windows -- the framework's own 1:1 cadence.
        std::mutex m;
        std::condition_variable cv;
        int turn = 0;  // 0 = MAIN holds the floor, 1 = the PLANNER thread holds it
        bool stop = false;

        // The plan the PLANNER thread produces and MAIN then adopts. Written only under the handoff,
        // exactly as the framework does it: BaseSystem joins the planner thread before it calls
        // process_new_plan, so main's read of the Plan is joined, not raced.
        Plan handoff_plan;

        std::thread planner([&] {
            for (;;) {
                std::unique_lock<std::mutex> lk(m);
                cv.wait(lk, [&] { return turn == 1; });
                if (stop) return;
                lk.unlock();

                std::fprintf(stderr, "[TEST:EMITTER] thread=planner call=controller_plan\n");
                handoff_plan = Plan();
                env.plan_start_time = std::chrono::steady_clock::now();
                controller_plan(&env, kPlanBudgetMs, handoff_plan);
                ++episode_cycles;
                std::fprintf(stderr, "[TEST:EMITTER] thread=none\n");

                lk.lock();
                turn = 0;
                lk.unlock();
                cv.notify_all();
            }
        });

        for (int t = 0; t < kTicks; ++t) {
            // THE SIMULATOR'S OWN CLOCK, advanced exactly as the framework advances it:
            // BaseSystem::sync_shared_env_executor writes system_timestep immediately before every
            // Simulator::move, so the last tick MAIN is called on NAMES the episode.
            // controller_next_command reads it for b.m0.expect(), and the whole M0 coverage gate is
            // built on it. Freezing it here would FABRICATE the residue A3 exists to measure, which
            // is the one thing a coverage test may not do.
            env.system_timestep = t;
            env.curr_timestep = t;

            std::fprintf(stderr, "[TEST:EMITTER] thread=main call=controller_next_command\n");
            std::vector<ExecutionCommand> cmd(kAgents, STOP);
            controller_next_command(&env, /*exec_limit=*/1000, cmd);
            ++episode_ticks;
            std::fprintf(stderr, "[TEST:EMITTER] thread=none\n");

            {
                std::lock_guard<std::mutex> lk(m);
                turn = 1;
            }
            cv.notify_all();
            {
                std::unique_lock<std::mutex> lk(m);
                cv.wait(lk, [&] { return turn == 0; });
            }

            // ---- MAIN ADOPTS THE PLAN. This is controller_process_new_plan, and the framework
            // calls it ON MAIN, after joining the planner thread. It is driven here for two
            // reasons, and the second is the point:
            //   * without it nothing is ever staged, every robot is `starved`, and the M0 ledger
            //     this test judges is the ledger of a fleet that never moved;
            //   * it is the ONLY emitter of [ATLAS:PERF] and [ATLAS:TRACE] -- the two records that
            //     carry PLANNER-owned counters on lines MAIN prints. A gate that never drives them
            //     cannot check them, and both of them shipped mixed for exactly that reason.
            std::fprintf(stderr, "[TEST:EMITTER] thread=main call=controller_process_new_plan\n");
            std::vector<State> predicted;
            controller_process_new_plan(&env, /*sync_limit=*/1000, handoff_plan,
                                        env.staged_actions, predicted);
            std::fprintf(stderr, "[TEST:EMITTER] thread=none\n");
        }

        {
            std::lock_guard<std::mutex> lk(m);
            stop = true;
            turn = 1;
        }
        cv.notify_all();
        planner.join();

        // ---- THE EXIT HOOK, ON MAIN. src/driver.cpp terminates the process with POSIX _exit(0),
        // which runs no destructor and no std::atexit, so LorrProf::log_process_summary() (called
        // immediately before it, at driver.cpp:237) is the ONLY end-of-run callback the bridge has.
        // The planner thread is JOINED here, so every record printed inside this bracket was printed
        // by MAIN.
        std::fprintf(stderr, "[TEST:PHASE] name=exit\n");
        std::fprintf(stderr, "[TEST:EMITTER] thread=main call=exit_hook\n");
        LorrProf::log_process_summary();
        std::fprintf(stderr, "[TEST:EMITTER] thread=none\n");

        // ---- THE TEAR PHASE. Genuinely concurrent, tight budget, and deliberately AFTER the exit
        // hook so it cannot move one number A3 reads. Nothing here is attributable to a thread (both
        // are inside the bridge at once, which is the point) -- its ONLY subject is A4's tear: a
        // planner read of b.m0 that lands between MAIN's ++total_ and MAIN's ++bucket_[c].
        std::fprintf(stderr, "[TEST:PHASE] name=tear attributable=0\n");
        {
            // THE CLOCK IS FROZEN FOR THIS PHASE, AND IT HAS TO BE. This loop is the only place in
            // the file where both threads are inside the bridge at once, so it is the only place a
            // write to `env` from one of them can be read by the other -- and MAIN advancing
            // env.system_timestep here while the planner reads it in build_snapshot_from_env is a
            // race THIS TEST INVENTED. The framework does not do it: BaseSystem stamps the
            // environment at a quiescent point, never underneath a running planner.
            //
            // A fixture that manufactures its own race cannot be used to judge the bridge's --
            // TSan cannot tell me which one it found, and the one I care about would be indicted by
            // the one I wrote. The subject here is b.m0's tear, and M0 tears just as well against a
            // frozen clock: m0.expect() stops moving, m0.add() does not.
            env.system_timestep = kTicks;
            env.curr_timestep = kTicks;

            std::atomic<bool> done{false};
            std::thread tear_planner([&] {
                for (int c = 0; c < kTearCycles; ++c) {
                    Plan plan;
                    // plan_start_time is the PLANNER's own deadline stamp: written and read only on
                    // this thread, exactly as CompetitionSystem does it. Not shared.
                    env.plan_start_time = std::chrono::steady_clock::now();
                    controller_plan(&env, kTearBudgetMs, plan);
                    ++tear_reads;
                }
                done.store(true, std::memory_order_release);
            });
            while (!done.load(std::memory_order_acquire)) {
                std::vector<ExecutionCommand> cmd(kAgents, STOP);
                controller_next_command(&env, /*exec_limit=*/1000, cmd);
                ++tear_writes;
            }
            tear_planner.join();
        }

        cap.restore();
    }

    // ============================================================================================
    // RESTORED. Everything below prints to the REAL stderr and is the transcript the reader gets.
    // ============================================================================================
    std::vector<Record> recs;
    {
        std::ifstream in(kCapturePath);
        if (!in) {
            std::fprintf(stderr, "telemetry_ownership: capture file unreadable -- ABORT\n");
            return 1;
        }
        std::string line;
        std::string emitter = "unattributable";
        Phase phase = Phase::kEpisode;
        while (std::getline(in, line)) {
            if (line.rfind("[TEST:PHASE]", 0) == 0) {
                if (line.find("name=exit") != std::string::npos) phase = Phase::kExit;
                if (line.find("name=tear") != std::string::npos) phase = Phase::kTear;
                emitter = "unattributable";
                continue;
            }
            if (line.rfind("[TEST:EMITTER]", 0) == 0) {
                if (line.find("thread=main") != std::string::npos) {
                    emitter = "main";
                } else if (line.find("thread=planner") != std::string::npos) {
                    emitter = "planner";
                } else {
                    emitter = "unattributable";
                }
                continue;
            }
            if (line.rfind("[ATLAS:", 0) != 0) continue;
            const std::size_t close = line.find(']');
            if (close == std::string::npos) continue;
            Record r;
            r.tag = line.substr(7, close - 7);
            r.line = line;
            r.emitter = (phase == Phase::kTear) ? "unattributable" : emitter;
            r.phase = phase;
            recs.push_back(r);
        }
    }

    std::fprintf(stderr,
                 "\n[TEST] EPISODE PHASE (strict handoff, every record attributable): MAIN drove "
                 "%lld controller_next_command tick(s); the PLANNER thread drove %lld "
                 "controller_plan cycle(s). Fleet-episode = %d robots x %lld ticks = %lld "
                 "robot-ticks.\n",
                 episode_ticks, episode_cycles, kAgents, episode_ticks, kFleetEpisode);
    std::fprintf(stderr,
                 "[TEST] TEAR PHASE (concurrent, after the exit hook, contaminates nothing above): "
                 "%lld planner read(s) against %lld executor tick(s) = %lld b.m0.add() call(s).\n",
                 tear_reads, tear_writes, tear_writes * kAgents);
    std::fprintf(stderr, "[TEST] %zu [ATLAS:*] record(s) captured in total.\n", recs.size());

    check(episode_ticks == kTicks && episode_cycles == kTicks,
          "the episode phase drove exactly one planning window per tick -- the framework's own "
          "cadence, and the one the 288/300 artefact is defined against");
    check(!recs.empty(),
          "the bridge printed at least one [ATLAS:*] record -- with none, this test would be green "
          "because it measured nothing");

    // ==========================================================================================
    // A1. NO LINE MIXES TWO OWNERS -- EVERY RECORD, EVERY FIELD, EVERY PHASE.
    // ==========================================================================================
    {
        // (a) THE DETECTOR MUST FIRST PROVE IT CAN SEE. Each mutant below is a real mix; if the
        //     scan cannot name it, then a green scan of the real records means nothing, and this is
        //     the difference between a receipt and a coincidence. MUT-1 is the exact line a reviewer
        //     walked past the previous, WALL-specific version of this check.
        struct Mutant {
            const char* tag;
            const char* line;
            const char* what;
        };
        const Mutant kMutants[] = {
            {"SCHED",
             "[ATLAS:SCHED] owner=planner exec_ticks=12345 cycles=1 patch_entries=8 conserved=1",
             "MAIN's exec_ticks on the PLANNER's schedule record (the reviewer's MUT-f: it shipped "
             "GREEN past the WALL-specific detector)"},
            {"EXECWALL",
             "[ATLAS:EXECWALL] owner=main clock=execution_tick final=1 exec_ticks=3000 "
             "window_ms_mean=93.8",
             "the PLANNER's window time on MAIN's executor-clock record"},
            {"M0", "[ATLAS:M0] owner=main summary=final ticks=2392 tier=1",
             "the PLANNER's tier on MAIN's M0 ledger"},
            {"WALL",
             "[ATLAS:WALL] owner=planner budget_ms=1000 windows=300 exec_ms_max=2.030 threads=1",
             "the original defect: MAIN's exec_ms_max on the planner's WALL line"},
            {"PERF", "[ATLAS:PERF] owner=main plan_calls=256 exec_calls=2550",
             "the planner's plan_calls back on main's PERF record (the split, undone)"},
            {"TRACE", "[ATLAS:TRACE] owner=main tick=100 robots=8 tier=1 all_w_streak=0",
             "the planner's tier/all_w_streak back on main's TRACE record"},
            {"NEWTAG", "[ATLAS:NEWTAG] owner=main whatever=1",
             "a record no gate has ever heard of"},
            {"SCHED", "[ATLAS:SCHED] cycles=1 conserved=1", "a record with no owner= token at all"},
            {"PLAN", "[ATLAS:PLAN] owner=planner cycles=300 brand_new_counter=7",
             "a field in NO registry -- nobody declared who writes it, so nobody can check it"},
        };
        int caught = 0;
        for (const Mutant& mu : kMutants) {
            const std::string why = owner_violation(mu.tag, mu.line);
            if (!why.empty()) {
                ++caught;
            } else {
                std::fprintf(stderr,
                             "\n[A1] THE DETECTOR IS BLIND. It passed a line that mixes owners:\n"
                             "     %s\n     (%s)\n",
                             mu.line, mu.what);
            }
        }
        const int mutant_count = static_cast<int>(sizeof(kMutants) / sizeof(kMutants[0]));
        std::fprintf(stderr,
                     "\n[A1] SELF-TEST: the field->owner registry caught %d of %d synthetic mixed "
                     "records (%zu main-owned fields, %zu planner-owned fields, %d known tags).\n",
                     caught, mutant_count,
                     sizeof(kMainFields) / sizeof(kMainFields[0]),
                     sizeof(kPlannerFields) / sizeof(kPlannerFields[0]), kTagCount);
        check(caught == mutant_count,
              "A1-self: the owner detector catches EVERY synthetic mixed record -- a scan that "
              "cannot see a mix cannot certify the absence of one");

        // (b) NOW THE REAL RECORDS. Every phase, including the concurrent one: the [ATLAS:PLAN]
        //     late-window alarm fires ONLY under a spent budget, so it exists ONLY in the tear
        //     phase -- and it carried no owner token at all while this check was skipping that
        //     phase. Ownership is a property of the record, not of the interleaving that produced
        //     it, so there is nothing here that needs the deterministic phase.
        int scanned = 0;
        int violations = 0;
        std::string first;
        for (const Record& r : recs) {
            ++scanned;
            const std::string why = owner_violation(r.tag, r.line);
            if (!why.empty()) {
                ++violations;
                if (first.empty()) first = why + "\n     " + r.line;
            }
        }
        if (violations > 0) {
            std::fprintf(stderr,
                         "[A1] %d of %d [ATLAS:*] record(s) violate one-owner-per-line. First:\n"
                         "     %s\n",
                         violations, scanned, first.c_str());
        } else {
            std::fprintf(stderr,
                         "[A1] %d [ATLAS:*] record(s) scanned (all phases): every one carries an "
                         "owner= token, every tag is known to the gate, and every field on every "
                         "line belongs to the owner the line declares.\n",
                         scanned);
        }
        check(violations == 0,
              "A1: no [ATLAS:*] record mixes two owners' values, and no record carries a field whose "
              "owner is undeclared");
    }

    // ==========================================================================================
    // A5. THE EXIT HOOK PRINTS NOTHING IT DOES NOT OWN -- THE R2 BOUNDARY.
    // ==========================================================================================
    {
        int planner_records_at_exit = 0;
        std::string first;
        for (const Record& r : recs) {
            if (r.phase != Phase::kExit) continue;
            if (owner_of(r.line) != "planner") continue;
            ++planner_records_at_exit;
            if (first.empty()) first = r.line;
        }
        if (planner_records_at_exit > 0) {
            std::fprintf(stderr,
                         "\n[A5] THE EXIT HOOK PRINTED %d PLANNER-OWNED RECORD(S). MAIN runs that "
                         "hook, and the framework has NOT joined the planner thread (simulate() "
                         "launches one on its last iteration and returns), so every counter on them "
                         "was read through a live data race -- the 33/33/31 TSan class. First:\n"
                         "     %s\n",
                         planner_records_at_exit, first.c_str());
        }
        check(planner_records_at_exit == 0,
              "A5: the exit hook emits no planner-owned record -- the planner's final record needs a "
              "real join, and belongs to the node that can produce one (R2)");

        // AND THE HOOK MUST SAY SO IN THE LOG, because a reader cannot see which function printed
        // what. `planner_records=0` is the claim; A5 above is what proves the claim is true.
        const Record* receipt = nullptr;
        for (const Record& r : recs) {
            if (r.phase == Phase::kExit && r.tag == "QUIESCE") receipt = &r;
        }
        check(receipt != nullptr,
              "A5: the exit hook emits the [ATLAS:QUIESCE] ownership receipt (atlas/tools/"
              "tick_ledger.py refuses a final block without one)");
        if (receipt != nullptr) {
            std::fprintf(stderr, "[A5] THE EXIT-HOOK RECEIPT, verbatim:\n     %s\n",
                         receipt->line.c_str());
            check(receipt->line.find("scope=main_owned") != std::string::npos &&
                      receipt->line.find("planner_records=0") != std::string::npos,
                  "A5: the receipt states scope=main_owned and planner_records=0 -- and it no longer "
                  "claims `quiesced=1`, which was a barrier that could not exist");
            check(receipt->line.find("quiesced=") == std::string::npos,
                  "A5: the receipt does NOT claim a quiesce -- in_flight()==0 is satisfied by a "
                  "planner that has not yet ARRIVED, so the old token was measured to be false");
        }

        // A PLANNER-OWNED RECORD PRINTED BY MAIN IS LEGAL ONLY WHERE A JOIN MAKES IT LEGAL, AND IT
        // MUST SAY WHICH. controller_process_new_plan runs on MAIN after the framework joins the
        // planner thread; that join is the happens-before, and `join=post` is the token that states
        // it. Without the token, a reader cannot tell a joined read from the raced one A5 just
        // refused -- they look identical on the page.
        int untokened = 0;
        int join_post = 0;
        std::string offender;
        for (const Record& r : recs) {
            if (r.emitter != "main" || owner_of(r.line) != "planner") continue;
            if (r.line.find("join=post") != std::string::npos) {
                ++join_post;
            } else {
                ++untokened;
                if (offender.empty()) offender = r.line;
            }
        }
        std::fprintf(stderr,
                     "[A5] %d planner-owned record(s) printed BY MAIN carry join=post (the "
                     "framework's join is their happens-before); %d carry no such token.\n",
                     join_post, untokened);
        if (untokened > 0) {
            std::fprintf(stderr, "[A5] first untokened:\n     %s\n", offender.c_str());
        }
        check(untokened == 0,
              "A5: every planner-owned record printed by MAIN declares join=post -- the edge that "
              "makes main's read legal is named on the line, not assumed by the reader");
        check(join_post > 0,
              "A5: at least one join=post record was actually driven -- with none, the rule above "
              "was never entered and proves nothing (the [ATLAS:PERF] planner half is one)");
    }

    // ==========================================================================================
    // A2. MAIN-OWNED RECORDS ARE PRINTED BY MAIN.
    // ==========================================================================================
    {
        int attributed = 0;
        int wrong_thread = 0;
        std::string first;
        for (const Record& r : recs) {
            if (!is_main_owned(r.tag)) continue;
            if (r.emitter == "unattributable") continue;
            ++attributed;
            if (r.emitter != "main") {
                ++wrong_thread;
                if (first.empty()) first = "[emitted by thread=" + r.emitter + "] " + r.line;
            }
        }
        if (wrong_thread > 0) {
            std::fprintf(stderr,
                         "\n[A2] %d of %d attributable MAIN-OWNED record(s) were emitted by the "
                         "PLANNER thread. print_plan_summary reads counters controller_next_command "
                         "owns and mutates every tick. First offender, verbatim:\n     %s\n",
                         wrong_thread, attributed, first.c_str());
            for (int i = 0; i < kMainOwnedCount; ++i) {
                int n = 0;
                for (const Record& r : recs) {
                    if (r.tag == kMainOwnedTags[i] && r.emitter == "planner") ++n;
                }
                if (n > 0) {
                    std::fprintf(stderr,
                                 "[A2]   [ATLAS:%s] x%d emitted on the PLANNER thread (MAIN owns "
                                 "every counter on it)\n",
                                 kMainOwnedTags[i], n);
                }
            }
        }
        check(attributed > 0,
              "A2: the strict-handoff phase actually captured MAIN-owned records -- with none, this "
              "check never entered the interleaving it exists to judge");
        check(wrong_thread == 0,
              "A2: every MAIN-owned record (M0 / LEDGER / CUT / STARVE / FLEET) was emitted from the "
              "executor/main entry, not from print_plan_summary on the planner thread");
    }

    // ==========================================================================================
    // A3. THE M0 RECORD A READER GETS COVERS THE WHOLE EPISODE.
    // ==========================================================================================
    {
        // (a) THE FINAL RECORD. Whatever M0 line the exit hook produced, it must account for the
        //     whole fleet-episode: ticks + unobserved_final == expected == agents*ticks, residue 0.
        //     `ticks == expected` is NOT the contract and must not be asserted: M0 classifies a tick
        //     from the NEXT protected observation, so the last tick of the episode has none and is
        //     STATED as unobserved_final rather than counted. Asserting ticks == expected would be
        //     asserting a counter that cannot move -- a bad expectation, not a defect.
        const Record* final_m0 = nullptr;
        for (const Record& r : recs) {
            if (r.phase == Phase::kExit && is_m0(r.tag)) final_m0 = &r;
        }
        check(final_m0 != nullptr,
              "A3: the exit hook emitted an M0 record at all -- MAIN owns the ledger, MAIN runs the "
              "hook, and a run that ends without stating its ledger has no coverage to check");
        if (final_m0 != nullptr) {
            const M0Line m = parse_m0(final_m0->line);
            const long long accounted = m.ticks + m.unobserved_final;
            const double coverage = static_cast<double>(accounted) /
                                    static_cast<double>(kFleetEpisode);
            std::fprintf(stderr,
                         "\n[A3a] THE EXIT-HOOK M0 RECORD: emitted_by=%s tag=[ATLAS:%s] ticks=%lld "
                         "expected=%lld unobserved_final=%lld residue=%lld closes=%lld -- it "
                         "accounts for %lld of the %lld robot-ticks in the episode = %.4f "
                         "coverage.\n     %s\n",
                         final_m0->emitter.c_str(), final_m0->tag.c_str(), m.ticks, m.expected,
                         m.unobserved_final, m.residue, m.closes, accounted, kFleetEpisode,
                         coverage, final_m0->line.c_str());
            check(m.expected == kFleetEpisode,
                  "A3a: the exit-hook M0's `expected` is the whole fleet-episode MAIN was driven for");
            check(m.residue == 0, "A3a: the exit-hook M0's residue is 0 -- it counted the LAST tick");
            check(accounted == kFleetEpisode,
                  "A3a: the exit-hook M0's ticks + unobserved_final account for the whole episode");
        }

        // (b) THE RECORD A READER ACTUALLY GETS, AND THIS IS THE 95.67% ARTEFACT.
        //     atlas/tools/sweep.sh:94 is
        //         m0="$(grep '\[ATLAS:M0\]' "$log" | tail -1 || true)"
        //     -- the EXACT literal [ATLAS:M0], tail -1. THIS is the assertion that matters, and it
        //     is deliberately written against the token the readers already grep rather than
        //     against whatever token the fix happens to choose. A fix a reader cannot see is not a
        //     fix: for one commit the final line DID exist and DID close, tagged [ATLAS:M0:FINAL] --
        //     a literal that grep cannot match -- so sweep.sh went on returning the window-288
        //     heartbeat and every committed M0 share stayed a share of 95.67%.
        //
        //     Two things have to be true together, and this is the only check that tests both:
        //     M0's OWNER sets M0's cadence and counts to the last tick, AND the record that carries
        //     the greppable token is that one.
        const Record* last_greppable = nullptr;
        for (const Record& r : recs) {
            if (r.phase == Phase::kTear) continue;
            if (r.tag == "M0") last_greppable = &r;  // EXACTLY the token sweep.sh greps
        }
        check(last_greppable != nullptr,
              "A3b: at least one record carries the [ATLAS:M0] token the evidence readers grep");
        if (last_greppable != nullptr) {
            const M0Line m = parse_m0(last_greppable->line);
            const long long accounted = m.ticks + m.unobserved_final;
            const double coverage = static_cast<double>(accounted) /
                                    static_cast<double>(kFleetEpisode);
            std::fprintf(stderr,
                         "[A3b] THE LAST RECORD CARRYING THE [ATLAS:M0] TOKEN -- the one "
                         "atlas/tools/sweep.sh:94 greps with the EXACT literal '\\[ATLAS:M0\\]' and "
                         "tail -1: emitted_by=%s summary=%s ticks=%lld + unobserved_final=%lld of a "
                         "%lld robot-tick fleet-episode = %.4f COVERAGE.\n     %s\n",
                         last_greppable->emitter.c_str(),
                         last_greppable->line.find("summary=final") != std::string::npos
                             ? "final" : "heartbeat",
                         m.ticks, m.unobserved_final, kFleetEpisode, coverage,
                         last_greppable->line.c_str());
            check(accounted == kFleetEpisode,
                  "A3b: the last record carrying the [ATLAS:M0] token covers the WHOLE fleet-episode "
                  "-- MAIN counted to the last tick, and the line every evidence reader greps says "
                  "so");

            // THE DRIFT GUARD, AND IT ONLY MEANS ANYTHING WHEN THE ASSERTION ABOVE FAILS. A
            // shortfall proves the artefact only if it is EXACTLY the heartbeat this test names:
            // agents * (last heartbeat window - 1). Any other number is a fixture that drifted, and
            // then no figure in this block describes what it claims to. Asserting it
            // UNCONDITIONALLY would demand the last [ATLAS:M0] be BOTH the window-288 heartbeat and
            // the whole episode -- a test that can never go green is not a bar, it is a bug.
            if (accounted != kFleetEpisode) {
                std::fprintf(stderr,
                             "[A3b] SHORTFALL. The greppable record covers %lld of %lld robot-ticks. "
                             "The planner's heartbeat gate is (plan_cycles %% %d) == 0, so on a "
                             "%d-window run its last one lands at window %d and expects exactly "
                             "%lld robot-ticks -- 95.67%% of the episode, on every map, from a "
                             "40-robot maze to a 3600-robot orz, because the cadence counts WINDOWS "
                             "and the ledger counts ROBOT-TICKS.\n",
                             accounted, kFleetEpisode, kHeartbeatEvery, kTicks,
                             kLastHeartbeatWindow, kLastHeartbeatTicks);
                check(m.ticks == kLastHeartbeatTicks,
                      "A3b-drift: the shortfall is the window-288 heartbeat artefact this test "
                      "names, and not some other line (if THIS fails too, the fixture drifted and "
                      "no number in A3 means anything)");
            }
        }
    }

    // ==========================================================================================
    // A4. THE IDENTITIES ARE EVALUATED BY THE OWNER AT ONE INSTANT.
    // sum(the _n buckets) == ticks, on EVERY printed M0 line. The binary does NOT make this check.
    // M0Ledger::exclusive() compares the buckets to total_ INSIDE the ledger, at one instant, so a
    // PLANNER that reads total_ and then reads the buckets while MAIN is between ++total_ and
    // ++bucket_[c] renders a line where exclusive=1 and the printed numbers do not add up. That is
    // the exact shape of the two committed M0 tears, and the delta is exactly the number of
    // b.m0.add() calls MAIN landed between the two reads.
    // ==========================================================================================
    //
    // AND IT MUST PROVE IT ENTERED THE INTERLEAVING. `torn == 0` is worth nothing on its own: a run
    // that printed no M0 line while the two threads were both inside the bridge would satisfy it by
    // measuring nothing, which is this repository's signature failure. So the TEAR PHASE -- both
    // threads genuinely concurrent, tight budget, MAIN's ledger being hammered -- must itself have
    // produced M0 lines, and they are counted separately below. A run that fails to produce them is
    // a REFUSAL, not a pass.
    {
        int m0_lines = 0;
        int concurrent_lines = 0;   // M0 records printed while BOTH threads were inside the bridge
        int torn = 0;
        std::string first;
        long long first_delta = 0;
        long long first_exclusive = -1;
        for (const Record& r : recs) {
            if (!is_m0(r.tag)) continue;
            const M0Line m = parse_m0(r.line);
            if (!m.buckets_complete) continue;
            ++m0_lines;
            if (r.phase == Phase::kTear) ++concurrent_lines;
            if (m.bucket_sum != m.ticks) {
                ++torn;
                if (first.empty()) {
                    first = r.line;
                    first_delta = m.bucket_sum - m.ticks;
                    first_exclusive = m.exclusive;
                }
            }
        }
        if (torn > 0) {
            std::fprintf(stderr,
                         "\n[A4] %d of %d printed M0 line(s) are TORN: sum(the _n buckets) != ticks. "
                         "On the first, the buckets run AHEAD of ticks by %lld robot-tick(s) -- "
                         "exactly the number of b.m0.add() calls MAIN landed between the reader's "
                         "read of total_ and its read of the buckets -- and the SAME LINE prints "
                         "exclusive=%lld, because exclusive() is evaluated at a SINGLE INSTANT "
                         "inside the ledger and cannot see a torn READ of it. Verbatim:\n     %s\n",
                         torn, m0_lines, first_delta, first_exclusive, first.c_str());
        } else {
            std::fprintf(stderr,
                         "\n[A4] %d M0 line(s) checked, %d of them printed DURING THE CONCURRENT "
                         "TEAR PHASE (%lld planner cycle(s) free-running against %lld executor "
                         "tick(s) = %lld b.m0.add() calls, at a %d ms budget). NONE is torn. This "
                         "is no longer a sampling result: the reader of b.m0 IS its writer, so "
                         "there is no instant between ++total_ and ++bucket_[c] at which any other "
                         "thread can render the line. exclusive() -- which compares the buckets to "
                         "total_ INSIDE the ledger and is blind to a torn READ of a consistent one "
                         "-- is finally saying something true.\n",
                         m0_lines, concurrent_lines, tear_reads, tear_writes,
                         tear_writes * kAgents, kTearBudgetMs);
        }
        // THE INTERLEAVING GATE, and it is deliberately loud. If MAIN emitted no M0 record while the
        // planner was inside the bridge, this file did not test the thing it is named for -- and it
        // says so and FAILS, rather than reporting a clean bill it did not earn.
        check(concurrent_lines > 0,
              "A4: at least one M0 record was printed while BOTH threads were inside the bridge -- "
              "without one, `torn == 0` is a test that never entered the interleaving and proves "
              "nothing about the ledger's ownership");
        check(torn == 0,
              "A4: every printed M0 line's _n buckets sum to its own ticks -- the identity was "
              "evaluated by the OWNER, at ONE instant");
    }

    std::fprintf(stderr, "\ntelemetry_ownership: %d checks, %d failures (capture: %s)\n", g_checks,
                 g_fail, kCapturePath);
    return g_fail == 0 ? 0 : 1;
}

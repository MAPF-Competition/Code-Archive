#pragma once
// P0.5 platoon-tax probe: the thin adapter between the framework and the pure
// core in atlas/exec/platoon_tax.h. Diagnostic only -- it never reads or writes
// `agent_command`, and OFF costs exactly one cached branch.
//
// Gate: LORR_ATLAS_TAX (default OFF).
// Sampling: LORR_ATLAS_TAX_EVERY (default 1) measures one tick in N. The
//   certificate is O(rounds * n * neighbours) and an executor tick that
//   overruns stops the entire team, so on a 10,000-robot map the operator
//   raises N until `compute_us` p99 fits the budget. Sampling is deterministic
//   (tick index modulo N), so a rerun measures the same ticks.
//
// Read `baseline_resolver_mismatch` before the tax. It counts commands the
// INCUMBENT issued that the official resolver refuses. On a correct adapter
// against a safe executor it is zero; anything else means this file mistranslated
// the state, and the tax number is then a fiction.
#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <vector>

#include "SharedEnv.h"
#include "common.h"

#include "../atlas/exec/platoon_tax.h"

namespace AtlasTax {

inline bool on(const char* v) {
    return v != nullptr && std::strcmp(v, "0") != 0 && std::strcmp(v, "off") != 0 &&
           std::strcmp(v, "false") != 0;
}

// One cached read. Never a per-tick getenv (memory: iron -52% regression).
inline bool enabled() {
    static const bool v = on(std::getenv("LORR_ATLAS_TAX"));
    return v;
}

inline int sample_every() {
    static const int v = [] {
        const char* p = std::getenv("LORR_ATLAS_TAX_EVERY");
        const int n = p != nullptr ? std::atoi(p) : 1;
        return n > 0 ? n : 1;
    }();
    return v;
}

// Bounded ring of per-tick costs; percentiles are computed on demand.
struct Probe {
    atlas::TaxScratch scratch;
    atlas::TaxTotals totals;
    std::vector<atlas::AgentState> prev;
    std::vector<atlas::Act> baseline;
    std::vector<atlas::Act> staged;
    std::vector<char> in_delay;
    std::vector<long long> compute_us;
    long long tick_index = 0;

    static long long percentile(std::vector<long long> v, double q) {
        if (v.empty()) return 0;
        std::sort(v.begin(), v.end());
        const std::size_t k = std::min(
            v.size() - 1,
            static_cast<std::size_t>(q * static_cast<double>(v.size())));
        return v[k];
    }
};

inline Probe& probe() {
    static Probe p;
    return p;
}

// Emitted every `kReportEvery` measured ticks and at the end of the run. The
// final line is the answer; the intermediate ones let a long run be watched.
constexpr int kReportEvery = 200;

inline void report(const Probe& p) {
    const atlas::TaxTotals& t = p.totals;
    std::cerr << "[ATLAS:TAX]"
              << " ticks=" << t.ticks
              << " sampled_every=" << sample_every()
              << " skipped_ticks=" << t.skipped_ticks
              << " non_delay_agent_ticks=" << t.non_delay_agent_ticks
              << " eligible_stopped_fw=" << t.eligible_stopped_fw
              << " incumbent_accepted_fw=" << t.incumbent_accepted_fw
              << " baseline_resolver_mismatch=" << t.baseline_resolver_mismatch
              << " certified_new_fw=" << t.certified_new_fw
              << " displaced_incumbent=" << t.displaced_incumbent
              << " net_extra_fw=" << t.net_extra_fw()
              << " new_fw_boundary=" << t.certified_new_fw_boundary_start
              << " new_fw_mid_fw=" << t.certified_new_fw_mid_fw
              << " eligible_refused_fw=" << t.eligible_refused_fw
              << " subset_cycle_vetoes=" << t.subset_cycle_vetoes
              << " subset_dependency_blocks=" << t.subset_dependency_blocks
              << " ceiling_share=" << t.ceiling_share()
              << " ceiling_per_agent_tick=" << t.ceiling_per_agent_tick()
              << " certificate_rounds=" << t.certificate_rounds
              << " certificate_capped_ticks=" << t.certificate_capped_ticks
              << " platoon_tax_share=" << t.platoon_tax_share()
              << " net_per_agent_tick=" << t.net_extra_fw_per_agent_tick()
              << " compute_us_p50=" << Probe::percentile(p.compute_us, 0.50)
              << " compute_us_p99=" << Probe::percentile(p.compute_us, 0.99)
              << std::endl;
}

// Call AFTER the incumbent executor has filled `agent_command`, and before any
// probe that consumes it. Never mutates it.
inline void tick(SharedEnvironment* env,
                 const std::vector<ExecutionCommand>& agent_command) {
    Probe& p = probe();
    const int n = env->num_of_agents;
    if (n <= 0 || static_cast<int>(agent_command.size()) < n) return;

    const long long idx = p.tick_index++;
    if (idx % sample_every() != 0) {
        ++p.totals.skipped_ticks;
        return;
    }

    p.prev.resize(n);
    p.baseline.resize(n);
    p.staged.resize(n);
    p.in_delay.resize(n);

    for (int i = 0; i < n; ++i) {
        const State& s = env->system_states[i];
        atlas::AgentState& a = p.prev[i];
        a.location = s.location;
        a.timestep = s.timestep;
        a.orientation = s.orientation;
        a.counter_count = s.counter.count;
        a.counter_max = s.counter.maxCount;
        a.current_action = static_cast<atlas::Act>(static_cast<int>(s.current_action));

        const bool delayed = s.delay.inDelay;
        p.in_delay[i] = delayed ? 1 : 0;

        const bool has_staged = !env->staged_actions[i].empty();
        const atlas::Act front =
            has_staged
                ? static_cast<atlas::Act>(static_cast<int>(env->staged_actions[i].front()))
                : atlas::Act::W;
        p.staged[i] = front;

        // A delayed robot is forced to W whatever the executor said, so its
        // baseline is W and it is never eligible: no executor could move it.
        p.baseline[i] =
            (!delayed && agent_command[i] == GO && has_staged) ? front : atlas::Act::W;
    }

    const atlas::GridView grid{env->rows, env->cols, &env->map};
    const auto t0 = std::chrono::steady_clock::now();
    const atlas::TaxTick t =
        atlas::measure_tick(grid, p.prev, p.baseline, p.staged, p.in_delay, p.scratch);
    const auto t1 = std::chrono::steady_clock::now();

    p.totals.accumulate(t);
    p.compute_us.push_back(
        std::chrono::duration_cast<std::chrono::microseconds>(t1 - t0).count());
    if (p.compute_us.size() > 8192) p.compute_us.erase(p.compute_us.begin());

    if (p.totals.ticks % kReportEvery == 0) report(p);
}

}  // namespace AtlasTax

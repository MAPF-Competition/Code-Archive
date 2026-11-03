#pragma once
// P0.5 — the platoon tax: how many forwards does the incumbent executor refuse
// that the official resolver would have accepted?
//
// `default_executor.cpp::mcp` grants GO to a forward only when its target cell's
// TPG queue is empty or headed by that robot. On a same-direction column that is
// the head alone, while `ActionModel::step` accepts the whole column (the boxes
// translate together, relative velocity zero, touching is not overlap). This
// header measures the gap on real ticks. It is a DIAGNOSTIC: nothing here may
// change a command.
//
// THE COUNTERFACTUAL IS A FLEET VECTOR. Flipping robots to GO one at a time
// double-counts twice over: two newly admitted movers can contest one cell, and
// a new mover can displace one the incumbent already had going (the resolver
// runs in agent-id order, so a lower id that was stopped can take a cell a
// higher id was entering). So:
//
//   B = the incumbent's command vector, as ACTIONS (FW, or W where it STOPped)
//   U = B with every ELIGIBLE stopped forward flipped back to FW
//   C = certify(prev, U)      -- the largest prefix-safe subset of U
//
//   certified_new_fw    = |{ i : B[i] != FW  and C[i] == FW }|
//   displaced_incumbent = |{ i : B[i] == FW  and C[i] == W  }|
//   net_extra_fw        = certified_new_fw - displaced_incumbent
//
// `net_extra_fw` is the only honest headline. TaxTotals therefore has no getter
// for `certified_new_fw` alone that could be mistaken for it.
#include <algorithm>
#include <cstdint>
#include <vector>

#include "../core/agent_size.h"
#include "certificate.h"

namespace atlas {

// Reusable buffers. `measure_tick` is called every executor tick for the whole
// episode; a per-call allocation at 10,000 robots is how a diagnostic destroys
// the run it is measuring.
struct TaxScratch {
    std::vector<Act> baseline;      // B
    std::vector<Act> counterfactual;  // U
    // 0 == unbounded. The certificate loop is O(n) rounds of a full resolve, so
    // it must be bounded on a large fleet. A capped certificate is CONSERVATIVE:
    // it admits a subset of an accepted set, so the tax can only be understated.
    int max_certificate_rounds = 8;
};

struct TaxTick {
    // eligibility
    int non_delay_agent_ticks = 0;   // robots the simulator did not force to STOP
    int eligible_stopped_fw = 0;     // non-delayed, staged FW, incumbent STOPped

    // the incumbent, as the resolver sees it
    int incumbent_accepted_fw = 0;
    // The incumbent's OWN vector, vetoed by the resolver. On a real tick this
    // must be zero: a nonzero value means the adapter mistranslated the
    // commands, or the incumbent is issuing motions the simulator refuses. Read
    // it BEFORE reading the tax.
    int baseline_resolver_mismatch = 0;

    // the counterfactual
    int certified_new_fw = 0;
    int displaced_incumbent = 0;
    int net_extra_fw = 0;
    int certified_new_fw_boundary_start = 0;  // counter == 0: starting a new cell
    int certified_new_fw_mid_fw = 0;          // counter > 0: resuming a paused FW
    // Why the eligible forwards that were NOT certified were refused. The
    // certificate's selection is the resolver's own agent-id greedy, so a large
    // `subset_cycle_vetoes` says a smarter subset might admit more, while
    // `subset_dependency_blocks` is mostly geometry (frozen leaders, walls) and
    // no selection can recover it.
    //
    // These replace an earlier `potential_accepted_fw` (forwards accepted by the
    // FIRST resolver pass over U). That counter was worthless: the first pass and
    // the fixed point use the SAME greedy, so it is the identity
    // `incumbent - displaced + certified` and can never reveal a selection loss.
    int eligible_refused_fw = 0;
    int subset_cycle_vetoes = 0;
    int subset_dependency_blocks = 0;

    int certificate_rounds = 0;
    bool certificate_capped = false;

    std::vector<Act> certified;  // C, for cross-checking against the simulator
};

// Episode aggregates. The share and the per-agent-tick rate are the two
// pre-registered gate metrics.
struct TaxTotals {
    long long ticks = 0;
    long long non_delay_agent_ticks = 0;
    long long eligible_stopped_fw = 0;
    long long incumbent_accepted_fw = 0;
    long long baseline_resolver_mismatch = 0;
    long long certified_new_fw = 0;
    long long displaced_incumbent = 0;
    long long certified_new_fw_boundary_start = 0;
    long long certified_new_fw_mid_fw = 0;
    long long eligible_refused_fw = 0;
    long long subset_cycle_vetoes = 0;
    long long subset_dependency_blocks = 0;
    long long certificate_rounds = 0;
    long long certificate_capped_ticks = 0;
    long long skipped_ticks = 0;   // bailed out on the compute budget

    long long net_extra_fw() const {
        return certified_new_fw - displaced_incumbent;
    }

    // net / (what the incumbent already got + what we would add). The max(0, .)
    // is in the DENOMINATOR only: a net-negative episode reports a negative
    // share rather than being laundered into a small positive one.
    double platoon_tax_share() const {
        const long long net = net_extra_fw();
        const long long denom = incumbent_accepted_fw + std::max<long long>(0, net);
        if (denom == 0) return 0.0;
        return static_cast<double>(net) / static_cast<double>(denom);
    }

    double net_extra_fw_per_agent_tick() const {
        if (non_delay_agent_ticks == 0) return 0.0;
        return static_cast<double>(net_extra_fw()) /
               static_cast<double>(non_delay_agent_ticks);
    }

    // The tax if EVERY eligible stopped forward were certified. No executor and
    // no subset selection can beat this: `eligible_stopped_fw` is the whole
    // population a different executor could ever release. When the ceiling is
    // below the gate bar, the branch is closed before any mechanism is built --
    // which is a stronger statement than any measured tax.
    double ceiling_share() const {
        const long long denom = incumbent_accepted_fw + eligible_stopped_fw;
        if (denom == 0) return 0.0;
        return static_cast<double>(eligible_stopped_fw) /
               static_cast<double>(denom);
    }

    double ceiling_per_agent_tick() const {
        if (non_delay_agent_ticks == 0) return 0.0;
        return static_cast<double>(eligible_stopped_fw) /
               static_cast<double>(non_delay_agent_ticks);
    }

    void accumulate(const TaxTick& t) {
        ++ticks;
        non_delay_agent_ticks += t.non_delay_agent_ticks;
        eligible_stopped_fw += t.eligible_stopped_fw;
        incumbent_accepted_fw += t.incumbent_accepted_fw;
        baseline_resolver_mismatch += t.baseline_resolver_mismatch;
        certified_new_fw += t.certified_new_fw;
        displaced_incumbent += t.displaced_incumbent;
        certified_new_fw_boundary_start += t.certified_new_fw_boundary_start;
        certified_new_fw_mid_fw += t.certified_new_fw_mid_fw;
        eligible_refused_fw += t.eligible_refused_fw;
        subset_cycle_vetoes += t.subset_cycle_vetoes;
        subset_dependency_blocks += t.subset_dependency_blocks;
        certificate_rounds += t.certificate_rounds;
        certificate_capped_ticks += t.certificate_capped ? 1 : 0;
    }
};

// `baseline`: the incumbent's command as an ACTION (its staged front where it
// said GO, W where it said STOP).
// `staged`:   each robot's staged front action, whatever the incumbent decided.
// `in_delay`: the simulator's forced-STOP mask; a delayed robot is never
//             eligible, since no executor could have moved it.
// `agent_size` is the TRAILING parameter and its type is AgentSize, so the
// certify()-style footgun (a bare max_rounds literal sliding into the size slot)
// cannot occur here: nothing sits after it to displace, and no numeric literal
// can fill an AgentSize slot. The default therefore restores the development
// agent_size=1.0 profile that the LORR_ATLAS_TAX diagnostic probe relies on
// (src/atlas_tax_probe.h calls this with six positional arguments) WITHOUT
// reopening the footgun -- it is strictly safer than the old `float = 1.0f`.
// This is not one of the four boundary APIs (certify/resolve/current_box/
// tick_motion); those keep NO default so the size must be named at the boundary.
inline TaxTick measure_tick(const GridView& grid,
                            const std::vector<AgentState>& prev,
                            const std::vector<Act>& baseline,
                            const std::vector<Act>& staged,
                            const std::vector<char>& in_delay,
                            TaxScratch& scratch,
                            AgentSize agent_size = AgentSize{1.0f}) {
    const int n = static_cast<int>(prev.size());
    TaxTick t;
    if (n == 0) return t;

    scratch.counterfactual.assign(baseline.begin(), baseline.end());
    for (int i = 0; i < n; ++i) {
        if (!in_delay[i]) ++t.non_delay_agent_ticks;
        const bool stopped_forward =
            !in_delay[i] && staged[i] == Act::FW && baseline[i] != Act::FW;
        if (stopped_forward) {
            ++t.eligible_stopped_fw;
            scratch.counterfactual[i] = Act::FW;
        }
    }

    // The incumbent's own vector, through the resolver. Anything it vetoes here
    // is a bug in the adapter or an unsafe executor -- not a tax.
    const KernelResult base = resolve(grid, prev, baseline, agent_size);
    for (int i = 0; i < n; ++i) {
        if (base.decided[i] == Act::FW) ++t.incumbent_accepted_fw;
        if (baseline[i] != Act::W && base.decided[i] != baseline[i]) {
            ++t.baseline_resolver_mismatch;
        }
    }

    const Certificate cert = certify(grid, prev, scratch.counterfactual,
                                     agent_size,
                                     scratch.max_certificate_rounds);
    t.certificate_rounds = cert.rounds;
    t.certificate_capped = cert.capped;
    t.certified = cert.certified;

    t.subset_cycle_vetoes = cert.first_result.cycle_vetoes;
    t.subset_dependency_blocks = cert.first_result.dependency_blocks;

    for (int i = 0; i < n; ++i) {
        if (baseline[i] != Act::FW && cert.certified[i] == Act::FW) {
            ++t.certified_new_fw;
            // A robot with a counter already running is RESUMING a forward into
            // a cell whose occupant is itself part-way out. A robot at counter 0
            // is starting one. Different mechanisms; only the first needs the
            // leader to have moved.
            if (prev[i].counter_count > 0) {
                ++t.certified_new_fw_mid_fw;
            } else {
                ++t.certified_new_fw_boundary_start;
            }
        }
        if (baseline[i] == Act::FW && cert.certified[i] == Act::W) {
            ++t.displaced_incumbent;
        }
    }
    t.net_extra_fw = t.certified_new_fw - t.displaced_incumbent;
    t.eligible_refused_fw = t.eligible_stopped_fw - t.certified_new_fw;
    return t;
}

}  // namespace atlas

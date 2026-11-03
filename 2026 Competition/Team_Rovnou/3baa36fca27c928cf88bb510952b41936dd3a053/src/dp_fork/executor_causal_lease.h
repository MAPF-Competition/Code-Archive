#pragma once

#include <algorithm>
#include <cstdint>
#include <limits>
#include <vector>

#include "executor_causal_selection.h"

namespace DPFork::ExecutorCausal {

enum class LeaseStatus {
    kIdle,
    kPending,
    kActivated,
    kRealized,
    kExpired,
    kCancelled,
};

struct LeaseState {
    LeaseStatus status = LeaseStatus::kIdle;
    std::uint64_t proposed_generation = 0;
    std::uint64_t last_generation = 0;
    int proposed_timestep = -1;
    int expires_timestep = -1;
    int task_id = -1;
    int task_generation = -1;
    int selected_portal = -1;
    int staged_route_actions = 0;
    int tasks_completed = 0;
    int errands_completed = 0;
    int physical_route_actions = 0;
};

struct LeaseProposal {
    std::uint64_t generation = 0;
    int timestep = -1;
    int horizon_ticks = 0;
    int task_id = -1;
    int task_generation = -1;
    int selected_portal = -1;
};

struct LeaseObservation {
    std::uint64_t generation = 0;
    int timestep = -1;
    int task_id = -1;
    int task_generation = -1;
    int current_cell = -1;
    int staged_route_actions = 0;
    int tasks_completed = 0;
    int errands_completed = 0;
    bool executor_non_worse = false;
    int physical_route_actions = 0;
};

struct LeaseTotals {
    long long proposed = 0;
    long long activated = 0;
    long long realized = 0;
    long long expired = 0;
    long long cancelled = 0;
    long long staged_route_actions = 0;
    long long tasks_completed = 0;
    long long errands_completed = 0;
    long long physical_route_actions = 0;
};

struct ObservedLeaseTaskProgress {
    int tasks_completed = 0;
    int errands_completed = 0;
};

// A task that remains in the pool but is no longer assigned to the leased
// agent was reassigned, not completed by the lease.  A task absent from the
// pool is a terminal TaskManager receipt; otherwise progress is credited only
// while the same task identity remains assigned to the same agent.
inline ObservedLeaseTaskProgress observed_lease_task_progress(
        int lease_task_id, int lease_generation,
        int current_task_id, int current_generation,
        bool leased_task_present, int total_errands,
        int leased_task_generation) {
    if (lease_task_id < 0 || lease_generation < 0) {
        return {};
    }
    if (!leased_task_present) {
        return {1, std::max(0, total_errands - lease_generation)};
    }
    if (total_errands <= 0) return {};
    if (current_task_id != lease_task_id ||
        current_generation != leased_task_generation) {
        return {};
    }
    const int reached = std::clamp(
        leased_task_generation, lease_generation, total_errands);
    return {reached >= total_errands,
            std::max(0, reached - lease_generation)};
}

enum class AdoptionKind {
    kDirectActionWriteback,
    kPairedDeferredRoute,
};

inline bool opens_portal_commitment(AdoptionKind kind) {
    return kind == AdoptionKind::kPairedDeferredRoute;
}

inline bool lease_is_live(const LeaseState& lease) {
    return lease.status == LeaseStatus::kPending ||
           lease.status == LeaseStatus::kActivated;
}

inline bool lease_guidance_can_persist(const LeaseState& lease) {
    return lease.status == LeaseStatus::kIdle ||
           lease.status == LeaseStatus::kRealized;
}

inline bool fleet_can_propose_lease(const std::vector<LeaseState>& leases) {
    return std::none_of(
        leases.begin(), leases.end(),
        [](const LeaseState& lease) { return lease_is_live(lease); });
}

struct RoutePotentialReceipt {
    bool valid = false;
    int candidate_progress = 0;
    int counterfactual_progress = 0;
    int changed_reachable_actions = 0;
    bool candidate_portal_reached = false;
    int candidate_portal_reach_step = -1;
    int candidate_service_completion_step = -1;
    int counterfactual_service_completion_step = -1;
};

inline int route_progress_gain(const RoutePotentialReceipt& receipt) {
    return receipt.candidate_progress - receipt.counterfactual_progress;
}

inline bool service_completion_receipt_equal(
        const RoutePotentialReceipt& first,
        const RoutePotentialReceipt& second) {
    return first.candidate_service_completion_step ==
               second.candidate_service_completion_step &&
           first.counterfactual_service_completion_step ==
               second.counterfactual_service_completion_step;
}

inline bool service_completion_receipt_better(
        const RoutePotentialReceipt& candidate,
        const RoutePotentialReceipt& incumbent) {
    if (candidate.candidate_service_completion_step !=
        incumbent.candidate_service_completion_step) {
        return candidate.candidate_service_completion_step > 0 &&
               (incumbent.candidate_service_completion_step <= 0 ||
                candidate.candidate_service_completion_step <
                    incumbent.candidate_service_completion_step);
    }
    const int candidate_counterfactual =
        candidate.counterfactual_service_completion_step < 0
            ? std::numeric_limits<int>::max()
            : candidate.counterfactual_service_completion_step;
    const int incumbent_counterfactual =
        incumbent.counterfactual_service_completion_step < 0
            ? std::numeric_limits<int>::max()
            : incumbent.counterfactual_service_completion_step;
    return candidate_counterfactual > incumbent_counterfactual;
}

inline bool route_potential_better(
        const RoutePotentialReceipt& candidate,
        const RoutePotentialReceipt& incumbent) {
    if (!service_completion_receipt_equal(candidate, incumbent)) {
        return service_completion_receipt_better(candidate, incumbent);
    }
    if (candidate.candidate_progress != incumbent.candidate_progress) {
        return candidate.candidate_progress > incumbent.candidate_progress;
    }
    return candidate.changed_reachable_actions <
           incumbent.changed_reachable_actions;
}

inline bool paired_service_completion_better(
        const RoutePotentialReceipt& receipt) {
    return receipt.candidate_service_completion_step > 0 &&
           (receipt.counterfactual_service_completion_step < 0 ||
            receipt.candidate_service_completion_step <
                receipt.counterfactual_service_completion_step);
}

inline bool deferred_candidate_admissible(
        const PreviewReceipt& installed_base,
        const PreviewReceipt& installed_candidate,
        const PreviewReceipt& installed_counterfactual,
        const RoutePotentialReceipt& route_potential,
        int portal_changes,
        bool door_congestion_non_worse) {
    // A multi-window route preview is diagnostic until the executor owns that
    // commitment. It may refine an already-winning installed prefix, but it
    // cannot make a prefix tie admissible by itself.
    return route_potential.valid && portal_changes == 1 &&
           door_congestion_non_worse &&
           route_potential.candidate_portal_reached &&
           paired_service_completion_better(route_potential) &&
           installed_candidate.changed_reachable_actions > 0 &&
           route_potential.changed_reachable_actions > 0 &&
           milestone_better(
               installed_candidate.value, installed_base.value) &&
           !milestone_better(
               installed_counterfactual.value,
               installed_candidate.value);
}

inline int bounded_route_lease_horizon_ticks(
        int route_steps, int ticks_per_step,
        int minimum_ticks, int maximum_ticks) {
    if (route_steps <= 0 || ticks_per_step <= 0 || minimum_ticks <= 0 ||
        maximum_ticks < minimum_ticks) {
        return 0;
    }
    const long long route_ticks =
        static_cast<long long>(route_steps) * ticks_per_step;
    return static_cast<int>(std::clamp(
        route_ticks, static_cast<long long>(minimum_ticks),
        static_cast<long long>(maximum_ticks)));
}

inline int bounded_predicted_service_horizon_ticks(
        int service_completion_steps, int ticks_per_step,
        int safety_margin_ticks, int maximum_ticks) {
    if (service_completion_steps <= 0 || ticks_per_step <= 0 ||
        safety_margin_ticks < 0 || maximum_ticks <= 0) {
        return 0;
    }
    const long long predicted_ticks =
        static_cast<long long>(service_completion_steps) * ticks_per_step;
    return static_cast<int>(std::min(
        static_cast<long long>(maximum_ticks),
        predicted_ticks + safety_margin_ticks));
}

inline int service_delay_safety_margin_ticks(
        int communication_window_ticks, int maximum_delay_ticks) {
    return std::max(
        0, std::max(communication_window_ticks, maximum_delay_ticks));
}

inline int service_eval_horizon_cap_ticks(
        int service_window_steps, int ticks_per_step,
        int safety_margin_ticks) {
    if (service_window_steps <= 0 || ticks_per_step <= 0 ||
        safety_margin_ticks < 0) {
        return 0;
    }
    const long long cap =
        static_cast<long long>(service_window_steps) * ticks_per_step +
        safety_margin_ticks;
    return static_cast<int>(std::min(
        cap, static_cast<long long>(std::numeric_limits<int>::max())));
}

inline int first_service_completion_step(
        const std::vector<int>& executed_locations,
        const std::vector<int>& task_chain) {
    if (executed_locations.size() < 2 || task_chain.empty()) return -1;
    for (std::size_t step = 1; step < executed_locations.size(); ++step) {
        if (executed_locations[step] == task_chain.front()) {
            return static_cast<int>(step);
        }
    }
    return -1;
}

inline int staged_route_progress(
        const std::vector<int>& route,
        const std::vector<int>& executed_locations) {
    if (route.empty() || executed_locations.empty()) return 0;
    const auto start = std::find(
        route.begin(), route.end(), executed_locations.front());
    if (start == route.end()) return 0;
    std::size_t cursor = static_cast<std::size_t>(start - route.begin());
    int progress = 0;
    for (std::size_t step = 1; step < executed_locations.size(); ++step) {
        const int location = executed_locations[step];
        if (location == route[cursor]) continue;
        if (cursor + 1 >= route.size() || location != route[cursor + 1]) {
            break;
        }
        ++cursor;
        ++progress;
    }
    return progress;
}

inline RoutePotentialReceipt route_potential_receipt(
        const ExecutorStage::KernelResult& candidate,
        const ExecutorStage::KernelResult& counterfactual,
        const std::vector<int>& route, int selected_portal,
        int changed_agent,
        const std::vector<std::vector<int>>& task_chains) {
    RoutePotentialReceipt receipt;
    if (!candidate.valid || !counterfactual.valid || changed_agent < 0 ||
        changed_agent >= static_cast<int>(candidate.executed_locations.size()) ||
        changed_agent >=
            static_cast<int>(counterfactual.executed_locations.size()) ||
        changed_agent >= static_cast<int>(task_chains.size())) {
        return receipt;
    }
    const std::size_t agent = static_cast<std::size_t>(changed_agent);
    receipt.valid = true;
    receipt.candidate_progress = staged_route_progress(
        route, candidate.executed_locations[agent]);
    receipt.counterfactual_progress = staged_route_progress(
        route, counterfactual.executed_locations[agent]);
    const auto portal = selected_portal < 0
        ? candidate.executed_locations[agent].end()
        : std::find(candidate.executed_locations[agent].begin(),
                    candidate.executed_locations[agent].end(),
                    selected_portal);
    receipt.candidate_portal_reached =
        portal != candidate.executed_locations[agent].end();
    if (receipt.candidate_portal_reached) {
        receipt.candidate_portal_reach_step = static_cast<int>(
            portal - candidate.executed_locations[agent].begin());
    }
    receipt.candidate_service_completion_step =
        first_service_completion_step(
            candidate.executed_locations[agent], task_chains[agent]);
    receipt.counterfactual_service_completion_step =
        first_service_completion_step(
            counterfactual.executed_locations[agent], task_chains[agent]);
    if (agent < candidate.staged_action_codes.size() &&
        agent < counterfactual.staged_action_codes.size()) {
        receipt.changed_reachable_actions = changed_reachable_actions(
            {counterfactual.staged_action_codes[agent]},
            {candidate.staged_action_codes[agent]});
    }
    return receipt;
}

inline LeaseState propose_lease(const LeaseState& current,
                                const LeaseProposal& proposal) {
    if (lease_is_live(current) || proposal.generation == 0 ||
        proposal.timestep < 0 || proposal.horizon_ticks <= 0 ||
        proposal.task_id < 0 || proposal.task_generation < 0 ||
        proposal.selected_portal < 0) {
        return current;
    }
    LeaseState proposed;
    proposed.status = LeaseStatus::kPending;
    proposed.proposed_generation = proposal.generation;
    proposed.last_generation = proposal.generation;
    proposed.proposed_timestep = proposal.timestep;
    proposed.expires_timestep = proposal.timestep + proposal.horizon_ticks;
    proposed.task_id = proposal.task_id;
    proposed.task_generation = proposal.task_generation;
    proposed.selected_portal = proposal.selected_portal;
    return proposed;
}

inline LeaseState observe_lease(const LeaseState& current,
                                const LeaseObservation& observation) {
    if (!lease_is_live(current) ||
        observation.generation <= current.last_generation) {
        return current;
    }

    LeaseState observed = current;
    observed.last_generation = observation.generation;
    observed.staged_route_actions +=
        std::max(0, observation.staged_route_actions);
    observed.physical_route_actions +=
        std::max(0, observation.physical_route_actions);
    const bool physically_activated = observed.physical_route_actions > 0;
    if (physically_activated) {
        observed.tasks_completed +=
            std::max(0, observation.tasks_completed);
        observed.errands_completed +=
            std::max(0, observation.errands_completed);
    }
    // A milestone is attributable only after a task/plan-bound physical route
    // receipt.  Staging preview and naturally occurring task progress are not
    // executor adoption evidence.
    if (physically_activated &&
        (observed.tasks_completed > 0 || observed.errands_completed > 0)) {
        observed.status = LeaseStatus::kRealized;
        return observed;
    }
    if (!observation.executor_non_worse) {
        observed.status = LeaseStatus::kCancelled;
        return observed;
    }
    if (observation.task_id != current.task_id ||
        observation.task_generation != current.task_generation) {
        observed.status = LeaseStatus::kCancelled;
        return observed;
    }
    if (observation.timestep >= current.expires_timestep) {
        observed.status = LeaseStatus::kExpired;
        return observed;
    }
    if (physically_activated) {
        observed.status = LeaseStatus::kActivated;
    }
    return observed;
}

inline LeaseTotals with_lease_transition(
        const LeaseTotals& current,
        const LeaseState& before,
        const LeaseState& after) {
    LeaseTotals totals = current;
    if (before.status == LeaseStatus::kIdle &&
        after.status == LeaseStatus::kPending) {
        ++totals.proposed;
    }
    if (before.status == LeaseStatus::kPending &&
        (after.status == LeaseStatus::kActivated ||
         (after.status == LeaseStatus::kRealized &&
          after.physical_route_actions > 0))) {
        ++totals.activated;
    }
    if (before.status != LeaseStatus::kRealized &&
        after.status == LeaseStatus::kRealized) {
        ++totals.realized;
    }
    if (before.status != LeaseStatus::kExpired &&
        after.status == LeaseStatus::kExpired) {
        ++totals.expired;
    }
    if (before.status != LeaseStatus::kCancelled &&
        after.status == LeaseStatus::kCancelled) {
        ++totals.cancelled;
    }
    totals.staged_route_actions += std::max(
        0, after.staged_route_actions - before.staged_route_actions);
    totals.tasks_completed +=
        std::max(0, after.tasks_completed - before.tasks_completed);
    totals.errands_completed +=
        std::max(0, after.errands_completed - before.errands_completed);
    totals.physical_route_actions += std::max(
        0, after.physical_route_actions - before.physical_route_actions);
    return totals;
}

}  // namespace DPFork::ExecutorCausal

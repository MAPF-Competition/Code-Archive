#pragma once

// Deterministic, value-oriented Phase-C admission for pre-open rematching.
// A tentative one-to-one assignment may contain task swaps/chains. Those
// transitions are committed as atomic connected components so a guide-churn
// budget can never split a valid permutation and create duplicate ownership.

#include <algorithm>
#include <limits>
#include <numeric>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace dp_fork::preopen {

struct ChurnCommitResult {
    std::vector<int> schedule;
    int invalidated_guides = 0;
    bool valid = true;
};

// The framework may finish a task while the scheduler works on its private
// copy and clears that holder in the shared schedule. Completed incumbent task
// ids must win over the stale copy at commit, wherever the tentative matching
// moved them. A newly free agent may still receive a different task.
inline std::vector<int> merge_framework_completions(
    const std::vector<int>& entry_schedule,
    const std::vector<int>& framework_schedule,
    const std::vector<int>& tentative_schedule) {
    if (entry_schedule.size() != framework_schedule.size() ||
        entry_schedule.size() != tentative_schedule.size()) {
        return entry_schedule;
    }
    std::unordered_set<int> completed_tasks;
    for (int agent = 0; agent < static_cast<int>(entry_schedule.size()); ++agent) {
        if (entry_schedule[agent] >= 0 && framework_schedule[agent] < 0) {
            completed_tasks.insert(entry_schedule[agent]);
        }
    }
    std::vector<int> merged = tentative_schedule;
    for (int& task : merged) {
        if (completed_tasks.find(task) != completed_tasks.end()) task = -1;
    }
    return merged;
}

namespace churn_commit_detail {

inline bool has_unique_tasks(const std::vector<int>& schedule) {
    std::unordered_set<int> tasks;
    for (int task : schedule) {
        if (task >= 0 && !tasks.insert(task).second) return false;
    }
    return true;
}

class DisjointSet {
public:
    explicit DisjointSet(int size) : parent_(size), rank_(size, 0) {
        std::iota(parent_.begin(), parent_.end(), 0);
    }

    int find(int value) {
        while (parent_[value] != value) {
            parent_[value] = parent_[parent_[value]];
            value = parent_[value];
        }
        return value;
    }

    void unite(int lhs, int rhs) {
        lhs = find(lhs);
        rhs = find(rhs);
        if (lhs == rhs) return;
        if (rank_[lhs] < rank_[rhs]) std::swap(lhs, rhs);
        parent_[rhs] = lhs;
        if (rank_[lhs] == rank_[rhs]) ++rank_[lhs];
    }

private:
    std::vector<int> parent_;
    std::vector<int> rank_;
};

struct Transition {
    int agent = -1;
    int old_task = -1;
    int new_task = -1;
    double gain = 0.0;
    int invalidations = 0;
};

struct Component {
    std::vector<int> transition_indices;
    double gain = 0.0;
    int invalidations = 0;
    int first_agent = -1;
};

inline std::vector<Transition> collect_transitions(
    const std::vector<int>& original,
    const std::vector<int>& tentative,
    const std::vector<double>& original_cost,
    const std::vector<double>& tentative_cost) {
    std::vector<Transition> transitions;
    transitions.reserve(original.size());
    for (int agent = 0; agent < static_cast<int>(original.size()); ++agent) {
        if (original[agent] == tentative[agent]) continue;
        transitions.push_back({agent, original[agent], tentative[agent],
                               original_cost[agent] - tentative_cost[agent],
                               original[agent] >= 0 ? 1 : 0});
    }
    return transitions;
}

inline std::vector<Component> build_components(
    const std::vector<int>& original,
    const std::vector<Transition>& transitions) {
    std::unordered_map<int, int> transition_of_agent;
    for (int i = 0; i < static_cast<int>(transitions.size()); ++i) {
        transition_of_agent.emplace(transitions[i].agent, i);
    }
    std::unordered_map<int, int> old_owner;
    for (int agent = 0; agent < static_cast<int>(original.size()); ++agent) {
        if (original[agent] >= 0) old_owner.emplace(original[agent], agent);
    }

    DisjointSet components(static_cast<int>(transitions.size()));
    for (int i = 0; i < static_cast<int>(transitions.size()); ++i) {
        const auto owner = old_owner.find(transitions[i].new_task);
        if (owner == old_owner.end()) continue;
        const auto linked = transition_of_agent.find(owner->second);
        if (linked != transition_of_agent.end()) components.unite(i, linked->second);
    }

    std::unordered_map<int, int> component_index;
    std::vector<Component> result;
    for (int i = 0; i < static_cast<int>(transitions.size()); ++i) {
        const int root = components.find(i);
        auto inserted = component_index.emplace(root, static_cast<int>(result.size()));
        if (inserted.second) result.push_back(Component{});
        Component& component = result[inserted.first->second];
        component.transition_indices.push_back(i);
        component.gain += transitions[i].gain;
        component.invalidations += transitions[i].invalidations;
        if (component.first_agent < 0 ||
            transitions[i].agent < component.first_agent) {
            component.first_agent = transitions[i].agent;
        }
    }
    return result;
}

struct BudgetCandidates {
    std::vector<int> indices;
    int total_invalidations = 0;
};

inline BudgetCandidates collect_budget_candidates(
    const std::vector<Component>& components) {
    BudgetCandidates result;
    for (int i = 0; i < static_cast<int>(components.size()); ++i) {
        if (components[i].invalidations > 0 && components[i].gain > 0.0) {
            result.indices.push_back(i);
            result.total_invalidations += components[i].invalidations;
        }
    }
    std::sort(result.indices.begin(), result.indices.end(), [&](int lhs, int rhs) {
        return components[lhs].first_agent < components[rhs].first_agent;
    });
    return result;
}

inline std::vector<int> select_budgeted_components(
    const std::vector<Component>& components, int budget) {
    const BudgetCandidates candidate_set =
        collect_budget_candidates(components);
    const std::vector<int>& candidates = candidate_set.indices;
    if (budget >= candidate_set.total_invalidations) return candidates;

    const int count = static_cast<int>(candidates.size());
    const int width = budget + 1;
    const double unreachable = -std::numeric_limits<double>::infinity();
    std::vector<double> gains(static_cast<std::size_t>(count + 1) * width,
                              unreachable);
    std::vector<char> take(static_cast<std::size_t>(count + 1) * width, 0);
    gains[0] = 0.0;
    for (int i = 0; i < count; ++i) {
        const Component& component = components[candidates[i]];
        for (int used = 0; used <= budget; ++used) {
            const std::size_t current = static_cast<std::size_t>(i) * width + used;
            const std::size_t next = static_cast<std::size_t>(i + 1) * width + used;
            gains[next] = gains[current];
            if (used < component.invalidations) continue;
            const std::size_t previous = current - component.invalidations;
            if (gains[previous] == unreachable) continue;
            const double candidate_gain = gains[previous] + component.gain;
            if (candidate_gain > gains[next]) {
                gains[next] = candidate_gain;
                take[next] = 1;
            }
        }
    }

    int used = 0;
    for (int value = 1; value <= budget; ++value) {
        const std::size_t best = static_cast<std::size_t>(count) * width + used;
        const std::size_t candidate = static_cast<std::size_t>(count) * width + value;
        if (gains[candidate] > gains[best]) used = value;
    }
    std::vector<int> selected;
    for (int i = count; i > 0; --i) {
        const std::size_t state = static_cast<std::size_t>(i) * width + used;
        if (take[state] == 0) continue;
        const int component_index = candidates[i - 1];
        selected.push_back(component_index);
        used -= components[component_index].invalidations;
    }
    std::reverse(selected.begin(), selected.end());
    return selected;
}

}  // namespace churn_commit_detail

inline ChurnCommitResult commit_with_churn_budget(
    const std::vector<int>& original,
    const std::vector<int>& tentative,
    const std::vector<double>& original_cost,
    const std::vector<double>& tentative_cost,
    int churn_budget) {
    if (original.size() != tentative.size() ||
        original.size() != original_cost.size() ||
        original.size() != tentative_cost.size() ||
        !churn_commit_detail::has_unique_tasks(original) ||
        !churn_commit_detail::has_unique_tasks(tentative)) {
        return {original, 0, false};
    }
    if (churn_budget <= 0) return {tentative, 0, true};

    const auto transitions = churn_commit_detail::collect_transitions(
        original, tentative, original_cost, tentative_cost);
    const auto components =
        churn_commit_detail::build_components(original, transitions);
    const auto selected = churn_commit_detail::select_budgeted_components(
        components, churn_budget);
    std::vector<char> should_apply(components.size(), 0);
    for (int component_index : selected) should_apply[component_index] = 1;
    for (int i = 0; i < static_cast<int>(components.size()); ++i) {
        if (components[i].invalidations == 0) should_apply[i] = 1;
    }

    std::vector<int> committed = original;
    int invalidated = 0;
    for (int i = 0; i < static_cast<int>(components.size()); ++i) {
        if (should_apply[i] == 0) continue;
        const auto& component = components[i];
        for (int transition_index : component.transition_indices) {
            const auto& transition = transitions[transition_index];
            committed[transition.agent] = transition.new_task;
        }
        invalidated += component.invalidations;
    }
    if (!churn_commit_detail::has_unique_tasks(committed)) {
        return {original, 0, false};
    }
    return {std::move(committed), invalidated, true};
}

}  // namespace dp_fork::preopen

#pragma once

// Parallel full-assignment search over an immutable pre-open cost matrix. The
// one-worker path remains the exact Hungarian reference. Multi-worker mode
// keeps one Hungarian-seeded clone for bounded matrices; large batches give
// every clone an independently seeded feasible assignment before deadline-aware
// simulated annealing.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <random>
#include <set>
#include <unordered_set>
#include <utility>
#include <vector>

namespace dp_fork::preopen::assignment_anneal {

inline constexpr int kTransitionsPerChain = 512;
inline constexpr int kTransitionsPerRow = 2;
inline constexpr int kLargeTransitionsPerRow = 8;
inline constexpr std::size_t kLargeBatchThreshold = 256U;
inline constexpr int kMaxTransitionsPerChain = 16384;
inline constexpr double kInitialTemperatureFraction = 0.02;
inline constexpr double kFinalTemperatureFraction = 0.001;
inline constexpr double kBlockedCost = 5.0e11;
inline constexpr std::size_t kWorstAssignmentWeightDivisor = 8U;
inline constexpr int kMaxProposalAttempts = 16;
inline constexpr std::size_t kGreedyChoiceWidth = 4U;
inline constexpr int kDeadlinePollStride = 8;

using TimePoint = std::chrono::steady_clock::time_point;

inline int transition_count_for_rows(std::size_t row_count) {
    const int transitions_per_row = row_count > kLargeBatchThreshold
        ? kLargeTransitionsPerRow
        : kTransitionsPerRow;
    const std::size_t scaled = row_count * static_cast<std::size_t>(
        transitions_per_row);
    return static_cast<int>(std::min<std::size_t>(
        kMaxTransitionsPerChain,
        std::max<std::size_t>(kTransitionsPerChain, scaled)));
}

inline bool uses_reference_clone(std::size_t row_count) {
    return row_count <= kLargeBatchThreshold;
}

struct ChainResult {
    std::vector<int> best_assignment;
    double best_energy = std::numeric_limits<double>::infinity();
    int transitions = 0;
    int accepts = 0;
    std::vector<std::uint64_t> visited_hashes;
};

struct HungarianWorkspace {
    explicit HungarianWorkspace(int rows, int columns)
        : row_potential(static_cast<std::size_t>(rows + 1), 0.0),
          column_potential(static_cast<std::size_t>(columns + 1), 0.0),
          column_owner(static_cast<std::size_t>(columns + 1), 0),
          previous_column(static_cast<std::size_t>(columns + 1), 0) {}

    std::vector<double> row_potential;
    std::vector<double> column_potential;
    std::vector<int> column_owner;
    std::vector<int> previous_column;
};

inline void update_hungarian_potentials(
    HungarianWorkspace& workspace, std::vector<double>& minimum,
    const std::vector<char>& used, int columns, double delta) {
    for (int column = 0; column <= columns; ++column) {
        if (used[column]) {
            workspace.row_potential[workspace.column_owner[column]] += delta;
            workspace.column_potential[column] -= delta;
        } else {
            minimum[column] -= delta;
        }
    }
}

inline bool augment_hungarian_row(
    const std::vector<std::vector<double>>& cost, int row,
    HungarianWorkspace& workspace, TimePoint deadline) {
    const int columns = static_cast<int>(cost.front().size());
    constexpr double kHungarianInfinity = 1.0e100;
    workspace.column_owner[0] = row;
    int current_column = 0;
    std::vector<double> minimum(columns + 1, kHungarianInfinity);
    std::vector<char> used(columns + 1, 0);
    do {
        if (std::chrono::steady_clock::now() >= deadline) return false;
        used[current_column] = 1;
        const int current_row = workspace.column_owner[current_column];
        double delta = kHungarianInfinity;
        int next_column = 0;
        for (int column = 1; column <= columns; ++column) {
            if (used[column]) continue;
            const double reduced = cost[current_row - 1][column - 1] -
                workspace.row_potential[current_row] -
                workspace.column_potential[column];
            if (reduced < minimum[column]) {
                minimum[column] = reduced;
                workspace.previous_column[column] = current_column;
            }
            if (minimum[column] < delta) {
                delta = minimum[column];
                next_column = column;
            }
        }
        if (!std::isfinite(delta)) return false;
        update_hungarian_potentials(
            workspace, minimum, used, columns, delta);
        current_column = next_column;
    } while (workspace.column_owner[current_column] != 0);
    do {
        const int previous = workspace.previous_column[current_column];
        workspace.column_owner[current_column] =
            workspace.column_owner[previous];
        current_column = previous;
    } while (current_column != 0);
    return true;
}

inline std::vector<int> hungarian_assignment_until(
    const std::vector<std::vector<double>>& cost, TimePoint deadline) {
    const int rows = static_cast<int>(cost.size());
    if (rows == 0) return {};
    const int columns = static_cast<int>(cost.front().size());
    if (columns < rows || std::chrono::steady_clock::now() >= deadline) return {};

    HungarianWorkspace workspace(rows, columns);
    for (int row = 1; row <= rows; ++row) {
        if (!augment_hungarian_row(cost, row, workspace, deadline)) return {};
    }
    std::vector<int> assignment(static_cast<std::size_t>(rows), -1);
    for (int column = 1; column <= columns; ++column) {
        const int row = workspace.column_owner[column];
        if (row > 0 && row <= rows) assignment[row - 1] = column - 1;
    }
    return assignment;
}

inline std::uint64_t assignment_hash(const std::vector<int>& assignment) {
    std::uint64_t hash = 0;
    for (std::size_t row = 0; row < assignment.size(); ++row) {
        std::uint64_t value =
            (static_cast<std::uint64_t>(row + 1U) << 32U) ^
            static_cast<std::uint32_t>(assignment[row] + 1);
        value ^= value >> 30U;
        value *= 0xBF58476D1CE4E5B9ULL;
        value ^= value >> 27U;
        value *= 0x94D049BB133111EBULL;
        value ^= value >> 31U;
        hash ^= value;
    }
    return hash;
}

inline std::uint64_t assignment_position_hash(std::size_t row, int column) {
    std::uint64_t value =
        (static_cast<std::uint64_t>(row + 1U) << 32U) ^
        static_cast<std::uint32_t>(column + 1);
    value ^= value >> 30U;
    value *= 0xBF58476D1CE4E5B9ULL;
    value ^= value >> 27U;
    value *= 0x94D049BB133111EBULL;
    value ^= value >> 31U;
    return value;
}

inline double worst_assignment_weight(std::size_t row_count) {
    return static_cast<double>(std::max<std::size_t>(
        1U, row_count / kWorstAssignmentWeightDivisor));
}

inline bool finite_pair_cost(const std::vector<std::vector<double>>& cost,
                             int row, int column);

inline double balanced_energy(
    const std::vector<std::vector<double>>& cost,
    const std::vector<int>& assignment) {
    if (assignment.size() != cost.size()) {
        return std::numeric_limits<double>::infinity();
    }

    double total = 0.0;
    double worst = 0.0;
    for (std::size_t row = 0; row < assignment.size(); ++row) {
        const int column = assignment[row];
        if (column < 0 || column >= static_cast<int>(cost[row].size())) {
            return std::numeric_limits<double>::infinity();
        }
        const double value = cost[row][static_cast<std::size_t>(column)];
        if (!std::isfinite(value) || value >= kBlockedCost) {
            return std::numeric_limits<double>::infinity();
        }
        total += value;
        worst = std::max(worst, value);
    }

    return total + worst_assignment_weight(assignment.size()) * worst;
}

struct AssignmentState {
    AssignmentState(const std::vector<std::vector<double>>& cost,
                    std::vector<int> initial_assignment)
        : assignment(std::move(initial_assignment)),
          owners(cost.empty() ? 0U : cost.front().size(), -1),
          row_costs(assignment.size(), 0.0),
          hash(assignment_hash(assignment)) {
        valid = assignment.size() == cost.size();
        for (std::size_t row = 0; valid && row < assignment.size(); ++row) {
            const int column = assignment[row];
            if (!finite_pair_cost(cost, static_cast<int>(row), column) ||
                owners[static_cast<std::size_t>(column)] >= 0) {
                valid = false;
                break;
            }
            owners[static_cast<std::size_t>(column)] = static_cast<int>(row);
            row_costs[row] = cost[row][static_cast<std::size_t>(column)];
            ordered_costs.insert(row_costs[row]);
            total += row_costs[row];
        }
    }

    double energy() const {
        if (!valid || ordered_costs.empty()) {
            return std::numeric_limits<double>::infinity();
        }
        return total + worst_assignment_weight(assignment.size()) *
            *ordered_costs.rbegin();
    }

    std::vector<int> assignment;
    std::vector<int> owners;
    std::vector<double> row_costs;
    std::multiset<double> ordered_costs;
    double total = 0.0;
    std::uint64_t hash = 0;
    bool valid = false;
};

struct ColumnProposal {
    bool valid = false;
    int first_row = -1;
    int second_row = -1;
    int target_column = -1;
    int first_old_column = -1;
    double first_new_cost = 0.0;
    double second_new_cost = 0.0;
    double energy = std::numeric_limits<double>::infinity();
    std::uint64_t hash = 0;
};

inline double worst_cost_after_replacements(
    const AssignmentState& state, double first_removed,
    double second_removed, bool has_second, double first_added,
    double second_added) {
    bool skipped_first = false;
    bool skipped_second = !has_second;
    double remaining_worst = 0.0;
    for (auto cost = state.ordered_costs.rbegin();
         cost != state.ordered_costs.rend(); ++cost) {
        if (!skipped_first && *cost == first_removed) {
            skipped_first = true;
            continue;
        }
        if (!skipped_second && *cost == second_removed) {
            skipped_second = true;
            continue;
        }
        remaining_worst = *cost;
        break;
    }
    return std::max({remaining_worst, first_added,
                     has_second ? second_added : 0.0});
}

inline ColumnProposal make_column_proposal(
    const std::vector<std::vector<double>>& cost,
    const AssignmentState& state, int first_row, int target_column) {
    ColumnProposal proposal;
    proposal.hash = state.hash;
    if (!state.valid || first_row < 0 ||
        first_row >= static_cast<int>(state.assignment.size()) ||
        target_column < 0 ||
        target_column >= static_cast<int>(state.owners.size())) {
        return proposal;
    }
    const int first_old = state.assignment[static_cast<std::size_t>(first_row)];
    if (target_column == first_old ||
        !finite_pair_cost(cost, first_row, target_column)) {
        return proposal;
    }
    const int second_row = state.owners[static_cast<std::size_t>(target_column)];
    if (second_row >= 0 &&
        !finite_pair_cost(cost, second_row, first_old)) {
        return proposal;
    }

    proposal.valid = true;
    proposal.first_row = first_row;
    proposal.second_row = second_row;
    proposal.target_column = target_column;
    proposal.first_old_column = first_old;
    proposal.first_new_cost =
        cost[static_cast<std::size_t>(first_row)]
            [static_cast<std::size_t>(target_column)];
    const bool has_second = second_row >= 0;
    const double second_removed = has_second
        ? state.row_costs[static_cast<std::size_t>(second_row)]
        : 0.0;
    proposal.second_new_cost = has_second
        ? cost[static_cast<std::size_t>(second_row)]
              [static_cast<std::size_t>(first_old)]
        : 0.0;
    const double new_total = state.total -
        state.row_costs[static_cast<std::size_t>(first_row)] -
        second_removed + proposal.first_new_cost + proposal.second_new_cost;
    const double new_worst = worst_cost_after_replacements(
        state, state.row_costs[static_cast<std::size_t>(first_row)],
        second_removed, has_second, proposal.first_new_cost,
        proposal.second_new_cost);
    proposal.energy = new_total +
        worst_assignment_weight(state.assignment.size()) * new_worst;
    proposal.hash ^= assignment_position_hash(first_row, first_old) ^
        assignment_position_hash(first_row, target_column);
    if (has_second) {
        proposal.hash ^= assignment_position_hash(second_row, target_column) ^
            assignment_position_hash(second_row, first_old);
    }
    return proposal;
}

inline void replace_ordered_cost(std::multiset<double>& ordered_costs,
                                 double old_cost, double new_cost) {
    const auto old = ordered_costs.find(old_cost);
    if (old != ordered_costs.end()) ordered_costs.erase(old);
    ordered_costs.insert(new_cost);
}

inline void commit_proposal(AssignmentState& state,
                            const ColumnProposal& proposal) {
    if (!proposal.valid) return;
    const std::size_t first = static_cast<std::size_t>(proposal.first_row);
    const double first_old_cost = state.row_costs[first];
    state.total += proposal.first_new_cost - first_old_cost;
    replace_ordered_cost(state.ordered_costs, first_old_cost,
                         proposal.first_new_cost);
    state.assignment[first] = proposal.target_column;
    state.row_costs[first] = proposal.first_new_cost;
    state.owners[static_cast<std::size_t>(proposal.target_column)] =
        proposal.first_row;

    if (proposal.second_row >= 0) {
        const std::size_t second =
            static_cast<std::size_t>(proposal.second_row);
        const double second_old_cost = state.row_costs[second];
        state.total += proposal.second_new_cost - second_old_cost;
        replace_ordered_cost(state.ordered_costs, second_old_cost,
                             proposal.second_new_cost);
        state.assignment[second] = proposal.first_old_column;
        state.row_costs[second] = proposal.second_new_cost;
        state.owners[static_cast<std::size_t>(proposal.first_old_column)] =
            proposal.second_row;
    } else {
        state.owners[static_cast<std::size_t>(proposal.first_old_column)] = -1;
    }
    state.hash = proposal.hash;
}

inline std::uint32_t chain_seed(long long window_index, int chain_index) {
    std::uint64_t value = static_cast<std::uint64_t>(window_index + 1) *
        0x9E3779B97F4A7C15ULL;
    value += static_cast<std::uint64_t>(chain_index + 1);
    value ^= value >> 30;
    value *= 0xBF58476D1CE4E5B9ULL;
    value ^= value >> 27;
    value *= 0x94D049BB133111EBULL;
    value ^= value >> 31;
    return static_cast<std::uint32_t>(value ^ (value >> 32));
}

inline double unit_random(std::mt19937& random) {
    return static_cast<double>(random() >> 8) * (1.0 / 16777216.0);
}

inline bool metropolis_accept(double proposal, double current,
                              double temperature, double draw) {
    if (proposal <= current) return true;
    if (!std::isfinite(proposal) || temperature <= 0.0) return false;
    return draw < std::exp((current - proposal) / temperature);
}

inline bool finite_pair_cost(const std::vector<std::vector<double>>& cost,
                             int row, int column) {
    if (row < 0 || row >= static_cast<int>(cost.size())) return false;
    if (column < 0 || column >= static_cast<int>(cost[row].size())) return false;
    const double value = cost[row][static_cast<std::size_t>(column)];
    return std::isfinite(value) && value < kBlockedCost;
}

inline void insert_greedy_candidate(
    std::vector<std::pair<double, int>>& candidates,
    std::pair<double, int> candidate) {
    const auto position = std::lower_bound(candidates.begin(), candidates.end(),
                                           candidate);
    candidates.insert(position, candidate);
    if (candidates.size() > kGreedyChoiceWidth) candidates.pop_back();
}

inline std::vector<int> randomized_feasible_assignment(
    const std::vector<std::vector<double>>& cost,
    std::uint32_t seed,
    TimePoint deadline = TimePoint::max()) {
    if (cost.empty()) return {};
    const std::size_t column_count = cost.front().size();
    std::vector<int> row_order(cost.size());
    std::iota(row_order.begin(), row_order.end(), 0);
    std::mt19937 random(seed);
    std::shuffle(row_order.begin(), row_order.end(), random);

    std::vector<char> claimed(column_count, 0);
    std::vector<int> assignment(cost.size(), -1);
    for (int row : row_order) {
        if (std::chrono::steady_clock::now() >= deadline) return {};
        std::vector<std::pair<double, int>> candidates;
        candidates.reserve(kGreedyChoiceWidth + 1U);
        for (std::size_t column = 0; column < column_count; ++column) {
            if (claimed[column] ||
                !finite_pair_cost(cost, row, static_cast<int>(column))) {
                continue;
            }
            insert_greedy_candidate(
                candidates, {cost[static_cast<std::size_t>(row)][column],
                             static_cast<int>(column)});
        }
        if (candidates.empty()) return {};
        const std::size_t choice = random() % candidates.size();
        assignment[static_cast<std::size_t>(row)] = candidates[choice].second;
        claimed[static_cast<std::size_t>(candidates[choice].second)] = 1;
    }
    return assignment;
}

inline std::vector<int> shared_feasible_columns(
    const std::vector<std::vector<double>>& cost) {
    if (cost.empty()) return {};
    const std::size_t row_count = cost.size();
    const std::size_t column_count = cost.front().size();
    std::vector<int> columns;
    columns.reserve(row_count);
    for (std::size_t reverse = 0;
         reverse < column_count && columns.size() < row_count; ++reverse) {
        const int column = static_cast<int>(column_count - reverse - 1U);
        bool shared = true;
        for (std::size_t row = 0; row < row_count; ++row) {
            if (!finite_pair_cost(cost, static_cast<int>(row), column)) {
                shared = false;
                break;
            }
        }
        if (shared) columns.push_back(column);
    }
    if (columns.size() != row_count) return {};
    std::reverse(columns.begin(), columns.end());
    return columns;
}

inline std::vector<int> randomized_shared_assignment(
    const std::vector<int>& shared_columns, std::size_t row_count,
    std::uint32_t seed) {
    if (shared_columns.size() < row_count) return {};
    std::vector<int> assignment(shared_columns.begin(),
                                shared_columns.begin() + row_count);
    std::mt19937 random(seed);
    std::shuffle(assignment.begin(), assignment.end(), random);
    return assignment;
}

inline double anneal_temperature(double initial_temperature, int transition,
                                 int transition_count) {
    const double progress = transition_count > 1
        ? static_cast<double>(transition) /
            static_cast<double>(transition_count - 1)
        : 1.0;
    return initial_temperature * std::pow(kFinalTemperatureFraction, progress);
}

inline ColumnProposal make_random_proposal(
    const std::vector<std::vector<double>>& cost,
    const AssignmentState& state, std::mt19937& random) {
    ColumnProposal proposal;
    proposal.hash = state.hash;
    if (state.assignment.empty() || state.owners.empty()) return proposal;
    const int row_count = static_cast<int>(state.assignment.size());
    const std::size_t column_count = state.owners.size();
    const int attempt_count = std::min(kMaxProposalAttempts, row_count);
    for (int attempt = 0; attempt < attempt_count; ++attempt) {
        const int row = static_cast<int>(random() % row_count);
        const std::size_t start = random() % column_count;
        for (std::size_t offset = 0; offset < column_count; ++offset) {
            const int column =
                static_cast<int>((start + offset) % column_count);
            proposal = make_column_proposal(cost, state, row, column);
            if (proposal.valid) return proposal;
        }
    }
    return proposal;
}

inline ChainResult run_chain(
    const std::vector<std::vector<double>>& cost,
    const std::vector<int>& initial_assignment,
    std::uint32_t seed,
    int transition_count = kTransitionsPerChain,
    TimePoint deadline = TimePoint::max()) {
    ChainResult result;
    AssignmentState state(cost, initial_assignment);
    result.best_assignment = state.assignment;
    result.best_energy = state.energy();
    result.visited_hashes.reserve(
        static_cast<std::size_t>(std::max(0, transition_count)) + 1U);
    result.visited_hashes.push_back(state.hash);

    if (initial_assignment.size() < 2U || !std::isfinite(result.best_energy)) {
        return result;
    }

    const double initial_temperature = std::max(
        1.0, std::abs(result.best_energy) * kInitialTemperatureFraction);
    std::mt19937 random(seed);

    for (int transition = 0; transition < transition_count; ++transition) {
        if (transition % kDeadlinePollStride == 0 &&
            std::chrono::steady_clock::now() >= deadline) {
            break;
        }
        const ColumnProposal proposal = make_random_proposal(
            cost, state, random);
        result.visited_hashes.push_back(proposal.hash);
        ++result.transitions;

        if (!proposal.valid) continue;

        const double temperature = anneal_temperature(
            initial_temperature, transition, transition_count);
        if (!metropolis_accept(proposal.energy, state.energy(), temperature,
                               unit_random(random))) {
            continue;
        }
        commit_proposal(state, proposal);
        ++result.accepts;
        if (state.energy() < result.best_energy) {
            result.best_energy = state.energy();
            result.best_assignment = state.assignment;
        }
    }
    return result;
}

inline ChainResult run_full_clone(
    const std::vector<std::vector<double>>& cost,
    std::uint32_t seed,
    int transition_count,
    TimePoint deadline = TimePoint::max(),
    const std::vector<int>* shared_columns = nullptr) {
    const std::vector<int> initial = shared_columns != nullptr &&
            !shared_columns->empty()
        ? randomized_shared_assignment(*shared_columns, cost.size(), seed)
        : randomized_feasible_assignment(cost, seed, deadline);
    return run_chain(cost, initial, seed, transition_count, deadline);
}

inline int unique_initial_assignment_count(
    const std::vector<ChainResult>& results) {
    std::unordered_set<std::uint64_t> unique_hashes;
    for (const ChainResult& result : results) {
        if (!result.visited_hashes.empty() &&
            std::isfinite(result.best_energy)) {
            unique_hashes.insert(result.visited_hashes.front());
        }
    }
    return static_cast<int>(unique_hashes.size());
}

inline int unique_assignment_count(const std::vector<ChainResult>& results) {
    std::unordered_set<std::uint64_t> unique_hashes;
    for (const ChainResult& result : results) {
        unique_hashes.insert(result.visited_hashes.begin(),
                             result.visited_hashes.end());
    }
    return static_cast<int>(unique_hashes.size());
}

inline const ChainResult* best_chain(const std::vector<ChainResult>& results) {
    const ChainResult* best = nullptr;
    for (const ChainResult& candidate : results) {
        if (!std::isfinite(candidate.best_energy)) continue;
        if (best == nullptr || candidate.best_energy < best->best_energy ||
            (candidate.best_energy == best->best_energy &&
             assignment_hash(candidate.best_assignment) <
                 assignment_hash(best->best_assignment))) {
            best = &candidate;
        }
    }
    return best;
}

}  // namespace dp_fork::preopen::assignment_anneal

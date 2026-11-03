#include "lorr_lib/Assignment.h"

#include <algorithm>
#include <limits>
#include <unordered_map>
#include <vector>

namespace lorr {

// O(n^3) Hungarian. Input: dense cost matrix n_rows x n_cols with n_rows <= n_cols.
// Output: for each row, the column index of the assignment (or -1).
// For unbalanced problems (more rows than cols), extra rows are unassigned.
static std::vector<int> hungarian_dense(const std::vector<std::vector<float>>& cost) {
    if (cost.empty()) return {};
    int n_rows = (int)cost.size();
    int n_cols = (int)cost[0].size();
    int n = std::max(n_rows, n_cols);
    const float INF = std::numeric_limits<float>::infinity();

    // Square cost matrix padded with INF (unassignable)
    std::vector<std::vector<float>> c(n + 1, std::vector<float>(n + 1, 0.0f));
    for (int i = 1; i <= n; ++i) {
        for (int j = 1; j <= n; ++j) {
            if (i - 1 >= n_rows || j - 1 >= n_cols) c[i][j] = 1e18f;
            else c[i][j] = cost[i - 1][j - 1];
        }
    }

    std::vector<float> u(n + 1, 0), v(n + 1, 0);
    std::vector<int> p(n + 1, 0), way(n + 1, 0);
    for (int i = 1; i <= n; ++i) {
        p[0] = i;
        int j0 = 0;
        std::vector<float> minv(n + 1, INF);
        std::vector<char> used(n + 1, 0);
        do {
            used[j0] = 1;
            int i0 = p[j0], j1 = 0;
            float delta = INF;
            for (int j = 1; j <= n; ++j) {
                if (!used[j]) {
                    float cur = c[i0][j] - u[i0] - v[j];
                    if (cur < minv[j]) { minv[j] = cur; way[j] = j0; }
                    if (minv[j] < delta) { delta = minv[j]; j1 = j; }
                }
            }
            for (int j = 0; j <= n; ++j) {
                if (used[j]) { u[p[j]] += delta; v[j] -= delta; }
                else minv[j] -= delta;
            }
            j0 = j1;
        } while (p[j0] != 0);
        do {
            int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0 != 0);
    }

    std::vector<int> ans(n_rows, -1);
    for (int j = 1; j <= n; ++j) {
        if (p[j] != 0 && p[j] - 1 < n_rows && j - 1 < n_cols) {
            ans[p[j] - 1] = j - 1;
        }
    }
    return ans;
}

std::vector<int> HungarianSolver::solve(
    const std::vector<AgentRef>& agents,
    const std::vector<TaskRef>& tasks,
    const std::vector<std::vector<int>>& candidates,
    CostMatrix& cm,
    int /*time_limit_ms*/) {

    std::unordered_map<int, int> task_id_to_idx;
    for (int i = 0; i < (int)tasks.size(); ++i) task_id_to_idx[tasks[i].task_id] = i;

    // Global set of usable task ids for this plan call — union of all candidate lists.
    std::vector<int> task_order;
    {
        std::unordered_map<int, int> seen;
        for (const auto& row : candidates) {
            for (int tid : row) {
                if (seen.count(tid)) continue;
                seen[tid] = (int)task_order.size();
                task_order.push_back(tid);
            }
        }
    }

    int n_rows = (int)agents.size();
    int n_cols = (int)task_order.size();
    if (n_cols == 0) return std::vector<int>(n_rows, -1);

    std::unordered_map<int, int> col_index;
    for (int j = 0; j < n_cols; ++j) col_index[task_order[j]] = j;

    std::vector<std::vector<float>> cost(n_rows, std::vector<float>(n_cols, 1e18f));
    for (int i = 0; i < n_rows; ++i) {
        for (int tid : candidates[i]) {
            auto it_idx = task_id_to_idx.find(tid);
            if (it_idx == task_id_to_idx.end()) continue;
            auto it_col = col_index.find(tid);
            if (it_col == col_index.end()) continue;
            cost[i][it_col->second] = cm.cost(agents[i], tasks[it_idx->second]);
        }
    }

    auto col_for_row = hungarian_dense(cost);
    std::vector<int> assignment(n_rows, -1);
    for (int i = 0; i < n_rows; ++i) {
        int col = col_for_row[i];
        if (col < 0) continue;
        if (cost[i][col] >= 1e17f) continue;  // was unassignable
        assignment[i] = task_order[col];
    }
    return assignment;
}

}  // namespace lorr

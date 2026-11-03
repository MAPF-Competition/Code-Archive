#include "lorr_lib/Preprocess.h"

#include <algorithm>
#include <unordered_set>
#include <vector>

namespace lorr::preprocess {

static constexpr int DX[4] = { 0, 0, 1, -1 };
static constexpr int DY[4] = { 1, -1, 0, 0 };

// Iterative Tarjan articulation-point DFS. Used in place of recursion to avoid
// stack overflow on very large maps (e.g. Iron Harvest 1800x1912 ~3.44M cells).
struct Frame {
    int u;            // current node
    int parent;       // parent node (-1 for root)
    int next_k;       // next neighbor direction to explore [0..4]
    int children;     // number of DFS-tree children explored so far
};

static void tarjan_iterative(
    int root,
    const std::vector<int>& grid, int rows, int cols,
    std::vector<int>& disc, std::vector<int>& low, int& timer,
    std::unordered_set<int>& articulation,
    std::vector<Frame>& stack) {

    stack.clear();
    // Push root frame and initialize disc/low on push.
    disc[root] = low[root] = ++timer;
    stack.push_back({root, -1, 0, 0});

    // last_popped_low carries the low-link of the child frame just popped so
    // the parent can update its own low and run the articulation check.
    int last_popped_low = 0;
    int last_popped_u = -1;  // -1 means "nothing popped yet this iteration"

    while (!stack.empty()) {
        Frame& f = stack.back();

        // If we just returned from a child, fold that child's low into us
        // and run the articulation check for this (u, child) pair.
        if (last_popped_u != -1) {
            if (last_popped_low < low[f.u]) low[f.u] = last_popped_low;
            if (f.parent == -1) {
                if (f.children > 1) articulation.insert(f.u);
            } else {
                if (last_popped_low >= disc[f.u]) articulation.insert(f.u);
            }
            last_popped_u = -1;
        }

        // Try to descend into the next unvisited neighbor.
        bool descended = false;
        int ur = f.u / cols, uc = f.u % cols;
        while (f.next_k < 4) {
            int k = f.next_k++;
            int nr = ur + DX[k], nc = uc + DY[k];
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
            int v = nr * cols + nc;
            if (grid[v] != 0) continue;
            if (disc[v] == 0) {
                // DFS-tree edge: push child frame.
                f.children++;
                disc[v] = low[v] = ++timer;
                int parent_u = f.u;
                // NOTE: push invalidates reference `f`; grab what we need first.
                stack.push_back({v, parent_u, 0, 0});
                descended = true;
                break;
            } else if (v != f.parent) {
                // Back edge: update low.
                if (disc[v] < low[f.u]) low[f.u] = disc[v];
            }
        }

        if (descended) continue;

        // No more children: pop this frame and hand our low back to the parent.
        int u_done = f.u;
        int low_done = low[f.u];
        stack.pop_back();
        last_popped_u = u_done;
        last_popped_low = low_done;
    }
}

std::vector<int> detect_bottlenecks(
    const std::vector<int>& grid, int rows, int cols) {

    int n = rows * cols;
    std::vector<int> disc(n, 0), low(n, 0);
    std::unordered_set<int> articulation;
    int timer = 0;
    std::vector<Frame> stack;
    stack.reserve(1024);
    for (int u = 0; u < n; ++u) {
        if (grid[u] != 0 || disc[u] != 0) continue;
        tarjan_iterative(u, grid, rows, cols, disc, low, timer, articulation, stack);
    }

    // Also include corridor cells: free neighbors count <= 2.
    for (int u = 0; u < n; ++u) {
        if (grid[u] != 0) continue;
        int ur = u / cols, uc = u % cols;
        int deg = 0;
        for (int k = 0; k < 4; ++k) {
            int nr = ur + DX[k], nc = uc + DY[k];
            if (nr < 0 || nr >= rows || nc < 0 || nc >= cols) continue;
            int v = nr * cols + nc;
            if (grid[v] == 0) deg++;
        }
        if (deg <= 2) articulation.insert(u);
    }

    std::vector<int> out(articulation.begin(), articulation.end());
    std::sort(out.begin(), out.end());
    return out;
}

}  // namespace lorr::preprocess

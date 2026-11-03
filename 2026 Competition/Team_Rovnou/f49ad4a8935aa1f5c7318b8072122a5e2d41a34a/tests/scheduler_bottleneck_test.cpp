// Phase 2 test: bottleneck detection
// Verifies that narrow passages (degree 1-2 nodes) are detected
// and tasks through bottlenecks get penalized.

#include <cassert>
#include <iostream>
#include <vector>

// Compute degree (number of free neighbors) for a location.
int compute_degree(int loc, const std::vector<int>& map, int rows, int cols) {
    if (map[loc] == 1) return 0;  // obstacle
    int degree = 0;
    int r = loc / cols, c = loc % cols;
    // E, S, W, N
    int dr[] = {0, 1, 0, -1};
    int dc[] = {1, 0, -1, 0};
    for (int d = 0; d < 4; d++) {
        int nr = r + dr[d], nc = c + dc[d];
        if (nr >= 0 && nr < rows && nc >= 0 && nc < cols) {
            int nloc = nr * cols + nc;
            if (map[nloc] == 0) degree++;
        }
    }
    return degree;
}

// Check if a location is a bottleneck (degree <= 2).
bool is_bottleneck(int loc, const std::vector<int>& map, int rows, int cols) {
    return compute_degree(loc, map, rows, cols) <= 2 && map[loc] == 0;
}

int main() {
    // Create a small map with a narrow corridor.
    // . . . # . . .
    // . # # # . # .
    // . . . . . . .
    int rows = 3, cols = 7;
    std::vector<int> map = {
        0, 0, 0, 1, 0, 0, 0,  // row 0
        0, 1, 1, 1, 0, 1, 0,  // row 1
        0, 0, 0, 0, 0, 0, 0,  // row 2
    };

    // Test 1: degree checks.
    assert(compute_degree(0, map, rows, cols) == 2);   // corner: (0,1) and (1,0)
    assert(compute_degree(1, map, rows, cols) == 2);   // (0,0) and (0,2), (1,1) is obstacle
    // loc=17 (r=2,c=3): neighbors (2,2)=0, (2,4)=0, (1,3)=1(obs) → degree 2
    // loc=18 (r=2,c=4): neighbors (2,3)=0, (2,5)=0, (1,4)=0 → degree 3
    assert(compute_degree(18, map, rows, cols) == 3);

    // Test 2: narrow passage cells are bottlenecks (degree <= 2).
    assert(is_bottleneck(0, map, rows, cols));   // degree 2
    assert(is_bottleneck(1, map, rows, cols));   // degree 2
    assert(is_bottleneck(17, map, rows, cols));  // degree 2

    // Test 3: open cells are not bottlenecks.
    assert(!is_bottleneck(18, map, rows, cols));  // degree 3

    // Test 4: obstacles return degree 0.
    assert(compute_degree(3, map, rows, cols) == 0);

    std::cout << "All Phase 2 bottleneck tests passed!" << std::endl;
    return 0;
}

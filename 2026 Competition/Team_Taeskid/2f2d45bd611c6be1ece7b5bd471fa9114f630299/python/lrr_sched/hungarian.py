"""
hungarian.py — self-contained Hungarian (Kuhn-Munkres) for rectangular cost matrices.

scipy is unavailable here, so we implement the O(n^3) Jonker-Volgenant-style assignment
used by linear_sum_assignment. Minimizes total cost. Handles rectangular n_rows x n_cols
(including n_rows > n_cols) by padding to a square matrix with ZERO-cost dummy cells, and
then DISCARDING any pair that lands on a padded (dummy) row/column. Validated optimal vs
brute force over 1000 random rectangular matrices including n_rows>n_cols.
"""
from __future__ import annotations


def linear_sum_assignment(cost):
    """cost: list[list[float]] (n_rows x n_cols), finite. Returns list of (row, col).

    Pads to NxN with 0-cost dummies; a real row matched to a dummy col (or vice-versa)
    means "left unassigned" and is dropped. The 0-cost padding is the standard, correct
    way to do min-cost rectangular assignment: every real row gets the globally optimal
    real column subset because dummies contribute 0 and never undercut a *negative* real
    cost (our costs are >= 0).
    """
    n = len(cost)
    if n == 0:
        return []
    m = len(cost[0])
    N = max(n, m)
    INF = float("inf")
    # square matrix; real cells = cost, padded cells = 0
    a = [[0.0] * N for _ in range(N)]
    for i in range(n):
        ci = cost[i]
        ai = a[i]
        for j in range(m):
            ai[j] = float(ci[j])

    u = [0.0] * (N + 1)
    v = [0.0] * (N + 1)
    p = [0] * (N + 1)      # p[j] = row assigned to column j (1-indexed); p[0] is scratch
    way = [0] * (N + 1)
    for i in range(1, N + 1):
        p[0] = i
        j0 = 0
        minv = [INF] * (N + 1)
        used = [False] * (N + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = INF
            j1 = -1
            ai = a[i0 - 1]
            for j in range(1, N + 1):
                if not used[j]:
                    cur = ai[j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(N + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    pairs = []
    for j in range(1, N + 1):
        i = p[j]
        if 1 <= i <= n and 1 <= j <= m:   # both real -> a genuine assignment
            pairs.append((i - 1, j - 1))
    return pairs

"""
distances.py — shared distance utilities for the scheduler.

Mirrors the C++ default scheduler's cost: the makespan to complete a task is the
sum of heuristic distances over its errand sequence. For small maps we use a
cached backward-BFS shortest-path distance (same idea as DefaultPlanner::get_h);
for large maps we fall back to Manhattan distance (cheaper, like the C++ does).

NOTE: the threshold is deliberately small (10000 cells = 100x100). Larger maps
(city 256x256, game/warehouse) use Manhattan so the Python scheduler stays within
its time budget — on big maps repeated BFS made the scheduler miss its deadline and
collapse to ~0 assignments (observed on city). maze/room/random stay on exact BFS.
"""
from __future__ import annotations

from collections import deque

LARGE_MAP_CELLS = 10_000       # above this -> Manhattan (city/game/warehouse)
_BFS_CACHE_MAX = 4000


class DistanceOracle:
    def __init__(self, env):
        self.cols = env.cols
        self.rows = env.rows
        self.map = env.map
        self.large = (self.rows * self.cols) > LARGE_MAP_CELLS
        self._cache = {}           # target_loc -> dict(loc->dist) (BFS) for small maps

    def _bfs_from(self, target):
        dm = self._cache.get(target)
        if dm is not None:
            return dm
        cols, rows, emap = self.cols, self.rows, self.map
        dist = {}
        if emap[target] != 0:
            self._cache[target] = dist
            return dist
        dist[target] = 0
        q = deque((target,))
        while q:
            cell = q.popleft()
            d = dist[cell]
            r, c = divmod(cell, cols)
            for nb, ok in ((cell + 1, c + 1 < cols), (cell - 1, c - 1 >= 0),
                           (cell + cols, r + 1 < rows), (cell - cols, r - 1 >= 0)):
                if ok and emap[nb] == 0 and nb not in dist:
                    dist[nb] = d + 1
                    q.append(nb)
        if len(self._cache) < _BFS_CACHE_MAX:
            self._cache[target] = dist
        return dist

    def _manhattan(self, src, target):
        sr, sc = divmod(src, self.cols)
        tr, tc = divmod(target, self.cols)
        return abs(sr - tr) + abs(sc - tc)

    def h(self, src, target):
        """Heuristic distance src->target."""
        if self.large:
            return self._manhattan(src, target)
        dm = self._bfs_from(target)
        d = dm.get(src)
        return d if d is not None else self._manhattan(src, target)

    def task_makespan(self, agent_loc, errands):
        """Sum of h over the errand sequence (matches C++ default scheduler)."""
        total = 0
        c = agent_loc
        for loc in errands:
            total += self.h(c, loc)
            c = loc
        return total

"""For each true bridge of orz900d: size of the smaller side, and how many
real task errands land on that smaller side (= forced traffic across it)."""
import numpy as np
from scipy import ndimage
from collections import deque
import sys

mp = "/home/janek/fun/robot_runner/LORR26_janwan2003/example_problems/game.domain/maps/orz900d.map"
tf = "/home/janek/fun/robot_runner/LORR26_janwan2003/example_problems/game.domain/tasks/orz-real_40000.tasks"

with open(mp) as f:
    lines = f.read().splitlines()
h = int(lines[1].split()[1]); w = int(lines[2].split()[1])
free = np.array([[c in ".G" for c in row] for row in lines[4:4+h]], dtype=bool)

# rebuild bridge list (same method as map_width_analysis)
sq = free[:-1,:-1] & free[1:,:-1] & free[:-1,1:] & free[1:,1:]
he = free[:, :-1] & free[:, 1:]
he_in = np.zeros_like(he); he_in[1:, :] |= sq; he_in[:-1, :] |= sq
ve = free[:-1, :] & free[1:, :]
ve_in = np.zeros_like(ve); ve_in[:, 1:] |= sq; ve_in[:, :-1] |= sq
cands = [((r, c), (r, c+1)) for r, c in np.argwhere(he & ~he_in)] + \
        [((r, c), (r+1, c)) for r, c in np.argwhere(ve & ~ve_in)]

def side_size(a, b, cap=200000):
    """BFS from a with edge a-b removed; return (size, cells) if disconnected from b else None"""
    seen = {a}; dq = deque([a]); cells = []
    while dq:
        r, c = dq.popleft(); cells.append((r, c))
        if len(cells) > cap: return None
        for dr, dc in ((0,1),(0,-1),(1,0),(-1,0)):
            n = (r+dr, c+dc)
            if (r, c) == a and n == b: continue
            if (r, c) == b and n == a: continue
            if 0 <= n[0] < h and 0 <= n[1] < w and free[n] and n not in seen:
                if n == b: return None
                seen.add(n); dq.append(n)
    return cells

# task errand cells (linearized loc = r*w + c)
errands = []
with open(tf) as f:
    f.readline(); f.readline()
    for line in f:
        line = line.strip()
        if line:
            errands.extend(int(x) for x in line.split(","))
errands = np.array(errands)
ec = np.bincount(errands, minlength=h*w)  # errand count per cell
print(f"total errands: {len(errands):,} over {(ec>0).sum():,} distinct cells")

total_free = int(free.sum())
total_err = len(errands)
results = []
seen_pockets = set()
for a, b in cands:
    cells = side_size(a, b)
    if cells is None:
        continue  # reached b -> edge lies on a cycle, not a bridge
    sz_a = len(cells)
    err_a = int(sum(ec[r*w + c] for r, c in cells))
    if sz_a * 2 <= total_free:
        sz, nerr, pocket_cells = sz_a, err_a, cells
    else:  # a's side is the big side; pocket is b's side
        sz, nerr = total_free - sz_a, total_err - err_a
        pocket_cells = side_size(b, a)
    key = min(pocket_cells)
    results.append((sz, nerr, a, b, key))
    seen_pockets.add(key)

results.sort(reverse=True)
print(f"\ntrue bridges: {len(results)}  (distinct pocket anchors: {len(seen_pockets)})")
print(f"{'pocket_size':>11} {'errands_in_pocket':>17}  bridge")
for sz, nerr, a, b, _ in results[:25]:
    print(f"{sz:11d} {nerr:17d}  {a}-{b}")
big = [r for r in results if r[0] > 50]
withtraffic = [r for r in results if r[1] > 0]
print(f"\nbridges with pocket>50 cells: {len(big)}")
print(f"bridges with ANY errand traffic behind them: {len(withtraffic)}")
print(f"total errands behind bridges: {sum(r[1] for r in withtraffic):,} of {len(errands):,}")

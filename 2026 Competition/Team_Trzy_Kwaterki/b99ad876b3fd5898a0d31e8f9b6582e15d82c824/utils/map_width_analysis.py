"""Width census + bridge check for orz900d.map.

Width-k squeeze along an axis: a run of exactly k free cells walled on both
ends, measured per cell. Bridge candidates: 4-neighbor edges that are not
part of any unit square (2x2 all-free); verified by edge removal +
connectivity check (a true bridge disconnects the component).
"""
import numpy as np
from scipy import ndimage
import sys

path = sys.argv[1]
with open(path) as f:
    lines = f.read().splitlines()
h = int(lines[1].split()[1]); w = int(lines[2].split()[1])
grid = np.array([[c in ".G" for c in row] for row in lines[4:4+h]], dtype=bool)
assert grid.shape == (h, w)
free = grid
print(f"map {h}x{w}, free cells: {free.sum():,} ({100*free.mean():.1f}%)")

# connected components (4-conn)
lbl, ncomp = ndimage.label(free, structure=np.array([[0,1,0],[1,1,1],[0,1,0]]))
sizes = np.bincount(lbl.ravel())[1:]
main = np.argmax(sizes) + 1
print(f"components: {ncomp}; main={sizes.max():,} cells; others: {sorted(sizes[sizes!=sizes.max()], reverse=True)[:10]}")

# width census: for each free cell, perpendicular clearance run-length
# horizontal width at (r,c): contiguous free run length in column direction?
# Simpler: for each cell, width across axis = run of free cells vertically (for E-W travel) etc.
def run_lengths(f, axis):
    """for each free cell, length of the maximal free run through it along axis"""
    n = f.shape[axis]
    idx = np.arange(n)
    if axis == 1:
        a = f
    else:
        a = f.T
    out = np.zeros_like(a, dtype=np.int32)
    for r in range(a.shape[0]):
        row = a[r]
        # run-length encode
        d = np.diff(np.concatenate(([0], row.view(np.int8), [0])))
        starts = np.where(d == 1)[0]; ends = np.where(d == -1)[0]
        for s, e in zip(starts, ends):
            out[r, s:e] = e - s
    return out if axis == 1 else out.T

vert_run = run_lengths(free, axis=0)   # N-S run length through each cell = width for E-W corridors
horz_run = run_lengths(free, axis=1)   # E-W run length = width for N-S corridors

# a cell is a "squeeze of width k" if min(its two run widths) == k AND it actually
# separates: the narrow direction is the corridor width
width = np.where(free, np.minimum(vert_run, horz_run), 0)
print("\nper-cell passage width (min of N-S / E-W free runs) histogram:")
for k in range(1, 8):
    cnt = int((width == k).sum())
    print(f"  width {k}: {cnt:6d} cells")
print(f"  width>=8: {int(((width >= 8) & free).sum()):6d} cells")

w1 = np.argwhere(width == 1)
if len(w1):
    print(f"\nwidth-1 cells (first 20 of {len(w1)}): {[tuple(x) for x in w1[:20]]}")

# bridge candidates: edge not in any 2x2 free square
sq = free[:-1,:-1] & free[1:,:-1] & free[:-1,1:] & free[1:,1:]   # 2x2 all free at (r,c) anchor
# horizontal edge (r,c)-(r,c+1) is in a square if sq[r-1,c] or sq[r,c]
he = free[:, :-1] & free[:, 1:]
he_in_sq = np.zeros_like(he)
he_in_sq[1:, :] |= sq
he_in_sq[:-1, :] |= sq
h_cand = np.argwhere(he & ~he_in_sq)
# vertical edge (r,c)-(r+1,c)
ve = free[:-1, :] & free[1:, :]
ve_in_sq = np.zeros_like(ve)
ve_in_sq[:, 1:] |= sq
ve_in_sq[:, :-1] |= sq
v_cand = np.argwhere(ve & ~ve_in_sq)
print(f"\nbridge CANDIDATES (edges in no 2x2 square): horizontal={len(h_cand)}, vertical={len(v_cand)}")

# verify candidates: remove edge, BFS from one endpoint within main component
def is_bridge(r1, c1, r2, c2):
    # BFS from (r1,c1) avoiding the direct step to (r2,c2); bounded flood
    from collections import deque
    seen = {(r1, c1)}
    dq = deque([(r1, c1)])
    banned = ((r1, c1), (r2, c2))
    while dq:
        r, c = dq.popleft()
        for dr, dc in ((0,1),(0,-1),(1,0),(-1,0)):
            nr, nc = r+dr, c+dc
            if (r, c) == banned[0] and (nr, nc) == banned[1]:
                continue
            if (r, c) == banned[1] and (nr, nc) == banned[0]:
                continue
            if 0 <= nr < h and 0 <= nc < w and free[nr, nc] and (nr, nc) not in seen:
                if (nr, nc) == (r2, c2):
                    return False  # reached other side without the edge
                seen.add((nr, nc))
                dq.append((nr, nc))
    return True

bridges = []
for (r, c) in h_cand:
    if is_bridge(r, c, r, c+1):
        bridges.append(((r, c), (r, c+1)))
for (r, c) in v_cand:
    if is_bridge(r, c, r+1, c):
        bridges.append(((r, c), (r+1, c)))
print(f"VERIFIED true bridges: {len(bridges)}")
for b in bridges[:20]:
    print("   ", b)

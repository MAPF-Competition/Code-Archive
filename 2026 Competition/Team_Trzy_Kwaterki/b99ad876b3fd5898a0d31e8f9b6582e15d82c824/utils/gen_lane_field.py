#!/usr/bin/env python3
"""Lane-field generator (DESIGN_v7 C1).

Assigns soft one-way lane directions to narrow passages of a MovingAI map:
  - width-2 corridors: right-hand traffic, one lane per direction
  - width 3..W cells: outer lanes directed, middle neutral
  - width-1 through cells: single direction from task-flow estimate
  - dead-end pockets (behind true bridges) and open areas: no field

Mask semantics (consumed by my_planner/lane_field.cpp): bit d set on cell x
means "moving in direction d INTO cell x is wrong-way" (penalized at plan
time by LORR_GEO_DIRW). Direction indexing matches GeoPIBT: E=0 S=1 W=2 N=3.

Static checks: directed strong connectivity under the HARD interpretation
(penalized edges removed) and a sampled detour distribution. Both must pass
before the field is allowed near a simulation (DESIGN_v7 Tier 0).

Usage:
  gen_lane_field.py MAP [--tasks TASKS] [--wmax 4] [--header OUT.h]
                        [--text OUT.lanes] [--render PREFIX] [--pairs 400]
"""
import argparse
import sys
from collections import deque

import numpy as np

E, S, W, N = 0, 1, 2, 3
DR = [0, 1, 0, -1]
DC = [1, 0, -1, 0]


def load_map(path):
    with open(path) as f:
        lines = f.read().splitlines()
    h = int(lines[1].split()[1])
    w = int(lines[2].split()[1])
    free = np.array([[c in ".G" for c in row] for row in lines[4:4 + h]],
                    dtype=bool)
    assert free.shape == (h, w), "map header/body mismatch"
    return free


def run_lengths(free, axis):
    """length of the maximal free run through each cell along axis"""
    a = free if axis == 1 else free.T
    out = np.zeros_like(a, dtype=np.int32)
    for r in range(a.shape[0]):
        d = np.diff(np.concatenate(([0], a[r].view(np.int8), [0])))
        st = np.where(d == 1)[0]
        en = np.where(d == -1)[0]
        for s, e in zip(st, en):
            out[r, s:e] = e - s
    return out if axis == 1 else out.T


def run_offset(free, axis):
    """offset of each cell within its free run (0 = north/west end)"""
    a = free if axis == 1 else free.T
    out = np.zeros_like(a, dtype=np.int32)
    for r in range(a.shape[0]):
        d = np.diff(np.concatenate(([0], a[r].view(np.int8), [0])))
        st = np.where(d == 1)[0]
        en = np.where(d == -1)[0]
        for s, e in zip(st, en):
            out[r, s:e] = np.arange(e - s)
    return out if axis == 1 else out.T


def find_pockets(free):
    """cells behind true bridges (dead-end nooks); excluded from the field"""
    h, w = free.shape
    sq = free[:-1, :-1] & free[1:, :-1] & free[:-1, 1:] & free[1:, 1:]
    he = free[:, :-1] & free[:, 1:]
    he_in = np.zeros_like(he)
    he_in[1:, :] |= sq
    he_in[:-1, :] |= sq
    ve = free[:-1, :] & free[1:, :]
    ve_in = np.zeros_like(ve)
    ve_in[:, 1:] |= sq
    ve_in[:, :-1] |= sq
    cands = [((r, c), (r, c + 1)) for r, c in np.argwhere(he & ~he_in)] + \
            [((r, c), (r + 1, c)) for r, c in np.argwhere(ve & ~ve_in)]

    def side(a, b):
        seen = {a}
        dq = deque([a])
        while dq:
            r, c = dq.popleft()
            for d in range(4):
                n = (r + DR[d], c + DC[d])
                if {(r, c), n} == {a, b}:
                    continue
                if 0 <= n[0] < h and 0 <= n[1] < w and free[n] and n not in seen:
                    if n == b:
                        return None
                    seen.add(n)
                    dq.append(n)
        return seen

    total = int(free.sum())
    pocket = np.zeros_like(free)
    for a, b in cands:
        s = side(a, b)
        if s is None:
            continue
        if len(s) * 2 > total:
            s = side(b, a)
        for r, c in s:
            pocket[r, c] = True
    return pocket


def flow_estimate(free, tasks_path, npairs, seed=7):
    """directed traversal counts per cell from BFS paths of sampled errand
    pairs (consecutive errands of real tasks = actual travel legs)"""
    h, w = free.shape
    errs = []
    with open(tasks_path) as f:
        f.readline()
        f.readline()
        for line in f:
            line = line.strip()
            if line:
                errs.append([int(x) for x in line.split(",")])
    rng = np.random.default_rng(seed)
    legs = []
    for t in rng.choice(len(errs), size=min(npairs, len(errs)), replace=False):
        e = errs[t]
        for a, b in zip(e, e[1:]):
            legs.append((a, b))
    flow = np.zeros((h, w, 4), dtype=np.int32)
    parent = np.empty(h * w, dtype=np.int32)
    for src, dst in legs:
        parent.fill(-2)
        parent[src] = -1
        dq = deque([src])
        while dq:
            u = dq.popleft()
            if u == dst:
                break
            ur, uc = divmod(u, w)
            for d in range(4):
                nr, nc = ur + DR[d], uc + DC[d]
                if 0 <= nr < h and 0 <= nc < w and free[nr, nc]:
                    v = nr * w + nc
                    if parent[v] == -2:
                        parent[v] = u * 4 + d
                        dq.append(v)
        v = dst
        while parent[v] >= 0:
            u, d = divmod(parent[v], 4)
            flow[v // w, v % w, d] += 1
            v = u
    return flow


def build_masks(free, width, pocket, wmax, flow):
    """per-cell penalized-direction mask + per-cell lane width"""
    h, w = free.shape
    vert = run_lengths(free, axis=0)   # N-S run = width of E-W corridors
    horz = run_lengths(free, axis=1)
    voff = run_offset(free, axis=0)
    hoff = run_offset(free, axis=1)
    mask = np.zeros((h, w), dtype=np.uint8)
    stats = {"ew": 0, "ns": 0, "w1": 0, "ambig": 0, "w1_neutral": 0}
    for r, c in np.argwhere(free & ~pocket & (width >= 1) & (width <= wmax)):
        wv, wh = vert[r, c], horz[r, c]
        if min(wv, wh) == 1 and max(wv, wh) > 1:
            # width-1 through cell: single direction along the long axis,
            # chosen by observed flow; no flow -> neutral
            if max(wv, wh) == wh:           # E-W passage
                fwd, rev = (E, W) if flow[r, c, E] >= flow[r, c, W] else (W, E)
            else:                            # N-S passage
                fwd, rev = (S, N) if flow[r, c, S] >= flow[r, c, N] else (N, S)
            if flow[r, c, fwd] + flow[r, c, rev] == 0:
                stats["w1_neutral"] += 1
                continue
            mask[r, c] |= 1 << rev
            stats["w1"] += 1
            continue
        # corridor axis = the long run; require 2x separation, else ambiguous
        if wv * 2 <= wh:                     # E-W corridor, width wv vertical
            half = (wv - 1) / 2.0
            if voff[r, c] < half:            # northern lanes -> westbound
                mask[r, c] |= 1 << E
                stats["ew"] += 1
            elif voff[r, c] > half:          # southern lanes -> eastbound
                mask[r, c] |= 1 << W
                stats["ew"] += 1
        elif wh * 2 <= wv:                   # N-S corridor, width wh
            half = (wh - 1) / 2.0
            if hoff[r, c] < half:            # western lanes -> southbound
                mask[r, c] |= 1 << N
                stats["ns"] += 1
            elif hoff[r, c] > half:          # eastern lanes -> northbound
                mask[r, c] |= 1 << S
                stats["ns"] += 1
        else:
            stats["ambig"] += 1
    return mask, stats


def check_connectivity(free, mask):
    """forward+reverse BFS under hard one-way interpretation, restricted to
    the LARGEST undirected component (real-game maps have decorative
    disconnected islands; agents/tasks live in the main component)"""
    from scipy import ndimage
    h, w = free.shape
    lbl, _ = ndimage.label(free, structure=np.array([[0, 1, 0], [1, 1, 1],
                                                     [0, 1, 0]]))
    sizes = np.bincount(lbl.ravel())[1:]
    free = lbl == (np.argmax(sizes) + 1)   # shadow: main component only
    total = int(free.sum())
    seed = tuple(np.argwhere(free)[0])

    def bfs(reverse):
        seen = np.zeros((h, w), dtype=bool)
        seen[seed] = True
        dq = deque([seed])
        cnt = 1
        while dq:
            r, c = dq.popleft()
            for d in range(4):
                nr, nc = r + DR[d], c + DC[d]
                if not (0 <= nr < h and 0 <= nc < w) or not free[nr, nc] \
                        or seen[nr, nc]:
                    continue
                if not reverse:
                    blocked = mask[nr, nc] >> d & 1          # edge (r,c)->(n)
                else:
                    blocked = mask[r, c] >> ((d + 2) % 4) & 1  # edge (n)->(r,c)
                if blocked:
                    continue
                seen[nr, nc] = True
                cnt += 1
                dq.append((nr, nc))
        return cnt, seen

    fcnt, fseen = bfs(False)
    rcnt, rseen = bfs(True)
    ok = fcnt == total and rcnt == total
    # cells outside the main component count as "fine" so the repair loop
    # never chases unreachable islands
    good = (fseen & rseen) | (lbl != (np.argmax(sizes) + 1))
    return ok, fcnt, rcnt, total, good


def repair_connectivity(free, mask, radius=2, max_iter=20):
    """neutralize masks around cells the hard interpretation traps (width-1
    stubs hanging off a single directed lane etc.) until connectivity holds"""
    h, w = free.shape
    cleared = 0
    for it in range(max_iter):
        ok, _, _, _, both = check_connectivity(free, mask)
        if ok:
            return it, cleared
        for r, c in np.argwhere(free & ~both):
            r0, r1 = max(0, r - radius), min(h, r + radius + 1)
            c0, c1 = max(0, c - radius), min(w, c + radius + 1)
            cleared += int((mask[r0:r1, c0:c1] > 0).sum())
            mask[r0:r1, c0:c1] = 0
    return max_iter, cleared


def detour_sample(free, mask, npairs, seed=11):
    """directed vs undirected BFS distance ratio on random free pairs"""
    h, w = free.shape
    cells = np.argwhere(free)
    rng = np.random.default_rng(seed)
    ratios = []
    for _ in range(npairs):
        (r1, c1), (r2, c2) = cells[rng.choice(len(cells), 2, replace=False)]

        def dist(directed):
            dist_arr = np.full((h, w), -1, dtype=np.int32)
            dist_arr[r1, c1] = 0
            dq = deque([(r1, c1)])
            while dq:
                r, c = dq.popleft()
                if (r, c) == (r2, c2):
                    return dist_arr[r, c]
                for d in range(4):
                    nr, nc = r + DR[d], c + DC[d]
                    if not (0 <= nr < h and 0 <= nc < w) or not free[nr, nc] \
                            or dist_arr[nr, nc] >= 0:
                        continue
                    if directed and (mask[nr, nc] >> d & 1):
                        continue
                    dist_arr[nr, nc] = dist_arr[r, c] + 1
                    dq.append((nr, nc))
            return -1

        du, dd = dist(False), dist(True)
        if du > 0 and dd > 0:
            ratios.append(dd / du)
    ratios = np.array(ratios)
    return ratios


def emit_header(path, free, width, mask, map_name):
    h, w = free.shape
    entries = []
    for r, c in np.argwhere(mask > 0):
        cell = r * w + c
        entries.append(cell << 8 | int(width[r, c]) << 4 | int(mask[r, c]))
    guard = map_name.replace("-", "_").replace(".", "_")
    with open(path, "w") as f:
        f.write("// generated by utils/gen_lane_field.py — DO NOT EDIT\n")
        f.write(f"// map: {map_name}  entries: {len(entries)}\n")
        f.write("#pragma once\n#include <cstdint>\n\n")
        f.write(f"namespace LaneData_{guard} {{\n")
        f.write(f"constexpr int kRows = {h};\nconstexpr int kCols = {w};\n")
        f.write(f"constexpr int kCount = {len(entries)};\n")
        f.write("// entry = cell<<8 | width<<4 | penalized-direction mask (ESWN)\n")
        f.write("inline constexpr uint32_t kEntries[] = {\n")
        for i in range(0, len(entries), 8):
            f.write("    " + ",".join(f"0x{e:08x}" for e in entries[i:i + 8]) + ",\n")
        f.write("};\n}\n")
    return len(entries)


def emit_text(path, free, width, mask):
    h, w = free.shape
    with open(path, "w") as f:
        f.write(f"{h} {w}\n")
        for r, c in np.argwhere(mask > 0):
            f.write(f"{r} {c} {width[r, c]} {mask[r, c]}\n")


def render(prefix, free, mask, pocket):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    h, w = free.shape
    img = np.ones((h, w, 3))
    img[~free] = (0, 0, 0)
    img[free & pocket] = (0.85, 0.85, 0.5)
    colors = {1 << E: (0.2, 0.4, 1.0),   # penalize E => westbound lane: blue
              1 << W: (1.0, 0.25, 0.2),  # eastbound: red
              1 << S: (0.1, 0.7, 0.2),   # northbound: green
              1 << N: (1.0, 0.6, 0.1)}   # southbound: orange
    for m, col in colors.items():
        img[mask == m] = col
    views = [("full", np.s_[:, :])]
    if h > 400 and w > 1000:  # orz-size: add the narrows zoom
        views.append(("narrows", np.s_[0:360, 640:960]))
    for name, sl in views:
        fig, ax = plt.subplots(figsize=(16, 10), dpi=130)
        ax.imshow(img[sl], interpolation="nearest")
        ax.set_title(f"lane field ({name}) — blue=W red=E green=N orange=S "
                     f"lanes, yellow=pocket")
        fig.tight_layout()
        fig.savefig(f"{prefix}_{name}.png")
        plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("map")
    ap.add_argument("--tasks")
    ap.add_argument("--wmax", type=int, default=4)
    ap.add_argument("--header")
    ap.add_argument("--text")
    ap.add_argument("--render")
    ap.add_argument("--pairs", type=int, default=400)
    args = ap.parse_args()

    free = load_map(args.map)
    h, w = free.shape
    print(f"map {h}x{w}, free {free.sum():,}")
    width = np.where(free, np.minimum(run_lengths(free, 0),
                                      run_lengths(free, 1)), 0)
    pocket = find_pockets(free)
    print(f"pockets: {int(pocket.sum())} cells")
    if args.tasks:
        flow = flow_estimate(free, args.tasks, args.pairs)
        print(f"flow estimate from {args.pairs} sampled tasks")
    else:
        flow = np.zeros((h, w, 4), dtype=np.int32)
    mask, stats = build_masks(free, width, pocket, args.wmax, flow)
    print(f"assigned: {stats}  total masked cells: {int((mask > 0).sum())}")

    iters, cleared = repair_connectivity(free, mask)
    if cleared:
        print(f"repair: {iters} iteration(s), {cleared} masks neutralized "
              f"near trapped nooks; {int((mask > 0).sum())} masked cells remain")

    ok, fcnt, rcnt, total, _ = check_connectivity(free, mask)
    print(f"directed strong connectivity (HARD interp): "
          f"fwd {fcnt}/{total} rev {rcnt}/{total} -> "
          f"{'PASS' if ok else 'FAIL'}")
    if not ok:
        print("REFUSING to emit outputs", file=sys.stderr)
        sys.exit(1)
    ratios = detour_sample(free, mask, 100)
    print(f"detour ratio (hard interp, n={len(ratios)}): "
          f"mean={ratios.mean():.3f} p99={np.percentile(ratios, 99):.3f} "
          f"max={ratios.max():.3f}")

    if args.header:
        n = emit_header(args.header, free, width, mask,
                        args.map.split("/")[-1])
        print(f"wrote {args.header} ({n} entries)")
    if args.text:
        emit_text(args.text, free, width, mask)
        print(f"wrote {args.text}")
    if args.render:
        render(args.render, free, mask, pocket)
        print(f"wrote {args.render}_full.png / _narrows.png")


if __name__ == "__main__":
    main()

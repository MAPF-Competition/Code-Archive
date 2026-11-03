"""GGO cross-map guidance transfer (NOVEL_ARCHITECTURE_PROPOSALS 5.5).

The GGO theta is a coordinate-indexed 8x8x4 tile-multiplier grid, so a field
optimized on map A cannot seed map B (tile (ty,tx) means nothing across maps).
This tool re-indexes it by LOCAL STRUCTURE instead: it computes, per 8x8 tile,
the same structural features as src/dp_fork/guide_transfer.h (mean corridor
width, free-degree, chokepoint distance, obstacle fraction), fits a kNN model
mapping a source tile's feature vector to its learned multiplier, and predicts
a multiplier for each TARGET tile from the same features. The result is a 256-d
theta WARM-START for the target map's own CMA (optimize.py --warm-start), never
a fixed bias -- consistent with the fork law "accurate guidance hurts at high
density", so each map's CMA is free to overwrite it.

Usage:
  transfer.py --source-map A.map --source-theta A_theta.txt \
              --target-map B.map --out B_warmstart.txt [--k 5]
  transfer.py --self-test
"""
import argparse
import math
import sys

sys.path.insert(0, __file__.rsplit("/", 1)[0])
import expand_field  # noqa: E402

TILES = expand_field.TILES          # 8
DIRS = expand_field.DIRS            # 4
THETA_DIM = expand_field.THETA_DIM  # 256
MULT_LO, MULT_HI = expand_field.MULT_LO, expand_field.MULT_HI  # 0.25, 4.0


def read_map(path):
    """MovingAI octile .map -> (rows, cols, walk[list of 0/1], 1=free)."""
    with open(path) as f:
        lines = f.read().splitlines()
    rows = cols = 0
    body_start = 0
    for i, ln in enumerate(lines):
        if ln.startswith("height"):
            rows = int(ln.split()[1])
        elif ln.startswith("width"):
            cols = int(ln.split()[1])
        elif ln.strip() == "map":
            body_start = i + 1
            break
    walk = []
    for r in range(rows):
        line = lines[body_start + r] if body_start + r < len(lines) else ""
        for c in range(cols):
            ch = line[c] if c < len(line) else "@"
            walk.append(1 if ch in (".", "G", "S") else 0)
    return rows, cols, walk


def extract_cell_features(rows, cols, walk):
    """Mirror of guide_transfer.h extract(): per-cell (corridor_width,
    free_degree, choke_dist). Walls -> (0, 0, -1)."""
    n = rows * cols
    width = [0] * n
    degree = [0] * n
    choke = [-1] * n
    hrun = [0] * n
    vrun = [0] * n
    for r in range(rows):
        c = 0
        while c < cols:
            if not walk[r * cols + c]:
                c += 1
                continue
            start = c
            while c < cols and walk[r * cols + c]:
                c += 1
            for cc in range(start, c):
                hrun[r * cols + cc] = c - start
    for c in range(cols):
        r = 0
        while r < rows:
            if not walk[r * cols + c]:
                r += 1
                continue
            start = r
            while r < rows and walk[r * cols + c]:
                r += 1
            for rr in range(start, r):
                vrun[rr * cols + c] = r - start
    from collections import deque
    q = deque()
    for cell in range(n):
        if not walk[cell]:
            continue
        r, c = cell // cols, cell % cols
        deg = 0
        if c + 1 < cols and walk[cell + 1]:
            deg += 1
        if c - 1 >= 0 and walk[cell - 1]:
            deg += 1
        if r + 1 < rows and walk[cell + cols]:
            deg += 1
        if r - 1 >= 0 and walk[cell - cols]:
            deg += 1
        degree[cell] = deg
        width[cell] = min(hrun[cell], vrun[cell])
        if deg <= 2:
            choke[cell] = 0
            q.append(cell)
    while q:
        u = q.popleft()
        r, c = u // cols, u % cols
        for v in (u + 1 if c + 1 < cols else -1, u - 1 if c - 1 >= 0 else -1,
                  u + cols if r + 1 < rows else -1, u - cols if r - 1 >= 0 else -1):
            if v < 0 or not walk[v] or choke[v] >= 0:
                continue
            choke[v] = choke[u] + 1
            q.append(v)
    return width, degree, choke


def tile_features(rows, cols, walk, tiles=TILES):
    """Mirror of guide_transfer.h tile_features(): per-tile mean feature vector
    [corridor_width, free_degree, choke_dist, obstacle_frac]."""
    width, degree, choke = extract_cell_features(rows, cols, walk)
    acc = [[0.0, 0.0, 0.0, 0] for _ in range(tiles * tiles)]  # w,deg,choke,free
    total = [0] * (tiles * tiles)
    for cell in range(rows * cols):
        r, c = cell // cols, cell % cols
        ty = min(tiles - 1, r * tiles // rows)
        tx = min(tiles - 1, c * tiles // cols)
        t = ty * tiles + tx
        total[t] += 1
        if not walk[cell]:
            continue
        acc[t][0] += width[cell]
        acc[t][1] += degree[cell]
        acc[t][2] += max(0, choke[cell])
        acc[t][3] += 1
    feats = []
    for t in range(tiles * tiles):
        free = acc[t][3]
        if free > 0:
            feats.append([acc[t][0] / free, acc[t][1] / free, acc[t][2] / free,
                          1.0 - free / total[t] if total[t] else 1.0])
        else:
            feats.append([0.0, 0.0, 0.0, 1.0])
    return feats


def _normalizer(feats):
    """Per-feature mean/std over the source tiles (std floored to avoid /0)."""
    m = [0.0] * 4
    for f in feats:
        for j in range(4):
            m[j] += f[j]
    n = max(1, len(feats))
    m = [x / n for x in m]
    var = [0.0] * 4
    for f in feats:
        for j in range(4):
            var[j] += (f[j] - m[j]) ** 2
    std = [max(1e-6, math.sqrt(v / n)) for v in var]
    return m, std


def _z(f, mean, std):
    return [(f[j] - mean[j]) / std[j] for j in range(4)]


def fit_predict(source_feats, source_mults, target_feats, k=5):
    """kNN in z-scored feature space: each target tile's multiplier is the mean
    of its k nearest source tiles' multipliers. Deterministic; clamped."""
    mean, std = _normalizer(source_feats)
    src_z = [_z(f, mean, std) for f in source_feats]
    out = []
    for tf in target_feats:
        tz = _z(tf, mean, std)
        dists = []
        for i, sz in enumerate(src_z):
            d = sum((tz[j] - sz[j]) ** 2 for j in range(4))
            dists.append((d, i))
        dists.sort()
        kk = min(k, len(dists))
        mult = sum(source_mults[dists[i][1]] for i in range(kk)) / kk
        out.append(min(MULT_HI, max(MULT_LO, mult)))
    return out


def theta_to_tile_mults(theta):
    """Collapse a 256-d theta (per tile per dir) to one multiplier per tile
    (mean over the 4 directions)."""
    if len(theta) != THETA_DIM:
        raise ValueError(f"theta dim {len(theta)} != {THETA_DIM}")
    return [sum(theta[t * DIRS + d] for d in range(DIRS)) / DIRS
            for t in range(TILES * TILES)]


def tile_mults_to_theta(mults):
    """Broadcast one multiplier per tile back to a 256-d theta (all dirs equal)."""
    theta = [0.0] * THETA_DIM
    for t in range(TILES * TILES):
        for d in range(DIRS):
            theta[t * DIRS + d] = mults[t]
    return theta


def transfer(source_map, source_theta, target_map, k=5):
    """Full pipeline: source (map, theta) -> target warm-start theta (256-d)."""
    srows, scols, swalk = read_map(source_map)
    trows, tcols, twalk = read_map(target_map)
    sfeats = tile_features(srows, scols, swalk)
    tfeats = tile_features(trows, tcols, twalk)
    smults = theta_to_tile_mults(source_theta)
    tmults = fit_predict(sfeats, smults, tfeats, k)
    return tile_mults_to_theta(tmults)


def self_test():
    # (1) Feature parity with guide_transfer.h on the plus/cross map.
    rows, cols = 3, 3
    walk = [0, 1, 0, 1, 1, 1, 0, 1, 0]
    width, degree, choke = extract_cell_features(rows, cols, walk)
    assert width[4] == 3 and degree[4] == 4 and choke[4] == 1, (width[4], degree[4], choke[4])
    assert width[1] == 1 and degree[1] == 1 and choke[1] == 0
    assert width[0] == 0 and degree[0] == 0 and choke[0] == -1
    # thin corridor
    w2, d2, c2 = extract_cell_features(1, 5, [1] * 5)
    assert all(w2[i] == 1 and c2[i] == 0 for i in range(5))
    assert d2[0] == 1 and d2[2] == 2
    # (2) Identity transfer: target == source, k=1 -> each tile's nearest source
    # tile is itself, so the predicted per-tile multipliers equal the source's.
    rows, cols = 16, 16
    walk = [1] * (rows * cols)
    for i in range(0, rows * cols, 7):
        walk[i] = 0
    import os
    tmp = os.environ.get("TMPDIR", "/tmp").rstrip("/") + "/gt_selftest.map"
    with open(tmp, "w") as f:
        f.write(f"type octile\nheight {rows}\nwidth {cols}\nmap\n")
        for r in range(rows):
            f.write("".join("." if walk[r * cols + c] else "@"
                            for c in range(cols)) + "\n")
    theta = [0.0] * THETA_DIM
    for t in range(TILES * TILES):
        for d in range(DIRS):
            theta[t * DIRS + d] = 0.5 + (t % 5) * 0.3  # varied but in-bounds
    # Feature transfer is a pure function of STRUCTURE, not coordinates: with
    # k=1, each tile maps to the lowest-index source tile that shares its
    # feature vector (structurally identical tiles collapse to one learned
    # multiplier -- exactly the transfer property we want). Verify that precise
    # semantics rather than naive self-identity (open maps have tied features).
    feats = tile_features(rows, cols, walk)

    def _key(f):
        return tuple(round(x, 9) for x in f)

    first_of = {}
    for i, f in enumerate(feats):
        first_of.setdefault(_key(f), i)
    warm = transfer(tmp, theta, tmp, k=1)
    src_mults = theta_to_tile_mults(theta)
    warm_mults = theta_to_tile_mults(warm)
    for t in range(TILES * TILES):
        j = first_of[_key(feats[t])]
        assert abs(warm_mults[t] - src_mults[j]) < 1e-9, (t, j, warm_mults[t], src_mults[j])
    # Structurally identical tiles must receive identical predictions.
    by_key = {}
    for t in range(TILES * TILES):
        by_key.setdefault(_key(feats[t]), []).append(warm_mults[t])
    for vals in by_key.values():
        assert max(vals) - min(vals) < 1e-9
    # (3) Output is a valid 256-d theta within bounds.
    assert len(warm) == THETA_DIM
    assert all(MULT_LO <= x <= MULT_HI for x in warm)
    os.remove(tmp)
    print("transfer self-test: OK")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("--source-map")
    ap.add_argument("--source-theta")
    ap.add_argument("--target-map")
    ap.add_argument("--out")
    ap.add_argument("--k", type=int, default=5)
    a = ap.parse_args()
    if a.self_test:
        self_test()
        return
    if not (a.source_map and a.source_theta and a.target_map and a.out):
        ap.error("--source-map, --source-theta, --target-map, --out are required")
    with open(a.source_theta) as f:
        theta = [float(x) for x in f.read().split()]
    warm = transfer(a.source_map, theta, a.target_map, a.k)
    with open(a.out, "w") as f:
        f.write(" ".join(f"{x:.6f}" for x in warm) + "\n")
    print(f"[transfer] wrote {len(warm)}-d warm-start theta -> {a.out}")


if __name__ == "__main__":
    main()

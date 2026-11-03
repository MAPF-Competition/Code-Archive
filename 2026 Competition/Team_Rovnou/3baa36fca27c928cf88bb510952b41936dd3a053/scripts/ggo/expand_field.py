"""GGO-G1 C1: theta -> .w guidance field (docs/GGO_G1_IMPL.md §3.1).

base field = template_T (recorded steady-FW field) reshaped by an
8x8xDIR tile-multiplier grid theta, bilinearly interpolated to every cell and
clamped to [MULT_LO, MULT_HI]. The C++ composite read is then
  read = live_FW + round(lambda * base / 100)
so theta shapes the *static bias added to the live FW field*. theta==1.0
everywhere reproduces T exactly (and with lambda0 small, ~ the incumbent).

Usage: expand_field.py --template T.w --theta theta.txt --out out.w
       (theta.txt = TILES*TILES*4 floats; last coordinate lambda is NOT here.)
"""
import argparse
import sys

sys.path.insert(0, __file__.rsplit("/", 1)[0])
import wformat  # noqa: E402

TILES = 8          # 8x8 region grid
DIRS = 4           # E,S,W,N
MULT_LO, MULT_HI = 0.25, 4.0
THETA_DIM = TILES * TILES * DIRS  # 256


def clamp_mult(m):
    return MULT_LO if m < MULT_LO else MULT_HI if m > MULT_HI else m


def bilinear(theta, ty, tx, d):
    """theta indexed [tile_y][tile_x][dir]; ty,tx are fractional tile coords."""
    y0 = max(0, min(TILES - 1, int(ty)))
    x0 = max(0, min(TILES - 1, int(tx)))
    y1 = min(TILES - 1, y0 + 1)
    x1 = min(TILES - 1, x0 + 1)
    fy = ty - y0
    fx = tx - x0
    a = theta[y0][x0][d] * (1 - fx) + theta[y0][x1][d] * fx
    b = theta[y1][x0][d] * (1 - fx) + theta[y1][x1][d] * fx
    return a * (1 - fy) + b * fy


def theta_to_grid(flat):
    if len(flat) != THETA_DIM:
        raise ValueError(f"theta dim {len(flat)} != {THETA_DIM}")
    g = [[[0.0] * DIRS for _ in range(TILES)] for _ in range(TILES)]
    i = 0
    for ty in range(TILES):
        for tx in range(TILES):
            for d in range(DIRS):
                g[ty][tx][d] = flat[i]
                i += 1
    return g


def expand(template_field, rows, cols, theta_flat):
    """Return a new field = template * bilinear(theta) per cell/dir."""
    grid = theta_to_grid(theta_flat)
    out = []
    for cell in range(len(template_field)):
        r = cell // cols
        c = cell % cols
        # map cell (r,c) to fractional tile coords centered on tiles
        ty = (r / max(1, rows)) * TILES - 0.5
        tx = (c / max(1, cols)) * TILES - 0.5
        src = template_field[cell]
        newcell = []
        for d in range(DIRS):
            m = clamp_mult(bilinear(grid, ty, tx, d))
            newcell.append(int(round(src[d] * m)))
        out.append(newcell)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--template", required=True)
    ap.add_argument("--theta", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--bucket", type=int, default=0)
    a = ap.parse_args()
    rows, cols, cells, bucket, tfield = wformat.read_artifact(a.template)
    with open(a.theta) as f:
        theta_flat = [float(x) for x in f.read().split()]
    field = expand(tfield, rows, cols, theta_flat)
    wformat.save_artifact(a.out, rows, cols, cells, field, a.bucket if a.bucket else bucket)


if __name__ == "__main__":
    main()

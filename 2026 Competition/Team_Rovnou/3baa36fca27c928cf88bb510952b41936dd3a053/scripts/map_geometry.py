#!/usr/bin/env python3
"""Static GEOMETRY classifier for LoRR maps (no simulation, no timeout confound).

Measures whether a map's walkable space is OPEN (dispersed, many parallel paths,
random-like) or FUNNELLED (narrow effective corridors / junctions, warehouse-
and orz-like), which decides whether flow (reroute pricing) can help or whether
the bottleneck is geometric funnelling (a lane / fleet-coordination problem).

Metrics per map:
  choke_density   = width-1 cells / walkable            (literal 1-wide chokes)
  narrow<=k       = walkable cells with L-inf clearance <= k / walkable
                    (clearance = Chebyshev distance to nearest wall/border;
                     captures the width 2-8 "effective corridors" that width-1
                     misses -- the geometry that funnels agents even at low
                     global density)

    python3 scripts/map_geometry.py <map1> <map2> ...
"""
import sys
from collections import deque  # noqa: F401 (kept for clarity; not required)


def parse_map(path):
    lines = open(path).read().splitlines()
    h = w = None
    mi = 0
    for i, ln in enumerate(lines[:8]):
        if ln.startswith("height"):
            h = int(ln.split()[1])
        elif ln.startswith("width"):
            w = int(ln.split()[1])
        elif ln == "map":
            mi = i + 1
            break
    walk = [False] * (h * w)
    for r in range(h):
        row = lines[mi + r] if mi + r < len(lines) else ""
        for c in range(w):
            ch = row[c] if c < len(row) else "@"
            walk[r * w + c] = ch in ".GS"
    return h, w, walk


def clearance(h, w, walk):
    INF = 1 << 29
    clr = [INF if walk[i] else 0 for i in range(h * w)]

    def at(r, c):
        if 0 <= r < h and 0 <= c < w:
            return clr[r * w + c]
        return 0
    for r in range(h):
        for c in range(w):
            i = r * w + c
            if clr[i] == 0:
                continue
            b = min(at(r - 1, c - 1), at(r - 1, c), at(r - 1, c + 1), at(r, c - 1))
            if b + 1 < clr[i]:
                clr[i] = b + 1
    for r in range(h - 1, -1, -1):
        for c in range(w - 1, -1, -1):
            i = r * w + c
            if clr[i] == 0:
                continue
            b = min(at(r + 1, c + 1), at(r + 1, c), at(r + 1, c - 1), at(r, c + 1))
            if b + 1 < clr[i]:
                clr[i] = b + 1
    return clr


def width_field(h, w, walk):
    hlen = [0] * (h * w)
    vlen = [0] * (h * w)
    for r in range(h):
        c = 0
        while c < w:
            if not walk[r * w + c]:
                c += 1
                continue
            e = c
            while e < w and walk[r * w + e]:
                e += 1
            for k in range(c, e):
                hlen[r * w + k] = e - c
            c = e
    for c in range(w):
        r = 0
        while r < h:
            if not walk[r * w + c]:
                r += 1
                continue
            e = r
            while e < h and walk[e * w + c]:
                e += 1
            for k in range(r, e):
                vlen[k * w + c] = e - r
            r = e
    return [min(hlen[i], vlen[i]) for i in range(h * w)]


def profile(path):
    h, w, walk = parse_map(path)
    wk = sum(walk)
    clr = clearance(h, w, walk)
    width = width_field(h, w, walk)
    chokes = sum(1 for i in range(h * w) if walk[i] and width[i] == 1)
    def narrow(k):
        return sum(1 for i in range(h * w) if walk[i] and 0 < clr[i] <= k)
    n2, n3, n5 = narrow(2), narrow(3), narrow(5)
    return {
        "map": path.split("/")[-1],
        "dims": "%dx%d" % (h, w),
        "walkable": wk,
        "choke_density": round(chokes / wk, 3) if wk else 0,
        "narrow<=2": round(n2 / wk, 3) if wk else 0,
        "narrow<=3": round(n3 / wk, 3) if wk else 0,
        "narrow<=5": round(n5 / wk, 3) if wk else 0,
    }


def main(argv):
    rows = [profile(p) for p in argv]
    cols = ["map", "dims", "walkable", "choke_density",
            "narrow<=2", "narrow<=3", "narrow<=5"]
    print("\t".join(cols))
    for r in rows:
        print("\t".join(str(r[c]) for c in cols))


if __name__ == "__main__":
    main(sys.argv[1:])

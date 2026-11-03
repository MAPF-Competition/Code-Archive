#!/usr/bin/env python3
"""Parse a C55 probe run: aggregate LACAM per-window stats + task count."""
import json, re, sys, statistics
from pathlib import Path

def parse(logdir, name):
    logdir = Path(logdir)
    log = logdir / f"{name}.log"
    outj = logdir / f"{name}.json"
    tasks = json.loads(outj.read_text()).get("numTaskFinished") if outj.exists() else None
    perr = json.loads(outj.read_text()).get("numPlannerErrors") if outj.exists() else None
    serr = json.loads(outj.read_text()).get("numScheduleErrors") if outj.exists() else None
    lines = [l for l in log.read_text().splitlines() if l.startswith("LACAM stats")]
    def col(l, k):
        m = re.search(rf"\b{k}=([-\d.eE+]+)", l)
        return float(m.group(1)) if m else None
    iters = [col(l, "iters") for l in lines]
    rcr = [col(l, "rcr") for l in lines]
    tled = [col(l, "tled") for l in lines]
    tK = [col(l, "tK") for l in lines]
    H = [col(l, "H") for l in lines]
    resets = [col(l, "resets") for l in lines]
    hx = [col(l, "hextra") for l in lines]
    cw = [col(l, "cw") for l in lines]
    tev = [col(l, "tevery") for l in lines]
    tdef = [col(l, "tdefer") for l in lines]
    nwin = len(lines)
    def med(x):
        x = [v for v in x if v is not None]
        return round(statistics.median(x), 3) if x else None
    def last(x):
        x = [v for v in x if v is not None]
        return x[-1] if x else None
    print(f"{name}: tasks={tasks} perr={perr} serr={serr} nwin={nwin}")
    print(f"  iters med={med(iters)} (min={min(iters) if iters else None},max={max(iters) if iters else None})")
    print(f"  rcr med={med(rcr)} last={last(rcr)}  tled med={med(tled):.3e} last={last(tled):.3e}" if tled and med(tled) else f"  rcr med={med(rcr)}")
    print(f"  H last={last(H)}  tK last={last(tK)}  resets sum={int(sum(v for v in resets if v is not None))}")
    print(f"  hextra={last(hx)} cw={last(cw)} tevery={last(tev)} tdefer_last={last(tdef)}")

if __name__ == "__main__":
    parse(sys.argv[1], sys.argv[2])

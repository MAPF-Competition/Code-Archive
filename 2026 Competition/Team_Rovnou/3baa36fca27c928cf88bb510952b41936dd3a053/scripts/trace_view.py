#!/usr/bin/env python3
"""Agent-microscope trace viewer (docs/MICROSCOPE_PLAN.md §2.4).

Renders the [TRACE] JSONL (LORR_TRACE_OUT) as a per-agent tick timeline: the
executor pose/GO-STOP/delay, the wait-attribution code, the blocker chain, and
the guide state, merged by tick. Read one agent's 100 ticks to answer "why did
this agent finish only N tasks".

Usage:
  scripts/trace_view.py <trace.jsonl> --agent 5
  scripts/trace_view.py <trace.jsonl> --agent 5 --ticks 40:120
  scripts/trace_view.py <trace.jsonl> --summary        # fleet wait-code tally
"""
import argparse
import collections
import json
import sys

# Wait-attribution glyphs (text, no per-element colour — theme-agnostic).
CODE_GLYPH = {
    "FORWARD": "->", "IDLE": "..", "DLY-SELF": "Zz", "EXEC-STOP": "!!",
    "HEADON": "><", "DLY-AMP": "~z", "QUEUE": "||", "ROT": "@@", "DEADHEAD": "<>",
}


def load(path):
    events = []
    bad = 0
    with open(path) as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                events.append(json.loads(line))
            except json.JSONDecodeError:
                bad += 1
    if bad:
        print(f"# skipped {bad} unparseable line(s) (torn final record?)",
              file=sys.stderr)
    return events


def parse_window(spec):
    if not spec:
        return None, None
    lo, _, hi = spec.partition(":")
    return (int(lo) if lo else None, int(hi) if hi else None)


def timeline(events, agent, lo, hi):
    # Merge every layer for one agent, keyed by tick. exec is per execution tick;
    # guide/wait fire at the slower plan cadence, so they annotate the tick they
    # land on.
    per_tick = collections.defaultdict(dict)
    for e in events:
        if e["agent"] != agent:
            continue
        t = e["tick"]
        if lo is not None and t < lo:
            continue
        if hi is not None and t > hi:
            continue
        per_tick[t][e["layer"]] = e["data"]

    print(f"=== agent {agent} timeline "
          f"({'all' if lo is None else lo}:{'end' if hi is None else hi}) ===")
    print(f"{'tick':>5}  {'pose':>10} {'cmd':>4} {'wait':>10}  blocker  guide")
    for t in sorted(per_tick):
        d = per_tick[t]
        ex = d.get("exec", {})
        pose = (f"({ex['x']},{ex['y']})@{ex['ori']}"
                if "exec" in d else "-")
        cmd = ("STOP" if ex.get("cmd") == 1 else
               "GO" if ex.get("cmd") == 0 else "-")
        if ex.get("indelay"):
            cmd = "DLY"
        w = d.get("wait", {})
        code = w.get("code", "")
        wait = f"{CODE_GLYPH.get(code, '')} {code}".strip()
        ctx = d.get("ctx", {})
        if ctx.get("blocker", -1) != -1:
            blk = f"<-{ctx['blocker']}"
            if ctx.get("cycle"):
                blk += " CYCLE"
            elif ctx.get("root", -1) not in (-1, agent):
                blk += f" root={ctx['root']}(d{ctx['depth']})"
        else:
            blk = ""
        g = d.get("guide", {})
        guide = ""
        if g:
            guide = (f"req={g.get('require')} traj={g.get('has_traj')} "
                     f"prio={g.get('prio', 0):.1f}")
        p = d.get("pibt", {})
        pibt = ""
        if p:
            # cand count + best guide-h + whether the best cand was taken.
            pibt = f"cands={len(p.get('cands', []))} best_h={p.get('best_h')}"
        cols = "  ".join(x for x in (guide, pibt) if x)
        print(f"{t:>5}  {pose:>10} {cmd:>4} {wait:>10}  {blk:<14} {cols}")


def summary(events):
    codes = collections.Counter(
        e["data"]["code"] for e in events if e["layer"] == "wait")
    total = sum(codes.values())
    print("=== fleet wait-attribution (traced agents) ===")
    for code, n in codes.most_common():
        pct = 100.0 * n / total if total else 0.0
        print(f"  {CODE_GLYPH.get(code, '  ')} {code:<10} {n:>7}  {pct:5.1f}%")
    ctx = [e for e in events if e["layer"] == "ctx"]
    blocked = sum(1 for e in ctx if e["data"].get("blocker", -1) != -1)
    cycles = sum(1 for e in ctx if e["data"].get("cycle"))
    print(f"  blocker events: {blocked} (head-on cycles: {cycles})")
    agents = sorted({e["agent"] for e in events})
    print(f"  traced agents: {agents}")
    # Legend for the attribution codes that are catch-alls or proxies.
    print("  legend: EXEC-STOP = a STOP not attributable to a cell-ahead agent "
          "(TPG/edge-collision/dependency); WAIT-PLAN = planner-scheduled hold; "
          "DEADHEAD = move increasing Manhattan-to-goal (wall-blind proxy); "
          "HEADON tags every agent in the block cycle (split by ctx depth to "
          "separate the face-off pair from the queue behind it).")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("trace")
    ap.add_argument("--agent", type=int)
    ap.add_argument("--ticks", default="")
    ap.add_argument("--summary", action="store_true")
    args = ap.parse_args()

    events = load(args.trace)
    if not events:
        print("no events", file=sys.stderr)
        return 1
    if args.summary or args.agent is None:
        summary(events)
    if args.agent is not None:
        lo, hi = parse_window(args.ticks)
        timeline(events, args.agent, lo, hi)
    return 0


if __name__ == "__main__":
    sys.exit(main())

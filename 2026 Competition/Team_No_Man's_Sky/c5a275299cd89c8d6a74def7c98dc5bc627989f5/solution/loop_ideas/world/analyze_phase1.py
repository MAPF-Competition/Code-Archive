#!/usr/bin/env python3
"""Phase-1 World observe-only tracker — validation analysis.

Reads the dense LORR_WORLD_OBSERVE=0,1 sweep (out_*.json under logs/out/) and:
  A. observe-only byte-identity: numTaskFinished OFF (observe=0) vs ON (observe=1),
     per scenario + per map-type group, with delta%.
  B. metrics.world presence in ON cells (observed_ticks>0).
  C. done_total vs top-level numTaskFinished (ground-truth aggregate); hard_commit_total>=done_total.
  D. event-level join of metrics.world.events (SoA) with harness js["events"] on (task_id, seq):
     match-rate, false-positives (World event w/o harness match), false-negatives
     (harness completions World missed). Task tuple = [task_id, t_revealed, [row,col,...]] →
     waypoint_count = len(locs)//2 (to_json emits row+col per waypoint).

Reference predicate (TaskManager::check_finished_tasks): on reaching waypoint idx, push
(timestep, agent, task_id, idx_next_loc_after_increment=seq). Completion (done) = seq==wpc.
World emits hard_commit at seq==1 (kind 1) and done at seq==wpc (kind 2).
"""
import json, glob, re, sys
from collections import Counter, defaultdict

OUT_DIR = "logs/out"
MAP_ORDER = ["simple", "tunnel", "maze", "room", "rand"]
FNAME_RE = re.compile(r"out_(.+?)_(\d\d)_CONFIG_CONFIG_CONFIG_CONFIG_world_observe=(\d)\.json$")


def load(path):
    with open(path) as f:
        return json.load(f)


def discover():
    """scenario -> {0: path, 1: path}"""
    cells = defaultdict(dict)
    for p in glob.glob(f"{OUT_DIR}/out_*.json"):
        m = FNAME_RE.search(p.split("/")[-1])
        if not m:
            continue
        scenario, _cellidx, observe = m.group(1), m.group(2), int(m.group(3))
        cells[scenario][observe] = p
    return cells


def maptype(scenario):
    return scenario.split("-")[0]


def scen_sort_key(scenario):
    pre = maptype(scenario)
    suf = scenario.split("-", 1)[1] if "-" in scenario else ""
    order = MAP_ORDER.index(pre) if pre in MAP_ORDER else 99
    num = int(suf) if suf.isdigit() else 10_000 + (ord(suf[0]) if suf else 0)
    return (order, num, scenario)


def wpc_map(doc):
    """task_id -> waypoint_count (= len(flattened row/col locations)//2)."""
    out = {}
    for t in doc.get("tasks", []):
        if isinstance(t, list) and len(t) >= 3 and isinstance(t[2], list):
            out[t[0]] = len(t[2]) // 2
    return out


def event_join(doc):
    """Join metrics.world.events with harness js['events'] on (task_id, seq)."""
    world = doc["metrics"]["world"]
    we = world.get("events")
    res = {}
    # harness events: [timestep, agent, task_id, seq]
    H = {}                      # (task_id, seq) -> (agent, tick)
    H_dup = 0
    harness_seq = Counter()
    for t_step, agent, task_id, seq in doc.get("events", []):
        key = (task_id, seq)
        if key in H:
            H_dup += 1
        H[key] = (agent, t_step)
        harness_seq[seq] += 1
    wpc = wpc_map(doc)
    # harness completed task set (event whose seq == that task's waypoint count)
    harness_completed = set()
    harness_committed = set()
    for (task_id, seq) in H.keys():
        w = wpc.get(task_id)
        if w is not None and seq == w:
            harness_completed.add(task_id)
        if seq == 1:
            harness_committed.add(task_id)
    res["harness_events"] = len(doc.get("events", []))
    res["harness_unique_keys"] = len(H)
    res["harness_dup_keys"] = H_dup
    res["harness_seq_hist"] = dict(sorted(harness_seq.items()))
    res["harness_completed"] = len(harness_completed)
    res["harness_committed"] = len(harness_committed)

    if not we or not we.get("tick"):
        res["world_events"] = 0
        res["note"] = "world.events empty (LORR_STATS off?)"
        return res
    n = len(we["tick"])
    matched = 0
    fp = 0
    agent_mismatch = 0
    tick_delta = Counter()
    world_done = set()
    world_commit = set()
    fp_examples = []
    for i in range(n):
        task_id = we["task_id"][i]
        seq = we["seq"][i]
        agent = we["agent"][i]
        tick = we["tick"][i]
        kind = we["kind"][i]
        if kind == 2:
            world_done.add(task_id)
        if kind == 1:
            world_commit.add(task_id)
        key = (task_id, seq)
        if key in H:
            matched += 1
            h_agent, h_tick = H[key]
            if h_agent != agent:
                agent_mismatch += 1
            tick_delta[tick - h_tick] += 1
        else:
            fp += 1
            if len(fp_examples) < 5:
                fp_examples.append((task_id, seq, agent, tick, kind))
    res["world_events"] = n
    res["matched"] = matched
    res["false_positive"] = fp
    res["match_rate"] = matched / n if n else 0.0
    res["agent_mismatch"] = agent_mismatch
    res["world_done"] = len(world_done)
    res["world_commit"] = len(world_commit)
    # false negatives: harness completions the World missed (no world done event)
    res["fn_done"] = len(harness_completed - world_done)
    res["fp_done"] = len(world_done - harness_completed)   # world done for task harness didn't complete
    res["fn_commit"] = len(harness_committed - world_commit)
    res["fp_commit"] = len(world_commit - harness_committed)
    # tick offset summary
    if tick_delta:
        deltas = sorted(tick_delta.items())
        res["tick_delta_hist"] = dict(deltas[:8])
        # weighted mean
        tot = sum(c for _, c in deltas)
        res["tick_delta_mean"] = round(sum(d * c for d, c in deltas) / tot, 3)
    res["fp_examples"] = fp_examples
    return res


def main():
    cells = discover()
    scenarios = sorted(cells.keys(), key=scen_sort_key)
    print(f"# discovered {len(scenarios)} scenarios, "
          f"{sum(len(v) for v in cells.values())} cells\n")

    # ---- Part A: OFF vs ON finished ----
    rows = []
    group_off = Counter()
    group_on = Counter()
    missing = []
    for s in scenarios:
        c = cells[s]
        if 0 not in c or 1 not in c:
            missing.append(s)
            continue
        off = load(c[0]).get("numTaskFinished")
        on = load(c[1]).get("numTaskFinished")
        d = on - off
        dp = (d / off * 100.0) if off else 0.0
        rows.append((s, off, on, d, dp))
        group_off[maptype(s)] += off
        group_on[maptype(s)] += on

    print("## A. observe-only finished (numTaskFinished): OFF (observe=0) vs ON (observe=1)")
    print(f"{'scenario':<12} {'OFF':>8} {'ON':>8} {'d':>7} {'d%':>8}")
    worst = (0.0, None)
    for s, off, on, d, dp in rows:
        flag = "  <-- >1.5%" if abs(dp) > 1.5 else ""
        print(f"{s:<12} {off:>8} {on:>8} {d:>7} {dp:>7.3f}%{flag}")
        if abs(dp) > abs(worst[0]):
            worst = (dp, s)
    print()
    print("## A-group totals")
    print(f"{'map':<10} {'OFF':>10} {'ON':>10} {'d':>8} {'d%':>8}")
    tot_off = tot_on = 0
    for mt in MAP_ORDER:
        if group_off.get(mt):
            o, n = group_off[mt], group_on[mt]
            tot_off += o
            tot_on += n
            print(f"{mt:<10} {o:>10} {n:>10} {n-o:>8} {(n-o)/o*100:>7.3f}%")
    print(f"{'TOTAL':<10} {tot_off:>10} {tot_on:>10} {tot_on-tot_off:>8} "
          f"{(tot_on-tot_off)/tot_off*100:>7.3f}%")
    print(f"\nmax |per-scenario delta%| = {abs(worst[0]):.3f}% at {worst[1]}")
    if missing:
        print(f"!! MISSING cell(s): {missing}")
    print()

    # ---- Part B/C: metrics.world presence + done_total vs numTaskFinished (all ON) ----
    print("## B+C. metrics.world (ON cells): observed_ticks, hard_commit>=done, done_total vs numTaskFinished")
    print(f"{'scenario':<12} {'obs_ticks':>9} {'hardcmt':>9} {'done':>9} {'numTF':>9} "
          f"{'resid':>6} {'resid%':>7} {'hc>=done':>8} {'in_delay_ticks':>14} {'maxAge':>6}")
    absent = []
    bad_hc = []
    resid_all = []
    for s in scenarios:
        if 1 not in cells[s]:
            continue
        doc = load(cells[s][1])
        w = doc.get("metrics", {}).get("world")
        ntf = doc.get("numTaskFinished")
        if not w or w.get("observed_ticks", 0) <= 0:
            absent.append(s)
            continue
        hc = w["hard_commit_total"]
        dn = w["done_total"]
        resid = ntf - dn
        residp = resid / ntf * 100.0 if ntf else 0.0
        resid_all.append((s, resid, residp))
        ok = "OK" if hc >= dn else "FAIL"
        if hc < dn:
            bad_hc.append(s)
        print(f"{s:<12} {w['observed_ticks']:>9} {hc:>9} {dn:>9} {ntf:>9} "
              f"{resid:>6} {residp:>6.3f}% {ok:>8} {w['agents_in_delay_ticks']:>14} {w['max_delay_age']:>6}")
    if absent:
        print(f"!! metrics.world ABSENT/empty in ON cells: {absent}")
    if bad_hc:
        print(f"!! hard_commit_total < done_total in: {bad_hc}")
    if resid_all:
        residps = [r[2] for r in resid_all]
        print(f"\nresidual (numTaskFinished - done_total): "
              f"min {min(residps):.3f}%  max {max(residps):.3f}%  "
              f"mean {sum(residps)/len(residps):.3f}%")
        neg = [r for r in resid_all if r[1] < 0]
        if neg:
            print(f"!! negative residual (done_total > numTaskFinished) in: {[(s,r) for s,r,_ in neg]}")
    print()

    # ---- Part D: deep event-join (one scenario per map type + rand-C noise ref) ----
    deep = []
    for mt in MAP_ORDER:
        for s in scenarios:
            if maptype(s) == mt and 1 in cells[s]:
                deep.append(s)
                break
    for extra in ("rand-C",):
        if extra in cells and 1 in cells[extra] and extra not in deep:
            deep.append(extra)
    print("## D. event-level join (metrics.world.events vs harness events, key=(task_id,seq))")
    for s in deep:
        doc = load(cells[s][1])
        r = event_join(doc)
        print(f"\n### {s}")
        print(f"  harness events={r['harness_events']} (unique keys={r['harness_unique_keys']}, "
              f"dup keys={r['harness_dup_keys']}), seq hist={r['harness_seq_hist']}")
        print(f"  world events={r['world_events']}  matched={r.get('matched')}  "
              f"FP(world w/o harness)={r.get('false_positive')}  "
              f"match_rate={r.get('match_rate', 0)*100:.4f}%  agent_mismatch={r.get('agent_mismatch')}")
        print(f"  DONE:   harness_completed={r['harness_completed']}  world_done={r.get('world_done')}  "
              f"FN(missed completions)={r.get('fn_done')}  FP_done={r.get('fp_done')}")
        print(f"  COMMIT: harness_committed={r['harness_committed']}  world_commit={r.get('world_commit')}  "
              f"FN_commit={r.get('fn_commit')}  FP_commit={r.get('fp_commit')}")
        print(f"  tick offset (world-harness): mean={r.get('tick_delta_mean')}  hist(head)={r.get('tick_delta_hist')}")
        if r.get("fp_examples"):
            print(f"  FP examples (task,seq,agent,tick,kind): {r['fp_examples']}")


if __name__ == "__main__":
    sys.exit(main())

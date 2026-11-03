#!/usr/bin/env python3
# Report the decision matrix: median over seeds, % vs default, per budget.
import json, statistics
R = "/tmp/matrix/res"
def t(p):
    try:
        d = json.load(open(p)); return d['numTaskFinished'], d.get('numScheduleErrors',0)+d.get('numPlannerErrors',0)
    except Exception:
        return None, 0
maps = "maze room random city game fulfilment iron".split()
cfgs = ['k05t6', 'k1t6', 'k05t0']
for tl in ['250', '1000', '5000']:
    print(f"\n--- budget tl={tl} (scheduler ~{int(tl)//2-10}ms) ---")
    print(f"{'map':12s}{'default':>9s}" + "".join(f"{c:>10s}" for c in cfgs) + "   errs")
    for m in maps:
        e = 0; meds = {}
        for l in ['default'] + cfgs:
            vs = []
            for s in range(6):
                v, ee = t(f"{R}/{m}_s{s}_t{tl}_{l}.json")
                if v: vs.append(v)
                e += ee
            meds[l] = statistics.median(vs) if vs else None
        b = meds['default']; row = f"{m:12s}{int(b) if b else 0:>9d}"
        for c in cfgs:
            v = meds[c]
            row += f"{(v/b-1)*100:>+9.1f}%" if (v and b) else f"{'?':>10s}"
        print(row + f"   {e}")

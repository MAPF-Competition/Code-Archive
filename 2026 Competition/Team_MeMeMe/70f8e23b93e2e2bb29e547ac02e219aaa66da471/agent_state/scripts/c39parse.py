#!/usr/bin/env python3
import sys, re, json, glob, os
# usage: c39parse.py <results_tag_dir_glob> <map>
tag_glob, mp = sys.argv[1], sys.argv[2]
for d in sorted(glob.glob(tag_glob)):
    log = os.path.join(d, "mock26", f"{mp}.log")
    js  = os.path.join(d, "mock26", f"{mp}.json")
    if not os.path.exists(log): continue
    tasks = json.load(open(js)).get("numTaskFinished") if os.path.exists(js) else None
    regev=[]; rcr=[]; rg=[]; rx=[]; iters=[]; errs=0
    for line in open(log):
        if "LACAM stats" not in line: continue
        def g(k):
            m=re.search(rf"{k}=([0-9.]+)", line); return float(m.group(1)) if m else None
        v=g("regev");  regev.append(v if v is not None else 0)
        r=g("rcr");    rcr.append(r if r is not None else 0)
        rgv=g("rg");   rg.append(int(rgv) if rgv is not None else 0)
        rxv=g("rx");   rx.append(int(rxv) if rxv is not None else 0)
        it=g("iters"); iters.append(int(it) if it is not None else 0)
    ncalls=len(iters)
    tag=os.path.basename(d)
    regev_pos = sum(1 for x in regev if x>0)
    print(f"{tag}: tasks={tasks} calls={ncalls} "
          f"iters_sum={sum(iters)} iters_max={max(iters) if iters else 0} "
          f"rg={rg[0] if rg else '-'} rx={rx[0] if rx else '-'} "
          f"regev_pos_calls={regev_pos}/{ncalls} "
          f"regev_mean={sum(regev)/ncalls:.0f} rcr_mean={sum(rcr)/ncalls:.3f}")

#!/usr/bin/env python3
import json, re, sys, statistics as st

J, L, RSSKB, LABEL = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
try:
    d = json.load(open(J))
    tasks = d.get("numTaskFinished"); perr = d.get("numPlannerErrors")
    serr = d.get("numScheduleErrors"); tmo = d.get("numEntryTimeouts")
    team = d.get("teamSize")
except Exception:
    tasks=perr=serr=tmo=team=None

lines = open(L, errors="ignore").read().splitlines()
stat = [ln for ln in lines if "LACAM stats" in ln]
def field(ln, k):
    m = re.search(r"\b"+re.escape(k)+r"=([-\d.]+)", ln)
    return float(m.group(1)) if m else None
def col(k):
    return [field(ln,k) for ln in stat if field(ln,k) is not None]

iters=col("iters"); ms=col("ms"); tl=col("tl")
lg=col("lg"); lgb=col("lgbuilt"); lgms=col("lgms"); lgq=col("lgq")
lgflip=col("lgflip"); lgdev=col("lgdev")

def med(x): return round(st.median(x),2) if x else None
def mx(x): return round(max(x),3) if x else None
def mn(x): return round(min(x),3) if x else None

ncalls=len(stat); N=team
lgb_frac=[round(b/N,3) for b in lgb] if (lgb and N) else []
punct=all(m<=t for m,t in zip(ms,tl)) if (ms and tl) else None
overruns=sum(1 for m,t in zip(ms,tl) if m>t) if (ms and tl) else None
lgb_w10=lgb[9] if len(lgb)>=10 else (lgb[-1] if lgb else None)
lgbfrac_w10=round(lgb_w10/N,3) if (lgb_w10 is not None and N) else None
# lgms <= LGBOX check (box default 120; env override honored elsewhere)
lgms_over=sum(1 for x in lgms if x>120.0) if lgms else None
rss_gb=round(int(float(RSSKB))/1024/1024,2)

print(f"=== {LABEL} ===")
print(f"tasks={tasks} perr={perr} serr={serr} tmo={tmo} team={N} ncalls={ncalls} RSS={rss_gb}GB")
print(f"iters: med={med(iters)} min={mn(iters)} max={mx(iters)}")
print(f"ms: med={med(ms)} max={mx(ms)}  tl~{tl[0] if tl else '?'}  punctual={punct} overruns={overruns}")
print(f"lg={lg[0] if lg else None}")
print(f"lgbuilt: w10={lgb_w10}({lgbfrac_w10} of N) maxfrac={mx(lgb_frac)} final={lgb[-1] if lgb else None}")
print(f"lgms: max={mx(lgms)} med={med(lgms)} over120={lgms_over}   lgq: final={lgq[-1] if lgq else None} max={mx(lgq)}")
print(f"lgflip: max={mx(lgflip)} med={med(lgflip)} mean={round(sum(lgflip)/len(lgflip),4) if lgflip else None} nonzero_calls={sum(1 for x in lgflip if x>0) if lgflip else 0}")
print(f"lgdev: med={med(lgdev)} max={mx(lgdev)}")
rcr=col("rcr"); tled=col("tled")
print(f"rcr: med={med(rcr)}  tled: med={med(tled)}")
if stat:
    tailk=re.search(r"(lg=.*)$", stat[-1])
    print("lastcall lg riders:", tailk.group(1) if tailk else "n/a")
# machine-readable summary line
print(f"SUMMARY tasks={tasks} itmed={med(iters)} itmin={mn(iters)} punct={punct} rss={rss_gb} "
      f"lgbw10={lgbfrac_w10} lgmsmax={mx(lgms)} lgflipmax={mx(lgflip)} lgflipmed={med(lgflip)} "
      f"lgdevmed={med(lgdev)} perr={perr} tmo={tmo}")

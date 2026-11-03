#!/usr/bin/env python3
import json, re, sys, statistics as st

J, L, RSSKB, LABEL = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]
try:
    d = json.load(open(J))
    tasks = d.get("numTaskFinished"); perr = d.get("numPlannerErrors")
    serr = d.get("numScheduleErrors"); tmo = d.get("numEntryTimeouts")
    team = d.get("teamSize")
except Exception as e:
    tasks=perr=serr=tmo=team=None

lines = open(L, errors="ignore").read().splitlines()
stat = [ln for ln in lines if "LACAM stats" in ln]
def field(ln, k):
    m = re.search(r"\b"+re.escape(k)+r"=([-\d.]+)", ln)
    return float(m.group(1)) if m else None

def col(k):
    return [field(ln,k) for ln in stat if field(ln,k) is not None]

iters = col("iters"); ms = col("ms"); tl = col("tl")
gp = col("gp"); gpref = col("gpref"); gpq = col("gpqueue"); gpb = col("gpbuilt")
gpms = col("gpms"); gpdev = col("gpdev"); gpflip = col("gpflip")
lat1 = col("lat1"); latch = [re.search(r"latch=(v\d)",ln).group(1) for ln in stat if re.search(r"latch=(v\d)",ln)]

def med(x): return round(st.median(x),2) if x else None
def mx(x): return round(max(x),3) if x else None
def mn(x): return round(min(x),3) if x else None

ncalls = len(stat)
N = team
# gpbuilt fraction of N
gpb_frac = [round(b/N,3) for b in gpb] if (gpb and N) else []
# punctuality: ms<=tl per call
punct = all(m <= t for m,t in zip(ms,tl)) if (ms and tl) else None
overruns = sum(1 for m,t in zip(ms,tl) if m>t) if (ms and tl) else None
# gpbuilt by ~window10 (10th stat line, 0-idx 9)
gpb_w10 = gpb[9] if len(gpb)>=10 else (gpb[-1] if gpb else None)
gpbfrac_w10 = round(gpb_w10/N,3) if (gpb_w10 is not None and N) else None

rss_gb = round(int(float(RSSKB))/1024/1024,2)
print(f"=== {LABEL} ===")
print(f"tasks={tasks} perr={perr} serr={serr} tmo={tmo} team={N} ncalls={ncalls} RSS={rss_gb}GB")
print(f"iters: med={med(iters)} min={mn(iters)} max={mx(iters)}")
print(f"ms: med={med(ms)} max={mx(ms)}  tl~{tl[0] if tl else '?'}  punctual={punct} overruns={overruns}")
print(f"gp={gp[0] if gp else None} latch={latch[-1] if latch else '?'} lat1={lat1[0] if lat1 else None}")
print(f"gpbuilt: w10={gpb_w10}({gpbfrac_w10} of N) maxfrac={mx(gpb_frac)} final={gpb[-1] if gpb else None}")
print(f"gpref: sum={round(sum(gpref),1) if gpref else None} maxpercall={mx(gpref)}  gpqueue: final={gpq[-1] if gpq else None} max={mx(gpq)}")
print(f"gpms: max={mx(gpms)} med={med(gpms)}   gpdev: med={med(gpdev)} max={mx(gpdev)}")
print(f"gpflip: max={mx(gpflip)} med={med(gpflip)} mean={round(sum(gpflip)/len(gpflip),4) if gpflip else None} nonzero_calls={sum(1 for x in gpflip if x>0) if gpflip else 0}")
# corridor-feedback watch riders
rcr=col("rcr"); tled=col("tled")
print(f"rcr: med={med(rcr)}  tled: med={med(tled)}")
# raw last stat line tail for spot check
if stat:
    tailk = re.search(r"(gp=.*)$", stat[-1])
    print("lastcall gp riders:", tailk.group(1) if tailk else "n/a")

import glob, json, math, os, re, sys
T95 = {1: 12.706, 2: 4.303, 3: 3.182, 4: 2.776}
def sign_p(pos, neg):
    n = pos + neg
    if n == 0: return 1.0
    k = max(pos, neg)
    return min(1.0, 2 * sum(math.comb(n, i) for i in range(k, n + 1)) / 2 ** n)
d = sys.argv[1]
runs = {}
for p in glob.glob(os.path.join(d, "*_s*_[AB].json")):
    m = re.match(r"(\w+)_s(\d+)_([AB])\.json", os.path.basename(p))
    if not m: continue
    runs.setdefault(m.group(1), {}).setdefault(int(m.group(2)), {})[m.group(3)] = json.load(open(p))
print("PAIRED ABBA (one binary; arm = LORR_CONTROLLER only; registered delay seeds; AB/BA order)\n")
print("map       seed    atlas  incumbent     delta   schedErr(A/B) planErr(A/B)")
summary = []
for name in sorted(runs):
    deltas = []
    for seed in sorted(runs[name]):
        a, b = runs[name][seed].get("A"), runs[name][seed].get("B")
        if not a or not b: continue
        da, db = a["numTaskFinished"], b["numTaskFinished"]
        deltas.append(da - db)
        print("%-9s %4d %8d %10d %9d      %d/%d          %d/%d" % (
            name, seed, da, db, da - db, a["numScheduleErrors"], b["numScheduleErrors"],
            a["numPlannerErrors"], b["numPlannerErrors"]))
    n = len(deltas)
    if n < 2: continue
    mean = sum(deltas) / n
    sd = math.sqrt(sum((x - mean) ** 2 for x in deltas) / (n - 1))
    half = T95[n - 1] * sd / math.sqrt(n)
    pos = sum(1 for x in deltas if x > 0)
    summary.append((name, n, mean, mean - half, mean + half, pos, n - pos, sign_p(pos, n - pos)))
print("\nmap        n      meanD              95% t-CI        sign(+/-)     p")
for name, n, mean, lo, hi, pos, neg, p in summary:
    print("%-9s %2d %10.1f   [%9.1f, %9.1f]   %d/%-3d  %6.3f" % (name, n, mean, lo, hi, pos, neg, p))
print("\nR7 NAMED GATES (atlas arms; the bridge force-prints on EVERY violation)")
viol = []
for p in sorted(glob.glob(os.path.join(d, "*_A.log"))):
    t = open(p, errors="replace").read()
    s = [int(x) for x in re.findall(r"all_wait_streak_max=(\d+)", t)]
    b = [int(x) for x in re.findall(r"busy_after_deadline=(\d+)", t)]
    l = [int(x) for x in re.findall(r"late_windows=(\d+)", t)]
    ms, mb, ml = max(s or [0]), max(b or [0]), max(l or [0])
    f = ""
    if mb > 0: f += "  BUSY!"; viol.append(os.path.basename(p))
    if ms > 2: f += "  STREAK!"; viol.append(os.path.basename(p))
    print("  %-22s max_streak=%-4d busy=%-4d late=%-4d%s" % (os.path.basename(p), ms, mb, ml, f))
print("\nGATE busy_after_deadline==0 AND all_wait_streak_max<=2 on every atlas arm: %s" % (
    "PASS" if not viol else "FAIL " + str(sorted(set(viol)))))

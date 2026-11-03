#!/usr/bin/env bash
# Print the delta between two swept arms -- but ONLY after proving they are comparable.
# Usage: compare.sh <arm-a> <arm-b>
#
# WHAT "COMPARABLE" MEANS HERE, and every clause was bought with a wrong answer:
#
#   SAME PROBLEM.  A sweep that fell back to a different instance reported orz 837 -> 345 and it
#                  was read as a 59% collapse. The arms were orz-boot_3600 and orz-example_1800.
#
#   SAME PROGRAM.  Every run stamps [BUILD] stamp=<git-short>-<utc> into its log, and no script
#                  had ever read it. A baseline swept before a rebuild and a treatment swept
#                  after are a comparison of BUILDS, not of arms. And the stamp alone is not
#                  enough -- it is baked at CMAKE CONFIGURE time, so editing code and rebuilding
#                  leaves it unchanged. The identity that cannot lie is the SHA OF THE BINARY.
#
#   SAME ARM, MINUS ONE KNOB. Nothing ever checked what the binary actually RESOLVED to. Two arms
#                  could differ in NO knob at all -- an A/A dressed up as an A/B -- or in a whole
#                  planner, and this script would subtract them and print a percentage. So the
#                  [ATLAS:CONFIG] banners are diffed, and the arms must differ in AT LEAST ONE
#                  token (or it is not an experiment).
#
# A comparison whose provenance does not match is not a weak result. It is NOT A RESULT, and this
# script exits rather than print one.
#
# AND IT IS STILL ONLY A SCREEN. One seed per arm, no replication, no CI. A percentage printed
# here is a POINT ESTIMATE and is labelled as one; a shipping claim needs `lorrh ab` (paired,
# multi-seed, CI, sign test). Anything this prints is a reason to run that, never a substitute.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
a="${1:?usage: compare.sh <arm-a> <arm-b>}"
b="${2:?}"
dir="$ROOT/results/atlas_sweep"

for f in "$dir/$a.tsv" "$dir/$b.tsv"; do
  [ -s "$f" ] || { echo "compare: no sweep at $f" >&2; exit 1; }
done

python3 - "$dir/$a.tsv" "$dir/$b.tsv" "$a" "$b" <<'PY'
import sys

def kvs(text):
    d = {}
    for tok in text.replace('(', ' ').replace(')', ' ').split():
        if '=' in tok:
            k, _, v = tok.partition('=')
            d[k] = v
    return d

def load(p):
    # Each row is  PROV \t LEDGER \t M0. The IDENTITY is parsed from the PROV field ALONE --
    # `ticks` means the run's horizon there and the fleet's agent-ticks in the M0 line, and
    # letting the two share a namespace once made this script refuse a comparison that was fine.
    rows = {}
    for line in open(p):
        parts = line.rstrip('\n').split('\t')
        ident = kvs(parts[0])
        if 'key' not in ident:
            continue
        metrics = {}
        for extra in parts[1:]:
            metrics.update(kvs(extra))
        ident['_m'] = metrics
        # A DUPLICATE KEY IS A TORN FILE, NOT A LATER READING. It means two sweeps wrote this tsv,
        # and silently keeping the last row is how one map's number gets attributed to another
        # arm's run. Refuse it.
        if ident['key'] in rows:
            raise SystemExit(f"compare: {p} contains '{ident['key']}' TWICE. That file was written "
                             f"by two sweeps at once and cannot be trusted. Re-sweep the arm.")
        rows[ident['key']] = ident
    return rows

pa, pb, na, nb = sys.argv[1:5]
A, B = load(pa), load(pb)

# THE PROBLEM must be identical. THE PROGRAM must be identical. The ARM must not be.
PROBLEM = ('path', 'inst_sha', 'variant', 'variant_sha', 'map_sha', 'task_sha', 'agent_sha',
           'dims', 'agents', 'seed', 'horizon')
PROGRAM = ('bin_sha', 'build')

fatal = []
for k in sorted(set(A) & set(B)):
    for f in PROBLEM:
        if A[k].get(f) != B[k].get(f):
            fatal.append(f"{k}: DIFFERENT PROBLEM -- {f}: {na}={A[k].get(f)} {nb}={B[k].get(f)}")
    for f in PROGRAM:
        if A[k].get(f) != B[k].get(f):
            fatal.append(f"{k}: DIFFERENT BINARY -- {f}: {na}={A[k].get(f)} {nb}={B[k].get(f)}"
                         f"  (this is a comparison of BUILDS, not of arms)")

missing = sorted(set(A) ^ set(B))
for m in missing:
    fatal.append(f"{m}: present in only one arm")

# The ARMS. What the BINARY resolved to, not what we asked for.
def arm_tokens(r):
    raw = r.get('arm', '')
    return dict(t.split('=', 1) for t in raw.split(',') if '=' in t)

diffs = {}
for k in sorted(set(A) & set(B)):
    ta, tb = arm_tokens(A[k]), arm_tokens(B[k])
    keys = set(ta) | set(tb)
    # Tokens that REPORT the map rather than configure the run (lane_cells, free_cells, robots,
    # map, lane_ok, ...) are identical by construction on the same instance; if they are not,
    # that is caught above. What matters is the CONFIGURED difference.
    d = sorted(f"{x}: {ta.get(x,'-')} -> {tb.get(x,'-')}" for x in keys if ta.get(x) != tb.get(x))
    diffs[k] = d

# A map where the two arms resolve to the SAME configuration is an A/A. That is not an error --
# it is the strongest possible statement that the mechanism is a NO-OP there, and a pinned
# mechanism is SUPPOSED to be a no-op off its map class. It is reported as such, and its delta
# (pure seed noise) is not.
#
# What IS an error is every map being an A/A: then nothing was tested at all, and any table
# printed would be a null experiment dressed up as a result.
noop = [k for k in diffs if not diffs[k]]
if len(noop) == len(diffs) and diffs:
    fatal.append("EVERY MAP IS AN A/A -- the two arms resolve to identical configurations "
                 "everywhere. Nothing was tested. Any delta here is seed noise.")

if fatal:
    print("REFUSING TO COMPARE.")
    for m in fatal:
        print(f"  {m}")
    sys.exit(2)

print(f"{'map':<9} {na:>8} {nb:>8} {'delta':>9} | {'starved':>17} {'CONTND':>17} {'cut%':>13}")
for k in sorted(set(A) & set(B)):
    ta, tb = int(A[k]['tasks']), int(B[k]['tasks'])
    d = 100.0 * (tb - ta) / ta if ta else 0.0
    if not diffs[k]:
        print(f"{k:<9} {ta:>8} {tb:>8} {'A/A':>9} | the arms are IDENTICAL here: the mechanism "
              f"resolved to a NO-OP, proved, not assumed")
        continue
    def cut(r):
        m = r['_m']
        p = float(m.get('published', 0) or 0)
        return 100.0 * float(m.get('order_cut', 0) or 0) / p if p else 0.0
    am, bm = A[k]['_m'], B[k]['_m']
    print(f"{k:<9} {ta:>8} {tb:>8} {d:>+8.1f}% | "
          f"{am.get('starved','-'):>7} ->{bm.get('starved','-'):>7} "
          f"{am.get('contended','-'):>7} ->{bm.get('contended','-'):>7} "
          f"{cut(A[k]):>5.1f} ->{cut(B[k]):>5.1f}")

print(f"\nsame problem (instance/map/tasks/agents/seed/horizon) and same binary "
      f"(bin_sha={next(iter(A.values()))['bin_sha']}, stamp={next(iter(A.values()))['build']}).")
print("the arms differ in exactly these resolved knobs:")
for k in sorted(diffs):
    if diffs[k]:
        print(f"  {k:<9} {'; '.join(diffs[k])}")
print("\nSCREEN ONLY -- one seed per arm, no replication, no CI. These percentages are point "
      "estimates.\nA shipping claim needs `lorrh ab` (paired, multi-seed, 95% CI, sign test).")
PY

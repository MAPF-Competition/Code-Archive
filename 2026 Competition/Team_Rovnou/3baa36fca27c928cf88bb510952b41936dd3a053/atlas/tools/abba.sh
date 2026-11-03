#!/usr/bin/env bash
# A PAIRED A/B ON A REGISTRY INSTANCE, WITH THE STATISTICS THAT LET IT BE CALLED AN EFFECT.
#
# Usage: abba.sh <registry-key> <ticks> <seeds> "<envA>" "<envB>" "<expect-a>" "<expect-b>"
#   e.g. abba.sh room 3000 8 "" "LORR_ATLAS_PRIO=1" "atlas_prio=off" "atlas_prio=on"
#
# WHY NOT scripts/bench.sh. Its `--problem orz` resolves to orz-example_1800.json. Every screen in
# this campaign was run on orz-boot_3600.json, which is what the instance REGISTRY calls `orz`. Those
# are DIFFERENT PROBLEMS, and comparing one against the other is precisely the accident that once had
# this campaign reporting a 59% regression that was really two different maps. bench.sh is protected
# and cannot be taught the registry, so the paired run is done here, through run_instance.sh, which
# resolves every instance through the registry and FAILS on a name that is not in it.
#
# WHAT MAKES THIS AN EFFECT AND NOT A NUMBER:
#   * PAIRED. Each seed is run under BOTH arms, and the statistic is the per-seed DELTA. A seed's
#     difficulty cancels; only the arm survives.
#   * ONE BINARY. remote_sweep.sh refuses a dirty tree and stamps the commit; every log carries
#     src_commit/src_dirty/bin_sha and this script asserts they agree across all 2N runs.
#   * BOTH ARMS ASSERT ENGAGEMENT. The `expect` strings are matched against what the BINARY RESOLVED
#     and printed in its own banner -- never against what we asked for. Three no-op knobs have been
#     measured in this campaign: a knob can reach the binary, appear in the banner, and change
#     nothing. An arm that cannot be named in its own log is an arm you cannot claim a number for.
#   * AND EVERY GATE run_instance.sh CARRIES: the ledger closes, the framework recorded no planner or
#     schedule errors, and nothing crossed the hard deadline. A run that broke the rules and limped
#     to a low score is not a worse arm; it is not an arm.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

key="${1:?usage: abba.sh <key> <ticks> <seeds> <envA> <envB> <expect-a> <expect-b>}"
ticks="${2:?}"
seeds="${3:?}"
envA="${4:-}"
envB="${5:?}"
expectA="${6:?}"
expectB="${7:?}"

outdir="$ROOT/results/atlas_abba/${key}"
mkdir -p "$outdir"

REGISTRY="$ROOT/atlas/tools/instances.tsv"
rel="$(awk -v k="$key" '$1 == k { print $2; exit }' "$REGISTRY")"
[ -n "$rel" ] || { echo "abba: '$key' is not in the registry. Add it -- do not guess." >&2; exit 1; }

# --- SEED VARIANTS -----------------------------------------------------------------------------
# Written NEXT TO the base json so its relative map/agent/task paths stay valid, and removed on exit.
variants=()
cleanup() { for f in ${variants[@]+"${variants[@]}"}; do rm -f "$f"; done; }
trap cleanup EXIT

echo "abba: $key x $seeds seeds x 2 arms = $((seeds * 2)) runs"

pids=()
for s in $(seq 1 "$seeds"); do
    var="${rel%.json}_abbaseed${s}.json"
    python3 - "$ROOT/$rel" "$ROOT/$var" "$s" <<'PY'
import json, sys
src, dst, seed = sys.argv[1], sys.argv[2], int(sys.argv[3])
d = json.load(open(src))
d.setdefault('delayConfig', {})['seed'] = seed
json.dump(d, open(dst, 'w'))
PY
    variants+=("$ROOT/$var")
    # A seed variant is not in the registry, and it must not be: run_instance.sh resolves by KEY.
    # So it is handed the resolved PATH through the same gates, via ATLAS_INSTANCE_OVERRIDE, which
    # run_instance.sh accepts ONLY when the base key it accompanies is a registry entry.
    for arm in A B; do
        e="$envA"; [ "$arm" = "B" ] && e="$envB"
        (
            ATLAS_INSTANCE_OVERRIDE="$var" \
                "$ROOT/atlas/tools/run_instance.sh" "$key" "$ticks" \
                "$outdir/seed${s}_${arm}.log" LORR_CONTROLLER=atlas $e \
                > "$outdir/.seed${s}_${arm}.prov" 2>"$outdir/.seed${s}_${arm}.err"
        ) &
        pids+=($!)
        # Bound the concurrency: the planner is deadline-bound, and although the CLOCK gate would
        # catch an overrun, a run thrown away is a run re-run.
        while [ "$(jobs -rp | wc -l)" -ge "${ABBA_JOBS:-6}" ]; do wait -n 2>/dev/null || break; done
    done
done
wait

# --- THE GATES, BEFORE ANY ARITHMETIC ----------------------------------------------------------
fail=0
for s in $(seq 1 "$seeds"); do
    for arm in A B; do
        if [ ! -s "$outdir/.seed${s}_${arm}.prov" ]; then
            echo "abba: seed $s arm $arm FAILED --" >&2
            head -3 "$outdir/.seed${s}_${arm}.err" >&2
            fail=1
        fi
    done
done
[ "$fail" -eq 0 ] || exit 1

commits=$(grep -h -o 'src_commit=[0-9a-f]*' "$outdir"/seed*_*.log | sort -u | wc -l | tr -d ' ')
[ "$commits" = "1" ] || { echo "abba: $commits DIFFERENT SOURCE COMMITS -- a comparison of BUILDS." >&2; exit 1; }
bins=$(grep -h -o 'bin_sha=[0-9a-f]*' "$outdir"/seed*_*.log | sort -u | wc -l | tr -d ' ')
[ "$bins" = "1" ] || { echo "abba: $bins DIFFERENT BINARIES." >&2; exit 1; }

for s in $(seq 1 "$seeds"); do
    grep -q "$expectA" "$outdir/seed${s}_A.log" \
        || { echo "abba: seed $s arm A does not say '$expectA' in its OWN BANNER." >&2; exit 1; }
    grep -q "$expectB" "$outdir/seed${s}_B.log" \
        || { echo "abba: seed $s arm B does not say '$expectB' in its OWN BANNER." >&2; exit 1; }
done
echo "abba: ONE binary, and every arm named itself in its own banner."

# --- AND ONLY NOW, THE ARITHMETIC ---------------------------------------------------------------
python3 - "$outdir" "$seeds" "$key" <<'PY'
import re, statistics as st, sys, pathlib

outdir, seeds, key = sys.argv[1], int(sys.argv[2]), sys.argv[3]

def tasks(p):
    t = pathlib.Path(p).read_text(errors="replace")
    m = re.findall(r"\btasks=(\d+)", t)
    if not m:
        raise SystemExit(f"abba: no tasks= in {p}")
    return int(m[-1])

A = [tasks(f"{outdir}/seed{s}_A.log") for s in range(1, seeds + 1)]
B = [tasks(f"{outdir}/seed{s}_B.log") for s in range(1, seeds + 1)]
d = [b - a for a, b in zip(A, B)]          # POSITIVE = the treatment won

n = len(d)
mean = st.mean(d)
sd = st.stdev(d) if n > 1 else 0.0
# Two-sided 95% t interval on the PAIRED delta.
tcrit = {2: 12.706, 3: 4.303, 4: 3.182, 5: 2.776, 6: 2.571, 7: 2.447,
         8: 2.365, 9: 2.306, 10: 2.262, 11: 2.228, 12: 2.201}.get(n - 1, 1.96)
half = tcrit * sd / (n ** 0.5) if n > 1 else 0.0
lo, hi = mean - half, mean + half
wins = sum(1 for x in d if x > 0)

# Exact two-sided sign test, ties dropped.
nz = [x for x in d if x != 0]
k = sum(1 for x in nz if x > 0)
m = len(nz)
def C(n_, r):
    num = den = 1
    for i in range(r):
        num *= n_ - i
        den *= i + 1
    return num // den
if m:
    tail = sum(C(m, i) for i in range(0, min(k, m - k) + 1)) / (2 ** m)
    p = min(1.0, 2 * tail)
else:
    p = 1.0

base_mean = st.mean(A)
pct = 100.0 * mean / base_mean if base_mean else 0.0

print()
print(f"  ABBA  {key}   n={n} paired seeds, one binary, both arms named in their own banner")
print(f"    A (control)   {A}")
print(f"    B (treatment) {B}")
print(f"    delta (B-A)   {d}")
print()
print(f"    mean delta = {mean:+.2f} tasks  ({pct:+.2f}% of the control's {base_mean:.1f})")
print(f"    sd = {sd:.2f}   95% CI [{lo:+.2f}, {hi:+.2f}]   B wins {wins}/{n}   sign p = {p:.4f}")
print()
if lo > 0:
    print(f"    VERDICT: WIN. The whole 95% CI is above zero.")
elif hi < 0:
    print(f"    VERDICT: HARM. The whole 95% CI is below zero.")
else:
    print(f"    VERDICT: NULL. The CI includes zero -- this is not an effect.")
PY

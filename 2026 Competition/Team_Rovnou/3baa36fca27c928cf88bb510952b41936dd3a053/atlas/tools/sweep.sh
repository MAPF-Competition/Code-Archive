#!/usr/bin/env bash
# Sweep the canonical map set for ONE arm, and record enough provenance that the arm can be
# PROVEN comparable to another before anyone subtracts one from the other.
#
# Usage: sweep.sh <arm-label> <ticks> [env assignments...]
# Writes  results/atlas_sweep/<arm-label>.tsv  and prints the table.
#
# Pair it with compare.sh, which refuses to print a delta between two arms that did not solve
# the same problem. That refusal is the whole point: this repo has twice reported a regression
# that was really two different instances, and once a +2.4% that was a two-day-old CSV.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
arm="${1:?usage: sweep.sh <arm-label> <ticks> [env...]}"
ticks="${2:?}"
shift 2

# THE CANONICAL SIX, overridable for a single-instance run (the PlanViz path needs one map, not
# six, and there was no honest way to ask for that). Every name still resolves through the REGISTRY
# in run_instance.sh -- an unregistered name is an ERROR there, never a fallback -- so narrowing the
# set cannot smuggle in a problem nobody named.
#   ATLAS_MAPS="maze" bash atlas/tools/sweep.sh viz 300 LORR_CONTROLLER=atlas
read -r -a MAPS <<< "${ATLAS_MAPS:-fulfill random maze room orz ironmini}"
outdir="$ROOT/results/atlas_sweep"
mkdir -p "$outdir"
tsv="$outdir/$arm.tsv"

# ONE SWEEP PER ARM LABEL AT A TIME. Two sweeps writing the same tsv concurrently -- which is what
# happens the moment a run is killed and relaunched -- interleave their rows: the file ends up with
# one map twice and another missing, and compare.sh's key->row map silently keeps whichever landed
# last. That is the torn-artifact class the instance registry was built to kill, wearing a new hat.
lock="$outdir/.$arm.lock"
if ! mkdir "$lock" 2>/dev/null; then
  echo "sweep: arm '$arm' is ALREADY BEING SWEPT (lock at $lock)." >&2
  echo "       Two sweeps writing one tsv interleave their rows. Wait, or remove the lock if the" >&2
  echo "       other run is dead." >&2
  exit 1
fi
trap 'rmdir "$lock" 2>/dev/null || true' EXIT

# Build into a temp file and MOVE it into place, so a killed sweep leaves no half-table behind for
# the next comparison to read as if it were whole.
tmp="$(mktemp)"
: > "$tmp"

# M0-cut v2. The columns are the CAUSAL LEDGER, in MOTIONS, and `eq3` is the column that makes the
# rest of them mean anything: the buckets must sum to order_cut with ZERO residue. v1 printed shares
# of a denominator it did not close against (52-74%) and a node was refused on them.
printf '%-9s %6s | %9s %3s | %7s %7s %7s %7s %7s | %5s | %7s %8s\n' \
       map tasks order_cut eq3 OVERSUP CONTEND NOSUPPLY TURNROOT HELDROOT rtn% cutMiss othMiss

# THE MAPS RUN CONCURRENTLY. They were sequential, and a six-map sweep is the unit of work this
# campaign repeats dozens of times -- so the wall clock of every decision was the SUM of six
# simulations that share nothing: separate instances, separate logs, separate json.
#
# WHY THIS IS SAFE TO PARALLELISE, and it is worth being precise because it would not always be:
# the planner is DEADLINE-BOUND, so CPU contention between concurrent runs could push a window past
# its budget and silently buy throughput the evaluation host would never grant. It cannot pass
# unnoticed here: run_instance.sh's CLOCK gate FAILS any run with busy_after_deadline != 0, and the
# BOOKS gate fails one whose ledger does not close. Parallelism is allowed because the gates catch
# what it could break -- not because it seemed fine.
# CONCURRENCY IS BOUNDED BY MEMORY, NOT BY CORES. Six concurrent fulfill-sized runs (2,500 robots
# each) ran back to back across four sweeps and the binary was ABORTED mid-episode (SIGABRT at
# timetick=1300, no message). Alone, the identical arm completes with EXIT=0 and a clean liveness
# gate. It was never a defect in the thing being measured -- it was MY parallelism.
#
# And the safety argument I wrote when parallelising ("the deadline gate catches what contention
# could break") DOES NOT HOLD FOR A PROCESS THAT DIES: a killed run never reaches a gate at all. It
# just disappears, and a sweep that silently loses its heaviest map is a sweep that lies by omission.
jobs="${SWEEP_JOBS:-3}"
running=0
for k in "${MAPS[@]}"; do
  (
    log="$outdir/${arm}_${k}.log"
    "$ROOT/atlas/tools/run_instance.sh" "$k" "$ticks" "$log" "$@" > "$outdir/.$arm.$k.prov" 2>"$outdir/.$arm.$k.err"
  ) &
  running=$((running + 1))
  if [ "$running" -ge "$jobs" ]; then wait -n 2>/dev/null || wait; running=$((running - 1)); fi
done
wait

for k in "${MAPS[@]}"; do
  log="$outdir/${arm}_${k}.log"
  prov="$(cat "$outdir/.$arm.$k.prov" 2>/dev/null || true)"
  if [ -z "$prov" ]; then
    echo "sweep: $k FAILED --" >&2
    cat "$outdir/.$arm.$k.err" >&2
    exit 1
  fi
  rm -f "$outdir/.$arm.$k.prov" "$outdir/.$arm.$k.err"

  # The metrics come from the SAME log the provenance came from. Never from "the latest csv"
  # in some shared directory -- that is how a bench once reported a run it had not made.
  m0="$(grep '\[ATLAS:M0\]' "$log" | tail -1 || true)"
  led="$(grep '\[ATLAS:LEDGER\]' "$log" | tail -1 || true)"
  cutl="$(grep '\[ATLAS:CUT\]' "$log" | tail -1 || true)"
  res="$(grep '\[ATLAS:RESEARCH\]' "$log" | tail -1 || true)"
  [ -n "$cutl" ] || { echo "sweep: $k -- no [ATLAS:CUT] line. The causal ledger did not run." >&2
                      exit 1; }
  case "$cutl" in
    *"eq3=1"*) : ;;
    *) echo "sweep: $k -- THE CUT LEDGER DOES NOT CLOSE ($cutl). A decomposition with a residue" >&2
       echo "       cannot refuse a node, and the last one did." >&2; exit 1 ;;
  esac
  echo "$prov	$led	$cutl	$res	$m0" >> "$tmp"

  # PARSE THE CUT LINE, AND ONLY IT. `contended=` appears on BOTH [ATLAS:CUT] (a motion COUNT)
  # and [ATLAS:M0] (a robot-tick FRACTION), so a split over the concatenated lines silently
  # overwrote the count with 0.1988 and printed CONTEND=0.0% on every map while eq3 said the
  # ledger closed. That is the `moved=` collision again: a parse that does not say which line it
  # means is not a parse. M0 stays in the tsv; it does not come near this awk.
  echo "$prov $cutl $res" | awk -v m="$k" '{
    for (i = 1; i <= NF; i++) { gsub(/[()]/, "", $i); split($i, a, "="); v[a[1]] = a[2] }
    c = v["cut_motions"] + 0
    pc = c > 0 ? 100 / c : 0
    printf "%-9s %6s | %9d %3s | %6.1f%% %6.1f%% %6.1f%% %6.1f%% %6.1f%% | %4.0f%% | %6.2f%% %7.2f%%\n",
           m, v["tasks"], c, v["eq3"],
           v["oversupply"] * pc, v["contended"] * pc, v["no_supply"] * pc,
           v["turning_root"] * pc, v["held_root"] * pc, v["retainable"] * pc,
           v["cut_miss_rate"] * 100, v["other_miss_rate"] * 100
  }'
done

mv "$tmp" "$tsv"
echo "arm '$arm' -> $tsv"

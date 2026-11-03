#!/usr/bin/env bash
# Capture the RAW ARM LOGS of a paired A/B run into a run-owned evidence directory, immediately.
#
# Usage: archive_ab.sh <problem> <evidence-dir> <label>
#
# WHY THIS EXISTS. The harness writes each seed's arm logs into results/latest_slot<N>/, and the
# slots are REUSED: with 4 slots and 8 seeds, every log is overwritten halfway through, and the next
# A/B overwrites whatever survived. So by the time a verdict is written the raw evidence for it is
# already gone -- which is how an evidence directory comes to contain a CSV, a MANIFEST, and a
# verify.sh that can only recompute a mean.
#
# A verify.sh that re-derives the ARITHMETIC is not self-verifying evidence. It cannot check that
# the two arms ran the same BINARY, that the knob under test actually REACHED either of them, that
# the protected validator recorded zero schedule errors, that nothing crossed the deadline, or that
# the supply ledger closed. All of those live in the LOGS, and the logs must therefore be part of
# the evidence -- not quoted into a script by hand, which is a number typed from memory wearing a
# checksum.
#
# Run this the moment `make remote-ab` returns, and pass --jobs <seeds> to that run so each seed gets
# its own slot and no log is overwritten before it is copied.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
problem="${1:?usage: archive_ab.sh <problem> <evidence-dir> <label>}"
dir="${2:?}"
label="${3:?}"

REMOTE_HOST="${REMOTE_HOST:-ekusiadadus@ssh.almightty.org}"
REMOTE_DIR="${REMOTE_DIR:-LORR26_ekusiadadus}"

mkdir -p "$dir/logs/$label"

# The CSV the run produced, fetched by remote-fetch-ab. Take the newest one for this problem, and
# record WHICH file it was -- a csv chosen by a clock is a csv that can belong to another run.
csv="$(ls -t "$ROOT/results/ab/${problem}"_*.csv 2>/dev/null | head -1)"
[ -n "$csv" ] || { echo "archive_ab: no csv for '$problem' -- did remote-ab run?" >&2; exit 1; }
cp "$csv" "$dir/${label}.csv"

# And the raw arm logs, before the next run reuses the slots.
n=0
for tag in A B; do
  # shellcheck disable=SC2029
  for f in $(ssh "$REMOTE_HOST" "ls ~/$REMOTE_DIR/results/latest_slot*/${problem}_s*_${tag}.log 2>/dev/null"); do
    seed="$(basename "$f" | sed -E "s/^${problem}_s([0-9]+)_${tag}\.log$/\1/")"
    scp -q "$REMOTE_HOST:$f" "$dir/logs/$label/seed${seed}_${tag}.log"
    n=$((n + 1))
  done
done

echo "archive_ab: $label -> $(basename "$csv") + $n raw arm logs"
[ "$n" -gt 0 ] || { echo "archive_ab: NO RAW LOGS CAPTURED. The slots were reused before this ran," >&2
                    echo "            or the run used fewer slots than seeds. Pass --jobs <seeds>." >&2
                    exit 1; }

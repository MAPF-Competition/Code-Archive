#!/usr/bin/env bash
# box_pull_loop.sh -- run LOCALLY during the box session: continuous result
# checkpointing so a spot kill / SSH drop loses nothing.
#
# TWO rsync invocations per cycle with SEPARATE destinations: the single-arg
# two-source form fails on rsync>=3.2.4 arg-protection and macOS openrsync,
# and a merged destination self-clobbers results/latest/* shared between the
# CPU and GPU checkouts (accepted fix from all three plan critics).
#
# Usage: bash scripts/box_pull_loop.sh <box-ip> [interval_s=300]
set -uo pipefail
IP="${1:?usage: box_pull_loop.sh <box-ip> [interval_s]}"
INTERVAL="${2:-300}"
mkdir -p box_results/cpu box_results/gpu
echo "pulling ubuntu@$IP:{~/LORR26,~/LORR26_gpu}/results every ${INTERVAL}s -> box_results/{cpu,gpu}/"
while true; do
    rsync -az "ubuntu@$IP:~/LORR26/results/" box_results/cpu/ 2>/dev/null \
        && echo "$(date +%H:%M:%S) cpu pull ok" || echo "$(date +%H:%M:%S) cpu pull FAILED"
    rsync -az "ubuntu@$IP:~/LORR26_gpu/results/" box_results/gpu/ 2>/dev/null \
        && echo "$(date +%H:%M:%S) gpu pull ok" || echo "$(date +%H:%M:%S) gpu pull FAILED"
    sleep "$INTERVAL"
done

#!/usr/bin/env bash
# box_session_plan.sh -- FROZEN command sequence for the 1-2h g5.8xlarge session.
# Run ON THE BOX inside tmux, stanza by stanza (not as one blind script):
#   tmux new -s bench; bash scripts/box_session_plan.sh <stanza>
# Stanzas: setup | p0 | p1 | p2a | p2b | p3 | p4 | p5 | s0 | s2 | teardown
#
# CORE PATH (never cut): P0 -> P1 -> P2. 60-min guillotine: after P2 paired
# cells jump straight to teardown -- P0/P1/P2 alone are the complete payload
# (10k runnability + independent-worker scaling + supply ladder = the
# coupling-vs-hardware verdict).
# S3 (all-pairs warm-fit) is PROMOTED to the guaranteed path per user ask --
# schedule it ISOLATED right after P5 (nothing else may run beside its ~72GB).
# Cut order when behind: S1 -> tickdump -> P5-7500 -> P3-cap3500 -> S2 ->
# P5-5000 -> S0 -> S3 (S3 cut LAST among stretch, before core only).
#
# CPUSET NOTE: all pins below assume g5.8xlarge = 32 vCPU on 16 physical cores
# SMT2 with vCPU k and k+16 as siblings. VERIFY against `lscpu -e` output in
# results/topology.txt BEFORE using the paired/pinned stanzas; re-derive if the
# pairing differs.
# DECISION RULES live next to each stanza; full tree in the session doc.
set -uo pipefail
cd "$(dirname "$0")/.."
mkdir -p results
STANZA="${1:-help}"

start_ram_sampler() {
    [ -f results/ram.pid ] && kill "$(cat results/ram.pid)" 2>/dev/null
    ( while sleep 5; do echo "$(date +%s) $(free -m | awk '/Mem:/{print $3}')" >> results/ram.log; done ) &
    echo $! > results/ram.pid
}
start_vram_sampler() {
    [ -f results/vram.pid ] && kill "$(cat results/vram.pid)" 2>/dev/null
    ( nvidia-smi --query-gpu=memory.used --format=csv -l 5 >> results/vram.log 2>/dev/null ) &
    echo $! > results/vram.pid
}

case "$STANZA" in
setup)
    # Pause idle-stop watchdog for the session; record topology FIRST.
    touch /var/tmp/keep-alive
    lscpu -e > results/topology.txt
    nvidia-smi > results/nvidia.txt 2>&1 || echo "no GPU visible" > results/nvidia.txt
    free -g > results/mem.txt
    start_ram_sampler
    echo "setup done -- VERIFY results/topology.txt sibling pairing (vCPU k / k+16) before pinned stanzas"
    ;;
build)
    # SEQUENTIAL full-width builds (never parallel with each other -- a 4-core
    # nvcc under a 32-way CPU build bleeds 8-15 min). Run in ~/LORR26 first,
    # then the GPU checkout: cd ~/LORR26_gpu && bash scripts/box_session_plan.sh build_gpu
    bash scripts/bench.sh --problem iron_mini --ticks 50 --local 2>&1 | tee results/build_cpu.log
    echo "CPU build+smoke done. Now: cd ~/LORR26_gpu && bash scripts/box_session_plan.sh build_gpu"
    ;;
build_gpu)
    # GPU checkout build (sm_86 only via LORR_CUDA_ARCHS). MUST show the cmake
    # 'LORR_CUDA: CUDA toolkit found' line -- if absent, the GPU lane is DEAD
    # (cancel P4/S2, PF9 eval probe becomes the only gpu_dist path).
    export PATH=/usr/local/cuda/bin:$PATH
    LORR_CUDA_ARCHS=86 bash scripts/bench.sh --problem iron_mini --ticks 20 --local 2>&1 | tee results/build_gpu.log
    grep -E "LORR_CUDA|GpuDist" results/build_gpu.log || echo "WARNING: no CUDA lines -- GPU lane DEAD"
    ;;
p0)
    # CARD P0 (8min): iron-10k FULL runnability = ALSO the ladder T=32 rung.
    # n=1-valid: crash/OOM binary, RSS highwater+slope, CPU% cores. Tasks NOT read.
    # RULE: crash/OOM -> drop all iron_harvest cells, substitute iron_proxy_6000
    #       (the OOM fact is itself the banked result).
    #       RSS-slope->3000t >110GB -> serialize all remaining 10k cells.
    #       clean -> RECALIBRATE: recompute P3/S1 bookings from measured s/tick.
    ( pidstat 5 > results/p0_pidstat.log 2>/dev/null & )
    LORR_GUIDE_PAR=on LORR_GUIDE_PAR_T=32 LORR_GUIDE_LOG=on \
        /usr/bin/time -v bash scripts/bench.sh --problem iron_harvest \
        --ticks 300 --local --no-compile 2>&1 | tee results/p0_iron10k.log
    bash scripts/iron_thread_ladder.sh --isolated --problems 'iron_harvest' \
        --threads '32' --ticks 300 --notes 'p0-dedupe' || true
    ;;
p1)
    # CARD P1 (5min): RestartsPar K ladder on random (cong=off substrate --
    # restart racing refuses threads when cong is on, planner.cpp:511).
    # PRIMARY = true throughput: [PROF_COUNTER] restarts_run / wall.
    # [RestartsPar] speedup is an OCCUPANCY metric (cpu_us = summed worker wall)
    # -- never read it as the verdict.
    # RULE: K32/K1 true-throughput >=12x -> independent-worker feasible at box
    #       width; 6-12x -> SMT-limited (~16 workers is the design target);
    #       <6x -> "more cores" struck from all future EV.
    for K in 1 4 8 16 32; do
        LORR_RESTARTS=on LORR_RESTARTS_PAR=on LORR_RESTARTS_K=$K \
            /usr/bin/time -v bash scripts/bench.sh --problem random \
            --ticks 300 --local --no-compile 2>&1 | tee -a results/p1_restartspar.log
    done
    grep -E "\[RestartsPar\]|\[PROF_COUNTER\] name=restarts_run|Maximum resident" \
        results/p1_restartspar.log > results/p1_summary.txt || true
    ;;
p2a)
    # CARD P2 isolated rungs (18min): iron_harvest T={1,8,16} (T=16 = physical
    # core boundary), then proxy/mini T=32 anchors.
    bash scripts/iron_thread_ladder.sh --isolated --problems 'iron_harvest' \
        --threads '1 8 16' --ticks 300
    bash scripts/iron_thread_ladder.sh --isolated --problems 'iron_proxy_6000 iron_mini' \
        --threads '32' --ticks 300
    ;;
p2b)
    # CARD P2 paired cells (7min): SMT-disjoint sibling-complete cpusets.
    # Sub-block A then B (each concurrent pair).
    bash scripts/iron_thread_ladder.sh --ticks 300 \
        --paired 'iron_proxy_6000:8:0-7;iron_mini:8:8-15'
    bash scripts/iron_thread_ladder.sh --ticks 300 \
        --paired 'iron_proxy_6000:16:0-7,16-23;iron_mini:16:8-15,24-31'
    # VERDICT (with P1): processed(T) FLAT + P1>=12x => COUPLING guilty ->
    # FW-decouple is the named next-session build (ceiling 1.23-1.64x, s_guide
    # 0.608-0.81). RISING => axis OPEN, knee from T=16 rung.
    ;;
p3)
    # CARD P3 (36min): iron cap ladder @10k, 600t, pinned to physical cores
    # 0-11 (vCPU 0-11,16-27). cap=1750 was chosen on 12-core dev @1000ms only.
    # Tasks = DIRECTIONAL ONLY (single seed); structural = fits/p_to/deadline.
    # RULE: raised cap >5% over 1750 AND p_to=0 incl the plan-comm=250 cell ->
    #       queue eval submission with per-map iron cap pin (user y required).
    for C in 1750 2500 3500; do
        LORR_CAP=$C LORR_GUIDE_PAR=on LORR_GUIDE_PAR_T=24 LORR_GUIDE_LOG=on \
            taskset -c 0-11,16-27 /usr/bin/time -v bash scripts/bench.sh \
            --problem iron_harvest --ticks 600 --local --no-compile \
            2>&1 | tee results/p3_cap${C}.log
    done
    # eval min_comm parity cell (250ms) for the winning cap -- edit CAP first:
    # LORR_CAP=<winner> ... --plan-comm 250 --ticks 300
    ;;
p4)
    # CARD P4 (20min): gpu_dist A10G re-judge, GPU checkout (~/LORR26_gpu),
    # pinned to physical cores 12-15 (vCPU 12-15,28-31) so it runs parallel to P3.
    # Baseline arm needs LORR_GUIDE_PAR_T=8 EXPLICIT (default = hw_concurrency=32
    # would 4x-oversubscribe the 8-vCPU pin).
    # RULE: build-ms>10ms or coverage collapse -> -49% mechanism confirmed
    #       hardware-independent -> gpu_dist axis closed permanently.
    #       sub-ms + full coverage + gt_mismatch=0 + tasks>=baseline -> FLIPPED
    #       -> next step is map-default wiring BUILD (never a direct pin;
    #       enabled() is env-only + apt.txt has no CUDA = eval silently CPU).
    start_vram_sampler
    LORR_GUIDE_PAR_T=8 LORR_GUIDE_LOG=on taskset -c 12-15,28-31 \
        bash scripts/bench.sh --problem iron_proxy_6000 --ticks 600 --local \
        --no-compile 2>&1 | tee results/p4_base.log
    LORR_GPU_DIST=on LORR_GPU_DIST_DEBUG=1 LORR_GUIDE_PAR_T=8 LORR_GUIDE_LOG=on \
        taskset -c 12-15,28-31 bash scripts/bench.sh --problem iron_proxy_6000 \
        --ticks 600 --local --no-compile 2>&1 | tee results/p4_gpu.log
    grep -E "\[GPUDIST_DBG\]|\[GpuDist\]" results/p4_gpu.log | tail -20 \
        > results/p4_gpu_summary.txt || true
    ;;
p5)
    # CARD P5 (12min): fulfill dense proxies -- does fulfill-B share iron's
    # supply-ceiling signature (required >> processed)?
    LORR_GUIDE_LOG=on /usr/bin/time -v bash scripts/bench.sh \
        --problem fulfill_proxy_5000 --ticks 300 --local --no-compile \
        2>&1 | tee results/p5_fulfill5000.log
    LORR_GUIDE_LOG=on /usr/bin/time -v bash scripts/bench.sh \
        --problem fulfill_proxy_7500 --ticks 300 --local --no-compile \
        2>&1 | tee results/p5_fulfill7500.log || true
    ;;
s0)
    # STRETCH S0 (9min, first in line): FW serial share with the deadline clamp
    # LIFTED (plan-comm=5000) -> box s_guide. Feeds the FW-decouple GO ceiling.
    LORR_GUIDE_PAR=on LORR_GUIDE_PAR_T=32 LORR_GUIDE_LOG=on \
        bash scripts/bench.sh --problem iron_proxy_6000 --ticks 100 \
        --plan-comm 5000 --local --no-compile 2>&1 | tee results/s0_fw5000.log
    ;;
s3)
    # PROMOTED (user ask): fulfill ALL-PAIRS distance-table warm on 128GB.
    # walkable=38,643 => 38,643^2 x 48B = 71.7GB full BFS tables -- fits 128GB
    # but NOT dev 19GB nor eval CPU-instance 64GB headroom comfortably; the
    # warm deadline is preprocess_time_limit/3 (TaskScheduler.cpp:813) so pass
    # --preprocess-time 1800000 (30min -> 600s warm budget).
    # ISOLATED: ~72GB RSS forbids ANY concurrent lane. ~13 min.
    # Reads: [Scheduler] 'COMPLETE -> O(1) lookup' vs 'PARTIAL' vs 'skipped';
    # /usr/bin/time -v RSS; wall of the warm phase.
    # HONEST TRANSFER NOTE: LORR_WARMUP_MB is env-only (unset in eval) => a
    # positive fit-fact needs a CODE default to ship, and fulfill warm is
    # expected VALUE-NEUTRAL for the DEFAULT scheduler (get_h is O(1) after
    # its own lazy warm) -- this cell buys the FEASIBILITY fact + exact-table
    # options for FUTURE schedulers, not a direct score lever.
    LORR_WARMUP_MB=80000 /usr/bin/time -v bash scripts/bench.sh \
        --problem warehouse --ticks 50 --local --no-compile \
        --preprocess-time 1800000 2>&1 | tee results/s3_warm80g.log
    grep -E "\[Scheduler\]|Maximum resident" results/s3_warm80g.log | tail -5
    ;;
tickdump)
    # OPTIONAL (user ask: exhaustive per-tick S/E/P telemetry at 10k): build
    # the instrumented binary (~3 min, run during a pinned block on free cores)
    # then ONE iron-10k 300t cell. Captures the FULL SolverStats NDJSON stream
    # (per-tick cumulative counters incl. empty_queue_stop_ticks, bypass_*,
    # executor overrun -- the fields the score build only exposes as residuals)
    # + [PROF_TICK] phases for scheduler/planner/executor + [GUIDELOG].
    # Log is large (~100-300MB at 10k/300t): pull it explicitly, not via latest/.
    bash scripts/bench.sh --problem iron_harvest --ticks 300 --local --tickdump \
        2>&1 | tee results/tickdump_iron10k.log
    ;;
s2)
    # STRETCH S2 (7min, gated: P0 green + GPU build alive): gpu_dist at TRUE
    # 10k saturation. Slot-shared with the FORCE_CPU twin (twin wins if P4
    # showed gt_mismatch>0 or needs attribution).
    start_vram_sampler
    LORR_GPU_DIST=on LORR_GPU_DIST_DEBUG=1 LORR_GPU_BATCH=256 \
        taskset -c 12-15,28-31 bash scripts/bench.sh --problem iron_harvest \
        --ticks 300 --local --no-compile 2>&1 | tee results/s2_gpu10k.log
    ;;
teardown)
    for f in results/ram.pid results/vram.pid; do
        [ -f "$f" ] && kill "$(cat $f)" 2>/dev/null && rm -f "$f"
    done
    rm -f /var/tmp/keep-alive   # re-arm the 30-min idle-stop watchdog (safety net)
    echo "teardown done -- run cdk/scripts/destroy.sh from the LOCAL machine"
    ;;
*)
    grep -E "^[a-z0-9]+\)" "$0" | tr -d ')' ; echo "usage: $0 <stanza>"
    ;;
esac

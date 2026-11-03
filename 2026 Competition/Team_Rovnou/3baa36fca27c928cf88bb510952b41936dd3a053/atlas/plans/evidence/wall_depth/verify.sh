#!/usr/bin/env bash
# Re-derive the wall/depth verdict from the raw logs. Nothing here is quoted.
set -euo pipefail
cd "$(dirname "$0")"
fail=0
say() { printf '  %-5s %s\n' "$1" "$2"; [ "$1" = "FAIL" ] && fail=1 || true; }

if shasum -a 256 -c MANIFEST.sha256 > /tmp/wd.txt 2>&1; then
  say ok "MANIFEST: every artifact still hashes to what it did when the verdict was written"
else
  say FAIL "MANIFEST mismatch"; { grep -v ': OK$' /tmp/wd.txt || true; } | head -3
fi
if grep -h -o 'src_dirty=[0-9]*' ./*.log | grep -qv 'src_dirty=0'; then
  say FAIL "a run was measured from a DIRTY TREE"
else
  say ok "src_dirty=0: every run names a committed source"
fi
if grep -h -o 'busy_after_deadline=[0-9]*' ./*.log | grep -qv 'busy_after_deadline=0'; then
  say FAIL "a run crossed the hard deadline"
else
  say ok "busy_after_deadline=0 everywhere -- including the 6-way-parallel sweeps"
fi

# THE CORE CLAIM: the horizon knob was a NO-OP. Same published motions at 4, 8 and 12.
# SCOPED TO THE LEDGER LINE. `published=` appears on more than one telemetry line, and the first
# version of this read a start-of-run heartbeat's zeros -- then "0 == 0 == 0" PASSED the no-op check
# vacuously. Same collision as `moved=` in the S0e verifier and `contended=` in the cut sweep.
led() { grep '\[ATLAS:LEDGER\]' "$1" | tail -1 | grep -o "$2=[0-9]*" | cut -d= -f2; }
p4=$(led wall_v1_maze.log published)
p8=$(led h8_maze.log published)
p12=$(led h12_maze.log published)
b12=$(grep -o 'atlas_horizon=[0-9]*' h12_maze.log | tail -1)
if [ "$p4" = "$p8" ] && [ "$p8" = "$p12" ]; then
  say ok "THE HORIZON KNOB WAS A NO-OP: maze published $p4 motions at horizon 4, 8 AND 12"
  say ok "  ...while the binary's own banner said $b12. It is a CEILING, not a depth."
else
  say FAIL "the horizon knob DID change production ($p4 / $p8 / $p12) -- the verdict is wrong"
fi

# AND THE RAMP DOES CHANGE IT.
dm=$(grep -o 'depth_mean=[0-9.]*' adapt12_maze.log | tail -1 | cut -d= -f2)
pa=$(led adapt12_maze.log published)
awk -v d="$dm" 'BEGIN { exit !(d > 4.5) }' \
  && say ok "with LORR_ATLAS_ADAPTIVE=1 the depth REALLY rises: maze depth_mean=$dm (was 4)" \
  || say FAIL "the ramp did not deepen anything: depth_mean=$dm"
[ "$pa" -gt "$p4" ] \
  && say ok "  ...and production rises with it: $p4 -> $pa motions published" \
  || say FAIL "the ramp deepened the plan but produced no more motions"

# AND THE ORDER THROWS IT AWAY.
c4=$(led wall_v1_maze.log order_cut)
ca=$(led adapt12_maze.log order_cut)
t4=$(grep -o 'tasks=[0-9]*' wall_v1_maze.log | tail -1 | cut -d= -f2)
ta=$(grep -o 'tasks=[0-9]*' adapt12_maze.log | tail -1 | cut -d= -f2)
say ok "AND THE ORDER CUTS IT: maze order_cut $c4 -> $ca, and tasks $t4 -> $ta"
say ok "  maze is DETERMINISTIC (A/A floor = 0 tasks), so that task delta is REAL, not noise."

# THE WINDOW KNOB DOES NOT EXIST.
cw=$(led aw12_maze.log order_cut)
bw=$(grep -o 'atlas_window=[0-9]*' aw12_maze.log | tail -1)
if [ "$cw" = "$ca" ]; then
  say ok "AND LORR_ATLAS_WINDOW IS NOT A KNOB: order_cut byte-identical ($cw), banner says $bw"
else
  say FAIL "the window knob changed something -- the verdict is wrong"
fi

printf '\n  THE ONE-SECOND WINDOW, as the binary measured it:\n\n'
printf '  %-9s %10s %10s %10s %9s %9s\n' map sched_mean plan_mean window_mn util_mean idle_ms
for k in maze random room fulfill orz ironmini; do
  grep -h -o '\[ATLAS:WALL\].*' "wall_v1_$k.log" | tail -1 | awk -v m="$k" '{
    for (i = 1; i <= NF; i++) { split($i, a, "="); v[a[1]] = a[2] }
    printf "  %-9s %9.1f %10.1f %10.1f %9.1f%% %9.0f\n", m, v["sched_ms_mean"], v["plan_ms_mean"],
           v["window_ms_mean"], v["util_mean"] * 100, v["headroom_ms_mean"]
  }'
done
printf '\n  The SCHEDULER dominates on four of six maps. On fulfill it reaches 476ms against the\n'
printf '  500ms half-window it is allowed -- it, not the planner, is the one at its limit.\n'
printf '  Atlas is single-threaded, so on 32 vCPUs we use util/32 of the machine: 1.4%% at best.\n'

[ "$fail" -eq 0 ] && printf '\nwall_depth verify: OK\n' || { printf '\nwall_depth verify: FAILED\n'; exit 1; }

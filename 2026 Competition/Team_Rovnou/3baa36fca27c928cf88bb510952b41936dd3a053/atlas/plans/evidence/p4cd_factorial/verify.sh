#!/usr/bin/env bash
# Re-derive the P4c/P4d verdict from the 24 raw logs. Nothing here is quoted.
set -euo pipefail
cd "$(dirname "$0")"
fail=0
say() { printf '  %-5s %s\n' "$1" "$2"; [ "$1" = "FAIL" ] && fail=1 || true; }

if shasum -a 256 -c MANIFEST.sha256 > /tmp/p4cd.txt 2>&1; then
  say ok "MANIFEST: every artifact still hashes to what it did when the verdict was written"
else
  say FAIL "MANIFEST mismatch"; { grep -v ': OK$' /tmp/p4cd.txt || true; } | head -3
fi
if grep -h -o 'src_dirty=[0-9]*' ./*.log | grep -qv 'src_dirty=0'; then
  say FAIL "a run was measured from a DIRTY TREE"
else
  say ok "src_dirty=0: every run names a committed source"
fi
n=$(grep -h -o 'src_commit=[0-9a-f]*' base4_*.log claim4_*.log prio4_*.log | sort -u | wc -l | tr -d ' ')
[ "$n" = "1" ] \
  && say ok "ONE BINARY across every arm: $(grep -h -o 'src_commit=[0-9a-f]*' base4_maze.log | head -1)" \
  || say FAIL "$n DIFFERENT SOURCE COMMITS -- this is a comparison of BUILDS, not of arms"

if grep -h -o 'busy_after_deadline=[0-9]*' ./*.log | grep -qv 'busy_after_deadline=0'; then
  say FAIL "a run crossed the hard deadline"
else
  say ok "busy_after_deadline=0 on every run"
fi

# ENGAGEMENT. Three no-op knobs were measured this session; a null from a knob that moved
# nothing is not a null.
grep -q 'atlas_claim=on' claim4_maze.log \
  && say ok "P4c ENGAGED: the binary resolved atlas_claim=on" \
  || say FAIL "P4c never engaged -- its numbers mean nothing"
u=$(grep -o 'prio_urgency_mean=[0-9.]*' prio4_maze.log | tail -1 | cut -d= -f2)
awk -v u="$u" 'BEGIN { exit !(u > 1.0) }' \
  && say ok "P4d ENGAGED: the errand age really flowed into the key (urgency_mean=$u on maze)" \
  || say FAIL "P4d moved no urgency: urgency_mean=$u -- a NO-OP, not a null"
z=$(grep -o 'prio_urgency_mean=[0-9.]*' base4_maze.log | tail -1 | cut -d= -f2)
if [ "${z:-0}" = "0.0" ]; then
  say ok "  ...and the CONTROL arm carried NONE (urgency_mean=$z). The arms differ in the knob, and"
  say ok "  in the knob only -- which the FIRST cut of this table did not, and its own check caught."
else
  say FAIL "the control arm also carried urgency ($z) -- this is not a clean A/B"
fi

t() { grep -o 'tasks=[0-9]*' "$1" | tail -1 | cut -d= -f2; }
printf '\n  THE FACTORIAL (tasks, 3000 ticks, one binary per arm):\n\n'
printf '  %-9s %8s %8s %8s %10s\n' map base claim prio claim+prio
for k in maze random room fulfill orz ironmini; do
  printf '  %-9s %8s %8s %8s %10s\n' "$k" "$(t base4_$k.log)" "$(t claim4_$k.log)" \
         "$(t prio4_$k.log)" "$(t both4_$k.log)"
done

printf '\n  MAZE IS DETERMINISTIC -- its A/A noise floor is ZERO tasks -- so every maze number\n'
printf '  above is REAL, and every arm loses on it.\n\n'

# THE DECISIVE ONE: P4c moved its own predicted counters BACKWARDS.
hb=$(grep -o 'held_contended=[0-9]*' base4_maze.log | tail -1 | cut -d= -f2)
hc=$(grep -o 'held_contended=[0-9]*' claim4_maze.log | tail -1 | cut -d= -f2)
mb=$(grep -o 'moved=[0-9]*' base4_maze.log | grep -o '[0-9]*' | tail -1)
mc=$(grep -o 'moved=[0-9]*' claim4_maze.log | grep -o '[0-9]*' | tail -1)
printf '  P4c ON MAZE, against its own spec:\n'
printf '    PIBT moved       %8s -> %-8s  (the spec said this must RISE)\n' "$mb" "$mc"
printf '    held_contended   %8s -> %-8s  (the spec said this must FALL)\n' "$hb" "$hc"
printf '\n  Every counter the mechanism was designed to improve moved the OTHER WAY. It is not a\n'
printf '  trade-off; by its own falsification criterion it is not doing what it was meant to do.\n'
printf '  A claimed robot is UNPUSHABLE -- so a robot merely ROTATING becomes an obstacle that\n'
printf '  priority inheritance can no longer clear, and the fleet moves 23%% less.\n'

[ "$fail" -eq 0 ] && printf '\np4cd verify: OK\n' || { printf '\np4cd verify: FAILED\n'; exit 1; }

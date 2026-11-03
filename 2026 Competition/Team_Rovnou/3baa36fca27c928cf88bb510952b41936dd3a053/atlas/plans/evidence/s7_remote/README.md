# S7 remote evidence — R7 gates + paired ABBA vs dp_fork (owner findings 1 + 7)

Host: ekusiadadus@ssh.almightty.org, Ubuntu 22.04.5, GCC 11.4.0 (eval-identical
toolchain). Binary: one `./build/lifelong` build for BOTH arms; the arm is
selected only by `LORR_CONTROLLER` (A = atlas, B = dp_fork default). Identical
limits everywhere (defaults; -d 2). Runner: `atlas/tools/s7_abba.sh` (committed).

Design: registered delay seeds (instance-JSON `delayConfig.seed` copies, the
framework has no --seed flag); ABBA arm order across seeds (s0 AB, s1 BA, s2 AB,
s3 BA). Small maps full ABBA over 4 seeds: maze-example_40@2000,
room-example_150@2000, random-example_400@1500. Big maps screening ABBA over 2
seeds: fulfill-example_2500@2500, orz-example_1800@1800, iron-mini_2000@2000.

Files: `<map>_s<seed>_<A|B>.log` are the run stderr (the atlas telemetry — the
GATE truth); `summary.json` extracts every output JSON's headline counters and
pins the sha256 of the raw remote output JSONs (tens of MB of actualPaths; the
originals stay on the remote under results/s7_abba/); `run_order.txt` is the
wall-clock ABBA order proof; MANIFEST.sha256 covers every committed file.

GATE READING (why absence-of-line is evidence): the bridge FORCES a telemetry
print on every alarm — `[ATLAS:PLAN]/[ATLAS:LIVE]` whenever the all-W streak
exceeds 2 planning windows, and `busy_after_deadline` is printed on EVERY
emitted line. Therefore:
  * random gate  (streak <= 2): no `all_wait_streak_max=<3+>` line may exist in
    any random `_A.log`;
  * iron-mini gate (busy == 0): no nonzero `busy_after_deadline=` value may
    exist in `ironmini_*_A.log`.
`s7_stats.py` (session tooling; table reproduced in plans/active.md) computed
paired per-seed deltas, mean, 95% t-CI, and the exact two-sided sign test.

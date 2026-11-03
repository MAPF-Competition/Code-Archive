# R7 named-gate verdict (owner 2nd review finding 1) — which files bear the gate

Host: ekusiadadus@ssh.almightty.org, Ubuntu 22.04.5, GCC 11.4.0 (eval-identical).
Every log carries its own provenance: the `[BUILD] stamp=<commit>` first line and
the `[ATLAS:CONFIG]` banner tokens.

## GATE: random all_wait_streak_max <= 2 — PASS

Gate-bearing files: `random_s{0,1,2,3}_A.log` (build stamp 6dff97f, i.e. AFTER the
S5 liveness fixes) and `gates_rerun/random_s0_A.log` (AFTER 876186b as well).
Reading: the bridge FORCES a `[ATLAS:PLAN]/[ATLAS:LIVE]` print on every window
whose streak exceeds 2, so the verdict is machine-checkable as
`grep -cE 'all_wait_streak_max=([3-9]|[0-9]{2,})' <log> == 0` — zero on all five
files; every printed value is 0. The review's failing value (39) was measured on
the PRE-SLATE binary (HEAD 95092ce) and is superseded by these measurements.

## GATE: iron-mini busy_after_deadline == 0 — PASS

Gate-bearing files: `ironmini_postfix_abba/ironmini_s{0,1}_A.log` (build stamp
876186b: the shared-window split + honest busy accounting) plus
`gates_rerun/ironmini_s{0,1}_A.log`. All show `busy_after_deadline=0` and
`late_windows=0` on every printed line; full ABBA pairing (s0 A,B / s1 B,A) is
wall-clock-proven in `ironmini_postfix_abba/run_order.txt`, with the dp_fork B
arms (304/313 tasks) alongside.

## DELIBERATELY-KEPT BEFORE-RECORDS (not gate-bearing)

`ironmini_s{0,1}_A.log` at this directory's root are the ABBA-series runs from
BEFORE commit 876186b: they show the old mis-counted busy=67-74 (the planner was
returning in ~150us — remote plan_p99 = 200us in the same log — while the check
charged it for the scheduler having spent the SHARED window). They are retained
on purpose as the before/after record of finding 1's mechanism; they are labelled
here and in plans/active.md so they cannot be mistaken for the gate measurement.

## Also in this directory

fulfill/orz atlas-arm logs report all_wait_streak_max up to 223/144 — these are
HONEST D6-visible readings on big maps (the pre-S5 code reported 0 for the same
frozen fleets) and are OUTSIDE the two named gates; they are the next campaign's
performance axis, recorded, not hidden.

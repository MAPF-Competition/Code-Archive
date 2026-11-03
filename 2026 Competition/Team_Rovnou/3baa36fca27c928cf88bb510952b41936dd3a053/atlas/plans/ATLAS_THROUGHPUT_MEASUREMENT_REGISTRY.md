# ATLAS Throughput Measurement Registry

Parent contract: `ATLAS_THROUGHPUT_REFOUNDATION_PLAN.md`

Component contract: `ATLAS_THROUGHPUT_COMPONENT_CONTRACTS.md`

Executable rules: `../RULES.md`

Status: v6 pre-registration contract; rows change only before their run

## 1. Score truth and claims

The only effect metric is simulator `numTaskFinished`. Route supply, GO rate,
movement, assignment cost, flow objective, and CPU use explain a result but do
not declare a score win.

No raw task counts are summed across unlike instances. Development portfolio
reporting uses one paired ratio per instance:

```text
r_i,s = tasks(Atlas, instance i, seed s) / tasks(dp_fork, i, s)
P_s   = sum_i w_i * (r_i,s - 1), with fixed equal instance weights
```

`P_s > 0` is a dp_fork-normalized development claim, not the competition score.
If a baseline task count is zero, that instance-key is invalid for ratio
aggregation; its horizon must be lengthened rather than adding an epsilon.
When the contemporaneous virtual-best denominator is available, the official-
shape paired delta is also reported:

```text
C_s = sum_i (tasks(Atlas,i,s) - tasks(dp_fork,i,s)) / virtual_best_i
```

Only an official leaderboard evaluation can prove hidden-instance score gain.

The 2x campaign is measured directly, not inferred from compute speed:

```text
d2_i,s = tasks(Atlas,i,s) - 2 * tasks(dp_fork,i,s)
q2_i,s = tasks(Atlas,i,s) / tasks(dp_fork,i,s) - 2
D2_s   = sum_i w_i * q2_i,s
```

A strict per-class 2x claim requires the lower 95% CI of the paired ratio to be
greater than 2.0. The 2x portfolio requires the lower 95% CI of `D2_s` above
zero plus the exact sign gate. Wall-time speedup, CPU utilization, internal
objective, path cost, or raw movement cannot substitute for either condition.

A task count is admissible only when the same run proves all mandatory truth
gates: `scheduleErrors=0`, `plannerErrors=0`, `busy_after_deadline=0`,
`late_windows=0`, no planner/executor timeout, valid provenance/arm engagement,
and every required conservation ledger closed. A violation makes the complete
row `INVALID`; the task count is not a lower bound, upper bound, tuning signal,
or effect claim.

The local P-slate numbers recorded in `plans/active.md` are mechanism screens,
not registry verdicts. In particular, fulfilment 678 with
`busy_after_deadline=112` and orz 72 with `busy_after_deadline=70` are invalid.
The deadline-clean 428/135 reruns remain unpaired local evidence until repeated
under a registered remote arm.

## 2. Sanctioned fixtures

Every benchmark key resolves only through `atlas/tools/instances.tsv`. A missing
key, missing file, duplicate key, dimension mismatch, fleet mismatch, or task
source mismatch fails closed. There is no filename guess, nearest-name fallback,
directory scan, or `results/latest*` discovery path.

Each arm log records the canonical key and resolved absolute input paths plus
content hashes for the instance, map, and task inputs; map dimensions; agent
count; tick horizon; delay seed/profile; binary build stamp; and controller arm.
A comparison is admissible only when both arms match on every field except the
pre-registered mechanism. The harness consumes the artifact paths returned by
that run, never files found later in a shared results directory.

Official example instances for maze, room, random, Boston, fulfilment, orz, and
iron are sanctioned. Nonofficial judgement fixtures are limited to:

- `orz-boot_3600`, `orz-boot_5000`, `orz-boot_6500`;
- `iron-mini_2000`, `iron-proxy_3000/4000/6000`;
- `fulfill-proxy_5000/7500`.

`orz-proxy_3600` and `orz-t2000` are forbidden for judgement because their task
files are deterministic self-concatenations. Maze/random density proxies may be
used for diagnostics or mechanism discovery, never for a ratio/ship verdict.

## 3. Fixed horizons and seeds

| tier | fixtures | ticks | paired seeds | purpose |
|---|---|---:|---|---|
| T0 | tiny contracts + maze official smoke | 120-500 | deterministic | correctness only |
| T1-small | maze, room official | 2000 | 0,1,2,3 | mechanism screen |
| T1-open | random official | 1500 | 0,1,2,3 | mechanism screen |
| T1-Boston | Boston official | 2000 | 0,1,2,3 | screen |
| T1-fulfil | fulfilment official | 2500 | 0,1,2,3 | screen |
| T1-orz | orz official | 1800 | 0,1,2,3 | screen |
| T1-iron | iron-mini official-shaped fixture | 2000 | 0,1,2,3 | screen |
| T1-scale | sanctioned boot/proxy fixture | 1000 | 0,1,2,3 | scale/cadence screen |
| T2-small | maze, room, random official | 3000 | 0..7 | ship evidence |
| T2-large | official + sanctioned boot/proxy | 5000 | 0..7 | ship evidence |

Any alternate horizon is a new registry key and receives its own A/A floor. A
shorter diagnostic run cannot satisfy a listed gate.

### 3.1 H0-depth: PIBT published-horizon sweep

H0-depth measures the current production coupling in which the adaptive policy
selects a PIBT rollout depth up to `LORR_ATLAS_HORIZON`, and that same rollout is
offered as a motion prefix to the executor. `LORR_ATLAS_HORIZON` alone is only a
ceiling: with adaptive OFF, values above the cadence-derived depth 4 are a
decision-identical no-op. H0 therefore does not claim to measure a private
planner lookahead. The later H1 node must separate search depth from publication
depth.

The registered caps are `4, 6, 8, 12, 16, 24, 32`. Every formal arm keeps
`LORR_ATLAS_ADAPTIVE=1` and temporal order enabled, and holds the scheduler,
assignment, routing, lane policy, executor, instance, delay seed, and binary
fixed. The only arm difference is `LORR_ATLAS_HORIZON`. Before comparing caps,
an observer arm must show that adaptive ON with cap 4 is equivalent to the
production adaptive-OFF depth-4 arm within the key-local A/A floor.

Screening uses the existing T1 horizons and seeds. Each depth is paired against
depth 4 with same-binary ABBA ordering and both arms must prove the resolved
`atlas_horizon` banner value. Screening is diagnostic only: it may eliminate a
depth but cannot establish a positive effect.

For each map, advance at most two non-baseline depths by this deterministic
order: deadline-clean first, then completed tasks, then lower turning share,
then shallower depth. Advanced depths receive a key-local eight-pair A/A floor
and a T2 paired verdict against depth 4. A depth ships nowhere from H0: H0 only
selects the H1 search-depth candidates.

Every valid row must report scheduler, planner, whole-window and executor wall
time; requested and completed PIBT steps; motion and W slots separately; W split
into no-errand, at-errand, contended and no-better-cell causes; published, staged
and observed-complete motions; productive, turning, starved and contended shares;
order-cut and oversupply; task count; provenance; and all deadline, error and
conservation gates. `published motions / robot / window < requested depth` is not
by itself a production failure because W is a real planner slot and is retained
in the temporal schedule even when it is absent from the staged motion queue. A
timeout, a requested/resolved depth mismatch, an open ledger, or an arm identity
mismatch invalidates the complete row regardless of score.

### 3.2 P11 evidence freeze and replay

G0a freezes the historical six-seed A/B/C run without rerunning or changing it.
The committed evidence must contain raw arm logs/CSVs, exact commands, parsed
statistics, binary stamp, source HEAD, host/toolchain, arm order and knob
engagement, a manifest, and hashes. A narrative README alone is inadmissible.

G1 is a new registered replay at the T2 horizons and eight seeds. Its arms are:

- A: temporal order OFF, explicit depth 2;
- B: temporal order ON, explicit depth 2;
- C: temporal order ON, cadence-derived depth;
- D safety arm: temporal order OFF, cadence-derived depth, diagnostics only.

A-to-B measures the order policy at shallow depth. B-to-C measures depth when
its temporal prerequisite is present. D exists to prove the unsafe combination
remains rejected; its task count is not a candidate policy. All four arms must
report the derived depth, temporal-slot scheme, and queue/action ledgers.

## 4. Statistical protocol

- Same binary, ABBA order, identical registered delays and resource limits.
- At least four paired seeds for T1 and eight for T2.
- Every `(instance,ticks,host,binary-profile)` key receives an A/A calibration.
- Placeholder or borrowed noise floors invalidate the verdict.
- Report paired mean, 95% t-CI, exact two-sided sign p, timeout/invalid rate,
  binary stamp, and ledger closure.
- With eight all-same-sign pairs the exact two-sided sign floor is 0.0078125.
- A mechanism is `WIN` only when its CI excludes zero, sign p is within the
  registered threshold, and no correctness/timeout kill fires.
- Per-map wins become pins; they never silently change a global default.

## 5. Arm compositions

Every run records scheduler, planner, executor, distance profile, congestion
profile, worker count, and artifact version. These fixed comparisons isolate
component claims:

| claim | arm A | arm B | fixed layers |
|---|---|---|---|
| shell overhead | Atlas replay shell | direct Atlas fixture | recorded decisions |
| route service | new backend | prior Atlas backend | recorded route requests |
| planner | Atlas planner | dp_fork planner | pinned baseline scheduler + Atlas executor |
| scheduler | Atlas scheduler | pinned baseline scheduler | Atlas F2 planner + Atlas executor |
| executor | Atlas executor | dp_fork executor | same recorded plans + delays |
| depth/order | G1 C | G1 A/B as named | same Atlas stack, exact temporal slots |
| route persistence | P1 ON | P1 OFF | same routes, planner, scheduler, executor |
| priced routing | P3 node ON | same P3 node OFF | all other Atlas layers |
| offline artifact | O0 artifact ON | same artifact OFF | all online Atlas layers |
| online probe | shadow candidates | chosen incumbent | no decision change; correlation only |
| congestion node | Atlas node ON | same Atlas node OFF | all other Atlas layers |
| parallel node | T=N | T=1 | same work units and Atlas layers |
| full stack | Atlas-only | pinned dp_fork | instance, seed, horizon, host |

Hybrid development arms are measurement adapters only. They are excluded from
the submission build and cannot become runtime fallbacks.

For planner isolation, both arms receive the same accepted assignments,
predicted start states, committed residuals, action duration, delays, and Atlas
executor. The Atlas arm must publish action rows; an internal cell claim is never
fed directly to the executor or simulator.

## 6. Node registry

| node | fixture/tier | metric and bar | floor/source | kill |
|---|---|---|---|---|
| G0a | committed P11 evidence | raw A/B/C rows reproduce README exactly | manifest/hash | missing or inconsistent raw evidence |
| G0b-j | T0 + official smoke/scale | arm/deletion/snapshot/ledger/parity/replay/A/A exits | exact or per-key A/A | any shell truth failure |
| G0k | all effect arms | canonical resolver; exact input/provenance identity; run-owned artifacts | exact | fallback, glob, missing key/hash, or arm mismatch |
| G1 | T2 named maps, eight seeds | A/B/C factorial; C-B and C-A reported; D rejected | per-key A/A | deep policy invalid or nonpositive replay |
| H0-depth | maze/room/random/fulfilment T1 screen, then at most two caps per map at T2 | adaptive ON in both arms; current coupled PIBT/published cap `4/6/8/12/16/24/32`; same-binary ABBA; H0 selects H1 candidates only | per-cap, per-map A/A in absolute tasks | deadline/error/ledger failure, arm mismatch, or no completed rollout-depth increase |
| M0 (**SUSPENDED**) | every G1 arm and map class | `classify(TickFacts)` remains an exclusive pure partition, but cumulative counts become admissible only from an immutable owner snapshot after all writers quiesce; exact episode coverage must close against the common ledger | exact integer same-run reconciliation plus thread-ownership receipt | live planner-thread read of main/executor-owned counters; exit hook before planner join; overlap, residual, or observer effect |
| L0b-3a / 3a.1 | same-run maze and room JSON+log | JSON-internal result is exact: `plannerPaths == actualPaths` on 570,000 robot-ticks and resolver demotion is zero. The delay-edge decomposition/final-delay identity is retained as a diagnostic receipt until the log side has a race-free final boundary; unresolved queue residual remains explicit | exact JSON replay; log reconciliation suspended | inventing `go` or `queue_empty` from JSON; absorbing queue residual into STOP or delay; treating the unsafe FINAL as authoritative |
| L0b-3b (**BLOCKED**) | same-run maze and room, then six maps | default-OFF aggregate cross-tab retains `go`, `queue_empty`, `committed`, both fronts, and delay-before; next protected observation closes queue residual | exact, after race-free final boundary | starting before framework quiesce/join and immutable snapshot ownership; changing commands, M0 classification, fleet gates, or published actions |
| delay-exit candidate (**FROZEN; unnumbered**) | maze/room mechanism receipt; later fulfilment 8-seed ABBA only if L0 closes | registered exposure: Atlas waits on every measured delay-ending tick (maze 38/38, room 4,441/4,441); same fulfilment instance/seed `dp_fork` moves on 19,448/22,380 while Atlas moves on 0/22,380; this is exposure, not task headroom | no effect claim before L0; later same-binary paired CI | calling stale delay state a pure fix; optimistic GO changing vacate/certificate/resolver semantics; colliding with existing `D0` P4d owner-decision node |
| P4d errand-age prio | canonical `room`, `orz`; 8 paired delay seeds | `atlas/tools/abba.sh`: registry-resolved instance, seed variants, ONE binary per comparison, BOTH arms named out of the binary's own banner (`atlas_prio=off`/`on`), control arm asserted to carry ZERO urgency; paired delta + 95% t CI + exact sign test | **95% CI entirely above zero** | **CLOSED = WIN.** room +30.25 (+14.45%) CI [+9.99,+50.51] 7/8; orz +55.38 (+5.09%) CI [+35.75,+75.00] 8/8 p=.0078. Evidence `p4d_abba/` |
| P4d PIN (**OPEN**) | every registry instance | a MAP PROPERTY, computed at init, that predicts WIN vs HARM -- and is shown to predict it before it is pinned on | the property separates the measured winners from maze with a margin, not a threshold hunted between six points | **guessing which maps have a property and calling it a measurement.** The "maze is a tree" predicate is REFUTED: maze has 310 independent cycles and fulfill's cycle density is LOWER while taking no harm |
| ENGAGEMENT (**every arm**) | -- | the arm must assert **the quantity the mechanism moves**, not that the knob arrived | A and B differ in that quantity | a knob that reaches the binary, prints in the banner, and changes NOTHING. Three were measured on 2026-07-14: `LORR_ATLAS_HORIZON` is a ceiling not a depth; `LORR_ATLAS_WINDOW` does not exist. A byte-identical `published` count is the fingerprint |
| PROVENANCE (**every run**) | -- | `src_commit` + `src_dirty=0` stamped from the tree that built the binary, by `remote_sweep.sh`/`remote_abba.sh`, which REFUSE a dirty tree | one src_commit, one bin_sha per comparison | the `[BUILD]` stamp (baked at CMAKE CONFIGURE time, so it names what was checked out when the build dir was configured, not what was compiled). The remote is not a git repo: `git rev-parse` there reports a CLEAN TREE because there is no tree to read |
| EVIDENCE (**every verdict**) | -- | `atlas/tools/evidence_guard.sh`, wired into `make -C atlas test`: every artifact a MANIFEST names must EXIST, HASH, and **BE IN THE REPOSITORY** | all three, from INSIDE the evidence directory | a verify.sh that passes only against the tree that wrote it. `.gitignore`'s `log*` had swallowed all 44 raw logs; in a fresh clone no verdict could be re-derived |
| M0-cut v2 | **RESULT PRESERVED; CAUSAL USE SUSPENDED.** The committed raw evidence and historical result remain unchanged: six maps, order ON, reported `eq3=1 residue=0 unknown=0`, OVERSUP 34-96%, CONTEND 3.5-59%, retainable 100%. Because those rows were read from live cross-thread heartbeats, their exact counts, recoverability ceiling, and the M0-dependent P1 KILL cannot gate a new node until lifecycle repair plus same-run L0 reconciliation reproduces them. Evidence is retained at `atlas/plans/evidence/m0cut_v2/`; it is not rewritten. | race-free remeasurement on the same cohort | deleting old evidence, treating `exclusive=1` as a happens-before proof, or choosing whichever instrument favors a mechanism |
| M0-starve | **RESULT PRESERVED; CAUSAL USE SUSPENDED.** The committed two-ledger bundle and reported +0.3% to +7.6% retention ceiling remain historical evidence. W0/W1 may use the value only as a comparison target after a race-free common reconstruction, never as a current advancement gate. | race-free same-run M0/L0 reproduction | selecting or killing retention from the suspended ceiling; rewriting the old bundle |
| M0-cut v2 (contract) | every arm with the order enabled | `order_cut` decomposes EXCLUSIVELY **in MOTIONS**, after the committed-action floor, with every chain attributed to its ROOT; plus a SECOND ledger for the suffix retainable next window and the re-search it would save | **exact motion closure: the buckets must sum to `order_truncated_` with zero residue** | any residue at all; classifying before the floor; a chain booked at its direct blocker instead of its root; `had_supply` standing in for route supply; treating total `order_cut` as headroom; **calling a bucket unrecoverable without measuring the suffix axis** |
| ~~M0-cut v1~~ | -- | RETRACTED. Counted cut ROBOT-WINDOWS against an `order_cut` that counts cut MOTIONS: closure was 52-74%, so a third to a half of every cut was unattributed and every share was of the wrong denominator | -- | -- |
| S0e | canonical `maze`, `maze_hi`; 8 paired seeds | OFF/ON same binary, both arms `--expect`; per-key A/A floor in ABSOLUTE tasks; numTaskFinished CI + sign p; zero schedule errors; ledger closes; deadline clean | per-key A/A (maze = **0 tasks**: it is deterministic) | proposals counted as effect; a knob that reaches the binary but a mechanism that never moves a task |
| S1 [ATLAS:SCHED] skip owners | every arm | the line NAMES each build-time skip -- `skip_no_proposal_n`/`skip_already_assigned_n`/`skip_task_unavailable_n`/`skip_duplicate_claim_n` -- and `skipped_build` is DERIVED as their sum with `skip_unknown_n` forced to 0; six leading fields byte-unchanged; `ledger_inconsistent_n` counted apart | published action byte-identical ON/OFF; the sum closes exactly | **KEPT (telemetry, no behaviour change).** `skipped_build=3931` on a 3000t maze was FOUR defects added together; without the split none of S2 was measurable. It is the engagement instrument S2's assert reads |
| S2 `LORR_ATLAS_FILL_ONLY` | `maze room random fulfill ironmini`; 8 paired seeds; orz **NOT RUN** | default-OFF; the greedy is handed the sets SchedulePatch can publish (unassigned-free robots, Available tasks) instead of every unlocked robot and every unlocked task; both arms named in banner `atlas_fill_only=off/on`; engagement asserted by **`skip_task_unavailable_n == 0`** (935 -> 0); numTaskFinished CI + sign p | **95% CI above zero on every class** | **KILL (ceiling). SHIPS DEFAULT-OFF, registered not reverted.** Mechanism engaged perfectly (no_errand -87.6%, two instruments agree) and no class improved: maze -4.2% NULL, random -0.08% NULL, room -0.91% NULL, fulfill -1.84% **HARM** CI[-96.6,-15.1], ironmini -22.35% sign 0/8 p=.0078 **catastrophic HARM** (seeds collapsed 671->49, 669->326, all gates clean). Portfolio P=-5.9%. Same shape as the route-supply-VOLUME law: filling idle robots pours long-distance runners into the same corridors (held_contended 7.4->8.1%). The 10.92% idle that opened this is congestion-bound slack, not assignment headroom. Evidence `s2_fill_only/` |
| S3 `LORR_ATLAS_SMALL_LLLG` (**OPEN**) | canonical `maze`, `room` ONLY -- the two registered signatures (`maze-32-32-2`, `room-64-64-16`); 8 paired seeds; 3000t. Every other map is INELIGIBLE by signature (`atlas_small_lllg_active=0 reason=unsupported_map`), so there is no `random`/`fulfill`/`orz` arm to run | windowed-LaCAM + Local-Guidance port, default-OFF; `remote_abba.sh` same binary, both arms named in the binary's own banner (`atlas_small_lllg=off`/`on`), env B = `LORR_ATLAS_SMALL_LLLG=1`; engagement asserted by the FULL-PORT gates (>=1 distinct certified successor beyond the greedy rollout, >=1 non-root low-level constraint reaching successor generation, guidance changed >=1 candidate order, >=1 selected LLLG slot reached the executor, >=1 certified guidance suffix reused the next window); `numTaskFinished` paired delta + 95% t CI + exact sign test | **95% paired CI entirely above zero AND every truth gate (scheduleErrors=0, plannerErrors=0, busy_after_deadline=0, ledger closes, deadline clean) AND full engagement** | **OPEN.** Adoption is a PER-SIGNATURE pin (`maze` and/or `room`), NEVER a global default: LLLG touches only these two maps and a map-conditional lever is pinned, never globalised. NULL/HARM keeps the current planner default. Pre-registered risks that make NULL/HARM likely on this first profile: the Atlas window cadence sits in the regime where the paper measured throughput COLLAPSE (plan B5); `room`'s 42 one-wide doors are the paper's stated finite-window weakness (B7); the initial `h5/m1` profile is weaker than the paper's evaluated `m2`. Continuity (search returns no complete certified edge -> existing `pibt_rollout`) is booked `kContinuity` and contributes ZERO LLLG slots, so a fallback plan can never be miscredited as engagement |
| S3 RESULT (2026-07-15) | maze run; room INVALID | maze remote ABBA: A 270.6 vs B 73.5, delta -197.12 (-72.84%), CI [-204.91,-189.34], 0/8, p=.0078; all truth gates clean; engagement confirmed | -- | **maze = HARM, KILL for profile h5_phi8_m1.** Root cause registered in `ATLAS_SMALLMAP_LLLG_RECOVERY_PLAN.md`: wait-advice executed as certain hold by the guide_miss-above-h sort; rotation exonerated (executed turning 0.167->0.032). room arm INVALID (two source commits -- concurrent push; rerun only under worktree isolation) |
| S3b LLLG recovery (**OPEN**) | canonical `maze` first, then `room`; 8 paired seeds; 3000t; `remote_abba.sh` worktree-isolated | recovery campaign per `ATLAS_SMALLMAP_LLLG_RECOVERY_PLAN.md`: N0 instruments (disposition fill, in-search PIBT counter surfacing, per-window `[ATLAS:LLLG]` line, hold-source token, committed diag harness), N1 motion-only guided view (stay-advice silenced; new derived profile name `h5_phi8_m1_mg`), N2 acceptance guard + hold-streak visibility, N3 optional m=2 stack (`h5_phi8_m2_mg`, local K2 gate first). Engagement K3: ON-arm `[ATLAS:LLLG]` gfc_req must fall from the 196-200/200 baseline band into the motion-only band (measured 129-173/200) before any score is read | **K1: pin needs B/A >= 1.0 with 95% paired CI above zero; B/A < 0.90 kills maze for this campaign; K4: campaign closes with a ceiling if B/A < 0.95 after N0-N3** | **maze = WIN, PINNED (2026-07-15).** Remote ABBA at `6ccedea`, profile `h5_phi8_m2_mg`: A 270.6 vs B 296.9, delta +26.25 (+9.70%), CI [+17.87,+34.63], 8/8, p=.0078; truth gates clean; K2 plan_ms_mean=11.7; K3 gfc_req 127-143 (fell from the ~200 baseline; one heartbeat 2 below the registered 129 floor -- the band was a local-proxy estimate, the FALL is the requirement and it is unambiguous); guard_rejections=0; M0 no_route artifact gone (0.0000), turning 0.177 healthy. **PIN = `lllg_pinned_on(maze OR room signature)` as the bridge's unset-knob fallback; env overrides both ways.** **room = WIN, PINNED (2026-07-15).** Its own isolated same-binary remote ABBA at `019721d` (private worktree dir), profile `h5_phi8_m2_mg`: A 213.0 vs B 294.8, delta +81.75 (**+38.38%**), CI [+61.81,+101.69], **8/8, p=.0078, B/A=1.38**; one commit/one bin_sha; busy_after_deadline=0 on all 16; engagement 8/8 both arms (`atlas_small_lllg=off/on`); LLLG active 8/8 on B. room was atlas's worst map (0.53x); pinned it reaches 0.87x of dp_fork. Evidence `lllg_room_abba/`. N2 comparator amended to TOTAL motion supply after the per-slot share form measurably rejected 53/60 healthy windows; N3 m=2 shipped after closing the whole last-20 proxy residual (61/61). X4 warm-start removal stays a registered DEAD lever |
| M1 | canonical paired JSON replay | legal cell/orientation replay; same completed-task cohort; aggregate distance and tick equations close | exact | illegal replay, encoding ambiguity, cohort mismatch, or mean-of-ratios algebra |
| F1 | potential/route traces, all profiles | coherent five-cell rank, coverage, latency, bytes | replay A/A | mixed scale, zero supply, OOM, late |
| F2 fixture | T0 causal fixtures | claims/actions/push/vacate/spin exact | independent oracle | action-rank, spin, cycle leak |
| F2 small | T1 planner isolation | maze and room >=50% `dp_fork` | per-key A/A | dense bar fails after registered pivot |
| F2 large | official + scale replay | topology-aware route-to-first-progress nonzero | replay | topology-blind or zero progress |
| P0 | fixed-work CPU64/GPU128 | T=1/T=N byte identity and CPU reserve | exact | nondeterminism or executor overrun |
| P1 | route replay + T1 | ledger closure, >=80% writeback reaches staging, valid route survives >=2 windows | exact/A/A | churn, identity, or conservation failure |
| P2 | T1 target class | lower wall time, higher accepted supply, positive task CI | per-key A/A | speed-only or unstable prefix |
| P3 | T1 then T2 map pin | positive ON-OFF task CI; price/version closure | per-key A/A | timeout, stale route, task regression |
| P4 | T1 then T2 map pin | positive ON-OFF task CI; profile proof | per-key A/A | disconnected guide, memory, regression |
| S0 | scheduler isolation + iron scale | task noninferior, legal, recall-correct, bounded p99 | per-key A/A | invalid assignment or regression |
| E0 probe | recorded plans after P4 | eligible/counterfactual headroom bar | exact replay | below reopening bar |
| E0 node | recorded plans + full stack | safety parity and positive task CI | per-key A/A | reroute, timeout, regression |
| O0 | pinned artifact class T2 | positive task CI over identical Atlas stack | per-key A/A | checksum, overfit, regression |
| A0 probe | recorded deep-prefix windows | corr >0.40, oracle uplift >=10%, writeback >=80%, survival >=2 | bootstrap CI | any precondition fails |
| A0 node | pinned class T2 | positive task CI over same Atlas seed | per-key A/A | prior KILL repeats or timeout |
| V1 | full T2 portfolio | every class >=95%; lower CI `P_s>0`; sign gate | all keys | any correctness/class failure |
| V2 | full T2 portfolio | every class ratio lower CI >2.0; lower CI `D2_s>0`; sign gate | all keys | any class/portfolio/correctness failure |

F1 does not gate all-W because the joint layer has not passed F2. F2 large-map
gates use recorded assignments/route demands, not an unreplaced scheduler.
Full-stack tasks before S0 are informational.

M0's pure per-tick classification remains a mutually exclusive function. Its
historical cumulative counts do **not** currently remain valid as exact
evidence: the planner thread reads heartbeat fields while the main/executor
thread can mutate them, and the exit hook runs without a proven planner join.
`exclusive=1` is a partition receipt, not a thread-ownership or episode-coverage
receipt. M0-derived causal conclusions remain suspended until a race-free final
snapshot reconciles to L0 from the same run. The former derived statement that a
2.91x task gap equals a 1.73x supply factor times a 1.68x walking factor is
retracted and is not a registry result. M1 decodes action run lengths using
the producing writer's tick semantics, carries counters across chunks, treats
delay intervals as half-open, proves that replay never enters an illegal cell,
and compares aggregate numerators and denominators over the same completed-task
cohort. Averages of per-robot or per-task ratios are diagnostic only and cannot
be multiplied into a fleet-level causal decomposition.

A P4 lane result is admissible only when the selected construction is explicit.
Alternating-lane evidence requires `lane_alt=1`, `lane_cells>0`, covered/free
cell counts, and connectivity proof in both the unit fixture and the governed
map run. `lane_ok=1` alone is insufficient because it does not identify the
construction. A fallback to Robbins or any other lane builder is a different
arm and cannot inherit the alternating arm's fixture, effect, or pin.

The F2 causal fixture set includes: five-cell enumeration; cell-only potential;
forward-first deterministic tie; claim retained through CR/CCR; 180-degree turn;
root-origin veto; successful inheritance and reference failed-push retention;
forward-vacate chains; committed-agent blocking; coherent whole-robot fallback;
and an occupied no-vacancy ring whose rotations cannot count as liveness.

## 7. Executor reopening registry

Executor headroom is measured after F2 and again after P4 using the new staged
traffic. A new temporal policy node may open only when, on its target map:

- eligible non-delay stopped spatial fronts exceed the registered 5% share; or
- a certified counterfactual predicts at least 1% net agent-tick progress;
- and the current executor p99 leaves enough tick budget for the policy.

Below that bar Atlas executor work is limited to correctness, lower overhead,
prediction accuracy, and telemetry. Random/warehouse and orz/maze are recorded
separately; an orz ceiling cannot globally close the executor axis.

## 8. Resource profiles

| profile | host memory | Atlas committed CPU memory | GPU buffer cap | submission use |
|---|---:|---:|---:|---|
| CPU64 | 64 GiB | 48 GiB | none | CPU image |
| GPU128 | 128 GiB | 96 GiB | 16 GiB of A10G | GPU image |
| detected-lower | cgroup value | at most 60% | disabled | tests only until registered |

Committed limits include artifacts loaded into memory, caches, route store,
worker scratch, controller state, and telemetry. Remaining memory is reserved
for framework, allocator fragmentation, libraries, and safety. Disk artifacts
remain at or below the registered 10 GiB read-only artifact allowance.

## 9. Ratio bars and placement

| bar | scope | first measured after |
|---|---|---|
| >=50% `dp_fork` | maze, room planner isolation | F2 |
| report only | random/open before priced routing | F2 |
| >=80% `dp_fork` | pinned small/open classes | P3/P4 |
| positive ON-OFF task CI | each guidance/pricing/artifact pin | P3/P4/O0 |
| >=80% `dp_fork` | fulfil/Boston/orz/iron full stack | after P2/P3 |
| >=95% `dp_fork` | every registered class | V1 |
| lower CI `P_s>0`, sign p<=0.05 | fixed-weight portfolio | V1 |
| paired ratio lower CI >2.0 | every registered class | V2 only |
| lower CI `D2_s>0`, sign p<=0.05 | fixed-weight portfolio | V2 only |

Bars move only through an owner change committed before the governed run. A bar
is never narrowed, reinterpreted, or moved after seeing its result.

### 9.1 D2 interpretation

V2 is never quoted against an unfinished stack. On the recorded evaluation-host
G1 fulfilment screen, Atlas deep+order completed 694 tasks and `dp_fork`
completed 1981; the strict 2x target was above 3962. That historical result
motivated the campaign but is not the current checkpoint. At `0dfa1c51648c`,
the last pre-no-fallback same-instance 3000-tick checkpoint is 2814 versus 4996;
the strict target is above 9992, so Atlas still needs about 3.55x its current
task count on that key. These values size the remaining claim; they do not prove
that any proposed node can produce it. `beb6ad6` preserves the fulfilment
alternating arm but requires a new full-stack portfolio replay before quoting
current room or aggregate ratios.

Per-instance `d2_i,s` is reported in tasks. Cross-instance aggregation uses
`q2_i,s` with fixed weights so large raw task-count maps cannot dominate by unit
scale. Both come from paired same-seed arms. V2 requires the strict per-class
ratio condition and the normalized portfolio condition; passing one cannot hide
failure of the other.

The P-slate local random 980 result does not satisfy the F2 bar because it was
not a registered remote planner-isolation pair. It is the seed mechanism to be
tested, not evidence that the gate has already passed.

## 10. Submission gate

The submitted controller remains the pinned `dp_fork` profile until V1. Atlas
becomes a submission candidate only through an owner action after:

- the full Atlas stack passes the component and full-stack gates;
- the development portfolio is positive under section 1;
- an official-shaped remote canary has no material class regression;
- the Atlas-only build excludes all legacy sources from its build graph;
- no environment variable or runtime fallback selects the controller.

V2 is a later development claim and does not automatically change the submitted
profile. Neither gate guarantees hidden-instance 2x, first place, or a future
virtual best.

# ATLAS Throughput Refoundation Plan

Status: v10 plan-only implementation contract; L0 STOP active. R1 is shipped as
a `PARTIAL` diagnostic, but M0 heartbeat/final evidence is suspended until the
framework supplies a race-free end-of-run quiescent point.

Baseline: `dp_fork` only

Final production boundary: `atlas/` only; no legacy fallback

Detailed contracts:

- `../RULES.md`
- `../README.md`
- `ATLAS_THROUGHPUT_COMPONENT_CONTRACTS.md`
- `ATLAS_THROUGHPUT_MEASUREMENT_REGISTRY.md`
- `ATLAS_AUTONOMOUS_IMPLEMENTATION_PROMPT.md`

Parent rule contract: `atlas/IMPLEMENTATION_PLAN.md`

## 0. Decision

### 0.0 LEDGER — 2026-07-14. What is now measured, and what it cost to learn.

Every row below has committed evidence. Rows carrying `verify.sh` are self-verifying from raw
remote logs, one binary per comparison, `src_dirty=0`, and arms named out of the binary's own
banner. The common ledger is reproducible from its two committed run JSON files and
`atlas/tools/tick_ledger.py`, but it does **not** yet satisfy the stronger L0 clean-checkout,
independent-class-verifier bundle. P4e is a structural no-op verdict, not a task-effect verdict.
The plan never upgrades either distinction by prose.

| node | verdict | evidence |
|---|---|---|
| **Common Atlas/incumbent tick ledger** | **CORRECTED, fulfilment only.** The first ledger falsely reported Atlas idle 25.3% because the framework's uninitialised first assignment timestamp was sorted past the episode. After treating the out-of-range initial stamp as tick 0, idle is 5.4% and independently agrees with M0 `no_errand=5.25%`. | `common_ledger/` |
| **L0a initial-assignment timeline** | **CLOSED.** The normalisation was not enough. Once the framework's garbage first stamp collapses to 0 it can COLLIDE with a real tick-0 assignment, and `out.sort()` on `(tick, task_id)` then broke the tie BY TASK ID -- the SUPERSEDED entry won whenever it carried the larger id. Supersession is write order; the sort is now stable on the tick alone. The ten fulfilment class shares are byte-identical before and after (0 of 2500 agents on either arm collide), so the pre-registered kill condition was a real check and did not fire. It is live and unmeasured on the other five maps. `tick_ledger.py` also had no test of any kind; it has one now, gated in `make -C atlas test`. | `f329833` |
| **M0 telemetry heartbeat/final boundary** | **SUSPENDED.** The cadence diagnosis remains true: `print_plan_summary` fires on `(plan_cycles % 32)==0`, so the last ordinary snapshot of a 300-window run is window 288. The attempted correction is not authoritative: the process exit hook runs while the planner thread can still be live because `_exit(0)` skips `~BaseSystem()` and its join. In addition, the planner thread prints heartbeat counters that the main/executor thread mutates as plain integers. Therefore neither the exit-hook `[ATLAS:M0:FINAL]` nor a live heartbeat is admissible as exact cross-thread evidence. `exclusive=1` proves the classifier partitions the sampled total; it proves neither episode coverage nor race freedom. Preserve the raw rows and prior results, but suspend every causal conclusion that depends on their exact counts until the lifecycle and ownership boundary closes. | `5749706`, `c710266`; lifecycle defect recorded in `ATLAS_RUNTIME_BUDGET_REPORT_PLAN.md` section 7 |
| R0 turn-cost | **GLOBAL AXIS CLOSED; one optional per-map thread.** `3673d2d` repairs the own-cell exemption. The fixed single-seed screen makes cost 1 roughly mixed/NULL and cost >=2 a structural never-turn freeze. The screen is not ABBA and has no raw self-verifying bundle; only the `orz` cost-1 loose thread may receive a later paired verdict. Default remains 0. | `turn_cost/VERDICT.md` |
| **P4d errand-age priority** | **WIN on 5 of 10 measured instances, NULL on 5, HARM on NONE.** The proposed density pin was pre-registered and refuted by `orz_lo`, `bos`, and `random_hi`. `fulfill_hi` remains unmeasured. DEFAULT-OFF pending an explicit owner decision; no replacement predicate may be fitted on the same ten points. | `p4d_abba/`, `p4d_pin/` |
| P4e dead-end bump | **KILL, structural no-op.** It fired eight times on maze and cannot materially engage on this portfolio; fulfilment has no degree-1 cells. | `p4e_deadend/` |
| S1 `[ATLAS:SCHED]` skip owners | **KEPT (telemetry, zero behaviour change).** `skipped_build=3931` on a 3000t maze was FOUR defects summed (`patch.skips().size()`). The line now NAMES each -- no_proposal / already_assigned / task_unavailable / duplicate_claim -- with `skipped_build` DERIVED as their sum and `skip_unknown_n` forced 0; six leading fields byte-unchanged. It is the instrument S2's engagement assert reads; without it none of S2 was measurable. | `s2_fill_only/` |
| S2 `LORR_ATLAS_FILL_ONLY` assignment supply | **KILL (ceiling). Default-OFF, registered not reverted. orz NOT RUN.** The greedy optimised over sets `SchedulePatch` cannot publish (free⊃unassigned, available⊃publishable); on a 3000t maze this dropped 93% of free robot-windows at the build boundary with `skip_no_proposal_n=0`, `ledger_inconsistent_n=0`, and zero validator rejections. The fill-only arm made `skip_task_unavailable_n` structurally 0 (935->0) and cut `no_errand` -87.6% (two instruments agree) -- **and no class improved:** maze -4.2% NULL, random -0.08% NULL, room -0.91% NULL, fulfill -1.84% HARM CI[-96.6,-15.1], ironmini -22.35% sign 0/8 p=.0078 catastrophic HARM (seeds collapsed 671->49 with every gate clean). Portfolio P=-5.9%, B wins 12/40. SAME SHAPE as the route-supply-VOLUME law: filling idle robots pours long-distance runners into the same corridors (held_contended 7.4->8.1%, moving/errand held at 75.6% both arms). **The 10.92% idle that opened the investigation is congestion-bound slack, not assignment headroom** -- an idle robot is free precisely because it adds no traffic. | `s2_fill_only/` |
| P3 distance-field traffic price | **CLOSED.** Prewarm/swap machinery is equivalent within its calibrated floor; head-on price is an engaged NULL; raw crowd price is HARM, 8/8 seeds. | `p3_field_price/` |
| P4c multi-step cell claim | **KILL.** Harms all six maps and moves every counter it was meant to improve backwards (PIBT moved -23%, held_contended +12%). | `p4cd_factorial/` |
| P1 persistent RouteStore | **STRUCTURAL RESULT PRESERVED; M0-DEPENDENT CEILING SUSPENDED.** The absence of a route layer on four exact-field maps remains a code fact. The two-map recoverability ceiling and any causal KILL credit derived from live M0 counters await race-free replay. | `m0cut_v2/` |
| M0-cut v2 | **HISTORICAL RESULT PRESERVED; CAUSAL USE SUSPENDED.** The raw bundle reported `eq3=1 residue=0 unknown=0` and OVERSUPPLY 34-96%; exact counts must be reproduced after lifecycle repair. | `m0cut_v2/` |
| M0-starve | **HISTORICAL RESULT PRESERVED; CAUSAL USE SUSPENDED.** The two ledgers and reported +0.3% to +7.6% ceiling remain immutable records, not an active gate, until L0 reconciles a race-free cohort. | `m0_starve/` |
| Wall budget / depth | Small maps leave 95-98% of the planning window unused and all production is single-threaded, but the existing horizon knob is a cap and the adaptive prefix screen mostly produced cut oversupply. Free CPU is infrastructure, not score headroom, until a candidate-quality oracle and writeback gate pass. | `wall_depth/` |

**WHAT THE THREAD-LIFECYCLE DEFECT COSTS THE M0-DERIVED VERDICTS.** Every `[ATLAS:M0]` row filed to
date -- M0-cut v2's, M0-starve's, and the rows quoted by the P1 KILL -- was printed while another
thread could mutate fields that the summary reads. The formerly proposed FINAL row uses an exit
hook that also runs before a guaranteed planner join. These are two separate defects: the last
heartbeat covers only a prefix, and neither heartbeat nor FINAL has a safe ownership boundary.

The pure `classify(TickFacts)` partition and its unit fixtures remain useful. The raw logs,
manifests, and historical verdict text remain immutable evidence of what was observed. However,
`eq1/eq2/eq3`, `residue=0`, `unknown=0`, class shares, M0-cut recoverability, M0-starve ceilings,
and the M0-dependent part of the P1 KILL are **SUSPENDED AS CAUSAL GATES**. They are not deleted or
silently retained. They may be reinstated only by a same-run replay after all writers quiesce and
the common ledger reconciles integer counts at zero tolerance.

R1 remains safe only because it calls such logs `PARTIAL`; its numeric heartbeat fields are
diagnostic samples. A robust parser over 392 logs is not a C++ happens-before proof.

**AND A NOTE ON THE `maze` A/A FLOOR, WHICH IS NOT ZERO.** Screening this change locally, one arm
returned 260 tasks on its first run and 254 on the next three; the other returned 254 four times.
Atlas's planning is wall-clock-bounded, so a cold first run does a different amount of work and
publishes a different plan. Under matched conditions the two arms' `actualPaths` were byte-identical
3/3 -- but a single pair would have read as a real difference. The registered remote `maze` A/A
floor of 0 tasks is a per-key floor for that host and profile; it is not a structural property of
the map, and it must not be borrowed to exempt a local screen from repetition.

**FIVE THINGS THAT WERE TRUE OF THIS REPOSITORY AND ARE NOT ANY MORE.** Each cost a retraction, and
each is now a gate:

1. **No evidence was in the repository.** Every `verify.sh` re-derived its verdict from raw logs, and
   `.gitignore`'s `log*` had silently swallowed **all 44 of them**. In a fresh clone not one verdict
   could be re-derived. They passed only because they ran against the tree that had just written
   them. => `atlas/tools/evidence_guard.sh`, in `make -C atlas test`.
2. **No measurement could name its source.** The `[BUILD]` stamp is baked at CMAKE CONFIGURE time, so
   evidence was filed under one commit carrying logs stamped with another, built from a dirty tree.
   => `remote_sweep.sh` / `remote_abba.sh` refuse a dirty tree, stamp the commit, and rebuild.
   The remote is not even a git repo, so `git rev-parse` there reported a CLEAN TREE because there
   was no tree to read.
3. **Three knobs were no-ops.** `LORR_ATLAS_HORIZON` is a CEILING, not a depth (`resolve()` sets
   `depth = minimum_actions`); `LORR_ATLAS_WINDOW` does not exist. maze published a byte-identical
   32,724 motions at horizon 4, 8 and 12 while the banner printed `atlas_horizon=12`. **Deeper
   planning had never been tested by anyone.** => every arm now asserts THE QUANTITY MOVED.
4. **Two of the five priority terms were dead code.** `starvation_urgency` and
   `next_errand_completes_within_prefix` were read and written by NOTHING; `blocked_age` resets on
   every move. A flowing fleet resolved every contested cell with `(id + tick/period) % n`. Filling
   that field is P4d, and it is the largest measured win in this campaign.
5. **`order_cut` is not an atlas defect.** The incumbent derives the same 4-action window from the
   same cadence, runs the same delay-free window simulation, truncates past the executable prefix,
   and gates on empty-queue + TPG order (`default_executor.cpp:148/350/1042`). The cut is the
   SHARED ARCHITECTURE. The difference is how much executable path and order is supplied BEFORE it.

**AND ONE MORE RETRACTION, MADE BY THE INSTRUMENT I BUILT TO MAKE IT.** I reported P4d as harming
maze by -18.7% and called it real *because maze's A/A noise floor is zero tasks*. That floor is zero
**for a fixed delay seed**. A mechanism that changes the plan changes the trajectory, so one seed is
still ONE DRAW from the delay process — and the paired 8-seed ABBA returns a CI that **includes
zero**. The registered rule already said a single-sweep few-percent difference is SCREENING, never a
verdict; I quoted determinism as grounds to exempt maze from it. **Determinism of the A/A floor is
not determinism of the effect.**

**THE OPEN NODE IS AN OWNER DECISION, NOT ANOTHER P4d PREDICATE SEARCH.** P4d now has five measured
WINs and five NULLs, with no confidence interval below zero. The pre-registered density predicate
was refuted on three held-out instances: both proposed bounds broke, and `random` versus
`random_hi` is not even monotone. Fitting a replacement predicate to these same ten points is
forbidden. `fulfill_hi` remains explicitly missing rather than silently imputed.

The owner must choose one of two states after reading `p4d_pin/RESULT.md`:

- retain DEFAULT-OFF and preserve P4d only as a measured candidate; or
- explicitly amend the current `AGENTS.md` rule that forbids global defaults, then separately
  approve DEFAULT-ON, accepting the stated maze risk (mean -4.01%, registered NULL) and requiring
  a fresh full-stack T2 canary plus complete four-point wiring before submission.

Until both owner actions occur, DEFAULT-OFF is the only legal state. This plan does not make that
strategy decision. A hidden-instance pin based on the refuted predicate is not an allowed third
option.

### 0.1 Authoritative post-common-ledger pivot

The corrected common ledger is the controlling diagnosis for fulfilment. It applies one analyzer
and one taxonomy to both controllers on the same 3000-tick instance:

| fulfilment robot-tick class | `dp_fork` | Atlas | Atlas minus `dp_fork` |
|---|---:|---:|---:|
| completed tasks | 5017 | 2993 | 0.60x |
| `fw_go` | 71.0% | 45.1% | -25.9 points |
| rotation | 5.2% | 10.0% | +4.8 points |
| exogenous delay | 1.5% | 1.5% | 0.0 points |
| active wait with a task | 16.6% | 38.0% | +21.4 points |
| idle/unassigned | 5.7% | 5.4% | -0.3 points |
| FW ticks per task | 1061.3 | 1129.0 | +6.4% |

The accounting closes: `21.4 + 4.8 = 26.2` points, matching the 25.9-point `fw_go` deficit within
rounding. Thus 83% of the measured execution gap is active wait and 17% is extra rotation. The
scheduler-idle hypothesis is rejected on this map, and path length is already close. Atlas is not
primarily walking farther; robots with tasks are waiting and rotating.

This conclusion is accepted only with the instrument correction attached. The first ledger sorted
the framework's uninitialised initial assignment timestamp beyond the episode and falsely reported
Atlas idle at 25.3%. Atlas has fewer assignment-history entries than `dp_fork`, so the shared parser
bug created an asymmetric, Atlas-looking scheduler failure. Treating an out-of-range initial stamp
as tick 0 brings ledger idle to 5.4%, independently matching M0 `no_errand=5.25%`.

Therefore **one matching class is no longer accepted as ledger validation**. Before any new
mechanism is selected, L0 must independently validate every common-ledger class:

```text
total robot ticks = fw_go + rotation + delay + active_wait + idle
idle              = independent M0 no_errand reconstruction
delay             = simulator delay events/counters
fw_go/rotation    = replayed action plus counter transitions, not planner intent
active_wait       = total - independently reconstructed non-wait classes
task count        = simulator numTaskFinished only
```

The corrected numbers also impose a hard ceiling. Perfectly removing Atlas's *excess* active wait
and rotation raises `fw_go` only to approximately 71.3%, which is `dp_fork` parity, not 2x. At this
checkpoint the registered 2x fulfilment target is `2 * 5017 = 10034` tasks (10035 for strict
`>2.0x`), so Atlas needs about 3.35x from 2993. Rotation and wait recovery can close the first
0.60x-to-1.0x phase; they cannot, by arithmetic, prove the later 1.0x-to-2.0x phase.

The implementation order is therefore reset as follows. Each row is one future change and remains
DEFAULT-OFF until its own remote gate closes:

| order | node | one deliverable | advancement gate |
|---:|---|---|---|
| 0 | **L0 common-ledger validity** | independently checked common taxonomy on all six maps and both controllers | every class and total closes; observer A/A is inside its key-local floor; schedule-stamp regression is pinned |
| 1 | **D0 P4d owner decision** | retain DEFAULT-OFF, or record a separate owner amendment to the no-global-default rule before any DEFAULT-ON proposal; no new predictor | full evidence including the explicit `fulfill_hi` gap, four-point state, and submission risk is recorded |
| 2 | **W0 active-wait cause ledger** | common, mutually exclusive and counterfactual wait causes for both controllers | cause and recoverable headroom close on every map; no self-reported one-arm taxonomy is used as a cross-arm fact |
| 3 | **W1 one dominant wait owner** | exactly one planner, demand, or temporal mechanism selected by W0 | task CI is positive and the named wait class falls without moving loss into another class |
| 4 | **R0e optional orz turn-cost verdict** | only cost 1 versus 0, if W0 still identifies rotation as material on orz | eight-seed ABBA task WIN plus rotation/forward/wait causal gates; no global/default claim |
| 5 | **H1 private lookahead proof** | search depth separated from published depth; immutable parallel candidate evaluation only if useful | score/outcome correlation, oracle uplift, writeback, survival, determinism, and deadline gates all pass |
| 6 | **V1 parity/portfolio win** | full Atlas stack versus pinned `dp_fork` | normalized portfolio lower CI exceeds zero; no class breaches its floor |
| 7 | **V2 strict 2x campaign** | a post-parity source of shorter realized task cycles | every registered class reaches 2x and portfolio `D2` lower CI is above zero |

R0 is globally closed and only R0e remains optional. The current distance rank can prefer a
sideways cell that is one cell closer even though realizing it requires a rotation plus a forward
action. The repaired surcharge no longer makes own-cell W beat a goal-decreasing turn, but integer
distance leaves only cost 0, cost 1, and never-turn >=2 as distinct policies. Before an orz score
run, exact RED contracts must prove:

- the five candidates remain four neighboring cells plus own cell;
- a goal-decreasing side cell always outranks own-cell W;
- the forward cell receives the intended relative preference without changing cell reservation;
- CR/CCR is still derived only after a cell is selected;
- causal claim retention, push-chain safety, root-origin veto, and deterministic tie streams remain
  byte-stable when the mechanism is OFF;
- engagement reports rankings changed, straight cells selected, turns avoided, and waits introduced.

The only registered R0e effect arms are same-binary orz cost 0 versus cost 1. Cost >=2 is
structurally KILL and no value sweep is allowed. The old broken-exemption screen is a counterexample,
not effect evidence; the repaired single-seed screen only nominates orz. R0e is KILL if it reduces
rotations by replacing them with W, increases `active_wait`, raises `no_route`/certificate/order
stops, worsens FW-ticks/task beyond its floor, or fails a positive task CI. Even a WIN receives no
global or 2x credit.

W0 will decompose the 38.0% Atlas active wait using facts available at the execution boundary:
queue empty/nonempty, committed front, current certificate, current order eligibility, root blocker,
assignment/route generation, and observed blocker motion. Atlas's existing M0 labels remain
diagnostic hypotheses only until a race-free snapshot reproduces them; they cannot gate Atlas or
be compared with `dp_fork` until both arms are reconstructed by the same analyzer. A raw bucket is
not headroom; every cause must also report the exact counterfactual
`would_go` amount that passes the real certificate and temporal order.

W1 is chosen only after W0:

- `starved`: the historical M0-starve +7.6% ceiling is a comparison target, not
  an active gate; plan retention is decided only after a race-free common
  counterfactual reproduces or supersedes it;
- `contended`: route shape, scheduler assignment, and fleet admission are separate factorial arms;
  saturation alone does not nominate one of them;
- `stopped_order` or `stopped_cert`: test one temporal policy against identical recorded spatial
  plans and delays; the executor may reschedule GO/STOP but may not reroute;
- `no_route`: belongs to route/potential supply, not executor repair;
- `at_errand` and genuinely unassigned ticks are not booked as planner waiting loss.

Free wall time does not advance H1 by itself. Small maps leave most of the one-second window unused,
but the current horizon knob is a publication cap and the adaptive screen mostly creates
oversupply that temporal order cuts. H1 may open only after a recorded candidate set proves all of:

```text
distinct executed prefixes                          > 1
corr(candidate score, realized outcome)             > 0.40
oracle best-of-K realized uplift                     >= 10%
accepted writeback reaching staged execution        >= 80%
survival without causal invalidation                 >= 2 windows
fixed-work T=1 and T=N output                        byte-identical
```

Only after those gates may unused CPU buy more private lookahead. Published depth remains cadence-
bounded and is not enlarged merely because 32 cores are available. Serial TrajLNS/FW/SA chains and
parallel best-of-K pools with no realized-outcome oracle remain closed by prior evidence.


Atlas remains the recommended ownership and correctness boundary. The P11
cell-ranked planner, cadence-derived depth, and temporal-order prerequisite are
the new candidate seed. The current greedy scheduler and topology-blind route
profiles remain rejected as final performance kernels. No fourth controller tree
is created. The replacement remains a clean Atlas-owned kernel informed by
measured `dp_fork` and Rovnou mechanisms.

This is not a prediction that Atlas will beat `dp_fork`. Current remote evidence
shows:

- the old action-ranked Atlas kernel was one to two orders of magnitude behind;
- cell-ranked causalPIBT plus deep ordered prefixes recovered most of that loss;
- the S1 scheduler exceeds `dp_fork` on iron-mini, while the other five measured
  classes remain between 0.56x and 0.93x;
- connectivity-derived global-distance lanes are shipped and materially improve
  fulfilment, but do not close the full portfolio;
- executor and scheduler task headroom is map- and planner-distribution-specific;
- no measured new lever currently proves a full portfolio win over `dp_fork`.

The plan is therefore a falsifiable route to parity, a portfolio win, and a
separately registered 2x campaign. It can support a winning implementation only
if its registered remote gates produce new evidence. A plan cannot guarantee
first place or 2x on hidden instances.

## 1. Frozen evidence

The S7 evidence under `atlas/plans/evidence/s7_remote/summary.json` is the
pre-refoundation baseline:

| proxy | Atlas tasks | `dp_fork` tasks |
|---|---:|---:|
| maze | 7 | 193-201 |
| room | 14-16 | 295-331 |
| random | 15-17 | 1159-1169 |
| fulfilment | 0 | 3903-3905 |
| orz | 0 | 654-660 |
| iron-mini | 0 | 288-300 |

Correctness is not competitiveness. These runs are never reused as a post-
change verdict.

The P-slate candidate at `ce5803d..da16ad9` supplies a second, strictly
screening-only evidence set. On local 3000-tick runs it produced random 980,
maze 96, room 62, fulfilment 428, and orz 135 tasks with the logged correctness
gates clean. The corresponding pre-fix fulfilment 678 and orz 72 runs had
`busy_after_deadline=112/70` and are **INVALID**, even though one task count was
higher. None of these local rows is a paired `dp_fork` verdict, and none closes
F1 or F2.

The causal change itself is accepted as a mechanism discovery: ranking cells
and deriving rotations changed random from 101 to 980 while forward share rose
from 3.8% to 25.4%. It is not accepted as a ship decision until the registered
remote planner-isolation and full-stack arms reproduce it.

### 1.1 Verified rebaseline and current checkpoint

G0a/G0b are closed by `cf62731`/`808d6b4`. The committed P11 evidence has 133
files, a 132-entry manifest, build stamps from the producing binary, and a
`verify.sh` that re-derives the verdicts and fails after tampering. It also
rejected stale logs that were not produced by the governed run.

G1 (`dbe0e12`) records the sanctioned A/B/C decomposition:

- A: temporal order OFF, depth 2;
- B: temporal order ON, depth 2;
- C: temporal order ON, cadence-derived depth 4;
- A -> B is NULL;
- B -> C is positive on every measured map;
- depth without temporal order is destructive on fulfilment.

The accepted causal statement is not "the TPG wins." Deeper spatial
prefixes produce the task gain; temporal order is the prerequisite that keeps
those prefixes executable. The pair is one coupled policy and may not be shipped
or benchmarked as two independent defaults.

M0 (`ecdf089`) closes the exclusive tick ledger. Its later claim that the gap
equals 1.73x motion supply times 1.68x walking efficiency is **RETRACTED** by
`0dfa1c5`: it misread run-length-encoded tick actions and divided a
mean-of-ratios as though it were an aggregate ratio. The scheduler-distance
hypothesis is also retracted; accepted deadhead is comparable between arms.

S1 (`92483bc`) removes the measured iron scheduler reach bottleneck. P4a's
fulfilment arm derives alternating lanes from connectivity, leaves bridges
bidirectional, proves connectivity, and applies cost in the global distance
field. `beb6ad6` removes the Robbins fallback and exposes the actual selected
arm. Fulfilment proves `lane_alt=1` with 27,151/38,643 free cells covered, so its
+63.6% attribution stands. Room's former +23.3% came from the fallback and is
retracted; random/orz also had only fallback cells. The ghost-claim hypothesis
is KILL (`0c3f1b2`): claim position/age is the commitment and may not be rebuilt.

Last provenance-verified evaluation-host 3000-tick checkpoint before the
no-fallback correction:

| map | Atlas | `dp_fork` | ratio |
|---|---:|---:|---:|
| iron-mini | 702 | 616 | 1.14 |
| maze | 268 | 289 | 0.93 |
| random | 1893 | 2309 | 0.82 |
| orz | 1097 | 1441 | 0.76 |
| room | 214 | 368 | 0.58 |
| fulfilment | 2814 | 4996 | 0.56 |

Only iron-mini exceeded the baseline in that checkpoint. The table is not a
current full-stack verdict after `beb6ad6`; room in particular must be rerun
because its old lane gain was not the claimed arm. V1 and V2 remain open.

The newer corrected common-ledger cohort is authoritative only for fulfilment:
Atlas 2993 versus `dp_fork` 5017 on the same 3000-tick instance. It changes the
strict-2x arithmetic to 10034 tasks at exactly 2.0x, or 10035 above 2.0x, which
is about 3.35x the current Atlas result. It does not silently replace the other
five rows; L0 must reproduce the same common semantics on those maps first.

Corrected JSON path replay has zero illegal cells on its validated cohort and
suggests distinct regimes, but only fulfilment now has a corrected common
robot-tick ledger. Older per-map `active W` and FW/task rows used different
instrument semantics and remain screening data. L0 must close the common
per-map accounting before another shared mechanism is selected; one global
route, scheduler, or executor story is no longer admissible.

## 2. Honest superiority thesis

### 2.1 Scheduler

The scheduler axis is not globally closed. Several deadhead, global matching,
and congestion-aware assignment variants regressed; some regimes and default-
path spreading remain unproved.

Atlas scheduler superiority initially means Pareto dominance with planner and
executor fixed:

- completed tasks are non-inferior beyond the calibrated floor;
- ownership and publication remain valid under task-completion races;
- 10,000-robot/task windows stay within the registered deadline share;
- candidate recall and reachable-task fairness close;
- cost and memory are materially lower than dense exact routing.

Only a positive fixed-layer task CI permits a scheduler score-gain claim.

### 2.2 Planner

Planner, route supply, persistent guidance, congestion response, and parallel
work are the primary expected score axis. The known mechanisms explain much of
the existing gap, but reproducing them proves only parity. Exceeding `dp_fork`
requires new evidence from persistence, lower online cost, better batched supply,
or a subsequently registered lever.

Planner superiority is measured with scheduler and executor fixed, then again in
the full Atlas stack. Route cost, movement, and CPU utilization alone never
declare it.

### 2.3 Executor

The orz/maze platoon-tax measurement closes a large executor rewrite only for
that measured traffic distribution. Random/warehouse had higher theoretical
ceilings, and a new planner changes staged traffic. Headroom is therefore
remeasured after planner and congestion nodes.

Atlas executor superiority means official safety parity, no spatial reroute,
correct prediction/queue ownership, lower or equal overhead, closed telemetry,
and task non-inferiority on identical recorded plans and delays. A positive task
CI is required to claim executor score gain.

### 2.4 Overall score

Overall success is not the raw sum of unlike task counts. Development uses the
instance-normalized paired portfolio in the measurement registry. Official-
shape scoring is reported when current virtual-best denominators are available;
hidden-instance superiority is proven only by official evaluation.

### 2.5 The 2x campaign is a separate claim

Beating `dp_fork` and producing twice its task throughput are different gates.
For every registered instance and seed the 2x delta is:

```text
D2_i,s = tasks(Atlas, i, s) - 2 * tasks(dp_fork, i, s)
```

The portfolio gate uses fixed instance weights and the exact formula in the
measurement registry. A route-cost reduction, a 2x wall-time speedup, 32 busy
cores, or a 2x internal objective is never called a 2x score result.

P11 establishes a better Atlas seed, not 2x headroom. On the corrected common-
ledger fulfilment cohort Atlas completes 2993 tasks against `dp_fork` 5017. The
exact 2x bar is 10034 tasks, about 3.35 times current Atlas. Even eliminating
all measured excess wait and rotation only restores approximately the
incumbent's forward-service share. Therefore V1 parity recovery and V2 post-
parity advantage are separate campaigns; neither may borrow the other's
headroom. The required headroom ledger attributes each
non-delay robot-tick or unfinished task opportunity to exactly one of:

1. no accepted task/errand ownership;
2. missing or deadline-cut route/potential supply;
3. insufficient published spatial prefix;
4. planner spatial contention or failed vacate dependency;
5. executor temporal/safety STOP on a staged front;
6. external delay;
7. motion/turn service that is legal but not task-closing.

Nodes may optimize one class at a time. An improvement is retained only when
its registered task CI is positive and the expected ledger class shrinks
without an offsetting increase elsewhere.

## 3. Supersession and survival map

For performance order this document supersedes:

- `atlas/IMPLEMENTATION_PLAN.md` section 9 nodes A4-A12;
- performance sequencing in the A4/A5 recovery plan;
- claims that R0-R7 establish competitiveness;
- plans that retain current greedy/exact-route/priority-seed as the scale kernel;
- plans that use Rovnou as an end-to-end score baseline.

Retained unless the G0 shell audit rejects them:

- actual versus predicted planning-start state separation;
- oriented state, current action, counter, and delay observation;
- task ownership, `SchedulePatch`, and atomic publication;
- `PlanGeneration`, public identity, residual digest, and commit preservation;
- single-owner `ExecutionRuntime` and queue reconciliation;
- official geometric resolution and certificate parity;
- bounded deadline/status types and typed conservation ledgers.

Replaced in the production path after same-layer gates pass:

- main `GreedyScheduler`;
- per-pair whole-map `OrientedAStar` hot path;
- the pre-P-slate veto-only/action-ranked joint kernel;
- unbounded route/cache shapes;
- globally fixed depth-one route supply;
- per-entry immutable-map copies;
- single-thread route/candidate supply.

Old implementations may remain bounded test oracles until V2. They are not
runtime fallbacks.

## 4. 2026 problem contract

### 4.1 Tasks and slow planning

A task closes only when its assigned robot visits every ordered errand cell.
Each robot has at most one open task. Before the first errand is completed
(`idx_next_loc == 0`), the protected task manager permits the assignment to
move to another robot as part of one valid whole-fleet schedule. After the first
errand is completed (`idx_next_loc > 0`), the task is opened and cannot be
reassigned. New tasks arrive as old tasks close.

The scheduler runs first and the planner returns a short row of `FW/CR/CCR/W`
actions for each robot. Planning uses a fixed wall budget while the simulator
continues the previous staged queues. The planner never outputs micro-actions,
fractional motion, GO, or STOP.

### 4.2 Fast execution

Every motion action (`FW/CR/CCR`) requires `d` successful ticks. Once started,
it is committed. The executor may pause it but may not start another motion
until it completes. Protected staged W is the verified exception: it pauses a
committed motion and, when present at a queue front, is consumed by one W tick.

On plan ingestion the executor may adopt a prefix, choose a planning window, or
replace an explicitly supersedable unstarted suffix. It must preserve the
accepted spatial `FW/CR/CCR` order. Planner W actions are temporal hints: Atlas
must either retain their ordering in a temporal graph or explicitly stage them;
silently discarding their ordering is invalid.

Every tick the executor reads live mid-action state and known delay, then emits
GO/STOP only. Safety uses continuous real positions and axis-aligned square
overlap with robots, obstacles, and boundaries. Future random delay is unknown.

The executor returns the predicted post-queue state used by the next planner.
Execution is credited only after the next simulator observation confirms state
or counter progress.

## 5. Non-negotiable invariants

1. Final scheduler, planner, executor, artifacts, and telemetry are Atlas-owned.
2. The submission build graph excludes `dp_fork`, Rovnou, and default-planner
   implementation sources; the development A/B graph may retain them.
3. Final controller selection is compile/profile fixed and does not depend on
   evaluation environment variables.
4. No runtime or build-time legacy fallback exists in the submission profile.
5. `dp_fork` is the only scored comparison baseline.
6. Reference controllers are not production link targets.
7. Static map data is immutable and shared; one live snapshot serves scheduler
   and planner per window.
8. Deadline checks precede allocation and occur inside long loops.
9. Deadline expiry returns a complete legal result or preserves prior state.
10. Main joint planning is non-recursive and work-bounded.
11. Main PIBT ranks the four free neighbor cells plus the current cell by one
    coherent cell-to-goal potential; it never ranks FW/CR/CCR/W as destinations.
12. A chosen neighbor is claimed before its action is derived. The claim remains
    authoritative while CR/CCR turns the robot toward it; action compilation is
    `own -> W`, `ahead -> FW`, otherwise one deterministic rotation toward it.
13. A chain root makes its origin unavailable to descendants, and the planner
    validates forward-vacate chains before publication. Spatial cycle/push
    resolution is planner work, not executor rerouting.
14. Published output is already a valid action row with exact rotation and
    committed-action accounting.
15. Executor changes timing only; it never changes the accepted spatial route.
16. Caches and artifacts reserve bytes against a registered memory profile.
17. Fixed-work parallel output is deterministic; wall-time merges use a stable
    accepted-batch prefix.
18. `executed` means confirmed by the next observation, never intended/GO-issued.
19. A rotation without cell, counter, errand, or task progress is not a liveness
    success; spin and no-vacancy states are reported separately.
20. New behavior is default-OFF, four-point complete, and pinned per map.
21. No internal objective or resource metric substitutes for completed tasks.
22. Protected simulator/framework files are never modified.
23. A surviving temporal claim preserves identity, age, and relative queue rank
    across replans; revocation requires a recorded causal invalidation.
24. Effect arms resolve one canonical instance and prove identical input/map/
    task/agent hashes, ticks, and delay seed. No fallback or nearby glob exists.

## 6. Target topology

```text
offline map -> immutable MapArtifacts -> CellPotential/Route/Resource services
                                      -> persistent WorkerPool

planning window:
  one LiveSnapshot
       -> SchedulerRuntime -> guarded SchedulePatch
       -> RouteDemand/RouteStore -> JointPlanner -> action rows
       -> PlanGeneration(commit cut + residual identity + W hints)

plan ingestion:
  PlanGeneration -> PlanIngress -> spatial staged queues
                               -> TemporalHintGraph
                               -> predicted planning-start states

execution tick:
  live state + staged fronts + delay + temporal hints
       -> official-parity certificate -> GO/STOP only
       -> next observed state -> queue/throughput ledgers
```

The detailed APIs and algorithms are frozen in the component contract. The
fixture, arm, resource, and score definitions are frozen in the measurement
registry.

## 7. Canonical data ownership

`MapArtifacts` contains compact topology, oriented adjacency, components,
width/door/corridor metadata, regions/portals, landmarks, static lane candidates,
optional Atlas-format baked guidance, and artifact checksums.

`LiveSnapshot` references those artifacts and owns only dynamic O(robots +
revealed errands) state: actual/predicted states, delay, tasks, assignments,
residual identity, route cursor, temporal-hint version, tick, `d`, and deadline.

Typed IDs and units separate cells, states, robots, tasks, regions, portals,
generations, routes, visits, bytes, work, actions, ticks, robot-ticks, and tasks.

## 8. Implementation DAG

Each node is one mechanism and one gate. No node begins before dependencies and
measurement rows are committed. Glue uses compile/lint/smoke; algorithms and
2026 invariants use RED -> GREEN.

Current commits are candidate implementations, not retroactive node closures:

| commit | candidate contribution | still required for node closure |
|---|---|---|
| `ce5803d` | generation-stamped route scratch and whole-fleet supply | F1 profile/byte/deadline remote gates |
| `eb14772` | cell-ranked causal claims, action derivation, move check, spin fixture | F2 explicit stacks and fixed-layer remote ratio |
| `da16ad9` | bounded small-map BFS and deadline-safe large-map bridge | topology-aware profile dispatch |
| `5896e69` | P11 A/B/C narrative and coupled depth/order screen | G0 raw evidence freeze and G1 registered replay |

A commit message, README, local task count, or CPU speedup cannot close a node.

### G0: Truth, shell, and P11 evidence

| node | deliverable | exit |
|---|---|---|
| G0a | raw P11 evidence freeze | logs/CSVs, stats, exact commands, binary/HEAD, manifest, and hashes reproduce every row |
| G0b | real Atlas harness arm | paired runner accepts and proves engagement |
| G0c | Atlas-only deletion profile | build graph has no legacy implementation source |
| G0d | immutable map + shared live snapshot | zero repeated map/task-chain copies; one snapshot/window |
| G0e | production typed ledgers | closure; `late_windows` is a gate failure |
| G0f | persistent resolver/certificate scratch | zero hot allocation; all parity lenses pass |
| G0g | remote oracle counterexample | committed fixture and three-way classification |
| G0h | literal plan-ingress/tick replay | W order, commit cut, prediction, no reroute |
| G0i | development-only factorial arms | each component varies with other layers fixed |
| G0j | shell A/A overhead audit | decision/task identity and registered p99 bars |
| G0k | canonical instance resolver | missing key fails; both arms prove identical resolved provenance |

G0 is a stop condition and changes no scoring behavior. G0a freezes the raw P11
claim before its policy, defaults, or bars can change. A shell failing after
map-copy and scratch repair is simplified; planner budget is not enlarged to
hide it.

### G1: Coupled cadence depth and temporal order

| node | deliverable | exit |
|---|---|---|
| G1a | one `framework_window_actions` definition | exact 1/3/4/6/17 cases and downward overrides pass |
| G1b | temporal visits keyed by planner slot | no motion-index/W-slot drift; queue conservation closes |
| G1c | registered remote A/B/C replay | A=order-off/h2, B=order-on/h2, C=order-on/derived; both contrasts reported |
| G1d | map-profile pins | default-OFF four-point policy; deep-without-order unreachable in submission profiles |

G1 is one coupled ship policy. Temporal order may be task-null at depth two and
still be mandatory because it makes the deeper prefix executable. No report may
rename the bundle as a standalone TPG gain.

### M0: Exclusive 2x headroom ledger

M0 implements the seven exclusive classes in section 2.5 at task, planning-
window, action, and observed robot-tick boundaries. It distinguishes published,
staged, completed, superseded, order-cut, externally delayed, and taskless
robots. Exit requires exact closure under shallow and deep policies plus bounded
A/A-identical overhead on every registered class.

M0 decides which later node is worth opening. A node without a dominant measured
loss class and a quantitative task-causal hypothesis remains closed.

### L0: Common cross-controller ledger validity

L0 is the next stop gate and changes no scoring behavior. Its input is simulator
output, assignment history, actual paths/actions, counters, delays, and
`numTaskFinished`; it may not consume Atlas-only self-reported loss labels when
classifying `dp_fork`.

| node | deliverable | exit |
|---|---|---|
| L0a | initial assignment timeline contract | out-of-range first stamp is normalized to tick 0; valid later stamps remain ordered; regression fixture covers unequal reassignment counts |
| L0b | independent class verifiers | idle, delay, FW, rotation, active wait, and total each match a separate reconstruction within registered integer/rounding tolerance |
| L0c | common six-map cohort | same instance/hash/ticks/delay seed/binary provenance for Atlas and `dp_fork`; eight paired seeds for effect-level comparisons |
| L0d | observer-effect arm | trace OFF/ON task delta and wall time remain inside the key-local A/A floor |
| L0e | immutable evidence bundle | raw run JSON/logs, manifest, hashes, exact command, parser version, and re-derived verdict survive a clean checkout |

Every row must satisfy:

```text
robot_count * makespan
    = fw_go + rotation + exogenous_delay + active_wait + idle_unassigned
```

The ledger rejects negative intervals, timestamps outside the episode except
the explicitly normalized first stamp, overlapping classes, unknown residue,
missing agents, path replay mismatches, or a task count not read directly from
the simulator. Matching one class does not validate the other classes. If L0
disagrees with M0, both conclusions are suspended until the mismatch is
explained; the campaign may not choose whichever instrument favors a mechanism.

#### L0b: M0 coarse projection reconciliation

The node is NOT "independent verifiers for every M0 class", and calling it that
was an overclaim. The run JSON can reconstruct FIVE COARSE PROJECTIONS -- forward,
rotation, exogenous delay, waiting-with-a-task, waiting-without-one -- and no
more. `starved`, `contended`, `no_route`, `stopped_order` and `stopped_cert` are
distinguished by the PLANNER's own verdict, which the JSON never records. They
can be reconciled only as a SUM, and any claim to have validated them
individually from a run JSON is false.

| node | deliverable | exit |
|---|---|---|
| L0b-2a | receipts and integers | M0 prints `<class>_n` for all ten classes and `sum(<class>_n) == ticks`; the existing `%.4f` shares are byte-unchanged; `[PROV]` carries `json_sha` (the SHA-256 of the output JSON, re-hashed from disk by the reader) and `bin_sha` taken BEFORE the run and again after, required equal |
| L0b-2b | the reconciliation | the first same-run maze/room pass correctly REFUSED on count mismatch, but its exit-hook FINAL is now known to lack a safe lifecycle boundary. The next admissible pass retains zero tolerance on `total`, `fw_go`, `rotation`, `delay`, and non-delay wait and additionally requires writer quiescence plus one immutable snapshot; missing/duplicated FINAL, identity failure, or live counter reads REFUSE |
| L0b-3a | protected-path/action reconciliation (`2be799f`) | `plannerPaths` and `actualPaths` agree on all 570,000 inspected robot-ticks; resolver demotion is zero; the registered demotion hypothesis is refuted rather than rewritten |
| L0b-3a.1 | delay-edge decomposition (`0879642`) | exclude delayed-before ticks from committed STOP; count delay starts separately; the diagnostic final-delay identity closes exactly but is not promoted past the unsafe FINAL boundary; retain the unexplained queue-dependent residual instead of absorbing it into a story |
| L0b-3b | aggregate A-lite cross-tab | **BLOCKED.** It may start only after a race-free observation/final boundary exists. The arm is default-OFF and aggregate-only; it retains `go`, `queue_empty`, `committed`, internal front, protected front, and delay-before, then compares the next protected observation. It must not alter classification, `fleet->tick`, M0, commands, or published actions |

A COUNT MAY NOT BE RECONSTRUCTED FROM A SHARE. M0 prints `actionable_share`,
which is `count / (total - delayed)` at four decimal places; the common ledger's
denominator is `agents * ticks`. The one time the two were compared, `delay`
"matched to 0.01pt" -- and it matched because delay is 1.5% of the episode, not
because the quantities were the same. Recovering an integer from a rounded ratio
is the divide-two-averages error section 13 of `RULES.md` already forbids.

TWO FILES ON A COMMAND LINE ARE NOT A RUN. A shared filename stem proves nothing,
and this repository has already reported a regression that was really a comparison
between two different instances. `json_sha` proves the JSON the reader opened is
the JSON that binary wrote. `bin_sha` before AND after proves the binary did not
change under the run: two sessions share this repository and its remote and there
is no lock, so a concurrent build landing mid-episode would hand its second half
to another tree's code, and a single after-the-fact hash would name that code as
the author of the whole row.

#### Current L0 stop: no safe writer-to-reader boundary

The first same-run reconciliation did what it was designed to do and refused:

```text
             maze       room
total          +0          +0
fw_go         +50       +1524
rotation       +8        +759
delay           0         -28
non_delay_wait -58      -2255
```

L0b-3a and L0b-3a.1 explain part, but not all, of that mismatch. After correcting
the missing delayed-before term, the registered attribution is:

```text
maze: stop F=30, R/C=0; delay_start F=13, R+C=7;
      queue_unknown F=7, R/C=1
room: stop F=478, R/C=0; delay_start F=701, R+C=491;
      queue_unknown F=345, R/C=268
```

The room `delay=-28` identity also closes: 28 robots are delayed at the final
tick. `queue_unknown` is deliberately unresolved because the run JSON does not
contain `go` or `queue_empty`. L0b-3b is the registered instrument for that
question, but it cannot be called evidence while its source counters are read
across unsynchronised threads.

The required order is fixed:

1. write a RED integration test that stops between scheduler completion and
   planner start and proves the current exit hook can observe a hybrid window;
2. framework owner establishes a bounded quiesce/join after `simulate()` and
   before any final record; if the join is unavailable, emit no final record;
3. define counter ownership and publish one immutable snapshot after writers
   stop; live planner-thread reads of main/executor-owned M0 counters are not an
   evidence path;
4. re-run L0b-2b on maze and room from the same log/JSON pair;
5. only after steps 1-4 close, run L0b-3b A-lite and then the six-map L0 cohort.

The reverted `std::timed_mutex` is not an allowed shortcut. Scheduler and
planner are separate entry calls, so independently scoped locks leave a gap in
which an exit hook can combine schedule window N+1 with planner window N. Its
test never entered that gap. The protected lifecycle change requires a separate
owner action; this documentation node authorizes no implementation.

#### Delay-exit candidate: registered and frozen, no node number assigned

At a delay-ending tick, Atlas reads the previous synchronized delay flag and
issues W: maze 38/38 and room 4,441/4,441 delay-end ticks were waits. On the same
fulfilment instance and seed, `dp_fork` moved on 19,448/22,380 (86.9%) such
ticks, while Atlas moved on 0/22,380. The exposed Atlas volume is 22,380
robot-ticks, 0.30% of that episode.

This is not yet a pure bug fix. At command time the executor does not know that
the protected delay will end, and optimistic GO can alter vacate assumptions,
certificate decisions, and resolver behavior. The candidate therefore remains
FROZEN until L0 closes. It intentionally has no node number because `D0` is
already the P4d owner-decision node. If opened later it is one default-OFF mechanism with its own
RED contracts and eight-seed same-binary ABBA; no task uplift is inferred from
the exposed tick count.

#### Pre-registered mismatch candidates, written down BEFORE the reconciler exists

These are the disagreements the reconciliation is EXPECTED to surface. Registering
them first is what stops the result from being explained after the fact, in
whichever direction happens to be convenient.

| # | candidate | mechanism | disposition if it fires |
|---|---|---|---|
| 1 | **A committed robot that was STOPPED is booked as MOVING** | `framework_bridge_entry.cpp` computes `moving = committed \|\| (go && !queue_empty)` -- the `committed` disjunct ignores `go`. `src/Simulator.cpp:403-406` records `Action::W` for a STOP whatever the robot was mid-way through, and `RULES.md` section 5 says a STOP leaves the counter unchanged. M0 therefore books a robot that made no progress as `productive` or `turning`. | **M0 CLASSIFICATION BUG. Stop.** The JSON is not the suspect. Measured, from the committed run JSONs, before any reconciler existed: Atlas `fulfill` 16,241 robot-ticks (0.22%), `room` 0.37%, `maze` 0.04% -- and `dp_fork` **0.00%**. The incumbent's executor never STOPs a committed robot; Atlas's does. |
| 2 | **A staged W is booked as a ROTATION** | when the queue front is a wait, `moving` is true (`go && !queue_empty`) and the action read is `Act::W`, so `tf.forward` is false and `classify()` returns `kTurning`. `staged_queue.h` stages W explicitly ("a staged W is consumed by exactly one actual wait tick"), so the front can be one. | **M0 classification bug. Stop.** Magnitude unknown -- it is not visible in the run JSON, which is why the reconciler is what has to find it. |
| 3 | **`idle` / `active_wait` disagree** | M0's `disposition` is decided ONCE PER PLANNING WINDOW and read on every tick of that window; the common ledger cuts ownership at the task's COMPLETION TICK. A robot that finishes mid-window is idle to the ledger and still-assigned to M0. | **EXPECTED. Diagnostic, not a gate.** A zero-tolerance comparison here is designed to fail and would prove nothing about either instrument. |

Candidates 1 and 2 are defects in the instrument that reports the largest loss
class in this campaign. Neither changes a published action, and neither may be
fixed inside the reconciliation node: the reconciler's job is to find them, and a
node that finds a bug and fixes it in the same change cannot show that it found it.

### R0: Rotation semantics, globally closed; optional orz verdict

R0 was opened against the measured fulfilment excess of 4.8 rotation robot-
tick points. Commit `3673d2d` repairs the own-cell exemption that made the old
positive cost choose W over a goal-decreasing turn. The committed
`evidence/turn_cost/VERDICT.md` screen then exposes the integer mechanism's
structural limit:

- cost 0: forward only breaks equal-distance ties;
- cost 1: a side cell must be two distance units better than forward;
- cost >=2: the best possible side cell can only tie forward, so forward wins
  and the robot never turns.

The six-map fixed screen at cost 1 is mixed (fulfilment -2%, room -7%, orz
+8.6%, iron +1.3%); cost >=2 freezes the fleet. Those are single-seed screens,
not effect verdicts, and the evidence directory has no raw self-verifying ABBA
bundle. They nevertheless close turn cost as a **global parity or 2x lever**:
there is no finer integer policy to search, the motivating fulfilment direction
is negative, and its prior ceiling was only 4.8 robot-tick points.

The only surviving thread is R0e: cost 1 versus 0 on orz, after L0/W0, as one
default-OFF per-map arm. It may not become a global policy or reopen costs >=2.

| node | deliverable | exit |
|---|---|---|
| R0a | independent semantics regression | demonstrate RED on parent `8e2248b`, GREEN on `3673d2d`; forward/side/own ordering and OFF-byte identity |
| R0b | causal engagement counters | candidate comparisons changed, straight cells chosen, turns avoided, own-cell waits introduced, and resulting staged/observed actions |
| R0c | structural value-space proof | cost 0/1/>=2 behavior pinned; no broader integer sweep |
| R0e | optional orz T2 verdict | cost 0 versus 1 only; positive task CI and sign gate; rotation down; `fw_go` up; active wait/FW-task/errors/deadlines non-regressing |

The own cell cannot become cheaper than a goal-decreasing turn. R0e is KILL if
it reduces rotations by replacing them with W, increases `active_wait`, raises
`no_route`/certificate/order stops, worsens FW-ticks/task beyond its floor, or
fails a positive task CI. Even an orz WIN receives no global or 2x credit.

### W0/W1: Active-wait ownership before mechanism choice

W0 classifies the largest fulfilment gap using the same execution-boundary
facts for both controllers. Each active-wait robot-tick receives exactly one
root cause after committed-action handling:

```text
queue_empty_publication
queue_nonempty_order_stop
queue_nonempty_certificate_stop
occupied_root_moved
occupied_root_stalled
missing_route_or_potential
at_errand_service
unknown
```

`unknown` must be zero. Chain waits are charged to the root, not duplicated at
every dependent robot. Every bucket reports both observation and recoverability:
whether the exact staged front would have received GO under the real certificate
and order if only the named cause were removed. Raw wait volume is not booked as
headroom.

W1 opens exactly one factorial mechanism from the closed W0 ledger:

| W0 owner | eligible W1 arm | forbidden shortcut |
|---|---|---|
| queue-empty publication | reproduce or supersede the historical M0-starve +7.6% ceiling with race-free common evidence before selecting supply retention | retaining every legal suffix, counting `order_cut` as headroom, or treating the suspended ceiling as an active gate |
| order stop | one recorded-plan temporal-order policy | rebuilding claims each window or changing spatial cells in executor |
| certificate stop | one fixed-plan safety scheduling policy with geometric parity | weakening certification or treating rejected GO as executable |
| occupied/contended root | separate route-shape, assignment-demand, and fleet-admission arms | bundling all three and attributing the result to routing |
| missing route/potential | one route-supply backend with coverage/work/byte gate | executor reroute or stale-guide reuse |
| at-errand service | framework/task-service accounting only | classifying legitimate service as planner starvation |

W1 advances only if the named root-cause share falls, no other loss class rises
by an offsetting amount, the task CI is positive, and all common-ledger and
deadline equations close. If no bucket has at least the pre-registered
recoverable task-equivalent headroom, no W1 code is written.

### F1: Scalable route supply

| node | deliverable | exit |
|---|---|---|
| F1a | compact topology + reusable scratch | no per-query map allocation |
| F1b | small exact cell potential + oriented route backend | exact tiny parity, strict progress, byte proof |
| F1c | medium landmarks + bounded potential/route LRU | coherent ranks, admissible bounds, memory closure |
| F1d | hierarchical portal potential + route backend | bounded large-map rank and route reconstruction |
| F1e | deadline/work-aware profile dispatch | no hard-coded map threshold; no mixed-scale candidate rank |
| F1f | sequential batch dispatch | all profiles supply legal routes |

F1 measures route coverage, latency, bytes, and deadlines on recorded requests.
It has no task-ratio or all-W exit because joint/scheduler layers are not yet
accepted under their own fixed-layer gates.
Parallel field supply begins only after P0 fixes its deterministic contract.

`CellPotentialService` and oriented `DistanceService` are distinct contracts.
The former ranks causalPIBT cell claims; the latter reconstructs legal
FW/CR/CCR suffixes. Every potential query receives the one absolute window
deadline and a typed work budget. Checks occur before field allocation and
inside expansion loops. `Unknown` is legal only as an explicit whole-robot
profile result: all five candidates then use the same registered lower-bound
backend. Per-candidate mixing of exact distance and a bound is forbidden.

The `da16ad9` Manhattan switch is only a fail-closed bridge. F1d replaces it
with topology-aware portal/landmark potential and route reconstruction before
any large-map parity claim.

### F2: Joint planner and action compiler

| node | deliverable | exit |
|---|---|---|
| F2a | five-cell candidate rank + causal target claim | cell-distance parity; forward-first stable tie |
| F2b | persistent reservation arena + explicit-stack inheritance | reference fail semantics, touched reset, work bounds |
| F2c | claimed-cell action compiler | own/W, ahead/FW, side/CR-CCR, 180-degree policy |
| F2d | root-origin veto + explicit-stack forward-vacate check | cycle/push fixtures and legal simultaneous fronts |
| F2e | sequential resource components | certified stable merge |
| F2f | per-robot horizon + commit cut | queue coverage without stale overcommit |
| F2g | certificate-integrated publication | zero invalid published prefixes |

Planner gates fix scheduler and executor for both arms. Dense small-map ratios
are measured here. Large-map F2 uses recorded assignments and route-to-first-
progress, not tasks from the still-old scheduler. The refuted orientation-native
ranker is sealed unless new evidence explicitly reopens it.

F2a ranks cells by `h(cell, goal)` only. Forward preference precedes a
counter-based deterministic tie stream keyed by robot, step, and cell. The
selected cell is reserved even when this row emits only a turn. F2d is the
planner's dependency boundary: a forward action survives only when its current
target occupant has a valid forward-vacate chain. An occupied-goal ring with no
vacancy is reported as an unsolved/no-vacancy state; rotations in place cannot
manufacture liveness. The executor may delay this published spatial solution,
but it may not invent a different solution.

F2b preserves the reference failure rule exactly: when an inherited robot
cannot vacate, that robot claims its own cell and remains decided; the requesting
robot releases only its own failed candidate and tries the next one. A generic
full descendant rollback is a different algorithm and requires its own node.
Reservation/occupancy/visited storage is generation-stamped and reused, with
reset cost proportional to touched cells/robots rather than map area.

### S0: Sparse scheduler

| node | deliverable | exit |
|---|---|---|
| S0a | region/portal CandidateIndex | bounded graph and recall audit |
| S0b | cheap ordered-chain cost | exhaustive tiny parity without dense routing |
| S0c | complete anytime sparse matcher | legal vector at every cut |
| S0d | parallel selected-edge exact refinement | T=1/T=N identity, task noninferior, bounded p99 |
| S0e | transactional unopened-task reassignment | atomic release/claim, opened-race fail-closed, suffix identity preserved, registered remote win | **MEASURED. Implementation CLOSED; effect on `maze` ENGAGED NULL -> map-class KILL, default-OFF; `maze_hi` BLOCKED (protected `bench.sh` has no such problem name); four-point (b)(c) OWNER ACTION. Evidence: `atlas/plans/evidence/s0e_reassignment/` (11 gates re-derived from 32 raw arm logs).** |

S0a-S0d keep planner and executor fixed. S0e is intentionally cross-boundary:
changing a tentative owner changes both robots' task-specific unstarted spatial
suffixes, so scheduler publication, planner generation identity, and executor
ingress must share one generation and an execution barrier. Matcher escalation
beyond the simplest recall-correct form requires measured regret and a task-
causal hypothesis.

#### S0e: transactional unopened-task reassignment

The incumbent custom scheduler already runs a bounded lag-triggered reassignment
pass by default on map classes routed through that scheduler, including the
current maze policy, unless its explicit reassignment gate is disabled. This
means incumbent maze scores are produced with the mechanism engaged. It does
not prove the mechanism's marginal contribution to any reported score; only a
same-binary OFF/ON ablation can make that claim. Map classes delegated to a
different scheduler path are not evidence for this mechanism.

Atlas does not currently ship the equivalent behavior. Its ownership ledger,
greedy candidate generation, and legality unit test understand tentative
unopened ownership, but production `SchedulePatch` accepts only previously
unassigned slots and rejects a proposed change to an existing tentative owner.
S0e closes that publication gap; it is not complete when only the scheduler's
private proposal vector changes.

S0e publishes a new immutable `UnopenedReassignmentTransaction` containing the
expected assignment generation, every source release, every destination claim,
the affected task snapshots, and the source residual/plan identities. The live
bridge validates the transaction against one fresh snapshot and applies it to a
local whole-fleet vector. Every task must still have `idx_next_loc == 0`, every
source and destination slot must still equal its expected value, the resulting
vector must be duplicate-free and legal, and all affected unstarted suffixes
must be replaceable as one new plan generation. Validation failure preserves
the entire old accepted generation; per-entry or partial publication is
forbidden.

An already-started `FW/CR/CCR` remains committed. Reassignment may replace only
the unstarted task-specific suffix after that action, using its predicted end
state as the new planning start. If Atlas cannot prove safe suffix and temporal-
claim replacement for every affected robot, the transaction is rejected. The
executor never chooses the new destination and therefore never becomes a
rerouting planner.

The framework applies an accepted schedule immediately before attempting plan
ingress. Therefore atomicity means that no stale spatial work may escape between
those two boundaries; it does not assume they are one protected callback. Once
an affected robot observes a newer assignment generation than its staged plan,
the executor preserves any committed front and issues STOP at the first
unstarted boundary until a matching `PlanGeneration` is ingested. Ingress
timeout retains that barrier and must never resume the released task's suffix.

The policy is default-OFF, four-point wired, and pinned only on a registered map
class. It requires a registered improvement hysteresis and cooldown; global
every-window stealing is a separate mechanism. Before any effect run, the
measurement registry must name the exact canonical instance from
`atlas/tools/instances.tsv`, ticks, paired seeds, arm banners, and noise floor.
The existing `maze` and `maze_hi` fixtures are eligible; an informal `maze-B`
label is not evidence until its exact artifact and provenance are registered.
Exit requires RED/GREEN release-claim, swap/cycle, opened-race, stale-generation,
committed-action, ingress-timeout barrier, and fail-closed bridge tests, followed
by remote same-binary ABBA. Schedule/planner errors, identity violations,
deadline violations, stale-suffix execution, or a non-closing ledger invalidate
the run. Primary effect metrics are completed tasks and realized time to first
errand, not proposal count or predicted ETA.

### P0: Deterministic parallel substrate

P0 moves before priced guidance because large full-path price updates are not a
viable single-thread precursor. It supplies one persistent affinity-aware worker
pool, immutable per-window snapshots, per-worker scratch, counter-based random
streams, stable batch IDs, and a reserved CPU share for framework/executor work.

Fixed-work T=1 and T=N must be byte-identical. Wall-time mode may accept more
work only as the stable prefix of completed batch IDs. Pool creation in a
planning window, unordered concurrent insertion, shared mutable caches, and
shared RNG are forbidden.

Measured route supply improved from 11.5s to 1.9s at T=8 with byte-identical
output, while warehouse flow won only with period=8, T=8, and deadline control.
Those facts justify P0's position, not a task claim. CPU utilization is never an
exit by itself.

### P1: Persistent `RouteStore`

**STATUS: STRUCTURAL RESULT PRESERVED; M0-DEPENDENT KILL SUSPENDED.** Default-OFF,
never built. Four exact-field maps structurally have no per-robot route-search
currency, independent of M0. The recoverability ceiling on the other maps and
the resulting portfolio KILL were derived from live heartbeat counters and are
not active gates until lifecycle repair plus L0 same-run replay reproduces them.
The historical evidence remains self-verifying as a record of the old run, six
raw remote logs:
`atlas/plans/evidence/m0cut_v2/` (`bash verify.sh`).

**The v1 gate is RETRACTED and was retracted before this verdict was measured.** It counted cut
ROBOT-WINDOWS against an `order_cut` denominated in MOTIONS and closed to 52.5-73.5%; it booked a
chain at its DIRECT blocker instead of its ROOT; `had_supply` was true for one motion of any kind,
so a robot with no errand and a robot merely turning were the same thing to it; it classified BEFORE
the committed floor; and it called CONTENDED unrecoverable, which mistook mutual exclusion (which P1
cannot fix) for re-search (which is all P1 ever was).

**The historical M0-cut v2 bundle reported `eq3=1 residue=0 unknown=0` on all
six maps**, in MOTIONS, after the committed floor, every chain booked at its
ROOT. Those exact cumulative counts are suspended pending race-free replay; the
table is retained verbatim for traceability, not promoted as current evidence.

| map | order_cut | OVERSUP | CONTEND | NOSUPPLY | TURNROOT | HELDROOT | retainable |
|---|---|---|---|---|---|---|---|
| fulfill | 529,474 | 33.6% | 58.9% | 5.5% | 1.7% | 0.3% | 100% |
| random | 76,217 | 42.1% | 51.5% | 4.9% | 0.9% | 0.5% | 100% |
| maze | 6,165 | 55.6% | 41.2% | 1.6% | 0.6% | 0.9% | 100% |
| room | 33,923 | 34.4% | 51.0% | 10.7% | 2.2% | 1.7% | 100% |
| orz | 618,116 | 40.7% | 53.0% | 3.4% | 2.5% | 0.4% | 100% |
| ironmini | 335,958 | 96.3% | 3.5% | 0.2% | 0.0% | 0.0% | 100% |

* **OVERSUPPLY (34-96%) was never headroom.** Nothing blocked those motions: the queue was longer
  than the window can run, and they are cut precisely so they are not staged, stalled 24 ticks, and
  destroyed. It is the majority of `order_cut` -- which is why "order_cut is 19-41% of everything
  published" always sounded like an opportunity and never behaved like one.
* **CONTENDED (41-59%) is the largest bucket about robots at all, and its ROOT MOVED.** A third
  robot held a prior claim on the cell. That is a capacity limit of a shared cell.
* **Everything a route or plan mechanism could attack** -- NOSUPPLY + TURNROOT + HELDROOT -- is
  **0.3% to 14.4%** of the cut, and under 8% on four of six maps.

**AXIS 2 -- and this is what the v1 gate never measured.** Every cut motion is still a legal walk
next window (**retainable = 100%, everywhere**), so legality is not the constraint and "the suffix is
still valid" proves nothing on its own. What P1 saves is the SEARCH, so the search was priced:

* **On four of six maps there is no per-robot route search at all.** The route/guide layer is gated
  on `guide_everywhere || !goal_distance_.exact()` (controller_runtime.cpp:933): below the large-map
  switch PIBT ranks straight off the exact field. P1's currency there is zero STRUCTURALLY, not
  cheaply -- and `verify.sh` asserts those four zeros against the engagement of the two non-zeros,
  because a 0.00% from a probe that never ran is not a null. (The first cut of this measurement
  reported exactly that, from a branch the planner does not take when PIBT is on.)
* **On orz / ironmini the ceiling is 21% / 23%** of route-search time (19.4s of 90.4s; 26.3s of
  113.4s, cumulative over 3000 ticks) -- and it is not collectable. Those searches fire either
  because the ERRAND CHANGED (a retained suffix is worthless when the robot is sent elsewhere) or
  from the rotating refresh loop, and skipping THAT is an experiment already run and already
  refuted: **random 944 -> 564**, "a stale guide is worse than no guide"
  (controller_runtime.cpp:940). P1 is that experiment wearing the name of a cache.

**P1 may not be opened merely because `order_cut` is large or a suffix is still
legal.** The structural zero on four exact-field maps remains binding. On the
other maps, selection waits for a race-free common ledger that reproduces or
supersedes NOSUPPLY and the refresh ceiling; the suspended historical bar cannot
kill or nominate a new mechanism by itself.

**~~THE LEDGER NOMINATES THE NEXT NODE: route-shape.~~ RETRACTED.** I wrote that CONTENDED dominates
five of six maps, that route-shape is therefore "the only lever that reduces how many robots want
that cell", and that the joint planner is not nominated. Three errors:

1. **CONTENDED is an OBSERVATION OF SATURATION, not a recoverable headroom.** Its size says the
   cells are full. It does not say which mechanism empties them.
2. **Route-shape is not the only lever that reduces cell demand.** Scheduler assignment and FLEET
   CAP reduce it too -- and on the two maps where atlas loses worst, the incumbent's lever is the
   cap: it runs **100 of room's 150 robots** (`map_config.h:404`) and **1200 of orz's 3600** with a
   guide admission policy (`map_config.h:437`). Those must be isolated and measured BEFORE a route
   mechanism is credited with their effect.
3. **The maps do not lose for the same reason, so a single global nomination is invalid.** The old
   six-row `active W`/FW-task table mixed instrument semantics and is screening-only. The corrected
   common ledger currently proves only this fulfilment row:

| map | tasks Atlas/`dp_fork` | active wait Atlas/`dp_fork` | FW ticks/task Atlas/`dp_fork` | controlling diagnosis |
|---|---|---|---|---|
| fulfilment | 2993/5017 = **0.60x** | 38.0% / 16.6% | 1129.0 / 1061.3 | **active wait + rotation; scheduler idle is equal** |
| other five | checkpoint ratios only | **L0 pending** | **L0 pending** | no cross-arm owner selected yet |

On fulfilment Atlas walks only 6% more FW ticks per task but spends 21.4 more robot-tick points in
active wait and 4.8 more in rotation. Route length, scheduler idle, or a raw `order_cut` count may
not be used to nominate the next mechanism against this evidence.

**The order in which remaining nodes may be opened is now the section 0.1 order:** L0 common-ledger
validation -> D0 owner decision -> R0 bounded rotation probe -> W0 common wait-cause ledger -> one
W1 owner. Room fleet cap, orz admission, route shape, assignment demand, and executor timing remain
candidate factorial arms, not conclusions. Iron-mini remains an A/A/control class until L0 says
otherwise.

Were P1 ever built, it would store source snapshot, assignment and residual identity, oriented
suffix,
resource sequence, cursor, price version, invalidation reason, age, and repair
count. Planning cadence alone does not invalidate it. Task transition, observed
spatial deviation, policy-version change, or bounded age invalidates only the
affected segment.

The route ledger must close:

```text
required = reused + built + repaired + unreachable + deadline_cut + missing
```

The exit also requires accepted route writeback to survive plan ingress and at
least two planning windows when no causal invalidation occurs.

### P2: Parallel route, field, and repair supply

| node | deliverable | exit |
|---|---|---|
| P2a | parallel potential/field builds | T=1/T=N identity and lower wall time |
| P2b | parallel route batches | same stable route prefix; higher deadline-clean coverage |
| P2c | parallel invalid-segment repair | unaffected suffixes survive deterministic merge |
| P2d | bounded work allocator | saved wall time buys accepted routes/actions and tasks |

The known 6.1x route-supply wall speedup ships only when the additional accepted
supply reaches staged execution and yields a positive task CI. A faster batch
with the same task count is infrastructure, not a score lever.

### P3: Full-path traffic pricing

**STATUS: CLOSED for the exact-field distance-price regime.** The calibrated A/A floor, compute-
only shadow, zero-price swap, engaged head-on arm, and crowd arm are filed in
`evidence/p3_field_price/`. Epoch/prewarm/swap overhead is equivalent within the floor; head-on
price is an engaged NULL; raw volume/crowd price is HARM and may not be reopened by retuning its
clamp. Orz and iron are structural no-ops for this implementation (`price_eligible=0`), so a future
portal-resource price is a separate P3f node and opens only if W0 independently nominates that
resource owner.

| node | deliverable | exit |
|---|---|---|
| P3a | observed executed-resource ledger | intended/staged/commanded/observed split |
| P3b | immutable `EdgePriceSnapshot` | workers cannot mutate prices or global flow |
| P3c | deterministic `FlowReducer` | reproducible edge deltas at T=N |
| P3d | bounded sequential price update | versioned prices and deadline-clean cadence |
| P3e | full-path open-map reroute | positive per-map task CI, not step-level stopping |
| P3f | portal-resource price | positive hierarchical-map task CI |

The price layer is not a port of a mutable TrajLNS/FW monolith. Each worker
solves a full route against one immutable price snapshot and returns an immutable
edge-use delta. Results merge by `(batch_id, agent_id, route_id)`, flow reduces
deterministically, and only the bounded price update is sequential. Published
routes carry the price version and residual identity.

A full stale-price fleet sweep is a different algorithm from measured
Gauss-Seidel updates and has regressed. P3 does not restart with new block sizes,
cadences, clamps, or threads after an engaged NULL. Historical random +24% and
warehouse +22.2% are priors from another stack, not Atlas exits or reopening
evidence.

### P4: Map-profile guidance portfolio

| node | deliverable | exit |
|---|---|---|
| P4a-fulfil | alternating corridor lane cost | **CLOSED:** `lane_alt=1`, `lane_cells>0`, connectivity/fairness proof, positive fulfilment arm |
| P4a-other | no-fallback engagement audit | **CLOSED:** explicit no-op; Robbins fallback is KILL |
| P4b | Atlas static/global guidance artifact | **UNOPENED:** W0 must nominate route shape before artifact work; checksum/pin and positive task CI required |
| P4c | multi-step cell-claim retention | **KILL:** all six maps harmed; cannot reopen as local repair |
| P4d | errand-age priority | **OWNER DECISION:** five WIN, five NULL, no HARM; proposed pin predicate refuted |
| P4e | degree-1 dead-end bump | **KILL:** structurally irrelevant/no-op on the registered portfolio |
| P4f | profile composition | unopened until two independently positive constituents exist; must beat each constituent |

Profiles are initially disjoint: dense fields+lanes, open fields+flow/static
guidance, hierarchical portal+portal price, and a separately pinned industrial
profile. Composition is a new node, never an implicit flag combination.

`MapConfig::GuidanceMode::kLocal` is not a planner mechanism: the live tree has
no production consumer. It receives no node until a RED integration test proves
a real route-cost consumer. Existing `LocalPhi` is a soft time-reservation
update, not synonymous with local guidance. Its shared Gauss-Seidel state is not
made parallel by adding threads; a future form needs an immutable snapshot,
independent proposals, deterministic reduction, and its own M0 headroom.

### A0 evidence: what the online search axis is not

These were measured and are CLOSED. They are recorded so the plan cannot quietly re-open
them under a new name:

| mechanism | truly parallel | measured | verdict |
|---|---|---|---|
| cooperative LNS | 24 threads | path cost -41%, tasks +1.07% (ns) | KILL |
| parallel diverse restart | verified engaged | -2.70% under FW replacement, 8/8 losses | KILL |
| realized-domain SA | serial chain | maze ~-1%, CI straddles | KILL |
| remote SA, random | serial chain | +0.36%, not significant | KILL |
| offline CMA/GGO | parallel fitness | random +1.6..3.7%, maze -6..-10% | auxiliary only |
| parallel route supply | 8 threads | 6.1x wall, byte-identical | ADOPT |
| amortised full-path flow | 8 threads | random +24%, warehouse +22% | ADOPT |

A single Metropolis chain has state-dependent acceptance and is sequential.
Independent chains can run in parallel, but selecting among them is best-of-K;
the measured candidate pool already hit that selection ceiling. Parallelism does
not repair an objective that is weakly related to completed tasks.

### O0: Offline static-artifact optimization

Offline CMA/SA is a separate, valid shape because fitness jobs can run
independently and the output is a persistent map artifact rather than an online
timing decision. The artifact is Atlas-owned, schema/checksum validated,
default-OFF, and per-map pinned. Old results were low-single-digit on random and
negative on maze, so O0 has no assumed 2x credit. It closes only with a positive
remote task CI against the identical Atlas stack without the artifact.

### A0: Optional online search or annealing

P11 permits only a cheap correlation probe on the Atlas deep-prefix stack. It
does not reopen the reference controller's null SA result, because that planner
already had a deep horizon and temporal ordering. No online engine is built
unless recorded windows satisfy every precondition:

```text
distinct executed prefixes                         > 1
within-window realized task/first-progress variance > 0
corr(candidate_score, realized outcome)             > 0.40
oracle best-of-K realized uplift                     >= 10%
accepted route/action writeback reaching staging    >= 80%
survival without causal invalidation                 >= 2 windows
```

An opened A0 node generates independent candidates from immutable P0 snapshots
and chooses via deterministic reduction. It does not port a mutable FW or
TrajLNS monolith. Failure of any probe keeps A0 sealed. Passing the probe only
permits implementation; shipping still requires a positive remote task CI.

### E0: Conditional executor work

M0 remeasures executor-eligible stopped staged fronts after P3/P4. No executor
throughput node opens below the registered headroom bar. An opened node tests
one temporal policy on identical recorded spatial plans and delays. The executor
may improve timing only; planner cycle resolution and alternate-cell routing
never move into E0.

### V1: Atlas portfolio win

V1 requires fixed-layer scheduler, planner, and executor superiority plus the
full registered remote stack. The lower 95% CI of the normalized Atlas-minus-
`dp_fork` portfolio must exceed zero with the exact sign gate, and no class may
regress beyond its registered floor. V1 permits the owner to consider Atlas as
the submission candidate; it is not a 2x claim.

### V2: Registered 2x portfolio and Atlas-only submission

V2 requires both conditions on T2 remote evidence:

- every registered map class has mean Atlas/`dp_fork` ratio at least 2.0 and no
  class CI crosses its pre-registered material 2x regression floor;
- the lower 95% CI of the fixed-weight portfolio `D2` is above zero and the
  exact sign test passes.

The final profile then passes deletion, provenance, memory, deadline, safety,
conservation, and remote-canary audits. A10G use remains optional and needs an
end-to-end task win after transfer, launch, and synchronization cost. T2 is a
development tier; V2 is the development result. Only official evaluation
establishes hidden-instance 2x or
first place.

## 9. Telemetry and tests

Production ledgers cover assignment tasks, route legs, plan actions/visits,
observed robot-ticks, and task-cycle latency with separate typed equations.
Always-on summaries are bounded; sampled trace is default-OFF and A/A identical.

Tests are required for orientation/actions, committed counters, geometric tubes,
distance admissibility/exactness, portal reconstruction, cache bytes, ownership,
sparse matching, explicit-stack requester release, commit cuts, W hints, executor no-
reroute, prediction, deterministic reduction, and all conservation equations.

The causal planner suite additionally pins five-cell candidate generation,
cell-only rank, forward-first tie behavior, claim retention while turning,
180-degree action derivation, root-origin cycle veto, forward-vacate recursion,
reference-equivalent failed-push retention, coherent whole-robot fallback, and
an honestly reported no-vacancy ring. `rotations_while_stuck` is a required
liveness signal.

Integration uses literal planner/ingress/executor boundaries and pristine
framework interfaces. End-to-end uses the protected simulator with staged
validation. Constraint and algorithm kernels target at least 80% line/branch
coverage; trivial adapters use compile/guard/smoke instead.

Reference-controller differential sources cannot live under `atlas/` because
the legacy-name scan covers all compilable Atlas files. Migration-only drivers
are quarantined outside Atlas, emit provenance-pinned goldens, and are sealed or
removed at V2.

## 10. Gates and stop rules

All fixtures, ticks, seeds, arm compositions, noise floors, ratios, memory
profiles, and the normalized portfolio formula are defined in the measurement
registry. A bar may change only before the governed run.

Stop or pivot when:

1. shell overhead fails after G0 repair;
2. a distance backend lacks a byte proof or large-map route supply;
3. F2 misses its dense bar after the registered cell-intent baseline;
4. scheduler recall is low before matcher escalation;
5. movement/resource metrics improve without tasks;
6. fixed-work parallel output differs;
7. CPU/GPU activity rises without end-to-end task gain;
8. any telemetry equation, identity, deadline, or safety gate fails;
9. a node depends on a protected/legacy production source;
10. a prior KILL is reopened without new regime-changing evidence;
11. one node needs multiple behavior gates instead of being split.

Any run with `busy_after_deadline>0`, `late_windows>0`, planner/executor timeout,
invalid schedule/plan, unresolved provenance, or non-closing conservation ledger
is `INVALID`. Its task count cannot support a win, regression, tuning choice, or
bar change. The pre-fix fulfilment 678 result is the canonical counterexample.

Executor headroom is remeasured after F2 and P4. Below the registry reopening
bar, executor work is limited to correctness, overhead, prediction, and
observability.

## 11. Ownership and parallel work

Module owners are map/artifact, distance, scheduler, planner, executor,
congestion/guide, runtime/parallel, telemetry/measurement, and integration.
Public interfaces are frozen before parallel work. Workers do not edit another
owner's interface, protected paths, root Makefile, harness, or semi-protected
build files.

Every gap-closing worker has an independent verifier that reruns RED/GREEN and
the node gate. A handoff records files, commands, four-point state, causal
counters, limitations, remote evidence still pending, and explicit-path commit.
Self-reported completion without verifier evidence is not done.

## 12. Activation and continuation order

The repository continuation HEAD is `526c171`; the last closed common-ledger
evidence baseline is `8e2248b`. The repaired turn-cost implementation and its
single-seed screen change no default and do not constitute a paired effect
verdict. This ordering supersedes any older node nomination elsewhere in the
document:

1. **L0 first.** Reproduce the corrected common ledger on all six registered
   maps and both controllers. Independently validate every class, the initial
   assignment timestamp, total robot ticks, observer effect, binary/instance
   provenance, and task count. A mismatch stops the campaign before a behavior
   change.
2. **D0 is owner-only.** Under the current no-global-default rule P4d remains
   DEFAULT-OFF. A DEFAULT-ON proposal first requires an explicit owner amendment
   to that rule, then a separate ship decision. Do not fit another pin predicate
   to the same held-out points. Missing `fulfill_hi` remains visible in either
   decision.
3. **W0 next.** Build the common active-wait cause and counterfactual ledger.
   Select one W1 owner by recoverable headroom, not by the largest raw counter.
   **REGISTERED BEFORE W0 (S2 result):** idle/`no_errand` is NOT recoverable
   headroom on this system. Filling every idle robot (fill-only, `skip_task_unavailable`
   935->0, `no_errand` -87.6%) moved zero classes and harmed two, because an idle
   robot adds no traffic and a filled one does. W0 must select on the CONGESTED
   hold, not the idle count: in the default maze arm the largest ACTIONABLE hold
   is `held_contended` (7.4%, and it rose to 8.1% when idle was filled), while
   `held_no_errand` (9.2%) is now measured recoverable-but-inert. A W1 owner
   chosen by raw idle/no_errand would repeat S2.
4. **W1 is exactly one mechanism.** Route shape, scheduler demand/fleet
   admission, and temporal executor policy are separate arms. Preserve spatial
   planner/executor boundaries and temporal claim identity.
5. **R0e is optional and orz-only.** Open cost 0 versus 1 only after L0/W0 still
   identifies orz rotation as material. Costs >=2 and a global turn-cost policy
   are closed.
6. **H1 remains sealed** until candidate score predicts realized outcome and
   accepted parallel work survives through staging. Unused milliseconds or
   busy cores are not advancement evidence.
7. Repeat `corrected ledger -> one default-OFF mechanism -> remote ABBA ->
   ledger` until V1. Freeze any Atlas-winning class as a control.
8. Open the post-parity V2 campaign only after V1. Matching `dp_fork` execution
   utilization cannot count as 2x headroom; V2 needs a measured reduction in
   realized task-cycle time beyond the incumbent.
9. Never reopen P1, P3 crowd price, P4c, P4e, Robbins lanes, stale guides,
   S2 fill-only (assignment-supply VOLUME), or prior SA/LNS axes without
   regime-changing evidence registered before code. Reducing idle by giving
   robots more/farther work is the route-supply-VOLUME law in another costume
   and is closed with a ceiling.

Parallel implementation is permitted only after a public immutable interface
and deterministic reduction are frozen. Independent field shards, candidate
evaluation, telemetry verification, and external fixtures may then run in
parallel, but no worker may edit another owner's interface or claim a task win
from CPU utilization. Online search, GPU, and parameter sweeps remain out of
order until H1's evidence gates pass.

## 13. Submission protection

The competition submission remains the current pinned `dp_fork` profile until
V1. Atlas activation is an owner-only decision after every component gate, the
positive normalized portfolio, true Atlas-only build, and remote canary. The 2x
campaign may continue from that Atlas candidate to V2 without weakening V1.

The development binary may contain registered comparison arms. The submission
binary contains no A/B wrapper, environment-selected controller, legacy source,
or fallback. Evaluation-restored files are harmless because they are excluded
from the build graph.

## 14. Definition of done

Correctness-complete, portfolio-winning, 2x-complete, and submission-ready are
separate. V1 requires:

- every accepted node has durable RED/GREEN and registered remote evidence;
- production scheduler/planner/executor/artifacts/runtime/telemetry are Atlas-
  owned and current slow kernels are absent from the main path;
- no map is systematically route-starved or all-W with reachable work;
- memory, deadline, identity, safety, and conservation gates close;
- deterministic parallel contracts hold;
- scheduler and executor meet their fixed-layer Pareto definitions;
- planner and full stack meet every V1 per-class ratio;
- the paired normalized portfolio beats pinned `dp_fork` with its registered CI;
- Atlas-only submission build and provenance audit pass;
- no runtime fallback, comparison wrapper, or unregistered knob remains.

V2 additionally requires the class and portfolio 2x gates in section 8. These
conditions justify a development 2x claim and Atlas submission. Only official
evaluation can establish hidden-instance 2x, virtual-best contribution, or first
place.

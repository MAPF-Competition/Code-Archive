---
name: lorr-progress
description: "LoRR 2026 build progress — RUN 8 Scheduling track. **Cycle 7/30 = DECISION GATE (12 Jul): PIVOT TO COMBINED recommended (2 independent Fable verdicts, C93+C7), AWAITING USER GO (pivot is user-reserved per lorr-pivot-rule).** Scheduler at on-box CEILING by closed-form actuator argument: its only verb is proposed_schedule[a]=task_id|-1 → 4 DoF all measured-closed — eligibility at legal max (C89 RESWAP +1332 win / C90 FINADMIT redundant), cost saturated (C82-88/C91 7-dead), resolution killed (C93 auction fdc=23/832 windows → −609, kills all better-solver incl tier-1 regret), timing redundant w/ RESWAP soft-commit. WINS: RESWAP (C89 +1332 structural) + margin retune (C92 +151, default 4/10). Scheduling LINE FROZEN = lifelong-c92 @ ~16090 = +210% over stock 5197. NEXT (on user GO): Combined benchmark stress26, OUR frozen planner lifelong-c72 LaCAM ON (unset LORR_LACAM_MAX_CELLS) + c92 scheduler vs 16090 ref line; Δ=planner uplift=new line; do CITY-21 memory smoke ATTENDED first (LaCAM-on historically memory-unstable on 16GB box, kill-guard 6GB); first Combined lever = C81 dual-source LaCAM-LTM accessor. Diag binary lifelong-c92d (fto/fdc stats, behavior==c92). MODEL POLICY: RESEARCH+JUDGEMENT=Fable, IMPL+TEST=Opus. Cost NOT a concern. Planner FROZEN lifelong-c72. bench/LOOP.md source of truth (rows C88-C93 + C7-GATE authoritative). Loop PAUSED at user-decision fork."
metadata: 
  node_type: memory
  type: project
  originSessionId: 42242a40-f81c-468b-b64d-9db5840fc10b
---

**CYCLE 2/30 = C89 RESWAP PROMOTED (11 Jul) — the ceiling-breaker.** After C82-C88
exhausted every COST-function lever (all falsified), Fable research found the untested
class: the assignment is a SOFT commitment until the agent OPENS the task (idx_next_loc>0;
TaskManager.cpp:46 only locks it AFTER open), so unopened committed agents can be re-matched.
The old scheduler froze all committed agents out — on the dense long-horizon suite a huge
fraction of the fleet is committed-but-unopened each window, so near tasks can't be captured
and jammed agents can't hand off. RESWAP (Opus impl, binary lifelong-c89) re-admits every
unopened (agent,task) into free_agents/free_tasks each window, injects the incumbent as a
candidate, and keeps it sticky via a hysteresis margin max(RE_ABS=8, RE_REL=20%×cost) so an
agent only diverts when the alternative clears the margin; a reconciliation pass never drops
a soft task to nobody. Gate: divert 2.3-3.0%/window (healthy), 0 errors, off-path (=off)
byte-identical (reswap=0/0). A/B psched-stress26 SAME binary off-vs-on: OFF 14607 → ON draws
16019/15860 (mean 15940) = **+1332 (+9.1%), ~11-13σ vs noise**. Per-family CITY +1102 (the
engine — longest deadhead = most committed-unopened headroom, mechanism-predicted), RANDOM
+114, ROOM +94, WAREHOUSE +26, MAZE -2; worst single-inst -7. Fable JUDGEMENT = PROMOTE
(survives worst-case baseline +1043; CITY-concentration is mechanism-consistent strength;
legal). Default flipped ON, **NEW LINE = lifelong-c89 @ 15940**. This is the FIRST lever to
break the scheduler on-box ceiling — it changes the SET being matched, not the cost of a
fixed matching (which C82-C86 proved saturated). Non-blocking follow-up: log CITY max
per-window scheduler time next cycle (CITY-21 = 5093 agents, verify vs entry-timeout).
Optional later tuning: RE_ABS{4,8,16}×RE_REL{10,20,35}, only adopt if it beats 15940 by >210.
LOOP.md row C89 authoritative.

RUN 8 STEP-4 (user 10 Jul: "我们总共跑 30 轮吧 对schedular track 的优化 不要低于15 轮"):
30-cycle run, ≥15 on Scheduling before any Combined pivot; RESEARCH+JUDGEMENT=Fable,
IMPL+TEST=Opus; each promotion needs 2-draw + non-regression, must clear the stress-suite
noise band on BOTH legacy + repeat. **CYCLE 1/30 = C88 DONE (11 Jul): CHAIN REJECTED.**
Full weight sweep {2,3,4,6} vs 3 legacy draws on psched-stress26 (26 high-density inst,
steps 3000, ref planner): legacy [14689,14817,14759] mid 14755; CHAIN=2 14859(+42 vs hi-leg),
=3 14825(+8), =4 14698(−119, BELOW legacy), =6 14790(−27). CHAIN=3 same-config spread
15001 vs 14825 = 176 > legacy band 128. Fable judgement: best-arm margin +158 < 176 spread;
curve JAGGED (crater at W=4, bounce at W=6) → compounding/scaling mechanism FALSIFIED; the
earlier psched17 "+184–312 THE WIN" was a lucky-single-draw + easy-benchmark artifact, now
RETIRED. Default LORR_SCHED_CHAIN stays 1 (off-path byte-identical, no rebuild). NET: scheduler
on-box ceiling holds on the HARD suite too — C82(optimizer)/C83(rotation)/C84(congestion-time)/
C85(CONG_W)/C86(K)/C88(CHAIN) all falsified/rejected. LINE = st_legacy mid 14755. Cycle 2/30 =
Fable RESEARCH on the next Scheduling lever (edge-cost enrichment that changes WHICH assignment
is optimal, since optimizer + all tested cost terms are exhausted). LOOP.md row C88 authoritative.

RUN 7 CLOSED / LOOP FROZEN (user 9 Jul: "结束吧先"). **FINAL line-best =
lifelong-c72** (defaults lg_on + lg_window=24 + cw=0.01 + REGRET + TRUNC + latch-v2),
pdiv20 **1938** vs baseline 1576 (+23%) and historic champion 1783 (**+8.7% on signal
suite**). RUN 7 (C77-C80, 8-9 Jul) verdict: on-box optimization is at its CEILING.
① accelerate big-map = UNNEEDED (C78: bg builder 709ms keeps up at 65k cells, not the
bottleneck). ② big-map coverage = DEAD (C79 4-map panorama CITY-04/09 GAME-05 IRON-16:
LaCAM never beats kit champion flow on big maps — best case tie, worst −6%; LG+cw closed
loop6's −46% gap to tie/−6% but champion Frank-Wolfe equilibrium flow still ≥ ours;
no-map-split forbids selective coverage anyway). ③ parallel incremental flow = the ONLY
remaining big lever but lives ONLY in 32-vCPU eval-box (C14-16: local bg-flow starves main
thread) → unverifiable on this 8-core/16GB box. Submission repo (LORR26_bshen95, branch
v1-sched-lacam) carries c72 code @ commit **82b3a06** (pushed) — **Start Evaluation NOT
triggered** (standing user instruction: no submit). Tree = c72 healthy, all falsified
experiments (GP global, PIBT hindrance, hextra/truncevery, LGWW) behind default-off env
flags. Session cost ~$2158. TO RESUME: reopen at ③ design-only (blind eval-box change) or
a new on-box mechanism lever; or make the submission decision. Full ledger = bench/LOOP.md
rows C77-C80. RUN 6 report = bench/RUN6_REPORT.md.

METHODOLOGY SHIFT (user, 9 Jul: "剩下的优化是需要边提交边做的"): the remaining
optimization lever (③ parallel incremental flow, and ANY eval-box-only change) CANNOT be
A/B'd on this 8-core/16GB box — the ONLY validation channel is the competition eval box
(32 vCPU / 64 GiB). So future work must run the SUBMIT→Start Evaluation→read-score loop
as its test harness, NOT the local pdiv20/mock26 bench. Consequences for next RUN: (1)
each ③ variant is validated by an actual submission + leaderboard/eval score, not a local
leg; (2) respect the submission cap (5/day per lorr-rules) — batch changes, don't burn
draws on noise; (3) local bench still useful as a NON-REGRESSION gate (a change that hurts
the signal suite locally is dead on arrival — don't submit it); (4) this means the user
WILL start clicking Start Evaluation from here (the "no submit" standing instruction was
scoped to the on-box optimization runs, now lifted for eval-box iteration). Baseline for
the submit-loop = c72 @ 82b3a06 already in submission repo.

RUN 8 OPEN — SCHEDULING TRACK (user 9 Jul, pivot from frozen planner). WHY: planner only
counts in Combined (no standalone Planning track) and is at its on-box ceiling; the SCHEDULER
counts in 2 tracks (Combined + Scheduling) and is undervalued — smoke on the COMPETITION
REFERENCE planner shows our scheduler worth +100-124% vs stock (CITY-13 169→343, WH-02 34→76),
far above the old +9.5% measured on our LaCAM base. Component×track leverage: scheduler=2
tracks, executor=2 tracks (undeveloped, SES failed), planner=1 track (frozen c72).
BENCHMARK (recon-confirmed, no rebuild, binary bench/bin/lifelong-c72 which has BOTH auction +
preserved stock_schedule_plan): T0 baseline = `LORR_LACAM_MAX_CELLS=1 LORR_SCHED_MAX_CELLS=1`
(unset LORR_SES) → ref planner (kit Traffic-Flow Guided-PIBT) + ref executor (TPG/MCP) + STOCK
scheduler. T1 ours = `LORR_LACAM_MAX_CELLS=1` → same ref base + our auction scheduler. Δ=T1−T0
= pure scheduler value on the competition-reference planner. Pre-submission: verify vs truly-
pristine binary from commit 9bc75d9. Signal suite **psched17** (steps 1000, 17 signal-bearing
mock26 insts across CITY/WH/GAME/RANDOM/ROOM/MAZE; IRON+high-idx are structural-zero at 1000,
need 2000+ separate leg). **STARTING LINE T0=455 → T1=1028 = +126%.** RANDOM-18 (−11%) = only
regression, kept as guard.
LIT PULL DONE (4 verified agents) → bench/COMPARE_scheduler.md = import queue. Key anchor:
2024 LoRR winner No_Man's_Sky scheduler (source in github.com/MAPF-Competition/Code-Archive)
= Hungarian matching + JourneyGraph multi-task chaining (assign a SEQUENCE, ~2 lookahead) + SA
local search + phantom idle-repositioning; NO congestion-awareness (our edge). 2023 had no
scheduling track (sim assigned tasks); 2024 introduced it — the only prior art.
**RESEARCH SPINE (user 9 Jul, PRIORITY-LOCKED):** PHASE 1 backbone = flow-based task assignment
(min-cost flow on graph, arXiv:2508.05890) BUT integrate OUR LTM as the congestion edge-cost
source to REPLACE the time-consuming global guidance (LTM = cheap incremental, our infra). LTM sourcing
DECIDED (user 9 Jul) = DUAL-SOURCE by runtime-capability detection, NOT either/or: scheduler
asks an abstract congestion source — if a planner flow field is present → use it (Combined
auto-hits OUR LaCAM's LTM, free); else → scheduler's OWN lightweight LTM (Scheduling auto-hits,
self-contained). ONE binary, both tracks optimal. Branch on "flow field available?" (measured),
NEVER on map/track name (stays in 不分图 discipline). **C81 DONE (code-read verdict):** flow_view()
= &trajLNS.flow = the KIT traffic-flow field (planner.cpp:59-62; written by flow.cpp astar-trajs),
NOT our LaCAM LTM. Scheduling track: ref planner runs run_flow_phase every episode → non-empty →
current scheduler congestion term (scheduler.cpp:272-282) works & is the +126% T1 path; SAFE (flow_view
is planner.h public interface, organizer supplies same kit planner). Combined track: flow_view() still
= trajLNS.flow (only the kit SEED flow, filled only when LifelongLaCAM::wants_flow_seed gates true) —
our REAL rich LTM = LifelongLaCAM::traffic (vector<float> ncells*4) + traffic_v, NOT exposed by
flow_view (+ type mismatch Int4 vs float). → spine premise "Combined auto-hits our LaCAM LTM free via
flow_view" FALSIFIED = the "wiring messy" case → **FALLBACK ADOPTED:** Phase-1 congestion source =
flow_view() kit flow on BOTH tracks (real, free, legal today); LaCAM-traffic reuse deferred to a new
accessor (2nd-step optim). LEGALITY ✓ (scheduler has NO identity branch; unconditional flow_view + !empty
guard = measured-signal, inside 不分图). NEXT = C82 design Phase-1 min-cost-flow assignment (Q9) priced
by flow_view congestion, replacing greedy-accept+2-opt auction. PHASE 2 = integrate rotation +
execution-tick (3-10 ticks/action) + delay awareness into the assignment cost (Q10, literature-
unclaimed novelty; congestion+rotation = 2 differentiators no top entry combines). PHASE 3
(after) = parallelization (32vCPU eval-box) + champion meta-heuristics (SA, journey chaining,
phantom). Tier-1 easy (regret clearing, exact errand-TSP Held-Karp≤5, re-sweep K/CONG/2OPT on
ref base) = optional warm-ups, NOT the main thrust. Ledger rows C81+. Full charter = bench/
LOOP.md "RUN 8" block. Session cost ~$2212.

As of 2026-07-03: `PLAN.md` at repo root is the agreed plan (deadline 22 Jul).

Done: bench system (`bench/gen26.py` official-distribution mock suite, 210 inst;
`bench/run.py` suites quick/main23/main24/ex26/mock26 with --sample/--jobs/--steps;
paired T0/T1/T2 protocol). Scheduler v1 in `Start-Kit/default_planner/scheduler.cpp`
(BFS wavefront + global greedy matching + errand chains; simplified Monash
flow-assignment paper): T1 = 13 wins 0 losses, 961→1052 tasks, 4 instances 0→positive.

User decisions: planner v1 = Lifelong LaCAM (Arita/Okumura preprint) + LTM traffic
map (Shen/Harabor preprint), default planner as per-map fallback; discuss upgrades
later. Planner invocation freq is instance-fixed (250–5000 ms comm windows, time
elapses while planning) — executor is the only per-tick (100 ms) layer, so fat
action windows + reactive executor.

GOAL LOOP active (user, 3 Jul): follow PLAN.md autonomously until everything is
implemented and a submission succeeds. Submission cap 5/day — target 1-2/day, only
after T1 gates pass.

CONFIG LOCKED (3 Jul, user cut measurement to 5-instance verify): scheduler v1 +
LaCAM auto (maps ≤5000 cells) + default executor. 5-instance 4-way verify:
baseline 14 → sched 42 → +lacam 45 → +ses 41 w/ 107+29 planner errors. SES
bypass REJECTED (races same-tick delay expiry → simulator errors); code kept,
gated LORR_SES=on default off. Final binary bench/bin/lifelong-final-v1
(IRON-07 confirm: 5 tasks, 0 errors). Docker Linux validation PASSED (image
lorr_validate). SUBMISSION PUSHED (3 Jul 23:02): repo cloned at `submission/`
(github.com/MAPF-COMPETITION-REPOS/LORR26_bshen95), branch v1-sched-lacam in
sync with origin. UNKNOWN whether user clicked "Start Evaluation" on the site.

4 Jul (post-crash resume): final-v2 = scheduler + congestion penalty
(LORR_SCHED_CONG) + 2-opt pass (LORR_SCHED_2OPT), both default ON, binary
bench/bin/lifelong-final-v2 (0 errors after 23:42 rebuild). User protocol:
verify on `bench50` suite (7 official examples + 43 mock26, steps 2000) scored
by bench/score.py = official ratio-vs-virtual-best. Loop deferred until final
implementation verified (user: implement final first, delete old loop).
Gotcha: LORR_BIN must be an absolute path (run.py runs with cwd=instance dir).
Protocol change (user, 4 Jul): bench25 suite (7 official + 18 mock26), STRICTLY
--jobs 1 (jobs=4 blew up laptop memory, likely caused the crash). LOOP
AUTHORIZED (user, 4 Jul): auto-enter 10-iteration optimization loop once the
bench25 baseline-vs-final-v2 verdict is in — no further confirmation. Loop
spec + backlog (B1–B7) in PLAN.md; iteration log/resume state = bench/LOOP.md.

LOOP OUTCOME (4 Jul): 3 accepted (free-set drift fix; big-map stock dispatch
via LORR_SCHED_MAX_CELLS=2M rescuing iron 392→667; in-flight guard →
first all-green leg), 3 closed by cheap probe (K≠8, SES neutral-keep-off,
LaCAM-on-CITY: CORRECTED — no OOM [2.5GB steady/16GB machine, exit 0], loses
-46% quality vs default planner at 65k cells; cap stays 5000 for QUALITY).
PLANNER LOOP v2 RUN CLOSED (5-6 Jul, 10/10 autonomous cycles, full ledger =
bench/LOOP.md — READ IT FIRST on any continuation). Outcome: champion
UNCHANGED (lifelong-loop4 = shipped v2). Best artifact: lifelong-c9
(double-buffered h-tables + background builder thread): CITY-10 all-time
best 64 tasks (champ 524, c4 42), punctual, race-free, never got a full leg.
Established: staleness-punctuality ladder (fresh-late 42 / static-punctual 12
/ 1-6-window-stale punctual 64 / champion fresh-flow punctual 524) — both
freshness AND punctuality required; background rebuild is the right
architecture. C11 (user-ordered, 6 Jul) FIXED IT: merge-swap + per-table snapshot
shared_ptrs. FULL LEG: total 756 (c4 652, r1 676, champ 1144); CITY-10=118
(42→64→118 line trajectory), punctual 1460ms, swap rate 1.00, 0 errors,
RSS 5.46GB. ACCEPTED as planner-line best; champion (shipped v2) unchanged
— full-config gap -34%, concentrated in CITY/WAREHOUSE. Tree = c11 state,
HEALTHY. Next levers (ledger): duration-aware trio (agentCounter=3-10 ticks
/action: adaptive depth, counter-aligned rollout, time-to-vacate ranking),
flow-seed into background-builder snapshot (C3 retry under C9 arch),
SIPP-style tick-interval conflicts (user insight: time is now continuous).
Small-map bank: rotation stack +17..+83% (C1 leg-verified) still unshipped.

RUN 3 CLOSED (C12-C21, 6 Jul): line-best = lifelong-c19, leg 877 (was 756).
HERO: C18 directional wait recording — CITY-10 band 116->~290 (leg 268;
line 42->64->118->268 vs champion 524) — was misjudged "neutral" by its
WH-only gate, exposed by C20 attribution (process lesson: gates must sample
target AND stronghold domains). Falsified: adaptive horizon (depth floor),
barrier-parallel dives, bg-flow (both deliveries; flow phase starves main
thread), contraflow pricing + whole lane-emergence line (WAREHOUSE gap
structural: 42-48 vs 78). CITY-30 leg crash = local-16GB-only, eval=64GiB,
no submission risk. Deliverable: PLANNER_IMPL.md at repo root (520 lines,
code-derived pseudocode doc). Champion (shipped v2 @9f4e49a) UNCHANGED and
still leads full config 1144 vs 877. Tree = c19 state, healthy, all failed
experiments neutralized behind default-off env flags.

RUN 4 (6 Jul, C22-C36, 15 cycles unattended; model policy: Fable full-effort on
research+verdict, Opus on implement/test): C22 proportional-cap falsified; C23-C24
epoch-stamped O(1) table resets kept (mechanism), theories falsified; C25 flat-decay
falsified but CITY d30 lead found; C26-C27 EMA-conditioned decay ACCEPTED -> line-best
lifelong-c29 leg 892; C28 refund + C29 stay-price falsified (wait-vs-detour closed);
C30 calibration mandate (CITY-10 band 273+-25 @ mock26 steps=1000) + cold-cascade map;
C31 prewarm falsified (builder drains pool pre-hquery); C32 COLDBOUND KEEP-NO-CLAIM
(+22 sub-bar, punctuality fix, default on); C33 errand-chaining falsified
engaged-but-flat (engagement != throughput; congestion-limited regime); C34 SCHED-HBOUND
**FIRST CLAIM of RUN 4**: deadline-bounded scheduler call-0 get_h warmup (scheduler.cpp
candidate loop had NO time check; 8s CITY / 1.2s WH init deficit froze all agents +
docked ~6 windows) -> CITY-10 +38 median (312 vs 274, 5/5 pairs), WH +5 directional,
0 errors, RSS lower; NOTE: lives in scheduler.cpp = ports to champion/submission config
for free (ship decision at RUN 4 report). c34 full leg + C35 (last experiment slot) in
flight. Key process rules added: bars are regime-bound (steps + band together);
outcome gates need a mechanism->throughput link check (C33-catcher). Call-0 warmup NOT
movable to schedule_initialize (task_pool empty until after Entry::initialize).
RUN 4 CLOSED (6 Jul): line-best = lifelong-c34 @ leg 901 (652->756->877->892->901;
ROOM-22 300 vs champ 301 tied, ROOM-23 213 vs 181 BEATS champ; gap now purely CITY-10
298/524 + WH 44/78 = guidance content). C34 leg = closing leg (0 errors, RSS 2.99GB,
CITY-30 structural 0 no crash). C35 prewarm re-adjudication: E2 mechanism close —
madopt inverted 0->2000 post-C34 (C31 superseded) but call-0 iters pinned at 3:
EXPANSION is the binder, not birth; COLDFRAC 0.5 near-optimal (0.3: iters 3->33 but
tasks -39). Full report bench/RUN4_REPORT.md. Roadmap head: P3 parallel builders
(attack expansion, 32 vCPU eval box, C16 proved table-warming doesn't contend).
RUN 6 mid-run state (8 Jul): C52 cw=0.02 phantom-congestion fix (+123 CITY-13); C53
PROMOTED lifelong-c53 @ pdiv20 1787 = LEG PARITY with champion 1783, CITY family
leads (1022 vs 1004); C54 reversal closed FOR GOOD (content-independent poison);
C55 user knobs adjudicated (depth/cadence: mechanism-clean, no conversion); C56
shared-field flow slice closed (875ms uneconomical) -> per-agent delivery licensed;
C57 attribution audit (cw win = joint with latch but cw is differential; latch
timing = noise source); C58 latch v2 (CITY-13 spread 121->4, caught a live 147
crater; tree = c58). C59 in flight: GP slice A (sequential flow-priced guide paths,
goal-change refresh, additive rank bias; C60 = outcome). USER ADDED (8 Jul): LLLG
local guidance direction (reference/lllg) — next research must mine it and position
vs GP; known weak on 1-wide corridors. WH -17 = last big residual.

RUN 6 C60-C64 (8 Jul): C60 GP outcome = DELIVERY HYPOTHESIS CONFIRMED but global
deploy BLOCKED (WH-02 +10 5/5 — per-agent aisle assignment IS the WH residual's
fix — but CITY-10 crater -195/-143 from 9M per-candidate lookups/gen; GP knob KEEP
default-off). C61 mined LLLG (last locked ref): local guidance = WSPP (windowed soft
prioritized planning) — per-agent W-step space-time A* vs collision table of others'
guides, soft +1.0/collision, O(1) next-vertex delivery; cost ~N×W-local NOT global
path length (the GP-crater fix). C62 built WSPP as self-contained module (env
LORR_LACAM_LG=on, LGW window, LGFORM add|dom, LGBOX skip-call-1): mechanism ACCEPTED
(8489 guides built in 34ms med, lgflip 0.10-0.14, 0 ledger writes) but W8 selected-arm
FAILED links (CITY-10 crater -133 — W8 too myopic, flip vs CITY anti-correlated in W).
GUARD-DATA FINDING moved the prize: W16 (not W8) BEATS CITY-10 +7% and WH +6.
C63 tested it and CONFIRMED: **CITY-10 n=5 CLAIM, +62 median (ON 625 vs OFF 558,
5/5 pairs), mechanism verified live (66/67 windows, lgms 14-52ms, lgflip 0.05-0.14);
guards all pass — WH-02 +6 (LG helps WH too at W16, corridor caveat is W-dependent!),
CITY-13 contained -2, bands hold, 0 errors/34 runs.** C63 = RUN 6's path to line >
champion (CITY family lead widens). Arm = LG=on LGW=16 (form=add, else default);
OFF = lifelong-c62 byte-legacy. C64 IN FLIGHT (8 Jul): default-flip promotion leg —
full pdiv20 LG-on vs LG-off same-session paired; flip to default only if leg beats
line (pdiv20 baseline LINE 1576 / CHAMP 1783). Continuation: original C63 Fable agent
hit usage limit at report step; Opus finished it. Binaries: lifelong-c62 pinned
(WSPP). LOOP.md rows C60-C64 authoritative.

RUN 6 C65-C70 (8 Jul, "碾压冠军" route — user: not satisfied beating champion,
wants to WIDEN gap; NO submission now): C65 LG window up-scan → **W24 sweet spot**
(CITY-10 +22, WH +5 vs W16 same-batch n=2; W32 retreats = over-constrain). C66
confirmed W24 (CITY-10 n=5 +25 5/5, ROOM-22 +7, WH +3, CITY-13 −3 containment).
C67 default-flip lg_window 16→24, rebuild **lifelong-c67** (new line); full leg
1908 vs W16 1905 = +3 single-draw BUT anchor strict-pair ≈ +32 (leg understated by
cross-slot baseline). HONEST: window tuning at sweet spot, diminishing returns.
C68 LGWW re-scan = **NEGATIVE** (1.0 optimal; ww2/4 poison CITY −94/−170) → LG env
triad (W/WW/FORM) EXHAUSTED. C69 user-directed PIBT hindrance tie-break (Okumura&
Nagai SoCS-25 T1, arXiv 2505.12623) = **FALSIFIED, LG-REDUNDANT**: mechanism very
live (hindfire 100k+) but v1 hquery cratered CITY iters 0.63; manhattan repair
(lifelong-c69b) recovered iters 0.88 but throughput STILL −7 CITY/−2 WH. KEY
FINDING: hindrance = tie-band spatial de-confliction, our LG(WSPP+collision-table)
already does it stronger → redundant; Okumura's +40% is vs vanilla PIBT, our LTM+LG
already captures it. (Technique 2 regret-across-runs likely also redundant with our
REGRET→LTM.) STRATEGIC INFLECTION: local PIBT/LG space MAPPED OUT. Remaining local
big lever = big-map coverage (16GB + env background-killer make big-map runs very
unstable — killed C66/C67 leg runs multiple times; kill-resilient skip-existing
drivers resume). Parallel flow = eval-box 32vCPU only, unverifiable locally. USER
CHOSE (C69→C70): combo-mechanism marginal harvest for remaining rounds. C70 IN
FLIGHT: re-scan cw {0.01-0.08} under LG-W24 (cw=0.02 optimized pre-LG; sweet spot
may have drifted). Line default = lifelong-c67 (LG-on W24, cw=0.02). LOOP.md rows
C65-C70 authoritative. Session cost very high (~$1850, mostly bench runs).

RUN 6 C71-C73 (8 Jul, combo-marginal-harvest per user): C70 found cw sweet spot
DRIFTED 0.02→0.01 under LG-W24 (LG disperses traffic → LTM committed penalty
over-prices at 0.02). C71 confirmed n=5: CITY-10 +16, CITY-13 +5, ROOM-22 +9,
WH/MAZE flat. C72 PROMOTED cw 0.02→0.01, rebuilt **lifelong-c72** (defaults now
lg_on + lg_window=24 + cw=0.01); full leg **1938 vs c67 1908 = +30, 0 err** (CITY
family all up incl CITY-26 +19, ROOM-23 +10; negs = ROOM-22 −13 single-draw var,
RANDOM smalls noise). **LINE-BEST now lifelong-c72 @ pdiv20 1938** (traj: C64 W16
1905 → C67 W24 1908 → C72 cw0.01 1938). C73 IN FLIGHT: HEXTRA scan {5,10,15,20}
under new line (does search-horizon sweet spot shift under LG+cw0.01). Env kill-storm
now HEAVY — big-map leg runs killed 2-3×, kill-resilient skip-existing drivers
resume to completion. Remaining rounds C73-C76 = more combo knobs then C76 report.
Session cost ~$1920. LOOP.md rows C71-C73 authoritative.

RUN 6 CLOSED (8 Jul, C52-C76, 25 cycles; report bench/RUN6_REPORT.md). **LINE-BEST =
lifelong-c72 @ pdiv20 1938** (baseline 1576 → +362 +23%; anchor-paired CITY family
leads champion historic 1783). Two STRUCTURAL wins: cw phantom-congestion fix
(C52-53 +211) + LLLG WSPP local guidance W24 (C63-67 +91); combo re-harvest cw
0.02→0.01 (C70-72 +30). Defaults now: lg_on + lg_window=24 + cw=0.01 + REGRET +
TRUNC + latch-v2. C73-75 combo scans: hextra/truncevery FALSIFIED (map-scale-split,
CITY-10 vetoes freshness/depth knobs), lgcc flat. C69 PIBT hindrance (user's SoCS-25
direction) FALSIFIED = LG-redundant (our LTM+LG already subsumes Okumura's PIBT
preference gains). META-RULE: CITY-10 (largest map) = binding constraint for global
knobs; info-QUALITY knobs generalize, freshness/depth knobs don't. Remaining big
lever = parallel incremental flow (eval-box 32vCPU ONLY — local only has single bg
h-table builder thread C9-11; true multicore unverifiable on 16GB + kill-storm).
Tree = c72 healthy, all falsified behind default-off env flags. Submission v3
@cfc0125 UNCHANGED (user: no submit this RUN; Start Evaluation still unclicked).
Roadmap head: parallel flow design for eval-box; big-map coverage; submission decision.
Session cost ~$1985.

RUN 6 EXTENDED (user, 8 Jul "我们多加10轮"): now C52-C76, 25 cycles, report at C76.
RUN 6 STARTED (user, 7 Jul): TRAFFIC ECONOMY, originally C52-C66. Direction: user's dive-depth/traffic-accumulation trade-off + truncation
cadence N (h-table rebuild savings) + the CITY-13 phantom-congestion diagnosis
(committed-usage mass re-stamped 477x/window + max-norm = pricing phantom congestion
on low-density arterials; performance tracks rcr across the suite). C52 in flight:
3 knobs (HEXTRA env-ified, TRUNCEVERY deferred-subtraction, CW committed-weight),
probe matrix on CITY-13 then winner n=5 + guards. WH masking/pricing stays closed;
flow guidance = named big swing if this plateaus.

SUITE pdiv20 ADOPTED (user-ordered, 7 Jul, post-RUN5): 20 instances ALL signal-bearing
replaces pscreen15 (10/15 had signal); 5 anchors kept (CITY-10/WH-02/ROOM-22/MAZE-26/
RANDOM-12); 4 comm bands 500/1500/2300/4000, 3+ team tiers/family, counter 3-10,
density 1.4-33%, both task modes; ~32 min/leg; run.py --suite pdiv20. Same-day paired
baseline: LINE(c43) 1576 vs CHAMP(v3 native Release) 1783 (+207 champ; CITY +207 =
entire lead, WH +28; line leads RANDOM/ROOM/MAZE slightly). C50 Debug hypothesis
CONFIRMED (Release rebuild CITY 556@91s healthy; shipped v3 trusted; true v3 champion
> loop4 arm). NEW: CITY-13 mid-team champ 1.87x line — CITY deficit worst at
mid-density, invisible to old suite. HAZARD: gen26.py re-run rmtree's bench/mock26.
Structural-zero law: random-mode long tasks / CITY x comm>=3000 / density>32% /
team<~150 on >=3.6k-cell maps are all 0 at steps=1000.

RUN 5 CLOSED (7 Jul, C37-C51, 15/15, report bench/RUN5_REPORT.md): 2 promotions
(C40 REGRET +107 -> 1008; C43 TRUNC +128 -> 1136; line 901->1136 = +26%), all 3 user
mandates answered (M1 delivered, M3 delivered, M2 negative-with-evidence: root
re-dives are load-bearing diversification at num_steps 2-3). 2x2 RXFORM decomposition
complete across C38/C41/C46/C48: WH +18 lives in edge REVERSAL, reversal needs the
GLOBAL field, global field poisons CITY (-152); vertex-wait-only pricing is poison
everywhere (WH -30, CITY -534); WH residual = STRUCTURAL. C50 same-day paired
head-to-head (champion arm = loop4 native): CHAMPION SWEEPS — CITY 490 vs 446,
WH 68 vs 46, ROOM 314 vs 302 (+78/3 maps); the 1136-vs-1144 leg near-parity was
draw luck (C49: line's leg CITY 554 was +68 above its same-day band 446-486; cross-day
CITY variance ~100). Line leads only RANDOM-08 +8, WH-23 +1. New process rules:
comparative claims need same-day pairing; n=1 CITY links burned 3x (2-draw minimum);
conservation-check before verdicts on new accounting (C42 ring off-by-one nearly
killed M3). Roadmap: CITY -44 answerable only by parallel incremental flow guidance
(32 vCPU eval box); WH closed for masking/pricing lines; HORIZON needs env-ification;
submission stays default-planner config (v3 cfc0125, Start Evaluation STILL unclicked).
Note: submission/build-native/ = suspected Debug build (deletable); C50's v3-native
"pathology" (177@1129s) almost certainly Debug-build artifact, not a v3 defect.

RUN 5 through C43 (7 Jul): C41 RXCORR rejected (CITY protection perfect, WH capture
partial +8<55 bar; successor dynamic contention queued). C42 M3 EXACT TRUNCATION:
initial "falsified" verdict was a RING ROTATION OFF-BY-ONE (orchestrator hold caught
it from the dual-pathology fingerprint: CITY ledger exploding + WH "collapsing" —
the latter a sci-notation parse artifact); after conservation-audited fix: CITY n=5
+47 median 5/5 pairs (470 vs 423) = M3 CLAIMED, WH guard pass, survival-slot expiry
ring replaces geometric decay (LORR_LACAM_TRUNC=off = C27-decay rollback). C43 flip
+ leg: **1136 (+128, record; CITY-10 554 BEATS champion 524; champion total gap = 8)**;
open item: ROOM-22 -18 (below band) + ROOM-23 -19 — attribution probe (TRUNC vs noise)
in flight before final promotion. Process rules added: conservation check before
outcome verdict on new accounting mechanisms; sci-notation-safe parsers.

RUN 5 through C40 (7 Jul): C37 paper-faithful regret signal -> DOMAIN SPLIT (WH +25 /
CITY -89 at n=1, gates blown but data gold); C38 attribution: RXFORM (reverse pricing)
owns BOTH WH win (n=5 replicated med 64 vs 46) and CITY loss (-152) — inseparable;
REGRET-only CITY 430 n=1 flagged; C39 REGRET-only CLAIM CONFIRMED: CITY-10 +79 median
(404 vs 325, 5/5 pairs) — largest CITY win in line history; WH neutral, MAZE inert;
C40 default-flip + leg: NEW LINE-BEST lifelong-c40 @ 1008 (+107, largest single-cycle
leg gain ever; CITY-10 396, ROOM-22 303 beats champion 301, 0 errors). Champion gap
1144-1008=136, concentrated CITY-10 -128 + WH -44. REGRET default ON (off=rollback);
RXFORM default OFF pending C41 signal-conditioned engagement research. Process rules
added: LTM-content cycles need FULL-LENGTH link checks (@250 proxy invalid — RXFORM
anti-correlated, REGRET positively correlated); signature gates must be provably
movable; RXFORM iters tax = per-gen O(ncells) reprice (lever: touched-edge reprice).

RUN 5 STARTED (user, 7 Jul): PAPER ALIGNMENT, C37-C51, 15 cycles unattended. User
believes LTM can beat the champion. Charter in bench/LOOP.md; divergence map in
bench/COMPARE_lacam-ltm.md (paper repo cloned at reference/lacam-ltm). Three user
mandates: M1 align with paper esp. PLANNING_AND_EXECUTION (persistent tree, restart
from committed config); M2 small dives ("足够就好" — kill per-generation root
re-dives); M3 exact traffic truncation (paper N_cur pruning; no stale pre-commit
info). Import queue: denied-prefix regret recording, contraflow-on-regret (C17
falsified contraflow-on-committed — different formula), exact truncation, agent
reordering, suffix warm-start. Paper bugs NOT to port: uint/uint restart key,
dead learning_rate, csv export.

v3 SHIPPED (user-ordered, 6 Jul): SCHED-HBOUND ported to submission repo, commit
cfc0125 on v1-sched-lacam, pushed. Validation before push: scheduler.cpp diff was
EXACTLY the C34 change (zero drift), scheduler.h identical; host build clean; paired
same-binary smoke on champion config CITY-10 541 on vs 486 off (+55!), WH-02 64 vs 62,
0 errors, call-0 punctual everywhere; Linux container (lorr_validate) build + smoke
passed. Container smoke CLI: lifelong -i <json> --simulationTime N -o out.json
--outputScreen 3 -d 2 (NO --planTimeLimit flag; example file is
random-example_400.json). PENDING USER: Start Evaluation still unclicked (now for v3
cfc0125); next-RUN direction confirm (default: P3 parallel builders).

Machine = 16GB RAM. PLANNER LOOP context: core
locked = LaCAM+PIBT only; refs = Lifelong LaCAM, LLLG (reference/lllg), LTM,
"Gridworlds to Warehouses" AGV paper. Stacked unverified changes in Start-Kit tree, binaries
bench/bin/: p2=float edge costs+0.0125 tie eps; p3=backward RRA* (CITY 374→
622 vs default 694); p4=unit-base costs (h=plain manhattan); p5=event-driven
generations (solution found→settle gen; 20000 cap now safety fuse);
r1=rotation-aware h in (cell,ori)-space, LTM directed traffic reused, PIBT
ranks by turn-tax+entry-edge+state-h — BUILT, NOT yet measured. Test
protocol: P-screen = 6 LaCAM maps (maze-example,random-example,room-example,
ROOM-01,RANDOM-28,MAZE-07) x 1000 steps ~12min per verdict (planner changes
only touch the 11 LaCAM maps; sim is realtime-locked 100ms/tick so full
bench25 = 1.5-2h); P-confirm = 11 maps x 2000; full bench25 only pre-ship.
run.py --only now takes comma-separated patterns. NEXT ON RESUME: rerun
pscreen-champion reference leg (killed mid-run at pause; --skip-existing
resumes), then r1 screen leg, compare. Old low-freq "task already finished"
race: 2 errs seen once on p5 maze, did NOT reproduce (3 reruns clean) —
parked per user. bench25 partial legs for p2-p5 = single-map smokes only. bench25: baseline 16.1 →
champion ~21.9/23. v2 PUSHED to submission repo 9f4e49a (Linux-container
validated; image is arm64 — never pass --platform amd64; wipe host build/
before container compile; make -j OOMs Docker VM, use -j1 lifelong).
User still needs to click "Start Evaluation" on leagueofrobotrunners.org. Earlier 3 Jul night state: planner v1 T1 = parity (+31 gated, 3W/3L/5T; gate must exclude
counter>5 rows at 1000 steps — arithmetic starvation, not signal). LaCAM stays on
(neutral+, 0 errors). SES executor v1 SHIPPED in default_executor.cpp: delay
bypass (overtake frozen queue-front, flip order on all shared remaining cells,
i→j waits-chain acyclicity check, per-tick occ_now vector); smoke = 0 errors,
4500+ bypasses fire on WAREHOUSE. Overnight queue: 3-leg pinned T2
(baseline/schedv1/full, bx2h73ru9) then auto-chained sesexec-t2b (byeseqkxc).
Binaries in bench/bin/: lifelong-baseline, lifelong-schedv1-lacamv1b,
lifelong-full-sesexec. Morning: 4-way paired analysis → decide config → Docker
submission prep (needs user's competition-site GitHub login, only user-blocker). Planner v1 SHIPPED in Start-Kit/default_planner/lacam.{h,cpp}
(windowed lifelong LaCAM over packed (loc,ori) configs, rotation-aware causal PIBT
with kit's commit/moveCheck semantics, LTM directed-edge weights + lazy weighted
Dijkstra h, anytime restarts; LaCAM only on maps ≤5000 cells; LORR_PLANNER env
override; engagement logged to stderr). LLLG reference code (MIT) at
reference/lllg. LTM paper has NO public code. LLLG known-weak on long 1-wide
corridors → WAREHOUSE stays on default planner. run.py honors LORR_BIN (pinned
binaries in bench/bin/, first snapshot: lifelong-schedv1-lacamv1); first T2 was
invalid (both tags same binary — killed). Submission: competition site GitHub
login creates private submission repo; push + Start Evaluation button; need
user's account once.

Gotchas: gen26 samples largest connected component only (Boston/iron have
disconnected pockets → planner SIGABRT). agentCounter 3–10 divides speed: 1000-step
runs read near-zero on high-counter instances — expected, use paired deltas.
Baseline+sched-v1 CSVs in bench/results/<tag>/mock26/.

Related: [[lorr-local-setup]], [[lorr-competition-overview]], [[lorr-rules]].

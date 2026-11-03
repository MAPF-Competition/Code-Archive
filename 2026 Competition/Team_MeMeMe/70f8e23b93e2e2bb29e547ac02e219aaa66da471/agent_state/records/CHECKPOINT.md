# CHECKPOINT — RUN 9 Execution Track (saved 2026-07-13)

**Purpose:** single resumable snapshot before migrating to a NEW HOST MACHINE. Read this first on resume.
Session cost at pause: ~$1358. Loop is PAUSED (no ScheduleWakeup pending) by user request.

---

## 0. ONE-LINE STATE   (UPDATED 13 Jul on the Linux host — C-EXEC-3)
RUN 9 = **Execution track** (submit ONLY the executor). **E1 TAILGATE = DEAD** — de-promoted to default-OFF;
it cost **−81% throughput + illegal actions** and is **structurally unfixable** (§2b). E2 SES-2P correct but
**parked OFF**; E3 delay-bypass **triaged OUT**. ⇒ **Executor net gain to date = 0.**
**Next lever = E4 FLOWSTAGE**, blocked on flow-field access (§5). **The measurement wall (§4) is GONE:**
the noise re-baseline on this host PASSED (**±0.8%**, not craters) ⇒ E4's predicted +2–8% is now measurable.
If E4 also comes up empty → bring the **Combined-track pivot** recommendation to the user (RESERVED decision).

---

## 1. TRACK & RULES (why only the executor matters)
- Execution track ($2500/$500; also feeds Combined $5000). Organizer supplies a FIXED reference **planner**
  (kit Traffic-Flow Guided PIBT) + FIXED reference **scheduler**. We submit ONLY `default_executor.cpp`.
- The executor does **temporal reschedule only** (per-tick GO/STOP on the TPG); NO rerouting.
- 2026-NEW hazards it must survive: stochastic delays (Bernoulli/Poisson, 1–200 ticks) + geometric
  collisions (safety bubbles). 2026 = FIRST-EVER executor track → no champion, baseline = stock MCP.
- Ethos (user): lightweight / fast / high-concurrency, and FUSE **rotate + tick + traffic-flow**.

## 2. WHAT'S DONE (the ledger, condensed — full in bench/LOOP.md RUN 9 section)
- **E1 TAILGATE (C-EXEC-1) — ~~PROMOTED~~ → DEAD (C-EXEC-3, 13 Jul). See §2b. Default OFF. Do not revisit.**
  (Was: counter-aware pipelined following, follower B goes iff `B.count+1 <= A.count`. The "6/6 positive, 0
  errors" evidence was ONE instance — RANDOM-06 — at agentCounter=10, the very setting that hid the bug.)

## 2b. WHY E1 DIED (the most important thing on this page — it is a LAW, not an incident)
Executor-isolated A/B (`LORR_LACAM_MAX_CELLS=1 LORR_SCHED_MAX_CELLS=1` = ref planner + stock scheduler) on
`example_problems/random.domain/random-example_400.json` (400 agents, **agentCounter=3**):
  counter=3, 5000 steps: **off 3362 tasks / 0 err  vs  E1-on 645 / 9 err  (−81%)**
  counter=10, 1000 steps: off 171 / 0 err  vs  on 158 / **2 err**  (high counter does NOT save it)
**Root cause.** MCP's collision- AND deadlock-freedom is a **theorem** whose precondition is *"an agent enters
a cell only when it is the head of that cell's tpg queue."* E1 knowingly violates it. Its safety argument only
proved *"this step does not collide"* (true — ActionModel is a continuous swept-box test with OPEN intervals,
so touching is legal). It never proved **completability**, which fails **by construction**: `Counter::tick()`
wraps count to 0 at maxCount ⇒ observed `a <= maxCount-1` ⇒ the criterion `b+1 <= a` can NEVER grant the
completing tick. The tailgater **parks forever at `count = maxCount-1`** with its box protruding into a cell it
does not own (2/3 of a cell at counter=3, **9/10 at counter=10** — precision makes it WORSE), while planner,
other agents and ActionModel all still reason with "cell occupancy == tpg order". Errors are real physical
conflicts (`"Agent waits instead of F: requested motion conflicts with resolved agent j"`, j arbitrary) =
legitimate movers hitting the protruding box. **Both repairs falsified:** (R1) STOP instead of the stock
unconditional GO for mid-edge agents in the non-FW branch — probe went 1→0 (patch worked) but errors were
UNCHANGED and throughput still collapsed; (R2) tick precision — counter=10 is worse, not better.
> **THE LAW for every future executor lever: to exploit MCP's conservative headway you must change WHO OWNS
> the cell (reorder the tpg, with reachability + cycle guards), NEVER enter a cell you do not own.**
This **re-validates E2's design** (it mutates the tpg and re-derives every GO/STOP from the FINAL tpg — its
0-err on IRON-07 was not luck) and puts **E4 FLOWSTAGE in the LEGAL family**.
- **E2 SES-2P (C-EXEC-2) — correctness SALVAGED, KEEP OFF.** Two-phase overtake (Phase A commits flips with
  D1 reachability / D2 positional-undo / D3 bounded cycle-DFS guards; Phase B derives GO/STOP from FINAL tpg
  so a flipped delayed agent gets STOP honored even if delay expires = race-expire closed). IRON-07 SES-killer
  → **0 errors** (the achievement). Value unproven → parked.
- **E3 delay-bypass — TRIAGED OUT (do NOT build).** B-path ceiling test: E2 at MAX delay (pDelay 1.5%,
  delay[60,150], CITY, 5-draw median) = off 156 / on 164 = **+8 (+5.1%)**, within off-noise sd 15 (NOT sig),
  and **max flips = 1** (barely engages even at max delay). The "follower queued behind a delayed front"
  pattern is a corridor thing, and corridors gridlock. So the whole delay-serialization slack (S2) family
  has a LOW measurable ceiling. Saved the big E3 build.

## 3. STRATEGIC POSITION (after B-path)
The two big executor slacks were S1 (headway → E1 got it) and S2 (delay-serialization → E2/E3 low-ceiling).
No >10% "big" executor lever remains. **Best remaining MEASURABLE lever = E4 FLOWSTAGE** (delay-INDEPENDENT
= clean-measurable; fuses TRAFFIC-FLOW = the unused 3rd fusion; research EV +2–8% on intersection-dense CITY;
attacks yield-ORDER not headway → STACKS with E1). If E4 also comes up small → executor genuinely tapped
(E1 = the only win) → **recommend pivoting to Combined track** (bigger effects, headline prize).

## 4. THE MEASUREMENT WALL — ✅ RESOLVED on the Linux host (13 Jul). Kept for the diagnosis.
> **Outcome: the wall is GONE.** TRUE-ISOLATION T0-vs-T0 on this box = **±0.83%**, not ±100 craters (see §8.2).
> The operative rule is exactly what the diagnosis below predicted: **run ONE simulation at a time.** The old
> craters were CPU contention from `run.py` batching, not an intrinsic property of the benchmark.
(Original diagnosis, still accurate:)
Executor effects are small (±2%) and noise swamps them:
- pDelay=0 isolated: ±2%.  pDelay=1% : ±10%.  Under CPU contention (batch): craters (±100+).
- Root cause = ALGORITHMIC RNG amplified by delays, then CPU contention on the 16GB box. Delays themselves
  are deterministic (DelayGenerator seeds rng(config.seed)); the variance is planner residual RNG
  (pibt.cpp:76/81 rand() tie-break; srand(0) planner.cpp:543; likely lacam.cpp std::thread nondeterminism).
- **PROVEN clean when TRULY isolated**: the `det3` probe gave CITY 282/283/293 back-to-back. `run.py` batch
  is what's noisy (contention + per-run overhead).
- **On the new host**: (a) more cores/RAM → real isolation without craters; (b) re-baseline the whole suite;
  (c) E4's +2–8% becomes measurable. Recommended harness on resume: TRUE-ISOLATION (direct binary, ONE sim,
  nothing concurrent), 3+ draws, median.

## 5. NEXT ACTION = E4 FLOWSTAGE (with its blocker already scoped)
E4 = reorder who-yields at contested cells ONCE per episode using the planner's flow field, under full time
budget; zero tick-time risk (same MCP theorem, delay-independent). Research: COMPARE_executor.md §7 (E4).
**BLOCKER found:** the flow field EXISTS but isn't visible to the executor:
- Data: `TrajLNS::flow` = `std::vector<Int4>` sized map.size(), 4-direction outgoing flow per cell.
  Declared at `Start-Kit/default_planner/planner.cpp:56` (`TrajLNS trajLNS;`) — **file-scope in planner.cpp,
  NOT extern-exported**. Executor (`default_executor.cpp`) only `#include`s its own header + `<cstdlib>`.
  Both are in `namespace DefaultPlanner`.
- **DECIDED 13 Jul — ROUTE B, on RULES grounds. Route A is OFF the table.**
  `Prepare_Your_Submission.md:327`: *"Execution Track: implement your executor; **default planner/scheduler
  provide intent**"* — the planner is a DEFAULT COMPONENT in this track. Official rule **5** = "no modifying
  start-kit code except files explicitly allowed"; rule **7** = "no tampering with planner/environment state
  to distort default components… Allowed: returning outputs through the official APIs only." Exporting
  `TrajLNS::flow` from `planner.cpp` — even as a read-only accessor — is a modification to a default
  component's source ⇒ **rule-risky, possibly disqualifying. Do not do it.**
  ⇒ **E4 builds its own flow proxy INSIDE the executor**, from data it legitimately receives through the
  official API (`env->system_states`, `env->staged_actions`, the plan handed to it) — e.g. a decaying
  per-cell direction histogram. Self-contained, submission-safe, and it also works on any planner.
- ⚠️ **SUBMISSION HYGIENE (do before ANY Execution-track submission — RESERVED, ask the user):** this repo's
  `default_planner/planner.cpp` (WSPP) and `scheduler.cpp` (c92) are MODIFIED. In the Execution track those
  are default components; shipping our versions would let them masquerade as the reference ⇒ rule 5/7 breach
  and an invalid baseline. **Revert both to pristine stock, leaving ONLY `default_executor.cpp` modified.**

## 6. FILES / BINARIES / COMMANDS
- **Implementation file (THE submission):** `Start-Kit/default_planner/default_executor.cpp` (601 lines).
  Current git state: MODIFIED vs last commit. Flags: E1 `LORR_TG` default-ON (line ~550), E2 `LORR_E2`
  default-OFF (line ~199) + `LORR_E2_CAP` default 256, legacy SES gated `!E2_ON` (line ~584).
- **Also modified:** `Start-Kit/default_planner/scheduler.cpp` = RUN 8 scheduling line (c92: RESWAP C89+C92,
  lifelong ~16090, +210% vs stock). NOT part of executor submission, but present in local binaries. Keep.
- **Key binaries in bench/bin/**: `lifelong-x1` = E1 PROMOTED line (TG default-on); `lifelong-e2` = E1+E2
  (E2 default-off); `lifelong-c92` = scheduling champion line; `lifelong-baseline` = stock.
- **Benchmark:** `bench/mock26/` (7 competition map families × 30 instances + executor variants: -hd/-md/-xd/
  -c0/-c10off/-c10hd). Active suite = `bench/mock26/suite.json` (17KB); pre-executor backup =
  `suite.json.bak_pexec`. **HAZARD:** `bench/gen26.py` rmtree's mock26 — NEVER re-run it.
- **Executor benchmark recipe:** T0 = `LORR_LACAM_MAX_CELLS=1 LORR_SCHED_MAX_CELLS=1` (ref planner + stock
  sched + stock exec); T1 = same + executor flag (e.g. `LORR_TG=on`). Δ(T1−T0) = pure executor value.
- **Build:** `cd Start-Kit && cmake --build build -j` (or the compile.sh used per-cycle → copy to bench/bin/).
- **Run:** `bench/run.py` (note: `--only` uses PREFIX match — `CITY-21` also catches `CITY-21-hd` etc).
- **Knowledge base:** `bench/COMPARE_executor.md` (§2 exec anatomy+slacks S1–S5, §3 SES autopsy, §7 idea queue
  E1–E5, §8 stress table). **Ledger:** `bench/LOOP.md` (RUN 9 section at top).
- **Fast-core (sub-1hr) protocol:** memory `lorr-fast-iterate.md` — CITY signal maps, jobs=2–3, 1500 steps,
  IRON-07 error gate once/cycle. STALL RULE: >3 cycles no improvement → ADD maps.

## 7. PLAYBOOK & MODEL POLICY (unchanged)
Fable RESEARCH (fresh ctx) → Opus IMPLEMENT → Opus TEST (2-draw min, non-regression gates, mechanism-gate-
before-outcome) → Fable JUDGEMENT → LOOP.md ledger. Respond in **Chinese**. Cost not a concern. No approval
needed for routine loop cycles; stop only for RESERVED decisions (track pivot, competition submission).

## 8. RESUME CHECKLIST   (steps 1–2 DONE 13 Jul on the Linux host — start at step 3)
1. ~~Rebuild + sanity-run.~~ **DONE.** `cmake --build build -j12` (Linux/apt/cmake — NOT `setup_newhost.sh`,
   which is macOS-only). Default binary = stock-equivalent executor (E1 off) + c92 scheduler: 680 tasks / 0 err.
   NOTE: `bench/bin/` is EMPTY on this host (champion binaries did not migrate) — not needed: one binary +
   env flags covers T0/T1. Also: `node` must be installed (apt, NOT conda) or every ECC hook errors.
2. ~~Re-baseline noise.~~ **DONE — PASSED.** TRUE-ISOLATION T0-vs-T0: **3362 vs 3334 = ±0.83%** (5000 steps);
   684 vs 688 = ±0.6% (1000 steps). **Not craters.** Rule that keeps it clean: **ONE sim at a time, no
   concurrency** (CPU contention was what made the old 16 GB box crater). 12 cores / 125 GB here.
   (Bonus: E1's de-promotion made `LORR_TG=off` and unset the same code path, so those arms WERE the T0-T0 probe.)
3. **← START HERE.** Resolve E4 flow-access (§5): route A (export the planner's `TrajLNS::flow` via an
   accessor) or route B (executor-side cheap flow proxy from `env->system_states`). Implement in
   default_executor.cpp. **It MUST obey the §2b law: reorder the tpg, never enter a cell you do not own.**
4. Isolation-test E4 (delay-independent → measure on pDelay=0 CITY, 3+ draws median) + IRON-07 error gate.
   **Non-regression gate now includes `random-example_400` at agentCounter=3** (the adversarial crowded/low-
   counter instance that caught E1 — mock26's signal maps under-represent that regime). ANY nonzero error
   count is a hard stop, to be explained by mechanism, never by narrative.
5. JUDGEMENT → promote/park → LOOP.md. If E4 is also small ⇒ executor is genuinely tapped (3rd independent
   confirmation) ⇒ bring the **Combined-track pivot** recommendation to the user (RESERVED decision).

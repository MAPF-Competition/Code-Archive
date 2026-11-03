# fulfill-C iter3 — LORR_STEP_PERIOD correctness + prediction-horizon decoupling

Read-only code analysis. All line refs are
`solution/src/executor/executor_dispatch.cpp` unless prefixed otherwise.
Files in the repo root (`src/`, `inc/`) are the *unmodifiable* Simulator/ActionModel.

---

## VERDICT (first)

**There is NO correct uniform knob today.** `LORR_STEP_PERIOD=K` for `K < action_cost`
is **BROKEN** (state-decoupling, not crashing — produces a stale/wasteful pipeline that
does NOT shorten the open-loop window). Confidence **9/10**.

Root reason: the *consume* boundary is gated on `% boundary_period` (3130, honors
LORR_STEP_PERIOD) but the *launch* (which builds the predicted snapshot and dispatches the
worker) is gated on a **separate, hardcoded `% action_cost`** check (4121) and the predictor
is **always called with depth = `action_cost`** (2939/2941). The two clocks desync.

Crucially, even if both clocks were aligned, **re-planning mid-primitive cannot redirect an
agent**: `ActionModelWithRotate::result_state` (`src/ActionModel.cpp:461-470`) force-continues
the in-progress `current_action`; the only command with any effect mid-primitive is `W`. On
fulfill-C **66% of divergence is mid-primitive** (iter1 PRED), i.e. exactly the agents a
shorter window would target are the ones a re-plan *cannot* move. So even a *correct*
period-shortening patch is structurally near-useless on fulfill-C.

The only thing that meaningfully shortens the effective open-loop window AND is correct is
re-planning **on actual state** at primitive boundaries — which is precisely `SYNC_STEP` /
the existing `LORR_STEP_SYNC_RESOLVE_REJ` gate. There is no third option that is both uniform
and correct without re-deriving the prediction logic.

---

## Confirmed code facts (foundation)

### F1. Primitive holds for the full `action_cost` window; staged entry = one primitive
- `Counter::tick()` (`inc/Counter.h:9-22`): `count++`; returns true & resets to 0 only when
  `count >= maxCount`. `maxCount == max_counter == action_cost` (`inc/Simulator.h:31`,
  `inc/States.h:52`, `src/CompetitionSystem.cpp:299/308` → `env->max_counter`).
- `result_state` (`src/ActionModel.cpp:472-510`): for FW/CR/CCR, location/orientation update
  ONLY on the tick where `tick()` returns true (i.e. the 10th tick for action_cost=10);
  otherwise `current_action` is held.
- Simulator pops `staged.front()` only when motion completed (`pre.location/orientation !=
  curr`, `src/Simulator.cpp:235-238`) or a staged `W` was consumed (`:226-228`). So **a single
  staged FW occupies the entire 10-tick window**; staged is a list of *primitives*, not
  per-tick actions. (`fill_robots`/horizon write one primitive per entry, see
  `bridge_action_convert.cpp:178-204`.)

### F2. Mid-primitive agents IGNORE a re-planned non-W action
- `src/ActionModel.cpp:461-470`:
  ```
  if (prev.counter.count > 0 && prev.current_action != Action::NA) {
      if (action == Action::W) return next;   // only W pauses
      executed_action = prev.current_action;  // any other command is OVERRIDDEN
  }
  ```
  → Writing a fresh staged action for a counter>0 agent is silently discarded; the old
  primitive runs to completion. **Re-planning mid-primitive is neither corrupting nor
  effective — it is a no-op for that agent until its primitive completes.**

### F3. Two independent boundary clocks
- Consume boundary (3128-3131): `boundary_period = LORR_STEP_PERIOD>0 ? LORR_STEP_PERIOD :
  action_cost`; `is_step_boundary = (timestep % boundary_period == 0)`.
- Launch boundary (4119-4123): hardcoded `const int action_cost = env->max_counter;
  if (timestep % action_cost == 0) launch_async_step_solve_after_guard(...)`. **Does NOT read
  LORR_STEP_PERIOD.** Only launch path in the file (grep: single `launch_async_step_solve_after_guard(env,...)`
  call at 4122).

### F4. Predict depth is hardcoded to `action_cost`
- `launch_async_step_solve_after_guard` (2890): `const int action_cost = env->max_counter;`
  → passed verbatim as the depth arg to both predictors (2939, 2941). No env/config override
  exists (grep for PREDICT_DEPTH/PREDICT_HORIZON/predict_ahead/roll_ticks → nothing).
- `predict_states_after_action_cost*` roll exactly `action_cost` ticks
  (single-shot loop bound at 2674 `for (t=0; t<action_cost; t++)`; 1-tick variant stamps
  `timestep += action_cost` at 2533).

---

## TASK 1 — STEP_PERIOD correctness for K < action_cost

### 1a. Predict-horizon vs next-boundary MISMATCH — YES, and it is the core defect
With `LORR_STEP_PERIOD=5`, `action_cost=10`:
- Consume fires at ticks 0,5,10,15,... (3130, period=5).
- Launch fires at ticks 0,10,20,... (4121, period=action_cost=10).
- Predict rolls **10 ticks ahead** every launch (F4), regardless of period.

Consequences, tick by tick (warm steady state):
- **tick 10 (both fire):** consume polls the worker result that was launched at tick 0 (a
  10-tick-ahead prediction *targeting tick 10*). Apply. Then launch fires again, predicting
  tick 20. Consistent — behaves like normal STEP.
- **tick 15 (consume only, no launch):** `poll()` (3228) finds the worker **IDLE** (it was
  consumed at tick 10 and nothing re-launched it). `got_async=false`. Path falls through to
  `else: pipeline warm → keep stale staged` (3429-3431). **No fresh plan. Agent_command=GO,
  Simulator continues the tick-10 horizon.** The extra boundary does nothing useful.
- The intended effect ("re-plan more often → shorter open-loop window") **does not happen**:
  the worker is only ever launched on the action_cost grid, so the freshest plan available at
  tick 15 is still the tick-0→tick-10 prediction, now 5 ticks stale.

So K<action_cost gives you *extra consume boundaries that have no new plan to consume*. It is
not a shorter window; it is the same window with redundant no-op pollings + a wait_until that
can fire on the off-grid boundary (3244-3252) wasting wall time waiting for an IDLE worker.

### 1b. wait_until on the off-grid boundary
At tick 15, `got_async=false && g_step_async_warm` (3244) → enters `wait_until` for up to
`action_cost*action_time-5` ms. But the worker is IDLE (no launch pending), so
`wait_until` returns immediately (no RUNNING job). Likely harmless wall-wise, but it is dead
logic — confirms the off-grid boundary carries no plan. (Confidence 7/10 on the exact
wait_until early-return; did not open AsyncStepPlanner::wait_until body — it depends on whether
it returns false instantly when state!=RUNNING. The behavioral conclusion holds either way:
no fresh horizon exists to fetch.)

### 1c. Staged consumption / mid-primitive when re-planning at tick 5/15
Even in the hypothetical where a fresh plan *were* available at tick 15:
- Free agents (counter==0): a new staged front would be applied and is valid — Simulator just
  executes `staged.front()` (`src/Simulator.cpp:162-171`). **Valid, not corrupting.**
- Mid-primitive agents (0<counter<maxCount, e.g. counter=5 of 10): the new staged front is
  **ignored** by `result_state` (F2). The RESYNC re-validation (3353-3388) and the predictor's
  own `requested[]` logic (2456-2459, 2677-2684) both *expect* this — they treat mid-primitive
  as "forced continuation". So **no state corruption**, but **no redirect either**. The
  prefix-invariant validator (`src/Simulator.cpp:48-87`) is only invoked from
  `process_new_plan` (not the side-channel STEP path), and it only checks that staged is a
  prefix-extension; the side-channel overwrites staged wholesale, bypassing it. No assert risk
  observed on the STEP path. (Confidence 8/10 — STEP writes via `g_simulator_staged_ptr`
  directly at 3337-3388, `executor_validation` branch never runs for it.)

### 1d. Divergence accounting assumes boundary spacing == action_cost
`step_async_last_predicted()` is written by the launch (2953-2961) as the tick-(B)+action_cost
prediction. The divergence loop at the *consume* boundary (3162-3192) compares
`env->system_states` (actual now) vs `last_pred` (predicted for the launch's target tick).
With period<action_cost the consume boundary at tick 15 compares actual@15 against
predicted@10 → **the divergence/RESYNC/REJ gates measure against the wrong reference tick**,
biasing them. Not corrupting, but it makes the SYNC_RESOLVE gates unreliable under
LORR_STEP_PERIOD. (Confidence 8/10.)

### Conclusion (Task 1)
`LORR_STEP_PERIOD=K`, K<action_cost = **BROKEN as a window-shortener** (not state-corrupting,
but functionally a no-op-to-degraded pipeline: redundant boundaries with stale/IDLE worker, no
fresh plan, mis-referenced divergence gates). It does NOT shorten the open-loop window because
the launch + predict depth stay on the action_cost grid. **Confidence 9/10.**

K a multiple of action_cost (e.g. 20 for ac=10) = *longer* window (fewer re-plans) → strictly
worse for fulfill-C. K==action_cost = baseline.

---

## TASK 2 — Prediction-horizon decoupling

**No existing knob** makes the predictor roll fewer than `action_cost` ticks (F4 — grep is
clean; the depth arg is the literal `env->max_counter`).

### Minimal UNIFORM patch sketch (if one wanted to try it)
Two coupled changes, both action_cost-agnostic (a single scalar K applied everywhere):
1. Boundary period: set both the consume gate (3130) AND the launch gate (4121) to
   `min(action_cost, K)` — i.e. **fix the F3 desync first**, drive both from one expression.
2. Predict depth: pass `min(action_cost, K)` instead of `action_cost` to the predictors
   (2939/2941) AND to the budget/wait_until math (3247, 2905) so the worker targets the same
   horizon it will be consumed at.

Would the staged/counter machinery tolerate it? **Yes for free agents** (valid plans, F1/1c).
**But it cannot help fulfill-C's dominant failure mode**: with K=5 and action_cost=10, every
re-plan at an off-grid boundary lands on agents that are mid-primitive (counter=5) → ignored
(F2). The 66% mid-primitive divergence (iter1) is *by construction* unreachable by a
sub-action_cost re-plan. You would shorten the window only for the ~14-17% loc / 9-12% ori
divergence (already the minority), at the cost of 2× worker launches competing for the same
single worker thread (`launch()` waits for the previous worker, 3022-3024) → budget starvation
risk. Net expected gain on fulfill-C: small and likely negative. **This is NOT the lever.**
(Confidence 8/10.)

---

## TASK 3 — LORR_ASYNC_STEP_SINGLETICK relevance

`LORR_ASYNC_STEP_SINGLETICK=1` (1843-1852) switches launch (2938-2942) from the multitick
predictor to `predict_states_after_action_cost` (2435).

**It does NOT predict 1 tick ahead.** The "1-tick" name refers to the *method*, not the
horizon: it applies one ActionModel-oracle resolve (2476) then stamps the result `action_cost`
ticks forward in one shot — `pred.timestep = src.timestep + action_cost` (2533), location moved
at most one cell (2517-2528), `counter=0` for everyone (2534). The multitick variant instead
simulates `action_cost` sequential ticks (2674 loop) with correct staged consumption, W→F
sequencing, and mid-primitive counter tracking.

So SINGLETICK is a **cheaper, less accurate** predictor of the SAME action_cost-ahead state —
it is strictly *worse* prediction quality (the comment at 1827-1838 + iter1 history confirm
multitick is default-on and +148-241% on fulfill-A/B over singletick). It moves the predicted
location by at most one cell over a 10-tick horizon, so for fulfill-C (action_cost=10) it would
*under-predict* movement massively → larger divergence, not smaller. **Worse for fulfill-C, not
better.** It is irrelevant to shortening the window (same horizon) and harmful to accuracy.
**Confidence 9/10.**

---

## TASK 4 — Final ranking (uniform, correct options)

| Rank | Option | Uniform? | Correct (non-corrupting)? | Shortens fulfill-C window meaningfully? | Conf | Risk |
|---|---|---|---|---|---|---|
| 1 | `LORR_STEP_SYNC_RESOLVE_REJ=N` (re-plan on ACTUAL state when worker horizon is infeasible) | Yes (reject-fraction scalar, no map/ac branch) | Yes (calls the proven sync path 3330-3334) | Yes — collapses to SYNC_STEP behavior on hostile boundaries; SYNC_STEP = +97.5% ceiling (iter1) | 8 | thrashing if reject is intermittent (iter2 open question) |
| 2 | Coupled period+depth patch `K=min(ac,K)` (Task 2) | Yes | Yes for free agents | **No** — blocked by F2 mid-primitive (66% of divergence); + worker-starvation risk | 7 | net-negative on fulfill-C, regression risk on A/B |
| 3 | `LORR_STEP_PERIOD=K`, K<ac (as-is) | Yes | Non-corrupting but no-op/degraded | **No** — launch+depth stay on ac grid (F3/F4) | 9 | wasted boundaries, mis-referenced div gates |
| — | `LORR_ASYNC_STEP_SINGLETICK=1` | Yes | Yes | No (same horizon, worse accuracy) → worse | 9 | regression |
| — | wholesale STEP→SYNC_STEP | NOT uniform (hurts A/B: −8% A, −5.5% bos) | Yes | Yes | 9 | breaks A/B/dense — rejected iter1 |

### Bottom line
- **No uniform, correct, code-knob shortens fulfill-C's *effective* open-loop window**, because
  the window length is fundamentally `action_cost` ticks of a *primitive* that cannot be
  interrupted/redirected mid-flight (F1+F2). You cannot shorten the open-loop window of a
  10-tick primitive by re-planning at tick 5 — the agent ignores the new plan (F2).
- The only correct uniform lever is **changing WHAT is planned at each action_cost boundary
  from predicted→actual state** (SYNC_RESOLVE_REJ / SYNC_STEP), not changing HOW OFTEN.
- `LORR_STEP_PERIOD` is a measurement/sweep tool, not a fix; for K<action_cost it is broken as
  a window-shortener (it does not actually re-plan more often, because the launch clock is
  hardcoded to action_cost). If it is ever to be used, the launch gate (4121) and predict depth
  (2939/2941) must be wired to the same period first — and even then F2 caps the upside.

### Code bug noticed (independent of fulfill-C)
`LORR_STEP_PERIOD` is **half-wired**: it overrides the consume boundary (3130) but not the
launch boundary (4121) nor the predict depth (2939/2941). Any sweep with K≠action_cost
silently measures a desynced pipeline, not "STEP at period K". The comment at 3121-3122 calls
it a "sweep tool to find the optimal call frequency in STEP mode" — but it cannot do that
because the worker is never launched at the swept frequency. Recommend either (a) fix the
launch gate + depth to honor the period, or (b) document that K must be a multiple of
action_cost (and even then it only *lengthens* the window). Confidence 9/10.

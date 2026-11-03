# The budget is free, the depth knob was a no-op, and depth is not the lever

`bash verify.sh` re-derives all of it from the 30 raw logs here.

## 1. How much of the second do we actually use? Nobody had measured it.

Only the PLANNER was ever timed. The SCHEDULER runs in the SAME window against the SAME stamp and
may take half of it, and it was never timed at all -- so `busy_after_deadline=0` proved only that we
did not overrun, which is equally true of a planner using 0.1% of its second.

| map | scheduler | planner | window | **util_mean** | util_max | **idle** |
|---|---|---|---|---|---|---|
| maze | **15.2 ms** | 0.4 ms | 15.6 ms | **1.6%** | 8.9% | **984 ms** |
| random | **14.8 ms** | 6.6 ms | 21.4 ms | **2.1%** | 9.1% | **979 ms** |
| room | **42.9 ms** | 1.9 ms | 44.9 ms | **4.5%** | 47.9% | **955 ms** |
| fulfill | **175.8 ms** | 65.3 ms | 241 ms | **24.1%** | 71.2% | **759 ms** |
| orz | 13.0 ms | **381.5 ms** | 394.6 ms | 39.5% | 51.0% | 605 ms |
| ironmini | 10.8 ms | **430.1 ms** | 441 ms | 44.1% | 95.0% | 559 ms |

**The scheduler, not the planner, is the dominant consumer on four of six maps** -- and on fulfill,
the map we lose worst, it reaches **476 ms against the 500 ms half-window it is allowed**. "The
planner has no time" is false. The scheduler is the one at its limit, and it is a serial greedy.

Atlas is single-threaded end to end, so on a 32-vCPU host we use `util/32` of the machine: **1.4% at
best.**

## 2. THE DEPTH KNOB WAS A CEILING. Deeper planning had never been tested.

`HorizonPolicy::resolve()` sets `depth = minimum_actions` (the derived 4) and uses `cap` only to
clamp from ABOVE. `adaptive` was default-OFF and **no env knob could reach it**. So
`LORR_ATLAS_HORIZON` could only ever make the horizon SHALLOWER.

The arms say it plainly: **maze published a byte-identical 32,724 motions at horizon 4, 8 and 12**,
while the banner printed `atlas_horizon=12`. The knob reached the binary, resolved into config, and
moved nothing. `knobs.h` has always documented it as "cap"; the experiments read it as "depth".

**Any prior verdict on planning depth measured through this knob measured nothing.**

## 3. With the ramp woken, depth really rises -- and the order cuts almost all of it

`LORR_ATLAS_ADAPTIVE=1 LORR_ATLAS_HORIZON=12`: depth_mean **5.07-6.41** (was 4), depth_max 12,
drain 144-299 permille. The planner produced **2.6x more motions**.

| map | base | adaptive (depth ~6) | delta | order_cut | OVERSUP |
|---|---|---|---|---|---|
| maze | 262 | **248** | **-5.3%** | 6,165 -> 15,790 | 55.6% -> 62.9% |
| random | 1867 | 1872 | +0.3% | 76k -> 153k | 41.9% -> 51.3% |
| room | 222 | 201 | -9.5% | 33k -> 72k | 33.1% -> 38.0% |
| fulfill | 3046 | 3102 | +1.8% | 541k -> 1,403k | 34.4% -> 48.0% |
| orz | 1076 | 1108 | +3.0% | 604k -> 1,927k | 41.7% -> 59.6% |
| ironmini | 694 | 694 | 0.0% | 330k -> 1,118k | 96.2% -> **97.9%** |

**maze is DETERMINISTIC -- its A/A noise floor is ZERO tasks -- so -5.3% is a real regression, not
noise.** Everything the extra depth produced was cut as OVERSUPPLY and thrown away.

## 4. And the window knob does not exist

`LORR_ATLAS_WINDOW=12` changed nothing: maze's order_cut was byte-identical (15,790) and its tasks
identical (248). `set_window_size(window_actions)` is HARD-DERIVED from the framework cadence with
no override, and the banner reads `atlas_window=4` even in that arm. **A third no-op knob.**

## 5. Why depth cannot be the lever

A 10-tick window at d=3 ticks/action lets a robot run **3.33 actions**. The planner already supplies
**1.9-2.8**. So the entire depth headroom is ~16%, and anything produced beyond 3.33 is
PHYSICALLY UNRUNNABLE -- which is exactly what the order refuses, correctly.

**The fleet is not shallow-planned. It is BLOCKED.** PIBT emits W for a robot it cannot move, and a
W is never staged (`stage_prefix.h:33`), so production falls short of 4 because robots are stuck --
not because the horizon is small.

**The free budget must therefore buy a BETTER joint plan (fewer W), not a DEEPER one.** And the
first place to look is the scheduler, which already spends the most time, is serial and greedy, and
on fulfill is pinned against its half-window cap.

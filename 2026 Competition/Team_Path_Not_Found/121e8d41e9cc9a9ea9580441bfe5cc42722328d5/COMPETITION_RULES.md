# League of Robot Runners — Competition Rules (MUST FOLLOW STRICTLY)

Source: https://www.leagueofrobotrunners.org/rules (+ /instructions, /faq, /problem, /evaluation)
Captured: 2026-07-01. Rules "are subject to change at the discretion of the organisers" — re-check before final submission.
**Main round deadline at capture: ~21d 23h remaining → on/around 2026-07-23.**

## Hard rules (verbatim intent — violating any of these = immediate disqualification)

1. **Do NOT modify the start-kit** except the files explicitly designated as user-editable in the
   start-kit instructions. (Rules §25; FAQ: "Can I modify the start kit code? No, except for the
   bits that we explicitly tell you to modify.")
2. **Do NOT modify or interfere with start-kit/system functionality** — timing, input reading,
   output writing, etc. (Rules §26).
3. **Do NOT manipulate shared environment/task/plan/state data** to distort the behaviour of any
   default component (default planner/scheduler/executor). This applies to Scheduling, Execution,
   and Combined tracks. (Rules §27).
4. **Output only through the official track APIs.** Disallowed: injecting/deleting/rewriting
   internal data to force outcomes not produced via the official APIs. (Rules §28–31).
   - Scheduling (disallowed): writing fake tasks / overwriting `env->task_pool` to redirect the
     default planner. → Return a valid schedule via `plan()` ONLY.
   - Execution (disallowed): tampering with planner/environment state to steer motion or bypass
     the planning/execution interface.
5. **Do NOT interfere with, hijack, or misappropriate the evaluation system/server.** (Rules §32).
6. **Function signatures of the fixed APIs must not be changed** (Prepare_Your_Submission.md §226–261).
7. **Do NOT rename** the `pyMAPFPlanner`, `pyTaskScheduler`, `pyExecutor` classes or their method
   signatures (Python_Interface.md §149).
8. **No time-banking.** Finishing a timestep early is fine, but you cannot bank saved time for more
   timesteps — evaluation is a fixed planning horizon in timesteps. (FAQ).
9. **One team = one GitHub account.** Cannot be on more than one team. (FAQ).
10. Submissions become **public under an open-source license** at competition end; organisers review
    all implementations. All organiser decisions are final. Abide by the **ICAPS Code of Conduct**.

## What we ARE allowed to edit (this project — Python Task Scheduling track)

From `Python_Interface.md`:
- `python/user_scheduler/pyTaskScheduler.py`  ← **our scheduler (`plan()`) — the file we work in**
- `python/user_planner/pyMAPFPlanner.py`       (planner track)
- `python/user_executor/...`                    (executor track)
- "You only need to edit the three files under `user_planner/`, `user_scheduler/`, `user_executor/`."
- `python/common/` is the **bridge layer — DO NOT MODIFY**.

Fixed C++ API files (signatures locked; default impls live here — treat as read-only for our track):
- Scheduler: `inc/TaskScheduler.h`, `src/TaskScheduler.cpp`
- Planner:   `inc/MAPFPlanner.h`, `src/MAPFPlanner.cpp`
- Executor:  `inc/Executor.h`, `src/Executor.cpp`

## Scheduler validity constraints (Task Scheduling track)

Every `plan()` call must return a schedule for **every** robot (or explicit "no assignment"), and:
- assign only **revealed** tasks; only **unallocated** tasks;
- never assign the same task to two robots; never assign completed/invalid tasks;
- return quickly (planning time runs while the simulation clock advances — see below).

## Timing model (do not fight it)
- 1 timestep is wall-clock bounded; `min_planner_communication_time` = 250–5000 ms between plan updates.
- `system_timestep` may advance **during** `Entry::compute()` — time is NOT frozen while planning.
- Offline preprocessing limit: 30 min/map, not counted in score. Online planning must be fast.

## Scoring (context, not a rule)
- Per instance: `your_completed_tasks / best_known_completed_tasks`; total = sum over 12 instances.
- Leaderboard is relative to a virtual best; your score can drop if someone beats the best-known.

## Our commitment
We build improvements ONLY inside the user-editable scheduler file, returning valid schedules
through the official `plan()` API. No touching timing, I/O, the bridge, env/task/plan state, or any
default component internals. When in doubt, treat it as read-only and ask.

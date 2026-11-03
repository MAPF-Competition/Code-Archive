---
name: lorr-rules
description: Official LoRR competition rules and code of conduct (from leagueofrobotrunners.org/rules)
metadata: 
  node_type: memory
  type: project
  originSessionId: 8517732b-251d-41c7-bd3b-5825a7b31d38
---

> ⚠️ **These 11 rules are the WHAT. For the HOW — which files we may actually write, how the rules are
> ENFORCED (the evaluator physically OVERWRITES every protected file with the start-kit original), and the
> traps that silently zero a submission — read [[lorr-submission-compliance]] FIRST.** We violated rules 5
> and 7 for 80+ iterations without noticing, and the repo as of 13 Jul 2026 would score **ZERO** — it does
> not even build under evaluation conditions.

Official rules from https://www.leagueofrobotrunners.org/rules (recorded 2026-07-03). These constrain everything we code for the competition:

1. Organisers/sponsors/advisers can't participate or help prepare submissions.
2. Performance judging is done by the organisers.
3. Submissions (source code) are made public after results are announced.
4. Submissions released under a participant-chosen open license (MIT, AGPL3, Apache, BSD3, CC0, EPL, GPL3, GPL2, LGPL, MPL, CC-BY-NC; similar licenses negotiable).
5. **No modifying start-kit code except files explicitly allowed** by competition instructions.
6. **No interfering with start-kit/system functionality**: timing, input reading, output writing, etc.
7. **No manipulating shared environment/task/plan/state data to distort default components** (in Scheduling, Execution, and Combined-with-defaults tracks):
   - Disallowed: injecting/deleting/rewriting internal data to force outcomes not produced through the official track APIs (e.g., writing fake tasks or overwriting `env->task_pool` to redirect the default planner; tampering with planner/environment state to steer agents or bypass the planning/execution interface).
   - Allowed: returning outputs through the official APIs only (valid schedules from the scheduler; valid plan-processing/GO-STOP commands from the executor).
8. No interfering with / hijacking the evaluation server.
9. Organising committee decisions are final.
10. Rule breaches → possible immediate disqualification.
11. Rules can be amended at organisers' discretion.

Questions: league-of-robot-runners [at] googlegroups.com.

**Code of conduct:** the [ICAPS code of conduct](https://www.icaps-conference.org/icaps-code-of-conduct/) applies to all communications/interactions; breaches can mean disqualification (report to Daniel Harabor, daniel.harabor@monash.edu).

Related: [[lorr-competition-overview]], [[lorr-startkit-interface]].

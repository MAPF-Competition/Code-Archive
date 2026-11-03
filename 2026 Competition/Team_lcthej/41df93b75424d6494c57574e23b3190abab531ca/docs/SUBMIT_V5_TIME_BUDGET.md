# Submit V5: Time Budget Scheduler Cap

`submit_v5_time_budget_10ms` tested a separate optimization surface after the `scheduler_fast_v1` family failed online. It preserved baseline scheduler assignment logic but capped the scheduler wrapper at 10 ms.

## Online Probe From `3676e45`

Submission `6a3e51e1fd88f59fbb222c35` on Main Combined evaluated commit `3676e452759265bd1de5897c0198c632c43a9c42`.

Compared with the `9090b4d` anchor:

- total tasks decreased from 65340 to 26356;
- total score decreased from 4.206 to 2.580;
- `bos` dropped from 6224 tasks to 610;
- `fulfill-A` dropped from 10386 tasks to 554;
- `fulfill-B` dropped from 18670 tasks to 2527;
- `fulfill-C` dropped from 5464 tasks to 748.

Decision: do not resubmit v5, and do not run the tighter v6 5 ms sibling. The cap starves default scheduler assignment on hidden city/warehouse-style instances. Freeing planner time does not help when too few useful task assignments are produced.

For raw map results and analysis, see `docs/online_submissions/2026-06-26_6a3e51e1fd88f59fbb222c35.md`.

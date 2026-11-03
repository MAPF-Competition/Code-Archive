# GG ENABLE vs DISABLE — PRIORITY_TPG E-track (fulfill-A/B), 2026-06-30

Frame: planner=DEFAULT(stock TFOG) + planner_mode=DEFAULT + scheduler=DEFAULT + executor=PRIORITY_TPG (#42), 10k ticks, real pDelay.
Axis: --guidances DISABLE ENABLE. baseline=DISABLE(#42). p2xt16 (p4 OOM'd ENABLE).

Verdict: GG=ENABLE стабильно ухудшает — fulfill-A AVG -2.70%, fulfill-B AVG -0.92% (within-run Δ устойчива в run2/run3).
GG executor'у не нужен; DISABLE правилен. Подробно — solution/readme/executor/results.md §2026-06-30.

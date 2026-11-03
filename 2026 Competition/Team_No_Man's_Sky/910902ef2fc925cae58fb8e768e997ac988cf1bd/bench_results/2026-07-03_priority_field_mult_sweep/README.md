# planning-34: тюнинг PRIORITY_FIELD на fulfill-A/B (2026-07-03)

Конфиг всех прогонов: EPIBTX d3, TOPK_HUNGARIAN_GREEDY(BACKGROUND), executor CONFIG,
GG ENABLE, `--priority-fields PROGRAM`, 10k тиков, p4×t16, plan-budget per-scenario
(A 5000ms / B 900ms), delay real. Полный разбор: `solution/readme/planners/results.md`,
секция «2026-07-03 — PRIORITY_FIELD тюнинг».

Файлы:
- `sweep1_salvaged.csv` — свип INTERSECTION_MULT {1,2,5,10,30,100}; 4 ячейки B убиты
  teardown'ом сессии (SIGTERM удалённому процессу до записи CSV), спасено из out.json.
- `sweep2_extend.csv` — добор B + расширение {5,30,100,300,1000}.
- `sweep3_tee_tunnel.csv` — классы TEE {1,10,100} × TUNNEL {1,3} при ix=100 (негатив).
- `sweep4_decay_modes.csv` — AgentPriority DECAY {0.5,0.8,0.95} × {PEAK,EMA} при ix=100.
- `sweep5_decay_refine_nextwp.csv` — DECAY {0,0.25,0.35,0.5} × PRIORITY_BASE_NEXT_WP {0,1}.
- `sweep6_link.csv` — LINK {30,100} × DECAY {0,0.5} (негатив; links=1706 подтверждён логом).
- `confirm_run1.csv` — финал {ix 10,100} × {decay 0,0.5}.

Итог: новые дефолты INTERSECTION_MULT=100 + priority_field_decay=0.5 →
fulfill-A +3.3%, fulfill-B +0.9% (Σ +1.9%) vs старого дефолта ×10;
vs выключенного поля A +15.7% / B +8.8%. Флагман байт-в-байт (поле default DISABLE).

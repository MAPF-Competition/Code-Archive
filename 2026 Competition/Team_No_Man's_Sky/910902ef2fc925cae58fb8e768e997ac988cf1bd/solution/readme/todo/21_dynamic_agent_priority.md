# Динамическая система приоритетов агентов (развитие PriorityField)

## Отправная точка — доказанный выигрыш статического поля (2026-07-02, planning-27)

Поле per-cell множителей приоритета (`PriorityField`, режимы DISABLE/ENABLE/FILE/PROGRAM,
слой "agent priority" в editor.html): PROGRAM-построитель на WAREHOUSE размечает
перекрёстки туннелей (4 ортогональных соседа свободны, ≥3 диагоналей — стены; 1860 клеток
на fulfill-карте) множителем ×10; применение — `robot_power[r] *= field[pos_r]` в
[`recompute_order_and_power`](../../src/planner/epibtx/epibtx.cpp) ПОСЛЕ всех
power-модификаторов. **Результат (EPIBTX d3, TOPK BACKGROUND, GG ENABLE, 10k, p4×t16,
delay real, 2 прогона, разброс ≤0.71%):**

| scen | DISABLE r1/r2 (mean) | PROGRAM r1/r2 (mean) | Δ mean |
|---|--|--|--:|
| fulfill-A | 20370/20349 (20360) | 22883/23046 (22964) | **+12.80%** |
| fulfill-B | 30469/30552 (30510) | 32865/32929 (32897) | **+7.82%** |

Механизм подтверждён: агент на перекрёстке строится раньше «паровозика» и успевает
свернуть. Детали: [`planners/results.md`](../planners/results.md),
[`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md), todo/20.

## Задачи (юзер)

### A. Перенести на другие карты
- **iron** — тоже коридорная (op_weight-only GG): тот же PROGRAM-детект перекрёстков,
  замер p4×t16 10k. Внимание: у iron ClusterPDB/HM-специфика, но поле ортогонально HM.
- **orz (GAME)** — узкие «горлышки» (детект уже есть в `set_game`: free<30% в R=3);
  кандидат-разметка: клетки-входы горлышек. Замер серийно p1×t16.
- **maze/room** — узкие пересечения есть; rand — вероятно нет (open), проверить дёшево.
- Свип множителя на fulfill: {3, 30, 100} (10 взят первым выстрелом и уже дал +12.8%).
- Ручная докраска поверх PROGRAM в editor.html (слой "agent priority") на местах,
  где heatmap показывает hot-wait, но детект молчит.

### B. Per-agent динамический приоритет (агент «плохо ходит» → модулировать)
Сигналы уже есть в коде:
- `epibtx_deadlock_state().consec_wait_per_agent` — длина серии WAIT
  (используется obj_stuck_flatten / stuck_tiebreak — [`epibtx.cpp`](../../src/planner/epibtx/epibtx.cpp),
  recompute_order_and_power);
- прогресс к цели за окно: дельта HM-dist за последние K тиков (нет готового,
  дёшево накапливать в deadlock-state);
- executor-сигналы agents_stuck (series).
Эксперимент ОБА ЗНАКА (юзер: неочевидно, понижать или повышать):
- **понизить** плохо идущему (power×γ<1): он лучше уступает — гипотеза «не мешай потоку»;
  риск: закрепить голодание (стоящий стоит вечно) — смотреть zero_task_pct/starvation;
- **повысить** (γ>1): «вытащить» застрявшего — это уже частично делает stuck_flatten
  (power=1.0 при thr) — новый рычаг = непрерывная функция от стажа застревания
  вместо ступеньки, и/или модуляция ПОВЕРХ поля клеток.
Реализация: множитель `agent_dynamic_priority[r]` в recompute_order_and_power рядом с
PriorityField-домножением; env-knobs форма/знак/окно; default-off.
Структурное обобщение (выделенный persistent-трекер + обязательная валидация на
EPIBTX_LNS, где power = веса objective) — задача
[24](24_agent_weighting_structure.md).

### C. Динамическая ЗОНА приоритетов (алгоритм сам находит клетки)
«Алгоритм видит, в каких клетках агенты плохо ходят, и поднимает там приоритет»:
- Сигнал: онлайн-аккумулятор wait/стоп-событий по клеткам — УЖЕ ЕСТЬ аналоги:
  movement_heatmap (spatial-spread, память project_heatmap_spread_state), stuck-радиус
  DHM (`stuck_collect/apply` в EpibtxConfig), executor headguard/stuck.
- Механика: `PriorityField` становится обновляемым — BACKGROUND-пересчёт каждые K тиков
  (паттерн DHM: owner-thread, память project_dijkstra_dynamic_hm): клетки с
  wait-давлением выше порога × топология (узость/перекрёсток) → множитель из формулы
  (cap!). По сути «климат» вместо статической карты.
- Отличие от DHM: DHM штрафует ПУТЬ (эвристику), зона приоритета меняет ПОРЯДОК
  ЗАХВАТА ресурсов — ортогональные рычаги, можно совместно.
- Осторожно: положительная обратная связь (подняли приоритет → больше движения →
  больше wait соседям → расползание зоны) — нужен decay + cap; мерить статику-vs-динамику
  честно (динамика должна бить статический PROGRAM, а не только DISABLE).

## Тест-протокол
fulfill-A/B и iron p4×t16, orz p1×t16, dense p64×t1; 10k, GG ENABLE, delay real; 2 прогона
на вывод. Базы сравнения: (1) DISABLE, (2) **статический PROGRAM** (динамика обязана бить
его, иначе не окупается). Вердикты в [`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md)
+ [`planners/results.md`](../planners/results.md).

**Связанное:** [20_fulfill_intersection_priority.md](20_fulfill_intersection_priority.md)
(статическое поле, сделано), [19_fulfill_corridor_flow.md](19_fulfill_corridor_flow.md)
(направление потока — соседний рычаг), память [[project-agent-priority-field]],
[[project_heatmap_spread_state]], [[project_dijkstra_dynamic_hm]].

# iter1 ВЕРДИКТ: стенд-скор ПРОТИВОРЕЧИТ throughput — gate ОТКЛОНЁН

## Real-sim A/B (truth-test)
`run_remote.sh --scenarios fulfill-B --threads 16 --parallel 1 --steps 10000
--env-sweep LORR_EPIBTX_SCORE_GATE_WAREHOUSE=0,1` (flagship CONFIG_DEFAULT, DHM on, budget 900ms).

| конфиг | стенд one-step score | **real throughput (finished tasks, 10k тиков)** |
|---|---|---|
| gate OFF (baseline) | fulfill-B +427501 | **34669** (throughput 3.47) |
| gate ON | fulfill-B +805715 | **2400 (−93%!)** (throughput 0.24) |

Метрики gate=1: `wait_share 0.13→0.90`, `epibtx.recursion_avg 2430→144712` (×60!),
`motion_ratio 0.80→0.087`, node-miss 0→100%. Агенты на 90% СТОЯТ.

## Вывод (КРИТИЧЕСКИЙ, опровергает премиссу задачи)
**Стендовый one-step score АНТИ-коррелирует с throughput на warehouse.**
- Метрика стенда `Σ(smart_dist(0)−smart_dist(desired))·power` штрафует backward-ходы. Но
  PIBT НАМЕРЕННО делает sacrificial backward-ходы, чтобы расшить заторы — это и есть
  «отрицательный score». Они НЕОБХОДИМЫ для throughput.
- consider-gate (отказ от net-ухудшающих push'ей в жадной фазе) убирает эти ходы →
  one-step score растёт (+1.8M на fulfill-A), но агенты застревают (90% wait) →
  throughput рушится (34669→2400).
- Значит **«отрицательный скор EPIBTX» — НЕ провал планера.** Конфиг с отрицательным
  стенд-скором имеет ХОРОШИЙ throughput; «починка» скора его УБИВАЕТ.

## Действия
- ❌ consider-gate + score-floor ОТКЛОНЕНЫ (откатан epibtx.cpp до pre-gate).
- ❌ mt-0 (master-budget cap) откатан: тоже нельзя валидировать на стенде (метрика
  невалидна для throughput), а MT-workers используют тот же consider() → подозрителен.
- ✅ Оставлено: tooling `--env` в epibtx_snapshot_bench.py (полезно), вся история iter1.
- Стенд годен для: детерминированной проверки reservation-модели (bit-exact repro),
  таймингов solve. НЕ годен как throughput-прокси на плотном warehouse.

## Что дальше (для throughput-улучшения нужен ДРУГОЙ подход)
- Улучшения EPIBTX/LNS/MT надо мерить throughput'ом через `run_remote.sh` (~15-17 мин/свип
  на fulfill-B 10k), НЕ стенд-скором.
- Нет подтверждённого throughput-дефицита: base EPIBTX на fulfill-B = 34669. Нужен
  референс (лидерборд/цель), чтобы понять, есть ли что чинить.
- Кандидат-идеи из workflow, НЕ завязанные на one-step score (напр. mt-0 budget-cap,
  congestion-routing), требуют real-sim валидации перед любым шипом.

## Throughput-характеристика семейства (fulfill-B, real sim, 10k тиков, flagship CONFIG)
`run_remote.sh --scenarios fulfill-B --planners EPIBTX EPIBTX_LNS PEPIBTX_LNS2 --threads 16 --parallel 1 --steps 10000`
| planner | finished tasks | вердикт |
|---|---|---|
| EPIBTX (base) | 29668 | база |
| EPIBTX_LNS | **34712** | **+17% над base** — LNS-рефайнмент РЕАЛЬНО помогает throughput на warehouse |
| PEPIBTX_LNS2 | **КРАШ** (нет валидного out.json, только частичный .predict.ndjson 139KB, wall~1001s) | реальный баг |

Выводы:
- Семейство EPIBTX/LNS здорово на throughput; LNS — корректный flagship (+17%). «Отрицательный
  стенд-скор» к throughput-проблеме не относится (подтверждено).
- **Единственная реальная "планер не справляется" проблема — PEPIBTX_LNS2 крашится на fulfill-B**
  (warehouse, 5000 агентов, 10k тиков): отработал ~1001s, не выдал финальный out.json. Это
  настоящий баг 3-го целевого планера (ср. MEMORY project_pepibtx_lns2_state: iron-краш не решён).
  Сигнал краша (assert/segfault/OOM) в собранных логах не найден — нужен прогон со stderr-захватом.
- Следующий шаг: воспроизвести MT-краш с backtrace, найти корень, починить.

## ПОПРАВКА (2026-06-15): «анти-корреляция» — ОШИБКА, это был thrashing-баг гейта
Пользователь резонно усомнился в −93%. Перепроверка summary-стат (per-tick out.json уже
перезатёрт следующим прогоном — вывод по CSV, не по raw-логам):
- gate=1 vs gate=0: exit code 0 (НЕ краш); planner.epibtx.calls одинаково (3334);
  **solve_ms_avg 234→243, solve_ms_max 258→274 (≈ то же)**; НО **recursion_avg 2430→144712 (×60)**,
  planned_wait_share 0.11→0.90, motion_ratio 0.80→0.08.
- **60× работы за +4% wall-времени физически невозможно, если solve НЕ упирается в дедлайн.**
  Вывод: gate'нутый solve THRASH'ит (continue на каждый net-ухудшающий reject → взрыв рекурсии),
  упирается в per-tick deadline и БЕЙЛИТ, не достроив агентов → ~90% остаются на WAIT seed →
  коллапс throughput. Это performance/implementation-баг МОЕЙ реализации, НЕ свойство объектива.
- **Решающий контр-довод:** EPIBTX_LNS оптимизирует ТОТ ЖЕ one-step score (правильно — post-greedy
  destroy/repair) и даёт **+17% throughput**. Значит one-step score скорее ПОЛОЖИТЕЛЬНО коррелирует.
→ Снимаю заявление «стенд-скор анти-коррелирует с throughput». Правда: one-step score — крудный и
  ГЕЙМАБЕЛЬНЫЙ прокси (мой багнутый gate накрутил его, угробив throughput), но не анти-коррелирует.
  Корень нужно подтвердить диагност-прогоном (gate=1 + лог build_timeout/agents_built), но
  LNS-данных уже достаточно для снятия вывода. Задача «метрика получше» → NEXT_SESSION_METRIC_PROMPT.md.

## ФИНАЛ (2026-06-15): диагностика на малых картах — это ОБЪЕКТИВ, НЕ таймаут
Тест: `run_remote.sh --scenario simple tunel dense --planners EPIBTX --steps 10000
--env-sweep LORR_EPIBTX_SCORE_GATE=0,1` (base EPIBTX, БЫСТРЫЙ — без LNS-спина). gate0→gate1 throughput:
- **tunnel-10..24: −95%…−99%** (solve_ms=0.0мс!, planned_wait 0.39→0.99)
- maze-A −75% (solve 0.8мс), room-A −58% (solve 11мс), room-B −18%, maze-B −74%
- simple-3/6/7: −51%/−64%/−87%; simple-1/4 ~neutral/+
- **rand-A +9%, rand-D +8%** (ОТКРЫТЫЕ random — гейт нейтрален/помогает); rand-B −3%, rand-C −9%
ВЫВОД: solve_ms КРОШЕЧНЫЙ (0–55мс) → планер НЕ таймаутит, успевает отдать план. Но
DELIBERATELY планирует 80–99% WAIT (planned_wait_share) → дедлок. Хуже всего на ТУННЕЛЯХ (−99%):
там для прохода нужен sacrificial backward-ход (один агент отступает, чтобы другой прошёл) — гейт
их net-worsening'ом запрещает → все стоят. На ОТКРЫТЫХ random sacrificial-ходы не нужны → нейтрально/+.
→ Это ОБЪЕКТИВНАЯ/алгоритмическая проблема гейта (запрещает congestion-resolving ходы), НЕ
таймаут/thrashing. Моя предыдущая поправка («таймаут») ОШИБОЧНА; первичная интуиция (объектив) верна.
Согласование с LNS +17%: LNS применяет consider() как POST-greedy рефайн (сохраняет sacrificial
структуру базового плана) → помогает; гейт применяет его ВО ВРЕМЯ конструкции (не даёт структуре
сложиться) → коллапс. Один и тот же objective, разное место применения → противоположный throughput.
Для метрики (NEXT_SESSION_METRIC_PROMPT): метрика НЕ должна награждать выбрасывание sacrificial
ходов (они выглядят net-negative одношагово, но НУЖНЫ для throughput) — нужна congestion/multi-step-aware.

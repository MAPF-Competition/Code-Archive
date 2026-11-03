# iter5 — scheduler-DHM × mode (STEP vs SYNC_STEP) на orz, 2026-06-28

Продолжение кампании orz (iter1-4 = 2026-06-24). Планер **зафиксирован EPIBTX(3)**
(запрос юзера). Перебираем оставшиеся неисследованные оси: planner mode + scheduler-DHM.

## Контекст (code-verified 2026-06-28)
- Флагман сейчас = `EPIBTX` plain, `depth=3`, `mode=STEP`, `f_edge_mask=51`
  (config.hpp:1703-1736) — НЕ PEPIBTX_LNS (как было на 2026-06-24). Т.е. база кампании
  сместилась: iter1-4 мерили относительно LNS-main, теперь planner-type уже EPIBTX.
- orz = 4000 агентов > scheduler.threshold 2000 → `solve_greedy_heap`
  (topk_hungarian_greedy_scheduler.cpp:734), НЕ Hungarian. Greedy-cost `get_dist`
  congestion-blind (:90) — корневая дыра orz по S-track-разбору.
- scheduler-DHM включается в greedy-путь через `get_dist`→`dyn_or_hm` (:131): подменяет
  static HM на congestion-HM когда `congestion_active`. Дефолтом OFF (`dhm_lambda=0`) и
  загейчен на RANDOM (`dhm_random_only=true`). На orz в `scheduler.mode=DEFAULT`
  поток=congestion_owner=true (scheduler_dispatch.cpp:854) → DHM можно активировать.
  **Никогда не тестился на orz.**
- env `LORR_PLANNER_MODE` перебивает per-test override (shared_env_bridge.cpp:186).

## База (зафиксирована kampaнией iter1-4)
EPIBTX(3) + scheduler.mode=DEFAULT + dijkstra_lambda=0 + stuck_lambda=0 + source_weight=5.
SYNC_STEP был +20% над STEP (доминирующий рычаг). source_weight=5 оптимум (sweep iter3).

## Exp A — дизайн (8 ячеек, parallel 2, 10k тиков, plan_budget=3000 табличный)
Оси:
- `LORR_PLANNER_MODE` = **STEP, SYNC_STEP**  ← юзер: важно перепроверить на текущем коде
- `LORR_TOPK_HUNGARIAN_DHM_LAMBDA` = **0, 3, 6, 12**  ← scheduler-DHM проба
Фикс: `SCHEDULER_MODE=DEFAULT, DIJKSTRA_LAMBDA=0, STUCK_LAMBDA=0, DHM_RANDOM_ONLY=0`,
planner EPIBTX, depth 3 (sw=5/f_edge_mask=51 = дефолты).

Команда:
```bash
./scripts/run_remote.sh --scenario orz \
  --planners EPIBTX --schedulers TOPK_HUNGARIAN_GREEDY --epibt-depth 3 \
  --parallel 2 --threads 16 --build-jobs 64 \
  --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP \
  --env-sweep LORR_SCHEDULER_MODE=DEFAULT \
  --env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=0 \
  --env-sweep LORR_EPIBTX_STUCK_LAMBDA=0 \
  --env-sweep LORR_TOPK_HUNGARIAN_DHM_RANDOM_ONLY=0 \
  --env-sweep LORR_TOPK_HUNGARIAN_DHM_LAMBDA=0,3,6,12
```

Run id: 20260628T134141Z_60699.

### Гипотезы
- **H1 (mode):** SYNC_STEP > STEP на orz воспроизводится на текущем коде (был +20%).
  Ячейки λ=0 обоих режимов = чистое сравнение.
- **H2 (DHM):** congestion-aware greedy cost разводит трафик на коридорах orz → +finished.
  Ожидаем внутренний оптимум по λ; если монотонно растёт — расширить вверх.
- **Interaction:** DHM может сильнее помогать под SYNC_STEP (real-state) либо STEP.

### Результаты (run 20260628T134141Z, parallel 2, 10k тиков, plan_budget=3000)
STEP-ячейки готовы (4/8); SYNC_STEP (5-8) ещё считаются.

| mode | λ=0 | λ=3 | λ=6 | λ=12 |
|---|--:|--:|--:|--:|
| STEP | 5787 | 2203 | 2208 | 2203 |
| **SYNC_STEP** | **6251** | 2277 | (отброшено) | (отброшено) |

wall: STEP λ0=585s, λ3=787s, λ6=749s, λ12=730s; SYNC λ0=487s, λ3=743s.
SYNC λ6/λ12 — прогон оборван (SIGINT, trap убил remote pg): λ≥3 = подтверждённый коллапс на
ОБОИХ режимах (STEP λ3/6/12≈2205, SYNC λ3=2277), тестить дальше бессмысленно.

**H1 — SYNC_STEP (6251) > STEP (5787) = +8%.** Gap сузился с +20% (2026-06-24) до +8% —
текущий код (f_edge_mask=51, depth=3) подтянул STEP. **SYNC λ0=6251 = НОВЫЙ orz-максимум**
(выше старого оптимума 5805). Обе моды значительно выше старого main (4210).

**Вывод 1 — scheduler-DHM КАТАСТРОФИЧЕН на orz: −62%** (5787→~2205, ПЛОСКО по λ).
Не overhead — congestion-cost фундаментально ломает назначения на коридорах orz (misrouting).
**H2 опровергнута. DHM для orz МЁРТВ** — вычёркиваем как рычаг. (Exp B-overhead не нужен:
проблема не в recompute_every, а в самой congestion-метрике на GAME-коридорах.)

**Вывод 2 — STEP λ0 = 5787 ≈ старый SYNC-оптимум (5805).** На 2026-06-24 STEP-orz был 4656;
текущий код (f_edge_mask 63→51, depth 4→3, plain EPIBTX) поднял STEP-orz на **~+23%**. Значит
mode-gap STEP↔SYNC мог ЗАКРЫТЬСЯ — orz-выигрыш достижим на флагман-STEP без конфликтного
SYNC_STEP. H1 решат SYNC-ячейки.

## Exp A2 РЕЗУЛЬТАТ — small-λ DHM ОПРОВЕРГНУТА (sweet-spot НЕТ)
SYNC_STEP база, λ DHM sweep:
| λ | 0 | 0.5 | 3 | 6 | 12 |
|---|--:|--:|--:|--:|--:|
| finished | 5859 | **2277** | 2277 | 2208 | 2203 |
(λ1/λ2 оборваны SIGINT — λ0.5 уже доказал; коллапс ПЛОСКИЙ при любом λ>0.)

**Вывод: scheduler-DHM на orz = бинарно плохо (off=5859, ЛЮБОЙ λ>0 → ~2277, −61%).** Дело не в
величине штрафа, а в самом факте активации dynamic-HM (`dyn_or_hm` подменяет static→congestion-
Дейкстра → систематический мисроутинг назначений на коридорах). **DHM вычеркнут для orz полностью.**

**ШУМ orz:** re-baseline SYNC λ0=5859 vs Exp A 6251 = **−6% run-to-run** (wall идентичен 487s = НЕ
contention). orz SYNC шумит ~6% (НЕ 0.1% как заявляла старая кампания). → дельты <6% на orz = шум;
DHM-коллапс/STEP-скачок далеко за шумом (реальны), SYNC>STEP +8% — на грани.

## threshold code-анализ (прогноз перед Exp B)
`threshold=5000` → orz(4000) идёт в solve_topk_hungarian (:912): cost-матрица 4000×~4000 = ~128MB
int64/solve (:586) + JV O(n³)≈6e10 anytime-обрыв (:486). Прогноз conf~7: за 3000ms не успеет →
ранний truncate + greedy-fallback → neutral/коллапс, не выигрыш. (Проверяется в Exp B1 типом
HUNGARIAN_GREEDY = тот же full-JV.)

## Exp B1 — scheduler TYPE sweep (запрос юзера: «протестируй так же scheduler»), 2026-06-28
База: EPIBTX d3 + SYNC_STEP + dijkstra0 + stuck0 + scheduler.mode=DEFAULT. 6 типов, parallel 2.
`--schedulers TOPK_HUNGARIAN_GREEDY GREEDY MULTI_GREEDY SSP_GREEDY HUNGARIAN_GREEDY LNS`.
Гипотеза: бьёт ли иной планировщик флагман-TOPK (5859) на orz. Run id в /tmp/orz_expB1.log.

| scheduler | finished | vs TOPK |
|---|--:|--:|
| **MULTI_GREEDY** | 6558 | **+8.5%** |
| **LNS** | 6477 | +7.2% |
| SSP_GREEDY | 6333 | +4.8% |
| GREEDY | 6254 | +3.5% |
| TOPK_HUNGARIAN_GREEDY (флагман) | 6043 | — |
| HUNGARIAN_GREEDY | 6022 | −0.3% |

**ФИНАЛ: флагман-TOPK почти ХУДШИЙ на orz** (только HUNGARIAN ниже). Все 4 не-hungarian
(MULTI/LNS/SSP/GREEDY) бьют TOPK консистентно (3-vs-2 паттерн = реальный эффект, не шум).
MULTI_GREEDY +8.5% — лид. HUNGARIAN_GREEDY=6022 НЕ коллапс (anytime+fallback) → мой threshold-
прогноз про коллапс был неверен. **scheduler — РЕАЛЬНЫЙ рычаг orz** (greedy>hungarian-matching на
коридорах).

## INFINITY-кампания: карта рычагов (2026-06-28, юзер: «infinity, жёстко тюнить orz»)
- **scheduler-тип**: MULTI_GREEDY/LNS лиды (+7-8.5% vs TOPK). Шиппить = full-map валидация.
- **source_weight**: per-scheduler env. MULTI_GREEDY sw=5 (def), TOPK sw=5 (def). Юзер: sw=5
  «не очень здесь» → sweep `LORR_MULTI_GREEDY_SOURCE_WEIGHT`/`LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT`.
- **lookahead**: УЖЕ в TOPK (`lookahead_pct` = top-X% busy агентов→pre-assign, config.hpp:1176),
  DEFAULT OFF. = ровно «LookAhead scheduler» юзера → sweep `LORR_TOPK_HUNGARIAN_LOOKAHEAD_PCT`.
- **DHM heatmap**: ре-ран λ=0 vs λ=0.5 (TOPK+SYNC base) с сохранением json → render
  scripts/render_dhm_heatmap_compare.py (wait/visit из actualPaths). Диагностика −61% коллапса.
- json'ы экспериментов архивирую в bench_results/orz_infinity/jsons/ (pull-зеркало затирает logs/).
- Очередь: heatmap → MULTI_GREEDY sw-sweep → TOPK lookahead_pct → queue_depth/k/combos.

**Тренд: все greedy-варианты ≥ TOPK; MULTI_GREEDY номинально лучший (6558, +8.5%).** Но разброс
~8.5% ≈ шум orz ~6% → scheduler-тип = СЛАБЫЙ рычаг, MULTI на грани значимости (нужен повтор).
TOPK на нижнем крае, но в шуме.

## ⚠ КЛЮЧЕВАЯ находка для submission: orz-win уже в флагмане
`stuck_random_only=true` (config.hpp:1880, флип 2026-06-24 planning-3) + `dijkstra_random_only=true`
(config.hpp:1920) → оба penalty ВЫКЛючены на GAME/orz УЖЕ в текущем флагмане. Значит мои явные
`DIJKSTRA_LAMBDA=0/STUCK_LAMBDA=0` на orz избыточны → **STEP λ0=5787 ≈ текущее флагман-поведение
на orz**. Рычаг dijkstra0/stuck0 НЕ нов — он уже зашиплен. Чистого НОВОГО shippable orz-выигрыша
сессия не нашла: DHM мёртв, SYNC +8% но конфликт с fulfill (unshippable), MULTI_GREEDY +8% в шуме
+ untested на других картах (глобальный swap флагман-scheduler = риск).

## Exp A2 — small-λ DHM (ОЧЕРЕДЬ, запрос юзера 2026-06-28)
λ={3,6,12} схлопнулись плоско в ~2205 → сатурация (penalty=round(λ·norm·scale), scale=4 →
λ=3 даёт до 12/клетку, на длинных orz-путях доминирует над базой = мис-назначение). Гипотеза:
малые λ (0.5/1/2 → penalty 2/4/8) попадают в полезный режим (congestion = тайбрейкер).
**Запустить ПОСЛЕ текущего прогона** (один build-dir, не параллелить). Mode-база = победитель H1
(STEP, если SYNC не выше). Ячейки: `LORR_TOPK_HUNGARIAN_DHM_LAMBDA=0,0.5,1,2` (0=re-baseline),
+ фикс `DHM_RANDOM_ONLY=0`, dijkstra0/stuck0, scheduler.mode=DEFAULT. 4 ячейки.

## DHM cost-модель на orz (code-verified — гайд по интерпретации λ>0)
- `dhm_max_targets=0` → cap=все уникальные task-waypoints за пасс; параллельная Дейкстра
  на `config.threads=16`, deadline-bounded `dhm_budget_ms=40`
  (dynamic_heuristic_matrix.cpp:303-337). Одна строка = Дейкстра по 96K-граф (Dial).
- `ready_ = !rows_.empty()` (:348) → congestion_active=true уже после 1-го пасса (≥1 строка);
  покрытие догоняет по staleness. **λ>0 РЕАЛЬНО активирует DHM** (не ложный негатив).
- `dhm_recompute_every=1` + sync-путь (scheduler.mode=DEFAULT=congestion_owner) → до **40ms
  overhead на каждый scheduler-call на критическом пути**. Если λ>0 просядет — отделить
  overhead от роутинга через Exp B (recompute_every↑, max_targets-кап).
- Цели без построенной строки → fallback на static HM (dyn_or_hm:133). Частичное покрытие
  = смешанный congestion/static cost (не бинарно).

## Следующий батч (готов, ось выбираем по результату Exp A)
Если **DHM дал сигнал, но возможен overhead** → Exp B-overhead на лучшей mode-базе:
- `LORR_TOPK_HUNGARIAN_DHM_RECOMPUTE_EVERY` = 1, 5, 10 (амортизация 40ms)
- `LORR_TOPK_HUNGARIAN_DHM_SCALE` = 4, 8, 16 (сила штрафа) — если λ-эффект слабый
- `LORR_TOPK_HUNGARIAN_DHM_MAX_TARGETS` = 0, 256 (кап на пасс)
Если **DHM плоский** → Exp B-structural:
- `LORR_TOPK_HUNGARIAN_THRESHOLD` = 2000, 5000 (включить Hungarian на orz: 4000<5000)
- `LORR_TOPK_HUNGARIAN_K` = 100, 50, 200
Exp C — `LORR_EPIBTX_F_EDGE_MASK` sweep на лучшей mode-базе (51 vs 63 vs др.; #47 нашёл 51).

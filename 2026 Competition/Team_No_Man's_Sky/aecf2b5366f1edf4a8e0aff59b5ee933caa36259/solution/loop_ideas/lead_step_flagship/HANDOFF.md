# HANDOFF — LEAD_STEP freeze fix (planning-54) + кампания LEAD-кривых

**Для:** агент-ревьюер. **Задача:** (1) отревьюить код-изменения ниже, убедиться что всё
корректно; (2) продолжить кампанию — прогнать LEAD-кривые на **fulfill-A, fulfill-B, iron, orz,
bos, rand-A**. Ветка: `planning-54/lead-step-flagship-curve`. Дата: 2026-07-19.

---

## 0. TL;DR

Юзер калибрует режим планера **LEAD_STEP** (интерполяция SYNC↔STEP по lead-time X:
`LORR_STEP_LEAD_TICKS=X`, кламп [0,action_cost]; X=0≡SYNC, X=ac≡STEP) на флагманском
**PEPIBTX_LNS**. При свипе X всплыл баг: **low-X LEAD метастабильно ЗАМЕРЗАЛ** (fulfill-A X=1 =
0/7455 вместо ~15k). Три диагноза (два ошибочных), финальный **data-proven корень = баг adaptive
budget-контроллера**. Фикс: **AIMD-контроллер УБРАН целиком** (директива юзера), worker всегда
получает фикс cap-бюджет. Верифицировано на fulfill-A: freeze ушёл, кривая чистая. Кампания
продолжается по остальным картам.

**Что ревьюеру проверить в первую очередь:** STEP (X=ac) и SYNC (X=0) должны остаться
**байт-similar** к до-фикса (AIMD и так рос до cap на dense) — не должно быть регресса флагмана.

---

## 1. Механика LEAD_STEP (verified по коду)

- Worker (`AsyncStepPlanner`) стартует за X тиков до step-boundary, предсказывает X вперёд
  (`World::predict`), планирует PEPIBTX_LNS на predicted-state, публикует горизонт. На boundary
  executor забирает (poll/wait_until) и кладёт в staged.
- Бюджет worker'а (его solve-deadline) = **cap = `(X+1)·action_time − margin`** (лид X тиков
  фонового оверлапа + окно boundary-тика). Кламп к period → STEP байт-в-байт.
- Флагман per-map режимы (`config.hpp` test_config_override): fulfill-A/B, iron, bos, rand → STEP;
  **orz → SYNC_STEP**; fulfill-C → LEAD X=3. Метод свипа: форс `LORR_PLANNER_MODE=LEAD_STEP` +
  `LORR_STEP_LEAD_TICKS` — прочие per-map оверрайды (throttle/tflow/depth) сохраняются (env бьёт
  только mode). Эндпоинт свипа = текущий флагман карты (честный внутри-свиповый baseline).
- action_cost: fulfill-A=5, rand-A=5; fulfill-B/iron/orz/bos=3.

---

## 2. КОРЕНЬ бага (data-proven) — читать внимательно

**Баг adaptive AIMD budget-контроллера `step_lns_budget_controller`** (был в
`executor_dispatch.cpp`). НЕ worker-miss (опровергает planning-53 sync-fallback), НЕ cold-start
budget-starvation (первый ошибочный диагноз трейс-агента — он смотрел на УЖЕ замёрзший прогон).

Механизм (доказано инструментацией `budget_ms` per-boundary в out.json):
```cpp
// AIMD (УБРАН): держать sync_consume (executor-wait) ниже move_tl
if (sync_consume_ms > move_tl)  budget *= 0.7;   // пол 20ms
else                            budget += (target - ema)*0.5;  // target≈move_tl/5≈20ms
```
Контроллер ПРЕДПОЛАГАЛ, что worker оверлапит paced-цикл → `sync_consume≈0` на dense. **Верно для
STEP** (launch за целый period → полный оверлап → бюджет рос до cap). **НЕВЕРНО для LEAD low-X:**
worker стартует за X<period тиков → мало оверлапа → `sync_consume` ВНУТРЕННЕ велик → контроллер
ужимал бюджет геометрически 80→56→39→27→**20ms** за ~5 boundary'ев. **20ms < preprocess(~50ms на
10k агентов)** → солвер получал ОТРИЦАТЕЛЬНОЕ build-время → выдавал all-WAIT seed → флот замерзает;
замёрзший all-WAIT потребляется быстро → контроллер видит «slack» → держит бюджет на дне →
**self-perpetuating (метастабильно)**.

Пруф (fulfill-A X=1@10k, инструментированный прогон):
- `LORR_ASYNC_STEP_LNS_ADAPTIVE=1` (было дефолт): budget_ms **20ms@tick10**, finished=**7675** (freeze).
- `=0` (тот же cap 180ms, БЕЗ ужимания): budget_ms **180ms**, finished=**14834** (здоров).

SYNC (X=0) не использует контроллер (синхронный) → не замерзает — вот почему юзер справедливо
заметил «SYNC с меньшим бюджетом работает, значит дело не в размере бюджета».

---

## 3. КОД-ИЗМЕНЕНИЯ (для ревью)

**Ветка** `planning-54/lead-step-flagship-curve`, коммиты (от main):
- `06266516` — budget floor (band-aid #1, на ошибочном диагнозе; ПОТОМ УДАЛЁН);
- `7c1878da`, `32936649` — docs (коррекция диагноза);
- **`31e765ae` — ФИНАЛЬНЫЙ ФИКС: AIMD убран.** ← главный к ревью.

Файл: **`solution/src/executor/executor_dispatch.cpp`** (−80/+23 нетто). Что сделано:
1. **Удалён AIMD budget-computation branch**: было `budget = override>0 ? ... : adaptive?
   ctrl.current_budget : cap`. Стало: `budget = override>0 ? clamp(override,[20,cap]) : cap`.
   Worker всегда получает cap (или ручной `LORR_ASYNC_STEP_LNS_BUDGET_MS`).
2. **Удалён AIMD update-блок** (`if(sync_consume>move_tl) ctrl.current_budget*=0.7; else EMA-drift`).
   Оставлены `dead_est` + heartbeat (диагностика).
3. **Удалены мёртвые ридеры**: `async_step_lns_adaptive`, `async_step_lns_target_override_ms`,
   и band-aids `step_lead_min_budget_ticks` (`LORR_STEP_LEAD_MIN_BUDGET_TICKS`),
   `step_lead_unfreeze_pct` (`LORR_STEP_LEAD_UNFREEZE_PCT` — Gate 4, тоже удалён).
   Оставлен `async_step_lns_budget_override_ms` (ручной override, полезен).
4. **Добавлена per-boundary инструментация** в `emit_step_planner_event` (out.json stepPlanner):
   `budget_ms` (=`ctrl.last_launch_budget_ms`), `predict_states_ms`, `fill_robots_ms`. Только под
   `LORR_HAS_STEP_PLANNER_EVENTS_SINK`/LORR_STATS — флагман не задет.

**Ревью-чеклист (проверить по коду):**
- [ ] `git diff main..HEAD -- solution/src/executor/executor_dispatch.cpp` — прочитать целиком.
- [ ] **STEP (X=ac) байт-similar:** на dense AIMD и так рос до cap → cap-фикс = то же. Убедиться,
      что `budget = cap` для STEP совпадает с прежним adaptive-steady-state (нет −N% флагмана).
- [ ] **SYNC (X=0) байт-в-байт:** X=0 не использует worker/контроллер вообще.
- [ ] **Нет dangling-ссылок** на удалённые символы: `grep -n "async_step_lns_adaptive\|
      async_step_lns_target_override_ms\|step_lead_min_budget_ticks\|step_lead_unfreeze_pct\|
      LORR_ASYNC_STEP_LNS_ADAPTIVE\|LORR_ASYNC_STEP_LNS_TARGET" solution/src/` → должно быть 0.
- [ ] Struct-поля `StepLnsBudgetController.current_budget_ms`/`sync_consume_ema_ms` теперь не
      пишутся (unused) — компилируется (не -Werror), но можно почистить (не критично).
- [ ] `step_lns_budget_controller().last_launch_budget_ms` всё ещё пишется (инструментация) — да.
- [ ] Компилируется: прогон `run_remote.sh` собирает (build-фаза). Уже проверено — build OK 25s.

**⚠ ВАЖНЫЙ РИСК (проверить):** комментарий (был на `async_step_lns_adaptive`) фиксировал bench
2026-06-01: **без adaptive STEP+LNS на SPARSE (maze/room) коллапсировал 185→8, 331→77** — на
sparse-картах `sync`-не-спит → executor блокируется на весь cap-бюджет (500ms) ≫ move_tl(100ms) →
dead-тики → коллапс. **НО** флагман на sparse (simple/tunnel/maze/room) = **SYNC** (без воркера) →
не задет. Worker (STEP/LEAD) во флагмане только на dense (fulfill/rand/orz/iron) — там оверлап есть.
**TODO (не сделано):** явный executor-**wait-bound на ~90ms** (сейчас `wait_budget_ms =
max(exec_time_limit, period·action_time−5) ≈ 495ms`) — чтобы на sparse worker не успел → timeout →
sync-fallback (graceful, вместо dead-тиков), без AIMD-костыля. Это правильный дизайн (описан
юзером: «executor ждёт planner/scheduler пока готовы ИЛИ >90ms»). На dense не нужен (sync_consume
avg 15-75ms и так влезает). **Если ревьюер видит риск для форс-STEP-на-sparse экспериментов —
добавить wait-bound перед merge.**

---

## 4. ЧТО ВЕРИФИЦИРОВАНО (fulfill-A, AIMD убран, SMART, 10k, run bf3tyftv7)

Кривая ЧИСТАЯ, freeze ушёл:
| X | finished | budget_ms | lns_time_ms | staged | motion | sync_consume avg/max |
|--:|--:|--:|--:|--:|--:|--:|
| 0 SYNC | 8752 | ~80 | — | — | — | — |
| 1 | **15654** | 180 | | ~2 | | 75/143 |
| 2 | 15339 | 280 | | | | 57/102 |
| 3 | 16556 | 380 | 100 | 2.0 | 0.526 | 38/139 |
| 4 | 24634 | 480 | 182 | 3.0 | 0.602 | 15/44 |
| 5 STEP | 23912 | 480 | 187 | 2.58 | 0.594 | — |

**Выводы (verified):**
- X=1 = 15654 (было 0/7675 freeze) — **фикс работает**.
- **LEAD budget-bound:** X4≈X5 (оба 480ms) → лева = бюджет/LNS-время. X3<<X4 НЕ баг: X3=4тика
  (380ms→LNS 100ms), X4=5тиков (480ms→LNS 182ms); LNS на 10k агентов далёк от насыщения → +100ms
  → staged 2→3, motion 0.53→0.60, +49% finished. Предсказание при X3 даже ЛУЧШЕ (predictPosMiss
  avg 153<213) → дело НЕ в точности.
- **low-X LEAD НЕ бьёт STEP на fulfill-A** (пик X=4/5). Гипотеза «тяжёлый delay → low-X LEAD бьёт
  STEP» (из fulfill-C) на fulfill-A (delay 2-8) НЕ подтвердилась. Проверять на bos (delay 10-25,
  17% в delay одновременно — сильнейший кандидат).
- **Setup preprocess=49ms (=init_smart_dist_dp) съедает ⅓ solve-бюджета** → [`todo/62`](../../readme/todo/62_init_smart_dist_preprocess_perf.md).
  Ускорение preprocess = прямой рычаг качества LEAD (подтянет low-X к high-X). НЕ сделано.

---

## 5. ОТКРЫТЫЕ ВОПРОСЫ / РИСКИ

1. **Delay-предиктор X-зависим** (`LORR_PREDICT_DELAY_MODEL`: PESSIMISTIC/OPTIMISTIC/SMART, дефолт
   PESSIMISTIC). Юзер хочет SMART. На fulfill-A: SMART лучше на mid-X (+10% на X=2), но на STEP
   (X=5) PESSIMISTIC чуть лучше (25047 vs 24050, ~шум). Влияет только на агентов В delay в
   forward-roll. Свипы гоняем на SMART; при выборе дефолта — мерить per-map на ФАКТИЧЕСКОМ режиме.
2. **FULFILL_C (LEAD X=3, ЗАСАБМИЧЕН)** теперь тоже без AIMD (X=3 ac=10 → cap budget). Вероятно
   улучшит (защита от freeze), но нужна **eval-сверка** что не хуже сабмита. НЕ гонять fulfill-C
   локально (дорогой, 25k ticks).
3. **AgentBall HM удаление** — ОТДЕЛЬНЫЙ ресёрч, в worktree-ветке
   `worktree-agent-a3b2637e1bde96edb` @ `db3c256e` (8 файлов, −663; НЕ compile-checked). Дефолт-off
   бэкенд, byte-identical флагман. Отдельный PR. НЕ смешивать с planning-54.
4. Band-aid коммит `06266516` (budget floor) — в истории ветки, но код удалён в `31e765ae`. При
   squash-merge не важно.

---

## 6. ТЕСТ-ПРОТОКОЛ (продолжить кампанию)

**Все прогоны ТОЛЬКО через `./scripts/run_remote.sh`** (rsync→build→run на удалённом сервере;
локальная сборка ЗАПРЕЩЕНА). Сервер: `.remote_host` (порт 2222). 10k тиков, real delay (НЕ
`--delay disable`), plan_budget per-scenario (не оверрайдить). Предиктор SMART.

**Threading ПО РАЗМЕРУ КАРТЫ (обязательно):**
| карта | ac | X-свип | threading | plan_budget |
|---|--:|---|---|--:|
| fulfill-A | 5 | 0..5 | `--parallel 2 --threads 16` | 5000 (per-scen) |
| fulfill-B | 5000 агентов, ac=3 | 0..3 | `--parallel 2 --threads 16` | 900 |
| iron | 10000, ac=3 | 0..3 | `--parallel 1 --threads 30` (серийно, ~16GB) | 3000 |
| orz | 4000, ac=3 | 0..3 | `--parallel 1 --threads 30` (серийно, ~74GB RAM!) | 3000 |
| bos | 2000, ac=3, 256×256 | 0..3 | `--parallel 2 --threads 16` (RAM-check в рантайме) | 1500 |
| rand-A | 1500, ac=5 | 0..5 | `--parallel 16 --threads 1` | 250 |

Команды (шаблон — подставить карту/X/threading; `--build-jobs 32` при малом parallel×threads):
```bash
# fulfill-B (пример; аналогично для остальных с их threading/X)
./scripts/run_remote.sh --scenarios fulfill-B \
  --env-sweep LORR_PLANNER_MODE=LEAD_STEP --env-sweep LORR_STEP_LEAD_TICKS=0,1,2,3 \
  --env-sweep LORR_PREDICT_DELAY_MODEL=SMART \
  --steps 10000 --parallel 2 --threads 16 --build-jobs 32

# iron (серийно)
./scripts/run_remote.sh --scenarios iron \
  --env-sweep LORR_PLANNER_MODE=LEAD_STEP --env-sweep LORR_STEP_LEAD_TICKS=0,1,2,3 \
  --env-sweep LORR_PREDICT_DELAY_MODEL=SMART \
  --steps 10000 --parallel 1 --threads 30 --build-jobs 32

# rand-A (мелкая, пачкой)
./scripts/run_remote.sh --scenarios rand-A \
  --env-sweep LORR_PLANNER_MODE=LEAD_STEP --env-sweep LORR_STEP_LEAD_TICKS=0,1,2,3,4,5 \
  --env-sweep LORR_PREDICT_DELAY_MODEL=SMART \
  --steps 10000 --parallel 16 --threads 1 --build-jobs 32
```
⚠ orz/iron НЕ параллелить (OOM). НЕ смешивать карты разного размера в одном `--scenarios`. bos —
следить за RAM (2000 агентов, 256×256; если p2 упрётся — p1).

**Что «OK» (на что смотреть):**
- **Нет freeze:** finished > 0 на всех X, кривая гладкая (нет провалов в ~0 на low-X). Это ГЛАВНАЯ
  проверка фикса.
- **Кривая LEAD(X)** per-map: `finished` по X. Ожидание (по fulfill-A): budget-bound, пик на
  high-X (≈STEP). ИСКЛЮЧЕНИЕ-кандидат — bos (тяжёлый delay): low-X может бить STEP (тогда LEAD-
  override оправдан). Записать вывод per-map.
- **Метрики (out.json):** `budget_ms` per-boundary (должен = cap, НЕ падать в 20ms), `avg_staged_size`
  (не 1.0=all-WAIT), `op_considered_avg` (не ≈8), `sync_consume_ms` (влезает ли в 100ms), lns_time.
- **STEP-эндпоинт (X=ac) vs известный флагман-STEP** (fulfill-A STEP ~24-25k) — не должно быть
  регресса от удаления AIMD.
- **Baseline-сверка** после каждого прогона (CLAUDE.md): дополнить
  `readme/planners/baselines_modes_depth.md` + `readme/planners/results.md` + `bench_results/<run>/`.

**Как парсить результат** (сервер, port 2222):
```bash
host=$(grep -oE "[0-9.]+" .remote_host | head -1)
ssh -p 2222 $host@... "cd LORR26_Straple && for X in 0 1 2 3; do \
  f=\$(ls logs/out/out_<MAP>_*step_lead_ticks=\$X.json|head -1); \
  echo X=\$X finished=\$(grep -oE '\"numTaskFinished\"[: ]+[0-9]+' \$f|grep -oE '[0-9]+'|head -1); done"
```
(PULL_JSON=0 если out.json огромный; метрики берём с сервера напрямую.)

---

## 7. Полная история диагностики (если нужен контекст)

Подробный разбор (три диагноза, инструментация, все прогоны) — в
[`results.md`](results.md) (этой же папки) + memory `project_lead_freeze_aimd_root`. Уроки: (1)
инструментировать (budget_ms per-boundary решил), не гадать; (2) SYNC-контр-аргумент юзера был
ключом (не размер бюджета, а динамика контроллера); (3) preprocess — скрытый рычаг.

# Iter1 results — tick reservation baseline (EPIBTX_TICK / EPIBTX_TICK_LNS)

Ветка `planning-14/tick-param-wait`. Дата: 2026-06-29.

## Что сделано (Фаза 0 + 1)
- Построен `EPIBTX_TICK_LNS` (LNS-обёртка над per-tick EPIBTX_TICK, паттерн
  `EPIBTX_LNS : public EPIBTX`). Рефакторинг `EPIBTX_TICK::solve()` →
  `run_build_pass()` + `apply_deadlock_force_rotate()` (байт-в-байт для EPIBTX_TICK),
  чтобы LNS считал deadlock-override на ФИНАЛЬНЫХ post-LNS desires.
- **Баг найден и пофикшен:** `EPIBTX_TICK_LNS` давал **0 finished везде** (даже
  maze-1 с 1 агентом). Корень — `planner_is_epibt_family()` в
  `shared_env_bridge.cpp` не содержал `EPIBTX_TICK_LNS` → bridge не маршрутизировал
  планер через EPIBT-горизонт-машинерию → пустой план → all-wait. Локализовано
  env-режимной бисекцией (mode=tick/build1/build2: даже точное `EPIBTX_TICK::solve()×2`
  внутри LNS-класса давало 0 → диспатч, не solve-логика). Фикс — одна строка в гейте.

## Конфиг прогона (Фаза 1b, после фикса)
- `run_remote.sh --scenario dense --planners EPIBTX EPIBTX_LNS EPIBTX_TICK
  EPIBTX_TICK_LNS --epibt-depth 3 --steps 10000 --parallel 64 --threads 1`
- scheduler/executor/guidance = CONFIG (флагман-дефолты, одинаковы для всех 4).
- planner.mode: **SYNC_STEP** (дефолт kDefaults STEP → TestConfigOverride флипает
  dense-карты в SYNC_STEP; env не задан). pDelay реальный. 1 прогон.

## finished_total по группам (dense, 50 сценариев)

| group  | EPIBTX | EPIBTX_LNS | EPIBTX_TICK | EPIBTX_TICK_LNS |
|--------|-------:|-----------:|------------:|----------------:|
| simple |    992 |      1,143 |         846 |           1,105 |
| tunnel |  4,707 |      5,294 |       2,506 |           5,175 |
| maze   | 11,504 |     13,651 |       7,073 |          10,699 |
| room   | 20,197 |     18,901 |      19,792 |          17,453 |
| rand   | 57,401 |     71,169 |      46,406 |          39,290 |
| **Σ**  | **94,801** | **110,158** | **76,623** | **73,722** |

Дельты (вне шума, deltas огромные):
- `EPIBTX_TICK` vs `EPIBTX`: **−19.2%** (tunnel −47%, maze −39%, rand −19%, room ~0).
- `EPIBTX_TICK_LNS` vs `EPIBTX_LNS`: **−33.1%** (rand −45% тянет вниз; tunnel −2%!).
- LNS на tick: **−3.8%** (EPIBTX_TICK_LNS < EPIBTX_TICK) — LNS даже слегка ВРЕДИТ
  на tick, тогда как на step LNS = +16%.

## Вердикт (Фаза 1)
**Fixed-tick резервация значительно ХУЖЕ step-резервации на dense total**, главная
причина — **over-reservation**: в tick-модели каждый примитив (вкл. WAIT) занимает
cell на `action_cost` тиков, `time_slots = depth × action_cost`. На rand (1500
агентов, action_cost 5-10) это даёт `get_used`/`add_path` в `action_cost`× раз
дороже + блокирует поточность → rand −45%. На tunnel (bottleneck, мало агентов на
cell) finer tick-модель помогает координации: EPIBTX_TICK_LNS tunnel = −2% vs
EPIBTX_LNS (почти вровень).

**Гипотезы для следующих фаз:**
1. **STEP mode** (гипотеза юзера): tick медленный → SYNC не успевает качество;
   async-STEP даёт непрерывный бюджет worker'у → может закрыть разрыв. Тест идёт.
2. **param-wait** (EPIBTX3/EPIBTX3_LNS): реализован, тест идёт. Риск — добавляет
   ещё больше кандидатов (×4 при wait_cap=1) → ещё медленнее на rand.
3. Если tick не выходит в плюс — pivot EPIBTX3 на улучшение самого EPIBTX
   (рекурсия/enumeration/consider), т.к. критерий «EPIBTX3 > EPIBTX» допускает
   любые планерные средства.

## STEP-mode тест (гипотеза юзера: tick медленный → STEP даёт больше бюджета)
**РЕФУТИРОВАНО.** STEP greedy (EPIBTX vs EPIBTX_TICK, env LORR_PLANNER_MODE=STEP,
rand-A/rand-C/tunnel-20/maze-200): tick/EPIBTX-соотношение в STEP ХУЖЕ SYNC на КАЖДОЙ
карте — rand-A 0.769 (SYNC 0.808), rand-C 0.567, tunnel-20 **0.205** (SYNC ~0.53),
maze-200 **0.184** (SYNC ~0.62). Абсолютно: tunnel-20 tick=60, maze-200 tick=224 —
катастрофа. Причина: STEP планирует по ПРЕДСКАЗАННОМУ состоянию (async worker), прогноз
промахивается из-за simulate_delay; finer per-tick модель чувствительнее к промахам
прогноза, чем coarser step → STEP бьёт tick СИЛЬНЕЕ, чем EPIBTX. Доп.: чистый STEP для
LNS-планеров непрактично медленный (worker спиннит бюджет, ~16 мин/ячейка при 1000ms).
Вывод: бюджет/режим не лечат tick — проблема в МОДЕЛИ (over-reservation). Дальше: param-wait
(остаточный tick-рычаг) — может ли тайминг вернуть rand; иначе pivot.

## param-wait тест (EPIBTX3, wait_cap=1) — РЕЗКО НЕГАТИВЕН
EPIBTX3 (cap=1) vs EPIBTX_TICK (SYNC_STEP, greedy, simple-7/tunnel-20/maze-200/rand-A):
**simple −84%, tunnel −98%(!), maze −82%, rand −66%**. cap=0 ≈ EPIBTX_TICK (расхождения
в пределах run-to-run шума: tunnel 102 vs 86, rand 10842 vs 11207).

Корень провала (фундаментальный, не баг ordering): виртуальный param-wait op имеет ТУ ЖЕ
smart_dist, что base_op (вставленный WAIT не меняет конечную клетку → score не штрафует
ожидание). Greedy build_impl / LNS принимают первый СВОБОДНЫЙ op best-first; когда чистый op
конфликтует, берут его wait-вариант (ждать k тиков + ехать) — а wait **ещё сильнее
over-reserve'ит** timeline (агент держит клетку wait_dur×action_cost лишних тиков). На
bottleneck (tunnel) ожидающие агенты БЛОКИРУЮТ коридор → −98%, ровно противоположно замыслу
«поточное прохождение в разные тики». Сегфолт по пути (signal 11) — `apply_deadlock_force_rotate`
делал `get_operations()[virtual_id]` (OOB); пофикшено resolve_op.

## ИТОГОВЫЙ ВЕРДИКТ tick+param-wait: НЕГАТИВ (все 3 рычага)
1. fixed-tick: −19% (EPIBTX_TICK) / −33% (LNS) — over-reservation губит открытый rand.
2. STEP-mode: рефутирован — prediction-sensitive, бьёт tick сильнее step.
3. param-wait: −66..−98% — waits over-reserve'ят, блокируют bottleneck; нет wait-штрафа.
**Лид-гипотеза мертва.** Вычёркиваем tick из дальнейшего поиска EPIBTX3>EPIBTX.
Pivot: non-tick планерный рычаг (свежий ideas-раунд).

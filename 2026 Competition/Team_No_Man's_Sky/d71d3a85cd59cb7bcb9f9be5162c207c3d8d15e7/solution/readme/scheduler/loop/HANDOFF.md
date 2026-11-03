# Scheduler research — HANDOFF (состояние + промпт для продолжения)

Дата: 2026-06-09. Цель работы: «мощный scheduler», тестировался на map-type
группах `simple / tunel / maze-A/B+room-A/B+rand-A/B/C/D` (и точечно `fulfill-A`) через
`scripts/run_remote.sh ... --threads 1 --parallel N --steps 10000`.

Источник истины — код и CSV в этой папке, не пересказ. Все флаги default-off →
флагман байт-идентичен, если их не трогать.

---

## 1. ЧТО СДЕЛАНО И ЗАКОММИЧЕНО (commit `2170aa5`)

**Lookahead pool в `TOPK_HUNGARIAN_GREEDY`** (`solution/src/scheduler/hungarian/topk_hungarian_greedy_scheduler.{hpp,cpp}`):
- Помимо свободных роботов (~50/10000 на fulfill; ~2-1500 на maze-A/B+room-A/B+rand-A/B/C/D) в матчинг
  добавляются **top-K скоро-освобождающихся занятых роботов**, спозиционированных
  в точке завершения текущей задачи (+ остаток пути как cost-офсет). Они «забирают»
  задачи у свободных (steering), **в фреймворк их назначение НЕ пишется** (занятый
  держит текущую задачу) — забранная задача достаётся claimer'у, когда освободится.
  Реализуется через серию вызовов, без персистентного состояния.
- Адаптивный K: `LORR_TOPK_HUNGARIAN_LOOKAHEAD_PCT` = pct% от базы
  (`LORR_TOPK_HUNGARIAN_LOOKAHEAD_BASE`: 0=free_tasks [default], 1=free_robots).
  Абсолютный — `LORR_TOPK_HUNGARIAN_LOOKAHEAD_K`.

**ПОДТВЕРЖДЁННЫЙ РЕЗУЛЬТАТ** (медиана 3 прогонов, threads=1, simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D):
`LOOKAHEAD_PCT=20` → **+5.6% суммарного finished** (paired ~+4.6%), плюс на всех
группах: tunel +6.0%, maze-A/B+room-A/B+rand-A/B/C/D +5.7%, simple +0.6%. Драйверы: **rand-C +13.1%,
rand-A +5.1%, tunel +6%**. Единственный лёгкий минус — room-A −1.7%.
(см. `lookahead_confirm_medians.csv`, `lookahead_FINAL.md`).

**Отброшено данными (флаги есть, но net-negative, не включать дефолтом):**
- `LORR_TOPK_HUNGARIAN_QUEUE_DEPTH >= 2` — pre-claim D-цепочек: maze-A/B+room-A/B+rand-A/B/C/D −3…−8%
  (пере-резервирование). Помогает только лабиринту maze-A.
- `LORR_TOPK_HUNGARIAN_LOOKAHEAD_OFFSET_WEIGHT > 1` — штраф ожидания: tradeoff
  (тянет maze/room, убивает rand), net ~нейтрально/минус.
- congestion-aware cost (ранее, откатано): congestion_share не двигался → шум.

**Багфиксы в коммите:**
- `#13` `hm_from_cell()` — min по 4 ориентациям источника для синтетических
  lookahead-источников (был хардкод dir=0 → rotation-cost bias). Свободные роботы
  по-прежнему меряют от своей реальной ноды.
- `#10` `task_still_free()` в `solve_greedy_heap` теперь проверяет `task_to_robot`
  → защита от ASSERT 508, когда queue-preclaim зарезервировал free-task.

**reassign как config-параметр** (`scheduler.enable_reassign` / `LORR_SCHEDULER_REASSIGN`),
**DEFAULT OFF.** Включение регрессит:

---

## 2. reassign — ДИАГНОСТИРОВАН, default-off (−63% при on)

`SCHEDULER_ENABLE_REASSIGN` (compile, ON) был архитектурно мёртв:
`prepare_robots_and_task_pool` (`scheduler_dispatch.cpp`) безусловно пере-пинил
все owned-задачи `is_taken=true`, затирая Manhattan>2-логику. Починил (политика:
`idx_next_loc==0 && Manhattan>2 → reassignable`) под флагом.

**Но default-on даёт −63% на rand-A** (budget-блоут): почти весь флот (rand: ~1305/1500)
становится «свободным» каждый тик → `rebuild_dp` упирается в бюджет (115ms, медиана
114.8) → Hungarian не успевает (`assigned=0`), всё валится в тупой fallback → трэш.
Числа: `reassign_on_off.csv`, лог-анализ в истории. **Reassign имеет смысл только
с фоновым шедулером (без TL) или с selective/budget-safe фиксом (margin-gate, см. #7).**

---

## 3. BACKGROUND scheduler mode — ✅ РАБОТАЕТ + reassign-win (2026-06-09, commits 7f22881…6619a47)

Идея (по аналогии с planner STEP): `LORR_SCHEDULER_MODE=BACKGROUND` — отдельный
поток (`AsyncScheduler` в `scheduler_dispatch.cpp`) непрерывно считает расписание
на снапшоте `SharedEnvironment` без жёсткого TL (`LORR_SCHEDULER_BACKGROUND_TL_MS`,
default 1000); `schedule_impl` публикует снапшот и забирает последнее готовое
расписание. Главное: scheduler уходит с критического пути → планнер получает
полный бюджет, И открывается **reassignment** без budget-блоута (синхронно он
коллапсирует). Полная история итераций — [`background_iter_results.md`](background_iter_results.md).

**СТАТУС: РАБОТАЕТ, БОЛЬШОЙ ВЫИГРЫШ.** Итоговый config
`BG + reassign=1 + bg_reassign_guard=6 + reassign_cap=3000` (всё 10k steps, vs DEFAULT):

| карта | прирост | errors |
|---|---:|---|
| maze-A/B+room-A/B+rand-A/B/C/D (threads 1) | **+17%** | ~0 |
| fulfill-B 5k (threads 8) | **+28%** | 0 |
| fulfill-A 10k (threads 8) | **+63%** | низко |

**Краш был** `std::out_of_range .at(0)` — разобран: невалидный t_id в
`proposed_schedule` → unmodifiable `Entry::update_goal_locations` (src/Entry.cpp:58)
делает `env->task_pool[t].locations.at(idx)`, `operator[]` вставляет пустой Task →
бросается на planner-потоке, перебрасывается через `future.get()` в
`BaseSystem::simulate`. HM-гонка ИСКЛЮЧЕНА (maze-A/B+room-A/B+rand-A/B/C/D=Precomputed read-only; 0 FATAL и
на iron/orz/bos). Фикс — robust rebuild-apply (валидное расписание по построению).

**Цепочка фиксов (всё default-off → флагман байт-идентичен):**
1. **robust rebuild-apply** — пере-собираем расписание против ЖИВОГО env (pin +
   dedup) вместо selective-write-back стейл-результата. Убрал краш.
2. **delta-apply** — AsyncScheduler возвращает вход+выход воркера; применяем только
   осознанную дельту (out≠in), иначе держим живой current. Убрал стейл-churn (errors 24k→16k).
3. **stability_bonus** (фикс: сверять с `robot_prev_task`, т.к. update() обнуляет
   task_id у переназначаемых) — анти-flip-flop.
4. **about-to-open guard** (`LORR_SCHEDULER_BG_REASSIGN_GUARD`) — не двигать задачу,
   чей владелец близко к waypoint'у (lag apply→validate). errors 15627→4 на maze-A/B+room-A/B+rand-A/B/C/D.
5. **reassign_cap** (`LORR_SCHEDULER_REASSIGN_CAP`) — КРИТИЧЕН: без него fulfill-A
   коллапс −80% (по `LORR_SCHED_LOG=1`: воркер видит ~10000 свободных → rdp=995ms
   упор в бюджет → 8 расчётов на 300 тиков → мусор). cap оставляет reassignable топ-N
   по Manhattan → воркер успевает → коллапс стал **+63%**.

**lookahead в BG ВРЕДИТ** (−8% на maze-A/B+room-A/B+rand-A/B/C/D, стейл-снапшот ломает тайминг hold-задачи) —
держать OFF; reassign его замещает.

**Осталось:** iron/orz/bos/fulfill-C throughput на 10k (краши исключены, но `finished`
упирается в медленный python-analyze — нужен аккуратный прогон); решение о дефолте
флагмана (capped per-map оценка — см. §4 finding #1).

---

## 4. ИДЕИ И БАГИ ОТ МУЛЬТИ-АГЕНТНОГО АНАЛИЗА

Полный отсортированный список (13 агентов: bugs/data/ideas/integration/literature/
methodology + ревью) — **`analysis/FINDINGS_RANKED.md`** (27 находок, верифицированы
по коду/данным). Топ для продолжения:

**Importance 5 — методология (сделать ПЕРЕД любым default-on):**
1. Метрика сабмишна — per-map `min(1, my/best)`, СУММА по картам, НЕ сырой
   суммарный throughput. Наш +5.6% — сырая сумма, доминирована rand. Пересчитать
   через capped per-map score (`recompute_submission_scores.py`).
2. Бенч-набор пересекается с eval лишь на 5/11; iron/orz/bos/fulfill-B/C НЕ
   тестированы. iron (numTasksReveal=1.0, нет избытка задач) — макс риск. Мерить
   lookahead на реальных eval-картах.
3. threads=1 спрятал стоимость: scheduler ×4.5-6.75 медленнее при pct20 на rand
   под общим бюджетом. Перемерить при eval-threading.

**Importance 4 — лучшие рычаги (default-off, мерить 3-run median):**
- `#7` **margin-gated claim** (твоя идея «ограничивать»): забирать задачу, только
  если lookahead-агент бьёт лучшего СВОБОДНОГО на Δ. Нет поля `claim_margin` →
  margin=0 байт-идентично. Чинит room-collapse + reassign-блоут. Ожидаемо +1-3%.
- `#8` **map/horizon-gate K**: отбирать занятых по `remaining ≤ H` (величина уже
  считается), pct гейтить по типу карты (`*_RANDOM_ONLY`). Чинит fulfill(−1.4%)/
  rand-D(−4.1%), сохраняя cross-map. Config-only, лучший value/risk.
- `#4` объектив = **service-latency** (avg_service_ticks), НЕ congestion (cong~0.93
  структурна). Не возвращать congestion-cost.

**Подтверждено безопасным (`#19`):** lookahead НЕ роняет текущую задачу занятого
робота (главный страх снят).

---

## 5. ПРОМПТ ДЛЯ СЛЕДУЮЩЕЙ СЕССИИ (фиксы/улучшения шедулера)

> Контекст: проект LORR26_Straple (lifelong MAPF). Флагман-scheduler —
> `TOPK_HUNGARIAN_GREEDY` (sparse top-K Hungarian, sw=5, k=100, threshold=2000).
> Уже сделано (commit 2170aa5): lookahead-пул (claim-only steering) с адаптивным K,
> подтверждённый **+5.6% (3-run median)** на simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D при
> `LORR_TOPK_HUNGARIAN_LOOKAHEAD_PCT=20`; всё default-off. Полная история,
> числа и находки — `solution/readme/scheduler/loop/` (особенно `HANDOFF.md`,
> `lookahead_FINAL.md`, `analysis/FINDINGS_RANKED.md`).
>
> Сборка/бенчи ТОЛЬКО через `./scripts/run_remote.sh ... --threads 1 --parallel N
> --steps 10000` (см. AGENTS.md / solution/CLAUDE.md). Код — источник истины.
> Изменения под флагом, default-off. Каждое улучшение мерить 3-run median vs
> baseline; одиночный прогон — шум ~2-3% (threads=6) / меньше при threads=1.
>
> Задачи по приоритету:
> 1. (gate) Пересчитать lookahead-выигрыш в **capped per-map score** и на
>    **реальных eval-картах** (особенно iron/orz/fulfill-B/C), под eval-threading.
>    Решить, делать ли `LOOKAHEAD_PCT` дефолтом и каким (cross-map хочет ~20,
>    fulfill ~5-10 → нужен map-gate, finding #8).
> 2. Реализовать и замерить **`#7` margin-gated claim** (`LORR_TOPK_HUNGARIAN_CLAIM_MARGIN`):
>    lookahead-агент забирает задачу t, только если его cost(t) < best_free_cost(t)·(1−margin/100).
>    Свип margin{0,10,20,50} × pct=20. Это же — путь оживить reassign.
> 3. Реализовать **`#8` horizon/map-gate**: отбор занятых по `remaining ≤ H`;
>    pct по типу карты через `*_RANDOM_ONLY`.
> 4. (опц.) Доделать **BACKGROUND scheduler mode** (раздел 3): символизировать
>    краш `std::out_of_range` (addr2line на сервере), точечно пофиксить, ИЛИ откатить.
>    Это разблокирует reassign (без TL нет budget-блоута).
> 5. Прочие находки агентов — `analysis/FINDINGS_RANKED.md` (#9 dead-reassign,
>    #13 done, #10 done, #21 write-back race, и т.д.).

---

## 6. ФАЙЛЫ-АРТЕФАКТЫ (в этой папке)

- `lookahead_FINAL.md` — сводка lookahead-арки.
- `analysis/FINDINGS_RANKED.md` + `analysis/*.{md,reviewed.md}` — мульти-агентный анализ.
- CSV свипов: `lookahead_confirm_medians.csv` (n=3, главный), `lookahead_adaptive_pct_freetasks.csv`,
  `lookahead_highpct_freetasks.csv`, `lookahead_sweep_K_0_50_200_500.csv`,
  `lookahead_bigK_0_1000_2000_4000.csv`, `queue_depth_x_pct.csv`,
  `offset_weight_sweep.csv`, `lookahead_crossmap_simple_tunel_dense.csv`,
  `baseline_9sched_fulfillA.csv`, `reassign_on_off.csv`.
- `iter*_results.md`, `iter5_6_results.md`, `README.md` — история итераций.

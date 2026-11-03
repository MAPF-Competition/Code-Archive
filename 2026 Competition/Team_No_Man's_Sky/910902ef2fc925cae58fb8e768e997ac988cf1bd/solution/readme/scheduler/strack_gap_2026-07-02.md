# S-track gap v2 — свежий снапшот противника (2026-07-02)

Обновление [трёхстороннего разбора 2026-06-28](strack_gap_analysis.md) под новый
лидерборд-снапшот противника (даны пользователем 2026-07-02). Наша посылка на
лидерборде не менялась — это по-прежнему **#14** (`6fffb44`, DEFAULT planner +
TOPK_HUNGARIAN_GREEDY, sync, reassign эффективно off — код той эпохи reassign не имел),
tasks идентичны 06-28. Изменились: цифры противника и часть `max_global`.

> Источник истины — код (`solution/src/scheduler/`) и eval-сервер. Все цифры противника
> и стока — с eval; `max_global` восстановлен как `tasks/score` (точность ±10 задач,
> сходится по нашему и их рядам). Ранжированные идеи (17 экспериментов) — в
> [`strack_improvement_ideas.md`](strack_improvement_ideas.md); этот файл **пере-ранжирует**
> их под новые данные и добавляет две code-verified поправки (§4, §5).

---

## 1. Актуальная 3-way таблица (07-02)

Сток — default entry (tasks фиксированы, из разбора 06-28); скоры пересчитаны под
`max_global` 07-02.

| Map | Сток | Наш #14 | Противник 07-02 | Δ наш−сток | Δ наш−опп |
|---|---|---|---|---:|---:|
| bos       | 6535 / 0.533 | 7599 / 0.620 | 7641 / 0.624 | +0.087 ✅ | −0.004 🟡 |
| fulfill-A | 11060 / 0.478 | 8370 / 0.362 | 13260 / 0.573 | **−0.116** 🔴 | **−0.211** 🔴 |
| fulfill-B | 18871 / 0.259 | 21563 / 0.296 | 29722 / 0.409 | +0.037 ✅ | **−0.113** |
| fulfill-C | 5584 / 0.300 | 4642 / 0.249 | 7588 / 0.408 | **−0.051** 🔴 | **−0.159** 🔴 |
| iron      | 15490 / 0.170 | 17171 / 0.188 | 22098 / 0.242 | +0.018 ✅ | −0.054 🔴 NEW |
| maze-A    | 83 / 0.419 | 137 / 0.692 | 146 / 0.737 | +0.273 ✅ | −0.045 🔴 NEW |
| maze-B    | 143 / 0.559 | 161 / 0.629 | 180 / 0.703 | +0.070 ✅ | −0.074 |
| **orz**   | 2947 / 0.245 | 2825 / 0.235 | 7795 / **0.649** | −0.010 🟡 | **−0.414** 🔴 |
| rand-A    | 5609 / 0.304 | 6817 / 0.370 | 6715 / 0.364 | +0.066 ✅ | **+0.006** ✅ |
| room-A    | 287 / 0.301 | 315 / 0.331 | 440 / 0.462 | +0.030 ✅ | **−0.131** |
| room-B    | 358 / 0.357 | 538 / 0.537 | 636 / 0.635 | +0.180 ✅ | −0.098 |
| **Total** | 66967 / **3.925** | 70138 / **4.509** | 96221 / **5.805** | **+0.584** | **−1.296** |

Движение `max_global` с пина #52 (2026-06-29): fulfill-C 17441→**≈18620** (+6.8%),
maze-B 252→**≈256**, room-B 995→**≈1002**, maze-A ≈198; остальные без движения
(orz по-прежнему ≈12015 — наш же EPIBTX LH). Пины в
`scripts/recompute_submission_scores.py` стоит актуализировать при следующем resubmit.

---

## 2. Эволюция противника: три снапшота

| Map | 06-11 | 06-28 | 07-02 | 06-28→07-02 |
|---|---:|---:|---:|---:|
| bos       | 7457 | 7378 | 7641 | +3.6% |
| fulfill-A | 12107 | 12093 | 13260 | +9.7% |
| fulfill-B | 26874 | 28070 | 29722 | +5.9% |
| fulfill-C | 6305 | 6248 | 7588 | +21.4% |
| iron      | 19639 | 14692 | **22098** | **+50.4%** |
| maze-A    | 136 | 114 | 146 | +28.1% |
| maze-B    | 165 | 212 | 180 | −15.1% |
| orz       | 8892 | 8586 | 7795 | −9.2% |
| rand-A    | 7522 | 7720 | 6715 | −13.0% |
| room-A    | 287 | 434 | 440 | +1.4% |
| room-B    | 629 | 607 | 636 | +4.8% |
| **Total** | 90013 | 86154 | 96221 | +11.7% |

Выводы (с оговоркой: не знаем, один это конкурент или лидера сменила другая команда):

1. **Лидерборд показывает последний сабмит, не best** — ряды немонотонны (iron
   19639→14692→22098, maze-B 165→212→180). Противник активно экспериментирует.
2. **«iron мы выигрываем» из разбора 06-28 — артефакт их временной регрессии.**
   Уже 06-11 у них было 19639 > наших 17171. Сейчас 22098 (+29% над нами). Вывод
   ideas-дока «iron — НЕ цель» **отменяется**: iron снова gap-карта.
3. Их **orz монотонно проседает** (8892→7795), а fulfill/iron растут — похоже на
   глобальную перебалансировку одного механизма (spreading/цена congestion), а не
   на per-map хаки. При этом даже просевший их orz = ×2.76 нашего.
4. **rand-A они отдали** (7720→6715, теперь ниже нас) и maze-B просел — их новый
   конфиг не бесплатный на открытых/малых картах.
5. room-A вырос скачком в середине июня (287=сток → 434) — вкрутили что-то
   прицельно под closed small-N.

---

## 3. Декомпозиция gap −1.296 и «цена задачи» в скоре

По убыванию вклада (Δ наш−опп):

| Ранг | Карта | Δscore | Доля gap | Задач до паритета | max_global (задач за +0.01) |
|--:|---|---:|---:|---:|---:|
| 1 | orz | −0.414 | 32% | +4970 | 12015 (120) |
| 2 | fulfill-A | −0.211 | 16% | +4890 | 23130 (231) |
| 3 | fulfill-C | −0.159 | 12% | +2946 | 18620 (186) |
| 4 | room-A | −0.131 | 10% | +125 | 952 (**9.5**) |
| 5 | fulfill-B | −0.113 | 9% | +8159 | 72750 (728) |
| 6 | room-B | −0.098 | 8% | +98 | 1002 (**10**) |
| 7 | maze-B | −0.074 | 6% | +19 | 256 (**2.6**) |
| 8 | iron | −0.054 | 4% | +4927 | 91325 (913) |
| 9 | maze-A | −0.045 | 3% | +9 | 198 (**2**) |
| 10 | bos | −0.004 | 0.3% | +42 | 12250 (123) |
| — | rand-A | **+0.006** | — | — | 18430 |

Два стратегических сдвига относительно разбора 06-28:

- **Warehouse-блок (fulfill-A/B/C = −0.483) теперь БОЛЬШЕ orz (−0.414).** 06-28 orz
  был 43% gap, теперь 32%; fulfill-блок — 37%.
- **Small-блок (room-A/B + maze-A/B = −0.348 ≈ 27% gap) стоит всего +251 задачу.**
  Из-за крошечных max_global это самые дешёвые score-очки на доске: maze-B +19 задач
  = +0.074 (столько же, сколько +8159 задач на fulfill-B... нет — fulfill-B −0.113 стоит
  +8159 задач). Ideas-док занизил small-блок, меряя «абсолютные счёты крошечные» —
  по score они совсем не крошечные. Это Hungarian-режим (n мал), там живы refine()/LNS
  и congestion-термы в cost.

---

## 4. Code-verified поправка №1: при reassign-off greedy-ветка живёт только на старте

Прошлые доки противоречили друг другу: «на orz/fulfill флагман ВСЕГДА greedy heap»
(02_orz_gap, 02_s_track, писались под reassign-ON эпоху #35) vs «в steady-state там
Hungarian» (ревью-поправка в ideas-доке). По коду (проверено 2026-07-02):

- Reassign-off: каждая owned-задача жёстко пинится за владельцем
  (`is_taken=true`, [scheduler_dispatch.cpp:231-274](../../src/scheduler/scheduler_dispatch.cpp)),
  освобождение — только по завершении задачи.
- `free_robots` = роботы без задачи
  ([topk_hungarian_greedy_scheduler.cpp:386-408](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp));
  гейт ветки — `n = free_robots.size()`, `n < threshold(2000)` → topk-Hungarian, иначе greedy heap
  ([:911-918](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp)).
- На eval-инстансах задач больше роботов (reveal ≈ 1.5N), fallback назначает всех →
  свободные роботы не копятся. Steady-state `n` ≈ финишеры за тик (единицы-десятки).

Следствия для профиля лидерборда (#14, reassign-off):

1. **Greedy-ветка работает на tick 0 (mass-assign всех N роботов) и практически
   никогда после.** Steady-state на ВСЕХ 11 картах — topk-Hungarian на крошечном n.
2. **Идея #2 ideas-дока (N-gated greedy-sw) в описанном виде ≈ no-op** для
   steady-state: гейт `free_robots ≥ big_n_threshold` не срабатывает. Реальная ось —
   **per-map sw в инкрементальном (Hungarian) режиме**: fulfill хочет sw=1/2, bos/rand-A
   — sw=5 (measured, improve.md). N-gate их не разделяет — разделяет только карта.
3. **Инициальная волна — отдельный объект оптимизации.** На orz tick-0 greedy
   (sw=5, congestion-blind) разом отправляет 4000 роботов по чокпойнтам — это и есть
   запуск затора, который stock planner потом не разруливает. Within-solve
   load-стампинг (идея #6) прицельно бьёт именно mass-assign (внутри одного solve
   есть обратная связь); для steady-state трикла нужен персистентный load-field
   (идея #4) — назначения по одному друг друга не видят.
4. Оба прошлых утверждения были верны каждый для своего профиля: под BG+reassign
   (#35, kDefaults сейчас) mass-free каждый тик держит n>2000 → греedy всегда; под
   reassign-off — Hungarian. Анализировать надо тот профиль, который шипим.

---

## 5. Code-verified поправка №2: per-map mode/reassign — бесплатный measured выигрыш

Из таблицы [02_s_track.md](../todo/02_s_track.md) (eval, 06-11): **#35 (BG+reassign)
лучше #14 на 7 картах из 11**, хуже только на fulfill-A/B/C (и flat iron):

| | orz | bos | rand-A | room-A | room-B | maze-A | maze-B | fulfill-A | fulfill-B | fulfill-C | iron |
|---|---|---|---|---|---|---|---|---|---|---|---|
| #35 vs #14 | **+13%** | +3.7% | +4.7% | +4.8% | +6.1% | +2.9% | +3.1% | −14% 🔴 | −26% 🔴 | −21% 🔴 | −0.7% |

Best-of-each(#14,#35) = **5.499 vs 5.310** (скоры 06-11) — т.е. **per-map профиль
(fulfill → sync+reassign-off, остальные → BG+reassign) даёт ~+0.19 задаром**, до
всякого нового механизма. Caveat: #35 и #14 — разные коммиты (месяц разработки),
часть дельт может быть кодом, а не mode/reassign; но fulfill-регресс атрибуцирован
механизмом (goal-flapping под fixed-goal PIBT), а плюсы на orz/малых согласуются с
reassign-коррекцией миопии. Проверяется одним локальным 2×2 (см. §8).

Инфра для per-map: `TestConfigOverride`
([config.hpp:1804-1878](../../src/utils/config.hpp)) — уже используется сабмитом #52
для per-map `planner_type`. Сейчас в структуре только planner-поля — **добавить
scheduler-поля** (`scheduler_mode`, `enable_reassign`, `source_weight`). ⚠ Проверить,
что `apply_test_config_overrides` реально вызывается на S-track сборке (там stock
Entry; наша обвязка scheduler'а живёт в `scheduler_dispatch.cpp` — путь применения
override'ов надо подтвердить или продублировать в scheduler-инициализации).

---

## 6. Профиль противника (обновлённые гипотезы)

Противник 07-02 **бьёт сток на всех 11 картах**: orz +164%, room-B +78%, maze-A +76%,
fulfill-B +57%, room-A +53%, iron +43%, fulfill-C +36%, maze-B +26%, fulfill-A +20%,
rand-A +20%, bos +17%. Относительно НАС их отрыв концентрируется там, где коридоры/
чокпойнты и большой N: orz ×2.76 ≫ fulfill-C +63% ≈ fulfill-A +58% > room-A +40% >
fulfill-B +38% > iron +29% > room-B +18% > maze-B +12% > maze-A +7%; паритет bos
(+0.6%) и rand-A (−1.5%).

Что это обновляет:

1. **«Warehouse movement-bound, у matcher'а малый headroom» — ОПРОВЕРГНУТО.**
   Scheduler-only fulfill-B +57% и iron +43% над стоком существуют. Headroom большой.
2. **iron — снова цель** (см. §2). Но: DHM на iron hard-off по памяти (F≈2.2M),
   годятся только лёгкие поля (endpoint/zone-load), не per-cell Дейкстра.
3. Паритет на bos/rand-A (наши Hungarian+sw5 сильны) + их провал rand-A после
   апгрейда → их механизм, вероятно, **глобальный congestion/spreading-слой в
   назначении**, который на открытых uniform-картах нейтрален-или-вреден, а в
   коридорных структурах даёт всё. Согласуется с гипотезами H1/H2 прошлого ресёрча
   (aggressive reassignment + congestion-aware cost) и с их же трейдом orz↓ iron↑
   при перетюнинге.
4. room-A скачок 287→434 (середина июня) — small-N механика (matching/congestion в
   closed rooms) у них добавилась отдельно. Наш room-A 315 — ближе к стоку 287, чем
   к их 440: на малых картах у нас Hungarian уже оптимален по matching → их +40%
   там НЕ от matching, а от чего-то ещё (spreading? throttle? порядок задач?).

---

## 7. Пере-ранжирование идей (дельта к [strack_improvement_ideas.md](strack_improvement_ideas.md))

| Идея (номер по ideas-доку) | Было | Стало | Почему |
|---|---|---|---|
| #1 reassign-OFF профиль | try-first, «+0.17» | **заменена на per-map mode/reassign профиль (§5), try-first** | Лидерборд уже = reassign-off; выигрыш не в глобальном off, а в split: BG+reassign на 7 картах (+0.19 measured), off на fulfill |
| #2 greedy-regime sw (N-gated) | try-first | **переформулирована: per-map sw через TestConfigOverride** | N-gate ≈ no-op при reassign-off (§4); tick-0 волну можно гейтить отдельно (greedy-ветка = почти только старт) |
| #13 task_metric min-over-4-dirs | bundle | bundle (без изменений) | Гнать до sw-свипа, как и было |
| #4 endpoint/schedule-derived load в get_dist | research-more | **try-first согласно новой роли: единственный рычаг steady-state** | §4.3: трикл-назначения не видят друг друга; персистентное поле — единственный congestion-сигнал для них; цели: fulfill + orz + **iron** (лёгкое поле, память ок) |
| #6 within-solve HM-gradient stamp | research-more | **повышена: прицельный фикс tick-0 mass-assign** | §4.3: внутри mass-solve есть self-feedback; orz-волна = главный таргет |
| #8 fleet-throttle | research-more | без изменений (big-bet orz) | Сначала проверить parking-поведение −1 |
| #16 refine() bounded-LNS малые карты | low priority | **повышена: small-блок = 27% gap за +251 задачу (§3)** | Плюс congestion-термы в Hungarian-cost на малых; противник на room-A +40% НЕ matching'ом — искать их механизм |
| #10 regret-order A/B | test (free) | test (free), без изменений | orz — единственный untested кейс |
| iron из целей исключён | «мы выигрываем» | **ВЕРНУТЬ в цели** | §2: их 06-28 iron был экспериментальной ямой; сейчас −0.054 |
| #5 self-heat DHM / #7 zone-Hungarian / #11 GRAND / #12 region-cap | research | research, порядок прежний | После калибровки #4 |

Не изменилось: blocker #3 (scheduler-DHM = no-op на S-track, heatmap пуст) — все
congestion-идеи обязаны быть heatmap-free; dead-end список ideas-дока в силе.

---

## 8. Порядок исполнения

Все прогоны — `./scripts/run_remote.sh ... --planners DEFAULT --schedulers
TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE`; крупные карты
`--parallel 4 --threads 16`, малые `--parallel 64 --threads 1`, раздельными командами.
⚠ kDefaults сейчас BG+reassign — для воспроизведения лидерборда (#14) форсить
sync+reassign-off.

0. **[диагностика, 1 прогон]** Локальная репликация #14-профиля на orz+fulfill-A +
   подтверждение §4 по логам: доля тиков mode=GREEDY vs TOPK_HUN (лог уже есть,
   [topk:70](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp));
   сойтись по порядку величины с eval (2825/8370).
1. **[try-first, measured]** 2×2 mode×reassign на fulfill-A/C + orz + rand-A + room-B →
   подтвердить §5 на ОДНОМ коммите → собрать per-map профиль (ожидание ~+0.19).
2. **[try-first]** per-map `source_weight` {1,2,5} на fulfill-A/B/C (инкрементальный
   режим, §4.2), bos как boundary-контроль; bundle #13. Ожидание: вернуть часть
   −0.167 к стоку на fulfill-A/C.
3. **[калибровка congestion]** #4 endpoint-load поле (`cong_w`, default 0) на
   fulfill + orz + iron. Вопрос эксперимента: двигает ли ХОТЬ ЧТО-ТО congestion-сигнал
   под fixed-goal planner. Если да →
4. **[orz mass-assign]** #6 within-solve stamp (HM-gradient, lazy reprice; default 0)
   — A/B на orz/bos/iron; смотреть отдельно первые ~500 тиков (волна) vs хвост.
5. **[small-блок]** refine() свип + congestion-терм в Hungarian-cost на
   room-A/B/maze-A/B (+251 задача = +0.35 — самый дешёвый score на доске).
6. **[big bets]** throttle #8 (сначала parking-проверка) → self-heat DHM #5 /
   zone-Hungarian #7 / GRAND #11 — по результатам шага 3.
7. Каждый шаг: результат → `BENCHMARK_BASELINES.md` + `readme/scheduler/results.md`,
   плюс/минус относительно eval-якорей #14.

**Сабмит-гигиена:** новый S-track сабмит с HEAD без профиля повторит #35-регресс
(kDefaults = BG+reassign). Собрать S-track сборку = per-map профиль из шага 1 +
победители шагов 2-5 (каждый под флагом, default = текущее поведение).

---

## 9. Открытые вопросы

1. Один ли это противник во всех трёх снапшотах (или смена лидера трека) — на выводы
   §6 влияет слабо, на трактовку их трейдов — сильно.
2. Применяется ли `TestConfigOverride` в S-track сборке (stock Entry) — проверить
   путь `apply_test_config_overrides` при живом только-scheduler'е (§5).
3. Точные ticks/reveal per eval-инстанс — для пересчёта throughput-потолков (не
   проверял; в докax есть N: bos 2000, orz 4000, fulfill-B 5000, fulfill-A/C 10000,
   iron 10000, rand-A 1500, room/maze — малые).
4. Механизм противника на room-A (+40% к нам при нашем оптимальном matching) —
   кандидат на отдельную линзу при следующем ресёрче.

## 10. Ссылки

- Предыдущий разбор (06-28, устаревшие цифры противника): [`strack_gap_analysis.md`](strack_gap_analysis.md)
- Ранжированные идеи + литература: [`strack_improvement_ideas.md`](strack_improvement_ideas.md)
- Сырьё 7 линз: [`../../../loop_ideas/scheduler_strack/research_2026-06-28/`](../../../loop_ideas/scheduler_strack/research_2026-06-28/)
- Code-verified механика: [`02_orz_gap.md`](../../../loop_ideas/scheduler_strack/02_orz_gap.md), [`03_warehouse_gap.md`](../../../loop_ideas/scheduler_strack/03_warehouse_gap.md), [`04_strack_history.md`](../../../loop_ideas/scheduler_strack/04_strack_history.md)
- Журнал сабмитов: [`../problem/submission.md`](../problem/submission.md) (#13/#14/#15/#16/#35 — S-track)
- Задача на реализацию: [`../todo/21_strack_ideas_impl.md`](../todo/21_strack_ideas_impl.md)
- Реализация (2026-07-02, ветка `scheduling-15/strack-ideas-package`, UNVERIFIED) и
  протокол тестирования: [`../todo/22_strack_package_testing.md`](../todo/22_strack_package_testing.md)

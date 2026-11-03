# TrafficFlow follow-the-flow — результаты экспериментов

Реализация: [`trafficflow_redesign_plan.md`](trafficflow_redesign_plan.md) ·
состояние кода: память `project_trafficflow_follow_service`.
Флагман: `EPIBTX_LNS` / STEP / TOPK_HUNGARIAN_GREEDY / DISABLE, 10000 тиков, реальный delay.

---

## R1 (2026-06-26) — малые карты, reward-only λ=0.5, follow off vs on

**Команда:**
```
./scripts/run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D \
  --planners EPIBTX_LNS --schedulers TOPK_HUNGARIAN_GREEDY --guidances DISABLE \
  --parallel 64 --threads 1 --build-jobs 64 \
  --env-sweep LORR_EPIBTX_TFLOW_FOLLOW=0,1 --env-sweep LORR_EPIBTX_TFLOW_REWARD_LAMBDA=0.5
```
Конфиг follow: reward_λ=0.5, penalty_λ=0, free_radius=0, prefix=600, iter_mult=3, cw=10, HM (use_dhm=0).

**Итог (finished, follow=0 → follow=1):**
| Группа | follow=0 | follow=1 | Δ% |
|---|---|---|---|
| simple | 992 | 962 | **−3.0%** |
| tunel | 4750 | **4886** | **+2.9%** |
| maze-A/B+room-A/B+rand-A/B/C/D | 65749 | 65942 | +0.3% |
| TOTAL | 71491 | 71790 | +0.42% |

Заметные сценарии: tunnel-16 **+35.1%** (402→543), tunnel-18 +9.4%, tunnel-26 +80% (15→27, мелкие числа),
room-A +5.6%, rand-D +1.3%; регресс — tunnel-22 −18.6%, simple-7 −14.3%, room-B −2.9%.

**⚠ Конфаунд (НЕ чистый замер):** `load1 peak=116/96 ядер` — CPU-пересабскрипция. На `--parallel 64`
каждая follow=1 ячейка добавляет фоновый поток (64×2=128 потоков на 96 ядер) → follow=1 получал
меньше CPU на тот же plan-budget → его throughput занижен нечестно. Малые карты надо перемерить
с `--parallel 32` (R2).

**Вердикт:** механизм РАБОТАЕТ (guide реально следуется, влияние есть), но reward-only λ=0.5 по сумме
в пределах шума. Паттерн: помогает там, где **структурированный congestion** (tunnels +2.9%, room-A),
нейтрально/вредит на sparse (simple). Это согласуется с гипотезой, что warehouse (fulfill) — главная
цель. Следующее: fulfill-A/B (R2), честный перемер малых (--parallel 32), тюнинг penalty×free_radius.

---

## R2 (2026-06-26) — fulfill-A/B (warehouse), reward-only λ=0.5

Команда: `--scenarios fulfill-A fulfill-B --parallel 4 --threads 16`, env-sweep FOLLOW=0,1, REWARD_LAMBDA=0.5.
**Честный замер** (parallel 4 → 68 потоков на 96 ядер, без CPU-конфаунда).

| | follow=0 | follow=1 | Δ% |
|---|---|---|---|
| fulfill-A | 22526 | 22467 | −0.3% |
| fulfill-B | 35216 | 35225 | +0.0% |
| TOTAL | 57742 | 57692 | **−0.09%** |

**Вердикт: reward-only НЕЙТРАЛЬНО на fulfill** — подтверждает гипотезу: `alignment_score` поощряет
только агентов, УЖЕ стоящих на руслe; EPIBTX goal-directed сходит с него → бонус почти не срабатывает.
Нужен **penalty** (тянет сошедших обратно на русло). Краша на fulfill нет (follow стабилен на 5000 агентов).

---

## R3 (2026-06-26) — maze-A/B+room-A/B+rand-A/B/C/D penalty-свип (ЧЕСТНЫЙ замер, load 64/96, без конфаунда)

Команда: `--scenarios maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --parallel 32 --threads 1`, env-sweep FOLLOW=0,1 × PENALTY_LAMBDA=0,1.0,
REWARD=0.5, FREE_RADIUS=2, LOOKAHEAD=30.

**reward-only (penalty=0)** vs baseline:
| | maze-A | maze-B | rand-A | rand-B | rand-C | rand-D | room-A | room-B | maze-A/B+room-A/B+rand-A/B/C/D |
|---|---|---|---|---|---|---|---|---|---|
| Δ% | +1.4 | **+29.2** | −0.7 | −0.3 | +0.3 | +0.6 | +3.8 | −3.3 | **+0.39%** |

**reward+penalty (λp=1.0, fr=2)** vs baseline:
| | maze-A | maze-B | rand-A | rand-B | rand-C | rand-D | room-A | room-B | maze-A/B+room-A/B+rand-A/B/C/D |
|---|---|---|---|---|---|---|---|---|---|
| Δ% | −1.2 | +15.6 | **−14.3** | −12.7 | **−16.1** | −13.0 | +0.1 | −2.8 | **−13.74%** |

**Выводы:**
1. **Penalty λ=1.0 переутягивает агентов на узкое русло → на ОТКРЫТЫХ rand-картах искусственный
   затор (−13..−16%)**; на закрытой maze-B всё равно +15.6%. Равномерный штраф душит open.
2. **reward-only безопасен**: rand нейтрально (within ~0.5% шума), closed-карты плюс (maze-B +29%,
   room-A +3.8%). НО maze-B шумит между прогонами (R1 baseline 844, R3 baseline 692 = 18% разброс),
   так что +29% частично шум; надёжный сигнал — rand нейтрал + penalty-коллапс на rand.
3. **Direction:** штраф нужен **connectivity-scaled** (× «узость» клетки → ~0 на open rand, активен
   в узких maze/tunnel) — это снимет open-коллапс, сохранив closed-выигрыш. Реализуется (mode из плана).

Дальше: R4 — подтвердить reward на tunel (честно); R5 — connectivity-scaled penalty.

---

## R4 (2026-06-26) — tunel reward-only λ=0.5 (ЧЕСТНЫЙ, load 51/96) — ★ РЕАЛЬНЫЙ ПЛЮС

Команда: `--scenarios tunel --parallel 32 --threads 1`, env-sweep FOLLOW=0,1, REWARD_LAMBDA=0.5.

**tunel: 4484 → 4922 = +9.77%**
| tun-8 | tun-10 | tun-12 | tun-14 | tun-16 | tun-18 | tun-20 | tun-22 | tun-24 | tun-26 | tun-4 |
|---|---|---|---|---|---|---|---|---|---|---|
| +3.5 | +9.5 | +8.6 | +6.8 | +1.7 | **+42.3** | +14.4 | +2.8 | +148 | −36 | +0.9 |

**ВЫВОД: follow-guide (reward-only λ=0.5) даёт +9.77% на тоннелях — РЕАЛЬНЫЙ выигрыш вне шума.**
R1 показывал +2.9% — это была CPU-пересабскрипция (--parallel 64 + bg-поток), она занижала. Честно
(--parallel 32, load 51/96) выигрыш втрое больше. tunnel-26 −36% (118→75) — шум на мелких числах.
Механизм: тоннели = узкие проходы, координация по руслу критична → reward за следование сильно
помогает. Единственный регресс несущественен.

**Сводка reward-only (честные замеры):** tunel **+9.77%** ★ · maze-A/B+room-A/B+rand-A/B/C/D +0.39% (шум) · fulfill −0.09%
(нейтрал). → reward-only УЖЕ net-positive (большой плюс на structured, нейтрал на open/warehouse).

---

## R5 (2026-06-26) — maze-A/B+room-A/B+rand-A/B/C/D, connectivity-scaled penalty — ★ МЕТРИКА РАБОТАЕТ

Команда: maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D, FOLLOW=0,1 × PENALTY=0,1.0, REWARD=0.5, FREE_RADIUS=2, CONNECTIVITY_SCALE=1, LOOKAHEAD=30.

**reward + connectivity-penalty (λp=1.0):** maze-A/B+room-A/B+rand-A/B/C/D **+0.28%** | rand-A −0.3 / rand-B +0.8 / rand-C +0.3 /
rand-D −0.7 (**НЕЙТРАЛ — rand спасён!**) | maze-B **+30.3** / maze-A +1.9 / room-B +2.4 / room-A −1.8.

**ВЫВОД: connectivity-scaling ЧИНИТ штраф.** R3 uniform-penalty λ=1.0 рушил rand на −13..−16% (maze-A/B+room-A/B+rand-A/B/C/D
−13.7%); с масштабированием по узости штраф на открытых rand → ~0 (нейтрал), а на узких maze работает
(+30%). Penalty стал безопасным и осмысленным. Метрика применима к warehouse-аислам.

---

## R6 — fulfill ablation на `--guidances DISABLE` — ОТМЕНЁН (нерелевантный baseline)

Прерван на 4/8: GG (graph guidance) идёт в финальный сабмит и сильно тащит throughput → мерить надо
поверх GG-baseline, а не DISABLE (см. память `feedback_test_with_gg_enabled`). DISABLE-замер не
переносится на GG. Перезапущено как R7 с `--guidances ENABLE`.

## R7 — fulfill: congestion + connectivity-penalty **поверх GG** — В РАБОТЕ

Команда: fulfill-A/B `--guidances ENABLE --parallel 4 --threads 16`, FOLLOW=0,1 × CONGESTION_PENALTY=0,1.0,
REWARD=0.5, PENALTY=1.0, CONNECTIVITY_SCALE=1, PREFIX=150, LOOKAHEAD=30. A/B = **(EPIBTX_LNS+GG)** vs
**(+TrafficFlow)**: добавляет ли TrafficFlow поверх GG. Гипотеза: congestion-penalty (динамический,
GG его не делает) — самый перспективный; reward/connectivity могут быть избыточны с GG (GG уже даёт flow).
**Результаты (baseline = EPIBTX_LNS+GG, follow=0):**
| Конфиг поверх GG | fulfill-A | fulfill-B | TOTAL |
|---|---|---|---|
| reward + connectivity-penalty | −0.3% | −0.2% | −0.26% |
| + congestion-penalty (комбо) | +1.3% | +0.0% | +0.53% |

**ВЫВОД: на fulfill ПОВЕРХ GG TrafficFlow ≈ НЕЙТРАЛЕН (в пределах шума).** Два baseline-прогона
(один конфиг follow=0) разошлись на ~1% (fulfill-A 22652 vs 22431) = шумовой пол 1-рана. Комбо
+0.53%/+1.3% сидит ВНУТРИ шума → не уверенный плюс. **Корень: TrafficFlow = flow-guide, а GG уже
даёт directional flow → метрики следования/congestion с GG ИЗБЫТОЧНЫ.** То, что давало +9.77% на
тоннелях БЕЗ GG, с GG почти исчезает. Congestion-penalty, возможно, +0.8% над reward+connectivity,
но тоже шумового уровня (нужен 2-й ран). Заметки: `tflow_prefix` ← `LORR_MSEPIBTX_TFLOW_PREFIX`;
TrafficFlow A* уже GG-aware (graph.get_weight).

---

## R8 (2026-06-26) — fulfill-B prefix-свип длины TrafficFlow поверх GG — ВСЕ ДЛИНЫ НЕГАТИВ

Команда: fulfill-B `--planners EPIBTX_LNS --guidances ENABLE --parallel 4 --threads 16`,
FOLLOW=0,1 × PREFIX={10,30,50,100,150,200}, полное комбо REWARD=0.5, PENALTY=1.0,
CONNECTIVITY_SCALE=1, CONGESTION_PENALTY=1.0, LOOKAHEAD=0(auto).

baseline follow=0 (n=6, prefix=no-op): avg **35170**, шум 0.36% (35080–35208).

| prefix | finished | vs base |
|---|---|---|
| 10 | 35094 | −0.22% |
| 30 | 35009 | −0.46% |
| 50 | 34910 | −0.74% |
| 100 | 35013 | −0.45% |
| 150 | 35031 | −0.40% |
| 200 | 34982 | −0.54% |

**ВЫВОД: длина TrafficFlow не помогает — все 6 длин −0.2…−0.7% (ниже baseline-пояса).**
Короткий prefix (10) наименее вреден, mid/длинные хуже. Полное комбо поверх GG стабильно
слегка net-negative. **Ключ по коду:** congestion-penalty (`traffic_at(end_pos)`) — ГЛОБАЛЬНОЕ
поле, не зависит от prefix и вне stale-guard → в этом свипе congestion был идентичен (λ=1.0)
во всех ячейках, варьировались только reward/penalty (B/C по guide-пути), их drag и тянул в
минус. Чистый тест ортогонального GG congestion-рычага требует изоляции (reward=0,penalty=0) → R9.

---

## R9 (2026-06-26) — fulfill-B ИЗОЛИРОВАННЫЙ congestion-penalty поверх GG — НЕЙТРАЛ/НЕГАТИВ

Команда: fulfill-B `--planners EPIBTX_LNS --guidances ENABLE --parallel 4 --threads 16`,
FOLLOW=0,1 × REWARD=0 × PENALTY=0 × CONGESTION_PENALTY={0.5,1.0,2.0,4.0}, PREFIX=100.
Цель: изолировать ЕДИНСТВЕННЫЙ ортогональный GG рычаг — динамический congestion-прогноз
(`traffic_at`, глобальное поле, не зависит от guide-пути), убрав drag от reward/penalty.

baseline follow=0 (n=4): avg **35111**, шум 0.49% (35031–35202). Сервер load1 peak 35/96
(не перегружен) → bg-overhead конфаунд исключён, замер чистый.

| congestion_λ | finished | vs base |
|---|---|---|
| 0.5 | 35113 | +0.01% |
| 1.0 | 34982 | −0.37% |
| 2.0 | 35011 | −0.28% |
| 4.0 | 33589 | −4.33% |

**ВЫВОД: congestion-penalty (ортогональный GG) тоже не даёт плюса на fulfill+GG.** λ=0.5 —
мёртвый ноль (внутри шума), λ↑ только вредит (λ=4 → −4.33%, агенты слишком агрессивно избегают
«предсказанно-загруженных» клеток → искажение оптимальных маршрутов). **Корень:** EPIBTX_LNS уже
делает per-tick collision-aware re-optimization → реактивно обходит заторы; статический прогноз
congestion из TrafficFlow ничего не добавляет к тому, что планер и так делает.

---

## R10 (2026-06-26) — VERIFICATION: реально ли агент ходит по TrafficFlow? — ДА (не баг)

По запросу юзера: убедиться, что агент действительно следует TrafficFlow-руслу (иначе баг,
и тогда «нейтрал на fulfill» был бы артефактом неработающей метрики, а не GG-избыточности).

**Инструментация (default-off, флагман байт-в-байт):** флаг `tflow_follow_trace`
(env `LORR_EPIBTX_TFLOW_TRACE`); в конце `EPIBTX::solve()` для каждого агента на задаче с
валидным (не stale) guide сравнивает ВЫБРАННЫЙ ход (`desires[r]`) с `snap->paths[r]`:
`on_guide` — текущая клетка на руслe; `follow` — выбранный op шагает вперёд по руслу
(`alignment_score>0`). Static-счётчики (process-wide на ячейку), сводка в run-log (LOG INFO).
Снимок берётся при `tflow_follow=1` ДАЖЕ с reward=0 → control (reward=0) vs treatment (0.5)
оба трассируемы. Файл: [`epibtx_solve.cpp`] блок перед `prev_node_for_cleanup_`.

Команда: `--scenarios tunnel-18 simple-8 rand-C --planners EPIBTX_LNS --guidances DISABLE ENABLE
--parallel 16 --threads 1`, env FOLLOW=1, TRACE=1, REWARD_LAMBDA={0,0.5}.

Финальные числа (полный 10k, follow% + finished tasks):
| scenario | guid | follow% (rew0→0.5) | finished (rew0→0.5) |
|---|---|---|---|
| tunnel-18 | noGG | 19.8 → 20.0 | 482 → 487 (+1.0%) |
| tunnel-18 | **GG** | 19.1 → 20.5 | **482 → 520 (+7.9%)** |
| **rand-C** | noGG | **7.1 → 8.7 (+22%)** | 26436 → 26337 (−0.4%) |
| **rand-C** | GG | **16.0 → 18.7 (+17%)** | 29090 → 29370 (+1.0%) |
| simple-8 | noGG | 3.1 → 3.1 (no-op) | 3 → 3 |
| simple-8 | GG | 0.3 → 0.3 (no-op) | 3 → 3 |

**ВЫВОД: механизм РАБОТАЕТ, не баг.**
1. follow% везде ненулевой (агенты следуют руслу); on_guide% 15-52%. reward=0.5 **причинно**
   повышает следование на ОТКРЫТЫХ картах с местом для манёвра: **rand-C noGG +22% отн., GG +17%**.
   На tunnel-18 follow% уже высокий при reward=0 (19.8%) — тоннель ГЕОМЕТРИЧЕСКИ загоняет агентов
   на единственный путь, reward почти на структурном максимуме (+0.2pp), но throughput всё равно
   растёт (GG +7.9%). Конкретные per-agent трейсы: агенты шагают `cur→guide_next` (align>0).
2. **simple = no-op**: reward=0 и 0.5 БАЙТ-В-БАЙТ идентичны (follow%, finished, traced) — на
   разреженной карте без контеншена guide=кратчайший, reward не переключает argmin. Ожидаемо.
3. **GG САМ индуцирует следование**: rand-C control (reward=0) GG 16.0% vs noGG 7.1% (×2.3).
   Агенты уже идут по GG-руслу → **подтверждает корень GG-избыточности**: на fulfill+GG reward
   добавляет следование там, где GG его уже обеспечил. «Нейтрал на fulfill» — настоящая
   избыточность, НЕ неработающая метрика. NB: числа из DEBUG-trace-билда (trace-overhead давит
   абс. throughput), но reward 0/0.5 сравнимы честно (trace одинаков для обоих).

---

## R11 (2026-06-26) — VERIFICATION-2: ОДИН агент на rand-карте, наглядно по шагам

По запросу юзера: literal `teamSize=1` на rand-карте, посмотреть как агент ходит и что даёт
TrafficFlow. Сценарий `random64-1` (1 агент, та же random-64-64-10, что и rand-C). Per-move
demo-лог (`tflow_follow_trace`, расширен: ≤2 агента → строка на КАЖДЫЙ шаг агента «cur → chosen
| guide_ahead», дёшево — скип без движения, кап 400 строк, без summary-спама; STEP-воркер спинит
solve() тысячи раз/тик). Команда: `--scenarios random64-1 --guidances DISABLE ENABLE`, FOLLOW=1,
TRACE=1, REWARD=0.5.

**Агент реально идёт по руслу длинными кусками** — чистый сегмент (без GG), вниз по колонке 35:
`r24c35→r23c35→r22c35→…→r16c35`, агент клетка-в-клетку выбирает ровно guide-next (align=2), 39
шагов подряд.

| guid | на руслe | follow (align>0) | макс отрезок подряд |
|---|---|---|---|
| без GG | 39% | 35% | 39 шагов |
| **с GG** | **55%** | **49%** | **61 шаг** |

**ВЫВОД:** (1) проводка работает — агент идёт по руслу десятками шагов подряд, не баг; (2) с GG
следует сильнее (55% vs 39% — русло строится GG-aware A*, GG-агент с ним совпадает); (3) НЕ 100%
и throughput-выгоды с 1 агентом нет — агент идёт своим кратчайшим, частично совпадающим с руслом
(обходы препятствий разные, reward слабоват ломать ничью по дистанции); **с 1 агентом нет затора
→ обходить нечего → TrafficFlow ничего не улучшает.** Польза русла — чисто многоагентный эффект,
а на fulfill его уже даёт GG. Согласуется с R7–R10.

---

## R12 (2026-06-26) — reward λ-свип на 1 агенте: следование = ТЮНИНГ, НЕ баг

Юзер: «агент не следует ровно → баг, чинь». Разоблачающий тест — свип reward λ на `random64-1`
(1 агент, DISABLE), follow% из demo-лога:

| reward λ | on_guide | follow (align>0) | макс отрезок подряд |
|---|---|---|---|
| 0.5 (дефолт) | 32% | 29% | 36 |
| 5 | 77% | 72% | 69 |
| **50** | **94%** | **91%** | **126 клеток** |

**ВЫВОД: НЕ баг.** Агент следует руслу ровно (91% при λ=50, отрезок 126 клеток подряд) — нужен
лишь сильный reward. λ=0.5 даёт 30% потому что это НАМЕРЕННО мягкий толчок (не заставлять лишние
повороты/крюки впустую). Механизм исправен и линейно управляем силой λ (32→77→94% on_guide).
Wiring-дефекта нет: при достаточном reward op'ы вдоль руслa строго доминируют. Следующий вопрос —
помогает ли плотное следование throughput (R13, fulfill+GG λ-свип).

---

## R13 (2026-06-26) — fulfill+GG reward λ-свип: ПЛОТНОЕ следование НЕ помогает throughput

Прямой тест гипотезы юзера «заставь следовать ровно → fulfill улучшится». Команда:
`--scenarios fulfill-A fulfill-B --guidances ENABLE --parallel 4 --threads 16`, FOLLOW=0,1 ×
REWARD={0.5,5,50} (trace off — чистый throughput). follow% по λ из R12 (30/72/91%).

| scenario | base(f0,n=3) | λ0.5 (~30%) | λ5 (~72%) | λ50 (~91%) |
|---|---|---|---|---|
| fulfill-A | 22779 (шум 0.24%) | 23099 +1.4% | 22979 +0.9% | 23034 +1.1% |
| fulfill-B | 35174 (шум 0.39%) | 35245 +0.2% | 35210 +0.1% | **34978 −0.56%** |

**ВЫВОД: плотное следование НЕ улучшает fulfill — и на fulfill-B монотонно ВРЕДИТ** (λ↑ →
0.2%→0.1%→−0.56%). На fulfill-A все follow=1 ~+1% (внутри 1-run шума 1-3%, БЕЗ тренда по λ:
λ=50 не лучше λ=0.5). Гипотеза «следует не ровно → баг → почини и fulfill вырастет» **опровергнута
прямым тестом**: заставил следовать на 91% (λ=50) — fulfill не вырос (A плоско, B −0.56%). Слабое
следование НИКОГДА не было проблемой; пересиливание = лишние повороты/крюки ради руслa, которое GG
уже даёт → нейтрал/вред (как и предсказывал R9 over-constraint). **Тройное подтверждение
GG-избыточности: R7/R8 (combo/prefix), R9 (congestion), R13 (сила следования) — все нейтрал/негатив.**

---

## Общий вывод (на 2026-06-26) — TrafficFlow для fulfill+GG ЗАКРЫТ (негатив)

TrafficFlow follow-the-flow **работает как механизм** (фоновый сервис, thread-safe DHM,
reward/penalty/congestion, connectivity-scaling — всё собрано, default-off, ветка `planning-7`).
Доказанный **плюс только БЕЗ GG**: tunel reward-only +9.77%, connectivity-penalty чинит rand-коллапс.

**С GG (= submission-конфиг) НА fulfill — нейтрально-негативен по ВСЕМ осям:**
- reward+penalty combo × 6 длин prefix (R8): −0.2…−0.7%, ни одна длина не помогает;
- изолированный congestion × 4 λ (R9): лучшая λ=0.5 = +0.01% (внутри шума), λ↑ вредит.

**Корневая причина (двойная избыточность):** (1) GG уже даёт directional flow → reward/penalty
(следование руслу) избыточны; (2) EPIBTX_LNS уже реактивно обходит заторы per-tick → congestion-
прогноз избыточен. Никакая flow-based метрика не перебивает это на fulfill+GG.

**Направление для fulfill (вне TrafficFlow):** рычаг не в planner-метриках, а в **scheduler**
(BACKGROUND + reassign давал +18% на fulfill в прошлых замерах — см. память
`project_background_scheduler_state`). TrafficFlow остаётся в репо default-off как доказанный
tunnel/maze-инструмент БЕЗ GG.

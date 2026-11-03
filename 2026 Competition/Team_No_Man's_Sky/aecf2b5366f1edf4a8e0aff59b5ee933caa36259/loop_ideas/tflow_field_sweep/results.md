# TrafficFlow field-by-field λ-свип — fulfill-A 10k (результаты по ходу)

Задача — [`agent_prompt.md`](agent_prompt.md). Измеряем вклад КАЖДОГО из трёх полей
TrafficFlow по отдельности при разных λ-слежения планера на **fulfill-A, EPIBTX(3) STEP,
файловый GG, real delay, 10000 тиков, `--parallel 2 --threads 16`**.

## Стратегия дампа + threading (решение сессии 2026-07-14)

Юзер выбрал **dump ON на всех 10k** (`LORR_TFLOW_DUMP=1 LORR_TFLOW_DUMP_FIELD=1`) — out.json
содержит guidePaths + trafficFlow поле для viewer (~3.8 ГБ/ячейка). Гоним **по 2 ячейки за
прогон** (`--parallel 2 --threads 16`, две λ-точки разом — ускорение перебора). Диск: 2×3.8=7.6ГБ
на сервере (32G свободно, влезает); `benchmark.py` затирает `logs/` в начале каждого прогона
(`shutil.rmtree`). После каждого прогона обе out.json перемещаю локально в
`bench_results/tflow_field_sweep/<test>/` (иначе следующий pull mirror --delete затрёт). Метрики
`metrics.trafficFlow.series` (compute_ms / on_path_frac / lag) и `numTaskFinished` — в out.json
под `-DLORR_STATS`, НЕ под флагом дампа (verified: `traffic_flow_series.hpp:46`,
`async_step_planner.cpp:356`).

⚠ **Переподписка CPU при p2×t16:** bg-поток TrafficFlow сам порождает `config.threads`=16
A\*-воркеров (`traffic_flow.cpp:1215,1263`) вдобавок к 16 потокам планера → одна fulfill-ячейка =
32 потока. Две ячейки разом = 64 потока на 32 ядра = **2× переподписка**. Это ПРЕУВЕЛИЧИВАЕТ
абсолютный bg-оверхед (метрику λ0 presence-инфра) относительно eval (там 1 задача = 32 потока на
16c×2HT). НО все ячейки в одинаковых условиях (ровно 2/прогон) → относительное сравнение λ и
полей валидно. Eval-эквивалент = p1×t16 (1 ячейка = вся машина) — при необходимости догоняем
λ0/λ4 отдельно для «чистого» абсолюта.

## Фикс-оси (во всех прогонах)

`LORR_PLANNER_MODE=STEP`, `LORR_GG_WAREHOUSE_FILE=1`, `LORR_EPIBTX_TFLOW_PRESENCE=1`,
`LORR_EPIBTX_TFLOW_FOLLOW=1` (обязателен — активирует сервис+снапшот+consumer),
`LORR_TFLOW_DUMP=1`, `LORR_TFLOW_DUMP_FIELD=1`. Планер EPIBTX(3), guidance ENABLE.

⚠ Env-λ подавляет per-map override (`shared_env_bridge.cpp:304`) → PRESENCE/FOLLOW задаём явно.

## Якоря (fulfill-A, из agent_prompt; мерялись БЕЗ полного дампа — абсолют тут будет чуть ниже)

| Конфиг | finished | Δ vs TF-off |
|---|---|---|
| TF-off (baseline) | 23893 | — |
| presence λ0 (инфра, congestion off) | 23143 | −3.1% (bg-оверхед) |
| presence λ2 | 23480 | −1.7% |
| **presence λ4** (текущий дефолт) | 24700–24930 | +3.4…+4.3% |
| presence λ6 | ~23873 | нейтрал |

Шум fulfill 1-run ~1-3% → для уверенного «плюса» дельта > ~700.

---

## Сводная таблица (заполняется ПО ХОДУ)

| Тест | Поле | λ | finished | Δ vs λ4(мой 23625) | on_path_frac | compute_ms_avg | lag_max | вердикт |
|---|---|---|---|---|---|---|---|---|
| A | presence | 0 | 22772 | −853 (−3.6%) | 0.999 | 214 | 0 | контроль presence-инфра (congestion off); bg-оверхед |
| A | presence | **4** | **23625** | реф. | 0.999 | 153 | 0 | **+853 (+3.75%) над λ0** — congestion-штраф работает |
| A | presence | 2 | 23360 | −265 (−1.1%) | 0.999 | 163 | 0 | +588 (+2.58%) над λ0 — недобор до пика |
| A | presence | 6 | 23510 | −115 (−0.5%) | 0.999 | 147 | 0 | +738 (+3.24%) над λ0 — за пиком, спад |
| A | presence | 8 | 23792 | +167 (+0.7%) | 0.999 | 108 | 0 | +1020 (+4.48%) над λ0 — лучший в A |
| A | presence | 4b | 23610 | −15 | 0.999 | 144 | 0 | повтор λ4: разброс vs 23625 = **15 (0.06%)** — within-шум крошечный |
| B | bad (λpres=0) | 0.5 | 22586 | — | 0.999 | 250 | 0 | vs presence-λ0(22772): −186 (−0.82%) — слегка вредит |
| B | bad (λpres=0) | 1 | 23195 | — | 0.999 | 250 | 0 | vs 22772: +423 (+1.86%) — помогает; bad-инфра compute_ms 250>214 |
| B | bad (λpres=0) | 2 | 22744 | — | 0.999 | 236 | 0 | vs 22772: −28 (−0.12%) — на уровне контроля |
| B | bad (λpres=0) | 4 | 23072 | — | 0.999 | 229 | 0 | vs 22772: +300 (+1.32%) |
| C | traffic (λpres=0) | 0.5 | 22007 | — | 0.999 | 203 | 0 | vs 22772: −765 (−3.36%) — ВРЕДИТ |
| C | traffic (λpres=0) | 1 | 22012 | — | 0.999 | 204 | 0 | vs 22772: −760 (−3.34%) — ВРЕДИТ |
| C | traffic (λpres=0) | 2 | 21240 | — | 0.999 | 199 | 0 | vs 22772: −1532 (−6.7%) — ВРЕДИТ сильнее |
| C | traffic (λpres=0) | 4 | 19939 | — | 0.999 | 201 | 0 | vs 22772: −2833 (−12.4%) — КАТАСТРОФА |
| D | pres4+bad1 | — | 23752 | +127 | | | | vs presence-only λ4(23625): +0.54% — bad не добавляет (шум) |
| D | pres4+bad4 | — | 23377 | −248 | | | | −1.05% — bad4 слегка вредит поверх presence |
| D | pres4+traffic0.5 | — | 23652 | +27 | | | | +0.1% — нейтрально (presence доминирует) |
| D | pres4+traffic1 | — | 22900 | −725 | | | | −3.1% — traffic вредит поверх presence |
| E | pres4 bg_period=50 | — | 23273 | −352 | | | | throttle bg 50ms: −1.5% vs presence-λ4 |
| E | pres4 bg_period=100 | — | 23822 | +197 | | | | throttle bg 100ms: +0.8% (в шуме) |

**Наблюдение по абсолюту:** мои значения ниже якорей промпта (λ0: 22772 vs 23143 −1.6%; λ4:
23625 vs 24700 −4.4%) и выигрыш λ4−λ0=+3.75% vs якорный +6.7% — прямое следствие p2-переподписки
(bg-оверхед преувеличен, часть выигрыша съедена). Направление и пик — воспроизводятся.

---

## Лог прогонов (хронологически)

### Прогон 1 (2026-07-14): Тест A / presence λ=0,4
- `run_remote.sh --scenario fulfill-A --planners "EPIBTX(3)" --guidances ENABLE --kill-running`
  `... TFLOW_PRESENCE=1 TFLOW_FOLLOW=1 BAD=0 BUILD_TRAFFIC=0 CONGESTION_PENALTY_LAMBDA=0,4`
  `TFLOW_DUMP=1 TFLOW_DUMP_FIELD=1 --steps 10000 --parallel 2 --threads 16 --build-jobs 32`
- rc=0, total 1535s (25.6 мин), sim wall median=1088s, **parallelism 1.4×**; ресурсы:
  load1 peak=**32.3/32 ⚠contention**, mem peak 87/128 GB, lifelong peak=2.
- Дампы: `bench_results/tflow_field_sweep/A_presence/lambda{0,4}_out.json` (по 3.7 ГБ, dump+field ON).
- **λ0: finished=22772**, compute_ms_avg=214, on_path_frac=0.999, lag_max=0, cycles=2001.
- **λ4: finished=23625**, compute_ms_avg=153, on_path_frac=0.999, lag_max=0, cycles=2001.
- Вывод: presence-congestion λ4 даёт +853 (+3.75%) над λ0-контролем. p2-переподписка сжала
  абсолют и выигрыш vs якорь — направление подтверждено, копаем оптимум λ (пары 2,6 и 8+повтор4).

### Прогон 2 (2026-07-14): Тест A / presence λ=2,6
- `... CONGESTION_PENALTY_LAMBDA=2,6` p2×t16 10k dump ON. rc=0, total 1483s, sim wall 1026/1037s.
- ⚠ После симуляции ~7 мин висело `0/2` — это **медленный post-parse 3.8G дампов** (не краш:
  оба out.json 3.8G целы, лог без segfault). Издержка dump-on: +5-7 мин/прогон на парсинг метрик.
- **λ2: finished=23360**, compute_ms_avg=163, on_path_frac=0.999.
- **λ6: finished=23510**, compute_ms_avg=147, on_path_frac=0.999.
- Дампы: `bench_results/tflow_field_sweep/A_presence/lambda{2,6}_out.json`.
- Форма горба: 0(22772) < 2(23360) < **4(23625 пик)** > 6(23510). Оптимум λ4 подтверждается.

### Прогон 3 (2026-07-14): Тест A / presence λ=4,8 (λ4 replicate + λ8)
- `... CONGESTION_PENALTY_LAMBDA=4,8` p2×t16 10k dump ON. rc=0, total 1484s, sim wall 1041/1058s.
- **λ4b: finished=23610** (vs прогон1 λ4=23625 → разброс 15, 0.06% — within-config шум ничтожен).
- **λ8: finished=23792** (лучший в тесте A, +1020/+4.48% над λ0).
- Дампы: `lambda4b_out.json`, `lambda8_out.json`.

---

## Вердикт Тест A — AgentField (presence) congestion λ-свип

| λ | 0 | 2 | 4 (avg 2 run) | 6 | 8 |
|---|---|---|---|---|---|
| finished | 22772 | 23360 | 23617 | 23510 | 23792 |
| Δ над λ0 | — | +2.6% | +3.7% | +3.2% | +4.5% |

- **Presence-congestion РАБОТАЕТ:** любой λ≥2 бьёт λ0-контроль (presence-инфра без штрафа) на
  +2.6…+4.5%. λ0 = чистый bg-оверхед presence-инфраструктуры (преувеличен p2-переподпиской).
- **Оптимум размыт — плато λ4-λ8** (23510-23792, полоса ~1.2%). λ8 формально лучший, но within-run
  шум λ4 = 0.06%, а между λ4/λ6/λ8 ~1% → это плато, не острый пик. Дефолтный λ4 — в плато, ок.
- Расхождение с якорем промпта: там λ8 = спад (−0.5%), у меня λ8 = лучший. Возможно p2-переподписка
  смещает landscape, либо fulfill-A 1-run шум ~1% (память говорит 1-3%). Знак и рабочесть — совпали.
- **Вклад поля: presence = положительный, ~+3-4% (плато λ4-λ8).**

## Вердикт Тест B — BadField (изолированно, presence-congestion λ=0)

| bad λ | 0.5 | 1 | 2 | 4 |
|---|---|---|---|---|
| finished | 22586 | 23195 | 22744 | 23072 |
| Δ vs presence-λ0 контроль (22772) | −0.82% | +1.86% | −0.12% | +1.32% |

- **BadField изолированно НЕ даёт систематического сигнала.** Значения колеблются ±2% вокруг
  presence-λ0-контроля БЕЗ монотонного тренда (0.5↓, 1↑, 2≈0, 4↑) → похоже на 1-run шум (fulfill
  ~1-2%), а не эффект штрафа. Лучшая точка (λ1, +1.86%) вдвое слабее presence-λ4 (+3.75%) и
  немонотонна → в полосе шума.
- compute_ms 229-250 (bad-инфра дороже presence 143-214) — поле добавляет bg-оверхед без ясной
  отдачи. **Вклад поля: bad ≈ нейтрален/шум (изолированно на fulfill-A).**
- Оговорка: within-config шум мерился только на presence-λ4 (0.06%); скачки bad ±2% предполагают,
  что реальный 1-run шум fulfill выше 0.06% — нужен replicate для строгого вывода (отложено).

## Вердикт Тест C — TrafficField (изолированно, presence-congestion λ=0)

| traffic λ | 0.5 | 1 | 2 | 4 |
|---|---|---|---|---|
| finished | 22007 | 22012 | 21240 | 19939 |
| Δ vs presence-λ0 контроль (22772) | −3.36% | −3.34% | −6.7% | −12.4% |

- **TrafficField congestion ВРЕДЕН и МОНОТОНЕН** — единственное поле с чётким однонаправленным
  сигналом. Чем выше λ, тем хуже (λ4 = −12.4%). Даже минимальный λ0.5 = −3.4%.
- Причина по данным: traffic-поле (агрегация guide-`paths_`) штрафует клетки, через которые идут
  guide-пути — а на warehouse это коридоры к полкам. Штрафуя их, планер уводит агентов С
  оптимальных маршрутов → прямая потеря throughput. fleet_norm (min(1,5000/N)) не спасает при λ≥2.
- compute_ms ~200 (build_traffic агрегация paths_ добавляет bg-оверхед — как presence, но без
  выгоды). **Вклад поля: traffic = категорически отрицательный. Держать OFF.**

## Итог field-by-field (изолированно, база presence-λ0=22772)

| Поле | Лучшая точка | Δ vs контроль | Вердикт |
|---|---|---|---|
| **presence** (AgentField) | λ4-λ8 | **+3-4%** | ✅ положительный (единственное полезное) |
| bad (BadField) | λ1 | +1.9% немонотонно | ≈ шум/нейтрал |
| traffic (TrafficField) | λ0.5 | −3.4% (до −12.4%) | ❌ вреден, держать OFF |

## Вердикт Тест D — комбинации поверх presence-λ4 (23625)

| комбо | pres4+bad1 | pres4+bad4 | pres4+traffic0.5 | pres4+traffic1 |
|---|---|---|---|---|
| finished | 23752 | 23377 | 23652 | 22900 |
| Δ vs presence-only λ4 | +0.5% | −1.1% | +0.1% | −3.1% |

- **Комбинирование НЕ окупается.** Любое поле поверх presence-λ4 в лучшем случае нейтрально
  (bad1 +0.5%, traffic0.5 +0.1% — в пределах шума), обычно вредит (bad4 −1.1%, traffic1 −3.1%).
- presence-congestion **доминирует и самодостаточно**: лёгкий traffic0.5 (изолированно −3.4%)
  поверх presence растворяется в нейтраль, но traffic1 уже пробивает вред. bad не добавляет.
- **Оптимум flagship = presence-only, λ4-λ8. bad/traffic не включать.**

## Вердикт Тест E — bg-throttle (presence λ4 + FOLLOW_BG_MIN_PERIOD_MS)
- bg_period=0 (непрерывный, = presence-λ4): 23625 (реф). period=50: 23273 (−1.5%). period=100: 23822 (+0.8%).
- **Не значимый рычаг:** period=100 маргинально +0.8% (в шуме), period=50 вредит. Троттлинг bg-потока
  не окупается как отдельная настройка. (Оверхед bg преувеличен p2-переподпиской; на eval p1×t16
  bg не переподписан, эффект троттла ещё меньше.)

## 🏁 ИТОГ fulfill-A свип (A-E, все прогоны на 1532d0b4, p2×t16 dump-on, 10k)
1. **presence (AgentField) — единственный рабочий рычаг: +3-4%, плато λ4-λ8.** Дефолт λ4 корректен.
2. bad (BadField) — шум (немонотонно ±2%, изолированно и в комбо).
3. traffic (TrafficField) — **вреден монотонно** (−3.4% … −12.4%). Держать OFF.
4. Комбо поверх presence — не окупается (≤ presence-only).
5. bg-throttle — не значим.
→ **Вывод: flagship fulfill-A = presence-only congestion λ4 (как сейчас в override). Прочие поля не трогать.**

### Прогон 4 (2026-07-14): Тест B / bad λ=0.5,1 (presence-congestion λ=0, BAD=1)
- `... TFLOW_BAD=1 CONGESTION_PENALTY_LAMBDA=0 BAD_PENALTY_LAMBDA=0.5,1` p2×t16 10k dump ON.
  rc=0, total 1569s, sim wall 1117/1134s (bad-поле чуть медленнее presence-only).
- **bad λ0.5: finished=22586**; **bad λ1: finished=23195**. compute_ms_avg≈250 (bad-инфра дороже).
- ⚠ CSV-колонки `tflow_bad_penalty_lambda`/`tflow_bad` пустые (не в build_config_json) — finished
  брал из out.json по имени (`tflow_bad_penalty_lambda=…`). Минорный баг стат-экспорта, не влияет.
- Дампы: `bench_results/tflow_field_sweep/B_bad/bad{0.5,1}_out.json`.

### Прогон 5 (2026-07-14): Тест B / bad λ=2,4
- `... TFLOW_BAD=1 CONGESTION_PENALTY_LAMBDA=0 BAD_PENALTY_LAMBDA=2,4` p2×t16 10k dump ON. rc=0,
  total 1543s, sim wall 1102/1130s. Pull медленный (сеть ~2.5 MB/s, ~10 мин).
- **bad λ2: finished=22744** (cms 236); **bad λ4: finished=23072** (cms 229). Дампы ~4.0 ГБ (bad
  добавляет данные в дамп). `bench_results/tflow_field_sweep/B_bad/bad{2,4}_out.json`.

### Прогон 6-7 (2026-07-14): Тест C / traffic λ=0.5,1 (на main) + 2,4 (ветка planning-49 @ 1532d0b4)
- `... BUILD_TRAFFIC=1 CONGESTION_PENALTY_LAMBDA=0 TRAFFIC_PENALTY_LAMBDA=<λ>` p2×t16 10k dump ON.
  Пары rc=0. traffic 0.5=22007, 1=22012, 2=21240, 4=19939 — монотонный вред.
- Дампы: `bench_results/tflow_field_sweep/C_traffic/traffic{0.5,1,2,4}_out.json`.
- ⚠ Пары 0.5,1 гнались на исходном рабочем дереве (= коммит 1532d0b4 до merge с origin/main);
  пары 2,4 — на ветке `planning-49/tflow-field-sweep @ 1532d0b4` (тот же код, для сравнимости).

### Прогон 8-9 (2026-07-14): Тест D комбо (ветка planning-49 @ 1532d0b4)
- D1 `CONGESTION=4 BAD=1 BAD_PENALTY=1,4`: presence4+bad1=23752, presence4+bad4=23377.
- D2 `CONGESTION=4 BUILD_TRAFFIC=1 TRAFFIC_PENALTY=0.5,1`: presence4+traffic0.5=23652, +traffic1=22900.
- Дампы: `bench_results/tflow_field_sweep/D_combo/pres4_{bad1,bad4,traffic0.5,traffic1}_out.json`.

### Прогон 10 (2026-07-14): Тест E / bg-throttle presence-λ4 + FOLLOW_BG_MIN_PERIOD_MS=50,100
- rc=0. bg50=23273, bg100=23822 (числа извлечены с сервера python-стримингом — pull был убит из-за
  медленной сети ~1.5MB/s; дампы viewer не нужны). Вывод: bg-throttle не значим.
- С этого момента cross-map прогоны идут с **PULL_JSON=0** (не тянем тяжёлые out.json — медленно
  + память; finished берём из CSV, дампы качаем только при сильном сигнале). См.
  [cross_map_results.md](cross_map_results.md).

_(дополняется после каждой пары)_

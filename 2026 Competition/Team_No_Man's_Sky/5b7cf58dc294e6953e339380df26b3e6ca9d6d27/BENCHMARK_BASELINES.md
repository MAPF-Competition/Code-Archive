# BENCHMARK_BASELINES — исторические эталонные результаты

Центральный реестр результатов прогонов для сравнения «улучшили / ухудшили». **После КАЖДОГО
эксперимента** сверяйся с таблицами ниже, и если результата для данной (карта × конфиг) ещё нет —
**дополняй** (новая строка с ПОЛНЫМ набором настроек). Правило закреплено в `solution/CLAUDE.md`
(секция «Baseline-трекинг результатов»).

## Как пользоваться
1. Прогнал эксперимент → нашёл строку с той же картой и максимально близким конфигом.
2. Сравнил `finished` (главная метрика — `numTaskFinished`). Дельта > шума (rand-C ~0.5% within-run,
   ~2.5% between-run; крупные карты 1-run variance ~1-3%) → реальный плюс/минус; иначе шум.
3. Нет подходящей строки → добавь её (даже если это «просто baseline»). Указывай ВСЕ оси конфига.
4. Источник истины по тому, что реально гонялось — имя `logs/out/out_*.json` (кодирует
   `<scenario>_<idx>_<PLANNER>_d<depth>_<SCHED>_<EXEC>_<GUID>`; `CONFIG` = компилируемый дефолт) +
   CSV `logs/benchmark_results_<scenario>.csv`.

## ⚠️ Шум измерений и порог достоверности (ОБЯЗАТЕЛЬНО прочитать перед выводом «улучшили»)
**Корневая причина шума: scheduler в режиме BACKGROUND НЕДЕТЕРМИНИРОВАН.** Воркер крутится в отдельном
потоке; сколько итераций он успеет до дедлайна тика — зависит от таймингов ОС/планировщика, а НЕ от
конфига. Один и тот же бинарь+конфиг даёт разный `finished` от прогона к прогону. Это не seed — это
гонка воркера с дедлайном. (То же касается planner-STEP.)

**Замеренные величины шума (dense, p16×t1, 2026-06-19):**
- **dense Σ8, ОДИН И ТОТ ЖЕ конфиг (lookahead off)** по 5 прогонам: 51499 / 51989 / 52042 / 52096 /
  52307 → разброс ~**1.5%** чисто между прогонами.
- **Одна ячейка** между 2 прогонами скакала на **−666 задач (~3% на rand-C-классе)**; per-map шум:
  **maze-B ±7-14%(!), room ±2.5-5%, rand-A ±2-6%, rand-C/D ~1-1.5%** (maze/room практически нечитаемы
  по одной ячейке — мало задач, высокая дисперсия). fulfill (крупные) 1-run ~1-3%.

**Порог достоверности:** дельта dense Σ8 **< ~2.5%** за ОДИН прогон = ШУМ, не вывод. Для заявки об
улучшении нужна **multi-run медиана (≥3) или среднее ≥2 стабильных прогонов**. Сравнивать лучше
**within-run** (off-ячейка в ТОМ ЖЕ прогоне через `--env-sweep FLAG=0,...`) — это гасит between-run шум;
но per-cell async-шум всё равно остаётся, поэтому усреднять.

**Урок сессии 2026-06-19 (NB для будущих агентов — не наступать второй раз):** ВСЕ найденные за сессию
«+~1%» оказались ШУМОМ при проверке усреднением: source_weight 5→9 (+1.0/+1.6/+0.05% — нестабильно),
bg_reassign_guard RANDOM-gated (+0.88%, в шуме), lookahead PCT (1-run pct5 **+0.81%** → 2-run среднее
**+0.07%**, т.е. ноль; см. `loop_ideas/scheduler_throughput_2026-06-19/lookahead_dense_2run.md`). Ни один
не прошёл порог. **НЕ адоптировать sub-2.5% single-run дельты, не радоваться одиночному «+1%».**

**2026-06-27 (scheduling-14, ещё один в копилку «не рычаг»):** regret-ordered greedy heap matching
(`greedy_regret_order`, default-off env `LORR_TOPK_HUNGARIAN_GREEDY_REGRET_ORDER`) — high-regret роботы
назначаются первыми в `solve_greedy_heap` (RMCA-style). EPIBTX(3) STEP, BACKGROUND+reassign, GG ENABLE,
10k, p4×t16: fulfill-A 20556→20590 (+0.17%), fulfill-B 30542→30579 (+0.12%) — **within-noise**. Флаг
ПОДТВЕРЖДЁННО активен (scheduler solve_ms_avg ниже: A 187.5→174.7, B 48.4→45.8), но throughput не двигает:
жадная миопия назначения не bottleneck — reassign её уже корректирует. Качество назначения = не рычаг
fulfill. Default-off, [negative]. Детали `readme/scheduler/results.md`.

**2026-06-27 (GG warehouse col_sections — FLAT, дефолт тюнингован):** `LORR_GG_WAREHOUSE_COL_SECTIONS=2,4,6,8`
на fulfill (EPIBTX d3, BACKGROUND+reassign, GG ENABLE, 10k, p4×t16). Дефолт cols=6 (A=20596/B=30561 ≈ known).
Все в шуме, нет когерентного знака: A cols=2 +0.14%/4 −1.22%/8 −0.86%; B cols=2 −0.27%/4 −0.06%/8 +0.06%.
**col_sections=6 уже оптимален** — GG-warehouse snake-grid настроен (несмотря на то, что НИКОГДА не свипался —
hard-coded 6 удачен). Детали `loop_ideas/gg_warehouse/iter1_results.md`.

**2026-06-27 (GG warehouse PENALTY one-way-bias — within-noise, 2-run; rep1 +2.26% БЫЛ ШУМ):** `LORR_GG_WAREHOUSE_PENALTY`
(сила one-way bias, дефолт 90 = 4.5x). Тест гипотезы GG-highway. rep1: fulfill-A penalty=40 **+2.26%** (единственный
borderline-сигнал сессии!) → rep2 НЕ воспроизвёл (+0.19%). Свинг 2.26%→0.19% = классический BACKGROUND-шум.
penalty=20/200/400 нейтр/нег обе карты. **Правило 2 прогонов поймало шумовой спайк ДО ложного шипа.** GG исчерпан
на ОБЕИХ осях (col_sections+penalty); GG-highway-редизайн теперь LOW-EV (proxy опроверг обе стороны). Дефолт 90
остаётся. Детали `loop_ideas/gg_warehouse/iter2_penalty_results.md`.

## Flagship-дефолты (config.hpp kDefaults, верифицировано по коду 2026-06-16)
Если в строке таблицы поле = «CONFIG» — значит использован этот дефолт (не оверрайдился в CLI):
- **scheduler** = `TOPK_HUNGARIAN_GREEDY`, scheduler mode = `BACKGROUND` (config.hpp:1560,1566)
- **executor** = `PRIORITY_TPG` (config.hpp:1722)
- **guidance** = `GraphGuidance ENABLE` (config.hpp:1698)
- **planner mode** = `STEP` (async worker, config.hpp:1306)
- **depth** = 3, revisit = 10 (config.hpp:1311-1312)
- compiled planner.type по умолчанию = `EPIBTX` (2026-06-24, было `PEPIBTX_LNS`; plain
  single-thread флагман, mode STEP). Откат на портфель — `.type = PEPIBTX_LNS`.
- delay = **реальный pDelay** из JSON (НЕ `--delay disable`); lifelong: `-c 1 -s <ticks> -d 3 -p 1800000 -t 900`.

Throughput в таблицах = `finished / ticks` (для 10k: ÷10000). Главная метрика — **finished**.

**Refactor-смоук EPIBTX·STEP (2026-06-24, сервер 96 ядер, p64×t1, 10k, CONFIG):** simple 802 /
tunel 4103 / dense 55057 / **Σ 59962** (vs EPIBTX·STEP baseline 2026-06-22 Σ57014: +5.2%, НО
конфаунд — planning-3 гейты `*_random_only` false→true + смена машины 64→96 ядер + p16→p64, НЕ
рефактор). schedErr 25 (rand-C 2, rand-D 23); прочие 27 сценариев 0. Рефактор byte-identical by
construction (`git diff config.hpp` = только `.type` PEPIBTX_LNS→EPIBTX). Разбор —
`solution/readme/planners/results.md`.

---

## EPIBTX solve_passes / single-pass (2026-06-26, planning-6)
Новый флаг `LORR_EPIBTX_SINGLE_PASS=1` (default-off, байт-в-байт): форсит РОВНО один EPIBTX::solve()
вместо multi-pass (default solve_passes=4, score-gated). Within-run A/B sp=0,1; EPIBTX small ×2 (STEP),
fulfill ×1 (p4×t16); + LNS double_base 0,1 (SYNC). 10k, реальный pDelay, PULL_JSON=0. Разбор:
[`readme/planners/epibtx_solve_passes_2026-06-26.md`](solution/readme/planners/epibtx_solve_passes_2026-06-26.md).
Архивы `bench_results/passes_{epibtx_small_run1,run2,lns_double_base_sync,epibtx_fulfill}/`.

| конфиг | sp=0 / db=0 (default) | sp=1 / db=1 | Δ throughput | solve_ms 0→1 |
|---|---:|---:|---:|---|
| EPIBTX small ALL Σ29 (×2) | 67014/67241 | 54240/54146 | **−19.3%** (разброс 0.4%) | 3.4→2.7 (dense 11→9) |
| EPIBTX fulfill-A (10000) | 19935 | 18732 | **−6.0%** | 97→51 (~2×) |
| EPIBTX fulfill-B (5000) | 30052 | 30487 | +1.4% (нейтрал, шум) | 43→25 |
| EPIBTX_LNS small ALL (double_base, SYNC) | 82760 | 82696 | −0.1% (нейтрал) | n/a (budget-bound) |

**Вывод:** single_pass НЕ окупается. Multi-pass рефайн дёшев (gated early-stop) и критичен на
coordination-limited картах (small −19.3%, вне шума, 2 прогона). Вред шкалируется с координацией:
small dense −19% ≫ fulfill-A −6% ≫ fulfill-B нейтрал (navigation-limited). Speedup ~2× на fulfill реален,
но throughput-цена перевешивает везде кроме fulfill-B. EPIBTX_LNS baseline уже single (default), второй
baseline нейтрал (−0.1%) + budget-bound → даже speedup'а нет. **Дефолт multi-pass верен; флаг default-off.**
⚠ Починен стале-коммент config.hpp:730 «solve_passes 1 (default)» → дефолт 4.

---

## fulfill-B (warehouse.domain, 5000 агентов)
threading: `--parallel 1 --threads 16` (крупная карта). Все ниже — 10000 тиков, реальный pDelay,
scheduler/executor/guidance = CONFIG-дефолты (TOPK_HUNGARIAN_GREEDY·BACKGROUND / PRIORITY_TPG /
GG ENABLE), planner mode STEP, depth 3.

| дата | planner | sched | exec | guid | mode | ticks | threading | finished | throughput | прим. |
|---|---|---|---|---|---|---|---|---|---|---|
| 2026-06-15 | EPIBTX | CONFIG | CONFIG | CONFIG | STEP | 10000 | p1×t16 | 29668 | 2.97 | baseline plain EPIBTX |
| 2026-06-15 | EPIBTX_LNS | CONFIG | CONFIG | CONFIG | STEP | 10000 | p1×t16 | 34712 | 3.47 | +17% над EPIBTX |
| 2026-06-16 | EPIBTX_LNS | CONFIG | CONFIG | CONFIG | STEP | 10000 | p1×t16 | **34789** | 3.48 | повтор (±шум vs 34712); baseline для MT-фикса |
| 2026-06-15 | PEPIBTX_LNS2 | CONFIG | CONFIG | CONFIG | STEP | 10000 | p1×t16 | CRASH | — | SIGSEGV (adaptive-budget gate, ДО фикса) |
| 2026-06-16 | PEPIBTX_LNS2 | CONFIG | CONFIG | CONFIG | STEP | 10000 | p1×t16 | **34732** | 3.47 | ✅ ПОСЛЕ ФИКСА: краша нет, ≈ EPIBTX_LNS (−0.16% = в пределах шума) |

**Заметки:** EPIBTX_LNS = одношаговый LNS destroy/repair + op_inherit warm-start (STEP async).
PEPIBTX_LNS2 = shared-main MT-LNS (threads=8 воркеров). До 2026-06-16 MT падал segfault'ом
(не был в `async_step_lns_enabled_here` → adaptive-бюджет off → dead-tick overflow). **ФИКС
2026-06-16** (executor_dispatch.cpp:2154, +`PEPIBTX_LNS2` в gate): краша нет, MT=34732 ≈
EPIBTX_LNS=34789 (−0.16%, шум) → цель «MT не хуже EPIBTX_LNS» ДОСТИГНУТА.

## fulfill-A/B (warehouse.domain) — STEP vs SYNC_STEP (2026-06-22)
EPIBTX, 10000 тиков, реальный pDelay, budget config-дефолт (A=5000ms, B=900ms), depth 3,
scheduler/exec/guid = CONFIG. Threading **`--parallel 2 --threads 16`** (по запросу — обе ячейки разом;
OOM нет, RAM ≤27/125GB). Архивы: `bench_results/fulfill{A,B}_epibtx_step_sync_20260622/`.

| дата | scenario | mode | finished | throughput | wait_share | stuck% | прим. |
|---|---|---|---|---|---|---|---|
| 2026-06-22 | fulfill-A (10000 аг) | **STEP** | **19248** | 1.925 | 0.181 | 0.09 | ≈ прежний baseline ~19700 (стр.358), шум |
| 2026-06-22 | fulfill-A (10000 аг) | SYNC_STEP | 13827 | 1.383 | 0.367 | 12.91 | **−28.2% vs STEP** |
| 2026-06-22 | fulfill-B (5000 аг) | **STEP** | **29540** | 2.954 | 0.101 | 0.0 | |
| 2026-06-22 | fulfill-B (5000 аг) | SYNC_STEP | 25020 | 2.502 | 0.167 | 0.0 | **−15.3% vs STEP** |
| 2026-06-22 | fulfill-A · **EPIBTX_LNS** | **STEP** | **21419** | 2.142 | 0.235 | 0.65 | **+11.3% vs EPIBTX·STEP**; +53.1% vs LNS·SYNC |
| 2026-06-22 | fulfill-A · **EPIBTX_LNS** | SYNC_STEP | 13993 | 1.399 | 0.364 | 9.09 | **+1.2% vs EPIBTX·SYNC** — LNS в SYNC НЕ окупается |
| 2026-06-22 | fulfill-B · **EPIBTX_LNS** | **STEP** | **34546** | 3.455 | 0.129 | 0.0 | **+16.9% vs EPIBTX·STEP**; +28.5% vs LNS·SYNC |
| 2026-06-22 | fulfill-B · **EPIBTX_LNS** | SYNC_STEP | 26888 | 2.689 | 0.214 | 2.74 | **+7.5% vs EPIBTX·SYNC** — LNS в SYNC начал окупаться |
| 2026-06-25 | fulfill-A · LNS **d3** | **STEP** | **22997** | 2.300 | — | — | sched_err=1; **+30.5% vs SYNC·d3**; ≈эталон 21419 (+7%, mask=51) |
| 2026-06-25 | fulfill-A · LNS **d3** | SYNC_STEP | 17627 | 1.763 | — | — | **sched_err=581** (нестабилен); ↑ vs 13993 (mask=51) |
| 2026-06-25 | fulfill-A · LNS **d4** | STEP | 20123 | 2.012 | — | — | sched_err=3; **d4 −12.5% vs d3** (глубина не окупается) |
| 2026-06-25 | fulfill-A · LNS **d4** | SYNC_STEP | 12650 | 1.265 | — | — | sched_err=335; d4 −28% vs d3 |
| 2026-06-25 | fulfill-B · LNS **d3** | STEP | 35042 | 3.504 | — | — | sched_err=0; **+13.7% vs SYNC·d3**; ≈эталон 34546 |
| 2026-06-25 | fulfill-B · LNS **d3** | SYNC_STEP | 30822 | 3.082 | — | — | sched_err=0; ↑ vs 26888 (mask=51) |
| 2026-06-25 | fulfill-B · LNS **d4** | **STEP** | **35193** | 3.519 | — | — | sched_err=0; **d4≈d3** (+0.4% шум); +20.7% vs SYNC·d4 |
| 2026-06-25 | fulfill-B · LNS **d4** | SYNC_STEP | 29157 | 2.916 | — | — | sched_err=0; d4 −5.4% vs d3 |
| 2026-06-26 | fulfill-B · LNS d3 **+TrafficFlow** combo, **GG ENABLE** | STEP | 34910–35094 | — | — | — | base(f0,n=6)=35170 шум0.36%; prefix-свип {10..200} ВСЕ −0.2…−0.7% (R8, negative) |
| 2026-06-26 | fulfill-B · LNS d3 **+TrafficFlow** congest-only, **GG ENABLE** | STEP | 35113 (λ0.5) | — | — | — | base(f0,n=4)=35111 шум0.49%; congest λ0.5=+0.01%, λ4=−4.33% (R9, ортог-GG рычаг тоже негатив) |

## PEPIBTX (кластеры) vs EPIBTX — fulfill A/B 10k (2026-06-29, planning-24) — ❌ НЕГАТИВ
Новый `PlannerType::PEPIBTX` (default-off): параллельный plain EPIBTX через cap-bounded
кластеризацию агентов (env `LORR_PEPIBTX_CLUSTER_MAX_AGENTS`). EPIBTX(3) STEP, scheduler/
executor/guidance = CONFIG-дефолт, depth=3, 10000 тиков, реальный pDelay, **p4×t16**.
`--scenario fulfill-A fulfill-B --planners EPIBTX PEPIBTX --env-sweep LORR_PEPIBTX_CLUSTER_MAX_AGENTS=100,200,400`.
EPIBTX ×3 (env игнор) = within-run шум. Архив `bench_results/pepibtx_cluster_10k_20260629/`.

| scenario | EPIBTX single (×3, avg) | PEPIBTX cap100 | PEPIBTX cap200 | PEPIBTX cap400 |
|---|--:|--:|--:|--:|
| fulfill-A (10000) | 20319/20534/20561 (**20471**, σ1.2%) | 5142 (−74.9%) | 7459 (−63.6%) | 9616 (−53.0%) |
| fulfill-B (10000) | 30526/30465/30426 (**30472**, σ0.3%) | 18187 (−40.3%) | 25090 (−17.7%) | 27597 (−9.4%) |

Вердикт: **ОТРИЦАТЕЛЬНЫЙ, вне шума на обеих** (EPIBTX 3-прогона σ 0.3-1.2% ≪ дельты −9…−75%).
Монотонно: больше cap → меньше регресс (cap→N = деградация в baseline). Корректность OK
(нет краша/Invalid Actions; plannerErr не выше EPIBTX — STEP-артефакт у обоих). Причина:
плотный warehouse = ОДИН конфликт-компонент; cap-split теряет cross-cluster push-chains +
маскирование топит границу в WAIT → меньше движущихся. Ниша cluster-decomp (линза C) —
средняя плотность, не fulfill. PEPIBTX остаётся default-off; флагман не затронут.
## PEPIBTX2 (кооперативный shared-state MT над plain EPIBTX) vs EPIBTX/EPIBTX_LNS — fulfill 10k (2026-06-29, planning-25)
Фаза 2: master plain `EPIBTX::solve()` + K=16 воркеров улучшают ОДНО общее состояние
push-chain'ом (как PEPIBTX_LNS2), + новизна: региональная диверсификация воркеров (env
`LORR_PEPIBTX2_REGION_DIVERSITY`). STEP, depth=3, sched/exec/guid=CONFIG, реальный pDelay,
**p4×t16**. EPIBTX/EPIBTX_LNS ×2 (env игнор)=шум. `div0` ≡ существующий PEPIBTX_LNS2.

| scenario | EPIBTX plain | EPIBTX_LNS | PEPIBTX2 div0 | PEPIBTX2 div1 (region) |
|---|--:|--:|--:|--:|
| fulfill-A (10000) | 20484 (σ0.3%) | 23639 (σ0.5%) | **24010** (+17.2% vs plain, +1.6% vs LNS) | 23789 (−0.9% vs div0) |
| fulfill-B (10000) | 30496 (σ0.2%) | 35664 (σ0.02%) | 35581 (+16.7% vs plain, −0.2% vs LNS) | 35607 (+0.1% vs div0) |

Вердикт: **смешанный.** ✅ Кооперативный MT над plain EPIBTX доказан (+16-17% над plain, в
отличие от Фазы 1 кластеров −53/−75% — деление теряет координацию, кооперация нет). ⚠ НО
PEPIBTX2 ≈ EPIBTX_LNS (в шуме) — 16-поточный MT и 1-поточный LNS сходятся к одному
budget/quality-потолку на fulfill → НЕ submission-апгрейд над EPIBTX_LNS. ❌ region-diversity
(рекомендация SUMMARY) — негатив (больше итераций, но локальные ходы меньшей ценности;
commit-конфликты не были лимитом, accept-rate 82-88% при random). default-off, флагман +
PEPIBTX_LNS2 байт-в-байт. Архив `bench_results/pepibtx2_shared_mt_10k_20260629/`.

## PEPIBTX редизайн (MT-постройка раундами + MT-LNS) vs EPIBTX_LNS — dense 10k (2026-06-29, planning-26)
Постройка K воркерами раундами по priority-order (feasibility-accept push-chains, cap 4
раунда), затем MT-LNS до end_time. STEP, depth=3, sched/exec/guid=CONFIG (GG ENABLE),
реальный pDelay, **p16×t4** (MT нужен threads>1; 64 ядра < 96 → без oversubscribe).
Baseline EPIBTX/EPIBTX_LNS — зафиксированный (тот же binary, не перегонялся).

| класс | EPIBTX_LNS (base) | PEPIBTX_LNS (cap4) | Δ% |
|---|--:|--:|--:|
| simple | 1198 | **1240** | +3.5 |
| tunnel | 5541 | 5300 | −4.3 |
| maze | 12549 | **12628** | +0.6 |
| room | 18927 | 16204 | **−14.4** (вне room-шума ±5%) |
| rand | 67236 | **70206** | +4.4 |
| **TOTAL** | **105451** | **105578** | **+0.1 (паритет)** |

**fulfill (p4×t16, within-run A/B):** fulfill-A EPIBTX_LNS 23855 / PEPIBTX_LNS 21855
(**−8.4%**); fulfill-B 35666 / 35403 (−0.7%, паритет); Σ 59521 / 57258 (**−3.8%**).

Вердикт: **НЕГАТИВ** (паритет на dense +0.1%, регресс на fulfill Σ −3.8%). 2 бага найдены
по данным и исправлены: (1) consider-gate рушил постройку tunnel'ов −99% → feasibility-accept;
(2) постройка-до-сходимости голодала LNS на rand −60% → cap 4 раунда (dense прогрессия
−40.9%→−16.5%→+0.1%). НО регресс на самых плотных картах (dense-room −14.4%, fulfill-A −8.4%):
MT feasibility-постройка КАЧЕСТВЕННО хуже однопоточного `EPIBTX::solve()` (multi-pass+wait_retry)
на плотном warehouse. Прямое доказательство — phase2 PEPIBTX2 (master `EPIBTX::solve()`+MT)
давал fulfill-A +1.6%. **Находка (Task 1 предвидел): распараллеливание ПОСТРОЙКИ не окупается;
single-thread master + MT-LNS (phase2) ≥ full-MT (этот редизайн).** Acceptance не достигнут.
default-off, флагман байт-в-байт. Архивы `bench_results/pepibtx_{dense,fulfill}_cap4_20260629/`.

## fulfill-A/B — DHM λ-curve (EPIBTX d3, 2026-06-26)
EPIBTX(3) STEP, TOPK_HUNGARIAN_GREEDY·BACKGROUND, PRIORITY_TPG, GG ENABLE, 10000 тиков, реальный
pDelay, budget A=5000/B=900ms, threading **p4×t16**. `--env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=0,3,6,9,12`.
Источник out_*.json. (sched BACKGROUND недетерминирован → ±1-3% шум на fulfill.)

| λ | fulfill-A (10000) finished | fulfill-B (5000) finished |
|---|---|---|
| 0 (DHM off) | 16942 | 25653 |
| 3 | 19870 | **30248** |
| **6 (default)** | **20038** | 30017 |
| 9 | 19955 | 29994 |
| 12 | 19671 | 29515 |

DHM **+18.3%** (A) / **+17.0%** (B) над off (подтверждает DHM-ablation выше). λ-плато [3,6] (±0.8%),
λ12 −1.8/−2.4% и медленнее → **λ насыщена, не рычаг.** Дальше — signal_mode / decay / threshold/cap /
reward (iter1B+, `loop_ideas/dhm_fulfill/`).

## fulfill-A/B + dense — DHM signal_mode WAIT vs PRESENCE (EPIBTX d3, 2026-06-26, planning-10)
Что копит heatmap-коллектор (executor_dispatch.cpp:695). fulfill p4×t16, dense p64×t1, GG ENABLE, 10k.

| signal_mode | fulfill-A | fulfill-B | dense rand-Σ |
|---|---|---|---|
| 2 MOVEMENT | 18916 | 29747 | — |
| 1 PRESENCE (старый деф) | 20122 | 30129 | 57852 |
| **0 WAIT (НОВЫЙ деф)** | **20529–20632** | **30486–30553** | 57750 (−0.2%) |

WAIT **+1.5-2.4%** warehouse (мульти-реп: A 20038/20122→~20570; B 30017/30129→~30520), random нейтрально,
инертно везде ещё (DHM off на не-RANDOM/не-WAREHOUSE). λ/decay насыщены; obj_path_progress reward −4..−16%
(антагонист DHM, награда за прямоту = затор). **ШИП: компилируемый дефолт `stuck_signal_mode` 1→0** (08494b45).
Откат `LORR_EPIBTX_STUCK_SIGNAL_MODE=1`.

**2026-06-25 (depth × mode, p4×t16, 10k, реальный delay):** подтверждает STEP-доминирование на fulfill
(A STEP·d3 **+30.5%**, B **+13.7%**) и добавляет: **depth=4 на fulfill НЕ окупается** (A d4 хуже d3 на
12–28%; B d4≈d3); **SYNC даёт schedule-errors на fulfill-A** (581/335 vs STEP 1–3) — синхронный solve
не успевает за 10000 агентов. Лучший fulfill-конфиг = **STEP·d3**. Полный разбор:
`solution/readme/planners/step_sync_depth_matrix_2026-06-25.md`.

**Вывод: STEP выигрывает на ОБЕИХ fulfill** (A +39.2%, B +18.1%), обратно мелким картам (≤1500 аг:
SYNC≈STEP). **Тренд по числу агентов** (гипотеза «меньше агентов → SYNC успеет» направленно верна, но
не дотягивает до победы): SYNC отстаёт −28.2% (10000 аг) → −15.3% (5000 аг) → ≈0 (≤1500). На fulfill-A
SYNC замораживает 12.91% агентов; на fulfill-B stuck исчезает (0%), но STEP всё равно лучше за счёт
routing (motion_ratio 0.78 vs 0.69, wait_share 0.10 vs 0.17). **Бюджет не лимитирует** (solver A=170ms/
5000, B=63ms/900; dead_tick≈0, executor не голодает) — дело в КАЧЕСТВЕ плана. Гипотеза почему: async
STEP-воркер крутит solver не блокируя executor и разруливает заторы; SYNC получает меньше эффективного
solve-времени (прямо не измерено — telemetry-пробел owned-инстанса). [[project_step_vs_sync_verdict]].

**EPIBTX_LNS (fulfill-A, 2026-06-22):** STEP 21419 vs SYNC 13993 = **STEP +53.1%** (разрыв ШИРЕ, чем
у не-LNS +39.2%). **LNS окупается ТОЛЬКО в STEP** (+11.3% над EPIBTX·STEP 19248), а в SYNC почти ноль
(**+1.2%** над EPIBTX·SYNC) — синхронный blocking стартвит LNS: 9.09% агентов застряли (vs 0.65% у
STEP), LNS-итерации не успевают развести. bad_exit=0, OOM нет, dead_tick≈0 (краш-риска SYNC·LNS не
реализовался). Архив `bench_results/fulfillA_epibtxlns_step_sync_20260622/`.

**EPIBTX_LNS fulfill-B (5000 аг, budget 900ms):** STEP **34546** vs SYNC **26888** = STEP +28.5%
(уже не +53% — разрыв сужается с меньшим числом агентов, как и у не-LNS). **Глобальный максимум
fulfill = EPIBTX_LNS·STEP** (B 34546, A 21419). Ключевое: **LNS·SYNC прирост растёт A→B** (+1.2% →
**+7.5%** над EPIBTX·SYNC) — на fulfill-B SYNC меньше стартвится (stuck 2.74% vs 9.09% на A), LNS
успевает помочь. Но STEP·LNS прибавляет больше (+16.9%) → **связка LNS+STEP оптимальна на обеих**.
bad_exit=0, OOM нет. Архив `bench_results/fulfillB_epibtxlns_step_sync_20260622/`.

## perf-loop iter1: global -march=x86-64-v3 (AVX2/FMA) — НЕГАТИВ (perf-1, 2026-06-24)
Флаг `LORR_MARCH_V3` (CMake, default-OFF, `-march=x86-64-v3 -ffp-contract=off`; ISA ≤ v3,
0 AVX-512 по objdump). A/B = два прогона run_remote (compile-time, не env-sweep). Конфиг:
EPIBTX / TOPK_HUNGARIAN_GREEDY / PRIORITY_TPG / DISABLE, 10k тиков, real delay, CONFIG-дефолты.

| дата | scenario | threading | metric | baseline SSE2 | v3 AVX2 | Δ |
|---|---|---|---|---|---|---|
| 2026-06-24 | dense Σ8 | p16×t1 | finished | 55430 | 55290 | −0.25% (шум) |
| 2026-06-24 | fulfill-A | p1×t16 | finished | 19507 | 19562 | +0.28% (шум) |
| 2026-06-24 | fulfill-A | p1×t16 | solve_ms_avg | 139.573 | 143.477 | **+2.8% (не быстрее)** |

**Вердикт: global -march=v3 НЕ окупается** — finished flat, solve_ms flat-to-slower.
Root cause: hot-path (`init_smart_dist_dp` HM-scatter, `get_used` scatter-read) —
pointer-chasing, не contiguous → gcc auto-vec эмитит AVX2 только в холодном коде (8206
инстр., не в bottleneck). **Код удалён** из main (негатив, не захламлять); метод ISA-audit
(objdump grep zmm/opmask) и параметры — в `loop_ideas/perf_loop/iter1_march_v3.md`. Архив `bench_results/perf_iter1/`.
(NB: baseline fulfill-A 19507 ≈ STEP-baseline 19248 стр.82, within-noise; dense Σ8 55430 >
записанного 51491 — кодбейз эволюционировал, для A/B сравниваю v3 vs ЭТОТ baseline.)

## perf-loop iter2: профиль + software-prefetch — НЕГАТИВ (perf-1, 2026-06-24)
Профиль fulfill-A (`LORR_EPIBTX_DIAG_STATS` phase_us, per-solve): **solve_loop/get_used = 56.6%**
(доминант, scatter), seed 17.4%, init_smart_dist 11%, cleanup 10.5% → hot-path ~85%
scatter/memory-latency-bound (НЕ init, как считалось). Software-prefetch MLP в `get_used`
(`LORR_EPIBTX_PREFETCH`, default-OFF):

| дата | scenario | config | metric | pf=0 | pf=1 | Δ |
|---|---|---|---|---|---|---|
| 2026-06-24 | dense Σ8 | EPIBTX_LNS p16×t1 env-sweep | finished | 65924 | 65749 | −0.27% (шум) |
| 2026-06-24 | fulfill-A | EPIBTX p2×t16 env-sweep | finished | 19312 | 19298 | −0.07% |
| 2026-06-24 | fulfill-A | EPIBTX p2×t16 env-sweep | solve_ms_avg | 144.3 | 172.1 | +19% (НЕ prefetch — contention) |

**Вердикт: prefetch НЕ окупается** — dense Σ8 −0.27% (OoO Zen3 уже перекрывает мелкий
trip; на dense нет cache-промахов: used_pos/edge в L1/L2). fulfill solve_ms +19% — артефакт
memory-contention двух concurrent-ячеек (parallel=2), НЕ эффект prefetch (parallel=1 нужен
для чистого solve_ms). **Код удалён** (негатив). **Измерение:** finished ±0.6% стабилен,
solve_ms ±15% между прогонами + parallel=2 contention → perf мерить через LNS finished.
Детали: `loop_ideas/perf_loop/iter2_profile.md`.

### E1: LORR_SYNC_STEP_FULL_BUDGET — рычаг ПРОВАЛИЛСЯ (2026-06-22, default-off)
Гипотеза «SYNC budget-starved (80ms vs STEP 480/280ms) → дай period-бюджет → догонит».
EPIBTX, 10k, real delay, p2×t16. Архив `bench_results/sync_fullbudget_e1_20260622/`.

| дата | сценарий | planner mode | finished | throughput | заметка |
|---|---|---|--:|--:|---|
| 2026-06-22 | fulfill-A | STEP | 19155 | 1.916 | baseline (this build) |
| 2026-06-22 | fulfill-A | SYNC_STEP (80ms) | 14991 | 1.499 | −22% vs STEP |
| 2026-06-22 | fulfill-A | SYNC_STEP + **FULL_BUDGET** | **9902** | 0.990 | **−34% vs SYNC** ❌ tax-killed |
| 2026-06-22 | fulfill-B | STEP | 29408 | 2.941 | baseline (this build) |
| 2026-06-22 | fulfill-B | SYNC_STEP (80ms) | 25100 | 2.510 | −15% vs STEP |
| 2026-06-22 | fulfill-B | SYNC_STEP + **FULL_BUDGET** | 24394 | 2.439 | −2.8% (шум; budget non-binding) |

**Вывод:** бюджет-гипотеза РЕФУТИРОВАНА как fixable-рычаг. Full budget починил план
(stuck A 6.2%→0.02%) НО throughput рухнул (q4_q1=1.07, w 2.9M→16.1M) из-за
**move_all_wait tax** (`Simulator.cpp:127,146-155`: синхронный solve >100ms съедает
тики из бюджета 10000; STEP прячет solve в async-worker → tax не платит). SYNC
structurally не может заюзать больший бюджет synchronously. **FULL_BUDGET default-off.**

### E2: LORR_EPIBTX_ZERO_PREDICT — predicted-state = ГЛАВНАЯ причина (2026-06-22)
async STEP-worker от РЕАЛЬНОГО state (zero_predict) vs predicted. Нет tax + полный
budget. EPIBTX, 10k, real delay, p2×t16. Архив `bench_results/sync_zeropredict_e2_20260622/`.

| дата | сценарий | config | finished | throughput | заметка |
|---|---|---|--:|--:|---|
| 2026-06-22 | fulfill-A | STEP (predicted) | 19135 | 1.914 | baseline |
| 2026-06-22 | fulfill-A | STEP **zero_predict** | **12824** | 1.282 | **−33% (real-state, async, no tax)** |
| 2026-06-22 | fulfill-B | STEP (predicted) | 29516 | 2.952 | baseline |
| 2026-06-22 | fulfill-B | STEP **zero_predict** | 24683 | 2.468 | −16% (≈SYNC-80ms 25100 → чисто quality) |

**ИТОГ SYNC<STEP на fulfill:** причина = КАЧЕСТВО плана (predicted-vs-real), бюджет
вторичен и нечиним. Real-state теряет −16% (B, без budget/tax-конфаундов) … −33% (A)
ДАЖЕ async+full budget+no tax. EPIBTX нужен speculative forward-predict для
reservation-координации. **Рабочий рычаг SYNC≥STEP НЕ найден (доказанный негатив):**
все real-state режимы (SYNC/TICK/SIM_SYNC/zero_predict) = −16%…−34%; лекарство =
predicted-committed async = STEP (текущий флагман). Ресёрч-ветка `planning-1`.

---

## orz (game.domain orz900d, ~4000 агентов) — planner × mode × scheduler.mode (2026-06-24)
orz = единственная MapType::GAME, HM ~69 GiB → гонять **СЕРИЙНО** `--parallel 1 --threads 16`
(2 инстанса = ~120 GB = OOM-грань; см. память `project_orz_ram_serial`). 10000 тиков,
реальный pDelay, scheduler=TOPK_HUNGARIAN_GREEDY, executor=PRIORITY_TPG, guidance=ENABLE,
source_weight=5, dijkstra_lambda=6, stuck_lambda=3 (дефолты). Прогон `20260623T222700Z`.
Ячейка orz @10k ≈ 15 мин (LNS ~21 мин). ⚠ Локальные orz-числа НЕ равны eval (#25 eval=12015),
но КОРРЕЛИРУЮТ — меряем относительную дельту над main.

| planner | planner.mode | scheduler.mode | finished | vs baseline |
|---|---|---|--:|--:|
| **EPIBTX** | **SYNC_STEP** | **DEFAULT** | **5620** | **+33.5%** |
| EPIBTX | SYNC_STEP | BACKGROUND | 5575 | +32.4% |
| EPIBTX | STEP | BACKGROUND | 4672 | +11.0% |
| EPIBTX | STEP | DEFAULT | 4656 | +10.6% |
| PEPIBTX_LNS | STEP | DEFAULT | 4266 | +1.3% |
| PEPIBTX_LNS | STEP | BACKGROUND | **4210** | **baseline = текущий main (CONFIG)** |

**Вывод Exp1:** на orz **mode SYNC_STEP = доминирующий рычаг (+20%)**, plain EPIBTX > LNS
(+9%), scheduler.mode нейтрален (шум ~1%).

**Exp2-3 (ablation+sweep на EPIBTX+SYNC_STEP+DEFAULT):** dijkstra_lambda=0 (+1.5%) +
stuck_lambda=0 (+2.4%) → both-off **5805** (post-#25 фичи, тюненные на RANDOM/dense, мягко
вредят orz). source_weight sweep: sw=5 оптимум (sw1=5526<sw3=5607<**sw5=5801**>sw7=5674).
sw=5 повторил both-off (5801≈5809) → разброс 0.1% (SYNC_STEP+DEFAULT низкошумный).

### ⭐ orz-ОПТИМУМ: `EPIBTX + SYNC_STEP + scheduler.mode=DEFAULT + DIJKSTRA_LAMBDA=0 + STUCK_LAMBDA=0 + sw=5` = **5805 = +37.9% над main (4210)**
Env: `LORR_PLANNER=EPIBTX LORR_PLANNER_MODE=SYNC_STEP LORR_SCHEDULER_MODE=DEFAULT LORR_EPIBTX_DIJKSTRA_LAMBDA=0 LORR_EPIBTX_STUCK_LAMBDA=0`.
Реконструирует #25 (eval 12015 = EPIBTX+SYNC_STEP до post-#25 stuck/dijkstra-регрессий).

**Exp4 (minimal-gate):** LNS+SYNC_STEP=4420 (лишь +5% над main) ≪ EPIBTX+SYNC_STEP=5620 →
полный выигрыш требует planner=EPIBTX (не только mode-flip). ⚠ **Конфликт с флагманом
(orz→EPIBTX+SYNC_STEP vs fulfill→LNS+STEP) по planner+mode → решение юзеру по map-гейту.**

### ✅ SHIPPED (planning-3, коммит 6ba7247f): stuck/dijkstra random_only=true
Флагман-совместимый кусок выигрыша БЕЗ гейта: stuck_lambda+dijkstra_lambda были post-#25,
тюнились на RANDOM/dense, активны на orz и вредили. Флип `random_only` false→true
(config.hpp:1514,1557) выключает их на non-RANDOM (dijkstra — non-RANDOM-non-warehouse, gate
сохраняет fulfill). **Флагман orz: 4210 → 4690 = +11.4% (подтверждено новыми дефолтами, без env).**
Регрессия: dense Σ8 +0.06%, fulfill-B ±0.07%, simple нейтрал. iron дефолт крашит Signal11
(pre-existing). Откат env. **Остаётся финальный full test-system (fulfill-A/C, bos, tunel).**
Разбор: `solution/readme/planners/results_orz.md`, `loop_ideas/orz_improvement/`.

### ⭐ INFINITY-кампания iter6 (2026-06-28) — SHIPPED orz→SYNC + DHM-off override
Конфиг базы: planner **EPIBTX d3** (flagship `.type`), scheduler **TOPK_HUNGARIAN_GREEDY +
mode=BACKGROUND** (flagship), executor PRIORITY_TPG, guidance **GG ENABLE**, map orz900d (GAME,
~4000 агентов), **10000 тиков**, реальный pDelay, threading `--parallel 2 --threads 16` (within-run
A/B) либо `--parallel 1` (RAM-serial). source_weight=1 (TOPK flagship).

**Рычаг = mode SYNC_STEP, +8%.** 4 within-run A/B (mode подтверждён bridge-логом): STEP→SYNC
Exp A 5787→6251 (+8.0%), Exp G 5759→6228 (+8.1%), Exp H 5874→5833 (−0.7% выброс), Exp I
5909→6428 (+8.8%). SYNC выигрывает 3/4. Независимое подтверждение — **eval-рекорд #25
(EPIBTX+SYNC=12015 orz = all-time Line Honours)**. ⚠ orz-шум **BETWEEN-run ~9%**, within-run
~0.4% → A/B мерить в ОДНОМ benchmark.py-ране; pull через **`PULL_JSON=0`** (finished в CSV).

**SHIPPED** (config.hpp `test_config_override(ORZ)`): `{.planner_mode=SYNC_STEP,
.disable_congestion=true}`. Гейт по `TestType::ORZ` (не GAME) → **bos НЕ тронут** (STEP, #43-best).
Флагман `.type=EPIBTX` (plain, не LNS) → override воспроизводит #25-конфиг (EPIBTX+SYNC). bos/iron/
fulfill остаются STEP. `disable_congestion` зануляет epibtx dijkstra/stuck/anticipatory-лямбды для
orz **явно** (env-precedence: только если LORR_EPIBTX_*_LAMBDA не задан). NB: на текущих дефолтах
DHM на orz и так off (reactive λ=6.0/stuck λ=3.0 гейтятся `*_random_only=true` → orz≠RANDOM;
anticipatory/hm_congestion/scheduler-DHM λ=0 глобально) → правка **no-op для нынешнего сабмита**,
её ценность = робастность к флипу `dijkstra_random_only=false`.

**Отрицательное знание (вычеркнуто):** DHM на orz — любой λ>0 рушит −61% (heatmap: congestion
уводит scheduler ОТ нужных коридоров-чокпойнтов); scheduler-swap (MULTI/LNS/GREEDY бьют TOPK +8%
в DEFAULT, но в флагман-BACKGROUND TOPK≥MULTI — mode-зависимо, не переносится); source_weight/
lookahead_pct/queue_depth/stability_bonus — within-run шум ~0.4%; **f_edge_mask=59** +6% orz но
−4.8% малые (rand −6÷9%) → orz-специфичен, юзером отброшен. Разбор: `results_orz.md`,
`loop_ideas/orz_improvement/iter6_infinity.md`.

---

## EPIBTX depth-sweep — simple/tunel/dense group totals (2026-06-20)
planner **EPIBTX** (`LORR_EPIBT_DEPTH` ∈ {3,4,5,6}), scheduler TOPK_HUNGARIAN_GREEDY,
executor PRIORITY_TPG, guidance DISABLE (= флагман CONFIG; depth 3 = дефолт), 10000 тиков,
`--parallel 16 --threads 1`, реальный pDelay, plan-budget per-scenario. Прогон
`20260620T121502Z`, rc=0, schedule errors ≈ 0. Агрегатор `scripts/epibtx_depth_sweep.py`,
архив `bench_results/epibtx_depth_sweep_20260620/`.

| depth | simple Σ8 | tunel Σ13 | dense Σ8 | ALL Σ29 | прим. |
|------:|----------:|----------:|---------:|--------:|------|
| 3 (CONFIG) | 812 | 4189 | 51491 | 56492 | дефолт; dense Σ8 ≈ low-end baseline-шума (51499–52307) |
| 4 | 811 | **4413** | 51819 | **57043** | tunel **+5.4%** (вне шума); dense/ALL d3↔d4 в пределах ~2.5% between-run шума |
| 5 | 757 | 4384 | 46102 | 51243 | dense **−10.5%** (solve_ms ↑, солвер не укладывается в budget) |
| 6 | 717 | 4149 | 26247 | 31113 | dense **−49%** (solve_ms/call 14→154мс на dense) |

**Вывод:** depth 3 (дефолт) ≈ оптимум. Реальны только: tunel +5.4% на depth 4, и коллапс
dense на depth 5/6 (солвер слишком дорогой → теряет throughput; rand-A −82%, rand-D −77% на d6,
а rand-C/maze-B, наоборот, любят глубину). d3↔d4 на dense/ALL (+0.6/+1.0%) — within-noise, не вывод.
solve_ms/call (ALL) растёт ×11.3 от d3 к d6 — цена глубины. EPIBTX_LNS на тех же группах
budget-bound (см. ниже). ⚠ **УСТАРЕЛО для EPIBTX-вывода:** на текущем коде оптимум сместился d3→**d4**
(см. секцию 2026-06-26 ниже — dense d3 вырос 51491→61469, d4 теперь +5.5% вне шума).

---

## EPIBT depth-sweep на ТЕКУЩЕМ коде — EPIBTX + EPIBTX_LNS (2026-06-26, planning-5)
Перепрогон depth-свипа: STEP mode (флагман), sched TOPK_HUNGARIAN_GREEDY·BG, exec PRIORITY_TPG,
guidance ENABLE, f_edge_mask=51, op_inherit=1, solve_passes=4; 10000 тиков, реальный pDelay,
`--parallel 64 --threads 1` (small) / `--parallel 4 --threads 16` (fulfill), PULL_JSON=0; within-run
`--env-sweep LORR_EPIBT_DEPTH=...`. EPIBTX small ×2, LNS small ×(STEP+SYNC) 1 прогон/режим, fulfill ×1.
Архивы `bench_results/depth_{epibtx_small_run1,run2,lns_small_run1,lns_small_sync,epibtx_fulfill}/`.
Разбор: [`readme/planners/epibt_depth_research_2026-06-26.md`](solution/readme/planners/epibt_depth_research_2026-06-26.md).

**EPIBTX (plain) small — Σ finished (среднее 2 прогонов; d6 1 прогон; between-run dense 0.04%):**
| depth | simple Σ8 | tunel Σ13 | dense Σ8 | ALL Σ29 | solve_ms(dense) | вывод |
|------:|----------:|----------:|---------:|--------:|----------------:|------|
| 3 | 797 | 4258 | 61469 | 66524 | 14 | старый дефолт |
| **4** | 795 | **4580** (+7.6%) | **64829** (+5.5%) | **70204** (+5.5%) | 26 | **оптимум, ВНЕ шума** |
| 5 | 778 | 4501 | 64411 | 69690 | 63 | ≈d4 не окупается (×2.4 solve) |
| 6 | 732 | 4329 | 58804 (−4.3%) | 63865 | 161 | коллапс + wall-explosion |

**EPIBTX_LNS small — Σ finished (1 прогон/режим; воспроизводит 2026-06-25 в 0.4%):**
| depth | dense STEP | dense SYNC | ALL STEP | ALL SYNC | tunel STEP/SYNC |
|------:|-----------:|-----------:|---------:|---------:|----------------:|
| 3 | 73025 | **75740** | 77981 | **82404** | 4005/5473 |
| **4** | **77823** (+6.6%) | 67229 (−11%) | **84469** | 74971 | 5630/6452 |
| 5 | 66408 (−9%) | 27888 (−63%) | 73198 | 35442 | 5784/6280 |
| 6 | 17575 (−76%) | 3602 (−95%,SIGSEGV rand-C) | 24644 | 11809 | **6116/6983** |

**fulfill EPIBTX (p4×t16, 1-run):** A d3 19800/d4 19977/d5 18488 (d4≈d3 +0.9% шум, d5 −6.6%, d4 режет
schErr 448→191); B d3 30051/d4 30624/d5 30680 (плоско ±2%). Depth НЕЙТРАЛЕН на warehouse.
**fulfill EPIBTX_LNS (p4×t16, 1-run, `bench_results/depth_lns_fulfill/`):** A d3 **22931**/d4 20203
(−11.9%)/d5 17275 (−24.7%) — **глубина ВРЕДИТ монотонно, d3 best** (budget-bound: глубже base морит
LNS-свипы; воспроизводит 2026-06-25 d4 −12.5% в 0.6%); B d3 35166/d4 35325/d5 35579 (плоско +1.2%).
solve_ms ~const по глубине (LNS выжигает budget). **Лучший fulfill = d3** (LNS строго, EPIBTX d3-4).

**ВЫВОД (best depth):** малые карты — **d4** (EPIBTX dense +5.5%/tunel +7.6%; LNS dense +6.6% STEP;
simple нейтрал); LNS tunel любит макс глубину (d6 +52.7%); **fulfill нейтрален (d3-d4)**, LNS fulfill→d3.
mode×depth: LNS dense STEP→d4, SYNC→d3. d5 нигде не оптимум; d6 коллапс+краш. **Дефолт d3 субоптимален
на малых** (кандидат d3→d4, нужно eval-подтверждение orz/iron + wall ×1.9). LNS·d4 = лучший small (ALL 84469).

---

## Heatmap spatial-spread ВКЛЮЧЁН (cheby r2 f0.5) — 2026-06-23, ветка planning-2
Stuck-signal movement-heatmap spatial spread: `stuck_spread_mode 0→2` (chebyshev-8),
`stuck_radius 0→2` (falloff 0.5). Разлёт heat-вклада по ядру r2 → DHM/stuck градиент.
EPIBTX, 10k, p16×t1. Архив `bench_results/heatspread_iter1_20260623/`. Коммит `fc0bac94`.

**3-rep MEDIAN by family (base m0 / ortho m1 / cheby m2):**
| family | base | ortho | **cheby (выбран)** |
|---|--:|--:|--:|
| rand Σ4 | 50396 | +0.82% | **+2.27%** |
| tunnel Σ13 | 4059 | +3.92% | **+5.54%** |
| simple Σ8 | 831 | +0.48% | **+1.32%** |
| maze Σ2 | 1255 | −7.09% | **+0.40%** |
| room Σ2 | 2225 | +2.65% | **−0.67%** |
| **TOTAL Σ29** | 58766 | +0.93% | **+2.33%** |

**fulfill регресс (p2×t16, 1-rep):** cheby A −0.05% / B −0.21% (нейтрально, в шуме);
ortho A +0.85% / B +0.02%. Build-verify (baked default, no-env): rand-C 20957 vs base
20427 (+2.6%), planner type `EPIBTX(3)`, exit 0.

**Вывод:** CHEBY выбран (+2.33% Σ29 3-rep median, 4/5 семейств +, нейтрал fulfill;
ortho даёт maze −7%). Прир-арт +4.2% (2026-06-20) декейнул до +2.33% (кодбейз эволюц.).
Reversible: `LORR_EPIBTX_STUCK_SPREAD_MODE=0`. **Остаток:** iron/orz/bos не проверены
(orz/bos крашат на baseline; iron navigation-limited) — прогнать перед submission.

---

## EPIBTX_LNS depth-sweep + vs EPIBTX (simple/tunel/dense, 2026-06-20)
Тот же конфиг/группы/threading, что EPIBTX-свип выше, planner **EPIBTX_LNS** (одношаговый LNS
destroy/repair поверх EPIBTX). `PULL_LOGS=0` + точечный scp CSV (иначе 13 ГБ out.json). Прогон
`20260620T124457Z`, rc=0, schedule errors = 4. Wall ≈ 100 мин (LNS budget-bound: solve_ms/call ≈
**633 мс** на всех глубинах — жжёт почти весь per-tick budget; EPIBTX = 3-32 мс). Архив
`bench_results/epibtx_lns_depth_sweep_20260620/`.

finished_total по группам (EPIBTX_LNS), и Δ% к EPIBTX той же глубины:

| depth | simple Σ8 | tunel Σ13 | dense Σ8 | ALL Σ29 | Δ_ALL vs EPIBTX |
|------:|----------:|----------:|---------:|--------:|----------------:|
| 3 | 941 | 5020 | **62734** | **68695** | **+21.6%** |
| 4 | **1031** | 5625 | 59848 | 66504 | +16.6% |
| 5 | 984 | 5564 | 54631 | 61179 | +19.4% |
| 6 | 961 | **5895** | 16162 | 23018 | −26.0% (d6 коллапс) |

**Вывод:** EPIBTX_LNS **обгоняет EPIBTX по throughput на ~+20%** (best: LNS-d3 **68695** vs
EPIBTX-d4 57043 = **+20.5%**; вне шума). LNS любит МЕЛКУЮ глубину (d3 best на dense/ALL) — уже
рефайнит сам, лишняя EPIBT-глубина съедает budget (dense d4 −4.6%, d5 −13%, d6 −74%). depth 6 рушит
обоих. Выигрыш концентрирован на плотных rand (LNS-d3 vs EPX-d4: rand-A +33.6%, rand-D +23.7%,
rand-C +17.1%, rand-B +15.8%, maze-B +21%; maze-A/room ±шум). Цена — solve ×20…×224 (LNS budget-bound;
на eval бюджет всё равно есть, так что это чистый плюс throughput). Согласуется с историческим
«EPIBTX_LNS +17% над EPIBTX» (fulfill-B STEP, выше).

### iter-deepening «докрутка» depth-4 (EPIBTX, 2026-06-20)
Идея: EPIBTX(N) строит base на коротких операциях (длина ≤ START), затем
постепенно разрешает длиннее — при таймауте глубокого прохода остаётся хорошее
короткое решение → depth-4 не регрессирует. Флаг `LORR_EPIBTX_ITER_DEEPENING=1`
(был) + добавлен `LORR_EPIBTX_ITER_DEEPENING_START=K` (epibtx.cpp, default 1).
A/B `EPIBTX(4)` × `--env-sweep ITER_DEEPENING=0,1 START=1,3`, CONFIG, 10k, 16×1,
rc=0. finished_total ALL: plain-d4 56733 (dup 57262, шум 0.9%), **iter d3→4 57291**
(+1.0% vs plain, +1.4% vs arch-d3), iter d1→4 55436 (−2.3% — старт с 1 ХУЖЕ).
По группам iter d3→4: simple 824 / tunel **4519** (+7.9% vs d3, вне шума) / dense
51948 — нигде не ниже лучшего plain. Цена: solve_ms 6.45→7.41 (+15%). Вывод:
`ITER_DEEPENING=1 + START=3` делает EPIBTX(4) безопасным (≥ depth-3 везде); старт
с ≤3 критичен. Архив `bench_results/epibtx_iterdeepen_d4_20260620/`. Dense-дельта в
шуме → 3-run median для уверенности.

**Перенос на целевой EPIBTX_LNS(4)** (A/B plain vs iter d3→4, 58 ячеек, rc=0,
`bench_results/epibtx_lns_iterdeepen_d4_20260620/`): finished_total ALL plain-d4
66037 → **iter d3→4 66845** (+1.2%), НО **arch LNS-d3 = 68695** → iter d3→4
**−2.7% vs d3** (вне шума). **idea для LNS НЕ окупается**: LNS budget-bound
(solve_ms=632.9 у ОБОИХ вариантов, iter-deepening не меняет расход бюджета); при
depth-4 EPIBT-solve дороже → меньше LNS-итераций → меньше рефайна, base-passes
лишь отъедают бюджет. depth-4 выигрывает на tunel (+10.8%) и rand-C (+8.4%), но
тонет на rand-A/D (−16…−19%). **Флагман остаётся EPIBTX_LNS depth-3.** Флаги
default-off (no-op). Для уверенности по dense — 3-run median.

---

## EPIBTX per-tick reservation (reservation_mode 0 vs 1) — simple/tunel/dense (2026-06-21)
Новый knob `EpibtxConfig::reservation_mode` (env `LORR_EPIBTX_RESERVATION_MODE`, default **0**=per-depth
флагман, 1=per-tick: used_pos/used_edge по тикам [0, depth×action_cost) вместо op-depth; семантика из
EPIBTX_TICK). within-run A/B `--planners EPIBTX --env-sweep LORR_EPIBTX_RESERVATION_MODE=0,1`, scheduler/
executor/guidance = **CONFIG** (TOPK_HG·BG / PRIORITY_TPG / **GG ENABLE** — kDefault, БЕЗ `--guidances`),
10000 тиков, p16×t1, реальный pDelay. **3-run median** (per-cell), архив `bench_results/
epibtx_tick_iter1_enable_20260621/run{1,2,3}/` (+ DISABLE-прогон `epibtx_tick_iter1_20260621/`).

| group | mode0 (depth, =baseline) | mode1 (tick) | Δ% |
|---|---:|---:|---:|
| simple Σ8 | 818 | 812 | −0.7% |
| tunel Σ13 | 4178 | 4166 | −0.3% |
| dense Σ8 | 51968 | 52248 | +0.5% |
| **ALL Σ29** | **56964** | **57226** | +0.5% |

**Вердикт: per-tick НЕЙТРАЛЕН** (всё в ±0.7%, внутри ~2.5% шума). mode0 dense median 51968 ≈ depth-sweep
51491 → byte-identical correctness-gate пройден. Оставлен **default-off**. Разбор:
[`readme/planners/results.md`](solution/readme/planners/results.md) + `loop_ideas/epibtx_tick/`.
⚠ **Доки-баг найден:** kDefault guidance = **ENABLE** (config.hpp:1782), НЕ DISABLE как пишут
`/test`/run_remote.md. `--guidances DISABLE` даёт dense ~43k (−16% vs CONFIG=ENABLE ~52k) — это
guidance, НЕ регрессия. Флагман тестировать БЕЗ `--guidances`.

---

## op_inherit (warm-start с прошлого тика) через unified make_planner — EPIBTX (2026-06-21)
После рефактора диспатча в единый `Planner` + `make_planner` (build-once persistent;
get() сам clear+warm-start+решает; op_inherit = объект помнит свои desires прошлого тика):
A/B `--planners EPIBTX --env-sweep LORR_EPIBTX_OP_INHERIT=0,1`, CONFIG=ENABLE, STEP,
p16×t1, 10k. Single-run, архив `bench_results/` (см. loop_ideas/unified_dispatch).

| group | inherit=0 | inherit=1 (default) | Δ% |
|---|---:|---:|---:|
| simple Σ8 | 776 | 814 | +4.9% |
| tunel Σ13 | 4076 | 4171 | +2.3% |
| dense Σ8 | 51285 | 52067 | +1.5% |
| **ALL Σ29** | **56137** | **57052** | **+1.6%** |

**Вывод:** op_inherit АКТИВЕН и помогает (консистентно + по всем группам; inherit=1≈baseline
56964) через персистентный make_planner-путь. Доступен/переключаем для всей EPIBTX-цепочки
(EPIBTX/EPIBTX_LNS/PEPIBTX_LNS/PEPIBTX_LNS2 — каждый solve() сам делает unbias после warm-start
baseline). dense +1.5% single-run в пределах шума → для строгой заявки 3-run median; направление
стабильно положительное. Коммит make_planner: 08a9b1f8.

## STEP vs SYNC_STEP на флагмане EPIBTX_LNS (kDefault) — simple/tunel/dense (2026-06-25)
Свежее A/B на ТЕКУЩЕМ дефолте (`planner.type=EPIBTX_LNS`, резервация mask=51, depth=3,
scheduler TOPK_HUNGARIAN_GREEDY, executor PRIORITY_TPG, guidance ENABLE — всё `CONFIG`/kDefault;
меняется только `LORR_PLANNER_MODE`). 10k тиков, реальный pDelay, сервер 96 ядер / 188 GB.
Single-run, `--parallel 64 --threads 1` (юзер просил p64; на 96 ядрах load≈57, не oversubscribe).
Команда: `run_remote.sh --scenarios simple tunel dense --threads 1 --parallel 64 --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP`.
Архив CSV: `logs/benchmark_results_*.csv` (run `20260625T...`).

| группа | STEP finished | SYNC_STEP finished | Δ% | STEP wall | SYNC_STEP wall |
|---|---:|---:|---:|---:|---:|
| simple | 983 | **1184** | **+20.4%** | ~895 s | **~81 s** |
| tunel | 4808 | **5278** | **+9.8%** | ~938 s | **~161 s** |
| dense | 72838 | **76037** | **+4.4%** | ~900–966 s | **~82–311 s** |
| **ALL Σ29** | 78629 | **82499** | **+4.9%** | — | — |

Per-scenario крайности: simple-8 STEP 3 → SYNC **48** (STEP-коллапс на 3×3/8 агентов);
tunnel-24 192 → **304** (+58%); tunnel-26 70 → **122** (+74%); rand-B +9.0%, rand-C +4.2%.
Регрессий вне шума нет (room-B −0.9% = шум). tunnel-28 0/0 (известный deadlock).

**Вывод: на мелких/средних SYNC_STEP доминирует STEP по обеим осям** — и throughput (+5…+20%),
и wall-time (в 3–11× быстрее). Причина двойная и согласуется с E2 (predicted-state) ниже:
(1) STEP async-worker считает горизонт на ПРЕДСКАЗАННОМ состоянии — с реальными delays
`[predict] pos_miss=95–100%` (видно в run-логах) → горизонт под неверный мир → ниже finished;
(2) `EPIBTX_LNS` **budget-bound** (выжигает весь plan-budget каждый solve) — в async-worker это
крутится непрерывно (avg step time STEP **89 ms** vs SYNC **8 ms** на simple-1), wall взрывается;
SYNC LNS выходит рано, когда план не улучшается. Подтверждает кампанию 2026-06-22 (ниже:
EPIBTX_LNS SYNC_STEP 72285 > STEP 68225) и orz (SYNC_STEP +33%). Зеркальный кейс — fulfill,
где STEP > SYNC (E1/E2: predicted-committed async = качество плана). **Map-гейт: SYNC_STEP на
не-warehouse (simple/tunel/dense/orz), STEP на fulfill.**

### depth=4 — ПЕРЕВОРОТ знака на dense (2026-06-25)
Тот же A/B + `--env-sweep LORR_EPIBT_DEPTH=4`. Команда:
`run_remote.sh --scenarios simple tunel dense --threads 1 --parallel 64 --env-sweep LORR_EPIBT_DEPTH=4 --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP`.
rc=0, wall 972s.

| группа | STEP d4 | SYNC d4 | Δ (SYNC vs STEP) | STEP d3 | SYNC d3 | лучший из 4 |
|---|---:|---:|---:|---:|---:|---|
| simple | 1028 | **1265** | **+23.1%** (SYNC) | 983 | 1184 | **SYNC·d4 1265** |
| tunel | 5555 | **6484** | **+16.7%** (SYNC) | 4808 | 5278 | **SYNC·d4 6484** |
| dense | **78101** | 68997 | **−11.7%** (STEP!) | 72838 | 76037 | **STEP·d4 78101** |
| **ALL Σ29** | **84684** | 76746 | −9.4% (STEP) | 78629 | 82499 | — |

**depth=4 vs depth=3 по режиму:** STEP +7.7% ALL (simple +4.6%, tunel +15.5%, **dense +7.2%** — depth-4
помогает STEP везде); SYNC +6.8%/+22.8% на simple/tunel, но **dense −9.3%** (depth-4 ВРЕДИТ SYNC на
dense → ALL −7.0%). Все 4 rand на d4 в пользу STEP (rand-A +9.9%, rand-D +17.8%, rand-C +11.8%,
rand-B +7.6% — консистентно, не шум). simple-8: STEP d3=3 → d4=23; SYNC d4=85. tunnel-28 0/0 (deadlock).

**Вывод:** **режим взаимодействует с глубиной.** На simple/tunel SYNC_STEP лучший на ОБЕИХ глубинах
(и d4>d3). На dense ПЕРЕВОРОТ: d3→SYNC лучший, **d4→STEP лучший** (STEP·d4 78101 = глобальный
максимум dense, обгоняет даже SYNC·d3 76037 на +2.7%, хотя это уже на грани шума ~2.5%; STEP·d4 vs
SYNC·d4 +13.2% — вне шума). Механизм согласуется с depth-sweep 2026-06-20: LNS budget-bound любит
МЕЛКУЮ глубину (в SYNC d4 EPIBT-solve дороже → меньше LNS-итераций → dense −9%), тогда как STEP
async-worker от глубокого горизонта на плотных rand выигрывает (исторический «EPIBTX STEP +20% dense»).
**Уточнённый гейт:** simple/tunel → SYNC_STEP (depth 3-4); dense → если depth=3 то SYNC, если depth=4
то STEP (и d4·STEP — лучший dense-вариант, но +900s wall — practical-риск для eval-таймлимита).
dense-дельты d4·STEP vs d3·SYNC на грани шума → для submission-решения 3-run median.

## Кампания mode × EPIBTX-family (без LNS) — simple/tunel/dense (2026-06-22)
Верификация: все режимы × семейство, проверка по логам (вызовы/дедлайн/простой). Single-run,
p16×t1, 10k, реальный delay, depth=3, PULL_JSON=0. Полный разбор —
[`loop_ideas/planner_mode_campaign/results.md`](loop_ideas/planner_mode_campaign/results.md),
парсер `scripts/parse_planner_sweep.py`. **ALL Σ29 finished**:

| planner | DEFAULT | STEP | SYNC_STEP | TICK | bad_exit |
|---|---:|---:|---:|---:|---|
| **EPIBTX** (op_inherit=1) | 40723 | 57014 | **59878** | 51857 | 0 |
| EPIBTX (op_inherit=0) | 40551 | 56468 | 58798 | 48399 | 0 |
| MSEPIBTX | 40051 | 37860 | 40743 | 22961 | 0 |
| EPIBTX_TICK | 33559 | 40521 | 46035 | 36016 | 0 |
| MSEPIBTX_TICK | 39301 | 32795 | 41685 | 24436 | **1 (SIGSEGV simple-7·TICK)** |
| **EPIBTX_LNS** (op_inherit=1) | 51147 | 68225 | **72285** 🏆 | 64578 | 0 |

EPIBTX_LNS vs EPIBTX (op_inherit=1): DEFAULT +25.6%, STEP +19.7%, SYNC_STEP +20.7%, TICK +24.5% —
**LNS поднимает каждый режим.** Полный ранг: **SYNC_STEP (72285) > STEP (68225) > TICK (64578) >
DEFAULT (51147)**; SYNC_STEP = глобальный максимум. **SYNC_STEP — лучший режим у ВСЕХ 5 планеров**
(TICK худший только у MSEPIBTX-семейства; у EPIBTX-семейства худший DEFAULT). Дедлайн: SYNC_STEP/STEP/
TICK budget_viol≈0; DEFAULT имеет ~979ms solve-floor → вылезает на бюджетах <1s (rand-A 250→979=3.9×,
планер крутится || executor'у с окном ~1s). EPIBTX_LNS·TICK НЕ падает (в отличие от MSEPIBTX_TICK·TICK).
Для строгого дедлайна → SYNC_STEP.

**Выводы:** (1) лучший инструмент = **EPIBTX·SYNC_STEP·op_inherit=1 = 59878**; EPIBTX ≫ MSEPIBTX
(+47%) на мелких. (2) Для EPIBTX предиктивные режимы (SYNC_STEP/STEP) дают +45% к DEFAULT;
TICK — худший везде. (3) op_inherit помогает только EPIBTX-цепочке (не MSEPIBTX), max на
TICK +7%. (4) Дедлайн: EPIBTX budget_viol=0; MSEPIBTX переполняет (solve 2.3–3.0 s vs
rand-A 250 ms). (5) Краш MSEPIBTX·STEP исправлен (`84a936b2`); найден новый MSEPIBTX_TICK·TICK
SIGSEGV (follow-up задача). STEP(N)-свип: N=action_cost ≈ оптимум, N>1 только вредит.

### Deep-dive «почему TICK < SYNC_STEP»: commitment, не частота (2026-06-22)
Полный разбор — [`solution/readme/planners/planner_mode_deep_dive.md`](solution/readme/planners/planner_mode_deep_dive.md).
Контр-эксперимент period-ladder (EPIBTX, op_inherit=1, Σ29; данные
`bench_results/epibtx_step_period_20260622/` + `epibtx_modes_inherit_20260622/`):

| режим | simple | tunel | dense | **Σ29** |
|---|---:|---:|---:|---:|
| SYNC_STEP·N=1 (каждый тик) | 1089 | 4451 | 45787 | **51327** |
| **SYNC_STEP·N=action_cost** (commit, default) | 976 | 4752 | **54150** | **59878** |
| **TICK** (каждый тик) | 1085 | 4491 | 46281 | **51857** |

**`TICK ≡ SYNC_STEP(period=1)`** (51857≈51327) → дело **не в частоте**, а в
commitment'е многотактового горизонта: `SYNC_STEP(period=action_cost)`=+17% над
period=1. На dense commitment решает (+18%), на крошечной simple (3×3, до 89%
занятости — НЕ «разрежено», а гипер-плотно) ПЕРЕВОРОТ из-за размера карты (TICK
лучший). Механизм TICK-дефицита = **rotation-thrashing**: trace-run
`bench_results/epibtx_planner_mode_trace_20260622/` (tunnel-12 + rand-A, ac=5):

| scenario | TICK | SYNC_STEP | rot_overhead T/S | rot/fwd (сырьё) T/S |
|---|---:|---:|---:|---:|
| rand-A | 11745 | 12934 (+10.1%) | 0.861 / 0.707 | 0.88 / 0.73 |
| tunnel-12 | 496 | 513 (+3.4%) | 0.928 / 0.872 | 0.93 / 0.89 |

TICK ждёт меньше (wait 0.165<0.191) но крутится больше (меньше forward) → меньше
финишей. Новый инструмент `LORR_MICRO_AGENT_TRACE` (буферизованный per-agent json,
без I/O в горячем цикле; default OFF).

### Улучшение TICK: adaptive whole-fleet commitment → +14.5% ≈ SYNC (2026-06-22)
Кампания `loop_ideas/tick_improve/` (iter1-5). Флаги (default-off у флагмана STEP):
`LORR_TICK_ADAPTIVE_COMMIT=1` — в TICK-режиме коммитим joint-план как SYNC
(re-solve всего флота на primitive boundary, между — GO по staged), `STALE_FLUSH`
default-on под ним. Within-run на EPIBTX, simple+tunel+dense, 10k, p16×t1:

| режим | simple | tunel | dense | **Σ29** | vs plain TICK |
|---|---:|---:|---:|---:|---:|
| plain TICK | 1085 | 4469 | 45771 | 51325 | — |
| commit-TICK (boundary) | 998 | 4312 | 49935 | 55245 | +6.5% |
| **commit-TICK + STALE_FLUSH** | 994 | 4784 | 53621 | **59399** | **+14.5%** |
| SYNC_STEP (same-build ref) | ~1004 | ~4790 | ~54256 | **~60049** | +15.8% |

**commit-TICK+STALE_FLUSH = 59399 ≈ SYNC (~60049) в пределах шума.** Дефицит TICK
был = отсутствие whole-fleet commitment (НЕ частота). Провалы по пути: executor
carryover stable_plan −23% (iter1), solver freeze committed −5% (iter2), early-
resolve тупик (iter4) — все ломают/убирают joint-opt. Победа — whole-fleet commit
без per-agent cherry-pick. Потолок commit-подхода = SYNC-уровень.

**Подтверждение (clean within-run A/B, один флаг `LORR_TICK_ADAPTIVE_COMMIT=1`,
STALE_FLUSH default-on):**

| config | simple | tunel | dense | **Σ29** | vs plain |
|---|---:|---:|---:|---:|---:|
| plain TICK | 1085 | 4429 | 45737 | 51251 | — |
| **adaptive-TICK** (1 флаг) | 1000 | 4776 | **54330** | **60106** | **+17.3%** |

Сырьё: `bench_results/tick_adaptive_commit_20260622/`. **TICK поднят 51251→60106
(+17.3%, dense +19%), совпадает с SYNC.** Включение: `LORR_PLANNER_MODE=TICK
LORR_TICK_ADAPTIVE_COMMIT=1` (всё default-off у флагмана STEP → байт-в-байт).
`LORR_EPIBTX_FREEZE_COMMITTED` (iter2) — негатив, оставлен default-off.

**fulfill-A/B верификация** (`--parallel 2 --threads 16`, config-budget, 10k):

| scenario | adaptive-TICK | STEP (flagship) | SYNC_STEP |
|---|---:|---:|---:|
| fulfill-A (10000 аг) | 13452 | **19294** | 13584 |
| fulfill-B (5000 аг) | 24528 | **29550** | 24755 |

adaptive-TICK ≈ SYNC на fulfill (в пределах шума) — режим **работает на больших
картах без крашей**, но STEP (async, multi-tick budget) бьёт оба (−30%/−17%, как
обычно на fulfill). Итог: adaptive-TICK = SYNC везде → лучший на мелких (+17% над
plain TICK), на fulfill уступает async-STEP. Сырьё:
`bench_results/tick_adaptive_commit_fulfill_20260622/`.

**adaptive-TICK на EPIBTX_LNS → 72249 = глобальный максимум** (autoresearch
`loop_ideas/smart_tick_planner/`, within-run):

| EPIBTX_LNS | simple | tunel | dense | **Σ29** |
|---|---:|---:|---:|---:|
| **adaptive-TICK·LNS** | 1166 | 5474 | 65609 | **72249** |
| SYNC·LNS (ref) | 1180 | 5418 | 64447 | 71045 |

Прогресс TICK: plain EPIBTX 51857 → adaptive EPIBTX 60106 → **adaptive LNS 72249
(+39%)** = уровень лучшего инструмента (кампания LNS·SYNC 72285). LNS = правильная
форма «поддерживать план + чинить изменившееся» (maintain incumbent + repair
neighborhood, не резервирует весь флот → не коллапсирует как pre-seed −77% /
hard-inherit −92%). Включение: `--planners EPIBTX_LNS LORR_TICK_ADAPTIVE_COMMIT=1`.

**EPIBTX_TICK + maintenance — слабая база (E4, 2026-06-22)**, within-run
simple+tunel+dense, сырьё `bench_results/smart_tick_planner_20260622/`:

| config | simple | tunel | dense | **Σ29** |
|---|---:|---:|---:|---:|
| EPIBTX_TICK plain | 968 | 3735 | 31660 | 36363 |
| EPIBTX_TICK + commit | 883 | 2832 | 40147 | 43862 |
| EPIBTX_TICK_MICRO (inherit) | 941 | 2929 | 30930 | 34800 |
| EPIBTX_TICK_MICRO + commit | 901 | 2706 | 42082 | 45689 |

`EPIBTX_TICK` (per-tick reservation) = слабая база (36363 ≪ EPIBTX·TICK 51857);
commit помогает и тут (+20%), но лучшая EPIBTX_TICK-конфигурация (45689) ≪
adaptive-TICK·EPIBTX (60106) ≪ adaptive-TICK·EPIBTX_LNS (72249). Ранг баз:
`EPIBTX_TICK < EPIBTX < EPIBTX_LNS`; commit («держать план») — универсальный +17-20%.

## Удаление dead inline-портфолио из STEP-воркера — EPIBTX byte-identity (2026-06-21)
Worker `async_step_planner.cpp::worker_loop` после свёртки портфолио внутрь
`PEPIBTX_LNS::solve()` уже гонял ВСЕ типы через `make_planner` (ветка `use_portfolio=false`);
старый 213-строчный inline-портфолио (+ unused worker-локали `persistent_solver`/
`persistent_portfolio*`/`inherited_prev_*`/`async_step_portfolio_n` + helper'ы
`async_step_lns_enabled`/`_mt_enabled`) висел мёртвым кодом. Удалён. Так как live-путь
не менялся — поведение ожидаемо byte-identical. Проверка: `--planners EPIBTX`, CONFIG, STEP,
p16×t1, 10k, real delay (single-run).

| group | finished_total |
|---|---:|
| simple Σ8 | 810 |
| tunel Σ13 | 4196 |
| dense Σ8 | 52253 |
| **ALL Σ29** | **57259** |

**Вывод:** сборка проходит (компилируется), EPIBTX **57259 ≈ 57276** (make_planner-baseline,
Δ−0.03%) **≈ 56964** (исходный, +0.5% within between-run noise) → byte-identical, чистая
де-дупликация без регресса. `async_step_lns_enabled_here()` (executor_dispatch.cpp:2102, gate
adaptive-budget/MT-crash) — независимый, не сломан. Stale-комменты на удалённый helper поправлены.

## Де-дупликация run_micro_solver → единый make_planner (Phase 2, 2026-06-21)
`run_micro_solver` (TICK/SYNC_STEP + STEP cold-start/timeout fallback) держал ~400-строчный
switch по PlannerType с собственным persistent EPIBTX (g_epibtx_solver, БЕЗ op_inherit) +
PEPIBTX_LNS2. Заменён единым `make_planner`-диспатчем (default-case): EPIBTX-цепочка
(EPIBTX/EPIBTX_LNS/PEPIBTX_LNS/PEPIBTX_LNS2) → persistent reuse + op_inherit ВНУТРИ get_impl
(тот же путь, что у STEP-worker); EPIBT/MSEPIBTX/PMSEPIBTX → fresh. Оставлены явными только
micro/tick-inheritance (EPIBTX_MICRO/PEPIBTX_MICRO_LNS/EPIBTX_TICK/EPIBTX_TICK_MICRO/
TICK_DIJKSTRA/TICK_OPPOOL) — уникальная per-tick логика. −173 строки.

**Флагман (EPIBTX·STEP, p16×t1, 10k):** ALL 57650 ≈ 57302/57259 (within between-run noise,
dense ~2.5%) — STEP normal path = async worker (не run_micro_solver), затронут только
cold-start/timeout fallback, где op_inherit no-op на tick 0 → byte-identical.

**A/B на изменённом пути (EPIBTX·TICK, env-sweep LORR_PLANNER_MODE=TICK, p16×t1, 10k):**

| group | Phase-1 before | Phase-2 op_inherit=0 | Phase-2 op_inherit=1 (default) |
|---|---:|---:|---:|
| simple Σ8 | 1030 | 1046 | 1071 |
| tunel Σ13 | 4126 | 4164 | 4503 |
| dense Σ8 | 40122 | 40596 | **47707** |
| **ALL Σ29** | **45278** | **45806** | **53281** |
| planner errors | 1.17M | 1.16M | **0.44M** |

**Вывод:** (1) де-дуп **byte-preserving** — Phase-2 op_inherit=0 (45806) ≈ Phase-1 (45278),
+1.17% within noise; (2) унификация даёт TICK **+17.7%** (53281 vs 45278 before) + **−62%
planner errors**, т.к. TICK теперь получает op_inherit warm-start (раньше его не было —
g_epibtx_solver игнорировал inherit), как DEFAULT/STEP. Чистая победа: меньше кода +
консистентность режимов + прирост на TICK/SYNC. Default — единый make_planner-путь.

## LNS scheduler — dense Σ8 (objective/full_budget тюнинг, 2026-06-18)
threading: `--parallel 16 --threads 1` (мелкие карты). dense = maze-A/B + room-A/B + rand-A/B/C/D,
10000 тиков, реальный pDelay. planner=EPIBTX·STEP, executor=PRIORITY_TPG, guidance=GG ENABLE,
scheduler=`LNS`·BACKGROUND. finished = Σ по 8 картам.

| дата | LNS config | finished Σ8 | Δ vs baseline | прим. |
|---|---|---|---|---|
| 2026-06-18 | objective=P95, sw=1, full_budget=0 (старый дефолт) | 47578 | baseline | — |
| 2026-06-18 | full_budget=1 БЕЗ abort-on-fresh | 42057 | −11.6% | worker жрёт весь бюджет на 1 снапшоте → calls↓6-100×, idle↑ 4%→23-94% (staleness) |
| 2026-06-18 | **SUM, sw=5, full_budget=1 + abort-on-fresh (новый дефолт)** | **51548** | **+8.34%** | 3 сэмпла: 51269 / 51571 / 51548 |

**Разложение выигрыша:** objective P95→SUM **+6%**, source_weight 1→5 **+1.9%**, full_budget(+abort) **+1%**.
**abort-on-fresh** (`Request.refresh_signal`): BACKGROUND-worker прерывает destroy/repair, когда
main-поток засабмитил свежий снапшот → не коллапсит частоту планирования (calls/idle к норме);
устранил −11.6% деградацию full_budget. swap_fraction в шуме (оставлен 10). Старые P95/sw=1
тюнились под MSEPIBTX; для EPIBTX-флагмана оптимум иной. step_stretch (executor ждёт scheduler) —
валидирован вредным (−2.4% Σ8, LNS2 −16.5%), default-off.

## Scheduler campaign 2026-06-19 — frozen-config baseline (Iter 0)
Замороженный конфиг кампании: planner **EPIBTX**, guidance **GG ENABLE**, executor **PRIORITY_TPG**,
scheduler mode BACKGROUND, 10000 тиков, real pDelay. Цель — улучшать ТОЛЬКО scheduler
(`numTaskFinished` на dense Σ8 и fulfill-A). См. `loop_ideas/scheduler_throughput_loop_PROMPT.md`.
Raw CSV: `loop_ideas/scheduler_throughput_2026-06-19/iter0_dense.csv`.

### dense Σ8 (`--parallel 16 --threads 1`) — TOPK vs LNS под frozen config
| scheduler | dense Σ8 | per-scenario (maze-A/B · room-A/B · rand-A/B/C/D) |
|---|--:|---|
| **TOPK_HUNGARIAN_GREEDY (флагман, baseline)** | **52307** | 408 / 779 · 1435 / 773 · 12565 / 5558 / 20103 / 10686; rc=0; rand-D 4 sched-err |
| LNS (reference) | 51739 | 391 / 874 · 1409 / 782 · 12582 / 5383 / 19889 / 10429; rc=0; rand-D 4 sched-err |

**Вывод:** под frozen config (GG ENABLE, BACKGROUND) **TOPK 52307 ≥ LNS 51739, Δ +1.1% (в пределах
between-run шума ~2.5%)** — LNS НЕ обгоняет TOPK; прежний «LNS +8% dense» был на другом конфиге (GG
DISABLE/иной mix: ср. persist-dp DISABLE TOPK 42953 → GG ENABLE +21.8% к dense). **Флагман остаётся
TOPK.** LNS лидирует только на maze-B (+12%). dense Σ8 на 71% — это rand-C+rand-A+rand-D (43354/52307),
туда и копать throughput.

### fulfill-A (`--parallel 1 --threads 16`) под frozen config
| scheduler | fulfill-A finished | прим. |
|---|--:|---|
| **TOPK_HUNGARIAN_GREEDY (флагман, baseline)** | **19806** | 273 sched-err; rc=0; wall 644s; sched 13.8ms/call |
| LNS (reference) | 19621 | 145 sched-err; rc=0; wall 680s; sched 13.9ms/call |

**Вывод:** TOPK 19806 ≥ LNS 19621 (Δ +0.94%, в пределах fulfill ~1-3% шума) — флагман остаётся TOPK
и на крупной карте. **Sched ~13.8ms/call**, НЕ 216ms как в persist-dp (p2×t16) секции ниже: там per-call
ms раздут CPU-oversubscription (parallel2×threads16=32 потока на ~16 ядрах); под чистым p1×t16 scheduler
быстр и НЕ латентный боттлнек fulfill-A. DHM (RANDOM_ONLY) на fulfill-A неактивен по коду (topk:209,
map_type=WAREHOUSE≠RANDOM) → λ-sweep его байт-в-байт не тронет.

### Iter 1: scheduler-DHM congestion λ-sweep — REJECTED (dense, frozen config)
`LORR_TOPK_HUNGARIAN_DHM_LAMBDA={0,3,6,9,12}` (RANDOM_ONLY → активна только на rand-A/B/C/D). Один
прогон, 40 ячеек, p16×t1, 10k, real delay. Raw: `loop_ideas/scheduler_throughput_2026-06-19/iter1_dhm_sweep.csv`.

| λ | 0 (off) | 3 | 6 | 9 | 12 |
|---|--:|--:|--:|--:|--:|
| dense Σ8 | **52298** | 52140 | 51883 | 51629 | 52016 |
| Σrand4 | **48803** | 48707 | 48489 | 48255 | 48674 |
| Σ8 vs λ0 | — | −0.30% | −0.79% | −1.28% | −0.54% |

**Вердикт: REJECT.** Все λ>0 ≤ λ0 на Σ8 и Σrand4; rand-A монотонный штраф (−1.1…−2.3%); анкер «rand-C
+6.45%» (1-run, §7) НЕ воспроизвёлся (rand-C λ6 −0.1%). dhm_lambda=0 остаётся дефолтом (без правок кода,
без регрессии). Под EPIBTX+GG-ENABLE+BACKGROUND DHM-congestion для scheduler — не выигрыш, не пере-предлагать.
**Шум-замер (бонус):** λ-неактивные maze/room дали 5 i.i.d. сэмплов того же конфига → within-run шум от
async-воркера: maze-B 763–876 (±7%!), room ±2.5–5%, rand-карты много тише. Малые dense-Σ8 дельты (<~1.5%) — шум.

### Iter 2: LNS-refine pass на TOPK (REFINE_ITERS sweep) — NO WIN, parked default-off
`LORR_TOPK_HUNGARIAN_REFINE_ITERS={0,5,20,50}` (refine_k=0=all-worst). Bounded swap/replacement
local-search в конце solve(), abort-on-fresh, default-off (refine_iters=0 → не зовётся, байт-в-байт).
Один прогон, 32 ячейки, dense, p16×t1, 10k. Raw: `loop_ideas/scheduler_throughput_2026-06-19/iter2_refine_sweep.csv`.

| REFINE_ITERS | 0 (off) | 5 | 20 | 50 |
|---|--:|--:|--:|--:|
| dense Σ8 | **52195** | 51890 | 52309 | 51916 |
| vs it0 | — | −0.58% | +0.22% | −0.53% |

**Вердикт: NO WIN, parked default-off.** Ни один REFINE_ITERS не двигает Σ8 за шум; maze-B +12% (LNS-паритет)
не воспроизвёлся (it20 768→809 в пределах ±7% async-шума maze-B). Причина: TOPK-Hungarian уже даёт
near-optimal min-SUM матчинг → local-search сверху находит мало. Код корректен/компилируется/reversible,
оставлен под флагом (refine_iters=0 default). Преимущество LNS на maze-B — не от local-search (вероятно
objective / cross-window warm-start, который графтить запрещено §7).

### Iter 3-5: source_weight sweep (LORR_TOPK_HUNGARIAN_SOURCE_WEIGHT) — WITHIN NOISE, sw=5 retained
sw=5 — унаследованный дефолт старого MSEPIBTX no-reassign свипа; ре-тюнинг под текущий стек. dense
p16×t1, fulfill-A p1×t16, 10k. Raw: `loop_ideas/scheduler_throughput_2026-06-19/iter{3,4,5}_*.csv`.

dense Σ8 кривая (within-run, Iter4): sw5 51499 / **sw9 52304** / sw13 51601 / sw17 51392 — пик на sw=9.
**3 within-run сэмпла sw9 vs sw5 на dense: +1.04% / +1.56% / +0.05%** (разброс 0.05-1.56%, драйвер-карта
меняется каждый прогон rand-C/D→rand-A→maze-B = ШУМ). fulfill-A sw9 19870 vs sw5 19700 = +0.86% (меньше
sched-ошибок 167 vs 187, в пределах шума).

**Вердикт: WITHIN NOISE, НЕ адоптировано.** sw=9 — слабый позитивный lean (4/4 замера ≥0), но дельта
sub-noise и нестабильна → флагман остаётся **sw=5** (откат явный). Пик кривой = sw=9, если когда-нибудь
поднимать — то до 9, и с dedicated multi-run median (≥5 прогонов).

### Iter 6-9: bg_reassign_guard → RANDOM-gated guard=3 ADOPTED (kDefaults bg_reassign_guard_random=3)
about-to-open Manhattan guard (default 6). dense p16×t1, fulfill-A p1×t16, 10k. Raw:
`loop_ideas/scheduler_throughput_2026-06-19/iter{6,7,8,9}_*.csv`.

**dense guard sweep (iter6/7, within-run, guard=6=baseline):** монотонный пик на guard=3 —
g12 50535 < g9 51329 < g6 51688 < **g3 52722/52832** (выше всего исторического диапазона дефолта ≤52307);
ниже 3 не лучше + sched-errors взрываются (g3 165 → g2 634 → g1 3716 → g0 17028).

**fulfill-A guard gate (iter8):** g3 19467 vs g6 19667 = **−1.02% + 9× sched-errors (2063 vs 230)** →
guard=3 ГЛОБАЛЬНО нельзя (low guard на 10k агентов = reassign уже-открывающихся → "task opened" reject).

**Решение — RANDOM-gate (iter9):** `LORR_SCHEDULER_BG_REASSIGN_GUARD_RANDOM=3` (guard=3 только на
RANDOM-картах, global=6 на warehouse/iron/maze/room). dense gr0→gr3: **Σrand4 +0.88%** (rand-A/B/C/D
все + : +0.7/+0.6/+1.1/+0.8%, rand-C robust +1.1% в 2 прогонах); maze/room — конфиг не тронут (их свинги
= async-шум); **fulfill/iron байт-в-байт** (≠RANDOM). **АДОПТ kDefaults bg_reassign_guard_random=3** —
первый реальный выигрыш кампании (~+0.8-0.9% dense через rand, zero downside; reversible env=0).

## persist-dp (LORR_SCHEDULER_PERSIST_DP) A/B — все шедулеры, dense Σ8 (2026-06-19)
Конфиг: planner EPIBTX, scheduler=<each> mode=CONFIG(BACKGROUND), executor PRIORITY_TPG, guidance
**DISABLE**, dense = maze-A/B+room-A/B+rand-A/B/C/D (Σ8), 10000 тиков, real pDelay, `--parallel 16
--threads 1`, per-scenario plan-budget из test_system. 112 ячеек, rc=0, 0 крашей. persist-dp =
переиспользование строк dp[r] при неизменном узле робота (хелпер `scheduler/dp_reuse.hpp`).

| scheduler | OFF (persist=0) | ON (persist=1) | Δ | Δ% |
|---|--:|--:|--:|--:|
| GREEDY | 42406 | 42116 | −290 | −0.68% |
| MULTI_GREEDY | 42922 | 42859 | −63 | −0.15% |
| HUNGARIAN_GREEDY | 42436 | 41965 | −471 | −1.11% |
| TOPK_HUNGARIAN_GREEDY (флагман) | 42953 | 43236 | +283 | +0.66% |
| SSP_GREEDY | 40971 | 40884 | −87 | −0.21% |
| LNS | 42584 | 42446 | −138 | −0.32% |
| LNS2 | 40153 | 40398 | +245 | +0.61% |

**Вывод: persist-dp на dense — ШУМ** (все дельты в пределах ±1.1% < 2.5% between-run; per-map
дельты разнознаковые, крупнейшие свинги на high-variance rand-D). Причина по коду: на мелких dense
картах rebuild_dp дёшев → экономии от reuse нет, а scheduler.solve_ms почти не падает (TOPK
15.96→17.39мс). Выигрыш (если есть) — только на КРУПНЫХ картах (fulfill/iron, p1×t16), где rebuild
дорог и бюджет тугой; здесь НЕ тестировалось. **Дефолт-off обоснован.** Прогон также подтвердил:
весь changeset (9 багфиксов + persist-dp хелпер в 7 шедулерах + удаление CONGESTION_GREEDY)
компилируется и работает без крашей/регрессий (LNS2/LNS no-op фиксы — без падений).

### persist-dp на КРУПНОЙ карте fulfill-A (флагман TOPK, 2026-06-19)
Конфиг: planner EPIBTX, scheduler TOPK_HUNGARIAN_GREEDY·CONFIG(BACKGROUND), executor PRIORITY_TPG,
guidance DISABLE, fulfill-A (10k агентов, WAREHOUSE), 10000 тиков, real pDelay, `--parallel 2
--threads 16`, plan-budget из дефолта сценария. 2 ячейки, rc=0, 0 крашей (wall ~698s/cell).

| persist_dp | finished | throughput | sched_ms avg | sched_ms max | sched errors |
|---|--:|--:|--:|--:|--:|
| OFF (0) | 19196 | 1.9196 | 222.4 | 2503 | 170 |
| ON (1) | 19129 | 1.9129 | 230.4 | 2511 | 241 |
| Δ | −67 (−0.35%) | | +8.0 (хуже) | | +71 (хуже) |

**Вывод (node-gate версия): persist-dp НЕ помог** (Δ −0.35% в шуме); `sched_ms` вырос. Node-gate
почти не срабатывал (free-роботы двигаются). Заменён на DHM-style capped refresh (ниже).

### DHM-style capped rebuild_dp — fulfill-A, флагман TOPK (2026-06-19)
Замена node-gate: `rebuild_dp` обновляет строки oldest-first под суб-бюджетом
`persist_dp_rebuild_budget_ms`, остальные остаются stale. + новые тайминги фаз в CSV
(`scheduler.dispatch.{update,rebuild_dp,solve_phase}_ms_avg`). fulfill-A, p2×t16, 10k, DISABLE.

| budget_ms | finished | sched_ms avg | sched_ms max | update/rebuild_dp/solve (мс) | sched_err |
|---|--:|--:|--:|--:|--:|
| 0 (off, baseline) | **19631** | 216.2 | 2483 | 7.3 / **78.5** / 61.9 | 210 |
| 30 (capped) | **15598** | 192.0 | 368 | 9.6 / **33.0** / 78.2 | 38 |

**Split фаз (budget=0) подтвердил: rebuild_dp — самая большая фаза (78.5мс из 216; prepare ≈68мс
вне фаз, solve 62мс).** Интуиция про дороговизну rebuild_dp ВЕРНА. НО кэп (budget=30) обвалил
throughput **−20.5%**: rebuild упал 78→33мс и max-спайки ушли (2483→368мс), но stale-дистанции в
dp → плохие назначения → −20%. **Вердикт: DHM-style staleness для dp НЕ работает** — в отличие от
DHM (congestion — ВТОРИЧНЫЙ сигнал, slight-stale ОК), dp = ПЕРВИЧНАЯ стоимость назначения, любая
несвежесть дистанций бьёт по throughput ~пропорционально. Плюс scheduler не budget-bound (216мс <
1000мс worker-бюджета) → экономия rebuild-времени не даёт и прироста частоты. Дефолт budget_ms=0 (byte-identical, 19631 ≈
прежний baseline 19196 в шуме). Тайминги фаз — оставить (полезная диагностика).

#### Свип бо́льших таймингов (2026-06-19) — кривая budget→throughput
| budget_ms | finished | vs baseline | sched_ms avg | sched_ms max | rebuild_dp_ms |
|---|--:|--:|--:|--:|--:|
| 0 (off) | 19631 | — | 216 | 2483 | 78.5 |
| 300 | 19314 | −1.6% (шум) | 231 | 509 | 83.7 |
| 100 | 18752 | −4.5% | 224 | 487 | 71.1 |
| 30 | 15598 | −20.5% | 192 | 368 | 33.0 |

**ОКОНЧАТЕЛЬНЫЙ ВЫВОД: кэп rebuild_dp НИКОГДА не даёт плюса.** Throughput монотонно падает с
ужесточением кэпа (300≈baseline → 100 −4.5% → 30 −20.5%); лучший случай (большой budget) = baseline
= ноль выигрыша, дальше только хуже от staleness. КЛЮЧЕВОЕ: spike-protection РАБОТАЕТ (sched_ms_max
2483→~490) но throughput НЕ вырос → **scheduler-compute НЕ является боттлнеком throughput на
fulfill-A** (216мс ≪ 1000мс worker-бюджета; быстрее scheduler ≠ больше finished). Это подрывает и
todo #11 (background rebuild) для throughput на fulfill-A: быстрее/свежее scheduler здесь не
конвертится в задачи (узкое место — planner/executor/доступность задач, не scheduler). **Persist-dp
/ оптимизация rebuild_dp — тупик для throughput.** Ценность сессии по этой ветке: тайминги фаз (A)
показали split (rebuild_dp 78мс — большая фаза, НО scheduler не bottleneck). Рекомендация: откатить
capped-refresh (B), оставить тайминги фаз (A) + багфиксы + удаление congestion.

<!-- review-note 2026-06-19 (data-impact lens, iter1 ideas review): iter0_dense.csv volume
shares recomputed: dense Σ8 TOPK=52307; rand-C+A+D = 43354 = 82.9% (NOT 71% as PROMPT stated);
rand-C alone 38.4%, rand-A 24.0%, rand-D 20.4%, rand-B 10.6%; narrow maps (maze-A/B+room-A/B) =
3395 = 6.5% total. reassignment_rate: HIGH on low-volume narrow maps (maze-A 0.489/maze-B 0.576/
room-A 0.587/room-B 0.523) but LOW on high-volume randoms (rand-A 0.296/rand-C 0.294/rand-D 0.182/
rand-B 0.221). scheduler.dispatch.solve_ms_avg rand-C=34/rand-D=51 « 1000ms BG budget (big unused
headroom for a refine pass). solve_ms_max spikes rand-A/C=1271/1276, rand-D=668 (cold rebuild_dp).
idle_agent_share max on rand-D=0.101. -->

## Anticipatory congestion (TrafficFlow→DHM penalty) — dense Σ8 (Фаза 1, 2026-06-19)
threading: `--parallel 16 --threads 1` (мелкие карты). dense = maze-A/B + room-A/B + rand-A/B/C/D,
10000 тиков, реальный pDelay. Флагман CONFIG: planner=EPIBTX·STEP, scheduler=TOPK_HUNGARIAN_GREEDY·
BACKGROUND, executor=PRIORITY_TPG, guidance=GG ENABLE. anticipatory: `scale=4`, `radius=0`,
`random_only=false`, TF cadence по умолчанию (`tflow_recompute_every=1`). env-sweep
`LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_LAMBDA`. λ=0 = baseline (anticipatory off → flagship байт-в-байт).
finished = Σ по 8 картам; within-run A/B (один build, rc=0, schedule errors 0–4 = норма).

| дата | anticipatory λ | finished Σ8 | Δ vs λ=0 | rand-only Σ4 | rand Δ | прим. |
|---|---|---|---|---|---|---|
| 2026-06-19 | 0 (baseline=flagship) | 62804 | — | 59286 | — | реактивный DHM λ6 |
| 2026-06-19 | 2 | 62332 | −0.75% | 58853 | −0.73% | шум |
| 2026-06-19 | 4 | 62448 | −0.57% | 58978 | −0.52% | шум |
| 2026-06-19 | 6 | 63005 | **+0.32%** | 59501 | **+0.36%** | шум (< 0.5% within / 2.5% between) |

per-map (λ0 → best-of λ{2,4,6}): rand-A 15110→15100, rand-B 6702→6672, rand-C 24769→**24964**,
rand-D 12705→**12784**, maze-A 407→413, maze-B 931, room-A 1365→1371, room-B 815→812.

## Anticipatory-ONLY DHM (прошлое off, будущее из TrafficFlow) — dense 3D (2026-06-20)
Направление: «вернуться к АДАПТИВНОМУ DHM с TrafficFlow, смотреть в будущее, прошлое выключить» =
`dijkstra_lambda=0` (reactive movement_heatmap OFF) + `dijkstra_anticipatory_lambda>0` (DHM-поле ТОЛЬКО
из guide-русла TrafficFlow, пересчитывается каждые 5 boundary — адаптивно). Развязка из Фазы 2.
3D-свип `DIJKSTRA_LAMBDA={0,6} × ANTICIPATORY_LAMBDA={0,6} × ANTICIPATORY_RADIUS={0,2}` = 8 combos × 8
dense. Флагман CONFIG (EPIBTX·STEP / TOPK_HG·BG / PRIORITY_TPG / GG ENABLE), 10000 ticks,
`--parallel 16 --threads 1`. 1 прогон.

| режим (dj, ant, r) | Σ8 finished | Δ vs flagship(6,0,0) | Δ vs HM(0,0,0) |
|---|---|---|---|
| pure HM (0,0,0) | 62592 | +0.11% | baseline |
| flagship reactive (6,0,0) | 62525 | baseline | −0.11% |
| **ant-only (0,6,0)** | **63043** | **+0.83%** | **+0.72%** |
| ant-only + radius (0,6,2) | 62469 | −0.09% | −0.20% |
| both (6,6,0) | 62802 | +0.44% | +0.34% |
| both + radius (6,6,2) | 61564 | −1.54% | −1.64% |

per-map ant-only(0,6,0) vs flagship(6,0,0): rand-A **+0.7%**, rand-B +0.3%, rand-C **+0.9%**, rand-D
**+1.0%**, maze-A +7.8% (мелк.abs 411→443), maze-B −2.0%, room-A +0.7%, room-B **+3.7%**. RAND-only Σ4
ant-only 59468 vs flagship 59002 = **+0.79%**.

**Выводы:** (1) **«Прошлое off, будущее on» РАБОТАЕТ** — ant-only(0,6,0) бьёт и flagship-reactive
(+0.83%), и pure-HM (+0.72%), согласованно положительно per-map (ВСЕ random +0.3…+1.0%, room +0.7/+3.7%,
maze-A +7.8%; теряет только maze-B −2.0%). Это лучший congestion-результат в серии anticipatory. (2)
**radius ВРЕДИТ** anticipatory (r2: ant-only −0.09%, both −1.54%) — в ОТЛИЧИЕ от heatmap (где spread дал
+4.2%). Гипотеза: guide-русло TrafficFlow уже линейно-распределено вдоль пути, доп. spread размывает
сигнал; stuck-heatmap точечный → spread помогал. Лучший конфиг: **dijkstra_lambda=0, anticipatory_lambda=6,
radius=0**. (3) Дельты в пределах between-run шума (~2.5%), НО per-map согласованность убедительна →
кандидат на 3-run median подтверждение. ⚠ Интеграция в flagship: `dijkstra_lambda=0` убирает reactive,
который даёт +23% на WAREHOUSE — ant-only нельзя включить глобально, нужен map-split (ant-only на
random/dense, reactive на warehouse) через RANDOM_ONLY-гейт.

### 3-way (без DHM / обычный DHM / ant-only) на dense + fulfill-A/B (2026-06-20)
Подтверждение map-split. fulfill: `--parallel 2 --threads 16` (по запросу), 10000 ticks. finished:

| режим (dj, ant) | dense Σ8 | fulfill-B (5000) | fulfill-A (10000) |
|---|---|---|---|
| без DHM (0,0) | 62592 | 28011 | 18253 |
| **обычный DHM (6,0)** | 62525 | **34539** | **21033** |
| **ant-only (0,6)** | **63043** | 29876 | 17792 |
| both (6,6) | 62802 | 31816 | 19144 |
| обычный-DHM gain vs без | −0.1% | **+23.3%** | **+15.2%** |
| ant-only vs обычный-DHM | **+0.83%** | **−13.5%** | **−15.4%** |

**Чёткий вывод:** congestion-сигнал нужен РАЗНЫЙ по типу карты:
- **warehouse (fulfill-A/B): обычный reactive DHM ДОМИНИРУЕТ** (+23%/+15% над без-DHM; дельты ВНЕ шума).
  ant-only сильно хуже (−13…−15%, на fulfill-A даже хуже без-DHM); both хуже чистого reactive (−8…−9%).
  Reactive heatmap точно ловит реальные bottleneck-заторы (узкие проходы между стеллажами); guide-русла
  TrafficFlow идеализированы (кратчайшие пути без учёта конфликтов) → не отражают warehouse-заторы.
- **dense/random: ant-only лучший** (+0.83% vs reactive; в пределах шума, но per-map согласованно).
  reactive heatmap на open-картах шумный, guide-русла дают более чистый congestion-сигнал.
→ Текущий flagship (reactive dijkstra=6 на всех) ОПТИМАЛЕН для warehouse, чуть subopt на dense.
Потенциал ant-only — только под RANDOM_ONLY-гейтом (random/dense), reactive держать на warehouse.

## Static congestion-HM (heatmap→GG→single-HM, без DHM) — rand-C two-pass (Фаза 3, 2026-06-20)
Идея: вместо рантайм-DHM накопить movement_heatmap, вшить congestion в GG-веса FORWARD-входа,
построить HM ОДИН РАЗ (HM::build_row читает get_weight → congestion в backbone), убрать DHM. Реализация:
two-pass через файл-профиль (прогон 1 `LORR_HM_CONGESTION_DUMP=randC` дампит heatmap в /tmp; прогон 2
`LORR_HM_CONGESTION_LOAD=randC LORR_EPIBTX_DIJKSTRA_LAMBDA=0 LORR_HM_CONGESTION_LAMBDA=6` вшивает в GG
в preprocess → congestion-HM без DHM). Bake в preprocess (до worker/scheduler потоков) → нет
concurrency-rebuild. rand-C, флагман CONFIG, 10000 ticks, `--parallel 1 --threads 1`. 1 прогон/режим.

| режим | finished | Δ vs adaptive DHM | прим. |
|---|---|---|---|
| adaptive DHM (flagship, dijkstra_lambda=6) | **24611** | baseline | рантайм-пересчёт каждые 5 boundary |
| static congestion-HM, cap=8 | 24394 | **−0.88%** | bake max_penalty=8 (cap насытил почти все клетки) |
| static congestion-HM, cap=0 (градиент 0–24) | 24328 | **−1.15%** | bake max_penalty=24; градиент НЕ помог |
| (ref) pure HM, no congestion (iter2 (0,0), др. build) | 24640 | +0.12% | static-cong хуже даже чистого HM |

**Вывод:** static congestion-HM **регрессирует** на rand-C (−0.9…−1.2% vs adaptive DHM; хуже и pure-HM).
Дельты в пределах between-run шума (~2.5%), НО согласованно отрицательны и монотонны (больше
congestion-bake → хуже: cap8 −0.88% → cap0 −1.15%). Подтверждает предсказание understand-фазы: (1)
статический HM теряет темпоральную адаптивность (заторы движутся, DHM пересчитывается — в этом
выигрыш); (2) presence-heatmap, вшитый статически, не дифференцирует маршруты (на random загрузка
~равномерна) и лишь искажает HM (inadmissible). bake-механика РАБОТАЕТ (3685 клеток, congestion в HM,
no DHM, no concurrency, no uint16-overflow) — но идея на random не даёт выигрыша. Возможные докрутки
(не тестированы): WAIT-сигнал вместо PRESENCE (`stuck_signal_mode=0`, реальные заторы), spread-форма,
warehouse (где будущее≠прошлому). Фича default-off (`hm_congestion_lambda=0`, flagship байт-в-байт).

## Anticipatory congestion (TrafficFlow→DHM penalty) — dense Σ8 (Фаза 1, 2026-06-19)
threading: `--parallel 16 --threads 1` (мелкие карты). dense = maze-A/B + room-A/B + rand-A/B/C/D,
10000 тиков, реальный pDelay. Флагман CONFIG: planner=EPIBTX·STEP, scheduler=TOPK_HUNGARIAN_GREEDY·
BACKGROUND, executor=PRIORITY_TPG, guidance=GG ENABLE. anticipatory: `scale=4`, `radius=0`,
`random_only=false`, TF cadence по умолчанию (`tflow_recompute_every=1`). env-sweep
`LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_LAMBDA`. λ=0 = baseline (anticipatory off → flagship байт-в-байт).
finished = Σ по 8 картам; within-run A/B (один build, rc=0, schedule errors 0–4 = норма).

| дата | anticipatory λ | finished Σ8 | Δ vs λ=0 | rand-only Σ4 | rand Δ | прим. |
|---|---|---|---|---|---|---|
| 2026-06-19 | 0 (baseline=flagship) | 62804 | — | 59286 | — | реактивный DHM λ6 |
| 2026-06-19 | 2 | 62332 | −0.75% | 58853 | −0.73% | шум |
| 2026-06-19 | 4 | 62448 | −0.57% | 58978 | −0.52% | шум |
| 2026-06-19 | 6 | 63005 | **+0.32%** | 59501 | **+0.36%** | шум (< 0.5% within / 2.5% between) |

per-map (λ0 → best-of λ{2,4,6}): rand-A 15110→15100, rand-B 6702→6672, rand-C 24769→**24964**,
rand-D 12705→**12784**, maze-A 407→413, maze-B 931, room-A 1365→1371, room-B 815→812.

**Вывод (Фаза 1):** MVP (`radius=0`) **нейтрален** на dense — все дельты в пределах шума 1-прогона. Overhead
TF-compute (гонится каждый boundary при дефолтном `tflow_recompute_every=1`) НЕ уводит в минус →
стоимость приемлема на мелких картах. Сигнала нет: на open-random загрузка ~равномерна (MAXNORM
плоский) + реактивный DHM λ6 уже ловит congestion. Не протестировано: `radius>0` (градиент вместо
точечного штрафа), warehouse (fulfill — длиннее русла/явнее бутылочные горлышки, главная цель). Фича
default-off (`dijkstra_anticipatory_lambda=0`).

## Anticipatory congestion — изоляция слагаемых, dense 2D (Фаза 2, 2026-06-20)
Развязка reactive/anticipatory (`dijkstra_lambda=0 + anticipatory>0` → DHM-поле ТОЛЬКО из
anticipatory). 2D-свип `LORR_EPIBTX_DIJKSTRA_LAMBDA={0,6} × ..._ANTICIPATORY_LAMBDA={0,2,4,6}` =
8 combos × 8 dense. Флагман CONFIG (как выше), `scale=4 radius=0 random_only=false`, TF cadence
дефолт. 64 ячейки, build OK (развязка скомпилировалась), `rc=0`. Σ8 finished:

| | react=0 (нет 1-го слаг.) | react=6 (flagship 1-е слаг.) |
|---|---|---|
| **ant=0** | 62515 (чистый HM, нижний baseline) | 62847 (reactive-only, **+0.53%** vs HM) |
| **ant=2** | 62726 (ant-only **+0.34%** vs HM) | 62602 (both, **−0.39%** vs flagship) |
| **ant=4** | 62865 (ant-only **+0.56%** vs HM) | 62532 (both, **−0.50%** vs flagship) |
| **ant=6** | 62704 (ant-only **+0.30%** vs HM) | 62103 (both, **−1.18%** vs flagship) |

rand-only Σ4: HM 59022 → reactive(6,0) 59405 (+0.65%) ≈ ant-only(0,4) 59273 (+0.43%); both(6,6)
58619 (**−1.32%** vs flagship).

**Выводы:** (1) Второе слагаемое (anticipatory) изолированно даёт ≈ столько же, сколько первое
(reactive): ant-only(0,4) +0.56% ≈ reactive-only(6,0) +0.53% над чистым HM — оба работают, но оба
слабые (на грани шума). (2) **Стэк НЕ складывается — деградирует МОНОТОННО** с ростом anticipatory
поверх reactive (−0.39 → −0.50 → −1.18%): это систематический тренд, не шум. **Двойной счёт**:
reactive («что накопили») и anticipatory («что предсказано») на dense штрафуют ОДНИ И ТЕ ЖЕ
congested-зоны (будущее ≈ прошлому на стабильной загрузке) → суммирование = пере-штраф. (3) Слагаемые
НЕ ортогональны: anticipatory не добавляет информации поверх reactive на dense. Anticipatory как
ДОБАВКА к flagship — вредна; как ЗАМЕНА reactive — эквивалентна. Default-off оправдан на dense.
Потенциал — там, где будущее ≠ прошлому (warehouse: длинные русла, cold-start/переходы).

## non-LNS EPIBTX-family × planner mode × op_inherit — best combo (2026-06-21)
Матрица 6 планеров × {DEFAULT,STEP,SYNC_STEP,TICK} × op_inherit{0,1} × simple/tunel/dense, 10k,
p16×t1, real delay, CONFIG (TOPK_HG·BG/PRIORITY_TPG/GG ENABLE). Полный разбор —
[`solution/readme/planners/results.md`](solution/readme/planners/results.md). finished_total Σ29.

| планер | лучший режим | finished Σ29 |
|---|---|--:|
| **EPIBTX (лучший)** | **SYNC_STEP, op_inherit=1** | **60003** |
| EPIBTX_MICRO | SYNC_STEP, op_inherit=1 | 57976 |
| EPIBTX | STEP, op_inherit=0 | 56048 |
| MSEPIBTX | SYNC_STEP | 41732 |
| EPIBT | SYNC_STEP | 43650 |

**Лучшая non-LNS комбинация: EPIBTX·SYNC_STEP·op_inherit=1 = 60003.** Для EPIBTX режимы:
SYNC_STEP(59-60k) > STEP(56k) > TICK(55k,op1) > DEFAULT(41k). op_inherit помогает EPIBTX в
DEFAULT/SYNC_STEP/TICK (TICK +27%), нейтрал STEP. ⚠ MSEPIBTX/MSEPIBTX_TICK/EPIBTX_TICK
**сегфолтят в STEP** (worker-ctor, multi-agent; не флагман — см. results.md).

**STEP(N)/SYNC_STEP(N) свип периода (LORR_STEP_PERIOD, EPIBTX op_inherit=1):** дефолт N=0
(=action_cost) лучший в обоих режимах (STEP 57017 / SYNC 59854); малый фикс. N только хуже
(N=2 худший, −24..29%; период должен совпадать с action-примитивом). Фича работает, но не окупается.

### EPIBTX vs EPIBTX_LNS · форсированный SYNC_STEP · fulfill (2026-06-24)

A/B `LORR_PLANNER_MODE=SYNC_STEP` (env-override map-гейта; fulfill-A/B по дефолту async STEP),
10000 тиков, real delay, `--parallel 2 --threads 16`, scheduler/guidance/executor = флагман CONFIG,
depth=3, `LORR_LNS_DEBUG=1`. Budget per-scenario (A=5000ms, B=900ms, НЕ override).

| Карта | агентов | EPIBTX | EPIBTX_LNS | Δ LNS |
|---|---|---|---|---|
| fulfill-A | 10000 | **14223** | 13098 | **−7.9%** (EPIBTX лучше) |
| fulfill-B | 5000 | 24429 | **26420** | **+8.2%** (LNS лучше) |

Знак LNS-эффекта в SYNC_STEP зависит от плотности агентов. **fulfill-A (плотная): EPIBTX_LNS ХУЖЕ.**
Механизм по `lns_debug`+CSV: (1) LNS активен лишь в 28% boundary (1 baseline solve@10k аг съедает
budget; iters_max=2), а EPIBTX-путь крутит до `solve_passes=4` полных re-solve без consider-гейта.
(2) Где LNS активен — жадно убирает планируемый WAIT (`wait_delta` ВСЕГДА ≤0, никогда не добавляет),
что на высокой congestion раскоординирует флот: `stuck_500t` 3.5%→17.9% (×5), `motion_ratio`
0.46→0.40, агрегатный `wait_share` 0.34→0.40 (план-wait вниз, реальные заторы вверх). **fulfill-B
(свободнее): LNS активен 100% (iters_avg 3.37), окупается +8.2%, stuck лишь 1.9%.** Опровергнута
гипотеза «LNS откатывает sacrificial = добавляет план-WAIT» — LNS наоборот его убирает; вред идёт от
близорукой per-agent раскоординации на плотной карте. Разбор:
[step_vs_sync_fulfill.md](solution/readme/planners/step_vs_sync_fulfill.md).

## F-edge резервационная маска EPIBTX (2026-06-25, todo/11_reservation_model)

Параметр `LORR_EPIBTX_F_EDGE_MASK` (6 бит, какие из forward_edges F-хода резервировать;
запекается в `Graph::forward_edges`; default 63=все=текущая модель). + `LORR_EPIBTX_RESERVE_LOOKAHEAD`
(depth+1 hold вершины, default 0). Планер EPIBTX, sched TOPK_HUNGARIAN_GREEDY, exec PRIORITY_TPG,
guid DISABLE, 10k тиков, real delay.

| карты | threading | mode | mask=63 (тек.) | mask=15 | **mask=51** | заметка |
|---|---|---|--:|--:|--:|---|
| малые Σ (simple+tunel+dense, 29) | p64×t1 | CONFIG/STEP | 59810 | 67063 (+12.1%) | **67631 (+13.1%)** | вин вне шума |
| малые Σ | p64×t1 | SYNC_STEP | 61848 | 69818 (+12.9%) | 69838 (+12.9%) | вин |
| fulfill-A | p4×t16 | CONFIG/STEP | 19524 | 19917 (+2.0%) | **20067 (+2.8%)** | у носа шума |
| fulfill-B | p4×t16 | CONFIG/STEP | 29763 | 30017 (+0.9%) | **30080 (+1.1%)** | у носа шума |
| fulfill-A | p4×t16 | SYNC_STEP | 14700 | **16749 (+13.9%)** | 16498 (+12.2%) | SYNC-специфично |
| fulfill-B | p4×t16 | SYNC_STEP | 25041 | 26879 (+7.3%) | 26940 (+7.6%) | SYNC-специфично |

**Вывод:** убрать ОДИН перп-набор (mask=51 ≈ лучший) = текущая модель пере-резервирует. swap[1]
критичен (mask=1 → −95%). Кандидат сменить default 63→51. **lookahead=1 → −10% (откинут).**

## Reservation function unify + depth-mask EPIBTX (2026-06-25, todo/12, planning-4)

Рефактор 6 mode-0 сайтов резервации в единый `for_each_op_reservation` (byte-identical:
система нондетерминирована budget-bound solve'ом, EPIBTX DEFAULT p1×t1 branch vs parent
Σ(simple+tunel) 4961 vs 4972 = −0.22% ≪ 2% шум) + новая ось `LORR_EPIBTX_F_EDGE_DEEP_FROM`
/ `_F_EDGE_DEEP_MASK` / `_F_EDGE_DEEP_RANDOM_ONLY` (на depth≥from дроп части F-рёбер).
Планер EPIBTX, sched TOPK_HUNGARIAN_GREEDY, exec PRIORITY_TPG, guid CONFIG(ENABLE), 10k, real delay.

**НЕ шипается** (юзер 2026-06-25 убрал map-гейт): depth-mask остался default-off research-рычагом
(env `LORR_EPIBTX_F_EDGE_DEEP_FROM`/`_MASK`, дефолт MAX → байт-в-байт). Таблица ниже — измеренный
эффект `deep_from=2, deep_mask=3` (env) vs `deep_from=MAX` (no-op), для истории. Δ = variant − baseline.

| карты | threading | mode | baseline (no-op) | variant | Δ |
|---|---|---|--:|--:|--:|
| random Σ (rand-A/B/C/D) | p64×t1 | CONFIG/STEP run1 | 60790(dense) | — | rand +4.4% |
| random Σ | p64×t1 | STEP run2 | 61361 | 64036 | **rand +4.47%** |
| random Σ | p64×t1 | STEP run3 | 58399 | 60274 | **rand +3.21%** |
| random Σ | p64×t1 | SYNC_STEP | 60636 | 62482 | **+3.04%** |
| tunnel Σ | p64×t1 | STEP | 3449 | 3635 | +5.4% (ШУМ — gated no-op) |
| maze+room Σ | p64×t1 | STEP | 3578 | 3569 | −0.25% (gated no-op) |
| fulfill-A (ungated) | p4×t16 | STEP | 19748 | 19562 | −0.94% → gated out |
| fulfill-B (ungated) | p4×t16 | STEP | 29974 | 29781 | −0.64% → gated out |

**Вывод:** depth-mask = реальный map-зависимый плюс на RANDOM (+3÷4.5%, 3-run STEP median +4.4%,
SYNC +3.0%), но перп-выезд B нужен узким/структурированным (tunnel −59%, room −10%, warehouse −0.9%).
Безопасный ship требовал бы map-гейта `RANDOM_ONLY` — он **убран по запросу юзера**, поэтому фича
НЕ шипается (default-off рычаг). move-edge(0)+swap(1) критичны на всех глубинах (дроп → −15÷37%).
Главный результат — рефактор 6 сайтов в `for_each_op_reservation` (byte-identical).

## EPIBTX vs EPIBTX_LNS (2026-06-25, per-action таблица, sanity-сравнение)

Планер EPIBTX (плоский) vs EPIBTX_LNS, sched TOPK_HUNGARIAN_GREEDY, exec PRIORITY_TPG,
guid CONFIG(ENABLE), флагман STEP, simple+tunel+dense, p64×t1, 10k, дефолтный per-scenario
plan-budget, real delay.

| группа | EPIBTX | EPIBTX_LNS | Δ |
|---|--:|--:|--:|
| simple | 798 | 1003 | +25.7% |
| tunnel | 4117 | 4924 | +19.6% |
| dense | 61553 | 73173 | +18.9% |
| **ALL** | 66468 | 79100 | **+19.0%** |

**Вывод:** EPIBTX_LNS +19% на малых картах при дефолтном бюджете — LNS дотягивает решение
destroy/repair-итерациями, выжигая весь plan-budget (плоский EPIBTX сходится рано и бюджет не
тратит). Цена — wall-clock ~×10 (budget-bound каждый call), поэтому eval-флагман = плоский EPIBTX
(на крупных картах под лимитом / в STEP с async-дедлайнами LNS не успевает). Per-action таблица
резервации одинаково применяется к обоим (общий inner solver).

## fulfill: EPIBTX/EPIBTX_LNS × mask 63→51 (до/после резервации, 2026-06-25)

Прямое до/после смены резервационной модели (`f_edge_mask 63→51`) на одном коде (per-action таблица).
Флагман STEP, sched TOPK_HUNGARIAN_GREEDY, exec PRIORITY_TPG, guid CONFIG, p4×t16, 10k, real delay.

| планер | fulfill-A 63→51 | fulfill-B 63→51 |
|---|---|---|
| EPIBTX | 19564 → 19732 (+0.9%) | 29756 → 30185 (+1.4%) |
| EPIBTX_LNS | 21872 → 22853 (+4.5%) | 34668 → 34908 (+0.7%) |

EPIBTX_LNS vs EPIBTX (mask 51): fulfill-A +15.8%, fulfill-B +15.6%. «До»-числа совпали с историческими
records (LNS-B 34668≈34546/34789, LNS-A 21872≈21419) → подтверждает что records = mask 63 era.
Вывод: смена резервации на fulfill — скромный плюс (+0.7÷4.5%, у носа шума 1-3%); основной выигрыш
mask=51 на малых (EPIBTX +13%). EPIBTX_LNS ≈+16% над EPIBTX на fulfill (ценой ~×10 wall-clock, budget-bound).

---

## Диагностика (tooling, без поведенческой дельты) — `tooling-1/diagnostic-stats-and-viewer` (2026-06-26)
Богатая per-tick + агрегатная диагностика под `-DLORR_STATS` (default ON; submission OFF → no-op)
для всех planner-семейств и подсистем + фикс `throughput.finished` (off-by-one: недосчитывал
завершённые задачи) + расширение `scripts/viewer.html` (кривые `metrics.*.series` синхронно с
тиком + слои congestion/wait/stuck). **Поведение не меняется** (StatCounter/#ifdef). Локально на
rand-A (флагман EPIBTX_LNS·STEP / TOPK_HUNGARIAN_GREEDY / GG / PRIORITY_TPG, `--parallel 1 --threads 12`):

| дата | scenario | ticks | LORR_STATS | finished | sim wall | вывод |
|---|---|---|---|---|---|---|
| 2026-06-26 | rand-A | 10000 | ON | 17648 | ~954s | canonical; `throughput.finished`==`numTaskFinished` (фикс) |
| 2026-06-26 | rand-A | 1500 | ON | 2876 | 133.527s | overhead-эталон |
| 2026-06-26 | rand-A | 1500 | OFF (`--no-stats`) | 2883 | 133.517s | submission компилируется+бежит; Δwall 0.01s (в шуме), Δfinished 0.24% (stoch-шум) |

Вердикт: **overhead несущественный** (sim wall ON≈OFF до 0.01s), finished в пределах шума vs
старый baseline (≈17740) → регресса нет. Разбор: `solution/loop_ideas/stats_diagnostics/02_results.md`.

## EPIBTX_ASTAR — A* кандидатов в рекурсии + persistent warm-start (2026-06-26, planning-8)
rand-C, STEP, `--steps {2000,10000} --parallel 1 --threads 12`, scheduler/exec/guid = CONFIG, depth 3.
Новый планер `PlannerType::EPIBTX_ASTAR` = EPIBTX-рекурсия под копирку, но кандидаты берёт через
`build_candidates`-хук (ранжирует на лету, видит live-резервации), а не из пула `robot_desires`.
Режим ранжирования: `LORR_EPIBTX_ASTAR_RANK=0` пул-порядок / `1` conflict-tie (default) / `2` push-friendly.

| дата | planner | mode | ticks | threading | finished | прим. |
|---|---|---|---|---|---|---|
| 2026-06-26 | EPIBTX (флагман) | STEP | 2000 | p1×t12 | 5263 | reference |
| 2026-06-26 | EPIBTX_ASTAR rank1 | STEP | 2000 | p1×t12 | 5167 | 98.2% (persistent default) |
| 2026-06-26 | EPIBTX (флагман, 2-run avg) | STEP | 10000 | p1×t12 | **24620** | run 24706/24535, спред 0.69% |
| 2026-06-26 | EPIBTX_ASTAR rank1 (2-run avg) | STEP | 10000 | p1×t12 | **24592** | **99.9%** (24621/24563) default |
| 2026-06-26 | EPIBTX_ASTAR rank2 (2-run avg) | STEP | 10000 | p1×t12 | 24582 | 99.8% (24535/24630) |
| 2026-06-26 | EPIBTX_ASTAR rank0 (2-run avg) | STEP | 10000 | p1×t12 | 24382 | 99.0% (24650/24114, спред 2.2%) |
| (старое, до фикса) | EPIBTX_ASTAR raw-DHM fresh | STEP | 10000 | p1×t12 | 12975 | 53% — нет warm-start + thrashing |

**Итог: ПАРИТЕТ** (53%→~100%). Разрыв был в отсутствии persistent `op_inherit` warm-start
(флагман в STEP — owned-инстанс, EPIBTX_ASTAR строился свежим каждый тик). Добавлен
`epibtx_astar_persistent_round`. Режимы ранжирования неразличимы в пределах шума (~1-2%); reservation-aware
tie-break пул не бьёт. Разбор — [`solution/readme/planners/epibtx_astar.md`](solution/readme/planners/epibtx_astar.md).

## iron — lazy OperationsMap fix (2026-06-27)

Сабмит #49 (lazy OperationsMap, OOM-fix) перестраивал per-agent строки КАЖДЫЙ solve →
iron plan>budget → **0 задач** (на eval). Фикс: кэш строк между solve'ами +
FIFO-cap по `LORR_OPMAP_LAZY_BUDGET_MB` (default 8192). Разбор —
[`solution/readme/planners/results.md`](solution/readme/planners/results.md).

| дата | карта | planner | mode | sched | exec | guid | ticks | threading | budget | finished | RAM peak | заметка |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| 2026-06-27 | iron | EPIBTX d3 | STEP | CONFIG (TOPK_HUNG_GREEDY) | CONFIG (PRIORITY_TPG) | CONFIG (ENABLE) | 10000 | p1×t16 | 3000 (таб.) | **18241** (thr 1.82) | 73 ГБ | фикс lazy opmap; 0→18241; exit 0; lazy auto (est 19.9GB), eviction активно (pop 3.82M<cap), fallback=0; sched_err 44, planner_err 343864 (норм F-reject churn) |
| (сабмит #49) | iron | depth 4 | STEP | — | — | — | — | eval | — | **0** | OOM/0 | broken lazy (per-solve rebuild) |

Шум: 1-run крупная карта ~1-3%, но 0→18241 — далеко вне шума. Прогон depth 3 (bench
default); сабмит depth 4 (cap так же держит opmap ≤8ГБ, RAM safe) — depth-4 iron не прогонялся.

### EPIBTX2 / EPIBTX2_LNS collision-allowance (2026-06-28, planning-13, [negative])
Новые планеры: EPIBTX2 = EPIBTX + параметризуемые коллизии (LORR_EPIBTX2_COLLIDE_*),
EPIBTX2_LNS = EPIBTX_LNS поверх. K=3(off)==EPIBTX (чисто). Коллизии (K<3) ВРЕДЯТ throughput:
- dense SYNC_STEP (sched TOPK_HUNGARIAN_GREEDY, exec PRIORITY_TPG, guid ENABLE, 10k, p64t1):
  EPIBTX 96973 → EPIBTX2[K=2,naive] -94% / EPIBTX2[K=2,prefer-free] simple -4% но tunnel -65%.
- fulfill STEP, p4t16, 10k: EPIBTX A=20409/B=30578 → EPIBTX2[naive] A=109/B=250 (-99%);
  EPIBTX2[prefer-free] A=9166(-55%)/B=27514(-10%). EPIBTX solve 92-206ms << budget (НЕ time-bound).
Механизм вреда: коллизии перекладывают conflict-resolution с planner-push (хороший) на
executor-greedy (худший); симулятор reject'ит исполненные коллизии; планер не упирается в
бюджет (нечего экономить). prefer-free смягчает, не улучшает. Default-off; реализация
сохранена для будущих экспериментов с collision-tolerant executor'ом. Детали:
solution/readme/planners/results.md + solution/loop_ideas/epibtx2_collision/campaign.md.

**РЕДИЗАЙН list-модель + score-gate + multi-strict (2026-06-28, продолжение planning-13).**
Хранилище: СПИСОК агентов на коллизионном слоте (не счётчик) → рекурсия выталкивает блокеров
по id. Score-gate (LORR_EPIBTX2_COLLIDE_SCORE_GATE def=1): коллизионный op только если
`diff·power > penalty_scaled·|relaxed|`. penalty-свип (LORR_EPIBTX2_COLLIDE_PENALTY), флагман
CONFIG (sched TOPK_HUNGARIAN_GREEDY, exec PRIORITY_TPG, guid ENABLE, STEP, 10k, p64t1):
| config | simple Σ8 | Δ | tunnel Σ13 | Δ |
|--------|----------:|--:|-----------:|--:|
| EPIBTX baseline | 1035 | — | 4819 | — |
| EPIBTX2 greedy gate=0 (ставим всегда) | 357 | −65% | 20 | **−99.6%** |
| EPIBTX2 greedy gate=1 pen=1 | 892 | −14% | 1087 | −77% |
| EPIBTX2 greedy gate=1 pen=4 | 1017 | −1.7% | 4119 | −14.5% |
| EPIBTX2 greedy multi-strict pen=8 | 1003 | −4.2% | 4262 | **−11.5%** |
| EPIBTX2_LNS pen=8 (single-strict) | 1155 | −2% | 5276 | **−4.4%** (vs LNS 5518) |
Пол −12% (greedy) при исчезающих коллизиях = слабость форка build_impl_collide (нет Fix-B
backtracking / bargaining / WAIT_RETRY из build_impl). Multi-strict push (cap 2→4 строгих
блокеров, journaled rollback) снял ~4pp, не весь пол. LNS компенсирует re-optimization'ом →
near-parity. Скорость EPIBTX2≈EPIBTX (журнал бесплатен, solve_ms≪budget).

**DENSE-группа (= ВСЕ малые карты simple+tunnel+maze+room+rand, 2026-06-28).** greedy
multi-strict pen=8 / LNS multi-strict best-pen Δ vs EPIBTX(_LNS):
| семейство | greedy Δ | LNS Δ |
|-----------|---------:|------:|
| simple (открытые) | −2% | паритет |
| tunnel | −12% | **−0.1% (паритет)** |
| rand (dense random) | −17% | −20.6% |
| room | −66% | (не тест.) |
| maze | −88% | (не тест.) |
**ИТОГ: коллизии негативны ВЕЗДЕ, амплитуда ∝ теснота карты (maze/room катастрофа, открытые
паритет). Паритет (tunnel/simple) = коллизии тюнятся в ~ноль → возврат к EPIBTX. LNS НЕ
вытаскивает dense-rand (−20%), паритет был tunnel-специфичен. Никакого improvement.** ⚠ при
первом парсе dense ошибочно получил «+90%» (двойное деление EPIBTX-тотала) — перепроверка
per-scenario выявила негатив. Default-off, реализация чистая. Детали: campaign.md.

**STUCK-GATE (LORR_EPIBTX2_COLLIDE_STUCK_THR, 2026-06-28).** Коллизию инициируют только агенты,
застрявшие ≥ порога тиков (consec_wait). Приручает катастрофу тесных карт (greedy, penalty=8):
maze −91%→−17% (thr=100), room −63%→−8%, tunnel −15% (не меняется — коллизят реально застрявшие);
ALL −36%→−4%. EPIBTX2 становится БЕЗОПАСНЫМ, но НЕ в плюс. КРИТИЧНО: коллизии добавляют tail-risk
— rand-C один сид схлопнулся 24038→7514 (−70%) на thr=50, при том что thr=20/100 норм. Для
one-shot eval это дисквалифицирует. Кампания [negative], все рычаги исчерпаны.

**TICK-RESERVATION baseline (planning-14, 2026-06-29).** EPIBTX_TICK / EPIBTX_TICK_LNS
(per-tick reservation, `time_slots=depth×action_cost`) vs step-EPIBTX на dense (simple+
tunnel+maze+room+rand, 50 сценариев, d3, 10k, p64×t1, **SYNC_STEP** = dense-дефолт,
CONFIG sched/exec/guid). finished Σ: EPIBTX **94801** / EPIBTX_LNS **110158** /
EPIBTX_TICK **76623 (−19.2%)** / EPIBTX_TICK_LNS **73722 (−33.1% vs LNS)**. Tunnel
почти вровень (TICK_LNS 5175 vs LNS 5294, −2%), но rand −45% (over-reservation: каждый
примитив держит cell action_cost тиков → на 1500 агентов ac5-10 поточность гибнет +
get_used в ac× дороже). LNS на tick = −3.8% (ВРЕДИТ, vs +16% на step). Вывод: fixed-tick
проигрывает на открытых плотных картах; tick-edge только на bottleneck. Фикс по пути:
EPIBTX_TICK_LNS давал 0 (отсутствовал в planner_is_epibt_family gate). Сырьё:
solution/loop_ideas/tick_param_wait/iter1_results.md.

**TICK STEP+param-wait НЕГАТИВ (planning-14, 2026-06-29, доп. к строке выше).** (1) STEP-mode
для tick рефутирован: tick/EPIBTX ratio в STEP ХУЖЕ SYNC на всех картах (tunnel-20 0.205 vs
0.53) — prediction-sensitive. (2) param-wait (EPIBTX3 wait_cap=1) catastrophic: tunnel −98%,
simple −84%, maze −82%, rand −66% (waits over-reserve'ят timeline, блокируют bottleneck; нет
wait-штрафа в objective). Tick-семейство (EPIBTX_TICK/EPIBTX_TICK_LNS/EPIBTX3/EPIBTX3_LNS)
заведено под флагом wait_cap=0 (default ≡ EPIBTX_TICK), kDefaults-флагман не тронут. Лид-гипотеза
мертва, pivot на non-tick. Подробно: loop_ideas/tick_param_wait/iter1_results.md.
**LNS CLUSTER-DESTROY A/B run#1 (planning-15, 2026-06-29).** Новый multi-agent destroy
оператор `LORR_LNS_CLUSTER_DESTROY` (default-off) на EPIBTX_LNS, dense d3 10k p64×t1
SYNC_STEP, within-run --env-sweep 0,1. cluster=0 (флагман) **108048** → cluster=1
**109167** = **+1.04%** total (tunnel +2.68%, room +1.64%, rand +1.39%, simple −0.43%,
maze −2.27%). В пределах single-run шума (порог 2.5%) но позитив на 3/5 групп; rand НЕ
регрессит (в отличие от tick). Run#2 на подтверждение. Сырьё:
loop_ideas/beat_epibtx/iter2_results.md.

**✅ ВЫИГРЫШ: obj_uniform_power RANDOM-ONLY (planning-15, 2026-06-29).** Новый флаг
`LORR_EPIBTX_OBJ_UNIFORM_POWER_RANDOM_ONLY` сужает гейт obj_uniform_power (вес=1 всем активным)
до MapType::RANDOM. Механизм: rand-плато = objective sacrificial-lock (consider отвергает
tail-unblock при robot_power exp3, tail-вес ~0.001); uniform-вес делает sacrificial net-positive
→ rand +5-8%; но на тесных maze/room sacrificial вреден (full-gate uniform: maze −16%/room −14% →
net −0.9% → потому default-off). RANDOM-only изолирует rand-выигрыш. EPIBTX_LNS dense d3 10k
p64×t1 SYNC_STEP within-run A/B (`=0,1` + random_only=1): **2-run TOTAL +4.86%** (run#1 +3.73%,
run#2 +5.98%), **rand +6.67%** (run#1 +5.01/run#2 +8.33), не-rand gated out (шум). Оба прогона >>
1.5% noise floor → РЕАЛЬНЫЙ выигрыш. EPIBTX3_LNS = EPIBTX_LNS + uniform_power random-only.
default-off → флагман байт-в-байт. Сырьё: loop_ideas/beat_epibtx/iter4_results.md. PR #14
(planning-15) обновить → положительный.

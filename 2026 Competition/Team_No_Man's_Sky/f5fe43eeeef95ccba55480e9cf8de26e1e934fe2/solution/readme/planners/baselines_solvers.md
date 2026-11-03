# Planner baselines — solve-механика, objective, LNS-операторы, параллельные планеры

Методология, шум и расшифровка «CONFIG» — [`../baselines.md`](../baselines.md). Пути в `code`-спанах — от корня репо.

## EPIBTX solve_passes / single-pass (2026-06-26, planning-6)
Новый флаг `LORR_EPIBTX_SINGLE_PASS=1` (default-off, байт-в-байт): форсит РОВНО один EPIBTX::solve()
вместо multi-pass (default solve_passes=4, score-gated). Within-run A/B sp=0,1; EPIBTX small ×2 (STEP),
fulfill ×1 (p4×t16); + LNS double_base 0,1 (SYNC). 10k, реальный pDelay, PULL_JSON=0. Разбор:
[`readme/planners/epibtx_solve_passes_2026-06-26.md`](epibtx_solve_passes_2026-06-26.md).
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

## LNS-операторы, objective и приоритеты — одиночные A/B (2026-06-29 … 2026-07-02)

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
> **Воспроизведение 2026-07-06 на НОВОМ baseline (EPIBTX_LNS d4 STEP, rand-A{,-2,-3,-4}, 10k, p16t4):**
> uniform=1 (exp=3) = 18854 vs baseline (uniform=0,exp=3)=17674 → **+6.68%** (совпадает со старым
> +6.67%). Дополнительно: `robot_power_exponent` влияет на ПОРЯДОК обработки даже при uniform objective
> → exp=1 поверх uniform = **18954 (+7.24%)**. Лучший rand-A агент-приоритет = uniform=1 + exp=1.
> Разбор: `readme/planners/results.md` (rand-A agent-priority), `loop_ideas/rand_a_priority/`.

**✅ ВЫИГРЫШ: PRIORITY_FIELD=PROGRAM на fulfill (planning-27, 2026-07-02).** Поле per-cell
множителей приоритета агентов: программный построитель для WAREHOUSE — перекрёстки узких
туннелей (4 ортогональных соседа свободны, ≥3 диагонали — стены; на
warehouse_long_corridor_large таких 1860) получают ×10 (`LORR_PRIORITY_FIELD_INTERSECTION_MULT`);
агент в такой клетке получает robot_power×10 → строится раньше «паровозика», его поворот
выигрывает захват ресурсов (recompute_order_and_power, после всех power-модификаторов).
Конфиг: EPIBTX d3, TOPK_HUNGARIAN_GREEDY(BACKGROUND), executor CONFIG, GG ENABLE, 10k тиков,
p4×t16, plan-budget 5000ms (fulfill TEST_SYSTEM_PARAMS), delay real, `--priority-fields
DISABLE,PROGRAM` within-run. ДВА прогона:

| scen | DISABLE r1/r2 (mean) | PROGRAM r1/r2 (mean) | Δ mean |
|---|--|--|--:|
| fulfill-A | 20370/20349 (20360) | 22883/23046 (22964) | **+12.80%** |
| fulfill-B | 30469/30552 (30510) | 32865/32929 (32897) | **+7.82%** |

Разброс между прогонами ≤0.71% ≪ дельты → РЕАЛЬНЫЙ выигрыш далеко вне шума. default
DISABLE → флагман байт-в-байт. Механизм-режимы как GG: DISABLE/ENABLE/FILE/PROGRAM
(`LORR_PRIORITY_FIELD`), ручное поле — слой "agent priority" в editor.html (PRIORITY-блок
в guidance_graphs/<map>.txt). Сырьё: bench_results/2026-07-02_priority_field_fulfill/.
Ветка planning-27/agent-priority-field.

**Тюнинг PRIORITY_FIELD (planning-34, 2026-07-03, конфиг тот же — EPIBTX d3 TOPK GG ENABLE
10k p4×t16 delay real).** Свип `LORR_PRIORITY_FIELD_INTERSECTION_MULT` 1→1000 на fulfill-A/B:
кривая НАСЫЩАЕТСЯ и не ломается (даже ×1000 без деградации objective). fulfill-A плато с
mult≈5 (~23000), fulfill-B выходит на плато при 30-100: mult=100 → 33428 vs дефолт-10 32897
(**+1.6%**); A при 100 ≈ 23000±1.2% (3 сэмпла: 23277/22709/23014). Рабочий вес W*=100.
Классы клеток при ix=100 (`LORR_PRIORITY_FIELD_TEE_MULT`/`TUNNEL_MULT`, PROGRAM-построитель):
TEE (deg-3, выходы на магистрали, 1975 кл.) — нейтрал; TUNNEL=3 (deg-2, 27151 кл. = 70% free)
— ВРЕДИТ (A −3.8%): буст 70% клеток демотирует агентов магистралей. Перекрёстки-only лучшие.
Decay-хвост AgentPriority (`LORR_EPIBTX_PRIORITY_FIELD_DECAY`, PEAK/EMA
`_BOOST_EMA`): PEAK≈EMA (<0.5% разницы); 0.8-0.95 монотонно вредят (до −5% B — размазанный
буст убивает контраст поля); 0.25/0.35 не работают (A −0.9%); **0.5 = выигрыш**: A 23559
(3 сэмпла ±0.7%, +2.6% к ix100-plain), B −0.6%. Отвергнуты данными: next-wp база ранга
(A −3.6% / B +0.7%, одна карта — гейт невозможен), LINK-класс перемычек (×100: A −3.2/B −3.7%).
**ИТОГ (2-5 сэмплов/ветка): новые дефолты mult=100 + decay=0.5 → fulfill-A +3.3%,
fulfill-B +0.9%, Σ +1.9% vs старого дефолта (×10); vs поля-off: A +15.7%, B +8.8%.**
Флагман байт-в-байт (поле default DISABLE). EPIBTX_LNS/PEPIBTX_LNS с полем и
MAZE/ROOM/IRON/GAME построители не бенчены. Сырьё:
bench_results/2026-07-03_priority_field_mult_sweep/. Ветка planning-34/priority-field-weight-tuning.

## Параллельные планеры (PEPIBTX-family, planning-24/25/26/28)

### PEPIBTX (кластеры) vs EPIBTX — fulfill A/B 10k (2026-06-29, planning-24) — ❌ НЕГАТИВ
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

### PEPIBTX2 (кооперативный shared-state MT над plain EPIBTX) vs EPIBTX/EPIBTX_LNS — fulfill 10k (2026-06-29, planning-25)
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

### PEPIBTX редизайн (MT-постройка раундами + MT-LNS) vs EPIBTX_LNS — dense 10k (2026-06-29, planning-26)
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

**✅ PEPIBTX_LNS ST-CONSTRUCT на fulfill (planning-28, 2026-07-02).** `LORR_PEPIBTX_ST_CONSTRUCT=1`:
серийная постройка `EPIBTX::solve_multipass()` (multi-pass+wait-retry) вместо MT-feasibility-раундов,
все K=16 воркеров — только на MT-LNS-фазу. Конфиг: PEPIBTX_LNS d3, TOPK(BACKGROUND), exec CONFIG,
GG ENABLE, 10k, p4×t16, delay real, budget 5000ms. ДВА прогона (run1 отдельные ячейки, run2
within-run `--env-sweep LORR_PEPIBTX_ST_CONSTRUCT=0,1`):

| scen | ST=0 r1/r2 (mean) | ST=1 r1/r2 (mean) | Δ mean |
|---|--|--|--:|
| fulfill-A | 22538/21980 (22259) | 24207/23950 (**24078**) | **+8.17%** |
| fulfill-B | 35489/35471 (35480) | 35311/35330 (35320) | −0.45% (шум) |

fulfill-A вне шума (разброс ST=1 1.07%); **PEPIBTX_LNS(ST) 24078 > EPIBTX_LNS-реф 23351 (+3.1%)
— параллельный планер впервые стабильно обогнал серийный на fulfill-A.** MT-профиль: construct
130/53ms (дороже MT-раундов, качество за время), LNS 184/146ms, noop_share 0.998 (одиночный
re-place поверх качественной базы почти не находит — сила в неделёном LNS-бюджете 16 воркеров).
default-off. dense-регрессия в процессе. Сырьё: bench_results/2026-07-02_pepibtx_quality/.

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
tie-break пул не бьёт. Разбор — [`solution/readme/planners/epibtx_astar.md`](epibtx_astar.md).

## EPIBTX4 — direction-first порядок кандидатов + target-reservation + group-cap (2026-07-02, planning-29) — NEGATIVE

`PlannerType::EPIBTX4` = EPIBTX, но `build_candidates` переупорядочивает пул direction-first
(группы по `first_move_pos`, порядок групп — по лучшему представителю). Опции:
`LORR_EPIBTX4_TARGET_RESERVATION=1` (глобальная резервация целевой клетки, без depth),
`LORR_EPIBTX4_GROUP_CAP=K` (top-K операций направления в head, хвост — глобальный
smart_dist-порядок пула). Фрейм: mode STEP, sched/exec/guid = CONFIG (kDefaults, GG ENABLE),
10k тиков, реальный delay; dense `--parallel 64 --threads 1`, fulfill `--parallel 4 --threads 16`.

**Прогон 1+3, dense-группа (50 сценариев), dir-first vs EPIBTX (прогон 3: EPIBTX ×4 дубля,
mean 91742, спред Σ 3.05% — один низкий выброс 89852, без него 0.5%):**

| группа | Σ EPIBTX r1 | X4 r1 | Δ r1 | Δ r3 (vs dup-mean) | дубль-шум r3 |
|---|---:|---:|---:|---:|---:|
| simple | 1027 | 1088 | +5.9% | +4.1% | 1.6% |
| tunnel | 4783 | 4811 | +0.6% | +3.9% | 0.4% |
| maze | 12333 | 11717 | −5.0% | −0.3% | **7.6%** (класс нечитаем per-map) |
| room | 20167 | 19450 | −3.6% | −4.0% | 0.9% |
| rand | 54426 | 51366 | **−5.6%** | **−4.4%** | 3.2% |
| **Σ** | 92736 | 88432 | **−4.64%** | **−3.26%** | 2-run mean **−3.95%** |

Механика минуса: wait% растёт (rand-A 23.4→26.6, rand-C 20.2→23.8 при том же plan_ms) —
first-feasible-wins перебор (`epibtx_build.cpp:184`) под контеншном выжирает худшие операции
своего направления (wait/rotate-хвосты) раньше почти-равной операции другого направления.
maze бимодален per-map (−61%…+43% в r1) — не сигнал, класс с дубль-шумом 7.6%.

**Прогон 2, fulfill (в одном прогоне, EPIBTX ×2 дубля):**

| ячейка | fulfill-A | fulfill-B |
|---|---:|---:|
| EPIBTX (дубли) | 20469/20494 (спред 0.12%) | 30501/30560 (0.19%) |
| EPIBTX4 dir-first | 20222 (**−1.3%**) | 30058 (**−1.5%**) |
| EPIBTX4 + TARGET_RESERVATION | 18623 (**−9.1%**) | 28505 (**−6.6%**) |

Target-reservation: agents_moving_avg ВЫШЕ (6843→7041 на A), finished ниже — классика
over-reservation (объезды вокруг чужих целевых клеток вместо эффективного ожидания), тот же
механизм, что убил per-tick модель (todo/09, baselines_reservation.md). Мертва даже на
коридорном fulfill — лучшем терпене гипотезы; topology-gate итерацию не делали (сигнал
структурный, минус во всех точках).

**Прогон 3, group-cap sweep (dense, vs EPIBTX dup-mean):** cap0 −3.3%, cap1 **−29.1%**,
cap2 −18.7%, cap3 −18.1% (rand: −4.4/−32.9/−22.6/−19.1; tunnel cap1 −35%, maze cap1 −45%).
Cap НЕ интерполирует к EPIBTX — он форсирует раннее переключение направления («best чужого
направления раньше second-best своего» = свернуть вбок вместо встать в очередь за лидером).

**ИТОГ: ось «порядок кандидатов» ЗАКРЫТА.** Спектр eager-switch (cap1, −29%) ← **plain EPIBTX
(0, оптимум)** → lazy-switch (dir-first, −4%): глобальный smart_dist-порядок пула уже кодирует
правильный момент переключения направления, отклонения в ОБЕ стороны проигрывают (в eager —
двузначно). Согласуется с EPIBTX_ASTAR («пул не бьёт», секция выше) — теперь ось зажата
экспериментами с обеих сторон. Target-reservation без time-dimension — второй некролог
over-reservation. Код УДАЛЁН из дерева после закрытия (PlannerType, диспатч, target-reservation
машинерия в базе EPIBTX, benchmark.py; реализация восстановима из истории ветки planning-29 /
PR #24). Сырьё: bench_results/epibtx4_direction_first_20260702/.

## 2026-07-03 — PEPIBTX_ALNS: адаптивный пул destroy-операторов MT-LNS (planning-33) ✅

Конфиг: PEPIBTX_LNS d3 (ST-construct + MT-LNS 16 воркеров), TOPK_HUNGARIAN_GREEDY
(BACKGROUND), executor CONFIG, GG ENABLE, delay real, 10000 ticks, p4 t16, budget
5000ms (A) / 900ms (B). A/B через `--env-sweep LORR_PEPIBTX_ALNS=0,1` (один билд).
Три пары прогонов (r3 — с skip-optimal фильтром replace; медленная фаза сервера:
construct +15%, LNS-итерации −22% у ОБЕИХ ячеек).

| ячейка | fulfill-A | fulfill-B |
|---|---:|---:|
| PEPIBTX_LNS base r1/r2/r3 | 23331/23832/23498 (mean 23554) | 35292/35363/35235 (mean 35297) |
| PEPIBTX_LNS **ALNS** r1/r2/r3 | 24252/24190/23542 (mean **23995**, **+1.87%**) | 35975/35969/35837 (mean **35927**, **+1.79%**) |

Δ по парам: A +3.95/+1.50/+0.19% (тонет в межранном шуме A ~2%), B +1.94/+1.71/+1.71%
(консистентен, вне разброса base 0.2-0.4%). Знак положительный во всех 6 парах.
vs флагман EPIBTX_LNS (23351/35664): +2.8% (A) / +0.7% (B). ALNS-ячейки стабильнее
base между прогонами (A 0.26%, B 0.02% в r1/r2).

Механика: gap+cluster дают ~90% закоммиченной дельты; адаптация (delta/time ratio)
душит stuck/hot до 3-4% попыток; noop_share 0.997→0.970-0.980; committed_delta
+28-45%. Флаг LORR_PEPIBTX_ALNS default-off. Сырьё: bench_results/2026-07-03_pepibtx_alns/.

## 2026-07-03 — 4 планера на dense с MT-активным threading p16 t4 (planning-33)

Конфиг: d3, TOPK_HUNGARIAN_GREEDY (BACKGROUND), executor CONFIG, GG ENABLE, delay
real, 10000 ticks, **`--parallel 16 --threads 4`** (нестандартный протокол малых:
threads=4 ВКЛЮЧАЕТ MT-путь PEPIBTX*, воспроизводит eval-условия, где каждый
инстанс получает все ядра). 50 сценариев dense-набора, 1-run, ALNS off (default).

| планер | simple | tunnel | maze | room | rand | Σ | vs EPIBTX_LNS |
|---|--:|--:|--:|--:|--:|--:|--:|
| EPIBTX | 1040 | 4802 | 12345 | 20252 | 54549 | 92988 | −9.16% |
| EPIBTX_LNS | 1197 | 5618 | 12772 | 18891 | 63884 | 102362 | — |
| PEPIBTX | 1031 | 4757 | 12460 | 20355 | 54173 | 92776 | −9.36% |
| PEPIBTX_LNS | 1192 | 5519 | 13488 | 19736 | 62465 | **102400** | **+0.04%** |

Выводы: (1) PEPIBTX_LNS(ST) с MT K=4 на малых = Σ-ПАРИТЕТ с однопоточным
EPIBTX_LNS — главный сабмит-риск MT-планера снят; (2) per-group профиль:
maze +5.6% / room +4.5% лучше, tunnel −1.8% / rand −2.2% хуже (1-run,
per-group шум > Σ-шума); (3) PEPIBTX ≈ EPIBTX (construct-only паритет).
Сырьё: bench_results/2026-07-03_dense_4planners_t4/.

### Дополнение 2026-07-03 (вечер): no-new-wait фикс — ALNS плюс на ВСЕХ группах

Диагноз tunnel −30%: WAIT-fallback в set-repair = sacrificial-lock (score-положительный
коммит сажает соседей паровозика в WAIT — та же механика, что consider-gate tunnels −99%).
Контр-эксперимент tunnel (p16 t4, ALNS=1): NO_NEW_WAIT=0 → 4221 (−23.5% vs ALNS-off),
NO_NEW_WAIT=1 → 5588 (+1.25%). Дефолт запрета переключён ON.

Финал с запретом (vs same-build ALNS-off, 1-run):

| группа | ALNS-off | ALNS+NNW | Δ |
|---|--:|--:|--:|
| dense simple | 1192 | 1228 | +3.02% |
| dense tunnel | 5519 | 5662 | +2.59% |
| dense maze | 13488 | 13603 | +0.85% |
| dense room | 19736 | 19543 | −0.98% |
| dense rand | 62465 | 63892 | +2.28% |
| **dense Σ** | 102400 | **103928** | **+1.49%** |
| fulfill-A | 23229 | **23557** | **+1.41%** |
| fulfill-B | 35296 | **35626** | **+0.94%** |

Универсальный плюс без map-гейтов. Открыто до сабмит-статуса: iron/orz (RAM/краш-чек)
и второй подтверждающий прогон dense. Сырьё: bench_results/2026-07-03_dense_alns_nnw/,
логи fulfill в logs/ (стянуты 2026-07-03 вечер).

### Ночь 2026-07-04: planner-throttle (disabling agents) EPIBTX(3) на fulfill — НЕГАТИВ

Конфиг: planner `EPIBTX(3)` + scheduler TOPK_HUNGARIAN_GREEDY + executor CONFIG +
guidance ENABLE (PriorityField=PROGRAM compiled default), 10000 ticks, real delay,
per-scenario plan-budget, p4×t16, 1-run. Свип `LORR_EPIBTX_THROTTLE_FRACTION`
× `LORR_EPIBTX_THROTTLE_RETREAT=1` (уход на парковку), power_scale=1.0,
parking_min_score=2. Ветка planning-35.

| map | f=1.0 (control) | f=0.95 | f=0.9 | f=0.8 | f=0.7 |
|---|--:|--:|--:|--:|--:|
| fulfill-A | **23145** | **23148** (+0.0%) | 22316 (−3.6%) | 22387 (−3.3%) | 20759 (−10.3%) |
| fulfill-B | **33174** | 32322 (−2.6%) | 30735 (−7.4%) | 24304 (−26.7%) | 24046 (−27.5%) |

Монотонный минус с ростом доли выключенных — fulfill movement-bound, каждый
выключенный агент = потерянный throughput, congestion-выигрыша нет. Локальная
валидация (+13% на mac-канарейках) на fulfill НЕ переносится. Валидный негатив,
ожидание из night-плана подтвердилось. Сырьё:
bench_results/2026-07-04_epibtx_throttle_bigmaps/batch1_*.csv.

Дополнение (та же ночь): iron, тот же конфиг (control+0.8 добраны p2×t16 после
OOM-kill на p4 — 4 iron-инстанса не влезают в 188GB; выжившие ячейки p4):

| map | f=1.0 (control) | f=0.95 | f=0.9 | f=0.8 | f=0.7 |
|---|--:|--:|--:|--:|--:|
| iron | **18161** | 17895 (−1.5%) | 16934 (−6.8%) | 16396 (−9.7%) | 14724 (−18.9%) |

Монотонный негатив, iron movement-bound. Control 18161 консистентен с прежним
якорем 18241 (EPIBTX d3 lazy-opmap, p1×t16). ⚠ Операционный вывод: iron НЕ гонять
p4 — только p2×t16 (2×~60-70GB) или p1.

Дополнение (та же ночь): bos (Boston), тот же конфиг, p4×t16, все rc=0 (крашей нет):

| map | f=1.0 (control) | f=0.95 | f=0.9 | f=0.8 | f=0.7 |
|---|--:|--:|--:|--:|--:|
| bos | **14554** | 14238 (−2.2%) | 13765 (−5.4%) | 12910 (−11.3%) | 11664 (−19.9%) |

Монотонный негатив — гипотеза «congestion-bound bos выиграет от throttle»
опровергнута.

Дополнение (та же ночь): orz, тот же конфиг, p1×t16 строго серийно, все rc=0:

| map | f=1.0 (control) | f=0.95 | f=0.9 | f=0.8 | f=0.7 |
|---|--:|--:|--:|--:|--:|
| orz | 5909 | 6053 (+2.4%) | 6040 (+2.2%) | 5879 (−0.5%) | 6004 (+1.6%) |

Все дельты в пределах orz-шума (~7% 1-run) — не выводы; идёт confirm-run 2
({1.0, 0.95, 0.9}) для 2-run mean. Прочие карты — монотонные негативы (см. выше).

Confirm-run orz (та же ночь, run 2, p1×t16): control 6095, f=0.95 6229 (+2.2%),
f=0.9 6029 (−1.1%). **2-run mean: control 6002 (разброс 186, ~3.1%), f=0.95 6141
(+2.3%, разброс 176), f=0.9 6034 (+0.5%, разброс 11).** Знак @0.95 консистентен в
обоих прогонах, но дельта +2.3% < between-run разброса control — В ПРЕДЕЛАХ ШУМА.

**ИТОГ ночи (planner-throttle, Part 1): НЕГАТИВ.** fulfill-A флэт@0.95/минус ниже,
fulfill-B/iron/bos — монотонные минусы до −19..−27% @0.7; orz в шуме. Локальная
mac-валидация (+13%) на реальные карты не переносится. Механизм остаётся в коде
default-off (fraction=1.0 = байт-в-байт off).

## hit_tail_mode (анти-спин на errand'ах, planning-39) — dense A/B (2026-07-09)

Конфиг: planner **EPIBTX** (flagship-overrides: simple/tunnel/maze/room SYNC_STEP d3, rand
STEP), scheduler TOPK_HUNGARIAN_GREEDY (BACKGROUND, reassign on), executor PRIORITY_TPG,
guidance GG ENABLE + PriorityField PROGRAM; dense 50 ячеек, 10000 тиков, реальный pDelay,
табличные plan-budget, `--parallel 64 --threads 1`; within-run A/B
`--env-sweep LORR_EPIBTX_HIT_TAIL_MODE=...`. Механика/корень — `readme/planners/results.md`
(секция hit_tail_mode) + `bench_results/2026-07-09_epibtx_op_metric/RESEARCH.md`.

| дата | арм | Σ dense finished | Δ% vs mode0 (within-run) | заметка |
|---|---|--:|--:|---|
| 2026-07-09 | mode0 (off, flagship) | 95149 / 96070 | — | 2 прогона (runs F/G), между-прогонный разброс ~1% |
| 2026-07-09 | mode1 spin-penalty | 96316 / 96388 / 96582 | +0.79 / +1.05 / +1.51 | 3-run consistent broad-plus; tunnel-26 −60% (парковка джамит коридор) |
| 2026-07-09 | mode2 next-wp ±1 | 96074 / (run E) | +0.72 / +0.72 | ❌ maze −4.5/−12.7 (score-инфляция reward'а) — не включать |
| 2026-07-09 | **mode3 next-wp penalty-only** | **97002 / 97032** | **+1.95 / +1.00 (avg +1.47)** | все 5 семейств в плюсе оба прогона; simple +10.9 / maze +3.8 / rand +1.05 |

Дополнение (2026-07-10, infinity-кампания): **mode4 = mode3 + at-goal promotion** (скорим к
`targets[1]` при цели под ногами). Тот же конфиг/threading, within-run 0↔4:

| дата | планер | арм | Σ dense | Δ% vs mode0 | заметка |
|---|---|---|--:|--:|---|
| 2026-07-10 | EPIBTX_LNS | mode0 | 113733 / 113395* / 114054 | — | *без 3 краш-ячеек (базлайновый Simulator-краш-класс) |
| 2026-07-10 | EPIBTX_LNS | **mode4** | 115554 / 92326* / 115971 | **+1.60 / +0.92* / +1.68** | avg +1.40%; все семейства ≥0; s1 92-93 |
| 2026-07-10 | PEPIBTX_LNS (флагман) | mode4 | 92512* / 115223 | **+0.64* / +1.17** | avg +0.9%; simple-1 80→93 (+16%); 2-й прогон 0 крашей |
| 2026-07-10 | EPIBTX | mode4 | 96711 | +0.79 | maze −7.6 (жадный без repair) → EPIBTX-standalone лучше mode3 (+2.30) |

Финал infinity-ночи (2026-07-10): mode4 flagship 3-run **+0.64/+1.17/+1.69 (avg +1.17%)**,
EPIBTX_LNS 4-run avg +1.31%; big (PEPIBTX_LNS p2×t16 0↔4) fulfill-A +0.4/bos −0.1/orz +0.2 =
нейтрал. simple-1: 78-80→93 (+16%) во всех LNS-прогонах. Рефутировано поверх mode4: early_hit
(флагман −2%), inherit 2/8 (плато), pathwalk-destroy (нейтрал), anneal_tol 0.5 (не аддитивен,
откачен). Дефолт ветки planning-39: hit_tail_mode=4, остальные оси на прежних дефолтах.

### Ручное PriorityField для maze (30 клеток ×10 из editor.html) — EPIBTX / EPIBTX_LNS, maze-группа 10k (2026-07-10)

Пользовательский рисунок поля приоритета maze-32-32-2 (30 клеток с множителем 10, слой
"agent priority"), файл `solution/guidance_graphs/maze-32-32-2_priority.txt`, загрузка
явным `--env-sweep LORR_LOAD_PRIORITY_FIELD=...` (уважается во всех режимах, при неудаче
exit(1); тег в именах out-файлов). Конфиг (out.json["config"], main @ 19203388): planner
mode SYNC_STEP d3 (per-map override), TOPK_HUNGARIAN_GREEDY BACKGROUND + PRIORITY_TPG +
GG ENABLE + priority_field PROGRAM, maze-группа 13 сценариев, 10000 тиков, реальный pDelay,
p16×t4, 1 прогон. Архив `bench_results/maze_priority_field_20260710/`.

| дата | планер | арм | Σ maze r1 / r2 | Δ% avg | заметка |
|---|---|---|--:|--:|---|
| 2026-07-10 | EPIBTX | baseline | 12963 / 12086 | — | между-прогонный разброс 6.8% |
| 2026-07-10 | EPIBTX | +field ×10 | 12669 / 11640 | −3.0% | внутри шума |
| 2026-07-10 | EPIBTX_LNS | baseline | 13513 / 13355 | — | разброс 1.2%; +4-10% над EPIBTX |
| 2026-07-10 | EPIBTX_LNS | +field ×10 | 12730 / 13877 | −1.0% | разброс 9.0%; r2 обогнал baseline (+3.9%) |

Вердикт (2 прогона): В ПРЕДЕЛАХ ШУМА — улучшения нет, минус r1 (LNS −5.8%) r2-ом не
подтверждён (field-LNS r2 > baseline r2). Между-прогонный шум Σ maze-группы ~7-9% —
для выводов о ±3% на maze нужен within-run A/B, не два отдельных прогона. Per-map
качели ±20-38% = поле реально меняет поведение, но без систематического знака.

### Ручное PriorityField для fulfill (4023 клетки ×100) vs программное поле — EPIBTX, fulfill-A/B 10k (2026-07-10)

Дорисовка поверх посеянного программного поля (+2163 клетки к 1860 перекрёсткам, все ×100).
Within-run A/B `--priority-fields PROGRAM ENABLE` (PROGRAM = построитель «как было», ENABLE =
нарисованный `<map>_priority.txt`); загрузка per-arm верифицирована DEBUG-логами. Конфиг:
EPIBTX d3, TOPK BACKGROUND + PRIORITY_TPG + GG ENABLE, 10k тиков, реальный pDelay, p4×t16,
1 прогон. Архив `bench_results/fulfill_priority_field_20260710/`.

| дата | сценарий | арм | finished | Δ% | заметка |
|---|---|---|--:|--:|---|
| 2026-07-10 | fulfill-A | PROGRAM (baseline) | **23274** | — | main @ 7e2bbca2 |
| 2026-07-10 | fulfill-A | ENABLE (рисунок) | 22711 | **−2.42%** | вне внутрипрогонного шума |
| 2026-07-10 | fulfill-B | PROGRAM (baseline) | 33336 | — | |
| 2026-07-10 | fulfill-B | ENABLE (рисунок) | 33332 | −0.01% | паритет |

Вердикт: НЕГАТИВ (Σ −1.0%) — расширение покрытия разбавляет контраст перекрёстков
(повтор урока LINK/TUNNEL из planning-34). Рисунок не шипнут, файл убран из guidance_graphs;
fulfill остаётся на программном поле.

### TEE-класс PriorityField (T-junctions ×100): whole-map vs зона склада — EPIBTX, fulfill-A/B 10k (2026-07-10)

Within-run A/B `--env-sweep LORR_PRIORITY_FIELD_TEE_MULT=1,100` (контроль = intersections-only
1860×100), EPIBTX d3, TOPK BACKGROUND + PRIORITY_TPG + GG ENABLE, 10k, реальный pDelay, p4×t16.
Архив `bench_results/fulfill_tee_20260710/`.

| дата | вариант | fulfill-A Δ% | fulfill-B Δ% | Σ Δ% | заметка |
|---|---|--:|--:|--:|---|
| 2026-07-10 | whole-map 1975 кл. | **−2.38%** | −0.43% | −1.23% | 84% клеток вне склада; ≈ ручной рисунок (−2.42%) |
| 2026-07-10 | зона склада 317 кл. (bbox перекрёстков), r1 | +0.60% | −0.01% | +0.25% | знак флипнулся vs whole-map |
| 2026-07-10 | зона склада 317 кл., r2 | −0.69% | −1.01% | −0.88% | r1-плюс НЕ подтверждён; avg 2 прогонов A −0.04%/B −0.51% = шум → TEE default возвращён в 1 (off) |

### VSTRIP-класс PriorityField (вертикальные полосы зоны ×100) — EPIBTX, fulfill-A/B 10k (2026-07-10)

Сквозные вертикальные проходы стеллажных рядов (2179 кл., зона-гейт bbox перекрёстков) поверх
intersections+zone-tees. Within-run A/B `--env-sweep LORR_PRIORITY_FIELD_VSTRIP_MULT=1,100`,
конфиг как у TEE-теста. Архив `bench_results/fulfill_vstrip_20260710/`.

| дата | вариант | fulfill-A Δ% | fulfill-B Δ% | Σ Δ% | заметка |
|---|---|--:|--:|--:|---|
| 2026-07-10 | VSTRIP=100 зона 2179 кл. | **−10.18%** | **−4.45%** | **−6.82%** | худший вариант дня; приор LINK −3.7% подтверждён с усилением; класс остаётся default-off |

### TASK 60 (planning-52): развязка objective_power от robot_power — fulfill-A 10k (2026-07-17)

Инфраструктура задачи 60 (`objective_power_mode`, env `LORR_EPIBTX_OBJECTIVE_POWER_MODE`):
вес агента в LNS-цели/consider развязан от веса порядка. Within-run свип mode=0,1,2 на ОБОИХ
движках; scheduler TOPK_HUNGARIAN_GREEDY (BACKGROUND, per-map fulfill: DEFAULT reassign=0 +
active_nearest_fraction=0.5), executor PRIORITY_TPG, guidance CONFIG = ENABLE + PriorityField
PROGRAM (по спеке задачи), fulfill-A 10k тиков, реальный pDelay, план-бюджет табличный,
p2×t16, 1 прогон/ячейка. Ветка planning-52, коммит fa107fd. Сырьё
`bench_results/task60_objpower_20260717/`.

| дата | режим | EPIBTX | Δ% | PEPIBTX_LNS | Δ% | заметка |
|---|---|--:|--:|--:|--:|---|
| 2026-07-17 | mode 0 копия (baseline) | **22652** | — | **23645** | — | байт-в-байт старому |
| 2026-07-17 | mode 1 uniform | 22364 | −1.3% | 23354 | −1.2% | на грани шума, минус |
| 2026-07-17 | mode 2 floor 0.2 | 21601 | **−4.6%** | 22848 | **−3.4%** | вне шума, оба движка |

Вердикт: НЕГАТИВ — гипотеза задачи 58 «пол/uniform веса дальних в LNS-цели лечит старвейшн»
опровергнута на флагман-стенде: rank-градиент в objective полезен (LNS доводит near-goal).
Ось «пол дистанции»/«uniform objective» вычёркиваем; развязка остаётся как инфраструктура
(mode 0 default = байт-в-байт).

### TASK 60 (planning-52): mobj_follow (convoy в MT-LNS-дельте) — fulfill-A 10k (2026-07-17)

Convoy-член ВПЕРВЫЕ в точке, видимой флагманскому MT-LNS (внутри get_smart_dist_IMPL → dp;
прежний obj_follow жил в update_score и до chain-дельты не доходил). Конфиг как у свипа
objective_power выше (fulfill-A 10k, real delay, guidance CONFIG=ENABLE+PriorityField PROGRAM,
p2×t16, 1 прогон/ячейка); baseline = mode-0 ячейки того же дня (22652 / 23645). Коммит fa107fd.
Сырьё `bench_results/task60_mobj_follow_20260717/`.

| дата | λ_follow | EPIBTX | Δ% | PEPIBTX_LNS | Δ% |
|---|---|--:|--:|--:|--:|
| 2026-07-17 | 0.25 | 21540 | −4.9% | 22729 | −3.9% |
| 2026-07-17 | 1.0 | 21905 | −3.3% | 22996 | −2.7% |

Вердикт: НЕГАТИВ — convoy-бонус вреден на warehouse и в правильной точке интеграции
(поощряет плотные хвосты вместо обходов). Урок «follow_bonus tunel −8.8% мерился мимо LNS»
закрыт: и с LNS знак тот же на fulfill.

### TASK 60 (planning-52): mobj_yield (бонус уступки в MT-LNS-дельте) — fulfill-A 10k (2026-07-17)

Yield-член: бонус op[0]=FORWARD, освобождающей клетку, в которую «хочет» сосед (его FORWARD =
моя клетка и снижает его HM). Конфиг и baseline как у mobj_follow выше. Сырьё
`bench_results/task60_mobj_yield_20260717/`.

| дата | λ_yield | EPIBTX | Δ% | PEPIBTX_LNS | Δ% |
|---|---|--:|--:|--:|--:|
| 2026-07-17 | 0.25 | 21481 | −5.2% | 22606 | −4.4% |
| 2026-07-17 | 1.0 | 21711 | −4.2% | 22619 | −4.3% |

Вердикт: НЕГАТИВ — поощрение уступки в objective размывает distance-градиент (LNS принимает
цепочки с нецелевыми ходами продуктивных агентов). Ось закрыта для fulfill.

### TASK 60 (planning-52): mobj_arrive (arrive-бонус в MT-LNS-дельте) — fulfill-A 10k (2026-07-17)

Arrive-член: +λ (в HM-клетках, post-scale) op'у, чей endpoint РЕАЛЬНО доводит до цели
(HM(end,target)==0 при not_at_goal_now) — выравнивание LNS-score с завершениями. Конфиг как у
mobj-свипов выше; λ=0 ячейки = свежий within-run baseline. Сырьё
`bench_results/task60_mobj_arrive_20260717/`.

| дата | λ_arrive | EPIBTX | Δ% (in-run база) | PEPIBTX_LNS | Δ% (in-run база) |
|---|---|--:|--:|--:|--:|
| 2026-07-17 | 0 (база) | 21706 | — | 23544 | — |
| 2026-07-17 | 1.0 | 21335 | −1.7% | **24194** | **+2.8%** |

Вердикт: ПЕРВЫЙ ПЛЮС-сигнал на флагмане (+2.8%, грань шума — подтверждение отдельным прогоном
λ=0,0.5,1.0,2.0). ⚠ Метод-заметка: EPIBTX-база дрейфанула −4.2% между прогонами дня
(22652→21706) — между-прогонные сравнения EPIBTX на fulfill-A ненадёжны без within-run базы;
флагман-база стабильна (23645→23544, −0.4%).

### TASK 60 (planning-52): arrive-плато + гарды → SHIP per-map FULFILL_A λ=0.5 (2026-07-17)

Продолжение mobj_arrive: плато-тест и гарды на флагмане PEPIBTX_LNS (конфиг как выше).
Сырьё `bench_results/task60_{arrive_plateau,dense_guard,fulfillB_guard}_20260717/`.

| дата | стенд | base (λ=0) | λ=0.5 | Δ% | заметка |
|---|---|--:|--:|--:|---|
| 2026-07-17 | fulfill-A run4 (кривая) | 23518 | 24378 | +3.7% | λ1.0 23186 (2-run avg +0.7% = шум), λ2.0 +0.9% |
| 2026-07-17 | fulfill-A run5 (плато) | 22973 | **24624** | **+7.2%** | λ0.4 +2.0%, λ0.6 +6.7% — плато, не выброс |
| 2026-07-17 | fulfill-A сводно | базы avg 23420 (разброс 2.8%) | avg **24501** (разброс 1.0%) | **+4.6%** | вне шума |
| 2026-07-17 | dense Σ50 | 121733 | 122206 | +0.39% | MAZE +3.1%, ROOM −0.3%, прочие ~0 |
| 2026-07-17 | fulfill-B | 36419 | 36360 | −0.16% | паритет, v9-рекорд не тронут |

Вердикт: ПОЛОЖИТЕЛЬНЫЙ — единственный выживший член multi-component метрики. Шипнут per-map
дефолтом `TestConfigOverride{.mobj_arrive_lambda = 0.5}` ТОЛЬКО для FULFILL_A (env сильнее
таблицы); fulfill-C — гипотеза для eval-A/B (локально C не гоняем). λ=1.0+ перекос (доводка
в ущерб потоку): кривая 0→+2→+7.2→−1.4(шум)→+0.9.

### TASK 60: правый край arrive-плато (запрос юзера) — fulfill-A 10k (2026-07-17)

Свип λ=0,0.7,0.8,0.9,1.0 (флагман, in-run база 23368). Сырьё
`bench_results/task60_arrive_right_edge_20260717/`. + wiring-verify: чистый CONFIG (per-map
override FULFILL_A) = 25021 (`bench_results/task60_wiring_verify_20260717/`).

| λ | все замеры дня | avg | Δ vs avg базы 23410 |
|---|---|--:|--:|
| 0.4 | 23431 | 23431 | +0.1% |
| **0.5** | 24378/24624/25021 | **24674** | **+5.4%** (разброс 2.6%) |
| 0.6 | 24519 | 24519 | +4.7% |
| 0.7 | 23434 | 23434 | +0.1% |
| 0.8 | 24654 | 24654 | +5.3% |
| 0.9 | 24550 | 24550 | +4.9% |
| 1.0 | 24194/23186/25091 | 24157 | +3.2% (разброс 8.2%) |
| 2.0 | 23735 | 23735 | +1.4% |

Вердикт: плато 0.5→1.0 (~+5%), правее не лучше; дисперсия включённых ячеек высокая (λ=1.0
разброс 8.2%), λ=0.5 — лучший avg при минимальном разбросе → шип-значение 0.5 подтверждено.

### TASK 60: arrive λ=0.5 покрытие ВСЕХ eval-карт → ГЛОБАЛЬНЫЙ дефолт (2026-07-17)

Запрос юзера «включить метрику везде». Env-свип 0 vs 0.5 на непроверенных крупных картах
(флагман PEPIBTX_LNS; orz/bos/iron `--parallel 1 --threads 30`). Сырьё
`bench_results/task60_arrive_{orz_bos,iron}_20260717/`.

| карта | λ=0 | λ=0.5 | Δ% | вердикт |
|---|--:|--:|--:|---|
| fulfill-A | 23410 avg | 24674 avg | **+5.4%** | ✅ warehouse |
| fulfill-B | 36419 | 36360 | −0.16% | паритет |
| dense Σ50 | 121733 | 122206 | +0.39% | паритет+ (MAZE +3.1%) |
| orz | 8615 | 8604 | −0.13% | паритет |
| bos | 16442 | 16479 | +0.23% | паритет |
| iron | 21353 | 21375 | +0.10% | паритет |

Вердикт: arrive нейтрален вне warehouse, сильный плюс на fulfill-A, регрессий НЕТ ни на одной
измеренной карте → шипнут ГЛОБАЛЬНЫМ дефолтом kDefaults `mobj_arrive_lambda=0.5` (per-map
FULFILL_A override убран как избыточный). fulfill-C — единственная неизмеренная (протокол:
локально не гоняем), warehouse-родня A/B, ожидание нейтрал+ (env=0 отключит, если eval покажет
регресс). ⚠ iron local abs 21353 ≪ eval-baseline 133597 (иной timing локально) — но within-run
Δ валиден. bos λ=0.5 шёл 4× дольше λ=0 (arrive ↑ LNS-churn, throughput тот же).

# Planner baselines — резервационная модель EPIBTX

Методология, шум и расшифровка «CONFIG» — [`../baselines.md`](../baselines.md). Пути в `code`-спанах — от корня репо.

Состав: per-tick vs per-depth резервация, f_edge_mask (63→51), depth-mask, per-action таблица,
EPIBTX2 collision-allowance, tick-family (planning-14).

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
[`readme/planners/results.md`](results.md) + `loop_ideas/epibtx_tick/`.
⚠ **Доки-баг найден:** kDefault guidance = **ENABLE** (config.hpp:1782), НЕ DISABLE как пишут
`/test`/run_remote.md. `--guidances DISABLE` даёт dense ~43k (−16% vs CONFIG=ENABLE ~52k) — это
guidance, НЕ регрессия. Флагман тестировать БЕЗ `--guidances`.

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

## EPIBTX2 / EPIBTX2_LNS collision-allowance (2026-06-28, planning-13, [negative])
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

## Tick-резервация и param-wait (planning-14, 2026-06-29)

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

## TICK-TRUE reservation mode 2 (planning-42, 2026-07-11, round-2 по мандату юзера)

`LORR_EPIBTX_RESERVATION_MODE=2` внутри EPIBTX: время таблицы ≈ реальному (W=1 тик,
F/R/C=action_cost, фаза mid-primitive из primitive_progress, tail-hold финальной клетки)
+ knobs `LORR_EPIBTX_TICKTRUE_RELEASE_LAG` (клетка +L тиков после ухода),
`LORR_EPIBTX_TICKTRUE_TAIL_AC` (длина tail-hold), `LORR_EPIBTX_TICKTRUE_LEADW_TICKS`
(ведущие W: 1=тик-правда, ac=оконное ожидание; staged-исполнение синхронно). Default 0/0/1e9/1
→ флагман байт-в-байт. Планер EPIBTX d3 (`--epibt-depth 3`), sched TOPK_HUNGARIAN_GREEDY·BG,
exec PRIORITY_TPG, guid CONFIG(ENABLE), dense-50, 10k, p64×t1, реальный delay, within-run A/B.

| группа | mode 0 | mode 2 (lag=1, tail=full, leadw=1) | Δ% |
|---|---:|---:|---:|
| simple Σ8 | 1 154 | 1 159 | +0.4% |
| tunnel Σ13 | 4 872 | 3 931 | −19.3% |
| maze Σ | 12 727 | 11 174 | −12.2% |
| room Σ | 20 119 | 19 578 | −2.7% |
| rand Σ4 | 59 274 | 49 554 | −16.4% |
| **ALL Σ50** | **98 146** | **85 396** | **−13.0%** |

**Вердикт v1: регресс −13%, НО errors mode 2 вдвое ниже** (room 1.95M→1.02M, maze −62%,
tunnel −52%) — throughput живёт на оптимизме mode 0 (executor per-tick retry + ре-солв чинят
превышенные коммиты). Виновата W=1-семантика (треугольник rand: mode 1 W=окно нейтрален,
mode 2 W=тик −16%), не гранулярность. Смоуки/грид (1k, simple+tunnel): lag=1 режет errors
вдвое и даёт simple +8%; короткий tail хуже везде (фантомные планы сквозь парковки);
без delay модель коллизионно-звуковая (0 errors оба режима). Продолжение: LEADW-свип.
Сырьё: `bench_results/tick_sipp_dense10k_v1_20260711/`, разборы `loop_ideas/tick_sipp/`.

**ФИНАЛ planning-42 (2026-07-11): best-конфиг mode 2 (src_hold=1, lag=0, leadw=3,
tail=full) = dense Σ50 @10k: m0 97 011 → m2 90 309 (−6.91%).** simple +4.2% (стабильно во
всех прогонах), tunnel +0.2%, maze +11.7% (m0-арм словил дедлок-карманы, бимодальный шум),
room −3.0%, rand **−12.7%** (хэндофф-тюрьмы накапливаются: перманентные конвои-карманы,
diag_stuck.py: 43 агента ≥300 тиков, mode 0 — ноль). Калибровочные свипы @1k: lag
монотонно вреден (−8%/тик холда при errors −40..60%), LEADW нейтрален, tail-короткий хуже,
stuck_tiebreak усугубляет, **src_hold=0 = катастрофа −42..−80%** (mid-F взаимные заморозки,
непереплануемые физически). Корень: single-owner таблица не выражает парный хэндофф —
его исполняет амортизатор ActionModel (mid-primitive W-пауза) + ре-солв; depth-фикция
mode 0 = интерфейс к амортизатору, равновесие. **Ось tick-true закрыта [negative] с
механизмом**; код mode 2 + 4 ручки остаются default-off (research-инструмент).
Сырьё финала: `bench_results/tick_sipp_dense10k_final_20260711/`. PR: planning-42.

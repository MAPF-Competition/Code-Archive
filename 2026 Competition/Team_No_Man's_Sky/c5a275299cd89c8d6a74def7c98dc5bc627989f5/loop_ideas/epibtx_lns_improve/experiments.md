# EPIBTX_LNS improvement — лог экспериментов

Цель: усилить **EPIBTX_LNS** (inner-solver флагмана PEPIBTX_LNS, best-of-N
портфель). Метрика — one-step EPIBTX-score на снапшотах fulfill (быстрый сигнал
качества LNS-поиска). **Caveat:** score геймабелен / стенд HM-only (`dijkstra
λ=0`) → победителей подтверждать на lifelong fulfill throughput. Все изменения
default-off/reversible.

Стенд: `scripts/run_remote_snapshot_bench.sh --scenario fulfill --planner <P>`
(PEPIBTX_LNS: `--parallel 1 --env LORR_THREADS=16`; single-thread: `--parallel 16`).
100 снимков/сценарий. Идеи — `iter1_*.md` в этой папке.

## Baseline (2026-06-16, без правок, avg replay_score)

| планер | fulfill-A (10k) | fulfill-B (5k) | avg_ms A/B |
|---|--:|--:|--:|
| EPIBTX | −163557.51 | 427501.65 | 207 / 108 |
| EPIBTX_LNS | 787240.52 | 690596.20 | 422 / 262 |
| **PEPIBTX_LNS** | **896528.30** | **711469.71** | 417 / 261 |
| PEPIBTX_LNS2 | 823962.39 | 689177.50 | 421 / 262 |

Шум снапшот-стенда: разные seed'ы портфеля дают вариацию; для уверенного вывода
дельта должна явно превышать прогон-к-прогону вариацию (при сомнении — повтор).

---

## Эксперименты

### iter1 — diversity-флаги портфеля (0 кода)

**Гипотеза:** per-instance разнообразие (`RAND_REVISIT`=семпл revisit-лимита из
своего rnd; `PRUNE_PROB`=стохастически рубить разные ветки) расширяет покрытие
best-of-N на fulfill (где есть headroom), подняв PEPIBTX_LNS score.
Флаги default-off (epibtx_lns.cpp:58-91), на single-instance бесполезны → тест на
PEPIBTX_LNS.

**Конфиг:** PEPIBTX_LNS, fulfill-A+B, `--parallel 1 --env LORR_THREADS=16`
`--env LORR_EPIBTX_LNS_RAND_REVISIT=4:16 --env LORR_EPIBTX_LNS_PRUNE_PROB=0.1`.

**Результат (18:14, logs/epibtx_replay_20260616_181433):**

| | fulfill-A | fulfill-B |
|---|--:|--:|
| baseline | 896528.30 | 711469.71 |
| +RAND_REVISIT+PRUNE | 891699.56 | 711611.45 |
| Δ | **−0.54%** | **+0.02%** |

**Вердикт: в пределах шума / чуть в минус → НЕ помогает, не включаю.** Портфель
насыщен по разнообразию инстансов (подтверждает прогноз агента про rand-C). Вывод:
бутылочное горло — качество inner-оптимума EPIBTX_LNS (все инстансы сходятся в
похожее плато), а не diversity. Следующие итерации целят сам LNS-поиск.

### iter2 — destroy-ordering (порядок свипа вместо shuffle)

**Отброшено:** destroy-ordering (детерминированный sort вместо shuffle) СХЛОПНЕТ
diversity портфеля (все 16 инстансов сойдутся в один оптимум) — плохо для
PEPIBTX_LNS. Shuffle = источник per-instance разнообразия.

**Реализовано вместо:** threshold-accepting (`LORR_LNS_ANNEAL_TOL`, default-off):
`consider()` принимает ход, ухудшающий cur_score ≤ tol → escape из плато,
shuffle сохраняет diversity. best-incumbent restore возвращает лучшее. Код:
`anneal_tol_` (epibtx_lns.hpp), `consider()` + цикл solve() (epibtx_lns.cpp).

**Свип tol (PEPIBTX_LNS fulfill, Δ vs baseline A 896528 / B 711470):**

| версия / tol | fulfill-A | Δ% | fulfill-B | Δ% |
|---|--:|--:|--:|--:|
| v1 (1 строгий свип, потом anneal) tol=10 | 900169 | +0.41 | 713240 | +0.25 |
| v1 tol=50 | 903326 | +0.76 | 713643 | +0.31 |
| v1 tol=100 | 907833 | **+1.26** | 711243 | −0.03 |
| v1 tol=200 | 903720 | +0.80 | 704570 | **−0.97** |
| **v2 (строгий до плато, потом anneal) tol=50** | 896941 | +0.05 | 712199 | +0.10 |

(EPIBTX_LNS v1 tol=10: A +0.85%, B +0.17%.)

**Вердикт: annealing на fulfill — НЕ рычаг.** v2 (корректная: строгая фаза до
плато = baseline, потом escape) даёт ~0, потому что строгая LNS-фаза **никогда не
доходит до плато** в бюджете (climb −163k→+787k жрёт весь бюджет → escape не
активируется). v1 «+0.76%» — артефакт обрезки строгой фазы до 1 свипа (не робастен:
fulfill-B регрессирует −0.97% при tol≥100). **fulfill LNS budget-starved → нужны
более продуктивные свипы / лучший старт, а не escape.** Флаг `LORR_LNS_ANNEAL_TOL`
оставлен default-off (корректен, потенциально полезен на мелких плотных картах с
плато — не тестил). Не включаю на fulfill.

### iter3 — лучший стартовый seed: LORR_EPIBTX_MULTI_CONFLICT (0 кода)

**Гипотеза (следствие iter2):** раз fulfill budget-starved и стартовая база
определяет потолок, улучшение base-seed поднимет финал. `LORR_EPIBTX_MULTI_CONFLICT=1`
(default-off, epibtx.cpp:1661+) включает joint-replanning всех блокеров в base
greedy (`build_impl`) → лучший старт каждого из 16 инстансов портфеля. Не трогает
LNS-loop. Zero-code.

**Результат (PEPIBTX_LNS, MULTI_CONFLICT=1):** fulfill-A **512674 (−42.8%!)**,
fulfill-B 674507 (−5.2%). **Сильная регрессия.** Multi-conflict утяжеляет base
greedy → крадёт бюджет у LNS-climb. Второе подтверждение budget-starvation: любой
лишний per-agent cost на fulfill вредит. Off — верно.

### iter4 — budget-реклейм: shared-dp портфель (mode 1, 0 кода)

**Гипотеза (следствие iter2+iter3):** fulfill budget-starved; портфель mode-2
(default) строит `smart_dist_dp` 16× избыточно (каждый из 16 инстансов свой,
хотя dp детерминирован и идентичен). `LORR_PEPIBTX_PORTFOLIO_MODE=1` строит dp
ОДИН раз (main) и шарит read-only во все 16 → реклейм ~15 построений dp → больше
бюджета на LNS-climb → выше score, ЕСЛИ качество держится (комментарий кода:
mode-1 хуже на rand-C ~18k vs 24.8k — но rand-C saturated, не budget-starved).
Zero-code тест.

**Результат (PEPIBTX_LNS, MODE=1):** fulfill-A **903637 (+0.79%)**, fulfill-B
711910 (+0.06%). **Бюджет-реклейм работает** на большой budget-starved карте
(dp 1× вместо 16× → больше бюджета LNS). Первый осмысленный позитив, подтверждает
budget-starvation. НО mode-1 шарит и robot_desires → цена на rand-C (комментарий:
18k vs 24.8k). Глобально не зашипить; чистый вариант = «share dp only».

---

## Промежуточные выводы (после iter1-4)

**fulfill PEPIBTX_LNS BUDGET-STARVED и близок к потолку по этим рычагам:**
- diversity-флаги (iter1): шум (портфель насыщен).
- annealing/escape (iter2): no-op (строгий climb не доходит до плато в бюджете).
- больше поиска / multi-conflict (iter3): **−42.8%** (крадёт бюджет).
- budget-реклейм shared-dp (iter4): **+0.79% A** — единственное рабочее направление.

**Рычаг для fulfill = РЕКЛЕЙМ бюджета, а не качество/разнообразие поиска.** Самая
большая трата — 16× избыточное построение `smart_dist_dp` в портфеле. Чистый
реклейм (share dp, own robot_desires) — кандидат на реальный шиппабельный +.
Caveat: все дельты <1.3% one-step score (геймабелен) → реальную ценность
подтверждать на lifelong throughput.

### iter5 — чистый dp-реклейм: «share dp only» (код)

Цель: реклейм построения dp (как mode-1) БЕЗ его rand-C-цены, разделив источник
shared dp и shared robot_desires. Сначала локализую, что именно в mode-1 роняет
rand-C (shared dp vs shared robot_desires) по коду.

**Находки по коду (без прогона):**
1. Конструкторы EPIBTX 3-арг (own, epibtx.cpp:2565-2566 строит) vs 5-арг (shared,
   2597-2598 копирует) отличаются ТОЛЬКО build-vs-copy детерминированных
   dp/robot_desires → **качество идентично**, комментарий про rand-C −27% устарел.
   mode-1 = чистый budget-реклейм (copy<build).
2. **НО снапшот-replay (`run_portfolio`) ≠ STEP-флагман.** STEP
   (async_step_planner.cpp:554-633) гоняет `pn` ПЕРСИСТЕНТНЫХ EPIBTX_LNS, каждый
   own-dp (≡ mode-2), `solve(seed)` best-of-N. Значит:
   - **annealing-правки `EPIBTX_LNS::solve()` доходят до STEP-флагмана** (тот же solve);
   - **mode-1 dp-реклейм до STEP НЕ доходит** (там own-dp персистентные инстансы;
     dp rebuild'ится в `clear()` каждый boundary — тот же 16× waste, но реклейм =
     правка async_step_planner + lifelong-тест, не снапшот).

---

## ИТОГ кампании (iter1-5) — упёрлись в стену

**fulfill PEPIBTX_LNS budget-starved и near-optimal по search-рычагам на снапшот-стенде:**
diversity (шум), annealing/escape (no-op — нет плато), больше поиска (−42.8%),
SYNC dp-реклейм mode-1 (+0.79% A, но не доходит до STEP-флагмана). Все дельты
<1.3% one-step score (геймабелен, weak throughput-предиктор).

**Реальный рычаг для fulfill = budget-реклейм в STEP-пути** (16× избыточный
rebuild dp в персистентном портфеле async_step_planner) → требует правки
async_step_planner + **lifelong fulfill throughput** теста (снапшот-стенд его не
покрывает). Это следующий ход, но это бОльшая правка и другой (медленный) тест.

Развилка вынесена пользователю.

---

## Смена фокуса: МОДИФИКАЦИЯ РЕКУРСИИ try_build (по запросу юзера)

Юзер: параметризировать/рандомизировать саму LNS-рекурсию (push-chain в
`try_build`, epibtx_lns.cpp:117). Все тесты на PEPIBTX_LNS fulfill (baseline
A 896528 / B 711470).

### iter6 — рандомизация порядка ops в рекурсии (код, default-off)

Флаг `LORR_LNS_RAND_OP_ORDER=p`: с шансом p начать перебор `robot_desires[r]` со
случайного смещения (rotate) → разные инстансы портфеля идут разными цепочками.

**Результат (p=0.1):** fulfill-A 893239 (**−0.37%**), fulfill-B 712672 (+0.17%) —
**шум.** Третий diversity-рычаг подряд в шум (после RAND_REVISIT/PRUNE) → портфель
на fulfill насыщен по разнообразию. Рандомизация рекурсии ради diversity не лечит
budget-starved fulfill.

### iter7 — параметризация глубины рекурсии: revisit (0 кода)

`LORR_EPIBT_REVISIT` (default 10, epibtx_lns.cpp:142) — лимит сколько раз push-chain
может перевизитить одного агента (глубина перепутывания). Не diversity, а
capability/cost рекурсии. Глубже (20) = более capable repair но дороже; мельче (5)
= дешевле, больше свипов. Сначала маплю эффект, потом решаю про новый код.

**🎯 РЕЗУЛЬТАТ — крупный win (PEPIBTX_LNS fulfill, Δ vs baseline A 896528 / B 711470):**

| revisit | fulfill-A | Δ% | fulfill-B | Δ% | avg_ms A |
|--:|--:|--:|--:|--:|--:|
| 10 (default) | 896528 | — | 711470 | — | 417 |
| 20 | 938179 | +4.65 | 712893 | +0.20 | 417 |
| 30 | 945785 | +5.49 | 712726 | +0.18 | 417 |
| 50 | 957035 | **+6.75** | 713949 | +0.35 | 417 |
| 100 | 959095 | **+6.98** | 715019 | +0.50 | 417 |

**Глубина push-chain рекурсии (`revisit`) — реальный рычаг на congested fulfill-A:
+7% (плато ~50-100), бюджет тот же (avg_ms ~417 → не упирается в budget).** Глубже
рекурсия распутывает более сложные многоступенчатые заторы, которые default=10
бросает. fulfill-B (5k, менее плотно) — почти flat (+0.5%): дефолтной глубины
хватает. Доходит до STEP-флагмана (revisit в try_build). Кандидат: **revisit=50**
(около пика, безопаснее по глубине стека рекурсии, чем 100).

**Открытые вопросы перед шипом:** (1) не регрессирует ли глубокий revisit мелкие
плотные карты (почему дефолт 10?) → тест dense/simple/tunel → глобал vs
warehouse-гейт; (2) transfer на lifelong throughput (one-step +7% крупный →
вероятно да, но caveat); (3) глубина рекурсии try_build (стек) на огромных картах.

### iter8 — проверка регрессии deep-revisit на мелких картах

**Результат (EPIBTX_LNS dense, revisit=50 vs default 10):**

| карта | revisit=10 | revisit=50 | Δ |
|---|--:|--:|--:|
| maze-A (50) | 10884.32 | 10884.32 | 0.00% |
| room-A (200) | 8892.52 | 8899.79 | +0.08% |
| rand-A (1500) | 33909.73 | 33937.16 | +0.08% |

**НЕТ регрессии на dense** — на плотных картах push-chain'ы естественно короче 10,
подъём лимита там **no-op**. На fulfill (congested warehouse) глубокие цепочки реально
нужны → +7%. Значит **deep-revisit безопасен ГЛОБАЛЬНО** (включается только где нужен),
map-гейт не требуется. simple/tunel (1-28 агентов) — тривиально короткие цепочки,
ожидаемо no-op (не гонял).

## 🏆 ГЛАВНЫЙ РЕЗУЛЬТАТ КАМПАНИИ

**`revisit` (глубина push-chain рекурсии try_build) 10→50: +7% one-step score на
fulfill-A, no-op на dense/fulfill-B.** Чистый, безопасный, доходит до STEP-флагмана.
Кандидат на бамп дефолта `config.planner.epibt.revisit` 10→50 (config.hpp).

**Осталось:** (1) lifelong fulfill throughput (transfer +7% one-step → numTaskFinished?
caveat геймабельности); (2) если transfer есть — бампнуть дефолт в config.hpp +
коммит. До lifelong-подтверждения дефолт НЕ меняю.

### iter9 — multi-conflict в LNS-рекурсии (статья: коллизии ≥2 агентов через conflict-граф)

Реализовано (default-off `LORR_LNS_MULTI_CONFLICT`): в `try_build` при `to_r==-2`
(≥2 блокера) — `collect_conflicts`→`can_inherit_all`→`build_multi_conflict`
(порт base машинерии в LNS), **consider()-гейт + откат** `rollback_multi_undo`,
bounded `LORR_LNS_MULTI_MAX_ATTEMPTS` per-solve. Тест ПОВЕРХ revisit=50.

**Unbounded (lim=100000):** fulfill-A **721091 (−24.7% vs revisit=50!)**, fulfill-B
735557 (**+3.0% vs revisit=50**). Корректно (rc=0, без крашей — fulfill-B вырос),
но без лимита крадёт бюджет на congested fulfill-A (тысячи дорогих разрешений) —
ровно предупреждение из статьи. avg_ms ~417 (time-bounded). **Нужен жёсткий лимит.**
Свип `MULTI_MAX_ATTEMPTS` (поверх revisit=50; Δ% vs revisit=50-only A 957035 /
B 713949; в скобках Δ% vs ОРИГИНАЛЬНОГО baseline A 896528 / B 711470):

| MULTI_MAX_ATTEMPTS | fulfill-A | Δ vs r50 (vs base) | fulfill-B | Δ vs r50 (vs base) |
|--:|--:|--:|--:|--:|
| 100 | 957580 | +0.06% (+6.81%) | 716074 | +0.30% (+0.65%) |
| 300 | 959054 | +0.21% (+6.98%) | 718642 | +0.66% (+1.01%) |
| 1000 | 960851 | +0.40% (+7.18%) | 724333 | +1.45% (+1.81%) |
| 5000 | 972790 | +1.65% (+8.50%) | 738182 | +3.39% (+3.75%) |
| **10000** ⭐ | **972397** | **+1.61% (+8.46%)** | **743346** | **+4.11% (+4.48%)** |
| 20000 | 926953 | −3.18% | 736713 | +3.19% |
| 100000 (∞) | 721091 | −24.7% ⚠ | 735557 | +3.03% |

**Multi-conflict в LNS-рекурсии РАБОТАЕТ и СТЭКАЕТСЯ на revisit=50** — при умеренном
лимите. fulfill-A плато ~972k (bound 5000-10000), fulfill-B растёт до ~743k.
**Оба деградируют к unbounded** (multi жрёт бюджет revisit-climb → A коллапс −24.7%).
Sweet-spot ~5000-10000. **Комбо revisit=50 + multi bound=10000 vs оригинал:
fulfill-A +8.46%, fulfill-B +4.48%.** Это валидирует подход из статьи (conflict-граф
разрешение ≥2 коллизий в рекурсии, аккуратно ограниченное). avg_ms ~417 (бюджет тот же).

**Dense (EPIBTX_LNS, combo revisit=50 + multi bound=10000 vs baseline revisit=10):**

| карта | baseline | combo | Δ |
|---|--:|--:|--:|
| maze-A (50) | 10884.32 | 10891.92 | +0.07% |
| room-A (200) | 8892.52 | 9336.14 | **+4.99%** |
| rand-A (1500) | 33909.73 | 34621.58 | **+2.10%** |

**НЕ регрессия — ВЫИГРЫШ.** revisit=50 на dense был нейтрален (iter8), значит плюсы
room/rand даёт multi-conflict. **Conflict-граф разрешение помогает ШИРОКО** (fulfill
+ room + random), maze нейтрально (крошечная). Драйвер dense-выигрыша = multi-conflict.

## 🏆🏆 ИТОГ: ДВА РЫЧАГА РЕКУРСИИ СТЭКАЮТСЯ (revisit=50 + multi-conflict bound=10000)

| карта | vs оригинальный baseline |
|---|--:|
| fulfill-A | **+8.46%** |
| fulfill-B | **+4.48%** |
| room-A | **+4.99%** |
| rand-A | **+2.10%** |
| maze-A | +0.07% (нейтр.) |

Оба — изменения РЕКУРСИИ `try_build` (подсказки юзера): (1) глубина push-chain
`revisit`; (2) разрешение ≥2-агентных коллизий через conflict-граф из статьи,
аккуратно bounded (`LORR_LNS_MULTI_CONFLICT=1` + `LORR_LNS_MULTI_MAX_ATTEMPTS=10000`).

### iter10 — re-свип revisit ПОВЕРХ multi (рычаги взаимодействуют)

С активным multi оптимум `revisit` СМЕЩАЕТСЯ ВНИЗ (multi разрешает кластеры
блокеров напрямую → глубокий single-chain лишний). Свип (multi b10000 fixed,
PEPIBTX_LNS fulfill, Δ% vs ОРИГИНАЛЬНОГО baseline A 896528 / B 711470):

| revisit | fulfill-A | Δ% | fulfill-B | Δ% |
|--:|--:|--:|--:|--:|
| 10 | 961745 | +7.27 | 743588 | +4.51 |
| **20** ⭐ | **983260** | **+9.68** | **743834** | **+4.55** |
| 30 | 978873 | +9.18 | 742765 | +4.40 |
| 50 | 972397 | +8.46 | 743346 | +4.48 |
| 100 | 963139 | +7.43 | 742558 | +4.37 |

`multi_max_deps`: 4→8 нейтрально (конфликты ≤4 агентов). bound при revisit=20:
7500→974814, **10000→983260**, 20000→971234 (10000 — пик).

## 🏆🏆🏆 ФИНАЛЬНЫЙ ОПТИМУМ PEPIBTX_LNS fulfill

**`revisit=20` + `LORR_LNS_MULTI_CONFLICT=1` + `LORR_LNS_MULTI_MAX_ATTEMPTS=10000`:
fulfill-A +9.68%, fulfill-B +4.55% vs baseline.** avg_ms тот же (~417/260, бюджет
не вырос). Инсайт: revisit и multi-conflict — субституты для разбора заторов;
оптимальный баланс — мелкий revisit (20) + bounded multi. Оба доходят до STEP-флагмана.
Default-off. **Осталось:** lifelong throughput-валидация (caveat геймабельности);
решение про шип в config.hpp.

## ⛔ LIFELONG-ВАЛИДАЦИЯ: СНАПШОТ-ВЫИГРЫШ НЕ ПЕРЕНОСИТСЯ — РЕГРЕССИЯ (откат)

Прогнали реальный lifelong `numTaskFinished` на fulfill-A (10000 тиков, реальный
plan_budget=5000мс, env-sweep rev10/20 × mc0/1):

| конфиг | --parallel 2 (чисто, load 43) | --parallel 4 (oversub, load 141) |
|---|--:|--:|
| старое (rev10, mc0) | **21099** | 18522 |
| multi-only (rev10, mc1) | 20760 (**−1.6%**) | 17424 (−5.9%) |
| revisit-only (rev20, mc0) | 20501 (**−2.8%**) | 18371 (−0.8%) |
| новое (rev20, mc1) | 19947 (**−5.5%**) | 17894 (−3.4%) |

**ОБА рычага РЕГРЕССИРУЮТ реальный throughput** (чисто: revisit −2.8%, multi
−1.6%, вместе −5.5% — стэкаются в МИНУС, на снапшоте стэкались в ПЛЮС). На чистом
CPU регрессия БОЛЬШЕ (−5.5% vs −3.4% oversub): больше CPU → планер делает больше
вредной работы (глубже revisit-цепочки, больше multi-резолюций) → хуже throughput.
**Снапшот one-step +9.7% fulfill / +2.3% dense ГЕЙМИТ метрику — план с бóльшим
objective финиширует МЕНЬШЕ задач** (лишняя per-tick работа + churn на горизонте).
Ровно тот caveat, что держали всю кампанию.

**ИТОГ: дефолт ОТКАЧЕН** на безопасный committed-флагман (config.hpp revisit=10,
multi-conflict default-off). Фича multi-conflict + флаги (revisit, ANNEAL_TOL,
RAND_OP_ORDER, MULTI_CONFLICT/MAX_ATTEMPTS) остаются в коде default-off для
будущих экспериментов, но НЕ флагман. **Снапшот-стенд (HM-only, one-step) НЕ
надёжный прокси throughput для этих рычагов — валидировать только lifelong.**

### iter11 — ещё рекурсивные вариации поверх best (все НЕГАТИВ)

Поверх best (revisit=20 + multi b10000, A 983260 / B 743834):

| вариация | fulfill-A | fulfill-B | вердикт |
|---|--:|--:|---|
| PRUNE_PROB=0.1 (random prune блокеров) | 981095 (−0.22%) | 744313 (+0.06%) | шум |
| RAND_OP_ORDER=0.3 (рандом порядка ops) | 961001 (**−2.26%**) | 744130 (~0) | вредит |
| MULTI_RECURSIVE (рекурсивный multi, nested lim=5000) | 882894 (**−10.2%**) | 710124 (**−4.5%**) | сильно вредит |

**Все три не бьют best.** Причина: портфель насыщен diversity (prune/op-order =
шум/вред), а budget-starved fulfill наказывает за лишнюю стоимость (рекурсия) и
худшие ходы (op-order). Рекурсивный multi откатан (dead-end, был default-off).
**Вывод: winning-рычаги (revisit-depth + bounded single-level multi-conflict)
на своём оптимуме; diversity/extra-cost рекурсивные твики тут не работают.**

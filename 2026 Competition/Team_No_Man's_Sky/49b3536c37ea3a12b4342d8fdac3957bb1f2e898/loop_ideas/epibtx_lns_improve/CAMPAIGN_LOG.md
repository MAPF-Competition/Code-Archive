# CAMPAIGN LOG — EPIBTX planner improvement (paper ideas 43-46)

Autonomous overnight campaign (start 2026-07-08). Метрика истины — `numTaskFinished`
(lifelong), НЕ score. Валидация: fulfill-A/B (p4×t16, 10k, real delay) + dense-regression
(p64×t1, 10k). scheduler+guidance фиксированы (kDefaults TOPK_HUNGARIAN_GREEDY + GG ENABLE).
Всё reversible/default-off. Порядок задач: 43 → 44 → 45 → 46.

Acceptance threshold: плюс ВНЕ ШУМА (fulfill 1-run ~1-3%; dense noise floor ~1.5%; rand-C
between-run ~2.5%). При сомнении — 2-й прогон, среднее + разброс (не 3-run median).

---

## 2026-07-08 — Задача 43: Hindrance-tiebreak (PIBT preference construction), iter1

**Источник:** arXiv:2505.12623 (SOCS 2025), Algorithm 2. Fetched → формула подтверждена:
hindrance(u) для агента i = |{ сосед j (агент на клетке, смежной с текущей клеткой i) :
dist(u, g_j) < dist(Q[i], g_j) ∧ u ≠ pos(j) }| — ход u «направлен в цель соседа».

**Изменение / флаг:** `LORR_EPIBTX_HINDRANCE_LAMBDA` (double, default 0.0 → off/байт-в-байт).
Реализован как аддитивный HM-шкальный штраф в `get_smart_dist_IMPL` (сосед block_penalty):
`dist += λ·hindrance`. Считается только для FORWARD-первых op (u_cell ≠ cur_cell); WAIT/ROTATE
= 0. Соседи — move_forward по 4 направлениям (is_valid отсекает стены/край), occupancy через
`pos_to_robot_` (статичный pre-solve снапшот). dist(·,g_j) = `get_hm().get(node, goal_j)`,
node i сохраняет facing на FORWARD → сравнение = «forward-клетка ближе к g_j, чем текущая».
Файлы: `config.hpp` (поле + kDefaults), `config.cpp` (env parse), `epibtx_score.cpp` (логика),
`benchmark.py` (token `hinl`). Доходит до MT-флагмана: PEPIBTX_LNS2 extends EPIBTX → base
`init_smart_dist_dp` печёт hindrance в `smart_dist_dp` (кормит и robot_desires-сорт, и update_score).

**Design-заметка (почему additive, не чистый tiebreak):** smart_dist уже полный total order
(HM×ops×gait − gait_bucket·ops − desired, ties невозможны) → чистый sub-objective tiebreak был
бы no-op. Все «preference»-сигналы EPIBTX (block_penalty/stuck/congestion) — аддитивные HM-шкальные
штрафы, hindrance сделан так же (λ управляет силой). Риск: как EPIBTX4 (candidate-order негатив),
но сигнал другого класса (neighbor-blocking, не distance) — A/B решит.

**Команды:**
```
# dense regression + λ-свип (compile-smoke):
./scripts/run_remote.sh --scenario dense --planners EPIBTX EPIBTX_LNS \
    --parallel 64 --threads 1 --steps 10000 --build-jobs 64 \
    --env-sweep LORR_EPIBTX_HINDRANCE_LAMBDA=0,1,2,4
# fulfill A/B (после dense):
./scripts/run_remote.sh --scenario fulfill --planners EPIBTX EPIBTX_LNS \
    --parallel 4 --threads 16 --steps 10000 --env-sweep LORR_EPIBTX_HINDRANCE_LAMBDA=0,1
```

**Результаты (dense, p64×t1, 10k, finished_total по группам; λ=0 baseline):**

| group  | planner    | λ=0 | λ=1 | λ=2 | λ=4 | Δ(λ=1) |
|--------|------------|----:|----:|----:|----:|-------:|
| maze   | EPIBTX     |12226|2408 |1948 |2073 | −80.3% |
| maze   | EPIBTX_LNS |14031|4253 |3224 |2394 | −69.7% |
| tunnel | EPIBTX     |4821 |2979 |1411 |1141 | −38.2% |
| tunnel | EPIBTX_LNS |5543 |2282 |1137 |798  | −58.8% |
| room   | EPIBTX     |20332|13668|8970 |8829 | −32.8% |
| room   | EPIBTX_LNS |19380|17458|10498|8015 | −9.9%  |
| rand   | EPIBTX     |58243|51481|47809|45533| −11.6% |
| rand   | EPIBTX_LNS |75929|62331|55752|51097| −17.9% |
| simple | EPIBTX     |1035 |972  |705  |669  | −6.1%  |
| **GRAND** | EPIBTX  |96657|71508|60843|58245| **−26.0%** |
| **GRAND** | EPIBTX_LNS|116080|87474|71483|63051| **−24.6%/−38.4%/−45.7%** |

**Вердикт iter1 (аддитивная форма): СИЛЬНЫЙ НЕГАТИВ, монотонный по λ на ВСЕХ группах.**
ПРИЧИНА: hindrance как аддитивный HM-шкальный штраф давит именно продуктивный forward-
прогресс (в плотном флоте почти любой forward «направлен в чью-то цель» — цели повсюду) +
травит objective (update_score читает smart_dist → агент активно предпочитает НЕ двигаться →
gridlock). Особенно бьёт near-goal агентов (штраф +1..4 на dist=2 = ×2-3). fulfill НЕ гоняю —
сигнал однозначен. Тот же класс, что EPIBTX4 (PR #24) и consider-gate (score_gate). Аддитивная
форма ЗАКРЫТА. Дальше — faithful tiebreak (iter2, objective не трогает).

**Дефолт:** hindrance_lambda off (0.0), reversible knob оставлен.

### iter2 — faithful pure-tiebreak (objective НЕ трогает)

Реализовано: `LORR_EPIBTX_HINDRANCE_TIEBREAK` (bool, default off). В `init_robot_desires` сорт
кандидатов по ⟨endpoint_HM(v,g_i), hindrance, smart_dist⟩ вместо ⟨smart_dist⟩ — objective/
update_score НЕ трогается, меняется только порядок first-fit в build_impl/try_build.
Helper `compute_hindrance` вынесен (общий с аддитивной формой).

Команда (fast filter, EPIBTX-only):
```
./scripts/run_remote.sh --scenario dense --planners EPIBTX --parallel 64 --threads 1 \
    --steps 10000 --build-jobs 64 --env-sweep LORR_EPIBTX_HINDRANCE_TIEBREAK=0,1
```

Результаты (dense, EPIBTX, finished_total off vs on):

| group  | off  | on   | Δ       |
|--------|-----:|-----:|--------:|
| maze   |11633 |1532  | −86.83% |
| tunnel |4765  |1317  | −72.36% |
| rand   |58674 |37270 | −36.48% |
| simple |1031  |645   | −37.44% |
| room   |19886 |14165 | −28.77% |
| **GRAND** |95989|54929| **−42.78%** |

**Вердикт iter2: ТОЖЕ СИЛЬНЫЙ НЕГАТИВ (−29..−87%).** Причина глубже, чем «аддитив травит score»:
даже как чистый порядок-tiebreak (score нетронут) hindrance губителен. endpoint_HM-ничьих МНОГО
(в отличие от smart_dist, который уникален благодаря −desired/gait), и среди них hindrance
СТАБИЛЬНО выбирает МЕНЕЕ продуктивный op (тот, чья первая клетка НЕ направлена в чью-то цель =
WAIT / вбок / назад). В коридорах maze/tunnel единственный продуктивный ход почти всегда
«направлен в цель соседа» (цели за узким горлышком) → hindrance его задвигает → gridlock (−87%).

### ИТОГ задачи 43: ОБЕ формы hindrance = катастрофический негатив. ОСЬ ЗАКРЫТА.

Корень: hindrance-preference статьи 2505.12623 («избегай ходов, ведущих к целям соседей»)
работает в one-shot/low-density PIBT, но АНТИ-throughput в плотном lifelong EPIBTX — там
продуктивный прогресс НЕОБХОДИМО идёт в общее goal-пространство, и наказание за это = паралич.
Тот же класс, что EPIBTX4 (candidate-order, PR #24) и consider-gate. **fulfill НЕ гоняли** —
dense-сигнал (обе формы, все группы, монотонно) однозначен, лишний бюджет не тратим.
Вычёркиваем из поиска: любые preference/objective-штрафы за «движение к чужим целям».
Оба knob'а (hindrance_lambda, hindrance_tiebreak) — default-off, reversible, оставлены.
Дефолт flagship байт-в-байт (флаги off).

---

## 2026-07-09 — Задача 44: Regret-order LNS-repair (branch B), iter1

**Источник:** MAPF-LNS reevaluation 2407.09451 (replan-порядок = «opportunity»); PIBT preference
2505.12623 (Algorithm 3 regret). **Branch B** (дешёвая): regret-порядок re-insert набора в
MT-ALNS repair (`run_set_chain`), вместо произвольного natural-order на variant v=0.

**Изменение / флаг:** `LORR_PEPIBTX_LNS_REGRET_ORDER` (bool, default off, getenv static-local как
alns_orders). В `run_set_chain` при v==0 сорт `set_order` по УБЫВАНИЮ regret(r) =
smart_dist(2-й лучший op) − smart_dist(лучший op) ≥ 0. v>0 остаются random shuffle, best-of-V
коммитится → замена v=0 бюджет-нейтральна. Файл: `pepibtx_lns2.cpp` (helper lns_regret_order +
run_set_chain), `benchmark.py` (token regord). Затрагивает ТОЛЬКО MT ALNS-путь (PEPIBTX_LNS
solve_mt); EPIBTX_LNS single-thread solve() и dense p64t1 не задеты (default-off и путь не тот).

**Команда:**
```
./scripts/run_remote.sh --scenario fulfill-A fulfill-B --planners PEPIBTX_LNS \
    --parallel 4 --threads 16 --steps 10000 --build-jobs 64 \
    --env-sweep LORR_PEPIBTX_LNS_REGRET_ORDER=0,1
```
(NB: `--scenario fulfill` НЕ группа — нужны явные `fulfill-A fulfill-B`.)

**Результаты (fulfill, PEPIBTX_LNS MT, 10k, p4×t16, finished; steps подтверждён 10000):**

| scenario  | off (regord=0) | on (regord=1) | Δ |
|-----------|---:|---:|---:|
| fulfill-A | **25838** | 25784 | −0.21% |
| fulfill-B | 35742 | **35793** | +0.14% |

**Вердикт: WITHIN-NOISE НЕЙТРАЛ** (±0.2%, разнознаково, на порядок ниже ~1-3% fulfill-шума).
ПРИЧИНА: `run_set_chain` УЖЕ делает best-of-3 случайных порядков → на крохотном наборе (cap 6)
случайный поиск покрывает order-пространство, детерминированный regret-order избыточен. Branch A
(regret-learning, m× build) НЕ гоню — task-флагнутый риск кражи бюджета на fulfill + нет плюса от
B, чтобы оправдать. Дефолт off, knob оставлен reversible.

---

## 2026-07-09 — Задача 45: RandomWalkProb destroy-seed, iter1

**Источник:** MAPF-LNS reevaluation 2407.09451 (RandomWalkProb = лучшая rule-based destroy:
Pr(seed)∝delay, без tracking-set). Реализована ЯДРО-часть (prob-seed); path-walk neighborhood
НЕ реализован (baseline-note: stuck-оператор wrote≈0 = dead; prob-seed — «genuinely different lever»).

**Изменение / флаг:** `LORR_PEPIBTX_LNS_RANDWALK` (bool, default off). В `rebuild_alns_candidates`
вместо детерминированного top-K по weighted_gap — вес-семплирование Pr∝weighted_gap
(Efraimidis-Spirakis без повторов: key=log(u)/w, top-K по key). Static-local RNG (rebuild под
mutex). Файл: `pepibtx_lns2.cpp`, `benchmark.py` (token rwalk). Затрагивает MT ALNS-путь.

**Команда:** `--scenario fulfill-A fulfill-B --planners PEPIBTX_LNS --parallel 4 --threads 16 --steps 10000 --env-sweep LORR_PEPIBTX_LNS_RANDWALK=0,1`

**Результаты (fulfill, PEPIBTX_LNS MT, 10k, p4×t16, finished; steps=10000):**

| scenario  | off | on | Δ |
|-----------|---:|---:|---:|
| fulfill-A | **26042** | 25976 | −0.25% |
| fulfill-B | 35824 | **35913** | +0.25% |

**Вердикт: WITHIN-NOISE НЕЙТРАЛ** (±0.25%, разнознаково). ПРИЧИНА: candidate-пул уже
отфильтрован по gap>0 и top-K по weighted_gap; вероятностная пере-раскладка того же пула
throughput не двигает (как regret-order 44; baseline-note: selection near-ceiling). Path-walk
neighborhood не реализован (stuck-dead prior + prob-seed нейтрал → EV низок). Дефолт off, knob оставлен.

### ИТОГ paper-batch (43-45): hindrance НЕГАТИВ, regret-order/RandomWalkProb НЕЙТРАЛ.

Подтверждает Step-1 meta-вывод: чистые quality/selection-рычаги ALNS у потолка throughput.
Пивот на ЭФФЕКТИВНОСТЬ (task 29 LNS-плато: noop_share≈0.998 → skip-on-best/wake-queue).
Task 46 (adaptive-size) депри: наш set_cap-свип (baseline-note) уже показал размер = не рычаг.
Task 41 depth=4 (+2.8% dense) — ЗАПРЕЩЁН инструкцией (не менять epibt_depth).

---

## 2026-07-09 — Задача 29: LNS-02 skip-on-best (LNS-плато efficiency), iter1

**Диагноз (task 29):** MT-LNS `commit_noop_share≈0.998` — почти все коммиты пустые. Гипотеза
LNS-02: значимая доля picks попадает на агентов уже на robot_desires[r][0] → chain = гарантир.
no-op; O(1) relaxed-чек ДО claim экономит бюджет.

**Изменение / флаги (оба default off, reversible):**
- MT: `LORR_PEPIBTX_LNS_SKIP_ON_BEST` — в `worker_loop_mt` skip single-agent-итерации если
  shared_desires_[r]==robot_desires[r][0] (cluster-итерации не скипаем). `pepibtx_lns2.cpp`.
- single-thread: `LORR_EPIBTX_LNS_SKIP_ON_BEST` — в `EPIBTX_LNS::solve()` sweep skip try_build(r)
  если desires[r]==robot_desires[r][0]. `epibtx_lns.cpp`.

**MT результат (fulfill, PEPIBTX_LNS, 10k, p4×t16):**

| scenario  | off | on | Δ | noop_share off→on |
|-----------|---:|---:|---:|---:|
| fulfill-A | 25877 | **26146** | +1.04% | 0.98412 → 0.98456 |
| fulfill-B | **35956** | 35871 | −0.24% | 0.99754 → 0.99746 |

**Вердикт MT: WITHIN-NOISE НЕЙТРАЛ.** Ключевое: `commit_noop_share` НЕ сдвинулся (флэт до 4-го
знака) → механизм ИНЕРТЕН: noop'ы НЕ от on-best picks (селектор уже фильтрует gap>0; random-
fallback on-best — малая доля). fulfill-A +1.04% в пределах between-run полосы (off по прогонам
25838/26042/25877; on=26146 = +0.4% над макс off). Дефолт off.

**single-thread результат (dense, EPIBTX_LNS, 10k, p64×t1, finished_total по группам):**

| group  | off | on | Δ |
|--------|---:|---:|---:|
| maze   | 12896 | **13478** | +4.51% |
| tunnel | 5392 | **5465** | +1.35% |
| room   | 18748 | **18818** | +0.37% |
| simple | 1186 | **1190** | +0.34% |
| rand   | **75753** | 74902 | −1.12% |
| **GRAND** | **113975** | 113853 | −0.11% |

**Вердикт single-thread: WITHIN-NOISE НЕЙТРАЛ (grand −0.11%).** Тенденция map-split (структурные
maze/tunnel + / открытый rand −), НО maze-группа шумит ~9% between-run (flag-off baseline
EPIBTX_LNS: 14031 в hindrance-прогоне vs 12896 здесь — тот же планер!) → maze +4.51% НЕ надёжен.
rand −1.12% в пределах ~2.5% rand-шума. Скипается гарантированный no-op (безопасно), но throughput
не двигает — свипов и так хватает на сходимость в бюджете.

### ИТОГ задачи 29 (skip-on-best, оба пути): WITHIN-NOISE НЕЙТРАЛ.
MT: noop_share флэт (механизм инертен — noop'ы не от on-best). single-thread: grand −0.11%,
map-split в пределах шума. Оба флага default-off, reversible. Подтверждает: LNS-efficiency
микро-рычаги не двигают near-ceiling throughput (как selection 44/45). Дефолт off.

---

## 2026-07-09 — Zero-code проба: solve_passes (construction depth) на fulfill

Гипотеза: construction (serial multipass под st_construct — реальный флагман-путь) недосходится
на fulfill → больше passes = лучше план. Zero-code свип существующего LORR_EPIBTX_SOLVE_PASSES.

**Результат (fulfill, PEPIBTX_LNS MT, 10k, p4×t16; steps=10000):**

| scenario  | passes=4 | passes=8 | Δ |
|-----------|---:|---:|---:|
| fulfill-A | **25804** | 25769 | −0.14% |
| fulfill-B | 35845 | **35937** | +0.26% |

**Вердикт: WITHIN-NOISE НЕЙТРАЛ.** Construction сходится/budget-bound на fulfill — 4 хватает.

## ★ КОНСОЛИДАЦИЯ кампании (paper-ideas + efficiency, 2026-07-08/09)

| # | Идея | Путь | Вердикт |
|---|---|---|---|
| 43 | hindrance-preference (additive + tiebreak) | smart_dist / sort | **НЕГАТИВ −25..−87%** |
| 44 | regret-order LNS-repair | run_set_chain (MT) | нейтрал ±0.2% |
| 45 | RandomWalkProb destroy-seed | rebuild_alns_candidates (MT) | нейтрал ±0.25% |
| 29 | skip-on-best (LNS-02) | worker_loop_mt + solve() sweep | нейтрал (noop флэт) |
| — | solve_passes (construction depth) | solve_multipass | нейтрал ±0.2% |

**Мета-вывод (подтверждает Step-1 baseline-note 4 независимыми экспериментами):** ALNS
selection/repair/efficiency + construction-depth = у ПОТОЛКА throughput на fulfill (near-
converged / navigation-limited, не planner-search-limited). Единственный класс, что ЛОМАЕТ =
preference-штрафы за движение к чужим целям (hindrance, −catastrophic). Реальный headroom:
depth=4 (+2.8% dense, ЗАПРЕЩЁН инструкцией) / orz corridor-admission (архитектурно, task 37) /
per-tick planner (depth4-зависим, execution-track). Пивот: проба existing skip-on-best на ORZ
(где MT-LNS патологичен: claim_busy 92%, noop 0.99) — cheap-тест на реальном дефиците.

---

## 2026-07-09 — skip-on-best на ORZ (реальный дефицит): подтверждение task 37

Проба existing `LORR_PEPIBTX_LNS_SKIP_ON_BEST` на orz (где MT-LNS патологичен). Команда:
`--scenario orz --parallel 1 --threads 16 --steps 10000 --env-sweep LORR_PEPIBTX_LNS_SKIP_ON_BEST=0,1`.

| skipbest | finished | noop_share | errors |
|---|---:|---:|---:|
| 0 | 8468 | 0.9911 | 546480 |
| 1 | 8473 | 0.9930 | 566134 |

**Δ=+0.06% (dead нейтрал), noop_share не сдвинулся.** ПОДТВЕРЖДАЕТ task 37: orz-коллапс =
коридорный gridlock в конструкции/координации, НЕ LNS-search проблема → cheap LNS-твики бесполезны.
Нужен ADMISSION (metering «КОГДА входить»), reroute измеренно вреден (−61%). Следующий ход:
queue-metering admission (structured-map lever, тест на dense — tunnel/maze = дешёвый orz-proxy).

---

## 2026-07-09 — Задача 37/30: ADMISSION queue-metering (corridor «КОГДА входить»), iter1

**Идея (task 37):** orz-коллапс = коридорный gridlock; рычаг «КОГДА входить» (metering), НЕ «КУДА»
(reroute −61%). Флаг `LORR_EPIBTX_ADMISSION_LAMBDA` (+thr=3, window=8; default off). Для FORWARD-op
в 1-широком коридоре (оба перпендикуляра — стены) штраф dist += λ·(queue−thr+1), если впереди
сплошная очередь занятых >= thr → агент предпочитает WAIT/поворот. Коридор-гейт авто-исключает
открытый rand. `epibtx_score.cpp` (get_smart_dist_IMPL) → доходит и до MT-флагмана.

**dense EPIBTX λ-свип (10k, p64×t1, finished_total, corridor-proxy = tunnel):**

| group  | λ=0 | λ=2 | λ=5 |
|--------|---:|---:|---:|
| tunnel | 4736 | 4786 (+1.1%) | **4835 (+2.1%)** ← МОНОТОННО ↑ |
| rand   | 57969 | 58376 | 58405 (+0.8%) |
| room   | 20225 | 19945 | 20246 (+0.1%) |
| simple | 1050 | 1045 | 1051 |
| maze   | 11907 | 11748 | 11681 (−1.9%) |
| **GRAND** | 95887 | 95900 | 96218 (+0.35%) |

**Вердикт dense: ПЕРВЫЙ КОГЕРЕНТНЫЙ + СИГНАЛ кампании.** tunnel (чистый коридор = orz-proxy) растёт
МОНОТОННО с λ (+2.1%) — ровно как предсказывает task 37 (metering у входа коридора). maze −1.9%
(коридоры+развязки, metering держит на развязках), rand +0.8% (гейт почти исключает). Grand-нейтрал,
но mechanism-consistent. → escalate на ORZ (глубокие коридоры, реальный дефицит). (orz-результат ниже)

**orz λ-свип (PEPIBTX_LNS MT, 10k, p1×t16, finished):**

| λ | finished | Δ vs λ=0 | noop_share | errors |
|---|---:|---:|---:|---:|
| 0 | 8513 | — | 0.9935 | 561215 |
| 5 | 8507 | −0.07% | 0.9942 | 552328 |
| 10 | 8469 | −0.52% | 0.9934 | 557781 |

**Вердикт ADMISSION: НЕЙТРАЛ на orz (реальный дефицит).** λ=0/5/10 в пределах 0.5% (плотно
кластеризованы → λ genuinely не двигает orz). dense-tunnel +2.1% НЕ перенёсся. КОРНЕВАЯ ПРИЧИНА:
статический occupancy-снапшот (pos_to_robot_) НЕ различает ДВИЖУЩИЙСЯ конвой от ЗАСТРЯВШЕГО
затора → metering держит агентов и там, где коридор реально течёт → gridlock не разрывается.
Task 37 прав: нужна FLOW-AWARE admission (temporal/directional info), не просто occupancy. Флаг
default-off, reversible. tunnel-сигнал был ниже-шумовой false-positive (offset maze −1.9%, grand-нейтрал).

### ИТОГ orz/admission (task 37/30): occupancy-metering недостаточен. Нужен flow-aware (архитектурно).

---

## 2026-07-09 — ADMISSION iter2: flow-aware stuck-gate + IDENTICAL-BASELINE контроль

Гипотеза: occupancy-metering не различает конвой/затор → добавить flow-гейт `LORR_EPIBTX_ADMISSION_STUCK_THR`
(доля field-max MovementHeatmap): штрафовать только СТОЯЧИЕ очереди. Свип с 3-мя λ=0 baseline'ами
как КОНТРОЛЬ шума (λ=0 → admission off → 3 идентичных конфига).

**dense EPIBTX (10k, p64×t1, finished_total; L=adml, S=admstk):**

| group  | L0_S0 | L0_S0.3 | L0_S0.6 | L5_S0 | L5_S0.3 | L5_S0.6 |
|--------|---:|---:|---:|---:|---:|---:|
| tunnel | 4754 | **4843** | 4781 | 4836 | 4838 | 4793 |
| GRAND  | 95595 | 96139 | 95031 | 95628 | 95149 | 95191 |

**★ РЕШАЮЩИЙ КОНТРОЛЬ: три ИДЕНТИЧНЫХ λ=0 baseline'а (admission OFF) сами разошлись tunnel
4754→4843 (+1.87%), grand ±1.2%.** → tunnel «+2.1%» из iter1 = ЧИСТЫЙ RUN-TO-RUN ШУМ (L0_S0.3
дал tunnel +1.87% при НУЛЕВОМ admission!). L5 (+1.72%) внутри шумовой полосы идентичных baseline'ов.

**Вердикт ADMISSION (окончательный): WITHIN-NOISE НЕЙТРАЛ.** И occupancy, и flow-aware (stuck-gate)
формы — шум. tunnel-сигнал был false-positive малых карт. Урок: для малых карт ОБЯЗАТЕЛЕН
identical-baseline контроль (async-шум ±1.9% на tunnel маскирует «эффекты» до 2%). Все admission-
knob'ы default-off, reversible. ОСЬ ЗАКРЫТА.

## ★★ ФИНАЛ КАМПАНИИ (2026-07-08/09): планер-семейство EPIBTX у ПОТОЛКА

7 экспериментов, все reversible/default-off, flagship байт-в-байт:
- 43 hindrance (add + tiebreak): **НЕГАТИВ −25..−87%** (штраф движению к чужим целям = анти-throughput).
- 44 regret-order repair: нейтрал (best-of-random уже покрывает).
- 45 RandomWalkProb seed: нейтрал (пул уже gap-focused).
- 29 skip-on-best (MT+ST): нейтрал (noop не от on-best; noop_share флэт).
- solve_passes construction: нейтрал (сходится/budget-bound).
- 37/30 admission occupancy: нейтрал orz + tunnel-шум.
- 37/30 admission flow-aware: нейтрал (identical-baseline вскрыл tunnel false-positive).

Единственный realrow headroom (по данным): depth=4 (+2.8% dense, **ЗАПРЕЩЁН** инструкцией) /
orz flow-aware admission (heatmap-gate тоже нейтрал → нужна temporal-directional координация,
архитектурно) / per-tick (depth4-зависим). Micro-levers ALNS/objective НЕ двигают near-ceiling
throughput — подтверждено 7 независимыми экспериментами + Step-1 baseline-note.

---

## 2026-07-09 — Диагностика: net-эффект MT-LNS-фазы на orz (zero-code)

Проверка гипотезы task 37 «LNS = проблема orz» чистым paired-сравнением (одна MT-конструкция ±LNS):

| planner | orz finished | errors | wall |
|---|---:|---:|---:|
| PEPIBTX (construct-only) | 8176 | 443492 | 491s |
| PEPIBTX_LNS (+MT-LNS) | **8516** | 538458 | 1193s |

**LNS-фаза даёт +4.16% на orz** (не вредит!). ⇒ LNS НЕ причина orz-дефицита. Дефицит task 37
(PEPIBTX_LNS STEP 5681 < EPIBTX STEP 6140) — стейл/STEP-flagship-config-специфичен (DHM/GG-оверрайды),
не про LNS-фазу как таковую. Нет free-win «выключить LNS на orz». (LNS больше errors но больше
finished — агрессивнее толкает агентов.) Ось «LNS-фаза вредит orz» ЗАКРЫТА.

---

## 2026-07-09 — Задача 33: PriorityField turners-only (CORE-11), iter1

**Идея:** boost перекрёстка (proven +12.8% fulfill-A) ТОЛЬКО агентам, которым нужен ПОВОРОТ
(forward НЕ уменьшает HM) — прямопроходящий «паровоз» арбитража не требует. Флаг
`LORR_EPIBTX_PRIORITY_FIELD_TURNERS_ONLY` (default off). turner-маска по HM текущего тика
(get_to_node FORWARD), опциональный param в agent_priority().apply.

**fulfill A/B (PEPIBTX_LNS MT, PROGRAM field, 10k, p4×t16, finished; steps=10000):**

| scenario | off (все) | on (turners) | Δ |
|---|---:|---:|---:|
| fulfill-A | **25942** | 23962 | **−7.63%** |
| fulfill-B | **35754** | 35561 | −0.54% |

**Вердикт: НЕГАТИВ (fulfill-A −7.63%).** Убирание boost'а у ПРЯМОПРОХОДЯЩИХ агентов на
перекрёстке РЕГРЕССИРУЕТ. ⇒ straight-through convoy ТОЖЕ нуждается в priority (иначе turner его
подрезает / он не выигрывает захват ресурса). ПОДТВЕРЖДАЕТ near-optimal текущий дизайн (boost ВСЕМ
на перекрёстке > turners-only). PriorityField-ось near-exhausted (как next-wp/EMA/decay-варианты
в project_agent_priority_field). Флаг default-off, reversible.

---

## 2026-07-09 — Задача 28: топологическая per-node f_edge маска (junction/open), iter1

**Идея:** f_edge global 51 (drop перп-въезд в A = +13% малые / +2.8% fulfill) — крупнейший рычаг.
Гипотеза task 28: junction-клеткам (>=3 свободных ортогональных соседей) ВЕРНУТЬ перп-защиту
(mask 63) против crossing-коллизий, сохранив parallel-flow (51) в открытых. Флаг
`LORR_EPIBTX_F_EDGE_MASK_JUNCTION` (default 51 = open → байт-в-байт), per-node в Graph::forward_edges.

**dense (10k, p64×t1, finished_total, junction 51=baseline vs 63):**

| group | EPIBTX Δ | EPIBTX_LNS Δ |
|---|---:|---:|
| rand | **−13.66%** | **−12.84%** |
| maze | +0.53% | −11.89% |
| room | −0.59% | −0.06% |
| simple | −2.39% | −2.09% |
| tunnel | −0.13% | −1.62% |
| **GRAND** | **−8.34%** | **−10.01%** |

**Вердикт: НЕГАТИВ.** ФЛАВ: на ОТКРЫТЫХ картах (rand — где живёт +13% рычага) ПОЧТИ КАЖДАЯ клетка
имеет >=3 соседей → «junction»-класс поглощает всю карту → junction=63 = глобальный mask 63 на rand
→ −13% (известная регрессия «63 хуже 51»). И на maze junction=63 бьёт LNS-флагман −12% → junction'ы
ТОЖЕ хотят relaxed 51 (interleaving flow на перекрёстке нуждается в нём). **Global 51 = ОПТИМУМ,
топологический split мёртв.** «≥3 соседей» ≠ junction на открытых картах. Флаг default-off (junction=51),
reversible. Подтверждает: reservation-рычаг у пика.

---

## 2026-07-09 — ★ f_edge асимметрия: mask 15 (drop B-exit) > 51 (drop A-entry) — ПЕРВЫЙ + СИГНАЛ

Zero-code свип `LORR_EPIBTX_F_EDGE_MASK` {15, 51, 63} на dense EPIBTX. 51=дефолт (drop A-entry перп 2,3),
15=drop B-exit перп (4,5), 63=all.

| group | m15 | m51 | m63 | 15 vs 51 |
|---|---:|---:|---:|---:|
| maze | 12995 | 11784 | 12621 | **+10.3%** |
| tunnel | 4961 | 4759 | 4844 | +4.2% |
| room | 20563 | 20048 | 20317 | +2.6% |
| rand | 58381 | 57723 | 57507 | +1.1% |
| simple | 1059 | 1050 | 1024 | +0.9% |
| **GRAND** | **97959** | 95364 | 96313 | **+2.72%** |

**mask 15 бьёт дефолт 51 на +2.72% grand, КОНСИСТЕНТНО по ВСЕМ группам (15 > 63 > 51 монотонно).**
Консистентность-по-всем-группам → менее вероятно шум, чем одиночный сигнал. НО maze +10.3% может
быть раздут ~9% maze-шумом. Асимметрия перп-выбора: drop B-exit (15) лучше drop A-entry (51).
Противоречит memory (51 был выбран дефолтом) → верифицирую: confirm-прогон {51,15} на EPIBTX+
EPIBTX_LNS (flagship) + between-run noise на 51. Если держится — реальный сабмит-кандидат (сменить
default 51→15), затем валидация fulfill/orz/iron. (confirm-результат ниже)

### confirm-прогон {51,15} EPIBTX+EPIBTX_LNS (2-й прогон)

| group | EPIBTX Δ(15 vs 51) | EPIBTX_LNS Δ(15 vs 51) |
|---|---:|---:|
| tunnel | +4.25% | **+9.71%** |
| room | −1.85% | +3.59% |
| simple | +0.96% | +3.57% |
| maze | +2.98% | +1.92% |
| rand | +0.57% | +0.82% |
| **GRAND** | **+0.55%** | **+1.86%** |

Between-run noise EPIBTX-51: 96270 vs прошлый 95364 = +0.95%. Первый прогон +2.72% был раздут
шумом maze(+10.3%→+3%)/room(+2.6%→−1.85%). **EPIBTX base +0.55% ≈ нейтрал (в шуме). EPIBTX_LNS
(ФЛАГМАН) +1.86%, ПОЛОЖИТЕЛЕН ВО ВСЕХ 5 ГРУППАХ (5/5 → маловероятно случайно) → реальный, но
скромный выигрыш флагмана.** tunnel консистентно топ (+4.2%/+9.7%). mask 15 = drop B-exit перп
(против drop A-entry в дефолтном 51). РЕШАЮЩИЙ тест — fulfill (главный scorer): держится ли там.

### ★ РЕШАЮЩИЙ fulfill-тест: mask 15 ТАНКАЕТ fulfill (−21% / −5%)

| scenario | mask 51 | mask 15 | Δ |
|---|---:|---:|---:|
| fulfill-A | **25952** | 20526 | **−20.9%** |
| fulfill-B | **35724** | 33920 | −5.05% |

mask 15 (drop B-exit перп) на ОТКРЫТОМ warehouse удваивает коллизии (planner errors 1.67M→3.01M,
wait ↑) → −21% fulfill-A. **ВЕРДИКТ: mask 15 = dense-ONLY (+1.86% LNS малые), КАТАСТРОФА на fulfill
(главный scorer). НЕ shippable глобально; map-gate reservation ЗАПРЕЩЁН (no-hybrid-by-map-type).**
Дефолт 51 ПОДТВЕРЖДЁН как правильный глобальный компромисс (он и был затюнен не танкать fulfill).
«Первый сигнал» +2.72% — dense-локальный, не переносится на fulfill. Ось f_edge асимметрии ЗАКРЫТА.

## ★★ ФИНАЛ (обновлён): 11 экспериментов, планер near-optimal подтверждён исчерпывающе.
Даже единственный dense-положительный (mask 15) ТАНКАЕТ fulfill −21% → 51 = верный глобальный дефолт.
Реальный headroom только: depth=4 (запрещён) / orz directional-flow (архитектурно). Все knob'и default-off.

### ★ 3-й прогон (map-gated dense=15, EPIBTX_LNS) ВСКРЫЛ: f_edge 15 dense-выигрыш = ШУМ

Реализован map-gate `LORR_EPIBTX_F_EDGE_MASK_DENSE` (mask на {SIMPLE,ROOM,MAZE,RANDOM}). Валидация
dense EPIBTX_LNS (dense=51 vs dense=15):

| group | dense51 | dense15 | Δ | (confirm-прогон 2 Δ) |
|---|---:|---:|---:|---:|
| maze | 13397 | 13040 | **−2.66%** | (+1.92%) |
| tunnel | 5473 | 5422 | **−0.93%** | (+9.71%) |
| room | 18722 | 18992 | +1.44% | (+3.59%) |
| rand | 75714 | 75681 | −0.04% | (+0.82%) |
| simple | 1202 | 1201 | −0.08% | (+3.57%) |
| **GRAND** | 114508 | 114336 | **−0.15%** | (+1.86%) |

**Прогон 2 (+1.86%, 5/5+) vs прогон 3 (−0.15%) РАСХОДЯТСЯ на ~2% на ИДЕНТИЧНОМ смысле (dense maps
→ mask 15 в обоих) → эффект ВНУТРИ between-run шума.** «5/5 положительных» в прогоне 2 = удачный
шумовой draw на высоко-вариативных малых картах (maze ~9%, tunnel ~1.8% между прогонами). Multi-run
дисциплина ПОЙМАЛА near-miss false-positive (чуть не зашипили шум). **ВЕРДИКТ: f_edge mask 15 = НЕ
выигрыш (dense = шум, fulfill = −21% катастрофа). Дефолт 51 = оптимум, подтверждён окончательно.**
map-gate knob оставлен default-off (byte-identical), документирован как noise-сигнал. Ось ЗАКРЫТА.

## ★★★ ФИНАЛ (окончательный): 12 экспериментов, НИ ОДНОГО надёжного выигрыша планера.
Планер EPIBTX у сильного локального оптимума. Все reversible objective/LNS/reservation/admission-
рычаги = нейтрал/негатив/шум. Даже самый заманчивый (f_edge 15) оказался малокартным шумом (3-run
проверка). Реальный headroom ТОЛЬКО: depth=4 (ЗАПРЕЩЁН инструкцией, +2.8% готовый) / orz
directional-flow (архитектурно, occupancy+heatmap admission нейтральны). Урок кампании: малые карты
шумят ±2-9% → ОБЯЗАТЕЛЬНА 3-run/identical-baseline проверка перед выводом о «сигнале».

---

## 2026-07-09 — Zero-code: robot_power_exponent {2,3,4} dense EPIBTX (13-й эксперимент)

| group | e2 | e3(деф) | e4 |
|---|---:|---:|---:|
| maze | 12408 | **11334** | 12571 |
| rand | 57832 | **58060** | 57702 |
| tunnel | 4739 | **4882** | 4812 |
| GRAND | 96213 | 95344 | 96314 |

Grand e2/e4 «+0.9-1.0%» над e3 — но e3 ЛУЧШИЙ на rand+tunnel, худший на maze (низкий maze-e3 draw =
~9% maze-шум). Mixed по группам → **within-noise нейтрал**. Дефолт 3 ок. Тот же малокартный-шум урок.

## ★★★★ ОКОНЧАТЕЛЬНЫЙ ФИНАЛ: 13 экспериментов, планер EPIBTX near-optimal, надёжного выигрыша НЕТ.
Исчерпаны reversible-рычаги: objective (hindrance neg, admission нейтр, obj_* shipped), LNS (regret/
randwalk/skip-on-best нейтр), reservation (f_edge 51 оптимум, топология neg, mask-15 = шум), construction
(solve_passes нейтр), selection (нейтр), power-exponent (нейтр). Every «сигнал» на малых картах = шум
(±2-9%; 3-run/identical-baseline проверки его вскрывали). Реальный headroom ТОЛЬКО вне reversible-планер-
рычагов: **depth=4 (+2.8%, ЗАПРЕЩЁН)** / **orz directional-flow (архитектурно; occupancy+heatmap admission
нейтр — нужна temporal-directional координация, lane-GG task 38)**. Все добавленные knob'и default-off,
flagship байт-в-байт. Кампания = исчерпывающее подтверждение near-optimal + методология (multi-run обязателен).

---

## 2026-07-09 — alns_orders {3,5} fulfill (14-й эксперимент) — БОРДЕРЛАЙН, confirm идёт

`LORR_PEPIBTX_ALNS_ORDERS` (число вариантов порядка вставки в run_set_chain MT-repair, default 3).

| scenario | orders3 | orders5 | Δ |
|---|---:|---:|---:|
| fulfill-A | 26035 | **26381** | +1.33% |
| fulfill-B | 35798 | 35914 | +0.32% |

orders5 fulfill-A=26381 ПРЕВЫШАЕТ весь campaign-baseline диапазон fulfill-A (макс ~26146) → возможно
реальный малый win (больше repair-вариантов = лучше repair), но B слабый (+0.32%). Confirm-прогон
(2-й) решает — дисциплина multi-run (поймала f_edge 15). (результат ниже)

### confirm (run 2): alns_orders=5 fulfill-A +0.46% (run1 outlier 26381 НЕ воспроизвёлся → шум)

| scenario | orders3 | orders5 | Δ | (run1 Δ) |
|---|---:|---:|---:|---:|
| fulfill-A | 25838 | 25956 | +0.46% | (+1.33%) |
| fulfill-B | 35851 | 35907 | +0.16% | (+0.32%) |

2-run avg fulfill-A ~+0.9% (но run1 orders5=26381 outlier не воспроизвёлся, run2=25956 в baseline-
диапазоне) → **within-noise нейтрал**. Multi-run снова поймал шумовой near-positive. Дефолт 3 ок.

## ★★★★★ КАМПАНИЯ ЗАВЕРШЕНА (исчерпывающе): планер EPIBTX near-optimal, надёжного выигрыша НЕТ.
~15 прогонов / 14 гипотез (paper 43-46, efficiency 29, reservation 28/f_edge, admission 37/30,
construction solve_passes, selection, power-exp, alns_orders). Все reversible-рычаги нейтрал/негатив/шум.
Каждый заманчивый сигнал (f_edge 15 +1.86%, alns_orders 5 +1.33%) РАСТВОРИЛСЯ под multi-run проверкой.
Единственный >2%-headroom вне reversible-рычагов: depth=4 (ЗАПРЕЩЁН) / orz-directional-flow (архитектурно;
orz уже улучшен 5681→8513 прошлой работой). ГЛАВНЫЙ МЕТОДОЛОГИЧЕСКИЙ УРОК: малые карты ±2-9% / fulfill
1-run 1-3% → ОБЯЗАТЕЛЕН 2-3-run/identical-baseline контроль; одиночный «сигнал» на этих картах = скорее шум.

---

## 2026-07-09 — alns_set_cap {4,6,8} fulfill (15-я гипотеза) — дефолт 6 ОПТИМУМ

| scenario | cap4 | cap6(деф) | cap8 |
|---|---:|---:|---:|
| fulfill-A | 25820 (−1.85%) | **26306** | 25921 (−1.46%) |
| fulfill-B | 35812 | 35720 | 35670 |

Дефолт cap=6 ЛУЧШИЙ на fulfill-A (и 4, и 8 хуже) → размер neighborhood у оптимума (подтверждает
baseline-note «12 нейтрал»). Ещё одно подтверждение: планер у near-optimal, дефолты затюнены.

## ═══ КАМПАНИЯ ОКОНЧЕНА: 16 прогонов / 15 гипотез, планер EPIBTX ИСЧЕРПЫВАЮЩЕ near-optimal ═══
Каждый reversible-рычаг: нейтрал / негатив / шум / подтверждает-дефолт-оптимум. Каждый заманчивый
сигнал растворился под multi-run. Дефолты (f_edge 51, set_cap 6, orders 3, power-exp 3, PriorityField
all-boost) подтверждены оптимумами. Реальный headroom ТОЛЬКО вне reversible-планер-рычагов: depth=4
(запрещён) / orz-directional (архитектурно). Итог для юзера — MORNING_SUMMARY_2026-07-09.md.

---

## 2026-07-09 — early_hit_bonus {0,0.5,1.0} dense EPIBTX (16-я гипотеза) — шум

GRAND: 0=96141, 0.5=96577(+0.45%), 1.0=95303(−0.87%). «+0.45%» при 0.5 = maze +6.7% draw (в ~9%
maze-шуме), при этом room/simple негатив; 1.0 = maze −3.5%. Нет консистентности → within-noise нейтрал.
Default 0 ок. 17 прогонов / 16 гипотез — планер EPIBTX подтверждён near-optimal исчерпывающе.

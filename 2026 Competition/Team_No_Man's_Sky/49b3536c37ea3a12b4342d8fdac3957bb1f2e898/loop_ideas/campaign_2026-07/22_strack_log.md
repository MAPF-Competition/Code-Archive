# Task 22 — S-track package testing log (campaign 2026-07)

Frame: `--planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE`.
Anchor (eval #14): fulfill-A 8370 / orz 2825. Main metric `finished` = numTaskFinished.

## Pre-run code verification (2026-07-02)

- Все 5 env-имён рычагов подтверждены в `config.cpp:477-492`.
- Открытый вопрос §9.2 ресёрча ЗАКРЫТ по коду: `use_straple_scheduler(env)`
  (shared_env_bridge.cpp:939) вызывает `ensure_test_type_initialized` →
  `apply_test_config_overrides` (:903) — профиль ЖИВ на S-track сборке, т.к.
  scheduler ≠ DEFAULT инициализирует test_type (planner DEFAULT выходит раньше, :927).
- Таблица профиля (config.hpp:1954): fulfill-A/B → sync+off+sw1, fulfill-C → sync+off+sw2,
  iron → sync+off, orz/bos/rand/room/maze/simple/tunnel → BG+reassign.
- No-op guards: `build_sched_cong_field` при weight≤0 очищает поле (:490),
  `greedy_zone_penalty`/`stamp_route_zones` no-op при пустом greedy_zone_load (:536, :555),
  zone_active гейт (:805), assign_budget через active_fraction (:391).
- Деталь: `stamp_route_zones` скипает from_cell==0||to_cell==0 (клетка 0 не штампуется —
  сентинел «нет позиции», ложный скип для валидной клетки 0 = пренебрежимо).

## Runs

### ⚠️ БАГ ПРОТОКОЛА задачи 22: команды без LORR_PLANNER_MODE=DEFAULT крашат сим

Первый прогон步 (команда шага 0 из task-файла как есть) КРАШНУЛСЯ: fulfill-A
SIGSEGV в `Simulator::record_planned_movements` (сток трейс в
run_*.log:730), ~200 sched-вызовов из 10000 тиков. Причина по коду:

- kDefaults `planner.mode=STEP`; dev-сборка линкует наш `executor_dispatch.cpp`
  (CMakeLists:171), и `Executor::next_command` диспатчит ПО РЕЖИМУ без type-gate
  (executor_dispatch.cpp:4485) → async-worker.
- Worker строит `make_planner(DEFAULT)` → `planners::DefaultPlanner::get_impl`
  возвращает `{}` (planner_dispatch.cpp:1640-1642 — «DEFAULT обрабатывается
  инлайн в plan_paths_impl, наш солвер не запускается») → пустой horizon каждый
  boundary → деградация staged-протокола → SIGSEGV в Simulator.
- Комментарий config.hpp:2083 «S-track: mode=DEFAULT ОБЯЗАТЕЛЕН при
  planner=DEFAULT» ВЕРЕН, но команды в 22_strack_package_testing.md его не
  включают. На eval S-track это не стреляет (stock inc/Executor.h → наш
  executor-код не компилируется, CMakeLists:188-190) — крашит только dev-сборку.

**Фикс: во ВСЕ S-track прогоны добавлен `--env-sweep LORR_PLANNER_MODE=DEFAULT`.**
Пин mode заодно блокирует test_override флип STEP→SYNC_STEP на малых картах
(mode_pinned гейт, shared_env_bridge.cpp:187-190) — «stock всё» на всех 11 картах.
Профиль (strack_profile) при этом ЖИВ: он в той же apply_test_config_overrides,
но управляет scheduler-осями (LORR_TEST_OVERRIDES=0 НЕ ставить — он выключил бы
и профиль).

### Step 0+1 (combined): no-op config + anchor #14 diagnostics
Дата: 2026-07-02. Команда (исправленная):
```
PULL_JSON=0 ./scripts/run_remote.sh --kill-running --scenarios fulfill-A orz \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT --env-sweep LORR_SCHEDULER_MODE=DEFAULT \
    --env-sweep LORR_SCHED_LOG=1 --no-reassign \
    --parallel 2 --threads 16 --build-jobs 64
```
Ожидание: fulfill-A ≈ 8370, orz ≈ 2825 (порядок величины vs eval #14);
в логах mode=GREEDY только на старте, дальше TOPK_HUN.

**Результат (rc=0, оба живы):**

| scen | finished | wall | plan_ms avg | sched calls | GREEDY/TOPK_HUN | free_agents avg | sched solve_ms |
|---|--:|--:|--:|--:|--:|--:|--:|
| fulfill-A | **3761** | 872s | 4096 | 200 | 5/195 | 68.7 | 40.3 |
| orz | **2110** | 1218s | 2864 | 334 | 14/320 | 18.3 | 12.9 |

- **§4 ресёрча подтверждён эмпирически**: greedy-ветка = только старт (mass-assign),
  steady-state = Hungarian на крошечном n (free_agents_avg 19-69). hungarian_share
  0.975/0.958.
- Локальный масштаб ≠ eval: fulfill-A 3761 = 45% от eval #14 (8370), orz 2110 = 75%
  (2825). Порядок величины сошёлся; масштабный фактор (железо/ticks eval) на
  A/B-сравнениях local-vs-local не сказывается. ВСЕ дальнейшие шаги меряются против
  этих локальных якорей.
- Стоковый DEFAULT-планер прожорлив: 4.1s/plan-call на fulfill-A (бюджет 5000ms) —
  201 plan-вызовов за 10k тиков; sim продвигается на ~50 тиков за вызов.
  wait_share 0.73/0.70.
- Ячейки: fulfill-A ~15мин, orz ~20мин (wall) — бюджетировать сипы соответственно.

### Step 2: 2×2 mode×reassign (три команды: fulfill p4×t16 / orz p2×t16 / small p64×t1)
Запущено (a) fulfill-A+fulfill-C 8 ячеек:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenarios fulfill-A fulfill-C \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_MODE=DEFAULT,BACKGROUND \
    --env-sweep LORR_SCHEDULER_REASSIGN=0,1 \
    --parallel 4 --threads 16 --build-jobs 64
```
Ожидание (таблица профиля): fulfill лучший = sync+reassign-off; BG+reassign −14..−26%.

**Результат (a) fulfill — ПРОФИЛЬ ОПРОВЕРГНУТ на текущем коде:**

| mode+reassign | fulfill-A | fulfill-C |
|---|--:|--:|
| sync+off (профиль для fulfill, реплика #14) | 3805 | **166** |
| sync+reassign | 3789 | 1665 |
| BG+off | **886** (−77%, патология) | 172 |
| BG+reassign (kDefaults) | **3904** (лучшая) | **2014** (лучшая, ×12 от sync+off) |

Выводы:
1. **Локально BG+reassign ≥ sync+off на обеих fulfill** — атрибуция «fulfill-регресс
   #35 = mode/reassign» (strack_gap §5) НЕВЕРНА для текущего кода. #35-регрессия была
   кодом эпохи (до фиксов stability_bonus/delta-apply/guard=6 из
   project_background_scheduler_state), что strack_gap сам подозревал
   («часть дельт может быть кодом»).
2. **reassign критичен на fulfill-C** (off → ×10-12 хуже в ОБОИХ mode): fixed-goal
   PIBT с ac=10 без переназначений возит агентов к далёким первым задачам.
3. **BG+off — патология на fulfill-A** (886): BG-воркер без reassign-коррекции
   на 10k агентов — не использовать эту ячейку никогда (профиль её и не выдаёт,
   но iron-строка профиля = sync+off — проверить iron отдельно).
4. Повтор sync+off fulfill-A 3805 vs шаг-1 3761 → +1.2% = within-noise повтор, шум
   fulfill-A локально невелик.
5. Следствие для профиля: split «fulfill → sync+off» вреден локально; профиль в
   текущем виде НЕ несёт +0.19 — его ценность надо переоценить после orz/малых.

### Step 2b: 2×2 на orz (p2×t16, 4 ячейки; DEFAULT-планер orz = 72GB → p2 безопасен на 188GB)

**Результат — mode×reassign ПЛОСКО (всё в шуме):**

| mode+reassign | orz finished |
|---|--:|
| sync+off (профиль #14 реплика) | 2037 |
| sync+reassign | **2114** |
| BG+off | 2094 |
| BG+reassign (kDefaults) | 2042 |

Спред 2037-2114 = **3.8%** ≈ orz between-run шум (1-3%). Обещанные strack_gap §5
«BG+reassign +13% на orz vs #14» **НЕ воспроизвелись** на текущем коде — здесь
BG+re 2042 ≈ sync+off 2037. Атрибуция «+13% orz = mode/reassign» была артефактом
старого кода #35. На orz mode×reassign — не рычаг.

**ИТОГ по профилю (fulfill + orz):** таблица strack_scheduler_override не несёт
обещанного +0.19: на fulfill вредит (шлёт в sync+off = локально худшая ячейка),
на orz — плоско. Рычаг #1 (профиль) = НЕГАТИВ/no-op на текущем коде. Ждём малые
(2c) для полноты, дальше свипы рычагов 2/4/5 поверх kDefaults (BG+re).

### Пересмотренный план шагов 3+ (после опровержения профиля на fulfill)

Шаг 3 в исходном виде (profile on/off × 11 карт) обесценен: профиль шлёт fulfill в
заведомо худшую локально ячейку (sync+off). Замена:
- (2c) малые 2×2: rand-A room-B, p64×t1, 8 ячеек (~10мин) — закрыть таблицу профиля
  на малых (ожидание: BG+re лучший, как в kDefaults).
- (2d) диагональ iron+bos: 2 команды по 2 ячейки (p2×t16): sync+off vs BG+re.
  iron-строка профиля = sync+off — проверить, не патология ли и там.
- (3') механизм профиля: 1 ячейка fulfill-A STRACK_PROFILE=1 — проверить strack_profile:
  лог-строки + что финиш ≈ sync+off+sw1 (интеграционный тест инфры), НЕ для адопта.
- Фикс рычага #1: переписать strack_scheduler_override по локальным данным
  (вероятно: не трогать ничего = kDefaults BG+re везде → рычаг признаётся
  негативным/избыточным, флаг остаётся но таблица очищается) — решить после 2b/2c/2d.

### Step 2c: малые 2×2 (rand-A room-B, p64×t1)

| карта | sync+off | sync+re | BG+off | BG+re (kDefaults) |
|---|--:|--:|--:|--:|
| rand-A | 6408 | 991 🔴 | 6108 | **7975** (+24% vs sync+off) |
| room-B | 549 | 555 | 525 | **562** (всё в room-шуме ±5-7%) |

rand-A: BG+re доминирует; sync+re коллапс 991 (sync+reassign без BG-воркера на открытой
rand = churn целей). room-B в шуме. **Итог по всем 5 картам (fulfill-A/C, orz, rand-A,
room-B): BG+reassign (kDefaults) = лучший ИЛИ в шуме на каждой.** Профиль strack —
строго ≤ «kDefaults BG+re везде». Рычаг #1 = **НЕГАТИВ**, закрыт.

### Throttle (рычаг #4) — по коду NO-OP под reassign (не тратить orz-время)

`assign_budget = ceil(af·N) − fixed_taken` (topk:1080-1090). Под BG+**reassign** `is_taken`
= только about-to-complete агенты (Manhattan ≤ guard) → `fixed_taken` МАЛ → budget велик →
все free_robots (fulfill ~712) назначаются даже при af=0.5 → **no-op**. Под reassign-**off**
`fixed_taken` ≈ все owned (fulfill sync+off было 9931) → budget=0 при af<0.99 → полная
заморозка (= обвал). Т.е. throttle либо no-op (BG+re), либо катастрофа (off). Как
реализовано — не рычаг; orz-свип af не гоняем (сэкономлено ~40мин orz-времени).

### min_dirs (рычаг #5) — узкая ниша

Меняет метрику ТОЛЬКО multi-target задач (цепочка через `dyn_or_hm_from_cell` vs dir=0,
topk:451). fulfill-задачи одно-target в основном → эффект ~0. Дёшево добавить в cong-скрин,
если будет второй заход.

### Step 4: congestion-зонд (рычаг #2) — ПЕРВЫЙ ПОЗИТИВНЫЙ СИГНАЛ

fulfill-A, kDefaults BG+re, `--env-sweep LORR_TOPK_HUNGARIAN_SCHED_CONG_WEIGHT=0,2,8`
(within-run, zone=16 default):

| cong_weight | finished | vs w=0 | sched_solve_ms |
|---|--:|--:|--:|
| 0 | 4011 | — | 116.6 |
| 2 | 4045 | +0.85% | 112.2 |
| 8 | **4132** | **+3.0%** | 119.2 |

Монотонный рост 0→2→8, within-run. +3.0% на грани fulfill-шума — расширил на 2-й прогон.

**Step 4b (2-й прогон, fulfill-A/B, w=0,8,16) — +3% ОПРОВЕРГНУТ, был ШУМ:**

| cong_weight | fulfill-A | fulfill-B |
|---|--:|--:|
| 0 | 4255 | 10626 |
| 8 | 4173 (−1.9%) | 9893 (−6.9%) |
| 16 | 3937 (−7.5%) | 11220 (+5.6%) |

fulfill-A теперь монотонно ВНИЗ (cong=8 −1.9%, cong=16 −7.5%); fulfill-B некогерентно
(знак меняется). Плюс **cong=0 между прогонами 4011→4255 = +6% between-run шум** (DEFAULT-
планер + BG = очень шумно) — первый within-run +3% был внутри этого шума. **Вердикт:
congestion (рычаг #2) = WITHIN NOISE, не рычаг.** Первый +3% — классическая BG-шумовая
ловушка (baselines.md предупреждает). Урок: single-run fulfill-дельты <6% здесь = шум.

**ИТОГ ЗАДАЧИ 22 — все 5 рычагов опровергнуты, чистый негатив:**
1. Профиль — негатив (шлёт fulfill в худшую ячейку).
2. Congestion — within noise (первый +3% = шум).
3. Zone-stamp — code-verified no-op (спит в Hungarian steady-state).
4. Throttle — code-verified no-op/обвал под reassign.
5. min-dirs — code-verified узкая ниша (~0).
Лучшая S-track база = kDefaults BG+reassign без рычагов. Все флаги остаются reversible
default-off.

Шаги 4-7 поверх ЛУЧШЕЙ базы (kDefaults BG+re, без профиля):
- Шаг 4 (cong-зонд, дёшево): fulfill-A, CONG_WEIGHT=0,1,4 ZONE=16 (3 ячейки, 1 волна).
  Сигнал есть → расширить (zone=8, w=2; orz, iron).
- Шаг 5 (zone-stamp): по коду спит в steady-state и под reassign (Hungarian-ветка,
  n≈700<2000) — активен только tick-0 mass-assign. Ожидание эффекта ~0; проверить
  дёшево на orz (w=0,2 — 2 ячейки), глубоко не свипать без сигнала.
- Шаг 6 (throttle): сначала parking-проверка orz --steps 100 (позиции -1-агентов),
  потом ACTIVE_FRACTION=1.0,0.9,0.8,0.7,0.5 на orz (5 ячеек p2, ~2.5 волны).
- Шаг 7 (min-dirs): MIN_DIRS=0,1 на fulfill-A/B/C (6 ячеек p4, ~2 волны) под BG+re.

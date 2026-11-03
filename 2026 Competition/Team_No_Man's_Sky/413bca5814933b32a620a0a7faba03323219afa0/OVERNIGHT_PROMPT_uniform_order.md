# Overnight infinity-задача — приоритеты, порядок построения и multi-pass под uniform

> Самодостаточный промпт для ночного infinity-агента. Работа НИКОГДА не «готова»:
> крутимся back-to-back (ultracode: идеи → ревью → имплемент → тест → коммит),
> останавливает ТОЛЬКО явное «СТОП» юзера. После «СТОП» — `bash ~/.claude/hooks/keepalive-ctl.sh stop`.

## Миссия (цель)

Поднять `finished` (вне шума) флагмана **EPIBTX_LNS** (и по возможности базового **EPIBTX**)
на dense-группе, **развивая уже найденный win `uniform-RO`** через ось, которую он открыл, но
не доработал: **приоритеты агентов, порядок их построения (build/seed order) и multi-pass
разнообразие** под уплощённым objective. Критерий успеха: `EPIBTX_LNS` (или `EPIBTX`) с новым
флагом > текущий `uniform-RO`-baseline по `finished`, вне шума, на rand (детектируемо) — и/или
расширение выигрыша на новые карты.

**Средства — любые ВНУТРИ ПЛАНЕРА.** Ведущая тема: порядок/приоритеты/passes. Но не
ограничивайся — что даёт `finished` вне шума, оставляем (флаг default-off); что нет — откат.

**Работаем СТРОГО ПОФАЗНО, по одной карте за раз** (см. «Порядок работы»): сначала довести
**rand**, потом **fulfill-A** отдельно, потом **fulfill-B** отдельно. Каждый эксперимент и его
результат пишем в журнал **СРАЗУ ПО ХОДУ** (см. «Журнал экспериментов»), чтобы в любой момент была
полная картина: что прошло, какие числа, что осталось.

## Контекст: что такое uniform-RO и что он открыл (ВЕРИФИЦИРОВАНО ПО КОДУ)

- **Win:** `LORR_EPIBTX_OBJ_UNIFORM_POWER=1` + `LORR_EPIBTX_OBJ_UNIFORM_POWER_RANDOM_ONLY=1`
  (default-off, флагман байт-в-байт). На RANDOM ставит `robot_power[r]=1` всем активным агентам.
  Лечит objective sacrificial-lock → **eval rand-A +6.3% робастно** (PR #15, в main).
- **Механизм:** `consider()` (epibtx_lns.cpp) принимает перестроение iff power-взвешенный
  progress не падает: `cur_score = Σ progress·robot_power[r]`. При flagship exp3 хвост весит
  ~0.001 → near-goal БЛОКЕР не уступает (его WAIT score-дорогой) → rand-плато. Uniform (вес=1)
  делает sacrificial net-positive → анлок.
- **ЧТО ИМЕННО МЕНЯЕТ uniform В ПОРЯДКЕ/ПРИОРИТЕТАХ (epibtx.cpp `recompute_order_and_power`):**
  - стр. 731: `order` ВСЕГДА сортируется по `robots[r].priority` (ascending) — это seed/build
    порядок. Под uniform он СОХРАНЯЕТСЯ.
  - стр. ~816: power-resort (`stable_sort` по `robot_power`) под uniform **СКИПАЕТСЯ**
    (`if (!(obj_uniform_power && obj_power_target))`).
  - → под uniform power перестаёт различать агентов И в `consider()` (все веса 1), И в tie-break
    сорта. Build-order = ЧИСТО priority-order (НЕ произвольный — это уточнение к todo/11, где
    написано «почти произвольный»: проверь сам по коду стр. 728-740/816).
  - **Вывод-рычаг:** раз под uniform приоритет-различение в objective исчезло, ПОРЯДОК построения
    становится свободной осью — его можно крутить (другой порядок / shuffle / best-of-N), не
    ломая objective. Прошлая кампания этого НЕ трогала.

## Порядок работы — СТРОГО ПОФАЗНО, по одной карте за раз

Не распыляйся на все карты сразу. Доводишь одну группу/карту до вывода (рычаг найден и
подтверждён вне шума, либо ось исчерпана), ВСЁ логируешь, и только потом переходишь к следующей.

- **ФАЗА 1 — rand (группа rand-A/B/C/D).** Здесь uniform-RO уже работает и здесь ДЕТЕКТИРУЕМО
  (floor ~0.3%). Прогнать все рычаги из «Направлений» (1-3,5: per-pass shuffle, order-эвристики,
  форма веса, ablation) ИМЕННО на rand. Цель — выжать rand по максимуму и понять, КАК и ЧТО там
  даёт прирост (или строго доказать, что ось исчерпана). rand-A — eval-карта, главный приоритет.
- **ФАЗА 2 — fulfill-A (ОТДЕЛЬНО).** Только после закрытия rand. Перепроверить uniform БЕЗ
  random_only-гейта + лучшие rand-рычаги конкретно на fulfill-A: помогает / вредит / нейтрал и
  НАСКОЛЬКО. fulfill — warehouse, uniform там НИКОГДА не мерили. Threading `--parallel 4 --threads 16`.
- **ФАЗА 3 — fulfill-B (ОТДЕЛЬНО, своей командой).** То же для fulfill-B как самостоятельной карты
  (не усреднять с A — у них разная плотность/поведение). Затем при желании fulfill-C / iron / orz.

Внутри каждой фазы — полный ultracode-цикл (идеи→ревью→имплемент→тест→оценка→коммит). Рычаг,
победивший на rand, ОБЯЗАТЕЛЬНО перепроверяется на каждой следующей карте отдельно (не
экстраполировать). Map-split — через `*_RANDOM_ONLY` / map-gate, не hybrid-диспатч.

## Журнал экспериментов — ВЕСТИ ПО ХОДУ ДЕЛА (обязательно, не в конце)

Единый хронологический файл **`solution/loop_ideas/uniform_order/EXPERIMENTS_LOG.md`** — ДОПИСЫВАТЬ
строку СРАЗУ после КАЖДОГО прогона (до перехода к следующему эксперименту), чтобы в любой момент
была видна полная картина: какие эксперименты прошли, с какими результатами, что осталось.
Формат строки (таблица): `#id | дата | фаза/карта | гипотеза/флаг(арм) | команда run_remote (кратко)
| per-scenario finished | Δ% vs baseline (uniform-RO) | вне шума? | вердикт (оставить/откат) | ссылка на iterN_*.md`.
Ничего не теряется: даже within-noise и негатив пишутся (это тоже знание). Это В ДОПОЛНЕНИЕ к
обязательным `BENCHMARK_BASELINES.md` + `readme/planners/results.md` (per-component разбор) +
`loop_ideas/uniform_order/iterN_<focus>.md` (идеи/ревью каждой итерации).

## Направления (приоритеты / порядок / passes) — рычаги, применяй ВНУТРИ текущей фазы по EV

1. **Per-pass order-diversification под uniform (главная идея юзера).** Раз objective плоский,
   сделать K greedy/seed-проходов, КАЖДЫЙ с РАЗНЫМ порядком агентов, брать лучший по `cur_score`
   (best-of-N). Под uniform это дешёвое разнообразие, которого flat-вес лишает.
   - Точки: `epibtx_solve.cpp` (`EPIBTX::solve`, multi-pass) + `epibtx.cpp` recompute (стр. ~816).
   - ⚠ LNS УЖЕ шафлит order между свипами (`epibtx_lns.cpp:358`) — НЕ дублируй; целься в
     **GREEDY/seed-passes** (EPIBTX base). Связь: todo/06 (почему multi-pass даёт +19%).
2. **Альтернативные order-эвристики под uniform** (не случайный shuffle, а осмысленные): порядок
   по stuck-count (`consec_wait` desc, см. `epibtx_deadlock_state`), по distance-to-goal, по
   blocking-отношению (блокеры строятся ПОСЛЕДНИМИ → хвосты занимают клетки первыми → блокер
   естественно уступает), reverse-priority. Вопрос: какой build-order лучше эксплуатирует
   уплощённый objective на rand.
3. **Форма приоритет-веса (спектр между exp3 и uniform).** Полный uniform (вес=1) — крайность.
   Промежуточная экспонента (exp 1.0/1.5) per-map: мягче уплощает → может быть устойчивее (меньше
   rand-C дисперсии) или помогать там, где full-uniform вреден. NB: near-goal-deprio (опустить
   вес блокера НИЖЕ хвоста) уже НЕГАТИВ — это другое (там вес блокера < хвоста; здесь — общий
   градиент мягче).
4. **Расширить гейт uniform за пределы RANDOM** (todo/11 задача A): A/B `OBJ_UNIFORM_POWER=0,1`
   БЕЗ random_only по fulfill/iron/orz/simple/tunnel/maze/room — где помогает/вредит и НАСКОЛЬКО.
   Особенно fulfill (warehouse) — там uniform НИКОГДА не мерили. Найти, куда un-gate'ить.
5. **Ablation-развязка:** под uniform изолировать вклад priority-order (стр. 731) vs shuffle —
   действительно ли priority-order даёт что-то, или под flat objective он уже не важен.

## Scope — ТОЛЬКО ПЛАНЕР
- Трогаешь ИСКЛЮЧИТЕЛЬНО `solution/src/planner/**` + planner-конфиг (`config.hpp`/`config.cpp`).
  НЕ трогаешь scheduler/executor/guidance/heuristic-matrix/bridge-флагман-дефолты.
- Один флагман на все карты. Новые эффекты — под флагом **default-off, reversible** (флагман
  байт-в-байт). Map-split — паттерном `*_RANDOM_ONLY` / map-gate по `get_map_type()`/`get_test_type()`
  (НЕ hybrid-диспатч планеров в bridge).
- Сравнение при ОДИНАКОВЫХ не-планерных осях (меняется только флаг планера). Базовая точка
  сравнения = текущий **uniform-RO** (т.е. `OBJ_UNIFORM_POWER=1 _RANDOM_ONLY=1` включён), не голый флагман.

## Уже вычеркнуто (НЕ повторять — память `project_dense_noise_floor_flagship_ceiling`)
- anneal-tol (релаксация acceptance) — search-ось мертва; stuck-flatten (поднять вес жертвы) —
  не та сторона; near-goal-deprio (вес блокера < хвоста) — пересакрифайс; obj_follow, force-rotate,
  cluster-destroy, tick/param-wait — все негатив/within-noise. Разбор: `loop_ideas/compound_uniform/`,
  `loop_ideas/tight_dense/`, `loop_ideas/uniform_power_random_only/results.md`.
- rand objective-ось (форма веса как таковая) близка к оптимуму у full-uniform — НО ось ПОРЯДКА/
  passes под uniform НЕ исследована (это и есть новизна этой задачи).

## Тест-протокол (через `scripts/run_remote.sh` — ЛОКАЛЬНО НЕ СОБИРАТЬ)
- Метрика — ТОЛЬКО `finished` (one-step score лжёт). Вывод «лучше» только ВНЕ шума.
- **Шум (важно):** мелкие single-scenario карты (room-A/maze-A/simple) **±5-6%** async-шум, НЕ ±2.5%
  → 2-run согласия мало; используй byte-identical-контроль (карты вне гейта = noise floor) или
  целься в >6% / на rand/fulfill (большой объём → floor ~0.3-1%, детектируемо).
- **Гони ОБА планера в КАЖДОМ A/B: `--planners EPIBTX(3) EPIBTX_LNS(3)`** — чтобы видеть, как
  рычаг влияет И на жадный (EPIBTX), И на LNS-надстройку (EPIBTX_LNS) отдельно. depth=3 (флагман).
- **Threading (явно задано юзером, соблюдать):** **rand → `--parallel 16 --threads 2`**;
  **fulfill → `--parallel 4 --threads 16`**; orz серийно `--parallel 1 --threads 16` (~78GB).
  НЕ смешивать карты разных размеров в одной команде. Всегда `--steps 10000`, реальный pDelay
  (НЕ `--delay disable`), `--build-jobs 64`.
- **На rand ЗАБИВАЙ все 16 parallel-слотов — гони кучу экспериментов разом** через `--env-sweep`:
  оба планера (2) × несколько env-арм × 4 rand-сценария = много ячеек за один прогон (within-run
  A/B контролит between-run сдвиг). Базовый префикс во ВСЕХ армах:
  `LORR_EPIBTX_OBJ_UNIFORM_POWER=1 LORR_EPIBTX_OBJ_UNIFORM_POWER_RANDOM_ONLY=1`
  (+ `LORR_PLANNER_MODE=SYNC_STEP`), варьируешь только новый флаг.
- После КАЖДОГО прогона: строка в `BENCHMARK_BASELINES.md` + разбор в `readme/planners/results.md`.

## Протокол итерации (ultracode)
Идеи (несколько агентов читают код+данные, пишут в `loop_ideas/uniform_order/iterN_*.md`) →
ревью (верификация ПО КОДУ, ранжирование) → имплемент (1 идея, default-off, компилируется) →
тест (run_remote, серийно) → оценка (вне шума? фикс/откат) → коммит. Ветка `planning-<N>/<что>`,
один ресёрч = один PR (тег статуса). Инкремент, повтор до «СТОП».

## Якоря (читать ТЕЛО функций, не комментарии)
- `solution/src/planner/epibtx/epibtx.cpp` — `recompute_order_and_power` (стр. 728-740 priority-sort
  + ~816 power-resort skip под uniform), `robot_power` loop, `init_seed_desires`.
- `solution/src/planner/epibtx/epibtx_solve.cpp` — `EPIBTX::solve` (build loop, WAIT_RETRY passes ~175-200).
- `solution/src/planner/epibtx_lns/epibtx_lns.cpp` — `solve()` LNS-свипы (shuffle :358), `consider()`.
- `solution/src/utils/config.hpp`/`config.cpp` — cfg_epibtx (obj_uniform_power*, robot_power_exponent,
  wait_retry_passes, …). Память: `project_dense_noise_floor_flagship_ceiling`, todo/06, todo/11.

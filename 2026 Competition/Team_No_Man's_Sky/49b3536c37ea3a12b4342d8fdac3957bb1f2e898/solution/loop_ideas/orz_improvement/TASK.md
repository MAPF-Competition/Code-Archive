# ЗАДАЧА: сильно улучшить скор на orz

Ты — исследователь в проекте LORR26_Straple (lifelong MAPF, C++, EPIBTX-семейство
планеров). **ГЛАВНАЯ ЦЕЛЬ: сильно поднять `finished` (numTaskFinished) на карте orz**
(GAME-карта orz900d). Сейчас флагман даёт на orz ~6764–7539 tasks; исторический рекорд
(Line Honours) = **12015** (сабмит #25). Нужно вернуться к ~12015 и в идеале превзойти.
Не догадки, а доказательство по коду + извлечённым данным: гипотеза → контр-эксперимент
→ вывод. Источник истины — **КОД (config.hpp на коммитах), не журнал/комментарии.**

orz = GAME-карта (orz900d), ~4000 агентов, узкие коридоры; **OOM/crash-история**
(см. память `project_eval_oom_rootcause`: GAME orz900d = тяжёлые heuristic-матрицы по RAM;
сервер/тест-система 128GB, целиться ≤128GB).

### ⚠ ВАЖНО — про метрику и тики (читать до первого прогона)
- **Прогон ВСЕГДА на 10000 тиков (`--steps 10000`).** Никогда не 25к и не другое число —
  это тестовый стандарт проекта (память `feedback_always_10k_ticks`). Все сравнения и выводы
  — строго на 10к тиков, иначе цифры несопоставимы.
- **`run_remote.sh` (локальный бенч) и тест-система (eval/leaderboard) — РАЗНЫЕ, НЕ РАВНЫЕ,
  НЕсравнимые в абсолюте величины.** Цифры orz из `submission.md` (12015 / 7539 / 8435 …) —
  это **EVAL-tasks**, а не то, что выдаст `run_remote.sh`. Локальный orz-`finished` будет
  ДРУГИМ (другая машина/условия) — **НЕ жди, что локально получишь ровно 12015.**
- **НО они КОРРЕЛИРУЮТ: улучшил локальный orz (run_remote) → улучшится и eval-orz.** Поэтому
  оптимизируй **локальную дельту** (какой конфиг даёт больше orz-`finished` в run_remote vs
  baseline в том же прогоне), а не абсолютное совпадение с eval-числом. Победитель локального
  A/B = кандидат на улучшение eval. Цель «к/выше 12015» — про EVAL; локально мерь
  **относительный прирост** конфига над текущим флагманом на orz.

---

## ЧТО УЖЕ ВЫЯСНЕНО (стартуй отсюда — триангуляция по коду+данным, 2026-06-23)

**Лучший orz в истории — сабмит #25 (`b25abf3` «add SYNC STEP») = 12015 LH.** Конфиг #25
(прочитан из `git show b25abf3:solution/src/utils/config.hpp`):
`planner=EPIBTX (plain, НЕ LNS)`, `planner.mode=SYNC_STEP`, `scheduler=TOPK_HUNGARIAN_GREEDY
(DEFAULT mode — без SchedulerMode::BACKGROUND)`, `executor=PRIORITY_TPG`,
`guidance=ENABLE`, `source_weight≈5`. Коммит также менял `epibtx.cpp` на +259 строк.

**Триангуляция (config.hpp на коммитах + orz-tasks из `submission.md`):**

| sub | commit | planner | mode | scheduler.mode | orz tasks |
|---|---|---|---|---|--:|
| **#25** | `b25abf3` | **EPIBTX** | **SYNC_STEP** | DEFAULT | **12015** 🏆 |
| #26 | `f09fefb` | EPIBTX | SYNC_STEP | DEFAULT | 11023 (source_weight 5→1) |
| #32 | `c54b069` | EPIBTX | SYNC_STEP | DEFAULT | 8435 |
| #43 | `1611f23` | EPIBTX (plain) | STEP | BACKGROUND | 7539 |
| #41 | `64df36e` | PEPIBTX_LNS | STEP | BACKGROUND | ~6764 |
| текущий main | — | PEPIBTX_LNS | STEP | BACKGROUND | ~6700–7500 |

**Ведущие гипотезы (привязаны к данным, но КОНФАУНДНУТЫ между сабмитами — проверить
чистым A/B в ТЕКУЩЕМ коде):**
1. **SYNC_STEP > STEP на orz.** real-state синхронное планирование подходит коридорной
   GAME-карте (как малым simple/tunel; ось SYNC↔STEP — см. ниже). Данные: #32(SYNC)=8435 >
   #43(STEP)=7539; #25(SYNC)=12015 ≫ все STEP-сабы.
2. **plain EPIBTX > LNS на orz.** LNS вредит (как на iron): #43 plain=7539 > #41 LNS=6764.
3. **scheduler DEFAULT > BACKGROUND на orz.** DEFAULT-эра (#25) держала orz 12015;
   BACKGROUND-эра (#41/#43) — ~7000. (Конфаунд: DEFAULT-эра ещё и SYNC+plain.)
4. **source_weight 5 > 1 на orz.** #25(w≈5)=12015 → #26(w=1)=11023.
5. **#25(12015) vs #32(8435) — оба `EPIBTX+SYNC_STEP+DEFAULT`, но −30%.** Значит был ещё
   #25-специфичный фактор (source_weight=5 + состояние `epibtx.cpp`-солвера ДО правок
   #27+). Локализовать **бисектом #25→#32** (git).

**КОРНЕВОЕ ПРОТИВОРЕЧИЕ (ключевое для стратегии):** orz и fulfill хотят ПРОТИВОПОЛОЖНЫЕ
конфиги. **orz → SYNC_STEP + plain EPIBTX** (real-state, реактивно). **fulfill → STEP + LNS**
(predicted-committed — доказано: STEP≫SYNC на fulfill, см.
`solution/readme/planners/step_vs_sync_fulfill.md` + память `project_step_vs_sync_verdict`:
SYNC>STEP на малых/коридорных, STEP>SYNC на больших congested). Текущий флагман выбрал
STEP+LNS (лучше fulfill/total) → **orz принесён в жертву** (~12015→7500). Это та же ось
SYNC↔STEP, что исследовалась в `step_vs_sync_fulfill.md`.

---

## ФАЗА 1 — БИСЕКТ #25→#32 (найти #25-специфичный фактор, по коду, без бенча)
`git log --oneline b25abf3..c54b069` → пройди коммиты, для каждого `git show <c>:config.hpp`
сравни orz-релевантное: source_weight (все ветки greedy), planner.mode, scheduler.mode,
guidance, изменения в `epibtx.cpp`/`get_smart_dist`/SYNC-путь. Цель — назвать, ЧТО между
#25(12015) и #32(8435) уронило orz при том же `EPIBTX+SYNC_STEP+DEFAULT`. Кандидаты:
source_weight (#26 5→1), orz/iron-enable флаги, эволюция EPIBTX-солвера, guidance-детали.
Выпиши по коду, не по журналу.

## ФАЗА 2 — ЧИСТЫЙ A/B В ТЕКУЩЕМ КОДЕ (изолировать оси)
Прогон ТОЛЬКО orz, текущий main (heatmap cheby spread уже включён). Изолируй оси по
очереди (одна команда — один свип), сверяй с гипотезами 1–4:
- **mode:** `LORR_PLANNER_MODE=STEP,SYNC_STEP` (на flagman-планере и на EPIBTX).
- **planner:** `--planners EPIBTX PEPIBTX_LNS`.
- **scheduler.mode:** DEFAULT vs BACKGROUND (env/флаг — найди в config.cpp; вероятно
  `LORR_SCHEDULER_MODE` или аналог).
- **source_weight:** свип {1,2,3,5} (env — найди в config.cpp, `LORR_*SOURCE_WEIGHT*`).

Базовый комбинированный свип (4 ячейки) — старт:
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario orz --planners EPIBTX PEPIBTX_LNS \
  --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP --parallel 2 --threads 16 --steps 10000
```

### ⚠ THREADING + КОНТРОЛЬ ПАМЯТИ (директива юзера)
- **Пробуй `--parallel 2 --threads 16`** (2 orz-прогона разом — вдвое быстрее свип). НО orz =
  GAME с тяжёлой heuristic-матрицей → 2 инстанса могут НЕ влезть в 128GB.
- **ОБЯЗАТЕЛЬНО мониторь RAM во время первого прогона** (ssh на REMOTE_HOST разрешён,
  read-only, см. память `feedback_ssh_monitoring_allowed`): `ssh <REMOTE_HOST> "free -g;
  ps aux --sort=-%mem | head"`. Засеки пик RSS двух lifelong-процессов.
- **Если 2× orz близко к/превышает ~128GB или ловит OOM (exit 137/139, killed)** →
  откатись на **`--parallel 1 --threads 16`** (серийно, по дефолту для крупных карт) и
  гони ячейки по одной. Зафиксируй в результатах фактический пик RAM на 1 и 2 инстанса.

## ФАЗА 3 — ДОЖАТЬ orz
Найдя лучший base (вероятно `EPIBTX + SYNC_STEP + DEFAULT-scheduler + source_weight≈5`):
- свипни source_weight вокруг оптимума; проверь executor/guidance-варианты;
- проверь orz-специфичные рычаги (что помогает коридорным GAME-картам);
- цель — `finished` orz к/выше 12015.

---

## ЖЁСТКИЕ ПРАВИЛА
- Сборка/прогон ТОЛЬКО через `./scripts/run_remote.sh` (rsync→build→run→pull). Локально
  cmake/make/бинарники — ЗАПРЕЩЕНО.
- orz: `--parallel 2 --threads 16` с контролем RAM (см. выше), fallback `--parallel 1
  --threads 16`. Всегда `--steps 10000`. Реальный pDelay (НЕ `--delay disable`).
- **Источник истины — КОД** (config.hpp на коммитах, тело функций), НЕ журнал submission.md
  и НЕ комментарии. Любое «сабмит X имел конфиг Y» — проверь `git show <commit>:config.hpp`.
- **Map-гейт по типу карты ЗАПРЕЩЁН правилом «один флагман на все карты»** (память
  `feedback_no_hybrid_planner`: не делать диспатч planner/mode/scheduler по map_type). Поэтому:
  - Если orz-оптимум (SYNC_STEP+plain-EPIBTX) **совместим с флагманом** (нейтрален/плюс на
    fulfill/iron/dense/прочих) → меняй флагман глобально. Прогони регрессию по ВСЕМ картам.
  - Если orz-оптимум **конфликтует** с fulfill (вероятно: STEP≫SYNC на fulfill) → **НЕ делай
    map-гейт молча**. Явно выпиши trade-off (orz +X vs fulfill −Y по total-score) и
    ВЕРНИ юзеру решение (гейт = осознанный оверрайд его правила; либо ищи компромисс/портфель).
- Шум: orz 1-run ~1–3% → для вывода об улучшении дельта вне шума (иначе 2–3-run медиана).
- После эксперимента: строка в `BENCHMARK_BASELINES.md` + разбор в
  `solution/readme/planners/results.md` (или `orz`-секция) + сырьё в `bench_results/<run>/`.
  История итераций — в этой папке `loop_ideas/orz_improvement/iterN_*.md`.

## ИНСТРУМЕНТЫ
- `scripts/run_remote.sh`, `scripts/parse_planner_sweep.py`.
- env: `LORR_PLANNER_MODE=STEP|SYNC_STEP`, `--planners EPIBTX|PEPIBTX_LNS|EPIBTX_LNS`,
  scheduler-mode и source_weight env (найди в `solution/src/utils/config.cpp`).
- ssh-мониторинг RAM/CPU на REMOTE_HOST (read-only) — разрешён.
- git-археология: `git show <commit>:solution/src/utils/config.hpp`, `git log b25abf3..c54b069`.

## ДЕЛИВЕРАБЛ
1. **Доказанный root-cause orz=12015** (#25): какие именно оси/значения дали LH (по коду+A/B,
   с локализацией #25-vs-#32 фактора).
2. **Конфиг, сильно поднимающий orz сейчас** — подтверждённый ЛОКАЛЬНЫМ run_remote orz
   (относительный прирост orz-`finished` над текущим флагманом вне шума, на 10к тиков);
   это коррелирует с eval, где цель — к/выше рекорда 12015.
3. **Анализ совместимости с флагманом:** регрессия по всем картам ИЛИ явный trade-off
   orz↔fulfill + решение по map-гейту (с возвратом юзеру, если конфликт).
4. Факт пик-RAM для orz на `--parallel 1` и `--parallel 2` (влезает ли 2 инстанса в 128GB).
Каждый вывод — строкой кода (`git show`/`config.hpp:line`) или извлечённой цифрой.

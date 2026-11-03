# DynamicHeuristicMatrix через MovementHeatmap — автономная задача

> Handoff для следующего AI-агента. Цель: использовать **MovementHeatmap**
> (per-cell сигнал «где агенты застревают») как **DynamicHeuristicMatrix** —
> чтобы EPIBTX (и/или scheduler) учитывал скопления агентов и вёл их **в обход
> заторов**, повышая throughput. Задача **автономная**: решать без пользователя,
> не ждать, не останавливаться, коммитить по ходу.

---

## 1. Цель (что хотим)

`HeuristicMatrix` (`get_hm()`) возвращает «чистое» расстояние до цели — без учёта
того, что какие-то клетки забиты агентами и стоят колом. Идея **DynamicHeuristicMatrix**:
эвристика = `base_dist + λ·heatmap_penalty(cell)`, где `heatmap` отражает, насколько
«плохо» агенты ходят в клетке (заторы, ожидания, толкотня). Тогда:

- **EPIBTX** в `get_smart_dist_IMPL` предпочитает ходы **подальше от скоплений**
  (штраф за вход в hot-клетку / бонус за обход);
- опц. **scheduler** не гонит задачи в забитый регион.

**Критерий успеха:** неотрицательный прирост `finished/throughput` на simple/tunel/maze-A/B+room-A/B+rand-A/B/C/D
vs baseline (`LORR_EPIBTX_STUCK_LAMBDA=0` = текущий flagship), в идеале заметный плюс
на maze-A/B+room-A/B+rand-A/B/C/D/tunel (там заторы). **Любой плюс должен быть вне шума** (см. §6).

**ЭТО ИССЛЕДОВАНИЕ ФОРМУЛ.** Главная работа — перепробовать РАЗНЫЕ способы: как
heatmap учитывает агентов, что именно штрафовать, какие константы. Не «один раз
включил λ=1 и всё». См. §5 — список того, что варьировать.

---

## 2. Что уже есть в коде (факты, проверено)

### 2.1. Структура `MovementHeatmap` (online, для smart_dist)
[`solution/src/environment/movement_heatmap.{hpp,cpp}`](../../../src/environment/movement_heatmap.hpp),
singleton `get_movement_heatmap()`. API:
```cpp
void  ensure_sized(uint32_t map_size);                      // ленивый resize под карту
bool  begin_commit(int tick, uint32_t map_size, double decay); // decay-EMA + stamp-gate (1 commit/тик)
void  add(uint32_t cell, float weight);                     // cell = 1-based map pos
float get(uint32_t cell) const;                             // «застойность» клетки, 0 если нет
void  reset();
```
Это плоский per-cell `std::vector<float>` + мультипликативный decay. Паттерн скопирован
с `g_epibtx_congestion` (см. ниже).

### 2.2. Где heatmap СЕЙЧАС питается
[`epibtx.cpp`](../../../src/planner/epibtx/epibtx.cpp) `EPIBTX::solve()` commit (~строка 2880),
под `cfg_epibtx.stuck_lambda > 0`: за каждого активного агента **НЕ на цели**:
- `desired == 0` (выбран полный WAIT) → `add(cur_cell, stuck_wait_weight)`;
- иначе, если ход НЕ уменьшил HM до цели (`get_hm(end_node,target) >= get_hm(start_node,target)`)
  → `add(cur_cell, stuck_noprogress_weight)`.

### 2.3. Где heatmap СЕЙЧАС применяется
[`epibtx.cpp`](../../../src/planner/epibtx/epibtx.cpp) `get_smart_dist_IMPL` (~строка 628),
под `stuck_lambda > 0`, ДО concave-компрессии:
```cpp
base += stuck_lambda * get_movement_heatmap().get(end_cell);   // end_cell = клетка конца op-пути
```
с map-gate `stuck_random_only` (применять только на `MapType::RANDOM`).

### 2.4. Config-флаги (default-off → байт-в-байт flagship)
[`config.hpp`](../../../src/utils/config.hpp) `EpibtxConfig` + [`config.cpp:338-342`](../../../src/utils/config.cpp):
| поле | env | default |
|---|---|---|
| `stuck_lambda` | `LORR_EPIBTX_STUCK_LAMBDA` | 0.0 (выкл) |
| `stuck_decay` | `LORR_EPIBTX_STUCK_DECAY` | 0.99 |
| `stuck_wait_weight` | `LORR_EPIBTX_STUCK_WAIT_WEIGHT` | 1.0 |
| `stuck_noprogress_weight` | `LORR_EPIBTX_STUCK_NOPROGRESS_WEIGHT` | 0.0 |
| `stuck_random_only` | `LORR_EPIBTX_STUCK_RANDOM_ONLY` | false |

### 2.5. Соседние congestion-механизмы (НЕ дублировать, можно сравнить/переиспользовать)
- `g_epibtx_congestion` (epibtx.cpp ~454) — per-cell EMA **forward-плотности** принятых
  планов (WAIT игнорит). Флаги `LORR_EPIBTX_CONGESTION_LAMBDA/_DECAY`. Это «где едут».
- `TrafficFlow` (`solution/src/planner/traffic_flow/`) — guide-flow из best-response.
- `CongestionGreedyScheduler` (`solution/src/scheduler/greedy/`) — zone_load по назначенным
  путям; СЮДА естественно ляжет heatmap для scheduler-применения.

### 2.6. HeuristicMatrix
[`heuristic_matrix.hpp`](../../../src/environment/heuristic_matrix.hpp): hot-path
`get(source_node, target_pos)`, глобал `get_hm()`, режимы Precomputed/Lazy/ALT/BlockPDB.
**НЕ заводить новый HM Kind** и **НЕ менять `HM::get`** — это ломает admissibility ALT/BlockPDB
(строгие lower-bound для iron/orz) и hot-path. DynamicHM делать **аддитивным слоем поверх
base** в smart_dist (как уже сделано), а не внутри `HM::get`.

### 2.7. Офлайн-визуализация (референс сигнала, НЕ для планирования)
`LORR_EPIBTX_STUCK_DUMP=1` → [`src/heatmap.cpp::append_movement_heatmap`](../../../../src/heatmap.cpp)
реконструирует потиковую карту застреваний из actualPaths и пишет в `out.json["movementHeatmap"]`;
рисует [`scripts/viewer.html`](../../../../scripts/viewer.html), кнопка «Heatmap». Полезно
ГЛАЗАМИ посмотреть, где реально заторы, чтобы понять, правильный ли сигнал штрафуешь.

---

## 3. ⚠️ КРИТИЧНЫЙ БАГ — починить ПЕРВЫМ ДЕЛОМ

**Online-сбор (§2.2) НЕ РАБОТАЕТ на флагмане.** Флагман идёт в режиме `PlannerMode=STEP`
(проверено по логам прогона: `LORR_PLANNER_MODE resolved to STEP`). В STEP `EPIBTX::solve()`
крутится в **async-воркере** ([`async_step_planner.cpp`](../../../src/executor/async_step_planner.cpp)),
где `g_epibtx_debug_tick` **не продвигается** так, как ждёт stamp-gate в `begin_commit`.
Результат (диагностировано инструментацией): `begin_commit` отдаёт `true` **ровно один раз —
на tick=0**, когда у агентов ещё НЕТ задач (`target==0`) → `add` не вызывается ни разу → поле
пустое всю симуляцию → `stuck_lambda` фактически **no-op в STEP**.

**Что это значит:** просто включить `LORR_EPIBTX_STUCK_LAMBDA=1` на флагмане — НИЧЕГО не
изменит (поле пустое). Сначала нужно, чтобы поле РЕАЛЬНО наполнялось в STEP.

**Варианты фикса (выбрать/попробовать):**
1. **Собирать из состояния ИСПОЛНЕНИЯ в main-потоке** (рекомендую). Есть per-tick hook на
   реальном состоянии: [`executor_dispatch.cpp:510`](../../../src/executor/executor_dispatch.cpp)
   ставит `g_epibtx_debug_tick = env->system_timestep` (main thread, реальный тик). Там же/рядом
   доступны реальные позиции (`env->system_states`/`curr_states`) и задачи. Логика: на каждом
   реальном тике для агента — если он **не сдвинулся** с прошлого тика и **не на цели** →
   `heatmap.add(real_cell)`, + decay. Это и точнее (реальные простои, а не предсказанные
   desires), и работает в STEP/SYNC одинаково. Именно так считает офлайн-визуализация — она
   корректна.
2. Чинить tick/stamp в async-воркере (хрупко, не рекомендую как основной путь).

> NB: в SYNC (`LORR_PLANNER_MODE=SYNC`) текущий online-сбор §2.2, скорее всего, работает —
> можно для контроля гонять и SYNC, но **целевой флагман — STEP**, его и надо чинить.

---

## 4. Что делать (план)

1. **Шаг 0 (обязательно):** починить наполнение heatmap в STEP (§3). Доказать, что поле
   реально непустое: временная stderr-инструментация (сколько add'ов за прогон, max(get)),
   снять и проверить через ssh `runs/run_*.log` (см. §6 — ssh-мониторинг разрешён). Без этого
   все эксперименты с λ — мимо.
2. **Шаг 1:** убедиться, что apply (§2.3) реально двигает решения (λ влияет на throughput хоть
   как-то — пусть сначала в минус, главное — НЕ ноль).
3. **Шаг 2:** перебирать формулы и константы (§5), мерить, оставлять лучшее.
4. **Шаг 3 (если planner-сторона зашла):** прокинуть heatmap в scheduler
   (`CongestionGreedyScheduler` zone-агрегация) — опц.

---

## 5. ЧТО ВАРЬИРОВАТЬ (главная часть — это research)

**Источник сигнала (что считать «застреванием»):**
- агент не сдвинулся за тик и не на цели (wait-stuck) — основной;
- агент сделал ход, не уменьшивший HM (no-progress);
- число конфликтов/swap'ов/ожиданий в клетке;
- учитывать вес: 1 за событие vs взвешивать по «насколько застрял» (длина простоя).
- от каких точек считать: только текущая клетка агента, или вся клетка вдоль его пути.

**Накопление:**
- decay-EMA (текущее, `stuck_decay`) — крутить decay {0.0, 0.9, 0.95, 0.99, 1.0};
- окно последних N тиков вместо EMA;
- нормировка на число агентов / на размер карты (как tflow mode-4: `× 5000/fleet`, cap 1.0),
  чтобы λ был map-robust поперёк плотностей (maze 50 агентов vs fulfill 10k).

**Применение (формула штрафа в smart_dist):**
- аддитивно `base += λ·get(end_cell)` (текущее);
- штраф по ВСЕМ клеткам op-пути, а не только end_cell;
- бонус за обход (отрицательный штраф для клеток с низким heatmap);
- нелинейно: `λ·sqrt(h)`, `λ·log1p(h)`, или порог (штраф только если `h > thr`);
- где в пайплайне: ДО concave-компрессии (текущее, сжимается с HM) vs ПОСЛЕ;
- λ крутить {0.5, 1, 2, 4, 8} × weight'ы.

**Гейтинг по типу карты:** `stuck_random_only` (паттерн `*_RANDOM_ONLY`, см.
`solution/CLAUDE.md`). На узких maze/room обход застойной клетки часто НЕВОЗМОЖЕН (один
коридор) → штраф может вредить. Проверить: помогает ли на RANDOM/open, не ломает ли tunnel/room.
Возможно нужен per-map-family λ.

**Идея из todo.md (mode-5 у tflow):** connectivity-scaled penalty — авто-выключать штраф там,
где альтернативных маршрутов нет (room/tunnel), оставлять на open. Снимает regime-ограничение.

> Каждая существенная развилка — env-флаг (default = текущее поведение), чтобы свипать через
> `--env-sweep`, не пересобирая под каждый вариант.

---

## 6. Как тестировать

**ТОЛЬКО через `run_remote.sh`.** Локальная сборка/запуск ЗАПРЕЩЕНЫ. Команда (10k steps —
дефолт, `--parallel 16 --threads 1` — как просил пользователь):
```bash
./scripts/run_remote.sh --scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --threads 1 --parallel 16 \
    --env-sweep LORR_EPIBTX_STUCK_LAMBDA=0,1,2,4
```
- `LORR_EPIBTX_STUCK_LAMBDA=0` в свипе = **baseline** (текущий flagship) — обязательно держать
  для сравнения.
- Несколько env разом: повторять `--env-sweep KEY=v1,v2` (декартово произведение) ИЛИ
  `--env-sweep KEY=val` для фикс-значения. Метки в CSV: короткие лейблы уже есть в
  `scripts/benchmark.py` (`stl/std/stw/stnp/stro`).
- Результаты: `logs/benchmark_results.csv` (+ per-scenario CSV), колонки `finished tasks`,
  `throughput`, `schedule errors`, `exit code`. Парсить и сравнивать с λ=0.
- **Шум:** один прогон ≠ вывод. Throughput скачет; для решения «плюс или шум» нужен 3-run
  median (см. [`project_step_vs_sync_verdict`] в памяти) ИЛИ хотя бы стабильный знак на
  нескольких картах группы. Мелкие ±1-2% на одной карте — шум.
- **delay:** гнать с реальным pDelay (НЕ `--delay disable` — это скрывает race и даёт unfair
  сравнение; только для smoke-debug).

**Мониторинг прогресса (ssh разрешён пользователем, read-only):**
```bash
ssh -o ConnectTimeout=15 -o BatchMode=yes evyukhnevich@<хост из .remote_host> \
  'cd LORR26_Straple; uptime; free -h; pgrep -af benchmark.py; tail -5 logs/runs/run_<map>_*.log'
```
Хост берётся из `.remote_host` (env `REMOTE_HOST` либо файл, gitignored). Сборку/бенч всё равно гнать
через раннер, ssh — только смотреть load/RAM/где сидит решатель.

---

## 7. Жёсткие правила (из `solution/CLAUDE.md` / `AGENTS.md`)

- **Сборка/бенч/проверка компиляции — ТОЛЬКО `./scripts/run_remote.sh`.** Никаких локальных
  `cmake/make/lifelong`. Первый прогон = проверка компиляции.
- **Все изменения reversible / под флагом, default-off** → при выключенном эффекте EPIBTX
  байт-в-байт flagship. Это позволяет свипать и безопасно коммитить.
- **Код — источник истины.** Не верить комментариям/доку — читать тело функций. Перед «X делает
  Y» открыть именно код X.
- **НЕ делать map-type диспатч планера/шедулера** (один flagship на все карты). Map-gate эффекта
  через `*_RANDOM_ONLY`-флаг — ОК и даже рекомендован.
- **НЕ менять `HM::get` / не заводить новый HM Kind** (admissibility ALT/BlockPDB). DynamicHM —
  аддитивный слой в smart_dist.
- **Никаких тихих откатов** на known-working при регрессии — решать проблему или явно фиксировать
  «оставлено выключенным, потому что N».
- Стиль файла: фигурные скобки всегда, осмысленные имена, без лишних комментариев (но config-поля
  и блоки-механизмы в этом проекте документируют — следуй соседям).
- Ответы пользователю по-русски; промпты субагентам — на английском.

---

## 8. Протокол автономного цикла (ultracode)

Итерируй БЕЗ остановки и без вопросов пользователю, пока не выйдешь в стабильный плюс или не
упрёшься в реальный блок (тогда зафиксируй блок в `.md` и продолжай со следующей идеей):

1. **Идеи** — несколько вариантов формул/констант (§5), записать в `loop_ideas/iterN_<focus>.md`
   (история, чтобы не повторяться).
2. **Ревью** — проверить идеи ПО КОДУ (не по тексту): что реально меняется, не сломает ли flagship.
3. **Имплемент** — лучшая идея, под флагом, компилируется (через run_remote).
4. **Тест** — `run_remote.sh` simple+tunel+maze-A/B+room-A/B+rand-A/B/C/D, свип λ/констант, СЕРИЙНО (один build-каталог,
   не параллелить конкурирующие прогоны).
5. **Оценка** — парсить CSV, сравнить с λ=0, решить плюс/шум. Записать `iterN_results.md`.
6. **Коммит** (код + результаты). Инкремент итерации, повтор с п.1.

Бенчи в авто-цикле **пред-одобрены** — не дёргать подтверждение, но показывать команду в ответе
и соблюдать серийность.

---

## 9. ВАЖНЫЙ ТЕКСТ — что сказать AI-агенту (стартовое сообщение)

> Скопировать как первое сообщение агенту:

```
Ты работаешь в проекте LORR26_Straple (MAPF lifelong solver). Твоя задача — автономно, без
меня, довести фичу DynamicHeuristicMatrix через MovementHeatmap до РЕАЛЬНОГО улучшения скора
на simple/tunel/maze-A/B+room-A/B+rand-A/B/C/D. Полный контекст, факты по коду (с file:line), известный критичный баг,
что варьировать и как тестировать — в файле:
solution/readme/planners/epibtx/dynamic_heuristic_matrix_task.md — ПРОЧТИ ЕГО ЦЕЛИКОМ ПЕРВЫМ ДЕЛОМ.

Жёсткие установки:
1. Это АВТОНОМНАЯ задача. Не спрашивай меня, не жди подтверждений, не останавливайся после
   одной итерации. Крути константы, пробуй разные формулы heatmap, тестируй, оставляй лучшее,
   коммить по ходу. Один прогон ≠ закрытие — итерируй цикл идея→тест→оценка, пока не выйдешь
   в стабильный плюс vs baseline (λ=0) или не упрёшься в реальный блок (тогда зафиксируй его
   в .md и иди дальше со следующей гипотезой).
2. СНАЧАЛА почини сбор heatmap в STEP (§3 в доке) — иначе λ ничего не делает (поле пустое на
   флагмане). Докажи stderr-инструментацией, что поле наполняется, прежде чем мерить λ.
3. Сборка/бенч/проверка-компиляции — ТОЛЬКО через ./scripts/run_remote.sh
   (--scenarios simple tunel maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --threads 1 --parallel 16, 10k steps дефолт). Локально НЕ
   собирать. Бенчи серийно (не параллелить конкурирующие прогоны в один build-каталог).
4. Всё под флагом, default-off → flagship байт-в-байт. Эффекты с обходом гейти по типу карты
   паттерном *_RANDOM_ONLY (на узких maze/room обход невозможен — штраф навредит).
5. НЕ трогай HM::get / не заводи новый HM Kind. НЕ делай map-type диспатч планера. Никаких
   тихих откатов и локальных «быстрых проверок».
6. «Плюс» засчитывается только вне шума: 3-run median или стабильный знак на нескольких картах
   группы; мелкие ±1-2% на одной карте — шум. Baseline λ=0 держи в каждом свипе.
7. ssh-мониторинг сервера (хост из `.remote_host`, read-only: load/RAM/runs/*.log) разрешён, чтобы
   видеть прогресс; сборку всё равно гони через run_remote.sh.
8. Веди историю в loop_ideas/iterN_*.md (идеи) и iterN_results.md (числа), коммить код+результаты
   каждой итерации.

Начни с чтения доки и текущего кода (movement_heatmap.{hpp,cpp}, epibtx.cpp smart_dist+commit,
config). Затем Шаг 0 (фикс STEP-сбора), затем цикл экспериментов. Поехали.
```

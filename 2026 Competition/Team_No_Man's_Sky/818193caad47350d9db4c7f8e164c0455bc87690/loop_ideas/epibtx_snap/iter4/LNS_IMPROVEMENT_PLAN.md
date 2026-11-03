# iter4 — план улучшения PEPIBTX_LNS: objective + сам LNS

Цель: поднять throughput `PEPIBTX_LNS` на фиксированном стабильном тесте. Две **параллельные**
ветки улучшений:
- **A. Метрика (objective)**, которую LNS максимизирует — чтобы её рост сильнее тянул throughput.
- **B. Сам LNS** — операции, как меняет агентов, рекурсия (рандомизация / стохастическое
  отсечение / adaptive «бросать то, что давно не улучшается»).

Всё под env-флагами `default-off` (byte-identical flagship), стиль файла, C++ с `{}`. Тест —
ТОЛЬКО `run_remote.sh`, rand-C ×3, `--parallel 3 --threads 12`.

---

## 0. Тест-протокол (фиксирован)

```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenarios rand-C \
    --planners PEPIBTX_LNS PEPIBTX_LNS PEPIBTX_LNS --threads 12 --parallel 3 --steps 10000 \
    [--env-sweep LORR_FLAG=val]
```
- **rand-C ×3 реплики через дублирование ПЛАНЕРА** (НЕ сценария!). `--scenarios` дедупится
  (`_resolve_scenarios`→`_dedup`, benchmark.py:2635), поэтому `rand-C rand-C rand-C` схлопнется в 1.
  Реплики даёт `--planners PEPIBTX_LNS ×3` (planners НЕ дедупятся — benchmark.py:2736 «дубликаты НЕ
  удаляются, повторение даёт уникальный test_id»). `--parallel 3` → 3 реплики одной волной;
  `--threads 12` → 12 портфолио-потоков на инстанс (36 ядер из 64). **ВАЖНО:** один cell
  PEPIBTX_LNS rand-C ≈ 16 мин (10k тиков × portfolio-12). N арм × 3 реплики = N×3 cells по ~16 мин
  / 3 параллельных. Держать N арм мало (2-3), чтобы прогон укладывался в ~30-50 мин.
  С `--env-sweep` 2×2=4 арма × 3 реплики = 12 cells ≈ 64 мин — это потолок.
- **Почему rand-C**: внутри-прогонная стабильность CV 0.5% (24817/24810/24688 в разных прогонах),
  большой throughput (~24.8k) → **+1% уже различим** вне шума (iter3 находка: между-прогонная
  дисперсия ~2.5%, поэтому control+treat мерить в ОДНОМ прогоне через `--env-sweep`).
- **Метрика**: `finished tasks` из `logs/benchmark_results_rand-C.csv`, среднее по 3 test_id.
  Вторично — `planner.motion_ratio`, `planner.epibtx.recursion_avg` (видно в CSV).
- **A/B-дисциплина**: всегда сравнивать control vs treat в ОДНОМ прогоне (`--env-sweep FLAG=0,X`),
  иначе сборочно-серверный шум ~2.5% забьёт эффект.

### Baseline (известно, iter3)
| планер/режим | rand-C finished |
|---|---|
| EPIBTX_LNS single (flagship STEP+inherit) | ~24800 |
| EPIBTX_LNS single (SYNC) | 24688 |
| **PEPIBTX_LNS** default (SYNC, parallel_solve от WWW) | **14276** |
| PEPIBTX_LNS full_solve (`LORR_PEPIBTX_FULL_SOLVE=1`) | 17959 |
| STEP-portfolio best-of-12 (`LORR_ASYNC_STEP_PORTFOLIO=12`, independent full solve) | 24810 |

**Вывод-старт:** сам планер `PEPIBTX_LNS` (через `--planners PEPIBTX_LNS`) идёт по SYNC-диспатчу
(`executor_dispatch.cpp:986`) и СИЛЬНО отстаёт от EPIBTX_LNS, потому что (1) не получает
STEP+`op_inherit`, (2) `run_portfolio` использует слабый `parallel_solve`. **Шаг 0 (предусловие):
довести `run_portfolio` до single-quality** — перенести в него уже отлаженный приём из
STEP-portfolio (N НЕЗАВИСИМЫХ полных `EPIBTX_LNS::solve(seed)`, best-of-N), иначе ветки A/B не на
чем мерить. См. §B0.

---

## 1. Как это работает (по коду — источник истины)

### 1.1 PEPIBTX_LNS = portfolio (best-of-N)
`solution/src/planner/epibtx/pepibtx_lns.cpp::run_portfolio` (строки 26-97):
1. `EPIBTX_LNS main(robots, end_time, seed)` — ctor считает `smart_dist_dp` (HM-DP) + `robot_desires` 1 раз.
2. `main.EPIBTX::solve()` — greedy base (без LNS-цикла).
3. `launch_threads(get_config().threads)` (`utils/tools.hpp:13`, простой fork-join) — N потоков,
   каждый в `while(get_now()<end_time)`: копия robots → `EPIBTX_LNS solver(..., shared_dp, shared_rd)`
   (shared-init, DP не пересчитывает) → `solver.parallel_solve(rnd)` → пишет `(score,desires)`.
4. Сортировка по score, **возврат лучшего** (best-of-N).

Под env `LORR_PEPIBTX_FULL_SOLVE=1` (мой фикс, строки 38-72): поток делает один полный
`solver.solve(seed)` вместо `parallel_solve` (но через SHARED dp; всё ещё < single — см. §B0).

### 1.2 Objective (то, что LNS максимизирует)
`EPIBTX::update_score` (`epibtx.cpp:1137-1140`):
```cpp
const int64_t diff = get_smart_dist(r, 0) - get_smart_dist(r, desired);
cur_score += sign * diff * robot_power[r];
```
⇒ `cur_score = Σ_r (smart_dist(r,0) − smart_dist(r,desires[r])) · robot_power[r]`.
- `get_smart_dist(r,x) == smart_dist_dp[r][x]` (O(1) lookup, `epibtx.cpp:1122`).
- `smart_dist` строится в `get_smart_dist_IMPL` (`epibtx.cpp:579-1118`): HM-расстояние ENDPOINT op-пути
  до цели `× ops_size − op`, + опциональные слои (concave-compress RANDOM-only, congestion-Дейкстра,
  stuck-heatmap, tflow, op_weight, мои iter3-knobs). op 0 = WAIT ⇒ `smart_dist(r,0)` = «стоять».
- `robot_power[r]` (`recompute_order_and_power`, `epibtx.cpp:2029-2070`): `((N+1−rank)/(N+1))^exp`,
  exp=3 на {SIMPLE,RANDOM,ROOM,MAZE}, иначе 2; disabled→0.

### 1.3 LNS-рекурсия (где «как меняет агентов»)
`EPIBTX_LNS::try_build(r, counter)` (`epibtx_lns.cpp:57-120`) — destroy/repair с push-chain:
```cpp
for (const uint32_t desired : robot_desires[r]) {     // ops, sorted by smart_dist ASC
    desires[r] = desired;
    to_r = get_used(r);
    if (to_r == -1) {                                  // op свободен
        add_path(r);
        if (consider()) return ACCEPTED;               // score не упал → принять
        else { remove_path(r); desires[r]=old; return REJECTED; }
    } else if (to_r != -2) {                           // конфликт с агентом to_r
        if (curr_visited[to_r]==vc ||                  // уже в текущей цепочке, ИЛИ
            (visited[to_r]==vc && visited_num[to_r]>=revisit) || ...) continue;  // revisit-лимит
        remove_path(to_r); add_path(r);                // вытеснить to_r, поставить r
        res = try_build(to_r, ++counter);              // РЕКУРСИЯ: перестроить вытесненного
        if (res==ACCEPTED) return res;
        if (res==REJECTED) { remove_path(r); add_path(to_r); ... return res; }
        remove_path(r); add_path(to_r);                // откат, пробуем след. op
    }
}
```
- `consider()` (`epibtx_lns.cpp:50-55`): `old_score − 1e-6 <= cur_score` (ход принимается, только если
  глобальный score НЕ упал → монотонный hill-climb).
- `revisit` = `config.planner.epibt.revisit` = **10** (config.hpp:1286): сколько раз агента можно
  вытеснять в одной цепочке. **Главный рычаг глубины/стоимости рекурсии.**
- `visited_counter`/`visited`/`visited_num`/`curr_visited` (`epibtx.hpp:69,99-101`) — anti-cycle.
- `multi_conflict` (default false, config.hpp:1355): альтернатива — собрать ВСЕ блокеры op и
  реплонировать совместно (`build_multi_conflict`), bounded `multi_max_deps=4`/`multi_max_attempts=32`.
- `Randomizer rnd` (`epibtx_lns.hpp:18`) — уже есть; `solve()` его юзает для `shuffle(order)`,
  `parallel_solve` — для выбора случайного `r`. **Готовая точка для рандомизации рекурсии.**

### 1.4 LNS-цикл
`EPIBTX_LNS::solve(seed)` (`epibtx_lns.cpp:144-256`): `EPIBTX::solve()` (greedy base) → `while(time)`:
`shuffle(order)` + `call_epibtx()` (для каждого `r` из order: `try_build(r)`). Опц. `best_incumbent`
(env `LORR_LNS_BEST_INCUMBENT`, default off) сохраняет лучший снапшот.

### 1.5 Операции
`OperationsGenerator` (`operations.cpp:112-199`): генерит ВСЕ `4^depth` комбинаций {F,R,C,W},
фильтрует `verify_operation` (выкидывает «WC» и т.п.), dedup по конечной (поз,напр), сортирует по
weight (FORWARD дорого ценится, WAIT/ROTATE штраф). depth=3 ⇒ ~десятки уникальных op. `robot_desires[r]`
= этот пул, отфильтрованный primitive-lock + сортированный по `smart_dist` (ближе к цели — раньше).

---

## 2. ЗАДАЧА A — улучшить objective (score ↑ → throughput ↑)

Принцип: LNS максимизирует `cur_score`. Если рост score сильнее коррелирует с throughput — LNS
найдёт лучшие планы. Точки правки: `update_score` (1137), `get_smart_dist_IMPL` (579), `robot_power` (2029).

**ВАЖНО (урок iter3):** одношаговый endpoint-score слабо коррелирует с throughput, агрессивная
оптимизация его (portfolio best-of-N) даже вредила. Поэтому A — не «крутить λ», а **переформулировать,
что значит хороший план**. Каждое — A/B на rand-C в одном прогоне; держать только то, что даёт throughput.

### A1. Уже реализовано (iter3, default-off) — до-проверить на rand-C single-прогоном
- `LORR_EPIBTX_OBJ_PATH_PROGRESS_LAMBDA` (+`_RANDOM_ONLY`): per-step forward HM-reduction (не только
  endpoint). iter3: на rand был в пределах шума (мерилось между-прогонами). **Перемерить в ОДНОМ прогоне**
  (`--env-sweep LORR_EPIBTX_OBJ_PATH_PROGRESS_LAMBDA=0,0.5`) — теперь измеритель надёжен.
- `LORR_EPIBTX_OBJ_POWER_FLOOR` / `_UNIFORM_POWER`: взвешивание. Перемерить так же.
- (`follow` отвергнут на туннелях; на rand можно не трогать.)

### A2. Goal-completion вес (throughput = прибытия)
Сильнее ценить агентов, чей op РЕАЛЬНО доводит до цели (early-hit `epibtx.cpp:808-815`:
`poses_path[d]==target`). Идея: в `update_score` добавить бонус `+λ_arrive` если выбранный op
агента попадает в target за горизонт. Флаг `LORR_EPIBTX_OBJ_ARRIVE_BONUS`. Не gameable стоянием
(WAIT на не-цели → 0). Тест rand-C `--env-sweep ...=0,N`.

### A3. Near-goal приоритет в weight
`robot_power` сейчас = priority-rank. Альтернатива: вес ~ близости к цели (агенты у цели → выше вес,
их доведение = быстрый throughput). Флаг `LORR_EPIBTX_OBJ_NEARGOAL_POWER` (вес `= f(1/(1+hm0))`),
gate {RANDOM} как `dist_compress_random_only`. Точка: `recompute_order_and_power:2044-2065`.

### A4. Штраф за «застрянет на след. тике»
op, чей endpoint попадает в клетку, которая на следующем тике будет занята/заблокирована (по
`pos_to_robot_` — статичный снапшот, `epibtx.cpp:118`, byte-exact reversible как в follow). Снимает
«бумажный» прогресс. Флаг `LORR_EPIBTX_OBJ_SOONBLOCK_PEN`. Реверсибельность — только `pos_to_robot_`
(НЕ used_pos, тот LNS-varying — см. iter3 OBJ_SPEC §F2).

### A5. (диагностика) логнуть score↔throughput
Прежде чем крутить — на rand-C сравнить `cur_score` (есть в snapshot-dump / можно вывести в CSV) vs
finished для 4-5 конфигов. Если score растёт, а throughput нет — менять САМУ форму score (A2-A4),
а не коэффициенты. Это закрывает корневой вопрос iter2/3.

---

## 3. ЗАДАЧА B — улучшить сам LNS (операции / рекурсия / рандом / adaptive)

### B0. (предусловие) `run_portfolio` → independent full solve
Перенести в `pepibtx_lns.cpp::run_portfolio` приём из `async_step_planner` (коммит 7011287c):
каждый поток — НЕЗАВИСИМЫЙ полный `EPIBTX_LNS::solve(seed)` (свой dp, полный LNS-loop), best-of-N.
Сейчас `parallel_solve`-от-WWW + shared dp → 14-18k. Цель: довести PEPIBTX_LNS до ≥ EPIBTX_LNS single
на rand-C, чтобы B-идеи мерить от честного baseline. (Либо дать PEPIBTX_LNS STEP+inherit диспатч.)

### B1. Рандомизированная рекурсия (идея пользователя)
В `try_build` в НАЧАЛЕ корневого вызова (или per-thread в portfolio) выбирать random параметры,
меняющие поведение рекурсии — разные потоки исследуют разные стратегии (усиливает best-of-N
разнообразие, чего не хватало на rand-C):
- **random `revisit` per-instance**: вместо фикс. 10 — `rnd.get(lo,hi)` (напр. 2..20) на инстанс
  portfolio. Малый revisit = мелкие быстрые правки, большой = глубокая распутка заторов. Флаг
  `LORR_EPIBTX_LNS_RAND_REVISIT=lo:hi` (разделитель `:`, не `,` — иначе `--env-sweep` его split'нет).
  Точка: revisit-чтение в `try_build:94`. A/B: `--env-sweep LORR_EPIBTX_LNS_RAND_REVISIT=off,2:20`.
- **random порядок перебора ops**: вместо строго `robot_desires[r]` (smart_dist ASC) — с шансом
  переставлять/семплировать первые K. Флаг `LORR_EPIBTX_LNS_RAND_OP_ORDER`. Точка: цикл `try_build:70`.
- **random max-chain-depth**: ограничить глубину push-chain случайным `counter`-капом на инстанс.

### B2. Стохастическое отсечение перебора (идея пользователя)
В push-chain с шансом `p` пропускать ветку (не вытеснять блокера / не пробовать op) — стохастический
prune: дешевле обход, больше итераций LNS-цикла за бюджет, разные инстансы portfolio рубят разные
ветки → разнообразие. Флаг `LORR_EPIBTX_LNS_PRUNE_PROB=p` (default 0). Точка: перед
`remove_path(to_r); add_path(r)` (`epibtx_lns.cpp:99`) — `if (prune && rnd.prob(p)) continue;`.
Риск: слишком высокий p рубит полезные распутки → sweep p∈{0.05..0.3}, мерить throughput.

### B3. Adaptive «бросать то, что давно не улучшается» (идея пользователя)
Трекать per-agent, сколько последних `try_build(r)` не дали improvement (`cur_score` не вырос).
Если агент «глухой» (K раз подряд без прогресса) — реже его выбирать в `call_epibtx`/`parallel_solve`
(скип с растущим шансом) → бюджет уходит на перспективных. Флаг `LORR_EPIBTX_LNS_ADAPTIVE_SKIP`.
Точка: `solve()` LNS-loop (`epibtx_lns.cpp:177-212`) + счётчик улучшений per-r. Близко к worst-first
destroy-order (iter1), но наоборот — отбрасывать безнадёжных.

### B4. Операции (что в пуле / как перебираются)
- **Расширить/сузить пул**: depth-эксперименты (но depth=2 рушил throughput — iter3; depth=4 дороже).
  Скорее — `verify_operation` (`operations.cpp:103-109`): какие op считать «плохими». A/B на
  расширенном/суженном пуле.
- **Больше кандидатов в robot_desires**: сейчас отсортированы по smart_dist; дать LNS пробовать
  не топ-1, а топ-K активнее (связано с B1 random op-order).

### B5. multi_conflict / bargaining (готовые, default-off)
`LORR_EPIBTX_MULTI_CONFLICT=1` (+`multi_max_deps`/`multi_max_attempts`) — совместная реплонировка
ВСЕХ блокеров op вместо одиночного push (`build_multi_conflict`). `bargaining` — anti-ping-pong.
Оба уже в коде — просто прогнать A/B на rand-C (даром, может дать distinct поведение для portfolio).

---

## 4. Порядок работы (итеративно, каждый шаг — A/B на rand-C ×3)
1. **B0** — починить `run_portfolio` (independent full solve) → PEPIBTX_LNS ≥ single. Это честный baseline.
2. **A5** — диагностика score↔throughput на rand-C (4-5 конфигов): растёт ли throughput со score.
3. Параллельно качать **A** (A2 arrive / A3 near-goal / A4 soon-block) и **B** (B1 rand-revisit /
   B2 prune / B3 adaptive). Каждое — отдельный флаг default-off, A/B `--env-sweep FLAG=0,X` в ОДНОМ
   прогоне, держать только throughput-плюс вне шума (>~1% на rand-C стабильном).
4. Лучшие A+B комбинировать (флаги независимы), финальный A/B, фиксировать дефолты.
5. Каждую итерацию — заметки в `loop_ideas/epibtx_snap/iter4/iterN_results.md`, коммит.

## 5. Жёсткие правила
- Все изменения — env-флаг, `default-off` = byte-identical (проверять control-арм == baseline).
- Тест ТОЛЬКО `run_remote.sh`, rand-C ×3, `--parallel 3 --threads 12`, 10k тиков, реальный pDelay,
  `PULL_JSON=0`. A/B — control+treat в одном прогоне (`--env-sweep`).
- Не выдавать шум за успех: rand-C стабилен (CV 0.5%), но между прогонами ~2.5% — мерить within-run.
- Источник истины — код (file:line выше); при сомнении открыть тело функции, не комментарий.

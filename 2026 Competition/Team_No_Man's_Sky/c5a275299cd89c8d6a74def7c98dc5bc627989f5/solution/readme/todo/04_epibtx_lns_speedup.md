# EPIBTX_LNS должен быть ≥ EPIBTX всегда (fulfill-A: LNS не успевает в SYNC_STEP)

**Проблема (юзер + замер).** На fulfill-A (10000 агентов, SYNC_STEP) EPIBTX_LNS **проседает**
относительно чистого EPIBTX: базовый solve + pre-solve съедают бюджет тика, на LNS-свипы почти
не остаётся времени → LNS ≈ или хуже EPIBTX. Подтверждено памятью
`project_epibtx_lns_sync_step_fulfill` (fulfill-A 10k: EPIBTX > LNS −7.9%; на плотном fulfill-B
наоборот LNS +8.2% — знак зависит от того, успевает ли LNS отработать свипы). **Цель: сделать
EPIBTX_LNS ≫ EPIBTX на ВСЕХ картах**, включая крупные warehouse.

## Что УЖЕ есть (не переделывать — проверено по коду)
- EPIBTX_LNS **уже наследуется** от EPIBTX: `class EPIBTX_LNS : public EPIBTX`
  ([`epibtx_lns/epibtx_lns.hpp:14`](../../src/planner/epibtx_lns/epibtx_lns.hpp)).
  `EPIBTX_LNS::solve()` сперва зовёт базовый `EPIBTX::solve()`
  ([`epibtx_lns/epibtx_lns.cpp:297`](../../src/planner/epibtx_lns/epibtx_lns.cpp)) — строит
  initial-решение, — затем крутит LNS-свипы (`epibtx_lns.cpp:356-376`,
  `while (!skip_loop && get_now() < end_time)`). Идея «LNS наследует EPIBTX и добавляет шаги»
  **уже реализована** → фокус задачи строго на СКОРОСТИ, не на реструктуризации.
- Подготовка УЖЕ частично параллельна на `threads_` потоках: `init_smart_dist_dp`
  ([`epibtx/epibtx.cpp:958-995`](../../src/planner/epibtx/epibtx.cpp), `launch_threads` :990) и
  `init_robot_desires` (`:997-1067`, :1067). **Серийны:** `init_seed_desires` (`:907` — пишет в
  shared `used_pos`/`used_edge`), baseline solve-loop
  ([`epibtx/epibtx_solve.cpp:139-153`](../../src/planner/epibtx/epibtx_solve.cpp)), LNS-loop
  (`epibtx_lns.cpp:356-376`).
- `PEPIBTX_LNS` ([`pepibtx/pepibtx_lns.cpp:65`](../../src/planner/pepibtx/pepibtx_lns.cpp)) —
  портфель N независимых EPIBTX_LNS на `config.threads` потоках (best-of-N), каждый внутри серийный.

## Рычаг 1 — многопоточность подготовки/решения
- `launch_threads` ([`utils/tools.hpp:12-27`](../../src/utils/tools.hpp)) **спавнит+джойнит
  `std::thread` на КАЖДЫЙ вызов — пула НЕТ.** На каждом тике init дважды спавнит `threads_`
  потоков → накладные расходы. Кандидаты: переиспользуемый thread-pool; параллелить больше фаз;
  срезать pre-solve (tflow+dijkstra забирают ~30% бюджета —
  [`executor/async_step_planner.cpp:567-590`](../../src/executor/async_step_planner.cpp)), чтобы
  LNS получил больше времени.
- baseline `EPIBTX::solve()` серийный — на 10k агентов это основная фикс-цена перед LNS.
  Распараллелить seed/baseline трудно (общие reservation-таблицы), но можно ускорить init/seed,
  чтобы LNS стартовал раньше и успел больше свипов.

## Рычаг 2 — ускорить `get_used()` (~56% hot-path по perf-loop)
- `EPIBTX::get_used(r)` ([`epibtx/epibtx.cpp:129-203`](../../src/planner/epibtx/epibtx.cpp)): на
  каждый пробный ход читает `used_pos(to_pos,depth)` + до 6 рёбер `used_edge(edge_id,depth)`
  (`get_forward_edges6`), O(depth×7) **scatter-чтений** по `Matrix<uint32_t>` (`epibtx.hpp:130-134`,
  значение = robot_id, −1 = свободно, −2 = мульти-конфликт). `add_path`/`remove_path`
  (`epibtx.cpp:205-348`) — симметричные записи + инлайн `get_forward_edges6`. Вызывается на
  КАЖДУЮ кандидат-операцию каждого робота каждый свип (главный hot-loop).
- ⚠ perf-loop УЖЕ закрыл негативом prefetch и авто-SIMD (scatter/memory-latency-bound, не
  compute-bound) — см. [`01_what_to_try.md`](01_what_to_try.md). Поэтому микро-опт бесполезен;
  нужна **смена структуры данных**:
  - **(a) bitset-occupancy** — занятость по (cell,depth)/(edge,depth) битмаской: conflict-чек =
    `AND`/`test`, cache-dense. Но bitset даёт «занято?», не «кем» (для push-chain нужен owner) →
    гибрид: bitset быстрый fast-reject + owner-матрица только когда занято.
    ⚠ **ЗАКРЫТО НЕГАТИВОМ** (задача 11, память [[project_epibtx_lns_speedup_occ_gate]]):
    occ-bitset реализован byte-identical, но прод-скорость нейтральна (`get_used` memory-bound,
    однако данные уже в кэше; «замедление» DEFAULT = alloc-артефакт fresh-ctor) — вариант убран
    из кода. Актуальные строчные ссылки: LNS-loop теперь `epibtx_lns.cpp:499-522`.
    Направление «сократить работу свипа вместо ускорения примитивов» —
    [17_lns_sweep_count.md](17_lns_sweep_count.md).
  - **(b) инкрементальный кэш конфликта** (юзер) — поддерживать овнера/счётчик так, чтобы
    `add_path`/`remove_path` стали дороже, а `get_used` приблизился к O(1).
  - (c) хеш — вероятно хуже (dense-Matrix уже O(1); хеш добавит cache-miss/variance).

## Тест-протокол
- Главная цель — **fulfill-A** (крупная): EPIBTX_LNS vs EPIBTX в SYNC_STEP, 10k тиков, реальный
  pDelay. Threading крупной карты: `--parallel 1 --threads 16` (инвариант). Юзер допускает
  `--parallel 4 --threads 16` на сервере (96 ядер / 192 ГБ) для повторов — **подтвердить по RAM**
  (4 инстанса fulfill одновременно), иначе серийно.
- Регрессия: НЕ должно просесть на малых simple/tunel/maze-A/B+room-A/B+rand-A/B/C/D (`--parallel 16 --threads 1`) и на
  плотных fulfill-B/iron. Сверять `finished` с [`BENCHMARK_BASELINES.md`](../../../BENCHMARK_BASELINES.md);
  вывод «лучше/быстрее» только вне шума (крупные 1-run 1-3% → 3-run median).
- **Корректность ПЕРВЫМ делом:** новая структура (bitset/кэш) обязана давать идентичный
  `finished` / детерминированную траекторию на simple/maze-A/B+room-A/B+rand-A/B/C/D vs текущая (расхождение = баг).
- Всё под флагом, default-off (reversible); правки гейтить как принято.

**Связанное:** память `project_epibtx_lns_improvement_campaign`,
`project_epibtx_lns_sync_step_fulfill`, `project_epibtx_lns_mt_state`; идеи —
[`loop_ideas/epibtx_lns_improve/`](../../../loop_ideas/epibtx_lns_improve/); perf-разбор get_used
(SIMD/prefetch негатив) — [`01_what_to_try.md`](01_what_to_try.md).

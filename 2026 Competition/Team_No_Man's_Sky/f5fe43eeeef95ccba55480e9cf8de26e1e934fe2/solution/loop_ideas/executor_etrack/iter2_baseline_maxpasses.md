# Executor E-track loop — iter2: корректный baseline + первый tuning-эксперимент

Дата: 2026-06-29. Ветка `execution-1/priority-tpg-tuning` (переименована с delay-aware-stop-gate —
EXEC-02/03 отвергнут, см. iter1).

## Корректный dev-baseline (честно, краш-ячейки исключены из обеих сторон)

PRIORITY_TPG vs DEFAULT executor (MSEPIBTX(3) mode=DEFAULT, TOPK_HUNGARIAN_GREEDY, GG ENABLE, 10k, p64t1):

| группа | DEFAULT | PTPG | Δ% |
|---|---:|---:|---:|
| simple | 736 | 792 | +7.61% |
| tunnel | 1689 | 1856 | +9.89% |
| maze | 5500 | 5464 | −0.65% (flat, шум ±7-14%) |
| room | 16248 | 17025 | +4.78% |
| rand | 28663 | 33711 | **+17.61%** (доминанта) |
| **TOTAL** | **52836** | **58848** | **+11.38%** |

**PTPG выигрывает везде кроме maze (flat).** «Проигрыши» simple/tunnel в черновом подсчёте =
артефакт (упавшие PTPG-ячейки считались 0). Полный разбор → readme/executor/results.md.

## Краш MSEPIBTX — вердикт: толерируем, не рабит-холим

SIGSEGV в `straple::MSEPIBTX` ctor (malloc), ОБА executor'а (~3% ячеек), интермиттентно
(ASAN-репро simple-2/tunnel-4 НЕ воспроизвёл). Планерный баг (heap), вне executor-задачи, на E-track
planner=TFOG → не влияет. Исключаем краш-ячейки из агрегатов.

## Веса priority уже env-конфигурируемы (config.cpp:490-499)

`LORR_PRIORITY_TPG_{DIST,STAGED,AGE,DELAY}_WEIGHT`, `_MAX_PASSES`, `_SWAP_CHECK`, `_USE_HM`,
`_CHAIN_BONUS`, `_RANDOM_TIE`. Дефолты: dist=100 staged=1 age=10 delay=50 max_passes=2 (config.hpp:2353).
Свип без пересборки через `--env-sweep`. Уже settled (research, GREEDY-frame): swap_check/chain_bonus/
use_hm/random_tie — нейтрал/негатив. UN-swept на ЭТОМ (top-scheduler) фрейме: dist/staged/age/delay/max_passes.

## Эксперимент 1 (running, bz0xfg1kk): max_passes ∈ {2,3,4} на dense

Гипотеза: больше fixpoint-проходов → длиннее цепочки contention резолвятся → на congested rand
(11827 downgrade-errors на rand-C) больше агентов находят свободную клетку → throughput↑. mp=2 =
within-run baseline (чистое сравнение, без between-run шума). Цена: ~2x fixpoint-compute (executor
<2% тика → дёшево). Research-намёк: «max_passes=2 уже предотвращает thrashing» (GREEDY-frame) — проверяем на top-frame.
Решение: если rand двигается вне шума (>1.5%) и нет регресса по группам — закрепляем; иначе мёртвый knob → следующий knob (age/dist).

# Почему multi-pass (4 прохода по агентам) сильно улучшает скор EPIBTX

**Статус:** открытый вопрос (механизм). Эмпирически подтверждено что multi-pass критичен
(single-pass −19%), но ПОЧЕМУ именно — не до конца понято. Нужно докопаться до механизма.

## Задача
EPIBTX в STEP/SYNC persistent-пути делает несколько проходов `solve()` по всем агентам
(`planner.epibtx.solve_passes` дефолт **4**, score-gated early-stop). Выяснить **ПОЧЕМУ** доп-проходы
дают +19% throughput vs одного прохода — что именно улучшается между проходами и почему один проход
(даже с тем же бюджетом) даёт сильно худший план.

## Что известно по коду (`planner_dispatch.cpp:799-818`)
```
EPIBTX::solve();                       // pass 1 (при op_inherit — warm-start-СМЕЩЁННЫЙ к прошлым desires)
if (op_inherit) recompute_objective_unbiased();   // снять bias: init_smart_dist_dp()+init_robot_desires(),
                                                   //   desires/used_pos/used_edge СОХРАНЯЮТСЯ (epibtx_score.cpp:592)
for (pass=1; pass<max_passes; pass++) {            // до 3 доп-проходов
    EPIBTX::solve();                               // visited_counter++, re-build агентов поверх reservations
    if (cur_score <= prev_score + 1e-9) break;     // early-stop когда перестало улучшать
}
```
- `cur_score` — монотонный hill-climb objective бэктрекера (`cur_score += diff·robot_power`,
  epibtx.cpp). `clear()` сбрасывает в 0, `solve()` — НЕТ → между проходами score только растёт
  (бэктрекер принимает лишь улучшающие ходы).
- Каждый доп-проход переразбирает агентов поверх резерваций прошлого прохода и ищет лучшие desires.

## Эксперименты (2026-06-26, planning-6, флаг `LORR_EPIBTX_SINGLE_PASS=1`)
Within-run A/B sp=0 (default 4-pass) vs sp=1 (форс 1 прохода, обходя op_inherit-floor). Архивы
`bench_results/passes_*/`, разбор `solution/readme/planners/epibtx_solve_passes_2026-06-26.md`.

| карта | sp=0 | sp=1 | Δ throughput | solve_ms 0→1 | recursion 0→1 |
|---|---:|---:|---:|---|---|
| EPIBTX small ALL Σ29 (×2 прогона) | 67014/67241 | 54240/54146 | **−19.3%** (разброс 0.4%) | 3.4→2.7 (maze-A/B+room-A/B+rand-A/B/C/D 11→9) | maze-A/B+room-A/B+rand-A/B/C/D 1729→499 |
| EPIBTX fulfill-A (10000) | 19935 | 18732 | −6.0% | 97→51 (~2×) | — |
| EPIBTX fulfill-B (5000) | 30052 | 30487 | +1.4% (нейтрал) | 43→25 | — |
| EPIBTX_LNS small (double_base 0→1) | 82760 | 82696 | −0.1% (нейтрал) | budget-bound | maze-A/B+room-A/B+rand-A/B/C/D 408→639 |

**Ключевые факты для механизма:**
- Один проход экономит solve_ms мизерно (~18% на maze-A/B+room-A/B+rand-A/B/C/D), но throughput −19% → **доп-проходы дёшевы и
  очень ценны** (score-gated early-stop добавляет ~2мс на сошедшихся картах).
- recursion ×3.5 меньше при 1 проходе (1729→499) — один проход делает гораздо меньше backtracking.
- Вред шкалируется с координацией: maze-A/B+room-A/B+rand-A/B/C/D −19% ≫ fulfill-A −6% ≫ fulfill-B нейтрал (navigation-limited).
- Для EPIBTX_LNS второй baseline нейтрал — там рефайн делают LNS-свипы, а не baseline-проходы.

## Гипотезы для проверки (контр-эксперименты)
1. **Bias vs итерации.** pass1 при op_inherit смещён warm-start'ом (inertia к прошлому плану);
   recompute снимает bias. Гипотеза: основной выигрыш — от снятия bias + ≥1 unbiased прохода, не от
   количества. **Контр-эксп:** sp=1 с `op_inherit=0` (чистый unbiased 1 проход) vs sp=1 с op_inherit=1.
   Если unbiased-1-pass ≈ multi-pass → дело в bias; если всё равно хуже → дело в итеративном рефайне.
2. **Где плато по числу проходов.** Свип `LORR_EPIBTX_SOLVE_PASSES=2,3,4,6` (within-run) → найти где
   throughput выходит на плато (gated → на простых 2 хватает, на maze-A/B+room-A/B+rand-A/B/C/D больше). Уже было: 2→4 дало
   maze-A/B+room-A/B+rand-A/B/C/D +3.9% (2026-06-14), p6 не добавлял.
3. **Кривая score(pass).** Залогировать `get_score()` после каждого прохода по сценариям → где быстро
   сходится (simple/tunnel), где ползёт (dense rand). Подтвердит «maze-A/B+room-A/B+rand-A/B/C/D under-converged за 1 проход».
4. **Локализация.** maze-A/B+room-A/B+rand-A/B/C/D −19.6% ≫ simple −12.4% — на плотных rand рефайн критичнее. Разложить по
   rand-A/B/C/D (high-agent) — там ли весь вред.

## Связь
- Флаг: `LORR_EPIBTX_SINGLE_PASS` (config.hpp:746, planner_dispatch.cpp:804), PR #7 (planning-6).
- Механика passes: [[project_solve_passes_mechanics]] (memory) + `epibtx_solve_passes_2026-06-26.md`.

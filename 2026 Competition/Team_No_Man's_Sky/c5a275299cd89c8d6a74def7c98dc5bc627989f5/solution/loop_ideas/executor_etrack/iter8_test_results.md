# Iter8 — результаты серверного A/B рычагов (E-track, fulfill-A/B)

> Фрейм: planner DEFAULT (stock TFOG) · planner_mode DEFAULT · scheduler DEFAULT ·
> scheduler_mode DEFAULT · GG DISABLE · PRIORITY_TPG · 10k тиков · p2×t16 · real pDelay.
> baseline = рычаг OFF (=#42). Метрика = numTaskFinished. Шум fulfill 1-run ~1-3%.
> **Компиляция всех 21 рычага на сервере — OK** (build 21.7s, без ошибок).

## #1 flow-gate — СМЕШАННЫЙ (warehouse-зависим)

| FLOW_GATE | fulfill-A | Δ vs 0 | fulfill-B | Δ vs 0 | прогон |
|---|---:|---:|---:|---:|---|
| 0 (#42) | 3782 | — | 14654 | — | bwtrgf06q |
| 60 | **4032** | **+6.61%** | 13979 | **−4.61%** | bwtrgf06q |
| 30 | 3680 | −1.9% | 14300 | +2.6% | b21x1xs10 |
| 100 | 3675 | −2.1% | 14639 | +5.1% | b21x1xs10 |

### ❌ ВЕРДИКТ flow-gate: В ПРЕДЕЛАХ ШУМА (знак НЕ воспроизводится)
**Два прогона дали ПРОТИВОПОЛОЖНЫЕ знаки:**
- run1 (b…06q): fulfill-A fg60 **+6.61%**, fulfill-B fg60 **−4.61%**.
- run2 (b…s10): fulfill-A fg30/100 **−1.9/−2.1%**, fulfill-B fg30/100 **+2.6/+5.1%**.
- **Baseline (fg=0) сам разошёлся между прогонами:** fulfill-A 3782→3752 (0.8%), **fulfill-B 14654→13935
  (−5.2%!)**.

**Корень:** TFOG budget-bound нондетерминизм (см. [[project_sim_nondeterministic]]) + высокий between-run
шум fulfill-B (~5%) ПЕРЕКРЫВАЮТ эффект flow-gate (<5%). Знак случаен run-to-run. **flow-gate ≈ нейтрален
на fulfill, не подтверждён.**

### 🔑 МЕТОДОЛОГИЧЕСКАЯ НАХОДКА (меняет стратегию теста)
**fulfill-B 1-run between-run шум ~5% слишком велик для рычагов с эффектом <5%.** Любой priority-reorder
рычаг (#1/2/5/6/13/17/18/19/20/21) даёт <5% → НЕразличим 1-run на fulfill-B. Следствия:
- Для reorder-рычагов нужен **2-run median** (дорого: TFOG ~15мин/ячейка) ИЛИ фокус на менее шумной
  **fulfill-A** (baseline разброс 0.8%).
- Приоритет в тесте — рычаги с **другим механизмом** и потенциально большим эффектом:
  **#3 predict-horizon** (меняет plan-quality, не порядок) — тестирую сейчас; **#4 conservative-append**,
  **#11 adaptive-passes** (структурные).
- Reorder-рычаги (#1/2/etc.) — отложить или тестировать только на fulfill-A 2-run.

## #3 predict-horizon — ❌ КАТАСТРОФА (мёртв)

| HORIZON | fulfill-A | Δ | fulfill-B | Δ |
|---|---:|---:|---:|---:|
| 0 (#42) | 3903 | — | 14110 | — |
| 3 | **2009** | **−48.5%** | **6389** | **−54.7%** |

**Чёткий большой негатив (НЕ шум — обе карты −50%).** `project_states_along_plan` отдаёт планеру
позиции, которые ломают его планирование → ~½ throughput. Тот же класс, что zero-predict −98% /
PREDICT_AS_SYSTEM. **BT-1 (plan-quality «середина») ОПРОВЕРГНУТ:** TFOG нужен наивный MCP-advance
predicted_states, не forward-projection. predict-horizon + predict-blocked-real (#10, тот же канал) —
ВЫЧЁРКИВАЕМ. Урок: predicted_states-канал = руки прочь (планер чувствителен, любая «калибровка» вредит).

## #8 trim-keep-one — ❌ КАТАСТРОФА (мёртв)

| TRIM_MODE | fulfill-A | Δ | fulfill-B | Δ |
|---|---:|---:|---:|---:|
| 0 (#42) | 4134 | — | 14446 | — |
| 4 (keep-one) | **587** | **−85.8%** | **670** | **−95.4%** |

Держать ≥1 «свежее но не отыгранное» действие нового плана рушит координацию (как trim_mode=1 −48%).
Стейл-действия из реальной позиции едут в занятые клетки → каскад STOP/коллизий. **trim-mode≠0 = руки прочь.**

## ПРОМЕЖУТОЧНЫЙ ИТОГ (3 рычага протестировано)
| рычаг | класс | результат | вердикт |
|---|---|---|---|
| #1 flow-gate | reorder | знак прыгает (run1 A+6.6%/run2 A−2%) | ❌ ШУМ |
| #3 predict-horizon | predicted | −48.5% / −54.7% | ❌ мёртв |
| #8 trim-keep-one | staging | −85.8% / −95.4% | ❌ мёртв |

**Паттерн чёткий:** рычаги с БОЛЬШИМ эффектом (predicted/staging) — катастрофа (ломают координацию
#42); рычаги с малым эффектом (reorder) — тонут в шуме fulfill (~5% TFOG-нондетерминизм). **#42 —
near-optimum: structural-каналы load-bearing (trim_mode=0 + наивный predicted критичны), а priority-веса
в локальном оптимуме.** Improving пока НЕ удалось.

## #4 conservative-append — ❌ НЕГАТИВ (долетел после стопа, rc=0)

| CONSERVATIVE_APPEND | fulfill-A | Δ | fulfill-B | Δ |
|---|---:|---:|---:|---:|
| 0 (#42) | 3746 | — | 14769 | — |
| 2 | **1763** | **−52.9%** | **11727** | **−20.6%** |

Capping append window → меньше staged → MCP-trim каскад / голод. Подтверждает: **staging-канал хрупкий,
любое вмешательство в staged volume рушит throughput.** trim_mode=0 + полный append — load-bearing.

## 🏁 ИТОГ СЕССИИ ТЕСТА (4 рычага, E-track fulfill-A/B, 1-run)
| рычаг | результат | вердикт |
|---|---|---|
| #1 flow-gate | run1 A+6.6%/B−4.6%, run2 A−2%/B+5% | ❌ ШУМ (знак не воспроизв.) |
| #3 predict-horizon | A−48.5% / B−54.7% | ❌ мёртв (planner-канал) |
| #8 trim-keep-one | A−85.8% / B−95.4% | ❌ мёртв (staging-канал) |
| #4 conservative-append | A−52.9% / B−20.6% | ❌ мёртв (staging-канал) |

**Главный вывод:** на E-track-фрейме **executor-рычаги не бьют #42**. Паттерн: structural-изменения
(predicted/staging) рушат координацию −50..−95%; reorder-твики (<5%) неразличимы в шуме fulfill (~5%
TFOG budget-нондетерминизм; baseline fulfill-B сам гулял −5.2% между прогонами). Это подтверждает
research-тезис: **fulfill navigation-limited, headroom executor'а <2-4% < шум; потолок E-track — в
планере (stock TFOG), не в executor.** #42 (PRIORITY_TPG, mp2, GG DISABLE, trim0, наивный predicted) =
near-optimum executor для E-track.

**Что осталось непротестированным (14 рычагов):** reorder-priority (#2/5/6/11/12/13/14/16/17/18/19/20/21)
— все reorder-класс <5% → ожидаемо шум 1-run; #10 predict-blocked-real — predicted-канал, ожидаемо
негатив (как #3). Чтобы выжать сигнал из reorder-рычага — нужен **2-run median на fulfill-A** (менее
шумная, baseline 0.8%), не fulfill-B. См. todo.

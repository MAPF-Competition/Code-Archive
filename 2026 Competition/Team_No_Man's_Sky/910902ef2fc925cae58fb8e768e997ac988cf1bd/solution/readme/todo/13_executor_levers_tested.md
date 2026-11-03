# Executor E-track рычаги — реализовано 21, протестировано 4 (executor near-optimum)

> Снимок 2026-06-30. Рычаги в main (ветка `execution-2/predicted-states-calibration`, FF-merged),
> все default-OFF (byte-identical при off). Полный контекст:
> [iter6](../../loop_ideas/executor_etrack/iter6_implemented_levers.md) (что реализовано + флаги),
> [iter7](../../loop_ideas/executor_etrack/iter7_test_matrix.md) (тест-матрица + magnitude-принцип),
> [iter8](../../loop_ideas/executor_etrack/iter8_test_results.md) (результаты тестов).

## Сделано
- **21 executor-рычаг** под env-флагами default-OFF (byte-identical при off — 6 агент-ревью + holistic
  compile-sanity + semantic-верификация; 2 реальных бага пойманы+исправлены: L3 resize-overflow,
  #20 lookahead row-wrap). Компилируется на сервере; baseline (всё off) = #42.
- **Протестировано 4 рычага** на E-track (fulfill-A/B, 1-run, p2×t16):
  flow-gate=**ШУМ**, predict-horizon=**−50%(мёртв)**, trim-keep-one=**−86/−95%(мёртв)**,
  conservative-append=**−53/−21%(мёртв)**. Все 3 structural-рычага = катастрофа, reorder = шум.
- **Вывод:** executor-рычаги НЕ бьют #42. Structural-изменения (predicted/staging) рушат координацию;
  reorder-твики тонут в шуме fulfill (~5% TFOG budget-нондетерминизм; baseline fulfill-B сам гулял −5.2%
  между прогонами). **#42 = near-optimum executor для E-track; потолок — в планере.**

## Продолжить (по приоритету)
1. **⚠ ГЛАВНОЕ — потолок E-track в ПЛАНЕРЕ, не executor.** Тесты: на stock TFOG executor-рычаги дают
   <2-4% < шум. Реальный headroom — planner/combined (EPIBTX_LNS +16.9% на fulfill апгрейдом планера).
   Если цель — throughput, докручивать планер/scheduler, а не executor (#42 уже хорош).
2. **Если давить executor — 2-run median на fulfill-A** (НЕ fulfill-B: шумит ~5%; fulfill-A baseline
   0.8%). Кандидаты: flow-gate(str 60-100), adaptive-passes(#11), near-goal(#13 val 500+),
   momentum(#17 300+), jam/deadend/lookahead(#18/19/20 значения 300-2000 — magnitude-принцип в iter7).
   ROI низкий vs planner-трек.
3. **Вычеркнуто (подтверждённый негатив, НЕ тестировать):** predicted_states-канал #3/#10 (планер
   ломается −50%); ВСЕ staging-рычаги — #8 trim_mode=4 (−86/−95%), #4 conservative-append (−53/−21%):
   staging-volume любой → каскад MCP-trim, рушит координацию.

## Код-статус
Все рычаги default-OFF → flagship #42 не затронут. Безопасно в main (env-флаги для будущих
экспериментов). Код: `solution/src/executor/executor_priority_tpg_policy.cpp` + `config.hpp`/`config.cpp`
(поля PriorityTpgConfig + parse + env-helpers) — легко вычистить по флагам при желании.

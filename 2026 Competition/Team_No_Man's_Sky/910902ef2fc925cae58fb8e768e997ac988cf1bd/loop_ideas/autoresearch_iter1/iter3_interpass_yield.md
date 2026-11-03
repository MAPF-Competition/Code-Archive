# Autoresearch iter1 → iter3: inter-pass yield-rotation (deep build_impl, rand queue-block)

> **СТАТУС: КОД ОТКАЧЕН 2026-06-12.** Эксперимент flat на rand → `epibtx.cpp`/`epibtx.hpp`
> вернулись в чистый флагман, флаги `LORR_EPIBTX_INTERPASS_YIELD*` удалены (и из
> `stuck_resolution.md`). Заметка — история (дизайн, sign-fix, результат), кода в дереве нет.

После 2 промахов dense (zero-predict, free-op congestion) — юзер выбрал «глубокий
solver-рерайт». Запущен design-спринт (5 агентов): диагноз rand-wait причины → 3
механизма → синтез.

## Диагноз (decisive, code+EXEC_DIAG)
Доминирующая причина rand-WAIT = **priority-gate queue-block** (epibtx.cpp build_impl,
out==3): агент r откатывается в WAIT, когда блокер to_r имеет priority ≤ inheritance
(= ближе к цели или равно) → push рефьюзится → r ждёт за лидером. WAIT_RETRY гоняет
ТОТ ЖЕ tail-first retry_order N раз с одним глобальным toggle (g_force_top_inheritance)
→ фиксированная пробка. EXEC_DIAG (run_rand-C логи): все ожидания «blocked by agent» /
«conflicts with resolved agent» — линейное queuing, НЕ swap/ring. Циклы (IN_CURR_CHAIN)
= maze/tunnel-рычаг, не rand. **ВАЖНО:** WAIT_RETRY УЖЕ применяет max-push
(g_force_top_inheritance=0) и агенты ВСЁ РАВНО ждут → значительная часть rand-затора
ГЕНУИННАЯ (никто не может двинуться). Recommended mechanism honest ~50% flat.

## Механизм (LORR_EPIBTX_INTERPASS_YIELD, default 0 = off, byte-identical)
Между WAIT_RETRY-проходами: (1) флагнутых gate-WAITer'ов (out==3 → WAIT) в НАЧАЛО
retry_order (per-pass stable_sort: flagged first, priority desc); (2) для них
inheritance_priority ПОНИЖАЕТСЯ на bounded yield = base·(pass+1) → расширяет окно
вытеснимых, позволяя push'нуть близких лидеров; (3) per-build SCOREGUARD: откат
yielded-accept'а, если cur_score ухудшился (crash-safe: re-WAIT только если клетка
свободна, иначе re-commit accepted-op).
Флаги: _INTERPASS_YIELD, _BASE(2), _RANDOM_ONLY(1), _SCOREGUARD(1).

## ★ КРИТИЧЕСКАЯ находка кодера (sign-fix): синтез ОШИБСЯ в знаке
Синтез-спека говорила `inheritance_priority = priority + yield`. Кодер проверил ПО
КОДУ: priority = расстояние-до-цели (меньше=ближе), gate рефьюзит при
`to_r.priority <= inheritance`, g_force_top=0 пушит всех. Значит чтобы push'нуть
БЛИЗКОГО лидера (малый priority), inheritance надо ПОНИЗИТЬ, не повысить. `+yield`
сделал бы gate строже (обратный эффект). Реализовано `priority − yield` clamp[0,own].
Урок: спека агента может врать; код — истина (поймано code-reading'ом, не текстом).

## Почему может сработать (vs 2 промаха)
Targets RIGHT population: no-free-op gate-WAITers (агенты БЕЗ свободного op, ждут/пушат)
— ровно то, что 2 прошлых attempt'а (free-op choosers) НЕ трогали. Per-pass reorder
ломает фиксированную пробку; bounded yield (vs all-or-nothing g_force_top) — мягче,
SCOREGUARD страхует от net-negative reshuffle (вытеснение близкого high-power лидера).

## Honest odds
~40-50% flat (синтез). Targets priority-gate ПОЛОВИНУ queue-block; другая половина =
get_used==−2 multi-overlap (нет одного pushable блокера) = off multi_conflict, вне scope.
Даже идеальный фикс gate-половины оставит часть 0.24 planned_wait. WAIT_RETRY уже
max-push → много затора генуинного.

## Bench
`--env-sweep LORR_EPIBTX_INTERPASS_YIELD=0,1` simple/tunel/dense (RANDOM_ONLY → активен
только rand-A/B/C/D; остальные byte-identical валидируют off-path). PULL_JSON=0.
Acceptance: rand >+3% вне шума → keep + свип base; flat/regress → rollback (default-off)
+ честный вывод (rand-ceiling генуинный, 3 промаха) → solve_passes=4 или large-map pivot.

## Результаты — FLAT на rand (3-й промах dense)
Бенч `INTERPASS_YIELD=0,1` simple/tunel/dense (PULL_JSON=0). Собралось, без крашей/
ассертов (signal-capture в рекурсии + crash-safe scoreguard работают). RAND (активный набор):
| rand-A | rand-B | rand-C | rand-D | dense net |
|---:|---:|---:|---:|---:|
| +2.4% | −0.1% | −2.1% | −0.2% | −0.2% |

FLAT (net ~0, в полосе ±3-5% rand-шума). Не-RANDOM «разницы» (tunel +9.3% от tunnel-12
0.005→0.044, tunnel-20 0.006→0.037) — run-to-run шум приколлапсных, фича там ВЫКЛ
(RANDOM_ONLY), не эффект. Механизм корректен, таргетит правильную популяцию, но потолок
не двигает — диагноз был прав: WAIT_RETRY уже max-push, rand-затор генуинный.

## ★ МЕТА-ВЫВОД: dense/rand-потолок ИСЧЕРПАН (3 принципиальных промаха + диагноз)
- zero-predict −40%, free-op congestion flat/neg, inter-pass yield flat. Все принципиальны,
  корректны, таргетили разные точки (predict-стейт, free-op-выбор, gate-WAITer push).
- Диагноз доказал ПОЧЕМУ: rand-затор генуинный (full-push уже применён WAIT_RETRY),
  + солвер несёт ~40 env-экспериментов (почти все off = пробованы). Priority-PIBT у
  локального оптимума на open rand 37%.
- ВЫВОД: бросать new-code в dense — доказанно futile. Реальный незашипленный dense-выигрыш
  = solve_passes=4 (+11-12%, кноб). Реальный НЕИССЛЕДОВАННЫЙ headroom = large-map
  scheduler greedy-heap (n≥2000, congestion-blind, frozen dp — диагностировано в
  scheduler-ideas, НЕ off-эксперимент). Дохлые флаги (zero-predict/freeop/interpass) —
  все default-off, кандидаты на rollback в чистый флагман.

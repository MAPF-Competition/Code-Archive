# Autoresearch iter1 → реализация: free-op congestion-band selection

> **СТАТУС: КОД ОТКАЧЕН 2026-06-12.** Эксперимент flat на dense → `epibtx.cpp` вернулся в
> чистый флагман, флаг `LORR_EPIBTX_FREEOP_CONGEST_BAND` удалён. Заметка — история (что
> пробовали + результат), кода в дереве нет.

После того как период-кандидат отброшен (юзер: «хуйня»; данные подтвердили: global
period регрессит dense −36% при p2), а EPIBTX-dense scoring-кнобы оказались
dead-end (gait_tiebreak dense +1.2% шум; rotation_overhead 0.83 — СИМПТОМ затора,
не scoring-проблема), юзер выбрал **risky build_impl new code** против настоящего
dense-потолка = reservation-конфликтного затора (planned_wait 0.24, congestion-wait 0.88).

## Механизм (флаг `LORR_EPIBTX_FREEOP_CONGEST_BAND=Δ`, default 0 = off, байт-в-байт)
Точка: `build_impl` op-цикл, момент ПЕРВОГО свободного op (`get_used == -1`,
[epibtx.cpp:1507](../../solution/src/planner/epibtx/epibtx.cpp:1507)).
Вместо немедленного accept лучшего-по-smart_dist свободного op — сканируем
`robot_desires` в полосе `[s0, s0 + Δ·ops_count]` (Δ HM-уровней; robot_desires
отсортирован ↑ по smart_dist, op0=WAIT исключён) и среди СВОБОДНЫХ ops выбираем
тот, чей путь проходит через наименее загруженный коридор.

**Прокси congestion (self-contained, новый):** corridor_contention = число клеток
op-пути `poses_path[d]`, зарезервированных в `used_pos` на СМЕЖНЫХ depth (d±1)
другими агентами. Высокое = «протискиваюсь через коридор, который другие проходят
в соседние моменты» (near-miss edge/swap). Низкое = тихое пространство.

**Почему не scoring-кноб:** scoring (dijkstra/stuck) влияет на ORDER через
compressed-штраф; здесь — ПРЯМОЙ выбор среди уже-feasible ops по ЖИВОЙ
reservation-плотности (некомпрессированной), только когда op свободен.

**Почему low-risk:** не трогает push/rollback/recursion. Только меняет КАКОЙ из
свободных ops принять. `get_used` read-only; транзитные `desires[r]=cand`
перезаписываются финальным `chosen` до `add_path`; journaled v_prev (выше в цикле)
восстановит rollback корректно. Δ=0 → блок пропущен → байт-в-байт флагман.

## Гипотеза
Маршрутизация агентов через тихие коридоры (в пределах Δ HM-уровней, т.е. без
жертвы прогресса) → меньше downstream reservation-конфликтов → меньше
congestion-waits на след. pass/boundary. Δ bound'ит жертву дистанции.

## Bench plan
`--env-sweep LORR_EPIBTX_FREEOP_CONGEST_BAND=0,1,2,3` на simple/tunel/dense
(одобренный набор, threads 1, parallel 16, 10k тиков, real delay, PULL_JSON=0).
Δ=0 = baseline (валидирует байт-в-байт), Δ=1/2/3 = эксперимент.
Acceptance: реальный плюс на dense (вне ~3% run-to-run шума rand) → оставить,
свипнуть Δ дальше; иначе rollback (флаг default-off) и честный репорт.

## Риск-оценка
Солвер зрелый (~40 env-gated экспериментов, почти все off). Вероятность чистого
выигрыша умеренная. Но механизм новый (нет «free-op congestion selection» среди
существующих), корректный, reversible. Это честная итерация: try → measure → keep/rollback.

## Результаты — FLAT/NEGATIVE на dense, проваливает acceptance
Бенч `FREEOP_CONGEST_BAND=0,1,2,3` simple/tunel/dense (10k, threads1, parallel16, real delay).
Собралось, без крашей/ассертов; Δ=0 == baseline (байт-в-байт валидирован: rand-A d0=1.168,
rand-C d0=1.880 — в полосе шума прежних прогонов). Band-выбор reservation-таблицу не корраптит.

| группа | Δ=0 | Δ=1 | Δ=2 | Δ=3 |
|---|---:|---:|---:|---:|
| dense | 4.932 | +0.2% | −1.8% | −2.3% |
| tunel | 0.390 | +1.9% | +3.6% | +2.8% |
| simple | 0.081 | −0.1% | +1.0% | −2.4% |

dense: flat при Δ=1 (+0.2% = шум), РЕГРЕСС при Δ=2/3 (детур ради обхода затора не
окупается жертвой smart_dist). rand-bulk flat-to-negative в полосе ±3-5% rand-шума.
tunel «плюсы» — шум приколлапсных (tunnel-24 +303%, tunnel-26 +4033% = throughput
0.0003→0.012, мусор), не сигнал.

**ВЕРДИКТ: не двигает потолок.** Корневая причина по данным: congestion-затор сидит в
агентах, у которых НЕТ свободного op (ждут/пушат, planned_wait 0.24), а механизм
помогает только тем, кто УЖЕ выбирает среди свободных. Free-op-выбор — не та точка.
Флаг оставлен default-off (scaffold для другого proxy, если кто-то вернётся).

## Мета-вывод (2 провала dense + период)
zero-predict (−40% dense), free-op congestion (flat/neg dense), period (−36% dense) —
все мимо. Низко/средне-рисковые dense-рычаги исчерпаны; солвер у локального оптимума.
Реальный незашипленный dense-выигрыш = **solve_passes=4 (+11-12% задокументировано)**,
исключён юзером как «кноб», НО это противоположность периоду (период dense рушит,
passes поднимает; early-stop-by-score страхует бюджет). Альтернативы: scheduler
dispersion (large-map, new code) или глубокий solver-рерайт (high-risk research).

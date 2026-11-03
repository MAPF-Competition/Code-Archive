# Per-tick replan — iter2: fulfill A/B/C (НЕГАТИВНЫЙ, важное знание)

Прогон 2: `--scenarios fulfill-A fulfill-B fulfill-C --planners "EPIBTX(3)" --env-sweep LORR_STEP_PERIOD=0,1 --parallel 4 --threads 16 --steps 10000` (2026-07-07). Сырьё: `/tmp/run2_fulfill_period.csv`.

## Результат: period=1 на fulfill = КАТАСТРОФА

| scenario | baseline p0 | per-tick p1 | Δ% | заметка |
|---|---:|---:|---:|---|
| fulfill-A | 23355 | **0** | −100% | **краш SIGSEGV** (Simulator::record_planned_movements) |
| fulfill-B | 33129 | 18989 | −42.7% | |
| fulfill-C | 10852 | 4095 | **−62.3%** | wait_share 0.66 (66% действий = W) |

## Корень (по логам, НЕ budget) — physics action_cost=10

Оба fulfill-A и fulfill-C логи флудят:
```
[epibtx] WARN: robot N in mid-primitive (mp=C) has no valid continuation op — fallback WWW (op 0)
[epibtx] WARN: mid-primitive-no-continuation flood — ... вероятен planner-gridlock
```
fulfill-A EXEC_DIAG t=8000: `plans: empty=48.1% W=19.2% F=24.2%` → gridlock → SIGSEGV.

**Механизм:** при action_cost=10 агент 10 тиков выполняет ОДИН примитив; ~90% тиков он
mid-primitive (counter>0, primitive_lock форсит продолжение, ActionModel.cpp:465). `period=1`
репланит КАЖДЫЙ тик, включая mid-primitive агентов — но у locked-агента «нет валидного
continuation op» (op_inherit сдвиг ABC→BCW рассчитан на 1 примитив per boundary, не на
репланинг внутри примитива) → fallback WWW → массовый рассинхрон плана → planner-gridlock.

**Это НЕ budget starvation** (хотя budget=80ms при period=1 тоже мал) — это фундаментальная
несовместимость `period < action_cost` с высоким action_cost. Даже с бесконечным budget
mid-primitive агента репланировать нечем: physics держит его в примитиве 10 тиков.

Подтверждение: мой baseline fulfill-C p0 = **10852** уже ВЫШЕ iter6-шного period=1 = 8326
(июнь, старый код). На прокачанном коде (STEP #47+) baseline давно обогнал то, что per-tick
давал в эпоху, когда baseline был 4437. period=1 теперь только вредит.

## Вывод

1. **Наивный per-tick (period=1, полный re-solve) МЁРТВ на fulfill** — mid-primitive gridlock
   при action_cost=10. WAREHOUSE исключён из RANDOM-гейта (executor_dispatch.cpp).
2. Контраст с rand (iter1 +9%): там action_cost ниже и агенты чаще свободны → period=1
   репланит свободных, не ловит mid-primitive-gridlock. Плюс budget на 1500 агентов хватает.
3. **Настоящее решение наблюдения (delay-проскальзывание на fulfill-C)** — НЕ глобальный
   короткий период, а **event-driven per-agent репланинг на границе ЕГО примитива**: агент
   репланится когда завершает примитив (counter→0, свободен), по фактическому состоянию, в
   СВОЙ тик (delay расфазирует границы). Это обходит mid-primitive (репланим только свободных)
   и адресует проскальзывание. НО: (а) большая архитектурная работа, (б) риск iter7 —
   «чинить подмножество ломает сцепленную координацию» (zero-predict keep-old −41% dense,
   RESYNC −99%). Требует решения пользователя перед реализацией.

## Сохранённый побочный плюс
`LORR_STEP_PERIOD_RANDOM_ONLY=N` (default-off) — короткий период на RANDOM: iter1 rand +9%
(rand-B +18%, rand-A +13.8%). Проверяется прогоном 3.

[← Журнал сабмитов](../submission.md)

# E-track: публичная посылка конкурента vs default entry

> **Execution Track**: у всех участников фиксирован `planner = DEFAULT`, `scheduler = DEFAULT`, `guidance = DISABLE`. Отличается **только executor** — это и есть предмет соревнования. Score'ы **актуализированы под `current_max_global` от #50 2026-06-27** (тот же глобальный max, что в главной таблице — E-track делит max с combined; vs #49: **iron вырос 90815→91389, room-B 963→995, bos 12247→12261 (конкурент)** → E-track total'ы ещё просели). **#42 PRIORITY_TPG executor = 4.351 (71 268 tasks), 2-е место E-track:** −0.023 от конкурента (**4.374**), +0.391 над `default entry` (**3.960**). (Под прошлыми max было 4.689 (#41) → 4.529 (#47) → 4.408 (#48) → 4.370 (#49) → **4.351** (#50, 2-е).) **🚨 E-track lead потерян и уплывает:** рост max'ов (rand-A нашими LH 17240→18427 + конкурентные iron/room-B) сжимает перевес #42; gap к конкуренту −0.010→−0.022→−0.023. #42 — строка #42 в главной таблице (конфиг с DEFAULT planner идентичен на combined- и E-track → combined-скор = E-track скор). `mode=DEFAULT` критично: при STEP/SYNC_STEP/TICK `Executor::next_command` уходит в step/micro-planner и `return` — `executor.type` policy не вызывается; PRIORITY_TPG активен только при `mode=DEFAULT`. guidance DISABLE по правилу трека (чистый HM, `use_hm_distance=true`).
>
> ⚠ Абсолютные total'ы падали с каждым рывком max_global (`default` под source #16 → #28 → #37 → #41 → #48 → #50: 6.154 → 5.607 → 4.359 → 4.258 → 3.998 → **3.960**). Относительные позиции были стабильны до #48 — но рост max'ов (rand-A нашими LH + конкурентные iron/room-B) объективно сжал executor-перевес #42 → лид перешёл конкуренту.

### Сводная таблица скоров

_Все score под `current_max_global` от #50 2026-06-27 (тот же, что в главной таблице; iron 91389, rand-A 18427, fulfill-B 72729, room-B 995, bos 12261). Default/competitor — публичные посылки E-track; #42 — наша._

| Map | Default / score | Competitor / score | **#42 PRIORITY_TPG** / score | Лидер |
|---|---:|---:|---:|---|
| bos | 6535 / 0.533 | 6268 / 0.511 | 5907 / 0.482 | default |
| fulfill-A | 11060 / 0.478 | 9660 / 0.417 | 7402 / 0.320 | default |
| fulfill-B | 18871 / 0.259 | 25595 / 0.352 | 23907 / 0.329 | конкурент |
| fulfill-C | 5584 / 0.320 | 7018 / 0.402 | 7790 / 0.447 | **#42** |
| iron | 15490 / 0.169 | 14921 / 0.163 | 14864 / 0.163 | default |
| maze-A | 83 / 0.421 | 111 / 0.563 | 87 / 0.442 | конкурент |
| maze-B | 143 / 0.567 | 140 / 0.556 | 155 / 0.615 | **#42** |
| orz | 2947 / 0.245 | 2584 / 0.215 | 1629 / 0.136 | default |
| rand-A | 5609 / 0.304 | 5834 / 0.317 | 8597 / 0.467 | **#42** |
| room-A | 287 / 0.301 | 380 / 0.399 | 397 / 0.417 | **#42** |
| room-B | 358 / 0.360 | 476 / 0.478 | 533 / 0.536 | **#42** |
| **Total** | 66967 / **3.960** | 72987 / **4.374** | 71268 / **4.351** | **конкурент** |

**🚨 #42 (PRIORITY_TPG) на 2-м месте E-track (4.351), конкурент впереди (4.374, +0.023).** #42 по-прежнему выигрывает 5 карт по leader: **rand-A** (0.467 vs 0.304 default — PRIORITY_TPG резко лучше на random/open), **room-A/B**, **fulfill-C**, **maze-B**. Уступает на: **bos/iron/orz/fulfill-A** (длинный `window_size` 6/11 — executor менее значим, default-policy выигрывает) и **fulfill-B/maze-A** (конкурент силён). **Лид потерян под #48 и продолжает уплывать:** рост max'ов (rand-A нашими LH 14593→17240→18427 + конкурентные iron 90815→91389 / room-B 963→995) сжимает перевес #42; gap к конкуренту −0.010→−0.022→−0.023. По tasks конкурент был выше всегда (72987 vs 71268); раньше #42 компенсировал относительным балансом, теперь — нет.

### #53 — `max_passes 2→4` A/B vs #42 (E-track, 2026-06-30) — 🚨 РЕГРЕСС

[#53](53-etrack-max-passes-4.md) (`5b7cf58`, ветка `etrack-1/priority-tpg-maxpasses4`) = ровно #42-конфиг с **единственным** изменением `executor.priority_tpg.max_passes 2 → 4`. Гипотеза из execution-1: локальный dense-бенч давал mp4 = **+5.6..+7.29%**. **На E-track НЕ перенеслось.**

| Map | window_size | #42 mp2 / score | #53 mp4 / score | Δ tasks | Δ% |
|---|---:|---:|---:|---:|---:|
| rand-A | 1 | 8597 / 0.467 | 8420 / 0.457 | −177 | −2.1% |
| maze-B | 2 | 155 / 0.615 | 147 / 0.583 | −8 | −5.2% |
| room-A | 3 | 397 / 0.417 | 375 / 0.394 | −22 | −5.5% |
| fulfill-B | 4 | 23907 / 0.329 | **22337 / 0.307** | **−1570** | **−6.6%** |
| maze-A | 4 | 87 / 0.442 | 93 / 0.472 | +6 | +6.9% |
| room-B | 4 | 533 / 0.536 | 474 / 0.476 | −59 | −11.1% |
| fulfill-C | 4 | 7790 / 0.447 | 7973 / 0.457 | +183 | +2.3% |
| bos | 6 | 5907 / 0.482 | 5672 / 0.463 | −235 | −4.0% |
| iron | 11 | 14864 / 0.163 | 15367 / 0.168 | +503 | +3.4% |
| orz | 11 | 1629 / 0.136 | 1686 / 0.140 | +57 | +3.5% |
| fulfill-A | 11 | 7402 / 0.320 | 7588 / 0.328 | +186 | +2.5% |
| **Total** | | **71268 / 4.351** | **70132 / 4.243** (exact-sum 4.246) | **−1136** | **−1.6%** |

**Net −1136 tasks (−1.6%), −0.108 score (eval) / −0.105 (exact-sum под #52-max).** Паттерн чёткий: все 3 **длинно-window карты (window=11: iron / orz / fulfill-A) выиграли** (+2.5..+3.5%) — там executor менее значим, лишние passes не мешают; бóльшая часть коротко/средне-window карт **просела**, решающий минус — **fulfill-B −1570** (window=4, warehouse — режим, где executor = bottleneck). `max_passes=4` чрезмерно дорезолвивает цепочки на коротком window и режет throughput именно там, где executor решает. **Вывод: глобальный `max_passes`-bump на E-track вычёркиваем; #42 (mp2) — E-track-конфиг.** (Объективная метрика tasks max-независима → это реальный минус, не артефакт пересчёта; caveat — 1-run eval, малые maze/room шумят, но fulfill-B −6.6% + согласованный net убедительны.) Это согласуется с тезисом ниже: апсайд executor'а = структурный фикс `process_new_plan` MCP на коротком window, а не больше fixpoint-passes.

### Параметры карт E-track (из [test_system.md](../test_system.md))

> **`window_size`** — это **ключевой параметр executor'а**, не планера. Формула из starter-kit (`default_executor.cpp`): `window_size = ⌊plan_budget_ms / (action_time × max_counter)⌋ + 1`, где `action_time = 100ms` константа, `max_counter` = `Action cost`. Это сколько subtick'ов прогоняет MCP-симуляция в `process_new_plan` и сколько action'ов в среднем удерживается в `staged_actions`.

| Map        | Agents | Action cost | Plan budget | **window_size** | Тип       | Δ конкурента |
|------------|-------:|------------:|------------:|----------------:|-----------|-------------:|
| rand-A     |   1500 |       5     |    250 ms   |        **1**    | random    |  **+4.0%**   |
| maze-B     |     50 |       5     |    500 ms   |        **2**    | maze      |  −2.1%       |
| room-A     |    200 |       3     |    600 ms   |        **3**    | room      |  **+32.4%**  |
| fulfill-B  |   5000 |       3     |    900 ms   |        **4**    | warehouse |  **+35.6%**  |
| maze-A     |     50 |      10     |   3000 ms   |        **4**    | maze      |  **+33.7%**  |
| room-B     |    200 |      10     |   3000 ms   |        **4**    | room      |  **+33.0%**  |
| fulfill-C  |  10000 |      10     |   3000 ms   |        **4**    | warehouse |  **+25.7%**  |
| bos        |   2000 |       3     |   1500 ms   |        **6**    | boston    |  −4.1%       |
| iron       |  10000 |       3     |   3000 ms   |       **11**    | scene_mp  |  −3.7%       |
| orz        |   4000 |       3     |   3000 ms   |       **11**    | orz900d   |  **−12.3%**  |
| fulfill-A  |  10000 |       5     |   5000 ms   |       **11**    | warehouse |  **−12.7%**  |

### Главный pattern — конкурент выигрывает на коротком `window_size`, проигрывает на длинном

Если переотсортировать таблицу по `window_size` и смотреть Δ:

```
window_size  карта         Δ конкурента
     1       rand-A         +4.0%
     2       maze-B         −2.1%
     3       room-A        +32.4%   ★
     4       fulfill-B     +35.6%   ★
     4       maze-A        +33.7%   ★
     4       room-B        +33.0%   ★
     4       fulfill-C     +25.7%   ★
     6       bos            −4.1%
    11       iron           −3.7%
    11       orz           −12.3%
    11       fulfill-A     −12.7%
```

**Вывод:** все 5 карт где конкурент даёт +25..+36% — это карты с `window_size ∈ {3, 4}`. Все 4 карты где он проигрывает default'у на −4..−13% — это карты с `window_size ∈ {6, 11}`. На `window_size = 1, 2` (rand-A, maze-B) — почти нейтрально.

Это **точно соответствует** анализу через NDJSON-trace ([`executor/improve.md`::Сессия 2026-05-04 #2](../../executor/improve.md)): на коротком window MCP в `process_new_plan` отбрасывает 30-37% агентов до пустого staged → 81% всех STOP'ов это `staged_empty`. Конкурент видимо что-то делает в `process_new_plan` чтобы это «починить» — но overhead его фикса вредит на длинном window, где empty_staged уже не bottleneck (staged buffer достаточно большой).

### Что конкретно мог бы делать конкурент

1. **Chain-push в MCP-симуляции** (а не в `next_command`): когда head на TPG-front'е next_loc двинулся, освобождать его cell для queue[1] **в том же subtick'е**. Это позволило бы продвинуться большему количеству agents за `window_size` subtick'ов — меньше `staged_empty`. У нас был эксперимент `LORR_EXECUTOR_CHAIN_MCP=1`, но он крашится по assert'ам 411/415 — нужен fix invariant'ов (использовать temp_tpg как rolling reference вместо executor->tpg).

2. **Relaxed staging trim**: после MCP не обнулять `staged_actions[i]` до 0 при `action_index[i]==0`, а оставлять prefix плана. Это требует ослабить инвариант «agent всегда на TPG-front'е своего curr_loc» в `next_command`. Risk: assert 424.

3. **Adaptive window_size per agent**: длинный window для агентов в open area (мало conflict'ов в их next_loc), короткий для congested. У нас идея в категории C1 в `executor/improve.md`.

### Почему наш `LORR_EXECUTOR_WINDOW_OVERRIDE` это не воспроизводит

Локальный smoke на rand-A с **min_comm=1000** (искусственно расширенный budget — local example_problems/random64.domain/rand-A.json) дал window=3 default, и `WINDOW_OVERRIDE=5` → +13.5%, `=10` → +22.6%. Звучало многообещающе.

**Но при server config (`-t 250` → window_size=auto=1)** на rand-A:
- baseline (auto window=1): 2164 tasks
- WINDOW_OVERRIDE=5: 2078 tasks (**−4.0%**)

То есть **наш window override — это artifact local config'а**, неприменим к серверу. На server'ской `rand-A` window=1 уже оптимален, расширение мешает. И на других short-window картах (`maze-A`, `room-A` с window=3-4) тоже регрессия от force'нного window:
- maze-A: window=5 → −4.5%, window=10 → −27%
- room-A: window=5 → −13.2%, window=10 → −11.8%

Конкурент **не просто увеличивает window** — он делает что-то более тонкое в `process_new_plan` MCP-логике, которое работает именно на коротком window и не вредит на длинном. Без trace'а его бинарника понять точно невозможно, но направление атаки понятно: `process_new_plan` MCP-trim, не `next_command`.

### POTENTIAL и наша позиция

`Best-of(default, competitor, #42)` per map (под #50) = **4.822** — верхняя граница для одного executor'а на E-track (если на каждой карте брать лучшее из трёх). #42 уже забирает 5 карт из best-of (rand-A/room-A/B/fulfill-C/maze-B), default — 4 (bos/fulfill-A/iron/orz), конкурент — 2 (fulfill-B/maze-A). (Потолок понижался с рывками max_global: 7.014 → 6.367 → 4.926 (#37) → 5.072 (#43) → 5.002 (#47) → 4.879 (#48) → 4.841 (#49) → **4.822** (#50, iron-max 91389 + room-B 995).)

**🏆 Наша E-track позиция: #42 PRIORITY_TPG = 4.689 — 1-е место E-track** (впритык: +0.005 над конкурентом **4.684**, +0.431 над default **4.258**, под #41 max). PRIORITY_TPG (executor.type policy, `mode=DEFAULT`, HM bootstrap из `priority_tpg_executor::initialize_policy`, `use_hm_distance=true`) резко выигрывает на **rand-A** (0.589 vs 0.384) и **room/fulfill-C/maze-B**. Это превзошло прошлый прогноз (SMART executor давал бы ~4.42) — PRIORITY_TPG существенно сильнее SMART на E-track.

**Апсайд до POTENTIAL 5.002:** добрать карты, где уступаем — **fulfill-B/maze-A** (конкурент, window_size 3-4) и **bos/iron/orz/fulfill-A** (default, длинный window_size 6/11, executor менее значим). Кандидат — структурный фикс `process_new_plan` MCP (chain-push / relaxed trim) для коротко-window карт; детали в [`executor/improve.md`](../../executor/improve.md).

### Сессия 2026-05-05 — flagship switch на SMART executor

`kDefaults.executor.type = SMART` (раньше `DEFAULT`). Бенч 3-run × 8 сценариев × 10000 ticks: SMART даёт **+3.1%** к DEFAULT (24046 vs 23325 tasks). Wins на open/random (rand-A +7.3%, rand-C +7.8%, maze-A +24%), losses на narrow-door (room-A −14%, maze-B −7%) — частично совпадает с профилем конкурента.

Ожидаемый E-track total с SMART: ~5.78 (из default 5.607 + 3%), gap до конкурента (6.189) остаётся ~−0.41.

NOT working: chain-MCP в process_new_plan (SMART_CHAIN −1.2%), adaptive window per-N (SMART_ADAPT в шуме относительно pure SMART), combo SMART_BEST (−5.8%). Подробности в [`executor/improve.md`](../../executor/improve.md).

---

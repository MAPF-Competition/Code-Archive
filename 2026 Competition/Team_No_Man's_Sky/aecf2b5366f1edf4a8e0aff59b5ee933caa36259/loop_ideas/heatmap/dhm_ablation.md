# DHM ablation — без DHM (dijkstra_lambda=0) vs с DHM (=6)

Чистый A/B вклада DynamicHeuristicMatrix (congestion-Дейкстра REPLACE) поверх флагмана.
Остальное = kDefaults (stuck λ3 ON, spread OFF, GG ENABLE). На ветке при дефолтах
бинарь байт-в-байт main. `--env-sweep LORR_EPIBTX_DIJKSTRA_LAMBDA=0,6`.

- **DHM off (λ0):** поле дистанции == HM (статика), congestion-Дейкстра не считается.
  Аддитивный stuck-штраф (λ3) ВСЁ ЕЩЁ активен (читает heatmap) — это «stuck-only» арм.
- **DHM on (λ6):** флагман — congestion-взвешенное перестроение дистанции (REPLACE base=dyn).

Метрика: `finished` (10000 тиков). Источник данных: `.bench_runs/dhm_ab_smallmaps.csv`,
`dhm_ab_fulfill.csv`.

## Мелкие карты — simple+tunel+dense (1 прогон, parallel16/threads1)

| group | DHM off (λ0) | DHM on (λ6) | Δ | Δ% |
|---|---|---|---|---|
| simple (8) | 778 | 822 | +44 | **+5.66%** |
| tunel (13) | 3832 | 3935 | +103 | +2.69% |
| dense (8) | 51660 | 52563 | +903 | +1.75% |
| **TOTAL** | 56270 | 57320 | +1050 | **+1.87%** |

**dense по картам (DHM off → on):** rand-A +5.1%, room-B +7.1%, rand-C +1.0%, rand-D +0.5%,
maze-B +1.3%, room-A +0.3%, maze-A −1.7%, rand-B −0.3%.

**tunel по картам — DHM на узких коридорах = ДВОЙНОЙ МЕЧ (огромная variance):**
- КОЛЛАПС: `tunnel-16` 460→84 (**−81.7%**), `tunnel-14` 463→417 (−9.9%), `tunnel-20` −2.9%,
  `tunnel-10/12` ~−1.5% — REPLACE инфлирует ЕДИНСТВЕННЫЙ коридор (нет альтернативы →
  congestion = чистая инфляция длины пути → агенты застревают). Это шипнутый риск
  (`dijkstra_random_only=false` → REPLACE live на tunnel без компрессии).
- БУСТ: `tunnel-18` 168→417 (**+148%**), `tunnel-26` 33→99 (+200%), `tunnel-22` +64%,
  `tunnel-8` +16%, `tunnel-24` +11%.
- Net tunel +2.69%, но один прогон на узких картах = ±15-80% на карту → НЕ доверять
  поячеечно, только агрегату (и то шумно).

**Вывод (мелкие):** DHM даёт ~+1.9% TOTAL (simple +5.7% чисто, dense +1.75%, tunel net+
но дико шумно). На узких single-corridor тоннелях DHM может ОБРУШИТЬ карту (REPLACE-
инфляция) — это аргумент за `dijkstra_threshold` (отсечь лёгкий трафик) или RANDOM-гейт.

## Fulfill — fulfill-A + fulfill-B (1 прогон, parallel1/threads16, ~16мин/ячейка fulfill-A)

| map | DHM off (λ0) | DHM on (λ6) | Δ | Δ% |
|---|---|---|---|---|
| **fulfill-A** (10k агентов) | 17169 | 19597 | +2428 | **+14.14%** |
| **fulfill-B** (5k агентов) | 24082 | 29652 | +5570 | **+23.13%** |

**Вывод (fulfill):** DHM — ГЛАВНЫЙ драйвер на складе (+14% / +23%). Совпадает с
kDefaults-комментом (fulfill-A +12.8%, fulfill-B +24.4%). Компрессия на warehouse OFF →
REPLACE даёт полный route-aware объезд забитых проходов (параллельные проходы есть).
DHM-off cells заметно быстрее (нет recompute тысяч целей), on — медленнее но окупается.

## ИТОГ DHM off/on (всё)
| карта/группа | DHM off | DHM on | Δ% | примечание |
|---|---|---|---|---|
| fulfill-B | 24082 | 29652 | **+23.1%** | главный выигрыш |
| fulfill-A | 17169 | 19597 | **+14.1%** | главный выигрыш |
| simple | 778 | 822 | +5.7% | чистый плюс |
| tunel (net) | 3832 | 3935 | +2.7% | НО tunnel-16 −82% (коллапс коридора) |
| dense | 51660 | 52563 | +1.8% | rand-A +5%, room-B +7% |

**DHM = огромный плюс на fulfill (+14..23%), скромный+рискованный на мелких/узких.**
Это контрастирует со spatial-spread (`iter1_results.md`): spread наоборот — выигрыш на
dense (+4.2%), нейтрален на fulfill. Два разных рычага под разные классы карт.

## Контекст
DHM — отдельный механизм от spatial-spread (см. `iter1_results.md`): spread меняет ФОРМУ
heatmap (даёт DHM градиент), DHM — это потребитель heatmap. На мелких картах вклад DHM
скромный (~+1.9%, шумный), на fulfill — крупный. spread добавляет +4.2% на dense ПОВЕРХ
DHM-on (т.е. улучшает уже-включённый DHM формой поля).
</content>

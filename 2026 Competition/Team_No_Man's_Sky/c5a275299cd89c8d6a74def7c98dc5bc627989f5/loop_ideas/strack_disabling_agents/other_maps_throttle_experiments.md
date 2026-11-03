# S-track «disabling agents» tuning — остальные карты (fulfill-C, iron, bos, мелкие)

Продолжение orz(0.35)/fulfill-A(0.5)/fulfill-B(0.65). Рычаг:
`LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION`. S-track фрейм тот же
(`DEFAULT/TOPK_HUNGARIAN_GREEDY/DEFAULT/DISABLE + LORR_PLANNER_MODE=DEFAULT`), run_remote
дефолт `--steps 10000`. Итог по каждой карте вшивается per-map в `test_config_override`.

Стратегия решения: робастный центр плато; на knife-edge (как fulfill-A) — осторожная
сторона, если плато не самосогласовано; throttle off (1.0), если плюса нет вне шума.

---

## fulfill-C (WAREHOUSE, plan_budget 3000ms, --parallel 4 --threads 16)

### Итерация 0: брекет
```
./scripts/run_remote.sh --scenarios fulfill-C \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=1.0,0.8,0.6,0.5 \
    --parallel 4 --threads 16 --build-jobs 64
```
| ANF | 1.0 | 0.8 | 0.6 | 0.5 |
|---|---|---|---|---|
| finished | 1885 | 2397 | **3447** | 162 🔴 |
| Δ | — | +27.2% | **+82.9%** | −91.4% |

Пик 0.6 (+83%), но 0.5 = gridlock (162). Knife-edge, обрыв прямо под пиком. Нужен refine.

### Итерация 1: уточнение 0.55–0.7 (replicate 0.6 + безопасная сторона + точный cliff)
```
--env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=0.7,0.65,0.6,0.55  (--parallel 4 --threads 16)
```
| ANF | 0.7 | 0.65 | 0.6(rep) | 0.55 |
|---|---|---|---|---|
| finished | 2897 | **3281** | 3217/3447 | 146 🔴 |
| Δ | +53.7% | +74.1% | +70.7% | −92.3% |

**РЕШЕНИЕ: fulfill-C = 0.65** (+74%, лучший; обрыв на 0.55, 0.6 ещё жив → 0.65 с запасом,
безопаснее пика 0.6). Knife-edge как A, но выбранное значение на 2 шага от обрыва.
Вшито per-map (case FULFILL_C).

---

## iron (IRON_HARVEST, тяжёлая RAM, --parallel 2 --threads 16)

### Итерация 0: брекет
```
--env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=1.0,0.8,0.6,0.5  (--parallel 2 --threads 16)
```
| ANF | 1.0 | 0.8 | 0.6 | 0.5 |
|---|---|---|---|---|
| finished | 3903 | 5733 | **6124** | 6121 |
| Δ | — | +46.9% | **+56.9%** | +56.8% |

**РЕШЕНИЕ: iron = 0.6** (+57%, гладкое плато 0.5–0.6, обрыва нет, монотонный рост от 0.8).
iron тяжёлый — глубже 0.5 не копал. Вшито per-map (case IRON).

---

## bos (CITY, --parallel 4 --threads 16)

### Итерация 0: брекет
```
--env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=1.0,0.8,0.6,0.5  (--parallel 4 --threads 16)
```
| ANF | 1.0 | 0.8 | 0.6 | 0.5 |
|---|---|---|---|---|
| finished | 8875 | **9679** | 9157 | 9020 |
| Δ | — | **+9.1%** | +3.2% | +1.6% |

Пик у 0.8 (+9.1%), ниже спад. City менее чувствительна. Уточняю вершину.

### Итерация 1: уточнение пика около 0.8
```
--env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=0.9,0.85,0.75,0.7  (--parallel 4 --threads 16)
```
| ANF | 0.9 | 0.85 | 0.75 | 0.7 |
|---|---|---|---|---|
| finished | 10097 | 9974 | 9478 | 9164 |
| Δ | +13.8% | +12.4% | +6.8% | +3.3% |

**РЕШЕНИЕ: bos = 0.9** (+13.8%, гладкий пик, мягкий throttle; city менее чувствительна).
Вшито per-map (case BOS).

## Мелкие (rand-A/room-A/room-B/maze-A/maze-B/simple/tunnel, --parallel 64 --threads 1)

### Итерация 0: сетка scenarios × ANF
```
./scripts/run_remote.sh --scenarios rand-A room-A room-B maze-A maze-B simple tunnel \
    --planners DEFAULT --schedulers TOPK_HUNGARIAN_GREEDY --executors DEFAULT --guidances DISABLE \
    --env-sweep LORR_PLANNER_MODE=DEFAULT \
    --env-sweep LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION=1.0,0.8,0.6,0.5 \
    --parallel 64 --threads 1 --build-jobs 64
```
Мало агентов → возможно flat/negative (не congestion-bound). Где пик — уточню.

Сэмпл 1 (finished, sum по группе):
| группа | 1.0 | 0.8 | 0.6 | 0.5 | best |
|---|---|---|---|---|---|
| rand-A | 8353 | 9377 | **9696** | 8034 | 0.6 (+16.1%) чистый пик |
| room-A | 697 | 735 | 656 | 751 | шум (0.6 dip) |
| room-B | 559 | 596 | 560 | 597 | шум (0.6 dip) |
| maze-A | 173 | 175 | 102 | 218 | шум (0.6=102!) |
| maze-B | 277 | 300 | 234 | 303 | шум (0.6 dip) |
| simple(Σ8) | **1084** | 1078 | 978 | 859 | 1.0 (throttle ВРЕДИТ) |
| tunnel(Σ13) | **3023** | 2844 | 2872 | 2410 | 1.0 (throttle ВРЕДИТ) |

Вывод: rand-A → 0.6 (реальный). simple/tunnel → off (throttle вредит; синтетические прокси).
room/maze → числа крошечные, 0.6 стабильно проваливается, сигнал шумный → replicate.

### Итерация 1: replicate 5 leaderboard-мелких — ПРЕРВАНО пользователем
Тестирование остановлено. Решения по мелким (на 1 сэмпле):
- **rand-A → 0.6** (+16.1%, чистый монотонный пик 1.0<0.8<0.6>0.5) — РЕКОМЕНДАЦИЯ к адопту
  (в код НЕ вшито: не хватило 2-го сэмпла/compile-verify; добавить `case RAND` = 0.6).
- **simple/tunnel → off (1.0)**: throttle ВРЕДИТ (монотонный спад) — override не нужен.
- **room-A/B, maze-A/B → INCONCLUSIVE**: числа крошечные (100–750), 1 сэмпл шумит,
  0.6 стабильно проваливается. Оставлены OFF (throttle не вшит) — риск gridlock на eval
  не оправдан без 2-го сэмпла.

## ИТОГ S-track throttle (active_nearest_fraction), 2026-07-05
Вшито в `test_config_override` (per-map), **гейт `Config.strack_submit` (env
`LORR_STRACK_SUBMIT`)**: throttle применяется ТОЛЬКО под S-track сабмитом (флаг true);
на Combined-флагмане (default false) НЕ применяется. Env-precedence:
`LORR_SCHEDULER_ACTIVE_NEAREST_FRACTION` сильнее.

| карта | baseline(off) | throttle | ANF | Δ | форма |
|---|---|---|---|---|---|
| orz | 2228 | 3358 | 0.35 | +50% | широкое плато |
| fulfill-A | 4530 | 6382 | 0.5 | +41% | knife-edge (0.4 обвал) |
| fulfill-B | 10037 | 11952 | 0.65 | +19% | гладкое плато |
| fulfill-C | 1885 | ~3281 | 0.65 | +74% | обрыв на 0.55 |
| iron | 3903 | 6124 | 0.6 | +57% | гладкое плато |
| bos | 8875 | 10097 | 0.9 | +14% | мягкий пик |
| rand-A | 8353 | 9696 | 0.6 | +16% | чистый пик (1 сэмпл) |

simple/tunnel — off (throttle вредит). room/maze — off (шум/gridlock-риск). Общий вывод:
«disabling agents» (v2 nearest-throttle) — крупный рычаг на S-track под сток-планером
почти везде; оптимум сильно per-map (0.35–0.9).

Сборка S-track сабмита: `strack_submit=true` + `planner.type=DEFAULT` в kDefaults.

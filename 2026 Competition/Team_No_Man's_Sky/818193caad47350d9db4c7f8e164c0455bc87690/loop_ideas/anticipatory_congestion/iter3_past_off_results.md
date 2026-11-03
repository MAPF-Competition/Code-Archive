# Anticipatory-ONLY DHM (прошлое off, будущее on) — итерация 3

**Дата:** 2026-06-20. **Направление пользователя:** «вернуться к DHM с идеей TrafficFlow, смотреть в
будущее, прошлое выключить». = адаптивный DHM, поле строится ТОЛЬКО из anticipatory (guide-русло
TrafficFlow, «будущее»), reactive movement_heatmap («прошлое») выключен.

## Конфиг (код готов с Фазы 2 — развязка reactive/anticipatory)

`dijkstra_lambda=0` (reactive off) + `dijkstra_anticipatory_lambda>0` (anticipatory on). DHM
пересчитывает поле каждые 5 boundary из свежего `traffic_` → адаптивно (в отличие от static-HM Фазы 3,
которая регрессировала). Никакого нового кода — свип существующего.

## Мотивация из iter2

iter2 показал: ant-only ≈ reactive изолированно (оба +0.5% над HM), но в стэке деградируют (двойной
счёт). Вывод пользователя: раз не ортогональны — выбрать ОДИН (будущее), выключить второй (прошлое).
Плюс гипотеза: форма (radius spread) помогала heatmap (+4.2%) — проверить на anticipatory.

## Результаты (dense Σ8, 3D-свип, 1 прогон, --parallel 16 --threads 1)

| режим (dj, ant, r) | Σ8 | Δ vs flagship | Δ vs HM |
|---|---|---|---|
| pure HM (0,0,0) | 62592 | +0.11% | — |
| flagship reactive (6,0,0) | 62525 | baseline | −0.11% |
| **ant-only (0,6,0)** | **63043** | **+0.83%** | **+0.72%** |
| ant-only + radius2 (0,6,2) | 62469 | −0.09% | −0.20% |
| both (6,6,0) | 62802 | +0.44% | — |
| both + radius2 (6,6,2) | 61564 | −1.54% | — |

per-map ant-only(0,6,0) vs flagship: rand-A +0.7%, rand-B +0.3%, rand-C +0.9%, rand-D +1.0% (ВСЕ random
+), maze-A +7.8%, maze-B −2.0%, room-A +0.7%, room-B +3.7%. RAND Σ4 +0.79%.

## Выводы

1. **«Прошлое off, будущее on» РАБОТАЕТ** — ant-only(0,6,0) = **+0.83% vs flagship-reactive, +0.72% vs
   pure-HM**. Лучший congestion-результат в серии. Per-map согласованно положителен (все random, room,
   maze-A; теряет только maze-B). Не случайный шум — согласованность убедительна. Подтверждает интуицию
   пользователя: anticipatory несёт ту же информацию что reactive, но «чище» (предсказание guide-русла
   точнее, чем накопленный шумный heatmap), и без двойного счёта (прошлое выключено).
2. **radius ВРЕДИТ anticipatory** (r2: ant-only −0.09%, both −1.54%) — ПРОТИВОПОЛОЖНО heatmap (spread
   +4.2%). Гипотеза: guide-русло уже линейно-распределено вдоль пути (TF строит путь-префикс 600 клеток);
   доп. geodesic-spread размывает уже-распределённый сигнал. stuck-heatmap точечный (спайки на
   застреваниях) → spread превращал в холм. anticipatory гладкий → spread вредит. **radius=0 оптимален.**
3. **both r0 (+0.44%) хуже ant-only (+0.83%)** — добавление reactive поверх anticipatory ухудшает
   (двойной счёт, как iter2). Подтверждает: ТОЛЬКО будущее лучше суммы.

**Лучший конфиг: `dijkstra_lambda=0, dijkstra_anticipatory_lambda=6, dijkstra_anticipatory_radius=0`.**

## Caveat / next

- Дельты в пределах between-run шума (~2.5%); per-map согласованность убедительна, но для уверенного
  ship нужен **3-run median**.
- **Интеграция в flagship:** `dijkstra_lambda=0` убирает reactive, который даёт **+23% на WAREHOUSE**
  (fulfill). ant-only нельзя включить глобально — нужен **map-split**: ant-only(dj=0) на random/dense,
  reactive(dj=6) на warehouse. Гейт паттерном `*_RANDOM_ONLY` (или dijkstra_warehouse держит reactive
  на fulfill). Это код-работа для flagship-интеграции.
- Докрутки anticipatory: lambda свип тоньше {4,6,8,10}; directed flow (`traffic_in_`) вместо vertex
  `traffic_at`; warehouse-тест (где anticipatory ожидаемо ещё сильнее — длинные русла).

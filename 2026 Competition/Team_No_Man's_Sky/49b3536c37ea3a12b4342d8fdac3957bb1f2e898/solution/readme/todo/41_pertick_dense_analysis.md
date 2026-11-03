# 41. Проанализировать результаты per-tick планировщика на dense (infinity_dense.md)

Полная история — [`loop_ideas/pertick_replan/infinity_dense.md`](../../../loop_ideas/pertick_replan/infinity_dense.md)
(16+ итераций). Ветка `execution-4/pertick-planner-dense` (`d5047fd`). Задача — разобрать данные,
решить что сабмитить, закрыть открытые хвосты.

## Что найдено (числа, dense, 10k тиков, p64×t1, EPIBTX)

Реальный флагман dense (override-on, SYNC на малых) = **96575** (i12).

| конфиг | TOTAL | vs флагман |
|---|---:|---:|
| EPIBTX(3) STEP pinned | 93562 | −3.1% |
| **EPIBTX(4) STEP pinned** | **99274** | **+2.8%** |
| per-tick: EPIBTX(4)+period=1+ib256 | 105968 | **+9.7%** |
| гибрид: depth4 STEP + per-tick room/rand (расчёт) | ~108135 | ~+12% |

## Ключевые выводы для анализа

1. **depth=4 в чистом STEP сам по себе бьёт флагман (+2.8%)** — самый дешёвый большой рычаг
   (0 нового кода, просто глубже горизонт). maze +18%, tunnel +12%, rand +5%. **Главный вопрос:
   почему флагман до сих пор depth=3? Проверить depth=4 глобально на ВСЕХ картах (fulfill/iron/orz/bos)
   — влезает ли в budget, не ломает ли большие.** Это может быть простой сабмит.
2. **per-tick (period=1 + ib=256) добавляет +6.7% поверх depth4, но ТОЛЬКО на room+rand.** На maze
   depth4-STEP (13015) даже лучше per-tick (11351). Механика: async-predict каждый тик + сильная
   inertia (гасит coordination-thrashing). budget OK (solve ≤22ms << 100ms).
3. **SYNC (план от чистого реального состояния) проигрывает STEP (async-predict): −6.3%.** EPIBTX
   держится на speculative-predict-координации. «Планировать строго от реального каждый тик» —
   тупик (то же убило fulfill-C, [[pertick-replan-fulfill-negative]]).
4. Гейт per-tick по данным: room+rand (winner), tunnel/maze/simple — флагман-SYNC/STEP сильнее.
   Закреплено: `LORR_STEP_PERIOD_SMALL_MAPS=1` (default-off) → period=1 + depth4 + ib256 на ROOM/RANDOM.

## Открытые хвосты (доделать)

- **Гибрид не подтверждён эмпирически** (i19 прибит — rand period=1 слишком медленный локально).
  Прогнать чисто: depth=4 глобально (или per-map) + per-tick гейт room+rand. Ожидание ~+12%.
- **depth=4 на больших картах не проверен** (fulfill/iron/orz/bos): budget при depth4? Возможно
  per-map depth (мелкие=4, большие=3) — но depth глобальный (рефактор) ИЛИ через
  test_config_override.epibt_depth (паттерн есть, shared_env_bridge.cpp:214).
- **Config depth4-форс на eval:** локально бенч всегда задаёт LORR_EPIBT_DEPTH → форс через код
  (depth<4→4); на eval planner без явного depth → применится. Проверить на eval.
- **rand-C регрессия при period=1** (action_cost=3) — единственная rand-карта, где per-tick минус.
- **eval-прогон** флагман+depth4 и/или +per-tick гейт — перенесётся ли локальный +9.7..12%.

## Первый шаг
Zero-code: прогнать **depth=4 глобально на ВСЕХ картах** (dense + fulfill/iron/orz/bos), STEP,
сравнить с флагманом. Если depth=4 не ломает большие и бьёт малые — простой сабмит-кандидат
до всякого per-tick.

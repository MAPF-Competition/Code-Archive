# iter12 — congestion-Дейкстра REPLACE: первые результаты

## Run A (heap-версия, single, dense, stuck=0 baseline, 2026-06-11)
Сборка OK (модуль скомпилировался, бинарь собрался, крашей/ассертов нет).
Изоляция: STUCK_LAMBDA=0 (аддитив off), DIJKSTRA_LAMBDA=0,3,6, STUCK_DEBUG=1.

finished tasks (Δ% vs λ0 = pure HM baseline):
| map | λ0 | λ3 | λ6 |
|---|---|---|---|
| maze-A | 408 | +1.2% | −0.7% |
| maze-B | 730 | **+15.3%** | +8.6% |
| rand-A | 9835 | +13.1% | **+16.2%** |
| rand-B | 5390 | +3.5% | +3.6% |
| rand-C | 15026 | −0.8% | **+14.7%** |
| rand-D | 9640 | +5.3% | +9.1% |
| room-A | 1479 | −2.4% | −6.7% |
| room-B | 741 | +3.4% | −0.4% |
| **TOTAL** | 43249 | **+4.6%** | **+11.2%** |

**Вывод:** λ6 dijkstra-REPLACE = +11.2% total dense vs HM — БЬЁТ аддитивный +7.6%,
причём **вытаскивает maze-B +15%** (узкая карта, где аддитивный штраф не находил
обход — главная цель задачи). И это С overhead-confound (heap-Дейкстра 100-315ms/
recompute крала budget/3, особенно больно на tight rand-A 250ms).

### Overhead (heap, [DIJKSTRA] speed-лог)
- maze-A: ~15.8ms/recompute (46 целей, full coverage).
- rand-A: ~164ms (1007 rows, last_rebuilt 64 — deadline-capped, частичное покрытие).
- rand-C: ~100ms (830 rows). room-B: ~315ms(!). ~2-2.5ms/row — binary heap в ~10×
  медленнее Dial's.

### Регрессия rooms (−2..−7%)
Rooms = chokepoint-карты (один дверной проём на комнату). Congestion-штраф на
проходе НЕ создаёт альтернативу (обхода нет) → инфляция дистанции без пользы →
вред. Тот же regime-предел, что у аддитива на narrow. Кандидаты: tune scale/λ,
gate, либо connectivity-aware (не штрафовать там, где нет альтернатив).

## Действие → Dial's bucket Дейкстра (как HM::build_row)
Heap → Dial's bucket-ring: reused thread_local buckets. Bottleneck оказался НЕ
очередь, а reverse-expansion lookups (geometric neighbor + graph-доступы per ребро).
Dial's даёт ~2× per-row (rand-A 2.56→1.33 ms/row) → лучше COVERAGE при том же
deadline, но wall-time recompute тот же (~159ms, deadline-capped budget/3). Overhead
остаётся реальным → добавил dijkstra_budget_ms cap.

## Run B (Dial's, single, dense, stuck{0,3}×dij{0,3,6}, CPU avg 32% — без contention)
finished tasks, Δ% vs s0d0 (pure HM):
| map | s0d0 | s0d3 | s0d6 | s3d0(add) | s3d3 | s3d6 |
|---|---|---|---|---|---|---|
| maze-A | 411 | −0.5 | +1.0 | −2.2 | −1.7 | +1.9 |
| maze-B | 714 | +21.0 | +1.0 | +12.9 | +8.5 | **−18.2** |
| rand-A | 10488 | +3.1 | +8.1 | +9.0 | +11.5 | +11.9 |
| rand-B | 5394 | +7.1 | +3.9 | +0.6 | −3.9 | +0.0 |
| rand-C | 14570 | +8.9 | +18.7 | **+31.7** | +28.3 | +32.6 |
| rand-D | 9717 | +0.4 | +5.8 | +4.6 | +5.5 | +5.0 |
| room-A | 1440 | +1.3 | +1.9 | +1.7 | +1.1 | −2.6 |
| room-B | 740 | +0.1 | +0.1 | +2.3 | +6.5 | +4.7 |
| **TOTAL** | 43474 | +5.1 | +10.1 | **+14.2** | +13.3 | +14.6 |

**Выводы (ВАЖНО — single-run, сильный шум):**
- Картина РАЗОШЛАСЬ с heap-прогоном для тех же конфигов (rand-C s3d0=+31.7%
  нереалистично высоко; maze-B dijkstra heap +8.6% vs Dial's +1.0%/−18.2%) →
  **single-run НЕНАДЁЖЕН**, как и предупреждает [project_step_vs_sync_verdict].
- На чистом прогоне **pure dijkstra (s0d6 +10.1%) НЕ бьёт аддитив (s3d0 +14.2%)**;
  combo (s3d6 +14.6%) ≈ аддитив (в пределах шума). Прежний «dijkstra бьёт аддитив»
  из heap-прогона — артефакт того, что там аддитива в свипе НЕ было (только s0d0).
- Аддитив НЕ имеет recompute-overhead, dijkstra несёт ~150ms/recompute гандикап →
  нечестное сравнение. → budget_ms cap (Run C).
- rooms восстановились (heap −7% был от overhead, не механизма).
- maze-B дико скачет (±20%, 714 finished, 50 агентов) — игнорировать single-run там.

## Директивы юзера (2026-06-11) + дизайн

1. **iron off** — реализовано (hard-guard в 3 gate'ах + пометка). ✅
2. **Где пересчитывать** — investigate. Опции:
   - (A) worker ПЕРЕД solve + budget_ms cap (текущее) — крадёт solve-бюджет.
   - (B) BACKGROUND поток — сложная sync (lock-free hot-path read get()).
   - **(C, найдено лучшее — RACE-FREE без потока): recompute в POST-SOLVE slack.**
     Worker: solve-N (полный бюджет) → отдать result main'у (DONE) → recompute-N
     (для N+1) с deadline = boundary-deadline_N, читая ПРИВАТНУЮ копию heatmap
     (не published_, чтобы не гонка с launch-N+1 publish). recompute→get
     последовательны на worker (recompute-N пишет поле, читает solve-N+1) →
     race-free. Крадёт НОЛЬ у solve (использует только slack [solve_done,deadline],
     а EPIBTX часто финиширует раньше deadline — backtracking wall-clock-bounded).
     Адаптивно: solve занял весь бюджет → recompute 0 (поле stale, ок). Реализовать
     если median подтвердит ценность механизма (текущая pre-solve кража budget/3
     может быть ровно тем, что съедает выигрыш combo).
3. **Цели по важности + staleness** — реализовано: priority = importance(#агентов
   на цель) × staleness(давность строки). ✅ Round-robin cursor заменён.

## Run D (МЕДИАНА 6 реплик, dense+tunel): combo(s3d6) vs аддитив(s3d0)
Решающий вопрос: добавляет ли dijkstra к флагману-аддитиву.
- dense **+5.9%**, tunel **−3.2%**, TOTAL +5.1%.
- **rand-C +15.2% РОБАСТНО** (combo 6 реплик 18.7–19.6k плотно, аддитив 16–18.8k
  вразброс — ясное разделение). rand-A +2.5%, rand-B/D ~0, room-B +1.7%, maze-A +1.8%.
- **tunnel −3.2%, maze-B −10%** — dijkstra-REPLACE ВРЕДИТ узким (иногда коллапс:
  tunnel-22/24 реплики падают до 111–195). Надежда «вытащить maze/tunnel» НЕ оправдалась.

**Вывод:** dijkstra-REPLACE — win на ОТКРЫТЫХ random (rand-C), регресс на узких →
гейт `dijkstra_random_only=true` (паттерн проекта, разрешён): только RANDOM.

## Run E (МЕДИАНА 6 реплик, dense): ВАЛИДАЦИЯ random_only ship-кандидата
add(s3d0) vs combo+random_only(s3d6, budget_ms=40):
- maze/room (gated OFF): ≈идентичны (maze-A/room-A +0.0%, maze-B −3.4%/room-B −1.5%
  = STEP-шум, тот же конфиг) → **гейт работает, узкие не тронуты**. ✓
- **rand-C +13.0%** (реплики НЕ пересекаются — робастно), **rand-A +3.0%**,
  rand-B −0.2%, rand-D +0.4%. **RANDOM subset +5.9%.**

**SHIP-кандидат:** аддитив (stuck_lambda=3) + `dijkstra_lambda=6, dijkstra_random_only=1,
dijkstra_budget_ms=40` → +5.9% на random (rand-C +13%, rand-A +3%), 0 на узких.

## Run F: A/B pre-solve vs post-solve recompute (option C, директива 2) — post ≈ pre
post-solve(after=1) vs pre-solve(after=0), combo random_only λ6 budget_ms=40, median 6:
rand-A post 11761 / rand-C post 19500 (реплики плотно 19404-19629). НО **CONFOUND:
CPU-contention** — Run F смешал лёгкие pre + тяжёлые post (uncapped recompute, 273s
wall) в одном parallel-16 → pre-ячейки задушены (pre rand-C=16809 vs ЧИСТЫЙ Run E
pre=19300). Истинно: **post ≈ pre** (~19400 rand-C, ~11700 rand-A). На rand-C
pre-solve overhead (40ms/900ms) мал → placement неважен.
**УРОК:** не мешать лёгкие+тяжёлые конфиги в одном parallel-пуле (CPU-contention
скашивает сравнение; run_remote.md предупреждал).

**Ship-решение:** Run-E-валидированный **pre-solve, dijkstra_random_only=1, λ6,
budget_ms=40** (+5.9% random, rand-C +13%, rand-A +3%, узкие байт-в-байт). Option C
(post-solve) = флаг default-off (нейтрален, добавляет сложность).

## Run C: full simple+tunel+dense, {s0d0,s0d6,s3d0,s3d6}, budget_ms=40
Цели: (1) **наконец тест tunnel** (узкие — главная цель «вытащить maze/tunnel»,
в dense их нет); (2) budget_ms=40 → честный overhead для dijkstra vs аддитив;
(3) узкие near-deterministic → надёжный сигнал с 1 прогона. rand медианить отдельно.

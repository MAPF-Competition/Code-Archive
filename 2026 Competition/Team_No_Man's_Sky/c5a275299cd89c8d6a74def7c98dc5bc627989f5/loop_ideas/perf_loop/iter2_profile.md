# iter2 — профиль fulfill hot-path + локализация

Дата: 2026-06-24 · Ветка: `perf-1/march-v3-avx2`

## Находки по ходу (до фикса)

### Измерительный шум solve_ms ±15% между прогонами (КРИТИЧНО)
3 прогона fulfill-A plain-EPIBTX, ОДИН конфиг (baseline SSE2 / v3 / profile):
solve_ms_avg = 139.573 / 143.477 / 163.687 → разброс ±15% (shared dev-сервер
contention, не 1-3%). **Следствие:** iter1 «+2.8%» был В ШУМЕ → корректный вердикт
iter1 = «нет эффекта», не «медленнее». **Надёжный A/B возможен ТОЛЬКО через
`--env-sweep FLAG=0,1` в ОДНОМ прогоне** (relative delta within-run, общий контекст),
не двумя отдельными run_remote. Для iter2+ все оптимизации — runtime-toggle default-off,
A/B одним env-sweep-прогоном.

### Фактический flagship-конфиг на fulfill (config-дамп из run-log)
- planner = **PEPIBTX_LNS** (config.hpp:1363), НЕ plain EPIBTX. Бенч `--planners EPIBTX`
  изолирует inner `EPIBTX::solve()`, который flagship зовёт N×.
- `epibtx.dijkstra: lambda=6 scale=4 recompute_every=5 budget_ms=40 warehouse=1
  random_only=1` → **DHM congestion-Дейкстра АКТИВНА на fulfill** (warehouse gate),
  пересчёт каждые 5 тиков по 40ms. FP-ветки в get_smart_dist_IMPL активны (мой
  iter1 `-ffp-contract=off` это и подстраховал — finished в шуме).
- `epibtx.stuck: lambda=3 random_only=1` (на fulfill? stuck random_only=1 → НЕ
  warehouse, проверить).
- `solve_passes=4 op_inherit=1`.

### DP-sharing (§4.B) — УЖЕ ИССЛЕДОВАН И ОТВЕРГНУТ
`LORR_PEPIBTX_PORTFOLIO_MODE` (pepibtx_lns.cpp:30-47):
- mode 2 (DEFAULT, own dp): N инстансов строят СВОЙ smart_dist_dp параллельно,
  best-of-N. rand-C ~24.8k.
- mode 1 (shared dp от main): инстансы шарят один dp, но main строит его СЕРИЙНО
  (барьер перед потоками) → rand-C ~18k = **−27%**.
→ own-dp (параллельный build, без серийного T_dp-барьера) ПОБЕЖДАЕТ shared-dp.
**DP-sharing вычёркнут** — известный негатив, не повторять.

## Профиль (diag phase_us) — fulfill-A (per-solve, µs)
`--env-sweep LORR_EPIBTX_DIAG_STATS=1` → `[epibtx_diag] phase_us` в server run-log.
Стабильная steady-state строка:
```
init_dist=5040 init_des=2013 seed=7971 solve=25933 cleanup=4822 total=45779
```
| фаза | µs | % | что | паттерн |
|---|---|---|---|---|
| init_smart_dist_dp | 5040 | 11.0 | N×ops HM+DHM lookup | scatter (но HM = одна строка/робот, L2-local) |
| init_robot_desires | 2013 | 4.4 | фильтр+sort | scatter |
| **init_seed_desires** | 7971 | **17.4** | резервация in-prim + free seed | **scatter** (for_each_tick_reservation/used_pos) |
| **solve_loop** | 25933 | **56.6** | build→build_impl→get_used + push-chain | **scatter** (used_pos/used_edge conflict-чек) |
| cleanup | 4822 | 10.5 | cleanup_used_via_prev_paths | scatter (soft-clear по prev-путям) |

**ВЫВОД: hot-path ~85% scatter/memory-latency-bound** (резервация conflict-чек 74% +
HM 11%). Документированный «init_smart_dist доминирует» = лишь 11%; реально доминирует
**solve_loop** (get_used/add/remove). НЕТ contiguous SIMD/memset-цели. Подтверждает
iter1: AVX2 авто-вект бесполезна. **Zen3 нет быстрого gather/scatter → SIMD здесь = тупик.**

**Измерение:** finished СТАБИЛЕН ±0.6% (4 прогона: 19337/19395/19507/19562), solve_ms
ШУМИТ ±15% (139-164). → perf мерить через **finished на budget-bound LNS** (ускорение
inner-solve → больше LNS-итераций → выше finished, измеримо), НЕ через solve_ms.
A/B — `--env-sweep FLAG=0,1` в ОДНОМ прогоне (within-run, общий контекст).

## Эксперимент iter2: software prefetch (MLP) в get_used — default-off
Гипотеза: scatter-промахи в get_used (vertex used_pos + 6 edge used_edge × depth)
сериализованы зависимыми ветками; выдать все ~21 ячеек prefetch'ем upfront →
перекрытие промахов (MLP) → быстрее conflict-чек → больше LNS → выше finished.
Риск корректности = НОЛЬ (prefetch — hint, результат байт-в-байт). Флаг
`LORR_EPIBTX_PREFETCH` (epibtx.cpp:660). **Контр-аргумент:** trip мал (3 depth) — OoO
Zen3 (окно ~256) может уже перекрывать → возможен ~0. Проверяем эмпирически.
A/B: dense EPIBTX_LNS (budget-bound, быстро, 8 карт) `--env-sweep=0,1`.

### Результат — НЕГАТИВ (prefetch = ноль эффекта)
dense EPIBTX_LNS `--env-sweep LORR_EPIBTX_PREFETCH=0,1` (p16×t1, 10k, wall 974s):
| map | pf=0 | pf=1 | Δ% |
|---|---|---|---|
| maze-A | 443 | 443 | +0.00 |
| maze-B | 903 | 895 | −0.89 |
| rand-A | 16339 | 16281 | −0.35 |
| rand-B | 7017 | 7071 | +0.77 |
| rand-C | 25565 | 25324 | −0.94 |
| rand-D | 13492 | 13578 | +0.64 |
| room-A | 1395 | 1376 | −1.36 |
| room-B | 770 | 781 | +1.43 |
| **Σ8** | **65924** | **65749** | **−0.27** |

**Вердикт:** prefetch = **ноль** (Σ8 −0.27% в шуме; per-map ±1.4% случайно, без
направления). Гипотеза «MLP-prefetch перекроет scatter-промахи» ОПРОВЕРГНУТА:
trip get_used мал (3 depth), **OoO-движок Zen3 (окно ~256) уже перекрывает эти
промахи сам** → explicit prefetch избыточен. No-op код удалён (принцип «мёртвые
опции удаляю»); находка сохранена здесь.

**Бонус — методика измерения ВАЛИДИРОВАНА:** within-run `--env-sweep FLAG=0,1` на
budget-bound LNS finished даёт noise floor **±0.5% Σ8 / ±1.4% per-map** — реальный
win должен это превышать. Это рабочий измеритель для будущих итераций (в отличие от
solve_ms ±15% между прогонами). NB: LNS на high-budget картах ОЧЕНЬ медленный
(wall ∝ budget×boundaries: maze-A budget 3000ms → wall 896s) — для быстрых сигналов
использовать plain EPIBTX (solve_ms, 3-run median) либо только fulfill.

## ИТОГ iter1+iter2: SIMD/prefetch per-tick = тупик на scatter-bound hot-path
- iter1: global -march=v3 auto-vec → ноль (AVX2 в холодном коде).
- iter2: профиль → hot-path ~85% scatter/memory-latency; prefetch → ноль (OoO покрывает).
- Единственный остающийся рычаг под reservation-scatter — **bitset-резервация (§4.C,
  cache-density)**: окупается ТОЛЬКО если used_pos/used_edge не влезают в L2 (иначе
  scatter = L2-хиты, латентности нет).

### Размеры резервации (по коду epibtx.cpp:2498-2499)
- `used_pos` = `[get_map().get_size() × depth]` uint32. dense rand 64² ≈ 4097×3×4 = **49KB (L1!)**;
  fulfill warehouse ~70k cells ≈ **840KB (L2-граница)**.
- `used_edge` = `[directed_edges_size × depth]` uint32. dense ≈ **196KB (L2)**; fulfill ≈ **3.4MB (>L2, L3)**.
→ **dense: всё в L1/L2 — cache-промахов нет** (потому prefetch на dense = 0, ОЖИДАЕМО, неинформативно).
  **fulfill: used_edge >L2 — промахи есть.** Cache-рычаг релевантен только на fulfill-масштабе.

### Контр-эксперимент prefetch на fulfill — INCONCLUSIVE (артефакт измерения)
fulfill-A plain EPIBTX `--env-sweep PREFETCH=0,1 --parallel 2 --threads 16`:
finished 19312 vs 19298 (−0.07%, детерминир.); solve_ms 144.3 vs **172.1 (+19%)**;
wall 697 vs 740s. **+19% — НЕ эффект prefetch, а memory-contention двух concurrent
fulfill-ячеек** (parallel=2: по 18GB RSS, делят L3+bandwidth → solve_ms зашумлён,
промпт §6.2 предупреждал). parallel=1 дал бы чистый solve_ms, но 2 ячейки серийно →
cross-cell time-drift ±15%. **Чистого замера <15%-эффекта на shared memory-bound
dev-сервере достичь трудно.**

## ВЕРДИКТ iter1+iter2: SIMD/prefetch per-tick EPIBTX = низкий ROI (рефутирован эмпирически)
1. iter1 global -march=v3 → ноль (AVX2 в холодном коде; hot-path scatter).
2. iter2 профиль → hot-path ~85% scatter/memory-latency; prefetch dense=0 (нет промахов);
   prefetch fulfill INCONCLUSIVE (contention-артефакт).
3. Zen3 нет быстрого gather/scatter → классический SIMD на этом hot-path не применим.
4. Измерение на shared dev-сервере зашумлено (solve_ms ±15% между прогонами; parallel=2
   memory-contention; finished стабилен ±0.6% но детерминир. у plain EPIBTX).

**Остающиеся не-SIMD рычаги (для решения о направлении):**
- (A) bitset-резервация (cache-density used_edge на fulfill) — большой/рискованный
  рефактор (get_used/add/remove/seed/cleanup/undo-journal), коин-флип payoff, трудно
  валидировать байт-в-байт при budget-bound недетерминизме.
- (B) pivot: scheduler (Hungarian cost-матрицы, §4.E) / HM-build / DHM-recompute.
- (C) алгоритмический (меньше get_used/push-chain вызовов) — меняет результат, рискованно.
- prefetch-код (`LORR_EPIBTX_PREFETCH` в `get_used`) **УДАЛЁН** из main как не окупившийся
  (dense ноль; fulfill INCONCLUSIVE из-за parallel=2 contention — не финализировано). Идея и
  результат сохранены здесь; повтор — только при чистом parallel=1 solve_ms-замере на fulfill.

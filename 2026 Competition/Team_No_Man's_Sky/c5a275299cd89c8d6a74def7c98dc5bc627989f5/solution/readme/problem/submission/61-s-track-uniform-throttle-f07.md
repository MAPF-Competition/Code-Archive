[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md) · [S-track](s-track.md) · [Свип](../../scheduler/strack_uniform_throttle_sweep.md)

# #61 — `7d3fb36` «S-track uniform throttle F=0.7 (все карты)» — **S-track 88208 / 5.136 eval; ниже пика 0.8 (−0.188); кривая свипа даёт ПИК на F=0.8**

- **Total score:** **5.136** (eval; наш exact-sum 5.153). **S-track формат, НЕ combined-флагман** (`track=SCHEDULER`).
- **Total tasks:** 88208.
- **Коммит:** `7d3fb36` (2026-07-06, ветка `scheduling-20/strack-uniform-70pct`). 3-я точка свипа единого F — [strack_uniform_throttle_sweep.md](../../scheduler/strack_uniform_throttle_sweep.md).

## Результаты vs #60 (0.8) — спад пика

| Map | #60 (0.8) | #61 (0.7) | Δ | Комментарий |
|---|---:|---:|---:|---|
| bos | 7914 | 8055 | +141 | ≈ |
| fulfill-A | 11901 | 12390 | +489 | +4% (хочет больше throttle) |
| fulfill-B | 26832 | 26436 | −396 | чуть вниз |
| fulfill-C | 7337 | 8551 | +1214 | +17% (восстанавливается) |
| iron | 19791 | 19573 | −218 | ≈ |
| maze-A | 153 | 142 | −11 | шум |
| maze-B | 202 | 190 | −12 | шум |
| orz | 4000 | 4258 | +258 | медленно растёт (хочет ~0.3) |
| **rand-A** | 9369 | 7681 | **−1688** | 🚨 −18% — open-random переtroттлен при 0.7 |
| room-A | 446 | 380 | −66 | −15% |
| room-B | 575 | 552 | −23 | −4% |
| **Total** | 88520 / 5.324 | 88208 / **5.136** | −0.188 | ниже пика |

## Анализ

1. **Кривой свипа: `0.9 (4.927) < 0.8 (5.324) > 0.7 (5.136)` → ПИК на F=0.8.** 0.7 просел на −0.188 vs 0.8.
2. **Причина спада 0.8→0.7 — rand-A −18%** (9369→7681): open-random хочет высокий F (мало троттла), при 0.7 переtroттлен. room-A −15% тем же механизмом.
3. **Что подросло (хотят больше throttle):** fulfill-C +17% (8551), fulfill-A +4%, orz +6% (медленно) — но эти плюсы НЕ компенсируют rand-A/room-обвал.
4. **Форма кривой = баланс на 0.8:** выше (0.9) недотроттлены orz/fulfill-C; ниже (0.7) переtroттлены rand-A/warehouse. Ниже 0.7 rand/warehouse продолжат падать, orz/fulfill-C расти — но rand-обвал скорее перевесит (гипотеза, проверяется свипом вниз).
5. **Следующая идея после свипа:** uniform-0.8 (лучший единый) **+ per-map override на orz/fulfill-C** (им дать тяжёлый throttle 0.3/0.6 поверх базы 0.8) — гибрид может побить и чистый uniform, и старый per-map.
6. `[Invalid Schedules]` на fulfill-A, iron, maze-B, orz.

- **LH/★:** 0 NEW; source `current_max` = #56.
- **Verdict:** промежуточная точка. **Лучший S-track остаётся #60 (uniform 0.8, 5.324)**. Combined-флагман — **#56** (9.809).

---
**Пересборка:** `git checkout 7d3fb36 -- solution/src/ && ./compile.sh`

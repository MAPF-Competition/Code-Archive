# EPIBTX4 direction-first — полный бенч (2026-07-02, planning-29) — NEGATIVE

Три прогона, фрейм: mode STEP, scheduler/executor/guidance = CONFIG (kDefaults, GG ENABLE),
10k тиков, реальный delay. Вердикт и механика — `solution/readme/planners/baselines_solvers.md`
(секция EPIBTX4), статус исследования — `solution/readme/todo/15_epibtx4_direction_first.md`.

## Команды

```
# run 1 (dense, dir-first A/B; simple+tunnel в аргументах избыточны — dense их включает, _dedup)
./scripts/run_remote.sh --scenarios simple tunnel dense --planners EPIBTX EPIBTX4 --parallel 64 --threads 1

# run 2 (fulfill + target-reservation sweep; EPIBTX-ячейки с TR-env = дубли baseline)
./scripts/run_remote.sh --scenario fulfill-A fulfill-B --planners EPIBTX EPIBTX4 \
    --env-sweep LORR_EPIBTX4_TARGET_RESERVATION=0,1 --parallel 4 --threads 16

# run 3 (group-cap sweep; EPIBTX ×4 дубля = within-run шум-репер, cap0 = 2-й прогон dir-first)
./scripts/run_remote.sh --scenario dense --planners EPIBTX EPIBTX4 \
    --env-sweep LORR_EPIBTX4_GROUP_CAP=0,1,2,3 --parallel 64 --threads 1
```

## run 1 — dense, EPIBTX vs EPIBTX4 (finished, Σ по группам)

| группа | EPIBTX | EPIBTX4 | Δ% |
|---|---:|---:|---:|
| simple | 1027 | 1088 | +5.94% |
| tunnel | 4783 | 4811 | +0.59% |
| maze | 12333 | 11717 | −4.99% |
| room | 20167 | 19450 | −3.56% |
| rand | 54426 | 51366 | −5.62% |
| **Σ** | **92736** | **88432** | **−4.64%** |

Хвосты per-scenario: maze бимодален (maze-120 −60.7%, maze-40 −45.8% ↔ maze-160 +35.1%,
maze-200 +43.0%); rand когерентно минус (−2.0…−7.9%); wait% растёт (rand-A 23.4→26.6,
rand-C 20.2→23.8 при том же plan_ms).

## run 2 — fulfill, dir-first + TARGET_RESERVATION

| ячейка | fulfill-A | fulfill-B |
|---|---:|---:|
| EPIBTX (дубль TR=0/TR=1) | 20469 / 20494 (спред 0.12%) | 30501 / 30560 (0.19%) |
| EPIBTX4 (dir-first) | 20222 (−1.27%) | 30058 (−1.55%) |
| EPIBTX4 + TR=1 | 18623 (−9.07%) | 28505 (−6.63%) |

TR: agents_moving_avg выше (A: 6843→7041), wait% ниже (27.8→24.3), finished ниже —
over-reservation: объезды вместо эффективного ожидания.

## run 3 — dense, group-cap sweep (vs EPIBTX dup-mean 91742; дубли Σ [89852, 92197, 92267, 92651], спред 3.05% — один выброс, без него 0.5%)

| группа | cap0 | cap1 | cap2 | cap3 | dup-шум группы |
|---|---:|---:|---:|---:|---:|
| simple | +4.06% | −19.47% | −9.46% | −5.08% | 1.56% |
| tunnel | +3.86% | −35.07% | −22.31% | −17.85% | 0.44% |
| maze | −0.30% | −45.16% | −29.08% | −33.83% | 7.64% |
| room | −4.02% | −8.25% | −1.91% | −6.41% | 0.85% |
| rand | −4.44% | −32.87% | −22.56% | −19.14% | 3.18% |
| **Σ Δ%** | **−3.26%** | **−29.05%** | **−18.73%** | **−18.08%** | |

2-run dir-first (run1 −4.64% / run3-cap0 −3.26%) → среднее **−3.95%**, знак стабилен.

## Сырьё

- `capsweep_csv/` — CSV run 3 (51 сценарий-файл; строки: EPIBTX ×4 cap-дубля + EPIBTX4 cap0..3).
- `run{1,2,3}_*.log` — полные логи run_remote (rsync-прогресс вырезан).
- ⚠ CSV и out.json прогонов 1-2 затёрты mirror-pull'ами последующих прогонов (одинаковые
  имена файлов в `logs/`). Таблицы выше — единственный сохранившийся агрегат run 1-2;
  per-scenario разбивка run 1 (включая maze-хвосты) зафиксирована в
  `solution/readme/planners/baselines_solvers.md`.

# iter1 — heatmap spatial-spread enable (cheby r2 f0.5), 2026-06-23

Авторесёрч-итерация: валидация + включение spatial-spread movement-heatmap
(`LORR_EPIBTX_STUCK_SPREAD_MODE`), задокументированного как top-EV рычаг
(+4.2% dense, 2026-06-20, `loop_ideas/heatmap/`). Ветка `planning-2/heatmap-spread-cheby`.

## Команды
Small/dense 3-rep A/B (base m0 / ortho m1 / cheby m2, r2 f0.5):
```
PULL_JSON=0 ./scripts/run_remote.sh --scenario simple tunel dense --planners EPIBTX \
  --env-sweep LORR_EPIBTX_STUCK_SPREAD_MODE=0,1,2 --env-sweep LORR_EPIBTX_STUCK_RADIUS=2 \
  --env-sweep LORR_EPIBTX_STUCK_RADIUS_FALLOFF=0.5 --parallel 16 --threads 1 --steps 10000
```
(×3 reps → `3rep/rep{1,2,3}/`). Fulfill регресс (m0/m1/m2): `--scenario fulfill-A fulfill-B
... --parallel 2 --threads 16` → `fulfill-{A,B}_regression.csv`.

## Результаты
**Small/dense 3-rep MEDIAN by family (base / ortho / cheby):**
| family | base | ortho m1 | cheby m2 |
|---|--:|--:|--:|
| rand | 50396 | +0.82% | **+2.27%** |
| tunnel | 4059 | +3.92% | **+5.54%** |
| simple | 831 | +0.48% | +1.32% |
| maze | 1255 | **−7.09%** | +0.40% |
| room | 2225 | +2.65% | −0.67% |
| **TOTAL** | 58766 | +0.93% | **+2.33%** |

**Fulfill регресс-чек (1-rep, p2t16):** base / ortho / cheby
- fulfill-A: 19161 / +0.85% / −0.05%
- fulfill-B: 29673 / +0.02% / −0.21%
→ нейтрально (в шуме) для обоих. Cheby wall чуть выше (717 vs 682s ortho), но
throughput нейтрален (kernel-cost не индуцирует move_all_wait tax на 10k агентов).

## Вердикт: ВКЛЮЧЕНО (cheby r2 f0.5)
- **CHEBY (mode 2) выбран:** +2.33% small/dense (3-rep median, 4/5 семейств +),
  нейтрален fulfill. Лучше ortho (+0.93%, маze −7.09% регресс).
- Прир-арт +4.2% (2026-06-20) **ДЕКЕЙнул до +2.33%** (кодбейз эволюционировал; ortho
  потерял dense-выигрыш — doc-claim ortho≈cheby больше не держится, только cheby+).
- kDefaults: `stuck_spread_mode 0→2`, `stuck_radius 0→2` (falloff 0.5 уже). Reversible:
  `LORR_EPIBTX_STUCK_SPREAD_MODE=0`. Коммит `fc0bac94`.
- **Остаточный риск (не проверен):** iron/orz/bos (orz/bos крашат на baseline; iron
  navigation-limited + cheby kernel-cost 25 клеток/агент). Прогнать перед submission.

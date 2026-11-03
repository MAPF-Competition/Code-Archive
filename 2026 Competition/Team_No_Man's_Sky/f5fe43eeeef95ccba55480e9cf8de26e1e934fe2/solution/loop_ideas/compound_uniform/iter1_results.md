# C1 — RANDOM-only threshold-accepting (anneal_tol) поверх uniform-RO — НЕГАТИВ (planning-17)

Гипотеза синтезатора (ideas-раунд compound_uniform): под `obj_uniform_power` RANDOM-ONLY
плато rand окружено sacrificial-ходами, чей flat Σ-diff на один шаг −diff, затем +diff после
прохода хвостов. Малый `anneal_tol` (threshold-accepting) сделал бы escape ДОСТИЖИМЫМ
(flatten уже сделал его ВЫГОДНЫМ) → две мультипликативные ручки → rand +1.5-4% поверх uniform-RO
+ ужатие rand-C дисперсии. Машинерия strict→anneal + best-incumbent restore УЖЕ в `solve()`
(epibtx_lns.cpp:341-398), env-only/не-map-gated → C1 = config-tol + `MapType::RANDOM` гейт (~10 строк).

Флаг `LORR_EPIBTX_LNS_ANNEAL_TOL_CFG=<double>` + `LORR_EPIBTX_LNS_ANNEAL_TOL_RANDOM_ONLY`
(default tol=0 → байт-в-байт; std::max со старым env `LORR_LNS_ANNEAL_TOL`).

## A/B (rand p16×t1 10k SYNC_STEP, uniform-RO ВКЛ во всех армах, свип tol∈{0,1,2,4})
Команда:
```
./scripts/run_remote.sh --scenarios rand --planners EPIBTX_LNS \
  --threads 1 --parallel 16 --build-jobs 64 --steps 10000 \
  --env-sweep LORR_PLANNER_MODE=SYNC_STEP \
  --env-sweep LORR_EPIBTX_OBJ_UNIFORM_POWER=1 \
  --env-sweep LORR_EPIBTX_OBJ_UNIFORM_POWER_RANDOM_ONLY=1 \
  --env-sweep LORR_EPIBTX_LNS_ANNEAL_TOL_CFG=0,1,2,4
```
finished tasks (tol=0 = текущий submit-baseline = uniform-RO без anneal):

| scenario | tol=0 | tol=1 | tol=2 | tol=4 |
|---|---|---|---|---|
| **rand-A (EVAL)** | **19627** | 18817 (−4.13%) | 19554 (−0.37%) | 19590 (−0.19%) |
| rand-B | 8931 | 8884 | 8941 | **9063 (+1.48%)** |
| rand-C | **31774** | 30167 | 26484 (−16.6% шум-выброс) | 32100 (+1.03%) |
| rand-D | 15383 | 15161 | **15410 (+0.18%)** | 15025 |
| **TOTAL** | **75715** | 73029 (−3.55%) | 70389 (−7.03%) | 75778 (**+0.08%**) |

## Вердикт: НЕГАТИВ (не компаундит)
- **Ни один tol не бьёт baseline на EVAL-карте rand-A.** Лучший — tol=0. tol=1 даже −4.13% (вред).
- TOTAL: лучший arm tol=4 = **+0.08%** = мёртвый ноль (внутри ~1.5% floor). tol=1/2 регрессируют.
- rand-C tol=2=26484 — это 900ms-клон дисперсия (tol=4=32100>tol=0=31774), НЕ anneal-эффект.

## Корень (почему не работает — по коду + диагностикам)
`best-incumbent restore` (epibtx_lns.cpp:373-398) гарантирует возврат cur_score ≥ strict-оптимума,
т.е. anneal **НИКОГДА не вернёт cur_score ВЫШЕ**, чем дал бы строгий hill-climb. Anneal помогает
ТОЛЬКО если пересечение dip приводит к строго лучшему incumbent позже — на rand это редко: strict-
оптимум под uniform-flatten **уже** в хорошем бассейне (uniform-RO извлёк sacrificial-выигрыш ещё
в seed/строгих свипах). Диагностики подтверждают: anneal активировался (op_considered_avg
7899→10231 на tol=1, recursion_avg 772→951, build_reject_share 0.042→0.057), НО wandering заменил
продуктивные строгие свипы → нейтрал (tol=4) / вред (tol=1,2). lns_sweeps_avg ~46 во всех армах
(бюджет не «простаивает» после плато, как предполагал синтезатор — он тратится на строгие свипы).

## Урок (вычёркиваем из поиска)
**SEARCH/ACCEPTANCE-ось исчерпана для rand под uniform-RO.** Выигрыш rand был на OBJECTIVE-оси
(flatten весов = uniform-RO, captured). Релаксация acceptance (anneal) не находит лучший бассейн —
строгий поиск под flatten уже его находит. Это сильный сигнал, что и другие search-side леверы
(blocker-first reorder, ILS-kick, stuck-reseed) тоже within-noise (синтезатор это предсказал:
«beyond C1 remaining ideas incremental and noise-prone»). Флаг оставлен default-off на ветке
planning-17 (негатив, не мёржится). Следующий пивот — не очередной LNS-search-твик, а OUTSTANDING
половина цели: **EPIBTX3 > EPIBTX (greedy base)**, где uniform-RO дал within-noise (greedy не
эксплуатирует flatten как LNS-свипы) — нужен левер для single-pass greedy build на rand.

# iter1 BASELINE (clean, parallel=8 honest wall-clock)

Команда: `./scripts/run_remote_snapshot_bench.sh --scenario simple tunel dense fulfill --lns-budgets 50 200 --parallel 8` (reuse снимков). 2026-06-14 22:06 на сервере (64 ядра).

```
group   scenario    map        agents    EPIBTX     LNS@50     LNS@200   bestΔ%
simple  simple_1..8 SIMPLE     1..8      33..107    +5%        =@50      +0..+11%
tunel   tunnel_*    SIMPLE     2..28     ...        ...        =@50      +0..+20%
dense   maze-A      MAZE       50        10745.3    10884.3    10884.3   +1.3%
dense   room-A      ROOM       200        8008.7     8880.1     8892.5   +11.0%
dense   rand-A      RANDOM     1500      31505.6    33119.4    33834.3   +7.4%
fulfill fulfill-A   WAREHOUSE  10000   -163557.5   -84454.5   354190.6  +316.6%
fulfill fulfill-B   WAREHOUSE  5000    427501.7   377599.4   679787.2   +59.0%
```

## Выводы (data-confirmed, honest budget)
1. **fulfill-A: base = −163557, LNS@50 = −84454 (ВСЁ ЕЩЁ минус!), LNS@200 = +354190.**
   50 мс не хватает LNS, чтобы выбраться из ямы базового solve. → Улучшать БАЗУ (warm-start /
   score-floor) выгодно и для base, и для low-budget LNS.
2. **fulfill-B: LNS@50 (377599) < base EPIBTX (427501).** LNS делает ОДИН базовый проход +
   рефайн; на 50 мс не догоняет 4-проходный multi-pass базы. → LNS должен прогонять multi-pass
   базу (или хотя бы не уступать ей) перед LNS-циклом.
3. dense/simple/tunel: LNS@50 ≈ LNS@200, оба бьют базу на +1..+20%. На малых картах
   бюджета хватает.

## Целевые рычаги iter1 (по данным)
- **(A) Score-floor / лучший warm-start базового EPIBTX на warehouse** — снять −163k на fulfill-A.
  Реализуемо: revert net-отрицательных FREE-агентов в WAIT, где их curr_cell свободна на всех
  depth (forced-агенты не трогать). Под флагом default-off.
- **(B) Multi-pass база в EPIBTX_LNS** — чтобы LNS@low-budget ≥ base (fulfill-B).
- Метрика iter1: убрать минусы fulfill-A (base+LNS@50), поднять fulfill-B LNS@50 ≥ base,
  не регрессить dense/simple/tunel.
```

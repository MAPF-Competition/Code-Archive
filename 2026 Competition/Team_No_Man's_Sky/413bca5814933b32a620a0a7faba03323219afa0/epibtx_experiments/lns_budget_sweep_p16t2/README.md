# EPIBTX vs EPIBTX_LNS — свип бюджета (parallel 16, threads 2)

Дата: 2026-06-14. Сервер (64 ядра). Стенд: `scripts/epibtx_snapshot_bench.py`
(см. `solution/readme/tooling/epibtx_replay.md`).

## Конфиг прогона
```
./scripts/run_remote_snapshot_bench.sh --scenario simple tunel dense fulfill \
    --lns-budgets 10 50 200 --parallel 16 --threads 2
```
- Снимки: ~100/сценарий, дамп каждые ~100 тиков (STEP), HM-only пайплайн.
- `--parallel 16` — 16 тиков одновременно (thread-pool по тикам, HM строится один
  раз на сценарий). `--threads 2` — worker-потоки планера на тик (для
  EPIBTX/EPIBTX_LNS — однопоточны, поэтому влияет лишь на `make -j32`).
- Сравнение: EPIBTX (flagship multi-pass) vs EPIBTX_LNS при бюджете 10 / 50 / 200 мс.
- score = `Σ_r (smart_dist(r,0) − smart_dist(r,desired_r))·robot_power[r]` (выше = лучше).
- Данные: `compare.txt` (таблица) + `csv/replay_<group>_<scenario>_<config>.csv`
  (per-snapshot: tick, agents, ref/replay score, rel_diff, solve_ms).

## Таблица (avg score по снимкам)
```
group   scenario       map      agents      EPIBTX      LNS@10      LNS@50     LNS@200   best Δ%
simple  simple_1       SIMPLE        1        44.3         1.6        44.3        44.3     +0.0%
simple  simple_4       SIMPLE        4        76.5        -0.8        84.3        84.3    +10.1%
simple  simple_6       SIMPLE        6        69.9        10.7        77.9        77.9    +11.5%
tunel   tunnel_10      SIMPLE       10       129.4         1.2       155.4       155.4    +20.1%
tunel   tunnel_16      SIMPLE       16       143.9         3.8       166.8       166.8    +15.9%
tunel   tunnel_22      SIMPLE       22       134.2         7.2       148.3       148.3    +10.5%
dense   maze-A         MAZE         50     10745.3       553.6     10884.3     10884.3     +1.3%
dense   room-A         ROOM        200      8008.7      1632.9      8868.1      8886.9    +11.0%
dense   rand-A         RANDOM     1500     31505.6      6245.3     30351.1     33868.8     +7.5%
fulfill fulfill-A      WAREHOUSE  10000   -163557.5     33302.4     30106.8    416585.5   +354.7%
fulfill fulfill-B      WAREHOUSE   5000    427501.7     46570.7     71461.6    683998.5    +60.0%
```
Полная таблица по всем 26 сценариям — в `compare.txt`.

## Выводы
- **LNS@10 почти везде проваливается** (часто ниже EPIBTX в разы): за 10 мс
  успевает только базовый проход EPIBTX::solve() (1 pass), а LNS-рефайнмент почти
  не крутится; на крупных инстансах базовый solve один даже не успевает.
- **LNS@50 уже обгоняет multi-pass EPIBTX** на большинстве: simple +5…+12%,
  tunel +5…+20%, dense maze +1.3% / room +11% / rand +7.5% (rand'у к пику нужно
  ближе к 200 мс: 30351→33868).
- **Warehouse — самый яркий случай:** flagship EPIBTX буксует (fulfill-A даёт
  ОТРИЦАТЕЛЬНЫЙ score −163557 — multi-pass хуже «стоять»!), а EPIBTX_LNS@200
  вытягивает в +416585 (**+354.7%**); fulfill-B +60%. На плотном warehouse LNS с
  достаточным бюджетом — решающий выигрыш.
- `tunnel_28` +81589% — артефакт деления (gridlock, EPIBTX и LNS ≈ 0).

Практический вывод: **EPIBTX_LNS оправдан при бюджете ≥50 мс** (на мелких/средних
картах); при 10 мс чистый multi-pass EPIBTX лучше. На больших/плотных (rand,
warehouse) LNS даёт основной прирост — особенно при бюджете ~200 мс.

Воспроизводимость: EPIBTX (детерминирован) даёт `replay_score == ref_score`
бит-в-бит (`rel_diff≈0` в CSV). `--parallel` не влияет на score (проверено:
1/4/8/16 → идентичные значения).

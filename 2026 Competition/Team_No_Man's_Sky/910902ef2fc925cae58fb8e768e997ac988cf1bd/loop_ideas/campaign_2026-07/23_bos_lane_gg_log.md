# Task 23 — bos lane-GG log (campaign 2026-07)

Та же атака lane-GG (scripts/lane_gg.py, wall-on-right) на Boston_0_256 (2000 агентов).
Фрейм: EPIBTX d3, STEP (флагман bos: config.hpp BOS→EPIBTX, mode STEP), 10k, p4×t16.
bos = 28 физических компонент (split connectivity-verify обязателен).

## Baselines (EPIBTX d3 STEP)

| guidance | bos finished |
|---|--:|
| DISABLE | 7976 |
| **ENABLE (file Boston_0_256.txt)** | **14460** |
| PROGRAM (set_city) | 8090 |

**Файловый GG = +81% над DISABLE, +79% над PROGRAM** — Boston_0_256.txt отлично
захэндкрафчен (ПРОТИВОПОЛОЖНО orz, где file был ХУЖЕ set_game). Бар для lane-вариантов
очень высокий = **14460**. set_city (PROGRAM) слепой (grid 200/20) → почти как DISABLE.

## Lane-варианты (vs file 14460 / PROGRAM 8090)

| вариант | finished | vs file 14460 | vs PROGRAM 8090 |
|---|--:|--:|--:|
| lanes_vor | 10977 | **−24%** | **+36%** |
| lanes_vor_rnd_s1 | 10702 | −26% | +32% |

**Lane-GG БЬЁТ set_city PROGRAM на +36%** (set_city = слепой grid 200/20, плохой для bos),
но ПРОИГРЫВАЕТ хэндкрафт-файлу Boston_0_256.txt на −24%. Флагман ships ENABLE=file (14460)
→ lane не вин.

## ФИНАЛ ЗАДАЧИ 23 — [negative]
lane-GG (wall-on-right) — приличный generic GG (бьёт слепой set_city +36%), но НЕ бьёт
хороший map-specific GG. На bos это хэндкрафт-файл (+31% над lane); на orz — set_game.
Паттерн: **generic lane-GG ≈ хорош где нет качественного map-GG, но проигрывает
специализированному.** bos file уже отличный → static lane не нужен. Багфикс benchmark.py
(_env_short_val) нужен на любой ветке с LOAD_GG.

**Наблюдение для будущего:** set_city (PROGRAM для CITY) = слепой grid, ХУЖЕ generic lane
на +36% и ХУЖЕ file на −79%. Если появится CITY-карта БЕЗ хэндкрафт-файла — lane-GG (или
любой топологичный GG) сильно побьёт set_city. Но для Boston файл есть.

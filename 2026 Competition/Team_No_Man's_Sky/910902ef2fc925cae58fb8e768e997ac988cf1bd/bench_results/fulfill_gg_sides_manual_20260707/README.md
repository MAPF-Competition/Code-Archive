# fulfill GG A/B: DISABLE / ENABLE(committed) / flow(manual sides) — 2026-07-07

Карта: warehouse_long_corridor_large (140×500). Планировщик **EPIBTX(3)** (plain d3),
scheduler TOPK_HUNGARIAN_GREEDY BACKGROUND+reassign, executor PRIORITY_TPG (kDefaults).
10k тиков, real delay, --parallel 4 --threads 16, 1-run каждый.

## finished tasks

| GG | fulfill-A | fulfill-B |
|---|---:|---:|
| DISABLE | 8639 | 12877 |
| ENABLE (committed guidance_graphs/warehouse_long_corridor_large.txt) | 23266 | 33122 |
| flow (manual sides, LORR_LOAD_GG=lane_gg.py --flow-in) | 16846 | 29500 |

flow vs ENABLE: fulfill-A −27.6%, fulfill-B −10.9% (flow хуже committed-GG).
flow vs DISABLE: fulfill-A +95%, fulfill-B +129% (flow сильно лучше no-guidance).

Вывод: manual «sides» flow-GG не заменяет production-GG (поле грязное:
rogue=1860, left_feed=1068 при конвертации lane_gg.py). [negative]

## Команды
```
python3 scripts/lane_gg.py --map example_problems/warehouse.domain/maps/warehouse_long_corridor_large.map \
  --flow-in gg_viz/warehouse_long_corridor_large_lanes2/warehouse_long_corridor_large_sides_manual.flow \
  --out solution/guidance_graphs --tag _sides_manual --zoom 10,10,120,400
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --planners "EPIBTX(3)" --guidances DISABLE ENABLE --parallel 4 --threads 16
./scripts/run_remote.sh --scenarios fulfill-A fulfill-B --planners "EPIBTX(3)" --guidances FILE \
  --env-sweep LORR_LOAD_GG=solution/guidance_graphs/warehouse_long_corridor_large_lanes__sides_manual.txt --parallel 4 --threads 16
```
Примечание: pull зеркалит logs/ с --delete → локально сохранилась только CSV Run B (flow);
цифры Run A (DISABLE/ENABLE) извлечены до перезаписи и записаны выше.

## Build fix
main собирался сломанным: shared_env_bridge.cpp/config.{cpp,hpp} ссылались на
никогда-не-закоммиченный environment/tidal_doors.{cpp,hpp} (забыт git add в 0d25247).
tidal-интеграция вырезана (36 удалений) — main снова собирается.

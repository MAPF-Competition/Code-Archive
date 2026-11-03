# Scheduler-track guidance graphs (эксперименты)

GG-дампы **специально для Scheduling-track**, НЕ для combined-флагмана. Отдельно от
основного `../orz900d.txt` (combined lane-GG danger554), чтобы не подхватываться авто-путём.

**Зачем:** на S-track сервер форсит stock planner/executor, живёт только наш scheduler.
Гипотеза (юзер, 2026-07-11): дать scheduler'у GG со **штрафом за проход через узкие места**,
чтобы его HeuristicMatrix стал GG-aware → scheduler брал чуть другие задачи, реже ведущие
через узкие коридоры orz (orz — весь наш gap с конкурентом на S-track, см.
[../../readme/todo/49_strack_scheduler_research.md](../../readme/todo/49_strack_scheduler_research.md)).

**⚠ На S-track guidance по умолчанию DISABLE** (профиль `Track::SCHEDULER`). Чтобы GG
применился — нужен `LORR_GUIDANCE=ENABLE` (перебивает профиль, т.к. env парсится ПОСЛЕ
`apply_track_profile`) + `LORR_LOAD_GG=<path>`. GG применяется гейтом bridge только при
`guidance != DISABLE`.

## Файлы

- `orz900d_narrow100.txt` — orz900d, пустой GG (всё нейтрально) + **штраф 100 за проход
  через узкие места** (106784 план-клеток с весом 100; остальное — норм 1). Отредактирован
  вручную в `scripts/gg_editor.html` из пустого flow (`gg_viz/orz900d_lanes2/orz900d_empty.flow`).

## Тест (A/B на S-track)

```
./scripts/run_remote.sh --scenario orz \
    --guidances DISABLE ENABLE \
    --env-sweep LORR_TRACK=SCHEDULER \
    --env-sweep LORR_LOAD_GG=solution/guidance_graphs/scheduler_track/orz900d_narrow100.txt \
    --steps 10000 --threads 16 --parallel 2
```

- ячейка `guidance=DISABLE` = baseline S-track (GG игнорируется);
- ячейка `guidance=ENABLE` = scheduler с narrow100-GG.

## 🔴 Результат A/B (2026-07-11, local run_remote, orz 4000 агентов, 10k тиков, p2×t16)

| Ячейка | finished | throughput |
|---|---:|---:|
| DISABLE (baseline, GG не применён) | **3508** | 0.3508 |
| ENABLE (narrow100 GG применён) | **3493** | 0.3493 |

**Δ = −15 (−0.4%) — в пределах шума (orz 1-run ±~10%). GG НЕ ПОВЛИЯЛ.** Негатив.

Тест валиден (лог подтверждает): ENABLE-ячейка — `LORR_GUIDANCE resolved to ENABLE`,
`loaded GG (656x1491)`, throttle orz=0.3 в обеих; отличие ровно в применении GG.

**Причина (гипотеза, уверенность ~высокая):** на S-track планер — **stock** (наш GG не читает),
а scheduler назначает задачи по HeuristicMatrix, которая **не GG-aware** (строится из walls-only
графа, штрафы GG в неё не входят) → narrow100-штраф не меняет «ближайшие» задачи → тот же выбор.
GG на S-track кормил бы только планер, а он не наш. **Чтобы идея заработала — нужен код-change:
scheduler-HM должна строиться с учётом загруженного GG** (тогда штраф за узкие места изменит
distance→ранжирование задач). Пока идея на текущем коде НЕ проходит. Разбор — todo/49.

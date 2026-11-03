[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md) · [E-track](e-track.md)

# #53 — `5b7cf58` «E-track: PRIORITY_TPG executor + max_passes 2→4 (поверх #42)» — **🚨 РЕГРЕСС vs #42: 4.246 (E-track 70132 tasks) vs #42 4.351 (71268); НЕ сабмит**

- **Трек:** Execution Track (E-track), ветка `etrack-1/priority-tpg-maxpasses4`. Сервер форсит stock MAPFPlanner/TaskScheduler/Entry → значим только **executor = PRIORITY_TPG**. Конфиг = ровно #42 (`planner/scheduler/mode → DEFAULT`, `guidance → DISABLE`, `executor → PRIORITY_TPG`, `use_hm_distance=true`) **с единственным изменением: `executor.priority_tpg.max_passes 2 → 4`** ([config.hpp:2370](../../../src/utils/config.hpp), env `LORR_PRIORITY_TPG_MAX_PASSES`).
- **Гипотеза (из execution-1):** локальный dense-бенч давал `max_passes 2→4` = **+5.6..+7.29%** (MSEPIBTX +7.29% / TFOG-планер +5.6%), нейтрал на fulfill → ожидали плюс над #42 на E-track.
- **🚨 На E-track НЕ перенеслось — net регресс: Total 70132 / 4.243 (eval-отчёт; наш exact-sum 4.246 под #52-max) vs #42 71268 / 4.351 → −1136 tasks (−1.6%), −0.105 (exact) / −0.108 (eval).** Объективная метрика (tasks) max-независима — это реальный минус, не артефакт пересчёта score.
- **Покарта vs #42 (objective tasks, оба под одним max):**

  | Map | window_size | #42 mp2 | #53 mp4 | Δ tasks | Δ% |
  |---|---:|---:|---:|---:|---:|
  | rand-A | 1 | 8597 | 8420 | −177 | −2.1% |
  | maze-B | 2 | 155 | 147 | −8 | −5.2% |
  | room-A | 3 | 397 | 375 | −22 | −5.5% |
  | fulfill-B | 4 | 23907 | **22337** | **−1570** | **−6.6%** |
  | maze-A | 4 | 87 | 93 | +6 | +6.9% |
  | room-B | 4 | 533 | 474 | −59 | −11.1% |
  | fulfill-C | 4 | 7790 | 7973 | +183 | +2.3% |
  | bos | 6 | 5907 | 5672 | −235 | −4.0% |
  | iron | 11 | 14864 | 15367 | +503 | +3.4% |
  | orz | 11 | 1629 | 1686 | +57 | +3.5% |
  | fulfill-A | 11 | 7402 | 7588 | +186 | +2.5% |
  | **Total** | | **71268** | **70132** | **−1136** | **−1.6%** |

- **Паттерн:** все 3 **длинно-window карты (window=11: iron / orz / fulfill-A) выиграли** от mp4 (+2.5..+3.5%) — там executor менее значим, лишние passes не вредят. Бóльшая часть коротко/средне-window карт **просела**; решающий минус — **fulfill-B −1570** (window=4, warehouse — именно тот режим, где executor = bottleneck, и где конкурент берёт +35.6%). Net тащит вниз fulfill-B + room/bos/rand. Вывод: `max_passes=4` чрезмерно «дорезолвивает» цепочки на коротком window и режет throughput там, где executor решает.
- **0 NEW ★/LH** — каждая ячейка ниже нашего же combined-record (E-track tasks на порядок меньше combined). current_max не сдвинут; **source остаётся [#52](52-per-map-planner-override.md)** (E-track делит max_global с combined). Держим 4 LH (fulfill-B #48, rand-A #49, room-A #45, orz #25).
- **⚠ Warnings:** `[Invalid Actions]` на fulfill-A/B/C; `None` на bos/iron/maze-A/maze-B/orz/rand-A/room-A/room-B.
- **⚠ Документ vs данные:** `ETRACK_SUBMIT.md` в коммите заявлял «max_passes=4 = чистый плюс над #42-конфигом» (на основе локального dense-бенча). **Eval это опровергает** — по правилу «источник истины = данные, не доки»: на реальных E-track-картах mp4 = регресс. Откат `max_passes → 2` возвращает ровно к #42.
- **Verdict:** **`max_passes=4` НЕ переносится на E-track — net −1.6% tasks / −0.11 score vs #42.** Локальный dense-выигрыш не воспроизводится на E-track-картах (другой планер DEFAULT + другой профиль карт). **НЕ сабмит — #42 (mp2) остаётся E-track-конфигом 1-го уровня.** Caveat: 1-run eval, малые maze/room шумят, но fulfill-B −6.6% + согласованный net делают это реальным минусом, а не шумом. **Вывод для поиска: вычёркиваем глобальный `max_passes`-bump на E-track; апсайд executor'а — структурный фикс `process_new_plan` MCP на коротком window** (см. [e-track.md](e-track.md), [executor/improve.md](../../executor/improve.md)).

---
**Пересборка:** `git checkout 5b7cf58 -- solution/src/ && ./compile.sh` (откат mp4→mp2: env `LORR_PRIORITY_TPG_MAX_PASSES=2` = #42-конфиг)

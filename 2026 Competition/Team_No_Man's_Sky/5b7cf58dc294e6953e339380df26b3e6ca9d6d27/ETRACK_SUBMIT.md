# E-track сабмит — PRIORITY_TPG executor + max_passes=4

Ветка: **`etrack-1/priority-tpg-maxpasses4`**. Готова к сабмиту на Execution Track.

## Что это

Чистый **executor-сабмит** для E-track. На E-track сервер форсит stock planner/scheduler/Entry →
значим **только executor**. Наш executor = **PRIORITY_TPG** (per-tick priority-sort + multi-pass
fixpoint + predict_resolve), с улучшением **max_passes 2→4**.

База — конфиг прошлого 1-го места E-track (#42 `86fe488`: planner/scheduler/mode→DEFAULT,
guidance→DISABLE) + единственное изменение параметров: **max_passes 2→4**.

## Config (config.hpp kDefaults), 5 значений

| поле | E-track значение | combined-флагман | зачем |
|---|---|---|---|
| `planner.type` | `DEFAULT` | EPIBTX_LNS | на E-track planner.type игнорится (stock), DEFAULT для ясности |
| `planner.mode` | **`DEFAULT`** | STEP | **КРИТИЧНО:** при STEP `next_command` обходит executor; PRIORITY_TPG активен только при DEFAULT |
| `scheduler.type` | `DEFAULT` | TOPK_HUNGARIAN_GREEDY | stock на E-track |
| `guidance.type` | `DISABLE` | ENABLE | правило трека (чистый HM) |
| `executor.type` | `PRIORITY_TPG` | PRIORITY_TPG | наш executor |
| `executor.priority_tpg.max_passes` | **`4`** (было 2) | — | **+7.29% dense / +5.6% TFOG / нейтрал fulfill** |

Прочие PRIORITY_TPG-параметры — research-дефолты (dist=100/staged=1/age=10/delay=50,
swap_check=false, use_hm_distance=true, chain_bonus=0, random_tie=false); остальные knob'ы
research показал нейтрал/негатив, не трогал.

## Замеры max_passes 2→4 (валидация улучшения над #42)

- **dense (MSEPIBTX dev-фрейм, within-run):** mp2 57831 → mp4 62045/62079 = **+7.29%**
  (rand +11.3%, монотонно, плато на mp4, воспроизведено).
- **dense (DEFAULT/TFOG-планер — это и есть E-track-планер):** PTPG +29% над stock-executor;
  **mp4 vs mp2 = +5.6%** (maze +10.4%, tunnel +2.2%, simple −3.2% — переносится на E-track-планер).
- **fulfill (real warehouse):** mp4 нейтрал (в пределах шума). PTPG над stock-executor: fulfill-A
  TFOG +21%, fulfill-B TFOG +114.7%.

Вывод: max_passes=4 = чистый плюс над #42-конфигом, reversible (env `LORR_PRIORITY_TPG_MAX_PASSES`).

## Как сабмитить

```
git push origin etrack-1/priority-tpg-maxpasses4
```
Затем на сайте соревнования → My Submission → **Evaluate the Branch** → выбрать
`etrack-1/priority-tpg-maxpasses4` → **Start Evaluation** → выбрать **Execution Track**.

## Откат

`max_passes` обратно на 2 → вернётся ровно к #42-конфигу (env `LORR_PRIORITY_TPG_MAX_PASSES=2`
или правка config.hpp).

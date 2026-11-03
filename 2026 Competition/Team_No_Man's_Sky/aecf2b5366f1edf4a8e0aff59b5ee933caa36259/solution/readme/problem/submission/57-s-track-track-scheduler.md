[← Журнал сабмитов](../submission.md) · [Таблица результатов](results-table.md)

# #57 — `ab53fef` «S-track submit: kDefaults.track = SCHEDULER» — **S-track (88678 / 5.107 eval); НЕ combined-флагман; ПОЗАДИ S-track-конкурента**

- **Total score:** **5.107** (eval, сумма округлённых per-map; наш exact-sum пересчёт 5.123). **S-track формат, НЕ combined-флагман** (сервер форсит stock planner/executor). На combined-леадборде эта строка низкая — планер DEFAULT недостижимо слабее нашего PEPIBTX_LNS+ALNS-флагмана #56 (9.809).
- **Total tasks:** 88678.
- **Коммит:** `ab53fef` (2026-07-06). Пересобрано на **track-mode механизме** (main `039bb4f7`): вместо 4 ручных флипов planner/mode/GG/executor + флага `strack_submit` — **одно поле `kDefaults.track`**. `apply_track_profile` переводит связку в S-track: stock MAPFPlanner/Executor/Entry (форсит сервер), наш scheduler **TOPK BACKGROUND+reassign + per-map fleet-throttle**. На eval env-переменных нет → профиль применяется от baked `kDefaults.track`. Откат в combined — `kDefaults.track = Track::COMBINED` (это и есть флагман #56, комбинированный стек НЕ затронут).
- **Score'ы считаются против того же combined `max_global`, что и главная таблица** (S-track и combined делят один глобальный максимум по карте): bos 7689/0.54 → 14243 (= наш #56-рекорд), orz 5722/0.274 → 20883 (≈ наш #56 20899), rand-A 8929/0.485 → 18410 (≈ #49 LH 18427). Все tasks ниже текущих max → **0 NEW ★/LH**, source `current_max` остаётся #56.

## Результаты по картам

| Map | #57 tasks / score | Комментарий |
|---|---:|---|
| bos | 7689 / 0.540 | stock-planner-профиль |
| fulfill-A | 12285 / 0.522 | warehouse — низко (DEFAULT planner) |
| fulfill-B | 24952 / 0.343 | warehouse — низко |
| fulfill-C | 8559 / 0.444 | — |
| iron | 19332 / 0.211 | ⚠ `[Invalid Schedules]`; не катастрофа (не 0) |
| maze-A | 143 / 0.722 | closed |
| maze-B | 168 / 0.656 | closed |
| orz | 5722 / 0.274 | ⚠ `[Invalid Schedules]`; stock planner без lane-GG |
| rand-A | 8929 / 0.485 | open random |
| room-A | 358 / 0.376 | — |
| room-B | 541 / 0.534 | — |
| **Total** | **88678 / 5.107** | (exact-sum 5.123) |

## Анализ

1. **Это чистая S-track-посылка, а не регресс combined.** Combined-флагман (#56, 9.809) собран из `Track::COMBINED` и не тронут — #57 лишь тестирует S-track-профиль через новое поле `kDefaults.track`. Оценивать #57 нужно на S-track-леадборде (наш scheduler vs stock у конкурента), а не против combined-стека.
2. **Мы по-прежнему ПОЗАДИ S-track-конкурента** (~6.3, gap ≈ −1.0…−1.2; открытая задача — [todo.md](../../todo.md) «S-track: закрыть gap»). Наш предыдущий чистый S-track-датапойнт — #35 (`961157b`, ≈5.0). #57 (5.107) — near-паритет #35 с per-map fleet-throttle; прорыва в scheduler-качестве нет.
3. **Ценность коммита — механизм, а не число.** Track-mode рефактор (`kDefaults.track` + `apply_track_profile`) заменяет 5 ручных флипов одним полем — снижает риск рассинхрона конфига при переключении треков. `[Invalid Schedules]` на iron/orz — stock-planner-профиль (не катастрофические нули), унаследовано от S-track-стека.
4. **⚠ `[Invalid Schedules]`** на iron/orz. Остальные карты — `None` warnings.
- **Verdict:** S-track-датапойнт, не влияет на combined-флагман (#56 = 9.809). Для сабмита в combined остаётся **#56**; S-track-gap закрывать отдельным ресёрчем scheduler'а.

---
**Пересборка:** `git checkout ab53fef -- solution/src/ && ./compile.sh`

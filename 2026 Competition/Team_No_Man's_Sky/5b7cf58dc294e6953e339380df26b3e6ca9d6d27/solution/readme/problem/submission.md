# Журнал сабмитов

Сводка отправленных на evaluation-сервер конфигураций, их результатов по картам и краткий разбор, чем отличается каждая версия и почему.

Подробный разбор **каждой посылки вынесен в отдельный файл** в папке [`submission/`](submission/) (по файлу на посылку #1…#52), а сквозной анализ — в отдельные файлы (таблица результатов, группы карт, S-track, E-track, выводы, пересборка). Здесь — методика score, главный анализ текущего состояния и навигация.

Формат score: суммарный — `Total.Score`, по картам — значение из колонки `Score` в отчёте. `Tasks` — число выполненных задач.

## Методика score (как читать и обновлять)

> **⚠ Score'ы относительные и актуализируются на каждый новый сабмит / resubmit.**
>
> Формула: `score_per_map = my_tasks / max(my_tasks, max_other_tasks_global)`.
>
> Это значит, что цифры `Score` в таблице **меняются ретроспективно**: когда кто-то на лидерборде улучшает свой результат, `max_global` растёт, и относительная доля каждого нашего исторического сабмита на этой карте уменьшается (если только мы не лидер — там `score = 1.000`).
>
> **Способ актуализации:** *повторно отправить уже сабмиченный коммит* (resubmit) на evaluation-сервер. Сервер возвращает свежие score'ы — по ним скрипт восстанавливает `current_max_global[map]`:
> - `max = round(my_tasks / score)`, если `score < 1.0` и `tasks > 0`
> - `max = my_tasks`, если `score == 1.0` (мы лидер)
>
> **Как обновлять таблицу при новом сабмите / resubmit:** скрипт [`scripts/recompute_submission_scores.py`](../../../scripts/recompute_submission_scores.py).
>
> 1. **Новый сабмит**: дописать в `SUBMISSIONS` запись `(label, sha, {map: tasks, ...})`. `tasks` — абсолютные из отчёта.
> 2. **Resubmit старого коммита** (или новый сабмит): обновить `LATEST_RESUBMIT_SHA` и `LATEST_RESUBMIT_SCORES` свежими score'ами с сервера. Tasks для resubmit'а уже есть в `SUBMISSIONS` — скрипт сам их подберёт.
> 3. Запустить:  `python3 scripts/recompute_submission_scores.py`
> 4. Скопировать актуализированную MD-таблицу в [`submission/results-table.md`](submission/results-table.md).
>
> Колонка `Tasks` объективна и никогда не меняется. Колонка `Score` — на момент **последнего resubmit/сабмита/публичной посылки конкурента** (источник `LATEST_RESUBMIT_*` в скрипте — там может быть как наш resubmit, так и tasks/score'ы конкурента).

## Главный анализ (текущее состояние)

> Источник чисел и полная таблица по картам + ranking всех сабмитов + разбор Line Honours — в [`submission/results-table.md`](submission/results-table.md). Сквозной разрез по группам карт и семействам решателей — в [`submission/groups-analysis.md`](submission/groups-analysis.md).

- **🏆 Флагман для сабмита — [#52 per-map EPIBTX override](submission/52-per-map-planner-override.md)** (`0eb2046`, 2026-06-29): `test_config_override` с осью `planner_type` — per-map dispatch поверх LNS-флагмана #50: **orz/bos/fulfill-C → plain EPIBTX** (orz также +SYNC_STEP +DHM off), остальные карты — LNS-флагман [#50](submission/50-rand-sync-d3.md); TOPK `source_weight 1→5` (откат регрессии #51). **Total 220682 / 9.651** — рекорд, +0.289 над #50 (9.362). orz +46% / bos +11% / fulfill-C +16% (plain быстрее под лимитом); **0 NEW LH** (флагман по балансу). **POTENTIAL = 10.280.**
- **Текущий источник `current_max` — [#52 per-map EPIBTX override](submission/52-per-map-planner-override.md)** (`0eb2046`, 2026-06-29): он же флагман. current_max не сдвинулся vs #51 (bos 12261, fulfill-A 23155, fulfill-B 72729, fulfill-C 17441, iron 91429, maze-A 197, maze-B 252, orz 12015, rand-A 18427, room-A 952, room-B 995).
- **🏆 4 Line Honours** (мы — лидеры лидерборда): fulfill-B [#48](submission/48-epibtx-lns-step.md), rand-A [#49](submission/49-lazy-opsmap-d4.md), room-A [#45](submission/45-pepibtx-lns-portfolio.md), orz [#25](submission/25-add-sync-step.md). **iron и bos LH потеряны конкуренту** (iron max≈91429, bos≈12261) — наш best iron [#47](submission/47-epibtx-step-fedge51.md) 81835 ★, bos [#43](submission/43-pepibtx-lns-to-epibtx-single.md) 9595 ★.
- **iron — главный разрыв с конкурентом** (наш best 81835 vs ≈91429); plain-EPIBTX быстрее LNS под лимитом, но OOM/краши на 10K агентов не решены ([#46](submission/46-iron-crash-todo.md), [#49](submission/49-lazy-opsmap-d4.md)).
- **E-track (отдельный трек):** [#42 PRIORITY_TPG](submission/42-etrack-priority-tpg.md) (`86fe488`) — **4.351, 2-е место** (конкурент 4.374, gap −0.023). На E-track сервер форсит stock planner/scheduler → значим только executor. Разбор — [`submission/e-track.md`](submission/e-track.md).

## Навигация

### Файлы анализа
- [`results-table.md`](submission/results-table.md) — **таблица результатов по картам (все #1…#52) + ranking всех сабмитов + Line Honours** (канонический источник чисел).
- [`groups-analysis.md`](submission/groups-analysis.md) — анализ по группам карт (warehouse / iron / orz / bos / random / closed) и семействам решателей + конкурентный ландшафт.
- [`s-track.md`](submission/s-track.md) — Scheduling Track: наш scheduler vs конкурент (мы позади ~−1.0).
- [`e-track.md`](submission/e-track.md) — Execution Track: executor-трек, паттерн по `window_size`.
- [`conclusions.md`](submission/conclusions.md) — накопленные выводы по итерациям + исторические вехи (включая появление сильного конкурента 2026-05-10).
- [`rebuild.md`](submission/rebuild.md) — как пересобрать каждую версию локально + сводная таблица всех сабмитов.

> Подробности по бенчам, причинам fail'ов и sweep'ам — в [`scheduler/improve.md`](../scheduler/improve.md), [`executor/improve.md`](../executor/improve.md) и `experiments/`. В файлах-посылках — короткое описание «что делает посылка» + eval-результаты.

### Посылки (#1…#52)

- [#1 — default entry](submission/01-default-entry.md)
- [#2 — greedy w=5](submission/02-greedy-w5.md)
- [#3 — greedy w=1](submission/03-greedy-w1.md)
- [#4 — GREEDY+EPIBT(3) — FAILED](submission/04-greedy-epibt3-failed.md)
- [#5 — greedy w=2](submission/05-greedy-w2.md)
- [#6 — EPIBT(3)+GREEDY bugfix](submission/06-epibt3-greedy-bugfix.md)
- [#7 — EPIBTX_LNS(4)+GREEDY+GG](submission/07-epibtx-lns4-gg.md)
- [#8 — TFOG_PIBT+GREEDY](submission/08-tfog-pibt-greedy.md)
- [#9 — MSEPIBTX(3)+GG+GREEDY](submission/09-msepibtx3-gg.md)
- [#10 — MSEPIBTX(3)+GG v2](submission/10-msepibtx3-gg-v2.md)
- [#11 — MSEPIBTX(3)+GG v3 + edge6 cache](submission/11-msepibtx3-gg-v3-edge6.md)
- [#12 — PMSEPIBTX_LNS(3)+GG+GREEDY](submission/12-pmsepibtx-lns3-gg.md)
- [#13 — DEFAULT + HUNGARIAN_GREEDY (S-track)](submission/13-default-hungarian-greedy.md)
- [#14 — DEFAULT + TOPK_HUNGARIAN_GREEDY (S-track)](submission/14-default-topk-hungarian.md)
- [#15 — DEFAULT + LNS (S-track)](submission/15-default-lns.md)
- [#16 — DEFAULT + PARALLEL_LNS (S-track)](submission/16-default-parallel-lns.md)
- [#17 — PRIORITY_TPG (🏆 LH rand-A)](submission/17-priority-tpg.md)
- [#18 — MSEPIBTX + PRIORITY_TPG + TOPK_HUN](submission/18-msepibtx-pt-topk.md)
- [#19 — PMSEPIBTX_LNS + PRIORITY_TPG + TOPK_HUN](submission/19-pmsepibtx-lns-pt-topk.md)
- [#20 — Merge main](submission/20-merge-main.md)
- [#21 — tflow v7 (регресс)](submission/21-tflow-v7.md)
- [#22 — PMSEPIBTX_LNS depth=4, tflow OFF](submission/22-pmsepibtx-lns4-tflow-off.md)
- [#23 — enable iron+orz (3 LH)](submission/23-enable-iron-orz.md)
- [#24 — hotfix — iron breakthrough](submission/24-hotfix-iron-breakthrough.md)
- [#25 — add SYNC STEP (🏆 LH orz)](submission/25-add-sync-step.md)
- [#26 — source_weight=1 (регресс)](submission/26-source-weight-1.md)
- [#27 — submit](submission/27-submit.md)
- [#28 — fix stale iron comment](submission/28-fix-stale-iron-comment.md)
- [#29 — disable orz](submission/29-disable-orz.md)
- [#30 — iron fix BlockPDB bs6 (iron breakthrough)](submission/30-iron-fix-blockpdb-bs6.md)
- [#31 — EPIBTX(3) STEP, GG, iron=true](submission/31-epibtx3-step-gg-iron.md)
- [#32 — SYNC_STEP](submission/32-sync-step.md)
- [#33 — EPIBTX_LNS(3) STEP](submission/33-epibtx-lns3-step.md)
- [#34 — EPIBTX(3) STEP + BG+reassign](submission/34-epibtx3-step-bg-reassign.md)
- [#35 — S-track BG+reassign (DEFAULT planner)](submission/35-s-track-bg-reassign.md)
- [#36 — COMBINED + dijkstra DHM](submission/36-combined-dijkstra.md)
- [#37 — EPIBTX_LNS(3) STEP + dijkstra](submission/37-epibtx-lns3-step-dijkstra.md)
- [#38 — EPIBTX (non-LNS) + dijkstra + op-inherit](submission/38-epibtx-nonlns-dijkstra-opinherit.md)
- [#39 — EPIBTX_LNS + dijkstra + op-inherit](submission/39-epibtx-lns3-dijkstra-opinherit.md)
- [#40 — EPIBTX (revert MT) + split connectivity-verify](submission/40-epibtx-revert-mt-split-verify.md)
- [#41 — EPIBTX_LNS + op-inherit + connectivity-fix](submission/41-epibtx-lns-connectivity-fix.md)
- [#42 — E-track: PRIORITY_TPG executor](submission/42-etrack-priority-tpg.md)
- [#43 — PEPIBTX_LNS → EPIBTX single (iron-рекорд 81538)](submission/43-pepibtx-lns-to-epibtx-single.md)
- [#44 — EPIBTX_LNS single (= #41)](submission/44-epibtx-lns-single.md)
- [#45 — PEPIBTX_LNS portfolio (🏆 LH room-A)](submission/45-pepibtx-lns-portfolio.md)
- [#46 — iron-crash todo (регресс; 🏆 LH fulfill-B)](submission/46-iron-crash-todo.md)
- [#47 — EPIBTX STEP + f_edge_mask=51 (iron-рекорд 81835)](submission/47-epibtx-step-fedge51.md)
- [#48 — EPIBTX_LNS STEP (🏆 LH fulfill-B + rand-A)](submission/48-epibtx-lns-step.md)
- [#49 — lazy OperationsMap d4 (iron=0; 🏆 LH rand-A)](submission/49-lazy-opsmap-d4.md)
- [#50 — rand→SYNC d3 (9.362)](submission/50-rand-sync-d3.md)
- [#51 — EPIBTX plain d3 + sw=1 (регресс)](submission/51-epibtx-plain-d3-sw1.md)
- [#52 — per-map EPIBTX override (🏆 ФЛАГМАН 9.651)](submission/52-per-map-planner-override.md)

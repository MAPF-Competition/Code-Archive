# 38. Lane-GG на orz (lane_gg.py): развести встречные потоки в коридорах

Источник: диагноз orz-коллапса 2026-07-04 ([задача 37](37_mt_lns_noop_cas.md), секция
«★ orz — главный полигон») + наблюдение юзера по траекториям: агенты ходят по венам,
но экономят повороты (поворот = полное действие) → жмутся к осевой/встречной полосе
и трутся лоб-в-лоб с встречным потоком. Reroute на orz запрещён данными (DHM −61%,
объездов нет) — рычаг = полосная дисциплина. Инструмент уже есть:
[`scripts/lane_gg.py`](../../../scripts/lane_gg.py) — офлайн-генератор двухполосного
GG по венам (правостороннее правило, 3 PNG-стадии визуализации, дамп LORR_LOAD_GG).
⚠ Прошлая попытка была ПАРИТЕТОМ с set_game (ветка guidance-1/lane-gg-orz, негативы
кампании 2026-07) — обязателен разбор, что свипалось тогда; новые преимущества:
per-tick метрики коллапса + median-диагноз юзера + неисследованные ручки
(--median-neutral, --narrow-mode oneway, chirality random).

Сессия-родитель: диагностика orz-коллапса и baselines всех 4 planner×mode ячеек —
в задаче 37 и `bench_results/orz_flagship_matrix_20260704/`.

## Промпт для агента (копировать как есть)

```
Improve lane-based Graph Guidance on the orz map using the existing prototype
scripts/lane_gg.py («двухполосное движение по венам»), so that opposing flows
in narrow corridors stop grinding into each other and causing gridlock.

CONTEXT / WHY:
orz collapses under the flagship planner — task 37
(solution/readme/todo/37_mt_lns_noop_cas.md, section «★ orz — главный полигон»):
corridor-gridlock snowball confirmed visually (S-shaped corridor fills
wall-to-wall; chain_depth up to 96; build_rejected ×50 late-run; baselines of
all 4 planner×mode cells inside). Rerouting is NOT an option on orz (DHM
congestion-penalty measured −61% — corridors have no alternatives). The lever
is lane discipline.

USER-OBSERVED FAILURE MODE (from trajectories): agents DO follow the veins,
but turning costs a full action, so to avoid rotations they hug the median /
oncoming lane and grind head-on into opposing traffic. Fix = make lane
discipline near the median enforce itself: wrong-lane travel must cost more
than the couple of rotations needed to merge back.

THE TOOL — scripts/lane_gg.py (read its docstring fully, 702 lines):
right-hand rule lanes (agent keeps nearest wall to the right), guarantees no
head-on within a lane BY CONSTRUCTION; renders 3 PNG stages
(stage1_colors = lane class per cell, stage2_dirs = per-cell flow direction,
stage3_weights = FW weights per movement type) into gg_viz/<map>_lanes/ and
dumps a GG file loadable via LORR_LOAD_GG (verify the exact load mechanics:
--guidances FILE in scripts/benchmark.py + LORR_LOAD_GG env). Key knobs:
  --chirality right|left|random (+ --seed/--flip-prob: per-building chirality
    → emergent one-way streets), --median-neutral (neutralize the median axis
    — DIRECTLY targets the user's observation), --narrow-mode twolane|oneway
    (+ --narrow-span/--narrow-against/--narrow-dir snake|random: narrow
    passages fully one-way — the strongest anti-snowball candidate),
  --open-radius/--open-mode, weights --w-along/--w-cross/--w-against(8)/
    --w-neutral/--w-rotate/--w-wait, --align-threshold, --zoom.

PRIOR ART — MANDATORY FIRST READ (do not repeat a known parity):
This prototype was already tried on orz and came out PARITY with the built-in
set_game (branch guidance-1/lane-gg-orz, merged; campaign negatives 2026-07).
Dig out exactly WHAT configurations were swept then and why parity:
readme/guidance/results.md, readme/guidance/improve.md, the guidance-1 branch
history/PR, loop_ideas/ leftovers. Your edge over that attempt: (1) the new
per-tick metrics (collapse canaries) that show WHERE it fails, (2) the user's
median-hugging diagnosis, (3) knobs likely unexplored then (--median-neutral,
--narrow-mode oneway, chirality random seeds).

STEP 1 — MANDATORY VISUALIZATION DELIVERABLE (before any benching):
Generate lane_gg.py stage1/2/3 PNGs for orz900d with CURRENT defaults, plus
--zoom crops of the problematic S-corridor zone (locate it via the trajectory
viewer per task 37). Show the user: where lanes run, where the median is, the
per-cell directions, and specifically where wrong-lane travel is currently
cheap enough to beat merging (w-against=8 vs rotate costs). Also render 1-2
candidate variants (e.g., --median-neutral and --narrow-mode oneway) for
visual contrast. Present PNGs + a short plain-language explanation, get the
user's go before big sweeps.

STEP 2 — BENCH (after user go):
- Wire-up: generate GG dump → run with guidance FILE + LORR_LOAD_GG (confirm
  mechanics; make sure the baked file actually loads — check the run log).
- Sweep axes one at a time, using the user's hypothesis as the priority order:
  (a) --median-neutral on/off; (b) --w-against 8→{16,24,32} (wrong lane must
  lose to 2 rotations); (c) --narrow-mode oneway (+narrow-dir snake vs random,
  a couple seeds); (d) --w-rotate (cheaper merging); (e) chirality random over
  3-4 seeds. 2D mini-grid only on the winning 1D points.
- Configs: flagship PEPIBTX_LNS+STEP (baseline 5681) AND EPIBTX+SYNC_STEP
  (baseline 6303). A win must lift the flagship without sinking EPIBTX+SYNC.
- Collapse canaries (scripts/view.sh <out.json>): finished/window LAST quarter
  (now ~11 — the anti-snowball indicator), build_rejected late (5168),
  chain_depth (96), planned_wait late (1063). A real lane fix moves these.
- orz threading: 1 cell = --parallel 1 --threads 16, A/B pair = --parallel 2
  (max two orz cells, RAM); --build-jobs 64; 10k ticks; real delay; 2 runs +
  mean for verdicts. Record EVERY experiment in readme/guidance/results.md +
  readme/guidance/baselines.md, raw CSVs → bench_results/<run>/.
- Regression before declaring a win: bos + fulfill smoke + dense /test (the
  GG file is orz-only, expect neutral elsewhere — verify nothing else loads it).

RULES: all builds/benches ONLY via ./scripts/run_remote.sh (never local);
lane_gg.py itself runs locally (it's an offline generator — that's fine);
one axis per A/B; keep shipped defaults byte-for-byte (FILE-GG is opt-in);
branch guidance-<next free N>/<kebab-slug> (`git branch -a | grep guidance-`);
close with a PR per project canon (status tag, per-map results vs baseline);
honest negative (parity again) is a valid outcome — then record WHY lanes
don't beat set_game on orz and hand back to task 37's admission/metering path.
```

## Ожидание/риски

- Прошлый паритет может повториться: если полосная дисциплина сама по себе не
  двигает orz (например, потому что затор рождается на РАЗВЯЗКАХ, а не в теле
  коридора) — честный негатив с разбором «почему» и возврат к пути задачи 37
  (admission/metering на входах коридоров).
- FILE-GG — opt-in слой; главный риск шипа (если будет win) — механика доставки
  файла на eval (baked-ассет в репо, как guidance_graphs/<map>.txt) — решать
  после локального win.
- Критерий успеха: флагман PEPIBTX_LNS+STEP на orz ↑ вне шума (≥2 прогона) БЕЗ
  просадки EPIBTX+SYNC-ячейки; канарейки коллапса (finished/window последней
  четверти, build_rejected late) должны сдвинуться раньше тоталов.

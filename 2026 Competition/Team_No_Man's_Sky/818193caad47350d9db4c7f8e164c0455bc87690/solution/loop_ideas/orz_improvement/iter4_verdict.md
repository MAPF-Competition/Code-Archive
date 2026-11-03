# iter4 — ВЕРДИКТ: orz улучшен на +38%, но конфликтует с флагманом (решение юзеру)

Дата 2026-06-24. Все числа — локальный run_remote, orz/fulfill-B, 10000 тиков,
`--parallel 1 --threads 16`, реальный pDelay, метрика numTaskFinished.

## 1. Доказанный root-cause orz=12015 (#25)
#25 (eval 12015) = **EPIBTX + SYNC_STEP + TOPK_HUNGARIAN(DEFAULT) + PRIORITY_TPG +
guidance ENABLE**. Текущий main (PEPIBTX_LNS + STEP + BACKGROUND) уронил orz, потому что:
1. **mode STEP вместо SYNC_STEP** — главный фактор (на orz SYNC_STEP = +20% над STEP, Exp1).
2. **planner LNS вместо plain EPIBTX** — +9% (EPIBTX > LNS на orz, Exp1/Exp4).
3. **post-#25 un-gated фичи stuck_lambda=3 + dijkstra_lambda=6** (добавлены после #25,
   тюнились на RANDOM/dense, активны на orz через random_only=false) — мягко вредят orz,
   −3.9% (Exp2). Археология #25→#32 это и предсказала (iter1).
source_weight НЕ фактор (#25=3, main=5; Exp3 показал sw=5 оптимум на orz, кривая выпуклая).

## 2. Конфиг, сильно поднимающий orz СЕЙЧАС (доказано локально)
**`EPIBTX + SYNC_STEP + scheduler.mode=DEFAULT + DIJKSTRA_LAMBDA=0 + STUCK_LAMBDA=0 + sw=5`
= 5805 = +37.9% над текущим main (4210).** Низкошумный (воспроизведён 5620/5805/5801/5805
в 4 прогонах, разброс 0.1%). Реконструирует поведение #25 (eval 12015). Коррелирует с eval —
ожидаемо поднимет eval-orz к рекорду.
Env: `LORR_PLANNER=EPIBTX LORR_PLANNER_MODE=SYNC_STEP LORR_SCHEDULER_MODE=DEFAULT
LORR_EPIBTX_DIJKSTRA_LAMBDA=0 LORR_EPIBTX_STUCK_LAMBDA=0`.

## 3. ⚠ КОНФЛИКТ С ФЛАГМАНОМ — РЕШЕНИЕ ЮЗЕРУ
orz и fulfill хотят ПРОТИВОПОЛОЖНЫЕ конфиги (доказано прямым A/B на fulfill-B):
| карта | флагман LNS+STEP | orz-конфиг EPIBTX+SYNC_STEP | дельта |
|---|--:|--:|--:|
| orz | 4210 | **5805** | **+38%** |
| fulfill-B | **34937** | 25223 | **−28%** |
fulfill — высокозадачная (вклад в total ≫ orz), поэтому флагман правильно выбрал LNS+STEP.
**Глобально сменить флагман на orz-конфиг НЕЛЬЗЯ** (обвалит fulfill/dense).

### Варианты (нужно решение юзера — гейт нарушает правило «один флагман на все карты»):
- **A. Map-гейт planner+mode для orz** (EPIBTX+SYNC_STEP только на GAME/orz, остальное —
  флагман LNS+STEP). Даёт orz +38% без вреда другим. НО: это hybrid-by-map_type (planner+mode),
  что запрещено памятью `feedback_no_hybrid_planner` → **осознанный оверрайд правила, нужно
  явное «да»**. Существующий механизм `apply_step_sync_test_mode_gate`
  (shared_env_bridge.cpp:174, env `LORR_STEP_SYNC_MAP_GATE`) уже делает per-test mode-флип —
  расширить его на orz + добавить planner-switch (mode-only недостаточно: LNS+SYNC_STEP на orz
  = лишь 4420 = +5%, Exp4).
- **B. Не гейтить** — оставить флагман как есть; orz остаётся ~4210 (жертва ради fulfill/total).
  Знание зафиксировано; orz-конфиг доступен через env для отдельного orz-сабмита, если eval
  считает карты раздельно.
- **C. ✅ Flagship-совместимый выигрыш — ВЫПОЛНЕНО (БЕЗ нарушения правила).** `*_RANDOM_ONLY`
  для stuck+dijkstra флипнут false→true (config.hpp:1514,1557, коммит 6ba7247f). Stuck/dijkstra
  были post-#25 фичами, тюненными на RANDOM/dense, но активными на orz (GAME) и вредившими.
  **Результат: orz LNS+STEP+BG 4210→4690 = +11.4%** (БОЛЬШЕ ожидаемого; на LNS-флагмане вред
  сильнее). Регрессия: dense Σ8 +0.06%, fulfill-B ±0.07%, simple нейтрально (gate сохраняет
  dijkstra на warehouse → fulfill +24% не теряется). iron: дефолт крашит Signal11 (pre-existing),
  stuck-off шёл чисто. Reversible env. **Шиппабельно сейчас.** Остаётся финальный full
  test-system (fulfill-A/C, bos, tunel) перед сабмитом.

## 4. RAM (дел. #4)
orz HM ~69 GiB. 1 инстанс пик ~73-78 GB (влезает в 125 GB). 2 инстанса ~120 GB (free→4 GB,
OOM-грань) → **orz ТОЛЬКО `--parallel 1`**. fulfill-B лёгкая (~15 GB). Память: `project_orz_ram_serial`.

## 5. Что НЕ сработало (вычёркиваем)
- scheduler.mode DEFAULT vs BACKGROUND на orz — нейтрально (шум).
- source_weight ниже 5 — хуже (config-коммент «низкий sw помогает orz» опровергнут).
- idle_tail_penalty, early_hit_bonus (Phase-3a) — не помогают orz (в пределах шума / хуже).

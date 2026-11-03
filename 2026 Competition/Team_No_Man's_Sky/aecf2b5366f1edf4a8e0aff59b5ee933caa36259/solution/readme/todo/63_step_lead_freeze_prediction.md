# 63. Убрать STEP/LEAD_STEP freeze через качество предсказания (2 развилки)

**Приоритет:** P1 (корректность флагмана). **Тип:** planner/executor (STEP-family). **Флаг юзера
2026-07-19.** Родня [57](57_fix_step_predictor_lead_step.md) (предсказатель), [59](59_world_unified_state_prediction.md) (World), [62](62_init_smart_dist_preprocess_perf.md) (preprocess perf).

## Контекст / корень (data + code proven, planning-54)
STEP и LEAD_STEP на fulfill-B **стохастически замерзают ~50% прогонов** (finished ~1-2k вместо ~36k;
`dead_tick_fraction` 0.667, motion 0.10). **Два самоусиливающихся цикла:** async-worker набирает
фоновое время ТОЛЬКО пока флот движется (тики заняты → фон 270ms). Чуть встал → тики пустые (~0ms) →
worker голодает → executor блокируется 250ms > move_tl → Simulator штампует dead-тик → флот стоит →
каскад. **Триггер = warmup-divergence:** predicted-план мимо факта у **98% агентов** (`pred_node_miss`),
но **малый — ~1 клетка** (`pred_manhattan` 0.9) → систематический сдвиг на ~1 тик из-за delay. Здоровый
прогон переживает спайк, замёрзший — стойлит на нём → сваливается в «красный цикл». Divergence-метрики
(`pred_pos_miss`/`pred_dir_miss`/`pred_node_miss`/`pred_manhattan` в per-boundary stepPlanner-событии,
planning-54) это показывают.

**Костыль (работает, но выбрасывает работу):** `LORR_STEP_SYNC_RESOLVE_DIV=30` — при divergence >30%
пересчитать план СИНХРОННО на факте (как SYNC_STEP). A/B fulfill-B: control замёрз 2/3 предикторов
(OPT 432, PESS 1250), fix здоров 3/3 (36423/36524/36469), throughput не пострадал. Минус: полный
re-solve на main-потоке (дорого, чуть dead-тиков). **Обе развилки ниже — качественнее костыля.**

## Развилка 1 — лучше predictor + меньше LEAD X (В РАБОТЕ, planning-54)
Меньше lead X → короче горизонт предсказания → **факт ближе к предсказанному** (меньше divergence) →
триггер слабее. НО меньше X → меньше фонового времени worker'у → меньше LNS → хуже качество плана.
**Золотая середина:** X достаточно мал, чтобы предсказание было точным, но достаточно велик, чтобы
PEPIBTX_LNS успел сделать качественный план. Свипать LEAD X × predictor (SMART/PESS/OPT), мерить
`pred_node_miss`/`pred_manhattan` (точность) + finished (качество) + freeze-rate. + улучшать сам
предсказатель (delay-модель, forward-roll — см. [57](57_fix_step_predictor_lead_step.md)). Цель — X, где
divergence мал И качество высоко, freeze не запускается БЕЗ костыля sync-resolve.

## Развилка 2 — warm-start + быстрая LNS-подгонка на факте (NEW, для реализации)
LEAD_STEP/STEP планируют В ФОНЕ **до начала главного тика**, где план понадобится (как сейчас). Но на
самом boundary-тике — НЕ применять предсказанный план as-is (стойло) и НЕ решать заново с нуля
(sync-resolve, дорого), а **вызвать планер, отдав ему уже посчитанные другим планером операции
(warm-start), и быстро ПОДКОРРЕКТИРОВАТЬ их под ФАКТ-состояние — например чисто несколькими LNS-шагами**
(cheap repair, не полный build). Лучшее из двух: переиспользует качественный predicted-план (не
выбрасывает) + чинит рассинхрон под реальность → флот не спотыкается, worker-работа не пропадает.
- Механика: worker кладёт `operations`/horizon (S_L-план) → на boundary init LNS из этого плана как
  seed на ACTUAL state → N LNS-итераций (быстро) → применить. Дельта к sync-resolve = seed = worker-план,
  а не построение с нуля.
- ⚠ Напряжённость с памятью `feedback_no_warm_start` (была про horizon/desires-память MSEPIBTX между
  планингами) — здесь warm-start ЯВНО запрошен юзером под divergence-repair, другой контекст.
- Разбор: [`loop_ideas/lead_step_flagship/campaign_results.md`](../../loop_ideas/lead_step_flagship/campaign_results.md).

## Критерий успеха
Флагман STEP/LEAD_STEP на fulfill-B **не замерзает ни в одном прогоне** (несколько сэмплов) БЕЗ
костыля sync-resolve, throughput ≥ текущего healthy (~36k). Валидация кросс-мап (fulfill-A/iron/orz/
bos/rand). Затем — выбрать дефолт (лучший X + predictor) и в eval.

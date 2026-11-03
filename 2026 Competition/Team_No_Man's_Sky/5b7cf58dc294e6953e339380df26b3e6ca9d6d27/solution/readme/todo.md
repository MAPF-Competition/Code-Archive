# TODO — индекс

Список задач разбит на отдельные файлы в папке [`todo/`](todo/). Здесь — карта со ссылками
и однострочным описанием каждого пункта.

> Очищено 2026-06-06. Прежний список задач (orz root-cause, iron-fix, fulfill-потолок,
> потерянные Line Honours, scheduler-sweep) — в git-истории этого файла и в
> [`problem/submission.md`](problem/submission.md).

## Приоритеты
- [Что попробовать (приоритет)](todo/01_what_to_try.md) — курируемый шорт-лист (spatial-spread heatmap, at-goal poisoning, CPU-профиль, depth-свип, GPU/A10G, SIMD-негатив). Полный каталог — [ideas.md](ideas.md).

## Активные задачи
- [Вернуть orz (и попробовать bos)](todo/08_reclaim_orz_bos.md) — воспроизвести рекордный конфиг orz (#25 `b25abf3`: EPIBTX+**SYNC_STEP**+TOPK sw=5, без stuck/dijkstra-DHM) и bos (#43 `1611f23`: plain EPIBTX+STEP+split-connectivity-verify); замерить через run_remote.sh.
- [S-track: gap −1.05 vs соперник](todo/02_s_track.md) — закрыть отставание на orz + warehouse.
- [Partial DHM на iron](todo/03_iron_partial_dhm.md) — DHM уже в сабмите (малые/warehouse/random), но на iron hard-off (per-cell = ~354 GB). Сделать block-level (BlockPDB) DHM на iron и **замерить, что улучшает** vs static baseline (или закрыть негативом).
- [EPIBTX_LNS должен быть ≥ EPIBTX всегда](todo/04_epibtx_lns_speedup.md) — на fulfill-A в SYNC_STEP LNS не успевает (baseline+pre-solve съедают бюджет); рычаги: многопоточность подготовки (пул вместо спавна) + ускорить `get_used` сменой структуры (bitset/инкрементальный кэш, не SIMD).
- [Идеи/находки (2026-06-15/16)](todo/05_ideas_findings.md) — planner · scheduler · executor: рефактор / аудит «треш-оставить» / баги / perf.
- [Почему multi-pass улучшает скор EPIBTX](todo/06_epibtx_multipass_why.md) — механизм: 4 прохода solve() дают +19% throughput vs 1 (эксперименты single_pass 2026-06-26: small −19.3%, fulfill-A −6%, LNS нейтрал). Гипотезы: bias-снятие vs итерации, плато по passes, кривая score(pass). Открытый вопрос.
- [Tick-резервация + параметризованный WAIT (EPIBTX3 / EPIBTX3_LNS)](todo/09_tick_param_wait.md) — **СДЕЛАНО, НЕГАТИВ (PR #13):** EPIBTX_TICK −19% / TICK_LNS −33% / EPIBTX3 param-wait −66..−98% на dense. Per-tick мертва для dense throughput. Оставлено negative-reference; разобрать ПОЧЕМУ → задача 10.
- [Почему tick/param-wait так плохи (DEBUG-трейс)](todo/10_tick_why_bad_logging.md) — жёстко залогировать под `LOG(PLAN, DEBUG)` что EPIBTX_TICK/`_LNS`/EPIBTX3/`_LNS` считают, что резервируют по тикам, кого блокируют, сколько «бесплатных» waits плодят (param-wait `smart_dist`-нейтрален?). Подтвердить/опровергнуть over-reservation + free-wait гипотезы на tunnel-22..26 трейсом. Код на ветке `planning-14`.
- [uniform (вес=1) на всех картах + shuffle-passes](todo/11_uniform_allmaps_shuffle.md) — (A) перепроверить `LORR_EPIBTX_OBJ_UNIFORM_POWER=1` БЕЗ random_only-гейта на fulfill/iron/orz/+мелкие — где помогает/вредит и насколько (fulfill вообще не тестили); (B) раз под uniform `robot_power=1` у всех → priority-сорт вырождается → шафлить порядок агентов по solve-passes (best-of-N), это follow-up к win uniform-RO (PR #15).
- [Execution Track: рычаги + 39 идей по важности](executor/execution_track_research.md) — прочитать свод и реализовывать идеи по приоритету (Tier 1→3). Tier 1 (дёшево/безопасно): delay-aware STOP **EXEC-02/03** — `committed_in_flight` (`executor_priority_tpg_policy.cpp:1324-1347`) форсит GO агентам в delay без проверки `inDelay`; STOP всегда легален, чинит ~50-60% Invalid Actions. Дальше — атака корня `empty_staged` (45%) через `process_new_plan` (EXEC-36/25/10, high-risk). **ВАЖНО:** честный E-track замер требует `mode=DEFAULT` (`--planners DEFAULT --schedulers DEFAULT`) — наш STEP-дефолт обходит executor-policy; каждая фича default-off.
- [Graph Guidance: литература + 32 идеи](guidance/graph_guidance_research.md) — прочитать свод (наш статич. GG `graph[pos][dir][action]`, связь с DHM, обзор TFOG/GGO/Online-GGO/MGGO/LTM/CMPP/Pikachu, карты в `research_assets/`) и перепробовать идеи по приоритету. Сначала **GG-30** (ablation GG ENABLE vs DISABLE по всем 9 картам — в проекте нет, без него ни один GG-выигрыш не доказуем), затем GG-19 (anticipatory GG из TrafficFlow, реюз `build_anticipatory_penalty`), GG-26 (env-профили GAME/IRON), GG-05 (статич. contraflow TFOG/CMPP), GG-16 (LTM-feedback на DHM-каденции). НЕ делать: offline CMA-ES (не влезает в preprocess), полный online-rebuild, per-map-name хаки. Все default-off, мерить над GG-ENABLE. Heatmap-driven идеи требуют отдельного run→dump→visualize прогона.
- [Улучшить objective-метрику LNS](todo/12_lns_objective_metric.md) — LNS максимизирует `cur_score = Σ_r (smart_dist[r][0]−smart_dist[r][desired])·power` — сумму одношагового прогресса-к-цели на агента. Метрика сепарабельна, статична, геймабельна (one-step-лжец, sacrificial-ходы запрещены consider-гейтом → tunnels −99%, см. [`project_epibtx_score_gate`]) и плохо коррелирует с реальным `numTaskFinished` (не отражает поток/координацию/congestion). Спроектировать throughput-коррелирующий objective (congestion-/flow-/lookahead-член), A/B vs текущей на dense+fulfill, удачей считать только дельту `finished` вне шума.

## Правила
- [Инварианты проекта (не нарушать)](todo/07_invariants.md) — сборка через run_remote, threading по размеру карты, 10k тиков, один flagship, reversible/default-off.

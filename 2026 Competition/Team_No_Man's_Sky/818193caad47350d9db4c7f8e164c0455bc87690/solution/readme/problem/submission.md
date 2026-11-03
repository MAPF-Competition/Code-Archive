# Журнал сабмитов

Сводка отправленных на evaluation-сервер конфигураций, их результатов по картам и краткий разбор, чем отличается каждая версия и почему.

Подробный разбор **каждой посылки вынесен в отдельный файл** в папке [`submission/`](submission/) (по файлу на посылку #1…#78), а сквозной анализ — в отдельные файлы (таблица результатов, группы карт, S-track, E-track, выводы, пересборка). Здесь — методика score, главный анализ текущего состояния и навигация.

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

- **🚨 2026-07-16 #78 [(`8d074a72`)](submission/78-predict-advance-freeze-delayed.md) — Total 288986 / 9.709 — РЕГРЕСС −0.177 vs #77 (9.886), −0.461 vs флагман #75; НО 🏆 bos 15156 / 1.000 — NEW LH-рекорд (>#74 14966).** main = #77 + ТОЛЬКО переработка STEP-предиктора (`8371ea1` LEAD_STEP-режим не-дефолт + `8d074a72` единый `predict_advance_one_tick` + БЕЗУСЛОВНАЯ заморозка delayed-агента; `config.hpp`/`config.cpp` не тронуты). Риск из самого коммита («регресс STEP-флагмана на eval не провалидирован») **ПОДТВЕРЖДЁН** на STEP-картах: fulfill-A −8.5% (23322, −0.079), rand-A −5.5% (18513, −0.053), fulfill-B −2.0% (71760), iron −0.2%; SYNC-карты в шуме (fulfill-C +4.4% = 8837, room-B +3.3% = 933, orz −3.8%). 🚨 Токсичные globals #77 (AgentPriority + continuous scheduler) в #78 НЕ сняты — fulfill-C всё ещё −25% к #75, план «#77 − globals → ~10.30» остаётся приоритетом №1. **current_max ↑ bos 15156.** Разбор — [78-predict-advance-freeze-delayed.md](submission/78-predict-advance-freeze-delayed.md).
- **🚨🎯 2026-07-15 #77 [(`d71d3a85`)](submission/77-program-gg-per-fulfill.md) — Total 293950 / 9.886 — РЕГРЕСС −0.284 vs #75, НО 🏆🏆 2 NEW LH + ключевой сигнал** (на origin/main задокументирован как «#76»; переномерован — отскорен ПОСЛЕ `2df09cd`, см. заметку в файле). main = #75 + program-GG (warehouse ТОЛЬКО программно; per-fulfill **A=v2/B=v9/C=v2**; F-в-стену блок; откат fulfill-A λ4 + room-B λ2) + унаследованные пост-#75 default-on, которых НЕ было в eval-#75: **AgentPriority** + **continuous scheduler** + room-A/bos/maze λ. 🎯 **fulfill-B v9 ВАЛИДИРОВАН: 65093→73244 (+12.5%), score 0.895→1.000 — NEW LH-рекорд** (побил наш #48 72729). 🏆 **maze-A 192→206 — забрали LH у конкурента** (198; congestion λ1 перенёсся). 🚨 **НО 2 выигрыша (+0.135) перебиты 4 регрессами (−0.41):** fulfill-C **−28%** (8465 при ИДЕНТИЧНОМ #75-конфиге v2-GG+SYNC → чистая атрибуция: globals), fulfill-A −6.7% (25481), orz −7.7% (18408), room-A −11.8% (865). **Вывод: fulfill-B v9 + maze-A λ1 = KEEP; AgentPriority + continuous scheduler = REVERT (net-токсичны) → прогноз ~10.30.** current_max ↑ fulfill-B 73244 / maze-A 206. Разбор — [77-program-gg-per-fulfill.md](submission/77-program-gg-per-fulfill.md).
- **🚨 2026-07-15 #76 (`2df09cd`, код `2b933a63`) — РЕГРЕСС 280955 / 9.546 (−0.624 vs флагман #75 `49b3536c` 10.170; −0.523 vs #74; 0 Line Honours).** Сабмит с research-бандла, смерженного ПОСЛЕ #75 (traffic_flow congestion-поля + continuous BACKGROUND scheduler default-on). **✅ Корневая причина найдена по коду — per-map `tflow_congestion_lambda` override** (`config.hpp` `test_config_override`), которого не было в #75: 🎯 **fulfill-A −30.6% (27314→18952, −0.306 = половина падения) = congestion λ4 на FULFILL_A** — локальный +4.3% мерился на ФАЙЛОВОМ GG (`LORR_GG_WAREHOUSE_FILE=1`), а eval-дефолт — программный v2-GG → штраф под другой guide-граф не перенёсся (комментарий в коде сам предупреждал, todo/55); **maze-B −7.8% (−0.074) = congestion λ1** (локальный +19% на eval перевернулся). **fulfill-B/rand-A байт-в-байт** — congestion на них не применён (исключены явно) → подтверждает map-gated congestion, не глобал. **room-B −12.6% (−0.112) — НЕ congestion** (у room override нет; d4+inherit24 был и в #75) → от остального бандла (подозреваемый №1 `scheduler.continuous=true`, НЕ изолировано). Откат `tflow_congestion_lambda` из FULFILL_A/MAZE = ≈+0.38. Флагман остаётся **#75** (10.170). Разбор — [76-fulfill-a-collapse.md](submission/76-fulfill-a-collapse.md).
- **🏆🏆 2026-07-13 НОВЫЙ ФЛАГМАН [#75](submission/75-inherit24-v2gg-fulfill.md) (`49b3536c`) — Total 293180 / 10.170, побил #74 (10.069) на +0.101.** main = #74 + `inherit_bonus` 4→24 global + room d4+inherit24 + v2-GG fulfill (planning-47). 🚀 **fulfill-A +15.2% (23714→27314) — прорыв warehouse (LH)**; 🎯 orz +7.2% (18614→19949 — inherit24 «непроверенный» сыграл в плюс); room-A +10.1% (LH 981), fulfill-C +4.3%, maze-B +6.1%. 🚨 **fulfill-B −7.2% (65093) — единственный крупный регресс** (max #48; inherit24/v2-GG на warehouse — как predict-fix, но net-плюс: A+orz ≫ B). **current_max ↑ fulfill-A 27314 / room-A 981.** Открыто: изолировать fulfill-B (inherit24 vs v2-GG).
- **🏆 Прежний флагман (побит [#75](submission/75-inherit24-v2gg-fulfill.md) 2026-07-13) — [#74](submission/74-flagship-pepibtx-lns-fulfillc-orz-sync.md) (`41644d21`) — Total 293433 / 10.069, побил #68 (9.954) на +0.115; рекорд tasks; 3 NEW max (bos 14966 / fulfill-A 23714 / rand-A 20022).** Конфиг = #68 (PEPIBTX_LNS, sw=5, predict off) + 2 SYNC-рычага: **🎯 fulfill-C STEP→SYNC на LNS = +13.7% (9968→11337, 0.448→0.510) — главная неопределённость СНЯТА** (SYNC переносится с plain на портфель); orz STEP→SYNC = +2.8% (18614, в шуме, < #56 20899). 🚨 **fulfill-B −3.4% (70151) — единственный регресс** (LH у #48 72729; margin/wake/шум — нужен изолирующий A/B). iron 1.000 (132386), bos/fulfill-A/rand-A бьют рекорды. **current_max ↑ bos/fulfill-A/rand-A → пересчёт старых через `recompute_submission_scores.py`.** ⚠ [Invalid Actions] широко (не фатально).
- **🆕 2026-07-12 КОНКУРЕНТ УЛУЧШИЛ fulfill-C: 19272 → 22235** (+2963, **+15.4%**; снимок лидерборда от юзера). fulfill-C — наш ГЛАВНЫЙ разрыв (мы там не лидеры) И цель только что запушенного flip-эксперимента (`planning-43`) — планка выросла ретроспективно: наш best #28 13215 → **0.594** (было 0.686), флагман #68 9968 → 0.448 (было 0.517). Total ВСЕХ сабмитов просел −0.06…−0.09: **#68 10.023→9.954, #71 9.356→9.290, POTENTIAL 10.527→10.436.** Остальные 10 карт не двигались — **7 наших LH держатся** (bos/fulfill-A/fulfill-B/iron/orz/rand-A/room-A), 3 конкурентских (maze-A/B, room-B) без изменений.
- **🏆 Прежний флагман (побит [#74](submission/74-flagship-pepibtx-lns-fulfillc-orz-sync.md) 2026-07-13) — [#68 GoalRows HM iron + user-GG](submission/68-goalrows-hm-iron-user-gg.md)** (`1945bdc`, 2026-07-10, merge `planning-40`): GoalRows-эвристика (точный направленный per-goal HM) для iron + user-GG guidance-граф. **🏆🏆 IRON BREAKTHROUGH: iron 132433 / 1.000 — ВПЕРВЫЕ забрали iron LH у конкурента** (был ≈92095; +43.8% над #67 79880, +61.8% над нашим прежним best #47 81835 — iron-затык 10K агентов снят). **🏆 bos 14752 / 1.000 NEW LH-рекорд.** **Total 293132 — рекорд tasks** (+52199, +21.7% vs #67); score на сабмит 10.023 (eval sum-округлённых 10.022) → **актуал 9.954 после fulfill-C-апдейта конкурента**. 🚨 orz 18099 (⚠ [Invalid Schedules] в прогоне; LH держит #56 20899). **POTENTIAL = 10.436** (было 10.527 до fulfill-C-апдейта).
- **🚨 #69 topk source_weight=1 на всех треках — РЕГРЕССИЯ** ([`eab7fd9`](submission/69-topk-source-weight-1.md), 2026-07-10): kDefaults `topk_hungarian_greedy.source_weight` 5→1 + сняты per-map override'ы fulfill-A/B/C в `strack_scheduler_override`. **Total 286136 / 9.909 — −6996 tasks / −0.114 vs #68**, **0 LH** (всё ниже наших #68-рекордов): iron −2.8%, fulfill-B −2.9%, bos −4.3%, fulfill-C −5.3%. sw=1 = конфиг #51 (там rand-A −20%) — **подтверждённый регресс, #68 (sw=5) остаётся флагманом.** source current_max не двигается (регресс).
- **🆕 #71 EPIBTX plain single-thread STEP — дешёвая EPIBTX-база (НЕ флагман)** ([`58680ad`](submission/71-epibtx-plain-step.md), 2026-07-12): `kDefaults.planner.type` PEPIBTX_LNS → **EPIBTX** (plain, mode STEP; остальное = флагман). **Total 263766 / 9.356 (exact-sum 9.357), rank 6, 0 LH.** Осознанный даунгрейд ради скорости: plain-solver считает быстро (без LNS-лупа/портфеля) → рабочая база под быстрые EPIBTX-сабмиты и A/B (первый — flip SYNC_STEP/STEP, цель fulfill-C). Цена plain vs GoalRows-LNS-флагман −10% tasks: fulfill-B −17.5%, rand-A −26.5%, iron −7%, bos −8.4%; **orz +5.3%** (18099→19055, но < LH #56). На момент #71 лидерборд был стабилен, но **позже 2026-07-12 конкурент поднял fulfill-C 19272→22235** → актуал #71 9.356→9.290. Флагман для сабмита остаётся **#68** (9.954).
- **🟢 #72 FLIP SYNC_STEP/STEP — регресс как сабмит, НО SYNC ЖИВ на fulfill-C (eval)** ([`09bb950b`](submission/72-flip-sync-step.md), planning-43, поверх #71): развернули режим на всех картах. **Total 95851 / 7.199 🚨 rank 25** — SYNC КАТАСТРОФИЧЕН на больших (iron 2678 −97.8%, fulfill-B −59.5%, fulfill-A −46.2%, rand −16%). 🟢 **fulfill-C 9678→11368 (+17.5%) — ЕДИНСТВЕННАЯ карта с плюсом на SYNC**, ОПРОВЕРГАЕТ локальный вывод «SYNC мёртв» (local delay мягкий; на eval-жёстком delay SYNC delay-робастнее STEP). Подтверждает исторический паттерн (#31 STEP 6248→#32 SYNC 11820 +89%; наш best-ever fulfill-C #28=13215 — вся SYNC-эпоха). Score 0.502→0.511 (tasks +17.5% съедены конкурентским max +15.4% — вот почему «не поменялся»). **🎯 Actionable: per-map SYNC-override ТОЛЬКО на fulfill-C** (флагман + `test_config_override` FULFILL_C={EPIBTX, SYNC_STEP}) → fulfill-C ~11368 vs 9968 = +0.06 total (#52-стиль). Разбор — [72-flip-sync-step.md](submission/72-flip-sync-step.md), [задача 51](../todo/51_fulfill_c_delay_robustness.md).
- **🆕 #73 revert SYNC-flip → флагман STEP + predict-fix — микро-плюс над #71, warehouse просел** ([`7cb734f7`](submission/73-revert-sync-flip-predict-fix.md), 2026-07-13, merge planning-45): откат #72-flip к флагманским режимам на #71 EPIBTX-plain-базе + два новых дефолта: **`predict_delay_prefix` −1→−3** (data-driven позиция delayed-агента в STEP-предикте, ставка [SHIP fulfill-C]) + **reassign switch-margin=5 на WAREHOUSE** (anti-thrash, задача 47). **Total 265472 / 9.295, rank 6 — +1706 tasks / +0.005 vs #71** (9.290). Чистый predict-fix A/B (не-warehouse STEP-карты, все ↑): **iron +3.1% (126999), bos +2.4% (13828)**, orz +0.6% (19171 — наш 2-й orz), rand +0.7%; малые SYNC-карты байт-в-байт #71 → идентичные tasks (eval детерминирован при идентичном конфиге). 🚨 **fulfill-A/B оба −3.3%** (predict+margin применились вместе — вклад не разделить; локальный margin +3.5% НЕ перенёсся; нужен разделяющий A/B-сабмит). 🔴 **Цель predict-fix — fulfill-C 9735 (+0.6%) — В ШУМЕ, ставка не сыграла** → C-рычаг остаётся SYNC-override из #72. ЛИДЕРБОРД СТАБИЛЕН → 0 LH. Разбор — [73-revert-sync-flip-predict-fix.md](submission/73-revert-sync-flip-predict-fix.md).
- **Текущий источник `current_max` — [#78](submission/78-predict-advance-freeze-delayed.md)** (`8d074a72`, 2026-07-16): #78 поднял bos (15156 — NEW LH-рекорд); остальной лидерборд стабилен vs #77 (implied max всех карт сошёлся с пинами). Итог: **bos 15156 (мы, #78 🆕-рекорд)**, fulfill-A 27314 (мы, #75), **fulfill-B 73244 (мы, #77 🆕-рекорд)**, fulfill-C 22235 (конкурент), iron 132433 (мы, #68), **maze-A 206 (мы, #77 🆕-забрали LH)**, maze-B 256 (конкурент), orz 20899 (мы, #56), rand-A 20022 (мы, #74), room-A 981 (мы, #75), room-B 1013 (конкурент).
- **🏆 8 Line Honours** (мы — лидеры лидерборда, актуал #78): **bos [#78](submission/78-predict-advance-freeze-delayed.md) 15156 🆕-рекорд**, iron [#68](submission/68-goalrows-hm-iron-user-gg.md), orz [#56](submission/56-orz-lane-gg-dhm-city.md), fulfill-A [#75](submission/75-inherit24-v2gg-fulfill.md) 27314, **fulfill-B [#77](submission/77-program-gg-per-fulfill.md) 73244 🆕-рекорд** (побил #48 72729), rand-A [#74](submission/74-flagship-pepibtx-lns-fulfillc-orz-sync.md) 20022, room-A [#75](submission/75-inherit24-v2gg-fulfill.md) 981, **maze-A [#77](submission/77-program-gg-per-fulfill.md) 206 🆕-забрали у конкурента** (был 198). У конкурента только: fulfill-C, maze-B, room-B (наш best 933 — #63 и #78 ★).
- **fulfill-C — главный разрыв, ещё вырос** (🆕 конкурент 19272→**22235** 2026-07-12 +15.4%; флагман #68 9968/22235 = **0.448**, gap −0.552; было 0.517/−0.483): та же карта и task-файл, что fulfill-A, но `agentCounter=10` (действие = 10 тиков) → всего 2500 действий/агента; наш C = линейный скейл нашей A-эффективности, у конкурента C-эффективность ~1.9× его же A. **Потерянный рычаг найден в нашей же истории: SYNC_STEP на C (+89…+135%, эпоха пиков #40-#44 ~13.1k) выключен с #47** — в доках пик был ошибочно атрибутирован #47 (13047 — это #44 LNS+SYNC), из-за чего #52 лечил ось type вместо mode. ⚠ **ОПРОВЕРГНУТО локальным 2×2 mode×DHM 2026-07-04** (EPIBTX d3, 10k тиков): SYNC≈STEP без DHM (10156 vs 10161), SYNC+DHM — худшая ячейка (9827, −12.9%); лучшая = STEP+DHM djl=6 (11280, DHM даёт **+11%**) = текущий прод — STEP-ветка догнала SYNC после прокачек #47+. Реальный резерв C: солвер тратит 30-65 ms из 3000 ms/call (1-2% бюджета) — и бюджет КОНВЕРТИРУЕТСЯ: PEPIBTX_LNS+ALNS STEP = 12277 (+8.8% над plain) → **FULFILL_C и BOS сняты с per-map override 2026-07-04** (оба едут на флагмане PEPIBTX_LNS+ALNS; ⚠ bos-LH 13057 был взят на plain-override, а plain-vs-флагман для bos на новом коде не мерился — риск осознанный, решение юзера; orz снят тем же днём — per-map таблица теперь содержит ТОЛЬКО SYNC_STEP-группу малых карт; ⚠ orz-риск максимальный: SYNC +8%, plain-vs-LNS ~+50% мерились против старого флагмана, на PEPIBTX_LNS+ALNS orz не мерился). **Eval-исход снятий ([#55](submission/55-override-removal-orz-bos-fulfillc.md), `e032280`):** bos **+5.8%** (13820, LH-рекорд — снятие подтверждено), fulfill-C **−2.2%** (9768 — локальный +8.8% не перенёсся, в шуме), 🚨 orz **−20.7%** (8295 — риск реализовался; план «вернуть override» ОТМЕНЁН — [#56](submission/56-orz-lane-gg-dhm-city.md) lane-GG дал 20899, orz закрыт). Полный разбор — в [#54](submission/54-pepibtx-alns-priority-field.md), числа — `readme/planners/results.md` (2026-07-04) + `baselines_maps.md` (fulfill-C).
- **rand-A — регресс #54→#56 закрыт как ШУМ** (🏆 LH #67 19916): [#63](submission/63-agent-priority-history-boost.md) на байт-в-байт-#56-коде отыграл 12999→**19705**, [#67](submission/67-priority-field-zonal-tee.md) закрепил **19916** (NEW LH-рекорд, +8.1% над #49 18427), [#68](submission/68-goalrows-hm-iron-user-gg.md)=19878 (наш 2-й, шум). Три подряд минуса ([#54](submission/54-pepibtx-alns-priority-field.md) 13936 → [#55](submission/55-override-removal-orz-bos-fulfillc.md) 13826 → [#56](submission/56-orz-lane-gg-dhm-city.md) 12999) были run-to-run вариацией PEPIBTX_LNS+ALNS-стека, а НЕ деградацией — ось закрыта.
- **iron — 🏆🏆 РАЗРЫВ ЗАКРЫТ: забрали LH** ([#68](submission/68-goalrows-hm-iron-user-gg.md) 132433/1.000): GoalRows-HM (точный направленный per-goal HM) + user-GG guidance-граф сняли iron-затык 10K агентов — впервые с начала соревнования лидируем на iron (был конкурентный ≈92095, +61.8% над нашим прежним best #47 81835). iron был крупнейшим tasks-гэпом (+52k tasks) — стратегический прорыв. Прежние OOM/краши ([#46](submission/46-iron-crash-todo.md), [#49](submission/49-lazy-opsmap-d4.md)) сняты. ⚠ room-A −14.8% в том же прогоне — шум-ролл малой карты (user-GG-утечка ОПРОВЕРГНУТА по коду 2026-07-13, разбор в [#68 п.4](submission/68-goalrows-hm-iron-user-gg.md); GG room-A байт-в-байт тот же, что при LH #45).
- **E-track (отдельный трек):** [#42 PRIORITY_TPG](submission/42-etrack-priority-tpg.md) (`86fe488`) — **4.351, 2-е место** (конкурент 4.374, gap −0.023). На E-track сервер форсит stock planner/scheduler → значим только executor. **[#53](submission/53-etrack-max-passes-4.md) (`5b7cf58`) проверил `max_passes 2→4` поверх #42 — 🚨 регресс −1.6% tasks / −0.11 (4.246 vs 4.351): локальный dense-выигрыш (+5.6..+7.29%) НЕ перенёсся (fulfill-B −6.6%), #42 (mp2) остаётся E-track-конфигом.** Разбор — [`submission/e-track.md`](submission/e-track.md).

## Навигация

### Файлы анализа
- [`results-table.md`](submission/results-table.md) — **таблица результатов по картам (все #1…#69) + ranking всех сабмитов + Line Honours** (канонический источник чисел).
- [`groups-analysis.md`](submission/groups-analysis.md) — анализ по группам карт (warehouse / iron / orz / bos / random / closed) и семействам решателей + конкурентный ландшафт.
- [`s-track.md`](submission/s-track.md) — Scheduling Track: наш scheduler vs конкурент (мы позади ~−1.0).
- [`e-track.md`](submission/e-track.md) — Execution Track: executor-трек, паттерн по `window_size`.
- [`conclusions.md`](submission/conclusions.md) — накопленные выводы по итерациям + исторические вехи (включая появление сильного конкурента 2026-05-10).
- [`rebuild.md`](submission/rebuild.md) — как пересобрать каждую версию локально + сводная таблица всех сабмитов.

> Подробности по бенчам, причинам fail'ов и sweep'ам — в [`scheduler/improve.md`](../scheduler/improve.md), [`executor/improve.md`](../executor/improve.md) и `experiments/`. В файлах-посылках — короткое описание «что делает посылка» + eval-результаты.

### Посылки (#1…#78)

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
- [#53 — E-track PRIORITY_TPG max_passes=4 (🚨 регресс vs #42)](submission/53-etrack-max-passes-4.md)
- [#54 — PEPIBTX_LNS+ALNS + PriorityField PROGRAM (🏆 ФЛАГМАН 9.708; рекорд tasks)](submission/54-pepibtx-alns-priority-field.md)
- [#55 — override-снятие orz/bos/fulfill-C → флагман (🚨 orz −21%; 🏆 LH-рекорды bos + fulfill-A)](submission/55-override-removal-orz-bos-fulfillc.md)
- [#56 — orz lane-GG danger554 + DHM CITY/bos (🏆 ФЛАГМАН 9.809; 🏆🏆 orz-прорыв + bos)](submission/56-orz-lane-gg-dhm-city.md)
- [#57 — S-track submit kDefaults.track=SCHEDULER (S-track 5.107; НЕ combined-флагман)](submission/57-s-track-track-scheduler.md)
- [#58 — S-track throttle −5пп (S-track 5.167, +0.060 vs #57; НЕ combined-флагман)](submission/58-s-track-throttle-minus5pp.md)
- [#59 — S-track uniform throttle F=0.9 (S-track 4.927; хуже per-map; свип 0.9→0.1)](submission/59-s-track-uniform-throttle-f09.md)
- [#60 — S-track uniform throttle F=0.8 (🏆 лучший S-track 5.324; > per-map #58)](submission/60-s-track-uniform-throttle-f08.md)
- [#61 — S-track uniform throttle F=0.7 (S-track 5.136; ниже пика 0.8)](submission/61-s-track-uniform-throttle-f07.md)
- [#62 — S-track uniform throttle F=0.6 (S-track 5.161; плато низа, пик 0.8)](submission/62-s-track-uniform-throttle-f06.md)
- [#63 — AgentPriority history-boost + simple/tunnel SYNC-d4 (🏆 ФЛАГМАН 9.974; 🏆 rand-A LH-рекорд; = #56 + шум)](submission/63-agent-priority-history-boost.md)
- [#64 — S-track uniform throttle F=0.5 (S-track 4.943; ниже пика 0.8; свип завершён)](submission/64-s-track-uniform-throttle-f05.md)
- [#65 — S-track uniform throttle F=0.4 (S-track 4.708; свип вниз исчерпан; orz-макс)](submission/65-s-track-uniform-throttle-f04.md)
- [#66 — S-track uniform throttle F=0.3 (S-track 4.155; свип закрыт; orz пик на 0.4)](submission/66-s-track-uniform-throttle-f03.md)
- [#67 — PriorityField зонный TEE=100 дефолтом (🏆 ФЛАГМАН 10.030; первый >10.0; 🏆🏆 bos + rand-A LH-рекорды)](submission/67-priority-field-zonal-tee.md)
- [#68 — GoalRows HM iron + user-GG (🏆 ФЛАГМАН 10.023; 🏆🏆 iron-прорыв 132433 — забрали LH; bos LH-рекорд)](submission/68-goalrows-hm-iron-user-gg.md)
- [#69 — topk source_weight=1 на всех треках (🚨 регресс 9.909; −0.114 vs #68; 0 LH; sw=1 = конфиг #51)](submission/69-topk-source-weight-1.md)
- [#70 — S-track throttle-гибрид + spread orz + rebuild_dp 300ms (🏆 best-ever S-track 93897 tasks / 5.324; +0.217 vs #57; ⚠ spread НЕ перенёсся на eval)](submission/70-s-track-hybrid-spread-cap.md)
- [#71 — kDefaults planner PEPIBTX_LNS → EPIBTX (plain single-thread STEP; 263766 / 9.356 — НЕ флагман, дешёвая EPIBTX-база под flip-эксперименты; 0 LH; лидерборд стабилен)](submission/71-epibtx-plain-step.md)
- [#72 — FLIP SYNC_STEP/STEP per-map (planning-43; 95851 / 7.199 🚨 регресс rank 25 — SYNC обвалил iron −98%/fulfill-A/B; 🟢 НО fulfill-C +17.5% на SYNC = SYNC жив на eval, «SYNC мёртв» опровергнут)](submission/72-flip-sync-step.md)
- [#73 — revert SYNC-flip → флагман STEP + predict-fix −3 (planning-45; 265472 / 9.295 rank 6, +0.005 vs #71 — iron +3.1%/bos +2.4%, 🚨 fulfill-A/B −3.3% (predict+margin вместе), 🔴 fulfill-C +0.6% в шуме — predict-ставка не сыграла)](submission/73-revert-sync-flip-predict-fix.md)
- [#74 — PEPIBTX_LNS везде + fulfill-C/orz SYNC_STEP + sw=5 + predict off (`41644d21`, 2026-07-13; 🏆🏆 НОВЫЙ ФЛАГМАН 293433 / 10.069, +0.115 vs #68; 3 NEW max bos/fulfill-A/rand-A; 🎯 fulfill-C SYNC на LNS +13.7%; 🚨 fulfill-B −3.4%; orz SYNC +2.8% в шуме)](submission/74-flagship-pepibtx-lns-fulfillc-orz-sync.md)
- [#75 — main: #74 + inherit_bonus 24 global + room d4+inherit24 + v2-GG fulfill (`49b3536c`, 2026-07-13; 🏆🏆 НОВЫЙ ФЛАГМАН 293180 / 10.170, +0.101 vs #74; 🚀 fulfill-A +15.2% LH + room-A LH; 🎯 orz +7.2%; 🚨 fulfill-B −7.2%)](submission/75-inherit24-v2gg-fulfill.md)
- [#76 — сабмит с post-#75 бандла (`2df09cd`): 🚨 РЕГРЕСС 280955 / 9.546 (−0.624 vs #75; 0 LH; ✅ причина по коду: per-map `tflow_congestion_lambda` — λ4 на fulfill-A −0.306 (мерян на файловом GG, eval=v2-GG), λ1 на maze-B −0.074; room-B −0.112 = не-congestion бандл, подозр. continuous scheduler)](submission/76-fulfill-a-collapse.md)
- [#77 — program-GG per-fulfill (A=v2/B=v9/C=v2) + F-в-стену + AgentPriority/continuous ON (`d71d3a85`, 2026-07-15; 🚨 293950 / 9.886, −0.284 vs #75; 🏆🏆 2 NEW LH: fulfill-B 73244-рекорд + maze-A 206 забрали; 🚨 fulfill-C −28%/fulfill-A/orz/room-A регресс от непроверенных globals; на origin/main был задокументирован как «#76»)](submission/77-program-gg-per-fulfill.md)
- [#78 — единый predict_advance_one_tick + безусловная заморозка delayed-агента (`8d074a72`, 2026-07-16; 🚨 288986 / 9.709, −0.177 vs #77; 🏆 bos 15156 NEW LH-рекорд; риск «регресс STEP-флагмана не провалидирован» подтверждён: fulfill-A −8.5% / rand-A −5.5%; globals #77 всё ещё ON)](submission/78-predict-advance-freeze-delayed.md)

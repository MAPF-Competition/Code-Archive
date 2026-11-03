# LENS D — PEPIBTX_LNS2 correctness & scaling (iter1 raw analysis)

Все утверждения ниже верифицированы по коду (файл:строка). Где не уверен — помечено "гипотеза".

## 1. Как MT параллелит (факты по коду)

`PEPIBTX_LNS2::solve_mt(K)` (pepibtx_lns2.cpp:560):
1. `K = min(K, 32)`. **`K<=1` → `EPIBTX_LNS::solve(0xC0FFEE)`** (точно single-thread LNS, ранний `return`, строки 561-565).
2. **Master = `EPIBTX::solve()` ровно один вызов** (строка 572). НО это НЕ "один проход": `EPIBTX::solve()` внутри содержит вшитый-по-дефолту WAIT_RETRY multi-pass цикл (epibtx.cpp:2854-2946, `wait_retry_passes` default **10**, `wait_retry_cap` unlimited, `wait_retry_push_mode` default **2**=escalation). Каждый pass: `if (get_now() >= end_time) break;`. **Нет partition бюджета между master и workers** — master крутит свои до-10 проходов пока не упрётся в `end_time` ИЛИ не сойдётся (no-accept / no-improve).
3. Unbias fix: если `op_inherit && inherit_bias_active_` → `recompute_objective_unbiased()` (строки 576-578). В снапшот-стенде `LORR_EPIBTX_OP_INHERIT=0` форсится (epibtx_replay.cpp:190) → no-op. baseline_score = cur_score (строка 579).
4. Если `robots.empty()` → return (584).
5. `remaining_ms = end_time - now`. Если `< min_worker_budget_ms()` (default **5ms**, env `LORR_PEPIBTX_LNS2_MIN_BUDGET_MS`) → **workers ПРОПУСКАЮТСЯ** (строки 588-598).
6. `ensure_worker_infra(K)` (per-worker visited/visited_num/curr_visited по N, claims array по N, overlay таблицы).
7. shared_used_pos_/edge_/desires_ = указатели на реальные `used_pos.data()/used_edge.data()/desires.data()` (601-605).
8. `launch_threads(K, worker_loop_mt)` — спавнит K std::thread, **join** (tools.hpp:13-21). Спавн НА КАЖДЫЙ `solve_mt` (нет persistent pool потоков; persistent только WorkerContext-объекты).

**Worker loop** (worker_loop_mt, 500-517): пока `now<end_time`: рандомный `r`, skip если `skipped_init_[r]`, `try_claim_agent(r)` (CAS FREE→worker_id), `run_chain(r)`, `release_claimed_agents`.

**run_chain** (435-462): `overlay.begin_chain()` (новый epoch), `score_delta=0`, `visited_counter++`, `chain_remove_path(r)`, `try_build_chain(r)`. Если ACCEPTED и не overflow → `commit_chain` под `commit_mutex_`.

**Протокол shared-state (optimistic, thread-local ChainOverlay):**
- Каждое чтение слота (`chain_slot_load`, 134-143): `overlay.touch(key, loader)` — при первом касании в цепочке создаёт Entry с `base=cur=relaxed_atomic_load(shared)`; дальше возвращает `cur`. Overflow таблицы (cap 8192, max touched 6144) → fallback на прямой shared load (но цепочка потом отбрасывается, run_chain 448).
- Каждая запись (`chain_slot_store`, 145-164): `touch`, проверка `cur==expected` (иначе `stale_aborts++`, REJECT), пишет `cur=new` в overlay. **Общие таблицы во время исследования НЕ мутируются.**
- **Claim discipline**: root r + каждый вытесняемый `to_r` захватываются `try_claim_agent` ПЕРЕД `chain_remove_path(to_r)` (try_build_chain 402). Занятый claim → `claim_busy++`, `continue` (skip как visited-guard).
- **Commit** (commit_chain 464-498) под `commit_mutex_`: фаза 1 — для каждого touched слота с `cur!=base` проверить `shared_load == base` (иначе return false = вся цепочка выброшена). Фаза 2 — atomic store `cur` в shared. `cur_score += score_delta`.
- release_claimed_agents (346-351): store release FREE. acquire в try_claim синхронизирует → новый владелец видит commit-записи прежнего.

## 2. Корректность — что проверил

**a) Score-учёт корректен.** `chain_add_path` (+`(smart_dist_dp[r][0]-smart_dist_dp[r][desired])*robot_power[r]`, 270-271), `chain_remove_path` (−то же, 314-315). `chain_consider` (319-324): `score_delta >= -1e-6` (зеркало `EPIBTX_LNS::consider`, относительная дельта). cur_score стартует с baseline и монотонно растёт на committed_delta. `get_score()` = `cur_score` (epibtx.cpp:3127). **Совпадает с single-thread семантикой.** Conf 8.

**b) Гонка за vacant-слоты между цепочками — закрыта валидацией.** Если worker A пометил slot S как занятым (cur≠base через add_path) а B уже закоммитил туда же — у A на commit фаза-1 увидит `shared_load(S) != base(S=−1)` → false, цепочка A выброшена. Conf 8.

**c) Слоты claimed-агентов не меняются под цепочкой.** Любой commit пишет слоты агента только под его claim (claim берётся до remove_path). release(store-release)→claim(acquire) даёт happens-before. Значит base, зафиксированный при touch claimed-агента, остаётся валиден до commit. Conf 7 (рассуждение, не тест).

**d) ПОТЕНЦИАЛЬНЫЙ residual: read-only слоты, гейтящие решение, но не переписываемые.** `chain_get_used` (182-229) `touch`-ает каждый pos/edge слот пути-кандидата (base=cur=shared_load). Валидация (469) ПРОПУСКАЕТ entries с `cur==base` (read-only). Сценарий: A читает slot S занятым агентом X (через get_used), решает X не вытеснять (X skipped_init, или revisit-cap, или priority-gate) → `continue` на следующий desired, S остаётся read-only в overlay A. Параллельно B вытесняет X и переписывает S. A коммитит свою (другую) op — S не ревалидируется. НО: A's финальная принятая op физически НЕ использует S (иначе add_path переписал бы S в cur≠base и валидация бы поймала). Значит несогласованности в РЕЗЕРВАЦИЯХ нет — read-only слот не входит в принятый план A. **Вывод: не баг для used_pos/used_edge.** Conf 6.5 — есть остаточная неуверенность по desires-слотам (chain_store_desires НЕ проверяет expected, 170-180; old_desired восстанавливается локально в overlay, в shared десайр коммитится только для агентов с cur≠base). Гипотеза: безопасно, т.к. десайр коммитится лишь для агентов, чьи pos/edge-слоты тоже в наборе. Не доказал контр-экспериментом.

**e) Дедлок невозможен** — только try-claim, без ожиданий (worker_loop пропускает busy). Conf 9.

**f) Известный iron-краш (из MEMORY project_pepibtx_lns2_state.md)** — был в v2 (portfolio-копии used_pos/used_edge). Текущая shared-main версия копий не делает; краш "не воспроизведён/не подтверждён на shared-main". Снапшот-стенд iron не гоняет (fulfill только). Не блок для текущей задачи.

## 3. Scaling — ГЛАВНАЯ проблема (высокая уверенность)

**Master `EPIBTX::solve()` съедает почти весь per-tick бюджет ДО workers.**

- snapshot `budget_ms` = `local_deadline - t0` = полный per-tick wall-clock window (async_step_planner.cpp:553-556). В replay именно он берётся как budget (epibtx_replay.cpp:258-264).
- В проде (SYNC_STEP) этот window ~80ms (MEMORY: `solver_ms = exec_time_limit*8/10`, action_time=100ms).
- Master крутит до 10 WAIT_RETRY-проходов до `end_time`. На fulfill (10000 агентов) даже один полный pass дорогой; master почти наверняка упирается в `end_time` → `remaining_ms ≈ 0..несколько ms`.
- При `remaining_ms < 5ms` → workers ВООБЩЕ не стартуют (588-598). Иначе стартуют, но на крохах.

**Следствие**: на fulfill (где MT обязан побеждать — 8 потоков могли бы исследовать в 8× больше) MT фактически = single-thread master EPIBTX + 0..чуть workers. Это объясняет, почему MT не доминирует single-thread LNS@200 на больших инстансах: **LNS@200 даёт LNS-фазе фиксированные 200ms, а MT отдаёт почти весь бюджет жадному master'у.** Сам EPIBTX_LNS::solve тоже зовёт `EPIBTX::solve()` master'ом (epibtx_lns.cpp:146), НО его destroy/repair цикл (202-212) хотя бы получает остаток; у MT остаток уходит в 0 из-за того же master + порог 5ms режет даже его.

**Ключ: дать worker-фазе гарантированную долю бюджета, ограничив master.** Master не обязан крутить 10 проходов — его задача дать baseline, а улучшение — это работа K workers (которые на больших N кратно эффективнее single-thread retry-проходов master'а).

### Контр-аргумент / риск
На МЕЛКИХ картах (simple/tunel/dense) master-проходы дешёвые и сходятся быстро (no-accept break), остаток бюджета большой → workers и так стартуют. Урезание master там может НАВРЕДИТЬ (master multi-pass на simple даёт +5..+11% по compare.txt — это и есть "EPIBTX flagship multi-pass"). ⇒ любой master-cap должен быть **default-off** и/или **gated by N** (большие инстансы), чтобы не трогать мелкие.

## 4. Идеи (default-off, обоснование bench-эффекта)

### Идея D1 (ГЛАВНАЯ): cap master-проходов в MT, отдать бюджет workers. Gated by N.
- **Механизм**: env `LORR_PEPIBTX_LNS2_MASTER_BUDGET_FRAC` (default 0 = off). Когда >0 и `robots.size() >= LORR_PEPIBTX_LNS2_MASTER_MIN_AGENTS` (default e.g. 2000): в `solve_mt` ПЕРЕД master'ом временно ужать `end_time` до `solve_start + window_ms*frac`, вызвать `EPIBTX::solve()` (он сам остановится по ужатому end_time), затем ВЕРНУТЬ полный `end_time` и пустить workers на оставшиеся `(1-frac)*window`.
- **Почему поднимает score**: на fulfill master сейчас жрёт ~100% бюджета на retry-проходы с убывающей отдачей; workers (8 потоков, optimistic LNS) на тех же N кратно эффективнее single-thread retry. Перенос 50-70% бюджета в worker-фазу = MT наконец реально исследует. Цель — догнать/перегнать LNS@200 на fulfill-A/B, где сейчас MT почти = master.
- **Код**: pepibtx_lns2.cpp:560-609. Сохранить `const TimePoint real_end = end_time; end_time = solve_start + ms(window_ms*frac); EPIBTX::solve(); end_time = real_end;` (end_time — protected член EPIBTX, доступен). Затем существующая ветка remaining/launch.
- **Риск**: на мелких картах frac урезал бы полезный master multi-pass → потому N-gate + default-off. Master с ужатым end_time может не успеть даже init_seed (как LNS@10 артефакт) если frac слишком мал на огромных N — выбрать frac так, чтобы master гарантированно прошёл хотя бы pass 0 (frac >= доля init+1pass). Conf 8.

### Идея D2: master cap по числу WAIT_RETRY-проходов конкретно в MT-master.
- **Механизм**: env `LORR_PEPIBTX_LNS2_MASTER_PASSES` (default 0=off). Когда >0: ПЕРЕД master выставить `setenv("LORR_EPIBTX_WAIT_RETRY_PASSES", ...)`? — НЕТ, оно читается через `static` (один раз за процесс, epibtx.cpp:2872) → setenv не подействует после первого solve. ⇒ нужен НОВЫЙ runtime-член, напр. `g_epibtx_wait_retry_passes_override` (atomic int, default -1=use static), читаемый в solve loop. MT выставляет override на время master, снимает после.
- **Почему поднимает score**: 1-2 master-прохода вместо 10 экономят бюджет для workers, при этом baseline почти не страдает (бóльшая часть прогресса WAIT_RETRY — в первых проходах; escalation push включается только при stagnation).
- **Код**: epibtx.cpp:2872 (заменить static-only на static-с-runtime-override), pepibtx_lns2.cpp:572 (обернуть). Затрагивает общий solve loop → менять аккуратно, override default no-op = байт-в-байт.
- **Риск**: трогает горячий общий код EPIBTX::solve (не только MT). Conf 6.5. Менее чистая, чем D1 (D1 не трогает epibtx.cpp). **D1 предпочтительнее** — тот же эффект (меньше master-работы) без правки общего solve.

### Идея D3: seed diversity workers — разные стартовые desires-перестановки/порядок обхода.
- **Факт**: сейчас все workers стартуют из ОДНОГО общего committed-state (master result) и берут `r = rnd.get(0,N-1)` с per-worker seed (ensure_worker_infra:548 `0xC0FFEE ^ (golden*(i+1))`). Диверсификация уже есть — РАЗНЫЕ r-последовательности. Но ВСЕ улучшают одно общее состояние ⇒ это не portfolio (нет независимых решений для выбора лучшего), а co-operative shared LNS. Реальной "seed diversity" в смысле разных incumbent'ов нет — и не нужно (shared-state by design).
- **Возможное улучшение**: `LORR_PEPIBTX_LNS2_WORKER_BIAS` (default off) — worker i предпочитает агентов из своего "страйпа" (r % K == i) как СТАРТ цепочки (не эксклюзивно — fallback на рандом если claim busy), снижая claim-contention (claim_busy сейчас может быть высоким — см. stats). Меньше пустых итераций = больше принятых цепочек = выше score на больших N.
- **Почему поднимает score**: на fulfill при K=8 и рандомном выборе старта растёт вероятность, что два worker'а целятся в близких агентов → claim_busy/commit_failed. Страйп-bias старта разносит worker'ов по карте.
- **Код**: worker_loop_mt:505 (выбор r). Conf 5.5 — нужен замер claim_busy/commit_failed (LORR_PEPIBTX_LNS2_STATS) чтобы подтвердить, что contention реально узкое место; без данных это гипотеза. Вторична к D1.

### Идея D4: снизить per-worker init cost (ensure_worker_infra).
- **Факт**: `ensure_worker_infra` (519-558) на КАЖДЫЙ `solve_mt` делает `visited.assign(N,0)` ×3 на каждого из K worker'ов = 3·K·N записей. На fulfill N=10000, K=8 → 240K записей + аллокации если размер сменился. Это до launch_threads, single-thread. На 80ms бюджете несколько сот мкс — не доминирует, но и не ноль.
- **Улучшение**: visited-массивы используют `visited_counter`-эпохи; их можно НЕ обнулять между tick'ами, а сбрасывать counter (как делает базовый EPIBTX: visited_counter++ вместо fill). assign(N,0) нужен только при первой аллокации/смене N. ⇒ инициализировать нулём один раз (при resize), дальше полагаться на `visited[r] != visited_counter`.
- **Почему поднимает score**: освобождает чуть бюджета для worker-фазы; на fulfill маргинально. Низкий приоритет, но дёшево и без риска.
- **Код**: ensure_worker_infra:540-543 — `assign` только если `ctx.visited.size()!=robot_count`, иначе пропустить (counter и так растёт в run_chain:438). Conf 7 (надо проверить, что visited_counter не переполняется и стартовое значение != любого записанного; visited_counter стартует 0 и ++ в run_chain — а visited инициализированы 0 ⇒ ПЕРВАЯ цепочка с counter=1 ок, но если не assign'ить между tick'ами, старые visited==старый counter могут совпасть с новым — НУЖЕН либо continue-инкремент counter через tick'и, либо assign. **Тонко — есть риск.** Conf 5.) Откладываю как low-priority.

## 5. Приоритет
1. **D1** (master budget frac, N-gated, default-off) — прямое попадание в root cause scaling, не трогает общий solve, чистый флаг. **Лучшая.**
2. D3 (worker stripe-bias) — если STATS покажет высокий claim_busy. Нужны данные.
3. D4 (init cost) — дёшево, маргинально, есть correctness-тонкость.
4. D2 — тот же эффект, что D1, но грязнее (правит epibtx.cpp). Не брать если D1 доступна.

## 6. Что измерить для подтверждения (через run_remote_snapshot_bench.sh)
- Включить `LORR_PEPIBTX_LNS2_STATS=1` на fulfill-A/B: baseline_score vs final, master_ms vs remaining_ms, total iter/accepted/commit_ok/commit_fail/claim_busy. Если `remaining_ms ≈ 0` и `iter ≈ 0` на fulfill — D1-гипотеза подтверждена прямыми числами.
- A/B D1: frac ∈ {0.3,0.5,0.7}, master_min_agents=2000, на fulfill-A/B (--parallel 1 --threads 16) и на dense/simple (должно быть НЕ хуже — там N<2000 ⇒ gate off ⇒ байт-в-байт).

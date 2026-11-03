# PEPIBTX — портфель по-умному (бьём негатив #45)

Линза E: «портфель по-умному». Цель — параллельный **plain EPIBTX** (НЕ LNS), который
под фиксированным per-tick wall-clock даёт больше `numTaskFinished`, чем single EPIBTX,
**явно устранив дилюцию compute**, на которой провалился наивный best-of-N (#45).

Всё привязано к коду (file:line), тела функций прочитаны. Метрика — `numTaskFinished`
(НЕ one-step `get_score()`, он геймабелен — см. критерий выбора в конце).

---

## Где именно дилюция в текущем портфеле (file:line)

Наивный best-of-N живёт в `run_portfolio` — `src/planner/pepibtx/pepibtx_lns.cpp:29-123`.
Дефолтный режим `portfolio_mode==2` (`own_dp`, строки 42-47, 74-77). Что делает КАЖДЫЙ из
N=`config.threads` воркеров (строки 65-97):

1. **Полная копия Robots** (`pepibtx_lns.cpp:69-72`): `Robots local_robots(robots.size())` +
   поэлементное копирование. N копий состояния агентов.
2. **СВОЙ `smart_dist_dp` с нуля** (`pepibtx_lns.cpp:75` → `EPIBTX_LNS solver(local_robots, end_time, seed_desires)` 3-арг ctor): каждый воркер заново строит `init_smart_dist_dp()` +
   `init_robot_desires()` (сортировка кандидатов по `get_smart_dist`). Это и есть главная
   дилюция: дорогая инициализация objective (`get_smart_dist_IMPL`, `epibtx_score.cpp:5-646` —
   тяжёлая: HM-lookup, compress, все λ-члены) выполняется **N раз** на идентичных входных
   данных. На крупных картах (fulfill/iron) init `smart_dist_dp` доминирует бюджет.
3. **Полный независимый `solve(thr_seed)`** (`pepibtx_lns.cpp:76`): каждый воркер от WWW-floor
   делает весь `EPIBTX::solve` (`epibtx_solve.cpp:19`) + LNS-петлю
   (`epibtx_lns.cpp:421-541`). Воркеры **ничего не шарят во время поиска** — N решателей
   параллельно исследуют почти одно и то же, потому что:
   - сид влияет только на `std::shuffle(order)` в LNS-петле (`epibtx_lns.cpp:499`) и на
     redundant-ablation env-флаги (rand_revisit/prune/rand_op_order, `epibtx_lns.cpp:50-126`),
     которые **default-off**. Без env-флагов диверсификация ≈ только перестановка order.
   - greedy-фаза `EPIBTX::solve` детерминирована (order = power-desc, `epibtx_solve.cpp:153`),
     одинакова у всех → N воркеров строят ИДЕНТИЧНЫЙ baseline, потом чуть расходятся в LNS.
4. **best-of-N по `get_score()`** (`pepibtx_lns.cpp:106-121`): берётся максимум one-step score.

Итог дилюции: при бюджете T на K воркеров каждый получает T (они параллельны), НО
полезная работа = «лучшая одиночная траектория из K почти-идентичных». Эффективный
«compute на лучшую траекторию» = T, как у single, минус накладные на K× init objective и
K× копии. На малых картах (rand-C ~24.8k у own_dp в комментарии) это близко к single; на
fulfill/iron K× init съедает бюджет → провал #45 (fulfill-C 8306 vs single 13188).

**Контраст — уже существующий правильный приём:** `PEPIBTX_LNS2::solve_mt`
(`pepibtx_lns2.cpp:609-713`) — НЕ портфель, а **кооперативный shared-state MT-LNS**:
- master строит baseline single-thread ОДИН раз (`EPIBTX::solve`, `pepibtx_lns2.cpp:625`),
  objective считается ОДИН раз;
- `shared_used_pos_/shared_used_edge_/shared_desires_` = единственные общие таблицы
  (`pepibtx_lns2.cpp:654-658`), без N копий (комментарий hpp:45-47: «Полных копий used_pos/
  used_edge нет — прежняя portfolio-версия падала на iron именно из-за них»);
- K воркеров улучшают ОДНО состояние через thread-local `ChainOverlay`
  (`pepibtx_lns2.cpp:80-121`) + optimistic commit под `commit_mutex_`
  (`pepibtx_lns2.cpp:471-505`).

**Это и есть шаблон «бьём дилюцию»**: один объём работы, K рук его улучшают, а не K рук
дублируют весь объём. Дизайн ниже = перенести этот шаблон на plain-EPIBTX и докрутить
диверсификацию/асимметрию/выбор-критерий.

> Терминология: «EPIBTX greedy» = `EPIBTX::build` через `order` (`epibtx_solve.cpp:153-167`),
> единственный проход без LNS-петли. Plain EPIBTX = pass1 (+опц. multi-pass до плато,
> `planner_dispatch.cpp:899-921`). У него НЕТ destroy/repair-петли — поэтому «параллелить
> plain EPIBTX» нетривиально (один greedy-проход короткий), и наивный N×greedy = N
> идентичных проходов (нулевая диверсификация) — худший возможный портфель.

---

## Идеи

### E1. Cooperative shared-state EPIBTX (PEPIBTX_MT) — ПЕРЕНОС solve_mt на plain EPIBTX [ЯДРО]

**Механизм.** Новый `PlannerType::PEPIBTX` (в `planner_is_epibt_family`,
`shared_env_bridge.cpp:293`). Солвер наследует `EPIBTX` (как `PEPIBTX_LNS2` наследует
`EPIBTX_LNS`). `solve()`:
1. master: `EPIBTX::solve()` один раз (`epibtx_solve.cpp:19`) → baseline-план в общих
   `used_pos/used_edge/desires`, `smart_dist_dp` посчитан ОДИН раз. Это уже точка-bit-identity
   с флагманским single EPIBTX (если K=1 или бюджет вышел).
2. Если остался бюджет (`remaining_ms >= min_budget`, как `pepibtx_lns2.cpp:644`): поднять
   K воркеров поверх ОБЩЕГО состояния. Каждый воркер крутит **shared-state chain-improvement**
   — ДОСЛОВНО механизм `worker_loop_mt`/`try_build_chain`/`commit_chain`
   (`pepibtx_lns2.cpp:507-524, 360-440, 471-505`): берёт случайного агента, через
   `ChainOverlay` пробует перецепить его на лучший op по `score_delta`, optimistic-commit.
   Разница с PEPIBTX_LNS2: baseline строится **plain greedy EPIBTX**, а не EPIBTX+LNS
   (т.е. без `EPIBTX_LNS::solve` LNS-петли в master). Воркеры дают «LNS-подобное» доулучшение
   поверх greedy-baseline — но это и есть «параллельный EPIBTX, который за бюджет лучше single
   EPIBTX»: он НЕ становится LNS, потому что воркер делает single-agent re-cabling (зеркало
   greedy-build с push), а не destroy/repair кластера и не shuffle-sweep до плато.

   > Тонкость, чтобы это был именно EPIBTX, а не LNS2: в `try_build_chain`
   > (`pepibtx_lns2.cpp:360`) воркер уже сейчас НЕ делает LNS-петлю — он делает один
   > push-chain attempt на агента (как `EPIBTX::build_impl`), а LNS-семантика была только в
   > том, что master = EPIBTX_LNS. Меняем master на plain EPIBTX → получаем чистый
   > параллельный EPIBTX-improver. Реализация воркера переиспользуется на ~100%.

**Чем бьёт дилюцию #45.** Полностью устраняет (1)+(2)+(3): нет N копий robots, objective
`smart_dist_dp` считается ОДИН раз (master), K воркеров работают над ОДНИМ состоянием —
их вычисления **складываются** (каждый принятый commit двигает общий cur_score), а не
конкурируют как «лучшая из K независимых траекторий». Эффективный compute на финальный
план = K·T_worker + T_master, а не T (как в портфеле). Это структурно сильнее best-of-N.

**Почему +throughput в бюджете.** Master даёт качество single-EPIBTX за свою долю; всё
ОСТАВШЕЕся ядро-время идёт на монотонное улучшение того же плана (commit принимается
только при `chain_consider`, `pepibtx_lns2.cpp:326-331`, т.е. `score_delta >= -1e-6`).
Худший случай — воркеры ничего не закоммитили → план = master = single EPIBTX (нет регресса).

**Память.** O(K×N) per-worker visited + фикс. overlay (~192KB/worker, hpp:45-47). N полных
копий used_pos/used_edge — НЕТ. iron-safe (это явная причина, по которой LNS2 на iron не
падает, в отличие от #45-портфеля). K cap = `kMaxWorkerThreads=32` (`pepibtx_lns2.hpp:53`).

**Корректность.** Воркер не порождает невалидные планы: commit валидирует base-значения
слотов под mutex (`pepibtx_lns2.cpp:476-482`), провал → цепочка выбрасывается. Бюджет-guard
`counter % 4 == 0 && get_now() >= end_time` (`pepibtx_lns2.cpp:365`) внутри chain — НЕ
выходит за budget (важно: MT-краш #45-эры был именно выход за budget → SIGSEGV, тут guard
встроен). `verify_consistency` (`pepibtx_lns2.cpp:567`) под env-флагом для A/B-проверки
feasibility.

**Стоимость / риск.** **S** (мелкая обёртка: новый класс-наследник EPIBTX, переиспользует
весь MT-инфра LNS2 — `ensure_worker_infra`, `worker_loop_mt`, commit). Риск низкий: код
MT-цепочки уже в проде (PEPIBTX_LNS2). Главная новизна — master=plain EPIBTX вместо
EPIBTX_LNS. **reversible:** новый PlannerType, default остаётся EPIBTX_LNS
(`config.hpp:1785`); включается только выбором типа.

---

### E2. Асимметричный бюджет: 1 deep master + K−1 диверсификаторов (а не K равных)

**Механизм.** Поверх E1: вместо «master греб + K симметричных воркеров» — выделить **один
поток на углубление master-плана** (продолжать greedy multi-pass / WAIT_RETRY до плато,
`epibtx_solve.cpp:168-228`), а K−1 воркеров — на shared-improvement с РАЗНОЙ рандомизацией
(см. E3). Реализуется как ветвление в `launch_threads(K, ...)` (`pepibtx_lns2.cpp:660`):
`thread_index==0` → deep-pass, иначе → `worker_loop_mt`.

**Чем бьёт дилюцию #45.** В #45 все K воркеров «равные и одинаковые» → K−1 из них тратят
compute на повтор работы воркера 0. Асимметрия превращает избыточные K−1 в либо
(а) углубление одного хорошего плана, либо (б) направленную диверсификацию — ни то ни
другое не дублирует. Это перераспределение, а не дублирование.

**Почему +throughput.** Deep-master ловит near-goal arrivals (WAIT_RETRY-пасс адресует
застрявших, `epibtx_solve.cpp:199-225`), а improver-воркеры рубят оставшиеся конфликты.
Разделение труда вместо гонки.

**Память.** = E1 (общие таблицы). Без доп. копий.

**Корректность.** Deep-pass и improver-воркеры пишут в ОБЩЕЕ состояние через тот же
overlay/commit-протокол → конкуренция за слоты разрешается mutex-валидацией. (Если deep-pass
не через overlay, а напрямую EPIBTX::build — нельзя параллельно с воркерами; тогда deep-pass
делается ПОСЛЕ join воркеров, sequential, ценой части бюджета. Безопаснее как фаза, не как
поток.) → **рекомендую фазовый вариант:** master greedy → join — нет, проще: master уже
делает multi-pass; «deep» воркер избыточен. **Понизить приоритет E2** (см. ранжирование).

**Стоимость / риск.** M (нужно аккуратно развести «пишущий через build» поток и
overlay-воркеров — иначе гонка за used_pos). reversible (флаг кол-ва deep-потоков, 0=off).

---

### E3. Диверсификация воркеров БЕЗ дилюции: разный seed/op-order/revisit на ОБЩЕМ состоянии

**Механизм.** В E1 каждый воркер уже имеет свой `ctx.rnd` (`pepibtx_lns2.cpp:555`:
`Randomizer(0xC0FFEE ^ ...·(i+1))`). Дать воркерам РАЗНЫЕ стратегии перебора, чтобы они
исследовали разные re-cabling'и одного плана:
- **разный стартовый op-offset** в `try_build_chain` (перебор `robot_desires[r]` со случайного
  сдвига вместо всегда best-first) — порт уже существующего `LORR_LNS_RAND_OP_ORDER`
  (`epibtx_lns.cpp:208-212`) внутрь `try_build_chain` (`pepibtx_lns2.cpp:377`);
- **разный `revisit`-лимит** per-worker (`effective_revisit_`, порт `RandRevisitCfg`
  `epibtx_lns.cpp:55-76`) — меняет глубину допускаемых push-цепочек;
- **разный bias выбора агента** (`worker_loop_mt` берёт `rnd.get(0,n-1)` равномерно,
  `pepibtx_lns2.cpp:512`) — часть воркеров таргетит застрявших (по `consec_wait`), часть
  равномерно.

**Чем бьёт дилюцию #45.** В #45 диверсификация = только `shuffle(order)`, и она НЕ помогала,
потому что каждый воркер всё равно решал ВСЮ задачу с нуля (дилюция в полной независимости).
Здесь диверсификация наложена на ОБЩЕЕ состояние: разные воркеры предлагают разные commit'ы
в один план, и принятые — складываются. Разнообразие становится **аддитивным** (разные
улучшения одного плана), а не **конкурентным** (лучший из N планов). Это ключевой сдвиг:
diversity полезен только когда результаты воркеров кооперируются, а не выбираются best-of-N.

**Почему +throughput.** Один воркер застревает в локальном паттерне push'ей; другой с иным
op-order/revisit находит цепочку, которую первый не пробовал, и коммитит её в общий план.
Покрытие пространства переплетений шире за тот же бюджет.

**Память.** Ноль доп. (всё — per-worker скаляры/rnd, уже есть в `WorkerContext`).

**Корректность.** Не влияет на feasibility — op-order/revisit/agent-bias меняют ЧТО воркер
пробует, но каждый commit всё равно проходит ту же mutex-валидацию. Невалидные планы
невозможны по построению протокола.

**Стоимость / риск.** **S** (несколько per-worker полей + чтение из них в `try_build_chain`;
сами механизмы уже реализованы для single-LNS, переносятся). reversible: дефолт = все
воркеры best-first/config-revisit (байт-в-байт E1), диверсификация под флагом-силой.

---

### E4. Ранний kill доминируемых: динамическое снятие воркеров, не двигающих cur_score

**Механизм.** В кооперативной модели E1 «доминируемый воркер» = тот, у кого высокий
`stale_aborts`/`commits_failed` и почти нулевой `committed_delta` (счётчики уже есть,
`pepibtx_lns2.cpp:557-563, 689-696`). Периодически (раз в M итераций) воркер сам проверяет
свой commit-success-rate; если он ниже порога И общий cur_score давно не рос — воркер
завершает цикл раньше `end_time`. Освобождённое ядро НЕ простаивает: т.к. все воркеры пишут
в общее состояние, оставшиеся продолжают; формально «kill» здесь = exit из while-цикла, ядро
освобождается ОС. Сильнее — work-stealing: реструктурировать на пул задач (агенты-кандидаты)
с динамической раздачей, тогда «убитый» воркер не нужен — занятые воркеры разбирают очередь.

**Чем бьёт дилюцию #45.** В #45 нельзя «убить» воркер — каждый владеет своим полным solve,
снять его = потерять кандидата. В кооперативной модели снятие бесполезного воркера НЕ теряет
работу (его вклад уже в общем состоянии). Это устраняет остаточную дилюцию: contention за
`commit_mutex_` растёт с K (`pepibtx_lns2.cpp:472` — глобальный lock), и при высоком K
лишние воркеры начинают мешать (lock-конвой). Динамический kill снижает эффективный K до
полезного.

**Почему +throughput.** На малых картах (rand: N~небольшое) при K=32 commit-mutex становится
бутылочным горлышком — все цепочки короткие, commit'ятся часто, lock-contention доминирует.
Снятие воркеров до «полезного K» поднимает реальную пропускную способность улучшений.
(Альтернатива без kill — sharded commit-lock по диапазонам слотов, но это L-сложность.)

**Память.** Ноль доп.

**Корректность.** Снятие воркера = безопасный exit (release своих claim'ов,
`pepibtx_lns2.cpp:522`). Состояние остаётся консистентным.

**Стоимость / риск.** M (нужен порог + измерение contention; риск — преждевременный kill
полезного воркера на картах, где улучшения редкие, но крупные). reversible (порог=∞ → off).
**Замечание о приоритете:** kill — это лечение симптома (mutex-contention), а корень —
глобальный commit-lock. Возможно дешевле сначала измерить, реально ли contention бьёт по
throughput при K=32 (диагностика `LORR_PEPIBTX_LNS2_STATS` уже печатает claim_busy/commit_fail,
`pepibtx_lns2.cpp:668-712`), и только если да — делать E4 или sharded-lock.

---

### E5. Кооперативный shared used_/reservation вместо N копий — УЖЕ заложен в E1 (явная фиксация)

**Механизм.** Это не отдельная фича, а фундамент E1: единственные `shared_used_pos_/edge_/
desires_` (`pepibtx_lns2.cpp:654-658`) + thread-local `ChainOverlay` для пробных мутаций
(`pepibtx_lns2.cpp:80-121`). Воркер читает слот: сперва overlay, при промахе — atomic load
из общей таблицы с фиксацией base (`chain_slot_load`, `pepibtx_lns2.cpp:141-150`); пишет —
только в overlay; commit — atomic store под mutex с проверкой base (`commit_chain`,
`pepibtx_lns2.cpp:471-505`).

**Чем бьёт дилюцию #45.** Прямое устранение пункта (1) дилюции (N копий состояния) и
основы пункта (3) (независимость): общее состояние = воркеры видят чужие принятые улучшения
немедленно (через atomic load committed-значений) и строят поверх них, а не поверх своей
изолированной копии. Работа не дублируется — она инкрементальна на общем плане.

**Почему +throughput / память.** Память: O(N) общих таблиц вместо O(K·N) — это и есть фикс
iron-OOM #45. Throughput: воркеры кооперируют (см. E1/E3).

**Корректность.** Гонки только за vacant-слоты между цепочками, отлавливаются
base-валидацией на commit (hpp:40-43). Слоты захваченных агентов защищены claim'ами +
acquire/release синхронизацией (`try_claim_agent`/`release_claimed_agents`,
`pepibtx_lns2.cpp:333-358`). Невалидный план невозможен.

**Стоимость / риск.** S (это переиспользование готовой инфры LNS2 — встроено в E1).
reversible вместе с E1.

---

### E6. Критерий выбора «брать или нет» — НЕ one-step score, а throughput-устойчивая агрегация

**Проблема.** В кооперативной модели (E1) нет «выбора лучшего из N» — план один, общий.
Но (а) на верхнем уровне сабмита надо решить «PEPIBTX vs single EPIBTX_LNS — берём?», и
(б) если оставить ЛЮБОЙ best-of-N элемент (напр. E2 deep-master vs improver как 2 кандидата),
критерий выбора между ними обязан быть НЕ геймабельным.

**Почему `get_score()` геймабелен (по коду+MEMORY).** `get_score()` = `cur_score` =
Σ `(smart_dist(r,0) − smart_dist(r,desired))·power` (`epibtx_score.cpp:663-665` `update_score`).
Это one-step distance-reduction, НЕ завершения. MEMORY (`project_epibtx_score_gate.md`):
«one-step score геймабелен dropping'ом sacrificial-ходов» — план, который максимизирует
one-step score, ЗАПРЕЩАЕТ жертвенные backward-ходы (consider-gate рушит throughput, tunnels
−99%). Значит «выбрать план с макс get_score» систематически предпочитает жадно-близкие
планы, теряющие throughput. Это ровно ловушка, в которую best-of-N может свалиться.

**Механизм (что брать вместо).**
1. **Для решения «PEPIBTX vs single» — только реальный бенч** `numTaskFinished` по всем картам
   (lifelong через `run_remote.sh`), вне шума (rand-C ~2.5% between-run). Никакого
   one-step-сравнения. Это правило сабмита, не код.
2. **Если внутри solve нужен tie-break между кандидатными планами** (E2/гибрид) — НЕ голый
   `cur_score`, а его варианты, уже встроенные в objective и коррелирующие с завершениями:
   - предпочитать план с бОльшим числом **arrival'ов** (op, чей endpoint реально доводит до
     цели, HM endpoint→target==0) — это `obj_arrive_bonus` (`epibtx_score.cpp:719-740`),
     явный член «выровнять score с throughput»; можно считать как отдельный счётчик
     «#agents с desired-arrival» и брать план с максимумом, а cur_score — вторичный tie-break.
   - НЕ включать score_gate в воркерах (`epibtx_build.cpp:176-205`,
     `chain_consider`/`lns_strict_consider`) — strict-consider запрещает sacrificial и
     задирает score ценой throughput (подтверждено base-EPIBTX A/B, MEMORY). Дефолт
     `chain_consider` = `score_delta >= -1e-6` (`pepibtx_lns2.cpp:330`) допускает
     ≈нейтральные ходы — оставить так.

**Чем бьёт дилюцию #45.** #45 выбирал best-of-N по `get_score()` (`pepibtx_lns.cpp:106-121`) —
т.е. даже если бы дилюция была решена, критерий выбора тянул бы к gready-near планам. Замена
критерия на arrival-count / реальный бенч убирает второй слой провала (неверная цель выбора),
а не только первый (дилюция compute).

**Почему +throughput.** Выбор по arrival'ам напрямую коррелирует с генерацией новых задач
(только завершивший агент порождает новую задачу). One-step score — нет.

**Память / корректность.** Ноль доп.; arrival-count — чистая функция desires (как
`obj_arrive`, telescopes). Не влияет на feasibility.

**Стоимость / риск.** S (счётчик arrival'ов уже выводим из `obj_arrive`-логики; для (1) —
организационное правило). reversible.

---

## Ранжирование + рекомендация

| # | Идея | Бьёт дилюцию | Δthroughput гипотеза | Память | Стоимость | Приоритет |
|---|------|-------------|----------------------|--------|-----------|-----------|
| **E1** | Cooperative shared-state PEPIBTX (master plain-EPIBTX + K improver-воркеров на общем used_/desires) | **полностью** (нет N копий, objective ×1, работа складывается) | + (всё ядро-время на монотонное улучшение одного плана; worst-case = single) | O(N), iron-safe | **S** (переиспользует MT-инфру PEPIBTX_LNS2) | **1 (ЯДРО)** |
| **E5** | Shared used_/overlay/commit (фундамент E1) | прямое устранение N-копий | = E1 | O(N) vs O(K·N) | S (в составе E1) | 1 (встроено) |
| **E3** | Диверсификация воркеров (op-order/revisit/agent-bias) на ОБЩЕМ состоянии | превращает diversity из конкурентного (best-of-N) в аддитивный | + (шире покрытие переплетений) | 0 | **S** (механизмы уже есть в single-LNS) | **2** |
| **E6** | Критерий «брать»: arrival-count / реальный бенч, НЕ one-step score | убирает 2-й слой провала #45 (геймабельный критерий выбора) | + (выбор коррелирует с завершениями) | 0 | S | **2** |
| **E4** | Ранний kill доминируемых воркеров (анти-mutex-contention) | остаточная дилюция при высоком K (lock-конвой) | +/0 (только если contention реально бьёт — измерить) | 0 | M | 3 (после диагностики) |
| **E2** | Асимметрия 1 deep + K−1 improver | перераспределение избыточных воркеров | +/0 (master уже multi-pass; выигрыш неочевиден) | 0 | M | 3 (фазовый, не поточный) |

**Рекомендация.**

1. **Сначала E1+E5+E3 как один PlannerType `PEPIBTX`** — это минимальный честный
   anti-дилюция: новый класс `PEPIBTX : public EPIBTX`, `solve()` = master plain-EPIBTX
   (bit-identical флагману при K=1) + K cooperative improver-воркеров на ОБЩЕМ состоянии
   (переиспользуя `worker_loop_mt`/`ChainOverlay`/`commit_chain` из PEPIBTX_LNS2 ~как есть),
   с per-worker диверсификацией op-order/revisit (E3). Default-off (тип не дефолтный), в
   `planner_is_epibt_family`, reversible. Это структурно сильнее best-of-N #45, потому что
   compute не дублируется, а складывается, и память O(N) (iron-safe, в отличие от #45-OOM).

2. **Критерий «берём или нет» (E6) — ТОЛЬКО `numTaskFinished` по всем картам** через
   `run_remote.sh`, вне between-run шума; one-step `get_score()` для сабмит-решения НЕ
   использовать (геймабелен — задаёт near-greedy планы, теряющие throughput; MEMORY +
   `epibtx_score.cpp:663-665`). Если внутри solve понадобится tie-break — по числу
   arrival'ов (`obj_arrive`-семантика, `epibtx_score.cpp:719-740`), не по cur_score.

3. **E4/E2 — только если E1 упрётся**: сперва замерить mutex-contention при K=32
   (`LORR_PEPIBTX_LNS2_STATS` уже печатает claim_busy/commit_fail/stale,
   `pepibtx_lns2.cpp:668-712`). Если contention доминирует на малых картах — sharded
   commit-lock или E4-kill; иначе не трогать.

**Главный анти-дилюция приём (одной фразой):** заменить «N независимых полных solve +
best-of-N по геймабельному one-step score» на «ОДИН master-EPIBTX-план + K кооперативных
воркеров, инкрементально улучшающих его на ОБЩИХ used_/desires через optimistic-commit» —
compute складывается, а не дублируется; память O(N) (iron-safe); diversity становится
аддитивным; критерий приёмки = реальный `numTaskFinished`, не one-step score.

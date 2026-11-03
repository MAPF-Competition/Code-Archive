# iter1 — результаты и решения

## Idea/review workflow (19 агентов, 15 идей, code-verified review)
Топ по review (recommend, impact, risk):
- **negative-rootcause-1** Score-floor WAIT-revert (imp7, risk2, REC) — внутри EPIBTX::solve(),
  помогает всем 3 планерам; монотонно безопасно; реверт backward free-агентов в WAIT.
- **base-quality-1/0** Consider()-gate в build_impl (imp7, risk5/5, REC) — истинный порт LNS
  consider() в жадный base. Ревьюер ПОЙМАЛ баг: гейтить push-accept нельзя (двойной
  add_path → ASSERT 315) — гейтить ТОЛЬКО free-leaf (как LNS). warehouse-gate = безопасный вариант.
- **mt-0** master-budget fraction cap в solve_mt (imp6, risk3, REC) — master EPIBTX::solve()
  с WAIT_RETRY съедает весь бюджет → воркерам 0. Кап деда master'а. (iter2+)
- Мои lns-convergence-0/1 (worst-first / pre-passes): ревью imp2/imp1 — «на @50 base solve
  превышает бюджет, LNS-цикл = 0 свипов» (по СТАРОМУ p16t2 CSV).

## Эмпирика worst-first (LORR_LNS_DESTROY_ORDER=1, parallel=8) vs baseline
| scenario | baseline @50→@200 | worst-first @50→@200 | вердикт |
|---|---|---|---|
| fulfill-A | −84454 → 354190 | **+10873 → 667594** | БОЛЬШОЙ выигрыш (+88% @200, @50 из минуса) |
| fulfill-B | 377599 → 679787 | 368057 → 658609 | −3% |
| rand-A | 33119 → 33834 | 31200 → 31206 | −8% ⚠ |
| room-A | 8880 → 8892 | 8195 → 8195 | −8% ⚠ |
| maze-A | 10884 → 10884 | 10818 → 10818 | −0.6% |

→ Ревью НЕДООЦЕНИЛ worst-first (анализ по старому CSV p16t2; при parallel=8 LNS-цикл на @50
РАБОТАЕТ). worst-first = крупный fulfill-A выигрыш, но dense −8% (тратит бюджет на
неулучшаемых worst-агентов на открытых картах). **Синтез: warehouse-gate worst-first.**

## Реализовано в этой сборке (всё default-off, byte-identical при выкл.)
1. `LORR_LNS_DESTROY_ORDER` (1/2) + `LORR_LNS_DESTROY_ORDER_WAREHOUSE_ONLY` — worst-first сорт
   LNS-свипа по score-вкладу ASC; warehouse-гейт.
2. `LORR_LNS_PRE_PASSES` (default 1) — доп. score-gated base проходы (ревью imp1; держим как knob).
3. `LORR_EPIBTX_SCORE_GATE` / `_WAREHOUSE` — consider()-gate в build_impl (free-leaf only).
4. `LORR_EPIBTX_SCORE_FLOOR` / `_WAREHOUSE` — финальный WAIT-revert в solve().
5. tooling: `--env KEY=VAL` в epibtx_snapshot_bench.py (A/B флагов через run_remote_snapshot_bench).

## План тестов (serial)
1. consider-gate warehouse (`LORR_EPIBTX_SCORE_GATE_WAREHOUSE=1`) — фикс базовой EPIBTX-колонки
   −163557 + warm-start; dense нетронут. ← запущено.
2. worst-first warehouse (`LORR_LNS_DESTROY_ORDER=1 + _WAREHOUSE_ONLY=1`) — fulfill-A LNS-выигрыш,
   dense нетронут.
3. score-floor warehouse — сравнить с consider-gate.
4. Комбинация победителей.

## ★ Тест 1: consider-gate warehouse (`LORR_EPIBTX_SCORE_GATE_WAREHOUSE=1`) — БОЛЬШОЙ ЧИСТЫЙ ВЫИГРЫШ
| scenario | EPIBTX base→gate | LNS@50 base→gate | LNS@200 base→gate |
|---|---|---|---|
| fulfill-A | **−163557 → +1,817,985** | **−84454 → +523118** | **354190 → 1,706,156** |
| fulfill-B | 427501 → **805715** | 377599 → 541449 | 679787 → 846393 |
| dense maze/room/rand | byte-identical (10745/8008/31505 — детерминир. колонки СОВПАДАЮТ) | | |

- Минус EPIBTX устранён: fulfill-A −163557 → **+1.8M**. fulfill-B +88% base.
- Dense НЕ тронут (warehouse-gate): EPIBTX-колонки byte-identical (31505.6=31505.6 и т.д.);
  LNS-колонки отличаются только timing-шумом (~0.04%, рандомизир. бюджет).
- НЮАНС: fulfill-A LNS@200 (1.7M) < EPIBTX 4-pass base (1.8M) — LNS делает 1 base проход.
  → pre-passes СТАНОВИТСЯ полезным (был imp1 ДО гейта). Тестирую combo gate+pre_passes.
- Это и есть ответ на жалобу юзера «отрицательный скор EPIBTX». Кандидат на коммит.

## Тест 2: gate warehouse + pre_passes=4 — pre_passes ВРЕДИТ (рефьютнут 2-й раз)
| scenario | EPIBTX | LNS@50 (gate→combo) | LNS@200 (gate→combo) |
|---|---|---|---|
| fulfill-A | 1822098 | 523118 → **296764** ⬇ | 1706156 → 1701193 (~) |
| fulfill-B | 805715 | 541449 → 492677 ⬇ | 846393 → 832264 ⬇ |
→ 4 gated base прохода съедают бюджет LNS-цикла → LNS-колонки хуже. **gate-only лучше.**
pre_passes — рефьютнут (убрать knob в финале). EPIBTX-колонки ~идентичны (timing jitter в
budget-bounded multi-pass на fulfill).

## Тест 3 (запущено): gate warehouse + worst-first warehouse — стак?
Гипотеза: gate чинит базу (LNS@200=1.7M < base 1.8M), worst-first ускоряет LNS-цикл →
LNS@200 может дойти до ≥1.8M. Оба warehouse-gated → dense нетронут.

## Тест 4: gate warehouse + worst-first warehouse — worst-first ВРЕДИТ С ГЕЙТОМ
| scenario | EPIBTX | LNS@50 (gate→+wf) | LNS@200 (gate→+wf) |
|---|---|---|---|
| fulfill-A | 1792954 | 523118 → **44268** ⬇⬇ | 1706156 → 1667547 |
| fulfill-B | 805713 | 541449 → 277854 ⬇ | 846393 → 831213 |
→ Гейт уже чинит минусы в БАЗЕ; worst-first сверху лишь тратит бюджет (сортировка +
re-attack уже-хороших). **gate-only — победитель.** worst-first/pre-passes рефьютнуты,
epibtx_lns.cpp откатан к HEAD.

## ✅ КОММИТ 85900777: consider-gate + score-floor (default-off)
Только epibtx.cpp (gate+floor) + epibtx_snapshot_bench.py (--env) + loop_ideas. epibtx_lns.cpp
и pepibtx_lns2.cpp НЕ тронуты в этом коммите.

## Real-sim throughput валидация (запущено, bkl4ecluw)
`run_remote.sh --scenarios fulfill-B --threads 16 --parallel 1 --steps 10000 --env-sweep
LORR_EPIBTX_SCORE_GATE_WAREHOUSE=0,1` (flagship CONFIG_DEFAULT, faithful budget 900ms).
fulfill-B выбран вместо A: A budget=5000ms → 10k тиков = часы; B=900ms tractable. Цель: гейт
повышает/не роняет throughput (finished tasks)? Стенд-скор — прокси; это truth-test.

## iter2 подготовлено: mt-0 (master-budget cap в solve_mt) — для PEPIBTX_LNS2
`LORR_PEPIBTX_LNS2_MASTER_BUDGET_FRAC` (default 0=off) + `_MASTER_MIN_AGENTS` (2000).
Master EPIBTX::solve() (WAIT_RETRY) съедает весь бюджет → workers skip → MT≈single-thread на
fulfill. Cap master'а → workers получают долю. Гейт усугубляет (master медленнее) → mt-0
синергичен. Тестировать после real-sim: --planner PEPIBTX_LNS2 --threads 8 на fulfill,
LORR_PEPIBTX_LNS2_STATS=1.

## Важный кавеат (из lens A review)
Стенд форсит `LORR_EPIBTX_DIJKSTRA_LAMBDA=0` → меряет чистый HM-PIBT БЕЗ congestion-роутинга,
которым реальный flagship пользуется на warehouse (dijkstra_lambda=6, dijkstra_warehouse).
Т.е. −163557 — это деградированный HM-only конфиг, не то что шипит flagship. Стенд-выигрыш ≠
гарантия flagship-throughput; для подтверждения нужен real-sim A/B через run_remote.sh.

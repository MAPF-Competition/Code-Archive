# Аудит рефакторинга solution/ — сводка с приоритетами

Дата: 2026-06-15. Источник: мультиагентный аудит (11 областей, 10 успешно; `causal_pibt+pibt+tfog` упал на socket-баге — **перезапустить**). ~75 идей. Детали по областям — соседние `<area>.md` в этой папке.

**Сортировка по важности** = impact ↓, затем risk ↑, затем effort ↑. Особый вес: реальные баги/UB, дешёвые победы (S/low при impact ≥ medium), ускорение сборки (бьёт по циклу `run_remote.sh`). Каждая идея верифицирована аудитором по коду (file:line в area-файлах).

Легенда: impact (H/M/L), effort (S/M/L), risk (H/M/L).

---

## P0 — делать первым (дёшево + ценно, либо баг/UB)

| # | Идея | Область | I/E/R | Почему первым |
|---|------|---------|-------|---------------|
| 1 | **Снять мёртвый блок `#include <planner/...>` (31 шт) из 3 лёгких bridge-TU** | bridge | H/S/L | Десятки тысяч строк тяжёлых planner-шаблонов парсятся впустую в `bridge_action_convert/state_convert/logging` (planner-типы там не используются) — **ускоряет каждую сборку** `run_remote.sh`. Дёшево, безопасно. |
| 2 | **`PIBT::get_paths(Robot)` → `const Robot&`** | epibt_core | H/S/L | Hot-path: копия `std::vector targets` (heap-аллокация) на каждый вызов, в т.ч. дважды на сравнение в сортировке. `targets` функцией не используется. |
| 3 | **deadlock force-rotate: заменить inline-копии на shared-хелпер** | tick | H/M/M | **Латентный баг**: inline-версии в TD/OPPOOL выбирают поворот без F-check, shared `deadlock_force_rotate.hpp` уже содержит фикс (валидный F-сосед). Сейчас force-rotate может завести агента в тупиковую ориентацию. |
| 4 | **`window_size`-формула → один helper с div-by-zero guard** | executor | M/S/L | Формула повторена 10×; **9 из 10 без guard на `action_time*max_counter`** → потенциальный div-by-zero UB. Копии уже разошлись (`<1` vs `<=0`). |
| 5 | **opsel-stats эмиттер → общий `opsel_stats.hpp`** | msepibtx (+epibtx) | H/S/L | Байт-в-байт дубль в 6 TU по проекту (msepibtx×2, epibtx×3, epibt). env-gated, вне hot-path → безопасно. |
| 6 | **`env_bool/env_int` в policy → переиспользовать готовый `rolling_executor::env_bool`** | executor | M/S/L | Готовая утилита (с кэшем getenv) уже есть и не используется — её переизобрели в 3 policy. Меньше getenv в hot-path. |

---

## P1 — высокая ценность (сделать во вторую очередь)

**Сквозные дубли алгоритмов (один helper убирает копии в нескольких областях):**

| Идея | Области | I/E/R |
|------|---------|-------|
| **`hungarian_min_sum` (JV, ~60 строк) → `utils/hungarian`** — 4 байт-идентичные копии | scheduler_lns + scheduler_core | H/M/M |
| **parallel `rebuild_dp(TimePoint)` → `parallel_rebuild_rows`** — ~330 строк дубля (6 копий + 2 в lns) | scheduler_core + scheduler_lns | H/M/M |
| **objective-deltas SUM/SUM_SQ/P95 → helper** — 6 копий, **риск рассинхрона sequential/parallel score** | scheduler_lns | H/M/M |
| **`get_impl` boilerplate + `schedule→Result` → helper** — 6 идентичных копий | scheduler_core | H/M/M |
| **`PMSEPIBTX_LNS::solve()` тело → `pmsepibtx_portfolio.hpp`** — ~150-200 строк (ThreadResult ×7, launch, pick-best) | msepibtx | H/M/M |
| **order/robot_power init → `priority_order.hpp`** — байт-в-байт дубль | epibtx(×3) + msepibtx(×2) | M/M/M |

**Прочее P1:**
- **PIBT: считать 3 пути за 1 проход** (сейчас `get_paths` гоняется 2-3× там, где нужен 1) — epibt_core, H/M/M.
- **`make_moves`/offset-вектор `{1,cols,-1,-cols}` → один helper** — 7 копий (executor) + `kDr/kDc` 7 копий (environment) → общий `kDirRow/kDirCol`. M/S/L. ⭐ дёшево.
- **`env_u32` в graph_guidance: убрать внешнюю линковку (ODR-риск) + переиспользовать `parse_nonneg_uint_env`** — environment, M/S/L.
- **Мёртвый код (удалить, S/L):** `two_phase_enabled()` (epibtx); `Randomizer::get(Container&)` ×2 (utils); публичный `get_score()` ×6 + поле `cur_score` (scheduler_core); `kLazyNotBuiltDist` (environment); `node_dir` (tick).
- **Единые константы → один заголовок:** `kUnreachablePenalty`/`kDummyCost` (8 копий, scheduler), `1e-6` LNS-epsilon (epibt+msepibtx, много), `0x9E37…` golden-hash (executor+msepibtx). M/S/L.
- **env-парсеры config → шаблон-helper** (6 функций, ~120 строк копипасты) + **range-check overflow** (тихое усечение `LORR_THREADS` > UINT32_MAX) — utils, M/M/L.

---

## P2 — гигиена и читаемость (дёшево, пачкой; low impact)

- **Остаточный голый `std::cerr`/`fprintf` → `DEBUG_LOG`** (главная сквозная тема §1): environment (~28 в HM), tick (`traffic_flow`, TDStats fprintf), bridge (env-gated блоки), executor (`[executor_staged]`), scheduler (`sched_guard`). Для рантайм-gated (LORR_EXECUTOR_DEBUG_STAGED, LORR_SCHED_LOG) — решить, оборачивать ли в compile-time `LORR_DEBUG` или оставить (по согласию).
- **Лишние/тяжёлые include:** `<iostream>` в `time.hpp`/scheduler-lns (тяжёлый, не нужен), `<iostream>`→`<iosfwd>` в `operations.hpp` (28 TU), `<cstdio>` в `head_conflict_guard.hpp`, перепутанные `<unordered_map>`/`<unordered_set>`/`<array>` в tick, неиспользуемые `<atomic>/<type_traits>/<random>/<filesystem>` в bridge-TU.
- **Magic/типы → имена:** `LnsObjective` enum вместо int 0/1/2 (scheduler_lns), `ForceReason` enum вместо `strcmp` (tick, убирает `<cstring>`), `max_weight` narrowing-cast (epibtx), round-trip cast в PRIORITY_TPG-весах (utils).
- **Мелкие дедупы/читаемость:** `atype_char`→`action_to_char` (epibtx), дубль конвертера `straple_actions_to_lorr` (bridge), `Robots local = robots` вместо ручного цикла (epibt_core), `std::max_element` вместо sort+scan (epibt_core), `Robot& robot =` ссылка в `fill_robots_from_roll` (bridge), `clear_transient_fields` helper ×8 (executor), hoist `get_config().planner.epibt.depth` из hot-loop (epibtx), `log_fw_geo_line` в анон-namespace (bridge), лишний клэмп в top-5% (scheduler_lns), hoist `cap_enabled` (executor).
- **Устаревшие комментарии → код (§7):** `anti_tail_phase`/`clone_state_from_allsteps` (msepibtx — описывают несуществующий API), Pass-2 в tick (TD/OPPOOL разошлись), MULTI cross-swap не реализован (scheduler_lns).

---

## Стратегические (большой выигрыш, но L/высокий риск — отдельной итерацией + обязательный replay/bench)

- **`TICK_DIJKSTRA` ↔ `TICK_OPPOOL` — почти полный дубль (~1900 строк)** → `TICK_PLANNER_BASE`, наследникам только `try_plan_agent`. tick, H/L/H. Крупнейший выигрыш по дублированию; делать поэтапно (типы → база → solve), replay-diff каждый шаг.
- **`try_build`/`repair_multi`/rollback в LNS-вариантах (~200 строк тонкой atomicity)** → база msepibtx. M/L/H. Риск рассинхрона отката — аккуратная проверка эквивалентности.
- **Прочие dedup `reserve_skipped_full`/`get_used`/`add_path` в epibt/epibtx** (hot-path, нужен инлайн+replay).

---

## Сквозные темы (видны из нескольких областей сразу)
1. **Дубли алгоритмов** — hungarian (4), rebuild_dp (8), opsel-stats (6), order/power (5), deadlock-rotate (2), offset-векторы (14). Главный долг.
2. **Голый отладочный вывод** — десятки `std::cerr`/`fprintf` мимо `DEBUG_LOG` (введён в прошлой сессии, но не всё переведено).
3. **Magic-константы и сырые int-enum** вместо `constexpr`/`enum class`.
4. **Гигиена include** — тяжёлые/мёртвые заголовки замедляют сборку (а она только через `run_remote.sh`).

## Пропущено
- Область **`causal_pibt + pibt + tfog_pibt`** — агент упал на socket-баге. Перезапустить (см. рекомендацию в чате).

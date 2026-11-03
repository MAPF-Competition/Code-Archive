# BACKGROUND scheduler mode — итерации фикса (2026-06-09)

Цель (5 требований пользователя): BACKGROUND mode рабочий/быстрый/качественный +
reassign + lookahead, тест на fulfill-A/B. См. HANDOFF.md и memory
`project_background_scheduler_goal`.

Все бенчи: `run_remote.sh --scenario maze-A maze-B room-A room-B rand-A rand-B rand-C rand-D --schedulers TOPK_HUNGARIAN_GREEDY
--env-sweep LORR_SCHEDULER_MODE=DEFAULT,BACKGROUND --threads 1 --parallel 16
--steps 10000` (10k steps — общая конвенция для ВСЕХ карт, включая fulfill).

## Iter 1 — КРАШ ИСПРАВЛЕН (commit pending)

Краш `std::out_of_range .at(0)` (HANDOFF §3) разобран по стеку:
`Entry::update_goal_locations` (src/Entry.cpp:58, UNMODIFIABLE) →
`env->task_pool[t].locations.at(idx)`; `operator[]` вставляет пустой Task для
невалидного t_id. Бросается на planner-потоке, перебрасывается через
`future.get()` в `BaseSystem::simulate`. Наш `schedule_impl` эмитил невалидный
t_id; старый selective-write-back оставлял нерэвалидированные stale-значения.
**Фикс:** robust rebuild apply (pin + dedup) + финальный инвариант-sweep в
`scheduler_dispatch.cpp`. HM-гонка исключена (maze-A/B+room-A/B+rand-A/B/C/D=Precomputed). Подробности —
memory `project_background_crash_rootcause`.

**Результат: краш ушёл, rc=0, BG отрабатывает все 10k тиков.**

## Iter 1 bench — BG работает, но ЧУДОВИЩНЫЙ churn

DEFAULT vs BACKGROUND (reassign OFF, lookahead OFF), finished / schedule_errors / reassignment_rate:

| map    | DEFAULT fin | BG fin | BG sched_err | BG reassign_rate |
|--------|------------:|-------:|-------------:|-----------------:|
| maze-A | 390 | 356 | 195 | 0.89 |
| maze-B | 585 | 681 | 295 | 0.96 |
| rand-A | 8224 | 8492 | 3649 | 0.96 |
| rand-B | 5059 | 5189 | 5053 | 0.87 |
| rand-C | 10769 | 11440 | 10168 | 0.93 |
| rand-D | 8628 | 7966 | 10218 | 0.80 |
| room-A | 1577 | 1334 | 979 | 0.99 |
| room-B | 711 | 597 | 499 | 0.96 |

SUM: DEFAULT 35943, BG 36055 (+0.3%, в шуме; высокая run-to-run variance ~15% на rand-C).
BG лучше на random (где scheduler — bottleneck, full Hungarian off-budget помогает),
хуже на structured (room/maze).

**Корень schedule errors (подтверждено):** воркер на КАЖДОМ новом снапшоте делает
глобальный re-optimize (Hungarian нестабилен — много почти-оптимумов, мелкое
изменение входа флипает назначения). Без stability-байаса 90% агентов
перетасовываются окно-в-окно → `validate_task_assignment` сыплет "task already
opened by other" / "already finished" / дубли. Первый robust apply пинил ТОЛЬКО
открытые задачи (idx_next_loc>0) — недостаточно: агенты с неоткрытой задачей
перебивались стейл-предложением воркера.

## Iter 2 — stability fix (TESTING)

Pin текущей задачи если `открыта ИЛИ reassign выключен` (при reassign=OFF держим
ВСЕ текущие назначения → стабильно, как SYNC, но free-агентам даём full-Hungarian
воркера off-budget). reassign=ON оставляет неоткрытые переназначаемыми (для них
нужен stability_bonus против flip-flop — следующий шаг).
+ гейт [sched]-лога за `LORR_SCHED_LOG=1` (логи раздували pull до ~250MB).

Ожидание: BG reassign=OFF → schedule_errors ≈ 0, reassignment_rate ≈ 0, throughput
≥ DEFAULT. Проверяется bench 3.

## Iter 2 bench (bench 3) — ✅ ОШИБКИ УСТРАНЕНЫ

BG (pin-all-current, reassign OFF, lookahead OFF) vs DEFAULT:

| map    | DEF fin | BG fin | BG sched_err | BG reassign_rate |
|--------|--------:|-------:|-------------:|-----------------:|
| maze-A | 397 | 390 | **0** | **0.000** |
| maze-B | 764 | 803 | **0** | 0.000 |
| rand-A | 7941 | 8148 | **0** | 0.000 |
| rand-B | 5145 | 5176 | **0** | 0.000 |
| rand-C | 11779 | 12690 | **0** | 0.000 |
| rand-D | 9035 | 8530 | **0** | 0.000 |
| room-A | 1366 | 1470 | **0** | 0.000 |
| room-B | 711 | 694 | **0** | 0.000 |

SUM: DEF 37138, BG **37901 (+2.1%)**, **schedule_errors=0 везде** (было тысячи).

**Вывод:** BG-win — НЕ churn (как казалось в iter1), а **разгрузка критического
пути**: в BG main-поток только применяет готовое расписание (scheduler не делит
budget с планнером) → планнер получает полный бюджет → лучше пути → выше throughput.
Churn был чистым вредом (валидатор откатывал, агенты простаивали). Стабильный BG
бьёт DEFAULT на +2.1% БЕЗ единой ошибки. Это правильная база.

## Iter 3 — reassign + lookahead + stability_bonus (TESTING, bench 4)

Поверх чистой базы: добавлен `LORR_TOPK_HUNGARIAN_STABILITY_BONUS` (вычитается из
cost текущей задачи у не-lookahead робота → anti-flip-flop при reassign=ON).
bench 4: BG × reassign{0,1} × lookahead_pct{0,20} × stability_bonus{0,1000}.

### bench 4 — reassign = ОГРОМНЫЙ win, lookahead ВРЕДИТ, но churn вернулся

SUM finished (maze-A/B+room-A/B+rand-A/B/C/D, 8 карт) / schedule_errors / reassign_rate по конфигам BG:

| reassign | lookahead | stab | SUM fin | errs | reassign_rate |
|:--:|:--:|:--:|--------:|------:|:--:|
| 0 | 0 | 0 | 38856 | 0 | 0.00 |
| 0 | 20 | 0 | 35889 | 0 | 0.00 |
| **1** | 0 | 0 | 44587 | 24183 | 0.74 |
| **1** | 0 | **1000** | **48676** | 25884 | 0.74 |
| 1 | 20 | 1000 | 44253 | 22557 | 0.74 |

- **reassign=1 → +15..+25%** (38856→44587..48676). Требование #2 работает мощно.
- **stability_bonus=1000 + reassign → ещё +9%** (44587→48676). Лучший: **48676 ≈ +31% vs DEFAULT** (~37138).
- **lookahead в BG ВРЕДИТ** (-8%), в отличие от sync. Отключаем в BG.
- НО reassign=1 вернул churn (24-26k errors, reassign_rate 0.74). Причина: apply
  применял ВЕСЬ стейл-результат воркера; вход воркера (snapshot curr_schedule, 1-2
  окна старше) расходится с живым current → ~74% агентов перетасовывались, хотя
  воркер их не переназначал осознанно. stability_bonus (worker-side) это НЕ чинит.

## Iter 4 — delta-apply (TESTING, bench 5)

Воркер возвращает И вход (latest_in = snapshot curr_schedule), И выход (latest_out).
Apply применяет только ДЕЛЬТУ (latest_out≠latest_in = осознанные решения воркера);
для неизменённых держит ЖИВОЙ current. Должно убрать стейл-churn, сохранив выгодные
переназначения. bench 5: BG × reassign{0,1} × stability_bonus{0,1000}, lookahead=0.
Цель: reassign-win сохранён, errors → сотни вместо 25k. Дальше fulfill-A/B (#5).

### bench 5 — delta-apply: errors −36%, throughput сохранён

BG reassign=1: errs 24183→**15588** (−36%), reassign_rate 0.74→0.665, fin ~44180.
delta-apply работает. Но stability_bonus оказался **no-op** (reassign_rate идентичен
при stab=0 и stab=1000): `update()` обнуляет `robots[r].task_id` у переназначаемых
ДО матчинга → проверка `t==task_id` в get_dist всегда ложна. Фикс: снимок
`robot_prev_task` в начале update(), сверка с ним.

### bench 6 — stability_bonus (исправленный) — trade-off

BG reassign=1, delta-apply, свип stability_bonus:

| stab | SUM fin | errs | reassign_rate |
|----:|--------:|-----:|:--:|
| 0 | 46368 | 16710 | 0.67 |
| 500 | 45003 | 9677 | 0.43 |
| 2000 | 43437 | 5814 | 0.30 |
| 8000 | 38773 | 4173 | 0.25 |

Бонус режет errors (16k→4k), но и throughput (reassign-win тает; stab=8000 ≈
reassign-off 38856). Errors внутренне связаны с reassign через churn. НО часть —
от лага apply→validate (владелец открывает задачу до валидации). Их можно убрать
точечно.

## Iter 5 — about-to-open guard (TESTING, bench 7)

`LORR_SCHEDULER_BG_REASSIGN_GUARD`: apply пинит за владельцем НЕоткрытую задачу,
если он уже в пределах Manhattan ≤ guard от её waypoint'а (по ЖИВЫМ позициям) —
душит lag-errors, не трогая дальние выгодные переназначения. Свип guard{0,3,6,10}.
Санити: `[sched_guard]` (инвариант-sweep) НЕ сработал ни разу за все прогоны →
robust apply всегда валиден, краш устранён в корне. Ни одного FATAL с reassign.

### bench 7 — about-to-open guard: errors 15627→4

| guard | SUM fin | errs | reassign_rate |
|----:|--------:|-----:|:--:|
| 0 | 45371 | 15627 | 0.66 |
| 3 | 44714 | 257 | 0.57 |
| 6 | 43915 | **4** | 0.41 |
| 10 | 41721 | 284 | 0.28 |

**guard=6 → 4 ошибки (−99.97%) при +13% vs reassign-off / +18% vs DEFAULT.**
Lag-errors (apply→validate) убраны точечно. Requirement «errors это плохо» закрыт.
Итог maze-A/B+room-A/B+rand-A/B/C/D: краш-фикс + reassign **+18% с ~0 ошибок**.

## Iter 6 — fulfill-A/B (#5, большое N). ВАЖНО: fulfill = `--threads 8`

На `--threads 1` fulfill (10k агентов) практически не считается. С `--threads 8`
планнер параллелится → быстро. Диагностика (steps 1000, threads 8):

| map | config | finished | errs |
|---|---|---:|---:|
| **fulfill-B** (5k) | **BG+reassign+guard6** | **1747** | **0** |
| fulfill-B | DEFAULT | 503 | 0 |
| fulfill-B | DEFAULT+reassign (sync) | 153 | 30 |
| fulfill-A (10k) | DEFAULT | 107 | 0 |
| fulfill-A | BG+reassign+guard6 | 67 | 18 |
| fulfill-A | BG reassign-off | 109 | 0 |

- **fulfill-B: BG+reassign+guard = +247% (1747 vs 503), 0 ошибок** — гипотеза #5
  подтверждена мощно. И **именно BG включает reassign**: sync DEFAULT+reassign =
  153 (−70%, budget-блоут), BG+reassign = 1747.
- fulfill-A (10k агентов) — гридлок (107 finished/1000 тиков), reassign чуть вредит
  (churn в забитой системе). BG-reassign-off ≈ DEFAULT. Проверяется на 10k steps
  (при большем горизонте затор может рассосаться).

⚠ **ВАЖНО: 1000 steps на fulfill — это warm-up, цифры обманчивы.** Существующий
`baseline_9sched_fulfillA.csv` (10000 steps): fulfill-A TOPK_HUNGARIAN_GREEDY =
**9835** finished (не 107!). Т.е. fulfill-A не гридлок, а долгий разогон —
за 1000 тиков почти ничего не финиширует. Аналогично fulfill-B 503→~10k к 10k.
**Реальное сравнение только на 10000 steps** (запущено, threads 8): сравниваем
BG+reassign+guard vs DEFAULT (оба threads 8) И vs baseline 9835.

### fulfill 10000 steps (threads 8) — РЕАЛЬНЫЕ цифры

| map | DEFAULT | BG no-reassign | **BG+reassign+guard6** | sync DEF+reassign |
|---|---:|---:|---:|---:|
| **fulfill-B** (5k) | 18281 | 18530 | **22955 (+25.6%, 0 err)** | 1272 ⚠ |
| **fulfill-A** (10k) | 9812 | 9378 | **1900 (−80.6%, rr 0.99)** | 1131 ⚠ |

- **fulfill-B: BG+reassign = +25.6%, 0 ошибок — ПОДТВЕРЖДЕНО на 10k.** Win реален.
- **fulfill-A: reassign КОЛЛАПСИРУЕТ (−80.6%).** 10k агентов → почти все «свободны»
  (неоткрыты, далеко от waypoint'ов в большом складе) → воркер переназначает ~99%
  каждое окно → трэш забитой системы. guard=6 не спасает (агенты далеко от
  waypoint'ов, не пинятся). Ошибок мало (104) — это churn-throughput-коллапс, не errors.
- BG без reassign ≈ DEFAULT (нейтрально на обеих). Sync+reassign коллапсит обе
  (budget-блоут) → **BG — обязательный enabler reassign**.
- vs baseline 9835: мой DEFAULT threads8 = 9812 (совпал).

**Вывод:** reassign — большой win на средней плотности (fulfill-B +25.6%, maze-A/B+room-A/B+rand-A/B/C/D
+18%), КОЛЛАПС на экстремальной (fulfill-A 10k).

### Iter 7 — диагноз по `[sched]`-логам: ШЕДУЛЕР НЕ УСПЕВАЕТ (подсказка юзера)

`LORR_SCHED_LOG=1` на fulfill-A (300 тиков) — сравнение воркера reassign 0 vs 1:

| reassign | R (free) каждый вызов | rdp (rebuild_dp) | [sched] вызовов/300т | assigned |
|:--:|---|---|---|---|
| 0 | после 1-го тика **0/10000** (taken) | **0ms** (нечего) | мгновенный | tasks held |
| 1 | **9900..10000** (всё reassignable) | **995ms = упор в бюджет** | лишь **8** | 0 (fb=9900 тупой) |

При reassign=1 reassign делает ВЕСЬ неоткрытый флот свободным → воркер строит dp на
~10000 роботов → rdp фиксированно жрёт бюджет 1с, Hungarian не успевает (assigned=0),
всё валится в тупой order-based fallback → воркер выдаёт расписание раз в ~37 тиков →
дико стейл + мусор → коллапс. Это «budget-блоут» из HANDOFF, но теперь точно по логам.

**Фикс: `LORR_SCHEDULER_REASSIGN_CAP`** — оставляем reassignable только N агентов с
наибольшим Manhattan до waypoint'а (хуже всего назначенных), остальных пиним →
rebuild_dp укладывается, воркер успевает. default-off (cap=0).

### Iter 7 bench — cap НЕ ПРОСТО ЧИНИТ, а ДЕЛАЕТ reassign МОЩНЫМ (fulfill 10k)

| map | cap=0 | **cap=1500** | cap=3000 | DEFAULT | cap1500 vs DEF |
|---|---:|---:|---:|---:|:--:|
| **fulfill-A** (10k) | 1874 (коллапс) | **16176** (377 err, rr 0.64) | 15985 | 9812 | **+64.9%** |
| **fulfill-B** (5k) | 23505 | **23549** (0 err) | 23436 | 18281 | **+28.8%** |

**cap=1500 — универсальный победитель.** reassign_rate 0.99→0.64 (воркер успевает →
стабильное качественное переназначение). Коллапс fulfill-A (−80.9%) превратился в
**+64.9%**; fulfill-B держит +28.8%. На складах reassign к ближним задачам = меньше
travel = огромный throughput, но только если шедулер успевает (cap это обеспечивает).

### Iter 7 — выбор cap: maze-A/B+room-A/B+rand-A/B/C/D-свип

| cap | maze-A/B+room-A/B+rand-A/B/C/D SUM | maze-A/B+room-A/B+rand-A/B/C/D vs DEFAULT | fulfill-A | fulfill-B |
|---:|---:|:--:|---:|---:|
| 0 | 43566 | +17.3% | −80.9% ⚠ | +28.6% |
| 1500 | 42326 | +14.0% (биндит rand-A) | +64.9% | +28.8% |
| 2000 | 42020 | +13.1% | — | — |
| **3000** | 44178 | **+19.0%** | **+62.9%** | **+28.2%** |

cap=1500 биндит rand-A (1500 агентов = cap) → −3pp maze-A/B+room-A/B+rand-A/B/C/D. **cap=3000 > 1500 maze-A/B+room-A/B+rand-A/B/C/D-агентов
→ НЕ биндит maze-A/B+room-A/B+rand-A/B/C/D (+19%≈+17%, шум), но < fulfill-A 10k → тушит коллапс (+62.9%).**

**ИТОГОВАЯ универсальная конфигурация: `BG + reassign=1 + guard=6 + cap=3000`:**
- maze-A/B+room-A/B+rand-A/B/C/D **+17…19%**, ~0 err
- fulfill-B 5k **+28.2%**, 0 err
- fulfill-A 10k **+62.9%** (16k vs DEFAULT 9.8k), низкие err

Всё default-off (флагман байт-идентичен). NB: fulfill = `--threads 8`, maze-A/B+room-A/B+rand-A/B/C/D = `--threads 1`.
Дальше: остальные eval-карты (iron/orz/bos/fulfill-C) для решения о дефолте флагмана.

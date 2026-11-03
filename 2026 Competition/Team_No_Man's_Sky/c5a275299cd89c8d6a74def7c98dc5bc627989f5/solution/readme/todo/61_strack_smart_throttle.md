# 61. S-track: умный throttle (corridor_cap / one-way / park-safe) + малый блок

**Компонент:** scheduler (TOPK BACKGROUND+reassign) на Scheduling-track. **Статус:** открыта
(2026-07-17, свежие eval-цифры юзера). **Приоритет:** P0 — конкурент ЗАМЁРЗ (его 102068 задач
покомпонентно не менялись с 07-03), gap сжат −1.813 → **−0.384**, добить реально. Продолжение
задач [26](26_strack_gap_sjf.md) (gap-цифры там устарели) и [49](49_strack_scheduler_research.md)
(его «шаг 1» `throttle_stuck_zone` УЖЕ проверен scheduling-21 и МЁРТВ — см. §2.3).

## 1. Gap 2026-07-17: сабмит 93897 / 5.125 vs конкурент 102068 / 5.51

Нормализация идёт по нашим же flagship-максам overall-трека (iron max 133595 ≈ наш 133597,
bos 15248 ≈ 15240) → «цена задачи» дико разная по картам:

| Карта | Δscore (мы−опп) | Задач до паритета | Задач на 0.01 скора |
|---|---:|---:|---:|
| orz | −0.191 | +3999 | 209 |
| maze-A | −0.165 | **+34** | **2** |
| room-A | −0.106 | +104 | 10 |
| room-B | −0.060 | +61 | 10 |
| fulfill-B | −0.051 | +3749 | 733 |
| fulfill-A | −0.029 | +805 | 273 |
| iron | −0.024 | +3286 | 1336 |
| bos / fulfill-C / maze-B / rand-A | +0.012 / +0.037 / +0.051 / +0.142 | выигрываем | — |

**Малый блок (maze-A + room-A/B) = +0.33 скора за ~200 задач = 86% всего gap.** iron гнать
бессмысленно (0.024 за 3286 задач). orz — крупнейшая одиночная карта, но дорогая (209 задач/0.01).

## 2. Наблюдения по данным (2026-07-17)

1. **Часть малого блока — eval-лотерея наших же конфигов.** Тот же F давал в прошлых eval'ах
   больше: maze-A 128 сейчас vs **153** ранее (оба F=0.8, конкурент 162); room-B 605 vs **683**
   (оба F=0.4, конкурент 666 — т.е. уже обгоняли); room-A 404 vs 446 (F=0.8). Шум малых карт
   между сабмитами ±10-20% → resubmit вернёт часть, но правильный ход — поднять среднее.
2. **Spread на orz, похоже, НЕ перенёсся на eval:** сабмит 5916 ≈ throttle-only 5884 из свипа
   #65, при локальных +13.8% (V1: 3426→3900). Либо orz-шум (±10%) съел, либо эффект не
   масштабируется на eval-инстанс (~2× локального). Подтвердить прежде чем строить поверх (§4 N3).
3. **Конкурент orz 9915 тем же stock-планером** — headroom ×1.7 доказан. Мягкие рычаги мертвы
   (reroute/DHM −61%, sched_cong, SJF-на-orz metric=0, greedy_zone, `throttle_stuck_zone` —
   худший throttle, R2/R3 scheduling-21, `loop_ideas/strack_orz/results.md`). Рабочие оси были
   «сколько пускаем» (ANF) и «как распределяем» (spread) — обе оптимизированы. Третья ось,
   нетронутая: **по каким коридорам и когда** (маршрутно-временнóй допуск).

## 3. Умный throttle — идеи (в порядке приоритета)

- **T1. `LORR_SCHEDULER_CORRIDOR_CAP` — реализован, НИ РАЗУ не гонялся.** Готовая ветка в
  `apply_active_nearest_throttle()` (приоритетнее spread): статические коридор-сегменты из
  `topology::bridge_edges` (union-find), proxy-маршрут newcomer'а по HM-градиенту, допуск
  только если каждый сегмент маршрута загружен < cap. Это и есть по-коридорная квота вместо
  глобальной. План A/B задокументирован:
  [`loop_ideas/strack_orz/impl_corridor_cap.md`](../../loop_ideas/strack_orz/impl_corridor_cap.md)
  (orz серийно, ANF=0.4, SPREAD=0, cap∈{1,2,3,4}). Самый дешёвый следующий шаг — нужен только бенч.
- **T2. One-way / направленные волны (M3, не реализован).** На инфраструктуре T1: парковать
  newcomer'ов, чей proxy-маршрут идёт ПРОТИВ доминирующего потока коридора, либо чередовать
  направления эпохами («зелёная волна»). Head-on в безальтернативных коридорах orz — главный
  убийца throughput; ×1.7 конкурента, скорее всего, временнóй/направленный контроль потока.
  Самый высокий теоретический потолок, риск средний (шумная оценка направления).
- **T3. Park-safe selection — КОГО парковать (новая, в прошлых доках нет).** Сейчас паркуются
  просто самые дорогие newcomer'ы. Паркованный (−1) едет к старт-клетке tick-0 — если она в
  узком проходе, он сам становится пробкой: ровно так диагностированы обрывы fulfill-A @F=0.4
  (−89%) и fulfill-C @0.55 (−91%). Идея: при отборе в парковку предпочитать агентов со
  старт-клеткой ВНЕ коридор-сегментов (данные уже есть из T1). Если cliff уйдёт — открывается
  зона глубже F=0.5 на fulfill-A/C, где по форме кривой может лежать ещё +10-20%.
- **T4. Adaptive-ANF (AIMD-контроллер) — робастность к eval.** Все F тюнились на локальных
  инстансах, eval ~2× крупнее; fulfill-A — нож (0.5 пик, 0.4 гридлок), гарантии что 0.5
  оптимален на eval нет. Контроллер: completion-rate EMA → медленно углублять парковку, при
  обвале rate резко отпускать. Потолок скромный (M4), ценность — автотюн + страховка knife-edge.
- **T5. Spread на другие карты — флаг есть, нужен только env-A/B.** `spread_active_zone`
  включён только на orz (=48). fulfill = параллельные aisles (идеальная структура для
  round-robin по зонам), maze-A = коридоры. Свип zone∈{32,48,64} на fulfill-A/B и maze-A
  поверх текущих F.

## 4. Не-throttle идеи

- **N1. SJF `task_metric_weight` там, где он МОЖЕТ работать.** Вердикт «no-op» получен только
  на orz (одно-waypoint задачи → metric=0). На fulfill (3-waypoint, разброс длин 100/301/584)
  и room/maze (surplus 1.5N) свип tmw∈{2,4,8} из задачи [26](26_strack_gap_sjf.md) так и не
  был доделан. Единственная гипотеза, чисто объясняющая профиль конкурента (iron слабый —
  surplus 0; rand-A паритет — короткие однородные).
- **N2. Пакет малого блока (+0.33 скора за ~200 задач).** Hungarian там уже matching-оптимален →
  рычаги только task-selection/распределение: (а) 2-й sample throttle-свипа maze/room (вердикты
  «inconclusive» висят на 1 прогоне: maze-A 0.5=218?!, room-A 0.5=751); (б) tmw (N1);
  (в) spread на maze-A (T5).
- **N3. Подтвердить orz-spread на eval** — A/B resubmit (throttle-only 0.4 vs 0.35+spread48),
  прежде чем надстраивать T1/T2 поверх spread.

## 5. Рекомендуемый порядок

1. **T1** corridor_cap на orz (код готов, один серийный бенч, крупнейшая карта gap).
2. **N2** пакет малого блока (дешевле всего по скору; параллелится с T1 — карты мелкие, p16×t1).
3. **T5** spread fulfill-A/B + **T3** park-safe (снятие cliff → fulfill-B −0.051, fulfill-A −0.029).
4. **T2** one-way — если T1 покажет, что коридорная ось вообще двигается.

## 6. Фрейм и якоря

- Фрейм S-track: `track=SCHEDULER` + **обязательный пин `LORR_PLANNER_MODE=DEFAULT`** (иначе
  dev-SIGSEGV); threading по карте (orz p1×t30 или p2×t16 как в scheduling-21, малые p16×t1).
- Код: `apply_active_nearest_throttle()` —
  [`topk_hungarian_greedy_scheduler.cpp`](../../src/scheduler/hungarian/topk_hungarian_greedy_scheduler.cpp)
  (~:895-1120; corridor_cap ветка ~:951-997, spread ~:998-1098); knobs `LORR_SCHEDULER_*` в
  `config.cpp:627-657`; per-map значения — `config.hpp::test_config_override` (гейт
  `track==SCHEDULER`: ANF + spread; текущие: orz 0.4+spread48, fulfill-A/C 0.5, fulfill-B 0.8,
  iron 0.5, bos 0.85, rand 0.8, maze-A 0.8, maze-B 0.9, room-A 0.8, room-B 0.4).
- Нюанс кода: newcomer-состав пересчитывается каждый solve без гистерезиса (sticky только
  owners/lookahead) — комментарий в `config.hpp` про «стабильный состав» сильнее фактического
  поведения; при странностях в A/B смотреть флап admitted↔parked.

## Связанные
- [26. S-track gap + SJF](26_strack_gap_sjf.md) — механика трека, SJF-гипотеза (цифры gap устарели).
- [49. S-track scheduler research](49_strack_scheduler_research.md) — throttle-свип #57-#66,
  spatial-spread; его кандидат stuck_zone закрыт негативом.
- [35. Disabling agents](35_disabling_agents.md) — генеалогия throttle-механизмов.
- Своды: [`scheduler/strack_uniform_throttle_sweep.md`](../scheduler/strack_uniform_throttle_sweep.md),
  [`scheduler/strack_research_2026-07-03.md`](../scheduler/strack_research_2026-07-03.md),
  [`loop_ideas/strack_orz/results.md`](../../loop_ideas/strack_orz/results.md).

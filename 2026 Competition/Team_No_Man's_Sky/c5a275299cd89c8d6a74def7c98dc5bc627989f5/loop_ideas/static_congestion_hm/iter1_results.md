# Static congestion-HM (heatmap → GG → один build HM, без DHM) — итерация 1

**Дата:** 2026-06-20. **Запрос пользователя:** «проаккумулировать heatmap и с её помощью использовать
как GG и один раз построить HM, чтобы было вообще без DHM». Выбор пользователя: сразу буквальная
реализация GG→HM (не дешёвый прокси).

## understand-фаза (4 агента, verified по коду) — ключевое

Идея механически осуществима: GG-веса = `graph[pos][dir][action]` (uint32); `HM::build_row` читает
`graph.get_weight` → congestion в GG автоматически в HM; `GraphGuidance::set/get` публичны; формула
penalty переиспользуется из DHM; прецедент runtime-rebuild — `epibtx_rebuild_globals`. Но 4 карты +
прошлые данные предсказали **регрессию**: статика теряет темпоральную адаптивность (магнитуда статичного
поля = 0% на dense в прошлом; форма ТЕКУЩЕГО поля spread = +4.2%; DHM пересчитывается каждые 5 boundary
именно потому что заторы движутся). Блокеры буквальной версии: uint16-overflow HM (warehouse/orz),
RAM-своп при rebuild, concurrency (worker+scheduler читают get_hm()), admissibility iron/orz, cold-start.

## Реализация (two-pass через файл-профиль, обходит concurrency)

Live-rebuild HM небезопасен (worker+scheduler читают get_hm() конкурентно → use-after-free). Решение —
**two-pass**, bake в preprocess (до старта потоков):
- **Прогон 1 (dump):** `maybe_dump_congestion_profile` в `async_step_planner::launch` (main, worker idle,
  published_ свеж) периодически (раз в `hm_congestion_dump_every`=200 boundary) перезаписывает
  `/tmp/hmprof_<tag>.hmprof` накопленным movement_heatmap-профилем (`get(cell)`/`read_max()`).
- **Прогон 2 (bake):** в `shared_env_bridge::ensure_backend` ПОСЛЕ `get_gg()`, ПЕРЕД `Graph(map,gg)`:
  читает профиль, для каждой свободной клетки `penalty=round(λ·norm·scale)` (MAXNORM, зажат cap),
  `get_gg().set(Position(cell,dir), FORWARD, base+penalty)` по 4 dir → congestion в GG-веса →
  `Graph`+`init_hm` строят congestion-HM ОДИН РАЗ. `dijkstra_lambda=0` (DHM выключен).
- Config: `hm_congestion_{lambda,scale,cap,dump_every}` (utils/config.{hpp,cpp}). default-off (lambda=0
  → bake no-op → flagship байт-в-байт). cap — uint16-safety HM-хранилища.
- Грабли реализации (найдено прогонами): (1) env-значение НЕ должно содержать слэшей — benchmark.py
  пихает его в имя лог-файла → `/` ломает путь → sim_crashed exit -1. Фикс: env = tag-basename, путь
  `/tmp/hmprof_<tag>.hmprof` строится в коде. (2) /tmp вне репо → переживает push --delete и
  benchmark.py-clean(logs/) между двумя прогонами.

bake подтверждён в логе: `baked congestion into GG for 3685 cells (lambda=6 scale=4 cap=8 max_penalty=8
profile_max=75.958)`. Компилируется, `rc=0`, нет краша / uint16-overflow / concurrency-проблем.

## Результаты (rand-C, 1 прогон/режим, 10000 ticks, --parallel 1 --threads 1)

| режим | finished | Δ vs adaptive DHM |
|---|---|---|
| adaptive DHM (flagship, dijkstra_lambda=6) | **24611** | baseline |
| static congestion-HM, cap=8 (max_penalty=8, насыщен) | 24394 | **−0.88%** |
| static congestion-HM, cap=0 (max_penalty=24, градиент) | 24328 | **−1.15%** |
| (ref) pure HM, no congestion — iter2 (0,0), др. build | 24640 | — |

## Вывод

**Идея не даёт выигрыша на rand-C — регрессия −0.9…−1.2% vs adaptive DHM, хуже даже pure-HM.** Дельты в
пределах between-run шума (~2.5%), но **согласованно отрицательны и монотонны** (cap8 → cap0 хуже:
больше congestion-bake → хуже). Подтверждает предсказание understand:
1. **Потеря адаптивности.** Заторы на random движутся с волной задач; DHM пересчитывается и следует за
   ними. Статический HM замораживает один профиль → устаревает. Это и есть источник выигрыша DHM.
2. **presence-сигнал не дифференцирует на random.** movement_heatmap (signal_mode=1 PRESENCE) ~равномерен
   на open-random → вшитый статически congestion ≈ плоский сдвиг HM-весов → не прорезает объезд, лишь
   делает HM inadmissible. Градиент (cap=0) не помог — даже чуть хуже (искажение сильнее).

**Механика РАБОТАЕТ** (bake чистый, без блокеров) — но гипотеза «статика вместо адаптивного DHM»
**опровергнута эмпирически** на random, как и предсказывали данные. Фича default-off.

## Не тестированные докрутки (если возвращаться)

- **WAIT-сигнал** (`stuck_signal_mode=0`) вместо PRESENCE — вшивать «где реально буксуют» (разрежённый,
  дифференцированный), а не плотность присутствия.
- **spread-форма** профиля перед bake (форма дала +4.2% в heatmap-итерации, магнитуда — 0%).
- **warehouse/fulfill** — где будущее≠прошлому, длинные русла; но там uint16/RAM-блокеры (нужен меньший
  cap или uint32-HM).
- **Гибрид:** congestion в HM ТОЛЬКО для cold-start (первые N тиков, пока DHM холодный), потом adaptive.

## Файлы изменений
- `utils/config.hpp` (поля + дефолты + doc), `utils/config.cpp` (env-reads).
- `executor/async_step_planner.cpp` (`maybe_dump_congestion_profile` + вызов в launch, `<string>`/`<fstream>`).
- `bridge/shared_env_bridge.cpp` (bake-блок в ensure_backend перед Graph build).
Откат: `hm_congestion_lambda=0` (default) → bake/dump no-op, flagship байт-в-байт.

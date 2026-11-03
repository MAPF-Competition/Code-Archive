# PEPIBTX/PEPIBTX_LNS quality — iter1: идеи по коду (2026-07-02)

Цель (юзер): K потоков решают ОДНО общее состояние и улучшают его; LNS-шагов мало,
но они сильно двигают решение → поднять ЧИСЛО ПОЛЕЗНЫХ LNS-шагов за бюджет.
Контекст: orz PEPIBTX −44% vs EPIBTX; MT-статы (rand-A 16thr, 500t smoke):
mt_rounds_max=4 (construction ВСЕГДА упирается в cap), chain_accept_rate 0.65,
commit_fail 0.04%, claim_busy ~10% итераций, overlay_overflows 0.

## Что происходит в коде сейчас (pepibtx_lns2.cpp, проверено чтением)

1. **LNS-фаза выбирает агентов uniform random** (`worker_loop_mt`:528:
   `r = ctx.rnd.get(0, robot_count-1)`). Улучшение возможно только у агентов
   НЕ на лучшем op (`desires[r] != robot_desires[r][0]`) — на большой карте
   (fulfill: 10k агентов) большинство выборов заведомо бесполезны: цепочка
   remove→get_used→add на тот же op, `consider` принимает delta=0, commit no-op
   (`wrote=false`). Бюджет сгорает на пустые цепочки.
2. **Нейтральные no-op коммиты берут commit_mutex_** (`commit_chain`:485):
   даже когда все touched-слоты cur==base. Бесплатный срез.
3. **Construction всегда гоняет 4 ПОЛНЫХ priority-прохода** (`solve_mt`:708:
   cap=4; `round_progress_` = число цепочек с wrote=true — на open-картах
   feasibility-accept всегда что-то пишет → fixpoint-критерий не срабатывает,
   rounds_max=4 везде). Комментарий обещает «раунд 1 = priority-проход,
   2..k = wait-retry», но `construct_worker_loop`:550 тянет курсор по ВСЕМУ
   order каждый раунд — wait-retry НЕ реализован. Раунды 2-4 стоят O(N) каждый
   и почти не двигают score → съедают время LNS-фазы.
4. **Каскадные возможности выбрасываются**: успешная цепочка вытесняет агентов
   (их desires ухудшился) и освобождает слоты — но после release_claimed_agents
   никто целенаправленно не перезапускает цепочки от вытесненных/соседей;
   random-walk наткнётся на них с вероятностью 1/N.
5. **Время фаз не измеряется**: mt_construct/lns breakdown отсутствует в
   метриках (lns_* у PEPIBTX_LNS в MT-режиме нули — MT-LNS не sweeps).

## Идеи (ранжированы: полезность LNS-шага / стоимость)

- **I1. Regret-селектор LNS-фазы** (главная). Перед LNS-фазой master строит
  `candidates_` = {r: desires[r] != robot_desires[r][0], не skipped}; воркеры
  тянут атомарный курсор по candidates_, на исчерпании — пересборка
  (generation-counter под мьютексом); каждая K-я итерация — uniform random
  (exploration, K env). Ожидание: полезная доля итераций ↑ на порядок на
  больших картах. env `LORR_PEPIBTX_LNS_SELECTOR=1`, default-off.
- **I2. Follow-up каскад**. run_chain запоминает вытесненных агентов цепочки
  (ctx.claimed_agents минус корень); после успешного commit клад` их в
  ctx.follow_up (локальный стек); worker_loop_mt берёт из follow_up прежде
  селектора/random. Вытесненный агент = горячий кандидат (его только что
  ухудшили — рядом открылись слоты). env `LORR_PEPIBTX_LNS_FOLLOWUP=1`.
- **I3. Construction: wait-retry раунды + score-стоп.** Раунды 2+: скип агентов,
  у которых desires[r] первое действие != WAIT (реализовать обещанный
  wait-retry; десятки раз дешевле полного прохода). Плюс стоп-критерий по
  score-приросту раунда < eps (вместо wrote-fixpoint, который не срабатывает).
  Освобождённое время → LNS-фаза. env `LORR_PEPIBTX_CONSTRUCT_WAIT_RETRY=1`,
  `LORR_PEPIBTX_CONSTRUCT_SCORE_EPS=<f>` (0=off).
- **I4. No-op commit без мьютекса** (безусловно): в commit_chain перед lock
  проверить, есть ли изменённые слоты; нет → return true (wrote=false) без
  захвата. Семантика идентична, убирает мьютекс-трафик пустых цепочек.
- **I5. Метрики фаз** (вместе с пакетом): в EpibtxMtInfo добавить
  construct_time_ms / lns_time_ms / commits_noop — без них ablation слепой.
- I6 (позже). Threshold-accept/anneal в MT-LNS + best-incumbent snapshot
  (серийный LNS имеет lns_anneal_tol и best_desires; в MT нет отката).
- I7 (позже). Claim-backoff / регион-партиционирование: claim_busy ~10% — не
  главный тормоз сейчас.

## Порядок
1. Диагностический прогон (после освобождения сервера): PEPIBTX_LNS vs
   EPIBTX_LNS vs EPIBTX, fulfill-A/B 10k p4t16 — профиль mt_* и baseline.
2. Пакет: I4+I5 (безусловные) + I1+I2+I3 (default-off флаги).
3. A/B на fulfill-A/B (10k) + rand-C + регрессия малых; вердикт по finished
   vs [BENCHMARK_BASELINES.md](../../BENCHMARK_BASELINES.md).

Связано: [todo/16](../../solution/readme/todo/16_pepibtx_quality.md),
[todo/17](../../solution/readme/todo/17_lns_sweep_count.md) (серийные свипы),
память project-stats-config-out-json (MT-метрики), project_epibtx_lns_mt_state.

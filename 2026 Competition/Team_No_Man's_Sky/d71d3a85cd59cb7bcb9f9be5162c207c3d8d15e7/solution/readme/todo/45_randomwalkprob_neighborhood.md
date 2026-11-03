# 45. RandomWalkProb sized-neighborhood destroy (EPIBTX_LNS = «настоящий LNS»)

**Источник:** [MAPF-LNS reevaluation, arXiv:2407.09451](https://arxiv.org/html/2407.09451v1)
(RandomWalkProb — ЛУЧШАЯ rule-based destroy, бьёт ML; rule-based выигрывает 83% случаев),
база [MAPF-LNS Li 2021]. Neighborhood-size даёт ~50% разницы в final delay → размер = рычаг.

**Контекст:** literature-ресёрч 2026-07-08. Single-thread **EPIBTX_LNS сейчас = одиночные
re-place свипы** (`solve()` loop: for r in order → try_build(r) + cluster_destroy на WAIT) — это
НЕ «large neighborhood», а iterated local search. Сделать настоящий sized-neighborhood destroy.

## Идея

**RandomWalk (Li 2021):** seed = агент с высоким delay; от случайного timestep его пути идти к
вершинам с более коротким маршрутом; собирать в neighborhood агентов, вызывающих коллизии вдоль
пути. **RandomWalkProb (лучшая):** (1) убрать tracking-set (разрешить повторно брать delayed),
(2) seed выбирать **вероятностно по delay:** `Pr(a_i) = delay(p_i) / Σ_j delay(p_j)`.

Адаптация на короткий горизонт EPIBTX_LNS:
- seed: вероятностно по gap/delay-прокси (op-gap `smart_dist[desired]−smart_dist[best]`, или
  delay_accum из AWM на lifelong — задача 42);
- neighborhood: собрать N агентов-блокеров вдоль op-пути seed'а (owners его op-ресурсов +
  их блокеры, механика `collect_blockers_shared`);
- снять все N, repair совместно (multi-order, как `run_set_chain`);
- размер N — фикс {4,8,16} для старта, потом adaptive ([задача 46](46_thompson_bandit_selection.md)).

## Fit / риск (честно)

- Короткий горизонт: «walk вдоль пути» ≈ блокеры op. В MT это оператор `stuck` — на снапшот-стенде
  был МЁРТВ (wrote≈0, разбор в baseline-note). НО: (а) стенд ≠ lifelong (юзер сказал забить на
  стенд), (б) single-thread EPIBTX_LNS этого оператора НЕ имеет вовсе, (в) prob-weighted seed без
  tracking-set — новизна vs фикс-stuck. Средний EV, честно флагаю риск.
- **Размер N — реальный рычаг** по reevaluation (~50% разница). Наш свип set_cap на стенде был
  neutral/negative, но (а) на MT-стенде, (б) фикс vs adaptive.

## Тестовый путь

EPIBTX_LNS::solve() — single-thread. fulfill lifelong юзает MT (PEPIBTX_LNS2, threads=16). Значит:
либо гнать fulfill с `threads=1` (медленнее, но чистый EPIBTX_LNS-путь), либо зеркалить destroy в
MT `worker_loop_alns` (больше кода — но там ALNS-операторы уже есть, добавить RandomWalkProb-seed
оператор дёшево). **Практично: добавить как ALNS-оператор `kAlnsRandWalk` в MT** (prob-delay-seed +
blocker-collect), т.к. fulfill = MT.

## План

1. Реализовать RandomWalkProb-seed (prob∝gap) как destroy под флагом default-off — сперва в
   EPIBTX_LNS::solve() (проще), затем оценить перенос в MT.
2. Lifelong A/B fulfill-A/B (+ dense). Свип N {4,8,16}. Порог: плюс вне шума.
3. Негатив → «Выводы» (подтверждает ли stuck-мёртвость на lifelong).

**Приоритет: P2** — «сделать EPIBTX_LNS настоящим LNS»; риск короткого горизонта (stuck-мёртв в MT).

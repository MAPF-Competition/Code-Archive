# Iter2 results — spatial-cluster destroy in EPIBTX_LNS (planning-15)

Ветка `planning-15/lns-cluster-destroy`. Дата: 2026-06-29. От main (без tick-кода).

## Идея
Новый multi-agent destroy-оператор `LORR_LNS_CLUSTER_DESTROY` (default-off →
флагман байт-в-байт). Когда single-agent `try_build(r)` оставил r в WAIT
(desires[r]==0), снимаем r + до K-1 ближайших агентов (Chebyshev radius R) и
жадно переразмещаем кластер с чистого листа (агенты занимают освобождённые клетки
друг друга), принимаем только если cur_score не ухудшился, иначе откат. Текущий
LNS имел ТОЛЬКО single-agent destroy — это единственная неисчерпанная LNS-ось
(iter2 ideas synthesis). Params: K=3, radius=2, cap N/8 попыток/свип.

## A/B run #1 (within-run, dense, d3, 10k, p64×t1, SYNC_STEP, --env-sweep LORR_LNS_CLUSTER_DESTROY=0,1)

| group  | cluster=0 (флагман) | cluster=1 | delta |
|--------|--------------------:|----------:|------:|
| simple |               1,150 |     1,145 | −0.43% |
| tunnel |               5,117 |     5,254 | **+2.68%** |
| maze   |              12,918 |    12,625 | −2.27% |
| room   |              18,348 |    18,649 | +1.64% |
| rand   |              70,515 |    71,494 | +1.39% |
| **Σ**  |         **108,048** | **109,167** | **+1.04%** |

## Вердикт run #1
**Первый НЕ-негативный результат.** +1.04% total — в пределах single-run шума
(порог ~2.5%), НО позитивен на 3/5 групп (tunnel +2.68% вне шума, room +1.64%,
rand +1.39%). maze −2.27% в пределах maze-дисперсии (±7-14%). Важно: cluster-destroy
**не регрессит rand** несмотря на O(N²)-gather (бюджет капает стоимость; rand даже
+1.39% от лишнего exploration). Это противоположно tick (который губил rand).

Требуется 2-й прогон (правило: среднее 2 прогонов, не 3-run median). Run #2 идёт.
Если 2-run среднее устойчиво +~1% — модест-плюс (кандидат на тюнинг K/radius для
усиления). Цель EPIBTX3_LNS > EPIBTX_LNS формально достигается (+1%), но нужно
подтвердить вне шума.

## A/B run #2 + 2-run среднее
Run#2 (same config): cluster=0 109115 → cluster=1 109483 = **+0.34%** total
(tunnel +2.25%, rand +0.63%, simple +0.43%, maze −0.47%, room −0.74%).

**2-run среднее: +0.69% total.** Сигнал по группам (оба прогона):
- **tunnel: +2.68% / +2.25% → ≈+2.5% (устойчиво вне шума!)** — bottleneck, где
  multi-agent relaxation реально помогает.
- rand: +1.39% / +0.63% → ≈+1% (устойчиво позитив).
- maze: −2.27% / −0.47% → ≈−1.4% (в дисперсии maze ±7-14%; greedy-repair без
  push-chain слабее на тесном maze).
- simple/room: знак скачет → шум ≈0.

**Вердикт:** cluster-destroy — РЕАЛЬНЫЙ модест-позитив (знак консистентен оба прогона,
tunnel вне шума), но total +0.69% НИЖЕ порога уверенности 2.5%. Формально EPIBTX3_LNS
(=EPIBTX_LNS+cluster) > EPIBTX_LNS, но скромно. НЕ регрессит rand (в отличие от tick).
Следующее: тюнинг K/radius/cap для усиления (особенно вернуть maze); push-chain repair
для maze. Цель — поднять total выше шума.

## K-sweep (K=2,5 vs baseline) + КЛЮЧЕВОЙ вывод о шуме
Один прогон, within-run: baseline(cluster=0) прогнался ДВАЖДЫ (с K=2 и K=5 суффиксами,
оба = чистый флагман). **Два идентичных baseline разошлись на 1.44%** (110483 vs 108910)!
→ **noise floor на dense ~1.5% ДАЖЕ within-run** (async-недетерминизм каждой ячейки,
budget-bound solve; см. project_sim_nondeterministic). base_avg=109696:
- K2 (cluster, K=2): 109594 = **−0.09%** vs base_avg
- K5 (cluster, K=5): 109627 = **−0.06%** vs base_avg

## ИТОГОВЫЙ ВЕРДИКТ cluster-destroy: WITHIN-NOISE на total
K3 +0.69% (2-run) был на ВЕРХНЕМ крае шума; K2/K5 дают ~0. Все дельты (−0.09%..+1.04%)
лежат внутри ~1.5% noise floor → **cluster-destroy НЕ бьёт флагман на dense total вне
шума.** tunnel консистентно позитивен (4/4 замера: +1.1%..+2.68%) — multi-agent
relaxation реально помогает bottleneck'у, но tunnel = ~5k/110k, на total не сдвигает
(rand-доминирован, а rand near-ceiling у LNS). maze шумит (±). Код корректен, default-off,
безопасен (флагман байт-в-байт) — оставляем как опцию.

**Урок (важно):** на dense noise floor ~1.5% within-run → для уверенного вывода нужен
левер >2% (а лучше с усреднением). Флагман EPIBTX_LNS near-optimal на open-dense;
LNS-diversification (cluster) даёт только within-noise на total. Оси L1/L3/L4
исчерпаны/within-noise (iter2 synthesis). Цель EPIBTX3_LNS > EPIBTX_LNS вне шума на
total — НЕ достигнута cluster-destroy.

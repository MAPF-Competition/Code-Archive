# 46. Thompson-бандит выбора destroy-эвристики × размера neighborhood (BALANCE)

**Источник:** [BALANCE / Bandit-based Adaptive LNS, AAAI 2024, arXiv:2312.16767](https://arxiv.org/abs/2312.16767)
(+50% vs SOTA anytime-MAPF в large-scale; Thompson лучше прочих бандитов).
Reevaluation 2407.09451: neighborhood-size даёт ~50% разницы → adaptive size = сильный рычаг.

**Контекст:** literature-ресёрч 2026-07-08. У нас в MT (`PEPIBTX_LNS2`) уже адаптивный выбор
оператора — **delta/time roulette + eps-greedy + warmup** (`pick_alns_operator`). BALANCE делает
это Thompson-ом на ДВУХ уровнях: {эвристика} × {размер N}.

## Идея

**Би-уровневый Thompson:** первый бандит выбирает destroy-оператор, второй — размер N∈{2,4,8,16,32}.
Reward = улучшение score на итерацию (или Bernoulli «wrote & improved»). Thompson Beta(α,β):
α++ при улучшении, β++ иначе; sample θ~Beta, брать argmax.

Замена/дополнение `pick_alns_operator` (роулетка → Thompson) + новая ось размера (сейчас
`alns_set_cap` фиксирован=6; `LORR_PEPIBTX_ALNS_SET_CAP` уже env-тюним).

## Fit / риск (честно)

- **Selection стенд-невидим на 50ms** (baseline-note: длинный solve сходится → все селекторы равны);
  виден только на НИЗКОМ per-boundary бюджете (lifelong-регим). Т.е. эффект надо мерить lifelong,
  не на стенде @50ms.
- **warmup-свип (2026-07-08) = НЕГАТИВ на rand** (warmup 4 vs 32: rand goal_arrival −5%; меньше
  exploration → roulette на шумной оценке выбирает хуже). Thompson другой (explore∝неопределённость,
  не фикс-warmup) — но урок: exploration на rand ЦЕННА, не резать вслепую.
- Наш roulette уже близок к Thompson по духу (адаптивные веса). Дельта Thompson vs roulette может
  быть мала → EV средний. **Adaptive SIZE** — более свежая ось (у нас размер фиксирован).

## План

1. Начать с **adaptive neighborhood size** (бандит только по N, оператор оставить roulette) —
   свежее и по reevaluation сильнее. Флаг default-off.
2. Lifelong A/B fulfill-A/B (+ dense) — на РЕАЛЬНОМ per-boundary бюджете (где selection виден).
3. Если плюс → добавить Thompson по оператору (полный BALANCE bi-level).

**Приоритет: P2** — после 43/45; adaptive-size — главная свежая часть, selection-замена рискует
повторить «roulette уже норм» / warmup-негатив.

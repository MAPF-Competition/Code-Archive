# Zero-code бенчи: снятие рисков + решающие данные (первый заход на сервер)

**Приоритет P0-P1: кода не требуют, а результаты гейтят целые направления.**
Источник идей — [`loop_ideas/idea_campaign_2026-07-02/drafts/`](../../../loop_ideas/idea_campaign_2026-07-02/drafts/)
(номера идей ниже — оттуда).

| # | Бенч | Зачем | Команда-эскиз |
|---|---|---|---|
| 1 | **LNS-12: валидация ST-construct на orz/iron/bos** | `st_construct=true` шипнут 2026-07-02 с fulfill+dense данными ТОЛЬКО — **риск сабмита** (orz budget-starved, iron MT-crash история) | PEPIBTX_LNS, `--env-sweep LORR_PEPIBTX_ST_CONSTRUCT=0,1`; orz 10k p1×t16, iron 10k p4×t16, bos 10k |
| 2 | **LNS-01: PEPIBTX(ST) vs PEPIBTX_LNS(ST) vs EPIBTX_LNS** | изолировать ценность MT-LNS-фазы (noop 0.998): если Δ в шуме — флагман-кандидат = PEPIBTX(ST), 16 ядер бесплатно; гейтит ВСЮ ставку LNS-плато на fulfill | `--planners PEPIBTX,PEPIBTX_LNS,EPIBTX_LNS`, fulfill-A/B 10k p4×t16 + dense p64×t1 |
| 3 | **CORE-19: B1/B2 lifelong** | `LORR_EPIBTX_LNS_RAND_REVISIT=6:14,8:12` / `LORR_EPIBTX_LNS_PRUNE_PROB=0.05,0.15` — реализованы, снапшот-нейтральны, lifelong не мерены | dense 10k p64×t1, по одному прогону |
| 4 | **LNS-21: config-anneal на rand** | `lns_anneal_tol` {1,2,4,10} + random_only=true уже в конфиге, на rand никогда не гнали; uniform-power доказал acceptance-плато rand | rand-A/B/C/D 10k p64×t1 |
| 5 | **GUIDANCE-14: intersection PriorityField свип** | поле есть (planning-27 +12.8% на ×10), множитель {3,10,30} не свипнут | fulfill-A/B 10k p4×t16 `--priority-fields PROGRAM` + env-множитель |
| 6 | **Стата LNS2 на fulfill** | свежие noop/commit-rate как baseline для пакета 29 | `LORR_PEPIBTX_LNS2_STATS=1`, fulfill-A, 1 прогон |

Каждый результат — baselines-файл компонента + results.md; негатив = закрытие оси PR-ом.

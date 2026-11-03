# 44. Regret-learning tiebreak + regret-порядок LNS-repair

**Источники:** [PIBT preference (regret), arXiv:2505.12623](https://arxiv.org/html/2505.12623v1)
(Algorithm 3); [MAPF-LNS reevaluation, arXiv:2407.09451](https://arxiv.org/html/2407.09451v1)
(«opportunity»: ML/regret-порядок replan'а как в Priority-based Search).

**Контекст:** literature-ресёрч 2026-07-08. Сиблинг [задачи 43](43_hindrance_tiebreak.md)
(hindrance) — regret по статье слабее hindrance, но стабилен; берём ПОСЛЕ 43.

## Идея — две ветки

**A. Regret-learning tiebreak (Algorithm 3 статьи):**
- Прогнать build `m=3` раза; во время каждого прогона копить per-(agent,op) regret через
  backtracking (regret = насколько выбранный op хуже лучшего доступного:
  `dist(v,g_i) − min_u dist(u,g_i)`); обновлять таблицу `R[i,v] ← (1−w)·R[i,v] + w·regret`, `w=0.9`.
- Финальный проход рулить `⟨dist, regret, ε⟩`.
- Overhead: `m×` стоимость build. **Риск: fulfill budget-starved** (задача 04/29) → m× постройки
  может украсть бюджет у LNS (ср. multi-conflict −42.8% на fulfill-A). Гейтить или дешевле.

**B. Regret-порядок re-insert в LNS-repair (дешевле, отдельно):**
- В совместном repair (destroy N агентов → вставка) вместо random/фикс-порядка вставлять
  **max-regret первым** (агент с наибольшим gap между лучшим и вторым op). Классика PBS/LNS.
- Хук: `run_set_chain` (pepibtx_lns2.cpp) сейчас пробует V СЛУЧАЙНЫХ порядков (`build_set_variant`
  + shuffle). Добавить regret-order как один из вариантов / замена shuffle. Single EPIBTX_LNS —
  порядок в sweep-цикле (`order`, сейчас shuffle).

## Fit / риск

- Ветка A дублирует наш **multi-pass** (solve_passes=4 уже прогоняет build несколько раз — задача 06);
  regret-learning = осмысленный multi-pass. Проверить, не даёт ли уже multi-pass похожий эффект.
- Ветка B дешевле и ортогональна; reevaluation прямо называет replan-порядок «opportunity».
- Прошлое: `LORR_LNS_RAND_OP_ORDER` (рандом порядка ops) = вред (−2.3%, experiments.md iter6/11).
  Regret-порядок — ДЕТЕРМИНИРОВАННЫЙ по regret, не рандом — другой знак ожидается.

## План

1. Начать с ветки **B** (regret-order repair, дёшево, default-off).
2. Lifelong A/B fulfill-A/B + dense. Если плюс → ветка A (regret-learning) поверх.
3. Порог: плюс вне шума. Негатив → «Выводы» (сравнить с RAND_OP_ORDER-негативом).

**Приоритет: P2** — после 43; ветка B — низкая цена, ветка A рискует бюджетом на fulfill.

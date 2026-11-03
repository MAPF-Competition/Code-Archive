# TrafficFlow fulfill — итерация 3: congestion-presence λ-свип {1,2,4}, threads=1

**Дата:** 2026-07-13. Стенд: no-delay, p2×t16, EPIBTX(3) SYNC_STEP, v2-GG, 10k, DHM-off.
Baseline (без TF): fulfill-A=8763, C-D2H=42185.

## Результаты (numTaskFinished)
| congestion λ | fulfill-A (8763) | C-D2H (42185) |
|---|---|---|
| 1 | 7878 (−10.1%) | 41099 (−2.6%) |
| 2 | 10747 (+22.7%) | 35188 (−16.6%) |
| 4 | **11887 (+35.7%)** | 27173 (−35.6%) |

Сравнение threads: fulfill-A λ2 threads4 (iter2)=12019 > threads1 (iter3)=10747 → **fulfill-A
любит threads=4** (budget 5000 есть CPU на presence-потоки, свежее поле). C-D2H λ2 threads1
(35188) > threads4 (33034) → C-D2H тесный budget=3000, меньше overhead лучше.

## Выводы
- **fulfill-A: congestion-presence монотонно РАСТЁТ с λ** (+36% при λ=4; +37% λ2·threads4).
  Рычаг реальный, большой, воспроизведён (2 прогона: iter2 12019, iter3 11887 ≈ +36-37%).
- **C-D2H: монотонно ПАДАЕТ** — congestion-presence НЕ рычаг (оптимум = λ0 = baseline).
  Overhead (threads) был вторичным; сам congestion-эффект вреден на distance-based.
- **Знак = task-distribution**: uniform (fulfill-A) → реальные динамические заторы, density-обход
  помогает; distance-based (C-D2H) → GG-flow оптимален, обход ломает.

## Следующее
- iter4: оптимум λ fulfill-A {4,6,8} threads=4 (пик может быть >λ4).
- ⚠ ОБЯЗАТЕЛЬНО валидировать под REAL delay + flagship PEPIBTX_LNS STEP (no-delay EPIBTX3 завышает;
  задача 51/54 уроки). Только тогда — submit-кандидат.
- C-D2H: congestion-presence оставить off (гейт по task-dist — открытый вопрос, feedback_no_hybrid).

## iter4 — оптимум λ на fulfill-A (threads=4): пик λ=2 = +37%
| λ | fulfill-A | vs 8763 |
|---|---|---|
| 2 | **12019** | **+37.1%** (пик) |
| 4 | 11410 | +30.2% |
| 6 | 8654 | −1.2% |
| 8 | 6219 | −29.0% |
Перевёрнутая-U: пик λ=2, плато λ2-4, обрыв λ≥6 (пере-объезд ломает поток). **Финал no-delay:
congestion-presence λ=2 threads=4 → fulfill-A +37% (12019).** Следующее: валидация REAL delay +
flagship PEPIBTX_LNS STEP.

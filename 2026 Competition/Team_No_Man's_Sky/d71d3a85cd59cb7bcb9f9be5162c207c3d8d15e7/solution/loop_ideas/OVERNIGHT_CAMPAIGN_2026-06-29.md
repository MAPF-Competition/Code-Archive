# Overnight planner-internal кампания (2026-06-29) — СВОДКА

Цель (юзер): улучшить dense-throughput флагмана EPIBTX_LNS, только планер, finished-метрика, вне шума.

## ✅ WIN (1) — submit-кандидат
**uniform-RO** (`LORR_EPIBTX_OBJ_UNIFORM_POWER=1` + `LORR_EPIBTX_OBJ_UNIFORM_POWER_RANDOM_ONLY=1`),
PR #15 [Submit], planning-16. Уплощает robot_power до 1 на RANDOM → лечит objective sacrificial-lock
→ **eval rand-A +6.3% робастно (4/4 прогона)**, dense-total +3.74% 4-run avg (шумит из-за rand-C
900ms-клона). default-off → флагман байт-в-байт; non-RANDOM карты by-construction нетронуты.
EPIBTX base (greedy) НЕ выигрывает (нет consider()-реоптимизации) → выигрыш только на LNS.

## ❌ НЕГАТИВЫ (7) — что вычеркнуто
| # PR | ветка | идея | результат |
|---|---|---|---|
| #13 | planning-14 | tick-резервация + param-wait | dead (comprehensively) |
| #14 | planning-15 | cluster-destroy (spatial) | within-noise |
| #16 | planning-17 | anneal-tol RANDOM-only (поверх uniform-RO) | best total +0.08% (search-ось мертва) |
| #17 | planning-18 | stuck-flatten (поднять вес жертвы) | within-noise (таргетит не ту сторону) |
| #18 | planning-19 | force-rotate threshold (tight maps) | 2-run −0.03/−0.05%, вред maze/room |
| #19 | planning-20 | obj_follow convoy ROOM | within-noise (см. калибровку шума) |
| #20 | planning-21 | near-goal-deprio (снизить вес блокера) | eval −0.76% (пересакрифайс) |

## 🔬 Ключевые находки (для будущих агентов)
1. **rand objective-ось ЗАКРЫТА: uniform (вес=1) = ОПТИМУМ.** Отклонение веса блокера в ЛЮБУЮ
   сторону хуже (deprio блокера −0.76%, подъём жертвы нейтрал). Search-ось мертва (anneal не
   находит лучший бассейн — best-incumbent restore капит на strict-оптимуме).
2. **⚠️ КАЛИБРОВКА ШУМА:** мелкие single-scenario карты (room-A/maze-A ~450-1570 задач) =
   **±5-6% async-шум** (НЕ ±2.5%); rand-A/C (~18-30k задач) ~0.1-0.4%. Доказано byte-identical
   контролем (maze-A на ИДЕНТИЧНОМ коде разошёлся +5.73%). → **2-run согласие на room/maze НЕ
   достаточно**; детектируемы только леверы >6% на мелких / любые на rand. Объясняет, почему
   uniform-RO (rand, 0.3% floor) детектировался, а room/maze-леверы — принципиально нет.
3. **force-rotate:** WAIT_RETRY (shipped) уже дренит WAIT-пул → force-rotate ловит лишь шум,
   churn'ит корректно-ждущих агентов на tight-картах.

## ВЕРДИКТ: dense planner-internal ИСЧЕРПАН (реальный блок)
Флагман near-optimal на dense. ЕДИНСТВЕННЫЙ детектируемый+эксплуатируемый рычаг — rand
objective-flatten (captured, uniform-RO). Всё остальное: rand закрыт (objective optimum + search
dead), tight maps undetectable (шум >5% топит sub-6% леверы) ИЛИ near-optimal, greedy-base требует
structural (tick-style мёртв). 3 ideas-раунда (ultracode) сошлись на этом.

## Рекомендация (для юзера)
dense-цель достигнута насколько возможно (1 детектируемый win). Дальнейший planner-internal
throughput-headroom — на КРУПНЫХ eval-картах (orz/iron/fulfill: большой объём → детектируемо,
известный headroom), но это вне «dense»-scope. Нужно явное добро на pivot к крупным картам
(память: scenarios не расширять без спроса). Память: [[project_dense_noise_floor_flagship_ceiling]].

# Force-rotate threshold tuning (tight maps) — НЕГАТИВ (planning-19, 2026-06-29)

Гипотеза (winner ideas-раунда tight_dense): `compute_deadlock_force_rotate` (deadlock_force_rotate.hpp)
вызывается из EPIBTX::solve (epibtx_solve.cpp:297, наследуется EPIBTX_LNS) с захардкоженным
`per_agent_threshold=100` — агент ждёт 100 тиков до впрыска symmetry-break ROTATE, и один агент/тик.
Снижение порога должно ломать corridor-deadlock'и раньше на tight-картах (tunnel/maze/room).

Флаг `LORR_EPIBTX_FORCE_ROTATE_PER_AGENT_THR` (0 → lib-дефолт 100, байт-в-байт) +
`_TIGHT_ONLY` (эффект только MAZE/ROOM/TUNNEL). Phase 1 = только порог (функция уже принимает
per_agent_threshold параметром → передан config-gated, БЕЗ новой функции; др. вызыватели не тронуты).
Verified по коду: вызов безусловный в флагман-пути; override переживает LNS-свипы (get_actions
1633-1649); collision-safe (post-rotation valid-F check). Header-коммент врал (не указал EPIBTX).

## A/B (tunnel + maze-A/B + room-A/B, p64×t1 10k SYNC_STEP, thr∈{0,20,50}, 2 ПРОГОНА)
Δ% vs thr0, консистентность знака между прогонами = реальный сигнал:

| группа | thr20 run1/run2/avg | thr50 run1/run2/avg | вердикт |
|---|---|---|---|
| **ALL (комбинир.)** | — / — / **−0.03%** | — / — / **−0.05%** | **мёртвый ноль** |
| tunnel | −0.44 / +1.84 / +0.70 | +1.43 / −0.89 / +0.27 | FLIP = шум |
| maze | +1.61 / −1.06 / +0.25 | −1.39 / −1.70 / **−1.55** | thr50 консистентный ВРЕД |
| room | −1.49 / −2.22 / **−1.85** | +0.47 / −0.21 / +0.13 | thr20 консистентный ВРЕД |

Densest-tunnel per-cell (thr50, run1/run2): tunnel-20 +3.2/−6.5 FLIP, tunnel-22 −8.4/+4.0 FLIP,
tunnel-24 +8.3/+0.3 (run1 gain НЕ реплицировался), tunnel-26 +4.5/+4.5 (но 134→140 = +6 tasks, абс. шум).

## Вердикт: НЕГАТИВ (within-noise + консистентный вред на tight-картах)
2-run combined avg = −0.03/−0.05% (дохлый ноль). «Densest-tunnel +8%» из run1 оказался шумом
(не реплицировался). Консистентны только НЕГАТИВы: maze thr50 −1.55%, room thr20 −1.85%.

## Корень (механистический)
Force-rotate **churn'ит корректно-ждущих агентов** на tight-картах (агент, правильно уступающий
в коридоре, насильно повёрнут → ломает координацию). Главное: **WAIT_RETRY (shipped ON, push_mode=2)
уже дренит WAIT-пул** (fulfill stuck→0.0, tunnel +77% при шипе) — `consec_wait` сбрасывается, когда
WAIT_RETRY даёт non-WAIT op → force-rotate видит только шумовой остаток, который не может расколоть.
Снижение порога просто чаще трогает корректно-ждущих → нетто вред/ноль. Phase 2 (column-flush,
max>1/тик) форсировал бы БОЛЬШЕ агентов → больше disruption → не запускал (заведомо хуже).

## Урок (вычёркиваем) — DENSE PLANNER-INTERNAL ИСЧЕРПАН
Force-rotate был ЕДИНСТВЕННЫМ оставшимся code-confirmed-неэкспонированным рычагом в hot tight-path
(вердикт синтезатора). Он негативен → **dense planner-internal пространство исчерпано:**
- rand: captured (full-uniform-RO); objective-selective + search негатив (compound_uniform).
- tight (tunnel/maze/room): force-rotate негатив; f_edge/depth/multi_conflict/EPIBTX2 мертвы (synthesis dead-list).
- остаток (obj_follow/obj_arrive/congestion/best-of-K) — within-noise bets в near-saturated objective-семье.
Флаг default-off на planning-19 (не мёржится; экспонирование хардкода = чистый knob, оставлен).

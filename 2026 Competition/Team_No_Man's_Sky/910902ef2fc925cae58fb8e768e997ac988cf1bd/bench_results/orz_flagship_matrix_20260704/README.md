# orz 2×2: {PEPIBTX_LNS, EPIBTX} × {STEP, SYNC_STEP} @10k — валидация снятия orz-override + диагностика (2026-07-04)

```bash
PULL_JSON=0 ./scripts/run_remote.sh --scenario orz --planners PEPIBTX_LNS EPIBTX \
    --env-sweep LORR_PLANNER_MODE=STEP,SYNC_STEP --parallel 2 --threads 16 --build-jobs 64
```
orz 4000 агентов, 10k тиков, budget 3000ms, реальный delay, DHM off по map-гейтам (GAME).

| planner \ mode | STEP | SYNC_STEP |
|---|---:|---:|
| PEPIBTX_LNS (флагман после снятия override) | **5681** ← прод | 6161 |
| EPIBTX | 6140 | **6303** ← старый override-конфиг |

Вердикты:
1. **Снятие orz-override = −9.9% локально** (5681 vs 6303). Обе оси против флагмана:
   LNS<plain (−7.5% в STEP), STEP<SYNC (−7.8% у LNS). Старый чемпион EPIBTX+SYNC
   подтверждён лучшим (6303 ≈ 6264 из #52-валидации ✓ консистентно).
2. Диагностика флагманской ячейки (json в logs/out/): ПРОГРЕССИРУЮЩИЙ КОЛЛАПС —
   finished/window 51→11 (×4.5); build_rejected 102→5168 (×50); planned_wait 218→1063;
   agents_waiting 330→1174; chain_depth 28→47 (max 96); mt.iterations 353k→40k (×9);
   mt.construct 28→117ms; solve 268→356ms — ВЫЛЕЗАЕТ за boundary-окно 295ms (p95 378).
   При этом предикт точный (pos_miss 1.8%) и delays лёгкие (1.2%) — проблема не
   свежесть, а координационное удушение в коридорах + удорожание поиска.
3. РЕКОМЕНДАЦИЯ: вернуть orz-override (EPIBTX + SYNC_STEP [+ disable_congestion как
   страховка]) — см. commit e0322803 (там же git-история удалённого case ORZ).

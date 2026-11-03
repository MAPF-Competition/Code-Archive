# TrafficFlow presence-congestion — cross-map (dense / orz / bos / iron)

Продолжение fulfill-A field-свипа ([results.md](results.md)). Вопрос юзера (2026-07-14):
**даёт ли presence-congestion выигрыш на ДРУГИХ картах** (на fulfill уже +4%, на maze-A/B уже
+5/+19% — включено во флагмане). Проверяем карты, где congestion ещё НЕ применён.

Ветка `planning-49/tflow-field-sweep @ 1532d0b4` (тот же код, что fulfill-свип A-E).

## Текущий статус congestion во флагмане (verified по config.hpp test_config_override)

| Карта | congestion | planner_mode override | прочее |
|---|---|---|---|
| maze-A / maze-B | ✅ λ=1 (+5% / +19%) | SYNC_STEP | active_frac 0.8/0.9 |
| fulfill-A | ✅ λ=4 (+4%) | (флагман STEP) | throttle 0.5 |
| fulfill-B | ❌ (юзер: не трогать) | — | throttle 0.8 |
| rand | ❌ («там вредит») | — | d4+priority knobs |
| **orz** | ❌ off | SYNC_STEP | throttle 0.4 + spread 48 |
| **bos** | ❌ off | (флагман STEP) | throttle 0.85 |
| **iron** | ❌ off | (флагман STEP) | throttle 0.5 |
| dense generic (simple/tunnel/maze-N/room) | ❌ off | maze/room=SYNC_STEP | — |

## Методология cross-map A/B

- **НЕ форсим планер/mode** — берём флагман каждой карты (planner PEPIBTX_LNS из kDefaults +
  per-map override mode/throttle). Это реалистичный вопрос «даёт ли выигрыш флагману».
- **baseline**: флагман как есть, БЕЗ tflow env (congestion off на этих картах).
- **treatment**: + `LORR_EPIBTX_TFLOW_PRESENCE=1 LORR_EPIBTX_TFLOW_FOLLOW=1
  LORR_EPIBTX_TFLOW_CONGESTION_PENALTY_LAMBDA=λ` (явно presence+follow — env congestion в
  одиночку = no-op без них; verified fulfill-свип подводные камни 1-2).
- guidance **ENABLE** (программный GG; НЕ warehouse-file — карты не warehouse).
- **dump OFF** (нужны числа выигрыша, не viewer → быстрее, меньше диска/pull).
- Threading: dense **p16×t1**, orz/bos/iron **p1×t30 серийно** (RAM/OOM-риск).
- λ: пробуем **1 и 4** (maze-оптимум λ1, fulfill-оптимум λ4).
- ⚠ Абсолюты сравниваем ВНУТРИ карты (baseline vs treatment), не между картами.
- ⚠ Риски: bos eval-краш 139 = disconnected карта (память); iron OOM (HM ~69GiB) — p1×t30.

## Результаты (заполняется ПО ХОДУ)

| Карта | планер/mode | baseline (no tflow) | treatment λ1 | treatment λ4 | лучший Δ | вердикт |
|---|---|---|---|---|---|---|
| dense Σ50 | flagship/mix | 123731 | 95688 (−22.7%) | 64169 (−48.1%) | — | ❌ Σ вредит (утянут rand) |
| dense: **maze** | SYNC_STEP | 13815 | **14325 (+3.7%)** | 13055 (−5.5%) | **λ1 +3.7%** | ✅ помогает (как override maze-A/B) |
| dense: room | SYNC_STEP | 19849 | 20150 (+1.5%) | 19519 (−1.7%) | λ1 +1.5% | ~маргинал (в шуме) |
| dense: rand | STEP d4 | 82134 | 55081 (−32.9%) | 28427 (−65.4%) | — | ❌ катастрофа (узкие) |
| dense: simple | flagship | 1434 | 1247 (−13%) | 823 (−42.6%) | — | ❌ вредит |
| dense: tunnel | flagship | 6499 | 4885 (−24.8%) | 2345 (−63.9%) | — | ❌ вредит (узкие проходы) |
| **orz** | SYNC_STEP+throttle | 8520 | 7278 (−14.6%) | 4277 (−49.8%) | — | ❌ вредит (throttle-managed) |
| **bos** | STEP+throttle | 15938/16225 (avg 16082) | 16362/16418 (avg 16390) | 16332 | **+1.9% вне шума** | ✅ ПОДТВЕРЖДЁН (2-run) |
| **iron** | STEP+throttle | 22009 | 15352 (−30.2%) | 10599 (−51.8%) | — | ❌ катастрофа (плотная) |

## Лог прогонов cross-map

### dense (2026-07-15): baseline + treatment presence-congestion λ1,4 [p16×t1, dump-off, PULL_JSON=0]
- baseline Σ50=123731; treatment λ1 Σ=95688 (−22.7%), λ4 Σ=64169 (−48.1%). CSV в bench_results.
- **Помогает ТОЛЬКО maze (λ1 +3.7%)** — там congestion уже во флагмане (maze-A/B override λ1).
  room λ1 +1.5% (в шуме). rand/tunnel/simple — катастрофа (−13…−65%). λ4 всюду хуже λ1.
- **Вывод:** presence-congestion НЕ обобщается на малые карты. Причина по данным: congestion
  штрафует узкие необходимые маршруты (rand/tunnel/simple — плотные, безальтернативные) →
  блокирует. maze имеет обходные пути → congestion разгружает, помогает. Согласуется с
  комментарием override («dev maze-N и rand НЕ трогаем — там вредит»).

### orz / bos / iron (2026-07-15): baseline + treatment λ1,4 [p1×t30 serial, dump-off, PULL_JSON=0]
- **orz** 8520 → λ1 7278 (−14.6%) / λ4 4277 (−49.8%). ❌ вредит (throttle+spread managed).
- **bos** 15938 → λ1 16362 (**+2.7%**) / λ4 16332 (+2.5%). ✅ ПОМОГАЕТ — новый кандидат.
- **iron** 22009 → λ1 15352 (−30.2%) / λ4 10599 (−51.8%). ❌ катастрофа (плотная harvest).
- ⚠ treatment при t30 = bg tflow +30 потоков → CPU-переподписка vs baseline (30 потоков). Т.е.
  bos +2.7% ДЕСПАЙТ переподписки (на eval 16c×2HT bg=16 → меньше переподписки → эффект ≥).

### room-A λ-refine (2026-07-15): полная кривая [vs baseline-avg 1662]
- λ1 +7.2% / **λ2 +9.8% (ПИК)** / λ3 1808 (+8.8%) / λ4 1614 (−2.9%, обвал). Плато λ1-λ3, острый пик λ2.
- Оптимум room-A = **λ2**. λ4 переусиливает (как везде). Внедрять λ2.

### room-A replicate (2026-07-15): подтверждение [2-run]
- baseline: 1644/1681 → avg 1662. λ1: 1707/1857 → avg 1782 (+7.2%). λ2: 1813/1837 → avg 1825 (+9.8%).
- **min(λ2)=1813 > max(baseline)=1681** → диапазоны не пересекаются → room-A λ2 **+9.8% вне шума**.
- room-A — САМЫЙ сильный новый кандидат (сильнее bos). room-B (той же группы) вредит → внедрять
  ТОЛЬКО room-A (per-scenario override, как maze-A vs maze-B раздельно).

## 🏁 ИТОГ cross-map: где presence-congestion даёт выигрыш

| Карта | Δ (λ1) | статус |
|---|---|---|
| maze-A/B | +3.7% (dev maze +3.7%) | ✅ уже во флагмане (override λ1) |
| fulfill-A | +4% (Тест A) | ✅ уже во флагмане (override λ4) |
| **room-A** | **+9.8%** (λ2, 2-run, вне шума) | 🎯🎯 СИЛЬНЕЙШИЙ новый кандидат (нужен eval) |
| **bos** | **+1.9-2.3%** (2-run, вне шума) | 🎯 НОВЫЙ кандидат ПОДТВЕРЖДЁН (нужен eval) |
| room-B | −19% (λ2) | ❌ вредит (той же группы, что room-A!) |
| room (dense generic) | +1.5% | ~в шуме |
| orz | −14.6% | ❌ вредит |
| iron | −30% | ❌ вредит |
| rand / simple / tunnel | −13…−65% | ❌ вредит (узкие/плотные) |

- **Паттерн:** congestion помогает на картах с ОБХОДНЫМИ путями (maze, warehouse/fulfill, bos —
  умеренный throttle 0.85, STEP), вредит на плотных/узких безальтернативных (rand/tunnel/simple/
  iron) и на агрессивно-throttled game (orz 0.4+spread — congestion дублирует/конфликтует).
- **λ1 всюду ≥ λ4** (λ4 переусиливает штраф).
- **Гипотеза юзера подтверждена ЧАСТИЧНО:** bos +2.7% — реальный новый выигрыш. Но congestion НЕ
  универсален — на большинстве непроверенных карт вредит.
- **К внедрению (2 подтверждённых кандидата, оба вне шума 2-run; форма — как maze/fulfill override):**
  - `case TestType::ROOM_A:` добавить `.tflow_congestion_lambda = 2.0` (**+9.8%**; уже есть depth4+inherit24).
  - `case TestType::BOS:` добавить `.tflow_congestion_lambda = 1.0` (**+1.9-2.3%**; уже есть throttle 0.85).
  - ⚠ НЕ трогать room-B (−19%), orz/iron/rand/simple/tunnel (вредит). ⚠ dev-win требует eval-подтверждения
    (может не перенестись — паттерн executor-кампании); замер здесь p16t1/p1t30 dump-off, env сильнее override.
  - Реализацию НЕ применял автономно (флагман-изменение — нужен явный ок юзера + eval-прогон).

### room-A/B (2026-07-15): baseline + treatment λ1,2 [p16×t1, dump-off] — SPLIT!
- **room-A**: 1644 → λ1 1707 (+3.8%), **λ2 1813 (+10.3%)** — congestion ПОМОГАЕТ (монотонно растёт).
- **room-B**: 873 → λ1 818 (−6.3%), λ2 707 (−19%) — congestion ВРЕДИТ (монотонно падает).
- ⚠ Числа МАЛЫЕ (1644/873) → 1-run шум значителен; направление чёткое (оба λ одного знака), но
  величину надо replicate. room-A и room-B имеют РАЗНУЮ структуру → congestion split (как overrides
  per-scenario). room-A — потенциальный кандидат наравне с bos; room-B — нет.

### bos λ-refine (2026-07-15): оптимум λ [p1×t30]
- λ0.5=16047 (−0.2%, слишком слабый), λ1=16390 avg (+1.9%), **λ2=16452 (+2.3%, ПИК)**, λ4=16332 (+1.6%).
- Форма: плато λ1-λ4 (+1.6…+2.3%), пик ~λ2. λ0.5 недобирает. Внедрять λ1 (2-run подтверждён) или λ2 (пик).

### bos replicate (2026-07-15): подтверждение кандидата [2-run каждого конфига]
- baseline: 15938 (run1) / 16225 (run2) → avg 16082, between-run разброс 1.8%.
- treatment λ1: 16362 (run1) / 16418 (run2) → avg 16390, разброс 0.3%.
- **min(λ1)=16362 > max(baseline)=16225** → диапазоны НЕ пересекаются → +1.9% вне шума. bos λ1
  подтверждён как реальный выигрыш. Далее: λ-refine (0.5, 2) для точного оптимума внедрения.

_(дополняется после каждого)_

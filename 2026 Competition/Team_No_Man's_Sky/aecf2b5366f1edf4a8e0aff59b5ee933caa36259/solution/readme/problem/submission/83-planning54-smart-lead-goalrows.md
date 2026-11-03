[← Журнал сабмитов](../submission.md)

# #83 — `a33f0c1b` «planning-54: SMART delay default + LEAD iron/fulfill-B/bos + orz GoalRows (64GB)» — 🚨 РЕГРЕСС 292434 / 9.524 (−0.855 vs #82); 🔴🔴 rand-A 4542 (−75%, freeze) + fulfill-A −5.7% = SMART убил STEP-карты; 🎯 LEAD X=2 fulfill-B/iron/fulfill-C — плюс

**Коммит:** `a33f0c1b` (HEAD main, 2026-07-20, merge planning-54/lead-step-flagship-curve). LH=0.

## Конфиг = #82 + бандл planning-54 + RAM-фикс

1. **SMART delay ГЛОБАЛЬНЫМ дефолтом** (`WorldConfig.predict_delay` PESSIMISTIC→SMART, запрос юзера). ⚠ SMART включает безусловную заморозку delayed mid-primitive (`executor_dispatch.cpp:4560` — freeze при любой модели ≠ PESSIMISTIC); коммит сам предупреждал «валидировать fulfill-A/rand-A (STEP-карты) на регресс».
2. **Per-map LEAD_STEP:** iron X=2, fulfill-B X=2, bos X=1 (`step_lead_ticks` в TestConfigOverride). Калибровка planning-54 — свипы на SMART, где STEP-эндпоинт стохастически мёрз ~50% (dev).
3. **AIMD budget-контроллер УДАЛЁН** (root cause LEAD low-X freeze; для STEP/SYNC нейтрален — AIMD там и так рос до cap).
4. **orz → GoalRows compact direction-aware HM** (`a09e4a12`): eval-RAM ужали 128→64ГБ, Precomputed 74.7ГБ больше не влезает. HM 2.9ГБ / RSS ~5ГБ; dev-цена −4..7% vs Precomputed. ВЫНУЖДЕННО — без него orz = OOM.

## Результат: 292434 / 9.524 — −0.855, худший с #78

| Карта | #82 | #83 | Δ | Score | Атрибуция |
|---|---:|---:|---:|---:|---|
| bos | 15480 | 15263 | −1.4% | 0.963 | LEAD X=1+SMART: минус-шум (max #81 15849) |
| 🔴 fulfill-A | 26825 | 25295 | **−5.7%** | 0.926 | 🔴 SMART на STEP-карте (паттерн #73 −3.3% / #78 −8.5% повторён) |
| 🎯 fulfill-B | 71608 | **72590** | **+1.4%** | 0.991 | 🎯 LEAD X=2 — наш лучший с #77 (max 73244) |
| 🎯 fulfill-C | 20129 | **21098** | +4.8% | 0.949 | восстановился к #80-уровню (21112); LEAD3+SMART ≈ LEAD3+PESS |
| iron | 133186 | 134131 | +0.7% | 0.995 | LEAD X=2 ок (max #80 134786) |
| maze-A | 199 | 199 | 0 | 0.966 | — |
| maze-B | 229 | 233 | +1.7% | 0.910 | шум |
| 🚨 orz | 19301 | 17324 | **−10.2%** | 0.829 | GoalRows-цена (dev −4..7%) + orz-шум ±12%; вынужденно (64ГБ) |
| 🔴🔴 rand-A | 18378 | **4542** | **−75%** | 0.227 | 🔴🔴 SMART-freeze на STEP: dev-фриз «STEP на SMART мёрзнет ~50%» материализовался на eval (dev rand-A свип 2/2 не мёрз — стохастика/другие тики) |
| room-A | 917 | 958 | +4.5% | 0.977 | шум малой (коридор 917–976; component-#80 976) |
| 🚨 room-B | 923 | 801 | **−13.2%** | 0.791 | худший в серии 875–965; SYNC-карта (predict не в пути) → шум малой или вторичный эффект бандла, не изолировано |
| **Total** | 307175 | **292434** | **−0.855** | **9.524** | LH=0 |

## Разбор

- 🔴🔴 **SMART-дефолт = убийца STEP-карт, риск-предупреждение коммита сбылось.** rand-A 4542 (−75%) — это freeze-класс, не деградация качества: тот самый стохастический all-WAIT срыв, который dev-кампания видела у STEP-эндпоинта ТОЛЬКО при SMART (iron 2/4, bos 1/2; rand-A dev 2/2 здоров — повезло). fulfill-A −5.7% — мягкая форма того же (заморозка delayed mid-primitive против доигрывания примитива при PESSIMISTIC). Все успешные сабмиты #79–#82 жили на PESSIMISTIC, где eval-STEP не мёрз ни разу. Третье подтверждение паттерна после #73 (−3.3% fulfill-A/B) и #78 (−0.177).
- 🎯 **LEAD-оверрайды — рабочая часть бандла.** fulfill-B 72590 (+1.4%, лучший наш с #77-рекорда 73244), iron 134131 (+0.7%, второй после max), fulfill-C 21098 (вернулся к #80). Минус только bos 15263 (LEAD X=1 не показал плюса, max #81 15849 на STEP).
- 🚨 **orz 17324 — цена GoalRows-компакта, платить придётся.** Precomputed HM (74.7ГБ) на 64ГБ eval = OOM (orz был бы 0 / −0.83 балла). Компакт обязателен; часть потери можно отыграть возвратом orz на STEP (dev GoalRows: STEP 7961 > SYNC 7548; наш max 20899 #56 — STEP).
- **AIMD-removal на eval-конфиге нейтрален** (STEP рос до cap и раньше; SYNC контроллер не использовал).

## Вердикт

**🚨 РЕГРЕСС −0.855: корень — не «SMART плохой», а STEP-freeze при SMART без deadline-контроля.** rand-A −75% / fulfill-A −5.7% — freeze-класс, а не деградация качества плана.

**РАЗРЕШЕНО (main `380cca0d`, ветка planning-54/step-deadline-model, 2026-07-20):** другой агент нашёл корень freeze — flagship-worker в MT-цикле **проскакивал armed deadline** (job end_time работал как бюджет, а не как стоп). Фикс — **pure deadline-model**: `planner_deadline_reached()` во ВСЕХ solve-loop'ах (pepibtx MT/LNS/ALNS, epibtx_lns, epibtx phases) + STEP-launch съезжает с boundary-тика на следующий (boundary несёт только harvest ≤90ms). Dev-валидация: **fulfill-B 3/3, bos 2/2, iron 2/2 — 0 freeze при SMART+STEP**. LEAD-воркэраунды (iron/fulfill-B/bos X) СНЯТЫ — вернулись на flagship STEP; **SMART оставлен глобальным дефолтом**; fulfill-C держит LEAD X=3 (throughput-выбор, не анти-freeze). GoalRows orz — вынужденная реальность 64ГБ.

**Дальше — см. #84** (eval-валидация deadline-fix: SMART+STEP-везде) и последующий per-map X-свип на бенче.

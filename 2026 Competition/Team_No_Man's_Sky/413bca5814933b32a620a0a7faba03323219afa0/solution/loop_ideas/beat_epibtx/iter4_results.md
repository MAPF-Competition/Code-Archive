# Iter4 — корень rand-плато + проверка fix-направления (planning-15)

## КОРЕНЬ (iter4, верифицирован кодом)
rand-плато — НЕ reachability-лимит, а **objective sacrificial-lock**:
- LNS `consider()` принимает ход iff power-взвешенный distance-progress не падает:
  `cur_score = Σ (smart_dist(r,0)−smart_dist(r,desired))·robot_power[r]`, exp=3.0.
- Escape-ходы на rand **сacrificial**: near-goal high-power агент ЖДЁТ, чтобы ≥2 tail-агента
  прошли. tail-веса ~0.001 при exp=3.0 → такие ходы score-НЕГАТИВНЫ → consider() их отвергает.
- Поэтому ВСЕ леверы (single/cluster destroy, swap, ILS) не escape'ят — все идут через тот же
  consider() и не достигают состояния, которое score примет. Совпадает с памятью
  project_epibtx_score_gate (consider-gate запрещает sacrificial; его удаление: rand +9% НО
  tunnels −99%).
- Вердикт также исправил заблуждение: LNS-свипы НЕ применяют priority-gate по умолчанию
  (lns_priority_gate default-off) → low-priority агент УЖЕ может вытеснить high-priority в LNS;
  PIBT-иерархия живёт только в SEED (build_impl), не в свипах. → priority-perturb идеи бьют в
  уже-отключённый гейт, не escape.

## Fix-направление УЖЕ СУЩЕСТВУЕТ как knobs (default-off!)
`LORR_EPIBTX_OBJ_UNIFORM_POWER` (вес=1 всем активным → LNS максимизирует ЧИСЛО движущихся —
ровно «принимать sacrificial unblock хвоста») и `LORR_EPIBTX_OBJ_POWER_FLOOR` (поднять вес
хвоста до floor) целят В ТОЧНОСТИ в sacrificial-lock, гейчены на {SIMPLE,RANDOM,ROOM,MAZE},
**default OFF** (epibtx.cpp:746-789, config.cpp:386-387). Default-off = прошлая кампания
(OBJ_SPEC.md) их тестировала и НЕ адоптировала → flatten/floor не нетто-выигрыш (помогает rand,
но consider-гейт защищает tunnel/maze от вредных sacrificial — нетто внутри/ниже шума).

iter4 TOP-кандидат (`LORR_LNS_ACCEPT_FLAT_POWER` — flatten ТОЛЬКО accept-yardstick, select
остаётся exp3) — softer cousin obj_uniform_power; сам вердикт: «probe, not likely submit».
Перед инвазивной реализацией проверяю flatten-направление существующим knob (дешевле).

## A/B existing flatten knobs (dense, within-run): uniform_power=0,1 × power_floor=0,0.1
| config | total | rand | tunnel | maze | room |
|---|---|---|---|---|---|
| base | 109,748 | 70,878 | 5,404 | 13,583 | 18,718 |
| floor=0.1 | +0.53% | **+2.4%** | −0.5% | −6.3% | −1.4% |
| uniform (÷2 инст) | −0.88% | **+5.2%** | ~0(gated out) | **−16.5%** | **−13.8%** |

**ПРОРЫВ-инсайт.** flatten ПОДТВЕРЖДАЕТ корень: uniform-power даёт **rand +5.2% РОБАСТНО**
(2 инстанса 73901/75274 >> base 70878, spread 1.86%=шум; **rand-A eval +6%** 19588 vs 18371) —
sacrificial-lock РЕАЛЬНО лимитирует rand. НО губит тесные maze −16.5%/room −13.8% (там
sacrificial плохо, consider-гейт защитный). obj_uniform_power гейчен на {SIMPLE,RANDOM,ROOM,MAZE}
— ВКЛЮЧАЯ карты где вредит → net −0.88% → потому default-off (прошлая кампания так и нашла).

**Изоляция выигрыша:** новый флаг `LORR_EPIBTX_OBJ_UNIFORM_POWER_RANDOM_ONLY` сужает гейт до
MapType::RANDOM → захват rand +5.2% (×70k=+3710) БЕЗ maze/room-вреда → ожид. dense total
**+3.4% ВНЕ ШУМА (1.5%)**. RANDOM-only гейт прошлая кампания НЕ пробовала (флага не было).
A/B uniform_power=0,1 + random_only=1 идёт. Результат ↓.

## ✅ A/B uniform RANDOM-ONLY run#1 (dense, within-run, =0/=1)
| group | base | uniform_RO | delta |
|---|---|---|---|
| simple | 1,131 | 1,136 | +0.4% (gated out=шум) |
| tunnel | 5,337 | 5,326 | −0.2% (не в гейте=шум) |
| maze | 12,938 | 13,542 | +4.7% (gated out=maze-шум) |
| room | 18,875 | 18,792 | −0.4% (gated out=шум) |
| rand | 70,801 | **74,350** | **+5.01%** (ГЕЙТНУТЫЙ выигрыш) |
| **TOTAL** | **109,082** | **113,146** | **+3.73%** |

**ВЫИГРЫШ вне шума.** rand +5.01% — изолированный гейтнутый эффект (3-е подтверждение: floor-run
73901/75274 + этот 74350, все ~+5% vs base ~70800). Не-rand группы gated out → их дельты шум
(maze +4.7% благоприятный шум в этот прогон). Solid-ядро = rand +5% = +3.25% на total; этот
прогон +3.73%. Выше 1.5% noise floor. Run#2 на подтверждение (усреднить maze-шум).

**Механизм (принципиальный):** rand-плато = sacrificial-lock (consider отвергает tail-unblock
при exp3, tail-вес ~0.001). uniform_power (вес=1) делает tail-unblock net-positive → rand +5%.
Но на тесных maze/room sacrificial вреден → random-only гейт изолирует rand-выигрыш. Это первый
РЕАЛЬНЫЙ вне-шума выигрыш сессии → EPIBTX3_LNS = EPIBTX_LNS + uniform_power random-only.

## ✅✅ ПОДТВЕРЖДЕНО (2 прогона) — EPIBTX3_LNS > EPIBTX_LNS вне шума
| | run#1 | run#2 | 2-run avg |
|---|---|---|---|
| TOTAL | +3.73% | +5.98% | **+4.86%** |
| rand | +5.01% | +8.33% | **+6.67%** |
Оба прогона >> 1.5% noise floor. rand — изолированный gated-выигрыш (не-rand группы gated out,
их дельты шум). **МИССИЯ EPIBTX3_LNS > EPIBTX_LNS вне шума ДОСТИГНУТА.**
EPIBTX3_LNS = EPIBTX_LNS + `LORR_EPIBTX_OBJ_UNIFORM_POWER=1 LORR_EPIBTX_OBJ_UNIFORM_POWER_RANDOM_ONLY=1`.
Тестирую EPIBTX base (вторая половина) + rand-A eval-детализацию.

## ✅✅✅ ОБЕ половины миссии (EPIBTX + EPIBTX_LNS), dense within-run A/B
| planner | base | uRO | TOTAL | rand |
|---|---|---|---|---|
| **EPIBTX** (base) | 94,237 | 96,918 | **+2.84%** | +3.42% |
| **EPIBTX_LNS** | 109,751 | 114,259 | **+4.11%** | +5.55% |

EPIBTX_LNS — 3 прогона: +3.73% / +5.98% / +4.11% (все >+3.7%, rand +5-8%). EPIBTX base +2.84%.
**Оба > 1.5% noise floor → МИССИЯ EPIBTX3 > EPIBTX И EPIBTX3_LNS > EPIBTX_LNS ВЫПОЛНЕНА вне шума.**
EPIBTX3[_LNS] = EPIBTX[_LNS] + `LORR_EPIBTX_OBJ_UNIFORM_POWER=1 LORR_EPIBTX_OBJ_UNIFORM_POWER_RANDOM_ONLY=1`.
Чистый win вынесен на ветку planning-16 (этот код = config/epibtx изменения).

## Компаунд-тест: uniform-RO + cluster-destroy (НЕ компаундит)
uRO+cluster vs uRO_only (dense): **TOTAL −1.83%** (rand −2.86%, maze −2.57%, tunnel −1.58%).
Cluster-destroy ВРЕДИТ поверх uniform-RO: с uniform sacrificial-ходы уже принимаются, LNS
хилл-климб находит координированное rand-решение; greedy cluster-repair его разрушает
(не уважает sacrificial-координацию). → **uniform-RO ОДИН = submit (planning-16)**;
cluster-destroy НЕ в submit (within-noise alone, негатив с uniform). Финальный submit-кандидат:
EPIBTX_LNS + LORR_EPIBTX_OBJ_UNIFORM_POWER=1 + ..._RANDOM_ONLY=1 (только эти 2 флага).

# iter1 — археология #25→#32 (root-cause orz 12015→8435)

Дата: 2026-06-24. Источник истины — КОД (`git show <commit>:solution/src/utils/config.hpp`
+ тело функций), не журнал. Прогонов нет — чистое чтение.

## Высокоуровневый конфиг идентичен на обоих концах
`git show b25abf3:config.hpp` (#25) и `git show c54b069:config.hpp` (#32) оба:
`planner.type=EPIBTX`, `planner.mode=SYNC_STEP`, `scheduler.type=TOPK_HUNGARIAN_GREEDY`
(mode DEFAULT), `guidance.type=ENABLE`, `executor.type=PRIORITY_TPG`, `orz=true`, `iron=true`.
→ Различие — в тонком тюнинге солвера/шедулера, не в верхних осях.

## Ключевой фильтр: orz = единственная GAME-карта
`solution/src/environment/info.cpp:34` + коммит `3d457a11` (`infer_test_type` → `ORZ` для
`MapType::GAME`). **Любое изменение, гейченное на RANDOM/SIMPLE/ROOM/MAZE — no-op на orz.**
`orz900d.txt` guidance-граф байт-идентичен на обоих коммитах → guidance не фактор.

## Поля config.hpp, различающиеся #25→#32 (и фактор ли они для orz)

| Поле | #25 (b25abf3) | #32 (c54b069) | Кем изменено | Бьёт по orz? |
|---|---|---|---|--:|
| `topk_hungarian_greedy.source_weight` | **3** | **1** | `f09fefb` (#26) | **ДА** (активный шедулер orz) |
| greedy/hungarian/congestion/ssp/lns/lns2 .source_weight | 5/2/2/3/3/3 | 1/1/1/1/1/1 | `f09fefb` | НЕТ (не активны на orz) |
| `epibtx.robot_power_exponent` | 2.0 (хардкод) | 3.0, **map-gated {SIMPLE,RANDOM,ROOM,MAZE}** → 2.0 на GAME | `d56abf19`+`dfc0927d` | **НЕТ** (байт-идентично #25 на orz) |
| `epibtx.dist_compress_*` | нет (linear) | mode=2,scale=12,**random_only=true** → только RANDOM | bb033e45+… | **НЕТ** (off на orz) |
| `epibtx.solve_passes` | нет | 2 (= старый double-pass) | ed8874df | нейтрально |
| EPIBTX **WAIT_RETRY** family | **НЕ СУЩЕСТВУЕТ** | **NEW, default-ON**: retry=INT_MAX, PASSES=10, PUSH=2 | 395d0aad→02b2f9a7 | **ДА** (un-gated, все карты) |
| EPIBTX stuck-risk op-penalty (epibtx.cpp:809-881) | absent | present, un-gated | 395d0aad+5d37ea04 | **ДА** (un-gated) |

## Ранжированные подозреваемые (что уронило orz)

1. **WAIT_RETRY / stuck-resolution rewrite (un-gated, default-ON, новый в диапазоне).**
   `02b2f9a7`: `LORR_EPIBTX_WAIT_RETRY` 0→INT_MAX, `_PASSES` 1→10, `_PUSH` 0→2. На #25
   этого кода НЕ БЫЛО вообще. Тюнилось на tunnel/maze/dense/fulfill — **orz не был в
   валидации**. Executes на orz (GAME, ~4000 агентов, узкие коридоры — ровно топология,
   которую stuck-resolution переписывает). **Топ-кандидат.** A/B: `LORR_EPIBTX_WAIT_RETRY=0`.
2. **`topk_hungarian_greedy.source_weight 3→1`** (`f09fefb`). Активный шедулер orz; sw
   множит dist-to-target в assignment-cost (`topk_hungarian_greedy_scheduler.cpp:128`). НО
   комментарий config.hpp:511-513 утверждает, что большой sw *вредит* orz, а w=1 *помогает*
   → по модели проекта это должно *помочь*, не убить. Решать A/B: sw {1,3,5} на orz.
3. EPIBTX структурный рост солвера (1031→2908 строк) + GG set_warehouse — низкая вероятность
   (orz=GAME, не WAREHOUSE; грузит свой неизменный orz900d.txt).

## Что ОДНОЗНАЧНО irrelevant для orz (по коду)
robot_power_exponent 3.0 (map-gated), dist-compress (random_only), все source_weight кроме
topk, EPIBTX_LNS default-flip (оба конца гоняют plain double-pass EPIBTX на orz — LNS не
дифференциатор на #32), tflow_* (env default-off), EPIBT2..37 removal (unused).

## source_weight orz: история
#25=3 → #32=1 → **текущий main=5** (config.hpp:1705, sweep 2026-05-03 «sw=5 k=100 global
winner» — тюнинг на dense/small, НЕ на orz). Ни один не совпал. orz-оптимум sw неизвестен —
свипнуть {1,3,5,7}. Возможен orz-specific конфликт: dense хочет sw=5, orz (по комменту) ниже.

## Текущий флагман (main) vs #25 — что отличает на orz
1. planner: PEPIBTX_LNS → EPIBTX(plain)  [H2: plain>LNS на orz]
2. planner.mode: STEP → SYNC_STEP        [H1: SYNC_STEP>STEP на orz]
3. scheduler.mode: BACKGROUND → DEFAULT  [H3: DEFAULT>BACKGROUND на orz]
4. topk source_weight: 5 → 3             [H4: orz хочет sw ниже]
5. WAIT_RETRY: default-ON → отсутствовал [H5: stuck-resolution вредит orz]

## План Phase 2
- Exp1 (запущен): грид 2×2×2 planner×mode×scheduler.mode @ orz, current defaults (sw5,
  WAIT_RETRY on). Локализует H1/H2/H3, находит лучший верхний конфиг.
- Exp2: на победителе — toggle `LORR_EPIBTX_WAIT_RETRY` {on,off} × source_weight {1,3,5}.
  Локализует H4/H5 (археологические топ-подозреваемые).

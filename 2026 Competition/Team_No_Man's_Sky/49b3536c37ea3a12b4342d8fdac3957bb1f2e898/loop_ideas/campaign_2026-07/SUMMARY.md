# Кампания 2026-07-02/03 — итог (задачи 22/18/23/21/24)

5 задач, 5 PR, все [negative]/mixed. Сильных shippable-винов не найдено; основная
ценность — верифицированное знание «что НЕ рычаг» + переиспользуемый код/багфиксы.

## Результаты по задачам

| # | Задача | PR | Вердикт |
|---|---|---|---|
| 22 | S-track пакет (5 рычагов) | #25 | **[negative]** все 5 опровергнуты |
| 18 | orz lane-GG | #26 | **[negative]** паритет set_game |
| 24 | AgentWeightModel | #27 | **[negative]** движение→вес no-win |
| 21 | PriorityField динамика | #28 | **[mixed]** field проверен (fulfill), порт no-win |
| 23 | bos lane-GG | #29 | **[negative]** file GG лучше lane |

## Ключевые находки (знание)

1. **S-track профиль мёртв** (#25): kDefaults `BG+reassign` — лучший-или-в-шуме на всех
   5 картах; профиль шлёт fulfill в худшую sync+off (fulfill-C ×12). congestion within-noise,
   throttle/zone/min-dirs code-verified не-рычаги. Обещанный strack_gap «+0.19» = артефакт
   старого кода #35.
2. **Static lane-GG ≈ хороший map-GG, не бьёт** (#26, #29): generic wall-on-right —
   паритет с set_game (orz), проигрывает −24% хэндкрафт-файлу (bos), но бьёт слепой
   set_city +36%. Рычаг там, где НЕТ качественного map-GG. orz-gap = не guidance.
3. **AWM (движение→вес) — no-win** (#27): EPIBTX плоско, LNS gamma+2 −4% (буст застрявших
   misdirects objective). «Веса ≠ reward» подтверждено.
4. **PriorityField fulfill-специфичен** (#28): проверенный +12%/+8% воспроизведён,
   mult=30 чуть лучше mult=10 на fulfill-B (+1.1% minor). Порт: iron marked=0
   (детектор не срабатывает), orz within 7% шума.

## Переиспользуемое (код/инфра, остаётся)

- **Багфикс benchmark.py `_env_short_val`**: multi-value `--env-sweep LORR_LOAD_GG=<пути>`
  со слэшами ломал имя run_*.log. Нужен для любых LOAD_GG-свипов.
- **Багфикс протокола S-track**: `LORR_PLANNER_MODE=DEFAULT` обязателен (иначе SIGSEGV
  dev-сборки) — task-файл + baselines + память обновлены.
- **PriorityField-порт** на iron/orz/maze/room (intersection + bottleneck детекторы),
  default-off.
- **AgentWeightModel** структура (observe/factor, persistent), default-off.
- Дампы lane-GG (orz/bos) + wait-heatmap orz (gg_viz/, logs/heatmaps/).

## Слабые кандидаты на ship (не значимые)

- mult=30 vs mult=10 на fulfill-B: +1.1% (within-run, minor) — можно бампнуть kDefaults
  `LORR_PRIORITY_FIELD_INTERSECTION_MULT` 10→30, но эффект мал.
- orz FILE→PROGRAM: +4.3% local / ~паритет eval — машинозависимо, не шипать.

## Метод-уроки

- **orz дико шумит**: два ИДЕНТИЧНЫХ cell в ОДНОМ прогоне разошлись 7.1%; orz 1-run
  дельты <7% = шум. fulfill DEFAULT+BG between-run ~6%.
- Первые «+3%» (congestion) и «+10.8%/+2.9%» (orz lane/priority) все оказались шумом при
  2-м прогоне — правило 2-run обязательно.

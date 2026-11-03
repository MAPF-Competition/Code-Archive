# 63. Смержить ветку `scheduling-27/strack-config-fixes` перед S-track сабмитом

> **Тип:** operational (перед-сабмитная сборка), НЕ research. Ветка **запушена, но НЕ
> смержена в main** (намеренно — main держит Combined-флагман, S-track сейчас не в фокусе).
> Родня: [62](62_strack_component_congestion_scheduler.md) (постановка), [49](49_strack_scheduler_research.md),
> [61](61_strack_smart_throttle.md).

## Зачем эта задача

В ветке `scheduling-27/strack-config-fixes` лежит **фикс регресса S-track fulfill-C**, который
НЕ в main. Если собрать S-track сабмит (`kDefaults.track = SCHEDULER`) **с текущего main** —
fulfill-C поедет без throttle и **провалится ≈−80%** на этой карте. Перед любым S-track сабмитом
эту ветку надо **смержить** (или cherry-pick коммит A1).

## Что в ветке (6 коммитов, `git log main..scheduling-27/strack-config-fixes`)

| Коммит | Что | Актуально для сабмита? |
|---|---|---|
| `8253115b` | **A1** — вернуть S-track throttle `0.5` для fulfill-C (`test_config_override(FULFILL_C)` → `{.planner_mode=LEAD_STEP, .active_nearest_fraction=0.5}`) + **A3** stale sw-комменты | ✅ **A1 — да** (фикс регресса) |
| `531813cd` | прогон 1: component frozen (TOPK) на maze/room S-track — NEGATIVE | ❌ docs |
| `36dd8a77` | прогон 2: C4-прокси LNS block-congestion — NEGATIVE → Часть C закрыта | ❌ docs |
| `03dafb9c` | B: source_weight дыра {2,3,4} на fulfill-B S-track = шум | ❌ docs |
| `33534660` | B: bos sw=5 монотонный оптимум → B закрыта | ❌ docs |
| `82ea49ec` | A2: reassign-off профиль (`strack_profile`) fulfill-A = −48% NEGATIVE | ❌ docs |

**Единственное код-изменение, влияющее на сабмит — A1.** Всё остальное = negative-research
docs (`readme/scheduler/{results,baselines}.md`, `loop_ideas/scheduling_27_component/`) —
безопасно мержить, ничего не включает (все флаги default-off).

## Почему A1 безопасен для Combined (можно мержить в любой момент)

`active_nearest_fraction` применяется **только при `track==SCHEDULER`**
(`shared_env_bridge.cpp:325`). На Combined-флагмане (`track!=SCHEDULER`) throttle **не
применяется** → Combined fulfill-C остаётся `LEAD_STEP` (+91% из #80) байт-в-байт. `planner_mode`
на S-track — no-op (stock planner, флип STEP→X не срабатывает, режим уже DEFAULT). Поля
независимы. Верификация — коммит `8253115b`, разбор в [62](62_strack_component_congestion_scheduler.md) Часть A1.

## Как мержить

```bash
git checkout main
git merge scheduling-27/strack-config-fixes   # или: git cherry-pick 8253115b (только A1+A3)
# затем сборка S-track сабмита: kDefaults.track = SCHEDULER
```

## Что даст S-track сабмит (честно — НЕ прогресс)

- **≈ #70 (93897 tasks)** — A1 лишь возвращает fulfill-C throttle к уровню #70, прироста НЕ даёт.
- **Gap до конкурента (102068) НЕ сокращён** — все рычаги прироста (component-congestion, дыра
  source_weight {2,3,4}, reassign-off) **закрыты как negative** (см. ветку + память
  `component-congestion-strack-dead`). S-track throttle-ось исчерпана (задачи 49/61).
- Полный S-track сабмит по всем 11 картам **не мерян** — оценка по кускам.

## Вывод по направлению

S-track похоже **исчерпан**: throttle упёрся в потолок (49/61), component/sw/reassign — negative.
Реальный прогресс — в Combined-треке (флагман #82 = 10.379). Эту ветку держим **про запас** на
случай S-track resubmit; в основной поток она прироста не несёт. Мержить — только под конкретный
S-track сабмит.

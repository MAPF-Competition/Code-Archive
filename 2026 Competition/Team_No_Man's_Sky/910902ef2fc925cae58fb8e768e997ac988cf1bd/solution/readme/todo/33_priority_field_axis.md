# PriorityField-ось: декомпозиция +12.8%, turners-only, iron-детектор

**Приоритет P2 — развитие доказанного выигрыша** (PROGRAM-поле перекрёстков ×10 =
fulfill-A +12.80% / fulfill-B +7.82%, planning-27). Порт на iron/orz/maze/room дал
mixed (planning-30: fulfill-специфичен), AWM — no-win (planning-31) → остаток оси —
понимание механизма и точечные варианты, не тиражирование. Механизмы:
[planner-core draft, идеи 10/11/12](../../../loop_ideas/idea_campaign_2026-07-02/drafts/planner-core_draft.md).

## Состав

1. **CORE-10 decompose (S, контрарная)**: `LORR_PRIORITY_FIELD_APPLY=0|1|2` — множитель
   только в build-ORDER (отдельный sort-key) vs только в score (robot_power без
   пересорта) vs оба (текущее). Ответ «где живёт +12.8%» разблокирует независимый
   тюнинг каналов (order ×10, score ×2) и информирует 2-3.
2. CORE-11 turners-only (M): boost только агентам, которым на перекрёстке нужен поворот
   (прямопроходящий паравоз не трогаем). Внимание: robot_desires строится ПОСЛЕ power —
   признак поворота брать из прошлого boundary desires / HM-направления.
3. CORE-12 iron PROGRAM-детектор (M): junction-детектор для iron-топологии (free-соседей
   ≥3 при ширине коридора ≤2, preprocess) + общий множитель. iron +1-4% если junction-
   арбитраж там вообще рычаг (риск: iron navigation-limited).
4. Остаток из [21_dynamic_agent_priority.md](21_dynamic_agent_priority.md) части C
   (динамическая зона по wait-давлению, BACKGROUND-пересчёт) — только после 1-3.

## Тест

fulfill-A/B 10k p4×t16 поверх `--priority-fields PROGRAM` (база 22964/32897);
множитель {3,10,30} совместно ([задача 27](27_zero_code_benches.md) №5 гонит свип
первым). iron 10k p1×t16 для №3, 2 прогона.

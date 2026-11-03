# fulfill-C iter5 — ВЕРДИКТ: предсказание уже точное, фикса в STEP нет

## Что проверено (высокая уверенность)
1. **`predict_states_after_action_cost_multitick` УЖЕ полностью симулирует executor**
   per-tick на action_cost тиков вперёд:
   - `predict_resolve` — **байт-в-байт порт** `ActionModel::step` (ActionModel.cpp:670-794 ≡
     policy.cpp:549-712): тот же swept-box collision, та же chain/train-логика
     (directional dependency ActionModel.cpp:343-345 ≡ policy.cpp:570-573), тот же порядок.
   - in-delay агент стоит весь интервал (`delay_prefix=-1` default) — ровно как просил юзер.
   - **`LORR_PREDICT_GUARD=1` (добавить head_conflict_guard в предсказание) → 0 эффекта**
     (4258→4303). Guard не пробел.
   → Директива «prediction должен полностью симулировать executor» УЖЕ выполнена.

2. **Коллапс — НЕ баг предсказания, а непредсказуемость 10-тикового будущего:**
   - divergence 36% (mid-primitive 60%) = компаундинг мелких стохастических расхождений
     (новые delay'и в окне, pDelay) за 10 тиков в плотных коридорах. На открытой rand-B
     (ac=10) не компаундит → паритет STEP=SYNC. Нужен масштаб+коридоры fulfill-C.
   - План строится по целям/позициям на T, применяется на T+10; за окно BACKGROUND-reassign
     (rate 0.65) и доезд до цели (numTasksReveal=1.5) переназначают агентов → план устаревает.
   - **reassign=0 НЕ помогает — делает ХУЖЕ** (4334→1392): reassign критичен для throughput.

3. **Ceiling:** даже идеальный per-tick симулятор не предскажет переназначенного/доехавшего
   агента → STEP кэпится ~4399. К SYNC (8689) ведёт ТОЛЬКО отказ от предсказания
   (планировать на actual = SYNC_STEP).

## Прокси
- rand-B (ac=10 open): STEP 5446 ≈ SYNC 5661 — не воспроизводит.
- maze-A/room-B (ac=10 narrow, ≤200): паритет — не воспроизводит.
- tunfc-8..24 (tunnel 2 прохода, ac=10, budget=3000): STEP −15% vs SYNC — слабо
  воспроизводит направление, но не магнитуду (−49% у fulfill-C). Нужен масштаб.

## Что осталось из STEP-внутренних опций (без SYNC-mode, без scenario-if)
- **RESOLVE_DIV/REJ gate** (runtime divergence-гейт, map-agnostic, НЕ scenario-if):
  частичный sync на грязных boundary. Бенч: REJ=0 (каждый boundary) → 5957,
  DIV=25 → 5591. **+35% к baseline 4399, но НЕ дотягивает до SYNC 8689** (гейт
  срабатывает не на 100% boundary + overhead). Это потолок гейта.

## Стена
Сильный фикс fulfill-C (→8689) требует планирования на actual-state. Это:
- либо SYNC_STEP (юзер запретил mode-switch),
- либо scenario/action_cost if (юзер запретил if).
В рамках «чистый STEP, без if» доступен только частичный гейт (+35%, до ~5957).
Нужно решение юзера: принять частичный гейт, ослабить ограничение, или оставить как есть.

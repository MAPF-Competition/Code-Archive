# iter7 — MOVEMENT median verdict + rich knobs готовы

## Run 2 (PRESENCE+MOVEMENT λ-свип, single-run): мутно из-за шума
λ-тренды внутри карты противоречивы → одиночные прогоны не различают ~5%.
Directional: PRESENCE лучшее на RANDOM @λ1, но губит room-B/tunnel; MOVEMENT
безопаснее, без больших регрессий.

## Run 3 (MOVEMENT λ{0,2,4} × 6 реплик, МЕДИАНА): вердикт
| map | λ0 (шум) | λ2 Δ% | λ4 Δ% |
|---|---|---|---|
| maze-A | ±4 | -4.4 | -4.9 | (реальный мелкий минус)
| maze-B | ±23 | +5.8 | +4.7 | (шум)
| rand-A | ±7 | +0.6 | -0.6 | (шум)
| rand-B | ±7 | +2.2 | +0.4 | (грань)
| rand-C | ±11 | +2.6 | +1.9 | (шум)
| rand-D | ±2 | -1.1 | -6.7 | (λ4 реальный минус)
| **room-A** | ±2 | **+6.9** | **+11.2** | **РЕАЛЬНО** |
| room-B | ±1 | +1.2 | -6.3 | (λ2 ~нейтр, λ4 минус)

Group: MAZE λ2 +2.3(зашумл maze-B), RANDOM λ2 +1.1(шум), ROOM λ2 +5.0 (room-A driver).

## Сквозной вывод (iter1-7)
**Единственный СТАБИЛЬНЫЙ реальный сигнал — room-домен** (room-A +6-11% на WAIT/
PRESENCE/MOVEMENT). Random ~флэт (в шуме), maze/tunnel ~нейтр-минус. λ2 > λ4
(λ4 переборщивает: rand-D/room-B в минус). MOVEMENT λ2 — лучший безопасный баланс
(room +5%, random флэт, maze-A −4.4%).

## Rich knobs (юзер реализовал, db8b024) — что осталось протестировать
streak (эскалация застоя), radius (затор=регион), add_mode SUM/MAX, cap
(насыщение), decay_mode MULT/LINEAR, norm_mode RAW/FLEET/MAXNORM, norm_ref.
Все default=no-op. Цель тестов: найти комбо, расширяющее room-выигрыш на
random/др. ИЛИ убирающее maze/tunnel-регрессию (→ broad плюс).

## Run 4 (запущено): нормализация
PRESENCE+MOVEMENT × MAXNORM × λ{0,8,24}. MAXNORM (h/peak∈[0,1]) ограничивает
штраф → шанс сделать сильный PRESENCE безопасным на узких. Скомпилировалось ✓.

# iter6 — signal modes: WAIT vs PRESENCE vs MOVEMENT (λ=1)

Run: `--scenarios simple tunel dense --env-sweep STUCK_DEBUG=1
--env-sweep STUCK_LAMBDA=0,1 --env-sweep STUCK_SIGNAL_MODE=0,1,2`.
3× λ=0 (любой sig) = noise-band. Все новые knobs скомпилировались, 3 сигнала
наполняются (rand-A n=1500): PRESENCE added~1465/тик peak~88, WAIT ~336 peak~72,
MOVEMENT ~574 peak~9.

## Δ% throughput vs baseline @λ=1 (фильтр по шуму)

Group means:
| group | WAIT | PRESENCE | MOVEMENT |
|---|---|---|---|
| MAZE | +0.6 | -2.1 | -4.6 |
| RANDOM | -1.9 | **+3.4** | **+3.9** |
| ROOM | +3.6 | +0.1 | -1.2 |
| SIMPLE(tunnel) | -6.6 | -17.4 | +7.4* |

Низкошумные карты (надёжно):
- **rand-C (±2): WAIT −1.3, PRESENCE +7.9, MOVEMENT +7.2** ← реальный плюс traffic.
- rand-B (±0): WAIT +4.2, PRES +3.9, MOVE +3.2.
- rand-D (±0): WAIT −7.5, PRES −2.3, MOVE −1.6.
- room-A (±1): WAIT +6.3, **PRESENCE +11.3**, MOVE −1.4.
- room-B (±0): WAIT −1.8, **PRESENCE −22.3**, MOVE −0.9.
- tunnel-14/16/8 (±3-6): PRESENCE −21…−30 (плохо), WAIT −4…−17, MOVE ~0…+4.

(* SIMPLE/tunnel group mean зашумлён: tunnel-26 шум ±204%, tunnel-24 ±95% —
крошечный throughput; доверять только tunnel-4/8/14/16 ±3-6.)

## Выводы
1. **Traffic-сигналы (PRESENCE/MOVEMENT) > WAIT на RANDOM** — идея юзера подтверждена.
   rand-C +7-8% (низкий шум) — самый сильный надёжный сигнал на данный момент.
2. **PRESENCE**: сильнейший на open (room-A +11.3, rand-C +7.9), но ГУБИТ узкие
   (tunnel −20..−30, room-B −22). peak~88 при λ=1 → штраф огромный на узких.
3. **MOVEMENT**: умеренный плюс на RANDOM (+3.9), почти не вредит tunnel (peak~9 →
   слабый штраф). MAZE −4.6 — главный минус. Наименьший downside.
4. **WAIT**: safest, мелкие эффекты.

## Следующее (Run 2, запущено)
PRESENCE+MOVEMENT × λ{0,0.5,1,2,4}: MOVEMENT нужен бОльший λ (peak низкий),
PRESENCE — меньший (peak высокий, на узких перебор). Цель: найти λ, где traffic
даёт плюс на open без губления узких. Затем — norm (уравнять моды), decay,
accumulation, radius на победителе. Вердикт — медиана на низкошумных rand-B/C/D.

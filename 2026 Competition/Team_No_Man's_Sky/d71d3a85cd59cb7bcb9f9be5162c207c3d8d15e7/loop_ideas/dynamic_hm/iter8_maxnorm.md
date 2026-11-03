# iter8 — MAXNORM нормировка: переворот на узких картах (single-run, нужна медиана)

Run 4: `--scenarios simple tunel dense --env-sweep SIGNAL_MODE=1,2
--env-sweep NORM_MODE=2 --env-sweep LAMBDA=0,8,24`. Полный код юзера
скомпилировался ✓.

## Ключевое наблюдение
MAXNORM (h/peak ∈ [0,1] перед штрафом) меняет знак на узких картах:
- RAW PRESENCE: tunnel −20…−30%, room-B −22% (штраф взрывается, peak~88).
- **MAXNORM PRESENCE: tunnel +12…+18%** (group SIMPLE), tunnel-14 +25%, maze +4%.

Group means Δ% (single-run):
| | MAZE | RANDOM | ROOM | SIMPLE |
|---|---|---|---|---|
| PRES MAXNORM λ8 | +4.2 | +1.5 | +0.5 | +12.7 |
| PRES MAXNORM λ24 | +2.8 | -0.7 | +5.0 | +18.5 |
| MOVE MAXNORM λ8 | -0.9 | +2.6 | +1.7 | +4.2 |
| MOVE MAXNORM λ24 | +1.3 | -2.5 | -0.7 | -5.3 |

**PRESENCE MAXNORM λ8 — положителен во ВСЕХ группах** (первый такой конфиг!).

## Почему MAXNORM спасает узкие
RAW: в коридоре все клетки одинаково горячие (peak огромный) → λ·h огромный →
рушит ordering. MAXNORM делит на peak → штраф ∈[0,λ], ограничен → не доминирует
над HM, но всё ещё уводит от относительно-горячих клеток.

## ОСТОРОЖНО
Single-run. SIMPLE group зашумлён крошечными картами (simple-*, tunnel-26 ±204%).
Внутри-λ непостоянство (rand-D +7→−5.5, room-A −1.9→+10.9) = остаточный шум.
→ Run 5: median (6 реплик) MAXNORM PRESENCE λ{0,8} на simple+tunel+dense.
Если group means останутся положительными — это РЕАЛЬНЫЙ широкий плюс (цель задачи).

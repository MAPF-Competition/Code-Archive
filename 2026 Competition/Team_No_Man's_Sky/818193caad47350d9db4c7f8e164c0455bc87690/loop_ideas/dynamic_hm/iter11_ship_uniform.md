# iter11 — SHIP-кандидат БЕЗ if-по-картам (юзер: no map-gating)

Победный алгоритм: **MAXNORM PRESENCE + POST-COMPRESS**, λ≈2-4.
- signal=1 PRESENCE (каждый агент→клетка), norm=2 MAXNORM (h/max∈[0,1]),
  post_compress=1 (штраф после log1p-компрессии), decay=0.99.

## Run 9 (dense, median 8) — ПОДТВЕРЖДЕНО
| λ | TOTAL thr | rand-A | rand-C | rand-D | rand-B | maze-A(±0) |
|---|---|---|---|---|---|---|
| 2 | +9.4 | +12.3 | +16.6 | +4.0 | +0.3 | -3.4 |
| 3 | +9.6 | +12.8 | +17.1 | +4.2 | -0.6 | -0.7 |
| 4 | +12.6 | +12.8 | +28.7 | +1.3 | -2.6 | -1.2 |
rand-A шум ±5 → +12.8% реально. Драйвер — random (tight budget). finished == throughput Δ.

## Run 10 (simple+tunel, λ4) — no-gate vs gated
БЕЗ гейтинга (ro=0) узкие карты слегка минусуют: group −2.8% (но шум ±50-96 на
tiny). Низкошумные: simple-4 −5.3(±2), tunnel-8 −1.7(±3), tunnel-2/4 ~0.
→ узкие страдают мелко под единым λ4 (линейный штраф, компрессия там off).

## Решение: НЕ random_only (юзер запретил if-по-картам). Единый конфиг.
TOTAL доминируется random → конфиг сильно + в сумме при любом λ2-4. Но для
non-negative на узких — нужен λ поменьше (Run 11: λ-свип simple+tunel).
Гипотеза: λ2 сохраняет random-выигрыш (+9.4% dense) при меньшем минусе на узких.

## Дальше
- Run 11: narrow-safe λ на simple+tunel.
- Финал: full-set confirm на выбранном λ (единый конфиг, без гейтинга) → SHIP.
- Опц.: threshold (фокус на пиках) чтобы поднять λ без вреда узким; MOVEMENT post.

# iter10 — POST-COMPRESS прорыв (Run 8, median 6, dense)

`stuck_post_compress=1` + MAXNORM PRESENCE. Штраф вливается ПОСЛЕ concave-
компрессии → не раздавлен log1p'ом на RANDOM.

| λ | TOTAL | rand-A(250ms) | rand-C(900ms) | rand-B(3000ms) | rand-D(5000ms) | maze-B | room |
|---|---|---|---|---|---|---|---|
| 2 | +4.7 | +7.2 | +8.7 | -0.8 | +1.9 | -8.3 | ~0 |
| **4** | **+9.6** | +8.5 | +25.9 | -3.3 | -2.9 | -8.1 | ~0 |
| 8 | +2.4 | -0.7 | +20.3 | -18.0 | -8.4 | | |

## vs pre-compress (Run 7 λ8 = потолок +1.4%)
POST-COMPRESS λ4 = **+9.6% total** — в ~7 раз больше. Гипотеза подтверждена:
pre-compress раздавливал штраф (dist=12·log1p(HM+λ·pen) → +0.9 для дальних на
random); post-compress (dist=12·log1p(HM)+λ·pen) даёт равномерный сильный штраф.

## Важные факты
- post_compress влияет ТОЛЬКО на RANDOM (там компрессия ВКЛ, random_only=true);
  на maze/tunnel/simple компрессия off → pre==post (нет регрессии от самого
  флага). maze-B −8% здесь = шум (±11), не эффект post.
- Драйвер выигрыша — TIGHT-budget random: rand-A(250ms)+8.5, rand-C(900ms)+25.9.
  LOOSE (rand-B 3000/D 5000) слегка минусуют → бюджетный паттерн (heatmap ценен
  когда планер compute-starved; eval на больших картах = tight → релевантно).
- λ8 переусиливает (rand-B −18). Оптимум λ≈2-4.

## ОСТОРОЖНО / Run 9 (запущено)
rand-A/C шумные (±12), rand-C +25.9 надо подтвердить. Run 9: λ{0,2,3,4} × 8 реплик
на dense. Затем: broad confirm (simple+tunel+dense) что узкие не страдают, и тюнинг
(λ, threshold чтобы убрать rand-B/D минус, MOVEMENT post-compress).

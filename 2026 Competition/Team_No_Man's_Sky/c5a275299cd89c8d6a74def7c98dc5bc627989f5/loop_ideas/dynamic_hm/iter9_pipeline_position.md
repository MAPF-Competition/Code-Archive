# iter9 — path-агрегация отвергнута, λ8 подтверждён, найден compress-squash

## Run 6: path_mode (агрегация штрафа по op-маршруту) — ОТВЕРГНУТО
SUM по всему op-пути: TOTAL −2.8% (maze-B −22%); MAX −4.9%. END-cell (текущий) —
лучший. Штраф за «весь маршрут» переусиливает. path_mode=END (0) оставлен.

## Run 7: λ-свип MAXNORM PRESENCE (median 6, dense)
| λ | TOTAL | rand-A | rand-B | rand-C | rand-D |
|---|---|---|---|---|---|
| 4 | -0.7 | +0.8 | +2.1 | -0.7 | -3.5 |
| **8** | **+1.4** | **+4.6** | **+2.4** | +0.0 | +0.1 |
| 16 | +0.4 | +4.5 | +3.7 | -1.0 | -4.2 |
λ8 — оптимум pre-compress. Потолок ≈ +1.4% total (драйвер rand-A/B, низкий шум).

## КЛЮЧЕВАЯ НАХОДКА (п.2 «как используем»): compress раздавливает штраф
Флагман: `dist_compress_mode=2 LOG1P, scale=12, random_only=true` — на RANDOM
компрессия ВКЛ. Штраф heatmap добавляется в `base` ДО неё:
  dist = 12·log1p(HM + λ·pen + depth)
Для дальнего агента (HM~100): λ=8 меняет dist на 12·(log1p(108)−log1p(100))≈0.9.
Для ближнего (HM~5): ≈10. → штраф РАЗДАВЛЕН для дальних на random (где он нужен).
Вот потолок +1.4%.

## Гипотеза → Run 8 (запущено): post-compress
`stuck_post_compress=1`: dist = 12·log1p(HM+depth) + λ·pen → штраф РАВНОМЕРНЫЙ,
не сжат. На random ожидаем СИЛЬНЕЕ эффект. Тест: MAXNORM PRESENCE post_compress,
λ{0,2,4,8}, median dense. Если rand-выигрыш вырастет с +4.6 — это прорыв.

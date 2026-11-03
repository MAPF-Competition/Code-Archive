# Anticipatory congestion — Фаза 1, результаты прогона 1 (dense)

**Дата:** 2026-06-19. **Команда:**
```bash
./scripts/run_remote.sh --scenario dense \
    --env-sweep LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_LAMBDA=0,2,4,6 \
    --threads 1 --parallel 16
```
Флагман CONFIG (EPIBTX·STEP / TOPK_HUNGARIAN_GREEDY·BACKGROUND / PRIORITY_TPG / GG ENABLE),
10000 ticks, real pDelay, табличный plan-budget. anticipatory `scale=4 radius=0 random_only=false`,
TF cadence по умолчанию (`tflow_recompute_every=1`). 32 ячейки, build=31s, sim wall=1870s, **rc=0**.

## Главное

1. **Компиляция OK** — мой код собрался на сервере (gcc), `[phase 2/2]` достигнута. Снят главный риск.
2. **Стабильность OK** — все 32 ячейки (включая anticipatory λ{2,4,6} на всех 8 dense-картах) отработали,
   `exit=0` везде, schedule errors 0–4 (per-tick норма, не краши). Bucket-ring не переполнился.
3. **Сигнал — в пределах шума (нейтрально).**

## Числа (finished)

| | λ=0 base | λ=2 | λ=4 | λ=6 |
|---|---|---|---|---|
| TOTAL Σ8 | 62804 | 62332 (−0.75%) | 62448 (−0.57%) | 63005 (**+0.32%**) |
| rand-only Σ4 | 59286 | 58853 (−0.73%) | 58978 (−0.52%) | 59501 (**+0.36%**) |

per-map: rand-C 24769→24964 (λ6, +0.8%), rand-D 12705→12784 (λ6, +0.6%), rand-A/B ~flat/−,
maze/room ~flat. Все < шума (dense ~0.5% within / ~2.5% between, 1 прогон).

## Интерпретация (почему нет сигнала)

Гипотезы (не верифицированы экспериментом, кандидаты для следующих итераций):
1. **radius=0 — штраф точечный, без градиента.** Прошлый опыт (`loop_ideas/heatmap/iter1_results.md`):
   на dense **spread** (превращение спайка в холм с градиентом) дал выигрыш, а магнитудные рычаги —
   нет. Тот же принцип вероятно тут: anticipatory без разлёта не прорезает ШИРОКИЙ объезд. → пробовать
   `radius={1,2}`.
2. **open-random: загрузка ~равномерна.** MAXNORM по `traffic_at` на random64 даёт ~плоский профиль
   (нет явных бутылочных горлышек) → штраф ≈ константа → не дифференцирует маршруты.
3. **Реактивный DHM λ6 уже ловит congestion на random.** На предсказуемой random-загрузке реактивный
   сигнал нагоняет быстро → маржинальная польза anticipatory мала. Anticipatory сильнее там, где
   будущее ≠ прошлому: warehouse (длинные русла, явные проходы), переходные режимы.
4. **TF-overhead не виноват** (он не увёл в минус) — стоимость на мелких картах приемлема.

## Не протестировано (следующие шаги)

- **radius {1,2}** на dense (дёшево, ~30 мин) — прямая проверка гипотезы 1.
- **warehouse / fulfill-A,B** (`--parallel 1 --threads 16`, дорого ~1-2.5 ч) — главная цель задачи;
  там ожидание выигрыша наибольшее. Рекомендуется доп. env `LORR_MSEPIBTX_TFLOW_RECOMPUTE_EVERY=5`
  (TF-overhead на warehouse дороже — см. iter1_implementation.md «Стоимость»).
- 3-run median на rand-C/D с λ6 — подтвердить, что +0.3-0.8% не артефакт.

## Статус фичи

Default-off (`dijkstra_anticipatory_lambda=0`), reversible, flagship байт-в-байт. На dense — нейтрально,
оставляем выключенной. Решение о Фазе-1-судьбе откладывается до radius-свипа и warehouse-прогона.

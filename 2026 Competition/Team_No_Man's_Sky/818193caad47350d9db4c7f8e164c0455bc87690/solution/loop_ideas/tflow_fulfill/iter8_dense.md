# TrafficFlow congestion-presence на DENSE (мелкие карты) — НЕГАТИВ, warehouse-специфичность

**Дата:** 2026-07-14. dense (simple+tunnel+maze+room+rand, 50 сценариев) EPIBTX(3), p16×t1, real
delay, флагман mode (per-map). congestion-presence presence+follow (reward/penalty=0), λ {0,2,4}, threads=1.
λ=0 = presence-overhead база (congestion off); λ2/λ4 vs λ0 = чистый congestion-эффект.

## Результаты (finished по группам, Σ по картам группы)
| группа | λ=0 | λ=2 | λ=4 |
|---|---|---|---|
| simple | 1161 | 896 (−22.8%) | 730 (−37.1%) |
| tunnel | 4793 | 2293 (−52.2%) | 1671 (−65.1%) |
| maze | 10445 | **10873 (+4.1%)** | 10139 (−2.9%) |
| room | 21251 | 20022 (−5.8%) | 18492 (−13.0%) |
| rand | 58565 | 23289 (−60.2%) | 13830 (−76.4%) |
| **TOTAL** | 96215 | 57373 (−40.4%) | 44862 (−53.4%) |

## Вывод
- **congestion-presence на dense = РЕЗКИЙ НЕГАТИВ** (rand −76%, tunnel −65%, simple −37%, room −13%).
  Исключение: **maze λ2 +4.1%** (есть обходные пути).
- **Причина:** на мелких ПЛОТНЫХ картах congestion-штраф гонит агентов избегать плотных клеток, но
  ОБЪЕЗЖАТЬ НЕКУДА (маленькая карта) → застревание/петли → коллапс. На warehouse (большая, длинные
  коридоры) есть куда объезжать → +3.4% (fulfill-A флагман).
- **congestion-presence = WAREHOUSE-специфичный рычаг.** Для шипа ОБЯЗАТЕЛЕН WAREHOUSE-гейт
  (get_map_type()==WAREHOUSE), иначе dense рушится −40..53%. Как dijkstra_random_only/warehouse-гейты.

## Свод масштаба congestion-presence (все базы)
| карта/база | Δ congestion-λopt |
|---|---|
| fulfill-A флагман (STEP file-GG real delay) | **+3.4%** (λ4, подтверждён) |
| maze (dense) | +4.1% (λ2) |
| room (dense) | −6..13% |
| simple/tunnel/rand (dense) | −37..−76% (катастрофа) |
→ Рычаг ТОЛЬКО warehouse (+maze слабо). Нужен map-type гейт при шипе.

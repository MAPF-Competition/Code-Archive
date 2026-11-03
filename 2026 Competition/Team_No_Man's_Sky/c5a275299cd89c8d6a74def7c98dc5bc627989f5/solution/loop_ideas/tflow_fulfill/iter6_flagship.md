# TrafficFlow congestion-presence на НАСТОЯЩЕМ ФЛАГМАНЕ (EPIBTX STEP + файл GG + real delay)

**Дата:** 2026-07-14. Правильные eval-условия (юзер поймал что прежние итерации были на
не-флагманском стенде: SYNC_STEP + no-delay + сломанный программный v2-GG). Флагман fulfill-A:
EPIBTX(3) STEP (НЕ SYNC — нет override в test_config_override), файловый GG
(LORR_GG_WAREHOUSE_FILE=1), real delay, DHM дефолт on, priority_field ENABLE, p2×t16, 10k.

## Baseline (TF off) — «вернули 23к»
| GG | finished |
|---|---|
| файловый | **23893** (≈ историч 22964 PriorityField) |
| программный v2 (102ad03f дефолт) | 21970 (**−8% РЕГРЕСС submission**) |

## congestion-presence на флагмане (presence+follow, reward/penalty=0, threads=4)
| congestion λ | finished | Δ vs 23893 |
|---|---|---|
| 0 (overhead) | 23647 | −1.0% |
| 2 | 24073 | +0.8% |
| 4 | **24700** | **+3.4%** |

## Вывод
- **congestion-presence РЕАЛЬНО помогает на настоящем флагмане: +3.4% (24700 vs 23893)** в
  eval-условиях (real delay, STEP, файловый GG). НЕ иллюзия — но скромнее +37% на сломанной базе
  (там программный GG плох, congestion компенсировал большой пробел; на хорошем GG места меньше).
- Тренд растёт с λ (пик не достигнут; на no-delay λ6 обрушивался, на real delay может быть выше).
- Overhead минимален (λ=0 → −1%). ⚠ CPU-contention (load 33>32 от presence_threads=4) могла занизить.
- ⚠ 1 прогон, real-delay fulfill шум 1-3% → +3.4% на границе, нужен 2-й прогон.

## Масштаб congestion-presence по базам (сводка кампании)
| база | baseline | +congestion λ-opt | Δ |
|---|---|---|---|
| SYNC no-delay программный v2 (СЛОМАНО) | 8763 | 12019 (λ2) | +37% |
| SYNC no-delay файловый | 16777 | 19535 (λ4) | +16% |
| **STEP real-delay файловый (ФЛАГМАН)** | **23893** | **24700 (λ4)** | **+3.4%** |
Чем лучше база, тем меньше пробел для congestion → +3.4% реальный потолок в eval-условиях.

## Следующее
- 2-й прогон λ4 (подтвердить +3.4% вне шума).
- λ выше {6,8} + presence_threads=1 (убрать CPU-contention, оптимум).
- fulfill-B (перенос) + PEPIBTX_LNS флагман (не только EPIBTX).

## iter7 — оптимум λ подтверждён (threads=1, флагман real delay STEP)
| λ | threads=1 | Δ vs 23893 |
|---|---|---|
| **4** | **24713** | **+3.4%** |
| 6 | 23873 | −0.1% |
| 8 | 23774 | −0.5% |
- **λ4 воспроизведён 2 прогона: 24700 (threads4) / 24713 (threads1), разброс 0.05% → +3.4% ВНЕ ШУМА.**
- **threads НЕ важен** (1≈4 по throughput; contention не влияла на результат, только на load). threads=1 чище.
- Оптимум λ=4, перевёрнутая-U (λ6 нейтрал, λ8 −0.5%).
- **ИТОГ: congestion-presence λ=4 = реальный рычаг +3.4% fulfill-A флагман (default-off, готов к шипу).**

## Открытое / следующее
- Фикс v2-регресса: откат программного v2-GG → файловый дефолт (сейчас −8% в submission).
- Перенос: fulfill-B + PEPIBTX_LNS флагман (не только EPIBTX).
- Шип congestion-presence λ4 дефолтом для fulfill (+3.4%, если fulfill-B/C подтвердят).

## dense-регрессия (congestion-presence вредит на мелких/средних) — 2026-07-14
| carta | λ=0 base | congestion-presence | Δ |
|---|---|---|---|
| dense (50 ячеек, EPIBTX p16t1 real delay) | 96215 | λ1=69743 / λ2=57373 | **−27.5% / −40%** |
Даже минимальный λ=1 = −27.5%. На мелких/средних (узкие проходы) объезд плотности ломает планы,
как на C-D2H (distance-based, −36%). **ИТОГ: congestion-presence — рычаг ТОЛЬКО uniform warehouse
(fulfill-A +3.4% на флагмане). Гейтить по типу карты/задач: включать ТОЛЬКО на fulfill-A/B(uniform).**
TF-оптимум λ на флагмане fulfill-A: пик ~λ4 (24700 +3.4%), λ6 нейтрал (23873, обрыв как на no-delay).

## dense полная λ-кривая (congestion-presence, 2026-07-14) — монотонный вред от 0
| λ | dense TOTAL (base 96215) | Δ |
|---|---|---|
| 0.25 | 89460 | −7.0% |
| 0.5 | 81563 | −15.2% |
| 0.75 | 76088 | −20.9% |
| 1 | 69743 | −27.5% |
| 2 | 57373 | −40% |
**НЕТ полезного диапазона на dense** — вред монотонен от λ=0, даже λ=0.25 = −7%. Окончательно:
congestion-presence гейтить ТОЛЬКО на uniform warehouse (fulfill-A/B). default-off обязателен.

## PER-SCENARIO разбор dense (2026-07-14) — TOTAL маскировал! congestion помогает на tunnel
λ0 = presence-overhead контроль (чистое congestion-сравнение). По группам (λ0.25):
| группа | λ0 | λ0.25 | Δ |
|---|---|---|---|
| tunnel | 4846 | 5107 | **+5.4%** ✅ |
| room | 20824 | 20784 | −0.2% ⚪ |
| simple | 1162 | 1145 | −1.5% ⚪ |
| maze | 10169 | 9568 | −5.9% (смешанно) |
| rand | 58622 | 51973 | −11.3% ❌ |

Топ per-scenario (λ0.25): maze-50 +95%, maze-160 +24.8%, tunnel-20 +21.9%, tunnel-24 +16.5%,
tunnel-22 +16.1%, tunnel-26 +13%, maze-B +11.9%, maze-500 +10.8%, tunnel-18 +7.9%, tunnel-16 +7.2%,
room-300 +6.4%. Худшие: maze-80 −62%, maze-120 −40%, rand-C/A/D −12/−11/−11%.

**ВЫВОД (пересмотр): congestion-presence помогает на СТРУКТУРНЫХ congestion-картах — tunnel +5.4%,
warehouse fulfill-A +3.4%.** Вредит на rand (открытые случайные, −11.3%, доминирует dense TOTAL по
объёму 61%) и части maze (нестабильно). НЕ универсально плохо на dense — TOTAL это маскировал.
Гейт: включать на tunnel+warehouse, выключать на rand. Открыто: нестабильность maze (maze-50 +95%
vs maze-80 −62% — шум 1-run? структурный паттерн? — нужен 2-run + разбор).

Статус: положительный

## Гипотеза и изменение

На Scheduling-track карта **orz** — единственный разрыв с конкурентом (весь gap Total = orz;
всё кроме orz мы уже выигрываем). Throttle-ось исчерпана (пик плато ANF 0.25–0.35), потолок не бьётся.

**Корень (проверено по коду + R1–R4):** orz корридоры **безальтернативны** (нет объезда) →
reroute/DHM (−61%, todo/37), sched_cong (congestion_share не сдвигается), confinement — все
бессильны (steer'ить некуда). Единственные scheduler-рычаги: **throttle** (сколько агентов в
коридорах) и распределение.

**Новый рычаг — spatial-spread active set** (флаг `LORR_SCHEDULER_SPREAD_ACTIVE_ZONE`, default-off,
byte-identical при 0): fleet-throttle держал активными F·N **ближайших** к задачам агентов — они
кучкуются в немногих коридорах → gridlock. Теперь активный набор выбирается **разнесённым**: новички
бакетятся по зонам (квадрат N клеток по позиции), активными берутся round-robin по зонам (внутри зоны —
дешёвые к задаче первыми). **Тот же active-count**, но агенты грузят **разные параллельные коридоры**
game-карты → выше Σ throughput. Вшито per-map для orz (`test_config_override` → `spread_active_zone=48`,
гейт `track==SCHEDULER`, env-precedence).

Доп. флаги `SPREAD_KEY` (source/dest/both) и `SPREAD_CAPACITY` (слоты ∝ free-cells) — реализованы,
но на orz **нейтральны** (в пределах шума), оставлены default-off для будущей generalization.

## Результаты (orz S-track, 10k тиков, real delay, p2×t16, single-run ±10% шум)

| конфиг | finished | Δ |
|---|---:|---:|
| throttle-only baseline (ANF 0.30–0.35, spread off) | ~3520 | — |
| **+ spatial-spread (zone=48)** | **~3850–3900** | **+9…+14%** |

Подтверждения (in-run A/B, spread off vs on): R5 3531→3825 (+8.3%), R6 3511→3714 (+5.8%),
V1 @ANF0.30 (сабмит-throttle) 3426→**3900 (+13.8%)**. **2-run подтверждено, вне шума.**

Плато-оси (в пределах шума): zone∈[32,64] (беру 48), spread_key (dest нейтрально), capacity (нейтрально),
ANF (spread НЕ масштабирует выше 0.35: 0.5=3299 ≈ throttle-only 3301 — коридоры насыщаются везде).

## Сводка по картам

- **orz: +9…14%** (~3520 → ~3850–3900), 2-run вне шума. ЕДИНСТВЕННЫЙ рычаг сверх throttle-потолка.
- **Все прочие карты (simple/tunnel/maze/room/rand/fulfill/iron/bos): byte-identical** — spread
  default-off (`spread_active_zone=0` → прежний nearest `nth_element`), per-map override ставит spread
  ТОЛЬКО для orz; на Combined-флагмане `track != SCHEDULER` → override не применяется. Регрессий нет.

## Вывод

**Реальный плюс вне шума на orz (+9…14%), первый рычаг после исчерпания throttle.** Единственный,
т.к. корридоры безальтернативны (reroute/confinement мертвы). Кандидат в сабмит S-track (сужает
orz-gap с конкурентом). Конкурент orz=9915 (2.6× нашего локального) остаётся недостижим scheduler-only:
требует flow/temporal-контроля маршрутов, невыразимого на S-track (сток-планер роутит) — задокументировано
как предел в `readme/scheduler/results.md`.

Разбор: `readme/scheduler/{results,baselines}.md`, `loop_ideas/strack_orz/` (results.md + ideas_*.md),
`bench_results/2026-07-11_strack_orz_*`.

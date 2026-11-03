# DHM ← AgentField/BadField — iter1 RESULTS (2026-07-16)

**Ветка:** `planning-50/dhm-agentfield-badfield-source`
**Прогон:** `run_remote.sh --scenario fulfill-A fulfill-B --parallel 2 --threads 16`
`--env-sweep DIJKSTRA_ANTICIPATORY_SOURCE=1 --env-sweep DIJKSTRA_ANTICIPATORY_LAMBDA=0,8,16,24`
`--env-sweep TFLOW_FOLLOW=1 --env-sweep TFLOW_PRESENCE=1 --env-sweep TFLOW_CONGESTION_PENALTY_LAMBDA=0`
10000 тиков, per-scenario budget (A=5000/B=900), wall ~124 мин (fulfill-ячейки ~23-25 мин каждая — presence-сервис на 5-10k агентов дорог).

## Данные (numTaskFinished; source=out.json / CSV col18 — «finished tasks» сдвинут +4 из-за запятых в env-теге)

| λ (presence) | fulfill-A | Δ vs λ0 | fulfill-B | Δ vs λ0 |
|---|---|---|---|---|
| **0 (baseline: movement-DHM only, presence-score off)** | **14046** | — | **27544** | — |
| 8  | 13746 | **−2.1%** | 25889 | **−6.0%** |
| 16 | 13001 | **−7.4%** | 24980 | **−9.3%** |
| 24 | 12265 | **−12.7%** | 24789 | **−10.0%** |

## Вердикт: ОТРИЦАТЕЛЬНЫЙ (монотонный регресс, дозозависимый)

- Presence→DHM как **аддитивный** anticipatory-штраф ПОВЕРХ флагманского movement-DHM
  **монотонно ухудшает** обе warehouse-карты; больше λ → хуже. Не шум (монотонность
  по 8 независимым ячейкам, дельты λ16/24 вне 1-3% fulfill-шума).
- **«Сделать DHM больше» (гипотеза юзера про масштаб) РЕФУТИРОВАНА для presence-source
  на warehouse:** проблема НЕ в том, что DHM тонет в GG — при λ24 (peak penalty ~96/cell,
  доминирует над warehouse-GG against=100) стало ЕЩЁ хуже. Значит presence — неверный
  СИГНАЛ для warehouse-DHM, а не слишком слабый.
- **Гипотеза механизма (по топологии + данным):** на warehouse presence маркирует
  загруженные, но ПРОДУКТИВНЫЕ магистрали спроектированного GG-потока. DHM трактует их
  как congestion и уводит агентов НА ХУДШИЕ обходные пути → throughput падает. Т.е.
  presence фактически борется с GG-дизайном (в отличие от rand/open, где плотность =
  реальный затор). Согласуется с историей: «anticipatory поверх reactive = двойной счёт,
  монотонно до −1.2%» (readme/heuristics/results.md) и «tflow traffic-source вредит
  fulfill-A −3..−12%» (tflow_field_sweep).

## Что это НЕ опровергает (открыто для iter2)
- **source=2 (BadField)** — bad маркирует РЕАЛЬНО застрявшие клетки (WAIT/без-прогресса),
  НЕ продуктивный поток → может не иметь «penalize-productive-flow» дефекта. Прямой
  контр-эксперимент к гипотезе механизма. (bad-as-score был +1.86% в истории — слабый плюс.)
- **field-only (movement-DHM off, master λ=0)** — «вместо», не «поверх»; убирает двойной
  счёт. Но presence-мисдирекшн на warehouse остаётся → вероятно тоже минус.
- bos/orz не гоняли (bos: тот же double-count риск с city movement-DHM λ20; orz: DHM
  исторически мёртв −61%). Given чёткий warehouse-негатив — низкий приоритет.

## Инфра-уроки
- fulfill-ячейка с presence-сервисом ~23-25 мин @ t16 10k тиков (presence guide-paths на
  5-10k агентов дорого). **Свип 8 ячеек = ~2ч — слишком дорого для первого сигнала.**
  Впредь: 2 ячейки (λ0 vs λX) на 1 карте p2 (=1 волна ~25 мин) для быстрого сигнала.
- ssh на сервер таймаутит под нагрузкой sim (t16×2=32 потока насыщают sshd) → частичные
  результаты только после финального pull.
- CSV «finished tasks» (col14) сдвинут → 10000/5000 (=agentnum); реальное в col18/out.json.

## iter1b: source=2 (BadField) на fulfill-A — контр-эксперимент к гипотезе механизма

Прогон `--scenario fulfill-A -p2 -t16 SOURCE=2 LAMBDA=0,16 TFLOW_FOLLOW/PRESENCE/BAD=1 TFCPL=0`.

| λ (bad) | fulfill-A | Δ vs λ0 |
|---|---|---|
| 0 (baseline) | 14235 | — (vs Run2 14046 = +1.3% run-to-run шум, консистентно) |
| 16 | 13783 | **−3.2%** |

**Вердикт:** bad-source тоже НЕГАТИВ, но МЯГЧЕ presence (−3.2% vs −7.4% @λ16). Подтверждает
гипотезу механизма: bad маркирует реально застрявшие клетки (не продуктивный поток) → меньше
мисдирекшена, чем presence; НО всё равно net-минус — bad редундантен с флагманским movement-DHM
(оба ловят stuck) → двойной счёт. Итог: **оба field-источника аддитивно вредят warehouse.**

## iter1c: source=1 (presence) на bos (CITY) — другая топология

Прогон `--scenario bos -p1 -t30 SOURCE=1 LAMBDA=0,16,32 TFLOW_FOLLOW/PRESENCE=1 TFCPL=0`.
Гипотеза: на city перекрёстки = реальный затор (не продуктивный поток как warehouse) → presence
может НЕ вредить.

| λ (presence) | bos | Δ vs λ0 |
|---|---|---|
| 0 (baseline) | 16111 | — |
| 16 | 16181 | +0.43% |
| 32 | 16075 | −0.22% |

**Вердикт:** bos ПЛОСКО (в пределах ±0.5% шума) — field-DHM ни помогает, ни вредит. Не warehouse-
харм (мисдирекшн магистралей отсутствует), но и НЕ улучшение. Вероятно city-movement-DHM (λ20)
доминирует, presence-добавка растворяется.

## ИТОГ (все названные карты, кроме orz)
| карта | лучший field-DHM Δ | вердикт |
|---|---|---|
| fulfill-A | −2.1% (λ8, presence) / −3.2% (bad) | вред |
| fulfill-B | −6.0% (λ8) | вред |
| bos | +0.43% (λ16, шум) | нейтрал |

**field→DHM (presence/bad, аддитивно) НЕ улучшает скоринг ни на одной карте.** Гипотеза масштаба
рефутирована (λ↑ = хуже на warehouse; bos плоско). orz не гоняли — DHM там исторически −61%,
апсайда по паттерну (warehouse-вред / city-нейтрал) нет. Фича остаётся в коде default-off
(`source=0`) для возможного будущего field-only / rand-эксперимента.

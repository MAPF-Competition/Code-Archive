Статус: отрицательный

## Гипотеза
DHM (congestion-Дейкстра) должен строить расстояния по полям TrafficFlow —
AgentField (`presence_`, плотность агентов) / BadField (`bad_`, история WAIT/без-прогресса) —
вместо/дополнительно к `movement_heatmap` (WAIT-stuck executor'а). Т.е. «вместо пути через
TrafficFlow строим дистанции». Опасение юзера: DHM-штраф тонет в GG-весах → нужен больший масштаб.

## Изменение (default-off, reversible)
Новое поле `EpibtxConfig::dijkstra_anticipatory_source` (env `LORR_EPIBTX_DIJKSTRA_ANTICIPATORY_SOURCE`):
- 0 TRAFFIC (default) — прежнее поведение (best-response traffic_).
- 1 PRESENCE — AgentField из снимка `get_epibtx_tflow()`.
- 2 BAD — BadField из того же снимка.
- 3 PRESENCE+BAD — сумма нормированных.

DHM-Дейкстра берёт per-cell congestion из выбранного источника (переиспользует anticipatory-
слой: feed в recompute + consume-гейт source-агностичны). Снимок публикует presence/bad, когда
field-DHM их запрашивает. Ревью (агент): компилируется, default-off (source=0) байт-в-байт,
потокобезопасно, гейты консистентны. Компиляция подтверждена на сервере (smoke rc=0).

## Результаты (numTaskFinished, 10000 тиков, per-scenario budget)

### fulfill-A/B — source=1 presence, аддитивно поверх movement-DHM (presence-score off), λ-свип
| λ | fulfill-A | Δ | fulfill-B | Δ |
|---|---|---|---|---|
| 0 (baseline) | 14046 | — | 27544 | — |
| 8  | 13746 | −2.1% | 25889 | −6.0% |
| 16 | 13001 | −7.4% | 24980 | −9.3% |
| 24 | 12265 | −12.7% | 24789 | −10.0% |

### fulfill-A — source=2 bad
| λ | fulfill-A | Δ |
|---|---|---|
| 0 (baseline) | 14235 | — |
| 16 | 13783 | −3.2% |

### bos (CITY) — source=1 presence
| λ | bos | Δ |
|---|---|---|
| 0 (baseline) | 16111 | — |
| 16 | 16181 | +0.43% (шум) |
| 32 | 16075 | −0.22% (шум) |

## Вывод
- **Оба field-источника аддитивно ВРЕДЯТ warehouse, дозозависимо** (fulfill-A −12.7%@λ24,
  fulfill-B −10.0%@λ24; bad −3.2%@λ16). Не шум (монотонность по свипу).
- **Гипотеза масштаба РЕФУТИРОВАНА:** больший λ (penalty доминирует над GG-весами) делает ХУЖЕ →
  presence — неверный СИГНАЛ для warehouse-DHM (маркирует продуктивные GG-магистрали как затор →
  мисдирекшн), а не слишком слабый. bad мягче (не продуктивный поток), но редундантен с movement-DHM.
- **bos (city) ПЛОСКО** (±0.5% шум) — field-DHM ни помогает, ни вредит (city-movement-DHM λ20
  доминирует, presence-добавка растворяется). **Ни одна карта не улучшилась.**

## Выводы (что вычёркиваем)
- Аддитивный field→DHM (presence/bad) на warehouse — тупик (совпадает с историей «anticipatory
  поверх reactive = двойной счёт» и «tflow traffic-source вредит fulfill»).
- Не тестировали (низкий приоритет, low-probability): field-only (replace movement-DHM),
  source=3 (both), radius-разлёт, orz (DHM исторически −61%).

Сырьё: `loop_ideas/dhm_field_source/iter1_results.md`. Код default-off — main не затронут.

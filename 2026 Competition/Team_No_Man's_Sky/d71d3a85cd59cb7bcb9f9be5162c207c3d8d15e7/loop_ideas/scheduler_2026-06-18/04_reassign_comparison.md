# [04] Сравнение task reassignment on/off — все шедулеры

`enable_reassign` (env `LORR_SCHEDULER_REASSIGN`, дефолт on). Механика: задача переотдаётся другому
агенту только пока владелец не прошёл первый waypoint (`idx_next_loc==0`) и далёк (Manhattan>2);
гард about-to-open + reassign_cap=3000. Единый код в `prepare_robots_and_task_pool` → работает для
всех 8 straple-шедулеров (DEFAULT — passthrough, reassign для него no-op, исключён).

## dense (Σ8, EPIBTX/PRIORITY_TPG/GG ENABLE, 10k, p16×t1)
| scheduler | reassign **OFF** | reassign **ON** | Δ |
|---|--:|--:|--:|
| CONGESTION_GREEDY | 39451 | 51425 | **+30.4%** |
| GREEDY | 43058 | 51749 | **+20.2%** |
| SSP_GREEDY | 40440 | 48541 | **+20.0%** |
| HUNGARIAN_GREEDY | 44911 | 51538 | +14.8% |
| LNS | 45755 | 50845 | +11.1% |
| TOPK_HUNGARIAN_GREEDY | 46992 | **51895** | +10.4% |
| MULTI_GREEDY | 47185 | 51773 | +9.7% |
| LNS2 | 42558 | 43955 | +3.3% |

### Выводы (dense)
- Reassign помогает ВСЕМ (+3%…+30%), нигде не вредит → дефолт `enable_reassign=true` обоснован.
- Доминирующий рычаг: с ON все (кроме SSP/LNS2) сходятся к ~51000-51900 — выбор шедулера почти не
  важен. С OFF разброс огромный (39451-47185) — тут качество шедулера решает.
- Больше всех выигрывают «липкие» жадные (CONGESTION +30%, GREEDY +20%, SSP +20%): без reassign
  крепят задачу за первым агентом; reassign отдаёт ближе стоящему → меньше холостого пробега.
- Лучший с ON: TOPK_HUNGARIAN (51895, флагман). Меньше всех тронут LNS2 (+3.3%).

## fulfill-A (10k агентов, WAREHOUSE, EPIBTX/PRIORITY_TPG/GG ENABLE, 10k тиков, p2×t16)
finished (1 карта, не Σ):
| scheduler | reassign OFF | reassign ON | Δ |
|---|--:|--:|--:|
| TOPK_HUNGARIAN_GREEDY | 12659 | 19824 | **+56.6%** |
| LNS | 12632 | 19063 | **+50.9%** |
| SSP_GREEDY | 13186 | 18984 | +44.0% |
| GREEDY | 13890 | 19576 | +40.9% |
| HUNGARIAN_GREEDY | 14164 | 19484 | +37.6% |
| CONGESTION_GREEDY | 12932 | 17490 | +35.3% |
| MULTI_GREEDY | 15804 | 19519 | +23.5% |
| LNS2 | 12336 | 14395 | +16.7% |

### Выводы (fulfill-A)
- Reassign на fulfill-A **ещё важнее**, чем на dense (+17%…+57% vs +3%…+30%): большая карта,
  длинные пробеги → переотдача задачи ближнему агенту экономит много пути.
- Все 16 ячеек **без крашей** — `reassign_cap=3000` предотвратил budget-коллапс (на 10k агентах
  reassign делает ~весь флот «свободным», без cap был бы −80%).
- С ON шедулеры сходятся к ~19000-19800 (CONGESTION 17490, LNS2 14395 ниже). Лучший: TOPK ON=19824.

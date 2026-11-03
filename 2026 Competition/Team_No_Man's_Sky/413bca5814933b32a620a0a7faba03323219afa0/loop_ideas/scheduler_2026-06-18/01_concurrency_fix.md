# [01] Concurrency-фикс LNS / LNS2 (segfault + hang)

## Симптомы (dense, EPIBTX/GG ENABLE, 10k)
- **LNS на rand-B**: 0 finished, exit 0, wall 1008s (полный прогон, ноль доставок — hang).
- **LNS2 на rand-D**: exit 139 (SIGSEGV), ~8.6s.

## Корень (верифицировано)
Class-static warm-start (`LnsScheduler::persistent_assignment`, `Lns2Scheduler::persistent_assignment` +
`persistent_position`) мутируется **двумя потоками одновременно без синхронизации**:
- BACKGROUND AsyncScheduler worker (`scheduler_dispatch.cpp:~496`),
- синхронный seed (`scheduler_dispatch.cpp:~684`, когда результат worker'а ещё не готов).

Оба зовут `get_impl` → `update()/warm_start()/solve()`, которые `clear()/erase()/insert()` на одном
`unordered_map` → порча bucket-цепочки:
- **LNS**: итератор в `warm_start` (`for it=begin; it!=end; erase`) никогда не доходит до `end()` →
  бесконечный спин (rand-B: 0 fin, 1008s).
- **LNS2**: heap corruption → segfault. `addr2line` по FATAL-backtrace: `Lns2Scheduler::lns_loop_single`
  внутри инлайненного `std::find` (`equal_to<uint32_t>`), на worker-потоке. rand-D.

reassignment_rate тут плоский — это НЕ churn, именно гонка на статиках.

## Фикс
Класс-статик `std::mutex persistent_mutex_` в обоих шедулерах; `lock_guard` вокруг коротких
операций со статиками (clear / итерация warm-start / save). Тяжёлый `lns_loop` — без лока.
LNS: 4 lock-сайта, LNS2: 6. Поведение DEFAULT-режима не меняется (неконтендед лок).

## Верификация (dense Σ8, 16 ячеек, все exit=0)
| | до фикса | после фикса |
|---|--:|--:|
| LNS rand-B | 0 / 1008s hang | **5128** / 104s |
| LNS2 rand-D | crash exit139 | **10109** / 89s |
| LNS Σ8 | (битый) | 47601 |
| LNS2 Σ8 | (битый) | 41904 |

Остальные карты — без регрессии (мьютекс держится микросекунды). Закоммичено в составе `66e3864c`.

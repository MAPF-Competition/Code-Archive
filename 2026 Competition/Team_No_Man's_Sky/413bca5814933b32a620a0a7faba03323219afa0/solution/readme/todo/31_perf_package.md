# Perf-пакет: свободные мс → LNS-свипы на budget-bound картах

**Приоритет P2 — надёжные, но умеренные выигрыши.** Причинная цепочка: EPIBTX_LNS/
PEPIBTX_LNS budget-bound → каждая срезанная мс init/threading = свипы = finished.
Профиль (perf-loop): solve_loop 56.6% (scatter), seed 17.4%, init 11%×2 (op_inherit).
Механизмы: [perf draft](../../../loop_ideas/idea_campaign_2026-07-02/drafts/perf_draft.md).
Мёртвые оси: SIMD/prefetch/-march (нули), occ-bitset, DP-sharing (−27%).

## Состав (порядок = ранжирование драфта)

| # | Идея | Флаг | Эффект-цель | Статус |
|---|---|---|---|---|
| 1 | PERF-02 unbias-light: recompute только biased-рядов (`inherited_seed_[r]!=0`), без rebuild путей/pos_to_robot; авто-fallback при динамических objective-входах | `LORR_EPIBTX_UNBIAS_LIGHT` | −до 1×init/boundary (fulfill +0.5-1.5%) | нет |
| 2 | PERF-01+05 flat op-paths + node-memo: плоский стор путей (убрать ~750k×2 malloc/free на fulfill-boundary) + memo по `robots[r].node` (стоячие 30-50%) | `LORR_EPIBTX_FLAT_OP_PATHS`, `_PATH_MEMO` | init −20-50% fulfill/iron | нет |
| 3 | PERF-13 thread pool за `launch_threads` (парковка вместо spawn/join 3-5×/boundary) | `LORR_THREAD_POOL` | 1-5ms/boundary fulfill/iron | нет |
| 4 | PERF-09 u16 owner-ids в used_pos/used_edge (fulfill edge 3.4MB>L2 → 1.7MB) | `LORR_EPIBTX_RESV_U16` | fulfill +1-3% ЕСЛИ miss-bound (occ-bitset урок: может быть 0) | нет |
| 5 | PERF-06/07 config/clock hoists (снапшот гейтов в члены + countdown вместо per-agent get_now) | `LORR_EPIBTX_TIME_CHECK_STRIDE` и др. | 1-3% solve-time везде | нет |
| 6 | PERF-03 sparse pos_to_robot reset (O(N) вместо O(map): iron 2×13.6MB memset/boundary) | — (byte-identical) | iron/orz init | нет |
| 7 | PERF-17 construct-fraction: cap постройки α×window → гарантированное LNS-окно | `LORR_PEPIBTX_CONSTRUCT_FRACTION` | rand-STEP | нет |

## Тест

Метод perf-loop: within-run `--env-sweep FLAG=0,1` finished (dense Σ8 ±0.5% floor /
fulfill p4×t16); byte-identity сначала на dense, потом эффект на fulfill/iron.
solve_ms между прогонами шумит ±15% — верить только within-run.

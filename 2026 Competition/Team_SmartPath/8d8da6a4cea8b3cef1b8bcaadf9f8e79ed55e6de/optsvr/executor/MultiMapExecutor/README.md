# MultiMapExecutor backend map

This directory is integrated into `MAIN2026` as `executor_mode=14`.
Set `OPT_EXECUTOR_MODE=14` to use the portfolio on any supported map.
`MultiMapExecutor` owns the selected backend, so its TPG and prediction state
remain isolated from the public `Executor` and from the other executor modes.

`MultiMapExecutor.cpp` owns the mode facade.
`ExecutorFactory.cpp` selects exactly one backend for an evaluation instance.

| Runtime key | Source file | Preserved source |
|---|---|---|
| `w` | `w.cpp` | `f5da724` for all warehouse instances |
| `s` | `s.cpp` | `ca5119c` |
| `B`, `m`, `o` | `b_m_o.cpp` | `e73dae1` |
| `r`, agents > 300 | `r_rand.cpp` | downloaded random backend |
| `r`, agents <= 300, max counter <= 5 | `r_room_a.cpp` | downloaded room-A backend |
| `r`, agents <= 300, max counter > 5 | `r_room_b.cpp` | `355fc6c` room-B backend |

The code between each `BEGIN` and `END` marker is the preserved algorithm
block. Keep factory glue outside those markers so source-equivalence checks
remain straightforward.

All official map families are accepted. Unknown prefixes use the conservative
`B/m/o` backend as the factory fallback.

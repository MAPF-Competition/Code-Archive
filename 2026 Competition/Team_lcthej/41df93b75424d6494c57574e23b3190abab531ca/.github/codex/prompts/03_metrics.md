Add or review lightweight metrics only.

Requirements:
- Metrics are disabled unless `LORR_METRICS_ENABLE=1`.
- Hot-loop output is bounded by `LORR_METRICS_INTERVAL` or a stricter mechanism.
- Metrics use line-oriented machine-readable output under `LORR_METRICS_PATH` or a safe local default when explicitly enabled.
- Capture scheduler, planner, executor runtimes and fallback counts where wrappers make that safe.
- Capture accessible mechanism fields: completed tasks, staged-action empty/mean length, GO/STOP, delayed/free-agent/open-task metrics.

Forbidden changes:
- Do not modify protected default implementation files.
- Do not enable logging by default.
- Do not add unbounded per-tick logging.
- Do not implement scheduler, planner, executor, or ML candidates.

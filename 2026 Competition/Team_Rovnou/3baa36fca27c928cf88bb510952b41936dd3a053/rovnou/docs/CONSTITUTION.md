# rovnou Constitution

1. Resolve configuration once at episode start, then pass immutable values.
2. Keep core headers framework-free and stdlib-only.
3. Keep every mutable field single-writer, or document the exception in interfaces.
4. Use deterministic seeds and fixed reductions; no global RNG.
5. Use fork-join parallelism only. No cross-call worker lifetime.
6. Ship every module with counters and a kill criterion.
7. Keep rovnou default-off until per-map gates pass.

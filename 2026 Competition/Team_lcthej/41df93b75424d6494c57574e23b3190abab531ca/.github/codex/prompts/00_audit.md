Audit this LoRR repository for release and baseline-parity risks.

Scope:
- Find default-enabled experimental paths.
- Find environment-variable defaults that alter no-env behavior.
- Find protected Start-Kit file modifications.
- Find nonportable build flags or runtime dependencies that may fail without internet.
- Find tests or reports that claim parity without paired comparison.

Rules:
- Do not edit code.
- Use real repo-root-relative paths only.
- Treat protected-file edits, unsafe no-env differences, and unguarded executor semantics as P0.
- Produce a concise audit with exact paths, observed evidence, and recommended next patch.
- When uncertain, mark the risk as unresolved and return baseline-first guidance.

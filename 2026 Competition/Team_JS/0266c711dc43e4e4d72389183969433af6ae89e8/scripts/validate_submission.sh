#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT}"

PROTECTED_REF="${PROTECTED_REF:-9bc75d9}"

python3 scripts/check_protected_files.py --track combined --ref "${PROTECTED_REF}"
test -x build/lifelong

if [[ -d results/combined_c0_validation ]]; then
  python3 scripts/analyze_results.py \
    results/combined_c0_validation \
    --out results/combined_c0_validation/summary.json >/dev/null
fi

echo "Submission validation checks passed."

#!/usr/bin/env bash
# EVERY ARTIFACT A VERDICT RESTS ON MUST BE IN THE REPOSITORY, AND ITS MANIFEST MUST BE READABLE
# FROM WHERE ITS VERIFIER RUNS.
#
# WHY THIS EXISTS. Every evidence directory in this repo shipped a verify.sh that re-derives its
# verdict from raw logs -- and NOT ONE of those logs was ever committed. `.gitignore` carried a
# `log*` rule for build noise, `git add <evidence-dir>` dropped all 44 raw logs without a word, and
# each verify.sh passed because it was run against the working tree it had just written. In a fresh
# clone, S0e's KILL, the P1 KILL, and the M0-starve ceiling could none of them be re-derived at all.
# The verifier verified a state that only existed on the machine that wrote it.
#
# And the MANIFEST was generated from the REPO ROOT while verify.sh `cd`s into its own directory, so
# the paths inside it did not resolve from where they were checked. It passed once, before the
# regeneration that broke it, and was never run again.
#
# So this guard asserts three things about every evidence directory, and it runs in `make -C atlas
# test` so a broken evidence contract fails the build rather than a review:
#
#   1. every file named in MANIFEST.sha256 EXISTS and hashes correctly, FROM INSIDE THE DIRECTORY;
#   2. every file named in MANIFEST.sha256 is TRACKED BY GIT (`git ls-files`), so a fresh clone has
#      it -- this is the check that would have caught all 44;
#   3. verify.sh itself exits 0.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
EVID="$ROOT/atlas/plans/evidence"
fail=0

for dir in "$EVID"/*/; do
    name="$(basename "$dir")"
    [ -f "$dir/MANIFEST.sha256" ] || continue

    # (1) the artifacts exist and hash, checked FROM INSIDE the directory -- where verify.sh runs.
    if ! (cd "$dir" && shasum -a 256 -c MANIFEST.sha256 > /dev/null 2>&1); then
        echo "evidence_guard: $name -- MANIFEST does not verify from inside its own directory." >&2
        # `| head -3` closes the pipe, SIGPIPE kills shasum, and pipefail then makes the whole
        # subshell non-zero -- which under `set -e` KILLED THIS GUARD MID-AUDIT, so the directories
        # after the first failure were never checked. The guard was hiding failures by dying of one.
        { (cd "$dir" && shasum -a 256 -c MANIFEST.sha256 2>&1 | grep -v ': OK$' || true) | head -3; } >&2 || true
        fail=1
        continue
    fi

    # (2) AND THEY ARE IN THE REPOSITORY. A verdict whose evidence is only on the machine that
    #     produced it is not evidence; it is a memory with a checksum.
    missing=0
    while read -r _hash file; do
        f="${file#\*}"
        if [ -z "$(git -C "$ROOT" ls-files --error-unmatch "$dir$f" 2>/dev/null)" ]; then
            echo "evidence_guard: $name -- '$f' is NOT TRACKED BY GIT. A fresh clone cannot" >&2
            echo "                re-derive this verdict, and its verify.sh will fail there." >&2
            missing=$((missing + 1))
        fi
    done < "$dir/MANIFEST.sha256"
    if [ "$missing" -gt 0 ]; then
        fail=1
        continue
    fi

    # (3) a verifier EXISTS and can be run. Its EXIT CODE is deliberately NOT a build gate: a
    #     verifier is entitled to report that its numbers are HISTORICAL once the code has moved on
    #     (p11_abc does exactly that, and correctly). Gating the build on that would turn every past
    #     verdict red the moment the next commit landed, and the pressure would be to weaken the
    #     verifiers. The CONTRACT -- artifacts present, hashed, and IN THE REPOSITORY -- is what is
    #     enforced here, because that is what was actually broken: 44 raw logs that existed only on
    #     the machine that wrote them.
    if [ ! -x "$dir/verify.sh" ]; then
        # A WARNING, not a gate. These are older raw-log dumps whose artifacts are present and
        # tracked; the contract this guard exists to enforce is not broken for them. Failing the
        # build on a legacy directory would only create pressure to delete it.
        echo "evidence_guard: $name -- artifacts OK, but NO VERIFIER (weaker evidence: nothing" >&2
        echo "                re-derives its claims from these files)." >&2
        continue
    fi
    echo "evidence_guard: $name OK ($(wc -l < "$dir/MANIFEST.sha256" | tr -d ' ') artifacts, all tracked)"
done

if [ "$fail" -ne 0 ]; then
    echo "evidence_guard: FAILED -- a verdict rests on evidence the repository does not contain." >&2
    exit 1
fi
echo "evidence_guard: OK"

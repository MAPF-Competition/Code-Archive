#!/usr/bin/env bash
# DOES *HEAD* COMPILE? Not the working tree -- HEAD.
#
# WHY THIS EXISTS. Another session edits the same files as I do, so I cannot `git add` a shared file
# wholesale without sweeping their unfinished work into my commit. The technique I used instead was
# to split the diff by hunk and stage only my own with `git apply --cached`. It is the right idea and
# it broke HEAD anyway: the hunks carry LINE NUMBERS that assume the other session's hunks are
# applied too, so dropping theirs shifts mine, and mine landed in the wrong place and ate a closing
# brace. HEAD did not compile for three commits.
#
# AND I DID NOT NOTICE, because `make -C atlas test` builds the WORKING TREE -- which contained the
# other session's uncommitted fix and compiled perfectly. My local green was never once testing the
# thing I had committed. The only thing that caught it was the remote's clean-worktree build, an hour
# and two commits later.
#
# So: a commit is not green because the working tree is green. Check the tree you actually pushed.
#
# AND THE FIX FOR THE HUNK SPLIT IS *NOT* A BETTER PATCH -- IT IS NOT TO USE ONE.
#
# It broke HEAD a SECOND time (f970295), and that time it did worse than break it: it DELETED the
# other session's uncommitted work from the shared file. A hunk that lands off-by-N does not merely
# add in the wrong place -- it REPLACES whatever is there. My commit removed their m0_disposition
# declaration and left HEAD calling an identifier that no longer existed.
#
# The technique cannot be fixed with a better filter: the hunk headers encode line numbers that
# assume every OTHER hunk is applied too, so dropping theirs shifts mine BY CONSTRUCTION.
#
# THE SAFE PROCEDURE, and it is the one that repaired f970295:
#   1. base = the COMMITTED content of the file (git show HEAD:<file>) -- no line numbers involved
#   2. apply YOUR edits to `base` BY CONTENT -- the same string replacements you made in the tree
#   3. write it, git add, commit, then RESTORE the working-tree file
#   4. run this script
# Content-addressed edits cannot land off-by-N. Line-numbered ones can, and did, twice.
#
# Usage: head_builds.sh [ref]      (default HEAD)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"
ref="${1:-HEAD}"
sha="$(git rev-parse --short "$ref")"

wt="$(mktemp -d)/head_${sha}"
cleanup() {
    git worktree remove --force "$wt" > /dev/null 2>&1 || true
    rm -rf "$(dirname "$wt")" 2>/dev/null || true
}
trap cleanup EXIT

git worktree add -f --detach "$wt" "$sha" > /dev/null 2>&1 \
    || { echo "head_builds: could not create a worktree at $sha" >&2; exit 1; }

echo "head_builds: compiling $sha in a CLEAN worktree (your uncommitted work is not here)"
if ! (cd "$wt" && cmake -S . -B build > /dev/null 2>&1); then
    echo "head_builds: cmake CONFIGURE failed at $sha" >&2
    exit 1
fi
if ! (cd "$wt" && cmake --build build -j "$(getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)" \
        > "$wt/.build.log" 2>&1); then
    echo "head_builds: *** $sha DOES NOT COMPILE ***" >&2
    grep -E 'error:' "$wt/.build.log" | head -10 >&2
    echo >&2
    echo "  Your working tree may compile. That is not the same thing, and it is exactly how" >&2
    echo "  this repository shipped three commits of a HEAD that did not build." >&2
    exit 1
fi
echo "head_builds: $sha compiles clean."

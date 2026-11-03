#!/usr/bin/env bash
# Run a registered sweep ON THE REMOTE, with a provenance chain that actually closes.
#
# Usage: remote_sweep.sh <arm-label> <ticks> [env assignments...]
#
# WHY THIS EXISTS, and it is the third time this class of bug has been caught:
#
#   THE REMOTE IS NOT A GIT REPOSITORY. `make remote-push` is an rsync. So the src_commit/src_dirty
#   stamp added to run_instance.sh -- which shells out to `git rev-parse` -- resolves to
#   `unknown` and `0` there: git fails, `wc -l` of nothing is zero, and the run reports a CLEAN
#   TREE because there was no tree to read. A gate that passes because it read nothing is the
#   failure mode behind the empty-instance comparison, the `grep -l` that died of finding nothing,
#   and the verify.sh that verified a state only its own machine had.
#
#   And the [BUILD] stamp cannot stand in for it: it is baked at CMAKE CONFIGURE time, so it names
#   whatever was checked out when the build directory was configured, not what was compiled.
#   Evidence was filed under commit e496358 carrying logs stamped 092788b, built from a dirty tree.
#
# So the chain is closed HERE, on the machine that actually has the history:
#
#   1. the LOCAL tree must be CLEAN. A number measured from uncommitted code cannot be filed
#      against a commit, and refusing is the only honest response.
#   2. the commit is written into atlas/tools/SOURCE_STAMP, which rsync carries to the remote.
#   3. the remote is REBUILT from exactly that tree, so the binary is a function of the commit.
#   4. run_instance.sh reads the stamp -- never `git`, which is not there -- and dies if it is
#      absent. Every log then carries src_commit=<the commit> src_dirty=0 and a bin_sha that ties
#      all of a sweep's rows to ONE binary.
set -euo pipefail

# THE ISOLATION MUST RUN BEFORE ANY ARGUMENT IS READ. It first sat after the arg parse and
# its `shift 2`, so the re-exec forwarded only the LEFTOVER args: the label and the tick
# count were lost, "LORR_ATLAS_PRIO=1" arrived as the TICK COUNT, and the binary aborted
# (SIGABRT, exit 134). A crash that is really an argv bug is the worst kind of evidence.

# --- 0. ISOLATION. TWO SESSIONS SHARE THIS REPO AND THIS REMOTE, AND NEITHER HAS A LOCK. ---------
#
# rsync sends the WORKING TREE, so a concurrent session's uncommitted atlas/Makefile or inc/*.h is
# compiled straight into "my" binary -- and the dirty-tree refusal below correctly stops that, which
# means I cannot measure AT ALL while they are mid-edit. And even with a clean tree, we push to the
# same remote directory: their push landing between my push and my build gives me their binary under
# my stamp.
#
# So measurement runs ISOLATED: a git worktree at MY HEAD (their uncommitted work cannot follow it)
# pushed to a PRIVATE remote directory (their pushes cannot overwrite it). run_instance.sh then
# asserts that the remote's own cmake stamp equals my source stamp, so even this can be checked
# rather than trusted.
#
# ATLAS_ISOLATE=0 opts out (shared remote, the old behaviour).
if [ "${ATLAS_ISOLATE:-1}" = "1" ] && [ -z "${ATLAS_IN_WORKTREE:-}" ]; then
    head_sha="$(git rev-parse HEAD)"
    wt="${ATLAS_WORKTREE:-/tmp/atlas_meas}"
    if [ ! -d "$wt/.git" ] && [ ! -f "$wt/.git" ]; then
        git worktree add -f --detach "$wt" "$head_sha" > /dev/null 2>&1 || {
            echo "isolate: could not create the measurement worktree at $wt" >&2; exit 1; }
    else
        git -C "$wt" checkout -q --detach "$head_sha" 2>/dev/null || true
    fi
    export ATLAS_IN_WORKTREE=1
    export REMOTE_DIR="${REMOTE_DIR:-LORR26_meas}"
    # WHERE THE ARTIFACTS MUST LAND. After the re-exec, $ROOT is the WORKTREE -- so the fetch below
    # would bring the run JSONs home to /tmp/atlas_meas, where nobody looks and nothing draws them.
    # They came back; they were just invisible. Remember the real repository.
    export ATLAS_ORIGIN_ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
    exec bash "$wt/atlas/tools/$(basename "$0")" "$@"
fi
REMOTE_DIR="${REMOTE_DIR:-LORR26_ekusiadadus}"

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

arm="${1:?usage: remote_sweep.sh <arm-label> <ticks> [env...]}"
ticks="${2:?}"
shift 2

REMOTE_HOST="${REMOTE_HOST:-ekusiadadus@ssh.almightty.org}"

REMOTE_DIR="${REMOTE_DIR:-LORR26_ekusiadadus}"


# --- 1. NO UNCOMMITTED CODE, OR THERE IS NOTHING TO FILE THE NUMBER AGAINST --------------------
# THE BINARY IS A FUNCTION OF THE CODE AND THE BUILD FILES -- and of nothing else. A prose document
# under plans/ compiles to nothing, and this branch is shared with other sessions that own such
# files (plans/active.md is not mine to commit and not mine to revert). Refusing on THEIR dirty
# markdown would make the only honest measurement path unusable, and the pressure would be to skip
# the check. So the refusal is scoped to what can actually change the binary -- and everything else
# that is dirty is RECORDED rather than ignored, because a stamp that hides what it excluded is the
# same lie in a smaller font.
build_dirty="$(git status --porcelain --untracked-files=no \
    | awk '{ print $2 }' \
    | grep -E '^(src/|inc/|default_planner/|CMakeLists|compile\.sh|Makefile|atlas/)' \
    | grep -vE '^atlas/(plans|README|RULES|IMPLEMENTATION_PLAN)' || true)"
if [ -n "$build_dirty" ]; then
    n="$(echo "$build_dirty" | wc -l | tr -d ' ')"
    echo "remote_sweep: REFUSING -- $n BUILD-RELEVANT file(s) differ from HEAD." >&2
    echo "  A measurement from uncommitted code cannot be filed as evidence against a commit:" >&2
    echo "  the binary is a function of the tree, and this tree is not in the history. Commit first." >&2
    echo "$build_dirty" | head -5 >&2
    exit 1
fi
commit="$(git rev-parse --short HEAD)"
other_dirty="$(git status --porcelain --untracked-files=no | wc -l | tr -d ' ')"

# --- 2. THE STAMP. Written where rsync will carry it, and read by run_instance.sh on the remote --
printf 'src_commit=%s\nsrc_dirty=0\nnoncode_dirty=%s\n' "$commit" "$other_dirty" \
    > atlas/tools/SOURCE_STAMP

# --- 3. PUSH, AND REBUILD FROM EXACTLY THAT TREE ------------------------------------------------
# THE TRANSPORT IS FLAKY, AND A FLAKY TRANSPORT MUST NOT LOOK LIKE A BUILD FAILURE. The ssh tunnel
# to this host drops rsync mid-transfer (`websocket: bad handshake`, exit 255) while plain ssh keeps
# working -- so a run would report REMOTE BUILD FAILED when nothing was wrong with the build, and
# the honest reading of that message is "your code is broken". It is not. Retry with backoff, and
# say WHICH thing failed.

# TAR-OVER-SSH FALLBACK. rsync opens a SECOND channel and the tunnel to this host cannot sustain it:
# plain ssh answers 7 probes out of 8 while rsync fails 255 every single time. The push is not
# optional -- without it there is nothing to measure -- and `make remote-push` is a protected path I
# may not change. So when rsync will not go, the tree goes over the ONE channel that works.
tar_push() {
    local wtdir; wtdir="$(pwd)"
    tar czf - --exclude=.git --exclude=build --exclude=results --exclude='*.json' \
        -C "$wtdir" . 2>/dev/null \
      | ssh "$REMOTE_HOST" "bash -lc 'mkdir -p ~/$REMOTE_DIR && tar xzf - -C ~/$REMOTE_DIR'" \
      || return 1
    # The stamp rides with it; run_instance.sh refuses to measure without one.
    return 0
}

push_or_die() {
    local i
    for i in 1 2 3; do
        if make remote-push REMOTE_DIR="~/$REMOTE_DIR" > /tmp/.remote_push.$$ 2>&1; then return 0; fi
        echo "  push attempt $i failed (rsync); retrying in $((i * 10))s" >&2
        sleep $((i * 10))
    done
    echo "  rsync will not go. Falling back to tar over the one channel that works." >&2
    if tar_push; then return 0; fi
    echo "REFUSING: neither rsync nor tar could reach the remote. This is the transport," >&2
    echo "  not the code. Nothing was measured." >&2
    exit 2
}
echo "remote_sweep: pushing $commit (clean) and rebuilding..."
push_or_die
# FORCE CMAKE TO RE-CONFIGURE, so the [BUILD] stamp tells the truth.
#
# The stamp is baked at CMAKE CONFIGURE time, not at build time -- which is why run_instance.sh can
# use it to prove the remote compiled MY tree. But a build directory configured ONCE keeps its
# first stamp for ever: the private remote dir was configured at one commit and then reported that
# commit under every later push, so the provenance gate fired on a STALE STAMP rather than on a
# contaminated binary. A gate that fires on something that is not wrong teaches you to ignore it.
#
# Re-configuring costs a few seconds and makes the stamp honest, so the gate can stay hard.
ssh "$REMOTE_HOST" "bash -lc 'cd ~/$REMOTE_DIR && cmake -S . -B build > /dev/null 2>&1'" \
    > /dev/null 2>&1 || true

if ! make remote-build REMOTE_DIR="~/$REMOTE_DIR" > /tmp/.remote_build.$$ 2>&1; then
    if grep -qiE 'rsync|websocket|Connection closed|255|Broken pipe|Connection reset' /tmp/.remote_build.$$; then
        echo "remote_sweep: the TRANSPORT dropped during the build push. Retrying once." >&2
        push_or_die
        if ! make remote-build REMOTE_DIR="~/$REMOTE_DIR" > /tmp/.remote_build.$$ 2>&1; then
            # AND CHECK AGAIN. The first version reported the SECOND failure as "(real)" without
            # re-testing it -- so a tunnel that was down twice in a row was labelled a compiler
            # error. A gate that calls a non-defect a defect teaches you to ignore the gate.
            if grep -qiE 'rsync|websocket|Connection closed|255|Broken pipe|Connection reset' /tmp/.remote_build.$$; then
                # Build IN PLACE over the single ssh channel: the tree is already there.
                if ssh "$REMOTE_HOST" "bash -lc 'cd ~/$REMOTE_DIR && cmake -S . -B build > /dev/null 2>&1 && cmake --build build -j 8 > /dev/null 2>&1'"; then
                    echo "  (built in place over ssh; rsync was unusable)" >&2
                else
                echo "remote_sweep: the TRANSPORT is down (not the build). Nothing was measured." >&2
                    tail -3 /tmp/.remote_build.$$ >&2
                    exit 2
                fi
            fi
            echo "remote_sweep: REMOTE BUILD FAILED (real):" >&2
            grep -iE 'error' /tmp/.remote_build.$$ | head -5 >&2
            exit 1
        fi
    else
        echo "remote_sweep: REMOTE BUILD FAILED (real):" >&2
        grep -iE 'error' /tmp/.remote_build.$$ | head -5 >&2
        exit 1
    fi
fi

# --- 4. SWEEP -----------------------------------------------------------------------------------
# shellcheck disable=SC2029
# DETACHED, for the same reason remote_abba.sh is: this tunnel answers a bare echo but drops a
# LOADED session, and a run held in the foreground dies with it. Detach, poll, and let a dropped
# poll cost a reconnect instead of a sweep.
marker="EXIT_STATUS="
rlog=".sweep_${arm}.log"
# shellcheck disable=SC2029
ssh "$REMOTE_HOST" "bash -lc 'cd ~/$REMOTE_DIR && rm -f $rlog && setsid nohup bash -c \"ATLAS_MAPS=\\\"${ATLAS_MAPS:-}\\\" bash atlas/tools/sweep.sh $arm $ticks $*; echo ${marker}\\\$?\" > $rlog 2>&1 < /dev/null & echo detached'" \
    || { echo "remote_sweep: could not START the sweep. Nothing was measured." >&2; exit 1; }

echo "remote_sweep: '$arm' detached on the remote; polling."
out=""
for _ in $(seq 1 720); do
    sleep 20
    out="$(ssh -o ConnectTimeout=15 "$REMOTE_HOST" "cat ~/$REMOTE_DIR/$rlog 2>/dev/null" 2>/dev/null || true)"
    case "$out" in *"$marker"*) break ;; esac
done
case "$out" in
    *"$marker"*) : ;;
    *) echo "remote_sweep: the sweep did not finish in the poll window. NOT a result." >&2; exit 1 ;;
esac
printf '%s\n' "$out" | grep -v "^$marker"
status="${out##*$marker}"; status="${status%%[!0-9]*}"
[ "$status" = "0" ] || { echo "remote_sweep: '$arm' FAILED a gate on the remote (exit $status)." >&2; exit "$status"; }

# --- 5. FETCH, because a run that only exists on the remote cannot be read, replayed, or drawn ---
# This script has never brought its artifacts home. The sweep printed a TABLE and the run JSONs --
# the only thing that carries actualPaths, events and the schedule -- stayed on the remote and were
# overwritten by the next sweep. Every ledger this campaign has built from a remote run was in fact
# built from a LOCAL rerun of it, which is a different binary on a different toolchain, and nobody
# said so. So: bring them back, and say what came back.
#
# ATLAS_FETCH=0 skips it (a six-map 3000-tick sweep is ~250MB and the tunnel is flaky).
if [ "${ATLAS_FETCH:-1}" != "0" ]; then
    maps="${ATLAS_MAPS:-fulfill random maze room orz ironmini}"
    # NOT $ROOT: after the isolation re-exec that is the measurement WORKTREE (/tmp/atlas_meas), and
    # an artifact fetched there is an artifact nobody can read.
    dest="${ATLAS_ORIGIN_ROOT:-$ROOT}/results/atlas_sweep"
    mkdir -p "$dest"
    got=0; missed=""
    for k in $maps; do
        for ext in log json; do
            if scp -q "$REMOTE_HOST:~/$REMOTE_DIR/results/atlas_sweep/${arm}_${k}.${ext}" \
                      "$dest/" 2>/dev/null; then
                got=$((got + 1))
            else
                missed="$missed ${arm}_${k}.${ext}"
            fi
        done
    done
    if [ -n "$missed" ]; then
        # NOT a warning to be scrolled past. A missing artifact means the row cannot be re-derived,
        # and a verdict that cannot be re-derived is a verdict nobody can check.
        echo "remote_sweep: FETCH INCOMPLETE --$missed" >&2
        echo "  The remote measured it; you cannot read it. Do not file a verdict on a row whose" >&2
        echo "  raw artifact never came home." >&2
        exit 1
    fi
    echo "remote_sweep: fetched $got artifact(s) into $dest"
fi

echo "remote_sweep: '$arm' measured on $commit (clean tree, remote rebuild)"

#!/usr/bin/env bash
# Run a registered sweep ON THE REMOTE, with a provenance chain that actually closes.
#
# Usage: remote_abba.sh <registry-key> <ticks> <seeds> "<envA>" "<envB>" "<expect-a>" "<expect-b>"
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
    exec bash "$wt/atlas/tools/$(basename "$0")" "$@"
fi
REMOTE_DIR="${REMOTE_DIR:-LORR26_ekusiadadus}"

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

key="${1:?usage: remote_abba.sh <key> <ticks> <seeds> <envA> <envB> <expect-a> <expect-b>}"
ticks="${2:?}"
seeds="${3:?}"
envA="${4:-}"
envB="${5:?}"
expectA="${6:?}"
expectB="${7:?}"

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
    echo "remote_abba: REFUSING -- $n BUILD-RELEVANT file(s) differ from HEAD." >&2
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
echo "remote_abba: pushing $commit (clean) and rebuilding..."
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
        echo "remote_abba: the TRANSPORT dropped during the build push. Retrying once." >&2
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
                echo "remote_abba: the TRANSPORT is down (not the build). Nothing was measured." >&2
                    tail -3 /tmp/.remote_build.$$ >&2
                    exit 2
                fi
            fi
            echo "remote_abba: REMOTE BUILD FAILED (real):" >&2
            grep -iE 'error' /tmp/.remote_build.$$ | head -5 >&2
            exit 1
        fi
    else
        echo "remote_abba: REMOTE BUILD FAILED (real):" >&2
        grep -iE 'error' /tmp/.remote_build.$$ | head -5 >&2
        exit 1
    fi
fi

# --- 4. THE PAIRED RUN, ON THE REMOTE ----------------------------------------------------------
# It must run THERE. abba.sh drives run_instance.sh, which uses build/lifelong -- and the LOCAL
# build/lifelong is not the binary this campaign measures anything with. Running it locally is how a
# paired A/B comes to compare an arm against a binary that predates the mechanism under test: the
# first attempt at this did exactly that, and the banner check caught it (the local binary did not
# even carry the knob's token).
#
# AND IT MUST SURVIVE THE TRANSPORT. This tunnel drops a LOADED session: a bare `echo` answers, but
# a long run dies mid-way with `closed by remote host` / `Broken pipe`. Held in the FOREGROUND, that
# killed the run too -- the owner's two pre-flip gates were lost that way with nothing measured.
# So the run is DETACHED on the remote (setsid, its own log, stdin closed) and we merely POLL it.
# A dropped poll now costs one reconnect, never a measurement. The exit STATUS is written into the
# log by the remote shell, because "the ssh came back 0" says nothing about what ran under it.
marker="EXIT_STATUS="
rlog=".abba_${key}.log"
# shellcheck disable=SC2029
# ABBA_JOBS is carried EXPLICITLY. The biggest instances (fulfill_hi at 5,000 robots, iron at 3.4M
# cells) have died of my own parallelism before -- a SIGABRT under 6-way contention that was not a
# code defect at all. The deadline gate cannot save a process that is killed, so the caller gets to
# say how many of these may share the box.
jobs="${ABBA_JOBS:-6}"
# shellcheck disable=SC2029
ssh "$REMOTE_HOST" "bash -lc 'cd ~/$REMOTE_DIR && rm -f $rlog && setsid nohup bash -c \"ABBA_JOBS=$jobs bash atlas/tools/abba.sh $key $ticks $seeds \\\"$envA\\\" \\\"$envB\\\" \\\"$expectA\\\" \\\"$expectB\\\"; echo ${marker}\\\$?\" > $rlog 2>&1 < /dev/null & echo detached'" \
    || { echo "remote_abba: could not START the run. Nothing was measured." >&2; exit 1; }

echo "remote_abba: '$key' detached on the remote; polling (a dropped poll is free)."
for _ in $(seq 1 720); do          # 720 * 20s = 4h, well past the longest instance
    sleep 20
    out="$(ssh -o ConnectTimeout=15 "$REMOTE_HOST" "cat ~/$REMOTE_DIR/$rlog 2>/dev/null" 2>/dev/null || true)"
    case "$out" in *"$marker"*) break ;; esac
done

case "$out" in
    *"$marker"*) : ;;
    *) echo "remote_abba: the run did not finish within the poll window. NOT a verdict." >&2; exit 1 ;;
esac
printf '%s\n' "$out" | grep -v "^$marker"
status="${out##*$marker}"
status="${status%%[!0-9]*}"
[ "$status" = "0" ] || { echo "remote_abba: '$key' FAILED a gate on the remote (exit $status)." >&2; exit "$status"; }

echo "remote_abba: '$key' measured on $commit (clean tree, remote rebuild)"

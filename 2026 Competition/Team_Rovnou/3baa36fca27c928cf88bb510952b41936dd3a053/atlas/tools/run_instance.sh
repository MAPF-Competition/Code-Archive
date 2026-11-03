#!/usr/bin/env bash
# Run ONE registered instance and REFUSE to emit a row unless the run is fit to be compared.
#
# Usage: run_instance.sh <key> <ticks> <logfile> [env assignments...]
# Prints one PROV line to stdout; the run's stdout+stderr go to <logfile>.
#
# EVERY GATE BELOW EXISTS BECAUSE SOMETHING GOT THROUGH IT. In order:
#
#   THE NAME.  A sweep hardcoded an instance that does not exist. Three maps loaded an EMPTY
#              file and reported nothing; a fourth fell back via `grep -i | head -1` to a
#              DIFFERENT instance than the baseline had used, and the difference was written up
#              as a 59% regression. So: the registry resolves the name or we STOP. There is no
#              fallback, because a fallback is how you measure something you did not name.
#
#   THE EXIT.  `|| true` swallowed the binary's exit status: a segfault, an OOM kill, or a
#              throw was indistinguishable from a clean run, and the reader below would parse
#              whatever json happened to be lying at that path.
#
#   THE STALE. That json was never deleted first. Change the code, rebuild, re-sweep the same
#              arm label -- and if the new binary dies, the OLD arm's number is read as this
#              one's. That is the 2026-06-11 stale-artifact bug, exactly, for the third time.
#
#   THE FILES. sha() returns the EMPTY STRING for a missing file and dims returned the literal
#              "x". Nothing existence-checked the map/task/agent files the instance points at.
#              If a path ever broke, all three SHAs went empty FOR BOTH ARMS -- and compare.sh
#              then matched '' against '' and printed "provenance verified". The check would
#              have passed BECAUSE IT READ NOTHING, which is the same failure shape as the bug
#              the registry was built to kill.
#
#   THE ARM.   Nothing ever grepped [ATLAS:CONFIG]. Without LORR_CONTROLLER=atlas the binary
#              silently runs the incumbent planner and emits no atlas telemetry at all -- and
#              the sweep's `grep ... || true` yields empty metrics while the table still prints
#              a clean row. Two arms could differ in NO knob (an A/A dressed as an A/B) or in a
#              whole planner, and the comparison would be drawn anyway.
#
#   THE BUILD. [BUILD] stamp=<git-short>-<utc> is written to stderr by every run (src/driver.cpp)
#              and lands in every log, and no script had ever looked at it. A baseline swept
#              before a rebuild and a treatment swept after are a comparison of BUILDS.
#              But the stamp is baked at CMAKE CONFIGURE time, not at build time -- edit code,
#              rebuild, and it does not move. So the authority is the SHA OF THE BINARY ITSELF,
#              which cannot lie about what ran. The stamp is kept alongside it as a human label.
#
#   THE BOOKS. The binary computes eq1/eq2 precisely so that a run whose supply accounting does
#              not close can be thrown away ("if either fails, a motion vanished and no
#              conclusion drawn from these numbers is worth anything"). The harness was
#              collecting that receipt and filing it unread.
#
#   THE RULES. numPlannerErrors / numScheduleErrors sit in the same json as numTaskFinished. A
#              run that threw hundreds of them and limped to a low score was being reported as a
#              legitimate, merely-worse arm -- and the regression attributed to the knob.
#
#   THE CLOCK. An arm that wins by overrunning the planner deadline is not an arm that wins; the
#              evaluation host will not grant it. busy_after_deadline MUST be 0.
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
REGISTRY="$ROOT/atlas/tools/instances.tsv"
BIN="$ROOT/build/lifelong"

key="${1:?usage: run_instance.sh <key> <ticks> <logfile> [env...]}"
ticks="${2:?}"
log="${3:?}"
shift 3

die() { echo "run_instance: $key -- $*" >&2; exit 1; }

[ -x "$BIN" ] || die "no binary at $BIN (run: make build)"

# --- THE NAME -------------------------------------------------------------------------------
rel="$(awk -v k="$key" '$1 == k { print $2; exit }' "$REGISTRY")"
[ -n "$rel" ] || die "not in the registry ($REGISTRY). Add it -- do not guess."
inst="$ROOT/$rel"
[ -s "$inst" ] || die "resolves to $rel, which is missing or EMPTY. Refusing to run."

# A SEED VARIANT of a REGISTERED instance. abba.sh materialises one json per delay seed (the seed
# lives INSIDE the instance file), and they cannot be registry entries -- there would be one per
# seed per map. So the override is accepted ONLY here, AFTER the key has already been resolved
# through the registry: the KEY still has to exist, the base file still has to be non-empty, and the
# provenance line below still records the BASE instance's hash. A path that arrives without a valid
# registry key is refused exactly as before, which is the whole point of the registry.
if [ -n "${ATLAS_INSTANCE_OVERRIDE:-}" ]; then
  ov="$ROOT/${ATLAS_INSTANCE_OVERRIDE#/}"
  [ -s "$ov" ] || die "ATLAS_INSTANCE_OVERRIDE=$ATLAS_INSTANCE_OVERRIDE is missing or EMPTY."
  case "$ATLAS_INSTANCE_OVERRIDE" in
    "${rel%.json}"_*) : ;;
    *) die "ATLAS_INSTANCE_OVERRIDE must be a variant OF THE RESOLVED KEY ($rel), not a different
    problem. This is the check that stops an orz-boot_3600 baseline being compared against an
    orz-example_1800 treatment -- which this campaign has already done once, and reported as a
    59% regression." ;;
  esac
  base_sha="$(shasum -a 256 "$inst" | cut -c1-12)"
  inst="$ov"
fi

sha() { shasum -a 256 "$1" | cut -c1-12; }   # NOT `|| true`: a missing file must explode here
variant_sha="$(sha "$inst")"

# --- THE FILES ------------------------------------------------------------------------------
dir="$(dirname "$inst")"
field() { python3 -c "import json,sys;print(json.load(open(sys.argv[1])).get(sys.argv[2],''))" "$inst" "$1"; }
mapf="$dir/$(field mapFile)"
taskf="$dir/$(field taskFile)"
agentf="$dir/$(field agentFile)"
nagents="$(field teamSize)"
seed="$(python3 -c "import json,sys;print(json.load(open(sys.argv[1])).get('delayConfig',{}).get('seed','NA'))" "$inst")"
for f in "$mapf" "$taskf" "$agentf"; do
  [ -s "$f" ] || die "the instance points at '$f', which is missing or empty. A missing file
    makes its SHA the EMPTY STRING, and two arms then 'match' on nothing at all."
done
dims="$(awk '/^height/{h=$2} /^width/{w=$2} END{print h"x"w}' "$mapf")"
[ "$dims" != "x" ] || die "could not read height/width out of $mapf"

# --- THE STALE ------------------------------------------------------------------------------
out="${log%.log}.json"
mkdir -p "$(dirname "$log")"
rm -f "$out" "$log"          # a previous run's json at this path is a loaded gun

# --- THE EXIT -------------------------------------------------------------------------------
# HASH THE BINARY BEFORE IT RUNS, NOT ONLY AFTER. Until now bin_sha was taken after the run, and a
# hash taken after the fact names whatever is on disk THEN -- not necessarily what executed. TWO
# SESSIONS SHARE THIS REPOSITORY AND ITS REMOTE AND THERE IS NO LOCK: a concurrent `make build`
# landing mid-episode replaces the file under the running process, and the after-the-fact hash
# would then attribute the whole row to a binary that produced none of it.
bin_sha_before="$(sha "$BIN")"

set +e
env "$@" "$BIN" -i "$inst" -o "$out" -s "$ticks" > "$log" 2>&1
status=$?
set -e
[ "$status" -eq 0 ] || die "the binary exited $status. See $log. This is NOT a result."
[ -s "$out" ] || die "the binary exited 0 but wrote no output json. This is NOT a result."

bin_sha_after="$(sha "$BIN")"
[ "$bin_sha_before" = "$bin_sha_after" ] || die "THE BINARY CHANGED UNDER THE RUN.
    before=$bin_sha_before
    after =$bin_sha_after
    Another session rebuilt $BIN while this episode was executing. A row produced partly by one
    binary and partly by another is not a weak row; it is not a row. Re-run when the tree is still."
bin_sha="$bin_sha_before"

# THE JSON THIS BINARY ACTUALLY WROTE. A filename stem is not a run: this repository has already
# reported a "regression" that was a comparison between two different instances, because a path was
# resolved by `grep -i | head -1`. The output json is deleted before the run (above) and hashed
# immediately after it, so a reader can prove the file it opens is the file this invocation
# produced -- not a stale one that happens to sit at the same path.
#
# NOT `sha`, WHICH TRUNCATES TO 12 HEX. Every other *_sha here is a LABEL -- it names which instance
# or map a row used, and a short prefix names it fine. This one is a PROOF that a specific file is a
# specific file, and it is the only thing standing between the reconciliation and a stale json at a
# reused path. A proof does not get to be abbreviated for the sake of a tidier line.
json_sha="$(shasum -a 256 "$out" | cut -d' ' -f1)"

# --- THE BUILD ------------------------------------------------------------------------------
build="$(sed -n 's/^\[BUILD\] stamp=\(.*\)$/\1/p' "$log" | head -1)"
[ -n "$build" ] || die "no [BUILD] stamp in the log -- which binary was this?"

# --- THE ARM --------------------------------------------------------------------------------
cfg="$(grep -m1 '\[ATLAS:CONFIG\]' "$log" || true)"
if [ -z "$cfg" ]; then
  # The incumbent planner emits no atlas telemetry. That is a legitimate ARM -- but it must be
  # NAMED as one, so compare.sh can refuse to subtract it from an atlas arm by accident.
  case " $* " in
    *LORR_CONTROLLER=atlas*)
      die "LORR_CONTROLLER=atlas was asked for and NO [ATLAS:CONFIG] banner came back. The
    atlas controller did not run. Every metric below would be empty and the row would still
    have printed." ;;
    *) arm="controller=incumbent" ;;
  esac
else
  # The arm is what the BINARY says it resolved to, never what we asked for. Printing the
  # request instead of the resolution is how an arm gets claimed for a mechanism that never ran
  # (LORR_ATLAS_LANES=6 on a map with no corridors resolves to a no-op, and must SAY so).
  arm="$(echo "$cfg" | sed 's/^.*\[ATLAS:CONFIG\] //' | tr -s ' ' ',')"

  # --- THE BOOKS ----------------------------------------------------------------------------
  led="$(grep '\[ATLAS:LEDGER\]' "$log" | tail -1 || true)"
  [ -n "$led" ] || die "no [ATLAS:LEDGER] line: the supply accounting never closed."
  case "$led" in
    *"eq1=1"*"eq2=1"*) : ;;
    *) die "LEDGER DOES NOT CLOSE ($(echo "$led" | grep -o 'eq[12]=[01]' | tr '\n' ' ')). A
    motion vanished, and no conclusion drawn from these numbers is worth anything." ;;
  esac

  # --- THE ROUTE-SUPPLY BOOKS ----------------------------------------------------------------
  # Same rule, second ledger. demand = cut + searched and searched = failed + found, or the split
  # into "the deadline never reached it" and "the search could not find it" is fiction -- and those
  # two demand OPPOSITE fixes, so a fictional split is worse than no split. Read from the LINE that
  # means it, never from a bare token: this campaign has now written that bug four times.
  rs="$(grep '\[ATLAS:ROUTESUPPLY\]' "$log" | tail -1 || true)"
  if [ -n "$rs" ]; then
    case "$rs" in
      *"route_books=CLOSED"*) : ;;
      *) die "ROUTE-SUPPLY LEDGER DOES NOT CLOSE ($rs). searched exceeded demand, so the
    cut/failed split is arithmetic on a lie." ;;
    esac
    case "$rs" in
      *"fb_books=CLOSED"*) : ;;
      *) die "FALLBACK LEDGER DOES NOT CLOSE ($rs). fb_no_route + fb_budget != fallback_rankings,
    so the two causes of a wall-blind ranking do not account for the wall-blind rankings." ;;
    esac
  fi

  # --- THE CLOCK ----------------------------------------------------------------------------
  busy="$(grep -o 'busy_after_deadline=[0-9]*' "$log" | tail -1 | cut -d= -f2 || true)"
  if [ -n "$busy" ] && [ "$busy" -ne 0 ]; then
    die "busy_after_deadline=$busy. Real work crossed the hard deadline: this arm bought its
    throughput with time the evaluation host will not give it."
  fi
fi

# --- THE RULES ------------------------------------------------------------------------------
read -r tasks perr serr timeouts <<EOF
$(python3 -c "
import json, sys
d = json.load(open(sys.argv[1]))
print(d['numTaskFinished'], d.get('numPlannerErrors', 0), d.get('numScheduleErrors', 0),
      d.get('numEntryTimeouts', 0))" "$out")
EOF
if [ "$perr" -ne 0 ] || [ "$serr" -ne 0 ]; then
  die "planner_errors=$perr schedule_errors=$serr. A run that broke the rules and limped to
    $tasks tasks is not a worse arm, it is not an arm."
fi

# --- THE SOURCE ------------------------------------------------------------------------------
# WHICH SOURCE THIS BINARY WAS BUILT FROM, and whether that source was COMMITTED.
#
# The [BUILD] stamp is written at CMAKE CONFIGURE time, so it names whatever commit was checked out
# when the build directory was configured -- not the code that was compiled. Evidence was filed
# under commit e496358 whose logs were stamped 092788b, from a tree with uncommitted changes: six
# logs that provably came from ONE binary, and no way at all to prove WHICH SOURCE that binary was.
# A verdict that cannot name its source is a diagnosis, not a verdict.
#
# AND THE REMOTE IS NOT A GIT REPOSITORY -- `make remote-push` is an rsync. A `git rev-parse` here
# fails, `wc -l` of nothing is 0, and the run cheerfully reports src_commit=unknown src_dirty=0: a
# CLEAN TREE because there was no tree to read. That is the same shape as every other gate this
# harness has had to grow -- the empty instance file, the `grep -l` that died of finding nothing,
# the verify.sh that verified only its own machine. A check that passes because it read nothing is
# worse than no check.
#
# So the stamp is produced where the history actually lives (atlas/tools/remote_sweep.sh refuses to
# run at all from a dirty tree), rsync carries it here, and this reads it. If it is absent, the run
# cannot say what source it came from and must not pretend otherwise.
#
# AND THE STAMP IS A CACHE, SO IT CAN BE A LIE. It is written by remote_sweep.sh -- which refuses to
# run from a dirty tree -- and then it just SITS THERE. Edit the code without re-sweeping and the
# file still says `src_commit=<the last clean push> src_dirty=0` while the tree carries an entire
# uncommitted feature. Every run through this script then stamps its [PROV] line CLEAN, at a commit
# that does not contain the code under test. That is not a hypothetical: it was live on the tree
# that carried the whole of the B3 command-plane fix, on the very node being measured, and it is
# the exact failure this file's own header calls "a check that passes because it read nothing".
#
# So: WHERE A GIT TREE EXISTS, THE TREE IS THE AUTHORITY AND THE FILE IS IGNORED. The stamp file is
# only consulted on the REMOTE, where `make remote-push` is an rsync and there is no history to
# read -- which is the case it was invented for, and the only one it is fit for. A dirty local tree
# is a legitimate thing to measure; calling it clean is not. It gets src_dirty=1 and a src_tree
# hash over the code diff (tracked changes AND untracked code files), so two dirty runs from
# DIFFERENT trees can never be pooled as if they were the same source.
src_tree="-"
if git -C "$ROOT" rev-parse --is-inside-work-tree >/dev/null 2>&1; then
  src_commit="$(git -C "$ROOT" rev-parse --short=7 HEAD)"
  # The paths that can change the binary. A dirty plans/*.md is not a dirty binary, and refusing to
  # believe an honest measurement because a plan file moved is how a gate gets switched off.
  code_paths=(src inc atlas default_planner CMakeLists.txt)
  tracked_diff="$(git -C "$ROOT" diff HEAD -- "${code_paths[@]}" 2>/dev/null || true)"
  untracked="$(git -C "$ROOT" ls-files --others --exclude-standard -- "${code_paths[@]}" 2>/dev/null || true)"
  if [ -n "$tracked_diff" ] || [ -n "$untracked" ]; then
    src_dirty=1
    # The diff itself, plus the CONTENT of every untracked code file -- an untracked file is how a
    # whole new header (command_inputs.h, exec_status.h) enters a build while `git diff` shows
    # nothing at all.
    src_tree="$( { printf '%s' "$tracked_diff"
                   printf '%s\n' "$untracked" | while IFS= read -r f; do
                     [ -n "$f" ] || continue
                     printf '%s ' "$f"
                     shasum -a 256 "$ROOT/$f" 2>/dev/null | cut -c1-64
                   done
                 } | shasum -a 256 | cut -c1-16 )"
  else
    src_dirty=0
  fi
else
  STAMP="$ROOT/atlas/tools/SOURCE_STAMP"
  [ -s "$STAMP" ] || die "no SOURCE_STAMP and no git tree. This binary cannot name the source it was
    built from, and a number that cannot name its source is a diagnosis, not evidence. Run sweeps
    through atlas/tools/remote_sweep.sh, which stamps a CLEAN tree before it pushes."
  src_commit="$(awk -F= '$1 == "src_commit" { print $2 }' "$STAMP")"
  src_dirty="$(awk -F= '$1 == "src_dirty" { print $2 }' "$STAMP")"
  [ -n "$src_commit" ] && [ -n "$src_dirty" ] || die "SOURCE_STAMP is malformed."
fi

# --- THE SOURCE THE BINARY WAS ACTUALLY BUILT FROM ------------------------------------------
# TWO SESSIONS SHARE THIS REMOTE, AND THERE IS NO LOCK. remote_sweep.sh pushes, then builds, then
# sweeps -- and a concurrent session's push landing between the push and the build would compile
# THEIR tree into a binary carrying MY stamp. The stamp is written locally; it cannot know that.
#
# But the REMOTE can. cmake stamps `build=<git-short>` from whatever tree was actually there, and
# SOURCE_STAMP says what I pushed. If they disagree, the binary is not the one this run claims, and
# every number it produced belongs to somebody else's code.
#
# Checked by hand across three sweeps before this gate existed: build == src_commit on all of them,
# so the evidence already filed is clean. This makes that luck into a guarantee.
if [ -n "${src_commit:-}" ] && [ "$src_commit" != "unknown" ]; then
  # THE STAMP IS ALREADY PARSED, FROM THE LINE IT LIVES ON. The first version of this gate re-grepped
  # `build=[0-9a-f]*` over the WHOLE LOG and took the last match -- which is not the [BUILD] line at
  # all (it found `build=3973`, a different token entirely) -- so it compared garbage to a commit and
  # refused three sweeps whose binaries were in fact correct: the remote's own .bench_provenance
  # read PROV_GIT_HASH=<my HEAD> the whole time.
  #
  # A grep that does not say which LINE it means is not a parse. That is the fourth time in this
  # campaign: `moved=`, `contended=`, `published=`, and now this.
  built_from="${build%%-*}"
  if [ -n "$built_from" ] && [ "$built_from" != "$src_commit" ]; then
    die "THE BINARY IS NOT THE ONE THIS RUN CLAIMS. The remote built from '$built_from' while the
    source stamp says '$src_commit'. Another session pushed between this run's push and its build,
    and every number here belongs to their code. Re-run when the remote is yours."
  fi
fi

prov="key=$key path=$rel inst_sha=${base_sha:-$(sha "$inst")} variant=$(basename "$inst") variant_sha=$variant_sha map_sha=$(sha "$mapf") task_sha=$(sha "$taskf") agent_sha=$(sha "$agentf") dims=$dims agents=$nagents seed=$seed horizon=$ticks build=$build json_sha=$json_sha bin_sha=$bin_sha bin_sha_after=$bin_sha_after src_commit=$src_commit src_dirty=$src_dirty src_tree=$src_tree tasks=$tasks timeouts=$timeouts arm=$arm"
echo "[PROV] $prov" >> "$log"
echo "$prov"
